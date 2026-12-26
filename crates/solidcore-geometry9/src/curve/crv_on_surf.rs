// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::crv_on_surf` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::crv_on_surf::*;
pub(crate) use ::solidcore_geometry6::curve::crv_on_surf::*;
pub(crate) use ::solidcore_geometry8::curve::crv_on_surf::*;
use crate::methods::*;

use std::sync::{Mutex, MutexGuard, PoisonError};

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p2::{
    at, evaluate_continuity, is_kind_of as curve_is_kind_of, knots_ignoring_status, Curve,
    CurveEvaluate, CurveKind, KnotsWithStatus, CRV_ON_SURF_TYPE,
};
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::p6::{calculate_bounding_box_base, CurveHandle, DroppedPoint};
use crate::curve::curve_cache::CurveCache;
use crate::curve::line::Line;
use crate::curve::tangent_field::{TangentFieldCurve, TangentFieldMembers};
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::Surface;
use crate::topology::database_io::{DatabaseReader, FileType};

// ---- back-edges ----------------------------------------------------------------------

/// `SmSurface::ReadFromDB(type, db, .., version)`: the concrete surface of the record.
fn surface_read_from_db(
    k: &Kernel,
    surface_type: i64,
    db: &mut DatabaseReader,
    version: u64,
) -> Result<Surface> {
    Surface::read_from_db(k, surface_type, db, version)
}

/// Methods of [`CrvOnSurf`] that need more than its own crate has.
pub trait CrvOnSurfInGeometry9: Sized {
    fn from_uv_line(
        k: &Kernel,
        start_uv: Point2,
        end_uv: Point2,
        surface: Surface,
        uv_domain: Option<Extent2d>,
        owner_flag: u64,
    ) -> Result<Self>;
    fn create_mirror_curve(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self>;
    fn get_or_create_bs_approx(
        &mut self,
        k: &Kernel,
        approx_tol: f64,
        breaks: Option<&[f64]>,
        match_parameterization: Option<bool>,
    ) -> Result<BSplineCurve>;
    fn drop_point(
        &mut self,
        k: &Kernel,
        interval: &Extent1d,
        point: Point3,
        vec_to_inside: Option<Vec3>,
        dist_tol: f64,
        guess: Option<f64>,
        op: SolverOperation,
    ) -> Result<DroppedPoint>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl CrvOnSurfInGeometry9 for CrvOnSurf {
    /// The line segment from `start_uv` to `end_uv` on `surface` (the UV line
    /// constructor): the new UV line is always owned; owner flags 2 and 3 also own
    /// the surface (flag 2's surface copy is discarded, as upstream), anything else
    /// becomes flag 1.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the two points coincide (upstream then dereferences a
    /// null line), or the complete geometry would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
    fn from_uv_line(
        k: &Kernel,
        start_uv: Point2,
        end_uv: Point2,
        surface: Surface,
        uv_domain: Option<Extent2d>,
        owner_flag: u64,
    ) -> Result<Self> {
        // new UVLine
        let line = Line::create_line_segment(
            2,
            Point3::new(start_uv.x, start_uv.y, 0.0),
            Point3::new(end_uv.x, end_uv.y, 0.0),
            None,
        )?;

        // set all the values - use lOwnerFlag == 0 to just store rSurface and pNewLine
        let mut c = Self::new(k, Curve::from(line), surface, uv_domain, 0)?;

        // adjust the lOwnerFlag - always delete m_pUVCurve
        c.owner_flag = match owner_flag {
            2 => 2,
            3 => 3,
            _ => 1,
        };
        Ok(c)
    }

    /// `CreateMirrorCurve`: the same parameter-space curve and domain on the mirrored
    /// surface; the new curve owns both parts (owner flag 3).
    ///
    /// # Errors
    ///
    /// Those of the surface's [`Surface::create_mirror_surface`], the UV curve's `Copy`
    /// and of [`CrvOnSurf::new`].
    fn create_mirror_curve(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self> {
        // Create the new geometry
        let mirror_surface = self.surface.create_mirror_surface(k, mirror_plane)?;
        let new_uv_curve = self.uv_curve.copy(k)?;
        // Create the new curve on mirrored geometry. It owns the curve and surf
        Self::new(k, new_uv_curve, mirror_surface, Some(self.uv_domain), 3)
    }

    /// The cached B-spline approximation of the 3D curve, made when needed
    /// (`GetOrCreateBSApproxPointer`). Given `breaks` that differ from the cached
    /// ones (or no cached breaks) replace them and force a new approximation, as does
    /// a different `match_parameterization` (default `true`). The cached approximation
    /// is used when its gap is within `approx_tol`; else the breaks are computed when
    /// needed ([`Self::knots`], status ignored) and `SmCurve::ApproximateCurve` makes a
    /// new one (with analytics, not copying B-splines) over them.
    ///
    /// # Errors
    ///
    /// Those of the approximation ([`Curve::approximate_curve_base`]);
    /// [`SolidError::Unported`] from [`Self::knots`]. The cache keeps upstream's state.
    fn get_or_create_bs_approx(
        &mut self,
        k: &Kernel,
        approx_tol: f64,
        breaks: Option<&[f64]>,
        match_parameterization: Option<bool>,
    ) -> Result<BSplineCurve> {
        self.get_or_create_bs_approx_as(k, approx_tol, breaks, match_parameterization, None)
    }

    /// `DropPoint`: with a `guess` the base-class drop; else the base-class drop
    /// guessed from the Greville abscissa of the approximation's control point
    /// closest to `point` (snapped to `interval`), or the base-class global drop when
    /// no approximation can be made.
    ///
    /// # Errors
    ///
    /// Those of [`Curve::drop_point_base`]; [`SolidError::Unported`] from the
    /// approximation.
    fn drop_point(
        &mut self,
        k: &Kernel,
        interval: &Extent1d,
        point: Point3,
        vec_to_inside: Option<Vec3>,
        dist_tol: f64,
        guess: Option<f64>,
        op: SolverOperation,
    ) -> Result<DroppedPoint> {
        self.drop_point_as(
            k,
            interval,
            point,
            vec_to_inside,
            dist_tol,
            guess,
            op,
            None,
            &mut None,
        )
    }

    /// Reads a curve on surface from `db` (database version `version`)
    /// (`ReadFromDB`): the domain of interest, the cache flag, the UV curve (type
    /// header and data), the surface (type header and data) and, when cached, the
    /// breaks. The new object owns both parts (owner flag 2).
    ///
    /// # Errors
    ///
    /// Those of the reads and of the UV curve's reader; [`SolidError::Unported`] from
    /// the surface reader; [`SolidError::InvalidInput`] for an unreadable type header
    /// or a count larger than the input.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        let ascii = db.file_type() == FileType::Ascii;
        let no_stream = || SolidError::invalid_input(OP_READ, "no input stream");

        // locals (the empty object's values)
        let mut min = Point2::new(UNDEF_DOUBLE, UNDEF_DOUBLE);
        let mut max = Point2::new(UNDEF_DOUBLE, UNDEF_DOUBLE);
        let need_breaks;

        if ascii {
            let s = db.in_stream_mut().ok_or_else(no_stream)?;
            for v in [&mut min.x, &mut min.y, &mut max.x, &mut max.y] {
                if let Some(x) = s.extract_double() {
                    *v = x;
                }
            }
            db.go_to_next_line();
            let s = db.in_stream_mut().ok_or_else(no_stream)?;
            need_breaks = s
                .extract_int()
                .ok_or_else(|| SolidError::invalid_input(OP_READ, "breaks flag not read"))?
                != 0;
            db.go_to_next_line();
        } else {
            min.x = db.read_double()?;
            min.y = db.read_double()?;
            max.x = db.read_double()?;
            max.y = db.read_double()?;
            need_breaks = db.read_boolean()? != 0;
        }

        // UV curve
        if ascii {
            db.go_to_next_line();
        }
        let header = db.read_type(true)?;
        let uv_type = header
            .type_code
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "UV curve type not read"))?;
        let uv_dim = header
            .dim
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "UV curve dimension not read"))?;
        let uv_curve = Curve::read_from_db(k, uv_type, db, uv_dim, version)?;

        // compounding surface
        if ascii {
            db.go_to_next_line();
        }
        let surface_type = db
            .read_type(false)?
            .type_code
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "surface type not read"))?;
        let surface = surface_read_from_db(k, surface_type, db, version)?;

        // when appropriate - breaks
        let mut breaks = Vec::new();
        if !need_breaks {
            let count = if ascii {
                let n = db
                    .in_stream_mut()
                    .ok_or_else(no_stream)?
                    .extract_ulong()
                    .ok_or_else(|| SolidError::invalid_input(OP_READ, "break count not read"))?;
                db.go_to_next_line();
                n
            } else {
                db.read_ulong()?
            };
            let count = usize::try_from(count)
                .map_err(|_| SolidError::invalid_input(OP_READ, "break count too large"))?;
            db.ensure_available(count, if ascii { 1 } else { 8 }, OP_READ)?;

            // read every break
            if ascii {
                let s = db.in_stream_mut().ok_or_else(no_stream)?;
                for _ in 0..count {
                    breaks.push(s.extract_double().unwrap_or(0.0));
                }
                if count > 0 {
                    db.go_to_next_line();
                }
            } else {
                breaks = db.read_doubles(count)?;
            }
        }

        // load obj
        let mut c = Self::bare(uv_curve, surface, 2)?;
        // (SetMinMax's status is ignored: an inverted domain keeps the empty one)
        let _ = c.uv_domain.set_min_max(min, max);
        c.set_breaks_cache(need_breaks, breaks);
        Ok(c)
    }
}
