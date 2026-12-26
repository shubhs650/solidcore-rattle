// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::EllipseOptions;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{self, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::{line_coplanar_ellipse_intersect, CoplanarEllipse};
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::SolverOperation;
use crate::geom::matrix::Matrix;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{
    ObjectKind, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol, within_contact_tol, ZONE_TOL_3D};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest};
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::TsectCurveType;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p1::Plane;

impl Plane {

    /// Translate the plane and its form without re-fitting its analytic axes.
    ///
    /// An exact-mating operation needs the same parameter directions before
    /// and after movement. Transforming the spline and re-recognising a plane
    /// can change those directions by rounding even for a pure translation.
    ///
    /// # Errors
    /// A non-finite displacement or a failure to make or translate the spline form.
    pub fn offset_preserving_frame(&self, distance: f64) -> Result<Self> {
        let movement = self.position.z_axis() * distance;
        if ![movement.x, movement.y, movement.z]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(SolidError::surface(
                "plane::offset_preserving_frame",
                SurfaceFailure::PlaneOffsetDisplacementNotFinite,
            ));
        }
        let mut transform = Axis2Placement::IDENTITY;
        transform.translate(movement);
        let mut offset = self.copy();
        if transform.is_identity(EFF_ZERO) {
            return Ok(offset);
        }
        offset.base_with_nurb()?;
        offset
            .base
            .transform_notifying(&transform, None, &mut |_| Ok(()))?;
        offset.position.translate(movement);
        Ok(offset)
    }

    /// Trims the plane to `trim_domain`, which must lie in the natural domain within
    /// `SM_EFF_ZERO_PARAM` (`TrimWithDomain`): the analytic domain becomes `trim_domain`
    /// and the NURB is rebuilt ([`Plane::adjust_step_uv_domain`]), unless the natural
    /// domain already lies in `trim_domain`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `trim_domain` is not inside the natural domain; those of
    /// [`Plane::adjust_step_uv_domain`].
    pub fn trim_with_domain(&mut self, trim_domain: &Extent2d) -> Result<()> {
        // (Notify(SM_NO_PRE_EDIT) only drops caches)
        // GetNaturalUVDomain makes a missing NURB in place
        self.ensure_nurb();
        let natural_domain = self.base.natural_uv_domain();

        // Make sure trim domain in inside of natural domain
        if !trim_domain.is_contained_by(&natural_domain, EFF_ZERO_PARAM) {
            return Err(SolidError::surface(
                OP_TRIM,
                SurfaceFailure::TrimDomainOutside,
            ));
        }

        // See if no trimming necessary - just return
        if natural_domain.is_contained_by(trim_domain, EFF_ZERO_PARAM) {
            return Ok(());
        }

        self.adjust_step_uv_domain(trim_domain)
    }

    // ---- database ---------------------------------------------------------------------

    /// Reads a plane written by `WriteToDB` (`ReadFromDB`): origin, X axis, Y axis
    /// (set with `SetCanonical`, status ignored), the analytic domain corners and the
    /// scales (one group per line in ASCII files), then the B-spline part
    /// (`SmBSplineSurface::ReadFromDB`). Unreadable ASCII values keep their defaults.
    ///
    /// # Errors
    ///
    /// Those of the binary reads and of [`BSplineSurface::read_from_db`].
    pub fn read_from_db(db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // locals
        let mut orig = Vec3::UNDEF;
        let mut x = Vec3::UNDEF;
        let mut y = Vec3::UNDEF;
        let mut anal_min = Point2::UNDEF;
        let mut anal_max = Point2::UNDEF;
        let mut uv_scale = Vec2::UNDEF;

        if db.file_type() == FileType::Ascii {
            for v in [&mut orig, &mut x, &mut y] {
                if let Some(s) = db.in_stream_mut() {
                    for c in [&mut v.x, &mut v.y, &mut v.z] {
                        if let Some(d) = s.extract_double() {
                            *c = d;
                        }
                    }
                }
                db.go_to_next_line();
            }
            if let Some(s) = db.in_stream_mut() {
                for c in [
                    &mut anal_min.x,
                    &mut anal_min.y,
                    &mut anal_max.x,
                    &mut anal_max.y,
                ] {
                    if let Some(d) = s.extract_double() {
                        *c = d;
                    }
                }
            }
            db.go_to_next_line();
            if let Some(s) = db.in_stream_mut() {
                for c in [&mut uv_scale.x, &mut uv_scale.y] {
                    if let Some(d) = InputStream::extract_double(s) {
                        *c = d;
                    }
                }
            }
            db.go_to_next_line();
        } else {
            orig.x = db.read_double()?;
            orig.y = db.read_double()?;
            orig.z = db.read_double()?;

            x.x = db.read_double()?;
            x.y = db.read_double()?;
            x.z = db.read_double()?;

            y.x = db.read_double()?;
            y.y = db.read_double()?;
            y.z = db.read_double()?;

            anal_min.x = db.read_double()?;
            anal_min.y = db.read_double()?;

            anal_max.x = db.read_double()?;
            anal_max.y = db.read_double()?;

            uv_scale.x = db.read_double()?;
            uv_scale.y = db.read_double()?;
        }

        // load the plane (statuses ignored)
        let mut position = Axis2Placement::IDENTITY;
        let _ = position.set_canonical(orig, x, y);
        let mut anal_uv_domain = Extent2d::new();
        let _ = anal_uv_domain.set_min_max(anal_min, anal_max);

        // read the parent object
        let base = BSplineSurface::read_from_db(db, version)?;

        Ok(Self {
            base,
            position,
            anal_uv_domain,
            uv_scale,
        })
    }

    /// `WriteToDB`: writes the placement origin and axes, the analytic UV domain
    /// corners and the UV scales, then the B-spline surface part with its NURB (made
    /// on a copy when missing, as the virtual `GetOrCreateGwNurbPointer` makes it).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::base_with_nurb`] (upstream ignores the B-spline part's
    /// status, which cannot fail once the NURB exists).
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64) -> Result<()> {
        let o = self.position.origin();
        let x = self.position.x_axis();
        let y = self.position.y_axis();
        let (lo, hi) = (self.anal_uv_domain.min(), self.anal_uv_domain.max());
        let scale = self.uv_scale;
        if db.file_type() == FileType::Ascii {
            db.out_reals(&[o.x, o.y, o.z]);
            db.out_str(" SmPlane Placement Origin \n");
            db.out_reals(&[x.x, x.y, x.z]);
            db.out_str(" SmPlane Placement X Axis \n");
            db.out_reals(&[y.x, y.y, y.z]);
            db.out_str(" SmPlane Placement Y Axis \n");
            db.out_reals(&[lo.x, lo.y, hi.x, hi.y]);
            db.out_str(" SmPlane AnalUVDomain \n");
            db.out_reals(&[scale.x, scale.y]);
            db.out_str(" SmPlane UV Scale \n");
        } else {
            db.write_doubles(&[o.x, o.y, o.z, x.x, x.y, x.z, y.x, y.y, y.z]);
            db.write_doubles(&[lo.x, lo.y, hi.x, hi.y, scale.x, scale.y]);
        }
        self.base_with_nurb()?.write_to_db(db, version)
    }
}
