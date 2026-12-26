// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry5::surface::plane::p2::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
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
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest};
use crate::nurbs::knots::Side;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p1::Plane;

pub struct PlaneClip {
    pub curves: Vec<Curve>,
    /// All boundary hits were isolated crossings inside the curve and side intervals.
    pub proper_crossings: bool,
}

/// A [`Plane::intersect_with_plane`] result as a caller that stops on its warning takes
/// it (upstream's `SER(IntersectWithPlane(...))`): the result without the warning, or the
/// warning's error ([`PlaneIntersectWarning::into_error`]).
///
/// # Errors
///
/// The warning's error, when there is a warning.
pub fn stop_on_warning(
    (needs_more, intersection, warning): (bool, SurfaceIntersection, Option<PlaneIntersectWarning>),
) -> Result<(bool, SurfaceIntersection)> {
    match warning {
        Some(w) => Err(w.into_error()),
        None => Ok((needs_more, intersection)),
    }
}

/// Whether a plane has a face (`SmSurface::GetFace`), and that face's tolerance as its
/// B-rep cached it on the [`Surface`] ([`Surface::owner_zone_tol_3d`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlaneOwner {
    /// No face: the boxes expand by `SM_ZONE_TOL_3D`.
    NoFace,
    /// A face, with its cached tolerance (`None`: a bare face handle).
    Face(Option<f64>),
}

impl PlaneOwner {
    /// The owner state of a plane held by `surface`.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::face`].
    pub fn of(surface: &Surface) -> Result<Self> {
        Ok(if surface.face()?.is_some() {
            Self::Face(surface.owner_zone_tol_3d())
        } else {
            Self::NoFace
        })
    }
}

impl PlaneOwner {
    /// The `expand_tolerance` of a box request on the plane's B-spline part: its face's
    /// tolerance, `None` (the ownerless `SM_ZONE_TOL_3D`) without face.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] (`SmFace::GetTolerance`) for a bare face handle.
    pub fn expand_tolerance(self) -> Result<Option<f64>> {
        match self {
            Self::NoFace => Ok(None),
            Self::Face(_) => zone_tolerance(self).map(Some),
        }
    }
}

/// The tolerance of a plane's face (`GetFace()->GetTolerance()`, when the plane has a
/// face), else `SM_ZONE_TOL_3D` (the `bExpandPosBoxesByZoneTol3d` expansion of
/// `CalculateBoundingBox`).
pub fn zone_tolerance(owner: PlaneOwner) -> Result<f64> {
    match owner {
        PlaneOwner::NoFace => Ok(ZONE_TOL_3D),
        PlaneOwner::Face(Some(tol)) => Ok(tol),
        // UNPORTED(topology.face_p2): SmFace::GetTolerance (a bare face handle without
        // the tolerance its B-rep caches on the surface)
        // Proof (unreachable): a B-rep face's surface carries the face tolerance
        // (Brep::sync_face_surface_tolerance invariant, see Surface::face_zone_tol_3d); 0
        // hits in the green difftest sweep.
        PlaneOwner::Face(None) => Err(SolidError::unported(
            "SmFace::GetTolerance",
            "topology.face_p2",
        )),
    }
}

/// Methods of [`Plane`] that need more than its own crate has.
pub trait PlaneInGeometry6Part2: Sized {
    fn make_new_plane_line(
        &self,
        uv_domain: &Extent2d,
        start_pt: Point3,
        end_pt: Point3,
        tol: f64,
    ) -> Result<(Option<Curve>, bool)>;
}

impl PlaneInGeometry6Part2 for Plane {
    /// The segment `start_pt`-`end_pt` (known to lie in the plane) trimmed to
    /// `uv_domain` (`MakeNewPlaneLine`): a bounded [`Line`] over `[0, 1]`, or a
    /// degenerate curve when shorter than `tol`, and whether the segment meets the
    /// domain (`rbFoundInterval`; `true` for the degenerate curve too, as upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] only (a failing degenerate curve gives `None`).
    fn make_new_plane_line(
        &self,
        uv_domain: &Extent2d,
        start_pt: Point3,
        end_pt: Point3,
        tol: f64,
    ) -> Result<(Option<Curve>, bool)> {
        // trim line endPoints to plane UVDomain
        let Some((t0, t1)) = self.trim_plane_line_to_plane_domain(uv_domain, start_pt, end_pt, tol)
        else {
            // when no part of the line is on the plane
            return Ok((None, false));
        };

        // get line length
        let line_dist = t0.distance(t1);

        // when line is degenerate
        if line_dist < tol {
            let crv = ignored(BSplineCurve::create_degenerate_curve(3, t0))?;
            return Ok((crv.map(Curve::from), true));
        }

        // when line has a finite length (Unitize status ignored)
        let line_vec = (t1 - t0).unitize_or_z();
        let line = Line::bounded(
            t0,
            line_vec,
            &Extent1d::from_min_max(0.0, 1.0),
            &BoundedLineOptions {
                scale: line_dist,
                ..BoundedLineOptions::default()
            },
        );
        Ok((Some(Curve::from(line)), true))
    }
}
