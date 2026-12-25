// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p2` has in this crate, besides all that the crates below have under this name.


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

pub const OP_PP: &str = "surface::plane::p2::Plane::intersect_with_plane";
pub const OP_NURB: &str = "surface::plane::p2::Plane::is_nurb_surface_plane";
pub const OP_XFORM: &str = "surface::plane::p2::Plane::transform";
pub const OP_TRIM: &str = "surface::plane::p2::Plane::trim_with_domain";

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ClipPurpose {
    Trim,
    /// Not upstream (#15049): [`ClipPurpose::Trim`] that takes a point at which the curve
    /// is inside the domain on both sides for no crossing (`trim_curve_to_plane_domain_joined`).
    TrimJoined,
    Section,
}

impl ClipPurpose {
    pub fn handle_status<T>(self, result: Result<T>) -> Result<Option<T>> {
        match self {
            Self::Trim | Self::TrimJoined => ignored(result),
            Self::Section => result.map(Some),
        }
    }
}

/// A warning [`Plane::intersect_with_plane`] returns with its result. It is not a
/// failure of the intersection: the caller decides whether to stop on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlaneIntersectWarning {
    /// The linear system for the start point of the planes' line is nearly singular (a
    /// pivot below `SM_EFF_ZERO`), so the line is not built: the result holds no curve.
    /// Upstream returns `SM_ERR_WARNING` here.
    NearlySingular,
}

impl PlaneIntersectWarning {
    /// The error of a caller that stops on this warning, as upstream's callers stop on
    /// the `SM_ERR_WARNING` status (`SER`): a failure of the plane/plane intersection
    /// whose comparison status ([`SolidError::sm_status`]) is `SM_ERR_WARNING`.
    #[must_use]
    pub fn into_error(self) -> SolidError {
        match self {
            Self::NearlySingular => {
                SolidError::surface(OP_PP, SurfaceFailure::PlanesLineNearlySingular)
            }
        }
    }
}

/// A curve handle of `TrimCurveToPlaneDomain`'s intersections: an id (`0` the curve,
/// `1..=4` the boundary lines, `10 +` those for their analytic replacements) and the
/// curve's natural interval (what upstream reads through the curve pointer). Distinct
/// curves have distinct handles, as upstream's pointers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(pub u8, pub Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.1)
    }
}

/// Not upstream (#33610): whether a graze `point` of a clipped curve already lies on the
/// clip's output, within `tol`: on a touch made before, or on an end of a kept stretch (a
/// side tangent where the curve crosses into the domain). A point curve must not lie on
/// another curve, so no touch is made there.
pub fn graze_lies_on_output(point: Point3, touches: &[Point3], kept_ends: &[Point3], tol: f64) -> bool {
    touches
        .iter()
        .chain(kept_ends)
        .any(|q| q.distance(point) <= tol)
}
