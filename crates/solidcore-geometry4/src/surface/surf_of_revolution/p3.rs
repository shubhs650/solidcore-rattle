// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p3` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::ellipse::EllipseOptions;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::OperationCategory;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::TsectCurveType;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::not_b_spline;
use super::p1::OP_GEN;

pub const OP_REPARAM: &str = "surface::surf_of_revolution::p3::SurfOfRevolution::reparameterize";
pub const OP_TO_NURBS: &str =
    "surface::surf_of_revolution::p3::SurfOfRevolution::convert_uv_from_step_to_nurbs";
pub const OP_DROP: &str = "surface::surf_of_revolution::p3::SurfOfRevolution::drop_point_fast";
pub const OP_REBUILD: &str =
    "surface::surf_of_revolution::p3::SurfOfRevolution::rebuild_step_from_nurb_parameters";
pub const OP_XFORM: &str = "surface::surf_of_revolution::p3::SurfOfRevolution::transform";
pub const OP_READ: &str = "surface::surf_of_revolution::p3::SurfOfRevolution::read_from_db";
pub const OP_ISECT: &str =
    "surface::surf_of_revolution::p3::SurfOfRevolution::intersect_with_surf_of_revolution";

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// A curve named by the solutions of the generator solves: which generator (`0`, `1`;
/// `2`, `3` for the analytic replacements their caches make) and its natural
/// interval (the solvers' duplicate tests read it).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenHandle(pub u8, pub Extent1d);

impl SolutionObject for GenHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.1)
    }
}

/// An ASCII value read with `operator>>`; `None` (a failed sentry) is uninitialised
/// upstream.
pub fn ascii<T>(v: Option<T>) -> Result<T> {
    v.ok_or(SolidError::invalid_input(
        OP_READ,
        "unreadable ASCII value (uninitialised upstream)",
    ))
}
