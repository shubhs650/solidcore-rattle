// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::conic::Conic;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::curve::{BaseCurveMethod, CurveFailure, FastDropBlock};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::resolve_object_zone_tol_3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::ObjectZoneTol;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ParameterDomains, Solution, SolutionObject, SolutionType};
use crate::geom::tol::SmallTopoType;
use crate::geom::tree::{AuxDataType, NodeData, Tree, TreeNode};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{acos, Point3, Vec3};
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::gamma;
use crate::topology::database_io::DatabaseReader;

// ---- type codes ---------------------------------------------------------------------

/// `CURV_BASE_TYPE` (`SmCurveTypes.h`).
pub const CURV_BASE_TYPE: i64 = 14000;

/// `SmCurve_TYPE` (`CURV_BASE_TYPE + 1`).
pub const TYPE: i64 = CURV_BASE_TYPE + 1;
/// `SmConic_TYPE`.
pub const CONIC_TYPE: i64 = CURV_BASE_TYPE + 20;
/// `SmHermiteCurve_TYPE`.
pub const HERMITE_CURVE_TYPE: i64 = CURV_BASE_TYPE + 34;

/// `SmCurve::IsKindOf`: `SmCurve_TYPE` or a base type of `SmCurve`.
#[must_use]
pub fn is_kind_of(t: i64) -> bool {
    t == TYPE || a_object::is_kind_of(t)
}
