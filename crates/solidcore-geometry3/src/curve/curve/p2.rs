// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;

use crate::curve::conic::Conic;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::hyperbola::Hyperbola;
use crate::curve::line::Line;
use crate::curve::parabola::Parabola;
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
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve::BSplineCurveForm;
use crate::nurbs::b_spline_curve::CanonicalData;
use crate::nurbs::b_spline_curve::Ends;
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_curve::NurbCircleParam;
use crate::nurbs::b_spline_curve::ProjectionType;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::gamma;
use crate::topology::database_io::DatabaseReader;
/// `SmLine_TYPE`.
pub const LINE_TYPE: i64 = CURV_BASE_TYPE + 10;
/// `SmParabola_TYPE`.
pub const PARABOLA_TYPE: i64 = CURV_BASE_TYPE + 23;
/// `SmHyperbola_TYPE`.
pub const HYPERBOLA_TYPE: i64 = CURV_BASE_TYPE + 24;
/// `SmBSplineCurve_TYPE`.
pub const BSPLINE_CURVE_TYPE: i64 = CURV_BASE_TYPE + 33;

/// Entry `i` of an evaluation, or `UNDEF` (an unwritten `SmVector3d`).
pub fn at(v: &[Vec3], i: usize) -> Vec3 {
    v.get(i).copied().unwrap_or(Vec3::UNDEF)
}
