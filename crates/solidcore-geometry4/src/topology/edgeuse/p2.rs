// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::AttributeStore;
use crate::geom::context::Context;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::SolutionEnd;
use crate::geom::tol::zone_reach_3d;
use crate::math::det;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::DropCurveFail;
use crate::topology::edgeuse::p3::BinormalOptions;
use crate::topology::topology as topo;
use crate::topology::EdgeuseId;
use crate::topology::ObjectHandle;

pub const OP: &str = "topology::edgeuse::p2";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- unported callees -------------------------------------------------------------------

/// The outputs of `SmEdgeuse::EvaluateBinormal` / `EvaluateBinormalStepOff`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BinormalEval {
    /// `rBinormalPoint`: the 3D point (on the edge, or the step-off point).
    pub point: Point3,
    /// `rBinormal`: the binormal (unit at the edge; `normal × tangent` at a step-off
    /// point).
    pub binormal: Vec3,
    /// `pOptEdgeuseTangent`: the (non-unit) edge use tangent.
    pub tangent: Vec3,
    /// `pOptEdgeuseFaceNormal` / `pOptFaceuseNormal`: the face use normal.
    pub face_normal: Vec3,
    /// `pOptUVParameter` / `pOptStepOffUV`: the surface parameters of the point.
    pub uv: Point2,
}

/// The outputs of [`check_and_set_uv_trim_curve`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CheckAndSetUvTrimCurve {
    /// `rdMaxDistToSurf`: the distance between the edge curve and the UV curve on
    /// the surface, set only when the curve was good enough.
    pub max_dist_to_surf: Option<f64>,
    /// `rbTrimReplaced`: the curve is now the edge use's UV trim curve.
    pub trim_replaced: bool,
}
