// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p4` has in this crate, besides all that the crates below have under this name.


use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError, SM_ERR};
use crate::geom::assert_array::labels::{EDGE_TYPE, FACE_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, line_coplanar_circle_intersect_distinct,
    line_point_distance, vec_lin_comb_two_vectors, CircleCircle,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{compute_jacobian, EvalNFunctions};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{
    ObjectKind, OperandObject, Solution, SolutionArray, SolutionEnd, SolutionObject, MAX_TREES,
};
use crate::geom::vector3d::{asin, sqrt as sm_sqrt};
use crate::math::det;
use crate::math::{
    Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI,
    UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface_point_solve::p3::{BoundedPointSolve, EmptyAnswer};
use super::p1::evaluate_normal_section;
use super::p2::convert_to_parameter_delta;
use super::p2::evaluate_geometric;
use super::p2::LocalSurfaceType;
use super::p2::TsectCurveType;

pub const OP_CS_INTERSECT: &str = "surface::surface::p4::CsIntersectEnfo::evaluate";
pub const OP_CS_NORMALIZE: &str = "surface::surface::p4::CsNormalizeEnfo::evaluate";
pub const OP_SSP_INTERSECT: &str = "surface::surface::p4::SspIntersectEnfo::evaluate";
pub const OP_SSI_NORMALIZE: &str = "surface::surface::p4::SsiNormalizeEnfo::evaluate";
pub const OP_SS_NORMALIZE: &str = "surface::surface::p4::SsNormalizeEnfo::evaluate";
pub const OP_EVAL_NORMAL: &str = "surface::surface::p4::SurfaceEval::eval_normal";
pub const OP_CLASSIFY: &str = "surface::surface::p4::classify_curve_surface_xsect_point";
pub const OP_LINE_ON_SURF: &str = "surface::surface::p4::Surface::create_line_on_surf";

/// Entry `i` of an evaluation result.
pub fn nth(v: &[Vec3], i: usize, op: &'static str) -> Result<Vec3> {
    v.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "evaluation result too short"))
}

/// The `x` and `f` slices must hold `n` entries.
pub fn check_len(x: &[f64], f: &[f64], n: usize, op: &'static str) -> Result<()> {
    if x.len() == n && f.len() == n {
        Ok(())
    } else {
        Err(SolidError::invalid_input(
            op,
            "parameter or function array has the wrong length",
        ))
    }
}

/// Writes `values` into the leading entries of `f`.
pub fn set_all(f: &mut [f64], values: &[f64]) {
    for (slot, value) in f.iter_mut().zip(values) {
        *slot = *value;
    }
}

/// Why a test point is not on a surface normal ([`PointOnNormal::reason`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NormalTestReason {
    /// `SM_ERR_OUTSIDE_OF_DOMAIN`: the UV point is outside the domain, or on its
    /// boundary with the drop vector heading out of it.
    OutsideOfDomain,
    /// `SM_ERR_BAD_SURFACE_POINT`: the surface evaluation failed.
    BadSurfacePoint,
    /// `SM_ERR_NOT_WITHIN_TOLERANCE`: the test ran and the point is not on the normal.
    NotWithinTolerance,
    /// `SM_ERR_UNKNOWN`: the test ran and the point is on the normal.
    Unknown,
}

/// The result of [`is_point_on_normal`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointOnNormal {
    /// `rbFromLeftU`: the surface was evaluated from the left in `u`.
    pub from_left_u: bool,
    /// `rbFromLeftV`: the surface was evaluated from the left in `v`.
    pub from_left_v: bool,
    /// `rbGoodPoint`: the test point is within tolerance of the surface normal line.
    pub good_point: bool,
    /// `reReasonIsBad`.
    pub reason: NormalTestReason,
    /// `rdDropToSurf`: the distance to the surface for a good point, else `0`.
    pub drop_to_surf: f64,
    /// `rdApproxDev`: the deviation of the point from the normal line (`0` when the
    /// surface could not be evaluated, where upstream leaves it unset).
    pub approx_dev: f64,
}

/// The result of [`Surface::is_on_seam`].
#[derive(Debug, Clone, PartialEq)]
pub struct SeamInfo {
    /// The return value: the point is on a seam.
    pub on_seam: bool,
    /// `eOptSeamDir`: the direction of the seam picked by the point (`U`, `V`, `Both`
    /// or `Neither`).
    pub seam_dir: SurfParamType,
    /// `pOptCrossSeamUVs`: the UV points that map to the same 3d point.
    pub cross_seam_uvs: Vec<Point2>,
}

/// The requested output contract, independent of geometry selection policy.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum PointSolveOutput {
    Solutions,
    CertifiedOmissions,
}

/// The result of [`classify_curve_surface_xsect_point`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct XsectClassification {
    /// `rbFoundGuess`: a nearby second intersection was found (only for
    /// [`TsectCurveType::NearTangent`], inside one of the domains).
    pub found_guess: bool,
    /// `rNewUVGuess`: the surface guess point (meaningful with `found_guess`).
    pub new_uv_guess: Point2,
    /// `rdNewTGuess`: the curve guess point (meaningful with `found_guess`).
    pub new_t_guess: f64,
    /// `rePointType`: touching, crossing, tangent, coincident or near tangent.
    pub point_type: TsectCurveType,
}

/// `smos_Sgn`: `+1` for positive or zero values, else `-1`.
pub fn sgn(a: f64) -> f64 {
    if a >= 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// The line parameter of the intersection farther from the line point, from the one or
/// two line/circle intersection parameters.
pub fn farther_line_param(params: &[f64]) -> f64 {
    let a = params.first().copied().unwrap_or(0.0);
    let b = params.get(1).copied().unwrap_or(0.0);
    if b.abs() > a.abs() {
        b
    } else {
        a
    }
}

/// A solution handle naming nothing: the solutions of a global point solve only use
/// their parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoObject;

impl SolutionObject for NoObject {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Surface
    }
}
