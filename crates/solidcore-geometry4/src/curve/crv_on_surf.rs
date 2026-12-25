// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::crv_on_surf` has in this crate, besides all that the crates below have under this name.


use std::sync::{Mutex, MutexGuard, PoisonError};

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::is_kind_of as curve_is_kind_of;
use crate::curve::curve::p2::knots_ignoring_status;
use crate::curve::curve::p2::KnotsWithStatus;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::p6::CurveHandle;
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::line::Line;
use crate::curve::tangent_field::TangentFieldMembers;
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
use crate::math::{BIG_DOUBLE, EFF_ZERO, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::topology::database_io::{DatabaseReader, FileType};

pub const OP: &str = "curve::crv_on_surf::CrvOnSurf";
pub const OP_EVAL: &str = "curve::crv_on_surf::CrvOnSurf::evaluate";
pub const OP_KNOTS: &str = "curve::crv_on_surf::CrvOnSurf::knots";
pub const OP_CONTS: &str = "curve::crv_on_surf::CrvOnSurf::calculate_continuities";
pub const OP_APPROX: &str = "curve::crv_on_surf::CrvOnSurf::get_or_create_bs_approx";
pub const OP_READ: &str = "curve::crv_on_surf::CrvOnSurf::read_from_db";

/// `MAX_DERIVS` of `Evaluate`: the surface lifts go up to third derivatives.
pub const MAX_DERIVS: usize = 3;

/// Requested output bound shared with all allocating curve evaluators.
/// Unlike a fallible reserve alone, this also bounds successful zero-filling work.
pub const MAX_REQUESTED_DERIVS: usize = crate::curve::MAX_EVAL_DERIVS;

/// `SM_APPROX_TOL_3D` (`SM_ZONE_TOL_3D / 2`): the default approximation tolerance of
/// `GetOrCreateBSApproxPointer`.
pub const APPROX_TOL_3D: f64 = 1.0e-5 / 2.0;

/// `SM_CONTINUITY_ANGLE` (degrees): the default angle of `CalculateContinuities`.
pub const CONTINUITY_ANGLE: f64 = 0.5;

/// `smsurf_LiftSecondDerivative(Cs, Css, DU, DV, DUU, DUV, DVV)`: the second
/// derivative of `S(C(s))`.
pub fn lift_second_derivative(cs: Vec3, css: Vec3, du: Vec3, dv: Vec3, d2: [Vec3; 3]) -> Vec3 {
    let [duu, duv, dvv] = d2;
    crate::surface::surface::p2::lift_second_derivative(cs, css, du, dv, duu, duv, dvv)
}

/// `smsurf_LiftThirdDerivative(Cs, Css, Csss, Su, Sv, Suu, Suv, Svv, Suuu, Suuv, Suvv,
/// Svvv)`: the third derivative of `S(C(s))`.
pub fn lift_third_derivative(c: [Vec3; 3], d1: [Vec3; 2], d2: [Vec3; 3], d3: [Vec3; 4]) -> Vec3 {
    let [cs, css, csss] = c;
    let [su, sv] = d1;
    let [suu, suv, svv] = d2;
    let [suuu, suuv, suvv, svvv] = d3;
    crate::surface::surface::p2::lift_third_derivative(
        cs, css, csss, su, sv, suu, suv, svv, suuu, suuv, suvv, svvv,
    )
}

/// The span side of a `bFromLeft` flag.
pub const fn side(from_left: bool) -> Side {
    if from_left {
        Side::Left
    } else {
        Side::Right
    }
}

// ---- results ------------------------------------------------------------------------

/// Result of [`CrvOnSurf::surface_curve_max_distance_between`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceCurveGap {
    /// `rdMaxDistFound`: the largest distance seen along the surface normal.
    pub max_dist: f64,
    /// `rdMaxDevFound`: the largest lateral deviation seen.
    pub max_dev: f64,
    /// `pOptCurveTDist`: this curve's parameter of `max_dist`.
    pub curve_t_dist: f64,
    /// `pOptOtherTDist`: the other curve's parameter of `max_dist`.
    pub other_t_dist: f64,
    /// `pOptCurveTDev`: this curve's parameter of `max_dev`.
    pub curve_t_dev: f64,
    /// `pOptOtherTDev`: the other curve's parameter of `max_dev`.
    pub other_t_dev: f64,
}

/// Result of `sm_EvalDistAndDev`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DistAndDev {
    /// `rbSuccess`.
    pub success: bool,
    /// `rdOtherParam`.
    pub other_param: f64,
    /// `rdDist`.
    pub dist: f64,
    /// `rdDev`.
    pub dev: f64,
}

/// What [`CrvOnSurf::evaluate_surface_normal`] returns (`aUV`, `rSurfaceNormal`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceNormalEval {
    /// `aUV[0]`: the UV point.
    pub uv: Point2,
    /// `aUV[1]`: the UV tangent (exact).
    pub uv_tangent: Point2,
    /// The surface normal.
    pub normal: Vec3,
}

// ---- the curve ----------------------------------------------------------------------

/// The two fields written by upstream's const `GetKnots`. No borrow of this
/// value is held while calling geometry or a solver (which can query knots again).
#[derive(Debug, Clone)]
pub struct BreakCache {
    pub need_breaks: bool,
    pub breaks: Vec<f64>,
}

/// The approximation fields written by upstream's const callers of
/// `GetOrCreateBSApproxCurve` (`DropPoint`, `CalculateBoundingBox`). As for
/// [`BreakCache`], no borrow of this value is held while calling geometry.
#[derive(Debug)]
pub struct ApproxCache {
    /// `m_pBSApproxCurve`: cached B-spline approximation of the 3D curve.
    pub bs_approx: Option<Box<BSplineCurve>>,
    /// `m_dMaxGap3d`: the approximation's largest sampled deviation.
    pub max_gap_3d: f64,
    /// `m_bParametrizationMatches`: the approximation matches the parameterisation.
    pub parametrization_matches: bool,
}

impl ApproxCache {
    /// An exact copy (the approximation's NURBS data kept as is).
    pub fn clone_exact(&self) -> Self {
        Self {
            bs_approx: self.bs_approx.as_deref().map(|c| Box::new(c.clone_exact())),
            max_gap_3d: self.max_gap_3d,
            parametrization_matches: self.parametrization_matches,
        }
    }
}
