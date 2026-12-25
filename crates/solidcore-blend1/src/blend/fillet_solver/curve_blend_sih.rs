// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::curve_blend_sih` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_intersector::HandlingAlgorithmType;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, SolverFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{EdgeId, EdgeuseId, FaceId};

pub const OP: &str =
    "blend::fillet_solver::curve_blend_sih::MakeCurveBlendSih::smooth_out_intersection";
pub const OP_RADIUS: &str = "blend::fillet_solver::curve_blend_sih::compute_fillet_radius";

/// The handle of a curve in this handler's global solves (upstream `this` and the
/// other curve): a curve with its natural interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolveCurve(Extent1d);

impl SolutionObject for SolveCurve {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// Upstream dereferences `NULL` here (see the module deviations).
pub fn undefined(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `SM_CAST_PTR(SmBSplineCurve, pCurve)`: the B-spline of a curve, `None` for any
/// other kind.
pub fn as_bspline(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        _ => None,
    }
}

/// `pCurve->Evaluate(dT, 1, TRUE, sPV)`: point and first derivative.
pub fn pv(values: &[Vec3]) -> Result<[Vec3; 2]> {
    match values {
        [p, d, ..] => Ok([*p, *d]),
        _ => Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "a curve evaluated with one derivative returned no first derivative: \
                      every curve evaluation returns the point and each derivative asked for",
            },
        )),
    }
}

/// The step from `prev_t` back along the previous rail and from `next_t` forward
/// along the next rail (`dStepDistance / |tangent|`), each halved towards the
/// interval end when it overshoots it; the intervals are then cut to the steps.
#[allow(clippy::too_many_arguments)]
pub fn step_back(
    step_distance: f64,
    prev_t: f64,
    prev_tangent: Vec3,
    next_t: f64,
    next_tangent: Vec3,
    prev_trim_ivl: &mut Extent1d,
    next_trim_ivl: &mut Extent1d,
) -> Result<()> {
    // step back param distance
    let mut tan_leng = prev_tangent.length();
    if is_zero(tan_leng) {
        return Err(SolidError::blend_solver(
            OP,
            SolverFailure::RailTangentZero { t: prev_t },
        ));
    }
    let mut prev_step = prev_t - step_distance / tan_leng;

    // If the step goes too far then step back 1/2 of distance to start of curve.
    if prev_step <= prev_trim_ivl.min() {
        prev_step = (prev_t + prev_trim_ivl.min()) / 2.0;
    }

    // step forward param distance
    tan_leng = next_tangent.length();
    if is_zero(tan_leng) {
        return Err(SolidError::blend_solver(
            OP,
            SolverFailure::RailTangentZero { t: next_t },
        ));
    }
    let mut next_step = next_t + step_distance / tan_leng;
    if next_step >= next_trim_ivl.max() {
        next_step = (next_t + next_trim_ivl.max()) / 2.0;
    }

    // adjust the Prev and Next curve intervals to the step back/forward points
    // (SetMinMax's status is ignored upstream)
    if prev_step < prev_trim_ivl.max() {
        let min = prev_trim_ivl.min();
        prev_trim_ivl.set_min_max(min, prev_step).ok();
    }
    if next_step > next_trim_ivl.min() {
        let max = next_trim_ivl.max();
        next_trim_ivl.set_min_max(next_step, max).ok();
    }
    Ok(())
}

/// `sHalfInterval.SetMinMax(sHalfInterval.Evaluate(0.5), sHalfInterval.GetMax())`.
pub fn half_interval(ivl: Extent1d) -> Extent1d {
    let mut half = ivl;
    half.set_min_max(half.evaluate(0.5), half.max()).ok();
    half
}

/// The blend from the end of `prev` (at `prev_t`) to the start of `next` (at
/// `next_t`): `FairBlendCurveDerivatives` on the two ends, then
/// `CreateInterpolatingCurve(SM_CP_UNIFORM, dim, 3, .., TRUE)` and `InsertKnots`
/// of the nine interior knots `0.1 .. 0.9` (its status returned, as the fork does;
/// upstream ignores it, WR-661).
pub fn blend_curve(
    dim: u64,
    prev: &BSplineCurve,
    prev_t: f64,
    next: &BSplineCurve,
    next_t: f64,
    new_knots: &[f64],
) -> Result<BSplineCurve> {
    let mut points: Vec<Point3> = Vec::new();
    let mut vectors: Vec<Vec3> = Vec::new();

    // add Prev trimmed end point and 1stderiv
    let [p, d] = pv(&prev.evaluate(prev_t, 1, true, false)?)?;
    points.push(p);
    vectors.push(d);

    // add Next trimmed start point and 1stDeriv
    let [p, d] = pv(&next.evaluate(next_t, 1, true, false)?)?;
    points.push(p);
    vectors.push(d);

    // adjust 1stDeriv mags to optimize curvature distribution of upcoming curve
    BSplineCurve::fair_blend_curve_derivatives(&points, &mut vectors, None, false)?;

    // create blend piece as a BSpline Curve from PrevEndPoint to NextStartPoint
    let mut blend = BSplineCurve::create_interpolating_curve(
        ParamMethod::Uniform,
        dim,
        3,
        &points,
        &vectors,
        None,
        true,
    )?;
    // (status ignored upstream; fork 66b02de passes it on, SER)
    blend.insert_knots(new_knots)?;
    Ok(blend)
}

/// `pTarget->SetFromGwNurb(0, pSource->GetOrCreateGwNurbPointer())` (status ignored
/// upstream; returned here, as the fork does, WR-661).
pub fn set_from_nurb_of(target: &mut BSplineCurve, source: &mut BSplineCurve) -> Result<()> {
    let nurb = source.get_or_create_gw_nurb()?.clone();
    // fork 66b02de passes this on (SER)
    target.set_from_gw_nurb(Some(&nurb))
}

/// The object a curve of `sNewCurves` is upstream.
#[derive(Debug, Clone, Copy)]
pub enum Slot {
    /// The geometry's centre line.
    Center,
    /// Rail `.0`'s mate edge use UV trim curve.
    Uv(usize, EdgeuseId),
    /// Rail `.0`'s 3D curve.
    Rail(usize, EdgeId),
}

/// Writes `curve` into the curve object of `slot`, which keeps its owner as the
/// upstream object edited in place does (a new `Curve` has none).
pub fn store_in_place(slot: &mut Option<Curve>, curve: &BSplineCurve) {
    let edited = Curve::from(curve.clone());
    match slot {
        Some(c) => c.assign_edited(edited),
        None => *slot = Some(edited),
    }
}
