// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p1::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p1::*;
use crate::methods::*;

use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::error::nurbs::BSplineFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_plane_intersect;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::polynomial::solve_quadratic;
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{min2, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::basis_basic::reparam;
use crate::nurbs::crv_basic::{ConicType, Curve};
use crate::nurbs::crv_common::{circ_arc_tol, quadratic_arc_min_arcs, Arc, DEFAULT_ANGLE_TOL};
use crate::nurbs::crv_nurb::{line_from_pt_and_vector, Projection};
use crate::nurbs::geom::Interval;
use crate::nurbs::iges::{iges_126_curve, Entity126};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, MatrixType, RealMatrix, NOW, NOZ};
use crate::nurbs::nurbs_crv::{
    allocate_nurb_curve, copy_nurb_curve, crv_derivs, crv_derivs_into, crv_eval, crv_remove_knots,
    extract_frame, fixup_curve_knots, fixup_knot_vector, get_knots, to_euclid, MAX_DERIV,
};

/// `SmCurve::EvaluateContinuity` of `this` at `this_param` against `other` at
/// `other_param`.
fn evaluate_continuity(
    k: &crate::kernel::Kernel,
    this: &BSplineCurve,
    this_param: f64,
    this_from_left: bool,
    other: &BSplineCurve,
    other_param: f64,
    other_from_left: bool,
    angle_tol: f64,
) -> Result<ContinuityType> {
    Ok(crate::curve::curve::p2::evaluate_continuity(
        k,
        this,
        this_param,
        this_from_left,
        other,
        other_param,
        other_from_left,
        angle_tol,
    )?
    .continuity)
}

/// `SmCurve::ApproximateLength` of `curve` over `interval` with `samples` samples.
fn approximate_length(
    k: &crate::kernel::Kernel,
    curve: &BSplineCurve,
    interval: &Extent1d,
    samples: usize,
) -> Result<f64> {
    Ok(crate::curve::curve::p2::approximate_length(k, curve, interval, samples, false)?.0)
}

/// `SmCurve::TessellateByBisection` of `curve` (through the [`crate::curve::curve::Curve`]
/// dispatch of its virtual queries, all B-spline overrides).
fn tessellate_by_bisection(
    k: &crate::kernel::Kernel,
    curve: &BSplineCurve,
    interval: &Extent1d,
    chord_height_tol: f64,
    angle_tol_deg: f64,
    max_length: f64,
) -> Result<Tessellation> {
    crate::curve::curve::Curve::from(curve.clone()).tessellate_by_bisection(
        k,
        interval,
        chord_height_tol,
        angle_tol_deg,
        max_length,
    )
}

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry8: Sized {
    fn calculate_continuities(
        &self,
        k: &crate::kernel::Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn tessellate(
        &self,
        k: &crate::kernel::Kernel,
        interval: &Extent1d,
        chord_height_tol: f64,
        angle_tol_deg: f64,
        min_segments: usize,
    ) -> Result<Tessellation>;
}

impl BSplineCurveInGeometry8 for BSplineCurve {
    /// The continuity at every unique knot (the ends are `SM_CT_DISCONTINUOUS`) and
    /// the lowest interior one (`SM_CT_CINFINITY` without interior knots)
    /// (`CalculateContinuities`; upstream default `angle_tol` is
    /// `SM_CONTINUITY_ANGLE`, 1 degree).
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB; those of `SmCurve::EvaluateContinuity`.
    fn calculate_continuities(
        &self,
        k: &crate::kernel::Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        if let Some(work) = k.context.proof_work() {
            let cost = (|| {
                let raw = u64::try_from(self.nurb.as_ref()?.knots().len()).ok()?;
                // Both unique-knot query vectors, then continuity slots and writes.
                raw.checked_mul(2)?
                    .checked_add(8)?
                    .checked_mul(48)?
                    .checked_add(48)
            })();
            if !work.charge(cost) {
                return Err(work.stopped(OP_CONT));
            }
        }
        let (knots, _) = self.knots(None)?;
        let knot_count = knots.len();
        if knot_count == 0 {
            return Err(invalid(OP_CONT, "no knots"));
        }

        // init output - 1 continuity for each knot, end continuity values discontinuous
        if let Some(work) = k.context.proof_work() {
            let cost = u64::try_from(knot_count)
                .ok()
                .and_then(|n| n.checked_mul(9)?.checked_add(24));
            if !work.charge(cost) {
                return Err(work.stopped(OP_CONT));
            }
        }
        let mut continuities = vec![ContinuityType::Discontinuous; knot_count];
        let mut min_continuity = ContinuityType::CInfinity;

        // for every internal knot
        for (i, &knot_val) in knots.iter().enumerate().take(knot_count - 1).skip(1) {
            crate::curve::curve::p3::charge_query_work(k, Some(512), OP_CONT)?;
            let c = evaluate_continuity(k, self, knot_val, true, self, knot_val, false, angle_tol)?;
            if let Some(slot) = continuities.get_mut(i) {
                *slot = c;
            }
            // save the minimum internal knot continuity
            if (c as i32) < (min_continuity as i32) {
                min_continuity = c;
            }
        }
        Ok((min_continuity, continuities))
    }

    /// Tessellates the curve over `interval` (`Tessellate`): bisection with the chord
    /// height and angle tolerances, and a maximum segment length of the approximate
    /// length over `min_segments` when `min_segments > 1`.
    ///
    /// # Errors
    ///
    /// Those of `SmCurve::TessellateByBisection`
    /// ([`crate::curve::curve::Curve::tessellate_by_bisection`]).
    fn tessellate(
        &self,
        k: &crate::kernel::Kernel,
        interval: &Extent1d,
        chord_height_tol: f64,
        angle_tol_deg: f64,
        min_segments: usize,
    ) -> Result<Tessellation> {
        // init MaxLength control parameter
        let max_length = if min_segments > 1 {
            approximate_length(k, self, interval, 5)? / (min_segments as f64)
        } else {
            0.0
        };

        // pass the call along
        tessellate_by_bisection(
            k,
            self,
            interval,
            chord_height_tol,
            angle_tol_deg,
            max_length,
        )
    }
}
