// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p3::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p3::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p3::*;
use crate::methods::*;

use crate::curve::curve::p2::{
    proj_signed_angle, property_angle, unitize_tangent, Curve, CurveEvaluate, CurveKind,
    CurvePropertyGs, CurvePropertyType,
};
use crate::curve::curve::p4::{
    fix_chain_curves_list, proj_dist, CcIntersectEnfo, CcTangentIntEnfo, ChainedCurves,
    FindCcNormalEnfo, FindPcExtremaEfo,
};
use crate::curve::curve::p5::{find_additional_cp_guess, is_periodic, local_property_analysis};
use crate::curve::projected_curve::{OwnsCurve, ProjectedCurve};
use crate::error::curve::{CurveFailure, PointSolveOption};
use crate::error::{ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{Branch, GlobalSolve, SolverOperation};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d, TerminationReason};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{Solution, SolutionEnd, SolutionObject, SolutionType, SortKey};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::tree::NodeData;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{ControlPointForm, ProjectionType};

/// `EvaluatePoint` whose status upstream ignores, or `None` when the point cannot be
/// evaluated (the fork's curve-list helpers then skip the gap, tangency-labs/smlib
/// 8311f8e); [`SolidError::Unported`] is propagated.
fn point_or_none<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    t: f64,
) -> Result<Option<Point3>> {
    ignored(curve.evaluate_point(k, t))
}

// ---- ComputeCrvsNormal ------------------------------------------------------------------

/// The unit normal of a (planar) sequence of curves (`SmCurve::ComputeCrvsNormal`):
/// the sampled polygon's area vector, from 5 chords per curve (1 for a two-point
/// curve). It follows a concave planar loop's winding, and an open chain is closed by
/// its chord (WR-587; the fork's be45e8d). Upstream sums the turns between
/// consecutive chords instead, which a reflex corner can reverse. An open chain whose
/// chord-closed area has no certain direction (it can cancel exactly) but which
/// certainly spans a plane answers that plane's normal (`area_normal_into` gives the
/// rules and their derived bounds).
///
/// # Errors
///
/// `SM_ERR` for a single linear curve; those of the control point counts and the
/// point evaluations; `InvalidInput` (`SM_ERR_INVALID_INPUT`) for a zero area or one
/// within its rounding of zero (a closed loop enclosing no area, or samples that do not
/// certainly span a plane) or a sample that is not finite, as the fork's `SER`s return
/// them.
pub fn compute_crvs_normal(k: &Kernel, curves: &[Curve]) -> Result<Vec3> {
    let mut normal = Vec3::ZERO;
    crvs_normal_into(k, curves, &mut normal)?;
    Ok(normal)
}

/// [`compute_crvs_normal`] with the normal upstream's `crCrvsNormal` holds when the call
/// returns, and its status (`None` for `SM_SUCCESS`): the zero vector it is set to first,
/// the partial sum when a point evaluation fails, and `(0, 0, 1)` when the final
/// `Unitize` fails, which writes it before returning `SM_ERR_INVALID_INPUT`. For the
/// callers that read the normal whatever the status, as upstream's do.
///
/// # Errors
///
/// [`SolidError::Unported`] and [`SolidError::Cancelled`], which always propagate.
pub fn compute_crvs_normal_written(
    k: &Kernel,
    curves: &[Curve],
) -> Result<(Vec3, Option<SolidError>)> {
    let mut normal = Vec3::ZERO;
    match crvs_normal_into(k, curves, &mut normal) {
        Ok(()) => Ok((normal, None)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(e) => Ok((normal, Some(e))),
    }
}

/// Twice the sampled polygon's oriented area, summed as a fan from its first
/// point (the closing chord contributes zero to that fan), then unitized (the fork's
/// be45e8d: `SER(EvaluatePoint)` and `SER(Unitize)`, so a failed evaluation or a zero
/// area is the call's status), written into `normal` as upstream writes
/// `crCrvsNormal`.
fn crvs_normal_into(k: &Kernel, curves: &[Curve], normal: &mut Vec3) -> Result<()> {
    area_normal_into(k, curves, normal)
}

/// [`crvs_normal_into`]'s computation.
///
/// The fan sum `A` is within `E` of the exact fan area vector of the samples, the
/// smaller of two rigorous bounds over its `N` terms `a x b` of rounded differences:
/// `(N + 8) u S` (`S` the sum of `|a| |b|`: each term is within
/// `sqrt 2 gamma_4 |a| |b| < 6 u |a| |b|` of its exact value, and summing `N` vectors adds
/// at most `gamma_(N-1)` of the sum of their lengths), and `(N + 8) u |M|` (`M` the
/// vector of the componentwise sums of `|a_j b_l| + |a_l b_j|`: component `i` of a term is
/// within `gamma_4` of its `M` share, and its sum within `gamma_(N-1)` of `M_i`), which is
/// far the smaller for nearly parallel fan vectors (a long thin loop, or samples far
/// along one axis). The factor 1.01 covers the rounding of `S`, `M` and the `gamma`s.
/// Samples whose sums overflow are first scaled by a power of two (exact) to a largest
/// coordinate in `[0.5, 1)`; the tests against `SM_EFF_ZERO` stay on the unscaled
/// lengths. The answer:
/// 1. `A`'s direction when it unitizes (`|A| >= SM_EFF_ZERO`) and that direction is
///    certain to the kernel's angular zero ([`direction_is_certain`]);
/// 2. else, for an open chain that certainly spans a plane and lies in it, that plane's
///    normal ([`open_chain_plane_normal`]), on the side of `A` when `A`'s component along
///    it is certainly not zero (`|A . n| > E`), else on the side of the chain's turns;
/// 3. else a refusal when `A` has no direction at all (`|A| <= E`: zero is within its
///    rounding, as for collinear samples placed far out) or does not unitize;
/// 4. else `A`'s direction (upstream's `Unitize`), the best the samples give: within
///    `2 E / (|A| - E)` of the exact one.
fn area_normal_into(k: &Kernel, curves: &[Curve], normal: &mut Vec3) -> Result<()> {
    *normal = Vec3::ZERO;
    let mut samples: Vec<Point3> = Vec::new();
    for curve in curves {
        let domain = curve.natural_interval();
        if curve.is_linear(k, EFF_ZERO, false)?.linear && curves.len() == 1 {
            return Err(SolidError::curve(
                OP_NORMAL,
                CurveFailure::SingleLinearCurve,
            ));
        }
        let count = if curve.number_control_points()? == 2 {
            1_u32
        } else {
            5_u32
        };
        for j in 0..=count {
            let point =
                curve.evaluate_point(k, domain.evaluate(f64::from(j) / f64::from(count)))?;
            // a sample that is not finite has no normal (`Unitize` would pass a NaN on)
            if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
                *normal = Vec3::Z;
                return Err(SolidError::invalid_input(
                    OP_NORMAL,
                    "loop normal of a curve with a point that is not finite",
                ));
            }
            samples.push(point);
        }
    }
    // an open chain: its end is not its start (decided before any scaling)
    let open = match (samples.first(), samples.last()) {
        (Some(first), Some(last)) => !first.approx_eq(*last),
        _ => false,
    };
    let (mut area_vector, mut error) = fan_area(&samples);
    let mut area = norm(area_vector);
    // the power of two the samples are scaled by: `1 / scale^2` takes a scaled area back
    let mut scale = 1.0;
    if !(area.is_finite() && error.is_finite()) {
        // samples so large that the sums overflow: the same samples scaled by a power of
        // two (exact while no coordinate falls below 2^-1022) to a largest coordinate in
        // [0.5, 1) have the same normal and certainty
        let mut largest = samples
            .iter()
            .map(|p| p.max_dimension())
            .fold(0.0_f64, f64::max);
        while largest >= 1.0 {
            largest *= 0.5;
            scale *= 0.5;
        }
        for p in &mut samples {
            *p *= scale;
        }
        (area_vector, error) = fan_area(&samples);
        area = norm(area_vector);
        if !(area.is_finite() && error.is_finite()) {
            *normal = Vec3::Z;
            return Err(SolidError::invalid_input(
                OP_NORMAL,
                "loop normal of samples too large for their area vector",
            ));
        }
    }
    // the samples' own area reaches SM_EFF_ZERO (an overflow to infinity does)
    let unitizes = area / scale / scale >= EFF_ZERO;
    let direction = |normal: &mut Vec3, a: Vec3| -> Result<()> {
        // (a vector whose squared length overflows unitizes to zero: it takes the scaled way)
        if scale == 1.0 && a.length().is_finite() {
            // SER(crCrvsNormal.Unitize()): SM_ERR_INVALID_INPUT for an area below SM_EFF_ZERO
            *normal = a;
            return unitize_written(normal, |_| {
                SolidError::invalid_input(OP_NORMAL, "zero area loop normal")
            });
        }
        match a.length_and_unit() {
            Some((_, unit)) if unitizes => {
                *normal = unit;
                Ok(())
            }
            _ => {
                *normal = Vec3::Z;
                Err(SolidError::invalid_input(
                    OP_NORMAL,
                    "zero area loop normal",
                ))
            }
        }
    };
    if unitizes && direction_is_certain(area, error) {
        return direction(normal, area_vector);
    }
    if open {
        if let Some(plane) = open_chain_plane_normal(&samples, scale, area_vector, error) {
            *normal = plane;
            return Ok(());
        }
    }
    if unitizes && area <= error {
        *normal = Vec3::Z;
        return Err(SolidError::invalid_input(
            OP_NORMAL,
            "loop normal of samples whose area vector is within its rounding of zero",
        ));
    }
    direction(normal, area_vector)
}

/// Chains `curves` head to tail ([`fix_chain_curves_list`] with `tol`, deleting
/// duplicates) and closes every gap between consecutive curves of a chain, and
/// between the end and the start of a chain, that is larger than `SM_EFF_ZERO` but
/// smaller than `tol`, by moving the end point of the earlier curve onto the start
/// of the next (`SmCurve::CrvsFixGaps`).
///
/// # Errors
///
/// Those of [`fix_chain_curves_list`] and the control point counts; `InvalidInput`
/// when an end point to move belongs to a curve that is not a B-spline;
/// [`SolidError::Unported`] from the evaluations.
pub fn crvs_fix_gaps(k: &Kernel, curves: Vec<Curve>, tol: f64) -> Result<FixedGaps> {
    let mut fixed: u64 = 0;

    // head-tail them into chains - remove duplicate curves
    let mut chained = fix_chain_curves_list(k, curves.into_iter().map(Some).collect(), tol, true)?;
    let mut chain_start = chained.chain_starts.clone();
    chain_start.push(chained.curves.len());

    let missing = || SolidError::invalid_input(OP_GAPS, "chain index out of range");

    // between each curve within chain
    for j in 1..chain_start.len() {
        let low = *chain_start.get(j - 1).ok_or_else(missing)?;
        let hi = chain_start.get(j).ok_or_else(missing)?.wrapping_sub(1);
        if hi.wrapping_sub(low) < 1 {
            continue;
        }

        // every segment in the current chain
        for join_index in low..hi {
            let crv0 = chained.curves.get(join_index).ok_or_else(missing)?;
            let crv1 = chained.curves.get(join_index + 1).ok_or_else(missing)?;
            let domain0 = crv0.natural_interval();
            let domain1 = crv1.natural_interval();

            // start and end point between curves within loop/chain (as the fork, a gap
            // that cannot be measured is not closed, tangency-labs/smlib 8311f8e)
            let Some(end_pt) = point_or_none(k, crv0, domain0.max())? else {
                continue;
            };
            let Some(start_pt) = point_or_none(k, crv1, domain1.min())? else {
                continue;
            };

            // gap between current segments
            let gap = start_pt.distance(end_pt);

            // when gap is not zero but smaller than dTol
            if gap > EFF_ZERO && gap < tol {
                // set the end point to the start of the next curve
                let crv0 = chained.curves.get_mut(join_index).ok_or_else(missing)?;
                if !move_end_point(crv0, start_pt)? {
                    continue;
                }
                fixed += 1;
            }
        } // end iter every segment in the current chain
    } // end iter every distinct chain

    // check loop end to start gap and close if gap is small
    for j in 1..chain_start.len() {
        let low = *chain_start.get(j - 1).ok_or_else(missing)?;
        let hi = chain_start.get(j).ok_or_else(missing)?.wrapping_sub(1);
        let crv0 = chained.curves.get(low).ok_or_else(missing)?;
        let crv1 = chained.curves.get(hi).ok_or_else(missing)?;
        let domain0 = crv0.natural_interval();
        let domain1 = crv1.natural_interval();

        // start and end points of 'loop' for each chain
        let Some(start_pt) = point_or_none(k, crv0, domain0.min())? else {
            continue;
        };
        let Some(end_pt) = point_or_none(k, crv1, domain1.max())? else {
            continue;
        };

        // end to start gap for current chain
        let gap = start_pt.distance(end_pt);

        // when gap is small yet larger than zero
        if gap > EFF_ZERO && gap < tol {
            // Chain j-1 is closed
            // just as a check, replace end point with start point
            let crv1 = chained.curves.get_mut(hi).ok_or_else(missing)?;
            if !move_end_point(crv1, start_pt)? {
                continue;
            }
            fixed += 1;
        }
    } // end iter every distinct chain looking for closed curves

    // all done
    Ok(FixedGaps { fixed, chained })
}

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part4: Sized {
    fn find_parameter_at_arc_length(
        &self,
        k: &Kernel,
        start_param: f64,
        arc_length: f64,
    ) -> Result<ArcLengthParameter>;
    fn find_parameter_at_arc_length_with_zone_tol(
        &self,
        k: &Kernel,
        start_param: f64,
        arc_length: f64,
        owner_zone_tol_3d: Option<f64>,
    ) -> Result<ArcLengthParameter>;
    fn find_parameter_at_arc_length_within(
        &self,
        k: &Kernel,
        start_param: f64,
        arc_length: f64,
        accuracy: f64,
    ) -> Result<(ArcLengthParameter, f64)>;
}

impl CurveInGeometry9Part4 for Curve {
    /// The parameter `arc_length` (negative: backwards) along the curve from
    /// `start_param` (`SmCurve::FindParameterAtArcLength`): whole knot spans are
    /// skipped by their lengths, then Newton's method on the arc length within the
    /// last span (damped when oscillating, at most 100 iterations) finds the
    /// parameter to about `0.01 * (|arc_length| + 1) * SM_EFF_ZERO_SQRT`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a start parameter more than `SM_EFF_ZERO` (relative) outside
    /// the knots, or below the first knot when stepping backwards (an out of bounds
    /// read upstream), or a curve without knots; those of the lengths and
    /// evaluations of the Newton iteration ([`Curve::length`]: an edge's curve borrowed
    /// from its record is [`SolidError::Unported`], use
    /// [`crate::topology::edge::evaluation_curve`]).
    ///
    /// The length caches are built at the tolerance of the curve's edge when one is
    /// recorded on the curve ([`Curve::owner_zone_tol_3d`]), as upstream reads it
    /// through the owner.
    fn find_parameter_at_arc_length(
        &self,
        k: &Kernel,
        start_param: f64,
        arc_length: f64,
    ) -> Result<ArcLengthParameter> {
        self.find_parameter_at_arc_length_with_zone_tol(
            k,
            start_param,
            arc_length,
            self.owner_zone_tol_3d(),
        )
    }

    /// Finds an arc-length parameter using the owning edge's resolved zone
    /// tolerance for each temporary length cache.
    fn find_parameter_at_arc_length_with_zone_tol(
        &self,
        k: &Kernel,
        start_param: f64,
        arc_length: f64,
        owner_zone_tol_3d: Option<f64>,
    ) -> Result<ArcLengthParameter> {
        let mut out = ArcLengthParameter {
            end_param: 0.0,
            past_end: false,
            converged: true,
        };
        let mut start_param = start_param;
        let mut arc_length = arc_length;

        let orig_ivl = self.natural_interval();
        let param_tol = (orig_ivl.length() + 1.0) * EFF_ZERO;

        // Set up the tolerance to produce about 6 decimal places of accuracy.
        let mut tol = (arc_length.abs() + 1.0) * EFF_ZERO_SQRT;

        // Why only 6?  Partly because Length() complains.  So make it tighter, but
        // not enough to get complaints from Length().
        tol *= 0.01;

        // This will be the absolute value of the required arc length.
        // It will decrease as we cover whole spans.
        let mut abs_len_needed = arc_length;
        let mut increasing = true;
        if arc_length < 0.0 {
            increasing = false;
            abs_len_needed = -arc_length;
        }

        // First, find the span containing dStartParam. (As the fork, the statuses of
        // the knots, intervals and span lengths are passed on, tangency-labs/smlib
        // 8311f8e.)
        let with_status = self.knots_with_status(k, None)?;
        with_status.status?;
        let knots = with_status.knots;
        let num_knots = knots.len() as i64;
        let knot = |i: i64| -> Result<f64> {
            usize::try_from(i)
                .ok()
                .and_then(|i| knots.get(i))
                .copied()
                .ok_or(SolidError::invalid_input(OP_ARC, "knot index out of range"))
        };

        // Ruling this out will make later checks easier:
        if start_param < knot(0)? - param_tol || start_param > knot(num_knots - 1)? + param_tol {
            return Err(SolidError::invalid_input(
                OP_ARC,
                "start parameter outside the curve",
            ));
        }

        let mut ik: i64;

        // Callers usually start at one end or the other:
        if increasing && start_param <= knot(0)? {
            ik = 0;
        } else if !increasing && start_param >= knot(num_knots - 1)? {
            ik = num_knots - 2;
        } else {
            ik = 0;
            while knot(ik)? <= start_param && ik < num_knots - 1 {
                ik += 1;
            }
            ik -= 1;
        }

        // Move down spans until the length to dStartParam is within the span
        let span_step: i64 = if increasing { 1 } else { -1 };
        let mut interval = Extent1d::new();
        if increasing {
            set_min_max(&mut interval, start_param, knot(ik + 1)?)?;
        } else {
            set_min_max(&mut interval, knot(ik)?, start_param)?;
        }

        let mut span_len = self.length_with_zone_tol(k, &interval, tol, owner_zone_tol_3d)?;

        while span_len <= abs_len_needed {
            abs_len_needed -= span_len;

            // Check for serendipity
            if abs_len_needed < tol {
                out.end_param = if increasing { knot(ik + 1)? } else { knot(ik)? };
                return Ok(out);
            }

            ik += span_step; // move up or down to the next span

            if ik >= num_knots - 1 || ik < 0 {
                // We've fallen off the end of the curve without reaching len.
                // Return a good status, just a warning if asked for.
                out.end_param = if increasing {
                    knot(num_knots - 1)?
                } else {
                    knot(0)?
                };
                out.past_end = true;
                return Ok(out);
            }

            set_min_max(&mut interval, knot(ik)?, knot(ik + 1)?)?;
            span_len = self.length_with_zone_tol(k, &interval, tol, owner_zone_tol_3d)?;

            // Reset dStartParam to the 'beginning' of the span:
            // bottom if increasing, top otherwise.
            start_param = if increasing { knot(ik)? } else { knot(ik + 1)? };
        }

        // How much remaining, within this span:
        arc_length = if increasing {
            abs_len_needed
        } else {
            -abs_len_needed
        };

        // Prorate the current interval to get a guess for dCurrT.
        let frac = interval.length() * (arc_length / span_len);
        let mut curr_t = start_param + frac;

        // and set dCurrLen according to dCurrT
        if increasing {
            set_min_max(&mut interval, start_param, curr_t)?;
        } else {
            set_min_max(&mut interval, curr_t, start_param)?;
        }
        let mut curr_len = self.length_with_zone_tol(k, &interval, tol, owner_zone_tol_3d)?;
        if !increasing {
            curr_len = -curr_len;
        }

        let mut prev_delta = BIG_DOUBLE;
        let mut off_end_count: u64 = 0;
        let max_iter: u64 = 100; // (really high, for a Newton iteration)

        for iter in 0..max_iter {
            // Newton step: function value to be zeroed is the difference between
            // the arc length to the current parameter value dCurrT and the
            // desired arc length.  Its deriv is just the magnitude of the
            // curve deriv at the current point.
            let fcn_val = curr_len - arc_length;

            if fcn_val.abs() < tol {
                break; // success.
            }

            // exact Tangent values
            let deriv: [Vec3; 2] = eval_n(k, self, curr_t, 1, true, false)?;
            let fcn_deriv = deriv[1].length();
            let mut delta_t = -fcn_val / fcn_deriv;

            // Check for no movement
            if delta_t.abs() < param_tol {
                out.converged = false;
                break;
            }

            // Check for no change in movement
            if (delta_t - prev_delta).abs() < param_tol && iter > 30 {
                out.converged = false;
                break;
            }

            // Apply the step
            let old_t = curr_t;
            curr_t += delta_t;

            // Check for falling off the end (an unsigned count upstream)
            if curr_t < orig_ivl.min() && delta_t < 0.0 {
                off_end_count = off_end_count.wrapping_sub(1);
            } else if curr_t > orig_ivl.max() && delta_t > 0.0 {
                off_end_count = off_end_count.wrapping_add(1);
            }

            // clamp before checking off-end
            curr_t = orig_ivl.clamp_value(curr_t);
            delta_t = curr_t - old_t;

            if off_end_count >= 3 {
                out.past_end = true;
                break; // but still return good status; just a warning
            }

            // Apply damping if oscillating.
            if delta_t.abs() > (0.9999 * prev_delta).abs() && delta_t * prev_delta < 0.0 {
                delta_t /= 2.0;
                curr_t = old_t + delta_t;
                curr_t = orig_ivl.clamp_value(curr_t);
            }
            prev_delta = delta_t;

            // Find the function value at current param: get arc length.
            if increasing {
                set_min_max(&mut interval, start_param, curr_t)?;
            } else {
                set_min_max(&mut interval, curr_t, start_param)?;
            }

            curr_len = self.length_with_zone_tol(k, &interval, tol, owner_zone_tol_3d)?;

            if !increasing {
                curr_len = -curr_len;
            }
        }

        out.end_param = curr_t;
        Ok(out)
    }

    /// The parameter `arc_length` (negative: backwards) along the curve from `start_param`,
    /// enclosed to `accuracy`: a length, finite and positive, else `InvalidInput`. Returns the
    /// parameter and a bound on how far along the curve it may lie from the exact one, proved
    /// from [`Curve::length_bound`]'s brackets (see [`Curve::enclose_parameter_at_length`]), not
    /// from an estimate of the length.
    ///
    /// `converged` is false when the parameter resolution ran out before the gap closed; the
    /// caller judges the bound against its accuracy; a length provably past the curve's end returns the end with
    /// `past_end` and the evaluation's rounding as its bound: the caller adds the overshoot's bound.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an accuracy not a positive length, an arc length not finite or a start
    /// outside the curve; those of [`Curve::length_bound`] (a kind it does not enclose, a width
    /// below its floor).
    fn find_parameter_at_arc_length_within(
        &self,
        k: &Kernel,
        start_param: f64,
        arc_length: f64,
        accuracy: f64,
    ) -> Result<(ArcLengthParameter, f64)> {
        if !(accuracy.is_finite() && accuracy > 0.0) {
            return Err(SolidError::invalid_input(
                OP_ARC,
                "the accuracy is not a positive length",
            ));
        }
        if !arc_length.is_finite() {
            return Err(SolidError::invalid_input(
                OP_ARC,
                "the arc length is not finite",
            ));
        }
        self.enclose_parameter_at_length(k, start_param, arc_length, accuracy)
    }
}

// ---- SmBestLineFitENFO ------------------------------------------------------------------

/// The (unfinished upstream) best line fit equations (`SmBestLineFitENFO`): at
/// `x = [s1, s2]`, the gap `C1(s1) - C2(s2)` dotted with the unit tangents of both
/// curves, switching to the tangent intersection equations
/// ([`CcTangentIntEnfo::static_evaluate`]) near a tangent intersection.
#[derive(Debug, Clone)]
pub struct BestLineFitEnfo<'a, C1: ?Sized, C2: ?Sized> {
    /// Caller context for virtual evaluations.
    pub kernel: &'a Kernel,

    /// `m_crCurve1`.
    pub curve1: &'a C1,
    /// `m_crCurve2`.
    pub curve2: &'a C2,
    /// `m_cpIntervals` (`None` for `NULL`).
    pub intervals: Option<ExtentNd>,
    /// `m_cpPeriodicities` (`None` for `NULL`).
    pub periodicities: Option<Vec<bool>>,
    /// `m_dSquaredTolerance` (not used).
    pub squared_tolerance: f64,
    /// `m_dSolutionSize`: the gap length of the last evaluation.
    pub solution_size: f64,
    /// `m_dScaledZero`: `SM_EFF_ZERO` scaled by the size of the last points.
    pub scaled_zero: f64,
}

impl<'a, C1: ?Sized, C2: ?Sized> BestLineFitEnfo<'a, C1, C2> {
    /// `SmBestLineFitENFO(crCurve1, crCurve2, dSquaredTolerance)`: no intervals or
    /// periodicities; the base class's solution size `0` and scaled zero `1`.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        curve1: &'a C1,
        curve2: &'a C2,
        squared_tolerance: f64,
    ) -> Self {
        Self {
            kernel: k,
            curve1,
            curve2,
            intervals: None,
            periodicities: None,
            squared_tolerance,
            solution_size: 0.0,
            scaled_zero: 1.0,
        }
    }
}

impl<C1: CurveEvaluate + ?Sized, C2: CurveEvaluate + ?Sized> EvalNFunctions
    for BestLineFitEnfo<'_, C1, C2>
{
    fn solution_size(&self) -> f64 {
        self.solution_size
    }

    fn scaled_zero(&self) -> f64 {
        self.scaled_zero
    }

    /// `HasIntervals`: always true.
    fn has_intervals(&self) -> bool {
        true
    }

    /// `SetIntervals`: keeps (copies of) the solver's intervals and periodicities.
    fn set_intervals(
        &mut self,
        intervals: Option<&ExtentNd>,
        periodicities: Option<&[bool]>,
    ) -> Result<()> {
        self.intervals = intervals.cloned();
        self.periodicities = periodicities.map(<[bool]>::to_vec);
        Ok(())
    }

    /// `Evaluate`: `F = [gap . u1, gap . u2]` with the unit tangents `u` (limited
    /// second order terms in the Jacobian), or the tangent intersection equations
    /// when the gap is below `0.1` and the tangents are parallel within 0.01 degree;
    /// `rbFoundAnswer` is always false. `InvalidInput` for `x` or `f` shorter than 2.
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        let (Some(&x0), Some(&x1)) = (x.first(), x.get(1)) else {
            return Err(SolidError::invalid_input(
                OP_LINE_FIT,
                "need two parameters",
            ));
        };
        if f.len() < 2 {
            return Err(SolidError::invalid_input(
                OP_LINE_FIT,
                "need two function values",
            ));
        }

        // init output
        let mut found = false;

        // Evaluate both curves; need two derivatives.
        let pvv1: [Vec3; 3] = eval_n(k, self.curve1, x0, 2, true, true)?; // nonZeroTangent values
        let pvv2: [Vec3; 3] = eval_n(k, self.curve2, x1, 2, true, true)?; // nonZeroTangent values

        // get the gap - save the SolutionSize
        let gap_vec = pvv1[0] - pvv2[0];
        self.solution_size = gap_vec.length();
        self.scaled_zero =
            EFF_ZERO * (1.0 + max2(pvv1[0].max_dimension(), pvv2[0].max_dimension()));

        // Check for nearby tangent intersection cases - this allows
        // large near maxima conditions to 'fall off' the hill. [B98 B115]
        let switch_to_tan_fcns = true;

        let ang_lim_deg = 0.01; // Note: .01 works better than 2.0.
        let dist_lim_sq = 0.01;
        let is_tangent = switch_to_tan_fcns
            && gap_vec.length_squared() < dist_lim_sq
            && pvv1[1].is_parallel_to(pvv2[1], ang_lim_deg);

        // when near a tangent curve/curve intersection
        if is_tangent {
            // switch to the TangentIntersection Solver Objective Functions
            // (status ignored upstream; passed on as the fork, tangency-labs/smlib
            // 8311f8e)
            found = CcTangentIntEnfo::static_evaluate(k, self.curve1, self.curve2, x, f, jacobian)?;
        } else {
            // the usual case, not tangent.
            // Get the unitized derivatives.
            let (c1_t_unit, _) = unitize_tangent(pvv1, -gap_vec);
            let (c2_t_unit, _) = unitize_tangent(pvv2, gap_vec);

            // Function values:
            if let [f0, f1, ..] = f {
                *f0 = gap_vec.dot(c1_t_unit);
                *f1 = gap_vec.dot(c2_t_unit);
            }

            // Derivatives:
            if let Some(j) = jacobian {
                // Deriv of the unitized C_t  ( C_t / || C_t || )
                let c1_t_unit_t = pvv1[1].unitized_derivative(pvv1[2]);
                let c2_t_unit_t = pvv2[1].unitized_derivative(pvv2[2]);

                let term11 = pvv1[1].dot(c1_t_unit);
                let mut term12 = gap_vec.dot(c1_t_unit_t);
                let term21 = -pvv2[1].dot(c2_t_unit);
                let mut term22 = gap_vec.dot(c2_t_unit_t);

                if term12 < -term11 / 2.0 {
                    // note, dTerm11 > 0 always
                    term12 = -term11 / 2.0;
                }
                if term22 > -term21 / 2.0 {
                    // note, dTerm21 < 0 always
                    term22 = -term21 / 2.0;
                }
                j.set_at(0, 0, term11 + term12)?;
                j.set_at(0, 1, -pvv2[1].dot(c1_t_unit))?;
                j.set_at(1, 0, pvv1[1].dot(c2_t_unit))?;
                j.set_at(1, 1, term21 + term22)?;
            }
        } // end not near tangent branch

        Ok(found)
    }
}
