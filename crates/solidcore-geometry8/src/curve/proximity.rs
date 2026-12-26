// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::proximity` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::proximity::*;
pub(crate) use ::solidcore_geometry5::curve::proximity::*;
pub(crate) use ::solidcore_geometry6::curve::proximity::*;
pub(crate) use ::solidcore_geometry7::curve::proximity::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::length_bound::Span;
use crate::error::Result;
use crate::geom::certified::{next_down, next_up};
use crate::geom::context::ProofWork;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::gamma;

/// The foot of `p` on `curve` over `interval`: its parameter, clamped to the interval, and the
/// drop's distance. Where to look, never part of a proof (the drop snaps a foot to an end of
/// the interval only within the scaled zero). `None` where the drop finds none.
pub fn foot_on(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    p: Vec3,
) -> Result<Option<(f64, f64)>> {
    let zero = EFF_ZERO * (1.0 + p.x.abs().max(p.y.abs()).max(p.z.abs()));
    let dropped =
        soft(curve.drop_point(k, interval, p, None, zero, None, SolverOperation::Minimize))?;
    Ok(dropped
        .filter(|d| d.success && d.parameter.is_finite())
        .map(|d| {
            (
                d.parameter.max(interval.min()).min(interval.max()),
                d.distance,
            )
        }))
}

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry8Part19: Sized {
    fn has_open_domain(&self, k: &Kernel, dom: Extent1d, tol: f64) -> Result<bool>;
    fn proved_near(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        radius: f64,
        ends: &[(Vec3, f64)],
    ) -> Result<bool>;
}

impl CurveInGeometry8Part19 for Curve {
    /// Whether `self`'s endpoints at `dom.min()` and `dom.max()` are farther than `2 * tol`
    /// apart (so hitting a domain bound truly terminates the curve rather than reaching a
    /// periodic seam).
    fn has_open_domain(&self, k: &Kernel, dom: Extent1d, tol: f64) -> Result<bool> {
        let (Some(p0), Some(p1)) = (
            soft(self.evaluate_point(k, dom.min()))?,
            soft(self.evaluate_point(k, dom.max()))?,
        ) else {
            return Ok(false);
        };
        let d = (p1 - p0).length();
        Ok(d.is_finite() && d > 2.0 * tol)
    }

    /// Whether every point of this curve over `interval` is proved to lie within `radius`
    /// of `other` over `other_interval`, or within one of the balls `ends` (a centre and a
    /// radius each: the vertices `other` runs between, with their tolerances, which hold
    /// its ends) (module docs). `false` proves nothing: the curves may be farther apart, of
    /// a kind without a hull, or closer than the pieces tried could show.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation (a failed evaluation or point drop proves nothing).
    fn proved_near(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        radius: f64,
        ends: &[(Vec3, f64)],
    ) -> Result<bool> {
        let work = k.context.proof_work();
        charge_optional(work, Some(64))?;
        let (a, b) = (interval.min(), interval.max());
        let (lo, hi) = (other_interval.min(), other_interval.max());
        let finite = [a, b, lo, hi, radius].iter().all(|v| v.is_finite());
        if !(finite && a <= b && lo <= hi && radius >= 0.0) {
            return Ok(false);
        }
        let (Some(mine), Some(theirs)) = (form(self), form(other)) else {
            return Ok(false);
        };
        let reference = if work.is_some() {
            charge_optional(work, Some(128))?;
            let hint = |curve: &Curve| match curve.kind() {
                CurveKind::Ellipse(e) if e.is_circle() => {
                    Some(crate::nurbs::circle_deviation::RefCircle {
                        center: e.position().origin(),
                        x_axis: e.position().x_axis(),
                        y_axis: e.position().y_axis(),
                        radius: e.x_radius(),
                    })
                }
                _ => None,
            };
            hint(self).or_else(|| hint(other))
        } else {
            None
        };
        let Some(mut cuts) = soft(mine.breaks_observed(a, b, work))? else {
            return Ok(false);
        };
        // the other curve closed within the radius: this one is cut where its seam drops
        // (module docs, "A seam")
        let closed = soft(other.is_closed(k, other_interval, radius))?.unwrap_or(false);
        if closed {
            if let Some(seam) = soft(other.evaluate_point(k, lo))? {
                if let Some((t, _)) = foot_on(k, self, interval, seam)? {
                    charge_optional(work, u64::try_from(cuts.len()).ok())?;
                    if a < t && t < b && !cuts.contains(&t) {
                        let mut logical = cuts.len();
                        crate::curve::curve::p2::proof_vec_capacity(
                            work,
                            &mut cuts,
                            &mut logical,
                            1,
                            8,
                            OP,
                        )?;
                        cuts.push(t);
                        if let Some(work) = work {
                            if charged_order(&mut cuts, |n| work.charge(u64::try_from(n).ok()))
                                .is_none()
                            {
                                work.disable();
                                return Err(work.stopped(OP));
                            }
                        } else {
                            cuts.sort_by(f64::total_cmp);
                        }
                    }
                }
            }
        }
        let windows = cuts.windows(2).filter_map(|w| match *w {
            [x, y] => Some((x, y, DEPTH)),
            _ => None,
        });
        let mut logical_stack = 0;
        let mut stack: Vec<(f64, f64, usize)> = if work.is_some() {
            let mut values = Vec::new();
            crate::curve::curve::p2::proof_vec_capacity(
                work,
                &mut values,
                &mut logical_stack,
                cuts.len().saturating_sub(1),
                24,
                OP,
            )?;
            values.extend(windows);
            values
        } else {
            windows.collect()
        };
        // the foot of a point on the other curve: where to look, not part of the proof
        let foot = |p: Vec3| -> Result<Option<f64>> {
            Ok(foot_on(k, other, other_interval, p)?.map(|(t, _)| t))
        };
        let mut tried = 0_usize;
        while let Some((x, y, depth)) = {
            if work.is_some() && !stack.is_empty() {
                charge_optional(work, Some(25))?;
            }
            stack.pop()
        } {
            k.check_cancelled(OP)?;
            tried += 1;
            if tried > MAX_PIECES {
                return Ok(false);
            }
            let Some(piece) = soft(mine.tube_observed(x, y, work))?.flatten() else {
                return Ok(false);
            };
            // in a ball: the tube's segment is no farther from the centre than its ends
            let in_ball = |&(centre, reach): &(Vec3, f64)| {
                let far = (piece.a - centre).length().max((piece.b - centre).length());
                let far = far * (1.0 + gamma(4)) + gamma(4) * centre.length();
                (piece.rho + far) * (1.0 + gamma(1)) <= reach
            };
            charge_optional(work, u64::try_from(ends.len()).ok())?;
            if ends.iter().any(in_ball) {
                continue;
            }
            let (Some(s), Some(t)) = (foot(piece.a)?, foot(piece.b)?) else {
                return Ok(false);
            };
            // the bound against the other curve's piece over `[u, v]`
            let against = |u: f64, v: f64| -> Result<Option<f64>> {
                if let (Some(work), Some(reference), Form::Spline(a), Form::Spline(b)) =
                    (work, reference.as_ref(), &mine, &theirs)
                {
                    k.check_cancelled(OP)?;
                    if let (Some(a), Some(b)) = (a.nurb.as_ref(), b.nurb.as_ref()) {
                        let certified =
                            crate::nurbs::circle_deviation::hausdorff_about_circle_with_work(
                                a,
                                [x, y],
                                b,
                                [u, v],
                                reference,
                                work,
                            );
                        k.check_cancelled(OP)?;
                        charge_optional(Some(work), Some(0))?;
                        if let Some(Some(bound)) = soft(certified)? {
                            if bound <= radius {
                                return Ok(Some(bound));
                            }
                        }
                    }
                }
                // Ineligible, unproved or loose certificates retain the old tube proof.
                Ok(soft(theirs.tube_observed(u, v, work))?
                    .flatten()
                    .map(|facing| {
                        let reach = segment_distance(piece.a, facing.a, facing.b)
                            .max(segment_distance(piece.b, facing.a, facing.b));
                        (piece.rho + reach + facing.rho) * (1.0 + gamma(3))
                    }))
            };
            let (low, high) = (s.min(t), s.max(t));
            let Some(mut bound) = against(low, high)? else {
                return Ok(false);
            };
            if closed && bound > radius {
                // the other curve's piece round its seam (module docs, "A seam")
                for (u, v) in [(lo, low), (high, hi)] {
                    if let Some(round) = against(u, v)? {
                        bound = bound.min(round);
                    }
                }
            }
            if bound <= radius {
                continue;
            }
            let mid = 0.5 * (x + y);
            if depth == 0 || !(x < mid && mid < y) {
                return Ok(false);
            }
            crate::curve::curve::p2::proof_vec_capacity(
                work,
                &mut stack,
                &mut logical_stack,
                2,
                24,
                OP,
            )?;
            stack.push((mid, y, depth - 1));
            stack.push((x, mid, depth - 1));
        }
        Ok(true)
    }
}
