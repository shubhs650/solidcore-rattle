// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Whole-domain construction of a single projected curve-pair maximum.
//!
//! Not upstream. The branch-and-bound invariant follows Neumaier (2004),
//! sections 11 and 12: only a feasible point supplies a lower bound, and every
//! parameter rectangle must have an upper bound inside the returned feasible
//! point's own arithmetic enclosure. Caller slack affects retention only.
//! Deviations: iterative subdivision; at most 32,768 boxes, depth 128 and degree
//! 18. Unsupported definitions and unresolved bounds return a typed refusal.
pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair::*;
pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair::*;
use crate::methods::*;

use super::{Curve, CurveKind};
use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::native_affine::{of_line, LineDefinition};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::math::{NOW, NOZ};

/// Methods of [`Query`] that need more than its own crate has.
pub trait QueryInGeometry8: Sized {
    fn candidate(&self, s: f64, t: f64) -> Result<Candidate>;
}

impl QueryInGeometry8 for Query<'_> {
    /// Evaluate a caller-supplied native parameter pair and require its reported
    /// metric to lie in that same point pair's definition enclosure. The caller
    /// establishes feasibility in the requested parameter domains.
    fn candidate(&self, s: f64, t: f64) -> Result<Candidate> {
        let [a, b] = &self.definitions;
        // Point evaluation uses the definition's own knot-side convention,
        // independently of the left/right box whose endpoint nominated it.
        let (pa, _) = a.jet(Ivl::from(s), None)?;
        let (pb, _) = b.jet(Ivl::from(t), None)?;
        let value = norm_squared(project(sub(pa, pb), V3::from_vec3(self.normal))).sqrt();
        let [ca, cb] = self.curves;
        let delta = ca.evaluate_point(self.kernel, s)? - cb.evaluate_point(self.kernel, t)?;
        let reported = self.normal.cross(delta).cross(self.normal).length();
        if !(reported.is_finite() && value.lo.is_finite() && value.hi.is_finite()) {
            return Err(refused(
                "candidate value has no finite definition enclosure",
            ));
        }
        if reported < value.lo || reported > value.hi {
            return Err(refused(
                "reported candidate lies outside its definition enclosure",
            ));
        }
        Ok(Candidate {
            parameters: [s, t],
            reported,
            lower: value.lo,
            upper: value.hi,
        })
    }
}

/// Construct a single maximum directly from feasible candidates and complete bounds.
pub(super) fn solve<O: SolutionObject>(
    kernel: &Kernel,
    curves: [&Curve; 2],
    intervals: [Extent1d; 2],
    normal: Vec3,
    tolerance: f64,
    handles: [Option<O>; 2],
    target: Option<f64>,
) -> Result<SolutionArray<O>> {
    kernel.check_cancelled(OP)?;
    if !(tolerance.is_finite()
        && tolerance >= 0.0
        && normal.x.is_finite()
        && normal.y.is_finite()
        && normal.z.is_finite())
    {
        return Err(refused("projected maximum has no finite error budget"));
    }
    // Existing cache traversal searches the intersection with each natural
    // domain (including when an evaluator permits extrapolation). An empty
    // admissible pair domain is an empty success, not a failed certificate.
    for (curve, interval) in curves.iter().zip(intervals) {
        let natural = curve.natural_interval();
        if interval.min().is_finite()
            && interval.max().is_finite()
            && interval.min() <= interval.max()
            && natural.min().is_finite()
            && natural.max().is_finite()
            && natural.min() <= natural.max()
            && natural.are_disjoint(&interval, 0.0)
        {
            return Ok(SolutionArray::new());
        }
    }
    let [ca, cb] = curves;
    let [ia, ib] = intervals;
    let da = bounded_domain(ca, ia)?;
    let db = bounded_domain(cb, ib)?;
    let a = Definition::of(ca, da)?;
    let b = Definition::of(cb, db)?;
    let pieces_a = a.pieces(da)?;
    let pieces_b = b.pieces(db)?;
    let query = Query {
        kernel,
        curves,
        definitions: [a, b],
        normal,
    };
    let mut best = query.candidate(da.min(), db.min())?;
    let mut visited = 0;
    let mut global_upper = best.upper;
    for a in pieces_a {
        for &b in &pieces_b {
            let mut pending = vec![Cell { a, b, depth: 0 }];
            while let Some(cell) = pending.pop() {
                kernel.check_cancelled(OP)?;
                visited += 1;
                if visited > MAX_BOXES {
                    return Err(refused("projected maximum exhausted its enclosure budget"));
                }
                // Keep certified endpoint contractions in the search state.
                // Splitting a discarded monotone coordinate wastes depth and
                // can exhaust the budget before the remaining root is isolated.
                let cell = query.maximum_cell(cell)?;
                for s in [cell.a.range.lo, cell.a.range.mid(), cell.a.range.hi] {
                    for t in [cell.b.range.lo, cell.b.range.mid(), cell.b.range.hi] {
                        let candidate = query.candidate(s, t)?;
                        // Keep the certified pruning threshold monotone: a later
                        // candidate must still enclose every previously pruned box.
                        if candidate.upper > best.upper {
                            best = candidate;
                        }
                    }
                }
                let bound = query.bound(cell)?;
                // Retention slack is not solve accuracy. Every discarded box
                // fits the returned point's own independently computed enclosure;
                // neither another sample's width nor geometric width is added.
                let threshold = best.upper;
                if bound.lo <= bound.hi && bound.sqrt().hi <= threshold {
                    global_upper = global_upper.max(bound.sqrt().hi);
                    continue;
                }
                if cell.depth == MAX_DEPTH {
                    return Err(refused(
                        "projected maximum reached its subdivision depth bound",
                    ));
                }
                let split_a = (cell.a.range.hi - cell.a.range.lo)
                    / da.length().max(f64::MIN_POSITIVE)
                    >= (cell.b.range.hi - cell.b.range.lo) / db.length().max(f64::MIN_POSITIVE);
                let range = if split_a { cell.a.range } else { cell.b.range };
                let mid = range.mid();
                if !(range.lo < mid && mid < range.hi) {
                    return Err(refused(
                        "no representable subdivision closes the maximum bound",
                    ));
                }
                let mut left = Cell {
                    depth: cell.depth + 1,
                    ..cell
                };
                let mut right = left;
                if split_a {
                    left.a.range.hi = mid;
                    right.a.range.lo = mid;
                } else {
                    left.b.range.hi = mid;
                    right.b.range.lo = mid;
                }
                pending.push(right);
                pending.push(left);
            }
        }
    }
    if let Some(target) = target {
        if !target.is_finite() {
            return Err(refused("projected maximum target must be finite"));
        }
        let cutoff = Ivl::from(target.abs()) - Ivl::from(tolerance);
        if best.lower < cutoff.hi {
            if global_upper < cutoff.lo {
                return Ok(SolutionArray::new());
            }
            return Err(refused("maximum enclosure straddles the incumbent cutoff"));
        }
    }
    let mut solution = Solution::new();
    solution.num_objects = 2;
    for (slot, handle) in solution.objects.iter_mut().zip(handles) {
        *slot = handle;
    }
    solution.num_variables = 2;
    solution.solution_type = SolutionType::SingleValue;
    let [s, t] = best.parameters;
    *solution.start.param_mut(0)? = s;
    *solution.start.param_mut(1)? = t;
    solution.start.solution_value = best.reported;
    let mut solutions = SolutionArray::new();
    solutions.add(&solution);
    Ok(solutions)
}
