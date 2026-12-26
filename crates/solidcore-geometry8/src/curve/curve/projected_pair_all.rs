// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Complete isolated projected maxima for two bounded affine curve pieces.
//!
//! Not upstream. Convexity places every isolated constrained maximum at a corner;
//! rounded inward derivatives classify those corners and rounded values certify
//! the maximum to their own arithmetic enclosure. Existing `GlobalSolve` applies
//! All retention and ordered duplicate rules. Shares Single definition primitives.
//! Deviations: one affine piece per operand only; uncertain classification,
//! continuous maxima and curved/multi-piece queries refuse. Missing handles
//! adapt through exactly one recursive call with concrete operand stand-ins
//! (recursion depth 1: the stand-in call has every handle and does not recurse).
pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_all::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_all::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_all::*;
pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_all::*;
use crate::methods::*;

use super::projected_pair::{
    bounded_domain, dot, norm_squared, project, sub, Candidate, Definition, Piece, Query,
};
use super::{Curve, CurveKind};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{
    GlobalSolve, GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested,
    SolverOperation,
};
use crate::geom::solution_array::{
    OperandObject, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::kernel::Kernel;
use crate::math::Vec3;

pub struct AllSolutions<'a, O> {
    base: GlobalSolver<'a, O>,
    curves: [&'a Curve; 2],
    handles: [Option<O>; 2],
}

impl<O: SolutionObject> ParameterDomains<O> for AllSolutions<'_, O> {
    fn natural_interval(&self, handle: &O) -> Option<Extent1d> {
        handle.natural_interval().or_else(|| {
            self.handles
                .iter()
                .zip(self.curves)
                .find_map(|(candidate, curve)| {
                    (*candidate == Some(*handle)).then(|| curve.natural_interval())
                })
        })
    }
}

impl<'a, O: SolutionObject + 'a> GlobalSolve<'a, O> for AllSolutions<'a, O> {
    fn solver(&self) -> &GlobalSolver<'a, O> {
        &self.base
    }
    fn solver_mut(&mut self) -> &mut GlobalSolver<'a, O> {
        &mut self.base
    }
    fn identical_solutions(
        &self,
        a: &Solution<O>,
        b: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        self.base.identical_solutions_in(a, b, self)
    }
}

/// Enumerate all isolated near-best maxima for a certified affine rectangle.
pub fn solve<O: SolutionObject>(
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
        return Err(refused("All maximum has no finite error budget"));
    }
    if target.is_some_and(|value| !value.is_finite()) {
        return Err(refused("All maximum incumbent must be finite"));
    }
    let [ca, cb] = curves;
    let [ia, ib] = intervals;
    let da = bounded_domain(ca, ia)?;
    let db = bounded_domain(cb, ib)?;
    let a = Definition::of(ca, da)?;
    let b = Definition::of(cb, db)?;
    let pa = affine_piece(&a, da)?;
    let pb = affine_piece(&b, db)?;
    let query = Query {
        kernel,
        curves,
        definitions: [a, b],
        normal,
    };
    // Strict convexity separately in each active parameter excludes interior
    // and open-edge maxima. Zero projected derivatives can produce continua.
    for (definition, piece) in query.definitions.iter().zip([pa, pb]) {
        let (_, derivative) = definition.jet(piece.range, piece.knot)?;
        if norm_squared(project(derivative, V3::from_vec3(normal))).lo <= 0.0 {
            return Err(refused(
                "projected affine direction is not certified nonzero",
            ));
        }
    }
    construct(&query, [pa, pb], tolerance, handles, target, corner_maximum)
}

/// Build and retain the complete corner set after the caller has proved that
/// no non-corner maximum exists. The classifier must be sound for that class.
pub(super) fn construct<O: SolutionObject>(
    query: &Query<'_>,
    pieces: [Piece; 2],
    tolerance: f64,
    handles: [Option<O>; 2],
    target: Option<f64>,
    classify: fn(&Query<'_>, [Piece; 2], f64, f64) -> Result<bool>,
) -> Result<SolutionArray<O>> {
    let [pa, pb] = pieces;
    let mut corners: Vec<Candidate> = Vec::new();
    let mut lower = 0.0_f64;
    for s in [pa.range.lo, pa.range.hi] {
        for t in [pb.range.lo, pb.range.hi] {
            let candidate = query.candidate(s, t)?;
            lower = lower.max(candidate.lower);
            corners.push(candidate);
        }
    }
    // The optional target seeds the incumbent just as in GlobalSolve; it is
    // a cutoff, not a claim that this rectangle attains that value.
    let incumbent = target.map_or(0.0, f64::abs);
    let lower = lower.max(incumbent);

    let exclude = (Ivl::from(lower) - Ivl::from(tolerance)).lo;
    let mut retained = Vec::new();
    for candidate in corners {
        if candidate.upper < exclude {
            continue;
        }
        let [s, t] = candidate.parameters;
        if !classify(query, [pa, pb], s, t)? {
            continue;
        }
        // Classification proves this exact parameter corner is a constrained
        // maximum. Construction has no geometric optimization error to absorb;
        // the existing accumulator below applies reported-value All retention.
        if let Some(target) = target {
            let cutoff = Ivl::from(target.abs()) - Ivl::from(tolerance);
            if candidate.upper < cutoff.lo {
                continue;
            }
            if candidate.lower < cutoff.hi {
                return Err(refused(
                    "maximum enclosure straddles the external incumbent cutoff",
                ));
            }
        }
        retained.push(candidate);
    }

    accumulate(query, retained, tolerance, handles)
}

/// Preserve public All retention and ordered-parameter duplicate semantics.
/// Every input must already be a certified isolated maximum representative.
pub(super) fn accumulate<O: SolutionObject>(
    query: &Query<'_>,
    mut retained: Vec<Candidate>,
    tolerance: f64,
    handles: [Option<O>; 2],
) -> Result<SolutionArray<O>> {
    // Exactly one adaptation call supplies domains for duplicate comparison.
    if handles == [None, None] {
        let [a, b] = query.curves;
        return Ok(accumulate(
            query,
            retained,
            tolerance,
            [
                Some(OperandObject::Curve(0, a.natural_interval())),
                Some(OperandObject::Curve(1, b.natural_interval())),
            ],
        )?
        .without_objects());
    }
    let required_upper = retained
        .iter()
        .map(|candidate| candidate.upper)
        .fold(0.0_f64, f64::max);
    let best_lower = retained
        .iter()
        .map(|candidate| candidate.lower)
        .fold(0.0_f64, f64::max);
    let exclusion_cutoff = (Ivl::from(best_lower) - Ivl::from(tolerance)).lo;
    retained.sort_by(|a, b| b.reported.total_cmp(&a.reported));
    let mut accumulation = AllSolutions {
        base: GlobalSolver::new(),
        curves: query.curves,
        handles,
    };
    accumulation.base.operation = SolverOperation::ProjectedMaximize;
    accumulation.base.solution_requested = SolutionRequested::All;
    accumulation.base.tolerance_3d = tolerance;
    accumulation.base.best_answer_so_far_sq = 0.0;
    accumulation.base.fixes = query.kernel.fixes;
    let mut constructed = Vec::new();
    for candidate in retained {
        let mut answer = Solution::new();
        answer.num_objects = 2;
        for (slot, handle) in answer.objects.iter_mut().zip(handles.iter()) {
            *slot = *handle;
        }
        answer.num_variables = 2;
        answer.solution_type = SolutionType::SingleValue;
        let [s, t] = candidate.parameters;
        *answer.start.param_mut(0)? = s;
        *answer.start.param_mut(1)? = t;
        answer.start.solution_value = candidate.reported;
        accumulation.add_sorted_solution(&answer, SortKey::BySolutionValue, false)?;
        constructed.push((candidate, answer));
    }
    let mut returned_upper = 0.0_f64;
    for answer in accumulation.base.solutions.as_slice() {
        let candidate = query.candidate(answer.start.param(0)?, answer.start.param(1)?)?;
        returned_upper = returned_upper.max(candidate.upper);
    }
    // Reported-value sorting may discard the candidate with the largest true
    // objective enclosure. A discarded point's rounding cannot certify output.
    if !constructed.is_empty() && returned_upper < required_upper {
        return Err(refused(
            "All retention discarded the global objective enclosure",
        ));
    }
    for (candidate, answer) in constructed {
        if candidate.upper < exclusion_cutoff {
            continue;
        }
        let mut represented = false;
        for returned in accumulation.base.solutions.as_slice() {
            if accumulation.identical_solutions(&answer, returned)?.0 == SolutionPairType::Identical
            {
                represented = true;
                break;
            }
        }
        // Global coverage alone cannot hide a different qualifying extremum.
        // Preserve existing duplicate equivalence; otherwise a dropped candidate
        // must be proved outside the band, not merely lower after f64 sorting.
        if !represented {
            return Err(refused(
                "All retention has an unresolved maximum-band ordering",
            ));
        }
    }
    Ok(accumulation.base.solutions)
}
