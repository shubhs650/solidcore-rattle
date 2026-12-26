// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_all` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_all::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_all::*;

use super::projected_pair::bounded_domain;
use super::projected_pair::dot;
use super::projected_pair::norm_squared;
use super::projected_pair::project;
use super::projected_pair::sub;
use super::projected_pair::Candidate;
use super::projected_pair::Definition;
use super::projected_pair::Piece;
use super::{Curve, CurveKind};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    OperandObject, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::kernel::Kernel;
use crate::math::Vec3;

/// Select a structural class before attempting any numerical certificate.
/// Failure of a selected query must propagate, never invoke the legacy solve.
pub fn supports(curves: [&Curve; 2], intervals: [Extent1d; 2]) -> bool {
    curves.into_iter().zip(intervals).all(|(curve, requested)| {
        let natural = curve.natural_interval();
        let lo = natural.min().max(requested.min());
        let hi = natural.max().min(requested.max());
        if !(lo.is_finite() && hi.is_finite() && lo < hi) {
            return false;
        }
        match curve.kind() {
            CurveKind::Line(_) => true,
            CurveKind::BSpline(bs) => {
                let Some(net) = bs.gw_nurb() else {
                    return false;
                };
                if net.degree() != 1 {
                    return false;
                }
                let mut weights = net.cpts().iter().map(|cp| {
                    if cp.w == crate::nurbs::math::NOW {
                        1.0
                    } else {
                        cp.w
                    }
                });
                if !weights
                    .next()
                    .is_some_and(|first| weights.all(|w| w == first))
                {
                    return false;
                }
                let Some(count) = net.cpts().len().checked_sub(1) else {
                    return false;
                };
                // Keep nonclamped endpoint conventions outside this initial
                // structural class, even if their open span is affine.
                if !net
                    .knots()
                    .first()
                    .zip(net.knots().get(1))
                    .is_some_and(|(a, b)| a == b)
                    || !net
                        .knots()
                        .last()
                        .zip(net.knots().get(net.cpts().len()))
                        .is_some_and(|(a, b)| a == b)
                {
                    return false;
                }
                let spans = || net.knots().windows(2).skip(1).take(count);
                if !spans().all(|ends| ends.first().zip(ends.last()).is_some_and(|(a, b)| a < b)) {
                    return false;
                }
                // Count even an endpoint-only adjacent span: default evaluation
                // at a knot must not silently choose a different piece.
                spans()
                    .filter(|ends| {
                        ends.first()
                            .zip(ends.last())
                            .is_some_and(|(a, b)| lo.max(*a) <= hi.min(*b))
                    })
                    .count()
                    == 1
            }
            _ => false,
        }
    })
}
