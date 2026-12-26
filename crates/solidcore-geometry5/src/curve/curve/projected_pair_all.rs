// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_all` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_all::*;

use super::projected_pair::dot;
use super::projected_pair::norm_squared;
use super::projected_pair::project;
use super::projected_pair::sub;
use super::projected_pair::Candidate;
use super::projected_pair::Definition;
use super::projected_pair::Piece;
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
use crate::math::Vec3;

/// Require one positive-length continuous affine span. NURBS inputs must
/// have degree one, equal weights and no repeated active knot boundary.
pub fn affine_piece(definition: &Definition<'_>, domain: Extent1d) -> Result<Piece> {
    let affine = match definition {
        Definition::Line(_) => true,
        Definition::Nurbs(net) if net.p == 1 => {
            // Repeated active knots can expose a different default endpoint
            // value from the affine one-sided limit. Convexity needs continuous
            // endpoint values, not just affine behavior in the open span.
            if !net
                .u
                .windows(2)
                .skip(net.p)
                .take(net.n - net.p)
                .all(|ends| ends.first().zip(ends.last()).is_some_and(|(a, b)| a < b))
            {
                return Err(refused(
                    "All affine enumeration requires continuous knot endpoints",
                ));
            }
            let mut weights = net.pw.chunks_exact(4).filter_map(|cp| cp.get(3));
            weights
                .next()
                .is_some_and(|first| weights.all(|w| w == first))
        }
        _ => false,
    };
    if !affine {
        return Err(refused(
            "All enumeration requires a proven affine definition",
        ));
    }
    let pieces = definition.pieces(domain)?;
    match pieces.as_slice() {
        [piece] if piece.range.lo < piece.range.hi => Ok(*piece),
        _ => Err(refused(
            "All enumeration requires one nonempty affine piece per operand",
        )),
    }
}
