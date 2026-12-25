// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_ellipse` has in this crate, besides all that the crates below have under this name.


use super::projected_pair::dot;
use super::projected_pair::norm_squared;
use super::projected_pair::project;
use super::projected_pair::square;
use super::projected_pair::sub;
use super::projected_pair::Candidate;
use super::projected_pair::Cell;
use super::projected_pair::Piece;
use crate::blend::fillet_section::certificate::curve_derivs_over;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::math::Vec3;

pub const OP: &str = "curve::curve::projected_pair_ellipse";
pub const MAX_CELLS: usize = 4096;
pub const MAX_DEPTH: usize = 48;
const NEWTON_STEPS: usize = 64;

pub fn refused(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason,
    }
}

pub fn finite(x: Ivl) -> bool {
    x.lo.is_finite() && x.hi.is_finite() && x.lo <= x.hi
}

/// One unique strict stationary maximum, in the original parameter coordinates.
/// This parameter enclosure is geometric uncertainty, never point rounding.
#[derive(Clone, Copy, Debug)]
pub struct EdgeMaximum {
    pub parameter: Ivl,
    #[cfg(feature = "test-support")]
    pub original_bracket: Ivl,
}

/// Contract a bracket whose strict sign change already proves existence.
/// Every interval Newton intersection retains its unique root; a contraction
/// stopping at arithmetic resolution keeps the remaining geometric enclosure.
pub fn contract(mut range: Ivl, evaluate: &impl Fn(Ivl) -> Result<(Ivl, Ivl)>) -> Result<Ivl> {
    for _ in 0..NEWTON_STEPS {
        let midpoint = range.mid();
        let (value, _) = evaluate(Ivl::from(midpoint))?;
        let (_, derivative) = evaluate(range)?;
        if !(finite(value) && finite(derivative) && derivative.hi < 0.0) {
            return Err(refused(
                "stationary maximum lost its strict derivative certificate",
            ));
        }
        let newton = Ivl::from(midpoint) - value / derivative;
        let next = Ivl::new(range.lo.max(newton.lo), range.hi.min(newton.hi));
        if !finite(next) {
            return Err(refused("interval Newton lost a previously certified root"));
        }
        if next == range {
            return Ok(range);
        }
        range = next;
    }
    Ok(range)
}

/// A feasible representative and the separate enclosure of the actual maximum.
pub struct MaximumCandidate {
    pub point: Candidate,
    pub objective: Ivl,
}

#[derive(Clone, Copy)]
pub struct RootPiece {
    pub piece: Piece,
    pub root: EdgeMaximum,
}

pub fn strict_inward(value: Ivl) -> Result<bool> {
    if finite(value) && value.hi < 0.0 {
        return Ok(true);
    }
    if finite(value) && value.lo > 0.0 {
        return Ok(false);
    }
    Err(refused(
        "inward derivative does not isolate a constrained maximum",
    ))
}
