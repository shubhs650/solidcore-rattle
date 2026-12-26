// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_monotone` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;

use super::projected_pair::project;
use super::projected_pair::Definition;
use super::projected_pair::Piece;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::math::Vec3;

/// Require one positive-length native knot piece for the interval.
pub fn one_piece(definition: &Definition<'_>, interval: Extent1d) -> Result<Piece> {
    let pieces = definition.pieces(interval)?;
    match pieces.as_slice() {
        [piece] if piece.range.lo < piece.range.hi => Ok(*piece),
        _ => Err(refused(
            "monotone enumeration needs one continuous union knot span",
        )),
    }
}
