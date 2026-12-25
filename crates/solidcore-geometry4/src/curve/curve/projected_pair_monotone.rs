// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_monotone` has in this crate, besides all that the crates below have under this name.


use super::projected_pair::project;
use super::projected_pair::Piece;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::math::Vec3;

pub const OP: &str = "curve::curve::projected_pair_monotone";
pub const MAX_VISITS: usize = 4_096;
pub const MAX_DEPTH: usize = 20;

pub fn refused(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason,
    }
}

/// Select opposite interval endpoints whose ordered parameters move apart
/// under the previously certified projected-coordinate signs.
pub fn corner_maximum([a, b]: [Piece; 2], s: f64, t: f64) -> bool {
    // With the certified fixed coordinate signs, distance strictly grows as
    // ordered parameters move apart. Equal parameters have zero distance and
    // cannot maximize two positive-length intervals of this nonconstant curve.
    (s < t && s == a.range.lo && t == b.range.hi) || (s > t && s == a.range.hi && t == b.range.lo)
}
