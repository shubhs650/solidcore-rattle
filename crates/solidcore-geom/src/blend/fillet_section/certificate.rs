// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::certificate` has in this crate, besides all that the crates below have under this name.


use super::interval::{cmax, cmin, round_down, round_up, Ivl};
use super::series::{GnScalar, Ser, Trunc, VSer, MAX_E, MAX_S, TAYLOR, VZ};
use super::station::knot;
use super::station::span;
use super::station::Nurbs;
use super::station::Partials;
use super::tay::Ring;
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::geom::krawczyk::{contraction_in, k_operator, radii_in};
pub use crate::geom::nurbs_enclosure::{
    at1, below_continuity, knot_cuts, partials_hull, partials_over_piece, pw_at, Shift, IZ,
};
pub use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_box, nurbs_partials_over_box_about, nurbs_partials_over_box_centred,
    nurbs_partials_over_piece, nurbs_partials_over_piece_about,
};

/// The failure of a hull over a box's parts that found none: [`knot_cuts`] returns at least
/// one part for every interval it does not refuse, and a box past a continued end adds its
/// part past the end, so an empty hull is the kernel's fault.
pub fn no_part_of_the_box(op: &'static str) -> SolidError {
    SolidError::blend(
        op,
        BlendFailure::Defect {
            why: "a box's hull over its pieces found no piece: the knot cuts return at least \
                  one part for every interval they do not refuse",
        },
    )
}
