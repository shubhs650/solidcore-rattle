// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::loop_area` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::mass::loop_area::*;
pub(crate) use ::solidcore_geometry6::mass::loop_area::*;

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::knot;
use crate::kernel::Kernel;
use crate::nurbs::curve_enclosure::ders_basis_flat;
use crate::{Result, SolidError};

/// [`loop_area_sign`] of the loop with curve `i` translated by a vector in `shifts[i]`
/// (intervals `(sx, sy)` holding it; no translation for a curve past the end of `shifts`),
/// enclosed for the exact translation (see the module).
///
/// # Errors
///
/// As [`loop_area_sign`].
pub fn lifted_loop_area_sign(
    k: &Kernel,
    curves: &[(&NurbsCurve, bool)],
    shifts: &[(Ivl, Ivl)],
) -> Result<LoopAreaSign> {
    area_sign(k, curves, shifts)
}
