// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::loop_moments` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::mass::loop_moments::*;
pub(crate) use ::solidcore_geometry6::mass::loop_moments::*;

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::blend::fillet_section::certificate::{curve_derivs_over_about, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::knot;
use crate::kernel::Kernel;
use crate::Result;

/// The centroid, in the coordinates of `plane`, of the region `loops` bound: the middle of
/// its enclosure once that is at most `width` wide in each coordinate (and the area's
/// excludes 0), with the distance from it the centroid lies within; `None` when it is not
/// within the budget ([`enclose_loop_moments`]).
///
/// # Errors
///
/// As [`enclose_loop_moments`].
pub fn projected_centroid(
    k: &Kernel,
    loops: &[Vec<LoopPiece<'_>>],
    plane: CoordinatePlane,
    width: f64,
) -> Result<Option<([f64; 2], f64)>> {
    let centroid = |m: &LoopMoments| -> Option<[Ivl; 2]> {
        if !(m.area.lo > 0.0 || m.area.hi < 0.0) {
            return None;
        }
        let [mx, my] = m.first;
        Some([mx / m.area, my / m.area])
    };
    let narrow = |c: [Ivl; 2]| c.iter().all(|v| v.is_finite() && v.hi - v.lo <= width);
    let done = enclose_loop_moments(
        k,
        loops,
        plane,
        (true, ORDER),
        |_| CELL_BUDGET,
        |m| centroid(m).is_some_and(narrow),
    )?;
    Ok(done.and_then(|m| {
        let [cx, cy] = centroid(&m)?;
        let [x0, y0] = m.about;
        // the middle, and how far the centroid may be from it: half the widest side, with
        // the additions' rounding
        let c = [x0 + cx.mid(), y0 + cy.mid()];
        let half = 0.5 * (cx.hi - cx.lo).max(cy.hi - cy.lo);
        let slack = 4.0 * f64::EPSILON * (c[0].abs() + c[1].abs());
        let radius = std::f64::consts::SQRT_2 * half + slack;
        (c.iter().all(|v| v.is_finite()) && radius.is_finite()).then_some((c, radius))
    }))
}
