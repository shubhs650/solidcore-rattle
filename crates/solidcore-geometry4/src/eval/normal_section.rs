// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::normal_section` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry2::eval::normal_section::*;
 // NaN-refusing tests

use super::spline::{orders, Partials, MAX_PARTIAL_ORDER};
use super::vec::VecExt;
use crate::math::det;
use crate::math::Vec3;

/// The two principal curvatures `[k1, k2]` (1/mm, `k1 >= k2`) at the point of `d` (`d[i][j]` the
/// derivative `i` times in u and `j` times in v), signed positive where the surface bends towards
/// its natural normal `r_u × r_v`: the surface evaluator's own
/// ([`crate::surface::surface::p2::evaluate_geometric`]), from the first and second derivatives.
/// `None` where the normal is zero (a pole, a degenerate point), where the evaluator refuses the
/// fundamental forms, or where a value is not finite.
pub fn principal_curvatures(d: &Partials) -> Option<[f64; 2]> {
    // Only the first and second derivatives; [2][2] is where the evaluator looks for a stored
    // normal, which a table of partials does not hold.
    let [[p, rv, rvv, ..], [ru, ruv, ..], [ruu, ..], ..] = *d;
    let mut eval = [
        [p, rv, rvv],
        [ru, ruv, Vec3::ZERO],
        [ruu, Vec3::ZERO, Vec3::ZERO],
    ];
    let g = crate::surface::surface::p2::evaluate_geometric(&mut eval).ok()?;
    let k = [g.principle_curvature1, g.principle_curvature2];
    k.iter().all(|x| x.is_finite()).then_some(k)
}
