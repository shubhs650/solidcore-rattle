// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::query` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]


use crate::math::det;
use std::cell::OnceCell;
use std::collections::{BTreeMap, BTreeSet};

use super::vec::{v3, VecExt};
use super::{form, Curve, Curve2, CurveEval, Frame, Surface, SurfaceEval};
use crate::math::{Vec2, Vec3};
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::prism::profile::{Loop2, Seg2, MAX_BEZIER_CTRL, MAX_BEZIER_DEGREE};

/// Split Bernstein controls of `N` coordinates at a parameter on the unit interval.
pub fn split_at<const N: usize>(
    c: &[[f64; N]],
    fraction: f64,
) -> (Vec<[f64; N]>, Vec<[f64; N]>) {
    let mut q = c.to_vec();
    let (mut left, mut right) = (Vec::new(), Vec::new());
    while let (Some(&first), Some(&last)) = (q.first(), q.last()) {
        left.push(first);
        right.push(last);
        q = q
            .iter()
            .zip(q.iter().skip(1))
            .map(|(a, b)| {
                let mut between = *a;
                for (m, b) in between.iter_mut().zip(b) {
                    *m = *m * (1.0 - fraction) + b * fraction;
                }
                between
            })
            .collect();
    }
    right.reverse();
    (left, right)
}
