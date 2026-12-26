// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_monotone` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_monotone::*;

use super::projected_pair::bounded_domain;
use super::projected_pair::project;
use super::projected_pair::Definition;
use super::projected_pair::Piece;
use super::{Curve, CurveKind};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::kernel::Kernel;
use crate::math::Vec3;

/// Select identical native definitions and a single continuous union span.
/// This is a structural boundary, not a fallback after a failed sign proof.
pub fn supports(curves: [&Curve; 2], intervals: [Extent1d; 2]) -> bool {
    let [a, b] = curves;
    let (CurveKind::BSpline(a), CurveKind::BSpline(b)) = (a.kind(), b.kind()) else {
        return false;
    };
    let (Some(a), Some(b)) = (a.gw_nurb(), b.gw_nurb()) else {
        return false;
    };
    if a.degree() == 0 || a.degree() != b.degree() || a.knots() != b.knots() || a.cpts() != b.cpts()
    {
        return false;
    }
    let p = a.degree();
    let n = a.cpts().len();
    let Some(clamp_count) = p.checked_add(1) else {
        return false;
    };
    let Some(active) = n.checked_sub(p) else {
        return false;
    };
    let Some(&start) = a.knots().get(p) else {
        return false;
    };
    let Some(&end) = a.knots().get(n) else {
        return false;
    };
    if !a.knots().iter().take(clamp_count).all(|t| *t == start)
        || !a.knots().iter().skip(n).all(|t| *t == end)
    {
        return false;
    }
    let spans = || a.knots().windows(2).skip(p).take(active);
    if !spans().all(|ends| ends.first().zip(ends.last()).is_some_and(|(a, b)| a < b)) {
        return false;
    }
    let clipped = intervals.map(|ivl| (start.max(ivl.min()), end.min(ivl.max())));
    if clipped
        .iter()
        .any(|(lo, hi)| !(lo.is_finite() && hi.is_finite() && lo < hi))
    {
        return false;
    }
    let [(alo, ahi), (blo, bhi)] = clipped;
    let lo = alo.min(blo);
    let hi = ahi.max(bhi);
    spans()
        .filter(|ends| {
            ends.first()
                .zip(ends.last())
                .is_some_and(|(a, b)| lo.max(*a) <= hi.min(*b))
        })
        .count()
        == 1
}
