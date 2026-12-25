// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::enclosure` has in this crate, besides all that the crates below have under this name.
#![allow(
    clippy::needless_range_loop,
    clippy::manual_memcpy,
    clippy::type_complexity,
    clippy::items_after_statements,
    clippy::if_not_else,
    clippy::single_match_else
)]


use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap, HashMap};

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_within_span_centred, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::{v_hull, V3, VZ};
use crate::blend::fillet_section::station::ders_basis_into;
use crate::blend::fillet_section::station::knot;
use crate::blend::fillet_section::station::sided_span;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::blend::fillet_section::station::Partials;
use crate::blend::fillet_section::station::MAX_STACK_DEG;
use crate::error::mass::MassFailure;
use crate::error::{Failure, SM_ERR_NULL_POINTER};
use crate::geom::nurbs_enclosure::{is_span_non_rational, middle_derivatives_into, pw_at};
use crate::math::Point3;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep as qbrep;
use crate::topology::face::p2 as face2;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::{Result, SolidError};

pub const OP: &str = "mass::enclosure";

/// The closed parameter range of span `k` of `knots` (degree `p`, `n` control points), the
/// end spans continued without end.
pub fn span_range(knots: &[f64], p: usize, n: usize, k: usize) -> (f64, f64) {
    let lo = if k <= p {
        f64::NEG_INFINITY
    } else {
        knot(knots, k as isize)
    };
    let hi = if k + 1 >= n {
        f64::INFINITY
    } else {
        knot(knots, k as isize + 1)
    };
    (lo, hi)
}

/// The partials of piece `(ku, kv)` over the box ([`nurbs_partials_within_span_centred`]:
/// the quotient taken about the box's middle point, not the origin, so on a rational face
/// far from the origin they are of the box's size), or `None` where its weights are not
/// proved positive over it (its one failure: a box too large for the interval evaluation,
/// which a smaller one proves; a cell answers it by refining).
pub fn piece_partials(
    cn: &Nurbs,
    (ku, kv): (usize, usize),
    u: Ivl,
    v: Ivl,
    lk: usize,
) -> Option<Partials<Ivl>> {
    nurbs_partials_within_span_centred(cn, ku, kv, u.lo, u.hi, v.lo, v.hi, lk).ok()
}

/// The surface's partials up to order `lk` at every point of the box, from every piece it
/// meets, hulled; `None` where a piece's weights are not proved positive over it
/// ([`piece_partials`]).
pub fn partials_over(cn: &Nurbs, u: Ivl, v: Ivl, lk: usize) -> Result<Option<Partials<Ivl>>> {
    let bad = || SolidError::Unsupported {
        operation: OP,
        reason: "a parameter box that is not finite",
    };
    if !(u.lo.is_finite() && u.hi.is_finite() && v.lo.is_finite() && v.hi.is_finite()) {
        return Err(bad());
    }
    let (ku0, ku1) = (
        span(&cn.u, cn.p, cn.nu, u.lo),
        span(&cn.u, cn.p, cn.nu, u.hi),
    );
    let (kv0, kv1) = (
        span(&cn.v, cn.q, cn.nv, v.lo),
        span(&cn.v, cn.q, cn.nv, v.hi),
    );
    let mut out: Option<Partials<Ivl>> = None;
    for ku in ku0..=ku1 {
        let (ua, ub) = span_range(&cn.u, cn.p, cn.nu, ku);
        let (a0, a1) = (u.lo.max(ua), u.hi.min(ub));
        if a0
            .partial_cmp(&a1)
            .is_none_or(|o| o == core::cmp::Ordering::Greater)
            || (ku > cn.p
                && ku + 1 < cn.nu
                && ua.partial_cmp(&ub) != Some(core::cmp::Ordering::Less))
        {
            continue;
        }
        for kv in kv0..=kv1 {
            let (va, vb) = span_range(&cn.v, cn.q, cn.nv, kv);
            let (b0, b1) = (v.lo.max(va), v.hi.min(vb));
            if b0
                .partial_cmp(&b1)
                .is_none_or(|o| o == core::cmp::Ordering::Greater)
                || (kv > cn.q
                    && kv + 1 < cn.nv
                    && va.partial_cmp(&vb) != Some(core::cmp::Ordering::Less))
            {
                continue;
            }
            let Some(p) = piece_partials(cn, (ku, kv), Ivl::new(a0, a1), Ivl::new(b0, b1), lk)
            else {
                return Ok(None);
            };
            out = Some(match out {
                None => p,
                Some(h) => partials_hull(h, &p, lk),
            });
        }
    }
    out.map(Some).ok_or_else(bad)
}
