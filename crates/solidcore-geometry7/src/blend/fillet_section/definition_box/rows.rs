// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box::rows` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::rows::*;
use crate::methods::*;

use core::array::from_fn;

use super::super::certificate::arc_rows;
use super::super::certificate::centred_tm_n;
use super::super::certificate::crosses_a_knot;
use super::super::certificate::gn_wedge_cos_over;
use super::super::certificate::partials_hull;
use super::super::certificate::touch_offset;
use super::super::certificate::ArcRows;
use super::super::certificate::Enclosure;
use super::super::certificate::NurbsCurve;
use super::super::certificate::SpanAt;
use super::super::form::{binom, gn_form_t, GnSectionForm};
use super::super::interval::{cmax, cmin, Ivl};
use super::super::series::{GnScalar, VSer, MAX_S, V3};
use super::super::station::{knot, span, Nurbs, Partials};
use super::super::tay::{Tay, TayN, TayScalar, TAY};
use super::super::taylor_model::TmN;
use super::bern_range_over;
use super::bern_taylor_ivl_over;
use super::bern_taylor_over;
use super::box_st;
use super::equal_area_w;
use super::leader_parts;
use super::DefPiece;
use super::GnDefFace;
use super::OP;
use crate::error::blend::BlendFailure;
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;

/// The box `[ua, ub] x [va, vb]`'s `(s, t)` as `box_st` takes it, each end of its s exact
/// where the map takes that end to a float exactly (`box_st` rounds every end outward): there
/// a box on a net's piece whose knots map to the leader's knots lies on the leader's pieces,
/// not a few roundings past them. An end the map does not take exactly keeps `box_st`'s
/// rounded end, which holds the exact one, so the other end stays exact (a box at the start
/// of a net reparameterized onto `[0, 3]` starts at the leader's start, though its other
/// end is rounded).
pub fn st_of(d: &GnDefFace<'_>, ua: f64, ub: f64, va: f64, vb: f64) -> Result<(Ivl, Ivl)> {
    let (s, t) = box_st(d, ua, ub, va, vb)?;
    let (pa, pb) = if d.swapped { (va, vb) } else { (ua, ub) };
    let at = |p: f64| exact_image(d.a[0], d.b[0], p);
    // the ends of s from the low end of p and the high one (a falling map swaps them)
    let (from_a, from_b) = (at(pa), at(pb));
    let (lo, hi) = if d.b[0] < 0.0 {
        (from_b, from_a)
    } else {
        (from_a, from_b)
    };
    Ok((Ivl::new(lo.unwrap_or(s.lo), hi.unwrap_or(s.hi)), t))
}

/// The cuts a sweep of the round `d` takes at its leader's knots, and whether they are in
/// its v (its s along v, `swapped`) or its u: about each knot inside the leader's domain,
/// the parameter whose s ([`st_of`]'s) is the knot where the map is exact, else one just
/// below it in s and one just above, a few ulps off, each walked to its own side (a
/// parameter whose s is past the knot does not cut the box before it). A box between two
/// cuts then lies on one piece of the leader (where the definition is smooth), but one a
/// few roundings wide about a knot the map does not take exactly.
#[must_use]
pub fn leader_cuts(d: &GnDefFace<'_>) -> (bool, Vec<f64>) {
    // the most steps of an ulp or two (of the parameter or of s, the larger) from a knot's
    // parameter to a cut (box_st rounds a few times)
    const STEPS: usize = 64;
    let l = &d.leader;
    let inner = l.u.get(l.p + 1..l.n).unwrap_or(&[]);
    let mut cuts = Vec::new();
    let slope = d.b[0];
    for (i, &knot) in inner.iter().enumerate() {
        if i > 0 && inner.get(i - 1) == Some(&knot) {
            continue;
        }
        let p = (knot - d.a[0]) / slope;
        // a parameter whose s lies on the knot or above it (`above`), or on it or below it
        let side = |x: f64, above: bool| {
            st_of(d, x, x, x, x).is_ok_and(|(s, _)| if above { s.lo >= knot } else { s.hi <= knot })
        };
        let walk = |up: bool| {
            // up the parameter is up in s where the map rises
            let above = up == (slope > 0.0);
            let mut x = p;
            for _ in 0..STEPS {
                if x.is_finite() && side(x, above) {
                    return Some(x);
                }
                // a step of one or two ulps of the parameter, or of s over the slope where
                // that is larger (a parameter near zero with s far from it: an ulp of the
                // parameter moves s by less than its own ulp)
                let step = cmax(
                    x.abs().max(f64::MIN_POSITIVE) * f64::EPSILON,
                    knot.abs() * f64::EPSILON / slope.abs(),
                );
                x = if up { x + step } else { x - step };
            }
            None
        };
        if let (Some(lo), Some(hi)) = (walk(false), walk(true)) {
            cuts.push(lo);
            cuts.push(hi);
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    (d.swapped, cuts)
}

/// Whether the round `d` over its net `net` is read by its rows: the net's domain along s,
/// as [`st_of`] maps it, lies on the leader's knots. A map that takes an end of the net past
/// the leader's ends, even by a rounding (as a reparameterized round's or an offset's map
/// may), leaves a box there that no leaf holds and that the direct enclosure refuses (a box
/// past the leader's knots); such a round is read on its net. A linear law can use
/// its one polynomial span past its ends if the law permits extrapolation.
#[must_use]
pub fn on_the_leader(d: &GnDefFace<'_>, net: &Nurbs) -> bool {
    let (knots, p, n) = if d.swapped {
        (&net.v, net.q, net.nv)
    } else {
        (&net.u, net.p, net.nu)
    };
    let l = &d.leader;
    let (Some(&lo), Some(&hi), Some(&first), Some(&last)) =
        (knots.get(p), knots.get(n), l.u.get(l.p), l.u.get(l.n))
    else {
        return false;
    };
    st_of(d, lo, hi, lo, hi).is_ok_and(|(s, _)| s.lo >= first && s.hi <= last && d.law_covers(s))
}

/// Whether the round `d`'s feet stay on its supports' domains as its seeds lay them out (the
/// feet's `(u, v)` on each support over s, which every station's solve starts from): each
/// seed's control points, enclosed, inside its support's net's domain in every direction
/// the support's kind does not continue past it ([`super::super::certificate::EndContinuation`]).
/// A round whose feet run past such an end (a round across a cylinder's seam: a cylinder
/// continues along its lines only) has no definition the feet's enclosure proves there,
/// however short the part of s: a cell there is never proved on it and is cut again and
/// again (on `blend_seam_band`'s centred hole of radius 0.5, 6 003 refusals of a foot past
/// its support's end before the test was stopped at 902 s). Such a round is read on its net,
/// as one whose map leaves its leader's knots is ([`on_the_leader`]).
#[must_use]
pub fn feet_on_supports(d: &GnDefFace<'_>) -> bool {
    (0..2).all(|i| {
        let (Some(seed), Some(n), Some(ends)) = (d.def.seed(i), d.sup_n.get(i), d.ends.get(i))
        else {
            return false;
        };
        let Ok(c) = NurbsCurve::of(seed) else {
            return false;
        };
        let (u0, u1) = (knot(&n.u, n.p as isize), knot(&n.u, n.nu as isize));
        let (v0, v1) = (knot(&n.v, n.q as isize), knot(&n.v, n.nv as isize));
        c.pw.chunks_exact(4).all(|p| match *p {
            [xw, yw, _, w] => {
                let (x, y) = (Ivl::from(xw) / Ivl::from(w), Ivl::from(yw) / Ivl::from(w));
                (ends.u || (x.lo >= u0 && x.hi <= u1)) && (ends.v || (y.lo >= v0 && y.hi <= v1))
            }
            _ => false,
        })
    })
}
