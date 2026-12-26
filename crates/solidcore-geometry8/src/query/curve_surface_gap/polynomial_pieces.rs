// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap::polynomial_pieces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::polynomial_pieces::*;
use crate::methods::*;

use super::{NetSurface, CLOSE_ABSOLUTE, CLOSE_RELATIVE, MAX_DEPTH, MAX_PIECES, OP};
use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{ders_basis_into, knot, span, Nurbs, MAX_STACK_DEG};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::Surface;
use crate::Result;

/// The bound of one piece `[a, b]` from its cells' quotients: `(end values, bound)`, or
/// `None` where the piece is not inside one knot span of each curve, its UV values leave
/// the net or reach into more than [`MAX_CELLS`] cells, or a denominator is not proved
/// positive.
fn polynomial_piece(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    s: &NetSurface,
    a: f64,
    b: f64,
    map: Option<Reparam>,
) -> Option<(f64, f64)> {
    let m = 0.5 * (a + b);
    let (da, db) = (Ivl::from(a) - Ivl::from(m), Ivl::from(b) - Ivl::from(m));
    let rho = da.mag().max(db.mag());
    let within_at = |n: &NurbsCurve, x: f64| {
        let k = span(&n.u, n.p, n.n, x);
        (knot(&n.u, k as isize) <= a && b <= knot(&n.u, k as isize + 1)).then_some(k)
    };
    let within = |n: &NurbsCurve| within_at(n, m);
    // (a piece a ulp wide, its middle rounded onto its end `b`, is its span's from `a`)
    let kw = match map {
        None => within(wn)?,
        Some(_) => within(wn).or_else(|| within_at(wn, a))?,
    };
    let c = match map {
        None => curve_taylor(cn, within(cn)?, m),
        Some(r) => {
            // `C(φ(t))`, `φ(t) = at + slope δ`: the span's Taylor coefficients about `at`
            // times `slope^j`, for `φ`'s values over the piece (enclosed) inside one knot
            // span of `C` and inside `[lo, hi]`
            let slope = Ivl::from(r.slope);
            // (a constant map's one value exactly: the sum would round it out a ulp)
            let image = if r.slope == 0.0 {
                Ivl::from(r.at)
            } else {
                (Ivl::from(r.at) + slope * da).hull(Ivl::from(r.at) + slope * db)
            };
            let k = span(&cn.u, cn.p, cn.n, r.at);
            let inside = knot(&cn.u, k as isize) <= image.lo
                && image.hi <= knot(&cn.u, k as isize + 1)
                && r.lo <= image.lo
                && image.hi <= r.hi;
            if !(inside && image.is_finite()) {
                return None;
            }
            let mut c = curve_taylor(cn, k, r.at);
            for comp in &mut c {
                let mut power = Ivl::from(1.0);
                for coefficient in comp.iter_mut() {
                    *coefficient = *coefficient * power;
                    power = power * slope;
                }
            }
            c
        }
    };
    let w = curve_taylor(wn, kw, m);
    let [wu, wv, _, ww] = &w;
    let uv_over = |x: Ivl| (at(wu, x) / at(ww, x), at(wv, x) / at(ww, x));
    let (bu, bv) = (quotient_range(wu, ww, rho), quotient_range(wv, ww, rho));
    if !(bu.is_finite() && bv.is_finite()) {
        return None;
    }
    let net = &s.net;
    let us = spans_over(&net.u, net.p, net.nu, bu.lo, bu.hi)?;
    let vs = spans_over(&net.v, net.q, net.nv, bv.lo, bv.hi)?;
    if us.len() * vs.len() > MAX_CELLS {
        return None;
    }
    // A box past the net's end (a seam or boundary on the face's edge, its parameters a ulp
    // out): past the end the cells' polynomials are the end span's continued, `S~`, and the
    // surface is read at the clamped point, within `NetSurface::partials`' slack of `S~`
    // (none where the surface is a line in that direction); that refuses a box too far past.
    let past = |knots: &[f64], p: usize, n: usize, x: Ivl| {
        x.lo < knot(knots, p as isize) || x.hi > knot(knots, n as isize)
    };
    let slack = if past(&net.u, net.p, net.nu, bu) || past(&net.v, net.q, net.nv, bv) {
        let w0 = V3 {
            x: bu,
            y: bv,
            z: zero(),
        };
        s.partials(&[w0], 1, 0).ok()?.1
    } else {
        0.0
    };
    let ends_at = [uv_over(da), uv_over(db)];
    let (u0, v0) = (bu.mid(), bv.mid());
    // A UV curve of degree 1 (a line, or a rational one: `u = (a0 + a1 δ) / (b0 + b1 δ)`,
    // monotone where its denominator is positive) reaches each cell over one interval of
    // `δ`, enclosed by `linear_preimage`; each cell's polynomial is bounded over that part
    // alone, so a piece across a knot line closes as one on either side of it would. Any
    // other curve's cells are each bounded over the whole piece.
    let linear = wu.len() <= 2 && wv.len() <= 2 && ww.len() <= 2 && range(ww, rho).lo > 0.0;
    let limits = |knots: &[f64], p: usize, n: usize, k: usize| {
        let (a, b) = (knot(knots, k as isize), knot(knots, k as isize + 1));
        // (the end cells run on past the net's ends, see above)
        let a = (a > knot(knots, p as isize)).then_some(a);
        let b = (b < knot(knots, n as isize)).then_some(b);
        (a, b)
    };
    let mut bound = 0.0_f64;
    let mut ends = [f64::INFINITY; 2];
    for &ku in &us {
        for &kv in &vs {
            let part = if linear {
                let (ua, ub) = limits(&net.u, net.p, net.nu, ku);
                let (va, vb) = limits(&net.v, net.q, net.nv, kv);
                let part = linear_preimage(wu, ww, ua, ub, [-rho, rho]);
                part.and_then(|p| linear_preimage(wv, ww, va, vb, p))
            } else {
                Some([-rho, rho])
            };
            let Some(part) = part else {
                // (no t of the piece has W(t) in this cell)
                continue;
            };
            let cell = cell_quotient(net, (ku, kv), (u0, v0), &c, &w);
            bound = bound.max(cell.bound_over(part)?);
            let holds = |x: Ivl, k: usize, knots: &[f64]| {
                knot(knots, k as isize) <= x.lo && x.hi <= knot(knots, k as isize + 1)
            };
            for ((e, (eu, ev)), d) in ends.iter_mut().zip(ends_at).zip([da, db]) {
                if holds(eu, ku, &net.u) && holds(ev, kv, &net.v) {
                    *e = e.min(cell.at(d)?);
                }
            }
        }
    }
    // (an end whose value no cell holds alone, on a knot line within rounding, is taken at
    // 0: the scale only decides when a piece is closed, never the bound)
    let ends = ends
        .into_iter()
        .map(|e| if e.is_finite() { e } else { 0.0 })
        .fold(0.0_f64, f64::max);
    let bound = (Ivl::from(bound) + Ivl::from(slack)).hi;
    (bound.is_finite() && bound >= 0.0).then_some((ends, bound))
}

/// A proved upper bound on `sup_s dist(S(W(s)), C([edge]))` over `s` in `trim`: how far the
/// surface's image of the UV curve `W` (over its own interval) runs from the curve `C` over
/// `edge`, whatever the two parameterisations.
///
/// For any map `φ` of `trim` into `edge`, `dist(S(W(s)), C([edge])) ≤ |C(φ(s)) − S(W(s))|`,
/// so each piece is bounded as [`polynomial_piece`] bounds it with `C` read through an
/// affine `φ` ([`Reparam`]): the line between the parameters of the points of `C` nearest
/// the piece's two ends (found by [`nearest_parameter`] from the normalised map
/// `edge.lo + (s − trim.lo) / |trim| |edge|`, or from the parent piece's line), pulled in by
/// a few ulps about its middle so its enclosed values stay inside one knot span of `C` and
/// inside `edge`. The first pieces end at every knot of `W` inside `trim`; a piece whose line
/// runs across a knot of `C` is cut where the nearest point is at that knot
/// ([`knot_preimage`]). The bound holds for whatever `φ` the guesses give; they decide only
/// how tight it is.
///
/// A piece whose bound is at most `accept` is closed at once, so a result at most `accept`
/// says only that (the distance is no larger). Any other piece is closed once its bound is
/// within `CLOSE_RELATIVE` of its end values (or within `floor` or `CLOSE_ABSOLUTE` of
/// them), and is bisected until then: above `accept` the result stands that close above
/// the largest `|C(φ(s)) − S(W(s))|` at the pieces' ends, each the distance to a point of
/// `C` the guesses found near.
///
/// `None` when the distance is not enclosed: a surface that is not a NURBS net or whose net
/// is not parameterised as the surface, an empty, unordered or not finite range or one past
/// either curve's domain, a `W` that cannot be evaluated, or a piece that does not close
/// before `MAX_DEPTH` or `MAX_PIECES` (its bound may stand far above the distance: a loose
/// bound is not returned). On the last piece the budget allows, the constant maps at its
/// two ends are tried beside the line.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
#[allow(clippy::too_many_arguments)]
pub fn trim_distance_bound(
    k: &Kernel,
    curve: &BSplineCurve,
    edge: [f64; 2],
    uv: &BSplineCurve,
    trim: [f64; 2],
    surface: &Surface,
    floor: f64,
    accept: f64,
) -> Result<Option<f64>> {
    k.check_cancelled(OP)?;
    let ([elo, ehi], [lo, hi]) = (edge, trim);
    let ordered = |a: f64, b: f64| a.is_finite() && b.is_finite() && a < b;
    if !(ordered(elo, ehi) && ordered(lo, hi) && floor.is_finite() && floor >= 0.0) {
        return Ok(None);
    }
    let accept = if accept >= 0.0 { accept } else { 0.0 };
    let mut probe = Vec::new();
    for t in [lo, 0.5 * (lo + hi), hi] {
        let Ok(w) = uv.evaluate_point(t) else {
            return Ok(None);
        };
        probe.push(Point2::new(w.x, w.y));
    }
    // (a copy with a cache slot and NURB cells of its own: a NURB or cache the bound makes
    // stays on the copy, so measuring leaves the B-rep's surface as it was)
    let mut surface = surface.clone_for_evaluation()?;
    surface.detach_for_edit();
    let Some(net) = NetSurface::of(k, &surface, &probe)? else {
        return Ok(None);
    };
    // (#20643 review: the pieces bound the net's image; a cone's distance off its net is
    // taken off `accept` and added to the result, rounded up)
    let Some(off) = super::cone_net_offset(k, &surface, &net, Some(uv))? else {
        return Ok(None);
    };
    let accept = if off > 0.0 {
        (Ivl::from(accept) - Ivl::from(off)).lo.max(0.0)
    } else {
        accept
    };
    let (Some(cn), Some(wn)) = (stored_nurbs(curve), stored_nurbs(uv)) else {
        return Ok(None);
    };
    let within = |n: &NurbsCurve, a: f64, b: f64| match (n.u.get(n.p), n.u.get(n.n)) {
        (Some(&d0), Some(&d1)) => d0 <= a && b <= d1,
        _ => false,
    };
    if !(within(&cn, elo, ehi) && within(&wn, lo, hi)) {
        return Ok(None);
    }
    // the parameter on `C` of the point nearest `S(W(s))`, from `guess`
    let nearest = |s: f64, guess: f64| -> Result<Option<f64>> {
        let Ok(w) = uv.evaluate_point(s) else {
            return Ok(None);
        };
        let Ok(p) = surface.evaluate_point(k, Point2::new(w.x, w.y)) else {
            return Ok(None);
        };
        Ok(Some(nearest_parameter(&cn, [p.x, p.y, p.z], guess, edge)))
    };
    // `|C(t) − S(W(s))|` in plain floating point (`None` where either is not evaluated)
    let gap_at = |s: f64, t: f64| -> Result<Option<f64>> {
        let Ok(w) = uv.evaluate_point(s) else {
            return Ok(None);
        };
        let Ok(p) = surface.evaluate_point(k, Point2::new(w.x, w.y)) else {
            return Ok(None);
        };
        Ok(point_and_tangent(&cn, t).map(|(c, _)| {
            let d = [c[0] - p.x, c[1] - p.y, c[2] - p.z];
            crate::geom::vector3d::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
        }))
    };
    let normalised = |s: f64| elo + (s - lo) / (hi - lo) * (ehi - elo);
    let mut cuts: Vec<f64> = wn.u.iter().copied().filter(|&x| lo < x && x < hi).collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    if cuts.len() + 1 > MAX_PIECES {
        return Ok(None);
    }
    let mut ends = vec![lo];
    ends.extend(cuts);
    ends.push(hi);
    let mut images = Vec::new();
    for &s in &ends {
        let Some(t) = nearest(s, normalised(s))? else {
            return Ok(None);
        };
        images.push(t);
    }
    let mut stack: Vec<(f64, f64, f64, f64, u32)> = ends
        .windows(2)
        .zip(images.windows(2))
        .filter_map(|pair| match pair {
            ([a, b], [ta, tb]) => Some((*a, *b, *ta, *tb, 0)),
            _ => None,
        })
        .rev()
        .collect();
    let mut worst = 0.0_f64;
    let mut made = stack.len();
    while let Some((a, b, ta, tb, depth)) = stack.pop() {
        k.check_cancelled(OP)?;
        let mid = 0.5 * (a + b);
        let last = depth >= MAX_DEPTH || !(a < mid && mid < b) || made + 2 > MAX_PIECES;
        // a knot of `C` strictly inside the line's values: cut the piece there
        let (t0, t1) = (ta.min(tb), ta.max(tb));
        let knot_inside = cn.u.iter().copied().find(|&x| t0 < x && x < t1);
        if let (Some(x), false) = (knot_inside, last) {
            let Some(s) = knot_preimage(&nearest, (a, ta), (b, tb), x)? else {
                return Ok(None);
            };
            if a < s && s < b {
                // (a cut at a knot is a first cut, as `W`'s knots are: it does not deepen
                // the piece, and each side has fewer of `C`'s knots inside)
                made += 1;
                stack.push((s, b, x, tb, depth));
                stack.push((a, s, ta, x, depth));
                continue;
            }
        }
        // the line through `(a, ta)` and `(b, tb)`, flattened about its middle by a few ulps
        // so its enclosed values stay inside `[ta, tb]` (a knot span of `C`, inside `edge`)
        let at = 0.5 * (ta + tb);
        let half = 0.5 * (tb - ta).abs() - MARGIN_ULPS * f64::EPSILON * at.abs();
        let slope = if half > 0.0 {
            (half / (0.5 * (b - a))).copysign(tb - ta)
        } else {
            0.0
        };
        let map = Reparam {
            at,
            slope,
            lo: elo,
            hi: ehi,
        };
        // (a piece a ulp wide the line is refused for, its values a few ulps across a knot
        // of `C`, is read through the constant map at the line's middle: any map holds)
        // the line, and on a piece the budget would end (or a piece a ulp wide, whose line
        // may be refused for values a few ulps across a knot of `C`) the constant maps at
        // its ends too, the smallest bound kept: any map holds, and where the nearest points
        // jump along `C` over a short piece a constant one is the tighter
        let mut maps = vec![map];
        if last {
            for t in [ta, tb] {
                maps.push(Reparam {
                    at: t,
                    slope: 0.0,
                    ..map
                });
            }
        }
        let bounded = maps
            .into_iter()
            .filter_map(|r| polynomial_piece(&cn, &wn, &net, a, b, Some(r)))
            .min_by(|x, y| x.1.total_cmp(&y.1));
        match bounded {
            Some((_, bound)) if !bound.is_finite() => return Ok(None),
            Some((ends, bound)) => {
                // (the piece's end values, enclosed by a cell alone or taken at 0 on a knot
                // line, with the gaps at its ends in plain floating point: the scale only
                // decides when a piece is closed, never the bound)
                let mut scale = ends;
                for (s, t) in [(a, ta), (b, tb)] {
                    if let Some(g) = gap_at(s, t)? {
                        scale = scale.max(g);
                    }
                }
                let term = (Ivl::from(bound) - Ivl::from(scale)).hi;
                if bound <= accept
                    || term <= (CLOSE_RELATIVE * scale).max(floor).max(CLOSE_ABSOLUTE)
                {
                    worst = worst.max(bound);
                    continue;
                }
                // (a piece the budget ends before its bound closes on its end values says
                // nothing of the distance but that it is below a loose bound: not enclosed)
                if last {
                    return Ok(None);
                }
            }
            None => {
                if last {
                    return Ok(None);
                }
            }
        }
        let Some(tm) = nearest(mid, 0.5 * (ta + tb))? else {
            return Ok(None);
        };
        made += 2;
        stack.push((mid, b, tm, tb, depth + 1));
        stack.push((a, mid, ta, tm, depth + 1));
    }
    if !worst.is_finite() {
        return Ok(None);
    }
    Ok(super::plus_net_offset(worst, off))
}
