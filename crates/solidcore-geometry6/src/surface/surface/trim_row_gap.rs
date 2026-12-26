// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Same-parameter distance bounds for trims along rows of a B-spline net.
//! Surface intersections and B-rep trim queries use the same geometric proof.
pub(crate) use ::solidcore_geometry4::surface::surface::trim_row_gap::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{Nurbs, NurbsMemo};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::BSplineSurface;

use super::exact_pieces::exact_nurbs_curve_data;

/// Bound the gap from an affine UV segment to a B-spline curve at equal parameters.
/// The caller supplies the exact endpoints of its affine trim. Only a
/// piece of a net row with the curve's structure is covered here.
pub fn affine_row_trim_gap_bound(
    k: &Kernel,
    surface: &BSplineSurface,
    curve: &Curve,
    [a, b]: [Point2; 2],
    range: [f64; 2],
) -> Result<Option<f64>> {
    let CurveKind::BSpline(spline) = curve.kind() else {
        return Ok(None);
    };
    let Ok((cn, _, _, _, _)) = exact_nurbs_curve_data(spline, false) else {
        return Ok(None);
    };
    let [lo, hi] = range;
    let wn = NurbsCurve {
        p: 1,
        n: 2,
        u: vec![lo, lo, hi, hi],
        pw: vec![a.x, a.y, 0.0, 1.0, b.x, b.y, 0.0, 1.0],
    };
    let Some(stored) = surface.gw_nurb() else {
        return Ok(None);
    };
    let net = NurbsMemo::of(k, surface)?;
    // The memo's knot reader groups close but distinct values. Only use
    // this proof when it still describes the stored surface exactly.
    if stored.u_knots() != net.u.as_slice() || stored.v_knots() != net.v.as_slice() {
        return Ok(None);
    }
    row_piece_trim_gap_bound(k, &cn, &wn, &net, range)
}

/// Not upstream (#22273): at equal parameters, a trim along a piece of a row, under a curve
/// with that piece's structure (a circle a boolean split, on its cylinder's end row):
/// [`row_piece_gap_bound`] on the net, or on the net with `u` and `v` swapped
/// ([`swapped_uv`]). `Ok(None)` where neither applies.
///
/// # Errors
///
/// The kernel's cancelled status, polled as [`row_piece_gap_bound`] works through the row.
pub fn row_piece_trim_gap_bound(
    k: &Kernel,
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    [lo, hi]: [f64; 2],
) -> Result<Option<f64>> {
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return Ok(None);
    }
    if cn.pw.len() != 4 * cn.n || wn.pw.len() != 4 * wn.n {
        return Ok(None);
    }
    if let Some(bound) = row_piece_gap_bound(k, cn, wn, net, [lo, hi]).transpose()? {
        return Ok(Some(bound));
    }
    let Some((net, wn)) = swapped_uv(k, net, wn)? else {
        return Ok(None);
    };
    row_piece_gap_bound(k, cn, &wn, &net, [lo, hi]).transpose()
}

/// Not upstream (#22273): a bound at equal parameters for a trim of degree 1
/// along a piece `[u_lo, u_hi]` of a row of the net `net` (its first or last row, [`end_row`],
/// or the row at the trim's `v` of a net of degree 1 in `v` with two rows), under a curve with
/// the structure of that piece rather than of the whole row: a circle a boolean split at the
/// vertices where it meets the other operand, on the end row of its cylinder, whose net row is
/// the whole circle. `W(s)` runs from `(u_a, v)` to `(u_b, v)` (weights 1), and `range` is the
/// whole domain of the trim and of the curve.
///
/// The row is the rational curve of the row's homogeneous control points (at a row of a net of
/// two rows, `(1 - β) H_i0 + β H_i1`, `β` the fraction of `v`: the net is linear in `v` in
/// homogeneous space), a chain of rational Bézier segments over the net's `u` knots. Restricted
/// to `[u_lo, u_hi]` it is the chain of the segments it meets, each cut to its part `[x, y]`
/// there: the homogeneous points of a Bézier segment of degree `p` restricted to its local
/// parameters `[τ_x, τ_y]` are its blossom `b(τ_x^(p - i), τ_y^i)`, `i = 0..p` (de Casteljau,
/// with `τ_y` at `i` of its levels), and the piece at its own local parameter `σ` is the
/// segment at `τ_x + σ (τ_y - τ_x)`, linear in `u`. Enclosed in outward-rounded interval
/// arithmetic from the exact `τ`s, so the piece's points `Q_k` and weights `b_k` enclose those
/// of the exact restriction.
///
/// The curve's segment `j` (points `P_k`, weights `a_k > 0`) is compared with the piece's `j`-th
/// (for a trim running against `u`, the `j`-th from the end, reversed) at equal local parameter
/// `σ`. With `B_k = B_k(σ) >= 0` summing to 1, `A = Σ B_k a_k`, `X = Σ B_k a_k P_k / A` and
/// `Y = Σ B_k b_k Q_k / Σ B_k b_k` (so `Σ B_k b_k (Q_k - Y) = 0`), for any real `c`,
/// `X - Y = Σ B_k a_k (P_k - Q_k) / A + Σ B_k (a_k - c b_k) (Q_k - Y) / A`, so
/// `|X - Y| <= max_k |P_k - Q_k| + max_k (|a_k - c b_k| / a_k) diam(Q)`, `Y` being in the hull
/// of the `Q_k`. `c` is taken as `a_0` over the middle of `b_0`'s enclosure, so weights equal up
/// to one factor (two homogeneous forms of one rational segment) leave only their rounding.
/// `ψ` maps each piece segment's fraction onto the curve segment's,
/// and the bound adds the curve's speed times how far `ψ` slips at the knots ([`psi_shift`],
/// over the piece's knots `u_lo, .., u_hi`). `None` where it does not apply: the row or the
/// curve not a chain of Bézier segments, the two of different degrees or numbers of segments,
/// or a term not finite. The kernel's cancel token is polled before each of the row's
/// segments is cut and before each of the curve's segments is compared, and a cancellation
/// is `Some(Err(..))`, the kernel's cancelled status, never a missing bound (`None`).
fn row_piece_gap_bound(
    k: &Kernel,
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    [lo, hi]: [f64; 2],
) -> Option<Result<f64>> {
    let p = cn.p;
    if !(p > 0 && net.p == p && wn.p == 1 && wn.n == 2 && wn.pw.len() == 8) {
        return None;
    }
    if cn.pw.len() != 4 * cn.n || net.pw.len() != 4 * net.nu * net.nv {
        return None;
    }
    let ends =
        |k: &[f64], p: usize, n: usize| -> Option<[f64; 2]> { Some([*k.get(p)?, *k.get(n)?]) };
    if ends(&wn.u, wn.p, wn.n)? != [lo, hi] || ends(&cn.u, cn.p, cn.n)? != [lo, hi] {
        return None;
    }
    let raw = |pw: &[f64], i: usize| -> Option<[f64; 4]> {
        let s = pw.get(4 * i..4 * i + 4)?;
        Some([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?])
    };
    let curve = (0..cn.n)
        .map(|i| {
            let s = raw(&cn.pw, i)?;
            let [_, _, _, w] = s;
            Some((point_of(s)?, w))
        })
        .collect::<Option<Vec<_>>>()?;
    let ([u_a, v_a, _, w_a], [u_b, v_b, _, w_b]) = (raw(&wn.pw, 0)?, raw(&wn.pw, 1)?);
    let (Some(&nu0), Some(&nu1), Some(&nv0), Some(&nv1)) =
        (net.u.first(), net.u.last(), net.v.first(), net.v.last())
    else {
        return None;
    };
    let rev = u_a > u_b;
    let (u_lo, u_hi) = if rev { (u_b, u_a) } else { (u_a, u_b) };
    if !(w_a == 1.0 && w_b == 1.0 && v_a == v_b && nu0 <= u_lo && u_lo < u_hi && u_hi <= nu1) {
        return None;
    }
    if !(bezier_chain(&cn.u, p, cn.n) && bezier_chain(&net.u, p, net.nu)) {
        return None;
    }
    // (the row's homogeneous control points, enclosed)
    let hom = |[x, y, z, w]: [f64; 4]| -> Option<[Ivl; 4]> {
        (x.is_finite() && y.is_finite() && z.is_finite() && w.is_finite() && w > 0.0)
            .then(|| [Ivl::from(x), Ivl::from(y), Ivl::from(z), Ivl::from(w)])
    };
    let row: Vec<[Ivl; 4]> = if net.q == 1 && bezier_chain(&net.v, 1, net.nv) {
        if !(nv0 <= v_a && v_a <= nv1) {
            return None;
        }
        // A degree-one B-spline is the linear blend of the two active
        // controls on this knot span. At an interior knot either span
        // gives their shared row; at the last knot use the last span.
        let i = net.v.partition_point(|&v| v <= v_a).checked_sub(1)?;
        let i = i.min(net.nv.checked_sub(1)?);
        let left = *net.v.get(i)?;
        let right = *net.v.get(i + 1)?;
        let beta = (Ivl::from(v_a) - Ivl::from(left)) / (Ivl::from(right) - Ivl::from(left));
        let beta = Ivl::new(beta.lo.max(0.0), beta.hi.min(1.0));
        if beta.lo.is_nan() || beta.hi.is_nan() || beta.lo > beta.hi {
            return None;
        }
        let one_less = Ivl::from(1.0) - beta;
        (0..net.nu)
            .map(|j| {
                let end = j * net.nv + i;
                let h0 = hom(raw(&net.pw, end.checked_sub(1)?)?)?;
                let h1 = hom(raw(&net.pw, end)?)?;
                Some(blend4(h0, h1, one_less, beta))
            })
            .collect::<Option<Vec<_>>>()?
    } else {
        end_row(net, v_a)?
            .into_iter()
            .map(|i| hom(raw(&net.pw, i)?))
            .collect::<Option<Vec<_>>>()?
    };
    // (a trim whose end is a rounding off one of the row's knots, as a trim along a piece
    // between two of a screw wall's stations can be, is compared as the trim between those
    // knots, and the bound adds the row's speed times how far an end moved: `W(s)` and the
    // moved trim's `W'(s)` are both linear in `s`, so `|W(s) - W'(s)|` is at most the larger
    // end move, and both lie on the row between the outermost of their ends, where
    // `|S(W) - S(W')|` is at most the row's speed there ([`row_speed`]) times that. Cut at the
    // trim's own ends, the piece would start or end with a segment a rounding wide, and its
    // segments would no longer face the curve's)
    let mut breaks = net.u.clone();
    breaks.dedup();
    let (trim_lo, trim_hi) = (u_lo, u_hi);
    let snapped = |u: f64| -> f64 {
        breaks
            .iter()
            .copied()
            .find(|&r| r != u && (r - u).abs() <= ROW_KNOT_SNAP * r.abs().max(1.0))
            .unwrap_or(u)
    };
    let (u_lo, u_hi) = (snapped(u_lo), snapped(u_hi));
    if !(nu0 <= u_lo && u_lo < u_hi && u_hi <= nu1) {
        return None;
    }
    let slip = (u_lo - trim_lo).abs().max((u_hi - trim_hi).abs());
    // (the row restricted to `[u_lo, u_hi]`: each segment it meets, cut to its part there,
    // and the piece's distinct knots)
    let mut piece: Vec<[Ivl; 4]> = Vec::new();
    let mut piece_knots = vec![u_lo];
    for (j, pair) in breaks.windows(2).enumerate() {
        if let Err(e) = k.check_cancelled(OP) {
            return Some(Err(e));
        }
        let (&[r0, r1], Some(seg)) = (pair, row.get(j * p..=j * p + p)) else {
            return None;
        };
        let (x, y) = (r0.max(u_lo), r1.min(u_hi));
        if x >= y {
            continue;
        }
        let cut: Vec<[Ivl; 4]> = if x == r0 && y == r1 {
            seg.to_vec()
        } else {
            let span = Ivl::from(r1) - Ivl::from(r0);
            if !span.is_positive() {
                return None;
            }
            // (`τ_x` exactly 0 at the segment's start, `τ_y` exactly 1 at its end)
            let tx = if x == r0 {
                Ivl::from(0.0)
            } else {
                (Ivl::from(x) - Ivl::from(r0)) / span
            };
            let ty = if y == r1 {
                Ivl::from(1.0)
            } else {
                (Ivl::from(y) - Ivl::from(r0)) / span
            };
            (0..=p)
                .map(|i| {
                    let mut pts = seg.to_vec();
                    for level in 0..p {
                        let tau = if level < i { ty } else { tx };
                        let rest = Ivl::from(1.0) - tau;
                        for m in 0..p - level {
                            let (a, b) = (*pts.get(m)?, *pts.get(m + 1)?);
                            *pts.get_mut(m)? = blend4(a, b, rest, tau);
                        }
                    }
                    pts.first().copied()
                })
                .collect::<Option<Vec<_>>>()?
        };
        // (each segment after the first starts at the last point of the one before)
        let skip = usize::from(!piece.is_empty());
        piece.extend(cut.into_iter().skip(skip));
        piece_knots.push(y);
    }
    if piece.len() != cn.n {
        return None;
    }
    // (the piece's points, enclosed, with their weights)
    let piece: Vec<(V3<Ivl>, Ivl)> = piece
        .into_iter()
        .map(|[x, y, z, w]| {
            w.is_positive().then(|| {
                (
                    V3 {
                        x: x / w,
                        y: y / w,
                        z: z / w,
                    },
                    w,
                )
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let facing = |k: usize| -> Option<(V3<Ivl>, Ivl)> {
        piece
            .get(if rev { cn.n.checked_sub(1 + k)? } else { k })
            .copied()
    };
    let mut worst = 0.0_f64;
    for j in 0..cn.n.checked_sub(1)?.checked_div(p)? {
        if let Err(e) = k.check_cancelled(OP) {
            return Some(Err(e));
        }
        let seg = curve.get(j * p..=j * p + p)?;
        let (&(_, a0), (_, b0)) = (seg.first()?, facing(j * p)?);
        let c = a0 / b0.mid();
        if !(c.is_finite() && c > 0.0) {
            return None;
        }
        let (mut points, mut weights, mut diam) = (0.0_f64, 0.0_f64, 0.0_f64);
        for (i, &(pk, ak)) in seg.iter().enumerate() {
            let (qk, bk) = facing(j * p + i)?;
            points = points.max(norm_upper(minus(pk, qk))?);
            let off = Ivl::from((Ivl::from(ak) - Ivl::from(c) * bk).mag()) / Ivl::from(ak);
            weights = weights.max(off.hi);
            for other in 0..=p {
                diam = diam.max(norm_upper(minus(qk, facing(j * p + other)?.0))?);
            }
        }
        let bound = (Ivl::from(points) + Ivl::from(weights) * Ivl::from(diam)).hi;
        worst = worst.max(bound);
    }
    let shift = psi_shift(&cn.u, &piece_knots, [u_lo, u_hi], [lo, hi], rev)?;
    if shift > 0.0 {
        let lip = row_lipschitz(&curve, &cn.u, p)?;
        worst = (Ivl::from(worst) + Ivl::from(lip) * Ivl::from(shift)).hi;
    }
    if slip > 0.0 {
        let reach = [trim_lo.min(u_lo), trim_hi.max(u_hi)];
        let speed = row_speed(&row, &breaks, p, reach)?;
        worst = (Ivl::from(worst) + Ivl::from(speed) * Ivl::from(slip)).hi;
    }
    worst.is_finite().then_some(Ok(worst))
}

/// The net `net` with `u` and `v` swapped, `S'(a, b) = S(b, a)`, and the trim `wn` with its
/// two coordinates swapped, `W'(s) = (v(s), u(s))`, so that `S'(W'(s)) = S(W(s))` at every
/// `s` (the data copied, nothing computed), for a trim-gap proof. `None` for
/// data whose sizes do not agree.
pub fn swapped_uv(
    k: &Kernel,
    net: &Nurbs,
    wn: &NurbsCurve,
) -> Result<Option<(Nurbs, NurbsCurve)>> {
    if net.pw.len() != 4 * net.nu * net.nv || wn.pw.len() != 4 * wn.n {
        return Ok(None);
    }
    let mut pw = Vec::new();
    for j in 0..net.nv {
        k.check_cancelled(OP)?;
        for i in 0..net.nu {
            let offset = 4 * (i * net.nv + j);
            let Some(point) = net.pw.get(offset..offset + 4) else {
                return Ok(None);
            };
            pw.extend_from_slice(point);
        }
    }
    let mut tw = Vec::new();
    for c in wn.pw.chunks_exact(4) {
        if let [x, y, z, w] = *c {
            tw.extend_from_slice(&[y, x, z, w]);
        }
    }
    let net = Nurbs {
        p: net.q,
        q: net.p,
        nu: net.nv,
        nv: net.nu,
        u: net.v.clone(),
        v: net.u.clone(),
        pw,
    };
    let wn = NurbsCurve {
        pw: tw,
        ..wn.clone()
    };
    Ok(Some((net, wn)))
}
