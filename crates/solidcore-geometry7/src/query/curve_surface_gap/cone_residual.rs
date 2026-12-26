// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap::cone_residual` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::cone_residual::*;

use super::polynomial_pieces::{
    add_scaled, curve_taylor_with_ders, inverse_factorial, magnitude, mul, range, square_poly,
    stored_nurbs, with_ders_basis, zero, Poly,
};
use super::{AffineCurveEndpoints, OP};
use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::interval::{sin_cos_certified, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{knot, span, Nurbs};
use crate::curve::ellipse::Ellipse;
use crate::geom::certificates::{self, Proof, Rigor};
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::tol::{context_zone_tol_3d, SmallTopoType};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO, EFF_ZERO_DEG};
use crate::surface::cone::Cone;
use crate::Result;

/// Builds the cone context shared across every Bézier piece of [`cone_curve_gap_bound`].
fn cone_curve_ctx(k: &Kernel, cone: &Cone) -> Option<ConeCurveCtx> {
    let rev = &cone.rev;
    let position = &rev.position;
    let (o, x, y, z) = (
        ivl3(position.origin()),
        ivl3(position.x_axis()),
        ivl3(position.y_axis()),
        ivl3(position.z_axis()),
    );
    let axes = [x, y, z];
    let mut g2 = zero();
    for (i, a) in axes.iter().enumerate() {
        for (j, b) in axes.iter().enumerate() {
            let e = dot3(a, b) - Ivl::from(if i == j { 1.0 } else { 0.0 });
            g2 = g2 + e * e;
        }
    }
    let g = g2.sqrt().hi;
    let s1g = (Ivl::from(1.0) + Ivl::from(g)).sqrt();
    let (r0, t) = (cone.base_radius, cone.tan_semi_angle());
    let angles = rev.anal_uv_domain.u_interval();
    let heights = rev.anal_uv_domain.v_interval();
    let (a0, a1, mut h0, mut h1) = (angles.min(), angles.max(), heights.min(), heights.max());
    if ![r0, t, a0, a1].iter().all(|v| v.is_finite()) || h0.is_nan() || h1.is_nan() {
        return None;
    }
    let mut big = a0.abs().max(a1.abs()) + 721.0;
    let angular = if a1 - a0 >= 360.0 - slack(a0.abs() + a1.abs()) {
        // Whole-turn cone: prove that the NURB sweep covers the full polar circle and add the
        // seam-snap angular tear (`seam_reach`) plus conversion slack.
        rev.base.gw_nurb()?;
        let circle = rev.polar_curve()?;
        let table = &rev.polar;
        if !table.has_curve || table.natural_knots.is_empty() || table.angles.is_empty() {
            return None;
        }
        let polar = stored_nurbs(&circle.base)?;
        let reach = seam_reach(k, circle, &polar)?;
        let (&g0, &g1) = (table.angles.first()?, table.angles.last()?);
        let c_anal = circle.anal_domain;
        let turn_slack = slack(
            a0.abs() + a1.abs() + g0.abs() + g1.abs() + c_anal.min().abs() + c_anal.max().abs(),
        );
        let (u_lo, u_hi) = if rev.is_out_of_bounds_enabled() {
            (c_anal.min(), c_anal.max())
        } else {
            (a0.max(c_anal.min()), a1.min(c_anal.max()))
        };
        let nat = circle.base.natural_interval();
        let nurb_domain = rev.base.natural_uv_domain();
        let (sweep_nurb, height_nurb) = if rev.swap_uv {
            (nurb_domain.v_interval(), nurb_domain.u_interval())
        } else {
            (nurb_domain.u_interval(), nurb_domain.v_interval())
        };
        if !(reach < 90.0
            && c_anal.length() >= 360.0 - turn_slack
            && u_hi - u_lo >= 360.0 - turn_slack
            && (g1 - g0).abs() >= 360.0 - turn_slack
            && sweep_nurb.min() <= nat.min()
            && sweep_nurb.max() >= nat.max())
        {
            return None;
        }
        // Restrict heights to the image of the NURB's linear interval when unbounded without
        // linear mapping (`HeightMap::Sign`).
        let linear = rev.is_bounded().ok()?
            || crate::surface::cone::p1::unbounded_maps_linearly(
                cone.inside_out,
                &heights,
                &height_nurb,
            );
        if !linear {
            let (nh0, nh1) = if cone.inside_out {
                (-height_nurb.max(), -height_nurb.min())
            } else {
                (height_nurb.min(), height_nurb.max())
            };
            h0 = h0.max(nh0);
            h1 = h1.min(nh1);
            if h0 > h1 {
                return None;
            }
        }
        if !(h0.is_finite() && h1.is_finite()) {
            return None;
        }
        big = big.max(c_anal.min().abs().max(c_anal.max().abs()) + 721.0);
        let missing = (360.0 - (u_hi - u_lo)).max(0.0);
        ConeAngular::WholeTurn {
            seam_dx_deg: reach + missing + slack(a0.abs() + a1.abs() + 360.0),
        }
    } else {
        ConeAngular::Partial { a0, a1 }
    };
    Some(ConeCurveCtx {
        o,
        axes,
        g,
        s1g,
        r0,
        t,
        angular,
        h0,
        h1,
        big,
    })
}

/// Proved upper bound on the distance from every point of the piecewise rational Bézier curve
/// `cn` over `[lo, hi]` to the cone (or cylinder) `cone` over its STEP domain, in closed form.
///
/// With `F = [X Y Z]` the stored frame, `g ≥ ‖FᵀF − I‖` and `d = C − O`, the surface's
/// exact formula `E(x, v) = O + F (R(v) cos x°, R(v) sin x°, v)`, `R(v) = R0 + t v`, has
/// `C − E = F (Fᵀd − e) + (I − FFᵀ) d`, `e = (R cos x°, R sin x°, v)` (as in
/// [`cone_net_residual`]). Taken at the curve point's own height `v = (Fᵀd)_z` and angle `x`
/// (that of `((Fᵀd)_x, (Fᵀd)_y)`), `|Fᵀd − e| = |ρ − R(v)|`, `ρ` the length of that pair. In
/// homogeneous form, with `c_i = Fᵀ(P_i − O) w_i` and `W = Σ w_i B_i`,
///
/// `|ρ − R(v)| = |N| / (W² (ρ + R(v)))`, `N = c_x² + c_y² − (R0 W + t c_z)²`,
///
/// a polynomial of degree `2p` in Bernstein form ([`super::bernstein_product`]; Farouki and
/// Rajan, "Algorithms for polynomials in Bernstein form", 1988), as `W²` is with positive
/// coefficients: `M = N / W² = ρ² − R²` lies in the hull of the ratios `N_k / (W²)_k`.
/// `ρ + R(v) ≥ R_min + √(R_min² + M_lo)` over the heights `v`, with `R_min > 0`.
///
/// For a partial-turn cone, each Bézier piece's angular sector (under half a turn) is compared
/// against `[a0, a1]`. For a whole-turn cone whose NURB covers its polar circle over a full
/// turn, every angle is reached by the polar converter except the seam-snap window bounded by
/// [`seam_reach`] (`#31025`), so `Δx` is bounded by `seam_reach + slack`. For a multi-piece
/// Bézier chain (such as a full circle NURBS), each overlapping segment (clipped to `[lo, hi]`
/// with [`super::bezier_part`] when partial) is bounded and the largest bound is returned,
/// polling cancellation between spans.
///
/// Returns `Ok(None)` (the bisection decides) for a curve that is not a clamped piecewise
/// Bézier chain of degree at most [`CURVE_MAX_DEGREE`] with positive finite weights, a
/// partial-turn piece spanning half a turn or more, a whole-turn cone without a proved polar
/// seam reach, `R_min ≤ 0`, or a non-finite bound.
///
/// # Errors
///
/// [`crate::SolidError::Cancelled`] when the kernel's cancel token fires during a multi-span
/// Bézier chain traversal.
pub fn cone_curve_gap_bound(
    k: &Kernel,
    cone: &Cone,
    cn: &NurbsCurve,
    [lo, hi]: [f64; 2],
) -> Result<Option<f64>> {
    let p = cn.p;
    if !(lo.is_finite() && hi.is_finite() && lo < hi) || p == 0 || p > CURVE_MAX_DEGREE {
        return Ok(None);
    }
    if cn.pw.len() != 4 * cn.n
        || !crate::surface::surface::trim_row_gap::bezier_chain(&cn.u, p, cn.n)
    {
        return Ok(None);
    }
    let breaks = super::distinct_knots(&cn.u);
    let (Some(&d0), Some(&d1)) = (breaks.first(), breaks.last()) else {
        return Ok(None);
    };
    if !(d0 <= lo && hi <= d1) {
        return Ok(None);
    }
    let Some(ctx) = cone_curve_ctx(k, cone) else {
        return Ok(None);
    };
    let mut worst = 0.0_f64;
    let mut covered = false;
    for (j, span_ends) in breaks.windows(2).enumerate() {
        if j > 0 {
            k.check_cancelled(OP)?;
        }
        let &[t0, t1] = span_ends else {
            return Ok(None);
        };
        if t1 <= lo || t0 >= hi {
            continue;
        }
        let mut pts = Vec::new();
        for i in 0..=p {
            let Some(idx) = j.checked_mul(p).and_then(|v| v.checked_add(i)) else {
                return Ok(None);
            };
            let Some(s) = cn.pw.get(4 * idx..4 * idx + 4) else {
                return Ok(None);
            };
            let (Some(&px), Some(&py), Some(&pz), Some(&wi)) =
                (s.first(), s.get(1), s.get(2), s.get(3))
            else {
                return Ok(None);
            };
            if !(wi.is_finite() && wi > 0.0 && px.is_finite() && py.is_finite() && pz.is_finite()) {
                return Ok(None);
            }
            pts.push([Ivl::from(px), Ivl::from(py), Ivl::from(pz), Ivl::from(wi)]);
        }
        let piece = if lo > t0 || hi < t1 {
            let Some(clipped) = super::bezier_part(&pts, [t0, t1], [lo.max(t0), hi.min(t1)]) else {
                return Ok(None);
            };
            clipped
        } else {
            pts
        };
        let Some(b) = cone_bezier_piece_bound(&ctx, &piece) else {
            return Ok(None);
        };
        worst = worst.max(b);
        covered = true;
    }
    Ok((covered && worst.is_finite()).then_some(worst))
}

/// [`cone_net_residual`] over the net's parameters whose sweep coordinate is in `window`'s
/// (`[[u0, u1], [v0, v1]]`, the net's `(u, v)`; the sweep direction's range taken, the
/// linear direction's whole range kept): the distance from the net to the cone at every
/// parameter of the net in that box. It is taken over the pieces of the whole net's sweep
/// partition (its knots, the polar knots and the snap windows' cuts) that meet that range, so
/// a piece is never cut inside a snap window. A piece reaching past that range is halved
/// toward it (halves outside it dropped), each half's bound capped by the piece's own, so
/// the bound is at most the whole net's. The whole net where `window` is `None`, or where its sweep range
/// does not meet the net's (a bound over the whole net holds over any part of it).
///
/// A bound found is kept in the kernel's certificates ([`Proof::ConeNetResidual`]) under the
/// cone, its out-of-bounds flag, the net and the window's sweep range (all the sweep reads of
/// the window), with the kernel's tolerances (the
/// seam's reach reads its zone tolerance), and given back for the same inputs: a face move
/// carries every trim of its body again, and each trim's bound asks for this residual before
/// it looks for its own kept answer, so a plate's later holes swept the cylinder nets of every
/// hole before them again (#21609, #27064). The sweep reads nothing else (of the kernel, only
/// its cancelled status), so a kept bound is the one the sweep gives. `None` and a cancelled
/// sweep are not kept.
pub fn cone_net_residual_within(
    k: &Kernel,
    cone: &Cone,
    net: &Nurbs,
    window: Option<[[f64; 2]; 2]>,
) -> Result<Option<f64>> {
    let base = residual_base(k, cone, net);
    let key = base.map(|base| residual_key(base, cone, window));
    if let Some(key) = key {
        let kept = certificates::lock(k).get(key, Rigor::Proved);
        if let Some(kept) = kept {
            k.check_cancelled(OP)?;
            return Ok(Some(kept));
        }
    }
    k.work_counters.add_cone_net_residual();
    let mut cancelled = false;
    let bound = enclose(k, cone, net, window, base, &mut cancelled);
    if cancelled {
        k.check_cancelled(OP)?;
    }
    if let (Some(key), Some(value)) = (key, bound) {
        certificates::keep_proved(k, key, value);
    }
    Ok(bound)
}

/// What every key [`cone_net_residual_within`] keeps a bound under starts with: everything the
/// sweep reads but the window (the cone's content, its out-of-bounds flag, which the content
/// leaves out as a solve's scope and which decides the clamp, the net's degrees, counts, knots
/// and control points), with the kernel's tolerances and fixes. `None` for a kernel that keeps
/// no memo or a cone with no digest.
fn residual_base(k: &Kernel, cone: &Cone, net: &Nurbs) -> Option<Digest> {
    certificates::key_digest(k, Proof::ConeNetResidual, true, |d| {
        cone.content(d)?;
        d.bool(cone.rev.is_out_of_bounds_enabled());
        let Nurbs {
            p,
            q,
            nu,
            nv,
            u,
            v,
            pw,
        } = net;
        for count in [*p, *q, *nu, *nv] {
            d.usize(count);
        }
        for numbers in [u, v, pw] {
            d.f64s(numbers);
        }
        Some(())
    })
}

/// The key [`cone_net_residual_within`] keeps its bound under: [`residual_base`] and the
/// window's sweep range.
fn residual_key(base: Digest, cone: &Cone, window: Option<[[f64; 2]; 2]>) -> ContentId {
    let mut d = base;
    // (of the window, the sweep reads only its sweep range: [`enclose`] takes the pieces of
    // the whole net's sweep partition that meet it and keeps the linear direction's whole
    // range. So boxes that differ only along the linear direction, the trims of a thread's
    // turns on its cylinder, share one bound)
    d.bool(window.is_some());
    if let Some([u, v]) = window {
        let swap = cone.rev.swap_uv;
        let [lo, hi] = if swap { v } else { u };
        d.bool(swap);
        d.f64(lo);
        d.f64(hi);
    }
    d.finish()
}

/// [`cone_net_residual`]'s enclosure; `cancelled` set (and `None`) where the kernel was
/// cancelled during the sweep.
fn enclose(
    k: &Kernel,
    cone: &Cone,
    net: &Nurbs,
    window: Option<[[f64; 2]; 2]>,
    base: Option<Digest>,
    cancelled: &mut bool,
) -> Option<f64> {
    let rev = &cone.rev;
    let circle = rev.polar_curve()?;
    let table = &rev.polar;
    if !table.has_curve || table.natural_knots.is_empty() || table.angles.is_empty() {
        return None;
    }
    if circle.radius_y == 0.0 {
        return None;
    }
    let position = &rev.position;
    let (o, x, y, z) = (
        ivl3(position.origin()),
        ivl3(position.x_axis()),
        ivl3(position.y_axis()),
        ivl3(position.z_axis()),
    );
    // g ≥ ‖FᵀF − I‖ (Frobenius)
    let axes = [x, y, z];
    let mut g2 = zero();
    for (i, a) in axes.iter().enumerate() {
        for (j, b) in axes.iter().enumerate() {
            let e = dot3(a, b) - Ivl::from(if i == j { 1.0 } else { 0.0 });
            g2 = g2 + e * e;
        }
    }
    let g = g2.sqrt().hi;
    let s1g = (Ivl::from(1.0) + Ivl::from(g)).sqrt().hi;
    // the height map
    let inside_out = cone.inside_out;
    let step_ivl = rev.anal_uv_domain.v_interval();
    let nurb_domain = rev.base.natural_uv_domain();
    let swap = rev.swap_uv;
    let nurb_ivl = if swap {
        nurb_domain.u_interval()
    } else {
        nurb_domain.v_interval()
    };
    let linear = rev.is_bounded().ok()?
        || crate::surface::cone::p1::unbounded_maps_linearly(inside_out, &step_ivl, &nurb_ivl);
    let map = if linear {
        if inside_out {
            HeightMap::Affine {
                s0: step_ivl.min(),
                n0: nurb_ivl.max(),
                l: -nurb_ivl.length(),
                ls: step_ivl.length(),
            }
        } else {
            HeightMap::Affine {
                s0: step_ivl.min(),
                n0: nurb_ivl.min(),
                l: nurb_ivl.length(),
                ls: step_ivl.length(),
            }
        }
    } else {
        HeightMap::Sign(if inside_out { -1.0 } else { 1.0 })
    };
    let clamp = (!rev.is_out_of_bounds_enabled()).then(|| {
        let u = rev.anal_uv_domain.u_interval();
        ([u.min(), u.max()], [step_ivl.min(), step_ivl.max()])
    });
    // the rows along the sweep direction
    let (sk, sp, sn, lk, lq, ln) = if swap {
        (&net.v, net.q, net.nv, &net.u, net.p, net.nu)
    } else {
        (&net.u, net.p, net.nv, &net.v, net.q, net.nv)
    };
    let sn = if swap { sn } else { net.nu };
    let mut rows = Vec::new();
    for j in 0..ln {
        let mut pw = Vec::new();
        for i in 0..sn {
            let at = if swap { j * net.nv + i } else { i * net.nv + j };
            pw.extend_from_slice(net.pw.get(4 * at..4 * at + 4)?);
        }
        rows.push(NurbsCurve {
            p: sp,
            n: sn,
            u: sk.clone(),
            pw,
        });
    }
    let polar = stored_nurbs(&circle.base)?;
    let seam_reach = seam_reach(k, circle, &polar);
    let nat = circle.base.natural_interval();
    let anal = circle.anal_domain;
    let (a0, a1) = (anal.min(), anal.max());
    let snaps = if circle.inside_out {
        [a1, a0]
    } else {
        [a0, a1]
    };
    let knots = &table.natural_knots;
    let angles = &table.angles;
    let (k0, k1) = (*knots.first()?, *knots.last()?);
    let (g0, g1) = (*angles.first()?, *angles.last()?);
    let scaled_zero = (k1 - k0) / 360.0 * EFF_ZERO_DEG;
    let mut big = a0.abs().max(a1.abs()).max(g0.abs()).max(g1.abs());
    if let Some(([cmin, cmax], _)) = clamp {
        big = big.max(cmin.abs()).max(cmax.abs());
    }
    let big = big + 721.0;
    let a4 = (Ivl::from(4.0 * U)
        * Ivl::from(big)
        * (Ivl::from(4.0) + Ivl::from(big) / Ivl::from(360.0)))
    .hi + 1.0e-12;
    // (#20643 review: a parameter that is NaN or infinite where it is taken as a number gives
    // no bound; an unbounded height or angle range is not taken as one, only checked for NaN)
    let finite = [
        a0,
        a1,
        g0,
        g1,
        k0,
        k1,
        nat.min(),
        nat.max(),
        circle.radius_x / circle.radius_y,
    ]
    .iter()
    .chain([cone.base_radius, cone.tan_semi_angle()].iter())
    .all(|v| v.is_finite());
    let affine = match map {
        HeightMap::Affine { s0, n0, l, ls } => [s0, n0, l, ls].iter().all(|v| v.is_finite()),
        HeightMap::Sign(_) => true,
    };
    let clamp_ok =
        clamp.is_none_or(|([u0, u1], [v0, v1])| ![u0, u1, v0, v1].iter().any(|v| v.is_nan()));
    if !(finite && affine && clamp_ok && !step_ivl.min().is_nan() && !step_ivl.max().is_nan()) {
        return None;
    }
    let position_c = circle.position;
    let mut setup = Setup {
        o,
        x,
        y,
        z,
        r0: cone.base_radius,
        t: cone.tan_semi_angle(),
        map,
        clamp,
        frame: (s1g, g),
        rows,
        lam: (lk, lq, ln),
        polar,
        c: ivl3(position_c.origin()),
        xc: ivl3(position_c.x_axis()),
        yc: ivl3(position_c.y_axis()),
        f: circle.radius_x / circle.radius_y,
        nat: [nat.min(), nat.max()],
        angular: [a0, a1],
        length: anal.length(),
        snaps,
        seam_reach,
        knot_ends: [k0, k1],
        turns: if circle.inside_out {
            [(k1, g0, -360.0), (k0, g1, 360.0)]
        } else {
            [(k0, g1, -360.0), (k1, g0, 360.0)]
        },
        scaled_zero,
        a4,
        big,
        loose: f64::INFINITY,
    };
    setup.loose = loose_bound(&setup, net)?;
    // the sweep pieces: cut at the knots and windows
    let (d0, d1) = (knot(sk, sp as isize), knot(sk, sn as isize));
    if !(d0 < d1 && d0.is_finite() && d1.is_finite()) {
        return None;
    }
    let mut cuts: Vec<f64> = vec![d0, d1];
    cuts.extend(sk.iter().copied());
    cuts.extend(setup.polar.u.iter().copied());
    cuts.extend(setup.window_cuts());
    let mut cuts: Vec<f64> = cuts
        .into_iter()
        .filter(|c| c.is_finite() && *c >= d0 && *c <= d1)
        .collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    // (#20643: only the whole net's pieces that meet the sweep range of the caller's box, so
    // each piece is one the whole net's partition has, never one cut inside a snap window)
    let sweep = window.map(|[u, v]| if swap { v } else { u });
    if let Some([w0, w1]) = sweep {
        let first = cuts.iter().rposition(|c| *c <= w0).unwrap_or(0);
        let last = cuts
            .iter()
            .position(|c| *c >= w1)
            .unwrap_or_else(|| cuts.len().saturating_sub(1));
        if let Some(kept) = cuts.get(first..=last).filter(|kept| kept.len() >= 2) {
            cuts = kept.to_vec();
        }
    }
    let partition: Vec<[f64; 2]> = cuts
        .windows(2)
        .filter_map(|w| match w {
            [a, b] if a < b => Some([*a, *b]),
            _ => None,
        })
        .collect();
    // (#20643 review: a partition past the budget is not evaluated piece by piece; the loose
    // bound holds over the whole net)
    if partition.len() >= MAX_PIECES {
        return setup.loose.is_finite().then_some(setup.loose);
    }
    // a piece reaches past the window's sweep range
    let reaches_past = |[s0, s1]: [f64; 2]| sweep.is_some_and(|[w0, w1]| s0 < w0 || w1 < s1);
    // (the answer is the largest bound of all, so it is the largest of each piece's own, in
    // any order. The pieces inside the window come first, the last first, each with every
    // half cut from it before the next, and the window's two end pieces after them: an end
    // piece is halved toward the window's edge only while its halves' caps are over the
    // largest bound found so far, so with the inside's bounds found first an end piece whose
    // cap falls under them takes one bound, not one for each halving)
    let (inside, ends): (Vec<_>, Vec<_>) =
        partition.into_iter().rev().partition(|p| !reaches_past(*p));
    let mut worst = 0.0_f64;
    let mut pieces = inside.len() + ends.len();
    let mut scratch = PieceScratch::default();
    for piece in inside.into_iter().chain(ends) {
        if k.check_cancelled(OP).is_err() {
            *cancelled = true;
            return None;
        }
        // (a piece inside the window is bounded with no cap and every half of it meets the
        // window, so its bound reads nothing of the window: it is kept for the piece, over the
        // cone and the net, and read back by every window holding it, a thread's helix trims
        // each holding most of the turns' pieces. Its cuts are kept with it: the bisection's
        // budget counts them, so a bound is read back only where the budget let every cut of
        // it be made again, and the count goes on as if it were)
        let keys = base
            .filter(|_| !reaches_past(piece))
            .map(|base| piece_keys(base, piece));
        if let Some([bound_key, cuts_key]) = keys {
            let kept = {
                let mut store = certificates::lock(k);
                store
                    .get(bound_key, Rigor::Proved)
                    .zip(store.get(cuts_key, Rigor::Proved))
            };
            if let Some((b, cuts)) = kept {
                let cuts = cuts as usize;
                if pieces + cuts + 1 < MAX_PIECES {
                    worst = worst.max(b);
                    pieces += cuts;
                    continue;
                }
            }
        }
        let before = pieces;
        k.work_counters.add_cone_residual_piece();
        let (b, budget_cut) = bisect(
            k,
            &setup,
            piece,
            sweep,
            worst,
            &mut pieces,
            &mut scratch,
            cancelled,
        )?;
        worst = worst.max(b);
        if let (Some([bound_key, cuts_key]), false) = (keys, budget_cut) {
            certificates::keep_proved(k, bound_key, b);
            certificates::keep_proved(k, cuts_key, (pieces - before) as f64);
        }
    }
    worst.is_finite().then_some(worst)
}

/// The largest bound over the part of `piece` in the window's sweep range `sweep` (all of it
/// for none), cutting it in halves where [`Setup::piece`] asks (halves outside the range
/// dropped), with `pieces` the count of pieces so far (each cut adds one; no cut past
/// [`MAX_PIECES`]). `floor` is the largest bound of the pieces before it. A piece whose cap is
/// at most the larger of `floor` and the bounds found so far is not bounded: every bound under
/// it is taken at most at its cap, so it cannot raise the answer. That ends the halving toward
/// a window's end once the halves' caps fall below the rest of the window's bounds (halved to
/// depth [`MAX_DEPTH`], a window's end took about a hundred piece bounds). A piece inside the
/// window has no cap and is never skipped, so its own bound, which [`enclose`] keeps, is whole.
/// Also whether the budget may have stopped a cut: some piece was bounded with the count at the
/// budget, so the answer may differ from one with room left. `None` (and `cancelled` set)
/// where the kernel was cancelled.
#[allow(clippy::too_many_arguments)]
fn bisect(
    k: &Kernel,
    setup: &Setup<'_>,
    piece: [f64; 2],
    sweep: Option<[f64; 2]>,
    floor: f64,
    pieces: &mut usize,
    scratch: &mut PieceScratch,
    cancelled: &mut bool,
) -> Option<(f64, bool)> {
    // a piece meets the window's sweep range (closed), or there is none
    let meets = |[s0, s1]: [f64; 2]| sweep.is_none_or(|[w0, w1]| s0 <= w1 && w0 <= s1);
    // a piece reaches past it
    let reaches_past = |[s0, s1]: [f64; 2]| sweep.is_some_and(|[w0, w1]| s0 < w0 || w1 < s1);
    // (each piece with `cap`, the least bound of the pieces it was cut from because they
    // reach past the window: the distance over the piece's part in the window is under both)
    let mut stack: Vec<([f64; 2], u32, f64)> = vec![(piece, 0, f64::INFINITY)];
    let mut worst = 0.0_f64;
    let mut budget_cut = false;
    let mut first = true;
    while let Some(([s0, s1], depth, cap)) = stack.pop() {
        if !first && k.check_cancelled(OP).is_err() {
            *cancelled = true;
            return None;
        }
        first = false;
        // (`worst` and `floor` only grow, and a piece's halves take its cap or less)
        if cap <= worst.max(floor) {
            continue;
        }
        k.work_counters.add_cone_residual_evaluation();
        let m = if s0 == s1 { s0 } else { 0.5 * (s0 + s1) };
        budget_cut |= *pieces + 1 >= MAX_PIECES;
        let can_split = depth < MAX_DEPTH && *pieces + 1 < MAX_PIECES && s0 < m && m < s1;
        match setup.piece([s0, s1], can_split, scratch) {
            Piece::Bound(b) if can_split && reaches_past([s0, s1]) => {
                // We already have a proved bound `cut_cap` over all of `[s0, s1]` (guaranteeing
                // `<= whole`). Rather than halving 35–60 times toward the window edge, clamp
                // directly to `[s0, s1] ∩ [w0, w1]` under `cut_cap`: any bound on the clamped
                // interval is capped by `cut_cap`, so the result stays both sound and `<= whole`.
                let cut_cap = cap.min(b);
                if cut_cap <= worst.max(floor) {
                    continue;
                }
                if let Some([w0, w1]) = sweep {
                    let (c0, c1) = (s0.max(w0), s1.min(w1));
                    if c0 <= c1 {
                        *pieces += 1;
                        stack.push(([c0, c1], depth + 1, cut_cap));
                    }
                }
            }
            Piece::Bound(b) => {
                worst = worst.max(b.min(cap));
            }
            Piece::Loose => {
                worst = worst.max(setup.loose.min(cap));
            }
            Piece::Split => {
                *pieces += 1;
                // (the last pushed is taken first: a half inside the range is bounded before one
                // reaching past it, so its bound can end the other's halving sooner; the answer is
                // the largest bound, whatever the order)
                let halves = if reaches_past([m, s1]) && !reaches_past([s0, m]) {
                    [[m, s1], [s0, m]]
                } else {
                    [[s0, m], [m, s1]]
                };
                for half in halves {
                    if meets(half) {
                        stack.push((half, depth + 1, cap));
                    }
                }
            }
        }
    }
    Some((worst, budget_cut))
}

/// The farthest, in degrees (rounded up), the direction `â` of the polar circle's exact point
/// can be from the direction of its domain's end `a1` where `Ellipse::step_inversion` snaps
/// the point to the seam: the snap needs `|Ẽ − P̃| ≤ τ` (`τ` the approximation tolerance
/// `zone_tol / 100` of the kernel's zone tolerance, as `ConvertToPolarParameter` passes none),
/// `Ẽ` the rounded end point and `P̃` the rounded polar point. With `δE`, `δP` their rounding,
/// `M` the map `P ↦ a` (rows `Xc` and `f Yc`; `‖M‖ ≤ L`, `L²` the larger eigenvalue of
/// `M Mᵀ = [[Xc·Xc, f Xc·Yc], [f Xc·Yc, f² Yc·Yc]]`) and `a(E) = rx (cos a1, sin a1) + d`
/// (`d` the circle frame's skew), `|a(P) − rx (cos a1, sin a1)| ≤ D = L (τ + δP + δE) + |d|`,
/// so the angle is at most `asin(D / rx) ≤ (π/3) D / rx` (`asin x / x` grows on `(0, 1]` and is
/// `π/3` at `1/2`), in degrees `60 D / rx`. `None` (no reach proved: the
/// farthest of `a0` from `θ` is taken instead) for a radius not positive or `D > rx / 2`.
fn seam_reach(k: &Kernel, circle: &Ellipse, polar: &NurbsCurve) -> Option<f64> {
    let (rx, ry) = (circle.radius_x, circle.radius_y);
    if !(rx > 0.0 && ry > 0.0 && rx.is_finite() && ry.is_finite()) {
        return None;
    }
    let z_tol = context_zone_tol_3d(k, None, SmallTopoType::NormalSize);
    let tau = Ivl::from((z_tol / 100.0).abs()) * Ivl::from(1.0 + 1.0e-12);
    // δP: each coordinate within 3 γ(8p + 8) of the largest control point's (as `angle`)
    let gp = Ivl::from(3.0 * gamma(8.0 * polar.p as f64 + 8.0));
    let mut xk = [0.0_f64; 3];
    for cpt in polar.pw.chunks_exact(4) {
        let &[px, py, pz, w] = cpt else {
            return None;
        };
        for (slot, c) in xk.iter_mut().zip([px, py, pz]) {
            *slot = slot.max((Ivl::from(c) / Ivl::from(w)).mag());
        }
    }
    let mut dp = zero();
    for x in xk {
        dp = dp + gp * Ivl::from(x);
    }
    // δE: `C + rx cos(a1 π/180) Xc + ry sin(a1 π/180) Yc`, the argument within 3 roundings
    // and libm's `cos`/`sin` within 2 ulps, then the products and sums
    let pos = &circle.position;
    let (c, xc, yc) = (ivl3(pos.origin()), ivl3(pos.x_axis()), ivl3(pos.y_axis()));
    let a1 = circle.anal_domain.max();
    let g4 = Ivl::from(gamma(4.0));
    let one = Ivl::from(1.0);
    let trig = Ivl::from(a1.abs()) * pi() / Ivl::from(180.0) * Ivl::from(3.01 * U)
        + Ivl::from(4.0 * U)
        + Ivl::from(1.0e-300);
    let (rxi, ryi) = (Ivl::from(rx), Ivl::from(ry));
    let mut de = zero();
    for ((ck, xa), ya) in c.iter().zip(&xc).zip(&yc) {
        let t = rxi * Ivl::from(xa.mag()) + ryi * Ivl::from(ya.mag());
        de = de + g4 * (Ivl::from(ck.mag()) + t) + t * trig * (one + g4);
    }
    // the map's norm and the frame's skew `d`
    let f = Ivl::from(rx / ry);
    let (xx, xy, yy) = (dot3(&xc, &xc), dot3(&xc, &yc), dot3(&yc, &yc));
    // ‖M‖² = (tr + √((xx − f² yy)² + 4 f² xy²)) / 2, the larger eigenvalue of M Mᵀ
    let (tr, diff) = (xx + f * f * yy, xx - f * f * yy);
    let disc = diff * diff + Ivl::from(4.0) * f * f * xy * xy;
    let l = ((tr + disc.sqrt()) * Ivl::from(0.5)).sqrt();
    let skew = rxi * Ivl::from((xx - one).mag())
        + ryi * Ivl::from(xy.mag())
        + Ivl::from((f * rxi).mag()) * Ivl::from(xy.mag())
        + Ivl::from((f * ryi * yy - rxi).mag());
    let d = l * (tau + dp + de) + skew;
    if !(d.is_finite() && d.hi <= 0.5 * rx) {
        return None;
    }
    let reach = (Ivl::from(60.0) * d / rxi * Ivl::from(1.0 + 1.0e-9)).hi;
    reach.is_finite().then_some(reach)
}

/// Certified same-parameter (and therefore Hausdorff) gap bound `sup_{t in [lo, hi]}
/// |C_comp(t) - S_eval(W_comp(t))|` for a [`crate::surface::surface::SurfaceKind::Cone`] along a
/// constant-sweep end-snap ruling (e.g. a cylinder/cone seam edge at `u = u_min` or `u = u_max`),
/// with affine 3D `C` and affine 2D `W`.
///
/// Whenever `W_comp(t)` stays strictly inside one of the polar circle's end-snap windows
/// (`|σ - nat_end| < EFF_ZERO` and away from the opposite end), `ConvertToPolarParameter` snaps
/// every `σ` on the trim to a constant angle `x` (accounting conservatively for any table-end
/// `±360°` seam shift and angle clamping). At a fixed angle, the cone's STEP formula
/// `E(x, v) = O + R_0 u_dir + v (t u_dir + Z)` is affine in `v`, and `v(λ)` is affine in the
/// trim's linear parameter `λ` (with `HeightMap::rounding` and clamping overshoot enclosed as
/// interval error). By convexity of the Euclidean norm on `[lo, hi]`, the maximum gap is
/// rigorously bounded by the larger of the two endpoint interval norms plus `formula_rounding`,
/// without constructing `NetSurface`, `TrimPair`, or sweeping `cone_net_residual_within`.
pub(super) fn cone_ruling_affine_gap_from_endpoints(
    surface: &crate::surface::surface::Surface,
    c: AffineCurveEndpoints,
    w: AffineCurveEndpoints,
) -> Option<f64> {
    use crate::nurbs::b_spline_surface::BSplineSurfaceForm;
    use crate::surface::surface::SurfaceKind;

    let SurfaceKind::Cone(cone) = surface.kind() else {
        return None;
    };
    if surface.procedural_sweep().is_some()
        || cone.rev.base.form() == BSplineSurfaceForm::Polynomial
    {
        return None;
    }
    cone.rev.base.gw_nurb()?;
    let rev = &cone.rev;
    let circle = rev.polar_curve()?;
    let table = &rev.polar;
    if !table.has_curve || table.natural_knots.is_empty() || table.angles.is_empty() {
        return None;
    }
    let swap = rev.swap_uv;
    let (sig_end, sig_eval_err, lam_end, lam_eval_err) = if swap {
        (
            [w.exact[0].y, w.exact[1].y],
            w.eval_err[1],
            [w.exact[0].x, w.exact[1].x],
            w.eval_err[0],
        )
    } else {
        (
            [w.exact[0].x, w.exact[1].x],
            w.eval_err[0],
            [w.exact[0].y, w.exact[1].y],
            w.eval_err[1],
        )
    };
    // Add a conservative evaluation-rounding margin even for degree-1 B-spline trims (where
    // `w.eval_err` is 0) so `BSplineCurve::evaluate_point` rounding cannot leave the snap window.
    let sig_scale = sig_end[0].mag().max(sig_end[1].mag());
    let lam_scale = lam_end[0].mag().max(lam_end[1].mag());
    let sig_err = sig_eval_err.max(16.0 * U * (1.0 + sig_scale));
    let lam_err = lam_eval_err.max(16.0 * U * (1.0 + lam_scale));
    if !(sig_err.is_finite() && lam_err.is_finite()) {
        return None;
    }
    let sigma_box = sig_end[0].hull(sig_end[1]) + Ivl::new(-sig_err, sig_err);
    if !sigma_box.is_finite() {
        return None;
    }

    // Prove that `ConvertToPolarParameter` takes a single end-snap constant over all of `sigma_box`.
    let nat = circle.base.natural_interval();
    let (n0, n1) = (nat.min(), nat.max());
    let anal = circle.anal_domain;
    let (a0, a1) = (anal.min(), anal.max());
    if !([n0, n1, a0, a1].iter().all(|v| v.is_finite()) && n0 < n1) {
        return None;
    }
    let d_start = (sigma_box - Ivl::from(n0)).mag();
    let d_end = (sigma_box - Ivl::from(n1)).mag();
    let far_end = (sigma_box - Ivl::from(n1)).mig();
    let far_start = (sigma_box - Ivl::from(n0)).mig();
    let polar_deg = if d_start < EFF_ZERO && far_end > EFF_ZERO {
        if circle.inside_out {
            a1
        } else {
            a0
        }
    } else if d_end < EFF_ZERO && far_start > EFF_ZERO {
        if circle.inside_out {
            a0
        } else {
            a1
        }
    } else {
        return None;
    };

    // Account conservatively for table-end `±360°` seam turns (`convert_to_polar_parameter`).
    let (&k0, &k1) = (table.natural_knots.first()?, table.natural_knots.last()?);
    let (&g0, &g1) = (table.angles.first()?, table.angles.last()?);
    if ![k0, k1, g0, g1].iter().all(|v| v.is_finite()) {
        return None;
    }
    let scaled_zero = (k1 - k0) / 360.0 * EFF_ZERO_DEG;
    let turn_win = |c: f64| scaled_zero.abs() * (1.0 + 8.0 * U) + 8.0 * U * c.abs() + 1.0e-300;
    let turns = if circle.inside_out {
        [(k1, g0, -360.0), (k0, g1, 360.0)]
    } else {
        [(k0, g1, -360.0), (k1, g0, 360.0)]
    };
    let mut cands = [polar_deg; 3];
    let mut n_cand = 1_usize;
    for (kt, ang, shift) in turns {
        if (sigma_box - Ivl::from(kt)).mig() <= turn_win(kt)
            && (polar_deg - ang).abs() <= EFF_ZERO_DEG * (1.0 + 1.0e-9) + 1.0e-15
        {
            if let Some(slot) = cands.get_mut(n_cand) {
                *slot = polar_deg + shift;
                n_cand += 1;
            }
        }
    }

    // Clamp candidate angles when out-of-bounds is disabled and hull `sin`/`cos`.
    let oob = rev.is_out_of_bounds_enabled();
    let u_dom = rev.anal_uv_domain.u_interval();
    let v_dom = rev.anal_uv_domain.v_interval();
    if !oob
        && (u_dom.min().is_nan()
            || u_dom.max().is_nan()
            || u_dom.min() > u_dom.max()
            || v_dom.min().is_nan()
            || v_dom.max().is_nan()
            || v_dom.min() > v_dom.max())
    {
        return None;
    }
    let mut sin_ivl: Option<Ivl> = None;
    let mut cos_ivl: Option<Ivl> = None;
    let mut big_deg = 0.0_f64;
    for &raw_x in cands.get(..n_cand)? {
        let x = if oob {
            raw_x
        } else {
            raw_x.max(u_dom.min()).min(u_dom.max())
        };
        if !x.is_finite() {
            return None;
        }
        big_deg = big_deg.max(x.abs());
        let rad = Ivl::from(x) * pi() / Ivl::from(180.0);
        let (s_ivl, c_ivl) = sin_cos_certified(rad);
        if !(s_ivl.is_finite() && c_ivl.is_finite()) {
            return None;
        }
        sin_ivl = Some(sin_ivl.map_or(s_ivl, |acc| acc.hull(s_ivl)));
        cos_ivl = Some(cos_ivl.map_or(c_ivl, |acc| acc.hull(c_ivl)));
    }
    let (sin_ivl, cos_ivl) = (sin_ivl?, cos_ivl?);

    // Enclose the linear height map `λ -> v` and any clamping overshoot.
    let nurb_domain = rev.base.natural_uv_domain();
    let nurb_ivl = if swap {
        nurb_domain.u_interval()
    } else {
        nurb_domain.v_interval()
    };
    let linear = rev.is_bounded().ok()?
        || crate::surface::cone::p1::unbounded_maps_linearly(cone.inside_out, &v_dom, &nurb_ivl);
    let map = if linear {
        if cone.inside_out {
            HeightMap::Affine {
                s0: v_dom.min(),
                n0: nurb_ivl.max(),
                l: -nurb_ivl.length(),
                ls: v_dom.length(),
            }
        } else {
            HeightMap::Affine {
                s0: v_dom.min(),
                n0: nurb_ivl.min(),
                l: nurb_ivl.length(),
                ls: v_dom.length(),
            }
        }
    } else {
        HeightMap::Sign(if cone.inside_out { -1.0 } else { 1.0 })
    };
    if let HeightMap::Affine { s0, n0, l, ls } = map {
        if !([s0, n0, l, ls].iter().all(|v| v.is_finite()) && l != 0.0) {
            return None;
        }
    }
    let h_exact = [map.at(lam_end[0]), map.at(lam_end[1])];
    let slope_mag = map.slope().mag();
    if !(h_exact[0].is_finite() && h_exact[1].is_finite() && slope_mag.is_finite()) {
        return None;
    }
    let h_lam_err = (Ivl::from(slope_mag) * Ivl::from(lam_err)).hi;
    let h_pre_hull = h_exact[0].hull(h_exact[1]) + Ivl::new(-h_lam_err, h_lam_err);
    let h_round = map.rounding(h_pre_hull);
    let mut h_err = (Ivl::from(h_lam_err) + Ivl::from(h_round)).hi;
    if !(h_err.is_finite() && h_err >= 0.0) {
        return None;
    }
    let mut h_comp = [
        h_exact[0] + Ivl::new(-h_err, h_err),
        h_exact[1] + Ivl::new(-h_err, h_err),
    ];
    let mut v_hull = h_comp[0].hull(h_comp[1]);
    if !oob {
        let (v0, v1) = (v_dom.min(), v_dom.max());
        let v_slack = 1.0e-9 * (1.0 + v0.abs().max(v1.abs()));
        for &he in &h_exact {
            if he.hi < v0 - v_slack || he.lo > v1 + v_slack {
                return None;
            }
        }
        let overshoot = |ivl: Ivl| -> Option<f64> {
            let below = if ivl.lo < v0 {
                (Ivl::from(v0) - Ivl::from(ivl.lo)).hi
            } else {
                0.0
            };
            let above = if ivl.hi > v1 {
                (Ivl::from(ivl.hi) - Ivl::from(v1)).hi
            } else {
                0.0
            };
            let over = below.max(above);
            (over.is_finite() && over >= 0.0).then_some(over)
        };
        let clamp_v = overshoot(h_comp[0])?.max(overshoot(h_comp[1])?);
        if clamp_v > 0.0 {
            h_err = (Ivl::from(h_err) + Ivl::from(clamp_v)).hi;
            h_comp = [
                h_exact[0] + Ivl::new(-h_err, h_err),
                h_exact[1] + Ivl::new(-h_err, h_err),
            ];
        }
        v_hull = Ivl::new(v_hull.lo.max(v0).min(v1), v_hull.hi.min(v1).max(v0));
    }
    if !(h_comp[0].is_finite() && h_comp[1].is_finite() && v_hull.is_finite()) {
        return None;
    }

    // Frame, radius, and 2-endpoint affine difference bound (origin-subtracted first for
    // far-from-origin precision).
    let pos = &rev.position;
    let (orig, x_ax, y_ax, z_ax) = (pos.origin(), pos.x_axis(), pos.y_axis(), pos.z_axis());
    let (r0, tan_a) = (cone.base_radius, cone.tan_semi_angle());
    if !([
        orig.x, orig.y, orig.z, x_ax.x, x_ax.y, x_ax.z, y_ax.x, y_ax.y, y_ax.z, z_ax.x, z_ax.y,
        z_ax.z, r0, tan_a,
    ]
    .iter()
    .all(|v| v.is_finite()))
    {
        return None;
    }
    let (o, x, y, z) = (ivl3(orig), ivl3(x_ax), ivl3(y_ax), ivl3(z_ax));
    let u_dir = [
        cos_ivl * x[0] + sin_ivl * y[0],
        cos_ivl * x[1] + sin_ivl * y[1],
        cos_ivl * x[2] + sin_ivl * y[2],
    ];
    let r0_u = [
        Ivl::from(r0) * u_dir[0],
        Ivl::from(r0) * u_dir[1],
        Ivl::from(r0) * u_dir[2],
    ];
    let slope_v = [
        Ivl::from(tan_a) * u_dir[0] + z[0],
        Ivl::from(tan_a) * u_dir[1] + z[1],
        Ivl::from(tan_a) * u_dir[2] + z[2],
    ];
    let c_err = [
        Ivl::new(-c.eval_err[0], c.eval_err[0]),
        Ivl::new(-c.eval_err[1], c.eval_err[1]),
        Ivl::new(-c.eval_err[2], c.eval_err[2]),
    ];
    let end_gap = |c_ex: V3<Ivl>, h: Ivl| -> Option<f64> {
        let diff = V3 {
            x: (c_ex.x - o[0]) + c_err[0] - (r0_u[0] + slope_v[0] * h),
            y: (c_ex.y - o[1]) + c_err[1] - (r0_u[1] + slope_v[1] * h),
            z: (c_ex.z - o[2]) + c_err[2] - (r0_u[2] + slope_v[2] * h),
        };
        super::norm_upper(diff)
    };
    let d0 = end_gap(c.exact[0], h_comp[0])?;
    let d1 = end_gap(c.exact[1], h_comp[1])?;
    let eval_round = formula_rounding([&o, &x, &y, &z], r0, tan_a, big_deg, v_hull.mag());
    let total = (Ivl::from(d0.max(d1)) + Ivl::from(eval_round)).hi;
    (total.is_finite() && total >= 0.0).then_some(total)
}
