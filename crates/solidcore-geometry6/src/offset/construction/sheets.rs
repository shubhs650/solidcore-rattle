// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::sheets` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::offset::construction::sheets::*;
pub(crate) use ::solidcore_geometry3::offset::construction::sheets::*;
pub(crate) use ::solidcore_geometry5::offset::construction::sheets::*;

use crate::blend::fillet_section::certificate::nurbs_partials_over_box;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::{Result, SolidError};
use crate::geom::certified::{next_down, next_up};
use crate::geom::nurbs_enclosure::{knot_cuts, partials_over_piece, Shift};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::nurbs_srf::{decompose_srf, srf_band_bezier};
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};

use super::bernstein::{
    add3_bounded, basis_table, cross, cross_bounded, deriv_u3, deriv_u3_bounded, deriv_v3,
    deriv_v3_bounded, div_v1_3, div_v1_3_bounded, dot, dot_bounded, eval3, flip_v3, mul3,
    mul3_bounded, restrict3, rounded_up, scale3, scale3_bounded, sub3, sub3_bounded, transpose_uv3,
    unbounded3, Bernstein2, Bernstein3, Binomials, Bounded, Bounded3, MAX_DEGREE,
};

pub(crate) mod revolution {
    pub(crate) use ::solidcore_geometry2::offset::construction::sheets::revolution::*;
    pub(crate) use ::solidcore_geometry5::offset::construction::sheets::revolution::*;
}

/// The one point the domain boundary `side` of the net `ps` collapses to: every patch on it
/// collapses on that side alone ([`detect_pole`]), all at one point to rounding (`gamma(32)`
/// of the coordinates). `None` where any patch does not, or the boundary has none. Polls the
/// cancel token at each patch (#28777 review).
///
/// # Errors
///
/// A cancel.
pub fn collapsed_pole(k: &Kernel, ps: &[Vec<Patch>], side: PoleSide) -> Result<Option<Vec3>> {
    let mut pole_ref: Option<Vec3> = None;
    for patch in border_of(ps, side) {
        k.check_cancelled(OP)?;
        let Some((p_side, pole)) = detect_pole(patch) else {
            return Ok(None);
        };
        if p_side != side {
            return Ok(None);
        }
        match pole_ref {
            None => pole_ref = Some(pole),
            Some(pref) => {
                for (a, b) in [(pole.x, pref.x), (pole.y, pref.y), (pole.z, pref.z)] {
                    let tol = gamma(32) * (a.abs() + b.abs()) + f64::MIN_POSITIVE;
                    if (a - b).abs() > tol {
                        return Ok(None);
                    }
                }
            }
        }
    }
    Ok(pole_ref)
}

/// If every patch on the domain boundary `side` collapses to one smooth order-1 pole (all
/// boundary points coincide at `pole` and all leaving tangent vectors across the whole
/// boundary lie in one tangent plane), returns `Some((pole, unit_normal))` oriented with
/// the surface normal (`S_u x S_v`). The plane is asked of the normal itself, relative to its
/// size (#28777 review): the limit normal along the boundary is that of the leaving tangents'
/// `q_u x q`, which must stay within the angle `tol / |d|` of the common one
/// ([`normal_turn_within`]), so that the offset of the boundary by `d` is the one point
/// `pole + d n` to within `tol`. Tangents that deviate from a plane by no more than their
/// rounding can still turn the normal far where they are nearly parallel.
///
/// Its work is linear in the boundary's patches (each turn halved as far as `2^8` pieces), and
/// it polls the cancel token at each (#28777 review, docs/offset-and-shell.md §8.7).
///
/// # Errors
///
/// A cancel; those of the patches' arithmetic.
pub fn smooth_pole_boundary(
    k: &Kernel,
    ps: &[Vec<Patch>],
    side: PoleSide,
    d: f64,
    tol: f64,
) -> Result<Option<(Vec3, Vec3)>> {
    let binomials = Binomials::new();
    let Some(pole) = collapsed_pole(k, ps, side)? else {
        return Ok(None);
    };
    let mut tangents: Vec<Vec3> = Vec::new();
    let mut turns: Vec<([Bernstein2; 3], f64)> = Vec::new();
    let mut best_raw = Vec3::ZERO;
    let mut best_raw_len = 0.0_f64;
    for patch in border_of(ps, side) {
        k.check_cancelled(OP)?;
        // (each patch's own point, which `collapsed_pole` found within rounding of `pole`)
        let Some((_, own)) = detect_pole(patch) else {
            return Ok(None);
        };
        let (p_shifted, _) = shift_and_zero_pole(patch, side, own)?;
        let p_v1 = side.to_v1_vec(&p_shifted);
        let Some(q) = div_v1_3(&p_v1) else {
            return Ok(None);
        };
        let [qx, qy, qz] = &q;
        let (du, dv_q) = qx.degrees();
        let stride = dv_q + 1;
        for i in 0..=du {
            let idx = i * stride + dv_q;
            let (Some(&x), Some(&y), Some(&z)) = (
                qx.coefficients().get(idx),
                qy.coefficients().get(idx),
                qz.coefficients().get(idx),
            ) else {
                return Ok(None);
            };
            let v = Vec3::new(x, y, z);
            if !(v.x.is_finite() && v.y.is_finite() && v.z.is_finite()) {
                return Ok(None);
            }
            tangents.push(v);
        }
        // the limit normal's direction along the boundary: `q_u x q` on `v = 1` (a weighted
        // patch's `(q_u w - q w_u) x q = w q_u x q`, `w > 0`), with its rounding
        let qb: Bounded3 = q.clone().map(Bounded::exact);
        let turn = cross_bounded(&deriv_u3_bounded(&qb), &qb, &binomials)?;
        let mut rows: Vec<Bernstein2> = Vec::with_capacity(3);
        let mut err = 0.0_f64;
        for c in &turn {
            let (dn, dvn) = c.f.degrees();
            let row: Option<Vec<f64>> = (0..=dn)
                .map(|i| c.f.coefficients().get(i * (dvn + 1) + dvn).copied())
                .collect();
            let Some(row) = row else {
                return Ok(None);
            };
            rows.push(Bernstein2::new(dn, 0, row)?);
            err = err.max(c.err);
        }
        let Ok(rows) = <[Bernstein2; 3]>::try_from(rows) else {
            return Ok(None);
        };
        turns.push((rows, err));
        // Orient with the widest/strongest patch's pole-midpoint normal (avoiding any
        // narrow extension span whose tangential derivative across the span is tiny).
        let q_pt = eval3(&q, 0.5, 1.0);
        let qu = eval3(&deriv_u3(&q), 0.5, 1.0);
        let w_v1 = patch.w.as_ref().map(|w| side.to_v1_scalar(w));
        let raw = match &w_v1 {
            None => qu.cross(-q_pt) * side.normal_sign(),
            Some(w) => {
                let wv = w.eval(0.5, 1.0);
                let wu = w.deriv_u().eval(0.5, 1.0);
                (qu * wv - q_pt * wu).cross(-(q_pt * wv)) * side.normal_sign()
            }
        };
        let raw_len = raw.length();
        if raw_len > best_raw_len && raw_len.is_finite() {
            best_raw_len = raw_len;
            best_raw = raw;
        }
    }
    if !positive(best_raw_len) {
        return Ok(None);
    }
    // The plane's normal, in work linear in the tangents (#28777 review): the cross product of
    // the longest tangent `t` with the one leaving its line most. It is at least a third of
    // any pair's: with `a = α t̂ + a⊥`, `b = β t̂ + b⊥` (`|α|, |β|, |a⊥| <= |t|`), `|a x b| <=
    // |t| |b⊥| + |t| |a⊥| + |a⊥| |b⊥| <= 3 max_c |t x c|`. The plane it gives is then proved or
    // refused by the tests below, on every tangent and every turn, whichever pair gave it.
    let longest =
        tangents.iter().copied().fold(
            Vec3::ZERO,
            |m, v| if v.length() > m.length() { v } else { m },
        );
    let mut best_cross = Vec3::ZERO;
    let mut best_cross_len = 0.0_f64;
    for &v in &tangents {
        let c = longest.cross(v);
        let l = c.length();
        if l > best_cross_len {
            best_cross_len = l;
            best_cross = c;
        }
    }
    if !positive(best_cross_len) || !best_cross_len.is_finite() {
        return Ok(None);
    }
    let mut n_hat = best_cross * (1.0 / best_cross_len);
    let max_v = tangents.iter().map(|v| v.length()).fold(0.0_f64, f64::max);
    if !positive(max_v) || !max_v.is_finite() {
        return Ok(None);
    }
    let off_plane = tangents
        .iter()
        .map(|v| v.dot(n_hat).abs())
        .fold(0.0_f64, f64::max);
    if off_plane > gamma(64) * max_v + f64::MIN_POSITIVE {
        return Ok(None);
    }
    let align = n_hat.dot(best_raw);
    if align.abs() < 0.5 * best_raw_len {
        return Ok(None);
    }
    if align < 0.0 {
        n_hat = -n_hat;
    }
    if !normal_turn_within(k, &turns, n_hat, d, tol)? {
        return Ok(None);
    }
    Ok(Some((pole, n_hat)))
}

/// Whether the direction of every turn `N(u)` (a pole patch's `q_u x q` on its collapsed
/// boundary, the limit normal's direction there, as polynomials in `u` with a bound `err` of
/// their coefficients' rounding) stays within the angle `tol / |d|` of `n_hat`, all on one
/// side of it. With `c = N . n_hat` and `e = N - c n_hat`, the angle is at most `|e| / c`
/// where `c > 0`; on Bernstein coefficients, `c(u) >= min c_k` and `|e(u)| <= max |e_k|`, each
/// coefficient within `sqrt 3 err` of the exact one, so `|d| (max |e_k| + r) <= tol (min c_k -
/// r)` proves it (`r` that distance, each side widened for the comparison's rounding). A
/// polynomial that fails on its coefficients alone is halved, as far as `2^8` pieces each: the
/// coefficients of the pieces close in on the polynomial's values. The cancel token is polled
/// at each turn and each piece examined (#28777 review).
///
/// # Errors
///
/// A cancel, never reported as `false`.
pub fn normal_turn_within(
    k: &Kernel,
    turns: &[([Bernstein2; 3], f64)],
    n_hat: Vec3,
    d: f64,
    tol: f64,
) -> Result<bool> {
    const DEPTH: usize = 8;
    let slack = 1.0 + 8.0 * f64::EPSILON;
    let coefficient = |t: &[Bernstein2; 3], i: usize| -> Option<Vec3> {
        let [x, y, z] = t;
        Some(Vec3::new(
            *x.coefficients().get(i)?,
            *y.coefficients().get(i)?,
            *z.coefficients().get(i)?,
        ))
    };
    // the side of `n_hat` the turns lie on: that of their largest part along it
    let largest = turns
        .iter()
        .flat_map(|(t, _)| (0..t[0].coefficients().len()).filter_map(move |i| coefficient(t, i)))
        .map(|n| n.dot(n_hat))
        .fold(0.0_f64, |m, c| if c.abs() > m.abs() { c } else { m });
    if !(largest.is_finite() && largest != 0.0) {
        return Ok(false);
    }
    let sign = largest.signum();
    let mut stack: Vec<([Bernstein2; 3], f64, usize)> =
        turns.iter().map(|(t, err)| (t.clone(), *err, 0)).collect();
    while let Some((t, err, depth)) = stack.pop() {
        k.check_cancelled(OP)?;
        let r = 3.0_f64.sqrt() * err * slack;
        let mut c_min = f64::INFINITY;
        let mut e_max = 0.0_f64;
        for i in 0..t[0].coefficients().len() {
            let Some(n) = coefficient(&t, i) else {
                return Ok(false);
            };
            let c = n.dot(n_hat);
            c_min = c_min.min(sign * c);
            e_max = e_max.max((n - c * n_hat).length());
        }
        let (c_low, e_high) = ((c_min - r) / slack, (e_max + r) * slack);
        if !(c_low.is_finite() && e_high.is_finite()) {
            return Ok(false);
        }
        if c_low > 0.0 && d.abs() * e_high * slack <= tol * c_low {
            continue;
        }
        if depth >= DEPTH {
            return Ok(false);
        }
        // a split at 1/2: `deg` levels that halve exactly and add with one rounding each
        let deg = t[0].degrees().0;
        let size = t
            .iter()
            .map(Bernstein2::max_abs_coefficient)
            .fold(0.0_f64, f64::max);
        let err = (err + gamma(deg.max(1)) * size) * slack + f64::MIN_POSITIVE;
        let [(x0, x1), (y0, y1), (z0, z1)] = [&t[0], &t[1], &t[2]].map(|p| p.split_u(0.5));
        stack.push(([x0, y0, z0], err, depth + 1));
        stack.push(([x1, y1, z1], err, depth + 1));
    }
    Ok(true)
}

/// (#28776) The strip of `s` along the side `side` of the parameter box `uv_box` (`[u0, u1,
/// v0, v1]`), as deep as half the box's first span there, so that no patch of it has a second
/// collapsed side (a single span holding both poles of a closed profile), as the pole tests
/// read a net (`[iu][iv]`, one span deep). The strip lies inside one span across the side, so
/// it is made a Bezier across it from that span's control rows alone ([`srf_band_bezier`])
/// before it is decomposed along the side (#28777 review): the work is linear in the side's
/// spans, not in the net's, and the cancel token is polled between the two. `None` where the
/// box has no strip.
///
/// # Errors
///
/// A cancel; those of the Bezier decomposition.
pub fn strip_of(
    k: &Kernel,
    s: &Nurb,
    uv_box: [f64; 4],
    side: PoleSide,
) -> Result<Option<Vec<Vec<Patch>>>> {
    let [u0, u1, v0, v1] = uv_box;
    // half the way from a side of the box to the next knot inside it (or its other side)
    let from_lo = |knots: &[f64], lo: f64, hi: f64| {
        0.5 * (knots.iter().copied().filter(|&x| x > lo).fold(hi, f64::min) - lo)
    };
    let from_hi = |knots: &[f64], lo: f64, hi: f64| {
        0.5 * (hi - knots.iter().copied().filter(|&x| x < hi).fold(lo, f64::max))
    };
    let strip = match side {
        PoleSide::U0 => [u0, u0 + from_lo(s.u_knots(), u0, u1), v0, v1],
        PoleSide::U1 => [u1 - from_hi(s.u_knots(), u0, u1), u1, v0, v1],
        PoleSide::V0 => [u0, u1, v0, v0 + from_lo(s.v_knots(), v0, v1)],
        PoleSide::V1 => [u0, u1, v1 - from_hi(s.v_knots(), v0, v1), v1],
    };
    if !(positive(strip[1] - strip[0]) && positive(strip[3] - strip[2])) {
        return Ok(None);
    }
    let (lo, hi, dir) = match side {
        PoleSide::U0 | PoleSide::U1 => (strip[0], strip[1], Direction::U),
        PoleSide::V0 | PoleSide::V1 => (strip[2], strip[3], Direction::V),
    };
    let Some(band) = srf_band_bezier(s, lo, hi, dir) else {
        return Ok(None);
    };
    k.check_cancelled(OP)?;
    // the pole tests compare the strip's control points, so each span is restricted to the strip
    let flat: Vec<Patch> = patches_in(&band, Some(strip))?
        .iter()
        .map(Piece::restricted)
        .collect();
    // the strip as the pole tests read a net: `[iu][iv]`, one span deep
    let ps: Vec<Vec<Patch>> = match side {
        PoleSide::U0 | PoleSide::U1 => vec![flat],
        PoleSide::V0 | PoleSide::V1 => flat.into_iter().map(|p| vec![p]).collect(),
    };
    Ok(Some(ps))
}

/// `work(k, i)` for every `i` in `0..n`, in item order, or the first item's error: on threads
/// beside each other where the kernel shares items out ([`crate::beside::work_beside`]), each
/// item's counted work then added to `k`, else one after another on `k`, stopping at the first
/// error. The items are independent (a row of a net's points, a row of its patches'
/// certificates), so the answers are the same either way.
pub fn each_beside<T: Send>(
    k: &Kernel,
    n: usize,
    work: impl Fn(&Kernel, usize) -> Result<T> + Sync,
) -> Result<Vec<T>> {
    if n > 1 && !crate::beside::declines(k) {
        if let Some(made) = crate::beside::work_beside(k, n, &work) {
            return made
                .into_iter()
                .map(|(answer, counted)| {
                    k.work_counters.add_counted(&counted);
                    answer
                })
                .collect::<Vec<_>>()
                .into_iter()
                .collect();
        }
    }
    (0..n).map(|i| work(k, i)).collect()
}

/// Not upstream (#22809): the certified bound of `|G(u, v) - (S + d n)(u, v)|` over `G`'s
/// domain for a given B-spline `G`, rational or not, in `S`'s parametrisation, by the forms
/// [`certified_offset`] certifies its own `G` with (Elber and Cohen's bound on every
/// Bezier patch of `G`); infinite where a patch is not certified (its side or a
/// denominator not proved). Every breakpoint of `S` inside `G`'s domain must be one of
/// `G`'s, and `G`'s domain inside `S`'s, so each patch of `G` lies on one patch of `S`.
///
/// # Errors
///
/// `InvalidInput` for a zero distance, a `G` whose breakpoints do not refine `S`'s or whose
/// domain leaves it; those of the decompositions.
pub fn offset_bound(k: &Kernel, s: &Nurb, g: &Nurb, d: f64) -> Result<f64> {
    if !positive(d.abs()) {
        return Err(invalid("a zero offset distance"));
    }
    let b = Binomials::new();
    let (ub, vb, ps) = patches(s)?;
    let (gp_deg, gq_deg) = g.degrees();
    let (gub, _) = breakpoints(g.u_knots(), gp_deg)?;
    let (gvb, _) = breakpoints(g.v_knots(), gq_deg)?;
    // each of S's breakpoints inside G's domain is one of G's, and G's domain is inside S's
    let refines = |sb: &[f64], gb: &[f64]| match (sb.first(), sb.last(), gb.first(), gb.last()) {
        (Some(&s0), Some(&s1), Some(&g0), Some(&g1)) => {
            s0 <= g0
                && g1 <= s1
                && sb
                    .iter()
                    .filter(|&&x| x > g0 && x < g1)
                    .all(|x| gb.contains(x))
        }
        _ => false,
    };
    if !refines(&ub, &gub) || !refines(&vb, &gvb) {
        return Err(invalid(
            "an offset net whose patches do not refine its base's",
        ));
    }
    let gp = offset_patches(g)?;
    let mut worst: f64 = 0.0;
    for (iu, row) in gp.iter().enumerate() {
        let (Some(&a), Some(&bb)) = (gub.get(iu), gub.get(iu + 1)) else {
            return Err(invalid("offset u breakpoint"));
        };
        k.check_cancelled(OP)?;
        for (iv, gpatch) in row.iter().enumerate() {
            let (Some(&c), Some(&e)) = (gvb.get(iv), gvb.get(iv + 1)) else {
                return Err(invalid("offset v breakpoint"));
            };
            let forms = error_forms(&ub, &vb, &ps, [a, bb, c, e], gpatch, d, &b)?;
            let bound = forms.bound(d);
            // (a NaN bound stays NaN, which no acceptance passes)
            if bound
                .partial_cmp(&worst)
                .is_none_or(std::cmp::Ordering::is_gt)
            {
                worst = bound;
            }
        }
    }
    Ok(worst)
}

/// `judge` of every job, in the jobs' order, one after another: library code starts no threads
/// (`solidcore/AGENTS.md`). An error is the first in the jobs' order. The cancel token is
/// polled before each job (#28777 review, docs/offset-and-shell.md §8.7), so a cancel stops the
/// judging at the next patch, not after the last.
///
/// # Errors
///
/// A cancel; those of `judge`.
pub fn judge_patches<T>(
    k: &Kernel,
    jobs: &[ProofJob<'_>],
    judge: impl Fn(&ProofJob<'_>) -> Result<T>,
) -> Result<Vec<T>> {
    jobs.iter()
        .map(|j| {
            k.check_cancelled(OP)?;
            judge(j)
        })
        .collect()
}

/// The bound [`offset_net_bound`] proves for the net `g` (its patches `gp` over the breakpoints
/// `gub`, `gvb`) at the base's own parameters (the identity map), from the certificates the
/// construction's last round took on each patch (`proofs`, in `gp`'s order): bit for bit the
/// same value, since it folds the same certificates of the same patches in the same order. A
/// patch whose sides the identity map does not reproduce exactly (an enclosure's middle is not
/// the breakpoint), or whose base patch differs, is proved again on the sides that function
/// reads; a quarter certificate the round did not take is taken here. `None` where any of that
/// fails (the record's writer then proves the net itself, and meets the failure there).
///
/// # Errors
///
/// A cancel, polled once per row of patches and once after the last row or the one it gives up
/// at (the walk runs after the construction's last poll, and its callers return the net it ends
/// with; #28777 review): it is no `None`, which leaves the caller to compute the bound itself.
#[allow(clippy::too_many_arguments)]
pub fn record_bound(
    k: &Kernel,
    ub: &[f64],
    vb: &[f64],
    ps: &[Vec<Patch>],
    gub: &[f64],
    gvb: &[f64],
    gp: &[Vec<Patch>],
    proofs: &[PatchProof],
    d: f64,
    b: &Binomials,
) -> Result<Option<f64>> {
    let mut proofs = proofs.iter();
    let mut worst: f64 = 0.0;
    for (iu, row) in gp.iter().enumerate() {
        k.check_cancelled(OP)?;
        let Some(w) = record_row_bound([ub, vb, gub, gvb], ps, (iu, row), &mut proofs, worst, d, b)
        else {
            k.check_cancelled(OP)?;
            return Ok(None);
        };
        worst = w;
    }
    k.check_cancelled(OP)?;
    Ok(proofs.next().is_none().then_some(worst))
}

/// The key [`offset_net_bound`] keeps its answer under in the kernel's certificates
/// ([`crate::geom::certificates::Proof::OffsetNet`]): the two nets' content, the map and the
/// distance. A builder that already holds the bound of a net it made (the bound its last round
/// took on every patch) keeps it under this key ([`keep_offset_net_bound`]), so the record's
/// writer and reader read it instead of proving it.
pub fn offset_net_key(
    k: &Kernel,
    s: &Nurb,
    g: &Nurb,
    map: [AxisMap; 2],
    d: f64,
) -> Option<crate::geom::content::ContentId> {
    use crate::geom::certificates::{key_of_content, Proof};
    let [(ua, us), (va, vs)] = map;
    // A net with a weight of exactly one on every point is keyed as the polynomial net the
    // proof reads it as (no number changes): a body read back from its record holds its sheets'
    // nets with unit weights where the builder held them without any (solidcore#3551). A net
    // with another weight is a rational net, proved and keyed as it is (#28775).
    let held = polynomial_form(g);
    let keyed = held.as_deref().unwrap_or(g);
    key_of_content(k, Proof::OffsetNet, &[s, keyed], &[ua, us, va, vs, d])
}

/// Keeps `bound`, the value [`offset_net_bound`] gives for these numbers bit for bit, as its
/// answer: for a builder that reached it while building the net.
pub fn keep_offset_net_bound(
    k: &Kernel,
    s: &Nurb,
    g: &Nurb,
    map: [AxisMap; 2],
    d: f64,
    bound: f64,
) {
    use crate::geom::certificates::{lock, Certificate, Rigor};
    if let Some(key) = offset_net_key(k, s, g, map, d) {
        lock(k).keep(
            key,
            Certificate {
                value: bound,
                rigor: Rigor::Proved,
            },
        );
    }
}

/// The fold of `include` over the net's patches, each with the base patch under it (of the base
/// `s`, read by `base_patches`) and its range there: `include(base patch, range, net patch,
/// binomials, worst so far)` is the row's new worst.
pub fn net_bound_by(
    k: &Kernel,
    (s, base_patches): (&Nurb, impl Fn(&Nurb) -> Result<Patches>),
    g: &Nurb,
    map: [AxisMap; 2],
    d: f64,
    include: impl Fn(&Patch, [f64; 4], &Patch, &Binomials, f64) -> Result<f64> + Sync,
) -> Result<f64> {
    if !(d.is_finite() && d != 0.0) {
        return Err(invalid("an offset distance is finite and not zero"));
    }
    let g = polynomial_form(g)?;
    let g = g.as_ref();
    // a net is bicubic, or (#28775) a turned net of degree up to `MAX_NET_DEGREE` along its
    // profile, the degree its profile's continuity asks for
    let (gp_deg, gq_deg) = g.degrees();
    if ![gp_deg, gq_deg]
        .iter()
        .all(|deg| (DEGREE..=MAX_NET_DEGREE).contains(deg))
    {
        return Err(invalid(
            "a net is a spline of degree 3 to 4 in each direction",
        ));
    }
    let b = Binomials::new();
    let (ub, vb, ps) = base_patches(s)?;
    let gp = offset_patches(g)?;
    let (gub, _) = breakpoints(g.u_knots(), gp_deg)?;
    let (gvb, _) = breakpoints(g.v_knots(), gq_deg)?;
    // each row of the net's patches folded on its own, a row per item (on threads beside each
    // other: a big net has hundreds of thousands of patches), then the rows' folds: every
    // patch's bound is `min(whole, quarters)` wherever it can raise the fold, so the largest
    // is the same in any order of the patches
    let rows = each_beside(k, gp.len(), |wk, iu| -> Result<f64> {
        let (Some(row), Some(&a), Some(&bb)) = (gp.get(iu), gub.get(iu), gub.get(iu + 1)) else {
            return Err(invalid("net u breakpoint"));
        };
        let (a, bb) = (
            breakpoint_on_base(map[0], a, &ub),
            breakpoint_on_base(map[0], bb, &ub),
        );
        let mut worst: f64 = 0.0;
        for (iv, gpatch) in row.iter().enumerate() {
            wk.check_cancelled(OP)?;
            let (Some(&c), Some(&e)) = (gvb.get(iv), gvb.get(iv + 1)) else {
                return Err(invalid("net v breakpoint"));
            };
            let (c, e) = (
                breakpoint_on_base(map[1], c, &vb),
                breakpoint_on_base(map[1], e, &vb),
            );
            let (ui, vi) = (span_of(&ub, a), span_of(&vb, c));
            let piece_fits = matches!(
                (ub.get(ui), ub.get(ui + 1), vb.get(vi), vb.get(vi + 1)),
                (Some(&u0), Some(&u1), Some(&v0), Some(&v1))
                    if u0 <= a && bb <= u1 && v0 <= c && e <= v1
            );
            if !piece_fits {
                return Err(invalid("a net patch crosses a breakpoint of the base"));
            }
            let spatch = ps
                .get(ui)
                .and_then(|r| r.get(vi))
                .ok_or_else(|| invalid("no base patch under a net patch"))?;
            // Both are certified upper bounds of one quantity, the distance of this patch of the net
            // from the offset: the patch's own certificate, and the certificate over its four quarter
            // patches. The minimum of two upper bounds is an upper bound, so the smaller is taken
            // rigorously, not as a tuning. No tolerance enters, so a writer and a reader prove the
            // same value.
            worst = include(spatch, [a, bb, c, e], gpatch, &b, worst)?;
        }
        Ok(worst)
    })?;
    Ok(rows.into_iter().fold(0.0, f64::max))
}

/// How many nets the kernel's [`SampledNetMemo`] holds, and its hits and misses so far.
#[must_use]
pub fn sampled_net_memo_stats(k: &Kernel) -> (usize, u64, u64) {
    with_sampled_nets(k, |memo| (memo.entries.len(), memo.hits, memo.misses))
}

/// The remembered fit for `key`, counted as a hit or a miss.
pub fn remembered(k: &Kernel, key: crate::geom::content::ContentId) -> Option<Sampled> {
    with_sampled_nets(k, |memo| {
        let found = memo.entries.get(&key).cloned();
        if found.is_some() {
            memo.hits += 1;
        } else {
            memo.misses += 1;
        }
        found
    })
}

/// `f` on the kernel's [`SampledNetMemo`], made empty where the kernel holds none yet (or a
/// memo of another kind, which it replaces: either is only speed).
pub fn with_sampled_nets<R>(k: &Kernel, f: impl FnOnce(&mut SampledNetMemo) -> R) -> R {
    let mut slot = k
        .caches
        .layer_memo
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if !slot.as_ref().is_some_and(|m| m.is::<SampledNetMemo>()) {
        *slot = Some(Box::new(SampledNetMemo::default()));
    }
    let mut fresh = SampledNetMemo::default();
    let memo = slot
        .as_mut()
        .and_then(|m| m.downcast_mut::<SampledNetMemo>())
        .unwrap_or(&mut fresh);
    f(memo)
}

/// The digest of everything a sampled offset net reads: the base's degrees, knots and control
/// points, the distance and the tolerance. The kernel's settings are not in it: the sampled fit
/// reads none of them (only its stop and its workers), so a shell's executive, whose kernel
/// context differs from the detection's, finds the net the detection fitted. `None` when the
/// kernel keeps no memos ([`Kernel::memoize_curve_caches`]).
pub fn sampled_net_key(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
) -> Option<crate::geom::content::ContentId> {
    use crate::geom::content::{Content, Digest};
    if !k.memoize_curve_caches {
        return None;
    }
    let mut g = Digest::new();
    g.tag(0x5A4E_7E75);
    let (p, q) = s.degrees();
    g.usize(p);
    g.usize(q);
    g.f64s(s.u_knots());
    g.f64s(s.v_knots());
    let rows = s.cpts();
    g.usize(rows.len());
    for row in &rows {
        row.as_slice().content(&mut g)?;
    }
    g.f64(d);
    g.f64(tol);
    Some(g.finish())
}
