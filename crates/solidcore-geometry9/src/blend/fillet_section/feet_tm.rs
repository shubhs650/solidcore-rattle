// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::feet_tm` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::blend::fillet_section::feet_tm::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::feet_tm::*;

use super::certificate::{inverse4, Enclosure, GnLaw, NurbsCurve, SpanAt};
use super::definition_box::{definition_partials_tm, GnDefFace};
use super::form::binom;
use super::interval::{cmax, round_down, round_up, Ivl};
use super::series::{Ser, Trunc, VSer, MAX_S, V3};
use super::shared_profile::StationRule;
use super::station::{
    ders_basis_flat, gn_jacobian_ref, gn_linearize_ref, gn_top_jets, knot, span, GnIncremental,
    GnSystem, Nurbs, Partials,
};
use super::taylor_model::TmN;
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionProof};
use crate::error::{Result, SolidError};
use crate::geom::krawczyk::{contraction_in, plus_c_times, radii_in, start_minus_y};
use crate::kernel::Kernel;

/// `SM_GN_TRY`: a failed evaluation proves nothing (`Ok(None)`); a cancel ends the
/// operation.
macro_rules! tm_try {
    ($e:expr) => {
        match $e {
            Ok(v) => v,
            Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => return Err(e),
            Err(_) => return Ok(None),
        }
    };
}

/// The feet's series over `at.s`, to order `order_s` in s and `n` in tau, enclosed by
/// Taylor models in s (see the [module](self)); `None` where the tube is not proved (or an
/// evaluation fails: nothing is proved). `mid`: the piece's middle, the models' expansion
/// point; `seed`: the feet's series there (a point enclosure: their middles make the
/// tube's polynomial). The faces' pieces are `at.ku`, `at.kv`, the leader's `at.leader`
/// (as [`super::certificate::gn_enclose`] sets them). The returned [`Enclosure`] holds each
/// model's range over the piece.
///
/// # Errors
///
/// `InvalidInput` when `order_s` or `n` exceeds the series' size.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn gn_enclose_tm(
    k: &Kernel,
    faces_n: [&Nurbs; 2],
    leader_n: &NurbsCurve,
    at: &SpanAt,
    r: [f64; 2],
    side: [f64; 2],
    n: usize,
    order_s: usize,
    law: Option<&GnLaw<'_>>,
    mid: f64,
    seed: &[Ser<Ivl>; 4],
    defs: [Option<&mut GnDefFace<'_>>; 2],
) -> Result<Option<Enclosure>> {
    crate::profile::profile_scope!(k, "blend::certificate::gn_enclose_tm");
    k.check_cancelled(OP)?;
    let tr = Trunc::new(order_s, n)?;
    // [mid - delta, mid + delta] holds the piece
    let delta = round_up(cmax(at.s.hi - mid, mid - at.s.lo));
    if !(delta.is_finite() && delta >= 0.0 && mid.is_finite()) {
        return Ok(None);
    }
    let rule = law.and_then(GnLaw::rule);
    let law_r = match law {
        Some(law @ GnLaw::Curve { .. }) => Some(tm_try!(law_series_tm(law, mid, delta, order_s))),
        _ => None,
    };
    let law_r = law_r.as_ref();
    let (leader, tangent) = tm_try!(leader_series_tm(leader_n, mid, delta, tr, at.leader));
    let [ku0, ku1] = at.ku;
    let [kv0, kv1] = at.kv;
    let [mut d0, mut d1] = defs;
    let mut partials = |x: &[Ft; 4], lk: usize| -> Result<[Partials<Ft>; 2]> {
        let [n0, n1] = faces_n;
        let [x0, x1, x2, x3] = *x;
        let p0 = match &mut d0 {
            Some(d) => definition_partials_tm(k, d, n0, ku0, kv0, x0, x1, lk)?,
            None => nurbs_partials_tm(n0, ku0, kv0, x0, x1, lk)?,
        };
        let p1 = match &mut d1 {
            Some(d) => definition_partials_tm(k, d, n1, ku1, kv1, x2, x3, lk)?,
            None => nurbs_partials_tm(n1, ku1, kv1, x2, x3, lk)?,
        };
        Ok([p0, p1])
    };

    // the tube's polynomial: the middle's coefficients, x_j(m) (delta t)^j
    let mut p0 = [Ft::constant(IZ); 4];
    for (pc, sc) in p0.iter_mut().zip(seed) {
        let mut coeffs = [0.0_f64; FEET_TM_N];
        let mut pow = 1.0_f64;
        for (j, cj) in coeffs.iter_mut().enumerate().take(MAX_S + 1) {
            if j > 0 {
                pow *= delta;
            }
            *cj = sc.at(j, 0).mid() * pow;
        }
        if !coeffs.iter().all(|c| c.is_finite()) {
            return Ok(None);
        }
        *pc = Ft::from_points(&coeffs);
    }
    // G at the polynomial for every t, and the preconditioner: Y, the inverse of the
    // Jacobian there at t = 0
    let pz = tm_try!(partials(&p0, 2));
    let [pz0, pz1] = &pz;
    let (g0, jac0) = tm_try!(gn_linearize_ref(
        [pz0, pz1],
        &p0,
        &leader,
        &tangent,
        r,
        side,
        law_r,
        rule,
    ));
    let jm = jac0.map(|row| row.map(|j| j.c.first().map_or(f64::NAN, |c| c.mid())));
    let y = tm_try!(inverse4(&jm));
    let dm = minus_y_times(&y, &g0);
    let dr = dm.map(|d| d.range());
    // the tube: a box R about the polynomial whose Krawczyk image lies inside it
    let (_, cr0, q0, _) = contraction_ranges(&y, &jac0, &jm);
    let next_radii = |cr: &[[Ivl; 4]; 4], q: f64| -> Option<[f64; 4]> {
        let contracts = q < 1.0;
        if !contracts {
            return None;
        }
        // K's radii are at most d + |C| w: w = (I - |C|)^-1 d holds them; a half more, to
        // clear rounding and the change of C with the tube
        let d = dr.map(Ivl::mag);
        let mut w = d;
        for _ in 0..200 {
            let mut wn = [0.0_f64; 4];
            for ((wni, &di), ci) in wn.iter_mut().zip(&d).zip(cr) {
                *wni = di;
                for (cij, &wj) in ci.iter().zip(&w) {
                    *wni += cij.mag() * wj;
                }
            }
            w = wn;
        }
        let mut rr = [0.0_f64; 4];
        for ((ri, &wi), pc) in rr.iter_mut().zip(&w).zip(&p0) {
            let m0 = pc.c.first().map_or(f64::NAN, |c| c.mid());
            *ri = 1.5 * wi + 1.0e-13 * (1.0 + m0.abs());
        }
        rr.iter().all(|x| x.is_finite()).then_some(rr)
    };
    let Some(mut rr) = next_radii(&cr0, q0) else {
        return Ok(None);
    };
    let mut proved: Option<[Ivl; 4]> = None;
    for _ in 0..8 {
        let mut tube = p0;
        for (tc, &ri) in tube.iter_mut().zip(&rr) {
            *tc = tc.with_rem(Ivl::new(-ri, ri));
        }
        let pt = tm_try!(partials(&tube, 2));
        let [pt0, pt1] = &pt;
        let jac = tm_try!(gn_jacobian_ref(
            [pt0, pt1],
            &tube,
            &leader,
            &tangent,
            r,
            side,
            law_r,
            rule,
        ));
        let (_, cr, q, _) = contraction_ranges(&y, &jac, &jm);
        let contracts = q < 1.0;
        if !contracts {
            return Ok(None);
        }
        // K's remainder about the polynomial: D + C R
        let kk = plus_c_times(dr, &cr, &rr.map(|rj| Ivl::new(-rj, rj)));
        let inside = kk.iter().zip(&rr).all(|(v, &ri)| v.lo > -ri && v.hi < ri);
        if inside {
            proved = Some(kk);
            break;
        }
        // a larger tube (never a smaller one) from this one's contraction
        let Some(next) = next_radii(&cr, q) else {
            return Ok(None);
        };
        for (ri, &ni) in rr.iter_mut().zip(&next) {
            *ri = cmax(*ri, ni);
        }
    }
    let Some(kk) = proved else {
        return Ok(None);
    };
    // the branch: the tube at the middle (t = 0, the polynomial its constant) holds the
    // middle's root, so the tube's one root for every t is the feet's continued from there
    for ((pc, sc), &ri) in p0.iter().zip(seed).zip(&rr) {
        let c0 = pc.c.first().copied().unwrap_or_else(Ivl::whole) + Ivl::new(-ri, ri);
        let e = sc.at(0, 0);
        if !(c0.lo <= e.lo && e.hi <= c0.hi) {
            return Ok(None);
        }
    }
    // the root, for every t: p0(t) plus K's remainder (within R)
    let mut x0 = p0;
    for ((xc, &ki), &ri) in x0.iter_mut().zip(&kk).zip(&rr) {
        let lo = cmax(ki.lo, -ri);
        let hi = if ki.hi < ri { ki.hi } else { ri };
        *xc = xc.with_rem(Ivl::new(lo, hi));
    }

    // the coefficients, order by order: x = b + C x, b = -Y R, C over the root's tube
    let lk = tr.s() + tr.e() + 1;
    let pk = tm_try!(partials(&x0, lk.max(2)));
    let [pk0, pk1] = &pk;
    let jk = tm_try!(gn_jacobian_ref(
        [pk0, pk1],
        &x0,
        &leader,
        &tangent,
        r,
        side,
        law_r,
        rule,
    ));
    let (cm, cr, q, scales) = contraction_ranges(&y, &jk, &jm);
    // 1 - q rounded down: the quotient rounded up is then at least the exact one
    let gap = round_down(1.0 - q);
    if !(gap.is_finite() && gap > 0.0) {
        return Ok(None);
    }
    let sysk = system_tm(&pk, &leader, &tangent, r, side, law_r, rule);
    let mut sx = x0.map(Ser::constant);
    // each order's G takes the lower orders' series as the last one left them: they are
    // kept, and only the coefficients x's new ones reach are computed (bit for bit a
    // whole evaluation's)
    let mut series = GnIncremental::new(&sysk);
    let eps_solved = if n >= 1 { tr.e().min(n - 1) } else { tr.e() };
    for tot in 1..=(tr.s() + tr.e()) {
        let eps = eps_solved.min(tot);
        if tot > tr.s() + eps {
            continue;
        }
        let before = series.computed();
        let evaluated = series.evaluate_g(&sx, tr.computing(tot, eps));
        let mut early_err = None;
        let mut not_finite = false;
        match evaluated {
            Ok(sg) => {
                for i in 0..=tr.s().min(tot) {
                    let kk = tot - i;
                    // the section's jets of order n are the face curve's
                    if kk > tr.e() || (n >= 1 && kk >= n) {
                        continue;
                    }
                    let b = minus_y_times(&y, &sg.each_ref().map(|g| g.at(i, kk)));
                    // P: close to the root, b + C P iterated on the middles
                    let mut pp = b.map(|x| x.mid_poly());
                    for _ in 0..4 {
                        pp = plus_c_times(b, &cm, &pp).map(|x| x.mid_poly());
                    }
                    // the defect D = b + C P - P, and |x - P| <= |D| / (1 - q), in the norm
                    // q was taken in (#13692)
                    let mut b_minus_p = b;
                    for (bp, &pi) in b_minus_p.iter_mut().zip(&pp) {
                        *bp = *bp - pi;
                    }
                    let dd = plus_c_times(b_minus_p, &cm, &pp).map(|v| v.range());
                    let e = radii_in(&dd.map(Ivl::mag), gap, scales.as_ref());
                    if !e.iter().all(|x| x.is_finite()) {
                        not_finite = true;
                        break;
                    }
                    let rems = plus_c_times(dd, &cr, &e.map(|ej| Ivl::new(-ej, ej)));
                    for ((sxc, &pc), &rem) in sx.iter_mut().zip(&pp).zip(&rems) {
                        sxc.set(i, kk, pc.with_rem(rem));
                    }
                }
            }
            Err(err) => early_err = Some(err),
        }
        k.work_counters
            .add_feet_tm_coefficients(series.computed().saturating_sub(before));
        if let Some(err) = early_err {
            return match err {
                e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. }) => Err(e),
                _ => Ok(None),
            };
        }
        if not_finite {
            return Ok(None);
        }
    }
    let need_top = n >= 1 && n <= tr.e();
    let before = series.computed();
    let evaluated = series.evaluate_final(&sx, tr, need_top);
    k.work_counters
        .add_feet_tm_coefficients(series.computed().saturating_sub(before));
    tm_try!(evaluated);
    let (mut f, v, nrm) = series.into_fv(tr, need_top);
    if let Some(nrm) = nrm {
        gn_top_jets(n, tr, &nrm, &mut f);
    }
    let range_ser = |s: &Ser<Ft>| {
        let mut o = Ser::constant(IZ);
        for i in 0..=tr.s() {
            for kk in 0..=tr.e() {
                o.set(i, kk, s.at(i, kk).range());
            }
        }
        o
    };
    let range_vser = |s: &VSer<Ft>| VSer {
        a: s.a.each_ref().map(range_ser),
    };
    let mut ds = [[0.0_f64; 2]; 2];
    let mut ds_lo = [[0.0_f64; 2]; 2];
    for ((dsf, dsl), pf) in ds.iter_mut().zip(ds_lo.iter_mut()).zip(&pk) {
        let (su, sv) = (pf.at(1, 0), pf.at(0, 1));
        let len = |c: V3<Ft>, f: fn(Ivl) -> f64| {
            let (x, y, z) = (f(c.x.range()), f(c.y.range()), f(c.z.range()));
            crate::geom::vector3d::sqrt(x * x + y * y + z * z)
        };
        *dsf = [len(su, Ivl::mag), len(sv, Ivl::mag)];
        *dsl = [len(su, Ivl::mig), len(sv, Ivl::mig)];
    }
    Ok(Some(Enclosure {
        f: f.each_ref().map(range_vser),
        x: sx.each_ref().map(range_ser),
        ds,
        ds_lo,
        v: range_vser(&v),
    }))
}
