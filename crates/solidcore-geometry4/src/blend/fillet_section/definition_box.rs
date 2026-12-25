// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box` has in this crate, besides all that the crates below have under this name.


use super::certificate::every_crossing_face_held;
use super::certificate::feet_cross_a_knot;
use super::certificate::is_foot_past_domain_end;
use super::certificate::knot_cuts;
use super::certificate::law_series;
use super::certificate::no_part_of_the_box;
use super::certificate::onto_leader_ends;
use super::certificate::partials_hull;
use super::certificate::Enclosure;
use super::certificate::EndContinuation;
use super::certificate::GnLaw;
use super::certificate::NurbsCurve;
use super::certificate::SpanAt;
use super::definition::{t2_pow, tv_dot, T2Of, TvOf};
use super::feet_tm::Ft;
use super::form::{gn_form, gn_form_t, GnSectionForm};
use super::interval::{cmax, cmin, Ivl};
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::knot;
use super::station::smax;
use super::station::Nurbs;
use super::station::Partials;
use super::station::StationOptions;
use super::tay::gn_half_angle;
use super::tay::gn_invert;
use super::tay::gn_target;
use super::tay::gn_wedge_cos;
use super::tay::Tay;
use super::tay::TAY;
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::NOW;
use crate::surface::procedural_blend::PROCEDURAL_BLEND_TYPE;
use std::sync::Arc;

/// The operation this module's failures name.
pub const OP: &str = "blend::fillet_section::definition_box";

/// `sm_T2Of<sm_Ivl>`: a series in `(sigma, dt)` enclosed.
pub type T2 = T2Of<Ivl>;

/// `sm_TVT<sm_Ivl>`.
pub type Tv = TvOf<Ivl>;

/// `sm_GnDefPiece`: the station at the middle of one piece of a definition's net along s,
/// solved once: the feet's guesses over the piece.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DefPiece {
    /// `lState`: 0 not solved yet, 1 solved, -1 the station did not solve.
    pub state: i8,
    /// `dS`: the piece's middle.
    pub s: f64,
    /// `ax`: the feet there, their first s-derivatives and second over 2.
    pub ax: [[f64; 4]; 3],
}

impl DefPiece {
    /// Not solved yet.
    pub const NONE: Self = Self {
        state: 0,
        s: 0.0,
        ax: [[0.0; 4]; 3],
    };
}

/// One finite, non-rational span of degree one. Raw curve data can have a knot
/// count or control weights that disagree with the degree.
pub fn is_linear_radius_law(law: &BSplineCurve) -> bool {
    let Ok(curve) = law.nurb_ref() else {
        return false;
    };
    let [first, lo, hi, last] = curve.knots() else {
        return false;
    };
    let [a, b] = curve.cpts() else {
        return false;
    };
    curve.degree() == 1
        && first.is_finite()
        && last.is_finite()
        && first <= lo
        && lo < hi
        && hi <= last
        && (hi - lo).is_finite()
        && [a, b]
            .into_iter()
            .all(|p| p.w == NOW && p.to_array().into_iter().all(f64::is_finite))
}

/// `sm_BernTaylorOver`: `p^(j)(t) / j!`, `j <= lj`, of the polynomial of Bernstein
/// coefficients `b`, at every t in `t`.
#[must_use]
pub fn bern_taylor_over(b: &[f64], t: Ivl, lj: usize) -> Vec<Ivl> {
    let d: Vec<Ivl> = b.iter().map(|&x| Ivl::from(x)).collect();
    bern_taylor_ivl_over(&d, t, lj)
}

/// Not the fork's (#13644): [`bern_taylor_over`] of Bernstein coefficients each known only
/// within an interval, at every t in `t`.
#[must_use]
pub fn bern_taylor_ivl_over(b: &[Ivl], t: Ivl, lj: usize) -> Vec<Ivl> {
    let mut out = vec![Ivl::from(0.0); lj + 1];
    let mut d = b.to_vec();
    let mut fact = 1.0_f64;
    let mut j_fact = 1.0_f64;
    let mut j = 0;
    while j <= lj && !d.is_empty() {
        if j > 0 {
            j_fact *= j as f64;
        }
        // de Casteljau at every t of the interval
        let mut w = d.clone();
        for r in 1..w.len() {
            for q in 0..(w.len() - r) {
                let (Some(&a), Some(&c)) = (w.get(q), w.get(q + 1)) else {
                    continue;
                };
                if let Some(x) = w.get_mut(q) {
                    *x = (Ivl::from(1.0) - t) * a + t * c;
                }
            }
        }
        if let (Some(o), Some(&w0)) = (out.get_mut(j), w.first()) {
            *o = Ivl::from(fact) * w0 / Ivl::from(j_fact);
        }
        // the derivative's coefficients: deg (b_{q+1} - b_q)
        let deg = (d.len() - 1) as f64;
        let next: Vec<Ivl> = d
            .windows(2)
            .map(|p| match p {
                [a, b] => *b - *a,
                _ => Ivl::from(0.0),
            })
            .collect();
        fact *= deg;
        d = next;
        j += 1;
    }
    out
}

/// Not the fork's (#13644): the range of the polynomial of Bernstein coefficients `b` over
/// every t of `t`, enclosed by the hull of its Bernstein coefficients on `[t.lo, t.hi]`, the
/// blossom values `P(a^(n-k), c^k)` (`a`, `c` the box's ends, de Casteljau's steps at `a`
/// then at `c`; the convex hull property, Farin, "Curves and Surfaces for CAGD", ch. 5).
/// De Casteljau over the interval `t` itself takes `1 - t` and `t` apart, so over a box
/// across most of `[0, 1]` a positive polynomial's lower end falls to about 0; the hull
/// keeps it. `None` where the box is empty or not finite.
#[must_use]
pub fn bern_range_over(b: &[Ivl], t: Ivl) -> Option<Ivl> {
    if !(t.lo.is_finite() && t.hi.is_finite()) || t.lo > t.hi || b.is_empty() {
        return None;
    }
    let (a, c) = (Ivl::from(t.lo), Ivl::from(t.hi));
    let n = b.len() - 1;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for k in 0..=n {
        let mut w = b.to_vec();
        for r in 1..=n {
            let u = if r <= n - k { a } else { c };
            for q in 0..=(n - r) {
                let (Some(&x), Some(&y)) = (w.get(q), w.get(q + 1)) else {
                    return None;
                };
                if let Some(z) = w.get_mut(q) {
                    *z = (Ivl::from(1.0) - u) * x + u * y;
                }
            }
        }
        let p = *w.first()?;
        lo = cmin(lo, p.lo);
        hi = cmax(hi, p.hi);
    }
    Some(Ivl::new(lo, hi))
}

/// Not upstream (#20432): the box `[ua, ub] x [va, vb]` cut to the net's knots in each
/// direction where it overlaps them. The face is the net's domain mapped onto the definition, so
/// a probe box around a point on the net's edge reaches past it (by 2e-12 on `wr698`'s chamfer)
/// into definition that is not the face: there, the chamfer's net ends on an inner knot of its
/// leader where the leader is only `C^0`, and the uncut box crossed it and was refused. The cut
/// box holds every point of the face the whole box does. A side wholly past the knots, or with an
/// end that is not finite, is left as it is, for the later checks to refuse.
pub fn onto_net(net: &Nurbs, [ua, ub, va, vb]: [f64; 4]) -> [f64; 4] {
    let cut = |lo: f64, hi: f64, knots: &[f64], p: usize, n: usize| {
        let (first, last) = (knot(knots, p as isize), knot(knots, n as isize));
        if !(lo.is_finite() && hi.is_finite()) || hi < first || lo > last {
            (lo, hi)
        } else {
            (lo.max(first), hi.min(last))
        }
    };
    let (ua, ub) = cut(ua, ub, &net.u, net.p, net.nu);
    let (va, vb) = cut(va, vb, &net.v, net.q, net.nv);
    [ua, ub, va, vb]
}

/// The circle over `s x t` from the feet's enclosure `e` (its rails and centre in s):
/// the arc from the first rail to the second about the ball's or touch circle's centre, weights 1,
/// cos(theta / 2), 1, as `EvaluateDefinition` makes it, in `(sigma, dt)` to total order `lk`
/// (the rest is not asked for). With `chord`, a chamfer's chord between the rails instead,
/// `(1 - t) rho_1 + t rho_2` (#20432).
///
/// # Errors
///
/// `SM_ERR` where a radius or the arc's weight is not proved positive.
pub fn arc_over(e: &Enclosure, t: Ivl, lk: usize, chord: bool, touch: bool) -> Result<Tv> {
    let one = Ivl::from(1.0);
    let mut rho1 = Tv::zero_with_order(lk, lk, lk);
    let mut rho2 = rho1.clone();
    let mut m = rho1.clone();
    let [f0, f1] = &e.f;
    for c in 0..3 {
        for i in 0..=lk {
            let get = |v: &VSer<Ivl>| v.a.get(c).map_or_else(|| Ivl::from(0.0), |x| x.at(i, 0));
            if let (Some(r1), Some(r2), Some(mc)) =
                (rho1.a.get_mut(c), rho2.a.get_mut(c), m.a.get_mut(c))
            {
                r1.set(i, 0, get(f0));
                r2.set(i, 0, get(f1));
                mc.set(i, 0, get(&e.v));
            }
        }
    }
    if chord {
        // the chord (#2486): (1 - t) rho_1 + t rho_2, as `EvaluateDefinition` makes it, the linear
        // Bernstein basis about every t of the box (#20432)
        let lj = if lk < 1 { lk } else { 1 };
        let basis = [[1.0, 0.0], [0.0, 1.0]].map(|u| {
            let mut bb = T2::with_order(lk, lk, Ivl::from(0.0), lk);
            for (j, &x) in bern_taylor_over(&u, t, lj).iter().enumerate() {
                bb.set(0, j, x);
            }
            bb
        });
        let [bs0, bs1] = &basis;
        return Ok(rho1.times(bs0).add(&rho2.times(bs1)));
    }
    if touch {
        let mut tangent = Tv::zero_with_order(lk, lk, lk);
        for (dc, c) in tangent.a.iter_mut().zip(&e.v.a) {
            for i in 0..=lk {
                dc.set(i, 0, Ivl::from((i + 1) as f64) * c.at(i + 1, 0));
            }
        }
        let inv_speed2 = t2_pow(&tv_dot(&tangent, &tangent), -1.0)?;
        let along = tv_dot(&rho1.sub(&m), &tangent).mul(&inv_speed2);
        m = m.add(&tangent.times(&along));
    }
    let b1 = rho1.sub(&m);
    let b2 = rho2.sub(&m);
    let i1 = t2_pow(&tv_dot(&b1, &b1), -0.5)?;
    let i2 = t2_pow(&tv_dot(&b2, &b2), -0.5)?;
    // cos^2(theta / 2)
    let half = tv_dot(&b1, &b2)
        .mul(&i1)
        .mul(&i2)
        .add(&T2::with_order(lk, lk, one, lk))
        .scale(Ivl::from(0.5));
    let w = t2_pow(&half, 0.5)?;
    let inv_w2 = t2_pow(&half, -1.0)?;
    let p1 = m.add(&rho1.add(&rho2).scale(Ivl::from(0.5)).sub(&m).times(&inv_w2));
    // the quadratic Bernstein basis about every t of the box: B0 = (1 - t)^2,
    // B1 = 2 t (1 - t), B2 = t^2
    let unit = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let lj = if lk < 2 { lk } else { 2 };
    let basis = unit.map(|u| {
        let mut bb = T2::with_order(lk, lk, Ivl::from(0.0), lk);
        for (j, &x) in bern_taylor_over(&u, t, lj).iter().enumerate() {
            bb.set(0, j, x);
        }
        bb
    });
    let [bs0, bs1, bs2] = &basis;
    let wb1 = w.mul(bs1);
    let inv_den = t2_pow(&bs0.add(&wb1).add(bs2), -1.0)?;
    Ok(rho1
        .times(bs0)
        .add(&p1.times(&wb1))
        .add(&rho2.times(bs2))
        .times(&inv_den))
}

/// Not the fork's (#13644): a G^n section of the fixed form `form` over `s x t` from the
/// feet's enclosure `e`, whose series hold the jets `c_ik` to `n` across, as
/// `EvaluateDefinition` makes it: `sum_ik c_ik(sigma) G_ik(t) / W(t)`, `G_ik` and `W` the
/// form's rows of jet k of face i and its weights in the Bernstein basis of degree `3n + 1`
/// over every t of the box ([`bern_taylor_over`]), in `(sigma, dt)` to total order `lk`.
///
/// # Errors
///
/// `SM_ERR` where the weight `W` is not proved positive over `t`.
pub fn form_over(e: &Enclosure, form: &GnSectionForm, n: usize, t: Ivl, lk: usize) -> Result<Tv> {
    let across = |b: &[f64]| {
        let mut x = T2::with_order(lk, lk, Ivl::from(0.0), lk);
        for (j, c) in bern_taylor_over(b, t, lk).into_iter().enumerate() {
            x.set(0, j, c);
        }
        x
    };
    let inv_w = t2_pow(&across(&form.w), -1.0)?;
    let mut sum = Tv::zero_with_order(lk, lk, lk);
    for (ff, gf) in e.f.iter().zip(&form.g) {
        for (kk, gk) in gf.iter().enumerate().take(n + 1) {
            let mut c = Tv::zero_with_order(lk, lk, lk);
            for (cq, fq) in c.a.iter_mut().zip(&ff.a) {
                for i in 0..=lk {
                    cq.set(i, 0, fq.at(i, kk));
                }
            }
            sum = sum.add(&c.times(&across(gk).mul(&inv_w)));
        }
    }
    Ok(sum)
}

/// The stop the caller asked for ([`SolidError::is_cancelled`]: a cancel, or the work budget
/// spent) in `e` or its chain of causes, as it was raised; `None` where there is none.
pub fn stop_in(e: &SolidError) -> Option<SolidError> {
    let mut at = Some(e);
    while let Some(x) = at {
        if x.is_cancelled() {
            return Some(x.clone());
        }
        at = x.cause();
    }
    None
}

/// Smooth centred-form data returned alongside [`definition_partials_over_box_centred`]
/// when the box stays on one leader piece and crosses no support knot line, so both `mid`
/// (order `lk` at exact `(u_mid, v_mid)`) and `wide` (order `lk + 1` over the box) certify a
/// `C^{lk+1}` mean-value bound directly.
pub struct CentredPartials {
    pub mid: Partials<Ivl>,
    pub wide: Partials<Ivl>,
    pub u_mid: f64,
    pub v_mid: f64,
}

/// The most orders of the definition's Taylor expansion at the feet's middle that
/// [`definition_partials_tm`] takes: the feet's models hold degree `FEET_TM_N - 1`, so a
/// power of `(u - um, v - vm)` past that is bounded over the piece into the remainder
/// anyway.
pub const TM_DEPTH: usize = super::feet_tm::FEET_TM_N;
