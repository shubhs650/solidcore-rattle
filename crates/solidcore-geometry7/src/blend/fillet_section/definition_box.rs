// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::definition_box::*;

use super::certificate::every_crossing_face_held;
use super::certificate::feet_cross_a_knot;
use super::certificate::gn_w_root;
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
use super::section::{gn_equal_area_w, GN_MAX_ORDER, GN_THUMBWEIGHT_EQUAL_AREA};
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::knot;
use super::station::smax;
use super::station::Nurbs;
use super::station::Partials;
use super::station::StationOptions;
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, GnAreaCells, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::NOW;
use crate::surface::procedural_blend::{ProceduralBlend, PROCEDURAL_BLEND_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};
use std::sync::Arc;

/// Not the fork's (#13644): a definition the volume enclosure reads on its section, the
/// ball's circle at constant radius or with one linear radius span, or a G^n section (order 2 to
/// [`GN_MAX_ORDER`]) of a fixed thumbweight below 1, of constant offsets (no radius law;
/// the feet are enclosed on each support's offset) between two NURBS faces, whose form's
/// coefficients are finite (a thumbweight far enough below 0 overflows them), or at the
/// equal area thumbweight ([`GN_THUMBWEIGHT_EQUAL_AREA`], the default).
/// A G^n section's rows are then one rational form in t ([`gn_form`]) over the feet's jets,
/// `S = sum_ik c_ik(s) G_ik(t) / W(t)`, which `EvaluateDefinition` makes and the
/// enclosure takes as it is. The equal area thumbweight is resolved at every station, so
/// the form varies along s: its w is enclosed as a series in s from the feet's
/// ([`equal_area_w`]), and the form's rows with it.
#[must_use]
pub fn section_enclosable(surface: &Surface) -> bool {
    let SurfaceKind::ProceduralBlend(d) = surface.kind() else {
        return false;
    };
    let order = d.order() as usize;
    if order == 1 {
        let Some(law) = d.law() else {
            return definition_enclosable(surface);
        };
        // The feet's solve reads the supports themselves. The interval solve must see
        // those same surfaces in their NURBS form, including supports with kept definitions.
        return has_nurbs_supports(d)
            && (0..2).all(|i| d.support(i).is_some_and(|s| !s.net_is_fitted()))
            && is_linear_radius_law(law);
    }
    let w = d.def.thumbweight;
    let equal_area = w == GN_THUMBWEIGHT_EQUAL_AREA;
    let fixed = !equal_area && w.is_finite() && w < 1.0;
    if !(2..=GN_MAX_ORDER).contains(&order) || !(fixed || equal_area) || d.law().is_some() {
        return false;
    }
    if equal_area {
        return has_nurbs_supports(d);
    }
    let form = gn_form(order, w);
    let finite = form
        .w
        .iter()
        .chain(form.g.iter().flatten().flatten())
        .all(|x| x.is_finite());
    finite && has_nurbs_supports(d)
}

/// Not the fork's (#13644): the equal area thumbweight `w(s)` of a G^n section of order `n`,
/// as `EvaluateDefinition` resolves it at every station: the root of `I(w) = Tg(u(s))`, `u`
/// half the angle between the ball's radii to its contacts, from their cosine's series `x`
/// (`x = (F1 - V).(F2 - V) / (r1 r2)`, `u = acos(x) / 2`). Its Taylor coefficients in s to
/// [`TAY`], each holding the coefficient at every s at which `x`'s hold theirs: the root by
/// interval Newton about the float one ([`gn_w_root`], as the certificate proves it), the
/// rest by the inversion of `I`'s series over it ([`gn_invert`]), the operations of the
/// definition's series in interval arithmetic. `None` where the root is not proved or a
/// coefficient is not finite.
///
/// # Errors
///
/// The caller's stop (checked first: the root's sums are the costly part), a defect or a
/// caller's stop from the float root.
pub fn equal_area_w(
    k: &Kernel,
    cells: &mut GnAreaCells,
    n: usize,
    x: &Tay<Ivl>,
) -> Result<Option<Tay<Ivl>>> {
    k.check_cancelled(OP)?;
    let u = gn_half_angle(x);
    let u0 = u.at(0);
    if !u0.is_finite() {
        return Ok(None);
    }
    let guess = match gn_equal_area_w(k, n, u0.mid()) {
        Ok(w) => w,
        Err(e) if e.is_defect() || e.is_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let tg = gn_target(&u);
    let Some(w0) = gn_w_root(k, cells, guess, tg.at(0)) else {
        return Ok(None);
    };
    let w = gn_invert(&tg, &cells.over(k, w0), w0);
    Ok(w.c.iter().all(|c| c.is_finite()).then_some(w))
}

/// Not the fork's (#13644): a G^n section at the equal area thumbweight over `s x t` from
/// the feet's enclosure `e`, as [`form_over`] takes a fixed form: its w as a series in
/// sigma ([`equal_area_w`], from the cosine `x` of the feet's and the centre's series over
/// the box, offsets `r`), the form's rows and weights over it ([`gn_form_t`]), so each
/// row's Bernstein coefficients are series in sigma, taken to `(sigma, dt)` over every t of
/// the box ([`bern_taylor_ivl_over`]).
///
/// # Errors
///
/// `SM_ERR` where w is not proved over the box or `W` is not proved positive over it; those
/// of [`equal_area_w`].
#[allow(clippy::too_many_arguments)]
pub fn equal_area_over(
    k: &Kernel,
    cells: &mut GnAreaCells,
    e: &Enclosure,
    n: usize,
    r: [f64; 2],
    t: Ivl,
    lk: usize,
) -> Result<Tv> {
    let mut x = gn_wedge_cos::<Ivl>(&e.f, &e.v, 1.0, TAY);
    let inv_rr = Ivl::from(1.0) / (Ivl::from(r[0]) * Ivl::from(r[1]));
    for xi in &mut x.c {
        *xi = *xi * inv_rr;
    }
    let Some(w) = equal_area_w(k, cells, n, &x)? else {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionNotProved(SectionProof::Enclosure),
        ));
    };
    let form = gn_form_t(n, w);
    let across = |b: &[Tay<Ivl>]| {
        let mut x = T2::with_order(lk, lk, Ivl::from(0.0), lk);
        for i in 0..=lk.min(TAY) {
            let row: Vec<Ivl> = b.iter().map(|c| c.at(i)).collect();
            for (j, c) in bern_taylor_ivl_over(&row, t, lk - i)
                .into_iter()
                .enumerate()
            {
                x.set(i, j, c);
            }
        }
        x
    };
    // W over the box, its lower end kept by the hull of its Bernstein coefficients there
    let mut weights = across(&form.w);
    let range: Vec<Ivl> = form.w.iter().map(|c| c.at(0)).collect();
    if let Some(r) = bern_range_over(&range, t) {
        let w00 = weights.at(0, 0);
        let (lo, hi) = (cmax(w00.lo, r.lo), cmin(w00.hi, r.hi));
        // (both hold W over the box: apart, neither is proved)
        if lo.is_nan() || hi.is_nan() || lo > hi {
            return Err(SolidError::blend(
                OP,
                BlendFailure::SectionNotProved(SectionProof::Enclosure),
            ));
        }
        weights.set(0, 0, Ivl::new(lo, hi));
    }
    let inv_w = t2_pow(&weights, -1.0)?;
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

pub mod rows;
