// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry8::blend::fillet_section::definition_box::*;

use super::certificate::{
    every_crossing_face_held, feet_cross_a_knot, gn_enclose_on_held_pieces, gn_enclose_over_using,
    gn_w_root, is_foot_past_domain_end, knot_cuts, law_series, no_part_of_the_box,
    onto_leader_ends, partials_hull, Enclosure, EndContinuation, GnLaw, NurbsCurve, SpanAt,
};
use super::definition::{t2_pow, tv_dot, T2Of, TvOf};
use super::feet_tm::Ft;
use super::form::{gn_form, gn_form_t, GnSectionForm};
use super::interval::{cmax, cmin, Ivl};
use super::section::{gn_equal_area_w, GN_MAX_ORDER, GN_THUMBWEIGHT_EQUAL_AREA};
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::{
    as_b_spline, gn_solve_station_with, knot, smax, Nurbs, Partials, StationOptions,
};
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

/// `sm_GnDefFaceOf`: the face `surface`, a blend by its definition, for the certificate.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for a definition that is not enclosed ("a blend by its definition
/// that is not enclosed (only the ball's circle of one radius between NURBS faces is)");
/// those of the supports' and the leader's NURBS data.
pub fn gn_def_face_of<'a>(k: &Kernel, surface: &'a Surface) -> Result<GnDefFace<'a>> {
    match surface.kind() {
        SurfaceKind::ProceduralBlend(d) if definition_enclosable(surface) => def_face(k, d),
        _ => Err(SolidError::invalid_input(
            OP,
            "a blend by its definition that is not enclosed (only the ball's circle of one radius between NURBS faces is)",
        )),
    }
}

/// Not the fork's (#13644): [`gn_def_face_of`] for the volume enclosure, which also reads a
/// G^n section of a fixed or the equal area thumbweight or a round with one linear radius
/// span on its definition ([`section_enclosable`]).
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for a definition [`section_enclosable`] does not take; as
/// [`gn_def_face_of`] otherwise.
pub fn gn_section_face_of<'a>(k: &Kernel, surface: &'a Surface) -> Result<GnDefFace<'a>> {
    match surface.kind() {
        SurfaceKind::ProceduralBlend(d) if section_enclosable(surface) => def_face(k, d),
        _ => Err(SolidError::invalid_input(
            OP,
            "a blend whose section is not enclosed (circular sections with a constant or linear radius and G^n sections of a fixed or the equal area thumbweight with constant offsets, between NURBS faces, are enclosed)",
        )),
    }
}

/// The definition's partials `P[a][b]`, `a + b <= lk`, at the feet `(u(t), v(t))` given as
/// Taylor models (the feet Taylor models' counterpart of [`definition_partials_over_box`],
/// as [`super::feet_tm::nurbs_partials_tm`] is of a NURBS face's). Each partial is its
/// Taylor polynomial at `(um, vm)`, the middles of the models' constant terms, from the
/// definition's partials there (a point enclosure), plus the Lagrange remainder from its
/// partials of the order `D` over the models' box (the direct enclosure):
///
/// ```text
/// P_ab(um + h, vm + g) = sum over i + j < D of P_(a+i)(b+j)(um, vm) h^i g^j / (i! j!)
///                      + sum over i + j = D of P_(a+i)(b+j)(xi) h^i g^j / (i! j!)
/// ```
///
/// with `xi` on the segment, so in the box (it holds `(um, vm)` too), `D = min(TM_DEPTH,
/// L - a - b)` and `L` the highest order enclosed (`lk + TM_DEPTH`, at most `SM_GN_MAXS`).
/// Taylor's theorem takes the definition `C^D` over the box. It is analytic there (one
/// polynomial piece of each face and of the leader, and the feet the one root Krawczyk's
/// operator proves, smooth by the implicit function theorem) where the box's s lies on one
/// piece of the leader and its feet's box crosses no knot line of a face, or crosses one
/// and is enclosed on the faces' pieces the net's piece holds (`on_the_held_pieces`: the
/// part is those pieces continued), every face whose feet cross a line on its held piece
/// (a face hulled there is only as smooth as the line it crosses, so the box is refused
/// whatever that line's continuity), with the expansion point inside the net's piece (its
/// feet on those pieces, off every line). Any other box is refused (`SM_ERR`: the caller
/// keeps the interval enclosure). `h^i g^j` are models; a model times an enclosed partial
/// (an interval of numbers, one for each t) encloses the term for every t.
///
/// # Errors
///
/// `SM_ERR` where an enclosure is not proved, the box is refused (above), or `lk` is past
/// `SM_GN_MAXS`.
#[allow(clippy::too_many_arguments)]
pub fn definition_partials_tm(
    k: &Kernel,
    d: &mut GnDefFace<'_>,
    net: &Nurbs,
    ku: usize,
    kv: usize,
    u: Ft,
    v: Ft,
    lk: usize,
) -> Result<Partials<Ft>> {
    let refused = || SolidError::blend(OP, BlendFailure::SectionNotProved(SectionProof::Enclosure));
    let most = d.max_partials_order();
    if lk > most {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionUnsupported(SectionLimit::OrderPastSeries { order: lk, most }),
        ));
    }
    let um = u.c.first().map_or(f64::NAN, |c| c.mid());
    let vm = v.c.first().map_or(f64::NAN, |c| c.mid());
    let (ur, vr) = (u.range(), v.range());
    let finite = [um, vm, ur.lo, ur.hi, vr.lo, vr.hi]
        .iter()
        .all(|x| x.is_finite());
    if !finite {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionNotProved(SectionProof::BoundFinite),
        ));
    }
    // the box holds the models' ranges and the expansion point
    let (ua, ub) = (cmin(ur.lo, um), cmax(ur.hi, um));
    let (va, vb) = (cmin(vr.lo, vm), cmax(vr.hi, vm));
    let kk = if d.swapped { kv } else { ku };
    let top = most.min(lk + TM_DEPTH);
    let (s, t) = box_st(d, ua, ub, va, vb)?;
    let parts = leader_parts(d, s)?;
    let [(part, leader)] = parts.as_slice() else {
        return Err(refused());
    };
    let (wide, crossed, held) = partials_on(k, d, net, kk, *part, *leader, t, top, top)?;
    let (sm, tm) = box_st(d, um, um, vm, vm)?;
    // across a support's seam the part is the held pieces continued, smooth over the box;
    // the expansion point's partials are theirs where it lies inside the net's piece (its
    // feet are on those pieces there, off every line)
    if crossed && !(held && inside_the_nets_piece(d, net, kk, sm)) {
        return Err(refused());
    }
    let (mid, crossed_mid, _) = partials_on(k, d, net, kk, sm, *leader, tm, top, top)?;
    if crossed_mid {
        return Err(refused());
    }

    // h^i g^j / (i! j!) as models, i + j <= TM_DEPTH
    let one = Ft::constant(Ivl::from(1.0));
    let du = u.add_ivl(Ivl::from(-um));
    let dv = v.add_ivl(Ivl::from(-vm));
    let cols = TM_DEPTH + 1;
    let mut pu = vec![one; cols];
    let mut pv = vec![one; cols];
    for i in 1..cols {
        let inv = Ivl::from(1.0) / Ivl::from(i as f64);
        if let (Some(&a), Some(&b)) = (pu.get(i - 1), pv.get(i - 1)) {
            if let Some(x) = pu.get_mut(i) {
                *x = (a * du).scale(inv);
            }
            if let Some(x) = pv.get_mut(i) {
                *x = (b * dv).scale(inv);
            }
        }
    }
    let mono = |i: usize, j: usize| -> Ft {
        match (pu.get(i), pv.get(j)) {
            (Some(&a), Some(&b)) => a * b,
            _ => Ft::whole(),
        }
    };
    let zero = Ft::constant(Ivl::from(0.0));
    let mut out = Partials::<Ft>::with_order(lk);
    for a in 0..=lk {
        for b in 0..=(lk - a) {
            let depth = TM_DEPTH.min(top - a - b);
            let mut acc = [zero; 3];
            for i in 0..=depth {
                for j in 0..=(depth - i) {
                    let from = if i + j < depth { &mid } else { &wide };
                    let c = from.at(a + i, b + j);
                    let m = mono(i, j);
                    for (x, ci) in acc.iter_mut().zip([c.x, c.y, c.z]) {
                        *x = *x + m.scale(ci);
                    }
                }
            }
            let [x, y, z] = acc;
            out.set(a, b, V3 { x, y, z });
        }
    }
    Ok(out)
}

pub(crate) mod rows {
    pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::rows::*;
    pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::rows::*;
}
