// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The offset of a blend by its definition (#2487): built from the definition S, never by
//! offsetting its net B.
//!
//! A rolling-ball round of radius r on supports F1 and F2 is the envelope of a ball whose
//! centre runs on the spine. Its offset by d along its normal is the envelope of the ball
//! of radius `r' = r + tau d` about the same centres (`tau` is +1 where the round's normal
//! points away from the ball's centre, -1 where it points at it), and that ball touches
//! each support offset by `sigma_i d` along the support's own normal, `sigma_i = -tau
//! side_i`: at the foot the round's normal is `-tau side_i` times the support's. So the
//! offset is the round of radius `r'` on the supports so offset, on the same spine:
//!
//! - a [`ProceduralBlend`] of the ball's circle (order 1, one radius) offsets to the
//!   procedural blend of radius `r'` on the offset supports, the same leader, seeds and
//!   map; its net is built on the definition's stations and certified
//!   ([`crate::blend::fillet_section::recertify::net_of_definition`]), its bound recorded,
//!   and the result re-certified against it;
//! - a round of an exact class ([`ExactRound`]) offsets to its kind's own exact offset (a
//!   cylinder of r to the cylinder of `r'`), which carries the definition of radius `r'`
//!   on the offset supports, re-certified (an identity: the supports classified again give
//!   the class, the offset on its surface). Where its kind is its B-spline net (a round
//!   on a conic spine), its kind's offset is an offset surface of the net with no NURBS
//!   form; the round of `r'` has one, the canal surface of radius `r'` about the same
//!   centre line ([`canal_of_radius`]: each point of the net moved along its radius, over
//!   the net's own spans), and that carries the definition. A net with no centre line
//!   kept, or one not paired with it span by span, stays the offset surface of the net,
//!   without a definition.
//!
//! Where `r'` is not positive (an inward offset at or past the radius) the round collapses
//! onto its spine: no surface, as a cylinder's offset collapses
//! ([`crate::surface::surface::Surface::offset_collapses`]). A section of order 2 and up,
//! or a radius law, has no such identity and is not built here; nor is a round on a
//! B-spline face, whose offset is an offset surface the round's certificate does not
//! enclose. Those offset as the offset surface of S itself (the blend, evaluated from its
//! definition).
//!
//! `tau` is read off the round's curvature: across the section the round is the ball's
//! circle, a principal curvature of `-tau / r` along the round's normal.
//!
//! Not upstream. Deviations: none (no upstream counterpart). No recursion: a support that
//! is itself a blend is offset by its own kind's offset, which comes back here once, at
//! most [`super::BLEND_MAX_DEPTH`] deep.
pub(crate) use ::solidcore_geometry5::surface::procedural_blend::offset::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_blend::offset::*;
pub(crate) use ::solidcore_geometry10::surface::procedural_blend::offset::*;
use crate::methods::*;

use super::exact::ExactRound;
use super::{BlendDefinitionInput, ProceduralBlend};
use crate::blend::fillet_section::recertify::net_of_definition;
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::station::as_b_spline;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::implicit::canal_of_radius;
use crate::surface::surface::{Surface, SurfaceKind};

/// The support offset by `distance` along its own normal.
///
/// # Errors
///
/// `InvalidInput` where the support collapses (a cylinder offset onto its axis); those of
/// its offset.
fn offset_support(k: &Kernel, s: &Surface, distance: f64, tol: f64) -> Result<Surface> {
    s.create_offset_surface(k, distance, tol)?.ok_or_else(|| {
        SolidError::invalid_input(OP, "a support of the round collapses at this offset")
    })
}

/// The offset of a procedural round's surface by `distance`, or `None` where its
/// definition has no offset identity (a section of order 2 and up, or a radius law).
///
/// # Errors
///
/// `InvalidInput` for a surface that is not its round's ball's, a support that collapses
/// and a net not certified; those of the supports' offsets, the net's construction and the
/// re-certification.
pub fn procedural_offset(
    k: &Kernel,
    surface: &Surface,
    p: &ProceduralBlend,
    distance: f64,
    tol: f64,
) -> Result<Option<BlendOffset>> {
    if !(p.order() == 1 && p.law().is_none()) {
        return Ok(None);
    }
    let def = p.definition();
    let r = def.offsets[0];
    let tau = ball_side(k, surface, middle(k, surface)?, r)?;
    let Some(moved) = moved_radius(r, tau, distance, tol) else {
        return Ok(Some(BlendOffset::Collapsed));
    };
    let [s0, s1] = p.supports();
    let supports = [
        offset_support(k, s0, -tau * def.sides[0] * distance, tol)?,
        offset_support(k, s1, -tau * def.sides[1] * distance, tol)?,
    ];
    // the certificate encloses NURBS supports only: a B-spline support's offset is an
    // offset surface, on which the round of r' is not certified (its offset is then the
    // offset surface of S itself, evaluated from the definition)
    for support in &supports {
        if as_b_spline(k, support)?.is_none() {
            return Ok(None);
        }
    }
    let [seed0, seed1] = &def.seeds;
    let input = BlendDefinitionInput {
        supports: [&supports[0], &supports[1]],
        sides: def.sides,
        offsets: [moved, moved],
        law: None,
        order: 1,
        thumbweight: 0.0,
        leader: &def.leader,
        seeds: [seed0, seed1],
        bound: def.bound,
        // an order-1 round: a chamfer's sizes belong to order 0 only (#2486)
        chamfer: None,
    };
    let valid = |n: u32, w: f64| GnSectionFsg::is_valid(n as usize, w);
    // the definition on the old net (its net is built from the definition alone), then on
    // its own net, over its own (s, t)
    let draft = ProceduralBlend::create(k, &p.net, &input, valid)?;
    let (net, bound) = net_of_definition(k, &draft, def.bound)?;
    let mut made = Surface::from(ProceduralBlend::create(
        k,
        &net,
        &BlendDefinitionInput { bound, ..input },
        valid,
    )?);
    into_parameters_of(k, &mut made, p)?;
    match made.procedural_blend() {
        Some(b) => {
            b.recertify(k)?;
        }
        None => {
            return Err(SolidError::surface(
                OP,
                SurfaceFailure::Defect {
                    why: "the offset round is not a procedural blend, though it was made as one with no kept definition and only put into the old blend's parameters",
                },
            ))
        }
    }
    Ok(Some(BlendOffset::Round(Box::new(made))))
}

/// The offset of an exact round's surface `surface` (`offset`, its kind's own exact
/// offset by `distance`, or `None` where that collapses) carrying the definition of the
/// moved radius on the offset supports, re-certified. An `offset` with no NURBS form (the
/// offset surface of a round stored as a B-spline net) is replaced by the canal surface of
/// the moved radius about the round's centre line ([`canal_of_radius`]); where the net has
/// no such canal it is returned as it is, keeping no definition: there is no form to
/// certify the moved one on.
///
/// # Errors
///
/// `InvalidInput` for a surface that is not its round's ball's, a support that collapses
/// and an offset not on the class's surface of the offset supports; those of the
/// supports' offsets and the re-certification.
pub fn exact_offset(
    k: &Kernel,
    surface: &Surface,
    round: &ExactRound,
    offset: Option<Surface>,
    distance: f64,
    tol: f64,
) -> Result<BlendOffset> {
    let r = round.radius();
    let tau = ball_side(k, surface, middle(k, surface)?, r)?;
    let (Some(moved), Some(mut offset)) = (moved_radius(r, tau, distance, tol), offset) else {
        return Ok(BlendOffset::Collapsed);
    };
    // A round whose kind is its B-spline net (a canal class: a plane and a cylinder at a
    // slant, an ellipse its spine) has an offset surface as its kind's offset: S + d n of the
    // net, evaluated on demand, with no NURBS form. Its definition's offset has one: the
    // canal surface of the moved radius about the same centre line, the net's points moved
    // along their radii ([`canal_of_radius`]), which carries the moved definition as an
    // analytic kind's offset does. A net not paired with a centre line span by span (none
    // kept, or a net cut across the line's joints) has no such canal to move, and a support
    // that shrinks onto its axis at this offset (a boss thinner than the offset, its root's
    // round growing past it) leaves no supports to define the moved round on: there the
    // offset stays the offset surface of the net, which is S (an exact round's bound is 0),
    // keeping no definition, as a round on a B-spline support does (#3424: a shell refused
    // every wall).
    // A support's collapse removes the rolling-ball description, not the offset of
    // the round itself. This applies to analytic kinds as well as rational nets.
    for (support, o) in round.supports.iter().zip(round.inputs().offsets) {
        let side = if o >= 0.0 { 1.0 } else { -1.0 };
        if support.offset_collapses(k, -tau * side * distance, tol)? {
            return Ok(BlendOffset::Round(Box::new(offset)));
        }
    }
    let mut canal = false;
    if as_b_spline(k, &offset)?.is_none() {
        let net = match (round.leader(), as_b_spline(k, surface)?) {
            (Some(leader), Some(form)) => {
                canal_of_radius(&form, leader, round.leader_map(), r, moved)?
            }
            _ => None,
        };
        let Some(net) = net else {
            return Ok(BlendOffset::Round(Box::new(offset)));
        };
        offset = Surface::from(BSplineSurface::from_nurb(net, false));
        canal = true;
    }
    let mut inputs = *round.inputs();
    // the centre's signed offset from support i is side_i r; the support moves by
    // -tau side_i d, so the centre's offset from it is side_i r' (support 0, then 1)
    let move_support = |support: &Surface, o: &mut f64| -> Result<Surface> {
        let side = if *o >= 0.0 { 1.0 } else { -1.0 };
        let moved_support = offset_support(k, support, -tau * side * distance, tol)?;
        *o = side * moved;
        Ok(moved_support)
    };
    let [r0, r1] = &round.supports;
    let [o0, o1] = &mut inputs.offsets;
    let s0 = move_support(r0.as_ref(), o0)?;
    let s1 = move_support(r1.as_ref(), o1)?;
    let (s0, s1) = (&s0, &s1);
    let mut moved_round =
        ExactRound::create(k, round.class(), [s0, s1], moved, round.leader(), inputs)?;
    if canal {
        // the canal keeps the net's parameters, so the centre line runs along it as before
        moved_round.map = *round.leader_map();
    }
    moved_round.recertify(k, &offset)?;
    offset.set_exact_round(Some(moved_round));
    Ok(BlendOffset::Round(Box::new(offset)))
}
