// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::tangent_rollover` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::tangent_rollover::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::ball_regular::{ball_section_at, ball_section_from, set_ball_radius};
use super::FilletObject;
use super::SolverObject;
use crate::blend::edge_support::{
    edge_support, EdgeSupport, FanParameter, CURVE_TOL, LINE_SAMPLES,
};
use crate::blend::fillet_custom_solver::{OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId, FilletVertexType};
use crate::blend::fillet_solver::p1::{
    test_manifold_tangent_rollover, FilletSolver, FilletSurfaceGenerator,
    FilletSurfaceGeneratorType, OffsetSurfaceSlot, RolledEdge, RolloverProof, SeamDomain,
};
use crate::blend::fillet_solver::p5::{edge_bounds_material, is_concave_edge};
use crate::blend::fillet_tangent_rollover::{tangent_rollover_supports, Rollover};
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ANG_TOL_RAD;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::knots::Side as KnotSide;
use crate::query::api_queries::face_normal_at_uv;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1 as face_p1;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

/// `solver`'s offset surface on side `rail` replaced by one of the same offset on `support`,
/// the surface of `rollover.face`, owned by that face (its sign, and the solver's orientation on
/// that side, turned where the faces' normals are opposite across the edge), and that face
/// noted as the one the rail rolls on, with the edge and its `fan` parameter for a roll onto an
/// edge.
pub fn roll_solver_surface(
    k: &Kernel,
    solver: &mut FilletSolver,
    rail: usize,
    support: &Surface,
    rollover: Rollover,
    fan: Option<FanParameter>,
) -> Result<()> {
    let sign = if rollover.opposite_normals { -1.0 } else { 1.0 };
    let old = solver
        .surface(rail)?
        .ok_or_else(|| defect(SOLVER_OFFSETS, SM_ERR_NULL_POINTER))?;
    let (distance, extends) = (
        old.surface.offset_distance() * sign,
        old.surface.surface.allow_extension(),
    );
    let key = solver
        .surfaces
        .iter()
        .flatten()
        .chain(solver.detached.iter())
        .map(|s| s.key)
        .max()
        .unwrap_or(0)
        .checked_add(1)
        .ok_or_else(|| SolidError::invalid_input(OP, "offset identity exhausted"))?;
    let mut surface = OffsetSurface::new(
        k,
        distance,
        support.clone_for_evaluation()?,
        SurfaceId::Face(rollover.face),
        SS_UNKNOWN,
    )?;
    surface.surface.set_allow_extension(extends);
    solver.set_surface(rail, Some(OffsetSurfaceSlot { key, surface }))?;
    if let Some(slot) = solver.rolled_faces.get_mut(rail) {
        *slot = Some(rollover.face);
    }
    if let Some(slot) = solver.rolled_edges.get_mut(rail) {
        *slot = fan.map(|fan| RolledEdge {
            edge: rollover.edge,
            fan,
        });
    }
    if rollover.opposite_normals {
        if let Some(o) = solver.orientations.get_mut(rail) {
            *o *= -1.0;
        }
    }
    Ok(())
}

/// The ball's sections of `solver` at each of `ts` along `curve`, its filleted edge's curve
/// (each solved from the one before as its fallback guess), or `None` where one is not found
/// or is not the ball of radii `offsets` there ([`is_ball_at`], each rail's contact read past
/// its base's domain where `past_domain` says). With `walk` (a piece of an edge split at a
/// tangent seam), each section is walked from the one before ([`section_walked`]).
#[allow(clippy::too_many_arguments)]
fn sections(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    offsets: &[f64; 2],
    past_domain: [bool; 2],
    curve: &Curve,
    ts: &[f64],
    walk: bool,
) -> Result<Option<Vec<TsectPnt>>> {
    let mut out: Vec<TsectPnt> = Vec::new();
    let mut previous_t: Option<f64> = None;
    for &t in ts {
        k.check_cancelled(OP)?;
        // on the trace's domain, extended past a closed surface's seam, as on main: a proposal
        // that fires and is not accepted after the trace is refused (`RailLeavesFace`), not
        // left to the rollover recovery after the trace, and the acceptance
        // ([`rail_within_face`]) refuses a rolled rail that comes within the gap of a face
        // across its face's edges, as one does that ends on such a face; wrapped, the sections
        // would propose rails rolled across a seam onto the rest of their surface, which the
        // recovery builds on main. A piece of an edge split at a tangent seam walks from the
        // section before ([`section_walked`]); every other round takes the solve as main does
        let solved = if walk {
            section_walked(
                k,
                target,
                solver,
                offsets,
                curve,
                t,
                previous_t.zip(out.last()),
            )?
        } else {
            ball_section_at(
                k,
                target,
                solver,
                curve,
                t,
                out.last(),
                SeamDomain::Extended,
            )?
        };
        let Some(section) = solved else {
            return Ok(None);
        };
        if !is_ball_at(k, target, solver, offsets, past_domain, curve, t, &section)? {
            return Ok(None);
        }
        out.push(section);
        previous_t = Some(t);
    }
    Ok(Some(out))
}

/// The ball's section of `solver` at `t` along `curve`, solved from `previous` (the section at
/// the parameter before, as its guess). Where its centre stands farther from the previous
/// centre than the edge moved plus the ball's diameter, the solve has left the ball the walk
/// follows for another (a ball of the same radius touching the faces' extensions elsewhere in
/// the same plane, reached from the edge's point dropped on a face): the section is solved
/// again from the previous one's contacts alone ([`ball_section_from`]), then the step walked
/// in halves so, up to [`WALK_HALVINGS`] times, and the section reached that way is taken
/// where it stays near.
/// `None` where no section is solved, or none stays near the previous one: the walk never
/// takes a ball from elsewhere.
///
/// # Errors
/// Those of the solves and evaluations.
fn section_walked(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    offsets: &[f64; 2],
    curve: &Curve,
    t: f64,
    previous: Option<(f64, &TsectPnt)>,
) -> Result<Option<TsectPnt>> {
    let first = ball_section_at(
        k,
        target,
        solver,
        curve,
        t,
        previous.map(|(_, s)| s),
        SeamDomain::Extended,
    )?;
    let Some((t0, start)) = previous else {
        return Ok(first);
    };
    let reach = 2.0 * offsets.iter().fold(0.0_f64, |m, o| m.max(o.abs()));
    let near = |k: &Kernel,
                solver: &mut SolverObject,
                from: &TsectPnt,
                from_t: f64,
                to: &TsectPnt,
                to_t: f64|
     -> Result<bool> {
        let a = crate::blend::fillet_solver::p2::eval_offset(
            k,
            solver.base_mut(),
            0,
            from.uv_pos(side_of(0)),
        )?;
        let b = crate::blend::fillet_solver::p2::eval_offset(
            k,
            solver.base_mut(),
            0,
            to.uv_pos(side_of(0)),
        )?;
        let moved = (curve.evaluate_point(k, to_t)? - curve.evaluate_point(k, from_t)?).length();
        let apart = (b - a).length();
        Ok(apart.is_finite() && apart <= moved + reach)
    };
    if let Some(section) = &first {
        if near(k, solver, start, t0, section, t)? {
            return Ok(first);
        }
    }
    // solved from the previous section's contacts alone: the solve from the edge's point
    // dropped on each face can converge on another ball in the same plane
    if let Some(section) =
        ball_section_from(k, target, solver, curve, t, start, SeamDomain::Extended)?
    {
        if near(k, solver, start, t0, &section, t)? {
            return Ok(Some(section));
        }
    }
    for halving in 1..=WALK_HALVINGS {
        let steps = 1_u32 << halving;
        let mut at = start.clone();
        let mut at_t = t0;
        let mut walked = true;
        for step in 1..=steps {
            let next_t = t0 + (t - t0) * f64::from(step) / f64::from(steps);
            let Some(next) =
                ball_section_from(k, target, solver, curve, next_t, &at, SeamDomain::Extended)?
            else {
                walked = false;
                break;
            };
            if !near(k, solver, &at, at_t, &next, next_t)? {
                walked = false;
                break;
            }
            at = next;
            at_t = next_t;
        }
        if walked {
            return Ok(Some(at));
        }
    }
    // no section near the one before: the ball the walk follows is not found there
    Ok(None)
}

/// Whether `section`, solved by `solver` at `t` along `curve` (its filleted edge's curve), is
/// the ball there: the two sides' offset points at its contacts (the ball's centre as each
/// side's offset gives it) agree, the centre lies on the plane through the edge's point square
/// to the edge, and each contact lies the ball's radius `|offsets[rail]|` from the centre, all
/// within the solver's fit tolerance (at least the body's). A solve can stop where the faces'
/// offsets, extended as the trace extends them, are no longer the offsets by the ball (a side
/// round about as wide as the ball, as on #2652's twisted disc); the section it returns then
/// misses the plane and the radius, and nothing is judged from it.
///
/// Each rail's contact is read as [`contact_at`] reads it, past its base's domain where
/// `past_domain` says.
///
/// # Errors
/// Those of the evaluations.
#[allow(clippy::too_many_arguments)]
pub fn is_ball_at(
    k: &Kernel,
    target: &Brep,
    solver: &mut SolverObject,
    offsets: &[f64; 2],
    past_domain: [bool; 2],
    curve: &Curve,
    t: f64,
    section: &TsectPnt,
) -> Result<bool> {
    let pv = curve.evaluate(k, t, 1, true, false)?;
    let (Some(&point), Some(&tangent)) = (pv.first(), pv.get(1)) else {
        return Ok(false);
    };
    let length = tangent.length();
    if length.is_nan() || length <= EFF_ZERO {
        return Ok(false);
    }
    let normal = tangent.unitize()?;
    let tol = solver.base().approx_tol_3d.max(target.tolerance());
    if !tol.is_finite() {
        return Ok(false);
    }
    let mut centres = [Point3::default(); 2];
    for (rail, centre) in centres.iter_mut().enumerate() {
        let uv = section.uv_pos(side_of(rail));
        let Some(slot) = solver.base().surface(rail)? else {
            return Ok(false);
        };
        let contact = contact_at(
            k,
            &slot.surface.surface,
            uv,
            past_domain.get(rail) == Some(&true),
        )?;
        *centre = crate::blend::fillet_solver::p2::eval_offset(k, solver.base_mut(), rail, uv)?;
        let radius = offsets.get(rail).map_or(f64::NAN, |o| o.abs());
        let miss = ((*centre - contact).length() - radius).abs();
        if miss.is_nan() || miss > tol {
            return Ok(false);
        }
    }
    let [c0, c1] = centres;
    Ok((c0 - c1).length() <= tol && (c0 - point).dot(normal).abs() <= tol)
}

/// Whether an end section's contact `uv` on rail `rail`, rolled onto `face`, lies off the face
/// only by the turn of a tangent edge: a point of the face, as trimmed, lies within the ball's
/// radius times the tangent of the roll-over's angle budget (`inputs.tangency`), and the body's
/// tolerance ([`face_within`]). At an end of its edge the round ends on the
/// end face, which trims the rolled rail there; a face beyond turned from the face the round
/// rolls off by up to that angle puts the end contact that far past its own end (a leg's
/// strip and the loft beside it, a quarter of a degree apart, meeting the floor). The rail as
/// trimmed is proved on the face after the trace ([`rail_within_face`]).
///
/// # Errors
/// Those of the evaluation and the distance bound.
#[allow(clippy::too_many_arguments)]
fn end_contact_beside(
    k: &Kernel,
    target: &mut Brep,
    solver: &SolverObject,
    inputs: &Inputs,
    rail: usize,
    face: FaceId,
    uv: Point2,
) -> Result<bool> {
    let (Some(slot), Some(&offset)) = (solver.base().surface(rail)?, inputs.offsets.get(rail))
    else {
        return Ok(false);
    };
    let contact = slot.surface.surface.base_point_extending_for_call(k, uv)?;
    let want = offset.abs() * crate::math::det::tan(inputs.tangency) + target.tolerance();
    if !want.is_finite() {
        return Ok(false);
    }
    face_within(k, target, face, contact, want)
}

/// Where each rail's contact is read past its base's domain ([`contact_at`]): `past`, and for
/// a piece of an edge split at a tangent seam (`inputs.seam_split`) also a rail whose base is a
/// plane, cone, sphere or torus. That extension is the same surface widened, exactly
/// ([`Surface::continued`]; definitions-and-certificates.md §6.4), so a contact past its box
/// is a point of the surface, and whether it lies on the face is the face's classification: a
/// wall a sliver wide, the piece's rail past it all along the piece, rolls over so.
///
/// # Errors
/// Those of the solver's surface lookups.
fn read_past(solver: &SolverObject, inputs: &Inputs, past: [bool; 2]) -> Result<[bool; 2]> {
    let mut out = past;
    if !inputs.seam_split {
        return Ok(out);
    }
    for (rail, slot) in out.iter_mut().enumerate() {
        if let Some(s) = solver.base().surface(rail)? {
            *slot = *slot || extends_as_itself(s.surface.base_surface());
        }
    }
    Ok(out)
}

/// Not upstream (T-4583): whether a rail of a round of several lies past its face all along
/// the round's edge ([`sides_wholly_off`]), beyond a smooth far edge of that face, while it would
/// end at an open end of the round's edge (a vertex no other round's edge has, `ends` being each
/// round's edge's vertices and `i` this round's) where no face but the round's own two meets any
/// face beyond such an edge (shares an edge with it; a face beyond at the vertex itself counts as
/// met). A convex round only. Rolled onto the face beyond, or not, the round then has no face to
/// end on there: the faces that cut its end off do not reach the face its rail lies over (it
/// would have to roll on that face and back onto the face it rolled off past the vertex, which
/// is not built yet). Then the largest radius of the ball at which that rail does not lie past
/// its face all along the edge (by bisection on the ball's radius, [`LIMIT_BISECTIONS`] steps of
/// [`sides_wholly_off`]); `None` otherwise. The solver is as before after.
///
/// # Errors
/// Those of the topology queries; [`SolidError::Unported`] and a cancellation from the probes;
/// those of setting the ball's radius.
pub fn rolled_end_unbuilt(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    inputs: &Inputs,
    i: usize,
    ends: Option<&[Vec<VertexId>]>,
    tangency: &mut Tangency,
) -> Result<Option<f64>> {
    let Some(ends) = ends else {
        return Ok(None);
    };
    if inputs.chamfer {
        return Ok(None);
    }
    let own = inputs.offsets.iter().fold(0.0_f64, |m, d| m.max(d.abs()));
    if own.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return Ok(None);
    }
    let mut open_ends: Vec<(VertexId, Vec<FaceId>, Vec<FaceId>)> = Vec::new();
    for v in edge::vertices(target, inputs.edge, None)?
        .into_iter()
        .flatten()
    {
        let shared = ends
            .iter()
            .enumerate()
            .any(|(j, others)| j != i && others.contains(&v));
        if shared {
            continue;
        }
        let at_v = crate::topology::vertex::faces(target, v)?;
        let end_faces: Vec<FaceId> = at_v
            .iter()
            .copied()
            .filter(|f| !inputs.faces.contains(f))
            .collect();
        if !end_faces.is_empty() {
            open_ends.push((v, at_v, end_faces));
        }
    }
    if open_ends.is_empty() {
        return Ok(None);
    }
    // the sides whose face has a smooth far edge onto a face that no end face meets, found from
    // the topology before any section is solved
    let mut sides_unbuilt = [false; 2];
    for (rail, &face) in inputs.faces.iter().enumerate() {
        let mut beyond: Vec<FaceId> = Vec::new();
        for (e, _) in smooth_edges(k, target, face, inputs.tangency, tangency)? {
            if e == inputs.edge {
                continue;
            }
            beyond.extend(
                edge::faces(target, e, None)?
                    .into_iter()
                    .filter(|&f| f != face),
            );
        }
        if beyond.is_empty() {
            continue;
        }
        for (_, at_v, end_faces) in &open_ends {
            if beyond.iter().any(|f| at_v.contains(f)) {
                continue;
            }
            let mut meets = false;
            for &f in end_faces {
                for e in face_p4::edges(target, f, None, false, None)? {
                    if edge::faces(target, e, None)?
                        .iter()
                        .any(|g| beyond.contains(g))
                    {
                        meets = true;
                    }
                }
            }
            if !meets {
                if let Some(side) = sides_unbuilt.get_mut(rail) {
                    *side = true;
                }
            }
        }
    }
    if !sides_unbuilt.contains(&true) {
        return Ok(None);
    }
    // a convex round only: a concave one whose contact runs off over a sharp cliff is the cliff
    // overflow's (its test builds edge uses' UV trims: asked on a copy)
    let mut copy = target.clone_standing_for_self()?;
    if !edge_bounds_material(&copy, inputs.edge)? || is_concave_edge(k, &mut copy, inputs.edge)? {
        return Ok(None);
    }
    // a side so placed whose rail lies past its face all along the edge
    let saved = solver.base().clone();
    let off = probe(sides_wholly_off(k, target, solver, inputs, false, tangency));
    *solver.base_mut() = saved.clone();
    let Some(Some(sides)) = off? else {
        return Ok(None);
    };
    let unbuilt = (0..2).find(|&rail| {
        sides_unbuilt.get(rail) == Some(&true) && sides.wholly_off.get(rail) == Some(&true)
    });
    let Some(rail) = unbuilt else {
        return Ok(None);
    };
    let mut lo = 0.0_f64;
    let mut hi = own;
    for _ in 0..LIMIT_BISECTIONS {
        let mid = 0.5 * (lo + hi);
        if !set_ball_radius(solver, mid)? {
            break;
        }
        let trial = Inputs {
            edge: inputs.edge,
            faces: inputs.faces,
            offsets: inputs.offsets.map(|d| d * (mid / own)),
            tangency: inputs.tangency,
            chamfer: inputs.chamfer,
            seam_split: inputs.seam_split,
        };
        let off = probe(sides_wholly_off(k, target, solver, &trial, false, tangency));
        *solver.base_mut() = saved.clone();
        let rolls = matches!(off?, Some(Some(ref s)) if s.wholly_off.get(rail) == Some(&true));
        if rolls {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    set_ball_radius(solver, own)?;
    *solver.base_mut() = saved;
    Ok(Some(lo))
}

/// The faces `solver`'s ball rolls onto across a smooth far edge of the face on each side, the
/// whole length of its edge, or `None` on a side where it touches its own face.
///
/// The ball's section is solved at the ends of the edge and [`SAMPLES`] - 1 points between
/// ([`ball_section_at`], on the faces' surfaces extended as the trace extends them). A side
/// rolls over when its contact lies off its face (`inputs.faces`) at every one, and some edge of
/// that face, tangent to the face beyond within `inputs.tangency`
/// (`sm_TestManifoldTangentRollover`), has a face beyond that carries the ball at every one
/// ([`carried`]). The first such edge in the face's edge order is taken. Where both sides roll
/// over, the ball rolled on both faces beyond together must be carried too, or neither side
/// rolls. The ball is solved only while a side with a tangent edge may still roll over (none
/// where neither face has one), a probe that fails finds no rollover ([`probe`]), and the solver
/// is as before after.
///
/// # Errors
/// [`SolidError::Unported`] and a cancellation from the probes; those of restoring the solver
/// after a trial.
pub fn rails_wholly_past(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    inputs: &Inputs,
    onto_edge_only: bool,
    tangency: &mut Tangency,
) -> Result<[Option<Rollover>; 2]> {
    let none = [None, None];
    // the section solves set the solver's trace state: it is put back after the probe
    let saved = solver.base().clone();
    let probed = probe(sides_wholly_off(
        k,
        target,
        solver,
        inputs,
        onto_edge_only,
        tangency,
    ));
    *solver.base_mut() = saved;
    let Some(Some(sides)) = probed? else {
        return Ok(none);
    };
    // a trial rolling onto an edge runs on a copy: its classifications build edge uses' UV trims
    let mut copy: Option<Brep> = None;
    let mut out = none;
    // both sides carried in one trial already: the trial of the pair after is not run again
    let mut pair_carried = false;
    for (rail, (slot, found)) in out.iter_mut().zip(&sides.candidates).enumerate() {
        if sides.wholly_off.get(rail) != Some(&true) {
            continue;
        }
        for &rollover in found {
            let mut trial = none;
            if let Some(side) = trial.get_mut(rail) {
                *side = Some(rollover);
            }
            let on: &mut Brep = if rollover.onto_edge {
                copy_of(&mut copy, target)?
            } else {
                &mut *target
            };
            if carried(k, on, solver, inputs, &sides, trial)? {
                *slot = Some(rollover);
                break;
            }
        }
    }
    // a side whose trial failed with the other side on its own face, tried again with the other
    // side rolled as its trial found: past a tangent seam the ball's contact on one side moves
    // with the face the other side rolls on, so a side rolls over only with the other
    // ([`crate::blend::contact_crossings`] splits the edge where both contacts are on their
    // faces beyond). Only for such a piece (`inputs.seam_split`)
    if inputs.seam_split && out.iter().filter(|r| r.is_some()).count() == 1 {
        for rail in 0..2 {
            if out.get(rail).is_some_and(Option::is_some)
                || sides.wholly_off.get(rail) != Some(&true)
            {
                continue;
            }
            let Some(found) = sides.candidates.get(rail) else {
                continue;
            };
            for &rollover in found {
                let mut trial = out;
                if let Some(side) = trial.get_mut(rail) {
                    *side = Some(rollover);
                }
                let on: &mut Brep = if trial.iter().flatten().any(|r| r.onto_edge) {
                    copy_of(&mut copy, target)?
                } else {
                    &mut *target
                };
                if carried(k, on, solver, inputs, &sides, trial)? {
                    if let Some(slot) = out.get_mut(rail) {
                        *slot = Some(rollover);
                    }
                    pair_carried = trial.iter().all(Option::is_some);
                    break;
                }
            }
        }
    }
    if out.iter().all(Option::is_some) && !pair_carried {
        let on: &mut Brep = if out.iter().flatten().any(|r| r.onto_edge) {
            copy_of(&mut copy, target)?
        } else {
            &mut *target
        };
        if !carried(k, on, solver, inputs, &sides, out)? {
            return Ok(none);
        }
    }
    Ok(out)
}

/// [`rails_wholly_past`]'s first probe: each side's candidates, and whether its contact lies
/// off its face at every section; `None` where no side with a candidate has it so (or the edge
/// has no curve, or a section is not found or is not the ball there, [`is_ball_at`]).
///
/// # Errors
/// Those of the section solves, the classifications and the topology queries.
fn sides_wholly_off(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    inputs: &Inputs,
    onto_edge_only: bool,
    tangency: &mut Tangency,
) -> Result<Option<Sides>> {
    let Some(curve) = edge::evaluation_curve(target, inputs.edge)? else {
        return Ok(None);
    };
    let ivl = edge::interval(target, inputs.edge)?;
    let ts: Vec<f64> = (0..=SAMPLES)
        .map(|i| ivl.evaluate(f64::from(i) / f64::from(SAMPLES)))
        .collect();
    // the concavity tests build edge uses' UV trims: asked on a copy, made at the first
    let mut copy: Option<Brep> = None;
    let mut concave: Option<bool> = None;
    let mut candidates: [Vec<Rollover>; 2] = [Vec::new(), Vec::new()];
    for (found, &face) in candidates.iter_mut().zip(&inputs.faces) {
        // (#6478) a chamfer rolls over smooth edges only (below), so it reads just those
        let edges: Vec<EdgeId> = if inputs.chamfer {
            smooth_edges(k, target, face, inputs.tangency, tangency)?
                .into_iter()
                .map(|(e, _)| e)
                .collect()
        } else {
            listed(k, target, face)?
        };
        for e in edges {
            if e == inputs.edge {
                continue;
            }
            let Some((tangent, opposite_normals)) =
                tangency_of(k, target, e, inputs.tangency, tangency)?
            else {
                continue;
            };
            let Some(&beyond) = edge::faces(target, e, None)?.iter().find(|&&f| f != face) else {
                continue;
            };
            if !tangent {
                // a chamfer rolls over smooth edges only (`Inputs::chamfer`)
                if inputs.chamfer {
                    continue;
                }
                let copy = copy_of(&mut copy, target)?;
                let own = match concave {
                    Some(c) => c,
                    None => *concave.insert(own_edge_concave(k, copy, inputs)?),
                };
                if !own || !convex_far_edge(k, copy, e)? {
                    continue;
                }
                found.push(Rollover {
                    edge: e,
                    face: beyond,
                    opposite_normals: false,
                    prismatic_beyond: false,
                    onto_edge: true,
                });
                continue;
            }
            found.push(Rollover {
                edge: e,
                face: beyond,
                opposite_normals,
                prismatic_beyond: false,
                onto_edge: false,
            });
        }
    }
    // a face beyond a smooth far edge that is itself a sliver: the face across its own smooth
    // edges, after the faces next to the round's own. An edge split where its ball's contact
    // crosses a tangent seam ([`crate::blend::contact_crossings`]) has a piece whose contact
    // lies past both (a cone a sliver wide, then one piece of a loft held as two, the contact
    // on the other). Only such a piece (`inputs.seam_split`)
    if !onto_edge_only && inputs.seam_split {
        for (found, &face) in candidates.iter_mut().zip(&inputs.faces) {
            let first_hop: Vec<Rollover> = found.iter().copied().filter(|r| !r.onto_edge).collect();
            for hop in first_hop {
                for e in face_p4::edges(target, hop.face, None, false, None)? {
                    if e == hop.edge || e == inputs.edge {
                        continue;
                    }
                    let Some((tangent, opposite_normals)) = probe(test_manifold_tangent_rollover(
                        k,
                        target,
                        e,
                        inputs.tangency,
                    ))?
                    else {
                        continue;
                    };
                    if !tangent {
                        continue;
                    }
                    let Some(&beyond) = edge::faces(target, e, None)?
                        .iter()
                        .find(|&&f| f != hop.face)
                    else {
                        continue;
                    };
                    if beyond == face || found.iter().any(|r| r.face == beyond) {
                        continue;
                    }
                    found.push(Rollover {
                        edge: e,
                        face: beyond,
                        opposite_normals: hop.opposite_normals != opposite_normals,
                        prismatic_beyond: false,
                        onto_edge: false,
                    });
                }
            }
        }
    }
    // a face with a smooth far edge rolls over it; a sharp one is rolled onto only where it has none
    for found in &mut candidates {
        if onto_edge_only {
            found.retain(|r| r.onto_edge);
        } else if found.iter().any(|r| !r.onto_edge) {
            found.retain(|r| !r.onto_edge);
        }
    }
    if candidates.iter().all(Vec::is_empty) {
        return Ok(None);
    }
    let tolerance = target.tolerance();
    // a side rolling onto an edge is classified on the copy, and the sections too where no side
    // rolls over a smooth edge: the classifications build edge uses' UV trims
    let onto = candidates
        .each_ref()
        .map(|found| found.iter().any(|r| r.onto_edge));
    let over_smooth = candidates.iter().flatten().any(|r| !r.onto_edge);
    if onto_edge_only && k.fixes.fillet_trace_reaches_rails {
        let on: &mut Brep = if over_smooth {
            &mut *target
        } else {
            copy_of(&mut copy, target)?
        };
        super::trace_reach::extend_trace_to_its_rails(k, on, solver)?;
    }
    // the ball's own sections, solved one at a time while a side with candidates may still
    // have its contact off its face at every one
    let mut wholly_off = candidates.each_ref().map(|found| !found.is_empty());
    let mut first_section: Option<TsectPnt> = None;
    let mut previous: Option<TsectPnt> = None;
    let last = ts.len().saturating_sub(1);
    for (index, &t) in ts.iter().enumerate() {
        k.check_cancelled(OP)?;
        let on: &mut Brep = if over_smooth {
            &mut *target
        } else {
            copy_of(&mut copy, target)?
        };
        // on the trace's domain, as in [`sections`]
        let Some(section) = ball_section_at(
            k,
            on,
            solver,
            &curve,
            t,
            previous.as_ref(),
            SeamDomain::Extended,
        )?
        else {
            return Ok(None);
        };
        let past = read_past(solver, inputs, onto)?;
        if !is_ball_at(k, on, solver, &inputs.offsets, past, &curve, t, &section)? {
            return Ok(None);
        }
        for (rail, (off_face, &face)) in wholly_off.iter_mut().zip(&inputs.faces).enumerate() {
            if *off_face {
                let on: &mut Brep = if onto.get(rail) == Some(&true) {
                    copy_of(&mut copy, target)?
                } else {
                    &mut *target
                };
                let cl = classify(k, on, face, section.uv_pos(side_of(rail)), tolerance)?;
                // an end's contact on the face's edge onto a face beyond: the edge split where
                // the contact crosses a tangent seam ([`crate::blend::contact_crossings`])
                let at_end = index == 0 || index == last;
                let on_far_edge = inputs.seam_split
                    && !off(cl)
                    && at_end
                    && end_on_far_edge(
                        k,
                        on,
                        solver,
                        inputs,
                        rail,
                        candidates.get(rail).map_or(&[][..], Vec::as_slice),
                        section.uv_pos(side_of(rail)),
                    )?;
                *off_face = off(cl) || on_far_edge;
            }
        }
        if wholly_off.iter().all(|&w| !w) {
            return Ok(None);
        }
        if index == 0 {
            first_section = Some(section.clone());
        }
        previous = Some(section);
    }
    clear_rails_entering_face_past_ends(
        k,
        target,
        &mut copy,
        solver,
        inputs,
        &curve,
        ivl,
        onto,
        over_smooth,
        tolerance,
        first_section.as_ref(),
        previous.as_ref(),
        &mut wholly_off,
    )?;
    if wholly_off.iter().all(|&w| !w) {
        return Ok(None);
    }
    Ok(Some(Sides {
        curve,
        ts,
        candidates,
        wholly_off,
        onto_edge_only,
        onto,
    }))
}

/// Clears `wholly_off[rail]` for sharp-edge rollover candidates (`onto[rail] == true`, i.e.
/// concave rounds whose far edge is sharp) when a straight filleted edge's rail actually enters
/// its own face past an end vertex along the edge's line continuation (e.g. a concave fillet
/// ending on curved or oblique side edges whose rail span lies strictly past an end of `ivl`).
/// Smooth-edge rollovers (`!onto[rail]`) are never touched.
///
/// Probing stops at half of `trace_reach_along` (`max_along + 0.5 * radius`) so it covers
/// the side edges' actual backward excursion without overshooting into unrelated parts of a
/// face far beyond them.
///
/// # Errors
/// Those of the trace-reach setup, section solves, and point classifications.
fn clear_rails_entering_face_past_ends(
    k: &Kernel,
    target: &mut Brep,
    copy: &mut Option<Brep>,
    solver: &mut SolverObject,
    inputs: &Inputs,
    curve: &Curve,
    ivl: crate::geom::extent1d::Extent1d,
    onto: [bool; 2],
    over_smooth: bool,
    tolerance: f64,
    first_section: Option<&TsectPnt>,
    last_section: Option<&TsectPnt>,
    wholly_off: &mut [bool; 2],
) -> Result<()> {
    const EXT_SAMPLES: u32 = SAMPLES * 2;
    let has_onto_off = |wo: &[bool; 2]| onto.iter().zip(wo.iter()).any(|(&o, &w)| o && w);
    if !has_onto_off(wholly_off) {
        return Ok(());
    }
    if solver.base().trace_reach_along <= 0.0 && k.fixes.fillet_trace_reaches_rails {
        let on = copy_of(copy, target)?;
        super::trace_reach::extend_trace_to_its_rails(k, on, solver)?;
    }
    let reach_along = solver.base().trace_reach_along;
    if !reach_along.is_finite() || reach_along <= 0.0 {
        return Ok(());
    }
    let p0 = curve.evaluate_point(k, ivl.min())?;
    let p1 = curve.evaluate_point(k, ivl.max())?;
    let chord = p1 - p0;
    let len = chord.length();
    if len <= tolerance
        || probe(curve.is_line(k, LINE_SAMPLES, CURVE_TOL))?
            .flatten()
            .is_none()
    {
        return Ok(());
    }
    let Ok(dir) = chord.unitize() else {
        return Ok(());
    };
    let line = Curve::from(crate::curve::line::Line::infinite(p0, dir, 3, false));
    let past = read_past(solver, inputs, onto)?;
    let probe_reach = 0.5 * reach_along;
    for (backward, seed) in [(true, first_section), (false, last_section)] {
        if !has_onto_off(wholly_off) {
            break;
        }
        let mut prev_ext = seed.cloned();
        for step in 1..=EXT_SAMPLES {
            k.check_cancelled(OP)?;
            let dist = probe_reach * (f64::from(step) / f64::from(EXT_SAMPLES));
            let s = if backward { -dist } else { len + dist };
            let on: &mut Brep = if over_smooth {
                &mut *target
            } else {
                copy_of(copy, target)?
            };
            let Some(section) = ball_section_at(
                k,
                on,
                solver,
                &line,
                s,
                prev_ext.as_ref(),
                SeamDomain::Extended,
            )?
            else {
                break;
            };
            if !is_ball_at(k, on, solver, &inputs.offsets, past, &line, s, &section)? {
                break;
            }
            for (rail, (off_face, &face)) in wholly_off.iter_mut().zip(&inputs.faces).enumerate() {
                if *off_face && onto.get(rail) == Some(&true) {
                    let on = copy_of(copy, target)?;
                    let cl = classify(k, on, face, section.uv_pos(side_of(rail)), tolerance)?;
                    if !off(cl) {
                        *off_face = false;
                    }
                }
            }
            prev_ext = Some(section);
            if !has_onto_off(wholly_off) {
                break;
            }
        }
    }
    Ok(())
}

/// Whether an end section's contact `uv` on rail `rail`, classified on its face, lies by its
/// face's edge onto the face beyond of one of `candidates` that rolls over a smooth edge: a
/// certified lower bound of its distance from that face is at most the ball's radius times the
/// tangent of the roll-over's angle budget (`inputs.tangency`), and the body's tolerance. An
/// edge split where its ball's contact crosses a tangent seam
/// ([`crate::blend::contact_crossings`]) has its end's contact on that seam, which bounds both
/// faces; the piece's contact is off its face everywhere else, and it rolls over whole. The
/// probe's ball is solved on the other side's face before that side rolls over, so it stands
/// off the seam by up to that turn; the trial after ([`carried`]) solves the ball with both
/// sides rolled and holds each contact to its face.
///
/// # Errors
/// Those of the evaluation and the distance bound.
fn end_on_far_edge(
    k: &Kernel,
    target: &mut Brep,
    solver: &SolverObject,
    inputs: &Inputs,
    rail: usize,
    candidates: &[Rollover],
    uv: Point2,
) -> Result<bool> {
    let (Some(slot), Some(&offset)) = (solver.base().surface(rail)?, inputs.offsets.get(rail))
    else {
        return Ok(false);
    };
    let contact = slot.surface.surface.base_point_extending_for_call(k, uv)?;
    let want = offset.abs() * crate::math::det::tan(inputs.tangency) + target.tolerance();
    if !want.is_finite() {
        return Ok(false);
    }
    for r in candidates.iter().filter(|r| !r.onto_edge) {
        if face_within(k, target, r.face, contact, want)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether the faces beyond carry the ball rolled on them on the sides `rollovers` names, at
/// every one of `sides`'s sections: solved with each such side's offset surface on its face
/// beyond's surface (its sign following the normals across the edge), each such side's contact
/// lies on that face, and that face's offset by the ball does not fold there ([`offset_folds`]).
/// A trial that fails is not carried ([`probe`]). The solver is as before after.
///
/// # Errors
/// [`SolidError::Unported`] and a cancellation from the trial; those of saving and restoring
/// the solver's offset surfaces.
fn carried(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    inputs: &Inputs,
    sides: &Sides,
    rollovers: [Option<Rollover>; 2],
) -> Result<bool> {
    let saved = solver.base().offsets_data()?;
    let saved_rolled = solver.base().rolled_faces;
    let saved_edges = solver.base().rolled_edges;
    let trial = probe(carried_rolled(k, target, solver, inputs, sides, rollovers));
    solver.base_mut().set_offsets_data(&saved)?;
    solver.base_mut().rolled_faces = saved_rolled;
    solver.base_mut().rolled_edges = saved_edges;
    Ok(trial?.unwrap_or(false))
}

/// [`carried`]'s trial, which leaves the solver rolled on the faces beyond. A face beyond
/// without a surface carries nothing; one whose offset by the ball is not proved regular and
/// not inside out over the face ([`offset_proved_regular`]) neither.
///
/// # Errors
/// Those of the rolls, the section solves, the classifications, the evaluations and
/// [`offset_folds`].
fn carried_rolled(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    inputs: &Inputs,
    sides: &Sides,
    rollovers: [Option<Rollover>; 2],
) -> Result<bool> {
    // each rolled side's fan, for an edge the ball rolls onto
    let mut fans: [Option<RolledFan>; 2] = [None, None];
    let mut rollovers = rollovers;
    for (rail, rollover) in rollovers.iter_mut().enumerate() {
        let Some(rollover) = rollover else {
            continue;
        };
        if rollover.onto_edge {
            let Some((surface, axis, rolled, swept)) =
                onto_edge_roll(k, target, inputs, rail, *rollover)?
            else {
                return Ok(false);
            };
            *rollover = rolled;
            roll_solver_surface(k, solver.base_mut(), rail, &surface, *rollover, Some(axis))?;
            let domain = surface.natural_uv_domain_with_nurb(k)?;
            let (lo, hi) = match axis {
                FanParameter::U => (domain.min().x, domain.max().x),
                FanParameter::V => (domain.min().y, domain.max().y),
            };
            if let Some(slot) = fans.get_mut(rail) {
                *slot = Some((surface, axis, lo, hi, swept));
            }
            continue;
        }
        let Some(surface) = crate::topology::face::p2::surface(target, rollover.face)? else {
            return Ok(false);
        };
        let surface = surface.clone_for_evaluation()?;
        roll_solver_surface(k, solver.base_mut(), rail, &surface, *rollover, None)?;
    }
    // a rolled side's contact is on the face beyond, past its domain only on an edge's pipe; an
    // unrolled side's as the probe read it. A piece of an edge split at a tangent seam
    // (`inputs.seam_split`) reads a rolled side's contact past the face beyond's box: an end's
    // contact may stand on that face's edge or just past it ([`end_contact_beside`]), where a
    // box ends on the edge
    let mut past_domain = sides.onto;
    for (past, rollover) in past_domain.iter_mut().zip(&rollovers) {
        if let Some(r) = rollover {
            *past = r.onto_edge || inputs.seam_split;
        }
    }
    let past_domain = read_past(solver, inputs, past_domain)?;
    let Some(rolled) = sections(
        k,
        target,
        solver,
        &inputs.offsets,
        past_domain,
        &sides.curve,
        &sides.ts,
        inputs.seam_split,
    )?
    else {
        return Ok(false);
    };
    let tolerance = target.tolerance();
    // How far inside the fan the ball must lie (#24374). For a round the closed form leaves
    // unrolled, one side rolled onto a sharp edge and the other on its own face, that side's
    // contact lies off its face at every section: the ball rolls on the edge at any direction
    // of the fan. The tangency tolerance (10 degrees by default) as the margin only refused a
    // ball a few degrees past the face (the L wall's 6.4 degrees, the lobes' 1.0 at r 6.1),
    // which nothing else builds; there it is the kernel's angle tolerance (`SM_ANG_TOL_RAD`,
    // 0.5 degrees), as the solver's angle tests take. A ball rolled onto two edges at once keeps
    // the tangency tolerance, as before.
    let fan_margin = if sides.onto_edge_only && rollovers.iter().flatten().count() == 1 {
        inputs.tangency.min(ANG_TOL_RAD)
    } else {
        inputs.tangency
    };
    let last = rolled.len().saturating_sub(1);
    for (index, section) in rolled.iter().enumerate() {
        for (rail, rollover) in rollovers.iter().enumerate() {
            let Some(rollover) = rollover else {
                continue;
            };
            let uv = section.uv_pos(side_of(rail));
            if rollover.onto_edge {
                // the ball lies in the fan: its direction from the contact is between the
                // fan's end normals, each at least `fan_margin` from it
                let Some((fan_surface, axis, lo, hi, swept)) =
                    fans.get(rail).and_then(Option::as_ref)
                else {
                    return Ok(false);
                };
                // the fan's end directions: the support's normals at the ends of its fan
                // parameter, at this section's other parameter. Evaluate the underlying pipe
                // clamped to its domain so an infinitesimal solver overshoot past an end
                // (when setup_offset_extension extends along the spine) does not fall onto
                // OffsetSurface's zero-derivative fallback.
                let pipe = match fan_surface.kind() {
                    SurfaceKind::OffsetSurface(o) => o.base_surface(),
                    _ => fan_surface,
                };
                let pipe_dom = pipe.natural_uv_domain_with_nurb(k)?;
                let clamp_coord = |v: f64, lo_v: f64, hi_v: f64| {
                    if lo_v <= hi_v {
                        v.min(hi_v).max(lo_v)
                    } else {
                        v
                    }
                };
                let clamped = Point2::new(
                    clamp_coord(uv.x, pipe_dom.min.x, pipe_dom.max.x),
                    clamp_coord(uv.y, pipe_dom.min.y, pipe_dom.max.y),
                );
                let (mut at_lo, mut at_hi) = (clamped, clamped);
                match axis {
                    FanParameter::U => {
                        at_lo.x = *lo;
                        at_hi.x = *hi;
                    }
                    FanParameter::V => {
                        at_lo.y = *lo;
                        at_hi.y = *hi;
                    }
                }
                let Some(slot) = solver.base().surface(rail)? else {
                    return Ok(false);
                };
                let contact = slot.surface.surface.base_point_extending_for_call(k, uv)?;
                // a swept pipe's fan is the faces' at the edge's middle carried along it, so
                // the ball is held to the faces' own normals at its contact instead; a torus's
                // or a cylinder's fan is the faces' all along
                let (n0, n1) = if *swept {
                    let n0 = match inputs.faces.get(rail) {
                        Some(&rolled_off) => outward_normal_near(k, target, rolled_off, contact)?,
                        None => None,
                    };
                    let n1 = outward_normal_near(k, target, rollover.face, contact)?;
                    let (Some(n0), Some(n1)) = (n0, n1) else {
                        return Ok(false);
                    };
                    (n0, n1)
                } else {
                    (
                        pipe.evaluate_normal(k, at_lo, KnotSide::Left, KnotSide::Left)?,
                        pipe.evaluate_normal(k, at_hi, KnotSide::Left, KnotSide::Left)?,
                    )
                };
                let centre =
                    crate::blend::fillet_solver::p2::eval_offset(k, solver.base_mut(), rail, uv)?;
                if !in_fan(centre - contact, n0, n1, fan_margin)? {
                    return Ok(false);
                }
                continue;
            }
            if off(classify(k, target, rollover.face, uv, tolerance)?)
                && !(inputs.seam_split && (index == 0 || index == last))
                    .then(|| end_contact_beside(k, target, solver, inputs, rail, rollover.face, uv))
                    .transpose()?
                    .unwrap_or(false)
            {
                return Ok(false);
            }
        }
    }
    // the face beyond's offset by the ball, proved not to fold over the whole face
    let Some(first) = rolled.first() else {
        return Ok(false);
    };
    for (rail, rollover) in rollovers.iter().enumerate() {
        let (Some(rollover), Some(&offset)) = (rollover, inputs.offsets.get(rail)) else {
            continue;
        };
        let offset_beyond = if rollover.opposite_normals {
            -offset
        } else {
            offset
        };
        if rollover.onto_edge {
            continue;
        }
        let uv = first.uv_pos(side_of(rail));
        if !offset_proved_regular(k, target, rollover.face, offset_beyond, uv)? {
            return Ok(false);
        }
    }
    Ok(true)
}
