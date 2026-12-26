// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::end` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::blend_corner::end::*;
pub(crate) use ::solidcore_blend2::blend::blend_corner::end::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::swept::SweptSolvers;
use super::{
    bad_input, bad_input_with, bad_setup, edge_use_without_edge, edge_use_without_face,
    edge_without_curve, face_without_surface, missing_defect, solver_input, unbuildable,
    unbuildable_with,
};
use crate::blend::fillet_cliff_overflow::distance_to_surface;
use crate::blend::fillet_corner::p3::CornerPatchEnv;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_corner::topology::new_corner_vertex;
use crate::blend::fillet_corner::topology::same_convexity_edges_round_vertex;
use crate::blend::fillet_corner::topology::{
    check_tangential_edgeuse_at_vertex, find_side_edgeuse, same_convexity_edges,
};
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p2::{srf_srf_intersection, SrfSrfOptions};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolver, OffsetSurfaceSlot};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerShape, CornerStep, FilletSetUp, SolverFailure,
};
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::c_general;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// The corner's vertex, the caller's ([`BlendFailure::NoVertexGiven`] without one).
pub fn corner_vertex(corner: &FilletCorner) -> Result<VertexId> {
    corner
        .vertex
        .ok_or_else(|| SolidError::blend(OP, BlendFailure::NoVertexGiven))
}

/// The corner has no filleted (blended) edge use: the caller's input,
/// [`CornerInput::FilletedEdgeUsesNotGiven`].
pub fn filleted_eus_not_given(corner: &FilletCorner) -> SolidError {
    bad_input(
        OP,
        CornerInput::FilletedEdgeUsesNotGiven { kind: corner.kind },
        None,
    )
}

/// The End's first edge, its end rib; [`CornerInput::TopologyMismatch`] (status
/// `SM_ERR_NULL_POINTER`) without one.
pub fn first_edge(corner: &FilletCorner) -> Result<EdgeId> {
    corner
        .edges
        .first()
        .copied()
        .ok_or_else(|| bad_input_with(OP, CornerInput::TopologyMismatch, None, SM_ERR_NULL_POINTER))
}

/// Not the fork's (#2364 review, SolidCraft #11360's `a_round_ending_in_an_earlier_round`,
/// WR-697): whether the End's face G (the side edge's face that
/// is not the rail's face F) runs on tangentially past the side edge's far end P, so the rail
/// running past P stays on F and ends on G's tangent continuation. That holds where P has
/// exactly three edges: the side edge (F and G), an edge E2 that bounds F and a face H, and
/// an edge E3 between G and H whose faces meet tangentially at P. There the End takes no
/// single end face. The round meets G and H, which are one smooth surface, and the global
/// merge cuts it there exactly. Rounding an edge into an earlier round does this where the
/// earlier round runs tangentially onto the top face: before the blend corner's End the
/// global merge built it (WR-303) to the volume of rounding both edges together.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without side edge, far vertex or edge use; those of the topology
/// walks and the tangency test.
pub fn end_face_runs_on_past_side_edge(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    side_eu: EdgeuseId,
    rail_face: FaceId,
) -> Result<bool> {
    let side_edge = edge_of(target, side_eu)?;
    let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
    if !side_faces.contains(&rail_face) {
        return Ok(false);
    }
    let end_face = if side_faces[0] == rail_face {
        side_faces[1]
    } else {
        side_faces[0]
    };
    if end_face == rail_face {
        return Ok(false);
    }
    let far = if edge::start_vertex(target, side_edge)? == corner.vertex {
        edge::end_vertex(target, side_edge)?
    } else {
        edge::start_vertex(target, side_edge)?
    }
    .ok_or_else(|| edge_without_vertex(side_edge))?;
    let edges = vertex::edges(target, far, None)?;
    if edges.len() != 3 || !edges.contains(&side_edge) {
        return Ok(false);
    }
    let mut on_rail_face = None;
    let mut on_end_face = None;
    for &e in &edges {
        if e == side_edge {
            continue;
        }
        let faces = edge::faces(target, e, None)?;
        if faces.len() != 2 {
            return Ok(false);
        }
        let other = |f: FaceId| faces.iter().copied().find(|&x| x != f);
        if faces.contains(&rail_face) && !faces.contains(&end_face) {
            on_rail_face = other(rail_face).map(|h| (e, h));
        } else if faces.contains(&end_face) && !faces.contains(&rail_face) {
            on_end_face = other(end_face).map(|h| (e, h));
        }
    }
    let (Some((_, h)), Some((e3, h3))) = (on_rail_face, on_end_face) else {
        return Ok(false);
    };
    if h != h3 || h == end_face || h == rail_face {
        return Ok(false);
    }
    let eu = eu1::primary_edgeuse(target, e3)?
        .ok_or_else(|| SolidError::topology(OP, TopologyFailure::EdgeWithoutEdgeuses))?;
    check_tangential_edgeuse_at_vertex(k, target, eu, far, rad_to_deg(corner.tangency_tol_radians))
}

/// Not the fork's (#3465): whether the End `corner` on its end face has a side edge, between a
/// face the blend runs along and the end face, past whose far end the end face runs on
/// tangentially into a face that also bounds that face ([`end_face_runs_on_past_side_edge`]):
/// a rail run past that end then ends on the face beyond the end face, and the End's rib on the
/// end face alone does not close the blend. `false` for any other corner.
///
/// # Errors
/// Those of the topology walks and the tangency test.
pub fn end_face_runs_on_past_a_side_edge(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
) -> Result<bool> {
    if !corner
        .blend
        .is_some_and(super::BlendCorner::is_end_on_end_face)
    {
        return Ok(false);
    }
    let (Some(vertex), Some(&fil_eu)) = (
        corner.filleted_vertex(),
        corner.solver_eus.as_deref().and_then(<[_]>::first),
    ) else {
        return Ok(false);
    };
    let fil_edge = edge_of(target, fil_eu)?;
    let fil_faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
    for e in vertex::edges(target, vertex, None)? {
        if e == fil_edge {
            continue;
        }
        let Some(side_eu) = eu1::primary_edgeuse(target, e)? else {
            continue;
        };
        let side_faces = [face_of(target, side_eu)?, radial_face(target, side_eu)?];
        for &rail in &fil_faces {
            if side_faces.contains(&rail)
                && end_face_runs_on_past_side_edge(k, target, corner, side_eu, rail)?
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Not the fork's (#15767): whether the rail's face F (`rail_face`) runs on tangentially past
/// the side edge's far end P onto a face X, so that a rail past P rolls over that tangent
/// edge onto X (the solver's `ProcessRollOver`, after the corners' edges) and ends on the
/// edge between X and the end face ([`side_edgeuse_across_rolled_edge`]), not past the side
/// edge. The rail continued on F's surface past P is what the corner sees before the roll-over.
/// `false` where the walk fails: the End is then refused as on main ([`proven_or_main`]).
///
/// # Errors
/// Those `SolidError::is_unported_or_cancelled` passes on (cancellation, unported callees,
/// unavailable face trims, a spent certificate budget) only.
pub fn rail_rolls_on_past_side_edge(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    side_eu: EdgeuseId,
    rail_face: FaceId,
) -> Result<bool> {
    proven_or_main(rail_rolls_on_past_side_edge_walk(
        k, target, corner, side_eu, rail_face,
    ))
}

/// The walk of [`rail_rolls_on_past_side_edge`].
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without side edge or far vertex; those of the continuation.
fn rail_rolls_on_past_side_edge_walk(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    side_eu: EdgeuseId,
    rail_face: FaceId,
) -> Result<bool> {
    let side_edge = edge_of(target, side_eu)?;
    let far = if edge::start_vertex(target, side_edge)? == corner.vertex {
        edge::end_vertex(target, side_edge)?
    } else {
        edge::start_vertex(target, side_edge)?
    }
    .ok_or_else(|| edge_without_vertex(side_edge))?;
    let Some(beyond) = side_edgeuse_across_rolled_edge(
        k,
        target,
        side_eu,
        far,
        None,
        corner.tangency_tol_radians,
    )?
    else {
        return Ok(false);
    };
    // the continuation lies on the end face: the face rolled over is F's neighbour
    Ok(eu1::face(target, beyond)? != Some(rail_face))
}

/// Not the fork's (SolidCraft's `smooth_edges_and_unfinished_tangent_chains_are_refused_saying_why`,
/// after #2656): whether this End is one where the blended edge runs on tangentially at the
/// vertex into an edge not blended, and the blend run on runs out of the part
/// ([`continuing_edges`] with and without that test). Such a round has no end rib to stop at:
/// a rail past its side edge's far end goes on until the round leaves the material, and the
/// global merge cuts it there, as it does where the rail stays on the side edge.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the corner's blended edge use, edge uses or vertex; those of
/// [`continuing_edges`].
pub fn blend_runs_out_past_vertex(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
) -> Result<bool> {
    let fil_eu = corner
        .solver_eus
        .as_deref()
        .and_then(<[EdgeuseId]>::first)
        .copied()
        .ok_or_else(|| filleted_eus_not_given(corner))?;
    let all = corner
        .all_eus
        .as_ref()
        .ok_or_else(|| bad_input(OP, CornerInput::RingNotSet, None))?;
    let vertex = corner_vertex(corner)?;
    let tol = rad_to_deg(corner.tangency_tol_radians);
    let continues = continuing_edges(k, target, vertex, fil_eu, all, tol, &[], true, false)?;
    if continues.is_empty() {
        return Ok(false);
    }
    let capped = continuing_edges(k, target, vertex, fil_eu, all, tol, &[], true, true)?;
    Ok(capped.is_empty())
}

/// Not the fork's (#21936): the End's side edge of `side_eu` followed along the rail's face F
/// (`rail_face`) from the corner's vertex, across the vertices where F's next edge goes on
/// from it smoothly (within the corner's tangency tolerance), to its end P, where F's next
/// edge is concave: P, past which a rail on F runs into the material behind the face F meets
/// there ([`run_on_into_the_part`]). `None` where that edge is not concave, the walk finds no
/// single next edge of F, or a side edge is closed.
///
/// # Errors
/// Those of the topology walks and the convexity test.
pub fn side_edges_end_into_the_part(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    side_eu: EdgeuseId,
    rail_face: FaceId,
) -> Result<Option<VertexId>> {
    let Some(mut at) = corner.vertex else {
        return Ok(None);
    };
    let smooth = det::cos(corner.tangency_tol_radians);
    let mut side = edge_of(target, side_eu)?;
    for _ in 0..SIDE_EDGE_CHAIN_STEPS {
        if edge::is_closed(target, side)? {
            return Ok(None);
        }
        let Some(far) = edge::other_vertex(target, side, Some(at))? else {
            return Ok(None);
        };
        let mut next = None;
        for e in vertex::edges(target, far, None)? {
            if e == side || !edge::faces(target, e, None)?.contains(&rail_face) {
                continue;
            }
            if next.is_some() {
                return Ok(None);
            }
            next = Some(e);
        }
        let Some(next) = next else {
            return Ok(None);
        };
        let (Some(into), Some(out)) = (
            leaving_vertex(k, target, side, far)?,
            leaving_vertex(k, target, next, far)?,
        ) else {
            return Ok(None);
        };
        // the next edge of F goes on from the side edge smoothly: the side edge continued
        if -into.dot(out) >= smooth {
            (side, at) = (next, far);
            continue;
        }
        return Ok(is_concave_edge(k, target, next)?.then_some(far));
    }
    Ok(None)
}

/// Not the fork's: the side edge at the corner's vertex of an End whose rail's end was last
/// looked for on `looked_on` (on the rail's face F). The rail's end is looked for on the side
/// edge continued past its far end (across a seam's vertex, a rolled edge or the end face's
/// tangent run-on), and a rail that misses the side edge without running past that end is
/// recorded on the last edge looked on. The edge use on F of F's one other edge at the vertex
/// then; `looked_on` where its edge meets the vertex, or where F has no single other edge
/// there.
///
/// # Errors
/// Those of the topology walks.
pub fn side_edgeuse_at_vertex(
    target: &Brep,
    corner: &FilletCorner,
    looked_on: EdgeuseId,
) -> Result<EdgeuseId> {
    let Some(vertex) = corner.vertex else {
        return Ok(looked_on);
    };
    let edge = edge_of(target, looked_on)?;
    if edge::start_vertex(target, edge)? == Some(vertex)
        || edge::end_vertex(target, edge)? == Some(vertex)
    {
        return Ok(looked_on);
    }
    let Some(rail_face) = eu1::face(target, looked_on)? else {
        return Ok(looked_on);
    };
    let blended = match corner.solver_eus.as_deref().and_then(<[_]>::first) {
        Some(&fil_eu) => Some(edge_of(target, fil_eu)?),
        None => None,
    };
    let mut found = None;
    for e in vertex::edges(target, vertex, None)? {
        if Some(e) == blended {
            continue;
        }
        let Some(on_f) = edge::edgeuse_of_face(target, e, Some(rail_face))? else {
            continue;
        };
        if found.is_some() {
            return Ok(looked_on);
        }
        found = Some(on_f);
    }
    Ok(found.unwrap_or(looked_on))
}

/// The fork's `SmBlendCorner::SideEdgeChainTo` (63c7962): the side edge at the corner's
/// vertex continued across seams' vertices ([`side_edgeuse_across_seam_vertex`]) up to
/// `last`, the side edge use the rail's end was last looked for on: its edge uses in order
/// from the vertex (`last` alone when it meets the vertex), walked back from `last`, each
/// step across the end of the edge that continues one not yet taken.
///
/// # Errors
/// `SM_ERR` when a step finds no continuation, or past [`SIDE_EDGE_CHAIN_STEPS`] steps;
/// `SM_ERR_NULL_POINTER` without an edge; those of the continuation.
pub fn side_edge_chain_to(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    last: EdgeuseId,
) -> Result<Vec<EdgeuseId>> {
    let tol_deg = rad_to_deg(corner.tangency_tol_radians);
    let mut back = vec![last];
    let mut curr = last;
    for _ in 0..SIDE_EDGE_CHAIN_STEPS {
        let e = edge_of(target, curr)?;
        let ends = [edge::start_vertex(target, e)?, edge::end_vertex(target, e)?];
        if ends.contains(&corner.vertex) {
            back.reverse();
            return Ok(back);
        }
        let mut prev = None;
        for end in ends {
            if prev.is_some() {
                break;
            }
            let Some(end) = end else {
                continue;
            };
            let Some(x) = side_edgeuse_across_seam_vertex(k, target, curr, end, tol_deg)? else {
                continue;
            };
            let x_edge = eu1::edge(target, x)?;
            let mut taken = false;
            for &b in &back {
                taken = taken || eu1::edge(target, b)? == x_edge;
            }
            if !taken {
                prev = Some(x);
            }
        }
        let Some(prev) = prev else {
            return Err(unbuildable(OP, CornerStep::EndSideEdgeChainBroken));
        };
        back.push(prev);
        curr = prev;
    }
    Err(SolidError::blend(
        OP,
        BlendFailure::SideEdgeChainPastBound {
            steps: SIDE_EDGE_CHAIN_STEPS,
        },
    ))
}

/// Not the fork's (SolidCraft #27668): whether `rib` is the end rib of a convex blend's End
/// of mixed convexity one of whose rails was found past its side edge (on the edge's line
/// continued, off the edge by more than the corner's tolerance) at a point inside the
/// body's material: the rail's face stopped short of the end face there (a second wall
/// hangs from it), and the rail ran on into that wall. A rail past its side edge outside
/// the body (past the face's far edge) is not this.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without blended edge use, edge or curve; those of the concavity
/// test, the drop and the classification.
pub fn mixed_end_rail_in_material(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    rib: EdgeId,
) -> Result<bool> {
    if pseudo.fillet_edge(rib)?.fillet_edge_type() != FilletEdgeType::FilletXSideFace {
        return Ok(false);
    }
    let fil_eu = corner
        .solver_eus
        .as_ref()
        .and_then(|eus| eus.first().copied())
        .ok_or_else(|| filleted_eus_not_given(corner))?;
    let fil_edge = edge_of(target, fil_eu)?;
    if is_concave_edge(k, target, fil_edge)? {
        return Ok(false);
    }
    let (start_fv, end_fv) = edge_ends(pseudo, rib)?;
    for fv in [start_fv, end_fv] {
        let record = pseudo.fillet_vertex(fv)?;
        if !record.is_processed() || record.point_class() != PointClassType::Edgeuse {
            continue;
        }
        let Some(EntityRef::Edgeuse(side_eu)) = record.point_class_object() else {
            continue;
        };
        let point = pseudo.vertex_point(fv)?;
        let side_edge = edge_of(target, side_eu)?;
        let on_side = curve_of(target, side_edge)?.drop_point(
            k,
            &edge::interval(target, side_edge)?,
            point,
            None,
            BIG_DOUBLE,
            None,
            SolverOperation::Minimize,
        )?;
        if on_side.success && on_side.distance <= corner.approx_tol_3d {
            continue;
        }
        if crate::blend::fillet_overflow::in_material(k, target, point)?.0 {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Not the fork's (#2406): the edge of side face `face` the rail's end (`rail_end`,
/// classified `on` the face) lies on, when that edge runs through the corner's vertex
/// and lies on the cap's plane `cap` from the rail's end to the vertex (three points
/// between them within the corner's approximation tolerance): the cap's edge on the face
/// is then that edge.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without vertex or curve; those of the drops and evaluations.
pub fn side_edge_in_cap(
    k: &Kernel,
    target: &Brep,
    corner: &FilletCorner,
    face: FaceId,
    on: &PointClassification<EntityRef>,
    rail_end: Point3,
    cap: &crate::surface::surface::Surface,
) -> Result<Option<EdgeId>> {
    let side = match (on.point_class(), on.object()) {
        (PointClassType::Edge, Some(EntityRef::Edge(e))) => e,
        (PointClassType::Edge | PointClassType::Edgeuse, Some(EntityRef::Edgeuse(eu))) => {
            edge_of(target, eu)?
        }
        _ => return Ok(None),
    };
    let vertex = corner_vertex(corner)?;
    let at_start = edge::start_vertex(target, side)? == Some(vertex);
    if !at_start && edge::end_vertex(target, side)? != Some(vertex) {
        return Ok(None);
    }
    if !edge::faces(target, side, None)?.contains(&face) {
        return Ok(None);
    }
    let curve = curve_of(target, side)?;
    let interval = edge::interval(target, side)?;
    let dropped = curve.drop_point(
        k,
        &interval,
        rail_end,
        None,
        BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    if !dropped.success || dropped.distance > corner.approx_tol_3d {
        return Ok(None);
    }
    let at_vertex = if at_start {
        interval.min()
    } else {
        interval.max()
    };
    let domain = cap.natural_uv_domain_with_nurb(k)?;
    for s in [0.25, 0.5, 0.75] {
        let t = dropped.parameter + (at_vertex - dropped.parameter) * s;
        let p = curve.evaluate_point(k, t)?;
        let foot = cap.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
        if !foot.success || foot.gap > corner.approx_tol_3d {
            return Ok(None);
        }
    }
    Ok(Some(side))
}

/// Not the fork's (#2406): whether an End at a smooth vertex
/// has a cap edge on a face F of the blended edge (of `fil_eu`) whose other edge at the
/// vertex is tangent to the face beyond (`sm_TestManifoldTangentRollover` within
/// `tangency_tol_rad`): the ball can roll over that edge before the End's plane
/// ([`end_can_await_rollover`] as the trace sees it, before the rails' classification).
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the corner's vertex or a cap edge's face; those of the
/// topology queries and the tangency test.
pub fn end_past_tangent_edge(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    fil_eu: EdgeuseId,
    tangency_tol_rad: f64,
) -> Result<bool> {
    if corner.blend.map(|b| b.end).unwrap_or_default() != super::BlendEnd::AtSmooth {
        return Ok(false);
    }
    let vertex = corner_vertex(corner)?;
    for &fe in corner.edges.iter().skip(1) {
        if pseudo.fillet_edge(fe)?.fillet_edge_type() != FilletEdgeType::Precomputed
            || edge::curve(pseudo.brep(), fe)?.is_some()
        {
            continue;
        }
        let face = original_face(pseudo, fe)?;
        if ends_in_tangent_edge(k, target, fil_eu, face, vertex, tangency_tol_rad)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Not the fork's (#2406): an End's rail end `fv` that its rail does not reach on the
/// End's plane, at an End that can wait for the rollover ([`end_can_await_rollover`]):
/// the rail's traced end nearer the corner's vertex, for now. The rails' rollover traces
/// the rail again on the face beyond and finds the rail end on the plane then
/// (`Recovery::end_vertex`). False, and nothing set, for a vertex that is not an End's rail
/// end left by a failed crossing (`SM_FIL_SURF_INT_FAILURE`) or whose rail is not traced.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the corner's vertex; those of the topology queries and
/// evaluations.
pub fn place_rolled_rail_end(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &FilletCorner,
    fv: VertexId,
) -> Result<bool> {
    let record = pseudo.fillet_vertex(fv)?;
    if record.fillet_vertex_type() != FilletVertexType::RailXExtendedEdgeuse
        || record.status() != FilStatus::SurfIntFailure
    {
        return Ok(false);
    }
    let mut rail = None;
    for e in vertex::edges(pseudo.brep(), fv, None)? {
        if pseudo.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::Rail {
            rail = Some(e);
            break;
        }
    }
    let Some(rail) = rail else {
        return Ok(false);
    };
    let Some(curve) = edge::curve(pseudo.brep(), rail)?.cloned() else {
        return Ok(false);
    };
    let at = vertex::point(target, corner_vertex(corner)?)?;
    let interval = curve.natural_interval();
    let first = curve.evaluate_point(k, interval.min())?;
    let last = curve.evaluate_point(k, interval.max())?;
    let end = if first.distance(at) <= last.distance(at) {
        first
    } else {
        last
    };
    crate::blend::fillet_geom::p4::set_vertex_point(pseudo.brep_mut(), fv, end)?;
    pseudo
        .fillet_vertex_mut(fv)?
        .set_status(FilStatus::Processed);
    Ok(true)
}

/// Not the fork's (tangency-labs/solidcore#2864): an End at a smooth vertex whose blended edge
/// runs on there across a seam's vertex into the rest of its own curve, between the same two
/// faces ([`side_edgeuse_across_seam_vertex`]'s narrow rule, the side edge's in 63c7962). A
/// seam is the surface's parameterisation, not a feature: the round runs on there or not at
/// all, and never ends in a step. A blend of constant size runs on across it (its edge's
/// continuation is blended with it, `FilletParametersAccess::parameters_runs_on_across_seams`),
/// so this End is met only by a variable round, whose law runs along its own edge and gives
/// no radius past it: refused, no radius building it.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` without the corner's blended edge use or vertex; those of the seam
/// and G1 tests.
pub fn runs_on_across_seam(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
) -> Result<Option<EndRefusal>> {
    let fil_eu = corner
        .solver_eus
        .as_ref()
        .and_then(|eus| eus.first().copied())
        .ok_or_else(|| filleted_eus_not_given(corner))?;
    let vertex = corner_vertex(corner)?;
    let tol_deg = rad_to_deg(corner.tangency_tol_radians);
    if side_edgeuse_across_seam_vertex(k, target, fil_eu, vertex, tol_deg)?.is_none() {
        return Ok(None);
    }
    Ok(Some(EndRefusal {
        comment: RUNS_ON_ACROSS_SEAM.to_string(),
        fit: 0.0,
        edge: eu1::edge(target, fil_eu)?,
        reason: None,
    }))
}

/// Not the fork's (#32020): the pieces the side edge of `side_eu` is split into by seams
/// ([`side_edgeuse_across_seam_vertex`]), walked both ways from `side_eu`, any one of them,
/// which comes first.
///
/// # Errors
/// Those of the topology walk.
pub fn side_edge_pieces(
    k: &Kernel,
    target: &mut Brep,
    corner: &FilletCorner,
    side_eu: EdgeuseId,
) -> Result<Vec<EdgeId>> {
    let tol_deg = rad_to_deg(corner.tangency_tol_radians);
    let first = eu1::edge(target, side_eu)?.ok_or_else(nul)?;
    let mut pieces = vec![first];
    let (start, end) = edge::start_end_vertices(target, first)?;
    for way in [start, end].into_iter().flatten() {
        let (mut eu, mut at) = (side_eu, way);
        for _ in 0..SIDE_EDGE_CHAIN_STEPS {
            let Some(next) = side_edgeuse_across_seam_vertex(k, target, eu, at, tol_deg)? else {
                break;
            };
            let e = eu1::edge(target, next)?.ok_or_else(nul)?;
            if pieces.contains(&e) {
                break;
            }
            pieces.push(e);
            (eu, at) = (
                next,
                edge::other_vertex(target, e, Some(at))?.ok_or_else(nul)?,
            );
        }
    }
    Ok(pieces)
}

/// Not the fork's (#32020): that the End `id` of `corners`, which ends on the blend facing it
/// ([`super::BlendEnd::Met`]), does: another such End ends at the same two points, within the
/// corner's tolerance. The two search the same side edge for its nearest approach to their own
/// rails, one circle where the blends are revolved about one axis; where the rails are not one
/// curve, or one falls short of the other, a piece of the wall would stay between the blends.
///
/// # Errors
/// A stage failure where no End does.
pub fn blends_meet(corners: &[FilletCorner], id: FilletCornerId) -> Result<()> {
    let own = corners.get(id.0 as usize).ok_or_else(nul)?;
    let [rail_end, rib_end] = own.met_at.ok_or_else(nul)?;
    let met = corners.iter().enumerate().any(|(i, other)| {
        i != id.0 as usize
            && other.blend.is_some_and(super::BlendCorner::is_met_end)
            && other.met_at.is_some_and(|[rail, rib]| {
                rail.distance(rail_end) <= own.approx_tol_3d
                    && rib.distance(rib_end) <= own.approx_tol_3d
            })
    });
    if met {
        Ok(())
    } else {
        Err(unbuildable(OP, CornerStep::EndRailNotPastSideEdge))
    }
}
