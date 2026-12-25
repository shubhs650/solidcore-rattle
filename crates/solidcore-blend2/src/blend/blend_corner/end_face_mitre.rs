// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The Mitre turn that ends on an end face: two rounds of one convexity sharing a face T at a
//! vertex of four edges, their other faces W and C separated by a face F between the two
//! unblended side edges. Both rounds run on; their crease starts at P, the crossing of their
//! rails on T, and ends at Q, where it meets F; each round then ends on F along its end rib,
//! from Q to where its rail on its other face meets the side edge (A on W's, B on C's).
//!
//! Upstream: none (pinned SMLib and the fork refuse two blended edges next to each other
//! round a vertex of four edges).
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`end_face_ring`] | none: the ring's faces and side edge uses |
//! | [`classify`] | none: whether the corner is this mitre, decided before it is built |
//! | [`place_crease_end`] | none: Q, the common point of both rounds and F |
//! | `FilletCorner::make_end_face_mitre_topology` (crate, `fillet_corner::topology::end_face_mitre`) | none |
//!
//! Deviations: none (solidcore's own). It is the limit of the two Mitre turns of three
//! edges that the same vertex makes when F's side edges are moved apart along the rounds'
//! faces. Q is solved as the common point of three surfaces, where the crease crosses F
//! transversally; nothing is marched out of P, where the rounds touch. There is no
//! recursion.
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    bad_input, bad_setup, edge_use_without_edge, edge_without_curve, face_without_surface,
    missing_defect, solver_input, unbuildable,
};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::topology::{find_side_edgeuse, same_convexity_edges};
use crate::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletGeomId};
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::curve::curve::Curve;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerShape, CornerStep, FilletSetUp, SolverFailure,
};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, Brep, EdgeuseId, FaceId, VertexId};
use std::collections::BTreeMap;

const OP_RING: &str = "blend::blend_corner::end_face_mitre::end_face_ring";
/// [`classify`]'s operation: the corner's topology refuses with it.
pub const OP_CLASSIFY: &str = "blend::blend_corner::end_face_mitre::classify";
/// [`place_crease_end`]'s operation: the session refuses with it.
pub const OP_PLACE: &str = "blend::blend_corner::end_face_mitre::place_crease_end";

/// The ring of a vertex of four edges whose two blended edges are next to each other: the
/// faces round it and the side edge uses, each round's first, in the order of the corner's
/// blended edge uses. Kept on the corner the mitre is built at
/// ([`FilletCorner::end_face_mitre`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EndFaceRing {
    /// The corner's two blended edge uses (its `m_pSolverEUs`).
    pub blended: [EdgeuseId; 2],
    /// The ring's use of the side edge next to each blended edge.
    pub ring_sides: [EdgeuseId; 2],
    /// The use of each side edge on its round's other face (W, C), which the round's rail
    /// there crosses.
    pub sides: [EdgeuseId; 2],
    /// T: the face the two rounds share.
    pub common: FaceId,
    /// W and C: each round's other face.
    pub walls: [FaceId; 2],
    /// F: the face between the two side edges, which the mitre and both rounds end on.
    pub end_face: FaceId,
}

/// What the corner built as this mitre keeps for its later steps
/// ([`FilletCorner::end_face_mitre`]): its ring and, for each round, which of its rails is on
/// its other face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EndFaceMitre {
    /// The ring.
    pub ring: EndFaceRing,
    /// Each round's rail on its other face (W, C): the rail that ends on its side edge.
    pub wall_rails: [usize; 2],
}

/// The typed refusal of the mitre at `step` ([`BlendFailure::CornerUnbuildable`]).
#[track_caller]
pub fn refused(op: &'static str, step: CornerStep) -> SolidError {
    unbuildable(op, step)
}

/// The step `error` refuses this mitre at, where it is one of this construction's refusals:
/// what the session notes at the vertex, in the step's words ([`CornerStep::what`]).
pub fn refusal_of(error: &SolidError) -> Option<CornerStep> {
    match error.blend_failure() {
        Some(&BlendFailure::CornerUnbuildable(
            step @ (CornerStep::EndFaceMitreCreaseEndNotFound
            | CornerStep::EndFaceMitreCreaseEndOffEndFace
            | CornerStep::EndFaceMitreCreaseLeavesRound
            | CornerStep::EndFaceMitreEdgesTurnBack
            | CornerStep::EndFaceMitreRailMissesSideEdge
            | CornerStep::EndFaceMitreRailsDoNotCrossAhead
            | CornerStep::EndFaceMitreRailsRunOn
            | CornerStep::EndFaceMitreSideEdgeOtherConvexity),
        )) => Some(step),
        _ => None,
    }
}

/// The ring of a corner of four edges (`all_eus`, in order round the vertex) whose two
/// blended edge uses (`solver_eus`) are next to each other; `None` for any other corner (not
/// four edges, a blended use off the ring, or the blended edges opposite each other).
///
/// # Errors
///
/// [`BlendFailure::CornerShapeNotBuilt`] where the ring's edges do not bound the four faces
/// T, W, F and C in turn (two side edges that share no face, or a side edge off its blended
/// edge's face); those of the topology lookups.
pub fn end_face_ring(
    target: &Brep,
    solver_eus: &[EdgeuseId],
    all_eus: &[EdgeuseId],
) -> Result<Option<EndFaceRing>> {
    let (&[first, second], &[_, _, _, _]) = (solver_eus, all_eus) else {
        return Ok(None);
    };
    let (Some(i0), Some(i1)) = (
        all_eus.iter().position(|&eu| eu == first),
        all_eus.iter().position(|&eu| eu == second),
    ) else {
        return Ok(None);
    };
    // next to each other round the ring: the side edge of each is its other neighbour
    let (before0, before1) = ((i0 + 3) % 4, (i1 + 3) % 4);
    let (after0, after1) = ((i0 + 1) % 4, (i1 + 1) % 4);
    let (side0, side1) = if after0 == i1 {
        (before0, after1)
    } else if after1 == i0 {
        (after0, before1)
    } else {
        return Ok(None);
    };
    let (Some(&ring0), Some(&ring1)) = (all_eus.get(side0), all_eus.get(side1)) else {
        return Err(SolidError::blend(
            OP_RING,
            BlendFailure::Defect {
                why: "a side edge's place in the ring of four is not in it, though it is an \
                      index modulo four",
            },
        ));
    };
    let no_ring = || {
        SolidError::blend(
            OP_RING,
            BlendFailure::CornerShapeNotBuilt(CornerShape::RingEdgesShareNoFace),
        )
    };
    let mut sides = [ring0, ring1];
    let mut walls = [None, None];
    let mut beyond = [None, None];
    for (((slot, wall), far), (blended, ring)) in sides
        .iter_mut()
        .zip(walls.iter_mut())
        .zip(beyond.iter_mut())
        .zip([(first, ring0), (second, ring1)])
    {
        let side = find_side_edgeuse(target, blended, ring)?.ok_or_else(no_ring)?;
        let radial = eu1::radial(target, side)?.ok_or_else(|| {
            bad_setup(
                OP_RING,
                FilletSetUp::RadialEdgeUse,
                Some(EntityRef::Edgeuse(side)),
            )
        })?;
        *slot = side;
        *wall = eu1::face(target, side)?;
        *far = eu1::face(target, radial)?;
    }
    let common = face_by_two_edgeuses(target, Some(first), Some(second), None)?;
    let ([Some(w), Some(c)], [Some(f0), Some(f1)], Some(common)) = (walls, beyond, common) else {
        return Err(no_ring());
    };
    if f0 != f1 {
        return Err(no_ring());
    }
    if [w, c, f0].contains(&common) || w == c || w == f0 || c == f0 {
        return Err(SolidError::blend(
            OP_RING,
            BlendFailure::CornerShapeNotBuilt(CornerShape::RingFaceRepeated),
        ));
    }
    Ok(Some(EndFaceRing {
        blended: [first, second],
        ring_sides: [ring0, ring1],
        sides,
        common,
        walls: [w, c],
        end_face: f0,
    }))
}

/// The tangent of the edge of `eu` where it leaves `vertex`, pointing away from it: the
/// curve's first derivative at the end of the edge's interval at `vertex` (its start when
/// `vertex` is its start vertex), negated at the interval's end.
pub fn leaving(k: &Kernel, target: &Brep, eu: EdgeuseId, vertex: VertexId) -> Result<Vec3> {
    let e = eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu))?;
    let curve = edge::curve(target, e)?.ok_or_else(|| edge_without_curve(OP_CLASSIFY, e))?;
    let ivl = edge::interval(target, e)?;
    let at_start = edge::start_vertex(target, e)? == Some(vertex);
    let t = if at_start { ivl.min() } else { ivl.max() };
    let derivs = curve.evaluate(k, t, 1, !at_start, true)?;
    let d = derivs.get(1).copied().ok_or_else(|| {
        missing_defect(
            OP_CLASSIFY,
            "a curve evaluated with one derivative returns it",
        )
    })?;
    Ok(if at_start { d } else { -d })
}

/// A surface with the parameters of a point on it.
struct Foot<'s> {
    surface: &'s Surface,
    domain: Extent2d,
    uv: Point2,
}

/// The foot of `near` on `surface`, over its natural domain; `None` where the drop finds
/// none.
fn foot<'s>(k: &Kernel, surface: &'s Surface, near: Point3) -> Result<Option<Foot<'s>>> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let dropped = surface.drop_point::<NoObject>(k, near, &domain, &DropPointOptions::default())?;
    Ok(dropped.success.then_some(Foot {
        surface,
        domain,
        uv: dropped.result_uv,
    }))
}

/// Whether `uv` lies strictly inside `domain`.
pub fn strictly_inside(domain: &Extent2d, uv: Point2) -> bool {
    let (u, v) = (domain.u_interval(), domain.v_interval());
    uv.x > u.min() && uv.x < u.max() && uv.y > v.min() && uv.y < v.max()
}

/// A point common to two rounds' surfaces and an end surface ([`common_point`]).
#[derive(Debug, Clone, Copy)]
pub struct CommonPoint {
    /// The point, on the end surface.
    pub point: Point3,
    /// Its parameters on the two rounds.
    pub uvs: [Point2; 2],
    /// The two rounds' natural domains.
    pub domains: [Extent2d; 2],
}

/// The common point of the surfaces `round0`, `round1` and `end` nearest `near`, within
/// `tol` of all three: the three-surface Newton solve
/// ([`Surface::local_surface_surface_intersect`]) from the feet of `near` on each, where the
/// surfaces cross transversally. With it, its parameters on the two rounds. `None` where a
/// foot or the solve finds none, or the point found is farther than `tol` from a surface.
///
/// # Errors
///
/// Those of the drops, the solve and the evaluation.
pub fn common_point(
    k: &Kernel,
    round0: &Surface,
    round1: &Surface,
    end: &Surface,
    near: Point3,
    tol: f64,
) -> Result<Option<CommonPoint>> {
    let (Some(f0), Some(f1), Some(fe)) = (
        foot(k, round0, near)?,
        foot(k, round1, near)?,
        foot(k, end, near)?,
    ) else {
        return Ok(None);
    };
    let Some(found) = f0.surface.local_surface_surface_intersect(
        k, &f0.domain, f1.surface, &f1.domain, fe.surface, &fe.domain, f0.uv, f1.uv, fe.uv,
    )?
    else {
        return Ok(None);
    };
    if found.distance > tol {
        return Ok(None);
    }
    // on the end surface exactly; the rounds hold it within the solve's distance
    let point = end.evaluate_point(k, found.uv3)?;
    Ok(Some(CommonPoint {
        point,
        uvs: [found.uv1, found.uv2],
        domains: [f0.domain, f1.domain],
    }))
}

/// Whether `point` lies inside the face `face` of the body (not on its boundary, not off it).
pub fn inside_face(k: &Kernel, target: &mut Brep, face: FaceId, point: Point3) -> Result<bool> {
    let zone = zone_tol3d(k, target.face(face)?.tolerance);
    let mut on = PointClassification::new(zone);
    point_3d_classify(
        k,
        target,
        face,
        point,
        zone,
        true,
        &mut on,
        Point3dClassifyOptions::default(),
    )?;
    Ok(on.point_class() == PointClassType::Face)
}

/// Whether the rail end `rail_end` (A or B) was found on its side edge `side`'s own span.
/// The rail's own solve (`FilletBrep::calc_rail_int_edgeuse`) leaves an end it does not
/// find at `SM_FV_NO_INT_RAIL_EU` (no error at a corner that is not blending; its local
/// solves finding nothing includes their not converging), keeps one it finds on a straight
/// side edge's line run on past the edge's end, and places one on the next edge between the
/// same two faces where the side edge ends at a seam's vertex, re-pointing the end's edge
/// use to it; none of these is on the side edge's own span, which is all this mitre builds,
/// so each is told here from the end's status, the edge use it is on, its parameter on the
/// edge and its distance from the edge's point at that parameter (within `tol` or the edge's own
/// tolerance, the larger: the end is on the rail's face, which a tolerant edge's curve
/// stands that far off).
///
/// # Errors
///
/// [`BlendFailure::CornerInputInvalid`] for a rail end left in any other unplaced state;
/// those of the lookups.
pub fn rail_end_on_side_edge(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    rail_end: VertexId,
    side: EdgeuseId,
    tol: f64,
) -> Result<bool> {
    let fv = pseudo.fillet_vertex(rail_end)?;
    if fv.status() == FilStatus::NoIntRailEu {
        return Ok(false);
    }
    if !fv.is_processed() {
        return Err(bad_input(
            OP_PLACE,
            CornerInput::VertexNotProcessed,
            Some(EntityRef::Vertex(rail_end)),
        ));
    }
    // the rail's solve re-points an end it does not find on the side edge to the next edge
    // between the same two faces (a side edge split by a seam's vertex) and places it there:
    // on a further piece, which the ribs and the shortened side edge are not built for
    if fv.point_classification().object() != Some(EntityRef::Edgeuse(side)) {
        return Ok(false);
    }
    let edge = eu1::edge(target, side)?.ok_or_else(|| edge_use_without_edge(OP_PLACE, side))?;
    let ivl = edge::interval(target, edge)?;
    // the slack the rail's own solve gives an end of the edge
    let slack = EFF_ZERO * (1.0 + ivl.length());
    let t = fv.original_t_param();
    if t < ivl.min() - slack || t > ivl.max() + slack {
        return Ok(false);
    }
    // the parameter is the end's foot on the edge's curve, which stops at the curve's ends:
    // an end found past them has its foot at the curve's end, away from the end itself
    let curve = edge::curve(target, edge)?.ok_or_else(|| edge_without_curve(OP_PLACE, edge))?;
    let foot = curve.evaluate_point(k, t)?;
    let within = tol.max(zone_tol3d(k, edge::tolerance(target, edge)?));
    Ok(foot.distance(pseudo.vertex_point(rail_end)?) <= within)
}

/// The fillet geometries of the mitre's two rounds: its primary edge use's and its mate's.
pub fn mitre_geoms(pseudo: &FilletBrep, mitre: crate::topology::EdgeId) -> Result<[FilletGeomId; 2]> {
    let no_geom = |eu: Option<EdgeuseId>| {
        bad_input(
            OP_PLACE,
            CornerInput::EdgeUseWithoutFilletGeometry,
            eu.map(EntityRef::Edgeuse),
        )
    };
    let primary = eu1::primary_edgeuse(pseudo.brep(), mitre)?.ok_or_else(|| no_geom(None))?;
    let mate = eu1::mate(pseudo.brep(), primary)?.ok_or_else(|| no_geom(Some(primary)))?;
    Ok([
        pseudo
            .fillet_edgeuse(primary)?
            .fillet_geom()
            .ok_or_else(|| no_geom(Some(primary)))?,
        pseudo
            .fillet_edgeuse(mate)?
            .fillet_geom()
            .ok_or_else(|| no_geom(Some(mate)))?,
    ])
}
