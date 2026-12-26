// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The blend corner's Setback: where every edge at a vertex is blended, three or more, each
//! blend stops at its setback from the vertex and the hole they leave is filled by the
//! setback split ([`crate::blend::blend_setback`]), to G1, or to G2 for curvature-continuous
//! sections (or rounds eased into them).
//!
//! Upstream: none (pinned SMLib builds such a vertex as an `NxN` corner). The fork's
//! `source/SMLib/src/SmBlendCornerSetback.cpp`, `source/SMLib/inc/SmBlendCorner.h`
//! (tangency-labs/smlib 61547af, 1506e2f, ac8b4f8, f1d81f4; smlib#104; open corners
//! ef57570, smlib#125).
//!
//! The corner's topology in the executive's pseudo B-rep, for faces `F_i` at the vertex
//! (`F_i` between blended edges `i - 1` and `i`, `m_pAllEUs`'s order): on each face the rail
//! end of the blend before it (`M_i`, `SM_FV_MATE` of `S_(i-1)`), the fill's base point there
//! (`B_i`, `SM_FV_PRECOMPUTED`) and the rail end of the blend after it (`S_i`,
//! `SM_FV_SETBACK`: its section square to its edge at the setback); edges `M_i-B_i` and
//! `B_i-S_i`, the two halves of the face's spring curve (`SM_FE_PRECOMPUTED`, on `F_i`), and
//! `S_i-M_(i+1)`, blend i's end section (`SM_FE_CROSS_SECTION`). The rails and sections are
//! the executive's; the fill, its base points and its spring curves are built once the
//! blends' surfaces exist (and are eased, for an eased setback): the spring curves are the
//! setback patches' sides on the faces, the base points their inner corners. The fill's 2n
//! patches become faces of their own, bounded by their iso-curves, and are stitched to the
//! blends' faces and to each other with the rest.
//!
//! | Rust                         | Fork                                                  |
//! |------------------------------|-------------------------------------------------------|
//! | [`SetbackCorner`]            | `SmBlendCorner`'s `m_vSetBacks`, `m_lFillOrder`, `m_bConvexSetBack`, `m_bSetBackOverflows`, `m_pFill` |
//! | [`SetBackFill`], [`set_back_fill_of`] | `SmFilletExecutive::SetBackFill`, `GetSetBackFill` |
//! | [`SetbackRefusal`]           | `SetBackNotBuilt`, the corner's `NoteError` and `NoteFitSetBack` (its `refusal` as data: solidcore's) |
//! | [`classify_setback`]         | `SmBlendCorner::ClassifySetBack`                      |
//! | [`make_setback_topology`]    | `SmBlendCorner::MakeSetBackTopology`                  |
//! | [`build_setback_fill`]       | `SmBlendCorner::BuildSetBackFill`                     |
//! | [`create_setback_patches`]   | `SmBlendCorner::CreateSetBackPatches`                 |
//! | `open_setback_springs` (private) | `SmBlendCorner::OpenSetBackSprings` (ef57570)     |
//! | `one_weight_polynomial` (private) | `sm_SbOneWeightPolynomial` (ef57570)             |
//! | [`FilletCorner::is_setback_open`] | `SmBlendCorner::IsSetBackOpen` (ef57570)         |
//! | `away_from` (private)        | `sm_SbAwayFrom`                                       |
//! | `corner_planes` (private)    | `sm_SbCornerPlanes`                                   |
//! | `edge_blended` (private)     | `sm_SbEdgeBlended`                                    |
//! | `set_backs` (private)        | `sm_SbSetBacks`                                       |
//! | [`SetbackSolvers`]           | the corner's `SmFilletVertex::CalcSetBackVert` calls (37c9e1d) |
//! | `quadric_face` (private)     | `sm_SbQuadricFace` (37c9e1d)                          |
//! | `corner_quadrics` (private)  | `sm_SbCornerPlanes`'s `pbCurved` (37c9e1d)            |
//! | `along_edge` (private)       | `sm_SbAlongEdge` (37c9e1d)                            |
//! | `curved_least` (private)     | `sm_SbCurvedLeast` (37c9e1d)                          |
//! | `gather_ends` (private)      | `BuildSetBackFill`'s `gather`                         |
//! | `grow_curved` (private)      | `BuildSetBackFill`'s growth beside curved faces (37c9e1d) |
//! | `springs_on_faces`, `springs_refusal`, `largest_clear_scale`, `pieces_hold`, `edge_to_setback` (private) | none (solidcore#2343 (d)) |
//!
//! Deviations: the Setback's own members are kept in [`SetbackCorner`] on the corner
//! ([`FilletCorner::setback`]) from its creation (`SetFillOrder`) until its patches are
//! faces. The fork's corner notes its refusal on the executive itself; here it is returned
//! ([`SetbackRefusal`]) and the session notes it. The executive's set-back fills
//! (`m_vSetBackFills`) are the session's, passed in (WR-697). No recursion. Beside curved faces
//! (solidcore#2343, built in solidcore from the fork's work in progress at 37c9e1d, no fork
//! commit): the curved faces
//! are found apart from `corner_planes` (`corner_quadrics`); the
//! fork's `SBSCALE` environment override of the rule is not taken; the executive's
//! `CalcSetBackVert` is reached through [`SetbackSolvers`]; a failing call within a growth
//! trial is that call's error, where the fork's trial counts it as not certified. The
//! corner's side of each blend's end section (`gather_ends`) is the side its edge runs on to
//! the vertex there, from the edge's direction at the setback, not the end of its rails
//! nearer the vertex as the fork's `gather` takes it: a round on an arc, extended past a far
//! corner that does not blend, comes back round nearer the vertex than a long setback's end
//! section (solidcore#2835). Beside a curved face each spring curve is checked to stay inside
//! its trimmed face before the fill is made, and again at setbacks the growth finds; a
//! setback that takes one off its face is refused, naming the largest that keeps every one
//! on its face, or none where none down to the rails' crossing does or the growth's
//! setbacks take one off (solidcore#2343 (d); the fork's ruling checked the curve's parameter-plane
//! control triangle instead, and built no check). Likewise the piece the corner takes out of
//! each face, between its spring curve and the vertex, is checked to hold no other edge or
//! loop of the face ([`crate::blend::blend_corner::piece`], #2343 (d) condition 2); a setback
//! whose piece holds one, or is not shown not to, is refused, naming the largest at which
//! neither condition fails.
//!
//! [`FilletCorner::setback`]: crate::blend::fillet_corner::p3::FilletCorner::setback
pub(crate) use ::solidcore_blend2::blend::blend_corner::setback::*;
pub(crate) use ::solidcore_blend3::blend::blend_corner::setback::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::sync::Arc;

use crate::blend::blend_corner::ball::{
    bad_input, bad_setup, corner_input, defect, edge_use_without_edge, face_without_surface,
    missing_defect, solver_input, solver_of_edgeuse_or_mate, unbuildable, unbuildable_missing,
    BallSolvers,
};
use crate::blend::blend_corner::on_face::{self, Clearance};
use crate::blend::blend_corner::piece::{
    restrict, section_trace, CornerPiece, Decision, OtherEdge,
};
use crate::blend::blend_corner::swept::fmt_g;
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent};
use crate::blend::blend_refusal::{
    BlendRefusal, SetbackTooLongWhy, SetbackTooShortWhy, SetbackUncertifiedWhy,
};
use crate::blend::blend_setback::{
    bisect_thousandths, certified_scale, containment_kept, distances, fill_hole_counted,
    fill_hole_probe, fill_hole_probe_with_spring_lifts, fill_hole_with_spring_lifts,
    model_end_reversal, model_rounds, past_crossing, same_nurb_form, spring_curve, unequal_radii,
    Edge, Face, FaceKind, FacePlane, Fill, FillStats, Probe, Round, SpringCurve,
};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner, FilletCornerKind};
use crate::blend::fillet_corner::topology::new_corner_vertex;
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletErrorType,
    FilletGeomId, FilletVertexType,
};
use crate::blend::fillet_geom::p2::{set_back_frame, set_back_params};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolverType, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerStep, EaseStop, FilletSetUp, SolverFailure,
};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR};

use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::sqrt;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::corner::{CornerDefinition, SetbackFill};
use crate::surface::side::Bracket;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p4 as face4;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// `sm_SbCornerPlanes`: the planes of a corner's faces with their normals out of the
/// material, and its edges for [`distances`]; `None` (`rbPlanes` FALSE) where a face is not
/// a plane (or its side is undecided). Not the fork's: each normal's sense is the face's own
/// out of the material ([`material_sense`]), so that a corner of mixed convexity (a step's
/// corner, whose face between its two convex edges has a reflex angle at the vertex) has its
/// planes as its faces are; the fork took it from the other edges' side of the face, which
/// holds only where every edge has one convexity.
fn corner_planes(
    k: &Kernel,
    b: &Brep,
    vtx: VertexId,
    all_eus: &[EdgeuseId],
    solvers: &dyn BallSolvers,
    tol: f64,
) -> Result<Option<CornerPlanes>> {
    let n = all_eus.len();
    let mut away = Vec::with_capacity(n);
    for &eu in all_eus {
        let e = eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu))?;
        away.push(away_from(k, b, e, vtx)?);
    }
    let vpoint = vertex::point(b, vtx)?;
    let mut faces = Vec::with_capacity(n);
    let mut planes = Vec::with_capacity(n);
    for (i, &this) in all_eus.iter().enumerate() {
        let prev = all_eus.get((i + n - 1) % n).copied();
        let Some(face) = face_by_two_edgeuses(b, prev, Some(this), None)? else {
            return Ok(None);
        };
        let Some(surface) = face2::surface(b, face)? else {
            return Ok(None);
        };
        let planar = surface.is_planar(k, tol)?;
        if !planar.is_planar {
            return Ok(None);
        }
        // the surface's own normal (is_planar's is unsigned), turned out of the material
        let mid = face2::uv_domain(b, face)?.mid();
        let Ok(along) = surface
            .evaluate_normal(k, mid, Side::Right, Side::Right)?
            .unitize()
        else {
            return Ok(None);
        };
        let Ok(mut normal) = planar.normal.unitize() else {
            return Ok(None);
        };
        if normal.dot(along) < 0.0 {
            normal = -normal;
        }
        let e = eu1::edge(b, this)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, this))?;
        let Some(sense) = material_sense(b, face, e)? else {
            return Ok(None);
        };
        faces.push(face);
        planes.push(Face::plane(vpoint, normal * sense));
    }
    Ok(Some(CornerPlanes {
        faces,
        planes,
        edges: ring_edges(b, all_eus, &away, solvers)?,
    }))
}

/// The corner's edges as [`corner_planes`] and [`corner_quadrics`] find them: each ring
/// edge use's direction away from the vertex (`away`, one per edge use), its round's radius
/// (its solver's first offset), and the faces either side of it.
fn ring_edges(
    b: &Brep,
    all_eus: &[EdgeuseId],
    away: &[Vec3],
    solvers: &dyn BallSolvers,
) -> Result<Vec<Edge>> {
    let n = all_eus.len();
    let mut edges = Vec::with_capacity(n);
    for (i, (&eu, &away)) in all_eus.iter().zip(away).enumerate() {
        let id = solver_of_edgeuse_or_mate(b, eu, solvers)?
            .ok_or_else(|| ring_without_solver(OP_CLASSIFY, eu))?;
        let fs = solvers.solver(id)?;
        let s0 = fs
            .surface(0)?
            .ok_or_else(|| bad_setup(OP_CLASSIFY, FilletSetUp::SolverOffsetSurface, None))?;
        edges.push(Edge {
            away,
            radius: s0.surface.offset_distance().abs(),
            faces: [i, (i + 1) % n],
        });
    }
    Ok(edges)
}

/// `sm_SbCornerPlanes` with `pbCurved` (the fork's 37c9e1d): [`corner_planes`]'s, where a
/// face may also be a natural quadric ([`quadric_face`]): its normal out of the material at
/// the vertex, its side the material's (`+1` inside it, where that normal points away from
/// its axis or centre). `None` where a face is neither, a side is undecided, or no face is
/// curved (the corner is [`corner_planes`]'s then).
fn corner_quadrics(
    k: &Kernel,
    b: &Brep,
    vtx: VertexId,
    all_eus: &[EdgeuseId],
    solvers: &dyn BallSolvers,
    tol: f64,
    convex: bool,
) -> Result<Option<CornerPlanes>> {
    let n = all_eus.len();
    let mut away = Vec::with_capacity(n);
    for &eu in all_eus {
        let e = eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu))?;
        away.push(away_from(k, b, e, vtx)?);
    }
    let vpoint = vertex::point(b, vtx)?;
    let mut faces = Vec::with_capacity(n);
    let mut planes = Vec::with_capacity(n);
    let mut curved = false;
    for (i, &this) in all_eus.iter().enumerate() {
        let prev = all_eus.get((i + n - 1) % n).copied();
        let Some(face) = face_by_two_edgeuses(b, prev, Some(this), None)? else {
            return Ok(None);
        };
        let Some(surface) = face2::surface(b, face)? else {
            return Ok(None);
        };
        let planar = surface.is_planar(k, tol)?;
        let mut quadric = None;
        let mut normal = if planar.is_planar {
            match planar.normal.unitize() {
                Ok(normal) => normal,
                Err(_) => return Ok(None),
            }
        } else {
            // a natural quadric: its normal at the vertex (its side settled below)
            let Some(found) = quadric_face(k, b, face, vpoint, tol)? else {
                return Ok(None);
            };
            let probe = Face { side: 1.0, ..found };
            let Ok(normal) = probe.distance(vpoint).1.unitize() else {
                return Ok(None);
            };
            quadric = Some(found);
            normal
        };
        // the other edges lie on the material's side of a convex corner's face, off it at
        // a concave one's
        let mut others = Vec3::new(0.0, 0.0, 0.0);
        for (j, &aj) in away.iter().enumerate() {
            if j != i && j != (i + n - 1) % n {
                others += aj;
            }
        }
        let side = normal.dot(others);
        if side.abs() <= EFF_ZERO {
            return Ok(None);
        }
        let flip = (side > 0.0) == convex;
        if flip {
            normal = -normal;
        }
        faces.push(face);
        planes.push(match quadric {
            // the material inside the quadric (+1) where the normal out of it points away
            // from its axis
            Some(found) => {
                curved = true;
                Face {
                    normal,
                    side: if flip { -1.0 } else { 1.0 },
                    ..found
                }
            }
            None => Face::plane(vpoint, normal),
        });
    }
    if !curved {
        return Ok(None);
    }
    Ok(Some(CornerPlanes {
        faces,
        planes,
        edges: ring_edges(b, all_eus, &away, solvers)?,
    }))
}

/// The corner's faces as the fill sees them: [`corner_planes`]'s where every face is a
/// plane, else [`corner_quadrics`]'s (`true` with them: the corner is beside a curved face).
#[allow(clippy::too_many_arguments)]
fn corner_faces(
    k: &Kernel,
    b: &Brep,
    vtx: VertexId,
    all_eus: &[EdgeuseId],
    solvers: &dyn BallSolvers,
    tol: f64,
    convex: bool,
) -> Result<Option<(CornerPlanes, bool)>> {
    if let Some(planes) = corner_planes(k, b, vtx, all_eus, solvers, tol)? {
        return Ok(Some((planes, false)));
    }
    Ok(corner_quadrics(k, b, vtx, all_eus, solvers, tol, convex)?.map(|q| (q, true)))
}

/// `sm_SbEdgeBlended`: whether `e` is blended by the executive (any of its edge uses has a
/// solver).
fn edge_blended(b: &Brep, e: EdgeId, solvers: &dyn BallSolvers) -> Result<bool> {
    let mut eu = edge::primary_edgeuse(b, e)?;
    for _ in 0..2 {
        let Some(this) = eu else {
            break;
        };
        if solvers.solver_of_edgeuse(this)?.is_some() {
            return Ok(true);
        }
        if let Some(mate) = eu1::mate(b, this)? {
            if solvers.solver_of_edgeuse(mate)?.is_some() {
                return Ok(true);
            }
        }
        eu = eu1::radial(b, this)?;
    }
    Ok(false)
}

/// `sm_SbSetBacks`: the corner's setbacks (owner, 2026-11-01). Each edge's room: its
/// length (beside a curved face its arc length, as its setbacks are), less the far end's claim: an asked-for setback with its ease there, or, where the
/// far end is itself a vertex whose three or more edges are all blended (a corner that may
/// set back too), half the edge. Asked for: the asked setback on every edge, refused (`fits`
/// false) unless it and its ease lie below every room, `largest` then the largest that fits
/// (the least room less the ease). Beside a curved face the length is certified, a bracket
/// ([`Curve::length_bound`], #3184), and the rooms take its lower side, so a setback is held
/// within a room it is certified to fit; and below an edge's contact-line minimum (`short`). Else
/// the rule's ([`distances`]), each shrunk to its room less a quarter of its radius where
/// longer, as long as that is at or above its minimum (`fits` false where not: the rounds
/// beside an edge cross past its room, an overflow). `Err(reason)` where [`distances`]
/// refuses. Beside a curved face (`curved`; the fork's 37c9e1d): the least setbacks where
/// the rails cross on the faces as they are ([`curved_least`], refused where they cannot be
/// found), and the rule's `max(1.5 r, least + 0.25 r)` from them ([`distances`]'s rule).
#[allow(clippy::too_many_arguments)]
fn set_backs(
    k: &Kernel,
    b: &Brep,
    vtx: VertexId,
    all_eus: &[EdgeuseId],
    solvers: &dyn BallSolvers,
    fills: &[SetBackFill],
    planes: &[Face],
    edges: &[Edge],
    tol: f64,
    curved: bool,
    convex: bool,
) -> Result<core::result::Result<SetBacks, Option<&'static str>>> {
    let nul = || missing_defect(OP_TOPOLOGY, WHY_PER_EDGE);
    let n = all_eus.len();
    let (mut setbacks, least) = if curved {
        let radii: Vec<f64> = edges.iter().map(|e| e.radius).collect();
        let Some(least) = curved_least(k, b, vtx, all_eus, planes, &radii, convex, tol)? else {
            return Ok(Err(Some(
                "Fillet Error: where the rails of the rounds at a setback corner cross on its curved faces cannot be found",
            )));
        };
        let setbacks = least
            .iter()
            .zip(&radii)
            .map(|(&l, &r)| smax(1.5 * r, l + 0.25 * r))
            .collect();
        (setbacks, least)
    } else {
        match distances(planes, edges) {
            Ok(rule) => (rule.setbacks, rule.least),
            Err(refusal) => return Ok(Err(refusal.reason)),
        }
    };
    let rule = setbacks.clone();
    let asked = set_back_fill_of(fills, vtx);
    let mut room = vec![0.0; n];
    let mut fits = true;
    let mut short = false;
    let mut largest = BIG_DOUBLE;
    for (i, &eu) in all_eus.iter().enumerate() {
        let e = eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP_TOPOLOGY, eu))?;
        // the edge's length as a certified bracket, its lower side the room's length: a
        // setback is built only where it is certified to fit (#3184)
        let bracket = if curved {
            // beside a curved face the edges may be arcs: the setbacks are lengths along
            // them (along_edge, CalcSetBackVert), and so is the room they are held within
            let curve =
                edge::evaluation_curve(b, e)?.ok_or_else(|| edge_without_curve(OP_TOPOLOGY, e))?;
            curve.length_bound(k, &edge::interval(b, e)?, tol)?
        } else {
            let no_vertex = || {
                bad_input(
                    OP_TOPOLOGY,
                    CornerInput::EdgeWithoutVertex,
                    Some(EntityRef::Edge(e)),
                )
            };
            let start = edge::start_vertex(b, e)?.ok_or_else(no_vertex)?;
            let end = edge::end_vertex(b, e)?.ok_or_else(no_vertex)?;

            let chord = vertex::point(b, start)?.distance(vertex::point(b, end)?);
            Bracket {
                lower: chord,
                upper: chord,
            }
        };
        // the room certified: from the length's lower side (a setback is held within it)
        let length = bracket.lower;
        let far = edge::other_vertex(b, e, Some(vtx))?.filter(|&f| f != vtx);
        let mut claim = 0.0;
        if let Some(ff) = far.and_then(|f| set_back_fill_of(fills, f)) {
            claim = ff.setback + ff.ease;
        } else if let Some(far) = far.filter(|_| asked.is_none()) {
            let far_edges = vertex::edges(b, far, None)?;
            let mut all = far_edges.len() >= 3;
            for &fe in &far_edges {
                if !all {
                    break;
                }
                all = edge_blended(b, fe, solvers)?;
            }
            if all {
                claim = 0.5 * length;
            }
        }
        let r = length - claim;
        *room.get_mut(i).ok_or_else(nul)? = r;
        let least_i = least.get(i).copied().ok_or_else(nul)?;
        let radius_i = edges.get(i).ok_or_else(nul)?.radius;
        let sb = setbacks.get_mut(i).ok_or_else(nul)?;
        if let Some(a) = asked {
            largest = smin(largest, r - a.ease);
            if a.setback + a.ease >= r - tol {
                fits = false;
            }
            // planar, the least is where the rails cross (`distances`' closed form, to its
            // rounding), and a setback there leaves no corner region between them: it must be
            // past it (`past_crossing`)
            if a.setback < least_i - tol || (!curved && a.setback < past_crossing(least_i)) {
                short = true;
            }
            *sb = a.setback;
        } else {
            let fit = r - 0.25 * radius_i;
            if *sb > fit {
                *sb = fit;
            }
            if *sb < least_i {
                fits = false;
            }
        }
    }
    Ok(Ok(SetBacks {
        setbacks,
        rule,
        least,
        room,
        fits,
        short,
        largest,
    }))
}

/// `SmBlendCorner::ClassifySetBack` (the fork's 61547af): whether the corner of a filleted
/// vertex where every edge is blended (`solver_eus`, `all_eus`, three or more) is a Setback:
/// every face there a plane, every edge a straight line (or, solidcore#2343 from the fork's
/// 37c9e1d, a face a natural quadric, any edges, every blend a constant circular round, the
/// fill G1), no two edges tangent, all of one
/// convexity, each blend a constant round of one radius (`SM_FSG_CIRCULAR`) or the
/// curvature-continuous section (`SM_FSG_BLEND_CURVE`), and either set back on request
/// (`fills`, `GetSetBackFill`), or G2 (curvature-continuous sections), or rounds of unequal
/// radii, which no one ball touches. Equal circular rounds stay where they were
/// ([`BlendCornerEvent::None`]). The fill's order with it: 2 for curvature-continuous
/// sections or a setback with an ease, else 1.
///
/// Not the fork (solidcore#2933): a fill asked at the vertex may be its mark's
/// (`AddSetBackVertex`, the distance and ease set on the made corner with `SetSetBackDist`
/// and `SetEaseDist`), which the session reads as one when the corners are filleted: three
/// equal rounds there are then the Setback with its certified fill, not the N x N corner's
/// `N_FillNSidedHole` patch, beside a curved face as between planes.
///
/// # Errors
///
/// [`SolidError::null_pointer`] where a ring edge use has no solver or one no offset surface
/// (`NER`); those of the queries.
#[allow(clippy::too_many_arguments)]
pub fn classify_setback(
    k: &Kernel,
    b: &mut Brep,
    vtx: VertexId,
    solver_eus: &[EdgeuseId],
    all_eus: &[EdgeuseId],
    solvers: &dyn BallSolvers,
    tangency_tol_deg: f64,
    fills: &[SetBackFill],
) -> Result<SetbackClass> {
    let offset_missing = || bad_setup(OP_CLASSIFY, FilletSetUp::SolverOffsetSurface, None);
    let none = Ok(SetbackClass {
        event: BlendCornerEvent::None,
        order: 1,
    });
    let n = all_eus.len();
    if n < 3 || solver_eus.len() != n {
        return none;
    }

    // the blends: constant rounds of one radius across, or curvature-continuous sections
    let mut tol = BIG_DOUBLE;
    let mut min_r = BIG_DOUBLE;
    let mut max_r = 0.0;
    let mut kind = FilletSurfaceGeneratorType::Unknown;
    let mut one_kind = true;
    for (i, &eu) in all_eus.iter().enumerate() {
        let id = solver_of_edgeuse_or_mate(b, eu, solvers)?
            .ok_or_else(|| ring_without_solver(OP_CLASSIFY, eu))?;
        let fs = solvers.solver(id)?;
        let this = fs
            .fsg
            .as_ref()
            .ok_or_else(|| bad_setup(OP_CLASSIFY, FilletSetUp::SurfaceGenerator, None))?
            .fillet_surface_generator_type();
        if (this != FilletSurfaceGeneratorType::Circular
            && this != FilletSurfaceGeneratorType::BlendCurve)
            || solvers.solver_type(id)? != FilletSolverType::ConstRadius
            || solvers.offset_radii_can_change(id)?
        {
            return none;
        }
        if i > 0 && this != kind {
            one_kind = false;
        }
        kind = this;
        let r0 = fs
            .surface(0)?
            .ok_or_else(offset_missing)?
            .surface
            .offset_distance()
            .abs();
        let r1 = fs
            .surface(1)?
            .ok_or_else(offset_missing)?
            .surface
            .offset_distance()
            .abs();
        tol = smin(tol, fs.approx_tol_3d);
        if (r0 - r1).abs() > fs.approx_tol_3d {
            return none;
        }
        min_r = smin(min_r, r0);
        max_r = smax(max_r, r0);
    }

    // the edges: no two tangent at the vertex; straight between planes (beside a curved
    // face, any edge); of one convexity, or mixed (convex and concave edges at one vertex)
    let mut concave0 = false;
    let mut mixed = false;
    let mut straight = true;
    for (i, &eu) in all_eus.iter().enumerate() {
        let e = eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu))?;
        let Some(curve) = edge::curve(b, e)? else {
            return none;
        };
        if curve.is_line(k, 10, tol)?.is_none() {
            straight = false;
        }
        let concave = is_concave_edge(k, b, e)?;
        if i == 0 {
            concave0 = concave;
        } else if concave != concave0 {
            mixed = true;
        }
        for &other in all_eus.iter().skip(i + 1) {
            let oe = eu1::edge(b, other)?;
            if test_g1_continuity(k, b, Some(vtx), Some(e), oe, tangency_tol_deg)?.0 {
                return none;
            }
        }
    }

    // the faces: planes, or natural quadrics (solidcore#2343, the fork's 37c9e1d)
    let Some((_, curved)) = corner_faces(k, b, vtx, all_eus, solvers, tol, !concave0)? else {
        return none;
    };
    if !curved && !straight {
        return none;
    }
    // beside a curved face only the G1 fill of constant circular rounds (smlib#85)
    if curved && (kind != FilletSurfaceGeneratorType::Circular || !one_kind) {
        return none;
    }
    let asked = set_back_fill_of(fills, vtx);
    if asked.is_none() && !one_kind {
        return none;
    }
    // a corner left open (`open`) is the Setback's hole: its fill is built uncertified and
    // left out by the caller (the fork's ef57570). Beside a curved face the open hole's
    // spring curves (parabolas tangent to straight rails on planes) are not defined: such a
    // corner keeps the patch its caller removes, as before.
    if curved && asked.is_some_and(|a| a.open) {
        return none;
    }
    let g2 = one_kind && kind == FilletSurfaceGeneratorType::BlendCurve;
    // three rounds of one radius meet a common ball (the Ball): not a setback unless asked.
    // Four or more meet one only where every face's offset passes through one point
    // (ClassifyBall, first); elsewhere they are set back (smlib#125 278bf77).
    if asked.is_none() && !g2 && max_r - min_r <= tol && n == 3 {
        return none;
    }
    // (setbacks that do not fit are the Setback's to refuse, or the overflow's:
    // MakeSetBackTopology)
    let order = if g2 || asked.is_some_and(|a| a.ease > 0.0) {
        2
    } else {
        1
    };
    if curved && order != 1 {
        return Ok(SetbackClass {
            event: BlendCornerEvent::None,
            order,
        });
    }
    // a corner of mixed convexity is the order-2 fill's between planes: its saddle is
    // certified by its normal (fill_hole) and kept off the faces by their kept regions
    // (containment_kept). The G1 fill is certified convex (or no more concave than its
    // faces) and so takes no saddle; beside a curved face the kept regions have no test yet.
    if mixed && (order != 2 || curved) {
        return none;
    }
    Ok(SetbackClass {
        event: BlendCornerEvent::Setback,
        order,
    })
}

/// What the Setback's topology operates on besides the corner itself.
pub struct SetbackTopologyEnv<'a> {
    /// The executive's kernel.
    pub k: &'a Kernel,
    /// The target whose edge uses the corner stores.
    pub target: &'a mut Brep,
    /// The executive's pseudo-B-rep.
    pub pseudo: &'a mut FilletBrep,
    /// This corner's identity in the executive's corner store.
    pub corner: FilletCornerId,
    /// The executive's solvers.
    pub solvers: &'a dyn BallSolvers,
    /// The executive's set-back fills (`m_vSetBackFills`).
    pub fills: &'a [SetBackFill],
}

impl std::fmt::Debug for SetbackTopologyEnv<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SetbackTopologyEnv")
            .field("corner", &self.corner)
            .finish_non_exhaustive()
    }
}

/// `SmBlendCorner::MakeSetBackTopology` (the fork's 61547af, 1506e2f, f1d81f4): the
/// Setback's setbacks and topology (module docs). The setbacks are those asked for, each at
/// least where the rails beside its edge cross it, or else the owner's rule, grown for a G1
/// fill to the least scale that certifies it convex (within each edge's room); each with
/// its ease must fit on its edge. `Ok(Err(refusal))` where the corner refuses, with what it
/// notes.
///
/// # Errors
///
/// `SM_ERR` for a corner that is not a Setback of three or more ring edge uses;
/// [`SolidError::null_pointer`] where the fork dereferences missing topology (`NER`); those
/// of the pseudo B-rep's construction.
#[allow(clippy::too_many_lines)] // the fork's one function
pub fn make_setback_topology(
    corner: &mut FilletCorner,
    env: SetbackTopologyEnv<'_>,
) -> Result<core::result::Result<(), SetbackRefusal>> {
    let SetbackTopologyEnv {
        k,
        target,
        pseudo,
        corner: corner_id,
        solvers,
        fills,
    } = env;
    let nul = || missing_defect(OP_TOPOLOGY, WHY_PER_EDGE);
    let ring_not_set = || bad_input(OP_TOPOLOGY, CornerInput::RingNotSet, None);
    let all = corner.all_eus.clone().ok_or_else(ring_not_set)?;
    let solver_eus = corner.solver_eus.clone().ok_or_else(ring_not_set)?;
    let n = all.len();
    let Some(&first_eu) = all.first().filter(|_| n >= 3 && solver_eus.len() == n) else {
        return Err(bad_input(OP_TOPOLOGY, CornerInput::TopologyMismatch, None));
    };
    let vtx = corner
        .vertex
        .ok_or_else(|| bad_setup(OP_TOPOLOGY, FilletSetUp::CornerVertex, None))?;
    let tol = corner.approx_tol_3d;
    let mut sb = corner.setback.clone().ok_or_else(|| {
        corner_input(OP_TOPOLOGY, CornerInput::EventNotSet, None)
            .with_status(SM_ERR)
            .into_error()
    })?;

    let first =
        eu1::edge(target, first_eu)?.ok_or_else(|| edge_use_without_edge(OP_TOPOLOGY, first_eu))?;
    let concave = is_concave_edge(k, target, first)?;
    sb.convex = !concave;
    let Some((planes, curved)) = corner_faces(k, target, vtx, &all, solvers, tol, sb.convex)?
    else {
        // ClassifySetBack found them
        return Err(bad_input(
            OP_TOPOLOGY,
            CornerInput::FaceNotAsClassified,
            None,
        ));
    };

    // the setbacks. Where the rule's do not fit (the rounds beside an edge cross past its
    // room) the blends overflow their faces: the executive's overflow comes first, and the
    // corner, made meanwhile with each setback at half its room (only so that its vertices
    // can be placed), refuses in BuildSetBackFill if it is ever built.
    //
    // An asked setback that overlaps on an edge whose far end makes no claim (#13649;
    // `overlapping_setbacks` leaves those to this) is refused once the far corners' cuts on
    // the rounds' rails are seen (build_setback_fill), naming the lesser bound. The corner is
    // made meanwhile at the rule's setbacks, each held to half its room, only so that its
    // vertices can be placed. Where the rule's cannot be found, it is refused here as the
    // overlap.
    let asked = set_back_fill_of(fills, vtx);
    let asked_overlap = match asked {
        Some(a) => Some(overlap_largest(k, target, &[], fills, vtx, tol)?.0)
            .filter(|&over| a.setback > over),
        None => None,
    };
    let found = set_backs(
        k,
        target,
        vtx,
        &all,
        solvers,
        fills,
        &planes.planes,
        &planes.edges,
        tol,
        curved,
        sb.convex,
    )?;
    let SetBacks {
        setbacks: mut sbs,
        rule,
        least,
        room,
        fits,
        short,
        largest,
    } = match found {
        Ok(found) => found,
        Err(why) => {
            if let (Some(a), Some(over)) = (asked, asked_overlap) {
                return Ok(Err(overlap_refusal(vtx, a.setback, over)));
            }
            return Ok(Err(SetbackRefusal::not_built(why.unwrap_or(
                "Fillet Error: the corner's setbacks cannot be found",
            ))));
        }
    };
    if asked_overlap.is_some() {
        for ((s, &r), &w) in sbs.iter_mut().zip(&rule).zip(&room) {
            *s = smin(r, 0.5 * w);
        }
    }
    if let Some(a) = asked.filter(|_| asked_overlap.is_none()) {
        if !fits {
            return Ok(Err(setback_too_long(
                a,
                vtx,
                largest,
                "does not fit on the corner's edges",
                SetbackTooLongWhy::Room,
            )));
        }
        if short {
            let mut most = 0.0;
            for &l in &least {
                most = smax(most, l);
            }
            return Ok(Err(SetbackRefusal::not_built(format!(
                "Fillet Error: a setback of {} does not reach past where the rails of the rounds beside an edge cross it, {} from the vertex",
                fmt_g(a.setback),
                fmt_g(most)
            ))
            .typed(BlendRefusal::SetbackTooShort {
                vertex: vtx,
                least: most,
                why: SetbackTooShortWhy::RailsCross,
            })));
        }
        corner.ease_dist = a.ease;
    }
    sb.overflows = !fits && asked_overlap.is_none();
    sb.asked_overlap = asked_overlap;
    sb.room.clone_from(&room);
    sb.least.clone_from(&least);
    // a G1 fill is taken only certified convex: the least scale of the setbacks at which it
    // is (CertifiedScale). The rule's grow to it, each held at its room less the rule's
    // quarter radius (the others growing on); refused, naming them, where none within the
    // rooms certifies. One asked for that is too short is made at the grown setbacks and
    // refused once their fill on the real rounds names the setback that builds
    // (`SetbackCorner::model_named`); where that one does not fit with its ease, refused
    // here, naming none. Beside a curved
    // face they grow with the real rounds instead (build_setback_fill). A corner left open
    // is not filled: its fill is not certified, nor its setbacks grown (the fork's ef57570).
    if sb.fill_order == 1
        && !sb.overflows
        && asked_overlap.is_none()
        && !curved
        && !asked.is_some_and(|a| a.open)
    {
        let mut most = vec![0.0; n];
        for (i, m) in most.iter_mut().enumerate() {
            *m = if asked.is_some() {
                BIG_DOUBLE
            } else {
                smax(
                    sbs.get(i).copied().ok_or_else(nul)?,
                    room.get(i).copied().ok_or_else(nul)?
                        - 0.25 * planes.edges.get(i).ok_or_else(nul)?.radius,
                )
            };
        }
        let scale = match certified_scale(k, &planes.planes, &planes.edges, &sbs, Some(&most)) {
            Ok(scale) => scale,
            Err(refusal) => {
                return Ok(Err(SetbackRefusal::not_built(refusal.reason.unwrap_or(
                    "Fillet Error: the setback corner's convex fill cannot be sized",
                ))))
            }
        };
        if scale.scale == 0.0 {
            let why = if let Some(a) = asked {
                format!(
                    "Fillet Error: no setback up to twice {} keeps the setback corner's fill convex",
                    fmt_g(a.setback)
                )
            } else {
                let list: Vec<String> = most.iter().map(|&m| fmt_g(m)).collect();
                format!(
                    "Fillet Error: no setbacks within the corner's edges keep its fill convex (the most that fit: {})",
                    list.join(", ")
                )
            };
            return Ok(Err(SetbackRefusal::none_certified(
                why,
                Some(vtx),
                SetbackUncertifiedWhy::ConvexFill,
            )));
        }
        if let Some(a) = asked.filter(|_| scale.scale > 1.0) {
            let mut fits_room = true;
            for &r in &room {
                if scale.scale * a.setback + corner.ease_dist >= r {
                    fits_room = false;
                }
            }
            // none that would build fits: refused here, naming none
            if !fits_room {
                return Ok(Err(SetbackRefusal::none_certified(
                    format!(
                        "Fillet Error: a setback of {} is too short for the setback corner's fill to stay convex, and the {} that would be does not fit on its edges",
                        fmt_g(a.setback),
                        fmt_g(scale.scale * a.setback)
                    ),
                    Some(vtx),
                    SetbackUncertifiedWhy::PastRoom,
                )));
            }
            // the corner is made at the grown setbacks, and refused once their fill on the
            // real rounds names the setback that builds (`build_setback_fill`): the model's
            // certificate alone named setbacks the real fill is not certified at (the r5 box
            // corner's 5.935005935, asked 5.000005)
            sb.model_named = Some(a.setback);
        }
        for (s, &m) in sbs.iter_mut().zip(&most) {
            *s = smin(scale.scale * *s, m);
        }
    }
    if sb.overflows {
        for (s, &r) in sbs.iter_mut().zip(&room) {
            *s = 0.5 * r;
        }
    }
    corner.set_back_dist = 0.0;
    for &s in &sbs {
        corner.set_back_dist = smax(corner.set_back_dist, s);
    }
    sb.setbacks = sbs;
    corner.setback = Some(sb);

    // the vertices: per face, M (the blend before's rail end), B (the base point), S (the
    // blend after's)
    let mut solver_ids = Vec::with_capacity(n);
    let mut geoms: Vec<FilletGeomId> = Vec::with_capacity(n);
    for &eu in &all {
        let id = solver_of_edgeuse_or_mate(target, eu, solvers)?
            .ok_or_else(|| ring_without_solver(OP_TOPOLOGY, eu))?;
        geoms.push(solvers.solver(id)?.first_fillet_geom()?);
        solver_ids.push(id);
    }
    for i in 0..n {
        let face = *planes.faces.get(i).ok_or_else(nul)?;
        let p = (i + n - 1) % n;
        let mut fvs = [None; 3];
        for (slot, vtype) in fvs.iter_mut().zip([
            FilletVertexType::Mate,
            FilletVertexType::Precomputed,
            FilletVertexType::Setback,
        ]) {
            let fv = new_corner_vertex(k, pseudo, corner_id)?;
            {
                let v = pseudo.fillet_vertex_mut(fv)?;
                v.set_point_class(PointClassType::Face, Some(EntityRef::Face(face)));
                v.set_fillet_vertex_type(vtype);
            }
            corner.vertices.push(fv);
            *slot = Some(fv);
        }
        let [fv_m, _, fv_s] = fvs;
        for (round, fv) in [(p, fv_m), (i, fv_s)] {
            let id = *solver_ids.get(round).ok_or_else(nul)?;
            let fs = solvers.solver(id)?;
            let g = *geoms.get(round).ok_or_else(nul)?;
            let rail = fs.find_index_of_rail_on_face(target, Some(face))?;
            pseudo.make_rail_edgeuse_on(
                g,
                rail,
                fv,
                OrientType::Unknown,
                None,
                lookup(corner_id, corner),
                fs,
                target,
            )?;
        }
    }

    // the edges: per face, M-B and B-S on it, then the blend after's end section S-M
    let made = || missing_defect(OP_TOPOLOGY, WHY_MADE_VERTICES);
    for i in 0..n {
        let m = *corner.vertices.get(3 * i).ok_or_else(made)?;
        let b = *corner.vertices.get(3 * i + 1).ok_or_else(made)?;
        let s = *corner.vertices.get(3 * i + 2).ok_or_else(made)?;
        let next_m = *corner.vertices.get(3 * ((i + 1) % n)).ok_or_else(made)?;
        for (kk, (from, to)) in [(m, b), (b, s), (s, next_m)].into_iter().enumerate() {
            let e = pseudo.make_fillet_edge(Some(from), Some(to), Some(corner_id))?;
            if kk < 2 {
                let fe = pseudo.fillet_edge_mut(e)?;
                fe.set_fillet_edge_type(FilletEdgeType::Precomputed);
                fe.set_original_face(planes.faces.get(i).copied());
            } else {
                pseudo
                    .fillet_edge_mut(e)?
                    .set_fillet_edge_type(FilletEdgeType::CrossSection);
                let primary = eu1::primary_edgeuse(pseudo.brep(), e)?
                    .ok_or_else(|| missing_defect(OP_TOPOLOGY, WHY_PRIMARY))?;
                pseudo.set_edgeuse_fillet_geom(primary, geoms.get(i).copied())?;
                pseudo.fillet_vertex_mut(s)?.set_mate(0, Some(next_m));
                pseudo.fillet_vertex_mut(next_m)?.set_mate(0, Some(s));
            }
            corner.edges.push(e);
        }
    }

    // each blend ends on its own section; the hole is the corner's
    corner.blending = true;
    corner.bevel = false;
    Ok(Ok(()))
}

/// What the Setback's fill reads of the executive's solvers ([`BallSolvers`]) and, to grow
/// its setbacks beside curved faces (solidcore#2343), the executive's placing of its setback
/// vertices again.
pub trait SetbackSolvers: BallSolvers {
    /// `SmFilletVertex::CalcSetBackVert` of `corner`'s setback vertex `fv`, at the setbacks
    /// `corner` holds ([`SetbackCorner::setbacks`]); its mate gets the matching point.
    ///
    /// # Errors
    /// Those of the executive's `CalcSetBackVert`.
    fn calc_set_back_vert(
        &mut self,
        k: &Kernel,
        target: &Brep,
        pseudo: &mut FilletBrep,
        corner: &FilletCorner,
        fv: VertexId,
    ) -> Result<()>;
}

/// The fork's `gather` in `BuildSetBackFill`: each blend at its end section (its surface,
/// its rails' direction on it, the rail parameter of its setback vertex, and on which side
/// the corner lies). Two rules differ from the fork's (solidcore#2835):
/// - the corner lies on the side of the end section that the blend's edge runs on to the
///   vertex (the rail's direction there against the edge's at the setback, in the frame
///   `CalcSetBackVert` places the setback vertex in, `set_back_frame`), where the fork took
///   the end of the rails nearer the vertex;
/// - a setback that with its ease reaches as far along its edge as a far corner cuts one of
///   its round's rails (the rail's far vertex), less the fit margin, is
///   [`Gathered::PastRails`].
#[allow(clippy::too_many_arguments)]
fn gather_ends(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn BallSolvers,
    faces: &[FaceId],
    tol: f64,
) -> Result<Gathered> {
    let vtx = corner
        .vertex
        .ok_or_else(|| missing_defect(OP_FILL, WHY_CHECKED))?;
    let n = faces.len();
    let mut surfaces: Vec<Surface> = Vec::with_capacity(n);
    let mut sides: Vec<(SurfParamType, f64, bool)> = Vec::with_capacity(n);
    let mut reaches: Vec<f64> = Vec::new();
    let mut reach = BIG_DOUBLE;
    let mut past = false;
    for (i, &face) in faces.iter().enumerate() {
        let s = *corner
            .vertices
            .get(3 * i + 2)
            .ok_or_else(|| missing_defect(OP_FILL, WHY_VERTICES_CHECKED))?;
        if !pseudo.fillet_vertex(s)?.is_processed() {
            return Err(bad_input(
                OP_FILL,
                CornerInput::VertexNotProcessed,
                Some(EntityRef::Vertex(s)),
            ));
        }
        let fv_geoms = pseudo.vertex_fillet_geoms(s)?;
        let [fg] = *fv_geoms.as_slice() else {
            return Err(Failure::new(
                OP_FILL,
                BlendFailure::FilletSetUpInvalid(FilletSetUp::VertexGeoms),
            )
            .with_status(SM_ERR)
            .at(EntityRef::Vertex(s))
            .into_error());
        };
        let solver_id = pseudo.geom(fg)?.solver.ok_or_else(|| {
            solver_input(
                OP_FILL,
                SolverFailure::FilletGeomWithoutSolver { fillet_geom: fg },
                None,
            )
        })?;
        let fs = solvers.solver(solver_id)?;
        // SM_CAST_PTR(SmBSplineSurface, pFG->GetFilletSurface()) (NER): an exact round's
        // cylinder, cone or torus is one, evaluated as its own kind
        let surface = match pseudo.geom(fg)?.fillet_surface(None)? {
            Some(s) if crate::topology::brep::p3::with_nurb(k, s)?.is_some() => s.clone(),
            Some(_) => {
                return Err(unbuildable_missing(
                    OP_FILL,
                    CornerStep::RoundSurfaceNotBSpline,
                ))
            }
            None => {
                return Err(solver_input(
                    OP_FILL,
                    SolverFailure::FilletGeomWithoutSurface { fillet_geom: fg },
                    None,
                ))
            }
        };
        let rail_index = fs.find_index_of_rail_on_face(target, Some(face))?;
        if rail_index > 1 {
            // the face the setback vertex classifies on carries neither rail
            return Err(SolidError::blend(
                OP_FILL,
                BlendFailure::EaseNotBuilt(EaseStop::SetbackFaceCarriesNoRail),
            ));
        }
        let rail = pseudo.geom(fg)?.rail(rail_index).ok_or_else(|| {
            solver_input(
                OP_FILL,
                SolverFailure::FilletGeomWithoutRail {
                    fillet_geom: fg,
                    side: rail_index,
                },
                None,
            )
        })?;
        let rail_curve = edge::curve(pseudo.brep(), rail)?
            .ok_or_else(|| bad_setup(OP_FILL, FilletSetUp::RailCurve, Some(EntityRef::Edge(rail))))?
            .clone();
        let rail_ivl = rail_curve.natural_interval();
        let dropped = rail_curve.drop_point(
            k,
            &rail_ivl,
            pseudo.vertex_point(s)?,
            None,
            tol,
            None,
            SolverOperation::Minimize,
        )?;
        if !dropped.success {
            return Ok(Gathered::Unplaced);
        }
        let end = dropped.parameter;
        let on_rail = rail_curve.evaluate_point(k, end)?;
        // the corner's side of the end section: the side the blend's edge runs on to the
        // vertex. Which end of the rails lies nearer the vertex does not tell it: a round on
        // an arc, extended past a far corner that does not blend, comes back round toward the
        // vertex, nearer it than the end section of a long setback.
        let rail_dir = rail_curve
            .evaluate(k, end, 1, true, false)?
            .get(1)
            .copied()
            .ok_or_else(|| missing_defect(OP_FILL, WHY_DERIVATIVES))?;
        let eu0 = fs.edgeuse(0)?.ok_or_else(|| {
            solver_input(
                OP_FILL,
                SolverFailure::SolverEdgeUseMissing { index: 0 },
                None,
            )
        })?;
        let e = eu1::edge(target, eu0)?.ok_or_else(|| edge_use_without_edge(OP_FILL, eu0))?;
        let setback = corner.set_back_dist_along(target, e)?;
        let (_, edge_dir) = set_back_frame(k, target, e, Some(vtx), setback, OP_FILL)?;
        let from_start = edge::start_vertex(target, e)? == Some(vtx);
        let toward_vertex = if from_start { -edge_dir } else { edge_dir };
        let side = rail_dir.dot(toward_vertex);
        // Only the sign is read. A rail runs along its edge, and the end section is square
        // to the edge, so the product is about the rail's speed; exactly zero (a rail square
        // to its edge) or not finite is no round along the edge.
        if !side.is_finite() || side.abs() <= 0.0 {
            return Err(unbuildable(OP_FILL, CornerStep::RailSquareToEdge));
        }
        // How far along the edge the round's rails reach from the vertex: each rail's far
        // vertex, where a far corner cuts the round, set square onto the edge (the plane
        // `CalcSetBackVert` sets the setback vertex in, there). The bound is open: a setback
        // at it leaves the round no length past its end section. So, as docs/generic-blend.md
        // §3.5 asks, the reach is the cut less the fit margin, a thousand of the edge's
        // tolerances, and the size named there builds (the room `set_backs` gives an edge is
        // closed instead, refused within `tol` of it). Lengths along the edge are measured to
        // a thousandth of `tol` by `along_edge`, and the cut certified to a bracket `tol` wide,
        // as `set_backs` certifies the room.
        let edge_curve =
            edge::evaluation_curve(target, e)?.ok_or_else(|| edge_without_curve(OP_FILL, e))?;
        let edge_ivl = edge::interval(target, e)?;
        let margin = 1000.0 * edge::tolerance(target, e)?;
        let t0 = if from_start {
            edge_ivl.min()
        } else {
            edge_ivl.max()
        };
        let mut edge_reach = BIG_DOUBLE;
        for j in 0..2 {
            let Some(r) = pseudo.geom(fg)?.rail(j) else {
                continue;
            };
            let ends = [
                edge::start_vertex(pseudo.brep(), r)?,
                edge::end_vertex(pseudo.brep(), r)?,
            ];
            for far in ends.into_iter().flatten() {
                // not the corner's own vertices; and a far vertex not yet placed has no
                // point to measure, so a cut there is not seen here
                if corner.vertices.contains(&far) || !pseudo.fillet_vertex(far)?.is_processed() {
                    continue;
                }
                let foot = edge_curve.drop_point(
                    k,
                    &edge_ivl,
                    pseudo.vertex_point(far)?,
                    None,
                    tol,
                    None,
                    SolverOperation::Minimize,
                )?;
                // A vertex with no foot on the edge, or whose foot is the vertex's own end (the
                // drop clamped there: it lies behind the corner, not along the edge), cuts no
                // part of the edge between the corner and its setback: not measured, as one not
                // yet placed. Exact: only a clamped foot is that end.
                if !foot.success || foot.parameter == t0 {
                    continue;
                }
                let t = foot.parameter;
                // certified (#3184): from the cut's lower side, so the size named fits and a
                // setback is built only where it is certified to
                let length = edge_curve.length_bound(
                    k,
                    &Extent1d::from_min_max(smin(t, t0), smax(t, t0)),
                    tol,
                )?;
                let fits = length.lower - margin;
                edge_reach = smin(edge_reach, fits);
                reach = smin(reach, fits);
                if setback + corner.ease_dist > fits + tol {
                    past = true;
                }
            }
        }
        // the rails' direction: the one over the rails' interval whose iso-curve at the end
        // section passes through the rail there
        let dom = surface.natural_uv_domain_with_nurb(k)?;
        let param_tol = 1.0e-9 * (1.0 + rail_ivl.length());
        let mut along = SurfParamType::Unknown;
        for dir in 0..2 {
            if along != SurfParamType::Unknown {
                break;
            }
            let (al, ac) = if dir == 0 {
                (dom.u_interval(), dom.v_interval())
            } else {
                (dom.v_interval(), dom.u_interval())
            };
            if (al.min() - rail_ivl.min()).abs() > param_tol
                || (al.max() - rail_ivl.max()).abs() > param_tol
            {
                continue;
            }
            let uv = |a: f64| {
                if dir == 0 {
                    Point2::new(end, a)
                } else {
                    Point2::new(a, end)
                }
            };
            let pa = surface.evaluate_point(k, uv(ac.min()))?;
            let pb = surface.evaluate_point(k, uv(ac.max()))?;
            if smin(pa.distance(on_rail), pb.distance(on_rail)) <= tol {
                along = if dir == 0 {
                    SurfParamType::U
                } else {
                    SurfParamType::V
                };
            }
        }
        if along == SurfParamType::Unknown {
            return Ok(Gathered::Refused(
                "Fillet Error: a setback corner needs each blend's surface to run along its rails",
            ));
        }
        surfaces.push(surface);
        sides.push((along, end, side > 0.0));
        reaches.push(edge_reach);
    }
    if past {
        return Ok(Gathered::PastRails { reach });
    }
    Ok(Gathered::Ends(surfaces, sides, reaches))
}

/// What the growth of a Setback's setbacks beside curved faces works on.
pub struct Growth<'a> {
    pub k: &'a Kernel,
    pub target: &'a Brep,
    pub planes: &'a CornerPlanes,
    pub tol: f64,
    pub ordered_planar_g1: bool,
    /// Use the lift search and its trim check during growth.
    pub lift_springs: bool,
    /// The planar G1 corner's whose setbacks were grown on the model's rounds
    /// (`certified_scale`) before its fill (equal radii, or one asked,
    /// [`SetbackCorner::model_named`]), so `grow_curved` asks its next thousandth first.
    pub model_grown: bool,
    /// The setbacks it grows from (the rule's, or the one asked for).
    pub base: Vec<f64>,
    /// The most each may grow to: for rule setbacks, the lesser of its room less the rule's
    /// quarter radius and its round's certified rail reach less the ease (at least its base);
    /// for an asked setback, the least such reach across the corner's edges (at least the
    /// setback), or `BIG_DOUBLE` where no reach holds it below twice it.
    pub most: Vec<f64>,
    /// The least rail reach (less ease) that holds a setback below twice it, where one does
    /// (#13647).
    pub rail_bound: Option<f64>,
}

impl Growth<'_> {
    /// The fork's `place`: the setbacks at `scale` times the base (each held at its most),
    /// the setback vertices placed there (`CalcSetBackVert`), and the blends' ends gathered
    /// there; `None` where a vertex is not placed or the ends are not gathered.
    fn place<S: SetbackSolvers>(
        &self,
        pseudo: &mut FilletBrep,
        corner: &mut FilletCorner,
        solvers: &mut S,
        scale: f64,
    ) -> Result<Option<Ends>> {
        let sb = corner
            .setback
            .as_mut()
            .ok_or_else(|| missing_defect(OP_FILL, WHY_CHECKED))?;
        let mut dist: f64 = 0.0;
        for ((s, &base), &most) in sb.setbacks.iter_mut().zip(&self.base).zip(&self.most) {
            *s = smin(scale * base, most);
            dist = smax(dist, *s);
        }
        corner.set_back_dist = dist;
        for i in 0..self.base.len() {
            let s = *corner
                .vertices
                .get(3 * i + 2)
                .ok_or_else(|| missing_defect(OP_FILL, WHY_VERTICES_CHECKED))?;
            solvers.calc_set_back_vert(self.k, self.target, pseudo, corner, s)?;
            if !pseudo.fillet_vertex(s)?.is_processed() {
                return Ok(None);
            }
        }
        match gather_ends(
            self.k,
            self.target,
            pseudo,
            corner,
            &*solvers,
            &self.planes.faces,
            self.tol,
        )? {
            Gathered::Ends(surfaces, sides, _) if self.ordered_planar_g1 => {
                let vertex = corner
                    .vertex
                    .ok_or_else(|| bad_setup(OP_FILL, FilletSetUp::CornerVertex, None))?;
                let sb = corner
                    .setback
                    .as_ref()
                    .ok_or_else(|| defect(OP_FILL, WHY_CHECKED))?;
                order_round_ends(
                    self.k,
                    self.target,
                    vertex,
                    self.planes,
                    &sb.setbacks,
                    (surfaces, sides),
                )
                .map(Some)
            }
            Gathered::Ends(surfaces, sides, _) => Ok(Some((surfaces, sides))),
            Gathered::Refused(_) | Gathered::Unplaced | Gathered::PastRails { .. } => Ok(None),
        }
    }

    /// The fork's `trial`: whether the fill at `scale` times the base is certified
    /// (`FillHoleProbe`); false where its vertices are not placed or it is refused. Between
    /// planes it stops at the first certified degree (`Probe::certify_only`): the growth
    /// reads only the verdict and fills the hole once at the setbacks it names. A failing
    /// call within it is that call's error.
    fn trial<S: SetbackSolvers>(
        &self,
        pseudo: &mut FilletBrep,
        corner: &mut FilletCorner,
        solvers: &mut S,
        scale: f64,
    ) -> Result<bool> {
        let Some(ends) = self.place(pseudo, corner, solvers, scale)? else {
            return Ok(false);
        };
        let Springs::Clear(fit) = self.cylindrical_springs(pseudo, corner)? else {
            return Ok(false);
        };
        trial_certifies(self.k, &self.planes.planes, self.tol, &ends, &fit.lifts)
    }

    /// Where the lifted springs stand at the setbacks placed; clear where none is lifted.
    fn cylindrical_springs(&self, pseudo: &FilletBrep, corner: &FilletCorner) -> Result<Springs> {
        if !self.lift_springs {
            return Ok(Springs::Clear(FittedSprings::default()));
        }
        springs_on_faces(
            self.k,
            self.target,
            pseudo,
            corner,
            self.planes,
            self.tol,
            true,
        )
    }
}

/// The fork's growth in `BuildSetBackFill` (37c9e1d; #85 C, the owner's section 28): beside
/// a curved face, the rule's setbacks, or the one asked for, grow to the least scale at which
/// the fill is certified, with the real rounds: each trial moves the setback vertices
/// ([`SetbackSolvers::calc_set_back_vert`] at the scaled setbacks, each held at its `most`:
/// its room less a quarter radius, and its rails' certified reach less the ease where a far
/// corner cuts them, #13647) and fills the hole from the least degree up. Where the model's
/// rounds grew them already (`Growth::model_grown`), their next thousandth first, the answer
/// where it certifies. Else twice them, or the last scale before the placement or spring
/// checks stop growth on a cylinder with unequal rounds. Then the planar search's bisection on
/// the grid of thousandths (`certified_scale`, the fork's 20b1c01, where 37c9e1d bisected to
/// `1e-2`): the smallest certifying scale whose neighbour below fails, in at most 11 trials
/// (12 where the next thousandth was asked first). A trial is certified only by more than its
/// certificate's rounding bound (`Probe::rounding_margin`, #2243), so that the corner built
/// afresh there, as the caller builds it or a caller asking that setback would, is certified
/// too. None up to twice them: refused as [`BlendRefusal::SetbackUncertified`], naming none;
/// where the rails' reach (`Growth::rail_bound`) held the growth, refused as
/// [`BlendRefusal::SetbackUncertifiedWithinRails`] naming that reach. One asked for that
/// certifies only grown: refused, naming the setback that builds, held at its `most` (or
/// none, where that one does not fit with its ease). Returns the blends' ends where the
/// setbacks found put them.
pub fn grow_curved<S: SetbackSolvers>(
    growth: &Growth<'_>,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &mut S,
    asked: Option<SetBackFill>,
    curved: bool,
    hi_scale: f64,
    next_done: Option<Result<bool>>,
) -> Result<core::result::Result<(Ends, FittedSprings), SetbackRefusal>> {
    // The equal-radius planar G1 corner's setbacks were grown on the model's rounds
    // (`certified_scale`) before its fill: the fill on its real rounds is asked first at the
    // grid's next thousandth (1, the setbacks themselves, was refused). Certified there, that
    // is the search's answer (the smallest certifying scale whose neighbour below fails), in
    // one trial instead of eleven (the r5 box corner's grew 2.6 s to 5.9409, at 1.001).
    // `next_done`: that trial, run already beside the fill at the setbacks themselves
    // ([`build_setback_fill`]), on the same state: its verdict, or its error, taken here.
    let next = growth.model_grown
        && match next_done {
            Some(done) => done?,
            None => growth.trial(pseudo, corner, solvers, 1.001)?,
        };
    let top = (hi_scale * 1000.0) as i32;
    let mut clear_top = top;
    let mut trim_limit = None;
    if growth.lift_springs {
        // Bracket the scales with both placed ends and proved springs before
        // testing curvature. Each rejection replaces the upper end of the
        // bracket. Only a spring failure after placement sets a trim limit, the
        // one just above the scales left.
        let mut blocked = |step| -> Result<bool> {
            let scale = f64::from(step) / 1000.0;
            trim_limit = match growth.place(pseudo, corner, solvers, scale)? {
                None => None,
                Some(_) => match growth.cylindrical_springs(pseudo, corner)? {
                    Springs::Clear(_) => return Ok(false),
                    Springs::Leave => Some(SetbackUncertifiedWhy::SpringLeaves),
                    Springs::Holds => Some(SetbackUncertifiedWhy::PieceHoldsEdge),
                    // no spring, so no fill is made there
                    Springs::Unmade => Some(SetbackUncertifiedWhy::ConcaveFill),
                },
            };
            Ok(true)
        };
        if blocked(top)? {
            clear_top = bisect_thousandths(1000, top, &mut blocked)? - 1;
        }
    }
    let trial_scale = if clear_top == top {
        2.0
    } else {
        f64::from(clear_top) / 1000.0
    };
    if !next && (clear_top <= 1000 || !growth.trial(pseudo, corner, solvers, trial_scale)?) {
        if let Some(why_kind) = trim_limit {
            let why = if why_kind == SetbackUncertifiedWhy::PieceHoldsEdge {
                "Fillet Error: no setback fill is certified below where the corner's piece of a face is not shown to hold no other edge or loop of it"
            } else {
                "Fillet Error: no setback fill is certified within the spring curve's trim limit"
            };
            return Ok(Err(SetbackRefusal::none_certified(
                why,
                corner.vertex,
                why_kind,
            )));
        }
        if let Some(reach) = growth.rail_bound {
            let why = if let Some(a) = asked {
                format!(
                    "Fillet Error: no setback from {} up to {} (where a far corner cuts a round) keeps the setback corner's fill no more concave than its faces",
                    fmt_g(a.setback),
                    fmt_g(reach)
                )
            } else {
                let tried: Vec<String> = growth
                    .base
                    .iter()
                    .zip(&growth.most)
                    .map(|(&b, &m)| fmt_g(smin(2.0 * b, m)))
                    .collect();
                format!(
                    "Fillet Error: no setbacks within the rounds' rail reach of {} (where a far corner cuts a round; tried up to: {}) keep the setback corner's fill no more concave than its faces",
                    fmt_g(reach),
                    tried.join(", ")
                )
            };
            let refusal = SetbackRefusal::no_room(why, Some(0.0));
            return Ok(Err(match corner.vertex {
                Some(vertex) => {
                    refusal.typed(BlendRefusal::SetbackUncertifiedWithinRails { vertex, reach })
                }
                None => refusal,
            }));
        }
        let why = if let Some(a) = asked {
            format!(
                "Fillet Error: no setback up to twice {} keeps the setback corner's fill no more concave than its faces",
                fmt_g(a.setback)
            )
        } else {
            "Fillet Error: no setbacks within the corner's edges keep its fill no more concave than its faces".to_owned()
        };
        let why_kind = if curved {
            SetbackUncertifiedWhy::ConcaveFill
        } else {
            SetbackUncertifiedWhy::ConvexFill
        };
        return Ok(Err(SetbackRefusal::none_certified(
            why,
            corner.vertex,
            why_kind,
        )));
    }
    // The planar search's (`certified_scale`, #2382, the fork's 20b1c01): the smallest
    // certifying scale on the grid of thousandths whose neighbour below fails, by bisection
    // from 1 (the fill at the setbacks themselves, refused) and 2. Each trial holds every
    // setback at its `most`, so a scale past the rails' reach tries the fill at that reach.
    let hi = if next {
        1001
    } else {
        bisect_thousandths(1000, clear_top, |i| {
            growth.trial(pseudo, corner, solvers, f64::from(i) / 1000.0)
        })?
    };
    let hi = f64::from(hi) / 1000.0;
    let Some(ends) = growth.place(pseudo, corner, solvers, hi)? else {
        return Err(unbuildable(OP_FILL, CornerStep::SetbackGrowthUnplaced));
    };
    // the setbacks the fill needs keep every spring curve on its face, or none is taken
    // (#2343 (d)): the growth finds no smaller one certified, and a spring curve off its face
    // at these is taken to stay off it at every larger one (as the growth takes
    // certification, checked on the cases, not proved)
    let springs = if curved {
        springs_on_faces(
            growth.k,
            growth.target,
            pseudo,
            corner,
            growth.planes,
            growth.tol,
            growth.lift_springs,
        )?
    } else {
        Springs::Clear(FittedSprings::default())
    };
    if matches!(springs, Springs::Leave | Springs::Holds) {
        let (what, why_kind) = if matches!(springs, Springs::Leave) {
            (
                "a spring curve is not shown to stay on its face",
                SetbackUncertifiedWhy::SpringLeaves,
            )
        } else {
            (
                "the corner's piece of a face is not shown to hold no other edge or loop of it",
                SetbackUncertifiedWhy::PieceHoldsEdge,
            )
        };
        return Ok(Err(SetbackRefusal::none_certified(
            format!(
                "Fillet Error: the setback corner's fill stays no more concave than its faces only from {} times its setbacks, where {what}: no setback builds",
                fmt_g(hi)
            ),
            corner.vertex,
            why_kind,
        )));
    }
    if let Some(a) = asked {
        let room = &corner
            .setback
            .as_ref()
            .ok_or_else(|| defect(OP_FILL, WHY_CHECKED))?
            .room;
        // the setback the trial at `hi` placed: held at its `most`, the rails' reach (#13647);
        // grown from the one asked, or from the model's grown one (`SetbackCorner::model_named`)
        let from = growth.base.iter().copied().fold(0.0, smax);
        let grown = growth.most.iter().fold(hi * from, |g, &m| smin(g, m));
        let fits_room = room.iter().all(|&r| grown + a.ease < r);
        let builds = if fits_room { grown } else { 0.0 };
        // between planes the certificate is the G1 fill's convexity (graph_g1); beside a
        // curved face, no more concave than its faces (ruling (a))
        let (stay, why_kind) = if curved {
            (
                "stay no more concave than its faces",
                SetbackTooShortWhy::ConcaveFill,
            )
        } else {
            ("stay convex", SetbackTooShortWhy::ConvexFill)
        };
        let why = if fits_room {
            format!(
                "Fillet Error: a setback of {} is too short for the setback corner's fill to {stay}: a setback of {} builds it",
                fmt_g(a.setback),
                fmt_g(builds)
            )
        } else {
            format!(
                "Fillet Error: a setback of {} is too short for the setback corner's fill to {stay}, and the {} that would be does not fit on its edges",
                fmt_g(a.setback),
                fmt_g(grown)
            )
        };
        // the least setback that builds, or, where that one does not fit, none
        if !fits_room {
            return Ok(Err(SetbackRefusal::none_certified(
                why,
                corner.vertex,
                SetbackUncertifiedWhy::PastRoom,
            )));
        }
        let refusal = SetbackRefusal::no_room(why, Some(builds));
        return Ok(Err(match corner.vertex {
            Some(vertex) => refusal.typed(BlendRefusal::SetbackTooShort {
                vertex,
                least: builds,
                why: why_kind,
            }),
            None => refusal,
        }));
    }
    let fit = match springs {
        Springs::Clear(fit) => fit,
        _ => FittedSprings::default(),
    };
    Ok(Ok((ends, fit)))
}

/// The largest scale of a setback corner's setbacks (`growth`'s base) at which `off` finds
/// nothing wrong, to the corner's tolerance: the growth's bisection on the grid of thousandths
/// ([`bisect_thousandths`]) brackets it between 1 and `least_scale`, the least at which every
/// setback reaches its edge's least, where the rails cross; the last grid cell is then halved
/// until it is shorter than the tolerance along every edge ([`REFINE`] halvings at most). The
/// search assumes that what `off` checks, clear at a scale, stays clear at every smaller one:
/// checked on the cases, not proved. The scale named is always one `off` itself found clear
/// (the bisection's `hi - 1` is an index it was asked about and cleared, or the grid's first;
/// each halving keeps its cleared end), so it is sound even where that assumption fails: it
/// can only be smaller than need be. `None` where none at or above `least_scale` is clear.
fn largest_clear_scale(
    growth: &Growth<'_>,
    least_scale: f64,
    mut off: impl FnMut(f64) -> Result<bool>,
) -> Result<Option<f64>> {
    let longest = growth.base.iter().fold(0.0f64, |m, &s| smax(m, s));
    let lo = (1..1000).find(|&i| f64::from(i) >= 1000.0 * least_scale);
    Ok(match lo {
        Some(lo) if !off(f64::from(lo) / 1000.0)? => {
            // hi - 1: lo, or an index the bisection asked about and found clear
            let hi = bisect_thousandths(lo, 1000, |i| off(f64::from(i) / 1000.0))?;
            let (mut clear, mut out) = (f64::from(hi - 1) / 1000.0, f64::from(hi) / 1000.0);
            for _ in 0..REFINE {
                if (out - clear) * longest <= growth.tol {
                    break;
                }
                let mid = 0.5 * (clear + out);
                if off(mid)? {
                    out = mid;
                } else {
                    clear = mid;
                }
            }
            Some(clear)
        }
        _ => None,
    })
}

/// solidcore#2343 (d): where a spring curve leaves its face at the corner's setbacks, or the
/// corner's piece of a face holds another edge of it ([`springs_on_faces`]: conditions 1 and
/// 2), the refusal naming the largest common scale of them at which neither happens, to the
/// corner's tolerance ([`largest_clear_scale`], each trial placing the setback vertices again
/// as the growth does). One asked for is refused as [`BlendRefusal::SetbackTooLong`] naming
/// that scale times it, [`SetbackTooLongWhy::SpringLeaves`] or
/// [`SetbackTooLongWhy::PieceHoldsEdge`] by which condition the asked setbacks fail; the
/// rule's, naming those setbacks. None at or above the least: no setback builds, refused as
/// [`BlendRefusal::SetbackUncertified`] by the condition the corner's own setbacks fail (at a
/// smaller one it may be the other). A trial whose
/// vertices are not placed counts as failing, which again can only make the scale named
/// smaller; whether the fill certifies there is the fill's to say when that setback is asked.
/// Returns the fitted springs where both checks hold. If the ends cannot make a spring,
/// the fill reports that construction error itself.
#[allow(clippy::too_many_arguments)]
fn springs_refusal<S: SetbackSolvers>(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &mut S,
    planes: &CornerPlanes,
    fills: &[SetBackFill],
    tol: f64,
) -> Result<core::result::Result<FittedSprings, SetbackRefusal>> {
    let at_base = springs_at_setback(k, target, pseudo, corner, planes, tol)?;
    let (why, test, none, none_why, rule) = match at_base {
        Springs::Clear(fit) => return Ok(Ok(fit)),
        Springs::Unmade => return Ok(Ok(FittedSprings::default())),
        Springs::Leave => (
            SPRING_LEAVES,
            SetbackTooLongWhy::SpringLeaves,
            "Fillet Error: no setback at or above where the rails cross keeps the setback corner's spring curves on their faces",
            SetbackUncertifiedWhy::SpringLeaves,
            "the rule's setbacks take a setback corner's spring curve off its face (it comes within the tolerances of another edge of the face, or is not shown not to): setbacks of",
        ),
        Springs::Holds => (
            PIECE_HOLDS,
            SetbackTooLongWhy::PieceHoldsEdge,
            "Fillet Error: no setback at or above where the rails cross keeps the setback corner's spring curves on their faces and takes no other edge or loop of a face",
            SetbackUncertifiedWhy::PieceHoldsEdge,
            "the rule's setbacks take a piece out of a face at the setback corner that holds another edge or loop of the face (or is not shown not to): setbacks of",
        ),
    };
    let checked = || defect(OP_FILL, WHY_CHECKED);
    let vtx = corner.vertex.ok_or_else(checked)?;
    let asked = set_back_fill_of(fills, vtx);
    let sb = corner.setback.as_ref().ok_or_else(checked)?;
    let base = sb.setbacks.clone();
    if sb.least.len() != base.len() {
        return Err(bad_input(OP_FILL, CornerInput::EventMalformed, None));
    }
    let mut least_scale: f64 = 0.0;
    for (&l, &s) in sb.least.iter().zip(&base) {
        least_scale = smax(least_scale, l / s);
    }
    let growth = Growth {
        k,
        target,
        planes,
        tol,
        most: vec![BIG_DOUBLE; base.len()],
        base,
        ordered_planar_g1: false,
        lift_springs: false,
        model_grown: false,
        rail_bound: None,
    };
    let fit = largest_clear_scale(&growth, least_scale, |scale| {
        Ok(match growth.place(pseudo, corner, solvers, scale)? {
            Some(_) => !matches!(
                springs_at_setback(k, target, pseudo, corner, planes, tol)?,
                Springs::Clear(_)
            ),
            None => true,
        })
    })?;
    let Some(fit) = fit else {
        return Ok(Err(SetbackRefusal::none_certified(
            none,
            Some(vtx),
            none_why,
        )));
    };
    if let Some(a) = asked {
        return Ok(Err(setback_too_long(a, vtx, fit * a.setback, why, test)));
    }
    let list: Vec<String> = growth.base.iter().map(|&s| fmt_g(fit * s)).collect();
    Ok(Err(SetbackRefusal::not_built(format!(
        "Fillet Error: {rule} {} keep every spring curve on its face{}",
        list.join(", "),
        if test == SetbackTooLongWhy::PieceHoldsEdge {
            " and take no other edge or loop of a face"
        } else {
            ""
        }
    ))))
}

/// The growth [`build_setback_fill`] runs where its fill at the setbacks themselves is not
/// certified ([`grow_curved`]), from the corner's setbacks, rooms and rails' reach as they
/// stand before any trial moves them, and the search's upper scale. `kind`: whether beside a
/// curved face, the fill's order, whether a planar G1 corner of unequal radii, whether the
/// model named its setback.
#[allow(clippy::too_many_arguments)] // the fill's own inputs
fn setback_growth<'a>(
    k: &'a Kernel,
    target: &'a Brep,
    planes: &'a CornerPlanes,
    corner: &FilletCorner,
    fills: &[SetBackFill],
    (vtx, n): (VertexId, usize),
    rail_reaches: &[f64],
    (curved, order, mixed_planar_g1, model_named): (bool, usize, bool, bool),
) -> Result<(Growth<'a>, f64)> {
    let asked = set_back_fill_of(fills, vtx);
    let tol = corner.approx_tol_3d;
    let sb = corner
        .setback
        .as_ref()
        .ok_or_else(|| defect(OP_FILL, WHY_CHECKED))?;
    if sb.room.len() != n || sb.setbacks.len() != n || rail_reaches.len() != n {
        return Err(bad_input(OP_FILL, CornerInput::EventMalformed, None));
    }
    let base = sb.setbacks.clone();
    let ease = asked.map_or(corner.ease_dist, |a| a.ease);
    // the G2 fill's least certifying setback can be far past the G1's twice
    // convention (the box corner's is about five radii, #13775): its growth
    // is bounded by each edge's room, asked for or not
    let mut most: Vec<f64> = base
        .iter()
        .zip(&sb.room)
        .zip(&planes.edges)
        .map(|((&b, &r), e)| {
            if asked.is_some() {
                BIG_DOUBLE
            } else {
                smax(b, r - 0.25 * e.radius)
            }
        })
        .collect();
    // the largest scale the rooms allow (the growth's search bound)
    let mut room_scale = f64::INFINITY;
    for (&b, &m) in base.iter().zip(&most) {
        if b > 0.0 {
            room_scale = room_scale.min(m / b);
        }
    }
    let hi_scale = if curved || order == 1 {
        2.0
    } else {
        room_scale
    };
    // the rails' reach bounds the growth as the room does (#13647): each edge's
    // certified reach from a far corner that cuts its round's rails, less the ease
    // (the least of them for every edge where the setback is asked for, one setback);
    // `rail_bound` is the least of those that holds a setback below twice it. Never
    // below the setback it grows from: `gather_ends` admits that one up to `tol` past
    // its reach, so the growth's range starts there.
    let mut rail_bound: Option<f64> = None;
    if ease.is_finite() {
        if asked.is_some() {
            // the setback it grows from: the one asked, or the model's grown one
            let from = base.iter().copied().fold(0.0, smax);
            let reach = rail_reaches.iter().copied().fold(BIG_DOUBLE, smin);
            let cap = smax(from, reach - ease);
            if reach < BIG_DOUBLE && cap < hi_scale * from {
                rail_bound = Some(cap);
                most.fill(cap);
            }
        } else {
            for ((m, &b), &reach) in most.iter_mut().zip(&base).zip(rail_reaches) {
                if reach < BIG_DOUBLE {
                    let limit = smax(b, reach - ease);
                    if limit < hi_scale * b && limit <= *m {
                        rail_bound = Some(rail_bound.map_or(limit, |r| smin(r, limit)));
                    }
                    *m = smin(*m, limit);
                }
            }
        }
    }
    let growth = Growth {
        k,
        target,
        planes,
        tol,
        ordered_planar_g1: mixed_planar_g1,
        lift_springs: false,
        model_grown: !curved && order == 1 && (!mixed_planar_g1 || model_named),
        base,
        most,
        rail_bound,
    };
    Ok((growth, hi_scale))
}

/// The growth's first trial (its next thousandth, [`grow_curved`]) placed and judged before
/// the fill at the model's named setbacks is known to be uncertified ([`build_setback_fill`]).
pub struct EarlyGrowth<'a> {
    growth: Growth<'a>,
    hi_scale: f64,
    /// The trial's verdict at 1.001, or its error.
    next: Result<bool>,
}

/// Try a grown fill with the spring check selected by the growth.
#[allow(clippy::too_many_arguments)]
fn grow_and_finish_cylindrical<S: SetbackSolvers>(
    growth: &Growth<'_>,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &mut S,
    asked: Option<SetBackFill>,
    hi_scale: f64,
    order: usize,
) -> Result<core::result::Result<(), SetbackRefusal>> {
    let (ends, springs) =
        match grow_curved(growth, pseudo, corner, solvers, asked, true, hi_scale, None)? {
            Ok(grown) => grown,
            Err(refusal) => return Ok(Err(refusal)),
        };
    finish_cylindrical_fill(
        growth,
        pseudo,
        corner,
        order,
        &ends,
        springs,
        &mut FillStats::default(),
    )
}

fn finish_cylindrical_fill(
    growth: &Growth<'_>,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    order: usize,
    ends: &Ends,
    springs: FittedSprings,
    stats: &mut FillStats,
) -> Result<core::result::Result<(), SetbackRefusal>> {
    let rounds = rounds_of(&ends.0, &ends.1);
    let fill = match fill_hole_with_spring_lifts(
        growth.k,
        &growth.planes.planes,
        &rounds,
        order,
        growth.tol,
        true,
        &springs.lifts,
        stats,
    ) {
        Ok(fill) => fill,
        Err(refusal) => return Ok(Err(fill_refused(&refusal))),
    };
    finish_setback_fill(
        growth.k,
        growth.target,
        pseudo,
        corner,
        growth.planes,
        &rounds,
        springs,
        fill,
        false,
        true,
    )
}

/// Try the original spring, fill, and growth before searching for a lift.
/// Both paths start at the same setbacks and use the same rail bounds.
#[allow(clippy::too_many_arguments)]
fn fill_cylindrical_setback<S: SetbackSolvers>(
    mut growth: Growth<'_>,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &mut S,
    fills: &[SetBackFill],
    hi_scale: f64,
    order: usize,
    ends: &Ends,
) -> Result<core::result::Result<(), SetbackRefusal>> {
    let Growth {
        k,
        target,
        planes,
        tol,
        ..
    } = growth;
    let vertex = corner.vertex.ok_or_else(|| defect(OP_FILL, WHY_CHECKED))?;
    let asked = set_back_fill_of(fills, vertex);
    let original = match springs_on_faces(k, target, pseudo, corner, planes, tol, false)? {
        Springs::Clear(fit) => Some(fit),
        Springs::Unmade => Some(FittedSprings::default()),
        Springs::Leave | Springs::Holds => None,
    };
    let mut restored_ends = None;
    let original_refusal = if let Some(springs) = original {
        let mut stats = FillStats::default();
        let Err(refusal) =
            finish_cylindrical_fill(&growth, pseudo, corner, order, ends, springs, &mut stats)?
        else {
            return Ok(Ok(()));
        };
        if stats.uncertified {
            let Err(refusal) = grow_and_finish_cylindrical(
                &growth, pseudo, corner, solvers, asked, hi_scale, order,
            )?
            else {
                return Ok(Ok(()));
            };
            restored_ends = Some(
                growth
                    .place(pseudo, corner, solvers, 1.0)?
                    .ok_or_else(|| unbuildable(OP_FILL, CornerStep::SetbackGrowthUnplaced))?,
            );
            Some(refusal)
        } else {
            Some(refusal)
        }
    } else {
        None
    };

    let lifted = match springs_refusal(k, target, pseudo, corner, solvers, planes, fills, tol)? {
        Ok(fit) => fit,
        Err(refusal) => return Ok(Err(refusal)),
    };
    growth.lift_springs = !lifted.lifts.is_empty();
    if let Some(refusal) = original_refusal.filter(|_| !growth.lift_springs) {
        return Ok(Err(refusal));
    }
    let mut stats = FillStats::default();
    let ends = restored_ends.as_ref().unwrap_or(ends);
    let result = finish_cylindrical_fill(&growth, pseudo, corner, order, ends, lifted, &mut stats)?;
    if result.is_err() && stats.uncertified {
        return grow_and_finish_cylindrical(
            &growth, pseudo, corner, solvers, asked, hi_scale, order,
        );
    }
    Ok(result)
}

/// `SmBlendCorner::BuildSetBackFill` (the fork's 61547af, 1506e2f): the Setback's fill
/// ([`fill_hole`](crate::blend::blend_setback::fill_hole)), from the blends' surfaces at their end sections, and from it the base
/// points and the spring curves' halves. `Ok(Err(refusal))` where the fill is refused (its
/// reason noted), where the setbacks reach past a far corner's cut on a round's rail
/// ([`past_rails`]), where the setback asked overlaps on an edge
/// ([`overlap_or_past_rails`]), where it stands past a face ([`containment`], certified) farther than the
/// corner's tolerance, or where the rule's setbacks overflowed. Beside a curved face
/// (solidcore#2343, the fork's 37c9e1d) a fill refused as uncertified grows its setbacks
/// with the real rounds (`grow_curved`, placing the setback vertices again through
/// `solvers`), and one not certified on the material's side of its curved faces is refused.
/// `fills`: the executive's set-back fills (`GetSetBackFill`).
///
/// # Errors
///
/// `SM_ERR` where the corner's topology is not the Setback's, a setback vertex is not
/// processed or the fill does not match it; [`SolidError::null_pointer`] where the fork
/// dereferences missing geometry (`NER`); those of the queries.
#[allow(clippy::too_many_lines)] // the fork's one function
pub fn build_setback_fill<S: SetbackSolvers>(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &mut S,
    fills: &[SetBackFill],
) -> Result<core::result::Result<(), SetbackRefusal>> {
    let all = corner
        .all_eus
        .clone()
        .ok_or_else(|| bad_input(OP_FILL, CornerInput::RingNotSet, None))?;
    let missing_setback = || {
        corner_input(OP_FILL, CornerInput::EventNotSet, None)
            .with_status(SM_ERR)
            .into_error()
    };
    let sb = corner.setback.as_ref().ok_or_else(missing_setback)?;
    if sb.overflows {
        return Ok(Err(SetbackRefusal::no_room(
            "Fillet Error: the rounds beside an edge at a setback corner cross past the room on that edge: the blends are larger than their faces allow",
            None,
        )));
    }
    let asked_overlap = sb.asked_overlap;
    let n = all.len();
    if corner.vertices.len() != 3 * n || corner.edges.len() != 3 * n {
        return Err(bad_input(OP_FILL, CornerInput::TopologyMismatch, None));
    }
    let vtx = corner
        .vertex
        .ok_or_else(|| bad_setup(OP_FILL, FilletSetUp::CornerVertex, None))?;
    let tol = corner.approx_tol_3d;
    let (convex, order) = (sb.convex, sb.fill_order);
    let Some((planes, curved)) = corner_faces(k, target, vtx, &all, &*solvers, tol, convex)? else {
        // ClassifySetBack found them
        return Err(bad_input(OP_FILL, CornerInput::FaceNotAsClassified, None));
    };

    // each blend at its end section
    let gathered = gather_ends(k, target, pseudo, corner, &*solvers, &planes.faces, tol)?;
    if let Some(over) = asked_overlap {
        let asked = set_back_fill_of(fills, vtx).ok_or_else(|| defect(OP_FILL, WHY_CHECKED))?;
        return Ok(Err(overlap_or_past_rails(asked, vtx, over, &gathered, tol)));
    }
    let (surfaces, sides, rail_reaches) = match gathered {
        Gathered::Ends(surfaces, sides, reaches) => (surfaces, sides, reaches),
        Gathered::Refused(why) => return Ok(Err(SetbackRefusal::not_built(why))),
        Gathered::Unplaced => {
            return Err(SolidError::blend(
                OP_FILL,
                BlendFailure::EaseNotBuilt(EaseStop::SetbackVertexOffRail),
            ))
        }
        Gathered::PastRails { reach } => {
            return Ok(Err(past_rails(set_back_fill_of(fills, vtx), vtx, reach)))
        }
    };
    // A corner left open is the Setback's hole, not filled (the fork's ef57570). G1: its face
    // curves are the spring curves, in closed form whatever a fill's heights: no fill is made
    // (OpenSetBackSprings). G2: they come from the fill's least-energy interior, no closed
    // form: the order-2 fill is made, its sides taken, and its patches handed to the caller.
    // (classify_setback makes no open corner beside a curved face.)
    let open = set_back_fill_of(fills, vtx).is_some_and(|a| a.open);
    if open && order == 1 {
        return open_setback_springs(pseudo, corner, &planes.planes, &planes.edges);
    }
    if curved && (0..planes.planes.len()).any(|f| uses_cylindrical_chord(&planes, f)) {
        let (growth, hi_scale) = setback_growth(
            k,
            target,
            &planes,
            corner,
            fills,
            (vtx, n),
            &rail_reaches,
            (curved, order, false, false),
        )?;
        return fill_cylindrical_setback(
            growth,
            pseudo,
            corner,
            solvers,
            fills,
            hi_scale,
            order,
            &(surfaces, sides),
        );
    }
    // beside a curved face, the spring curves stay inside their trimmed faces (#2343 (d))
    let mut fitted_springs = if curved {
        match springs_refusal(k, target, pseudo, corner, solvers, &planes, fills, tol)? {
            Ok(fit) => fit,
            Err(refusal) => return Ok(Err(refusal)),
        }
    } else {
        FittedSprings::default()
    };
    let mixed_planar_g1 = order == 1 && !curved && unequal_radii(&planes.edges);
    let (mut surfaces, mut sides) = if mixed_planar_g1 {
        let sb = corner.setback.as_ref().ok_or_else(missing_setback)?;
        order_round_ends(k, target, vtx, &planes, &sb.setbacks, (surfaces, sides))?
    } else {
        (surfaces, sides)
    };
    let mut stats = FillStats::default();
    let model_named = corner.setback.as_ref().and_then(|sb| sb.model_named);
    // a corner left open derives its face curves from the fill without building it, and
    // does not demand its convexity certificate. One the model named a setback for (a G1
    // corner between planes, never open) reads only whether some degree is certified: the
    // probe stops at the first that is (9, tried first) and builds no fill, where the fill
    // would go on to try 4..8 for the least degree; where none is, the probe has tried the
    // same degrees as the fill and refuses as it does.
    let named_fill = |stats: &mut FillStats| {
        fill_hole_probe(
            k,
            &planes.planes,
            &rounds_of(&surfaces, &sides),
            tol,
            &mut Probe {
                fill: true,
                certify_only: true,
                lower_beside: true,
                ..Probe::default()
            },
            stats,
        )
    };
    // the setback the model named, as it stands before any trial of the growth moves it
    let named_dist = corner.set_back_dist;
    // Where that fill is not certified, the growth's first trial is its next thousandth
    // (`grow_curved`). With a second thread, that trial runs beside the fill: its `place`
    // first (it moves the setback vertices through `solvers`, which the fill does not read:
    // the fill reads only the ends gathered above), then its verdict on a worker
    // ([`Kernel::spawn_beside`]) while the fill runs here. Where the fill is uncertified, the
    // growth goes on from the same state and verdict as the trial run after it would leave;
    // where the fill certifies or is refused, the trial is dropped unread and the corner is
    // refused from the setback named before the trial moved it, which ends the session (its
    // pseudo B-rep and solvers unread). One thread or wasm: in turn, as before.
    let mut early = None;
    let first = if model_named.is_some() && !curved && order == 1 && beside_threads(k) {
        match setback_growth(
            k,
            target,
            &planes,
            corner,
            fills,
            (vtx, n),
            &rail_reaches,
            (curved, order, mixed_planar_g1, true),
        ) {
            Ok((growth, hi_scale)) => {
                let (first, next) = match growth.place(pseudo, corner, solvers, 1.001) {
                    Ok(Some(ends)) => {
                        let (faces, theirs) = (planes.planes.clone(), ends.clone());
                        let trial = k.spawn_beside(move |view| {
                            trial_certifies(view, &faces, tol, &theirs, &[])
                        });
                        let first = named_fill(&mut stats);
                        // the trial is read only where the fill is uncertified: else it is
                        // dropped, and stops (the corner is refused, below)
                        let next = if first.is_err() && stats.uncertified {
                            // its thread not started or not finished: the trial here
                            trial.join().unwrap_or_else(|| {
                                trial_certifies(k, &planes.planes, tol, &ends, &[])
                            })
                        } else {
                            Ok(false)
                        };
                        (first, next)
                    }
                    Ok(None) => (named_fill(&mut stats), Ok(false)),
                    Err(e) => (named_fill(&mut stats), Err(e)),
                };
                early = Some(EarlyGrowth {
                    growth,
                    hi_scale,
                    next,
                });
                first
            }
            // the growth set up after the fill refuses the same way, where it is reached
            Err(_) => named_fill(&mut stats),
        }
    } else if model_named.is_some() {
        named_fill(&mut stats)
    } else {
        fill_hole_counted(
            k,
            &planes.planes,
            &rounds_of(&surfaces, &sides),
            order,
            tol,
            !open,
            &mut stats,
        )
    };
    // whether the fill that builds is certified convex
    let mut certified = false;
    // asked too short by the model's certificate, and its fill on the real rounds is
    // certified at the setback the model named: refused naming that one
    if let (Ok(_), Some(asked)) = (&first, model_named) {
        let builds = named_dist;
        let refusal = SetbackRefusal::no_room(
            format!(
                "Fillet Error: a setback of {} is too short for the setback corner's fill to stay convex: a setback of {} builds it",
                fmt_g(asked),
                fmt_g(builds)
            ),
            Some(builds),
        );
        return Ok(Err(refusal.typed(BlendRefusal::SetbackTooShort {
            vertex: vtx,
            least: builds,
            why: SetbackTooShortWhy::ConvexFill,
        })));
    }
    let fill = match first {
        Ok(fill) => {
            certified = true;
            fill
        }
        // an uncertified fill grows its setbacks to the least that certifies, with the
        // real rounds: beside a curved face (its ruling (a) certificate), for the G2
        // planar corner (its convexity certificate, #13775), and for the G1 planar corner
        // whose setbacks were grown before the fill on the model's rounds (certified_scale)
        // where its real rounds' fill is not certified there (the r5 box corner asked
        // 5.935005935, the least the model certifies past its rails' crossing)
        Err(refusal) if !stats.uncertified => return Ok(Err(fill_refused(&refusal))),
        // the G2 planar corner's certificate is a degree preference at the setbacks the
        // rule gave: where no degree certifies, the fill without the certificate builds
        // as it always did (the owner's requirement: a corner the kernel built before
        // stays built; the growth that would change the setbacks is a separate
        // question, #13775)
        Err(_) if !curved && order == 2 => match fill_hole_counted(
            k,
            &planes.planes,
            &rounds_of(&surfaces, &sides),
            order,
            tol,
            false,
            &mut stats,
        ) {
            Ok(fill) => fill,
            Err(_) => {
                return Ok(Err(SetbackRefusal::not_built(
                    "Fillet Error: the setback corner's hole cannot be filled",
                )))
            }
        },
        Err(_) => {
            let asked = set_back_fill_of(fills, vtx);
            let (growth, hi_scale, next_done) = if let Some(early) = early {
                (early.growth, early.hi_scale, Some(early.next))
            } else {
                let (growth, hi_scale) = setback_growth(
                    k,
                    target,
                    &planes,
                    corner,
                    fills,
                    (vtx, n),
                    &rail_reaches,
                    (curved, order, mixed_planar_g1, model_named.is_some()),
                )?;
                (growth, hi_scale, None)
            };
            let ((grown_surfaces, grown_sides), grown_springs) = match grow_curved(
                &growth, pseudo, corner, solvers, asked, curved, hi_scale, next_done,
            )? {
                Ok(grown) => grown,
                Err(refusal) => return Ok(Err(refusal)),
            };
            // Make the grown fill as a corner asked for those setbacks would make it.
            surfaces = grown_surfaces;
            sides = grown_sides;
            fitted_springs = grown_springs;
            match fill_hole_counted(
                k,
                &planes.planes,
                &rounds_of(&surfaces, &sides),
                order,
                tol,
                !open,
                &mut stats,
            ) {
                Ok(fill) => {
                    certified = true;
                    fill
                }
                Err(refusal) => return Ok(Err(fill_refused(&refusal))),
            }
        }
    };
    finish_setback_fill(
        k,
        target,
        pseudo,
        corner,
        &planes,
        &rounds_of(&surfaces, &sides),
        fitted_springs,
        fill,
        open,
        certified,
    )
}

/// `SmBlendCorner::CreateSetBackPatches` (the fork's 61547af): the fill's patches as faces
/// of the fillet B-rep, each bounded by its iso-curves: a setback patch by its end section
/// (`u = 0`), its sides on the faces (`v = 0, 1`) and the two halves of its inner curve
/// (`u = 1`, split at `v = 1/2`, where the spokes meet it); an interior part by its four
/// sides. Each surface joins `corner.surfaces` and its face `corner.surface_faces` (the
/// corner's patch faces for the stitch).
///
/// # Errors
///
/// [`SolidError::null_pointer`] without the fill or the fillet B-rep (`NER`); `SM_ERR`
/// where the fill has not `2 n` patches; those of the curves' and faces' construction.
pub fn create_setback_patches(
    corner: &mut FilletCorner,
    env: &mut CornerPatchEnv<'_, '_>,
) -> Result<()> {
    if corner.setback.as_ref().is_some_and(|sb| sb.open) {
        return Ok(()); // an open G1 corner: its hole is left (OpenSetBackSprings)
    }
    let n = corner
        .all_eus
        .as_ref()
        .ok_or_else(|| bad_input(OP_PATCHES, CornerInput::RingNotSet, None))?
        .len();
    let fill = corner
        .setback
        .as_mut()
        .ok_or_else(|| bad_input(OP_PATCHES, CornerInput::EventNotSet, None))?
        .fill
        .take()
        .ok_or_else(|| bad_input(OP_PATCHES, CornerInput::FacesNotBuilt, None))?;
    if fill.patches.len() != 2 * n {
        return Err(bad_input(OP_PATCHES, CornerInput::EventMalformed, None));
    }
    let definition = corner.setback.as_ref().and_then(|sb| sb.definition.clone());
    let fillet = env
        .fillet
        .as_mut()
        .ok_or_else(|| bad_input(OP_PATCHES, CornerInput::FilletBrepNotGiven, None))?;
    for (p, patch) in fill.patches.into_iter().enumerate() {
        let dom = patch.natural_uv_domain();
        let (u0, u1, v0, v1) = (dom.min().x, dom.max().x, dom.min().y, dom.max().y);
        let vm = 0.5 * (v0 + v1);
        // the loop counterclockwise in (u, v): each side its iso-curve over its natural
        // direction (the constant parameter, its value, the other's interval) and whether
        // the loop runs it backwards
        let mut sides: Vec<(SurfParamType, f64, f64, f64, bool)> =
            vec![(SurfParamType::V, v0, u0, u1, false)];
        if p < n {
            sides.push((SurfParamType::U, u1, v0, vm, false));
            sides.push((SurfParamType::U, u1, vm, v1, false));
        } else {
            sides.push((SurfParamType::U, u1, v0, v1, false));
        }
        sides.push((SurfParamType::V, v1, u0, u1, true));
        sides.push((SurfParamType::U, u0, v0, v1, true));
        let mut curves_3d = Vec::with_capacity(sides.len());
        let mut uv_curves = Vec::with_capacity(sides.len());
        let mut orients = Vec::with_capacity(sides.len());
        for &(iso, at, from, to, back) in &sides {
            let mut sub = Extent2d::new();
            if iso == SurfParamType::V {
                sub.set_min_max(Point2::new(from, at), Point2::new(to, at))?;
            } else {
                sub.set_min_max(Point2::new(at, from), Point2::new(at, to))?;
            }
            let mut curve = patch
                .create_iso_parametric_curve(
                    env.k,
                    iso,
                    at,
                    IsoCurveOptions {
                        domain: Some(sub),
                        uv_iso_curve: false,
                    },
                )?
                .curve;
            one_weight_polynomial(&mut curve)?;
            curves_3d.push(Some(Curve::from(curve)));
            let line = Line::create_line_segment(
                2,
                Point3::new(sub.min().x, sub.min().y, 0.0),
                Point3::new(sub.max().x, sub.max().y, 0.0),
                None,
            )?;
            uv_curves.push(Curve::from(line));
            orients.push(if back {
                OrientType::Opposite
            } else {
                OrientType::Same
            });
        }
        let input = FaceCurvesInput {
            loops: vec![curves_3d.len()],
            curves_3d: Some(curves_3d),
            uv_curves: Some(uv_curves),
            orientations: orients,
            loop_points: Vec::new(),
        };
        let mut surface = Surface::from(patch);
        if let Some(d) = &definition {
            surface.set_corner_definition(CornerDefinition::setback(Arc::clone(d), p)?);
        }
        let region = fillet.brep.infinite_region();
        let key_of = fillet.notify.key_of;
        let face_ref = |f| key_of(EntityRef::Face(f));
        let made = make_face_with_curves(
            env.k,
            fillet.brep,
            region,
            input,
            surface.clone(),
            &dom,
            OrientType::Same,
            None,
            &face_ref,
            &mut fillet.notify,
        )?;
        let face = made.face.ok_or_else(|| {
            missing_defect(
                OP_PATCHES,
                "making a setback patch's face returned no face, though the face construction succeeded",
            )
        })?;
        // the corner's patch faces (SmFilletCorner::GetPatchFaces, the stitch)
        corner.surfaces.push(surface);
        corner.surface_faces.push(face);
    }
    Ok(())
}
