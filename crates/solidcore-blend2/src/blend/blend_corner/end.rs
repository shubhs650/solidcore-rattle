// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::end` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::blend_corner::end::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use super::{
    bad_input, bad_input_with, bad_setup, edge_use_without_edge, edge_use_without_face,
    edge_without_curve, face_without_surface, missing_defect, solver_input, unbuildable,
    unbuildable_with,
};
use crate::blend::fillet_cliff_overflow::distance_to_surface;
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
use crate::blend::fillet_solver::p1::OffsetSurfaceSlot;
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

/// The fork's comment of a rail rolling over its face's tangent edge into an End at a
/// smooth vertex (`CalcEndCapEdges`).
pub const ROLLS_INTO_SMOOTH_END: &str = "Fillet Error: the round's contact line rolls over its face's tangent edge where the round ends at a smooth vertex (a rail rolling over into an end is not built): no radius builds it";

/// Not the fork's (tangency-labs/solidcore#2864): the comment of a round whose edge runs on
/// across a seam's vertex into the rest of the same curve, not blended.
pub const RUNS_ON_ACROSS_SEAM: &str = "Fillet Error: the round's edge runs on across a seam's vertex into the rest of the same curve between the same two faces, which is not blended, and a round does not end at a seam: blend that edge with it";

/// Not the fork's (#3465): the comment of an End on its end face whose end rib fails where a
/// rail runs past its side edge onto the face the end face runs on into tangentially.
pub const END_RUNS_ON_PAST_END_FACE: &str = "Fillet Error: the blend's contact line runs past the end of its end face's edge, where the end face runs on smoothly into the next face, and an end across both faces is not built yet";

/// The fork's comment of an End at a smooth vertex whose cap face fails
/// (`CreateEndPatchOfEnd`).
pub const SMOOTH_END_CAP_FAILED: &str =
    "Fillet Corner Error: the cap of a round ending at a smooth vertex";

/// What [`calc_end_edge_geom`] made of an End's edges.
#[derive(Debug, Clone, PartialEq)]
pub enum EndEdges {
    /// The End's edges are built (or left open, noted), for `CalcCornerEdgeGeom`.
    Built,
    /// Not the fork's: the end rib was deleted where the end face runs on tangentially past
    /// the side edge's far end; the executive does a global merge (as WR-303's end rib).
    GlobalMerge,
    /// The End is refused.
    Refused(EndRefusal),
}

impl EndEdges {
    /// [`EndEdges::Refused`] for a refusal, else [`EndEdges::Built`].
    #[must_use]
    pub fn of(refusal: Option<EndRefusal>) -> Self {
        refusal.map_or(Self::Built, Self::Refused)
    }
}

/// The rail's face F: the fillet's face (of `fil_faces`) that the side edge (of
/// `side_faces`) bounds.
pub fn rail_face(fil_faces: [FaceId; 2], side_faces: [FaceId; 2]) -> FaceId {
    if side_faces.contains(&fil_faces[0]) {
        fil_faces[0]
    } else {
        fil_faces[1]
    }
}

/// An End's refusal: the fork's `NoteError(SM_FILERR_NO_ROOM, comment)` and
/// `NoteFitRadius(fit, edge)` before its `SM_ERR`.
#[derive(Debug, Clone, PartialEq)]
pub struct EndRefusal {
    /// The reason noted.
    pub comment: String,
    /// The largest radius that builds (0: none).
    pub fit: f64,
    /// The blended edge the fit names.
    pub edge: Option<EdgeId>,
    /// The typed reason, where the refusal has one the executive notes with it (not the
    /// fork's): an application reads it to answer the refusal.
    pub reason: Option<crate::blend::fillet_executive::NoRoomReason>,
}

/// The fillet vertex `fv`, classified to an edge use, names no edge use:
/// [`FilletSetUp::PointClassEdgeUse`] at `fv`.
pub fn not_on_side_edge_use(fv: VertexId) -> SolidError {
    bad_setup(
        OP,
        FilletSetUp::PointClassEdgeUse,
        Some(EntityRef::Vertex(fv)),
    )
}

/// The caller's side edge `side_edge` has no vertex at its far end from the corner's vertex:
/// [`CornerInput::EdgeWithoutVertex`] at the edge.
pub fn edge_without_vertex(side_edge: EdgeId) -> SolidError {
    bad_input(
        OP,
        CornerInput::EdgeWithoutVertex,
        Some(EntityRef::Edge(side_edge)),
    )
}

/// The two vertices of the pseudo-B-rep's fillet edge `fe`; [`FilletSetUp::EdgeVertices`]
/// at `fe` without them.
pub fn edge_ends(pseudo: &FilletBrep, fe: EdgeId) -> Result<(VertexId, VertexId)> {
    let no_ends = || bad_setup(OP, FilletSetUp::EdgeVertices, Some(EntityRef::Edge(fe)));
    let start = edge::vertex(pseudo.brep(), fe)?.ok_or_else(no_ends)?;
    let end = edge::other_vertex(pseudo.brep(), fe, Some(start))?.ok_or_else(no_ends)?;
    Ok((start, end))
}

/// The solver of the pseudo-B-rep's rib `rib`: of its primary edge use's fillet geometry
/// ([`FilletSetUp::PrimaryEdgeUse`], [`CornerInput::EdgeUseWithoutFilletGeometry`],
/// [`SolverFailure::FilletGeomWithoutSolver`] where a link is not there).
pub fn rib_solver(pseudo: &FilletBrep, rib: EdgeId) -> Result<FilletSolverId> {
    let eu = eu1::primary_edgeuse(pseudo.brep(), rib)?
        .ok_or_else(|| bad_setup(OP, FilletSetUp::PrimaryEdgeUse, Some(EntityRef::Edge(rib))))?;
    let geom = pseudo.fillet_edgeuse(eu)?.fillet_geom().ok_or_else(|| {
        bad_input(
            OP,
            CornerInput::EdgeUseWithoutFilletGeometry,
            Some(EntityRef::Edgeuse(eu)),
        )
    })?;
    pseudo.geom(geom)?.fillet_solver().ok_or_else(|| {
        solver_input(
            OP,
            SolverFailure::FilletGeomWithoutSolver { fillet_geom: geom },
            None,
        )
    })
}

/// The original face of the pseudo-B-rep's fillet edge `fe`; [`FilletSetUp::OriginalFace`]
/// at `fe` without one.
pub fn original_face(pseudo: &FilletBrep, fe: EdgeId) -> Result<FaceId> {
    pseudo
        .fillet_edge(fe)?
        .original_face()
        .ok_or_else(|| bad_setup(OP, FilletSetUp::OriginalFace, Some(EntityRef::Edge(fe))))
}

/// The fork's `SmBlendCorner::EndAtSmoothVertex` (41a39ec): whether the blended edge (of
/// `fil_eu`) runs on at `vertex`, tangentially, into an edge of its convexity that is
/// not blended ([`continuing_edges`], the first one found). `all_eus` are the edge uses
/// round the vertex.
///
/// # Errors
/// Those of [`continuing_edges`].
pub fn end_at_smooth_vertex(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    fil_eu: EdgeuseId,
    all_eus: &[EdgeuseId],
    tan_tol_deg: f64,
    earlier_pass_faces: &[FaceId],
) -> Result<bool> {
    let found = continuing_edges_inner(
        k,
        target,
        vertex,
        fil_eu,
        all_eus,
        tan_tol_deg,
        earlier_pass_faces,
        true,
        true,
        true,
    )?;
    Ok(
        !found.is_empty()
            && !blend_face_closes_at(k, target, vertex, fil_eu, all_eus, tan_tol_deg)?,
    )
}

/// Not the fork's: whether a face C of the blended edge (of `fil_eu`) closes to a point at
/// `vertex` before an end face E: another of C's edges, sharp and of the blend's
/// convexity, leaves `vertex` along the blended edge, within `tan_tol_deg`, and its face
/// beyond, E, meets the blend's other face along an edge at `vertex` too (a chamfer
/// narrowing to nothing where its top edge runs tangent into a cone's circle, E the cone).
/// No rail on C reaches the plane through `vertex` square to the edge, whatever the radius:
/// it crosses onto E first, and the End is on E. Without such an E (a ball's rim that
/// touches the face beyond at a point, #2175) the End stays at the smooth vertex.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` for an edge use without face, radial or edge; those of the tangency
/// and convexity tests.
pub fn blend_face_closes_at(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    fil_eu: EdgeuseId,
    all_eus: &[EdgeuseId],
    tan_tol_deg: f64,
) -> Result<bool> {
    let fil_edge = edge_of(target, fil_eu)?;
    let fil_faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
    let Some(along) = leaving_vertex(k, target, fil_edge, vertex)? else {
        return Ok(false);
    };
    let cos_tol = det::cos(tan_tol_deg * (PI / 180.0));
    for &eu in all_eus {
        let other = edge_of(target, eu)?;
        if other == fil_edge
            || edge::start_vertex(target, other)? == edge::end_vertex(target, other)?
        {
            continue;
        }
        // C, the face that closes, and E, the face beyond the edge
        let [f0, f1] = [face_of(target, eu)?, radial_face(target, eu)?];
        let (closing, beyond) = match (fil_faces.contains(&f0), fil_faces.contains(&f1)) {
            (true, false) => (f0, f1),
            (false, true) => (f1, f0),
            _ => continue,
        };
        let Some(leave) = leaving_vertex(k, target, other, vertex)? else {
            continue;
        };
        if leave.dot(along) <= cos_tol
            || check_tangential_edgeuse_at_vertex(k, target, eu, vertex, tan_tol_deg)?
            || !same_convexity_edges_round_vertex(k, target, fil_eu, other)?
        {
            continue;
        }
        // E is the End's end face: it meets the blend's other face at the vertex too
        let open = if fil_faces[0] == closing {
            fil_faces[1]
        } else {
            fil_faces[0]
        };
        for &side in all_eus {
            let side_faces = [face_of(target, side)?, radial_face(target, side)?];
            if side_faces.contains(&open) && side_faces.contains(&beyond) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Classification of a 1-blend End corner by [`end_at_knife_overhang`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KnifeOverhang {
    /// The corner is a knife overhang with no transverse end face and its adjacent folded-back
    /// face clears the blend: close it with a planar cap at `vertex` ([`super::BlendEnd::Capped`]).
    Capped,
    /// Measured geometry shows this is not a knife-overhang End (for example, an open sheet
    /// with no material region, a transverse end face such as a square or bevelled edge, or a
    /// folded-back face on the blend's own side).
    NotApplicable,
    /// A candidate matched the topological checks, but a surface binormal or directional
    /// curvature evaluation failed so clearance could not be proved; kept distinct from
    /// [`Self::NotApplicable`] so callers decide explicitly whether to fall back.
    Unmeasurable,
}

/// Whether a 1-blend End at `vertex` has no transverse end face because the blended edge
/// `fil_eu` continues tangentially along one of its faces into an edge of the opposite
/// convexity while its other side edge at `vertex` is a knife edge whose adjacent face folds
/// back away from the blend (for example, a tab overhanging a rounded edge, #29842).
///
/// Design basis (planar end-cap termination following Vida, Martin & Varady 1994, "A survey of
/// blending methods that use parametric surfaces", CAD 26(5), and `MakeEndAtSmoothVertex` for
/// corners lacking a transverse end face): when `fil_eu` continues collinearly into an
/// opposite-convexity edge on `f_cont`, the face across `cont_eu` is tangent to `fil_eu` at
/// `vertex`, and when `knife_eu` on `f_knife` is a 0-degree knife edge (antiparallel face
/// normals `n_knife · n_across ≈ -1`), the face `f_across` is also tangent to `f_knife` at
/// `vertex`. Neither non-blend face rises across the blend's rail above `f_knife`, so an End on
/// an extended end face cannot intersect that rail. Comparing second-order normal curvatures
/// along the faces' inward binormals (`delta = κ_across - κ_knife`, both projected onto
/// `f_knife`'s inward material normal `n_knife`) proves which side of `f_knife` `f_across`
/// separates toward: `delta < 0` is a 0-degree air wedge (cleared by a convex blend that
/// removes material on `+n_knife`), and `delta > 0` is a 0-degree solid wedge (cleared by a
/// concave blend that adds material on `-n_knife`). In either cleared case, a planar cap
/// through `vertex` ([`super::BlendEnd::Capped`]) closes the blend cleanly along `knife_eu`.
///
/// # Errors
/// `SM_ERR_NULL_POINTER` for missing edge/face topology; cancellations, fuel exhaustion and
/// `Unported` errors propagate. Non-fatal evaluation failures during the curvature probe return
/// `Ok(KnifeOverhang::Unmeasurable)` rather than collapsing into `NotApplicable`.
#[allow(clippy::too_many_lines)]
pub fn end_at_knife_overhang(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    fil_eu: EdgeuseId,
    all_eus: &[EdgeuseId],
    tan_tol_deg: f64,
    earlier_pass_faces: &[FaceId],
) -> Result<KnifeOverhang> {
    use crate::topology::edgeuse::p3 as eu3;

    let total = all_eus.len();
    if total < 3 {
        return Ok(KnifeOverhang::NotApplicable);
    }
    let Some(idx) = all_eus.iter().position(|&eu| eu == fil_eu) else {
        return Ok(KnifeOverhang::NotApplicable);
    };
    let prev_idx = if idx == 0 { total - 1 } else { idx - 1 };
    let next_idx = if idx + 1 == total { 0 } else { idx + 1 };
    let (Some(&prev_eu), Some(&next_eu)) = (all_eus.get(prev_idx), all_eus.get(next_idx)) else {
        return Ok(KnifeOverhang::NotApplicable);
    };
    let sides = [prev_eu, next_eu];
    if sides[0] == sides[1] {
        return Ok(KnifeOverhang::NotApplicable);
    }
    let fil_edge = edge_of(target, fil_eu)?;
    if edge::is_closed(target, fil_edge)? || !edge::is_manifold(target, fil_edge)? {
        return Ok(KnifeOverhang::NotApplicable);
    }
    // Open sheets have no non-void material region; only solid edges can bound a material/air
    // knife wedge.
    let mut fil_has_material = false;
    for eu in edge::edgeuses(target, fil_edge, None, None)? {
        if let Some(shell) = eu1::shell(target, eu)? {
            if let Some(region) = eu1::shell_region(target, shell)? {
                if target.region(region)?.is_void() == 0 {
                    fil_has_material = true;
                    break;
                }
            }
        }
    }
    if !fil_has_material {
        return Ok(KnifeOverhang::NotApplicable);
    }
    let tan_tol_rad = tan_tol_deg * (PI / 180.0);
    if crate::blend::fillet_solver::p5::is_knife_edge(k, target, fil_edge, tan_tol_rad)? {
        return Ok(KnifeOverhang::NotApplicable);
    }
    let Some(leave_fil) = leaving_vertex(k, target, fil_edge, vertex)? else {
        return Ok(KnifeOverhang::NotApplicable);
    };
    let fil_faces = [face_of(target, fil_eu)?, radial_face(target, fil_eu)?];
    let cos_tol = det::cos(tan_tol_rad);
    let mut unmeasurable = false;

    for (cont_eu, knife_eu) in [(sides[0], sides[1]), (sides[1], sides[0])] {
        let cont_edge = edge_of(target, cont_eu)?;
        let knife_edge = edge_of(target, knife_eu)?;
        if cont_edge == fil_edge
            || knife_edge == fil_edge
            || cont_edge == knife_edge
            || edge::is_closed(target, cont_edge)?
            || edge::is_closed(target, knife_edge)?
            || !edge::is_manifold(target, cont_edge)?
            || !edge::is_manifold(target, knife_edge)?
        {
            continue;
        }
        let cont_faces = [face_of(target, cont_eu)?, radial_face(target, cont_eu)?];
        let knife_faces = [face_of(target, knife_eu)?, radial_face(target, knife_eu)?];
        if cont_faces.iter().any(|f| earlier_pass_faces.contains(f))
            || knife_faces.iter().any(|f| earlier_pass_faces.contains(f))
        {
            continue;
        }
        // `cont_eu` and `knife_eu` must lie on the two distinct faces of `fil_eu`.
        let Some(&f_cont) = fil_faces.iter().find(|f| cont_faces.contains(f)) else {
            continue;
        };
        let Some(&f_knife) = fil_faces
            .iter()
            .find(|&&f| f != f_cont && knife_faces.contains(&f))
        else {
            continue;
        };
        // Continuing edge: sharp, collinearly opposite to `fil_eu`, opposite convexity.
        if check_tangential_edgeuse_at_vertex(k, target, cont_eu, vertex, tan_tol_deg)? {
            continue;
        }
        let Some(leave_cont) = leaving_vertex(k, target, cont_edge, vertex)? else {
            continue;
        };
        if leave_fil.dot(leave_cont) >= -cos_tol {
            continue;
        }
        if same_convexity_edges_round_vertex(k, target, fil_eu, cont_edge)? {
            continue;
        }
        // Knife edge: leaves across `fil_eu` (not a collinear cusp), and its two faces have
        // antiparallel normals at `vertex`.
        let Some(leave_knife) = leaving_vertex(k, target, knife_edge, vertex)? else {
            continue;
        };
        if leave_fil.dot(leave_knife).abs() >= cos_tol {
            continue;
        }
        // Find the material-side edge use of `knife_edge` on `f_knife` so its face normal
        // points into the solid.
        let mut mat_knife_eu = None;
        for eu in edge::edgeuses(target, knife_edge, None, None)? {
            if eu1::face(target, eu)? != Some(f_knife) {
                continue;
            }
            let Some(shell) = eu1::shell(target, eu)? else {
                continue;
            };
            let Some(region) = eu1::shell_region(target, shell)? else {
                continue;
            };
            if target.region(region)?.is_void() == 0 {
                mat_knife_eu = Some(eu);
                break;
            }
        }
        let Some(eu_knife) = mat_knife_eu else {
            continue;
        };
        let eu_across = radial_of(target, eu_knife)?;
        let ivl = edge::interval(target, knife_edge)?;
        let t = if edge::start_vertex(target, knife_edge)? == Some(vertex) {
            ivl.min()
        } else if edge::end_vertex(target, knife_edge)? == Some(vertex) {
            ivl.max()
        } else {
            continue;
        };
        let opts = eu3::BinormalOptions {
            want_uv_vector: true,
        };
        let ev_knife = match eu3::evaluate_binormal_uv(k, target, eu_knife, t, false, &opts) {
            Ok(ev) => ev,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {
                unmeasurable = true;
                continue;
            }
        };
        let ev_across = match eu3::evaluate_binormal_uv(k, target, eu_across, t, false, &opts) {
            Ok(ev) => ev,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {
                unmeasurable = true;
                continue;
            }
        };
        let n_knife = ev_knife.eval.face_normal;
        let n_across = ev_across.eval.face_normal;
        if !(n_knife.dot(n_across) < 0.0 && n_knife.is_parallel_to(n_across, tan_tol_deg)) {
            continue;
        }
        // Check which side of `f_knife` the adjacent face curves toward: for a convex blend
        // (removing solid on the `+n_knife` side), `f_across` must fold away into air
        // (`delta < 0` in `n_knife`); for a concave blend (adding material on the `-n_knife`
        // side), `f_across` must fold into solid (`delta > 0`).
        let (Some(uv_dir_k), Some(uv_dir_a)) = (ev_knife.uv_vector, ev_across.uv_vector) else {
            unmeasurable = true;
            continue;
        };
        let f_across = face_of(target, eu_across)?;
        let (Some(s_knife), Some(s_across)) = (
            target.face(f_knife)?.surface.as_ref(),
            target.face(f_across)?.surface.as_ref(),
        ) else {
            unmeasurable = true;
            continue;
        };
        let dk =
            match s_knife.evaluate_directional_derivs(k, ev_knife.eval.uv, uv_dir_k, 2, true, true)
            {
                Ok(d) => d,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => {
                    unmeasurable = true;
                    continue;
                }
            };
        let da = match s_across.evaluate_directional_derivs(
            k,
            ev_across.eval.uv,
            uv_dir_a,
            2,
            true,
            true,
        ) {
            Ok(d) => d,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {
                unmeasurable = true;
                continue;
            }
        };
        let (Some(dk1), Some(dk2), Some(da1), Some(da2)) =
            (dk.get(1), dk.get(2), da.get(1), da.get(2))
        else {
            unmeasurable = true;
            continue;
        };
        let (sk, sa) = (dk1.dot(*dk1), da1.dot(*da1));
        if sk < EFF_ZERO || sa < EFF_ZERO {
            unmeasurable = true;
            continue;
        }
        let fillet_concave = is_concave_edge(k, target, fil_edge)?;
        let kappa_knife = n_knife.dot(*dk2) / sk;
        let kappa_across = n_knife.dot(*da2) / sa;
        let delta = kappa_across - kappa_knife;
        let tol_kappa = EFF_ZERO * (1.0 + kappa_knife.abs() + kappa_across.abs());
        let clears_blend = if fillet_concave {
            delta > tol_kappa
        } else {
            delta < -tol_kappa
        };
        if clears_blend {
            return Ok(KnifeOverhang::Capped);
        }
    }
    Ok(if unmeasurable {
        KnifeOverhang::Unmeasurable
    } else {
        KnifeOverhang::NotApplicable
    })
}

/// Samples along a side edge whose far end lies back on G (`other_face`) when
/// [`max_ball_over_side_edge`] searches for the largest ball touching F on that edge and G.
pub const SIDE_EDGE_BALL_SAMPLES: u32 = 48;

/// Not the fork's (#15767): an unproven roll-over test as main's path. Each of
/// [`rail_rolls_on_past_side_edge`] and [`end_section_rolls_over`] gates a branch main did
/// not have, taken in place of main's refusal of an End whose rail runs past its side edge;
/// a failure inside the test proves no roll-over, so it is `false` and the End is refused as
/// on main, not ended in a bare error main never reached. Errors that
/// `SolidError::is_unported_or_cancelled` passes on still propagate.
///
/// # Errors
/// `r`'s error where `SolidError::is_unported_or_cancelled` passes it on.
pub fn proven_or_main(r: Result<bool>) -> Result<bool> {
    match r {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
        ok => ok,
    }
}

/// The unit tangent of `e` at its end `v`, pointing away from `v`; `None` where it cannot be
/// evaluated or vanishes.
///
/// # Errors
/// Those of the vertex lookup.
pub fn leaving_vertex(k: &Kernel, target: &Brep, e: EdgeId, v: VertexId) -> Result<Option<Vec3>> {
    let at_start = edge::start_vertex(target, e)? == Some(v);
    let Ok(tangent) = edge::end_tangent(k, target, e, at_start) else {
        return Ok(None);
    };
    let Ok(tangent) = tangent.unitize() else {
        return Ok(None);
    };
    Ok(Some(if at_start { tangent } else { -tangent }))
}

/// The fork's `SmBlendCorner::DescribeEndPastSideEdge` (41a39ec): the reason of a refusal
/// of an End whose rail runs past its side edge's far end, naming `fit`.
#[must_use]
pub fn describe_end_past_side_edge(fit: f64) -> String {
    format!(
        "Fillet Error: the round's contact line runs past the end of its side edge at the corner (onto the faces beyond): a radius below {} fits",
        c_general(fit, 0, 6)
    )
}

/// The most steps [`side_edge_chain_to`] walks and the most edges a rail's end is looked
/// for along (the fork's `SideEdgeChainTo` and `CalcEdgeOnEdge` bound, 64).
pub const SIDE_EDGE_CHAIN_STEPS: usize = 64;

/// The fork's `sm_SideEdgeuseAcrossSeamVertex` (`SmBlendCorner.cpp`, 63c7962): the side
/// edge of `eu` (on the rail's face F, its radial on the end face G) continued across its
/// end `at`, where it is split only by a seam: when `at`'s only other edges are N, which
/// continues the side edge G1 at `at` (within `ang_tol_deg`) between the same two faces,
/// and a seam of F or G (both its sides on that one face), N's edge use on `eu`'s faceuse.
/// `None` otherwise, and for a closed side edge or an `at` that is not its end.
///
/// # Errors
/// Those of the topology walks, the seam test and the tangent test.
pub fn side_edgeuse_across_seam_vertex(
    k: &Kernel,
    target: &mut Brep,
    eu: EdgeuseId,
    at: VertexId,
    ang_tol_deg: f64,
) -> Result<Option<EdgeuseId>> {
    let Some(radial) = eu1::radial(target, eu)? else {
        return Ok(None);
    };
    let Some(e) = eu1::edge(target, eu)? else {
        return Ok(None);
    };
    if edge::is_closed(target, e)?
        || (edge::start_vertex(target, e)? != Some(at) && edge::end_vertex(target, e)? != Some(at))
    {
        return Ok(None);
    }
    let (Some(f), Some(g)) = (eu1::face(target, eu)?, eu1::face(target, radial)?) else {
        return Ok(None);
    };
    if f == g {
        return Ok(None);
    }
    let edges = vertex::edges(target, at, None)?;
    if edges.len() != 3 {
        return Ok(None);
    }
    let mut next_edge = None;
    let mut seam = None;
    for &x in &edges {
        if x == e {
            continue;
        }
        let faces = edge::faces(target, x, None)?;
        let mut one_face = faces.first().is_some_and(|&f0| f0 == f || f0 == g);
        for &fk in faces.iter().skip(1) {
            one_face = one_face && Some(&fk) == faces.first();
        }
        if one_face && edge::is_seam(k, target, x)? {
            seam = Some(x);
        } else {
            next_edge = Some(x);
        }
    }
    let (Some(n), Some(_)) = (next_edge, seam) else {
        return Ok(None);
    };
    if edge::is_closed(target, n)? {
        return Ok(None);
    }
    let Ok(uses) = edge::edgeuses(target, n, None, None) else {
        return Ok(None);
    };
    let faceuse = eu1::faceuse(target, eu)?;
    let mut next = None;
    for &x in &uses {
        if next.is_some() {
            break;
        }
        if eu1::faceuse(target, x)? == faceuse {
            if let Some(r) = eu1::radial(target, x)? {
                if eu1::face(target, r)? == Some(g) {
                    next = Some(x);
                }
            }
        }
    }
    let Some(next) = next else {
        return Ok(None);
    };
    let (g1, _) = crate::blend::fillet_corner::p1::test_g1_continuity(
        k,
        target,
        Some(at),
        Some(e),
        Some(n),
        ang_tol_deg,
    )?;
    Ok(g1.then_some(next))
}

/// Not the fork's (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): the side edge of `eu` continued across
/// its end `at` where a smooth (tangent) edge T leaves it:
/// - At a 3-edge vertex: `eu`'s edge E lies between a face F and the end face P, T between F and
///   a face X it meets tangentially, and the third edge N at `at` between X and P. Returns N's
///   edge use on P (the face E and N share, so its radial is on X).
/// - At a 4-edge grid vertex (when `rolled` is `Some(X0)`): E lies between F0 and F1, smooth
///   tangent edges T0 (F0/X0) and T1 (F1/X1) leave `at`, and the fourth edge N lies between X0
///   and X1 (as where two adjacent chain rounds both roll over narrow strips onto adjacent
///   smooth faces). Returns N's edge use on X1 (so its radial is on X0 = `rolled`).
///
/// A rail rolled over T onto X the whole length ends on N, not on F's side edge, as a rail
/// continues across a seam's vertex ([`side_edgeuse_across_seam_vertex`]). Given `rolled`, X must
/// be that face. `None` otherwise, and for a closed edge or an `at` that is not E's end.
///
/// # Errors
/// Those of the topology walks and the tangency test.
pub fn side_edgeuse_across_rolled_edge(
    k: &Kernel,
    target: &mut Brep,
    eu: EdgeuseId,
    at: VertexId,
    rolled: Option<FaceId>,
    tangency_tol_rad: f64,
) -> Result<Option<EdgeuseId>> {
    let Some(e) = eu1::edge(target, eu)? else {
        return Ok(None);
    };
    if edge::is_closed(target, e)?
        || (edge::start_vertex(target, e)? != Some(at) && edge::end_vertex(target, e)? != Some(at))
    {
        return Ok(None);
    }
    let e_faces = edge::faces(target, e, None)?;
    let edges = vertex::edges(target, at, None)?;
    if e_faces.len() != 2 {
        return Ok(None);
    }
    let others: Vec<EdgeId> = edges.iter().copied().filter(|&x| x != e).collect();
    if edges.len() == 3 {
        // the vertex's three edges hold E, so two others are left unless the body's vertex
        // does not list E among its edges
        let &[a, b] = others.as_slice() else {
            return Err(bad_input_with(
                OP,
                CornerInput::TopologyMismatch,
                Some(EntityRef::Vertex(at)),
                SM_ERR_NULL_POINTER,
            ));
        };
        for (t, n) in [(a, b), (b, a)] {
            let t_faces = edge::faces(target, t, None)?;
            let n_faces = edge::faces(target, n, None)?;
            // T: F (a face of E) and X; N: X and P (E's other face)
            let Some(&f) = t_faces.iter().find(|f| e_faces.contains(f)) else {
                continue;
            };
            let Some(&x) = t_faces.iter().find(|&&g| g != f) else {
                continue;
            };
            let Some(&p) = e_faces.iter().find(|&&g| g != f) else {
                continue;
            };
            if !n_faces.contains(&x)
                || !n_faces.contains(&p)
                || x == p
                || rolled.is_some_and(|r| r != x)
                || edge::is_closed(target, n)?
            {
                continue;
            }
            let (tangent, _) = crate::blend::fillet_solver::p1::test_manifold_tangent_rollover(
                k,
                target,
                t,
                tangency_tol_rad,
            )?;
            if !tangent {
                continue;
            }
            for y in edge::edgeuses(target, n, None, None)? {
                if eu1::face(target, y)? == Some(p) {
                    return Ok(Some(y));
                }
            }
        }
        return Ok(None);
    }
    let Some(rolled_face) = rolled else {
        return Ok(None);
    };
    if edges.len() != 4 {
        return Ok(None);
    }
    let &[a, b, c] = others.as_slice() else {
        return Err(bad_input_with(
            OP,
            CornerInput::TopologyMismatch,
            Some(EntityRef::Vertex(at)),
            SM_ERR_NULL_POINTER,
        ));
    };
    let &[f_a, f_b] = e_faces.as_slice() else {
        return Ok(None);
    };
    // Four-edge grid vertex: E (F0/F1), smooth T0 (F0/X0) and T1 (F1/X1), continuation N (X0/X1)
    // with X0 == rolled_face. Return N's edgeuse on X1 so its radial lies on rolled_face.
    let triples = [
        (a, b, c),
        (b, a, c),
        (a, c, b),
        (c, a, b),
        (b, c, a),
        (c, b, a),
    ];
    for (t0, t1, n) in triples {
        if edge::is_closed(target, n)? {
            continue;
        }
        let n_faces = edge::faces(target, n, None)?;
        if n_faces.len() != 2 || !n_faces.contains(&rolled_face) {
            continue;
        }
        let Some(&x1) = n_faces.iter().find(|&&g| g != rolled_face) else {
            continue;
        };
        if x1 == f_a || x1 == f_b || rolled_face == f_a || rolled_face == f_b {
            continue;
        }
        let t0_faces = edge::faces(target, t0, None)?;
        let t1_faces = edge::faces(target, t1, None)?;
        let matches_sides = [(f_a, f_b), (f_b, f_a)].iter().any(|&(f0, f1)| {
            t0_faces.len() == 2
                && t1_faces.len() == 2
                && t0_faces.contains(&f0)
                && t0_faces.contains(&rolled_face)
                && t1_faces.contains(&f1)
                && t1_faces.contains(&x1)
        });
        if !matches_sides {
            continue;
        }
        let (tan0, _) = crate::blend::fillet_solver::p1::test_manifold_tangent_rollover(
            k,
            target,
            t0,
            tangency_tol_rad,
        )?;
        if !tan0 {
            continue;
        }
        let (tan1, _) = crate::blend::fillet_solver::p1::test_manifold_tangent_rollover(
            k,
            target,
            t1,
            tangency_tol_rad,
        )?;
        if !tan1 {
            continue;
        }
        for y in edge::edgeuses(target, n, None, None)? {
            if eu1::face(target, y)? == Some(x1) {
                return Ok(Some(y));
            }
        }
    }
    Ok(None)
}

/// Not the fork's (#23834): the side edge of `eu` continued across its end `at` where the end
/// face runs on tangentially past it ([`end_face_runs_on_past_side_edge`]'s vertex): `eu`'s
/// edge E lies between the rail's face F (`eu`'s face) and the end face G, the edge N at `at`
/// between F and a face H, and the third edge between G and H, whose faces meet tangentially at
/// `at`. G and H are one smooth surface there, so a rail that runs past E's end along F ends on
/// N, as a rail continues across a seam's vertex ([`side_edgeuse_across_seam_vertex`]) or
/// across a rolled-over edge ([`side_edgeuse_across_rolled_edge`]): a rib's top round whose
/// rail passes the ends of the fillets at the rib's foot ends on those fillets' rims on the
/// top. `rail_face` is F, one of E's faces. Returns N's edge use on F. `None` otherwise, and for
/// a closed edge or an `at` that is not E's end.
///
/// # Errors
/// Those of the topology walks and the tangency test.
pub fn side_edgeuse_across_end_face_run_on(
    k: &Kernel,
    target: &mut Brep,
    eu: EdgeuseId,
    at: VertexId,
    rail_face: FaceId,
    ang_tol_deg: f64,
) -> Result<Option<EdgeuseId>> {
    let Some(radial) = eu1::radial(target, eu)? else {
        return Ok(None);
    };
    let Some(e) = eu1::edge(target, eu)? else {
        return Ok(None);
    };
    if edge::is_closed(target, e)?
        || (edge::start_vertex(target, e)? != Some(at) && edge::end_vertex(target, e)? != Some(at))
    {
        return Ok(None);
    }
    let (Some(a), Some(b)) = (eu1::face(target, eu)?, eu1::face(target, radial)?) else {
        return Ok(None);
    };
    // F the rail's face, G the end face: E's two faces
    let (f, g) = if a == rail_face {
        (a, b)
    } else if b == rail_face {
        (b, a)
    } else {
        return Ok(None);
    };
    if f == g {
        return Ok(None);
    }
    let edges = vertex::edges(target, at, None)?;
    if edges.len() != 3 {
        return Ok(None);
    }
    // N between F and H, the third edge between G and the same H
    let (mut on_f, mut on_g) = (None, None);
    for &x in &edges {
        if x == e {
            continue;
        }
        let faces = edge::faces(target, x, None)?;
        let [a, b] = faces.as_slice() else {
            return Ok(None);
        };
        let other = |of: FaceId| {
            if *a == of {
                Some(*b)
            } else if *b == of {
                Some(*a)
            } else {
                None
            }
        };
        if let Some(h) = other(f).filter(|&h| h != g) {
            on_f = Some((x, h));
        } else if let Some(h) = other(g).filter(|&h| h != f) {
            on_g = Some((x, h));
        }
    }
    let (Some((n, h)), Some((t, h_g))) = (on_f, on_g) else {
        return Ok(None);
    };
    if h != h_g || h == f || h == g || edge::is_closed(target, n)? {
        return Ok(None);
    }
    // F meets H at a sharp edge N: where N is tangent too, the rail's face runs on into H
    // and the rail rolls over N ([`side_edgeuse_across_rolled_edge`]), which is not this end
    let n_eu = eu1::primary_edgeuse(target, n)?
        .ok_or_else(|| SolidError::topology(OP, TopologyFailure::EdgeWithoutEdgeuses))?;
    if check_tangential_edgeuse_at_vertex(k, target, n_eu, at, ang_tol_deg)? {
        return Ok(None);
    }
    // G runs on into H tangentially: within the kernel's angle tolerance, not the corner's
    // tangency tolerance (#5181: a 220 mm chamfer's end face meets an 8° taper, inside the
    // corner's 10°, and its rail runs on past the side edge onto the taper's line as before)
    let t_eu = eu1::primary_edgeuse(target, t)?
        .ok_or_else(|| SolidError::topology(OP, TopologyFailure::EdgeWithoutEdgeuses))?;
    let run_on_tol_deg = ang_tol_deg.min(crate::geom::tol::ANG_TOL_DEG);
    if !check_tangential_edgeuse_at_vertex(k, target, t_eu, at, run_on_tol_deg)? {
        return Ok(None);
    }
    for x in edge::edgeuses(target, n, None, None)? {
        if eu1::face(target, x)? != Some(f) {
            continue;
        }
        if let Some(r) = eu1::radial(target, x)? {
            if eu1::face(target, r)? == Some(h) {
                return Ok(Some(x));
            }
        }
    }
    Ok(None)
}

/// The fork's comment of a concave round's mixed End whose rail passes over the side
/// edge of the other convexity (`RefuseEndOverflowingSideEdge`, 54a4ee7), naming `fit`.
#[must_use]
pub fn describe_end_overflowing_side_edge(fit: f64) -> String {
    format!(
        "Fillet Error: the round's contact line passes over its side edge where the round ends on a face (the round would run on past that face, adding material over it): a radius below {} fits",
        c_general(fit, 0, 6)
    )
}

/// The comment of an End on its end face whose contact line passes over that face
/// ([`largest_ball_ending_on_end_face`]; not the fork's), naming `fit`.
#[must_use]
pub fn describe_end_passing_over_end_face(fit: f64) -> String {
    format!(
        "Fillet Error: the round's contact line passes over the face the round ends on (that face falls away under the round, which would run on past it, adding material over it): a radius below {} fits",
        c_general(fit, 0, 6)
    )
}

/// The ball touching the rail's face at a point of an end face's crossing with it, and the
/// round's other face, as [`largest_ball_ending_on_end_face`] judges it.
pub enum CrossingBall {
    /// Its radius, below the round's and the margin.
    Radius(f64),
    /// As large as the round and the margin, or larger: the round's rail reaches the crossing.
    Reaches,
    /// The point lies on the other face: the crossing is back on the blended edge.
    OnOtherFace,
    /// Not solved.
    Unknown,
}

/// The most steps [`largest_ball_ending_on_end_face`] walks along the end face's surface on
/// a rail's face: a forty-eighth of the blended edge's length each, so twice that length.
pub const END_FACE_WALK_STEPS: usize = 96;

/// The most steps of each solve of [`largest_ball_ending_on_end_face`]: its point on two
/// surfaces (a Newton step on their tangent planes each), the bisection to the rail's
/// face's boundary, and the golden section about its largest ball (0.618^60 is 3e-13 of
/// two steps of the walk).
pub const END_FACE_SOLVE_STEPS: usize = 60;

/// Newton steps of [`rail_end_on_surfaces`].
const RAIL_END_STEPS: usize = 32;

/// Not the fork's: the End's rail end on F solved on the faces themselves. The point p of
/// `f` (F's surface) on the End's plane (through `origin`, square to `normal`) where the
/// ball touches F: its centre c = p + `f_offset` `N_F(p)` lies `g_offset` from `g` (the
/// other face's surface) along G's normal, (c - q) . `N_G(q)` = `g_offset` with q c's foot on
/// G.
/// Both offsets are signed, as the solver offsets its surfaces (along the base surface's
/// normal), so the root with the centre on G's other side does not solve this system.
///
/// Newton's method on p's (u, v) from the foot p0 of `start` (the rail curve's crossing with
/// the plane, which approximates p), at most [`RAIL_END_STEPS`] steps, its Jacobian J by
/// forward differences. p is accepted where
/// - both residuals are at most `tol` = min(1e-9 (1 + |`f_offset`| + |`g_offset`|) + 64 eps
///   (|`origin`| + |`start`| + |`f_offset`| + |`g_offset`|), `zone` / 1000): the first term
///   is the solve's target, independent of where the part lies; the second the rounding of
///   the residuals' own arithmetic (eps the machine epsilon); the cap keeps `tol` a
///   thousandth of the zone the point is classified at (`zone`, F's), wherever the part
///   lies and however large the ball. Where rounding keeps the residuals above the cap the
///   solve finds nothing;
/// - the Newton correction from p, J^-1 r mapped onto `f`, is at most `tol` long. To first
///   order that correction is p's distance from the root, however ill-conditioned J is, so
///   a small residual alone (a near-singular J) does not accept p;
/// - p lies at most twice the first correction (plus `tol`) from p0, and at most
///   |`f_offset`| from `start`: Newton's steps from a start that converges shrink
///   quadratically, so their sum is close to the first; a root farther away is another
///   ball's contact, not this rail's.
///
/// `None` (the rail end left as it is) where a step leaves `f`'s domain, a centre does not
/// drop onto `g`, the Jacobian is singular, or the solve settles nowhere acceptable within its
/// steps.
///
/// # Errors
/// Those of the evaluations and drops; [`SolidError::Cancelled`] when the kernel is
/// cancelled.
#[allow(clippy::too_many_arguments)] // the two faces' offsets, the plane and the zone
pub fn rail_end_on_surfaces(
    k: &Kernel,
    f: &crate::surface::surface::Surface,
    f_offset: f64,
    g: &crate::surface::surface::Surface,
    g_offset: f64,
    origin: Point3,
    normal: Vec3,
    start: Point3,
    zone: f64,
) -> Result<Option<Point3>> {
    let f_domain = f.natural_uv_domain_with_nurb(k)?;
    let g_domain = g.natural_uv_domain_with_nurb(k)?;
    let foot = f.drop_point::<NoObject>(k, start, &f_domain, &DropPointOptions::default())?;
    if !foot.success {
        return Ok(None);
    }
    let offsets = f_offset.abs() + g_offset.abs();
    let tol = (1e-9 * (1.0 + offsets)
        + 64.0 * f64::EPSILON * (origin.length() + start.length() + offsets))
        .min(zone / 1000.0);
    let in_domain = |uv: crate::math::Point2| {
        uv.x >= f_domain.min.x
            && uv.x <= f_domain.max.x
            && uv.y >= f_domain.min.y
            && uv.y <= f_domain.max.y
    };
    // the plane's and the ball's equations at (u, v), and the point
    let residual = |uv: crate::math::Point2| -> Result<Option<(f64, f64, Point3)>> {
        if !in_domain(uv) {
            return Ok(None);
        }
        let p = f.evaluate_point(k, uv)?;
        let n = f.evaluate_normal(k, uv, Side::Left, Side::Left)?;
        let centre = p + n * f_offset;
        let at = g.drop_point::<NoObject>(k, centre, &g_domain, &DropPointOptions::default())?;
        if !at.success {
            return Ok(None);
        }
        let q = g.evaluate_point(k, at.result_uv)?;
        let n_g = g.evaluate_normal(k, at.result_uv, Side::Left, Side::Left)?;
        Ok(Some((
            (p - origin).dot(normal),
            (centre - q).dot(n_g) - g_offset,
            p,
        )))
    };
    let hu = 1e-7 * (f_domain.max.x - f_domain.min.x);
    let hv = 1e-7 * (f_domain.max.y - f_domain.min.y);
    let mut uv = foot.result_uv;
    let p0 = f.evaluate_point(k, uv)?;
    let mut first = None;
    for _ in 0..RAIL_END_STEPS {
        k.check_cancelled(OP)?;
        let Some((r1, r2, p)) = residual(uv)? else {
            return Ok(None);
        };
        let (Some((u1, u2, _)), Some((v1, v2, _))) = (
            residual(crate::math::Point2::new(uv.x + hu, uv.y))?,
            residual(crate::math::Point2::new(uv.x, uv.y + hv))?,
        ) else {
            return Ok(None);
        };
        let (a, b) = ((u1 - r1) / hu, (v1 - r1) / hv);
        let (c, d) = ((u2 - r2) / hu, (v2 - r2) / hv);
        let det = a * d - b * c;
        // a singular (or NaN) Jacobian has no step
        if det.abs().partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return Ok(None);
        }
        let next = crate::math::Point2::new(
            uv.x - (d * r1 - b * r2) / det,
            uv.y - (a * r2 - c * r1) / det,
        );
        if !in_domain(next) {
            return Ok(None);
        }
        let step = f.evaluate_point(k, next)?.distance(p);
        let first = *first.get_or_insert(step);
        if r1.abs() <= tol && r2.abs() <= tol && step <= tol {
            let near = p.distance(p0) <= 2.0 * first + tol && p.distance(start) <= f_offset.abs();
            return Ok(near.then_some(p));
        }
        uv = next;
    }
    Ok(None)
}

/// Whether the blended edge's face `face` (F) ends at `vertex` in an edge T tangent to
/// the face beyond it: F's one edge at the vertex other than the blended edge (of
/// `fil_eu`), tested as the rail's rollover tests its side edges
/// (`sm_TestManifoldTangentRollover` within the solver's `tangency_tol_rad`).
///
/// # Errors
/// Those of the topology queries and the tangency test.
pub fn ends_in_tangent_edge(
    k: &Kernel,
    target: &mut Brep,
    fil_eu: EdgeuseId,
    face: FaceId,
    vertex: VertexId,
    tangency_tol_rad: f64,
) -> Result<bool> {
    let fil_edge = edge_of(target, fil_eu)?;
    if face_of(target, fil_eu)? != face && radial_face(target, fil_eu)? != face {
        return Ok(false);
    }
    let mut others = vertex::edges(target, vertex, Some(face))?
        .into_iter()
        .filter(|&e| e != fil_edge);
    let (Some(side), None) = (others.next(), others.next()) else {
        return Ok(false);
    };
    Ok(
        crate::blend::fillet_solver::p1::test_manifold_tangent_rollover(
            k,
            target,
            side,
            tangency_tol_rad,
        )?
        .0,
    )
}

/// Whether the rail end `record` lies on an edge use of one of `concave_rims` (not the fork's,
/// #24779; [`calc_end_edge_geom`]).
///
/// # Errors
/// Those of the edge use's edge.
pub fn on_concave_rim(
    target: &Brep,
    record: &crate::blend::fillet_geom::p1::FilletVertex,
    concave_rims: &[EdgeId],
) -> Result<bool> {
    if concave_rims.is_empty() || record.point_class() != PointClassType::Edgeuse {
        return Ok(false);
    }
    let Some(EntityRef::Edgeuse(on)) = record.point_class_object() else {
        return Ok(false);
    };
    Ok(concave_rims.contains(&edge_of(target, on)?))
}

/// The words of [`refuse_mixed_end_past_smooth_side_edge`]'s refusal.
#[must_use]
pub fn describe_end_past_smooth_side_edge(fit: f64) -> String {
    format!(
        "Fillet Error: the round's contact line misses the edge where its face runs on tangentially into the end face: a radius below {} fits",
        c_general(fit, 0, 6)
    )
}

/// The other rail's end for `calc_end_edge_geom`'s roll-over test: of the End's rail ends
/// `start_fv` and `end_fv` (`misses[0]` and `misses[1]` say whether each missed its side
/// edge), the one that is not `miss_fv`, or `None` where it missed its side edge too (a
/// second miss, which only a cliff overflow's `both_miss` handles): the roll-over is proven
/// for `miss_fv`'s rail only.
pub fn other_rail_end(
    miss_fv: VertexId,
    start_fv: VertexId,
    end_fv: VertexId,
    misses: [bool; 2],
) -> Option<VertexId> {
    if miss_fv == start_fv {
        (!misses[1]).then_some(end_fv)
    } else {
        (!misses[0]).then_some(start_fv)
    }
}

/// A defect where the topology, solver or geometry the capped End reads is missing, though
/// the corner it works on was built with it.
pub fn nul() -> SolidError {
    missing_defect(
        OP,
        "the capped End reads topology, a solver or geometry its corner was built with",
    )
}

/// The pseudo-B-rep's rail edge at the corner's rail end `fv`.
pub fn rail_edge_at(pseudo: &FilletBrep, fv: VertexId) -> Result<EdgeId> {
    for e in vertex::edges(pseudo.brep(), fv, None)? {
        if pseudo.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::Rail {
            return Ok(e);
        }
    }
    Err(nul())
}

/// What [`cap_end_whose_rail_misses_side_edge`] made of the End.
#[derive(Debug, Clone, PartialEq)]
pub enum MissedEnd {
    /// Not this construction's case: the corner is as it was.
    NotTaken,
    /// The side edge comes within the corner's tolerance of the rail: the rail's end is
    /// placed there, and the End is on its end face as usual.
    Snapped,
    /// Capped, at the vertex or at the crest past it ([`super::BlendEnd::Capped`]): the
    /// cap's edges are still to be computed (`calc_end_cap_edges`).
    Capped,
    /// Refused: the side edge misses the rail by less than the cap can be built from (the
    /// round dips under the edge by less than the kernel's tolerance at the crest), naming the
    /// radius whose rail the edge reaches.
    Refused(EndRefusal),
}

/// The reason of [`MissedEnd::Refused`]: an end face whose edge misses the rail by `gap`,
/// naming the radius `fit` whose rail it reaches.
#[must_use]
pub fn describe_end_edge_grazing_rail(gap: f64, fit: f64) -> String {
    format!(
        "Fillet Error: the end face's edge comes within {} of the round's contact line without reaching it, too close for the round's end cap to have any thickness: a radius below {} reaches it",
        c_general(gap, 0, 6),
        c_general(fit, 0, 6)
    )
}

/// The distance of `p` from the rail `curve` and the parameter of its foot there.
pub fn rail_gap(k: &Kernel, curve: &Curve, p: Point3) -> Result<(f64, f64)> {
    let ivl = curve.natural_interval();
    let d = curve.drop_point(
        k,
        &ivl,
        p,
        None,
        BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    Ok(if d.success {
        (d.distance, d.parameter)
    } else {
        (BIG_DOUBLE, ivl.min())
    })
}

/// Where the curve `side_curve`, over `side_ivl`, comes nearest the rail: the distance and the
/// parameter there, from the nearest of [`NEAREST_APPROACH_SAMPLES`] samples by the golden
/// section between its neighbours. `None` where no sample has a foot on the rail.
///
/// # Errors
/// Those of the evaluations.
pub fn nearest_approach(
    k: &Kernel,
    rail_curve: &Curve,
    side_curve: &Curve,
    side_ivl: &Extent1d,
) -> Result<Option<(f64, f64)>> {
    let gap_at = |t: f64| -> Result<f64> {
        Ok(rail_gap(k, rail_curve, side_curve.evaluate_point(k, t)?)?.0)
    };
    let mut best = (BIG_DOUBLE, side_ivl.min());
    let mut lo = side_ivl.min();
    let mut hi = side_ivl.max();
    let step = (side_ivl.max() - side_ivl.min()) / (NEAREST_APPROACH_SAMPLES as f64);
    for i in 0..=NEAREST_APPROACH_SAMPLES {
        let t = (side_ivl.min() + step * (i as f64)).min(side_ivl.max());
        let gap = gap_at(t)?;
        if gap < best.0 {
            best = (gap, t);
            lo = (t - step).max(side_ivl.min());
            hi = (t + step).min(side_ivl.max());
        }
    }
    if best.0 >= BIG_DOUBLE {
        return Ok(None);
    }
    let gold = 0.5 * (5.0_f64.sqrt() - 1.0);
    let mut c = hi - gold * (hi - lo);
    let mut e = lo + gold * (hi - lo);
    let (mut at_c, mut at_e) = (gap_at(c)?, gap_at(e)?);
    for _ in 0..END_FACE_SOLVE_STEPS {
        if at_c <= at_e {
            hi = e;
            e = c;
            at_e = at_c;
            c = hi - gold * (hi - lo);
            at_c = gap_at(c)?;
        } else {
            lo = c;
            c = e;
            at_c = at_e;
            e = lo + gold * (hi - lo);
            at_e = gap_at(e)?;
        }
    }
    Ok(Some(if at_c <= at_e { (at_c, c) } else { (at_e, e) }))
}

/// Samples of the side edge the search for its nearest approach to the rail starts from.
const NEAREST_APPROACH_SAMPLES: usize = 64;
