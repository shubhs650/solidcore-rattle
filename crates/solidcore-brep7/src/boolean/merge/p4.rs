// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Manifold Boolean orchestration, face classification and region bookkeeping.
//!
//! Upstream: `source/SMLib/src/SmMerge.cpp` (2510–5099),
//! `source/SMLib/inc/SmMerge.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`manifold_boolean`] | `SmMerge::ManifoldBoolean` |
//! | [`ManifoldState`] | the intersection and extracted-component members of `SmMerge` |
//! | [`ManifoldIntersector`] | calls through `SmMerge::m_vTI` and shared merge stages |
//!
//! Deviations: operand-local arena ids replace pointers; nullable owned B-reps
//! express deletion. The kernel adapter reuses `MergeState<Relations>` and the
//! ported merge stages; it maintains no duplicate maps. Both operand kernels
//! are explicit; `None` for the second kernel means a shared context. Contexts are temporarily moved
//! together only for the existing paired mark-lock API. No input-driven recursion
//! is introduced; the two retry loops retain upstream's ten-attempt limits.
//! Not upstream (#16935): `MarkCommon` goes on to the next single vertex after a loop
//! closure that deleted no topology and left the vertex with two common edges, instead of
//! starting a new pass, so the ten passes are not a limit of ten gaps.
//! Not upstream (#17118): in a union, difference or intersection, a face found coincident at a
//! common edge with a face of the other body on a surface of another kind, when the
//! pair is not made (the partner already classified, or `FixFoundFaceCoincidence` pairing
//! nothing), is classified once every common edge has been visited, as a copy of that part of
//! its partner (`resolve_tangent_patches`), instead of being left to a ray. Not upstream
//! (#21931): with no copy kept, such a face stays beside a kept partner, and one of the other
//! body that stays is made in its partner's region on the side the operation keeps the other
//! body's faces (`kept_patch_region`).
//! Not upstream (#25632): a spline patch against a plane uses its restricted net
//! certificate in the same tangent-patch classification as a cone against a plane.
//! Not upstream (#23570): with the intersection loop left open, a face with a point on the other
//! side of the other operand's boundary, found where its radial sector decided at a common edge
//! gives it the other class than its flood set's, refuses the boolean at the end of the merge
//! (`sector_conflict`, `witness`, `docs/booleans.md` §8).
//! Not upstream (#21822): in a union, difference or intersection, an edge that lies beside a
//! common edge in its own operand (between the same two vertices, proved within the two edges'
//! tolerances, `edges_beside`) stops the flood as a common edge does, and a radial sector read at
//! a common edge whose mate has such an edge beside it classifies no face: it misses that edge's
//! faces; where none of the mate's faces is copied and the edge beside it has one that is, the
//! common edge is mated with that edge instead, proved within the sum of their tolerances
//! (`remate_edges_beside`), so the copied face joins the faces kept there (`docs/booleans.md`
//! §4.2).
//! Global cache queue limits are absent (the port has no global caches).
//! The temporary origin shift goes through `merge_p1`, before any topology
//! mutation. Its inverse token spans the entire operation,
//! including error/imprint exits, extraction and deletion of either operand.
//! The complete subsequent stages remain here.
//! Component face copies use `brep::p7::copy_faces` with the native merge defaults.
//! Not upstream: `SM_BO_SLICE` gets its own coincident-face rule in steps 7.3e and 7.B
//! for a primary face bounding material (keep the pair on the sheet's `SM_OT_SAME` side
//! only) instead of upstream's difference rule, which keeps a face lying in the sheet in
//! both parts (issue #528, WR-254). After step 8 a Union, Difference or Intersection
//! whose result is a manifold solid with a nested shell runs
//! `SetRegionIsVoidFlagsForNestedSolids`, so every region's outer shell is first (and
//! its void flags follow the nesting): upstream's union that seals a void left the
//! void's shell first and failed `SmBrep::AssertValid` test 12 (the fork's fix,
//! tangency-labs/smlib `abastran/void-shell-check`; WR-265,
//! `WR-265`), while regions that are untouched or come from an internal solid-solid
//! partition on either operand keep step 7's void flags (#33520). Own design
//! (WR-619): a union whose step 6 deletes a face between the infinite region and a solid
//! region, and after which that solid's side (the uses of its faces that stay) no longer lies
//! in a solid region (the solid merged into the outside), is refused with `SM_ERR` (the face
//! in the error) instead of returning that body. Where none of those uses is left, the union
//! is refused when it has no solid region at all.
//! Not upstream (#18235): a face that is a strip of a cylinder wall crossing a parallel wall of
//! the other operand by a hair past the contact tolerance, its distance from that wall proved
//! within the intersection tolerance (`crate::boolean::wall_strips`), takes the class of the
//! material just inside that wall (`strip_region`), at a common edge before the radial sector
//! and among the remaining faces before the edge points (docs/booleans.md §6). So does the band
//! between the two circles two coaxial surfaces of revolution cross in (#29896, #34750).
//! Own design, not upstream: in step 6 a region that a deleted face joins to another, neither
//! with merge data (no face of the other body was copied into them, as when a union fills a
//! void exactly), takes the class a deleted face has on both sides ([`deleted_face_sides`]);
//! upstream leaves it the flag it had, so the filled void stayed void.
pub(crate) use ::solidcore_brep3::boolean::merge::p4::*;
pub(crate) use ::solidcore_brep4::boolean::merge::p4::*;
pub(crate) use ::solidcore_brep5::boolean::merge::p4::*;
pub(crate) use ::solidcore_brep6::boolean::merge::p4::*;
use crate::methods::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};

use super::p1::{self, MergeOptions};
use crate::boolean::wall_strips::strip_witness;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{Failure, Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::geom::attribute::{
    ids, Attribute, AttributeStore, Behavior, MergeRegionData, ObjectKey,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{MarkLock, MarkType};
use crate::geom::extent3d::Extent3d;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepQuery;
use crate::query::face::p1 as qf1;
use crate::topology::brep::p1 as bp;
use crate::topology::brep::p9::OrientSheetNote;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::TemporaryMove;
use crate::topology::face::p2 as face;
use crate::topology::topology_traverser::{self as traverser, Entity, Marks};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, FaceuseId, RegionId, VertexId};
use crate::EntityRef;

pub(crate) mod arena_pair {
    pub(crate) use ::solidcore_brep3::boolean::merge::p4::arena_pair::*;
    pub(crate) use ::solidcore_brep5::boolean::merge::p4::arena_pair::*;
    pub(crate) use ::solidcore_brep6::boolean::merge::p4::arena_pair::*;
}
pub mod kernel_adapter;
pub(crate) use kernel_adapter::{adopt_namespace_owners, entity_of_notification_key, notification_key};
pub use kernel_adapter::{KernelManifoldIntersector, ManifoldKernelAdapter};
pub(crate) use notification_keys::ManifoldNotificationKeys;

/// Not upstream (#21822): the edges of `b` other than `e` that run between `e`'s two vertices
/// and lie along it within the sum of the two edges' tolerances, proved over both edges' whole
/// lengths ([`coincidence_bound`](crate::boolean::api_brep::coincidence_bound); a pair with no
/// bound is not beside). The relation step mates the other operand's edge with only one edge of
/// such a pair (`mate_stands_beside` in `topology_intersector`, #16937), so the other stays off
/// the common-edge lists, though it lies on the other operand's boundary as its partner does:
/// where an operand thins to a knife within the tolerance, its bottom and top faces meet the
/// other operand along two such edges.
///
/// Only edges with a face count, and none of `e`'s: a wire edge bounds no region, and a mark on it
/// would have no partner; two edges of one face at one place are the two sides of a sliver of that
/// face, not a knife, whose two edges bound faces of their own (fenced, such a sliver where two
/// rounds are mitred on a sphere made the rounds fail with no room). Before the bound is proved, a
/// candidate is passed over when `e`'s point at the middle of its interval lies clearly outside the
/// box that holds the candidate's curve ([`far_from_hull`]), so that, for one, the two arcs of a
/// split circle cost no bound.
///
/// # Errors
///
/// The B-rep walks'.
fn edges_beside(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Vec<EdgeId>> {
    let mut beside = Vec::new();
    let ends = vertex::edge_vertices(b, e)?;
    let [Some(start), Some(end)] = ends.as_slice() else {
        return Ok(beside);
    };
    let data = b.edge(e)?;
    let Some(curve) = data.curve.as_ref() else {
        return Ok(beside);
    };
    if start == end {
        return Ok(beside);
    }
    let faces = edge::faces(b, e, None)?;
    for candidate in vertex::edges(b, *start, None)? {
        if candidate == e || beside.contains(&candidate) {
            continue;
        }
        let candidate_ends = vertex::edge_vertices(b, candidate)?;
        if !(candidate_ends.contains(&Some(*start)) && candidate_ends.contains(&Some(*end))) {
            continue;
        }
        let candidate_faces = edge::faces(b, candidate, None)?;
        if candidate_faces.is_empty() || candidate_faces.iter().any(|f| faces.contains(f)) {
            continue;
        }
        let other = b.edge(candidate)?;
        let Some(other_curve) = other.curve.as_ref() else {
            continue;
        };
        let tol = data.tolerance + other.tolerance;
        if far_from_hull(k, curve, &data.interval, other_curve, &other.interval, tol) {
            continue;
        }
        // written so that a NaN bound or tolerance refuses
        if crate::boolean::api_brep::coincidence_bound(
            curve,
            &data.interval,
            other_curve,
            &other.interval,
        )
        .is_some_and(|d| d <= tol)
        {
            beside.push(candidate);
        }
    }
    Ok(beside)
}

/// Not upstream (#21822): marks each edge beside a common edge ([`edges_beside`]) in its own
/// operand as the common edges are marked, so that no flood crosses it. The edge lies on the
/// other operand's boundary, so the faces on its two sides can lie on the two sides of it: at a
/// knife-edged insert on a bin's floor, the insert's top faces inside and outside the bin's
/// corner round meet at the edge of the knife's top along the round, while the round's floor
/// arc is mated with the edge of the knife's bottom, and the flood from the insert's bottom face
/// inside the bin's corner went on over the top's edge to the insert's whole top and side.
fn mark_edges_beside_common(
    kernels: &BooleanKernels<'_>,
    primary: &Brep,
    other: &Brep,
    state: &mut ManifoldState,
    (mark, other_mark): (MarkType, MarkType),
) -> Result<()> {
    for (&e, &oe) in state.edges.iter().zip(&state.other_edges) {
        kernels.primary.check_cancelled(OP)?;
        for beside in edges_beside(&*kernels.primary, primary, e)? {
            state
                .primary_marks
                .mark(&*kernels.primary, Entity::Edge(beside), mark);
        }
        for beside in edges_beside(kernels.other(), other, oe)? {
            state
                .other_marks
                .mark(kernels.other(), Entity::Edge(beside), other_mark);
        }
    }
    Ok(())
}

/// Not upstream (#21822): joins the faces kept on the two sides of a common edge where one
/// side keeps them on an edge beside it ([`edges_beside`]). Where no face of the other edge of a
/// common pair is copied and an edge beside it has a face that is, the common edge is mated with
/// that edge instead; where the common edge itself keeps no face of the B-rep, the other edge's
/// copied faces are wanted, and an edge beside the common edge keeps a face, the other edge is
/// mated with that edge ([`ManifoldIntersector::remate_edge`]). Only a pair proved within the
/// sum of the two edges' tolerances over both their whole lengths
/// ([`coincidence_bound`](crate::boolean::api_brep::coincidence_bound)) is mated, the bound by
/// which two edges of one operand stand at one place (`edges_coincide`, #16937); the edge of the
/// B-rep that the copied faces then take covers that bound and the other edge's tolerance. Left
/// as it was, the copied face kept an edge of its own beside the common edge, each with one
/// face: a union of a bin with a knife-edged insert kept the bin's corner wall on the floor arc
/// and put the insert's top on an edge 1.66e-5 from it, and the solid leaked out through the
/// slit.
///
/// # Errors
///
/// The B-rep walks'; those of the re-mate.
fn remate_edges_beside(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    intersector: &mut impl ManifoldIntersector,
    attributes: &mut AttributeStore,
    faces: &Faces,
) -> Result<()> {
    let (edges, other_edges) = intersector.common_edges(primary, other)?;
    let mut mated: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let mut other_mated: BTreeSet<EdgeId> = other_edges.iter().copied().collect();
    let copied = |b: &Brep, e: EdgeId| -> Result<bool> {
        Ok(edge::faces(b, e, None)?
            .iter()
            .any(|f| faces.other_keep.contains(f)))
    };
    let kept = |b: &Brep, e: EdgeId| -> Result<bool> {
        Ok(edge::faces(b, e, None)?
            .iter()
            .any(|f| !faces.delete.contains(f)))
    };
    // the bound of the primary edge `e` and the other edge `oe` when it is within the sum of
    // their tolerances, with `oe`'s tolerance; written so that a NaN bound or tolerance refuses
    let proved = |primary: &Brep, e: EdgeId, other: &Brep, oe: EdgeId| -> Result<Option<f64>> {
        let (a, b) = (primary.edge(e)?, other.edge(oe)?);
        let (Some(ca), Some(cb)) = (a.curve.as_ref(), b.curve.as_ref()) else {
            return Ok(None);
        };
        let tol = a.tolerance + b.tolerance;
        Ok(
            crate::boolean::api_brep::coincidence_bound(ca, &a.interval, cb, &b.interval)
                .filter(|&d| d <= tol)
                .map(|d| d + b.tolerance),
        )
    };
    for (e, oe) in edges.into_iter().zip(other_edges) {
        kernels.primary.check_cancelled(OP)?;
        let (from, to, gap) = if !copied(other, oe)? {
            let mut found = None;
            for beside in edges_beside(kernels.other(), other, oe)? {
                if other_mated.contains(&beside) || !copied(other, beside)? {
                    continue;
                }
                if let Some(gap) = proved(primary, e, other, beside)? {
                    found = Some(((e, oe), (e, beside), gap));
                    break;
                }
            }
            let Some(found) = found else { continue };
            found
        } else if !kept(primary, e)? {
            let mut found = None;
            for beside in edges_beside(&*kernels.primary, primary, e)? {
                if mated.contains(&beside) || !kept(primary, beside)? {
                    continue;
                }
                if let Some(gap) = proved(primary, beside, other, oe)? {
                    found = Some(((e, oe), (beside, oe), gap));
                    break;
                }
            }
            let Some(found) = found else { continue };
            found
        } else {
            continue;
        };
        intersector.remate_edge(kernels, primary, other, attributes, from, to)?;
        mated.remove(&from.0);
        other_mated.remove(&from.1);
        mated.insert(to.0);
        other_mated.insert(to.1);
        // The relation gives each edge the larger of the two tolerances. A copied face lies
        // within the other edge's tolerance of its curve, which lies within the proved bound of
        // the primary edge's, so the primary edge, which the face now takes, covers their sum,
        // rounded up (`docs/validity-and-tolerances.md` §8: a constructed gap sets the tolerance
        // to its proved bound).
        edge::set_tolerance(primary, to.0, gap * (1.0 + 2.0 * f64::EPSILON), true, true)?;
    }
    Ok(())
}

// One direction of the common-edge face classification. Coincidence is always
// recorded primary-to-other, including when reached from an other edge use.
fn classify_edge_faces(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    attributes: &mut AttributeStore,
    state: &mut ManifoldState,
    intersector: &mut impl ManifoldIntersector,
    operation: BooleanOperation,
    marks: (MarkType, MarkType),
    edge_id: EdgeId,
    other_edge: EdgeId,
    reverse: bool,
    faces: &mut Faces,
) -> Result<bool> {
    let edgeuses = if reverse {
        edge::edgeuses(other, other_edge, None, None)?
    } else {
        edge::edgeuses(primary, edge_id, None, None)?
    };
    for &edgeuse in edgeuses.iter().step_by(2) {
        let (source, source_marks, source_k, mark) = if reverse {
            (&*other, &state.other_marks, kernels.other(), marks.1)
        } else {
            (&*primary, &state.primary_marks, &*kernels.primary, marks.0)
        };
        if eu::is_shell_edgeuse(source, edgeuse)? {
            continue;
        }
        let source_face = linked(
            eu::face(source, edgeuse)?,
            BooleanStage::Classify,
            "an edge use that is not a shell edge use has no face, though only shell edge \
             uses lie outside a face",
        )?;
        let source_marked = source_marks.is_marked(source_k, Entity::Face(source_face), mark);
        if source_marked
            && (operation != BooleanOperation::Difference || state.intersection_loop_closed)
        {
            continue;
        }
        // Not upstream (#18235): a strip of a wall crossing a parallel wall of the other
        // operand by a hair past the contact tolerance meets it at this edge at an angle
        // of about the strip's width over the radius, and the radial sector, stepped off the
        // edge within the tolerance of the other wall, reads either side; where the strip's
        // distance from that wall is proved within the tolerance it takes the class of the
        // material just inside the wall (`strip_region`).
        let strip = if reverse {
            strip_region(
                kernels.other(),
                kernels.primary,
                other,
                source_face,
                primary,
            )?
        } else {
            strip_region(
                kernels.primary,
                kernels.other(),
                primary,
                source_face,
                other,
            )?
        };
        if let Some(r) = strip {
            if source_marked {
                continue;
            }
            let (source, source_marks, source_k, opposite) = if reverse {
                (&*other, &mut state.other_marks, kernels.other(), &*primary)
            } else {
                (
                    &*primary,
                    &mut state.primary_marks,
                    &*kernels.primary,
                    &*other,
                )
            };
            let keep = region_keep(operation, reverse, void(opposite, r)? != 0, None);
            let mut collected = Vec::new();
            traverser::collect_faces(
                source_k,
                source,
                source_marks,
                Some(source_face),
                mark,
                &mut collected,
                None,
                None,
            )?;
            if operation == BooleanOperation::ExtractSeparate {
                if reverse {
                    faces.other_sets.push(collected.clone());
                } else {
                    faces.primary_sets.push(collected.clone());
                }
            }
            match (reverse, keep) {
                (false, Some(true)) => faces.keep.extend(collected),
                (false, Some(false)) => faces.delete.extend(collected),
                (true, Some(true)) => faces.other_keep.extend(collected),
                (true, Some(false)) => faces.other_delete.extend(collected),
                (_, None) => {}
            }
            continue;
        }
        let sector = if reverse {
            ignored(edge::find_radial_sector_between(
                kernels.primary,
                primary,
                edge_id,
                Some(&mut *other),
                edgeuse,
                None,
                OrientType::Same,
                None,
            ))?
        } else {
            ignored(edge::find_radial_sector_between(
                kernels.other(),
                other,
                other_edge,
                Some(&mut *primary),
                edgeuse,
                None,
                OrientType::Same,
                None,
            ))?
        };
        let Some(sector) = sector else {
            // A missing sector alone does not prove that a union or a closed cut
            // is invalid. Only an open difference needs this early cut refusal.
            if operation != BooleanOperation::Difference || state.intersection_loop_closed {
                continue;
            }
            // No radial sector can classify this contact. Keep the named screw-wall
            // refusal here, after the strip classification, rather than refusing
            // contacts whose non-coincident sectors build a valid cut.
            let (partner_b, partner_edge) = if reverse {
                (&*primary, edge_id)
            } else {
                (&*other, other_edge)
            };
            for partner_use in edge::edgeuses(partner_b, partner_edge, None, None)? {
                if let Some(partner_face) = eu::face(partner_b, partner_use)? {
                    if reverse
                        && p1::faces_coincide(
                            kernels.primary,
                            primary,
                            partner_face,
                            other,
                            source_face,
                        )?
                    {
                        crate::boolean::screw_edge_run::refuse_coincident_screw_wall(
                            kernels.primary,
                            primary,
                            partner_face,
                            other,
                            source_face,
                            intersector.approx_tol_3d(),
                        )?;
                    } else if !reverse
                        && p1::faces_coincide(
                            kernels.primary,
                            primary,
                            source_face,
                            other,
                            partner_face,
                        )?
                    {
                        crate::boolean::screw_edge_run::refuse_coincident_screw_wall(
                            kernels.primary,
                            primary,
                            source_face,
                            other,
                            partner_face,
                            intersector.approx_tol_3d(),
                        )?;
                    }
                }
            }
            continue;
        };
        // A flood mark does not prove that every contact has a radial sector.
        // Check missing sectors above even for faces classified at another edge.
        if source_marked {
            continue;
        }
        if let Some(found) = sector.coincident_faceuse {
            let source_fu = linked(
                eu::faceuse(if reverse { other } else { primary }, edgeuse)?,
                BooleanStage::Classify,
                "an edge use of a face has no face use, though the kernel links every edge use \
                 of a face to its face use",
            )?;
            let (pf, of, pf_regions, of_regions) = if reverse {
                (
                    linked(
                        eu::faceuse_face(primary, found)?,
                        BooleanStage::Classify,
                        "the coincident face use the radial sector found has no face, though \
                         the kernel links every face use to its face",
                    )?,
                    source_face,
                    region_pair(primary, found)?,
                    region_pair(other, source_fu)?,
                )
            } else {
                (
                    source_face,
                    linked(
                        eu::faceuse_face(other, found)?,
                        BooleanStage::Classify,
                        "the coincident face use the radial sector found has no face, though \
                         the kernel links every face use to its face",
                    )?,
                    region_pair(primary, source_fu)?,
                    region_pair(other, found)?,
                )
            };
            // tangent faces only meet at the edge: coincident when their surfaces are (WR-755)
            if !sector.zero_sector && !p1::faces_coincide(kernels.primary, primary, pf, other, of)?
            {
                continue;
            }
            // Not upstream: a screw-swept wall past half a turn read as coincident with a face on
            // an analytic surface is refused (`boolean::screw_edge_run`)
            crate::boolean::screw_edge_run::refuse_coincident_screw_wall(
                kernels.primary,
                primary,
                pf,
                other,
                of,
                intersector.approx_tol_3d(),
            )?;
            let first_equal = void(primary, pf_regions.0)? == void(other, of_regions.0)?;
            let second_equal = void(primary, pf_regions.1)? == void(other, of_regions.1)?;
            let same_side = first_equal && second_equal;
            let non_solid = first_equal && !second_equal;
            // the coincident faceuses point the same way (FindRadialSector): when the
            // primary face bounds material, its faceuse faces it if its region is solid
            let slice_same = if operation == BooleanOperation::Slice {
                let solid = void(primary, pf_regions.0)? == 0;
                if solid == (void(primary, pf_regions.1)? == 0) {
                    None
                } else {
                    let other_fu = if reverse { source_fu } else { found };
                    Some(solid == (eu::faceuse_orientation(other, other_fu)? == OrientType::Same))
                }
            } else {
                None
            };
            // Not upstream (#17118): a face on a surface of another kind than the face it
            // coincides with lies on it only over a tangent patch within the tolerance,
            // whose boundary the imprint need not draw in that face. Such a pair is often
            // not one `FixFoundFaceCoincidence` accepts (it pairs nothing), or the partner
            // was classified at another edge first. The patch is classified once every
            // common edge has been visited (`resolve_tangent_patches`). Left to the ray
            // instead, it was classified from a point within the tolerance of the other
            // boundary, where the answer can go either way: a sliver of a groove's round
            // lying in a wedge thinner than the tolerance was kept by a cut, and the result
            // was not closed.
            let tangent_patch = matches!(
                operation,
                BooleanOperation::Union
                    | BooleanOperation::Difference
                    | BooleanOperation::Intersection
            ) && within_partner(kernels, primary, pf, other, of, reverse)?;
            let keep = coincident_keep(operation, same_side, non_solid, None);
            if if reverse {
                state
                    .primary_marks
                    .is_marked(kernels.primary, Entity::Face(pf), marks.0)
            } else {
                state
                    .other_marks
                    .is_marked(kernels.other(), Entity::Face(of), marks.1)
            } {
                if tangent_patch {
                    faces.tangent_patches.push(TangentPatch {
                        reverse,
                        pf,
                        of,
                        keep,
                    });
                }
                continue;
            }
            let (compatible, other_compatible, modified) =
                intersector.fix_face_coincidence(kernels, primary, other, attributes, pf, of)?;
            if modified {
                return Ok(false);
            }
            let source_paired = if reverse {
                other_compatible.contains(&of)
            } else {
                compatible.contains(&pf)
            };
            if tangent_patch && !source_paired {
                faces.tangent_patches.push(TangentPatch {
                    reverse,
                    pf,
                    of,
                    keep,
                });
            }
            pairs(&compatible, &other_compatible)?;
            if operation == BooleanOperation::ExtractSeparate {
                faces.primary_sets.push(compatible.clone());
            }
            for (&pf, &of) in compatible.iter().zip(&other_compatible) {
                intersector.relate_faces(primary, pf, other, of)?;
                state
                    .primary_marks
                    .mark(kernels.primary, Entity::Face(pf), marks.0);
                state
                    .other_marks
                    .mark(kernels.other(), Entity::Face(of), marks.1);
                if let Some(keep) = coincident_keep(operation, same_side, non_solid, slice_same) {
                    if keep {
                        faces.keep.push(pf);
                        faces.other_keep.push(of);
                    } else {
                        faces.delete.push(pf);
                        faces.other_delete.push(of);
                    }
                }
            }
        } else if let Some(found) = sector.radial_edgeuse {
            // Not upstream (#21822): the sector holds the faces of the mate only, not those of
            // an edge beside it (`edges_beside`), which lie in the same place: at a knife the
            // sector of its bottom faces put the bin's wall above the knife in the insert's
            // material. The face is classified at another common edge or by a point.
            let (opposite, mated, k) = if reverse {
                (&*primary, edge_id, &*kernels.primary)
            } else {
                (&*other, other_edge, kernels.other())
            };
            if matches!(
                operation,
                BooleanOperation::Union
                    | BooleanOperation::Difference
                    | BooleanOperation::Intersection
            ) && !edges_beside(k, opposite, mated)?.is_empty()
            {
                continue;
            }
            // Not upstream (#20838): a lamina edge of the slicing sheet (an edge of the sheet
            // lying in a face or on an edge of the body) has one sector, the whole turn round
            // the edge from one side of the sheet to the other, so the body's faces on both
            // sides of the edge are found in it and the orientation of its face use tells no
            // side: both got the class of that face use, and neither part of a body cut
            // through was closed. Read which side borders this wall in the body's
            // material sector (`lamina_side_at_edge`), for a flood set that holds the
            // body's faces on one side of the edge only (`on_one_side`).
            let lamina_side = if !reverse
                && operation == BooleanOperation::Slice
                && eu::edge_is_lamina(other, other_edge)?
            {
                edge::lamina_side_at_edge(
                    kernels.other(),
                    other,
                    other_edge,
                    found,
                    primary,
                    edgeuse,
                )?
            } else {
                None
            };
            let mut collected = Vec::new();
            let (source, source_marks, source_k, mark) = if reverse {
                (&*other, &mut state.other_marks, kernels.other(), marks.1)
            } else {
                (
                    &*primary,
                    &mut state.primary_marks,
                    &*kernels.primary,
                    marks.0,
                )
            };
            traverser::collect_faces(
                source_k,
                source,
                source_marks,
                Some(source_face),
                mark,
                &mut collected,
                None,
                None,
            )?;
            if operation == BooleanOperation::ExtractSeparate {
                if reverse {
                    faces.other_sets.push(collected.clone());
                } else {
                    faces.primary_sets.push(collected.clone());
                }
            }
            let opposite = if reverse { &*primary } else { &*other };
            let r = linked(
                eu::shell_region(
                    opposite,
                    linked(
                        eu::shell(opposite, found)?,
                        BooleanStage::Classify,
                        "the radial edge use the sector found has no shell, though the sector \
                         walks only the edge uses of faces, each of which lies in a shell",
                    )?,
                )?,
                BooleanStage::Classify,
                "the shell of the radial edge use the sector found lies in no region, though \
                 the kernel keeps every shell in a region",
            )?;
            let slice_same = if !reverse && operation == BooleanOperation::Slice {
                let same = eu::faceuse_orientation(
                    opposite,
                    linked(
                        eu::faceuse(opposite, found)?,
                        BooleanStage::Classify,
                        "the radial edge use the sector found has no face use, though the \
                         sector walks only the edge uses of faces",
                    )?,
                )? == OrientType::Same;
                // Keep the sector's own reading when no side was resolved or the
                // flood reaches both walls (a touch that parts nothing).
                let faced = match lamina_side {
                    Some(faced) if on_one_side(source, &edgeuses, &collected)? => faced,
                    _ => true,
                };
                Some(same == faced)
            } else {
                None
            };
            if let Some(keep) = region_keep(operation, reverse, void(opposite, r)? != 0, slice_same)
            {
                match (reverse, keep) {
                    (false, true) => faces.keep.extend(collected),
                    (false, false) => faces.delete.extend(collected),
                    (true, true) => faces.other_keep.extend(collected),
                    (true, false) => faces.other_delete.extend(collected),
                }
            }
        } else {
            return Err(SolidError::boolean(OP, BooleanFailure::NoRadialEdgeUse));
        }
    }
    Ok(true)
}

/// Not upstream (#23570): [`sector_conflict`] run so that it can change neither operand and fail
/// no boolean: both B-reps are snapshotted ([`Brep::snapshot`]) and put back exactly after the
/// readings, whatever they built or adjusted (trim caches, tolerances), and any error of theirs
/// but a cancellation or a spent work budget is no evidence. A B-rep that cannot be snapshotted
/// gives no evidence.
///
/// # Errors
///
/// A cancellation or a spent work budget ([`SolidError::is_cancelled`]).
fn open_loop_evidence(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    state: &ManifoldState,
    operation: BooleanOperation,
    faces: &Faces,
) -> Result<Option<SectorConflict>> {
    let (Ok(saved_primary), Ok(saved_other)) = (primary.snapshot(), other.snapshot()) else {
        return Ok(None);
    };
    let found = sector_conflict(kernels, primary, other, state, operation, faces);
    primary.restore(saved_primary);
    other.restore(saved_other);
    match found {
        Ok(conflict) => Ok(conflict),
        Err(e) if e.is_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// Not upstream (#23570; `docs/booleans.md` §8, "an intersection loop stays open across a
/// cut"): with the intersection loop left open, the first face whose class a radial sector at
/// one of its common edges contradicts. `classify_edge_faces` classifies a face at the first
/// common edge it meets and floods the class over every face reachable without crossing a
/// common edge, which is sound only when the common edges cut the boundary through (§4.1); an
/// open loop does not show they do. Here the sector is read again at every common edge use of
/// a classified face and its class compared with the face's: a sector that gives the other
/// class proposes that the flood set straddles the other operand's boundary. Only a sector the
/// faces' binormals decide at the edge proposes it ([`edge::find_radial_sector_at_edge`]: every
/// candidate's faces at least 10° apart there; a reading stepped off the edge near tangency is
/// not proved, §4.2, §8), and the refusal rests on a point ([`witness`]): a point of the face
/// stepped off the edge, clear of every tolerance band, that the other operand puts on the
/// other side. A sector not found, one through coincident faces, one into a region whose side
/// is undecided, or one without a witness is no evidence. Union, difference and intersection.
///
/// # Errors
///
/// The B-rep walks'; unported dependencies and cancellations of the sector reading.
fn sector_conflict(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    state: &ManifoldState,
    operation: BooleanOperation,
    faces: &Faces,
) -> Result<Option<SectorConflict>> {
    if !matches!(
        operation,
        BooleanOperation::Union | BooleanOperation::Difference | BooleanOperation::Intersection
    ) {
        return Ok(None);
    }
    // each face's recorded class, kept or deleted; a face in both lists or neither has none
    let classes = |keep: &[FaceId], delete: &[FaceId]| -> BTreeMap<FaceId, Option<bool>> {
        let mut map = BTreeMap::new();
        for (list, kept) in [(keep, true), (delete, false)] {
            for &f in list {
                map.entry(f)
                    .and_modify(|c: &mut Option<bool>| {
                        if *c != Some(kept) {
                            *c = None;
                        }
                    })
                    .or_insert(Some(kept));
            }
        }
        map
    };
    let (primary_classes, other_classes) = (
        classes(&faces.keep, &faces.delete),
        classes(&faces.other_keep, &faces.other_delete),
    );
    let class_of = |in_other: bool, f: FaceId| -> Option<bool> {
        let map = if in_other {
            &other_classes
        } else {
            &primary_classes
        };
        map.get(&f).copied().flatten()
    };
    let pairs: Vec<(EdgeId, EdgeId)> = state
        .edges
        .iter()
        .copied()
        .zip(state.other_edges.iter().copied())
        .collect();
    for (edge_id, other_edge) in pairs {
        for in_other in [false, true] {
            let edgeuses = if in_other {
                edge::edgeuses(other, other_edge, None, None)?
            } else {
                edge::edgeuses(primary, edge_id, None, None)?
            };
            for &edgeuse in edgeuses.iter().step_by(2) {
                let source: &Brep = if in_other { other } else { primary };
                if eu::is_shell_edgeuse(source, edgeuse)? {
                    continue;
                }
                let Some(face) = eu::face(source, edgeuse)? else {
                    continue;
                };
                let Some(recorded) = class_of(in_other, face) else {
                    continue;
                };
                let sector = if in_other {
                    ignored(edge::find_radial_sector_at_edge(
                        kernels.primary,
                        primary,
                        edge_id,
                        Some(&mut *other),
                        edgeuse,
                        OrientType::Same,
                    ))?
                } else {
                    ignored(edge::find_radial_sector_at_edge(
                        kernels.other(),
                        other,
                        other_edge,
                        Some(&mut *primary),
                        edgeuse,
                        OrientType::Same,
                    ))?
                };
                let Some(radial) = sector.flatten() else {
                    continue;
                };
                let opposite: &Brep = if in_other { primary } else { other };
                let Some(shell) = eu::shell(opposite, radial)? else {
                    continue;
                };
                let Some(region) = eu::shell_region(opposite, shell)? else {
                    continue;
                };
                let Some(is_void) = decided_void(opposite, region)? else {
                    continue;
                };
                if region_keep(operation, in_other, is_void, None).is_some_and(|k| k != recorded)
                    && witness(
                        kernels,
                        primary,
                        other,
                        in_other,
                        face,
                        edgeuse,
                        (edge_id, other_edge),
                        operation,
                        recorded,
                    )?
                {
                    return Ok(Some(SectorConflict {
                        face,
                        edge: if in_other { other_edge } else { edge_id },
                        in_other,
                    }));
                }
            }
        }
    }
    Ok(None)
}

/// Not upstream (#23570): whether a point of `face` (of the operand `in_other` names), stepped
/// off its common edge at `edgeuse` along the face's binormal, witnesses the other class than
/// the face's recorded one (`recorded`, kept): the point lies on the face itself, clear of its
/// boundary's tolerance band (classified to the face, not to an edge or vertex of it); the
/// other operand classifies it strictly inside a region, not on its boundary; and that region
/// gives the other class. The step is `tau / sin(10 deg)`, `tau` the two mated edges' tolerances
/// summed: the at-edge sector the caller read has every face at least 10 deg from the face, so
/// at that distance the face's point is clear of the other operand's faces at the edge, to
/// first order. A sector reading only proposes where to look; the refusal rests on the point
/// (the edge neighbourhood is a wedge only at a radius above the tolerance: Tilove, Requicha and
/// Voelcker). Tried at the sector's edge points in its order; a step or a classification that
/// fails, or is undecided, is no witness. It runs inside [`open_loop_evidence`], which puts both
/// B-reps back as they were.
///
/// # Errors
///
/// The B-rep walks'; unported dependencies and cancellations of the readings.
#[allow(clippy::too_many_arguments)]
fn witness(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    in_other: bool,
    face: FaceId,
    edgeuse: crate::topology::EdgeuseId,
    (edge_id, other_edge): (EdgeId, EdgeId),
    operation: BooleanOperation,
    recorded: bool,
) -> Result<bool> {
    use crate::geom::tol::zone_tol3d;
    use crate::intersect::point_class::PointClassification;
    use crate::query::face::p1::{point_3d_classify_at, Point3dClassifyOptions};
    use crate::topology::edgeuse::p2::{evaluate_binormal_step_off, StepOffOptions};
    let (source_k, opposite_k): (&Kernel, &Kernel) = if in_other {
        (kernels.other(), &*kernels.primary)
    } else {
        (&*kernels.primary, kernels.other())
    };
    let (source, opposite, edge) = if in_other {
        (other, primary, other_edge)
    } else {
        (primary, other, edge_id)
    };
    let mated = if in_other { edge_id } else { other_edge };
    let tau = source.edge(edge)?.tolerance + opposite.edge(mated)?.tolerance;
    let step = tau / det::sin(crate::query::edge::SECTOR_CLEAR_ANGLE);
    if !(step.is_finite() && step > 0.0) {
        return Ok(false);
    }
    let interval = source.edge(edge)?.interval;
    let options = StepOffOptions {
        ok_to_make_uv_trim_curve: false,
        ..StepOffOptions::default()
    };
    let query = BrepQuery::of_brep(opposite);
    for ii in 0u32..10 {
        let t = if ii == 0 { 0.5 } else { f64::from(ii) / 11.0 };
        let on_face = (|| -> Result<Option<Point3>> {
            let Some(q) = ignored(evaluate_binormal_step_off(
                source_k,
                source,
                edgeuse,
                interval.evaluate(t),
                step,
                &options,
            ))?
            else {
                return Ok(None);
            };
            let mut pc = PointClassification::new(zone_tol3d(source_k, tau));
            let at = ignored(point_3d_classify_at(
                source_k,
                source,
                face,
                q.point,
                tau,
                true,
                &mut pc,
                Point3dClassifyOptions::default(),
            ))?
            .flatten();
            Ok((at.is_some() && pc.point_class() == PointClassType::Face).then_some(q.point))
        })();
        let Some(q) = on_face? else {
            continue;
        };
        let Some(located) = ignored(p1::classify_point_editing_disabled(
            opposite_k, &query, opposite, q, tau, true,
        ))?
        else {
            continue;
        };
        if located.point_class() != PointClassType::Region {
            continue;
        }
        let Some(EntityRef::Region(region)) = located.object() else {
            continue;
        };
        let Some(is_void) = decided_void(opposite, region)? else {
            continue;
        };
        if region_keep(operation, in_other, is_void, None).is_some_and(|k| k != recorded) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Not upstream (#18235): where face `f` of `source` is a strip of a wall of `opposite` that
/// it crosses by a hair past the contact tolerance, its distance from that wall proved within
/// the tolerance ([`strip_witness`], docs/booleans.md §6), the region of `opposite` it lies in:
/// the region of the point just inside that wall, classified with the boundary solve. `None`
/// where `f` is no such strip, or the point finds no region. A band between the two circles two
/// coaxial surfaces of revolution cross in is read the same way (#29896, #34750).
///
/// # Errors
///
/// Those of [`strip_witness`]; a cancellation or an unported step of the classification.
fn strip_region(
    source_k: &Kernel,
    opposite_k: &Kernel,
    source: &Brep,
    f: FaceId,
    opposite: &mut Brep,
) -> Result<Option<RegionId>> {
    let Some(witness) = strip_witness(source_k, source, f, opposite)? else {
        return Ok(None);
    };
    let query = BrepQuery::of_brep(opposite);
    let located = ignored(p1::classify_point_editing_disabled(
        opposite_k,
        &query,
        opposite,
        witness,
        crate::math::EFF_ZERO,
        true,
    ))?;
    Ok(match located {
        Some(c) if c.point_class() == PointClassType::Region => match c.object() {
            Some(EntityRef::Region(r)) => Some(r),
            _ => None,
        },
        _ => None,
    })
}

/// Not upstream: whether face `f` of `source` leaves every one of its edges tangent to a face of
/// `opposite`: a point stepped into it from the middle of each edge (a twentieth of the face's
/// extent) lies on a face of `opposite` whose normal is within
/// [`crate::query::edge::SECTOR_CLEAR_ANGLE`] of the face's. That is how the caps of two balls
/// overlapping by a little more than a face tolerance meet the other ball along their rim, and
/// only such a face is placed by its inside ([`p1::face_inside_region`]) in
/// [`classify_remaining`]: a face whose edges lie on the other body's boundary for another reason
/// (an edge of it shared with a coincident face, a face crossing the other's at an angle) is
/// left to the rest of the classification, as before. `false` where any step, classification,
/// drop or evaluation does not answer.
///
/// # Errors
///
/// A cancellation or an unported step of the classifications and evaluations.
fn touches_tangentially(
    source_k: &Kernel,
    opposite_k: &Kernel,
    query: &BrepQuery<'_>,
    source: &Brep,
    f: FaceId,
    opposite: &mut Brep,
) -> Result<bool> {
    use crate::geom::global_solver::SolverOperation;
    use crate::nurbs::knots::Side;
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::edgeuse::p2::{evaluate_binormal_step_off, StepOffOptions};
    let Some(surface) = source.face(f)?.surface.as_ref() else {
        return Ok(false);
    };
    let edges = traverser::face_edges(source, f)?;
    let mut extent = Extent3d::new();
    for &e in &edges {
        let record = source.edge(e)?;
        let Some(curve) = record.curve.as_ref() else {
            return Ok(false);
        };
        for ii in 0..=8u32 {
            extent.add_point(
                curve.evaluate_point(source_k, record.interval.evaluate(f64::from(ii) / 8.0))?,
            );
        }
    }
    let size = if extent.is_defined() {
        (extent.max() - extent.min()).length()
    } else {
        0.0
    };
    if edges.is_empty() || !(size.is_finite() && size > 0.0) {
        return Ok(false);
    }
    let cos_clear = det::cos(crate::query::edge::SECTOR_CLEAR_ANGLE);
    let options = StepOffOptions {
        ok_to_make_uv_trim_curve: false,
        ..StepOffOptions::default()
    };
    let mut scratch = source.clone_sharing_surface_caches();
    for &e in &edges {
        let Some(edgeuse) = edge::edgeuse_of_face(source, e, Some(f))? else {
            return Ok(false);
        };
        let interval = source.edge(e)?.interval;
        let Some(q) = ignored(evaluate_binormal_step_off(
            source_k,
            &mut scratch,
            edgeuse,
            interval.evaluate(0.5),
            0.05 * size,
            &options,
        ))?
        else {
            return Ok(false);
        };
        let Some(located) = ignored(p1::classify_point_editing_disabled(
            opposite_k,
            query,
            opposite,
            q.point,
            crate::math::EFF_ZERO,
            true,
        ))?
        else {
            return Ok(false);
        };
        let (PointClassType::Face, Some(EntityRef::Face(g))) =
            (located.point_class(), located.object())
        else {
            return Ok(false);
        };
        let Some(other_surface) = opposite.face(g)?.surface.as_ref() else {
            return Ok(false);
        };
        let domain = other_surface.natural_uv_domain_with_nurb(opposite_k)?;
        let Some(drop) = ignored(other_surface.drop_point::<NoObject>(
            opposite_k,
            q.point,
            &domain,
            &DropPointOptions {
                operation: SolverOperation::Normalize,
                ..DropPointOptions::default()
            },
        ))?
        else {
            return Ok(false);
        };
        if !drop.success {
            return Ok(false);
        }
        let Some(normal) = ignored(other_surface.evaluate_normal(
            opposite_k,
            drop.result_uv,
            Side::Left,
            Side::Left,
        ))?
        else {
            return Ok(false);
        };
        let Some(own) = ignored(surface.evaluate_normal(source_k, q.uv, Side::Left, Side::Left))?
        else {
            return Ok(false);
        };
        let along = normal.unitize_or_z().dot(own.unitize_or_z());
        if along.is_nan() || along.abs() < cos_clear {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Not upstream: whether face `f` of `source`, which [`classify_remaining`] could not place
/// in a region of `opposite` (every edge point it tried lies on `opposite`'s boundary), lies
/// on a face of `opposite` over its whole extent, the two a coincident pair that `operation`
/// deletes ([`coincident_keep`]). Two balls that overlap by less than the intersection
/// tolerance meet in a lens whose two caps lie within the tolerance of each other everywhere:
/// each cap's one edge, the rim, is on the other ball, and so is every point of it. Read as a
/// coincident pair bounding material on opposite sides, the intersection and the union delete
/// both caps, the intersection leaving nothing (a lens thinner than the tolerance) and the
/// union the two balls joined at the rim; left unclassified, both stayed with no material
/// between them and the result was refused (`ResultBoundsNoMaterial`).
///
/// The face is read over its whole extent: at a 5 × 5 grid of its surface parameters across
/// its UV domain, the middle among them, that lie inside its trims, and at points stepped into
/// it from each edge (a twentieth, three twentieths and three tenths of its extent, at a
/// quarter, half and three quarters along). At least one grid point must lie inside the face.
/// Every sample inside must classify to a face of `opposite` whose normal there is within
/// [`crate::query::edge::SECTOR_CLEAR_ANGLE`] of the face's, read with the face uses pointing
/// the same way, and the pair must read as deleted. The reading fails closed: a step off an
/// edge, a classification, a drop onto the other surface or an evaluation that does not give
/// its answer, a sample in a region, on an edge or a vertex, a normal not parallel, or a pair
/// the operation keeps (keeping one of the two needs the coincidence repair) leaves the face
/// unclassified, as before.
///
/// Only analytic surfaces are read so, the face's and every partner's (a plane, a cone or
/// cylinder, a sphere or a torus): the distance from one to the other is then a smooth
/// function of low order over the face, which no fold or ripple between the samples can
/// take past the tolerance unseen, as a free-form surface's can. A free-form face, or a
/// sample on a free-form face of `opposite`, leaves the face unclassified, as before.
///
/// # Errors
///
/// A cancellation or an unported step of the classifications and evaluations.
fn on_boundary_pair_deleted(
    source_k: &Kernel,
    opposite_k: &Kernel,
    query: &BrepQuery<'_>,
    source: &Brep,
    f: FaceId,
    opposite: &mut Brep,
    operation: BooleanOperation,
) -> Result<bool> {
    use crate::geom::global_solver::SolverOperation;
    use crate::intersect::point_class::PointClassification;
    use crate::math::Point2;
    use crate::nurbs::knots::Side;
    use crate::query::face::p1::{point_3d_classify_at, Point3dClassifyOptions};
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::edgeuse::p2::{evaluate_binormal_step_off, StepOffOptions};
    if !matches!(
        operation,
        BooleanOperation::Union | BooleanOperation::Intersection | BooleanOperation::Difference
    ) {
        return Ok(false);
    }
    // the face use whose normal is the surface's
    let (fu_a, fu_b) = face::faceuses(source, f)?;
    let mut source_fu = None;
    for fu in [fu_a, fu_b].into_iter().flatten() {
        if eu::faceuse_orientation(source, fu)? == OrientType::Same {
            source_fu = Some(fu);
        }
    }
    let Some(source_fu) = source_fu else {
        return Ok(false);
    };
    let Some(surface) = source.face(f)?.surface.as_ref() else {
        return Ok(false);
    };
    if !analytic_surface(surface) {
        return Ok(false);
    }
    let uv_domain = source.face(f)?.uv_domain;
    let edges = traverser::face_edges(source, f)?;
    // the face's extent, from points along its edges
    let mut extent = Extent3d::new();
    for &e in &edges {
        let record = source.edge(e)?;
        let Some(curve) = record.curve.as_ref() else {
            return Ok(false);
        };
        for ii in 0..=8u32 {
            let p =
                curve.evaluate_point(source_k, record.interval.evaluate(f64::from(ii) / 8.0))?;
            extent.add_point(p);
        }
    }
    let size = if extent.is_defined() {
        (extent.max() - extent.min()).length()
    } else {
        0.0
    };
    if !(size.is_finite() && size > 0.0) {
        return Ok(false);
    }
    let tau = source.face(f)?.tolerance;
    let mut scratch = source.clone_sharing_surface_caches();
    // the samples: surface parameters on the face, inside its trims
    let mut samples: Vec<Point2> = Vec::new();
    let inside = |scratch: &mut Brep, point: Point3| -> Result<Option<bool>> {
        let mut pc = PointClassification::new(tau);
        Ok(ignored(point_3d_classify_at(
            source_k,
            scratch,
            f,
            point,
            tau,
            true,
            &mut pc,
            Point3dClassifyOptions::default(),
        ))?
        .map(|at| at.is_some() && pc.point_class() == PointClassType::Face))
    };
    let mut on_grid = 0usize;
    for iu in 0..5u32 {
        for iv in 0..5u32 {
            let (fu, fv) = ((f64::from(iu) + 0.5) / 5.0, (f64::from(iv) + 0.5) / 5.0);
            let uv = uv_domain.evaluate(fu, fv);
            let Some(point) = ignored(surface.evaluate_point(source_k, uv))? else {
                return Ok(false);
            };
            match inside(&mut scratch, point)? {
                None => return Ok(false),
                Some(false) => {}
                Some(true) => {
                    on_grid += 1;
                    samples.push(uv);
                }
            }
        }
    }
    if on_grid == 0 {
        return Ok(false);
    }
    let options = StepOffOptions {
        ok_to_make_uv_trim_curve: false,
        ..StepOffOptions::default()
    };
    for &e in &edges {
        let Some(edgeuse) = edge::edgeuse_of_face(source, e, Some(f))? else {
            return Ok(false);
        };
        let interval = source.edge(e)?.interval;
        for t in [0.25, 0.5, 0.75] {
            for fraction in [0.05, 0.15, 0.3] {
                let Some(q) = ignored(evaluate_binormal_step_off(
                    source_k,
                    &mut scratch,
                    edgeuse,
                    interval.evaluate(t),
                    fraction * size,
                    &options,
                ))?
                else {
                    return Ok(false);
                };
                match inside(&mut scratch, q.point)? {
                    None => return Ok(false),
                    Some(false) => {}
                    Some(true) => samples.push(q.uv),
                }
            }
        }
    }
    let cos_clear = det::cos(crate::query::edge::SECTOR_CLEAR_ANGLE);
    let pf_regions = region_pair(source, source_fu)?;
    for uv in samples {
        let Some(point) = ignored(surface.evaluate_point(source_k, uv))? else {
            return Ok(false);
        };
        let Some(source_normal) =
            ignored(surface.evaluate_normal(source_k, uv, Side::Left, Side::Left))?
        else {
            return Ok(false);
        };
        let source_normal = source_normal.unitize_or_z();
        let Some(located) = ignored(p1::classify_point_editing_disabled(
            opposite_k,
            query,
            opposite,
            point,
            crate::math::EFF_ZERO,
            true,
        ))?
        else {
            return Ok(false);
        };
        let (PointClassType::Face, Some(EntityRef::Face(g))) =
            (located.point_class(), located.object())
        else {
            return Ok(false);
        };
        let Some(other_surface) = opposite.face(g)?.surface.as_ref() else {
            return Ok(false);
        };
        if !analytic_surface(other_surface) {
            return Ok(false);
        }
        let domain = other_surface.natural_uv_domain_with_nurb(opposite_k)?;
        let Some(drop) = ignored(other_surface.drop_point::<NoObject>(
            opposite_k,
            point,
            &domain,
            &DropPointOptions {
                operation: SolverOperation::Normalize,
                ..DropPointOptions::default()
            },
        ))?
        else {
            return Ok(false);
        };
        if !drop.success {
            return Ok(false);
        }
        let Some(normal) = ignored(other_surface.evaluate_normal(
            opposite_k,
            drop.result_uv,
            Side::Left,
            Side::Left,
        ))?
        else {
            return Ok(false);
        };
        let along = normal.unitize_or_z().dot(source_normal);
        if along.is_nan() || along.abs() < cos_clear {
            return Ok(false);
        }
        // the face use of `g` whose normal points the way the source face use's does
        let (fu_a, fu_b) = face::faceuses(opposite, g)?;
        let wanted = if along > 0.0 {
            OrientType::Same
        } else {
            OrientType::Opposite
        };
        let mut found = None;
        for fu in [fu_a, fu_b].into_iter().flatten() {
            if eu::faceuse_orientation(opposite, fu)? == wanted {
                found = Some(fu);
            }
        }
        let Some(opposite_fu) = found else {
            return Ok(false);
        };
        let of_regions = region_pair(opposite, opposite_fu)?;
        let first_equal = void(source, pf_regions.0)? == void(opposite, of_regions.0)?;
        let second_equal = void(source, pf_regions.1)? == void(opposite, of_regions.1)?;
        let same_side = first_equal && second_equal;
        let non_solid = first_equal && !second_equal;
        if coincident_keep(operation, same_side, non_solid, None) != Some(false) {
            return Ok(false);
        }
    }
    Ok(true)
}

fn classify_remaining(
    kernels: &BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    state: &mut ManifoldState,
    operation: BooleanOperation,
    marks: (MarkType, MarkType),
    faces: &mut Faces,
) -> Result<[Vec<FaceId>; 2]> {
    let mut candidates: [Vec<FaceId>; 2] = Default::default();
    for (pending, reverse) in candidates.iter_mut().zip([false, true]) {
        let (source, opposite, source_marks, source_k, opposite_k, mark) = if reverse {
            (
                &*other,
                &mut *primary,
                &mut state.other_marks,
                kernels.other(),
                &*kernels.primary,
                marks.1,
            )
        } else {
            (
                &*primary,
                &mut *other,
                &mut state.primary_marks,
                &*kernels.primary,
                kernels.other(),
                marks.0,
            )
        };
        // The pass only reads `opposite`, so one query (and its cache) serves every face;
        // its geometry owners named by `opposite`'s naming scheme and proven owners.
        let query = BrepQuery::of_brep(opposite);
        // Capture eligibility before this pass floods its traversal marks. A marked
        // face without a list entry can be intentional (e.g. an offset merge),
        // whereas an unmarked component is this pass's responsibility.
        for f in bp::faces(source, None)? {
            if !source_marks.is_marked(source_k, Entity::Face(f), mark) {
                pending.push(f);
            }
        }
        for &f in pending.iter() {
            if source_marks.is_marked(source_k, Entity::Face(f), mark) {
                continue;
            }
            if !reverse
                && matches!(
                    operation,
                    BooleanOperation::ExclusiveOr
                        | BooleanOperation::Merge
                        | BooleanOperation::PartialMerge
                )
            {
                faces.keep.push(f);
                continue;
            }
            let mut collected = Vec::new();
            if !reverse {
                traverser::collect_faces(
                    source_k,
                    source,
                    source_marks,
                    Some(f),
                    mark,
                    &mut collected,
                    None,
                    None,
                )?;
                if operation == BooleanOperation::ExtractSeparate {
                    faces.primary_sets.push(collected);
                    continue;
                }
            }
            let edges = traverser::face_edges(source, f)?;
            // Not upstream (#18235): a strip of a wall that crosses a parallel wall of
            // `opposite` by a hair past the contact tolerance has its edge points on
            // `opposite`'s boundary, which says nothing of its side; where its distance from
            // that wall is proved within the tolerance it takes the class of the material just
            // inside the wall (`strip_region`), before any edge point is tried.
            let mut region = strip_region(source_k, opposite_k, source, f, opposite)?;
            for &edge_id in &edges {
                if region.is_some() {
                    break;
                }
                let e = source.edge(edge_id)?;
                let curve = e
                    .curve
                    .as_ref()
                    .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::EdgeWithoutCurve))?;
                let point = curve.evaluate_point(
                    source_k,
                    e.interval
                        .evaluate(if reverse { 0.456789 } else { 0.45678 }),
                )?;
                // Upstream ignores a failed `Point3DClassify` and tries the next edge.
                // Not upstream (#6472): the boundary solve runs first, so a point on a
                // vertex, edge or face of `opposite` classifies to that entity, not to a
                // region, and the next edge is tried: a point on the other B-rep's boundary
                // says nothing about the side the face lies on, and a ray fired from it
                // along an edge of that boundary (lying in its coplanar faces) can miss its
                // start and report the region beyond.
                let located = ignored(p1::classify_point_editing_disabled(
                    opposite_k,
                    &query,
                    opposite,
                    point,
                    crate::math::EFF_ZERO,
                    true,
                ))?;
                let Some(classification) = located else {
                    continue;
                };
                // The other pass checks PC_REGION; the primary pass only casts
                // GetObject(). These are caller decisions, not query behaviour.
                if reverse && classification.point_class() != PointClassType::Region {
                    continue;
                }
                if let Some(EntityRef::Region(r)) = classification.object() {
                    region = Some(r);
                    break;
                }
            }
            // Not upstream: a face whose every edge point lies on `opposite`'s boundary, and
            // which leaves its edges tangent to a face of `opposite` (`touches_tangentially`),
            // takes the region its inside lies in (`p1::face_inside_region`).
            if region.is_none()
                && touches_tangentially(source_k, opposite_k, &query, source, f, opposite)?
            {
                region = p1::face_inside_region(opposite_k, &query, opposite, source, f)?;
            }
            let Some(region) = region else {
                // Not upstream: a face whose every edge point lies on `opposite`'s boundary
                // and whose inside lies on a face of `opposite` within the tolerance, the two
                // a coincident pair the operation deletes (`on_boundary_pair_deleted`).
                if on_boundary_pair_deleted(
                    source_k, opposite_k, &query, source, f, opposite, operation,
                )? {
                    if reverse {
                        traverser::collect_faces(
                            source_k,
                            source,
                            source_marks,
                            Some(f),
                            mark,
                            &mut collected,
                            None,
                            None,
                        )?;
                        faces.other_delete.extend(collected);
                    } else {
                        faces.delete.extend(collected);
                    }
                }
                continue;
            };
            if reverse {
                traverser::collect_faces(
                    source_k,
                    source,
                    source_marks,
                    Some(f),
                    mark,
                    &mut collected,
                    None,
                    None,
                )?;
                if operation == BooleanOperation::ExtractSeparate {
                    faces.other_sets.push(collected.clone());
                }
            }
            if let Some(keep) = region_keep(operation, reverse, void(opposite, region)? != 0, None)
            {
                match (reverse, keep) {
                    (false, true) => faces.keep.extend(collected),
                    (false, false) => faces.delete.extend(collected),
                    (true, true) => faces.other_keep.extend(collected),
                    (true, false) => faces.other_delete.extend(collected),
                }
            }
        }
    }
    Ok(candidates)
}

/// Complete only components the remaining-face pass attempted: boundary-only
/// edge samples can leave its flood component marked but undecided. Faces marked
/// by earlier construction/classification stages are deliberately excluded.
/// Differences only: a union or an intersection keeps the earlier passes'
/// selection, where an undecided face of the primary stays and one of the other
/// operand is not copied.
pub fn decide_live_faces(
    kernels: &BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    operation: BooleanOperation,
    faces: &mut Faces,
    candidates: &[Vec<FaceId>; 2],
) -> Result<()> {
    if operation != BooleanOperation::Difference {
        return Ok(());
    }
    for (pending, reverse) in candidates.iter().zip([false, true]) {
        let (source, opposite, source_k, opposite_k, keep, delete) = if reverse {
            (
                &mut *other,
                &mut *primary,
                kernels.other(),
                &*kernels.primary,
                &mut faces.other_keep,
                &mut faces.other_delete,
            )
        } else {
            (
                &mut *primary,
                &mut *other,
                &*kernels.primary,
                kernels.other(),
                &mut faces.keep,
                &mut faces.delete,
            )
        };
        let pending: Vec<_> = pending
            .iter()
            .copied()
            .filter(|f| !keep.contains(f) && !delete.contains(f))
            .collect();
        if pending.is_empty() {
            continue;
        }
        // Editing-disabled queries may still populate lazy caches. The extra
        // classification must leave the opposite operand, including caches,
        // untouched, even when it supplies no decision.
        opposite.with_rollback_untouched(
            |opposite| {
                let query = BrepQuery::of_brep(opposite);
                for &f in &pending {
                    let Some(point) = ignored(face::calculate_an_internal_point_snapshot(
                        source_k, source, f,
                    ))?
                    else {
                        continue;
                    };
                    let Some(located) = ignored(p1::classify_point_editing_disabled(
                        opposite_k,
                        &query,
                        opposite,
                        point,
                        crate::math::EFF_ZERO,
                        true,
                    ))?
                    else {
                        continue;
                    };
                    let decision = match located.object() {
                        Some(EntityRef::Region(r)) => ignored(decided_void(opposite, r))?
                            .flatten()
                            .and_then(|is_void| region_keep(operation, reverse, is_void, None)),
                        Some(EntityRef::Face(partner)) => {
                            if ignored(p1::faces_coincide(source_k, source, f, opposite, partner))?
                                != Some(true)
                            {
                                continue;
                            }
                            // Align the two pairs of region sides by their oriented normals,
                            // then use the same coincident-face truth table as radial sectors.
                            let Some((a, an)) =
                                ignored(interior_face_sides(source_k, source, f, point))?
                            else {
                                continue;
                            };
                            let Some((mut b, bn)) =
                                ignored(interior_face_sides(opposite_k, opposite, partner, point))?
                            else {
                                continue;
                            };
                            // `faces_coincide` expects a pair a radial sector found
                            // coincident, and reads any spline pair as one. Faces that
                            // cross at this point are not one.
                            let along = an.unitize_or_z().dot(bn.unitize_or_z());
                            if along.abs() < det::cos(crate::query::edge::SECTOR_CLEAR_ANGLE) {
                                continue;
                            }
                            if along < 0.0 {
                                b = (b.1, b.0);
                            }
                            let (Some(a0), Some(a1), Some(b0), Some(b1)) = (
                                ignored(decided_void(source, a.0))?.flatten(),
                                ignored(decided_void(source, a.1))?.flatten(),
                                ignored(decided_void(opposite, b.0))?.flatten(),
                                ignored(decided_void(opposite, b.1))?.flatten(),
                            ) else {
                                continue;
                            };
                            let first_equal = a0 == b0;
                            let second_equal = a1 == b1;
                            coincident_keep(
                                operation,
                                first_equal && second_equal,
                                first_equal && !second_equal,
                                None,
                            )
                        }
                        _ => None,
                    };
                    // An inconclusive extra query supplies no decision, just as an
                    // inconclusive edge query did. It is not a new reason to refuse.
                    let Some(decision) = decision else {
                        continue;
                    };
                    if decision {
                        keep.push(f);
                    } else {
                        delete.push(f);
                    }
                }
                Ok(())
            },
            |_| false,
        )?;
    }
    Ok(())
}

fn classify_other_region_split(
    k: &Kernel,
    primary: &Brep,
    other: &Brep,
    old_region: RegionId,
    new_region: RegionId,
    new_face: FaceId,
    other_face: FaceId,
    copied_faces: &BTreeSet<FaceId>,
) -> Result<OtherRegionSplit> {
    let Some(other_inf) = other.infinite_region() else {
        return Ok(OtherRegionSplit::Opaque);
    };
    let (Some(up_new), Some(up_other)) = (
        face::upward_faceuse(primary, new_face)?,
        face::upward_faceuse(other, other_face)?,
    ) else {
        return Ok(OtherRegionSplit::Opaque);
    };
    let (r1, r2) = region_pair(primary, up_new)?;
    let (o1, o2) = region_pair(other, up_other)?;
    let (r_in, r_out) = if o1 != other_inf && o2 == other_inf {
        (r1, r2)
    } else if o2 != other_inf && o1 == other_inf {
        (r2, r1)
    } else {
        return Ok(OtherRegionSplit::Opaque);
    };
    if !((r_in == old_region && r_out == new_region) || (r_in == new_region && r_out == old_region))
    {
        return Ok(OtherRegionSplit::Opaque);
    }
    let shells = &primary.region(r_in)?.shells;
    if shells.len() != 1 {
        return Ok(OtherRegionSplit::Opaque);
    }
    let Some(&shell_in) = shells.first() else {
        return Ok(OtherRegionSplit::Opaque);
    };
    let shell_rec = primary.shell(shell_in)?;
    if !shell_rec.is_faceuse_shell() {
        return Ok(OtherRegionSplit::Opaque);
    }
    let faceuses = shell_rec.get_faceuses()?;
    if faceuses.is_empty() {
        return Ok(OtherRegionSplit::Opaque);
    }
    let mut interior_bbox = Extent3d::new();
    let mut max_tol = primary.tolerance().max(other.tolerance());
    let mut seen_faces = BTreeSet::new();
    for fu in faceuses {
        let Some(face_id) = eu::faceuse_face(primary, fu)? else {
            return Ok(OtherRegionSplit::Opaque);
        };
        if !copied_faces.contains(&face_id) {
            return Ok(OtherRegionSplit::Opaque);
        }
        if !seen_faces.insert(face_id) {
            continue;
        }
        let mut fbox = qf1::calculate_bounding_box(k, primary, face_id, false)?;
        if let Some(surface) = primary.face(face_id)?.surface.as_ref() {
            if let Some(def) = surface.procedural_definition() {
                let bound = def.bound();
                if bound.is_finite() && bound >= 0.0 {
                    fbox.expand_absolute(bound);
                } else {
                    return Ok(OtherRegionSplit::Opaque);
                }
            } else if surface.net_is_fitted() {
                return Ok(OtherRegionSplit::Opaque);
            }
        } else {
            return Ok(OtherRegionSplit::Opaque);
        }
        let ftol = face::tolerance(primary, face_id)?;
        max_tol = max_tol.max(ftol);
        fbox.expand_absolute(ftol);
        interior_bbox = interior_bbox.union(&fbox);
    }
    if !interior_bbox.is_defined()
        || !interior_bbox.is_bounded()
        || interior_bbox.has_negative_volume()
    {
        return Ok(OtherRegionSplit::Opaque);
    }
    interior_bbox.expand_absolute(4.0 * max_tol);
    Ok(OtherRegionSplit::ExcludedInterior {
        exterior: r_out,
        interior_bbox,
    })
}

fn make_other_faces(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    intersector: &mut impl ManifoldIntersector,
    attributes: &mut AttributeStore,
    operation: BooleanOperation,
    faces: &Faces,
) -> Result<()> {
    let (_, mated_other_edges) = intersector.common_edges(primary, other)?;
    let initial_mated: BTreeSet<EdgeId> = mated_other_edges.into_iter().collect();
    let seeds = outer_disjoint_seeds(other, &faces.other_keep, &initial_mated)?;

    // Pre-classify every outermost disjoint seed face once against the unmutated `primary`
    // using a single shared `BrepQuery`, avoiding O(S) full `make_brep_cache` rebuilds.
    // Skip when fewer than 2 disjoint seeds exist (a single seed builds `BrepQuery` once anyway).
    let mut preclassified: BTreeMap<FaceId, (RegionId, Point3)> = BTreeMap::new();
    if seeds.len() >= 2 {
        let query = BrepQuery::of_brep(primary);
        for &seed in &seeds {
            if let Some(fu1) = face::faceuses(other, seed)?.0 {
                if let Some(hit) = p1::classify_unmated_other_face_with_query(
                    kernels.primary,
                    primary,
                    other,
                    fu1,
                    &query,
                )? {
                    preclassified.insert(seed, hit);
                }
            }
        }
    }

    let mut copied_faces: BTreeSet<FaceId> = BTreeSet::new();
    let mut region_splits: BTreeMap<RegionId, Vec<(usize, OtherRegionSplit)>> = BTreeMap::new();
    let mut split_epoch = 0usize;
    let mut all_opaque = false;

    for &f in &faces.other_keep {
        let (fu1, fu2) = face::faceuses(other, f)?;
        let [fu1, fu2] = [fu1, fu2].map(|fu| {
            linked(
                fu,
                BooleanStage::Merge,
                "an other face kept by the Boolean has not both of its face uses, though the \
                 kernel keeps every face with a pair",
            )
        });
        let (fu1, fu2) = (fu1?, fu2?);
        let original = if let Some(r) = kept_patch_region(primary, operation, faces, f)? {
            Some(r)
        } else if all_opaque {
            intersector.find_region_of_other_face_with_void(
                kernels.primary,
                primary,
                other,
                fu1,
                other_keep_void(operation),
            )?
        } else if let Some(&(r0, pt)) = preclassified.get(&f) {
            if let Some(r) = resolve_preclassified_region(r0, pt, &region_splits) {
                Some(r)
            } else {
                intersector.find_region_of_other_face_with_void(
                    kernels.primary,
                    primary,
                    other,
                    fu1,
                    other_keep_void(operation),
                )?
            }
        } else {
            intersector.find_region_of_other_face_with_void(
                kernels.primary,
                primary,
                other,
                fu1,
                other_keep_void(operation),
            )?
        };
        let original_void = if let Some(r) = original {
            void(primary, r)?
        } else {
            0
        };
        let regions_before = if preclassified.is_empty() || all_opaque {
            0
        } else {
            bp::regions(primary, None)?.len()
        };
        let made = if matches!(
            operation,
            BooleanOperation::Union
                | BooleanOperation::Intersection
                | BooleanOperation::Difference
                | BooleanOperation::PartialMerge
                | BooleanOperation::Merge
                | BooleanOperation::ExclusiveOr
                | BooleanOperation::Slice
        ) {
            intersector.make_faceuse(kernels, primary, other, attributes, fu1, original)?
        } else {
            MadeFaceuse::default()
        };
        if !preclassified.is_empty() && !all_opaque {
            copied_faces.extend(made.faces.iter().copied());
            let regions_after = bp::regions(primary, None)?.len();
            let expected_after = regions_before + usize::from(made.new_region.is_some());
            if regions_after != expected_after {
                all_opaque = true;
            } else if let (Some(old_r), Some(new_r)) = (made.old_region, made.new_region) {
                let split = if made.faces.len() == 1 {
                    if let Some(&new_face) = made.faces.first() {
                        classify_other_region_split(
                            kernels.primary,
                            primary,
                            other,
                            old_r,
                            new_r,
                            new_face,
                            f,
                            &copied_faces,
                        )?
                    } else {
                        OtherRegionSplit::Opaque
                    }
                } else {
                    OtherRegionSplit::Opaque
                };
                region_splits
                    .entry(old_r)
                    .or_default()
                    .push((split_epoch, split));
                split_epoch += 1;
            }
        }
        if let (Some(new_region), Some(_)) = (made.new_region, original) {
            let old = linked(
                made.old_region,
                BooleanStage::Merge,
                "the face made from the other face split a region but names no old region, \
                 though making the face reports the region it splits",
            )?;
            if void(primary, new_region)? != original_void || void(primary, old)? != original_void {
                let changed = if void(primary, old)? == original_void {
                    new_region
                } else {
                    old
                };
                let [region1, region2] = [fu1, fu2].map(|fu| {
                    linked(
                        eu::faceuse_region(other, fu)?,
                        BooleanStage::Merge,
                        "a face use of an other face kept by the Boolean lies in no region, \
                         though the kernel keeps every face use's shell in a region",
                    )
                });
                let other_void1 = void(other, region1?)?;
                let other_void2 = void(other, region2?)?;
                if other_void1 != other_void2 || (other_void1 == 1 && other_void2 == 1) {
                    primary.region_mut(changed)?.set_is_void(original_void);
                }
            }
        }
        if made.new_region.is_some() {
            if let Some(&new_face) = made.faces.first() {
                remember_split(
                    primary,
                    other,
                    intersector,
                    attributes,
                    linked(
                        made.old_region,
                        BooleanStage::Merge,
                        "the face made from the other face split a region but names no old \
                         region, though making the face reports the region it splits",
                    )?,
                    new_face,
                    f,
                )?;
            }
        }
    }
    Ok(())
}

fn find_and_set_infinite(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    shell: Option<crate::topology::ShellId>,
    void_setting: bp::SetRegionVoidType,
    bounding_box: Option<&Extent3d>,
) -> Result<()> {
    // (the query's geometry owners named by `primary`'s naming scheme and proven owners)
    let query = BrepQuery::of_brep(primary);
    crate::topology::brep::p5::find_and_set_infinite_region(
        kernels.primary,
        primary,
        &query,
        shell,
        void_setting,
        bounding_box,
    )
}

/// A non-separating cone patch in the outside region is removable only when its
/// interior lies in open void after omitting the patch. Imprinting has already
/// split faces at boundary crossings, so this class applies to the whole patch.
/// The exact trimmed-surface query checks the remaining boundary too: an on-face,
/// edge or vertex answer is not proof of void on both sides. No offset is needed.
fn void_sided_cone(k: &mut Kernel, b: &mut Brep, f: FaceId) -> Result<bool> {
    use crate::surface::implicit::{AnalyticSupport, Implicit};
    let cone = b.face(f)?.surface.as_ref().and_then(AnalyticSupport::of);
    if !matches!(cone.map(|s| s.implicit()), Some(Implicit::Cone { tan_angle, .. }) if tan_angle != 0.0)
    {
        return Ok(false);
    }
    let sides = face::face_side_regions(b, f)?;
    let Some(infinite) = b.infinite_region() else {
        return Ok(false);
    };
    if sides != [Some(infinite), Some(infinite)] || void(b, infinite)? != 1 {
        return Ok(false);
    }
    let point = face::calculate_an_internal_point(k, b, f)?;
    let (mut without, map) = crate::topology::brep::p3::brep_copy_mapped(k, b)?;
    let Some(EntityRef::Face(copy)) = map.get_at(Some(EntityRef::Face(f)))? else {
        return Ok(false);
    };
    crate::topology::brep::p5::remove_faces(k, &mut without, true, &[copy])?;
    let query = BrepQuery::of_brep(&without);
    let pc = query.point_3d_classify(k, &mut without, point, 0.0, true)?;
    Ok(pc.point_class() == PointClassType::Region
        && pc.object() == without.infinite_region().map(EntityRef::Region))
}

// true means imprint-only or imprint/classify: preserve normal topology and exit.
fn editing_stages(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    intersector: &mut impl ManifoldIntersector,
    state: &mut ManifoldState,
    attributes: &mut AttributeStore,
    options: MergeOptions,
    manifold: bool,
    operation: BooleanOperation,
    lock: &MarkLock,
    faces: &mut Faces,
    orig_slots: [u32; 2],
) -> Result<bool> {
    // Mixed solid/sheet booleans deliberately retain lower-dimensional faces.
    // Record the operand contract before selection and deletion change topology.
    let solid_operands = crate::topology::brep::p2::is_manifold_solid(primary)?
        && crate::topology::brep::p2::is_manifold_solid(other)?;
    let primary_adjacent_solids = adjacent_solid_regions(primary, false, intersector)?;
    let other_adjacent_solids = adjacent_solid_regions(other, true, intersector)?;
    let marks = (lock.mark_type1(), lock.mark_type2());
    let mut settled = false;
    for _ in 0..10 {
        for &f in faces.keep.iter().chain(&faces.delete) {
            if let Some(of) = intersector.face_mate(f) {
                intersector.remove_relationship(f, of)?;
            }
        }
        faces.keep.clear();
        faces.other_keep.clear();
        faces.delete.clear();
        faces.other_delete.clear();
        faces.tangent_patches.clear();
        mark_common(
            kernels,
            primary,
            other,
            state,
            intersector,
            lock,
            manifold,
            attributes,
        )?;
        if operation == BooleanOperation::Imprint || options.imprinting {
            return Ok(true);
        }
        if operation == BooleanOperation::PartialMerge {
            for f in bp::faces(other, None)? {
                if intersector.excluded_surface(other, f)? {
                    state
                        .other_marks
                        .mark(kernels.other(), Entity::Face(f), marks.1);
                }
            }
        }
        refresh_common(intersector, primary, other, state)?;
        if matches!(
            operation,
            BooleanOperation::Union | BooleanOperation::Difference | BooleanOperation::Intersection
        ) {
            mark_edges_beside_common(kernels, primary, other, state, marks)?;
        }
        let mut done = true;
        // A snapshot is required: coincidence repair can invalidate the current
        // common-edge lists and forces a new outer iteration before continuing.
        let edge_pairs: Vec<_> = state
            .edges
            .iter()
            .copied()
            .zip(state.other_edges.iter().copied())
            .collect();
        for (e, oe) in edge_pairs {
            if !classify_edge_faces(
                kernels,
                primary,
                other,
                attributes,
                state,
                intersector,
                operation,
                marks,
                e,
                oe,
                false,
                faces,
            )? || !classify_edge_faces(
                kernels,
                primary,
                other,
                attributes,
                state,
                intersector,
                operation,
                marks,
                e,
                oe,
                true,
                faces,
            )? {
                done = false;
                break;
            }
        }
        if done {
            settled = true;
            break;
        }
    }
    // Not upstream (#23570): a loop left open across a cut is refused (`open_loop_evidence`), at
    // the end, where the merge would otherwise accept its result: the named refusals that come
    // later in the merge (WR-619's leak) keep priority, and a proved witness on a deleted face
    // refutes an empty result here too instead of returning an empty B-rep as success (#28719;
    // `result_empty` lets ops still give `EmptyRefuted` priority where an operand vertex proves
    // material).
    // Passes that never settled leave the common edges unsure, and give no evidence.
    let open_loop = if state.intersection_loop_closed || !settled {
        None
    } else {
        open_loop_evidence(kernels, primary, other, state, operation, faces)?
    };
    resolve_tangent_patches(kernels, state, faces, marks);
    let candidates = classify_remaining(kernels, primary, other, state, operation, marks, faces)?;
    if solid_operands && manifold && !options.cookie_cutter && !options.imprint_and_classify_faces {
        decide_live_faces(kernels, primary, other, operation, faces, &candidates)?;
    }
    if operation != BooleanOperation::ExtractSeparate {
        repair_lists(primary, other, operation, faces)?;
    }
    if operation == BooleanOperation::ImprintClassify || options.imprint_and_classify_faces {
        label_classification(state, intersector, faces, attributes)?;
        return Ok(true);
    }
    // A difference has no union-leak refusal to give priority to. Once a
    // classified face has a proved witness across the open cut, copying the
    // other faces cannot repair it: it can only try to insert inconsistent
    // radial uses before the deferred refusal below is reached.
    if operation == BooleanOperation::Difference {
        if let Some(conflict) = open_loop {
            return Err(SolidError::boolean(
                OP,
                BooleanFailure::LoopLeftOpenAcrossCut {
                    face: conflict.face,
                    edge: conflict.edge,
                    in_other: conflict.in_other,
                    result_empty: faces.keep.is_empty() && faces.other_keep.is_empty(),
                },
            ));
        }
    }
    let mut keep_wires = Vec::new();
    if !options.cookie_cutter && operation != BooleanOperation::PartialMerge {
        intersector.process_wires(
            kernels,
            primary,
            other,
            state,
            attributes,
            operation,
            marks.0,
            marks.1,
            &mut keep_wires,
        )?;
    }
    // Keep diagnostic evidence for the existing refusal, while the faces are still present.
    // The remaining merge can still refuse for another reason or produce a valid result.
    let crossing = if open_loop.is_some()
        || (state.diagnose_empty
            && should_probe_before_delete(
                kernels,
                primary,
                other,
                solid_operands,
                options.cookie_cutter,
                operation,
                faces,
            )) {
        match probe_operands_self_intersection(kernels, primary, other, orig_slots) {
            Ok(crossing) => crossing,
            Err(error) if error.is_cancelled() => return Err(error),
            Err(_) => None,
        }
    } else {
        None
    };
    if !options.cookie_cutter && operation != BooleanOperation::ExtractSeparate {
        if matches!(
            operation,
            BooleanOperation::Union | BooleanOperation::Difference | BooleanOperation::Intersection
        ) {
            remate_edges_beside(kernels, primary, other, intersector, attributes, faces)?;
        }
        make_other_faces(
            kernels,
            primary,
            other,
            intersector,
            attributes,
            operation,
            faces,
        )?;
    }
    let infinite_current = update_infinite(primary, intersector, attributes)?;
    if operation == BooleanOperation::Intersection {
        let (edges, _) = intersector.common_edges(primary, other)?;
        for e in edges {
            if p1::edge_borders_solid(primary, e)?.is_none() && !keep_wires.contains(&e) {
                keep_wires.push(e);
            }
        }
    }
    // Not upstream (WR-619): a union whose face deletion merges a solid into the outside is
    // refused after post-processing, if the solid side of any deleted face between a solid
    // and the outside no longer lies in a solid region. A leak whose solid's remaining face
    // uses all lie in solid regions is kept, as the region count kept it; no known input
    // records such a leak: coincident-wall joins delete no face between a solid and the
    // outside.
    let leaks = if operation == BooleanOperation::Union {
        solid_leaks(primary, &faces.delete)?
    } else {
        Vec::new()
    };
    let joined = joined_without_data(primary, intersector, attributes, &faces.delete)?;
    intersector.delete_faces(
        kernels,
        primary,
        attributes,
        &faces.delete,
        Some(&keep_wires),
    )?;
    for r in bp::regions(primary, None)? {
        if let Some(data) = merge_data(
            attributes,
            intersector.object_key(false, MergeEntity::Region(r)),
        ) {
            let solid = result_solid(operation, data, void(primary, r)? == 0);
            primary.region_mut(r)?.set_is_void(i32::from(!solid));
        } else if let (true, Some(solid)) = (joined.contains(&r), deleted_face_sides(operation)) {
            primary.region_mut(r)?.set_is_void(i32::from(!solid));
        }
    }
    if !infinite_current
        || void(
            primary,
            linked(
                primary.infinite_region(),
                BooleanStage::Classify,
                "the primary B-rep has no infinite region, though the kernel keeps one in \
                 every B-rep",
            )?,
        )? == 0
    {
        find_and_set_infinite(
            kernels,
            primary,
            None,
            bp::SetRegionVoidType::InfiniteRegionSwap,
            None,
        )?;
    }
    // Not upstream (tangency-labs/solidcraft#33520): the nesting pass below sets void flags
    // by alternating parity from the infinite region, which flips inner solid regions of a
    // multi-region operand (two adjacent solid regions sharing a face) into voids. Preserve
    // step 7's void flags for untouched primary regions (no merge data, joined to none) and
    // for regions coming from an internal solid-solid partition on either operand.
    let preserved: Vec<(RegionId, i32)> = bp::regions(primary, None)?
        .into_iter()
        .filter(|&r| {
            if primary.infinite_region() == Some(r) {
                return false;
            }
            match merge_data(
                attributes,
                intersector.object_key(false, MergeEntity::Region(r)),
            ) {
                None => !joined.contains(&r),
                Some(data) => {
                    (!primary_adjacent_solids.is_empty()
                        && data
                            .this_regions()
                            .iter()
                            .any(|k| primary_adjacent_solids.contains(k)))
                        || (!other_adjacent_solids.is_empty()
                            && data
                                .other_regions()
                                .iter()
                                .any(|k| other_adjacent_solids.contains(k)))
                }
            }
        })
        .map(|r| Ok((r, void(primary, r)?)))
        .collect::<Result<_>>()?;
    put_outer_shells_first(kernels, primary, operation)?;
    for (r, flag) in preserved {
        primary.region_mut(r)?.set_is_void(flag);
    }
    intersector.propagate_regions(kernels, primary, other, attributes, operation)?;
    // #2963: remove only an extraneous cone sheet in an otherwise solid result.
    // Region flags alone are provisional during extrusion and cannot prove this.
    if solid_operands
        && matches!(
            operation,
            BooleanOperation::Union | BooleanOperation::Difference | BooleanOperation::Intersection
        )
        && bp::regions(primary, None)?
            .into_iter()
            .any(|r| primary.region(r).is_ok_and(|r| r.is_void() == 0))
    {
        let mut sheets = Vec::new();
        for f in bp::faces(primary, None)? {
            if ignored(void_sided_cone(kernels.primary, primary, f))? == Some(true) {
                sheets.push(f);
            }
        }
        if !sheets.is_empty() {
            intersector.delete_faces(kernels, primary, attributes, &sheets, Some(&keep_wires))?;
        }
    }
    if options.boolean_post_process
        && matches!(
            operation,
            BooleanOperation::Union
                | BooleanOperation::Intersection
                | BooleanOperation::Difference
                | BooleanOperation::ExclusiveOr
                | BooleanOperation::Slice
        )
    {
        intersector.post_process(kernels, primary, attributes, state, false)?;
    }
    for leak in &leaks {
        if !leak_stays_solid(primary, leak)? {
            return Err(
                Failure::new(OP, BooleanFailure::SolidLeaks { face: leak.face }).into_error(),
            );
        }
    }
    if let Some(conflict) = open_loop {
        if let Some(crossing) = crossing {
            return Err(SolidError::boolean(OP, crossing));
        }
        return Err(SolidError::boolean(
            OP,
            BooleanFailure::LoopLeftOpenAcrossCut {
                face: conflict.face,
                edge: conflict.edge,
                in_other: conflict.in_other,
                result_empty: primary.face_list().is_empty(),
            },
        ));
    }
    state.empty_crossing = crossing.filter(|_| primary.face_list().is_empty());
    Ok(false)
}

/// Perform the manifold Boolean using the canonical intersector adapter. The
/// optional caller lock is bound to both operand contexts and remains locked on
/// return; an internally created lock is always released. `manifold` is the
/// existing `m_bManifoldBoolean` flag (this upstream function does not set it).
/// Returns whether `rpResult` was assigned the primary B-rep; `ExtractSeparate`
/// leaves it unassigned and writes the component arrays instead. A supplied lock
/// uses the same context-index convention as these kernels (primary 0, other 1
/// or 0 when shared); it may be initially unbound.
///
/// Ordinary early failures preserve upstream's doing-Boolean flags; temporary
/// editing changes and internally owned mark locks are restored on every return.
/// Imprint exits deliberately leave the other operand editing-enabled, as
/// `SmTemporaryChangeValue::Clear` does in the pinned source.
/// Operand slots are authoritative on **all** exits: a late deferred cache call
/// or inverse-transform error can follow deletion of `other`. `Err` does not
/// promise retained ownership or rollback of topology, records or attributes.
pub fn manifold_boolean(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Option<Brep>,
    other: &mut Option<Brep>,
    intersector: &mut impl ManifoldIntersector,
    state: &mut ManifoldState,
    attributes: &mut AttributeStore,
    options: MergeOptions,
    manifold: bool,
    operation: BooleanOperation,
    caller_lock: Option<&mut MarkLock>,
) -> Result<bool> {
    crate::profile::profile_scope!(kernels.primary, "boolean::manifold_boolean");
    manifold_boolean_transformed(
        kernels,
        primary,
        other,
        intersector,
        state,
        attributes,
        options,
        manifold,
        operation,
        caller_lock,
    )
}

/// The body of [`manifold_boolean`].
fn manifold_boolean_transformed(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Option<Brep>,
    other: &mut Option<Brep>,
    intersector: &mut impl ManifoldIntersector,
    state: &mut ManifoldState,
    attributes: &mut AttributeStore,
    options: MergeOptions,
    manifold: bool,
    operation: BooleanOperation,
    caller_lock: Option<&mut MarkLock>,
) -> Result<bool> {
    let a = operand(primary)?;
    let b = operand(other)?;
    state.empty_crossing = None;
    kernels.primary.check_cancelled(OP)?;
    if let Some(other_kernel) = kernels.other.as_deref() {
        other_kernel.check_cancelled(OP)?;
    }
    // (#22596: each operand's two moves, to the origin and back, leave what the boolean did not
    // change bit for bit as it was, and prove the trims only where the boolean changed an edge)
    let mut kept: [TemporaryMove; 2] = Default::default();
    let transform = p1::temporary_brep_transform(kernels.primary, kernels.other(), a, b)?.apply(
        a,
        b,
        |brep, is_other, xfm, scale, scale_tol| {
            shift_operand(
                kernels,
                intersector,
                attributes,
                &mut kept,
                brep,
                is_other,
                xfm,
                scale,
                scale_tol,
            )
        },
    )?;
    // This outer scope matches sTempXfm's lifetime: every Result exit from the
    // complete operation (including imprint, extraction and deletion) first
    // leaves its mark/edit scopes, then restores only surviving operands.
    let shift_scale = transform.shift_scale();
    let inverse_shift = transform.inverse_placement();
    let mut environment = (kernels, intersector, attributes, kept);
    let outcome = transform.run(
        primary,
        other,
        &mut environment,
        |(kernels, intersector, attributes, _), primary, other| {
            let prev_primary = kernels
                .primary
                .caches
                .origin_shift_scale
                .replace(shift_scale);
            let prev_other = kernels
                .other
                .as_deref()
                .map(|k| k.caches.origin_shift_scale.replace(shift_scale));
            let out = manifold_boolean_translated(
                kernels,
                primary,
                other,
                *intersector,
                state,
                attributes,
                options,
                manifold,
                operation,
                caller_lock,
            );
            kernels.primary.caches.origin_shift_scale.set(prev_primary);
            if let (Some(k), Some(prev)) = (kernels.other.as_deref(), prev_other) {
                k.caches.origin_shift_scale.set(prev);
            }
            out
        },
        |(kernels, intersector, attributes, kept), brep, is_other, xfm, scale, scale_tol| {
            shift_operand(
                kernels,
                *intersector,
                attributes,
                kept,
                brep,
                is_other,
                xfm,
                scale,
                scale_tol,
            )
        },
    );
    if let Some(crossing) = state.empty_crossing.as_mut() {
        untransform_crossing(crossing, inverse_shift.as_ref());
    }
    match outcome {
        Err(err) => Err(untransform_self_intersection_point(
            err,
            inverse_shift.as_ref(),
        )),
        ok => ok,
    }
}

/// True when `editing_stages` is already guaranteed to fail on main: either `open_loop` was
/// proved, or `delete_faces` will delete every face of `primary` (with no face of `other`
/// kept) for a solid difference/intersection while a vertex of an operand proves material.
#[allow(clippy::too_many_arguments)]
fn should_probe_before_delete(
    kernels: &BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    solid_operands: bool,
    cookie_cutter: bool,
    operation: BooleanOperation,
    faces: &Faces,
) -> bool {
    if !solid_operands
        || cookie_cutter
        || !matches!(
            operation,
            BooleanOperation::Difference | BooleanOperation::Intersection
        )
        || !faces.other_keep.is_empty()
        || faces.delete.len() < primary.face_list().len()
        || primary.face_list().is_empty()
        || kernels
            .primary
            .cancel_token()
            .is_some_and(crate::kernel::CancelToken::counts_polls)
        || kernels
            .other()
            .cancel_token()
            .is_some_and(crate::kernel::CancelToken::counts_polls)
    {
        return false;
    }
    let delete_set: BTreeSet<FaceId> = faces.delete.iter().copied().collect();
    if !primary.face_list().iter().all(|f| delete_set.contains(f)) {
        return false;
    }
    empty_result_refuted_by_vertex(kernels, primary, other, operation).unwrap_or(false)
}

/// Checks whether a vertex of `primary` (or `other` for intersection) lies strictly on the
/// kept side of the other operand, matching `solidcore-ops`'s `EmptyRefuted` condition.
fn empty_result_refuted_by_vertex(
    kernels: &BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    operation: BooleanOperation,
) -> Result<bool> {
    let want_solid = operation == BooleanOperation::Intersection;
    if vertex_on_side(kernels.primary, primary, kernels.other(), other, want_solid)? {
        return Ok(true);
    }
    if want_solid {
        return vertex_on_side(kernels.other(), other, kernels.primary, primary, true);
    }
    Ok(false)
}

fn vertex_on_side(
    from_k: &Kernel,
    from: &Brep,
    against_k: &Kernel,
    against: &mut Brep,
    want_solid: bool,
) -> Result<bool> {
    let body_tol = crate::geom::tol::brep_zone_tol_3d(
        from_k,
        from,
        crate::geom::tol::SmallTopoType::NormalSize,
    );
    let query = BrepQuery::of_brep(against);
    for &v in from.vertex_list().iter().take(MAX_EMPTY_WITNESS_CHECKS) {
        against_k.check_cancelled(OP)?;
        let Ok(vd) = from.vertex(v) else {
            continue;
        };
        let tol = if vd.tolerance.is_finite() && vd.tolerance > 0.0 {
            crate::geom::tol::zone_tol3d(from_k, vd.tolerance).max(body_tol)
        } else {
            body_tol
        };
        let located = ignored(against_k.with_held_trim_raise_ref(|k| {
            p1::classify_point_editing_disabled(k, &query, against, vd.point, tol, true)
        }))?;
        if let Some(c) = located {
            if c.point_class() == PointClassType::Region {
                if let Some(EntityRef::Region(r)) = c.object() {
                    let is_void = void(against, r)?;
                    let is_solid = is_void == 0;
                    let is_outside = is_void == 1;
                    if (want_solid && is_solid) || (!want_solid && is_outside) {
                        return Ok(true);
                    }
                }
            }
        }
    }
    Ok(false)
}

/// Runs the bounded non-adjacent face self-intersection probe on `primary` then `other` (with
/// `editing_enabled` temporarily cleared so face trim queries succeed). The scratch copies
/// keep any trim edits made by the query away from the work the merge still has to do.
fn probe_operands_self_intersection(
    kernels: &BooleanKernels<'_>,
    primary: &Brep,
    other: &Brep,
    [primary_orig_slots, other_orig_slots]: [u32; 2],
) -> Result<Option<BooleanFailure>> {
    use crate::query::self_intersection::{
        face_boxes, find_non_adjacent_crossing, SelfIntersectionProbeOptions,
        DEFAULT_MAX_PAIR_TESTS,
    };

    const MAX_FOCUS_BOXES: usize = 64;
    let mut primary = primary.clone_for_trial_keeping_definitions()?;
    let mut other = other.clone_for_trial_keeping_definitions()?;
    primary.set_editing_enabled(false);
    other.set_editing_enabled(false);

    let focus_primary = kernels.other().with_diagnostic_query(|query| {
        face_boxes(query, &other, Some(other_orig_slots), MAX_FOCUS_BOXES)
    })?;
    let focus_other = kernels.primary.with_diagnostic_query(|query| {
        face_boxes(query, &primary, Some(primary_orig_slots), MAX_FOCUS_BOXES)
    })?;
    for (kernel, operand, original_slots, focus, in_other) in [
        (
            &*kernels.primary,
            &mut primary,
            primary_orig_slots,
            focus_primary,
            false,
        ),
        (
            kernels.other(),
            &mut other,
            other_orig_slots,
            focus_other,
            true,
        ),
    ] {
        let options = SelfIntersectionProbeOptions::default()
            .with_max_pair_tests(DEFAULT_MAX_PAIR_TESTS)
            .with_max_face_slot(Some(original_slots))
            .with_focus_boxes(focus);
        if let Some(hit) = kernel
            .with_diagnostic_query(|query| find_non_adjacent_crossing(query, operand, &options))?
        {
            let [face_a, face_b] = hit.faces();
            return Ok(Some(BooleanFailure::OperandSelfIntersects {
                face_a,
                face_b,
                in_other,
                at: hit.point(),
            }));
        }
    }
    Ok(None)
}

fn manifold_boolean_translated(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Option<Brep>,
    other: &mut Option<Brep>,
    intersector: &mut impl ManifoldIntersector,
    state: &mut ManifoldState,
    attributes: &mut AttributeStore,
    options: MergeOptions,
    manifold: bool,
    operation: BooleanOperation,
    caller_lock: Option<&mut MarkLock>,
) -> Result<bool> {
    let a = linked(
        primary.as_mut(),
        BooleanStage::Merge,
        "the primary operand is gone after the temporary transform, though the transform \
         hands on the operands checked on entry",
    )?;
    let b = linked(
        other.as_mut(),
        BooleanStage::Merge,
        "the other operand is gone after the temporary transform, though the transform \
         hands on the operands checked on entry",
    )?;
    kernels.primary.check_cancelled(OP)?;
    if let Some(other_kernel) = kernels.other.as_deref() {
        other_kernel.check_cancelled(OP)?;
    }
    if operation == BooleanOperation::Slice {
        if !is_sheet(kernels, b)? {
            return Err(SolidError::boolean(OP, BooleanFailure::SliceNeedsSheet));
        }
        if !is_oriented_sheet(kernels, b)? {
            let first = linked(
                bp::faces(b, None)?.first().copied(),
                BooleanStage::Merge,
                "the sheet to slice with has no face, though a sheet is one only when its \
                 edges are manifold or lamina edges, each of which borders a face",
            )?;
            orient_sheet_surfaces(kernels, b, first, true)?;
        }
    }
    kernels.doing_boolean(true);
    let edit_a = a.editing_enabled();
    let edit_b = b.editing_enabled();
    let orig_slots = [
        u32::try_from(a.faces().slot_count()).unwrap_or(u32::MAX),
        u32::try_from(b.faces().slot_count()).unwrap_or(u32::MAX),
    ];
    a.set_editing_enabled(true);
    b.set_editing_enabled(true);
    let mut local_lock = MarkLock::unbound();
    let caller_owned = caller_lock.is_some();
    let lock = caller_lock.unwrap_or(&mut local_lock);
    let second = usize::from(kernels.other.is_some());
    // Intersections precede binding the classification mark lock upstream.
    let intersect = intersector
        .intersect_insert_relate(kernels, a, b, attributes)
        .and_then(|()| {
            state.intersection_edges.extend(intersector.mapped_edges()?);
            state
                .intersection_vertices
                .extend(intersector.mapped_vertices()?);
            Ok(())
        });
    if let Err(error) = intersect {
        a.set_editing_enabled(edit_a);
        b.set_editing_enabled(edit_b);
        return Err(error);
    }
    let bind = kernels.mark_action(|contexts| lock.set_context_pair(contexts, 0, second));
    if let Err(error) = bind {
        a.set_editing_enabled(edit_a);
        b.set_editing_enabled(edit_b);
        return Err(error);
    }
    let mut faces = Faces::default();
    let result = editing_stages(
        kernels,
        a,
        b,
        intersector,
        state,
        attributes,
        options,
        manifold,
        operation,
        lock,
        &mut faces,
        orig_slots,
    );
    if matches!(result, Ok(true)) {
        // Clear() disables restoring the other's editing flag. Deletion and
        // context resets happen while the primary is still editing-enabled,
        // before the native stack guards leave scope.
        if (operation == BooleanOperation::Imprint || options.imprinting)
            && !options.keep_other_brep
        {
            *other = None;
        }
        kernels.doing_boolean(false);
        let released = if caller_owned {
            Ok(())
        } else {
            kernels.mark_action(|contexts| lock.release(contexts))
        };
        linked(
            primary.as_mut(),
            BooleanStage::Merge,
            "the primary operand is gone after the Boolean, though the Boolean drops only the \
             other operand",
        )?
        .set_editing_enabled(edit_a);
        released?;
        return Ok(true);
    }
    // The local mark lock belongs to the editing scope. It is destroyed
    // before the earlier-declared editing guards; extraction follows both.
    let released = if caller_owned {
        Ok(())
    } else {
        kernels.mark_action(|contexts| lock.release(contexts))
    };
    a.set_editing_enabled(edit_a);
    b.set_editing_enabled(edit_b);
    released?;
    result?;
    if operation == BooleanOperation::ExtractSeparate {
        for (source, reverse, sets, components) in [
            (
                linked(
                    primary.as_mut(),
                    BooleanStage::Merge,
                    "the primary operand is gone after the extraction, though the Boolean \
                     drops only the other operand",
                )?,
                false,
                &faces.primary_sets,
                &mut state.primary_components,
            ),
            (
                linked(
                    other.as_mut(),
                    BooleanStage::Merge,
                    "the other operand is gone after the extraction, though the Boolean drops \
                     it only on the path that returned before",
                )?,
                true,
                &faces.other_sets,
                &mut state.other_components,
            ),
        ] {
            for set in sets {
                let mut component = new_component_brep(
                    if reverse {
                        kernels.other()
                    } else {
                        kernels.primary
                    },
                    crate::geom::tol::USE_DEFAULT,
                    crate::geom::tol::USE_DEFAULT,
                    None,
                )?;
                // Native defaults: new_faces=NULL, use_merge=TRUE, merge_object=NULL.
                intersector.copy_component_faces(
                    kernels,
                    source,
                    reverse,
                    set,
                    &mut component,
                    attributes,
                )?;
                components.push(component);
            }
        }
        if !options.keep_other_brep {
            *primary = None;
        }
    }
    // Not upstream (tangency-labs/solidcore#746, WR-360): a volumetric Boolean's result
    // loses the zero-area inner loops a contact curve inside a face left, and the shells
    // joined only through them are split (the fork's `RemoveSlitLoopsWhereSolidsTouch`
    // before `rpResult = m_vTI.m_pBrep`). The destroyed edge uses notify on call-local
    // records under their type code and arena index.
    if matches!(
        operation,
        BooleanOperation::Union | BooleanOperation::Intersection | BooleanOperation::Difference
    ) {
        if let Some(a) = primary.as_mut() {
            let editing = a.editing_enabled();
            a.set_editing_enabled(true);
            let mut records = crate::topology::topology::NotifyRecords::new();
            let mut env = edge::NotifyEnv {
                records: &mut records,
                attributes: &mut *attributes,
                context: None,
                key_of: &crate::topology::loopuse::notify_ref,
            };
            let removed = crate::topology::brep::p3::remove_slit_loops_where_solids_touch(
                &mut *kernels.primary,
                a,
                &mut env,
            );
            let removed = removed.and_then(|_| {
                // Not upstream (#16640): the faces of no area between edges that coincide
                // to within tolerance go too.
                crate::topology::brep::p3::collapse_zero_area_two_edge_faces(
                    &mut *kernels.primary,
                    a,
                    &mut env,
                )
            });
            a.set_editing_enabled(editing);
            removed?;
        }
    }
    finish_boolean(
        kernels,
        primary,
        other,
        options,
        operation,
        delete_stale_caches,
    )
}
