// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Merge control, face coincidence, vertex copying and Boolean cleanup helpers.
//!
//! Upstream: `source/SMLib/src/SmMerge.cpp`, `source/SMLib/inc/SmMerge.h`.
//!
//! | Rust                         | Upstream                                         |
//! |------------------------------|--------------------------------------------------|
//! | [`MergeOptions`]             | `SmMergeOptions` (fields, `Get*`, `SetGet*`)     |
//! | [`MergeOptions::new`]        | `SmMergeOptions::SmMergeOptions(...)`            |
//! | [`MergeOptions::default`]    | `SmMergeOptions()` (all default arguments)       |
//! | `Clone`                      | `SmMergeOptions(const SmMergeOptions&)`          |
//! | [`MergeState`] | `SmMerge(context)`, `SetMergeOptions`, setters, `GetTopologyIntersector` |
//! | [`check_face_coincidence`], [`finish_face_coincidence`] | `SmMerge::FixFoundFaceCoincidence` (the checks before and after `MergeCoincidentSurfaces`, which the caller runs between them) |
//! | [`find_brep_region_of_other_face`] | `sm_FindBrepRegionOfOtherFace` |
//! | [`edge_borders_solid`] | `sm_EdgeBordersSolid` |
//! | [`merge_vertex`] | `SmMerge::MergeVertex` |
//! | [`boolean_post_process`] | `SmMerge::BooleanPostProcess` |
//! | [`propagate_other_src_region_attribs`] | `SmMerge::PropagateOtherSrcRegionAttribs` |
//! | [`temporary_brep_transform`], [`TemporaryBrepShift`], [`TemporaryBrepTransform`] | `SmTemporaryBrepTransform` (constructor/destructor) |
//!
//! Deviations: option accessors are public fields; the context-only constructor's
//! already-created intersector is supplied by its owner (its type belongs to
//! `boolean.topology_intersector_p1`). Mate maps and notification records are
//! borrowed explicitly; edge/vertex mate storage is co-ported in
//! `boolean::topology_intersector::p1` and shared mutably with `merge_p5`. B-rep
//! edge/shell traversal uses `topology::brep::p1` (`GetEdges`, `GetShells`; the
//! latter still stops at `SmRegion::GetShells`, unit `topology.shell`).
//! Region propagation takes refs and
//! their `IsVoid` results and source-list callback handles, because arena regions
//! do not yet carry shell state.
//! Missing topology mutations and point classification return
//! Unported at the first call reached. The temporary transform waits on B-rep
//! bounding boxes before any mutation; no translation is faked. Destruction is
//! Rust ownership; the temporary-transform token is restored explicitly after the
//! caller's complete scope, including error exits. Cooperative cancellation propagates
//! through ignored-status helpers. There is no input-dependent recursion.
//! `BooleanPostProcess`'s `DeleteTopologicalVertex` runs without the caller's
//! notification identities, so the survivor edge's joined curve comes back owned under
//! a kernel-issued identity of that edge; the owner identity the curve of each
//! surviving edge had before the call is put back (upstream the owner is the same
//! `SmEdge*`), so the caller's identity-keyed walks (the temporary transform's inverse
//! `Transform`) still find the curve.
//! Not upstream (WR-304, #1120): after each edge removal `boolean_post_process` also
//! checks the merged face's edges that have it on both sides (slits), skipping any a
//! later removal deleted.
//! WR-459 (#423; the default since its flag was retired, #17169): the edges in
//! `CleanupRelations::kept_edges`, and those whose faces are all in `kept_faces`, stay.
//! With that keep (WR-602, the fork's tangency-labs/smlib@cac11ea, the default since its
//! flag was retired): of those, an edge with one face on both sides (a slit) is checked
//! all the same, and the kept-faces test needs two faces. Not the fork's (#15768): a face a
//! merge makes of a kept face is kept, whichever of the two ids it keeps, and the fillet
//! passes as kept edges only the input edges it left whole (`kept_edges`), and as kept
//! faces each face carrying its mark of a target face (#17169), whichever piece of a split
//! face kept the id.
//! Not upstream (#15418): `boolean_post_process` merges two faces on different surfaces only
//! where no tolerance has to grow (`edge::is_topological_without_growth`: a plane covers
//! within upstream's plane tolerance, anything else within a tenth of the smaller face
//! tolerance, upstream's threshold for raising none), so no tolerance is raised; upstream
//! lets a curved face cover within five times it and raises only the kept face's, leaving
//! the other face's vertices off the merged face.
//! Not upstream (WR-599, the fork's tangency-labs/smlib@16bf1cb): after each face merge
//! `boolean_post_process` runs `HasSeamProblem` on the merged face and `SplitAtSeam` when a
//! seam is crossed or missing.
//! Not upstream (WR-586, #483): the temporary origin shift's failed boxes and translations
//! propagate, a failed second translation restores the first operand, and inverse
//! transforms attempt all surviving operands before returning their first error. A
//! callback that fails may already have mutated its operand; this does not promise
//! transactionality within a transform.
//! Not upstream (#3090, WR-756): [`place_vertices_on_face_corners`] (after the boolean's
//! cleanup, a vertex more than the intersection tolerance off one of its faces moves to the
//! corner its faces define, within half its tolerance and only when that cures the gap).
//! Not upstream (#15718): once `boolean_post_process` has deleted its topological
//! vertices, each surviving edge on a line covers the certified gaps the join left
//! (`topology::brep::p5::cover_joined_line_gaps`).
pub(crate) use ::solidcore_brep4::boolean::merge::p1::*;
pub(crate) use ::solidcore_brep5::boolean::merge::p1::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet, HashSet};

use crate::boolean::topology_intersector::p1::Relations;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object::{self, BooleanOperation};
#[cfg(feature = "test-support")]
use crate::geom::attribute::ObjectKey;
use crate::geom::attribute::{ids, AttributeStore};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions, BrepQuery};
use crate::topology::brep::p4;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::shell;
use crate::topology::topology::{self as topo};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, FaceuseId, RegionId, ShellId, VertexId};

/// Classify an other-operand face use into a primary region. A single primary
/// region wins immediately. Otherwise try mated-edge radial sectors, then sample
/// unmated edges at 0.456789 of their interval and classify each point.
pub fn find_brep_region_of_other_face(
    k: &Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    other_faceuse: FaceuseId,
    brep_mates: &BTreeMap<EdgeId, EdgeId>,
) -> Result<Option<RegionId>> {
    find_brep_region_of_other_face_inner(k, brep, other, other_faceuse, brep_mates, false, None)
}

/// When an unconstrained lookup placed an unmated `other_faceuse` into `found`, whose
/// `is_void` parity disagrees with `required_void`, check whether exact geometry places the
/// face unanimously into one shared mated region on the `required_void` side instead:
///
/// 1. Check every clear-angle mated edge (`find_radial_sector_at_edge`, angle >= 10 deg).
///    Return a shared region matching `required_void` only when at least one clear-angle
///    mated edge classifies into it and no clear-angle mated edge disagrees (for instance,
///    a void-space partition face or an open-loop face straddling solid and void).
/// 2. Otherwise (every mated edge is near-tangent), classify every unmated edge midpoint and
///    an internal point of the face against `brep`, returning a shared region matching
///    `required_void` only when at least one point classifies into it and no point disagrees.
pub fn recheck_wrong_void_region(
    k: &Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    other_faceuse: FaceuseId,
    relations: &Relations,
    found: RegionId,
    required_void: bool,
) -> Result<Option<RegionId>> {
    if region_is_void(brep, found)? == required_void {
        return Ok(None);
    }
    let Some(other_face) = eu::faceuse_face(other, other_faceuse)? else {
        return Ok(None);
    };
    if relations.faces.primary(other_face).is_some() {
        return Ok(None);
    }
    let edges = eu::faceuse_edgeuses(other, other_faceuse, false, None)?;
    let mates = relations.edges.other_to_primary();
    let Some(shared) = eligible_mated_regions(brep, other, &edges, mates, None)? else {
        return Ok(None);
    };
    let mut want_regions = BTreeSet::new();
    for &r in &shared {
        if region_is_void(brep, r)? == required_void {
            want_regions.insert(r);
        }
    }
    if want_regions.is_empty() {
        return Ok(None);
    }
    // Pass 1: check every clear-angle mated edge (>= 10 deg, read at the edge alone).
    // Override `found` only when every clear-angle mated edge agrees on one region in
    // `want_regions`; any edge confirming `found` or a conflicting region leaves `found`
    // intact (e.g. a partition face in void or an open-loop face straddling both sides).
    let mut want_hit: Option<RegionId> = None;
    let mut disagreed = false;
    for &other_eu in &edges {
        let e = eu::edge(other, other_eu)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "an edge use of the other face's loops has no edge, though the kernel links \
                 every edge use to its edge",
            )
        })?;
        let Some(&mate) = mates.get(&e) else {
            continue;
        };
        let Some(Some(eu_id)) = ignore_failure(edge::find_radial_sector_at_edge(
            k,
            brep,
            mate,
            Some(&mut *other),
            other_eu,
            OrientType::Same,
        ))?
        else {
            continue;
        };
        let shell = eu::shell(brep, eu_id)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "the radial edge use the sector found has no shell, though the sector \
                 walks only the edge uses of faces, each of which lies in a shell",
            )
        })?;
        if let Some(r) = eu::shell_region(brep, shell)? {
            if want_regions.contains(&r) {
                if want_hit.is_some_and(|prev| prev != r) {
                    disagreed = true;
                } else {
                    want_hit = Some(r);
                }
            } else {
                disagreed = true;
            }
        }
    }
    if disagreed {
        return Ok(None);
    }
    if let Some(r) = want_hit {
        return Ok(Some(r));
    }
    // Pass 2: every mated edge is near-tangent; classify every unmated edge midpoint and
    // an internal point of the face against `brep`, requiring unanimity before overriding.
    let mut query: Option<BrepQuery<'static>> = None;
    let mut point_want: Option<RegionId> = None;
    for &other_eu in &edges {
        let e = eu::edge(other, other_eu)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "an edge use of the other face's loops has no edge, though the kernel links \
                 every edge use to its edge",
            )
        })?;
        if mates.contains_key(&e) {
            continue;
        }
        let edge = other.edge(e)?;
        let Some(curve) = edge.curve.as_ref() else {
            continue;
        };
        let Some(point) =
            ignore_failure(curve.evaluate_point(k, edge.interval.evaluate(0.456789)))?
        else {
            continue;
        };
        let q = query.get_or_insert_with(|| BrepQuery::of_brep(brep));
        let Some(pc) = ignore_failure(classify_point_editing_disabled(
            k, q, brep, point, 0.0, false,
        ))?
        else {
            continue;
        };
        if pc.point_class() == PointClassType::Region {
            if let Some(EntityRef::Region(r)) = pc.object() {
                if want_regions.contains(&r) {
                    if point_want.is_some_and(|prev| prev != r) {
                        return Ok(None);
                    }
                    point_want = Some(r);
                } else {
                    return Ok(None);
                }
            }
        }
    }
    if let Some(point) = ignore_failure(crate::topology::face::p2::calculate_an_internal_point(
        k, other, other_face,
    ))? {
        let q = query.get_or_insert_with(|| BrepQuery::of_brep(brep));
        if let Some(pc) = ignore_failure(classify_point_editing_disabled(
            k, q, brep, point, 0.0, false,
        ))? {
            if pc.point_class() == PointClassType::Region {
                if let Some(EntityRef::Region(r)) = pc.object() {
                    if want_regions.contains(&r) {
                        if point_want.is_some_and(|prev| prev != r) {
                            return Ok(None);
                        }
                        point_want = Some(r);
                    } else {
                        return Ok(None);
                    }
                }
            }
        }
    }
    Ok(point_want)
}

/// [`find_brep_region_of_other_face`] constrained to regions bordered by every already-mated
/// edge of `other_faceuse` and, when `required_void` is given, matching the operation's kept
/// void/solid side of `brep`. A face can only be built in a region bordered by all of its
/// mated edges (`make_faceuse` culls candidate edge uses to that region, failing with
/// `NoRadialCandidate` otherwise), so preferring regions in that intersection prevents a
/// grazing or coplanar radial-sector misclassification on one edge from placing a face into
/// a region another mated edge does not touch.
pub fn find_brep_region_of_other_face_with_void(
    k: &Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    other_faceuse: FaceuseId,
    brep_mates: &BTreeMap<EdgeId, EdgeId>,
    required_void: Option<bool>,
) -> Result<Option<RegionId>> {
    find_brep_region_of_other_face_inner(
        k,
        brep,
        other,
        other_faceuse,
        brep_mates,
        true,
        required_void,
    )
}

/// Not upstream: the region of `target` that the inside of face `f` of `source` lies in, for a
/// face no edge point of which placed it (every point tried lies on `target`'s boundary). Two
/// balls that overlap by a little more than a face tolerance (1.2e-5 against 1e-5) meet in a
/// lens whose caps lie within the tolerance of each other near their rim, the cap's one edge,
/// but past it toward the middle: the middle lies in the other ball, which decides the side,
/// as a point of an edge in a region does. The face is read at a 5 × 5 grid of its surface
/// parameters across its UV domain, the samples inside its trims; every one that lies in a
/// region of `target` must lie in the same one, and samples on its boundary say nothing.
/// `None` where no sample lies in a region, two lie in different ones, the face has no
/// surface, or its surface is not a plane, cone or cylinder, sphere or torus.
///
/// # Errors
///
/// A cancellation or an unported step of the classifications and evaluations.
pub fn face_inside_region(
    k: &Kernel,
    query: &BrepQuery<'_>,
    target: &mut Brep,
    source: &Brep,
    f: FaceId,
) -> Result<Option<RegionId>> {
    use crate::query::face::p1::{point_3d_classify_at, Point3dClassifyOptions};
    let Some(surface) = source.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    // Only an analytic face is read so: its distance from what it lies beside is smooth and
    // of low order, so a region its samples agree on is not one a fold between them leaves.
    if !matches!(
        surface.kind(),
        crate::surface::surface::p2::SurfaceKind::Plane(_)
            | crate::surface::surface::p2::SurfaceKind::Cone(_)
            | crate::surface::surface::p2::SurfaceKind::Sphere(_)
            | crate::surface::surface::p2::SurfaceKind::Torus(_)
    ) {
        return Ok(None);
    }
    let uv_domain = source.face(f)?.uv_domain;
    let tau = source.face(f)?.tolerance;
    let mut scratch = source.clone_sharing_surface_caches();
    let mut found: Option<RegionId> = None;
    for iu in 0..5u32 {
        for iv in 0..5u32 {
            let (fu, fv) = ((f64::from(iu) + 0.5) / 5.0, (f64::from(iv) + 0.5) / 5.0);
            let Some(point) =
                ignore_failure(surface.evaluate_point(k, uv_domain.evaluate(fu, fv)))?
            else {
                continue;
            };
            let mut pc = PointClassification::new(tau);
            let on_face = ignore_failure(point_3d_classify_at(
                k,
                &mut scratch,
                f,
                point,
                tau,
                true,
                &mut pc,
                Point3dClassifyOptions::default(),
            ))?
            .flatten()
            .is_some()
                && pc.point_class() == PointClassType::Face;
            if !on_face {
                continue;
            }
            let Some(located) = ignore_failure(classify_point_editing_disabled(
                k,
                query,
                target,
                point,
                crate::math::EFF_ZERO,
                true,
            ))?
            else {
                continue;
            };
            if let (PointClassType::Region, Some(EntityRef::Region(r))) =
                (located.point_class(), located.object())
            {
                if found.is_some_and(|known| known != r) {
                    return Ok(None);
                }
                found = Some(r);
            }
        }
    }
    Ok(found)
}

fn find_brep_region_of_other_face_inner(
    k: &Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    other_faceuse: FaceuseId,
    brep_mates: &BTreeMap<EdgeId, EdgeId>,
    constrain_mated: bool,
    required_void: Option<bool>,
) -> Result<Option<RegionId>> {
    // `GetSize() == 1` and `GetList()`: the B-rep's region list, not its region records
    // (a region `DeleteFace` merged away keeps its record off the list)
    let listed = crate::topology::brep::p1::regions(brep, None)?;
    if listed.len() == 1 {
        if let Some(&region) = listed.first() {
            return Ok(Some(region));
        }
    }
    let edges = eu::faceuse_edgeuses(other, other_faceuse, false, None)?;
    let eligible = if constrain_mated {
        eligible_mated_regions(brep, other, &edges, brep_mates, required_void)?
    } else {
        None
    };
    if let Some(ref set) = eligible {
        if set.len() == 1 {
            return Ok(set.iter().next().copied());
        }
    }
    let is_eligible = |brep: &Brep, r: RegionId| -> Result<bool> {
        if !constrain_mated {
            return Ok(true);
        }
        if let Some(ref set) = eligible {
            return Ok(set.contains(&r));
        }
        Ok(match required_void {
            Some(want) => region_is_void(brep, r)? == want,
            None => true,
        })
    };
    let mut fallback: Option<RegionId> = None;
    // On the constrained path, check every mated edge whose faces leave the edge at a clear
    // angle (>= 10 deg, read at the edge alone) before stepping off any near-tangent edge. A
    // short edge in a grazing tangency neck narrower than the edge tolerance can otherwise
    // step across the face into the wrong region (or step off the face and read as
    // coincident) even though another mated edge of the same face classifies cleanly at the
    // edge (#30925).
    if constrain_mated {
        for &other_eu in &edges {
            let e = eu::edge(other, other_eu)?.ok_or_else(|| {
                SolidError::boolean_null_defect(
                    OP,
                    BooleanStage::Classify,
                    "an edge use of the other face's loops has no edge, though the kernel links \
                     every edge use to its edge",
                )
            })?;
            let Some(&mate) = brep_mates.get(&e) else {
                continue;
            };
            let Some(Some(eu_id)) = ignore_failure(edge::find_radial_sector_at_edge(
                k,
                brep,
                mate,
                Some(&mut *other),
                other_eu,
                OrientType::Same,
            ))?
            else {
                continue;
            };
            let shell = eu::shell(brep, eu_id)?.ok_or_else(|| {
                SolidError::boolean_null_defect(
                    OP,
                    BooleanStage::Classify,
                    "the radial edge use the sector found has no shell, though the sector \
                     walks only the edge uses of faces, each of which lies in a shell",
                )
            })?;
            if let Some(r) = eu::shell_region(brep, shell)? {
                if is_eligible(brep, r)? {
                    return Ok(Some(r));
                }
                fallback.get_or_insert(r);
            }
        }
    }
    for &other_eu in &edges {
        let e = eu::edge(other, other_eu)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "an edge use of the other face's loops has no edge, though the kernel links \
                 every edge use to its edge",
            )
        })?;
        let Some(&mate) = brep_mates.get(&e) else {
            continue;
        };
        let Some(sector) = ignore_failure(edge::find_radial_sector_between(
            k,
            brep,
            mate,
            Some(&mut *other),
            other_eu,
            None,
            OrientType::Same,
            None,
        ))?
        else {
            continue;
        };
        // a face found coincident here is coincident only when its surface is (WR-755)
        if let (Some(fu), false) = (sector.coincident_faceuse, sector.zero_sector) {
            let face = eu::faceuse_face(brep, fu)?.ok_or_else(|| {
                SolidError::boolean_null_defect(
                    OP,
                    BooleanStage::Classify,
                    "the coincident face use the radial sector found has no face, though the \
                     kernel links every face use to its face",
                )
            })?;
            let other_face = eu::face(other, other_eu)?.ok_or_else(|| {
                SolidError::boolean_null_defect(
                    OP,
                    BooleanStage::Classify,
                    "an edge use of the other face's loops has no face, though it was reached \
                     through that face's own loops",
                )
            })?;
            if !faces_coincide(k, brep, face, other, other_face)? {
                continue;
            }
        }
        let region = if let Some(eu_id) = sector.radial_edgeuse {
            let shell = eu::shell(brep, eu_id)?.ok_or_else(|| {
                SolidError::boolean_null_defect(
                    OP,
                    BooleanStage::Classify,
                    "the radial edge use the sector found has no shell, though the sector \
                     walks only the edge uses of faces, each of which lies in a shell",
                )
            })?;
            eu::shell_region(brep, shell)?
        } else if let Some(fu) = sector.coincident_faceuse {
            eu::faceuse_region(brep, fu)?
        } else {
            return Ok(None);
        };
        if let Some(r) = region {
            if is_eligible(brep, r)? {
                return Ok(Some(r));
            }
            fallback.get_or_insert(r);
            continue;
        }
        break;
    }
    let mut query: Option<BrepQuery<'static>> = None;
    for other_eu in edges {
        let e = eu::edge(other, other_eu)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "an edge use of the other face's loops has no edge, though the kernel links \
                 every edge use to its edge",
            )
        })?;
        if brep_mates.contains_key(&e) {
            continue;
        }
        let edge = other.edge(e)?;
        let curve = edge
            .curve
            .as_ref()
            .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::EdgeWithoutCurve))?;
        let Some(point) =
            ignore_failure(curve.evaluate_point(k, edge.interval.evaluate(0.456789)))?
        else {
            continue;
        };
        let query = query.get_or_insert_with(|| BrepQuery::of_brep(brep));
        // (the classification's construction tolerance, the edge's, is not read)
        let Some(pc) = ignore_failure(classify_point_editing_disabled(
            k, query, brep, point, 0.0, false,
        ))?
        else {
            continue;
        };
        // skip points that don't classify to a region
        if pc.point_class() != PointClassType::Region {
            continue;
        }
        // use the point's classified region as the input face's Brep region
        match pc.object() {
            Some(EntityRef::Region(r)) => {
                if is_eligible(brep, r)? {
                    return Ok(Some(r));
                }
                fallback.get_or_insert(r);
            }
            _ => {
                return Err(SolidError::boolean_null_defect(
                    OP,
                    BooleanStage::Classify,
                    "the point classified to a region records no region, though a region class \
                     always records the region it found",
                ))
            }
        }
    }
    if fallback.is_some() {
        return Ok(fallback);
    }
    // Not upstream: a face whose mated edges read no region and which has no unmated edge
    // in one is placed by its inside (`face_inside_region`).
    let Some(other_face) = eu::faceuse_face(other, other_faceuse)? else {
        return Ok(None);
    };
    let query = query.get_or_insert_with(|| BrepQuery::of_brep(brep));
    let inside = face_inside_region(k, query, brep, other, other_face)?;
    Ok(inside.filter(|&r| is_eligible(brep, r).unwrap_or(false)))
}

/// Classify an unmated other-operand face use into a primary region using a caller-owned
/// [`BrepQuery`], returning both the region and the classified sample point on the edge
/// that settled it (not upstream). Used by `make_other_faces` to share one `BrepQuery`
/// across all disjoint seed faces before mutating `brep`.
pub fn classify_unmated_other_face_with_query(
    k: &Kernel,
    brep: &mut Brep,
    other: &Brep,
    other_faceuse: FaceuseId,
    query: &BrepQuery<'_>,
) -> Result<Option<(RegionId, Point3)>> {
    let listed = crate::topology::brep::p1::regions(brep, None)?;
    let single_region = if listed.len() == 1 {
        listed.first().copied()
    } else {
        None
    };
    let edges = eu::faceuse_edgeuses(other, other_faceuse, false, None)?;
    for other_eu in edges {
        let e = eu::edge(other, other_eu)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "an edge use of the other face's loops has no edge, though the kernel links \
                 every edge use to its edge",
            )
        })?;
        let edge = other.edge(e)?;
        let curve = edge
            .curve
            .as_ref()
            .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::EdgeWithoutCurve))?;
        let Some(point) =
            ignore_failure(curve.evaluate_point(k, edge.interval.evaluate(0.456789)))?
        else {
            continue;
        };
        if let Some(region) = single_region {
            return Ok(Some((region, point)));
        }
        let Some(pc) = ignore_failure(classify_point_editing_disabled(
            k, query, brep, point, 0.0, false,
        ))?
        else {
            continue;
        };
        if pc.point_class() != PointClassType::Region {
            continue;
        }
        return match pc.object() {
            Some(EntityRef::Region(r)) => Ok(Some((r, point))),
            _ => Err(SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "the point classified to a region records no region, though a region class \
                 always records the region it found",
            )),
        };
    }
    Ok(None)
}

/// `pBrep->Point3DClassify(point, tolerance, boundary, sPC)` (unit `query.brep`) with
/// `pBrep->m_bEditingEnabled` set to `FALSE` around it (`SmTemporaryChangeValue`), through
/// `query`: the caller keeps one while `b` is not edited, and makes a fresh one after
/// an edit (upstream's `CacheMakeOrValidate` rebuilds an invalidated cache). The
/// operands' geometry is owned by their arena identities
/// ([`crate::query::brep::BrepIdentity::default`]).
///
/// # Errors
///
/// Those of [`BrepQuery::point_3d_classify`].
pub fn classify_point_editing_disabled(
    k: &Kernel,
    query: &BrepQuery<'_>,
    b: &mut Brep,
    point: Point3,
    tolerance: f64,
    boundary: bool,
) -> Result<PointClassification<EntityRef>> {
    let editing = b.editing_enabled();
    b.set_editing_enabled(false);
    let result = query.point_3d_classify(k, b, point, tolerance, boundary);
    b.set_editing_enabled(editing);
    result
}

/// Remove topological intersection edges and redundant vertices. `check_all_edges`
/// defaults to true upstream; false checks only the intersection lists with live
/// mates. In both modes the vertex list is the intersection list plus the deleted
/// edges' endpoints, rather than every vertex in the B-rep.
pub fn boolean_post_process(
    k: &mut Kernel,
    brep: &mut Brep,
    relations: &CleanupRelations,
    check_all_edges: bool,
) -> Result<()> {
    crate::profile::profile_scope!(k, "boolean::post_process");
    boolean_post_process_with_notifications(k, brep, relations, check_all_edges, None)
}

/// [`boolean_post_process`] with the merge's notification state: `DeleteEdge`'s face
/// merges, `DeleteVertex` and `DeleteTopologicalVertex`'s edge merges notify through
/// `notifications` (its records, attributes and identities), so the merged faces and
/// edges keep the attributes of the objects merged into them (`SM_NO_MERGE_IN_BREP`).
/// Without it each deletion notifies through a store of its own, as for a caller
/// holding no notification state.
///
/// # Errors
/// As [`boolean_post_process`].
pub fn boolean_post_process_with_notifications(
    k: &mut Kernel,
    brep: &mut Brep,
    relations: &CleanupRelations,
    check_all_edges: bool,
    mut notifications: Option<&mut edge::NotifyEnv<'_>>,
) -> Result<()> {
    let mut edges: Vec<_> = if check_all_edges {
        brep_edges(brep)?
    } else {
        relations.edges.clone()
    };
    let mut endpoints = Vec::new();
    let mut endpoint_seen = HashSet::new();
    // WR-304: the edges checked so far, and those the merging below left with one face
    // on both sides (checked too, though they are no intersection edges).
    let mut queued: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let mut left_inside_face: BTreeSet<EdgeId> = BTreeSet::new();
    // WR-459: the input's faces, and each face a merge below makes of one of them: the
    // merged face is that input face continued, whichever of the two ids it keeps.
    let mut kept_faces = relations.kept_faces.clone();
    let mut next = 0;
    while let Some(&e) = edges.get(next) {
        next += 1;
        if left_inside_face.contains(&e) {
            // A later removal may have deleted it
            if brep.edge(e).is_err() {
                continue;
            }
        } else if !check_all_edges && relations.mates.edges.other(e).is_none() {
            continue;
        }
        // WR-602 (the fork's tangency-labs/smlib@cac11ea): an edge of the fillet's input,
        // or one between two of its faces, stays, unless one face lies on both its sides:
        // removing that slit merges no faces.
        if relations.kept_edges.contains(&e) && !edge_has_single_face(brep, e)? {
            continue;
        }
        if !kept_faces.is_empty() {
            let faces = edge::faces(brep, e, None)?;
            if faces.len() >= 2 && faces.iter().all(|f| kept_faces.contains(f)) {
                continue;
            }
        }
        // Not upstream (#15418): faces on different surfaces merge only where neither face's
        // tolerance has to grow (`is_topological_without_growth`: a plane covers within
        // upstream's plane tolerance, anything else within a tenth of the smaller face
        // tolerance). Upstream lets a curved surface cover within five times that tolerance
        // and raises only the kept face's: the vertices and edges brought over from the other
        // face keep theirs and lie that far off the merged face (a vertex-face gap the check
        // refuses), and the shape moves by as much (two rounds a ten-thousandth of a degree
        // apart became one cylinder, its far end 50 times the angle off).
        let topological = edge::is_topological_without_growth(k, brep, e)?;
        if !topological.is_topological {
            continue;
        }
        let keep = topological.surf_to_keep.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Merge,
                "a topological edge has no surface to keep, though the test reports an edge \
                 topological only with the face whose surface it keeps",
            )
        })?;
        let edgeuses = edge::edgeuses(brep, e, None, None)?;
        let first = edgeuses.first().copied().ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Merge,
                "a topological edge has no first edge use, though the test reports an edge \
                 topological only when it has four edge uses",
            )
        })?;
        let third = edgeuses.get(2).copied().ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Merge,
                "a topological edge has no third edge use, though the test reports an edge \
                 topological only when it has four edge uses",
            )
        })?;
        let face_of = |edgeuse| -> Result<FaceId> {
            eu::face(brep, edgeuse)?.ok_or_else(|| {
                SolidError::boolean_null_defect(
                    OP,
                    BooleanStage::Merge,
                    "an edge use of a topological edge has no face, though the test reports an \
                     edge topological only between faces",
                )
            })
        };
        let f0 = face_of(first)?;
        let f1 = face_of(third)?;
        // Surface identity is represented by its owning face in this arena model.
        if f0 != f1 {
            // (upstream raises the kept face's tolerance by the distance past a tenth of it:
            // the cover's gain keeps the distance within that, so nothing is raised)
            let domain = brep
                .face(keep)?
                .surface
                .as_ref()
                .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::FaceWithoutSurface))?
                .natural_uv_domain_with_nurb(k)?;
            crate::topology::face::p2::set_uv_domain(brep, keep, &domain)?;
        }
        let a = edge::vertex(brep, e)?;
        let b = edge::other_vertex(brep, e, a)?;
        for v in [a, b].into_iter().flatten() {
            if endpoint_seen.insert(v) {
                endpoints.push(v);
            }
        }
        // SER(DeleteEdge(pEdge, pSurfToKeep))
        match notifications.as_deref_mut() {
            Some(env) => {
                p4::delete_edge(k, brep, &mut p4::DeleteEnv::from_notify(env), e, Some(keep))?;
            }
            None => p4::with_local_env(|env| p4::delete_edge(k, brep, env, e, Some(keep)))?,
        }
        // `pSurfToKeep->GetFace()`: when the face holding the kept surface is the one
        // merged away, DeleteEdge swaps that surface onto the surviving face first
        let keep = if brep.face(keep).is_ok() {
            keep
        } else if keep == f0 {
            f1
        } else {
            f0
        };
        if kept_faces.contains(&f0) || kept_faces.contains(&f1) {
            kept_faces.insert(keep);
        }
        // The native output starts as a default SmExtent2d and is written back
        // unconditionally, even if IsTopological left it untouched.
        let domain = topological.merged_face_domain.unwrap_or_default();
        crate::topology::face::p2::set_uv_domain(brep, keep, &domain)?;
        // WR-599 (the fork's tangency-labs/smlib@16bf1cb): a face that wraps its surface's
        // period may have taken in a face straddling the seam (`CoverCoincidentSurface`):
        // the merged face is the periodic face whose seam runs on through that part. Add
        // the missing piece of the seam, splitting the edges that cross it, as a face on a
        // periodic surface has it. A plane is never periodic, so `complete_merged_face_seam`
        // is a no-op on planar faces.
        let is_plane =
            brep.face(keep)?.surface.as_ref().is_some_and(|s| {
                matches!(s.kind(), crate::surface::surface::SurfaceKind::Plane(_))
            });
        if !is_plane {
            let before_seam: BTreeSet<EdgeId> = face_edges(brep, keep)?.into_iter().collect();
            crate::topology::face::p1::complete_merged_face_seam(
                k,
                brep,
                notifications.as_deref_mut(),
                keep,
            )?;
            // #26436: the seam the completion has just put in has the merged face on both its
            // sides too, but it is the face's own seam, not an operand edge left inside it.
            // Queued, it was removed again (the loop split, its orientation walked), the
            // completion put a new one back, and that one was queued in its turn, without end.
            for face_edge in face_edges(brep, keep)? {
                if !before_seam.contains(&face_edge)
                    && !queued.contains(&face_edge)
                    && edge_has_single_face(brep, face_edge)?
                {
                    queued.insert(face_edge);
                }
            }
        }
        // WR-304: an operand edge between two faces that are now one bounds the
        // merged face on both sides (a slit); check it by the same test.
        for face_edge in face_edges(brep, keep)? {
            if !queued.contains(&face_edge) && edge_has_single_face(brep, face_edge)? {
                queued.insert(face_edge);
                edges.push(face_edge);
                left_inside_face.insert(face_edge);
            }
        }
    }
    let mut vertices = relations.vertices.clone();
    let mut vertex_seen: HashSet<VertexId> = vertices.iter().copied().collect();
    for v in endpoints {
        if vertex_seen.insert(v) {
            vertices.push(v);
        }
    }
    // Not upstream (#15718): the edges that took over a deleted vertex's two edges, whose
    // gaps are covered once every deletion is done (`cover_joined_line_gaps`).
    let mut joined = Vec::new();
    for v in vertices {
        if !check_all_edges && relations.mates.vertices.other(v).is_none() {
            continue;
        }
        // Upstream's stale-pointer sanity check, before either vertex query.
        if brep.vertex(v)?.vertexuses.len() > 99_999_999 {
            continue;
        }
        if vertex::is_loop_vertex(brep, v)? {
            // SER(DeleteVertex(pVertex))
            match notifications.as_deref_mut() {
                Some(env) => {
                    p4::delete_vertex(k, brep, &mut p4::DeleteEnv::from_notify(env), v)?;
                }
                None => p4::with_local_env(|env| p4::delete_vertex(k, brep, env, v))?,
            }
            continue;
        }
        if vertex::is_topological_vertex(k, brep, v)? {
            let editing = brep.editing_enabled();
            // The owners of the two edges' curves: the survivor's joined curve is owned
            // by the same edge (`SetCurve`), under the caller's identity of that edge.
            let mut owners = Vec::new();
            for e in vertex::edges(brep, v, None)? {
                owners.push((
                    e,
                    brep.edge(e)?
                        .curve
                        .as_ref()
                        .and_then(crate::curve::curve::p2::Curve::owner),
                    brep.geometry_owner_key(EntityRef::Edge(e)),
                ));
            }
            if let Some(survivor) = ignore_failure(
                crate::topology::brep::p5::delete_topological_vertex_joining(
                    k,
                    brep,
                    editing,
                    Some(v),
                    None,
                    notifications.as_deref_mut(),
                ),
            )? {
                joined.push(survivor);
            }
            for (e, owner, proven) in owners {
                if brep.edge(e).is_err() {
                    continue;
                }
                let restored = brep.edge_mut(e)?.curve.as_mut().is_some_and(|curve| {
                    let changed = curve.owner() != owner;
                    if changed {
                        curve.set_owner(owner, None);
                    }
                    changed
                });
                if restored {
                    brep.set_geometry_owner_key(EntityRef::Edge(e), proven);
                }
            }
        }
    }
    for e in joined {
        crate::topology::brep::p5::cover_joined_line_gaps(k, brep, e)?;
    }
    // Combine a wire shell with a faceuse shell when the B-rep has just those two
    // and they share a mated vertex.
    let shells = brep_shells(k, brep)?;
    if let [shell0, shell1] = shells[..] {
        let mut wire_shell = None;
        let mut face_shell = None;
        if brep.shell(shell0)?.is_wire_shell() {
            wire_shell = Some(shell0);
            if brep.shell(shell1)?.is_faceuse_shell() {
                face_shell = Some(shell1);
            }
        } else if brep.shell(shell1)?.is_wire_shell() {
            wire_shell = Some(shell1);
            if brep.shell(shell0)?.is_faceuse_shell() {
                face_shell = Some(shell0);
            }
        }
        if let (Some(wire_shell), Some(face_shell)) = (wire_shell, face_shell) {
            // `m_vTI.GetCommonVertices(m_vVertices, m_vOtherVertices)`
            // (`boolean.topology_intersector_p1`, `TopologyIntersector::common_vertices`
            // on the arena mates of `relations`): the B-rep's vertices with an other mate.
            let mut common = false;
            for v in brep_vertices(brep)? {
                if relations.mates.vertices.other(v).is_some() {
                    common = true;
                }
            }
            // If Brep and Other share a vertex then combine shells
            if common {
                // Transfer the wire shell to the face shell
                let wire_region = brep.shell(wire_shell)?.region.ok_or_else(|| {
                    SolidError::boolean_null_defect(
                        OP,
                        BooleanStage::Merge,
                        "the wire shell lies in no region, though the kernel keeps every \
                         shell in a region",
                    )
                })?;
                // `pWShell->TransferChildrenTo(pFShell, NULL)` and
                // `pWR->Remove(pWShell)`: both statuses are ignored upstream (fork e7ebc8d
                // passes them on: `SER`).
                shell::transfer_children(k, brep, wire_shell, face_shell, None)?;
                shell::region_remove_shell(brep, wire_region, wire_shell)?;
            }
        }
    }
    Ok(())
}
