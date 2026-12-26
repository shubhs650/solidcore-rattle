// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::merge::p4::*;
pub(crate) use ::solidcore_brep4::boolean::merge::p4::*;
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
use crate::query::face::p1 as qf1;
use crate::topology::brep::p1 as bp;
use crate::topology::brep::p9::OrientSheetNote;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::TemporaryMove;
use crate::topology::face::p2 as face;
use crate::topology::topology_traverser::{self as traverser, Entity, Marks};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, FaceuseId, RegionId, VertexId};
use crate::EntityRef;

pub mod arena_pair;
pub mod kernel_adapter;
pub use kernel_adapter::adopt_namespace_owners;
pub(crate) use kernel_adapter::entity_of_notification_key;
pub(crate) use kernel_adapter::notification_key;
pub(crate) use notification_keys::ManifoldNotificationKeys;

pub const OP: &str = "boolean::merge::p4::manifold_boolean";

/// State written by `ManifoldBoolean`, retained across calls as upstream members.
#[derive(Debug)]
pub struct ManifoldState {
    /// Primary edges directly involved in the intersection, before later copying.
    pub intersection_edges: Vec<EdgeId>,
    /// Primary vertices directly involved in the intersection.
    pub intersection_vertices: Vec<VertexId>,
    /// Primary common vertices, paired in order with `other_vertices`.
    pub vertices: Vec<VertexId>,
    /// Other common vertices.
    pub other_vertices: Vec<VertexId>,
    /// Primary common edges, paired in order with `other_edges`.
    pub edges: Vec<EdgeId>,
    /// Other common edges.
    pub other_edges: Vec<EdgeId>,
    /// Whether every common vertex has a common-edge count other than one.
    pub intersection_loop_closed: bool,
    /// One copied B-rep per connected primary face set for `ExtractSeparate`.
    pub primary_components: Vec<Brep>,
    /// One copied B-rep per connected other face set for `ExtractSeparate`.
    pub other_components: Vec<Brep>,
    /// Traversal marks of the primary operand.
    pub primary_marks: Marks,
    /// Traversal marks of the other operand.
    pub other_marks: Marks,
    /// The caller can refute an empty result using the original operands.
    pub diagnose_empty: bool,
    /// Evidence saved before deleting the faces of a possibly empty result.
    pub empty_crossing: Option<BooleanFailure>,
}

impl Default for ManifoldState {
    fn default() -> Self {
        Self {
            intersection_edges: Vec::new(),
            intersection_vertices: Vec::new(),
            vertices: Vec::new(),
            other_vertices: Vec::new(),
            edges: Vec::new(),
            other_edges: Vec::new(),
            intersection_loop_closed: true,
            primary_components: Vec::new(),
            other_components: Vec::new(),
            primary_marks: Marks::default(),
            other_marks: Marks::default(),
            diagnose_empty: false,
            empty_crossing: None,
        }
    }
}

/// The two kernels of a Boolean, or one shared kernel when `other` is `None`.
pub struct BooleanKernels<'a> {
    /// Primary operand context, tolerances and caches.
    pub primary: &'a mut Kernel,
    /// Independently owned other context; `None` means the primary context.
    pub other: Option<&'a mut Kernel>,
}

impl BooleanKernels<'_> {
    pub fn other(&self) -> &Kernel {
        self.other.as_deref().unwrap_or(self.primary)
    }

    pub fn mark_action<T>(
        &mut self,
        action: impl FnOnce(&mut [crate::geom::context::Context]) -> Result<T>,
    ) -> Result<T> {
        if let Some(other) = self.other.as_deref_mut() {
            let mut contexts = [
                std::mem::take(&mut self.primary.context),
                std::mem::take(&mut other.context),
            ];
            let result = action(&mut contexts);
            let [first, second] = contexts;
            self.primary.context = first;
            other.context = second;
            result
        } else {
            action(std::slice::from_mut(&mut self.primary.context))
        }
    }

    pub fn doing_boolean(&mut self, value: bool) {
        self.primary.context.set_doing_boolean(value);
        if let Some(other) = self.other.as_deref_mut() {
            other.context.set_doing_boolean(value);
        }
    }
}

/// Outputs of `SmMerge::MakeFaceuse`; new faces remain ordered.
#[derive(Debug, Default)]
pub struct MadeFaceuse {
    /// Existing primary region receiving the new face.
    pub old_region: Option<RegionId>,
    /// New region, if inserting the face split a region.
    pub new_region: Option<RegionId>,
    /// Newly made primary faces.
    pub faces: Vec<FaceId>,
}

/// Outputs of `SmTopologyIntersector::FixGaps`.
#[derive(Debug, Default)]
pub struct FixedGaps {
    /// Whether the marking loop must restart.
    pub modified_topology: bool,
    /// Deleted primary vertices to remove from saved intersection lists.
    pub deleted_vertices: Vec<VertexId>,
    /// Deleted primary edges to remove from saved intersection lists.
    pub deleted_edges: Vec<EdgeId>,
}

/// Interface for calls into the canonical intersector and other merge units.
/// [`KernelManifoldIntersector`] implements the ported stages using one
/// `p1::MergeState<Relations>`, shared notification records and caller attributes.
/// Defaults replace only calls into genuinely unported dependencies.
pub trait ManifoldIntersector {
    /// `SmBrep::Transform` for the temporary scope's surviving operands. The
    /// adapter supplies notification records and selects the operand's live
    /// kernel from `other`; attributes are the same store used during the body.
    fn transform_brep(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        brep: &mut Brep,
        other: bool,
        attributes: &mut AttributeStore,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        scale_tolerance: bool,
    ) -> Result<()>;

    /// Not upstream (#22596): [`Self::transform_brep`] for the temporary scope's two moves of
    /// one operand, the move to the origin and the move back, with what the first keeps for the
    /// second in `kept` ([`crate::topology::brep::p5::transform_temporarily`]: the move back
    /// sets what the boolean did not change back as it was, bit for bit, and proves the trims
    /// only where the boolean changed an edge). By default, [`Self::transform_brep`].
    fn shift_brep(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        brep: &mut Brep,
        other: bool,
        attributes: &mut AttributeStore,
        rotate_n_move: &Axis2Placement,
        kept: &mut TemporaryMove,
    ) -> Result<()> {
        let _ = kept;
        self.transform_brep(kernels, brep, other, attributes, rotate_n_move, None, true)
    }

    /// `CopyFaces` for extracted components, with native `use_merge=TRUE`.
    fn copy_component_faces(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        source: &mut Brep,
        other: bool,
        faces: &[FaceId],
        destination: &mut Brep,
        attributes: &mut AttributeStore,
    ) -> Result<()>;

    /// `GetMappedBrepObjects(SmEdge_TYPE)` before later topology copies.
    fn mapped_edges(&self) -> Result<Vec<EdgeId>>;
    /// `GetMappedBrepObjects(SmVertex_TYPE)` before later topology copies.
    fn mapped_vertices(&self) -> Result<Vec<VertexId>>;
    /// `GetCommonEdges`, in primary B-rep list order, paired with other mates.
    fn common_edges(&self, primary: &Brep, other: &Brep) -> Result<(Vec<EdgeId>, Vec<EdgeId>)>;
    /// Not upstream: the 3D tolerance the face pairs were intersected at
    /// (`m_dThisApproxTol3d`), which the joined screw wall backstop
    /// (`boolean::screw_edge_run`) asks the closed-form section at.
    fn approx_tol_3d(&self) -> f64;
    /// `GetCommonVertices`, in primary B-rep list order.
    fn common_vertices(
        &self,
        primary: &Brep,
        other: &Brep,
    ) -> Result<(Vec<VertexId>, Vec<VertexId>)>;
    /// `GetOtherMate` for a primary edge.
    fn edge_mate(&self, edge: EdgeId) -> Option<EdgeId>;
    /// `GetOtherMate` for a primary face.
    fn face_mate(&self, face: FaceId) -> Option<FaceId>;
    /// `Relate` for coincident faces (the `topology_intersector_p1` port).
    fn relate_faces(
        &mut self,
        primary: &mut Brep,
        face: FaceId,
        other: &mut Brep,
        other_face: FaceId,
    ) -> Result<()>;
    /// `FixFoundFaceCoincidence`: adapter target is `merge_p1` with the live edge maps;
    /// a mismatch runs `MergeCoincidentSurfaces` on the operands with these kernels and
    /// the attributes its edits notify.
    fn fix_face_coincidence(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        other: &mut Brep,
        attributes: &mut AttributeStore,
        face: FaceId,
        other_face: FaceId,
    ) -> Result<(Vec<FaceId>, Vec<FaceId>, bool)>;
    /// `ProcessWiresAndShellVertices`: adapter target is `merge_p5` using the same mates.
    /// Build `VertexCopy` with these caller attributes and the adapter's records;
    /// no separate attribute store may be retained by the adapter.
    fn process_wires(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        other: &mut Brep,
        state: &mut ManifoldState,
        attributes: &mut AttributeStore,
        operation: BooleanOperation,
        primary_mark: MarkType,
        other_mark: MarkType,
        keep: &mut Vec<EdgeId>,
    ) -> Result<()>;
    /// `sm_FindBrepRegionOfOtherFace`: adapter target is `merge_p1` with live edge maps.
    fn find_region_of_other_face(
        &mut self,
        k: &Kernel,
        primary: &mut Brep,
        other: &mut Brep,
        faceuse: FaceuseId,
    ) -> Result<Option<RegionId>>;
    /// [`Self::find_region_of_other_face`] constrained to the operation's kept void/solid side
    /// of `primary` when that side is unique.
    fn find_region_of_other_face_with_void(
        &mut self,
        k: &Kernel,
        primary: &mut Brep,
        other: &mut Brep,
        faceuse: FaceuseId,
        required_void: Option<bool>,
    ) -> Result<Option<RegionId>> {
        let _ = required_void;
        self.find_region_of_other_face(k, primary, other, faceuse)
    }
    /// Record whether the intersection loop closed across common vertices so wrong-void
    /// region recovery does not override an open-loop face before its refusal runs (#23570).
    fn set_intersection_loop_closed(&mut self, _closed: bool) {}
    /// `PropagateOtherSrcRegionAttribs`: adapter target is `merge_p1` with source lookups
    /// and the contexts' notification handlers. Its ordinary status is ignored.
    fn propagate_regions(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &Brep,
        other: &Brep,
        attributes: &mut AttributeStore,
        operation: BooleanOperation,
    ) -> Result<()>;
    /// `BooleanPostProcess(FALSE)`: adapter target is `merge_p1` with intersection lists
    /// and live mates rather than all topology objects.
    fn post_process(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        attributes: &mut AttributeStore,
        state: &ManifoldState,
        check_all_edges: bool,
    ) -> Result<()>;
    /// A globally distinct attribute/notification identity for an arena entity.
    /// `other` distinguishes equal ids in independently owned arenas.
    fn object_key(&self, other: bool, entity: MergeEntity) -> ObjectKey;
    /// Whether a partial-merge subset exists and excludes this other face's
    /// surface. Uses surface identity, not face identity.
    fn excluded_surface(&self, other: &Brep, face: FaceId) -> Result<bool>;

    /// `IntersectInsertRelate()`; all subsequent orchestration remains after it.
    fn intersect_insert_relate(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        other: &mut Brep,
        attributes: &mut AttributeStore,
    ) -> Result<()>;
    /// `RemoveRelationship(pFace,pOtherFace)`.
    fn remove_relationship(&mut self, face: FaceId, other_face: FaceId) -> Result<()>;
    /// Not upstream (#21822): relates the pair `to` (an edge of the B-rep, an edge of the
    /// other) in place of the pair `from` (`RemoveRelationship`, then `Relate`, as the stitch
    /// re-mates a glued edge), so a copied face is joined to the edge a kept face has
    /// (`remate_edges_beside`).
    fn remate_edge(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        other: &mut Brep,
        attributes: &mut AttributeStore,
        from: (EdgeId, EdgeId),
        to: (EdgeId, EdgeId),
    ) -> Result<()>;
    /// Reset `m_bTopologyDeleted` before attempting to close a single vertex.
    fn clear_topology_deleted(&mut self);
    /// Current `m_bTopologyDeleted`, including changes during a failed close.
    fn topology_deleted(&self) -> bool;
    /// `CloseIntersectionLoop(pVertex,bMadeNewTopology,sDelVerts,sDelEdges)`. The
    /// callgraph omits this live callee; it is co-ported into
    /// `boolean.topology_intersector_p2`
    /// (`TopologyIntersector::close_intersection_loop`). `made_new_topology` is
    /// written only on success. `deleted` receives the primary vertices and edges its
    /// intersections deleted, also when it fails. Topology it inserts notifies through
    /// `attributes`. The retry/cleanup tail stays at the call site.
    fn close_intersection_loop(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        other: &mut Brep,
        attributes: &mut AttributeStore,
        vertex: VertexId,
        made_new_topology: &mut bool,
        deleted: &mut (Vec<VertexId>, Vec<EdgeId>),
    ) -> Result<()>;
    /// `FixGaps(sSingleVertices,bModifiedTopology,sDelVerts,sDelEdges)`.
    fn fix_gaps(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        other: &mut Brep,
        attributes: &mut AttributeStore,
        single_vertices: &[VertexId],
    ) -> Result<FixedGaps>;
    /// `MakeFaceuse(pFU1,pOldRegion,pNewRegion,pOrigRegion,&NewFs)`
    /// (`boolean::merge::p2::make_faceuse` with the same mates).
    /// Its copy notifications use this same caller store, including when a face
    /// already has a mate. Build `TopologyCopy` with these attributes.
    fn make_faceuse(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        other: &mut Brep,
        attributes: &mut AttributeStore,
        faceuse: FaceuseId,
        original_region: Option<RegionId>,
    ) -> Result<MadeFaceuse>;
    /// `DeleteFaces(sDelFaces,&sKeepAsWires)`; the wire list is non-null even empty.
    fn delete_faces(
        &mut self,
        kernels: &mut BooleanKernels<'_>,
        primary: &mut Brep,
        attributes: &mut AttributeStore,
        faces: &[FaceId],
        keep_wires: Option<&[EdgeId]>,
    ) -> Result<()>;
}

/// Typed entities used for attribute identities; ids stay operand-local.
#[derive(Debug, Clone, Copy)]
pub enum MergeEntity {
    /// A region.
    Region(RegionId),
    /// A face.
    Face(FaceId),
    /// An edge.
    Edge(EdgeId),
    /// A vertex.
    Vertex(VertexId),
}

/// `value`, or a defect naming the link `why` the kernel failed to keep (each call names
/// its own link; no shared phrase).
#[track_caller]
pub fn linked<T>(value: Option<T>, stage: BooleanStage, why: &'static str) -> Result<T> {
    value.ok_or_else(|| SolidError::boolean_null_defect(OP, stage, why))
}

/// The operand in `slot`, which the caller passes (an empty slot is the caller's).
pub fn operand(slot: &mut Option<Brep>) -> Result<&mut Brep> {
    slot.as_mut()
        .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::MergeWithoutOperands))
}

pub fn ignored<T>(result: Result<T>) -> Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(error) if error.is_unported_or_cancelled() => Err(error),
        Err(_) => Ok(None),
    }
}

pub fn pairs<A>(a: &[A], b: &[A]) -> Result<()> {
    if a.len() != b.len() {
        return Err(SolidError::invalid_input(
            OP,
            "unpaired common/coincident objects",
        ));
    }
    Ok(())
}

#[derive(Default)]
pub struct Faces {
    pub keep: Vec<FaceId>,
    pub other_keep: Vec<FaceId>,
    pub delete: Vec<FaceId>,
    pub other_delete: Vec<FaceId>,
    pub primary_sets: Vec<Vec<FaceId>>,
    pub other_sets: Vec<Vec<FaceId>>,
    /// Not upstream (#17118): the tangent patches found at common edges, resolved by
    /// [`resolve_tangent_patches`] once every common edge has been visited.
    pub tangent_patches: Vec<TangentPatch>,
    /// Not upstream (#21931): each face of the other body that [`resolve_tangent_patches`]
    /// kept, with its partner face in the primary, for [`kept_patch_region`].
    pub kept_patches: Vec<(FaceId, FaceId)>,
}

/// Not upstream (#17118): a face found coincident at a common edge with a face of the other
/// body on a surface of another analytic kind, which the coincidence repair did not pair with
/// it (or whose partner was classified first). The source face is `of` when `reverse`, `pf`
/// otherwise; `keep` is what [`coincident_keep`] gives the pair.
#[derive(Clone, Copy)]
pub struct TangentPatch {
    pub reverse: bool,
    pub pf: FaceId,
    pub of: FaceId,
    pub keep: Option<bool>,
}

// `slice_same` (`Slice` with a primary face bounding material only; WR-254): that
// material lies on the side the sheet's `SM_OT_SAME` faceuse bounds. Upstream gives
// `SM_BO_SLICE` the difference rule, which never deletes a pair against a sheet (void on
// both sides), so a face lying in the slicing sheet is kept in both parts (issue #528,
// WR-254). The fix keeps such a pair on the sheet's same side only, the rule step 7.4d
// uses for radial sectors; other primary faces keep the difference rule.
pub fn coincident_keep(
    operation: BooleanOperation,
    same_side: bool,
    non_solid: bool,
    slice_same: Option<bool>,
) -> Option<bool> {
    match operation {
        BooleanOperation::Union | BooleanOperation::Intersection => Some(same_side || non_solid),
        BooleanOperation::Difference => Some(!same_side || non_solid),
        BooleanOperation::Slice => Some(slice_same.unwrap_or(!same_side || non_solid)),
        BooleanOperation::ExclusiveOr => Some(false),
        BooleanOperation::Merge | BooleanOperation::PartialMerge => Some(true),
        _ => None,
    }
}

pub fn region_keep(
    operation: BooleanOperation,
    other: bool,
    is_void: bool,
    slice_same: Option<bool>,
) -> Option<bool> {
    match operation {
        BooleanOperation::Union => Some(is_void),
        BooleanOperation::Difference => Some(if other { !is_void } else { is_void }),
        BooleanOperation::Slice => Some(if other {
            !is_void
        } else {
            slice_same.unwrap_or(is_void)
        }),
        BooleanOperation::Intersection => Some(!is_void),
        BooleanOperation::ExclusiveOr
        | BooleanOperation::Merge
        | BooleanOperation::PartialMerge => Some(true),
        _ => None,
    }
}

/// The `is_void` parity of the primary region in which unmated faces of `faces.other_keep`
/// lie for `operation` (`Union` keeps other faces in void regions; `Difference`,
/// `Intersection` and `Slice` keep them in solid regions; operations keeping both sides
/// return `None`).
pub fn other_keep_void(operation: BooleanOperation) -> Option<bool> {
    match (
        region_keep(operation, true, true, None),
        region_keep(operation, true, false, None),
    ) {
        (Some(true), Some(false)) => Some(true),
        (Some(false), Some(true)) => Some(false),
        _ => None,
    }
}

/// Not upstream (#17118, #21931): classifies each tangent patch still unclassified once every
/// common edge has been visited. A face on a surface of another kind than the face it coincides
/// with lies on it only over a tangent patch within the tolerance, so within the tolerance it is
/// a copy of that part of its partner. The operation keeps one copy of coincident faces or none
/// ([`coincident_keep`]). With one, the copy is the partner's when the partner is kept, so the
/// patch goes, and the patch's when the partner is deleted. With none (a difference of faces
/// facing the same way, a union or intersection of faces facing opposite ways), a deleted
/// partner takes the patch with it. A kept partner still covers the patch, since the imprint
/// drew no edge round the patch in it, so the space between the two, thinner than the
/// tolerance, lies against a face of the result, and the patch is kept to close it: a wedge
/// less a part whose round grazes the wedge's plane keeps that plane (it lies outside the
/// part), and the round's sliver on it closes the leftover beside it. Which side of the partner
/// the patch lies on is below the tolerance, so it is not read. A patch whose partner is
/// classified by a later patch is visited again, so the order of the list does not matter; a
/// patch whose partner is still unclassified when a pass classifies nothing more is left to the
/// ray, as before.
/// Side membership sets mirroring [`Faces`]'s keep/delete lists during
/// [`resolve_tangent_patches`] so partner classification lookups stay O(log F) while keeping
/// the underlying `Vec`s in bit-for-bit identical order.
pub struct FaceClassSets {
    keep: BTreeSet<FaceId>,
    delete: BTreeSet<FaceId>,
    other_keep: BTreeSet<FaceId>,
    other_delete: BTreeSet<FaceId>,
}

/// Outcome of inspecting one [`TangentPatch`]: either settled (optionally naming the newly
/// classified `(is_other, face)` so patches waiting on it can wake), or still pending on the
/// given `(reverse, partner_face)` key.
pub enum PatchStep {
    Settled(Option<(bool, FaceId)>),
    Waiting((bool, FaceId)),
}

pub fn resolve_tangent_patches(
    kernels: &BooleanKernels<'_>,
    state: &mut ManifoldState,
    faces: &mut Faces,
    marks: (MarkType, MarkType),
) {
    let patches = std::mem::take(&mut faces.tangent_patches);
    if patches.is_empty() {
        return;
    }
    let mut sets = FaceClassSets {
        keep: faces.keep.iter().copied().collect(),
        delete: faces.delete.iter().copied().collect(),
        other_keep: faces.other_keep.iter().copied().collect(),
        other_delete: faces.other_delete.iter().copied().collect(),
    };
    let mut waiting: BTreeMap<(bool, FaceId), Vec<usize>> = BTreeMap::new();
    let mut ready_next_pass: BTreeSet<usize> = BTreeSet::new();

    for (idx, &patch) in patches.iter().enumerate() {
        match resolve_tangent_patch(kernels, state, faces, &mut sets, marks, patch) {
            PatchStep::Settled(Some((classified_other, classified_face))) => {
                // Patches waiting on `classified_face` have `reverse == !classified_other`;
                // every index already recorded in `waiting` precedes `idx`, so it belongs to
                // the next pass (matching a pass-by-pass `retain` sweep).
                if let Some(woken) = waiting.remove(&(!classified_other, classified_face)) {
                    ready_next_pass.extend(woken);
                }
            }
            PatchStep::Settled(None) => {}
            PatchStep::Waiting(key) => {
                waiting.entry(key).or_default().push(idx);
            }
        }
    }

    while !ready_next_pass.is_empty() {
        let mut current_pass = std::mem::take(&mut ready_next_pass);
        while let Some(idx) = current_pass.pop_first() {
            let Some(&patch) = patches.get(idx) else {
                continue;
            };
            if let PatchStep::Settled(Some((classified_other, classified_face))) =
                resolve_tangent_patch(kernels, state, faces, &mut sets, marks, patch)
            {
                if let Some(woken) = waiting.remove(&(!classified_other, classified_face)) {
                    for w in woken {
                        if w > idx {
                            current_pass.insert(w);
                        } else {
                            ready_next_pass.insert(w);
                        }
                    }
                }
            }
        }
    }
}

/// One patch of [`resolve_tangent_patches`]: classifies its source face if its partner is
/// already classified, or returns the partner key it is waiting on.
fn resolve_tangent_patch(
    kernels: &BooleanKernels<'_>,
    state: &mut ManifoldState,
    faces: &mut Faces,
    sets: &mut FaceClassSets,
    marks: (MarkType, MarkType),
    patch: TangentPatch,
) -> PatchStep {
    let TangentPatch {
        reverse,
        pf,
        of,
        keep,
    } = patch;
    let Some(keep_copy) = keep else {
        return PatchStep::Settled(None);
    };
    let (source_marked, partner_kept, partner_deleted) = if reverse {
        (
            state
                .other_marks
                .is_marked(kernels.other(), Entity::Face(of), marks.1),
            sets.keep.contains(&pf),
            sets.delete.contains(&pf),
        )
    } else {
        (
            state
                .primary_marks
                .is_marked(kernels.primary, Entity::Face(pf), marks.0),
            sets.other_keep.contains(&of),
            sets.other_delete.contains(&of),
        )
    };
    if source_marked {
        return PatchStep::Settled(None);
    }
    if !partner_kept && !partner_deleted {
        let partner = if reverse { pf } else { of };
        return PatchStep::Waiting((reverse, partner));
    }
    let keep_source = keep_copy != partner_kept;
    if reverse {
        state
            .other_marks
            .mark(kernels.other(), Entity::Face(of), marks.1);
        if keep_source {
            faces.kept_patches.push((of, pf));
            faces.other_keep.push(of);
            sets.other_keep.insert(of);
        } else {
            faces.other_delete.push(of);
            sets.other_delete.insert(of);
        }
        PatchStep::Settled(Some((true, of)))
    } else {
        state
            .primary_marks
            .mark(kernels.primary, Entity::Face(pf), marks.0);
        if keep_source {
            faces.keep.push(pf);
            sets.keep.insert(pf);
        } else {
            faces.delete.push(pf);
            sets.delete.insert(pf);
        }
        PatchStep::Settled(Some((false, pf)))
    }
}

/// Not upstream (#21931): the region a face `f` of the other body is made in when
/// [`resolve_tangent_patches`] kept it. The patch lies on its partner within the tolerance, so
/// a radial sector at its edges or a point on them can fall on either side of the partner, and
/// made in the region on the wrong side it splits no region with the faces it bounds the result
/// with. Its side is the one where the operation keeps the other body's faces
/// ([`region_keep`]): of the two regions the partner lies between, the one on that side. `None`
/// for a face that is no kept patch, or a partner with that side on both or neither of its
/// faces (no face between a solid and its outside), which is placed as any other face.
pub fn kept_patch_region(
    primary: &Brep,
    operation: BooleanOperation,
    faces: &Faces,
    f: FaceId,
) -> Result<Option<RegionId>> {
    let Some(&(_, partner)) = faces.kept_patches.iter().find(|&&(of, _)| of == f) else {
        return Ok(None);
    };
    let Some(fu) = face::faceuses(primary, partner)?.0 else {
        return Ok(None);
    };
    let (r1, r2) = region_pair(primary, fu)?;
    let kept = |r: RegionId| -> Result<bool> {
        Ok(region_keep(operation, true, void(primary, r)? != 0, None) == Some(true))
    };
    Ok(match (kept(r1)?, kept(r2)?) {
        (true, false) => Some(r1),
        (false, true) => Some(r2),
        _ => None,
    })
}

/// Not upstream (#17118, #25632): a bound on how far any point of `f` lies from
/// the plane of `partner_face`, for a cylinder, cone, spline patch or revolution. A spline uses
/// its certified net restricted to its trimmed UV domain; `None` when no bound
/// is known. The cone bound below is proved from its boundary.
///
/// Every point of the cone is `O + h A + R(h) (cos t E1 + sin t E2)` with `R(h) = r + h tan(a)`,
/// and the plane's signed distance `n . (X - P)` there is `C + D h + R(h) S(t)` with `S` a
/// sinusoid. With `R` positive, that is linear in `h` for each `t`, so over a box
/// `[t0, t1] x [h0, h1]` it is extreme at `h0` or `h1` and at `S`'s extremes over `[t0, t1]`,
/// which are at the ends or at `S`'s crest or trough. The box comes from the face's boundary:
/// its vertices, each line edge's ends and every control point of each B-spline edge's Bezier
/// segments (a B-spline with positive weights lies in the convex hull of those). `h` is linear,
/// so the hull's `h` range holds the boundary's. The angles are measured from the points' mean
/// direction about the axis and must all lie within a quarter turn of it, so the hull lies in a
/// half-space bounded by a plane through the axis and its angles lie between the points'. A face
/// with one loop that does not wind round the axis is the region inside that loop, so it lies in
/// the box of its boundary. The box is widened by the face's edge tolerances, since the edges
/// lie only within those of the cone.
fn face_gap_to_plane(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    partner: &Brep,
    partner_face: FaceId,
) -> Result<Option<f64>> {
    use crate::curve::curve::CurveKind;
    use crate::surface::implicit::{AnalyticSupport, Implicit};
    let implicit = |b: &Brep, f: FaceId| -> Result<Option<Implicit>> {
        Ok(b.face(f)?
            .surface
            .as_ref()
            .and_then(AnalyticSupport::of)
            .map(|support| support.implicit()))
    };
    let Some(Implicit::Plane {
        origin: plane_origin,
        normal,
    }) = implicit(partner, partner_face)?
    else {
        return Ok(None);
    };
    if b.face(f)?.surface.as_ref().is_some_and(|surface| {
        matches!(
            surface.kind(),
            crate::surface::surface::SurfaceKind::BSpline(_)
                | crate::surface::surface::SurfaceKind::SurfOfRevolution(_)
        ) && !surface.net_is_fitted()
    }) {
        // A query that cannot be answered gives no bound, not a refusal.
        let Some(Some(domain)) =
            ignored(crate::topology::face::p1::certified_uv_trim_domain(k, b, f))?
        else {
            return Ok(None);
        };
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            return Ok(None);
        };
        let gap = spline_patch_gap_to_plane(k, surface, &domain, plane_origin, normal);
        return Ok(ignored(gap)?.flatten());
    }
    let Some(Implicit::Cone {
        origin,
        axis,
        radius,
        tan_angle,
    }) = implicit(b, f)?
    else {
        return Ok(None);
    };
    if face::loops(b, f, false, None)?.len() != 1 {
        return Ok(None);
    }
    // the boundary's hull points, and the widest edge tolerance
    let mut points = Vec::new();
    let mut widen = 0.0_f64;
    for v in crate::topology::face::p4::vertices(b, f, None, false, None)? {
        points.push(vertex::point(b, v)?);
    }
    for e in crate::topology::face::p4::edges(b, f, None, false, None)? {
        let edge = b.edge(e)?;
        widen = widen.max(edge.tolerance);
        let Some(curve) = edge.curve.as_ref() else {
            return Ok(None);
        };
        match curve.kind() {
            CurveKind::Line(_) => {
                for t in [0.0, 1.0] {
                    points.push(curve.evaluate_point(k, edge.interval.evaluate(t))?);
                }
            }
            CurveKind::BSpline(spline) => {
                let Some(nurb) = spline.nurb.as_ref() else {
                    return Ok(None);
                };
                for segment in nurb.decompose_bez()? {
                    for c in segment.cpts() {
                        let w = if c.w == crate::nurbs::math::NOW {
                            1.0
                        } else {
                            c.w
                        };
                        if w.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                            return Ok(None);
                        }
                        points.push(Vec3::new(c.x / w, c.y / w, c.z / w));
                    }
                }
            }
            _ => return Ok(None),
        }
    }
    Ok(cone_box_gap(
        (origin, axis, radius, tan_angle),
        (plane_origin, normal),
        &points,
        widen,
    ))
}

/// A spline or revolution face's distance to a plane over its whole UV rectangle.
/// A revolution's rational net is exact, so its restricted positive-weight hull
/// encloses the swept profile, including angular extrema between trim edges. The
/// certified box encloses the restricted net with positive weights and rounding;
/// interval subtraction and projection include rounding in the plane distance too.
/// An oblique plane may give a coarse bound, but never an underestimate.
pub fn spline_patch_gap_to_plane(
    k: &Kernel,
    surface: &crate::surface::surface::Surface,
    domain: &crate::geom::extent2d::Extent2d,
    origin: Point3,
    normal: Vec3,
) -> Result<Option<f64>> {
    use crate::blend::fillet_section::interval::Ivl;
    use crate::surface::surface::SurfaceKind;
    if !matches!(
        surface.kind(),
        SurfaceKind::BSpline(_) | SurfaceKind::SurfOfRevolution(_)
    ) || surface.net_is_fitted()
    {
        return Ok(None);
    }
    let Some(bounds) = surface.certified_bounding_box(k, domain)? else {
        return Ok(None);
    };
    let (lo, hi) = (bounds.min(), bounds.max());
    let distance = (Ivl::new(lo.x, hi.x) - Ivl::from(origin.x)) * Ivl::from(normal.x)
        + (Ivl::new(lo.y, hi.y) - Ivl::from(origin.y)) * Ivl::from(normal.y)
        + (Ivl::new(lo.z, hi.z) - Ivl::from(origin.z)) * Ivl::from(normal.z);
    let gap = distance.lo.abs().max(distance.hi.abs());
    Ok(gap.is_finite().then_some(gap))
}

/// The bound of [`face_gap_to_plane`] for a face whose boundary lies in the convex hull of
/// `points`, within `widen` of the cone `(O, A, r, tan(a))`, against the plane `(P, n)`.
///
/// Rounding, with `g(m)` the bound `m u / (1 - m u)` on `m` roundings (`u` the unit roundoff)
/// and `s` the size of every coordinate, `|O| + |P| + max |X|`:
///
/// - Each point's height `(X - O) . A` and radial vector take at most 8 roundings of terms
///   below `s`, so they are within `g(8) s`. The frame `E1` (the normalised mean) and
///   `E2 = A x E1` are within `g(8)` of an orthonormal frame, which turns each point's angle
///   by at most `g(16) s / rho` with its components' error, `rho` the least radial distance,
///   plus two units in the last place of `atan2`. The box is widened by those margins, so it
///   holds the exact heights and angles.
/// - The distance `C + D h + R(h) S(t)` is computed from `C` (5 roundings), `D` (3), `R(h)` (3),
///   and `S(t)`, whose coefficients carry the frame's `g(16)` and whose sine and cosine are
///   within one unit in the last place each; with the sum's own 3 roundings, each value is
///   within `g(32)` of the sizes of its terms, at most `|O| + |P| + max |h| + max R(h)`.
///   That is added to the bound.
/// - A crest or trough is counted whenever it falls within `1e-9` of the box. Counting one
///   that falls just outside only raises the bound, since `|S|` never exceeds its amplitude.
pub fn cone_box_gap(
    (origin, axis, radius, tan_angle): (Vec3, Vec3, f64, f64),
    (plane_origin, normal): (Vec3, Vec3),
    points: &[Vec3],
    widen: f64,
) -> Option<f64> {
    use crate::nurbs::math::gamma;
    use std::cmp::Ordering;
    use std::f64::consts::PI;
    // each point's height and radial vector about the axis
    let about = |x: Vec3| {
        let v = x - origin;
        let h = v.dot(axis);
        (h, v - axis * h)
    };
    let mean = points
        .iter()
        .fold(Vec3::new(0.0, 0.0, 0.0), |m, &x| m + about(x).1);
    if points.is_empty() || mean.length() == 0.0 {
        return None;
    }
    let s = origin.length()
        + plane_origin.length()
        + points.iter().map(|x| x.length()).fold(0.0_f64, f64::max);
    let e1 = mean * (1.0 / mean.length());
    let e2 = axis.cross(e1);
    let (mut h0, mut h1, mut t0, mut t1) = (f64::MAX, f64::MIN, 0.0_f64, 0.0_f64);
    let mut rho = f64::MAX;
    for &x in points {
        let (h, v) = about(x);
        let t = det::atan2(v.dot(e2), v.dot(e1));
        if t.abs().partial_cmp(&(0.5 * PI)) != Some(Ordering::Less) {
            return None;
        }
        (h0, h1, t0, t1) = (h0.min(h), h1.max(h), t0.min(t), t1.max(t));
        rho = rho.min(v.length());
    }
    let r_at = |h: f64| radius + tan_angle * h;
    let r_min = r_at(h0).min(r_at(h1));
    if r_min.partial_cmp(&widen) != Some(Ordering::Greater)
        || rho.partial_cmp(&(gamma(16) * s)) != Some(Ordering::Greater)
    {
        return None;
    }
    // a point within `widen` of the cone where its radius is `R` turns by at most this
    let spread = det::asin((widen / (r_min - widen)).min(1.0));
    let margin_h = widen + gamma(8) * s;
    let margin_t = spread + gamma(16) * s / rho + 4.0 * f64::EPSILON;
    let (h0, h1, t0, t1) = (h0 - margin_h, h1 + margin_h, t0 - margin_t, t1 + margin_t);
    let (r0, r1) = (r_at(h0), r_at(h1));
    if !(r0 > 0.0 && r1 > 0.0 && t1 - t0 < PI) {
        return None;
    }
    // the signed distance C + D h + R(h) (alpha cos t + beta sin t)
    let c = normal.dot(origin - plane_origin);
    let d = normal.dot(axis);
    let (alpha, beta) = (normal.dot(e1), normal.dot(e2));
    let sine = |t: f64| alpha * det::cos(t) + beta * det::sin(t);
    let crest = det::atan2(beta, alpha);
    let (mut s_min, mut s_max) = (sine(t0).min(sine(t1)), sine(t0).max(sine(t1)));
    let amplitude = det::hypot(alpha, beta);
    for (peak, value) in [(crest, amplitude), (crest + PI, -amplitude)] {
        // the peak's turn nearest the box
        let at = peak + 2.0 * PI * ((0.5 * (t0 + t1) - peak) / (2.0 * PI)).round();
        if t0 - 1e-9 <= at && at <= t1 + 1e-9 {
            s_min = s_min.min(value);
            s_max = s_max.max(value);
        }
    }
    let mut gap = 0.0_f64;
    for (h, r) in [(h0, r0), (h1, r1)] {
        gap = gap
            .max((c + d * h + r * s_max).abs())
            .max((c + d * h + r * s_min).abs());
    }
    let size = origin.length() + plane_origin.length() + h0.abs().max(h1.abs()) + r0.max(r1);
    Some(gap + gamma(32) * size)
}

/// Not upstream (#17118): whether every one of `points` (the source face's vertices and three
/// points along each of its edges) classifies to the partner face `f` of `b`, its inside, an
/// edge or a vertex, within `tol`, so that the source face lies within the partner face's
/// trimmed extent, not only on its surface. The classification builds the face's UV trim
/// curves, so it runs on a scratch copy of `b`. A point the classification cannot place
/// counts as outside.
pub fn points_in_face(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    points: &[Vec3],
    tol: f64,
) -> Result<bool> {
    use crate::intersect::point_class::PointClassification;
    use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
    let mut scratch = b.clone_sharing_surface_caches();
    for &point in points {
        let mut pc = PointClassification::new(tol);
        match point_3d_classify(
            k,
            &mut scratch,
            f,
            point,
            tol,
            false,
            &mut pc,
            Point3dClassifyOptions::default(),
        ) {
            Ok(()) => {}
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(false),
        }
        if !matches!(
            pc.point_class(),
            PointClassType::Face | PointClassType::Edge | PointClassType::Vertex
        ) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The points of face `f` that [`points_in_face`] classifies: its vertices and the points a
/// quarter, half and three quarters along each edge.
fn face_boundary_points(k: &Kernel, b: &Brep, f: FaceId) -> Result<Vec<Vec3>> {
    let mut points = Vec::new();
    for v in crate::topology::face::p4::vertices(b, f, None, false, None)? {
        points.push(vertex::point(b, v)?);
    }
    for e in crate::topology::face::p4::edges(b, f, None, false, None)? {
        let edge = b.edge(e)?;
        if let Some(curve) = edge.curve.as_ref() {
            for t in [0.25, 0.5, 0.75] {
                points.push(curve.evaluate_point(k, edge.interval.evaluate(t))?);
            }
        }
    }
    Ok(points)
}

/// Not upstream (#17118, #25632): whether the source face of a tangent patch (`of` when `reverse`, `pf`
/// otherwise) is a copy of part of its partner face: it lies within the tolerance of the
/// partner's surface everywhere, proved for a cylinder, cone, B-spline patch or revolution against
/// a plane ([`face_gap_to_plane`]), and its boundary lies within the partner face's trimmed
/// extent ([`points_in_face`]). Any other face is left to the ray.
pub fn within_partner(
    kernels: &BooleanKernels<'_>,
    primary: &Brep,
    pf: FaceId,
    other: &Brep,
    of: FaceId,
    reverse: bool,
) -> Result<bool> {
    let (sk, sb, sf, pk, pb, ppf) = if reverse {
        (kernels.other(), other, of, &*kernels.primary, primary, pf)
    } else {
        (&*kernels.primary, primary, pf, kernels.other(), other, of)
    };
    let tol = face::tolerance(sb, sf)?.max(face::tolerance(pb, ppf)?);
    if !face_gap_to_plane(sk, sb, sf, pb, ppf)?.is_some_and(|g| g <= tol) {
        return Ok(false);
    }
    let Some(points) = ignored(face_boundary_points(sk, sb, sf))? else {
        return Ok(false);
    };
    Ok(ignored(points_in_face(pk, pb, ppf, &points, tol))? == Some(true))
}

pub fn region_pair(b: &Brep, fu: FaceuseId) -> Result<(RegionId, RegionId)> {
    Ok((
        linked(
            eu::faceuse_region(b, fu)?,
            BooleanStage::Classify,
            "a face use of a face lies in no region, though the kernel keeps every face \
             use's shell in a region",
        )?,
        linked(
            eu::faceuse_region(
                b,
                linked(
                    eu::faceuse_mate(b, fu)?,
                    BooleanStage::Classify,
                    "a face use has no mate, though the kernel makes every face with a pair \
                     of face uses",
                )?,
            )?,
            BooleanStage::Classify,
            "a face use's mate lies in no region, though the kernel keeps every face use's \
             shell in a region",
        )?,
    ))
}

/// Not upstream (WR-619): a face to be deleted with the infinite region on one side and a
/// solid region on the other, and the face uses, on faces that stay, that bound that solid.
pub struct SolidLeak {
    pub face: FaceId,
    pub region: RegionId,
    pub bounding: Vec<FaceuseId>,
}

/// Not upstream (WR-619): one [`SolidLeak`] per solid region that a face of `delete` lies
/// between it and the infinite region (the first such face names it). Deleting such a face
/// joins the solid to the outside unless the other body's solid lies just across it.
pub fn solid_leaks(b: &Brep, delete: &[FaceId]) -> Result<Vec<SolidLeak>> {
    let Some(infinite) = b.infinite_region() else {
        return Ok(Vec::new());
    };
    let mut leaks: Vec<SolidLeak> = Vec::new();
    for &f in delete {
        let Some(fu) = face::faceuses(b, f)?.0 else {
            continue;
        };
        let (r1, r2) = region_pair(b, fu)?;
        let inside = match (r1 == infinite, r2 == infinite) {
            (true, false) => r2,
            (false, true) => r1,
            _ => continue,
        };
        if void(b, inside)? == 0 && !leaks.iter().any(|l| l.region == inside) {
            leaks.push(SolidLeak {
                face: f,
                region: inside,
                bounding: Vec::new(),
            });
        }
    }
    if leaks.is_empty() {
        return Ok(leaks);
    }
    let deleted: BTreeSet<FaceId> = delete.iter().copied().collect();
    for f in bp::faces(b, None)? {
        if deleted.contains(&f) {
            continue;
        }
        let (fu1, fu2) = face::faceuses(b, f)?;
        for fu in [fu1, fu2].into_iter().flatten() {
            let Some(r) = eu::faceuse_region(b, fu)? else {
                continue;
            };
            for leak in leaks.iter_mut().filter(|l| l.region == r) {
                leak.bounding.push(fu);
            }
        }
    }
    Ok(leaks)
}

/// Not upstream (WR-619): whether the solid a [`SolidLeak`]'s face bounded still lies in a
/// solid region. Each face use that bounded it and is left must lie in a region that is
/// neither the infinite one nor a void: the solid's material is in one of the operands, so
/// a use whose side ends outside or in a void shows a wrong union. When no such use is left
/// the solid cannot be located; the test is then the whole-body one, `b` has a solid region
/// ([`has_solid_region`]), so that case refuses exactly what it refused before the per-leak
/// check.
pub fn leak_stays_solid(b: &Brep, leak: &SolidLeak) -> Result<bool> {
    let infinite = b.infinite_region();
    let mut located = false;
    for &fu in &leak.bounding {
        if b.faceuses().get(fu).is_none() {
            continue;
        }
        let Some(r) = eu::faceuse_region(b, fu)? else {
            continue;
        };
        if Some(r) == infinite || void(b, r)? != 0 {
            return Ok(false);
        }
        located = true;
    }
    if located {
        return Ok(true);
    }
    has_solid_region(b)
}

/// Not upstream (WR-619): whether `b` has a solid region other than the infinite one.
pub fn has_solid_region(b: &Brep) -> Result<bool> {
    let infinite = b.infinite_region();
    for r in bp::regions(b, None)? {
        if Some(r) != infinite && void(b, r)? == 0 {
            return Ok(true);
        }
    }
    Ok(false)
}

pub fn void(b: &Brep, r: RegionId) -> Result<i32> {
    Ok(b.region(r)?.is_void())
}

/// Not upstream (#23570): the region's side where it is decided, `None` for an `UNSURE` (or
/// any other undecided) flag, which gives no class and so no evidence for [`sector_conflict`].
/// The classification itself reads the flag as upstream does (`void(..) != 0`); evidence for a
/// refusal must be decided, so the two differ on purpose.
pub fn decided_void(b: &Brep, r: RegionId) -> Result<Option<bool>> {
    Ok(match void(b, r)? {
        0 => Some(false),
        1 => Some(true),
        _ => None,
    })
}

fn common_count(
    intersector: &impl ManifoldIntersector,
    b: &Brep,
    v: VertexId,
) -> Result<(usize, bool)> {
    let mut count = 0;
    let mut lamina = false;
    for e in vertex::edges(b, v, None)? {
        lamina |= edge::is_lamina(b, e)?;
        if intersector.edge_mate(e).is_some() {
            count += 1;
        }
        if edge::is_closed(b, e)? {
            count += 1;
        }
    }
    Ok((count, lamina))
}

pub fn refresh_common(
    intersector: &impl ManifoldIntersector,
    primary: &Brep,
    other: &Brep,
    state: &mut ManifoldState,
) -> Result<()> {
    (state.edges, state.other_edges) = intersector.common_edges(primary, other)?;
    (state.vertices, state.other_vertices) = intersector.common_vertices(primary, other)?;
    pairs(&state.edges, &state.other_edges)?;
    pairs(&state.vertices, &state.other_vertices)
}

pub fn retain_not_deleted<T: Eq + std::hash::Hash>(items: &mut Vec<T>, deleted: &[T]) {
    if deleted.is_empty() {
        return;
    }
    if deleted.len() > 8 {
        let removed: HashSet<&T> = deleted.iter().collect();
        items.retain(|x| !removed.contains(x));
    } else {
        items.retain(|x| !deleted.contains(x));
    }
}

pub fn mark_common(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    other: &mut Brep,
    state: &mut ManifoldState,
    intersector: &mut impl ManifoldIntersector,
    lock: &MarkLock,
    manifold: bool,
    attributes: &mut AttributeStore,
) -> Result<()> {
    let mark = lock.mark_type1();
    let other_mark = lock.mark_type2();
    for _ in 0..10 {
        kernels.mark_action(|contexts| lock.new_mark(contexts))?;
        refresh_common(intersector, primary, other, state)?;
        for (&e, &oe) in state.edges.iter().zip(&state.other_edges) {
            state
                .primary_marks
                .mark(kernels.primary, Entity::Edge(e), mark);
            state
                .other_marks
                .mark(kernels.other(), Entity::Edge(oe), other_mark);
        }
        let mut single = Vec::new();
        let mut done = true;
        for (&v, &ov) in state.vertices.iter().zip(&state.other_vertices) {
            state
                .primary_marks
                .mark(kernels.primary, Entity::Vertex(v), mark);
            state
                .other_marks
                .mark(kernels.other(), Entity::Vertex(ov), other_mark);
            let (count, lamina) = common_count(intersector, primary, v)?;
            if count != 1 || lamina {
                continue;
            }
            let mut made = false;
            intersector.clear_topology_deleted();
            if manifold {
                // This could delete entities in our stored pointers:
                let mut deleted = (Vec::new(), Vec::new());
                let status = ignored(intersector.close_intersection_loop(
                    kernels,
                    primary,
                    other,
                    attributes,
                    v,
                    &mut made,
                    &mut deleted,
                ));
                retain_not_deleted(&mut state.intersection_vertices, &deleted.0);
                retain_not_deleted(&mut state.intersection_edges, &deleted.1);
                if status?.is_none() {
                    made = false;
                }
            }
            // Not upstream (#16935): a closure that deleted nothing and gave `v` a second
            // common edge (so `v` no longer ends the loop) leaves the vertex list valid and
            // closed its gap, so the pass goes on to the loop's other ends. Upstream ended
            // the pass at each closure, so its ten passes closed at most ten gaps: a cut
            // with twenty left the rest open and classified whole faces across them. A
            // closure that made topology but left `v` an end ends the pass as upstream: it
            // closed nothing, and going on would repeat such closures at the other ends
            // too (#1036's coincident skins, whose closures split edges each pass without
            // relating them).
            if made
                && !intersector.topology_deleted()
                && common_count(intersector, primary, v)?.0 != 1
            {
                done = false;
                continue;
            }
            if made || intersector.topology_deleted() {
                done = false;
                break;
            }
            single.push(v);
        }
        if done && single.len() > 1 && manifold {
            let fixed = intersector.fix_gaps(kernels, primary, other, attributes, &single)?;
            retain_not_deleted(&mut state.intersection_vertices, &fixed.deleted_vertices);
            retain_not_deleted(&mut state.intersection_edges, &fixed.deleted_edges);
            if fixed.modified_topology {
                done = false;
            }
        }
        if done {
            break;
        }
    }
    (state.vertices, state.other_vertices) = intersector.common_vertices(primary, other)?;
    pairs(&state.vertices, &state.other_vertices)?;
    state.intersection_loop_closed = true;
    for &v in &state.vertices {
        if common_count(intersector, primary, v)?.0 == 1 {
            state.intersection_loop_closed = false;
            break;
        }
    }
    intersector.set_intersection_loop_closed(state.intersection_loop_closed);
    Ok(())
}

/// Not upstream (#21822): whether `a`'s point at the middle of `ia` lies outside the box of
/// `b`'s hull points over `ib` ([`Curve::piece_hull_points`](crate::curve::curve::p2::Curve::piece_hull_points),
/// each grown by its error bound), which holds `b`'s curve there, grown by twice `tol` and a
/// margin for the point's rounding; then no bound of the two within `tol` exists. `false`
/// where the point or the hull is not certain or not finite, so that the bound decides.
pub fn far_from_hull(
    k: &Kernel,
    a: &crate::curve::curve::p2::Curve,
    ia: &crate::geom::extent1d::Extent1d,
    b: &crate::curve::curve::p2::Curve,
    ib: &crate::geom::extent1d::Extent1d,
    tol: f64,
) -> bool {
    let (Ok(p), Some(hull)) = (a.evaluate_point(k, ia.mid()), b.piece_hull_points(ib)) else {
        return false;
    };
    if hull
        .iter()
        .any(|(q, err)| !(q.x.is_finite() && q.y.is_finite() && q.z.is_finite() && err.is_finite()))
    {
        return false;
    }
    let coordinates: [fn(&Point3) -> f64; 3] = [|q| q.x, |q| q.y, |q| q.z];
    // written so that a NaN point or tolerance keeps the pair for the bound
    coordinates.iter().any(|coordinate| {
        let c = coordinate(&p);
        let (lo, hi) = hull
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), (q, err)| {
                (lo.min(coordinate(q) - err), hi.max(coordinate(q) + err))
            });
        let margin = 2.0 * tol + 1e-9 * (1.0 + c.abs());
        c < lo - margin || c > hi + margin
    })
}

/// Not upstream (#20838): whether `faces`, a flood set, holds exactly one of the face
/// occurrences round the edge of `edgeuses` (its edge uses as [`edge::edgeuses`] lists them,
/// two to a face occurrence). The common edges then part the body's faces on the two sides of
/// the edge, and the set lies on the side its face leaves the edge on. A set holding two (the
/// face on either side of an edge drawn inside it, or both faces of an edge the sheet only
/// touches from outside) reaches round to the other side.
pub fn on_one_side(
    b: &Brep,
    edgeuses: &[crate::topology::EdgeuseId],
    faces: &[FaceId],
) -> Result<bool> {
    let mut found = false;
    for &edgeuse in edgeuses.iter().step_by(2) {
        if eu::is_shell_edgeuse(b, edgeuse)? {
            continue;
        }
        if eu::face(b, edgeuse)?.is_some_and(|f| faces.contains(&f)) {
            if found {
                return Ok(false);
            }
            found = true;
        }
    }
    Ok(found)
}

/// A face classified at one common edge whose radial sector at another common edge gives the
/// other class ([`sector_conflict`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SectorConflict {
    /// The face, of the operand `in_other` names.
    pub face: FaceId,
    /// The common edge, of that operand, where its sector disagrees with the face's class.
    pub edge: EdgeId,
    /// Whether the face is the other operand's.
    pub in_other: bool,
}

/// Whether `s` is a plane, a cone or cylinder, a sphere or a torus: a surface whose distance from
/// another such is smooth and of low order ([`on_boundary_pair_deleted`]).
pub fn analytic_surface(s: &crate::surface::surface::Surface) -> bool {
    use crate::surface::surface::p2::SurfaceKind;
    matches!(
        s.kind(),
        SurfaceKind::Plane(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
    )
}

pub fn interior_face_sides(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    point: Point3,
) -> Result<((RegionId, RegionId), Vec3)> {
    use crate::intersect::point_class::PointClassification;
    use crate::nurbs::knots::Side;
    let refusal = || {
        SolidError::boolean(
            OP,
            BooleanFailure::Defect {
                stage: BooleanStage::Classify,
                why: "a coincident face has no provable interior normal",
            },
        )
    };
    let mut pc = PointClassification::new(crate::math::EFF_ZERO);
    let uv = b
        .with_rollback_on_write(
            |edit| {
                qf1::point_3d_classify_edit(
                    k,
                    edit,
                    f,
                    point,
                    crate::math::EFF_ZERO,
                    true,
                    &mut pc,
                    qf1::Point3dClassifyOptions::default(),
                )
            },
            |_| false,
        )?
        .ok_or_else(refusal)?;
    if pc.point_class() != PointClassType::Face {
        return Err(refusal());
    }
    let surface = face::surface(b, f)?.ok_or_else(refusal)?;
    let mut normal = surface.evaluate_normal(k, uv, Side::Left, Side::Left)?;
    let fu = face::upward_faceuse(b, f)?.ok_or_else(refusal)?;
    if eu::faceuse_orientation(b, fu)? == OrientType::Opposite {
        normal = -normal;
    }
    Ok((region_pair(b, fu)?, normal))
}

fn unique<T: Copy + Ord>(values: &mut Vec<T>) {
    // SmTArray::RemoveDuplicates retains the LAST occurrence of each entry.
    // Reverse/retain/reverse preserves precisely that order without pointer sort.
    let mut seen = BTreeSet::new();
    values.reverse();
    values.retain(|v| seen.insert(*v));
    values.reverse();
}

pub fn repair_lists(
    primary: &Brep,
    other: &Brep,
    operation: BooleanOperation,
    faces: &mut Faces,
) -> Result<()> {
    for list in [
        &mut faces.keep,
        &mut faces.delete,
        &mut faces.other_keep,
        &mut faces.other_delete,
    ] {
        unique(list);
    }
    let actual = bp::faces(primary, None)?;
    if actual.len() as i128 - faces.keep.len() as i128 - faces.delete.len() as i128 != 0 {
        let actual_set: BTreeSet<FaceId> = actual.iter().copied().collect();
        faces.keep.retain(|f| actual_set.contains(f));
        faces.delete.retain(|f| actual_set.contains(f));
    }
    // a patch whose partner is gone (a last coincidence repair that changed the topology) has
    // no side to be made on
    faces
        .kept_patches
        .retain(|(_, partner)| actual.contains(partner));
    let actual = bp::faces(other, None)?;
    if operation != BooleanOperation::PartialMerge
        && actual.len() as i128 - faces.other_keep.len() as i128 - faces.other_delete.len() as i128
            != 0
    {
        let actual_set: BTreeSet<FaceId> = actual.into_iter().collect();
        faces.other_keep.retain(|f| actual_set.contains(f));
        faces.other_delete.retain(|f| actual_set.contains(f));
    }
    // Confused/duplicate lists only emit SE_MSG upstream; they do not fail.
    Ok(())
}

pub fn label(attributes: &mut AttributeStore, keys: &[ObjectKey], attribute_id: u64) -> Result<()> {
    if keys.is_empty() {
        return Ok(());
    }
    let attribute = attributes.insert(Attribute::long(attribute_id, 1, Behavior::Reference))?;
    for &key in keys {
        if attributes.find_attribute(key, attribute_id).is_none() {
            attributes.add_attribute(key, attribute)?;
        }
    }
    Ok(())
}

pub fn label_classification(
    state: &ManifoldState,
    intersector: &impl ManifoldIntersector,
    faces: &Faces,
    attributes: &mut AttributeStore,
) -> Result<()> {
    let mut intersection: Vec<_> = state
        .intersection_edges
        .iter()
        .map(|&e| intersector.object_key(false, MergeEntity::Edge(e)))
        .collect();
    intersection.extend(
        state
            .intersection_vertices
            .iter()
            .map(|&v| intersector.object_key(false, MergeEntity::Vertex(v))),
    );
    label(attributes, &intersection, ids::BOOLEAN_INTERSECT)?;
    for (other, list, id) in [
        (false, &faces.delete, ids::BOOLEAN_DELETE),
        (false, &faces.keep, ids::BOOLEAN_SAVE),
        (true, &faces.other_delete, ids::BOOLEAN_DELETE),
        (true, &faces.other_keep, ids::BOOLEAN_SAVE),
    ] {
        let keys: Vec<_> = list
            .iter()
            .map(|&f| intersector.object_key(other, MergeEntity::Face(f)))
            .collect();
        label(attributes, &keys, id)?;
    }
    Ok(())
}

pub fn merge_data(attributes: &AttributeStore, key: ObjectKey) -> Option<&MergeRegionData> {
    attributes
        .find_attribute(key, ids::OTHER_REGION_ID)
        .and_then(|h| attributes.get(h))
        .and_then(Attribute::merge_region_data)
}

fn source_type(b: &Brep, r: RegionId, infinite: bool) -> Result<i64> {
    Ok(if infinite {
        2
    } else {
        i64::from(void(b, r)? != 0)
    })
}

pub fn remember_split(
    primary: &Brep,
    other: &Brep,
    intersector: &impl ManifoldIntersector,
    attributes: &mut AttributeStore,
    original: RegionId,
    new_face: FaceId,
    other_face: FaceId,
) -> Result<()> {
    let (r1, r2) = region_pair(
        primary,
        linked(
            face::upward_faceuse(primary, new_face)?,
            BooleanStage::Merge,
            "the face made from the other face has no upward face use, though the kernel \
             makes every face with its face uses",
        )?,
    )?;
    let (o1, o2) = region_pair(
        other,
        linked(
            face::upward_faceuse(other, other_face)?,
            BooleanStage::Merge,
            "the other face kept by the Boolean has no upward face use, though the kernel \
             keeps every face with its face uses",
        )?,
    )?;
    let key = |r| intersector.object_key(false, MergeEntity::Region(r));
    // Capture both handles before either AddAttribute, even when r1 == r2.
    let handle1 = attributes.find_attribute(key(r1), ids::OTHER_REGION_ID);
    let handle2 = attributes.find_attribute(key(r2), ids::OTHER_REGION_ID);
    let old_handle = if r1 == original { handle1 } else { handle2 };
    let old_infinite = old_handle
        .and_then(|h| attributes.get(h))
        .and_then(Attribute::merge_region_data)
        .is_some_and(MergeRegionData::has_this_infinite_region)
        || Some(original) == primary.infinite_region();
    let this_infinite = merge_data(attributes, key(r1))
        .is_some_and(MergeRegionData::has_this_infinite_region)
        || merge_data(attributes, key(r2)).is_some_and(MergeRegionData::has_this_infinite_region)
        || Some(r1) == primary.infinite_region()
        || Some(r2) == primary.infinite_region();
    let old_type = source_type(primary, original, old_infinite)?;
    for (r, o, handle) in [(r1, o1, handle1), (r2, o2, handle2)] {
        let other_key = intersector.object_key(true, MergeEntity::Region(o));
        let this_type = source_type(primary, r, this_infinite)?;
        let other_type = source_type(other, o, Some(o) == other.infinite_region())?;
        if let Some(handle) = handle {
            let data = linked(
                attributes
                    .get_mut(handle)
                    .and_then(Attribute::merge_region_data_mut),
                BooleanStage::Merge,
                "the region's merge-region attribute is not in the attribute table with its \
                 data, though the handle was just found by that attribute's id",
            )?;
            let first = linked(
                data.this_region(0),
                BooleanStage::Merge,
                "the region's merge-region attribute records no first region, though the \
                 Boolean makes that attribute with its first region",
            )?;
            // (fork e7ebc8d passes this status on: `SER`)
            data.set_regions(0, first, this_type, other_key, other_type)?;
        } else {
            let h = attributes.insert(Attribute::merge_region(
                key(original),
                old_type,
                other_key,
                other_type,
            ))?;
            attributes.add_attribute(key(r), h)?;
        }
    }
    Ok(())
}

pub enum OtherRegionSplit {
    /// A newly closed disjoint shell of `other` carved a single-shell bounded interior
    /// region inside `old_region`. Any point previously in `old_region` strictly outside
    /// `interior_bbox` lies in `exterior`.
    ExcludedInterior {
        exterior: RegionId,
        interior_bbox: Extent3d,
    },
    /// General split (touching boundary, nested shell, or multi-region split): fall back
    /// to live classification for any cached seed face in `old_region`.
    Opaque,
}

/// Finds the first face (in `other_keep` order) of each connected component of `other_keep`
/// that has no initially mated edges and borders `other`'s infinite region. Preserves
/// `other_keep`'s exact iteration order (never reorders faces).
pub fn outer_disjoint_seeds(
    other: &Brep,
    other_keep: &[FaceId],
    initial_mated: &BTreeSet<EdgeId>,
) -> Result<Vec<FaceId>> {
    if other_keep.len() <= 1 {
        return Ok(Vec::new());
    }

    let mut face_edge_lists: Vec<Vec<EdgeId>> = Vec::new();
    let _ = face_edge_lists.try_reserve(other_keep.len());
    let mut edge_to_faces: BTreeMap<EdgeId, Vec<usize>> = BTreeMap::new();
    let mut face_has_mated: Vec<bool> = Vec::new();
    let _ = face_has_mated.try_reserve(other_keep.len());
    for (idx, &f) in other_keep.iter().enumerate() {
        let edges = traverser::face_edges(other, f)?;
        let mut mated = false;
        for &e in &edges {
            if initial_mated.contains(&e) {
                mated = true;
            }
            edge_to_faces.entry(e).or_default().push(idx);
        }
        face_has_mated.push(mated);
        face_edge_lists.push(edges);
    }

    let other_inf = other.infinite_region();
    let mut visited = vec![false; other_keep.len()];
    let mut seeds: Vec<FaceId> = Vec::new();

    for start in 0..other_keep.len() {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut has_mated = false;
        let mut queue = VecDeque::from([start]);
        if let Some(slot) = visited.get_mut(start) {
            *slot = true;
        }
        while let Some(u) = queue.pop_front() {
            if face_has_mated.get(u).copied().unwrap_or(false) {
                has_mated = true;
            }
            if let Some(edges) = face_edge_lists.get(u) {
                for &e in edges {
                    if let Some(neighbors) = edge_to_faces.get(&e) {
                        for &v in neighbors {
                            if !visited.get(v).copied().unwrap_or(true) {
                                if let Some(slot) = visited.get_mut(v) {
                                    *slot = true;
                                }
                                queue.push_back(v);
                            }
                        }
                    }
                }
            }
        }
        if !has_mated {
            if let Some(&seed_face) = other_keep.get(start) {
                let borders_other_inf = face::upward_faceuse(other, seed_face)?
                    .map(|fu| region_pair(other, fu))
                    .transpose()?
                    .is_some_and(|(o1, o2)| (Some(o1) == other_inf) != (Some(o2) == other_inf));
                if borders_other_inf {
                    seeds.push(seed_face);
                }
            }
        }
    }

    Ok(seeds)
}

pub fn resolve_preclassified_region(
    mut region: RegionId,
    point: Point3,
    region_splits: &BTreeMap<RegionId, Vec<(usize, OtherRegionSplit)>>,
) -> Option<RegionId> {
    let mut epoch = 0usize;
    loop {
        let Some(list) = region_splits.get(&region) else {
            return Some(region);
        };
        let pos = list.partition_point(|&(ev, _)| ev < epoch);
        let Some(&(ev, ref split)) = list.get(pos) else {
            return Some(region);
        };
        match split {
            OtherRegionSplit::Opaque => return None,
            OtherRegionSplit::ExcludedInterior {
                exterior,
                interior_bbox,
            } => {
                if interior_bbox.contains_point(point, 0.0) {
                    return None;
                }
                region = *exterior;
                epoch = ev + 1;
            }
        }
    }
}

pub fn update_infinite(
    primary: &mut Brep,
    intersector: &impl ManifoldIntersector,
    attributes: &AttributeStore,
) -> Result<bool> {
    let infinite = linked(
        primary.infinite_region(),
        BooleanStage::Classify,
        "the primary B-rep has no infinite region, though the kernel keeps one in every \
         B-rep",
    )?;
    if merge_data(
        attributes,
        intersector.object_key(false, MergeEntity::Region(infinite)),
    )
    .is_none()
    {
        return Ok(true);
    }
    let mut count = 0;
    for r in bp::regions(primary, None)? {
        if merge_data(
            attributes,
            intersector.object_key(false, MergeEntity::Region(r)),
        )
        .is_some_and(|data| data.has_this_infinite_region() && data.has_other_infinite_region())
        {
            primary.set_infinite_region(Some(r));
            count += 1;
        }
    }
    Ok(count <= 1)
}

pub fn result_solid(operation: BooleanOperation, data: &MergeRegionData, was_solid: bool) -> bool {
    match operation {
        BooleanOperation::Union | BooleanOperation::Merge | BooleanOperation::PartialMerge => {
            data.has_any_solid(3)
        }
        BooleanOperation::Difference | BooleanOperation::Slice => {
            data.has_any_solid(1) && !data.has_any_solid(2)
        }
        BooleanOperation::Intersection => data.has_any_solid(1) && data.has_any_solid(2),
        BooleanOperation::ExclusiveOr => data.has_any_solid(1) != data.has_any_solid(2),
        _ => was_solid,
    }
}

/// What a regularized operation makes both sides of a face it deletes (§4.4 of
/// `docs/booleans.md`): solid for a union, void for an intersection or a difference. Each
/// deletes a face exactly where the result is the same on both sides: a union a face inside
/// the other body or a coincident pair bounding material on opposite sides, an intersection
/// a face outside it or such a pair, a difference a face inside it or a pair bounding
/// material on the same side. `None` for the operations whose deletions are not all one class.
pub fn deleted_face_sides(operation: BooleanOperation) -> Option<bool> {
    match operation {
        BooleanOperation::Union => Some(true),
        BooleanOperation::Intersection | BooleanOperation::Difference => Some(false),
        _ => None,
    }
}

/// The regions of `primary` on either side of a face in `delete` that joins two of them
/// with no merge data on either, the infinite region aside. A region gets merge data when a
/// face of the other body is copied into it ([`remember_split`]); one whose boundary the
/// other body's faces all lie on gets none, as the void a union fills exactly, so the
/// deletion joins it to its neighbour with nothing to give the joined region its flag.
pub fn joined_without_data(
    primary: &Brep,
    intersector: &impl ManifoldIntersector,
    attributes: &AttributeStore,
    delete: &[FaceId],
) -> Result<Vec<RegionId>> {
    let infinite = primary.infinite_region();
    let recorded = |r: RegionId| {
        merge_data(
            attributes,
            intersector.object_key(false, MergeEntity::Region(r)),
        )
        .is_some()
    };
    let mut joined = Vec::new();
    for &f in delete {
        let Some(fu) = face::faceuses(primary, f)?.0 else {
            continue;
        };
        let (r1, r2) = region_pair(primary, fu)?;
        if r1 == r2 || infinite == Some(r1) || infinite == Some(r2) || recorded(r1) || recorded(r2)
        {
            continue;
        }
        for r in [r1, r2] {
            if !joined.contains(&r) {
                joined.push(r);
            }
        }
    }
    Ok(joined)
}

/// Every region's enclosing shell first, the region's outer shell that
/// `SmBrep::AssertValid` test 12 takes it to be (the fork's fix, tangency-labs/smlib
/// `abastran/void-shell-check`; WR-265); upstream leaves step 6's order. Step 6 merges
/// regions and appends the merged region's shells after
/// the survivor's own, so when a union seals a void the void's shell can come first;
/// step 8 only swaps void flags. [`bp::set_region_is_void_flags_for_nested_solids`]
/// walks the nesting from the infinite region and makes each nested region's outer
/// shell its list head. It also sets every region's void flag from that nesting, which
/// differs from step 7's flags where those disagree with the nesting.
pub fn put_outer_shells_first(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Brep,
    operation: BooleanOperation,
) -> Result<()> {
    if !matches!(
        operation,
        BooleanOperation::Union | BooleanOperation::Difference | BooleanOperation::Intersection
    ) {
        return Ok(());
    }
    let regions = bp::regions(primary, None)?;
    if regions.len() > 2
        && regions.first() == primary.infinite_region().as_ref()
        && crate::topology::brep::p2::is_manifold_solid(primary)?
    {
        bp::set_region_is_void_flags_for_nested_solids(kernels.primary, primary)?;
    }
    Ok(())
}

/// Regions of `b` that share a face with another distinct solid region of `b` (an internal
/// solid-solid partition, #33520): alternating nesting parity is wrong for those regions.
pub fn adjacent_solid_regions(
    b: &Brep,
    is_other: bool,
    intersector: &impl ManifoldIntersector,
) -> Result<BTreeSet<ObjectKey>> {
    let mut keys = BTreeSet::new();
    for f in bp::faces(b, None)? {
        let Some(fu) = face::faceuses(b, f)?.0 else {
            continue;
        };
        let (r1, r2) = region_pair(b, fu)?;
        if r1 != r2 && void(b, r1)? == 0 && void(b, r2)? == 0 {
            keys.insert(intersector.object_key(is_other, MergeEntity::Region(r1)));
            keys.insert(intersector.object_key(is_other, MergeEntity::Region(r2)));
        }
    }
    Ok(keys)
}

/// `m_pOther->IsSheet()` (`topology.brep_p2`), in the other B-rep's context as
/// [`orient_sheet_surfaces`].
pub fn is_sheet(kernels: &mut BooleanKernels<'_>, other: &Brep) -> Result<bool> {
    let k = kernels.other.as_deref_mut().unwrap_or(kernels.primary);
    crate::topology::brep::p2::is_sheet(k, other)
}

/// `m_pOther->IsOrientedSheet()` (`topology.brep_p2`), in the other B-rep's context.
pub fn is_oriented_sheet(kernels: &mut BooleanKernels<'_>, other: &Brep) -> Result<bool> {
    let k = kernels.other.as_deref_mut().unwrap_or(kernels.primary);
    crate::topology::brep::p2::is_oriented_sheet(k, other)
}

/// `m_pOther->OrientSheetSurfaces(face, same)` (`topology.brep_p9`), in the other
/// B-rep's context. Its UV swaps notify on records and attributes local to the call,
/// under the type code and arena index of each entity (`loopuse::notify_ref`, as the
/// slit-loop removal below), and without a context: the boolean holds no notification
/// state for the other B-rep, so its attributes and the context's callbacks see none
/// of these edits (upstream's do). Its note is returned as upstream's status `1`
/// ([`OrientSheetNote::stop_on_note`]), which the merge ignores or passes on as it does
/// any other status of the call.
pub fn orient_sheet_surfaces(
    kernels: &mut BooleanKernels<'_>,
    other: &mut Brep,
    face: FaceId,
    same: bool,
) -> Result<()> {
    let k = kernels.other.as_deref_mut().unwrap_or(kernels.primary);
    let mut records = crate::topology::topology::NotifyRecords::new();
    let mut attributes = AttributeStore::default();
    let mut env = edge::NotifyEnv {
        records: &mut records,
        attributes: &mut attributes,
        context: None,
        key_of: &crate::topology::loopuse::notify_ref,
    };
    OrientSheetNote::stop_on_note(crate::topology::brep::p9::orient_sheet_surfaces(
        k,
        other,
        Some(face),
        same,
        &mut env,
    ))
}

/// `new SmBrep(dSize, dRatio, pOptContextForStack)` for a component: the B-rep and its
/// infinite void region ([`Brep::new_with_infinite_region`], the topology part of
/// `topology.brep_p3`'s constructor). The kernel is held shared here, so the rest of
/// `SmBrep()` (the context's zone tolerance and the given sizes, and the
/// `SM_NO_CONSTRUCTION` notification) is not applied, the same deviation as
/// `blend::fillet_geom::p1::FilletBrep::new`'s and `primitive::api_primitives`'.
pub fn new_component_brep(
    _kernel: &Kernel,
    _model_size_estimate: f64,
    _large_small_size_ratio: f64,
    _stack_context: Option<&crate::geom::context::Context>,
) -> Result<Brep> {
    Brep::new_with_infinite_region()
}

/// `m_vTI.m_pBrep->DeleteStaleCaches()` (`topology.brep_p2`): the faces' trimmed-surface
/// caches are held by their Rust callers, not by the B-rep, and the merge holds none, so
/// none is stale.
pub fn delete_stale_caches(primary: &mut Brep) -> Result<()> {
    crate::topology::brep::p2::delete_stale_caches::<()>(primary, &mut BTreeMap::new())
}

/// Maps the crossing point of a [`BooleanFailure::OperandSelfIntersects`] error from the
/// temporary shifted frame back to model space when `inverse` is present.
pub fn untransform_self_intersection_point(
    err: SolidError,
    inverse: Option<&Axis2Placement>,
) -> SolidError {
    let Some(crossing @ BooleanFailure::OperandSelfIntersects { .. }) = err.boolean_failure()
    else {
        return err;
    };
    let mut crossing = *crossing;
    untransform_crossing(&mut crossing, inverse);
    SolidError::boolean(err.operation(), crossing)
}

pub fn untransform_crossing(crossing: &mut BooleanFailure, inverse: Option<&Axis2Placement>) {
    if let (BooleanFailure::OperandSelfIntersects { at, .. }, Some(inverse)) = (crossing, inverse) {
        *at = inverse.transform_point(*at);
    }
}

/// Maximum number of vertices tested when checking whether an about-to-be-empty solid
/// difference/intersection would be refused as `EmptyRefuted`.
pub const MAX_EMPTY_WITNESS_CHECKS: usize = 256;

/// One move of the temporary scope's operand `brep` (`is_other`): the shift, `Transform(sXfm)`
/// with no scale and scaled tolerances, through [`ManifoldIntersector::shift_brep`] with the
/// operand's `kept` trims (#22596); any other through [`ManifoldIntersector::transform_brep`].
pub fn shift_operand(
    kernels: &mut BooleanKernels<'_>,
    intersector: &mut (impl ManifoldIntersector + ?Sized),
    attributes: &mut AttributeStore,
    kept: &mut [TemporaryMove; 2],
    brep: &mut Brep,
    is_other: bool,
    xfm: &Axis2Placement,
    scale: Option<Vec3>,
    scale_tol: bool,
) -> Result<()> {
    if scale.is_some() || !scale_tol {
        return intersector
            .transform_brep(kernels, brep, is_other, attributes, xfm, scale, scale_tol);
    }
    let [primary_kept, other_kept] = kept;
    let kept = if is_other { other_kept } else { primary_kept };
    intersector.shift_brep(kernels, brep, is_other, attributes, xfm, kept)
}

// SmMerge.cpp:5059–5097 deletes other BEFORE the ignored cache status. An
// Unported cache call (or later inverse-transform failure) can therefore follow
// consumption. Keep that boundary explicit: callers must inspect the operand
// slots on every exit, not infer ownership from Result::is_ok().
pub fn finish_boolean(
    kernels: &mut BooleanKernels<'_>,
    primary: &mut Option<Brep>,
    other: &mut Option<Brep>,
    options: MergeOptions,
    operation: BooleanOperation,
    delete_caches: impl FnOnce(&mut Brep) -> Result<()>,
) -> Result<bool> {
    if operation != BooleanOperation::PartialMerge && !options.keep_other_brep {
        *other = None;
    }
    if let Some(a) = primary.as_mut() {
        delete_caches(a)?;
    }
    kernels.doing_boolean(false);
    Ok(operation != BooleanOperation::ExtractSeparate)
}
