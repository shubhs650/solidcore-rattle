// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Stitching coincident topology, part 1: the default keep/delete selection, gluing
//! paired vertices and the coincident edges between them, face-pair stitching,
//! consistent face orientation, and the `SM_API` stitch entry points.
//!
//! Upstream: `source/SMLib/src/SmStitch.cpp`, `source/SMLib/inc/SmStitch.h`,
//! `source/SM_API/src/SmApiBrep.cpp`.
//!
//! | Rust                                         | Upstream                                       |
//! |----------------------------------------------|------------------------------------------------|
//! | [`StitchCallback`], [`DefaultStitchCallback`] | `SmStitchCallback` (constructor, destructor)  |
//! | [`StitchCallback::select_topology_to_keep`], [`select_topology_to_keep`] | `SmStitchCallback::SelectTopologyToKeep` |
//! | [`KeepChoice`]                               | `SelectTopologyToKeep`'s out-params            |
//! | [`Stitch`], [`Stitch::new`]                  | `SmStitch`, `SmStitch::SmStitch`               |
//! | `Drop` (implicit)                            | `SmStitch::~SmStitch`                          |
//! | [`Stitch::set_stitch_tol_3d`], [`Stitch::stitch_tol_3d`] | `SmStitch::SetStitchTol3d`, `m_dStitchTol3d` |
//! | [`check_interior_edge`]                      | `sm_CheckInteriorEdge` (file-static)           |
//! | [`test_and_split_edge`], [`SplitReason`], [`EdgeSplitTest`] | `sm_TestAndSplitEdge`, `sReasonType` (file-static) |
//! | [`Stitch::do_simple_face_stitch`], [`SimpleFaceStitch`] | `SmStitch::DoSimpleFaceStitch`      |
//! | [`Stitch::unify_normals`]                    | `SmStitch::UnifyNormals`                       |
//! | [`Stitch::stitch_vertex_pairs`], [`VertexPairs`] | `SmStitch::StitchVertexPairs` (two-list overload) |
//! | [`Stitch::stitch_edges_of_vertices`], [`EdgesOfVertices`] | `SmStitch::StitchEdgesOfVertices` |
//! | [`api_stitch`]                               | `SmApiStitch(SmBrep*)`                         |
//! | [`api_stitch_face`]                          | `SmApiStitch(SmBrep*, SmFace*)`                |
//! | [`api_stitch_into_solid`]                    | `SmApiStitchIntoSolid`                         |
//! | [`api_stitch_into_shell`]                    | `SmApiStitchIntoShell`                         |
//! | [`api_unify_normals`]                        | `SmApiUnifyNormals`                            |
//! | [`api_simple_face_stitch`]                   | `SmApiSimpleFaceStitch`                        |
//! | [`api_stitch_advanced`], [`AdvancedStitch`], [`AdvancedStitchOptions`] | `SmApiStitchAdvanced` |
//!
//! Deviations:
//! - Not upstream (#18166): each edge join leaves a cover pending, and when
//!   `DoStitching`, `StitchEdgesOfVertices` or `DoSimpleFaceStitch` ends, every kept edge's
//!   tolerance is raised to cover its curve's proved distance to each face its joins gave it
//!   that holds none of its trims, on the final faces, trims and curve
//!   (`Stitch::finish_joins`). Upstream's join covers only the two curves' distance.
//! - Out-params become return values. The coincident objects of
//!   `SelectTopologyToKeep` are [`EntityRef`]s (upstream `SmTopology*`, never null
//!   here); a null `SmBrep*`/`SmFace*` of the API entry points is `None`.
//! - `SmStitch` holds `&mut dyn StitchCallback` (upstream a callback reference whose
//!   `SelectTopologyToKeep` is virtual); the default selection calls back through the
//!   callback for its edge pairs, as the virtual call does.
//! - Marks come from [`with_mark_lock`] (`SmNewMarkAndLock`) and live in a
//!   [`Marks`] record local to the call (upstream the objects' mark members; nothing
//!   reads them after the call).
//! - `SelectTopologyToKeep` reads `SurfaceMaxDistanceBetween`'s gap even when the call
//!   fails (upstream status ignored): the previous gap, as upstream's reused local.
//!   Upstream reads an uninitialised local when the very first call fails; the port
//!   returns [`SolidError::Upstream`] `SM_ERR` there.
//! - `test_and_split_edge` records the live edge's zone tolerance on its curve for
//!   the drop's cache, which cannot dereference the owning B-rep. The independent
//!   stitch/snap tolerance is unchanged; no curve copy or extra arena lookup is
//!   needed.
//! - `StitchVertexPairs` indexes its sorted index arrays with the unsorted counts, which
//!   reads past them upstream when a list holds null entries; the port returns
//!   [`SolidError::InvalidInput`] there. Its rescan of a vertex after gluing a closer
//!   one is bounded by `4 * (n1 + n2) + 16` passes (each glue empties a slot, so
//!   upstream needs at most `n1 + 2 * n2`).
//! - Legacy `SmVertex::SetPoint` and `SmBrep::MakeVertexSplitEdge` notifications run on
//!   record sets local to the call (no attributes are attached by the stitch). The
//!   split's refusal (`SM_ERR` with the nearby endpoint) is reported as `SM_ERR`, the
//!   only distinction its caller makes. Contextual stitching instead borrows the
//!   caller's actual notification state; an unregistered split curve is refused
//!   at the real identity callback, retaining preceding mutations.
//! - Uninitialised reads upstream: `DoSimpleFaceStitch` ignores `CurveMaxDistanceBetween`'s
//!   status (`SE`) and reads the unset `dDistToCurve` after a failure (the port reads 0).
//! - `UnifyNormals` ignores `NormalizedEvaluate`'s status and goes on with `sPnt` / `sDir`
//!   as they were: `SmVector3d`'s default `SM_UNDEF_DOUBLE` (defined; the 3D evaluation
//!   writes them only after its last status), [`Point3::UNDEF`] / [`Vec3::UNDEF`] here.
//!   Not upstream: the sample loop over the caller's `ULONG` count of each lamina edge
//!   use checks the kernel's cancel token on every sample, so a huge count (`u64::MAX`
//!   ran without end, #2490 fuzz) can be cancelled; only a cancelled call returns early
//!   (`Cancelled`), no result changes.
//! - `SmBrep::GlueVertices`, `RemoveFaces` (with the B-rep's own editing flag) and
//!   `StitchAndOrient` call `topology.brep_p5`, which defers at its own barriers;
//!   `GlueEdgesGeneral` calls `topology.brep_p7` on a default record per arena object
//!   (`brep_p2::ArenaNotifyState`) and the kernel's notification context (it defers at
//!   `SmBrep::DeleteEdge`, `topology.brep_p4`, for a wire edge, else at part 7's own
//!   first unported callee).
//! - The calls into `SqueezeEdge` (`topology.brep_p3`) and `CalculateBoundingBox`
//!   (`query.brep`) return [`SolidError::Unported`]. `SmApiStitch(pBrep, pFace)` builds
//!   its `SmMerge` with `boolean.merge_p2`'s [`MergeState::with_breps`], whose computed
//!   tolerance fails on the null other B-rep where upstream crashes (UB-167), so its
//!   `MergeAddedFace` is never reached. The API entry points call `DoStitching`,
//!   `StitchIntoSolid` and `StitchIntoShell` in [`super::p2`]. `SmBrep::Notify(SM_NO_PRE_EDIT)`
//!   is `topology::brep::p2::notify` on an empty notify state (no B-rep cache, no
//!   attribute state on the heal path).
pub(crate) use ::solidcore_brep2::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep3::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep4::heal::stitch::p1::*;
use crate::methods::*;

use crate::boolean::merge::p2::MergeOperand;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::heal::HealFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, Context, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{self, TopologyToUpdate};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p6::InfiniteHalf;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as fp1;
use crate::topology::face::p2 as fp2;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{Result, SolidError};

use super::p2::{ClosedGap, ClosedGapKind};

/// `sm_TestAndSplitEdge`: drops `point` onto the edge (global solve, snap distance
/// `tol`) and, when it lands within `max(tol, edge tolerance)` in the edge's interior
/// ([`check_interior_edge`]), splits the edge there.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for an edge without curve or a split without new vertex;
/// those of the drop (`SER`).
pub fn test_and_split_edge(
    k: &mut Kernel,
    b: &mut Brep,
    e: EdgeId,
    point: Point3,
    tol: f64,
) -> Result<EdgeSplitTest> {
    test_and_split_edge_with(k, b, e, point, tol, make_vertex_split_edge)
}

// ---- SmStitch --------------------------------------------------------------------------

/// Stitches topological elements together (`SmStitch`).
#[allow(clippy::struct_excessive_bools)] // upstream's public option flags
pub struct Stitch<'c> {
    /// Picks the kept and the deleted object of a glued pair (`m_rStitchCallback`).
    pub callback: &'c mut dyn StitchCallback,
    /// The caller's notification services ([`StitchEditContext`]), where it follows the edits.
    pub edits: Option<&'c mut dyn StitchEditContext>,
    /// Geometry-owner identities for the final region-nesting query.
    pub query_identity: Option<crate::query::brep::BrepIdentity<'c>>,
    /// Max 3d distance between coincident edges and vertices (`m_dStitchTol3d`).
    pub tol_3d: f64,
    /// Find and set the infinite region after gluing (`m_bDoRegionNesting`).
    pub do_region_nesting: bool,
    /// A face use the caller knows to lie outside the one solid whose faces are stitched,
    /// which are alone in the B-rep. The glue that closes the solid's shell splits the
    /// infinite region and makes the half this face use is in the infinite one, with no
    /// ray fired ([`InfiniteHalf::Of`]); the stitch's end (`do_region_nesting`) reads the
    /// infinite region off it too where the B-rep is then that one closed solid, and
    /// searches as ever otherwise. Not upstream, whose closing glue and end search.
    pub outside: Option<FaceuseId>,
    /// Validate pointers after stitching in validating builds (`m_bValidateResult`).
    pub validate_result: bool,
    /// Don't signal an error and quit when two edges fail to glue
    /// (`m_bIgnoreProblems`, default `FALSE`).
    pub ignore_problems: bool,
    /// Only do a quick 5 point distance check for coincident edges
    /// (`m_bFastEdgeCompare`, default `FALSE`).
    pub fast_edge_compare: bool,
    /// Remove edges shorter than the stitch tolerance (`m_bSqueezeSmallEdges`,
    /// default `FALSE`).
    pub squeeze_small_edges: bool,
    /// Split edges that come within tolerance of a vertex
    /// (`m_bSplitEdgesWithVertices`, default `TRUE`).
    pub split_edges_with_vertices: bool,
    /// Evaluate candidate-list membership per vertex and per edge in
    /// `split_edges_with_vertices` and expand its spatial query boxes by entity
    /// tolerances (not upstream: upstream `SmStitch::DoStitching` declares its
    /// candidate flags outside both loops and never resets them, permanently
    /// disabling splits after the first non-candidate vertex and edge).
    pub per_entity_candidate_split: bool,
    /// Only glue pairs of lamina edges and their vertices (`m_bMakingManifoldSolid`,
    /// default `TRUE`).
    pub making_manifold_solid: bool,
    /// Remove sliver faces smaller than tolerance first (`m_bRemoveLaminarSlivers`,
    /// default `FALSE`).
    pub remove_laminar_slivers: bool,
    /// When true, vertex/edge matching uses `tol_3d` directly instead of widening to
    /// `max(tol_3d, tol_a + tol_b)` (for sweeps whose walls and caps share exact curves).
    pub strict_tolerance: bool,
    /// Not upstream: a pair of vertices within their two tolerances added and not within
    /// `tol_3d`, where an edge longer than its own tolerance runs from the place of one to the
    /// place of the other, is not glued (`edge_joins`; default `FALSE`, and only where small
    /// edges are not squeezed). For sheets that are each the image of a face of one valid
    /// body (the offset executive's), whose vertices an edge joins are two by construction.
    pub keep_edge_ends: bool,
    /// When `Some`, the stitch records what it closed: the entities, the gap it
    /// enclosed, and the tolerance growth its editing applied (not upstream,
    /// solidcore#2975). Nothing else changes.
    pub report_gaps: Option<Vec<ClosedGap>>,
    /// The covers the running operation's joins left pending (not upstream, #18166;
    /// [`Stitch::finish_joins`]).
    pub pending_covers: Vec<JoinCover>,
}

impl Stitch<'_> {
    /// The collected gap records, taking them out (`Ok(vec![])` when the caller did
    /// not ask for them).
    pub fn take_gaps(&mut self) -> Vec<ClosedGap> {
        self.report_gaps.take().unwrap_or_default()
    }

    /// Records one closed gap when the caller asked for the report. The growth is
    /// an outward-rounded bound on how much the surviving entity's tolerance rose
    /// over its own tolerance before the closure, including inherited tolerance.
    pub fn record_gap(
        &mut self,
        kind: ClosedGapKind,
        gap: f64,
        before: f64,
        after: f64,
    ) -> Result<()> {
        if let Some(gaps) = self.report_gaps.as_mut() {
            let growth = super::bounds::growth(before, after)?;
            if !gap.is_finite() || gap < 0.0 {
                return Err(SolidError::invalid_input(
                    "heal::stitch::bounds",
                    "non-finite or negative gap bound",
                ));
            }
            gaps.push(ClosedGap {
                kind,
                gap,
                growth,
                tolerance_before: before,
                tolerance_after: after,
            });
        }
        Ok(())
    }
}

impl core::fmt::Debug for Stitch<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Stitch")
            .field("stitch_tol_3d", &self.tol_3d)
            .field("do_region_nesting", &self.do_region_nesting)
            .field("outside", &self.outside)
            .field("validate_result", &self.validate_result)
            .field("ignore_problems", &self.ignore_problems)
            .field("fast_edge_compare", &self.fast_edge_compare)
            .field("squeeze_small_edges", &self.squeeze_small_edges)
            .field("split_edges_with_vertices", &self.split_edges_with_vertices)
            .field("making_manifold_solid", &self.making_manifold_solid)
            .field("remove_laminar_slivers", &self.remove_laminar_slivers)
            .finish_non_exhaustive()
    }
}

impl<'c> Stitch<'c> {
    #[allow(clippy::too_many_arguments)]
    pub fn edit_set_point(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        v: VertexId,
        point: Point3,
    ) -> Result<()> {
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.set_point(k, b, v, point)
        } else {
            set_point(k, b, v, point)
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub fn edit_glue_vertices(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        keep: VertexId,
        delete: VertexId,
        wire: Option<&[EdgeId]>,
    ) -> Result<()> {
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.glue_vertices(k, b, keep, delete, wire)
        } else {
            glue_vertices(k, b, keep, delete, wire)
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn edit_remove_faces(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces: &[FaceId],
    ) -> Result<()> {
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.remove_faces(k, b, faces)
        } else {
            remove_faces(k, b, faces)
        }
    }

    /// Not upstream (#18166): the cover a join of `delete` into `keep` leaves pending. The
    /// join keeps `keep`'s curve for the deleted edge's faces and raises the tolerance to the
    /// two curves' distance only (`UpdateObjectTolerance`), which need not cover that curve's
    /// distance to those faces: the cover proves that distance when the operation ends.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling id.
    pub fn join_cover(b: &Brep, keep: EdgeId, delete: EdgeId) -> Result<JoinCover> {
        Ok(JoinCover {
            edge: keep,
            faces: edge::faces(b, delete, None)?,
        })
    }

    /// Not upstream (#18166): a split of `e` into `pieces` gives each piece `e`'s pending
    /// covers.
    fn split_pending_covers(&mut self, e: EdgeId, pieces: [Option<EdgeId>; 2]) {
        let of_e: Vec<JoinCover> = self
            .pending_covers
            .iter()
            .filter(|c| c.edge == e)
            .cloned()
            .collect();
        for piece in pieces.into_iter().flatten().filter(|&p| p != e) {
            self.pending_covers
                .extend(of_e.iter().cloned().map(|c| JoinCover { edge: piece, ..c }));
        }
    }

    /// Not upstream (#18166): runs the covers the operation's joins left pending, on the
    /// final trims and faces: each live edge's tolerance is raised to cover the proved
    /// distance of its curve from each face a join gave it that holds none of its trims
    /// ([`crate::topology::edgeuse::p3::cover_joined_faces`]). A trim set or fitted after the
    /// join raised the tolerance for its own face when it was set, so only trimless faces
    /// are covered here, against the faces and curve the operation ends with. `outcome` is
    /// the operation's; after a failure the covers still run (the joins made stand), unless
    /// it was cancelled or unported, and the failure is returned.
    ///
    /// # Errors
    ///
    /// `outcome`'s; [`SolidError::NotFound`] for a dangling id; the covers' unported and
    /// cancelled statuses, which take precedence over a failed `outcome` (a cancel or an
    /// unported path is reported as such, whatever failed before it).
    pub fn finish_joins<T>(
        &mut self,
        k: &Kernel,
        b: &mut Brep,
        outcome: Result<T>,
    ) -> Result<T> {
        let pending = core::mem::take(&mut self.pending_covers);
        if matches!(&outcome, Err(err) if err.is_unported_or_cancelled()) {
            return outcome;
        }
        // (the faces of each live edge, once each, in the order the joins ran)
        let mut edges: Vec<(EdgeId, Vec<FaceId>)> = Vec::new();
        for cover in &pending {
            if b.edge(cover.edge).is_err() {
                continue;
            }
            let at = if let Some(at) = edges.iter().position(|(e, _)| *e == cover.edge) {
                at
            } else {
                edges.push((cover.edge, Vec::new()));
                edges.len() - 1
            };
            let Some((_, faces)) = edges.get_mut(at) else {
                continue;
            };
            for &f in &cover.faces {
                if !faces.contains(&f) {
                    faces.push(f);
                }
            }
        }
        // (not upstream: the faces' bounds the covers take, worked out ahead beside each other
        // on the B-rep as the covers start; a cover takes one only where its edge's tolerance
        // and fit are still those it was taken at, so it takes the bound it would work out)
        let mut ahead = crate::topology::edgeuse::p3::JoinedBoundsAhead::new(k, b, &edges);
        // (a cover that fails keeps the raises it made before the failure, each to a proved
        // bound, and leaves the rest as upstream leaves it)
        for (e, faces) in &edges {
            ignored(crate::topology::edgeuse::p3::cover_joined_faces(
                k, b, *e, faces, &mut ahead,
            ))?;
        }
        outcome
    }
    #[allow(clippy::too_many_arguments)]
    pub fn edit_squeeze_edge(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        e: Option<EdgeId>,
        keep: VertexId,
    ) -> Result<()> {
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.squeeze_edge(k, b, e, keep)
        } else {
            squeeze_edge_to(k, b, e, keep)
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn edit_split_edge(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        e: EdgeId,
        t: f64,
    ) -> Result<(Option<EdgeId>, Option<EdgeId>, Option<VertexId>)> {
        let split = if let Some(edits) = self.edits.as_deref_mut() {
            edits.split_edge(k, b, e, t)?
        } else {
            make_vertex_split_edge(k, b, e, t)?
        };
        self.split_pending_covers(e, [split.0, split.1]);
        Ok(split)
    }
    #[allow(clippy::too_many_arguments)]
    pub fn edit_brep_pre_edit(&mut self, k: &mut Kernel, b: &mut Brep) -> Result<()> {
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.brep_pre_edit(k, b)
        } else {
            let _ = k;
            brep_notify_pre_edit(b)
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub fn edit_delete_face(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        f: FaceId,
        delete_ev: bool,
        nest: bool,
        out: Option<&mut Vec<EntityRef>>,
        region: Option<RegionId>,
    ) -> Result<()> {
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.delete_face(k, b, f, delete_ev, nest, out, region)
        } else {
            super::p2::delete_face(k, b, f, delete_ev, nest, out, region)
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub fn edit_face_notify(
        &mut self,
        b: &mut Brep,
        f: FaceId,
        operation: NotifyOperation,
        data1: Option<EntityRef>,
        data3: Option<EntityRef>,
    ) -> Result<()> {
        if let Some(edits) = self.edits.as_deref_mut() {
            edits.face_notify(b, f, operation, data1, data3)
        } else {
            super::p2::face_notify(b, f, operation, data1, data3)
        }
    }
    pub fn edit_test_and_split_edge(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        e: EdgeId,
        point: Point3,
        tol: f64,
    ) -> Result<EdgeSplitTest> {
        test_and_split_edge_with(k, b, e, point, tol, |k, b, e, t| {
            self.edit_split_edge(k, b, e, t)
        })
    }

    /// `SmStitch(rStitchCallback, dStitchTol3d, bDoRegionNesting, bValidateResult)`
    /// (upstream defaults `TRUE`, `TRUE`); the other options take their defaults.
    pub fn new(
        callback: &'c mut dyn StitchCallback,
        stitch_tol_3d: f64,
        do_region_nesting: bool,
        validate_result: bool,
    ) -> Self {
        Self {
            callback,
            query_identity: None,
            edits: None,
            tol_3d: stitch_tol_3d,
            do_region_nesting,
            outside: None,
            validate_result,
            ignore_problems: false,
            fast_edge_compare: false,
            squeeze_small_edges: false,
            split_edges_with_vertices: true,
            per_entity_candidate_split: false,
            making_manifold_solid: true,
            remove_laminar_slivers: false,
            strict_tolerance: false,
            keep_edge_ends: false,
            report_gaps: None,
            pending_covers: Vec::new(),
        }
    }

    /// `SetStitchTol3d`.
    pub fn set_stitch_tol_3d(&mut self, stitch_tol_3d: f64) {
        self.tol_3d = stitch_tol_3d;
    }

    /// The selection callback (`m_rStitchCallback`), for the `heal.stitch_p2` members.
    pub fn callback(&mut self) -> &mut dyn StitchCallback {
        &mut *self.callback
    }

    /// The stitch tolerance (`m_dStitchTol3d`).
    #[must_use]
    pub const fn stitch_tol_3d(&self) -> f64 {
        self.tol_3d
    }

    /// `DoSimpleFaceStitch`: pairs every face to keep with its face to delete
    /// (vertices within the stitch tolerance, edges between matching vertex pairs within
    /// `max(stitch tol, summed edge tolerances)`), removes the faces to delete and glues
    /// (or squeezes) the vertex pairs. Increments an unlocked mark value.
    ///
    /// Upstream notes the routine is never called; its edge-pair lists are never
    /// filled, so no edge is glued and `stitched_edges` stays 0.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for empty or differently sized face lists, faces of another B-rep,
    /// faces whose vertices or edges do not pair up, and a selection or gap above
    /// tolerance; those of the curve evaluations, the callback and the gluing (`SER`).
    pub fn do_simple_face_stitch(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces_to_keep: &[FaceId],
        faces_to_delete: &[FaceId],
    ) -> Result<SimpleFaceStitch> {
        let outcome = self.do_simple_face_stitch_body(k, b, faces_to_keep, faces_to_delete);
        self.finish_joins(k, b, outcome)
    }

    /// [`Stitch::do_simple_face_stitch`] before its joins' covers run.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn do_simple_face_stitch_body(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        faces_to_keep: &[FaceId],
        faces_to_delete: &[FaceId],
    ) -> Result<SimpleFaceStitch> {
        let mut out = SimpleFaceStitch {
            max_vertex_gap: 0.0,
            max_edge_gap: 0.0,
            stitched_edges: 0,
        };

        // Both lists must hold faces, as many of one as of the other.
        let (Some(&keep0), Some(&delete0), true) = (
            faces_to_keep.first(),
            faces_to_delete.first(),
            faces_to_keep.len() == faces_to_delete.len(),
        ) else {
            return Err(named(HealFailure::FaceListsDiffer));
        };

        // The given Faces must be part of the given Brep.
        if !face_in_brep(b, keep0)? || !face_in_brep(b, delete0)? {
            return Err(named(HealFailure::NotInBrep));
        }

        let mut k_vertices: Vec<VertexId> = Vec::new();
        let mut d_vertices: Vec<VertexId> = Vec::new();
        for (&face_to_keep, &face_to_delete) in faces_to_keep.iter().zip(faces_to_delete) {
            // Need to find the pairs of vertices that are to be glued together
            let k_verts = face_vertices(b, face_to_keep)?;
            let d_verts = face_vertices(b, face_to_delete)?;

            // must have the same number of vertices for each face
            let n_verts = k_verts.len();
            if n_verts != d_verts.len() {
                return Err(named(HealFailure::FacesDoNotMatch)); // faces not compatible
            }

            let vtol = self.tol_3d; // may want a Vtol and an Etol
            let mut n_found = 0usize;
            // (not upstream) the largest distance from a vertex with no pair to its nearest
            let mut unpaired_gap = 0.0_f64;
            for &k_vertex in &k_verts {
                let k_pt = vertex::point(b, k_vertex)?;
                let mut nearest = BIG_DOUBLE;
                for &d_vertex in &d_verts {
                    let vdist = k_pt.distance(vertex::point(b, d_vertex)?);
                    nearest = nearest.min(vdist);
                    if vdist < vtol {
                        // found the neighbor of this vertex
                        if out.max_vertex_gap < vdist {
                            out.max_vertex_gap = vdist;
                        }
                        k_vertices.push(k_vertex);
                        d_vertices.push(d_vertex);
                        n_found += 1;
                        break; // don't need to test further
                    }
                }
                if nearest >= vtol {
                    unpaired_gap = unpaired_gap.max(nearest);
                }
            }

            // must have nVert pairs
            if n_found != n_verts {
                // vertices not all in tolerance
                return Err(named(HealFailure::VerticesApart {
                    distance: unpaired_gap,
                    tolerance: vtol,
                }));
            }

            // start of Edge tests
            let k_eds = face_edges(b, face_to_keep)?;
            let d_eds = face_edges(b, face_to_delete)?;

            // must have the same number of edges for each face and the same number of
            // edges as verts
            let n_edges = k_eds.len();
            if n_edges != d_eds.len() || n_edges != n_verts {
                return Err(named(HealFailure::FacesDoNotMatch));
            }

            n_found = 0;
            for &k_edge in &k_eds {
                let k_v0 = edge::vertex(b, k_edge)?;
                let k_v1 = edge::other_vertex(b, k_edge, k_v0)?;

                // determine the corresponding DVerts
                let pair_of = |v: Option<VertexId>| -> Result<Option<VertexId>> {
                    // an edge of the face to keep with a missing end: the caller's faces
                    let v = v.ok_or_else(|| named(HealFailure::FacesDoNotMatch))?;
                    let i = k_vertices.iter().position(|&x| x == v).ok_or_else(|| {
                        defect(
                            "an edge of the face to keep ends at a vertex the pairing did \
                                 not record, though every vertex of the face was paired just \
                                 above",
                        )
                    })?;
                    Ok(d_vertices.get(i).copied())
                };
                let dk_v0 = pair_of(k_v0)?;
                let dk_v1 = pair_of(k_v1)?;

                for &d_edge in &d_eds {
                    let d_v0 = edge::vertex(b, d_edge)?;
                    let d_v1 = edge::other_vertex(b, d_edge, d_v0)?;
                    // need the edge with verts DKV0 and DKV1
                    if !((dk_v0 == d_v0 && dk_v1 == d_v1) || (dk_v0 == d_v1 && dk_v1 == d_v0)) {
                        continue;
                    }
                    // found an edge with matching vertices
                    n_found += 1;
                    // compare this pair of edges
                    let k_ivl = edge::interval(b, k_edge)?;
                    let d_ivl = edge::interval(b, d_edge)?;
                    let (k_start, k_end) = (k_ivl.min(), k_ivl.max());
                    let (mut d_start, mut d_end) = (d_ivl.min(), d_ivl.max());
                    let k_curve = curve_of(b, k_edge)?;
                    let d_curve = curve_of(b, d_edge)?;
                    let k_pt0 = k_curve.evaluate_point(k, k_start)?;
                    let k_pt1 = k_curve.evaluate_point(k, k_end)?;
                    let d_pt0 = d_curve.evaluate_point(k, d_start)?;
                    let d_pt1 = d_curve.evaluate_point(k, d_end)?;
                    if k_pt0.distance(d_pt0) < vtol && k_pt1.distance(d_pt1) < vtol {
                        // do nothing, continue on to check dist.
                    } else if k_pt0.distance(d_pt1) < vtol && k_pt1.distance(d_pt0) < vtol {
                        core::mem::swap(&mut d_start, &mut d_end);
                    } else {
                        let same = k_pt0.distance(d_pt0).max(k_pt1.distance(d_pt1));
                        let opposite = k_pt0.distance(d_pt1).max(k_pt1.distance(d_pt0));
                        return Err(named(HealFailure::EdgesApart {
                            distance: same.min(opposite),
                            tolerance: vtol,
                        }));
                    }

                    let tol = smos_max(
                        self.tol_3d,
                        edge::tolerance(b, k_edge)? + edge::tolerance(b, d_edge)?,
                    );
                    // status ignored (`SE`): a failure leaves the gap unset, read as 0
                    let dist_to_curve = ignored(k_curve.curve_max_distance_between(
                        k,
                        &k_ivl,
                        d_curve,
                        d_start,
                        d_end,
                        10,
                        Some(tol),
                    ))?
                    .map_or(0.0, |m| m.distance);
                    if dist_to_curve > tol {
                        // edges not in tol
                        return Err(named(HealFailure::EdgesApart {
                            distance: dist_to_curve,
                            tolerance: tol,
                        }));
                    }
                    if out.max_edge_gap < dist_to_curve {
                        out.max_edge_gap = dist_to_curve;
                    }
                    break; // don't need to test any further
                }
            }
            // must have nEdge pairs
            if n_found != n_edges {
                return Err(named(HealFailure::FacesDoNotMatch));
            }
        }

        // UB-177: upstream's RemoveFaces frees every vertex only the delete faces use, and
        // the glue loop then reads those vertices; a repeated delete face is freed twice; a
        // vertex in more than one entry of the two vertex lists (built with plain Add across
        // the face pairs) is freed by the glue of its first entry and read by the next. Those
        // inputs are undefined upstream. A repeated vertex whose first entry frees nothing
        // (squeeze skipped, a short manifold common edge, the making-manifold-solid skip, or
        // the loop ending first with SM_ERR) is refused too: a deliberate over-refusal of a
        // rare input, as the C++ shim does.
        for (i, d) in faces_to_delete.iter().enumerate() {
            if faces_to_delete.iter().take(i).any(|x| x == d) {
                return Err(deref(
                    "DoSimpleFaceStitch: a face repeated in the delete list (UB-177)",
                ));
            }
        }
        let all_vertices: Vec<VertexId> = k_vertices.iter().chain(&d_vertices).copied().collect();
        for (i, v) in all_vertices.iter().enumerate() {
            if all_vertices.iter().take(i).any(|x| x == v) {
                return Err(deref(
                    "DoSimpleFaceStitch: a vertex in more than one vertex pair entry (UB-177)",
                ));
            }
        }
        for &dv in &d_vertices {
            if vertex::faces(b, dv)?
                .iter()
                .all(|f| faces_to_delete.contains(f))
            {
                return Err(deref(
                    "DoSimpleFaceStitch: RemoveFaces frees a vertex the glue reads (UB-177)",
                ));
            }
        }

        // the vertex and edge pairs have been found and they are in tolerance so delete
        // FacesToDelete (increments unlocked mark value; status ignored upstream, passed
        // on here, WR-658)
        self.edit_remove_faces(k, b, faces_to_delete)?;

        // now follow the procedure that is used in DoStitching for stitching vertex
        // and edge pairs
        let squeeze_small_edges = self.squeeze_small_edges;
        let making_manifold_solid = self.making_manifold_solid;
        let stitch_tol_3d = self.tol_3d;
        with_mark_lock(k, ALL_MARKS, |k, mark| -> Result<SimpleFaceStitch> {
            let mut marks = Marks::default();
            for (&kv, &dv) in k_vertices.iter().zip(&d_vertices) {
                marks.mark(k, Entity::Vertex(kv), mark);
                marks.mark(k, Entity::Vertex(dv), mark);
            }

            let editing = b.editing_enabled();
            b.set_editing_enabled(true);
            let r = (|| -> Result<SimpleFaceStitch> {
                // status ignored
                ignore_status(self.edit_brep_pre_edit(k, b))?;

                // glue the coincident vertices
                let wire_edges = bp1::wire_edges(b, None)?;
                for (&kv, &dv) in k_vertices.iter().zip(&d_vertices) {
                    let (v0, v1) = (kv, dv);
                    if making_manifold_solid
                        && !(vertex::is_lamina_vertex(b, v0)? && vertex::is_lamina_vertex(b, v1)?)
                    {
                        continue;
                    }
                    let dist_to_v = vertex::point(b, v0)?.distance(vertex::point(b, v1)?);
                    let c = self.callback.select_topology_to_keep(
                        k,
                        b,
                        EntityRef::Vertex(v0),
                        EntityRef::Vertex(v1),
                        dist_to_v,
                    )?;
                    let tol = smos_max(
                        stitch_tol_3d,
                        vertex::tolerance(b, v0)? + vertex::tolerance(b, v1)?,
                    );
                    if c.max_distance > tol {
                        // Don't stitch it if distance gets too big.
                        return Err(named(HealFailure::VerticesApart {
                            distance: c.max_distance,
                            tolerance: tol,
                        }));
                    }
                    let mut do_glue = true;
                    let mut do_squeeze = false;
                    let mut squeeze_edge: Option<EdgeId> = None;
                    for e in vertex::common_edges(b, v0, Some(v1), None)? {
                        let edge_length = curve_of(b, e)?
                            .approximate_length(k, &edge::interval(b, e)?, 10, false)?
                            .0;
                        if edge_length < 2.0 * dist_to_v {
                            if do_squeeze {
                                // Too many edges between vertices
                                do_squeeze = false;
                                do_glue = false;
                                break;
                            }
                            if edge::is_lamina(b, e)? || edge::is_wire(b, e)? {
                                do_squeeze = true;
                                do_glue = false;
                                squeeze_edge = Some(e);
                            } else {
                                do_squeeze = false;
                                do_glue = false;
                            }
                        }
                    }

                    if do_squeeze && !squeeze_small_edges {
                        continue;
                    }
                    let (keep, other) = if c.keep_first { (v0, v1) } else { (v1, v0) };
                    if do_squeeze {
                        self.edit_squeeze_edge(k, b, squeeze_edge, keep)?;
                    } else if do_glue {
                        self.edit_glue_vertices(k, b, keep, other, Some(&wire_edges))?;
                    }
                }

                // Upstream glues the edge pairs here; its edge-pair lists are never
                // filled (see above), so the port has no such loop.
                Ok(out)
            })();
            b.set_editing_enabled(editing);
            r
        })?
    }

    /// `UnifyNormals`: orients the faces reachable from `start_face` consistently with
    /// it, across manifold edges by their face uses and across lamina edges found
    /// within the stitch tolerance of `num_samples` points of each edge use (opposite
    /// tangents within 5 degrees, binormals more than 90 degrees apart). Flipped faces
    /// are swapped ([`fp1::swap_uv_with_notifications`], each face's and surface's
    /// edit notifications through `env`) and returned in flip order. Increments an
    /// unlocked mark value.
    ///
    /// # Errors
    ///
    /// Those of the B-rep box, the edge tree, the curve evaluations and drops, the
    /// binormal evaluations and the swaps (`SER`); a null pointer upstream dereferences;
    /// `Cancelled` when the kernel's token is cancelled during the sampling.
    #[allow(clippy::too_many_lines)] // one upstream routine
    pub fn unify_normals(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        start_face: FaceId,
        num_samples: u64,
        env: &mut edge::NotifyEnv<'_>,
    ) -> Result<Vec<FaceId>> {
        let stitch_tol_3d = self.tol_3d;
        with_mark_lock(k, ALL_MARKS, |k, mark| -> Result<Vec<FaceId>> {
            let mut flipped: Vec<FaceId> = Vec::new();
            let mut marks = Marks::default();

            // CalculateBoundingBox(sBrepBBox) with the header defaults; status ignored
            // upstream (a failure leaves the default-initialised box), passed on here
            // (WR-658)
            let brep_bbox =
                qbrep::calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?;

            let edges = bp1::edges(b, None)?;
            // lNumPerNode = max(500, edges/10) only sizes the memory blocks
            let mut edge_tree: Tree<EdgeId> = Tree::new_spatial(&brep_bbox);
            for &e in &edges {
                let ebox = curve_of(b, e)?
                    .calculate_bounding_box(
                        k,
                        &edge::interval(b, e)?,
                        BoundingBoxRequest {
                            normal: true,
                            ..BoundingBoxRequest::default()
                        },
                        true,
                    )?
                    .normal
                    .ok_or_else(|| defect(NO_BOX))?;
                edge_tree.add_to_spatial_tree(&ebox, Some(e), NodeGeomType::default())?;
            }

            let mut f_stack: Vec<FaceId> = vec![start_face];
            marks.mark(k, Entity::Face(start_face), mark);

            while let Some(f) = f_stack.pop() {
                let fu = fp2::upward_faceuse(b, f)?.ok_or_else(|| deref("face without faceuse"))?;
                for eu in eu1::faceuse_edgeuses(b, fu, false, None)? {
                    let eu_edge =
                        eu1::edge(b, eu)?.ok_or_else(|| deref("edge use without edge"))?;
                    if edge::is_manifold(b, eu_edge)? {
                        // we are already stitched just orient it the easy way.
                        let radial = eu1::radial(b, eu)?.ok_or_else(|| deref("no radial"))?;
                        let fuse = eu1::faceuse(b, radial)?.ok_or_else(|| deref("no faceuse"))?;
                        let rad_f = eu1::faceuse_face(b, fuse)?
                            .ok_or_else(|| deref("faceuse without face"))?;
                        if marks.is_marked(k, Entity::Face(rad_f), mark) {
                            continue;
                        }
                        if eu1::faceuse_orientation(b, fuse)? == OrientType::Opposite {
                            flipped.push(rad_f);
                            fp1::swap_uv_with_notifications(k, b, rad_f, env)?;
                        }
                        // Only oriented faces get onto stack and get marked
                        marks.mark(k, Entity::Face(rad_f), mark);
                        f_stack.push(rad_f);
                        continue;
                    }
                    for j in 0..num_samples {
                        // not upstream: a huge caller count can be cancelled (module docs)
                        k.check_cancelled("heal::stitch::p1::Stitch::unify_normals")?;
                        #[allow(clippy::cast_precision_loss)] // upstream ULONG to double
                        let param = (j as f64 + 1.0) / (num_samples as f64 + 2.0);
                        let orig_ivl = edge::interval(b, eu_edge)?;
                        // NormalizedEvaluate(dParam, FALSE, sPnt, &sDir): 3d, with the
                        // first derivative, default bOKToMakeUVTrimCurve. The status is
                        // ignored upstream (a failure leaves sPnt / sDir at SmVector3d's
                        // default SM_UNDEF_DOUBLE); fork e7ebc8d passes it on.
                        let (pnt, dir) = normalized_evaluate(k, b, eu, param, false, true, true)?;
                        let dir = dir.unwrap_or(Vec3::UNDEF);
                        let mut vbox = Extent3d::from_point(pnt);
                        vbox.expand_absolute(stitch_tol_3d);
                        let objects = edge_tree.objects_in_box(&vbox)?;
                        for object in objects {
                            let other = object.ok_or_else(|| deref("tree object"))?;
                            if !edge::is_lamina(b, other)? {
                                continue;
                            }
                            let mut prim_eu = edge::primary_edgeuse(b, other)?
                                .ok_or_else(|| deref("edge without edge use"))?;
                            // If already processed this face continue
                            let prim_face = eu1::face(b, prim_eu)?
                                .ok_or_else(|| deref("edge use without face"))?;
                            if marks.is_marked(k, Entity::Face(prim_face), mark) {
                                continue;
                            }
                            let ivl = edge::interval(b, other)?;
                            let dropped = curve_of(b, other)?.drop_point(
                                k,
                                &ivl,
                                pnt,
                                None,
                                stitch_tol_3d,
                                None,
                                SolverOperation::Minimize,
                            )?;
                            if !dropped.success {
                                continue;
                            }
                            // (fork e7ebc8d passes the failed inversion on: `SER`)
                            let norm_param = ivl
                                .inversion(dropped.parameter)
                                .parameter
                                .ok_or_else(|| named(HealFailure::DegenerateEdgeInterval))?;
                            if norm_param < 0.02 || norm_param > 0.98 {
                                continue;
                            }
                            let pv = curve_of(b, other)?.evaluate(
                                k,
                                dropped.parameter,
                                1,
                                true,
                                true,
                            )?;
                            // status ignored upstream (a failure leaves the angle 0); passed on
                            let angle_rad = tangent(&pv)?.angle_between(dir)?;
                            let angle_deg = angle_rad * 180.0 / PI;
                            // Make sure we are going in either same or opposite direction
                            if angle_deg > 5.0 && angle_deg < 175.0 {
                                continue;
                            }
                            if tangent(&pv)?.dot(dir) > 0.0 {
                                prim_eu = eu1::mate(b, prim_eu)?.ok_or_else(|| deref("no mate"))?;
                            }
                            // Here we should have opposite oriented edgeuses; pPrimEU's
                            // faceuse should be on side of positive normal. Only stitch
                            // cases where angle between binormals is > 90 degrees.
                            // EvaluateBinormal(t, FALSE, sPt, sBinVec): optional outputs NULL
                            let (_, bin_vec) =
                                evaluate_binormal(k, b, prim_eu, dropped.parameter, false)?;
                            let (_, bin_orig) =
                                evaluate_binormal(k, b, eu, orig_ivl.evaluate(param), false)?;
                            if bin_vec.dot(bin_orig) > 0.0 {
                                continue;
                            }
                            let prim_fu =
                                eu1::faceuse(b, prim_eu)?.ok_or_else(|| deref("no faceuse"))?;
                            let f_other = eu1::faceuse_face(b, prim_fu)?
                                .ok_or_else(|| deref("faceuse without face"))?;
                            if eu1::faceuse_orientation(b, prim_fu)? == OrientType::Opposite {
                                flipped.push(f_other);
                                fp1::swap_uv_with_notifications(k, b, f_other, env)?;
                            }
                            marks.mark(k, Entity::Face(f_other), mark);
                            f_stack.push(f_other);
                        }
                    }
                }
            }
            Ok(flipped)
        })?
    }

    /// `StitchVertexPairs` (two-list overload): glues each vertex of `list1` (kept) to
    /// the closest vertex of `list2` (deleted) within the stitch tolerance, unless
    /// another `list1` vertex is closer to it, moving the kept vertex to the midpoint
    /// when the gap exceeds half the deleted vertex's tolerance. Glued entries of both
    /// lists become `None`; `None` entries are skipped.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `list1` holds no vertex with a B-rep; a failing glue unless
    /// [`Stitch::ignore_problems`]; those of the vertex queries;
    /// [`SolidError::InvalidInput`] where upstream reads past its sorted index arrays
    /// (null entries) or the rescan bound is exceeded.
    #[allow(clippy::too_many_lines)] // one upstream routine
    pub fn stitch_vertex_pairs(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        list1: &mut [Option<VertexId>],
        list2: &mut [Option<VertexId>],
    ) -> Result<VertexPairs> {
        // Init outputs.
        let mut out = VertexPairs {
            processed: Vec::new(),
            deleted: Vec::new(),
            max_vertex_gap: 0.0,
            min_unstitched_vert_gap: BIG_DOUBLE,
        };
        let tol = self.tol_3d;
        k.check_cancelled("heal::stitch::p1::Stitch::stitch_vertex_pairs")?;

        let n1 = list1.len();
        if n1 < 1 {
            return Ok(out);
        }
        let mut n2 = list2.len();
        if n2 < 1 {
            return Ok(out);
        }

        // Get Brep pointer from the first non-null entry.
        let mut has_brep = false;
        if let Some(&v) = list1.iter().flatten().next() {
            has_brep = vertex::brep(b, v)?.is_some();
        }
        if !has_brep {
            return Err(named(HealFailure::NotInBrep)); // we'll flag this as an error.
        }

        // As in DoStitching(), sort vertices in one dimension. Sort on (1,2,3), unitized
        // so that parameter differences correspond to 3d distances.
        let s_vec = Vec3::new(1.0, 2.0, 3.0).unitize()?;

        // Precompute lamina flag and sort value; VertexList1 first, keeping track of
        // min and max param values for "boxing out" vertices in VertexList2.
        let mut param1: Vec<f64> = Vec::new();
        let mut min_param = BIG_DOUBLE;
        let mut max_param = -BIG_DOUBLE;
        for v in list1.iter() {
            let Some(v) = *v else {
                param1.push(0.0);
                continue;
            };
            // (upstream also records IsLaminaVertex, which nothing reads)
            vertex::is_lamina_vertex(b, v)?;
            // parameter of projecting the vertex to the line through the origin
            let t = s_vec.dot(vertex::point(b, v)?);
            param1.push(t);
            if t < min_param {
                min_param = t;
            }
            if t > max_param {
                max_param = t;
            }
        }

        // Expand the range a bit.
        min_param -= 2.0 * tol;
        max_param += 2.0 * tol;

        // Also keep track of which vertices from List2 we're using.
        let mut using2: Vec<Option<VertexId>> = Vec::new();
        let mut using_indices2: Vec<usize> = Vec::new();
        let mut param2: Vec<f64> = Vec::new();
        for (ii, v) in list2.iter().enumerate() {
            let Some(v) = *v else {
                using2.push(None);
                using_indices2.push(0);
                param2.push(0.0);
                continue;
            };
            let t = s_vec.dot(vertex::point(b, v)?);
            // skip vertices that can't possibly pair up
            if t < min_param || t > max_param {
                continue;
            }
            // add potentially pairing vertex to check list
            using2.push(Some(v));
            using_indices2.push(ii);
            param2.push(t);
            vertex::is_lamina_vertex(b, v)?;
        }

        let n_using = using2.len();
        if n_using != n2 {
            // rVertexList2 = sUsingVerts2;  No: the caller is still using the other ones.
            n2 = n_using;
        }
        // no work - no possible pairing candidates
        if n_using < 1 {
            return Ok(out);
        }

        // Now sort the lists by projection param (upstream checks list 2's null entries
        // by the unfiltered list's index).
        let sorted1 = sort_by_param(n1, |ii| list1.get(ii).copied().flatten().is_none(), &param1)?;
        let sorted2 = sort_by_param(n2, |ii| list2.get(ii).copied().flatten().is_none(), &param2)?;

        let past = || SolidError::invalid_input(OP, "upstream reads past its sorted index array");
        let at1 = |s: &[usize], i: usize| s.get(i).copied().ok_or_else(past);

        // March down the lists in order: for each entry in List1, step along list2
        // collecting vertices within tol until the list2 parameter is past the list1
        // parameter; pick the closest, also checking for a closer List1 vertex; glue.
        let mut coin2: Vec<usize> = Vec::new();
        let mut lii_to_glue = 0usize; // In case we glue something other than [ii].
        let mut start_jj = 0usize; // So that we don't have to start at the beginning each time
        let bound = n1
            .checked_add(n2)
            .and_then(|n| n.checked_mul(4))
            .and_then(|n| n.checked_add(16))
            .ok_or_else(past)?;
        let mut passes = 0usize;

        let mut ii = 0usize;
        while ii < n1 {
            passes += 1;
            if passes > bound {
                return Err(SolidError::invalid_input(
                    OP,
                    "vertex rescan bound exceeded",
                ));
            }
            // If we glued any vertex other than [ii] last time, then we might not be
            // finished with that one.
            if ii > 0 && ii != lii_to_glue + 1 {
                ii -= 1;
            }
            lii_to_glue = ii;

            // target keep vertex
            let s_ii = at1(&sorted1, ii)?;
            let Some(mut vtx1) = list1.get(s_ii).copied().flatten() else {
                // no work - vertex already processed
                ii += 1;
                continue;
            };
            let param_1 = param1.get(s_ii).copied().ok_or_else(past)?;
            let this_pt = vertex::point(b, vtx1)?;

            // process the next set of delete vertices looking for coincidence
            coin2.clear();
            let from_jj = start_jj;
            for jj in from_jj..n2 {
                let s_jj = at1(&sorted2, jj)?;
                let vtx2 = using2.get(s_jj).copied().ok_or_else(past)?;
                let param_2 = param2.get(s_jj).copied().ok_or_else(past)?;

                // skip already processed vertices
                let Some(vtx2) = vtx2 else {
                    continue;
                };
                // march past vertices who already missed their chance to be coincident
                if param_2 < param_1 - 2.0 * tol {
                    start_jj = jj + 1; // done with this and all before it.
                    continue;
                }
                // stop searching when delete vertex passes the target keep vertex
                if param_2 > param_1 + 2.0 * tol {
                    break;
                }

                // KeepToDelete vertex gap
                let dist = this_pt.distance(vertex::point(b, vtx2)?);
                if dist < tol {
                    // collect all delete vertices within tolerance of Keep vertex
                    coin2.push(jj);
                } else {
                    // look for minimum gap of unglued vertices
                    out.min_unstitched_vert_gap = smos_min(out.min_unstitched_vert_gap, dist);
                }
            }

            // If we found any vertices coincident to pVtx1, find the closest one and glue.
            let Some(&first_jj) = coin2.first() else {
                ii += 1;
                continue;
            };
            let mut ljj_to_glue = first_jj;
            let vtx2_of = |jj: usize| -> Result<VertexId> {
                using2
                    .get(at1(&sorted2, jj)?)
                    .copied()
                    .flatten()
                    .ok_or_else(past)
            };
            let mut min_dist = this_pt.distance(vertex::point(b, vtx2_of(ljj_to_glue)?)?);
            // when there are multiple candidates
            for &this_jj in coin2.iter().skip(1) {
                let this_dist = this_pt.distance(vertex::point(b, vtx2_of(this_jj)?)?);
                if this_dist < min_dist {
                    // remember the closest DeleteVertex
                    ljj_to_glue = this_jj;
                    min_dist = this_dist;
                } else {
                    // remember smallest gap between unstitched vertices
                    out.min_unstitched_vert_gap = smos_min(out.min_unstitched_vert_gap, this_dist);
                }
            }

            // It's possible that there are nearby vertices in List 1 that are closer to
            // this List 2 vertex: search List 1 in both directions from liiToGlue.
            let vtx2_to_glue = vtx2_of(ljj_to_glue)?;
            let point2 = vertex::point(b, vtx2_to_glue)?;
            let param_2 = param2
                .get(at1(&sorted2, ljj_to_glue)?)
                .copied()
                .ok_or_else(past)?;

            // Search downward first.
            if lii_to_glue > 0 {
                let mut iii = lii_to_glue - 1;
                loop {
                    let s_iii = at1(&sorted1, iii)?;
                    let param3 = param1.get(s_iii).copied().ok_or_else(past)?;
                    if param3 < param_2 - 2.0 * tol {
                        break;
                    }
                    if let Some(this_vtx1) = list1.get(s_iii).copied().flatten() {
                        let this_dist = point2.distance(vertex::point(b, this_vtx1)?);
                        if this_dist < min_dist {
                            lii_to_glue = iii;
                            min_dist = this_dist;
                        }
                    }
                    if iii == 0 {
                        break; // (Can't go negative.)
                    }
                    iii -= 1;
                }
            }

            // Now search upward.
            for iii in lii_to_glue + 1..n1 {
                let s_iii = at1(&sorted1, iii)?;
                let param4 = param1.get(s_iii).copied().ok_or_else(past)?;
                if param4 > param_2 + 2.0 * tol {
                    break;
                }
                let Some(this_vtx1) = list1.get(s_iii).copied().flatten() else {
                    continue;
                };
                let this_dist = point2.distance(vertex::point(b, this_vtx1)?);
                if this_dist < min_dist {
                    lii_to_glue = iii;
                    min_dist = this_dist;
                }
            }

            // remember when we found a closer keep vertex
            if lii_to_glue != ii {
                vtx1 = list1
                    .get(at1(&sorted1, lii_to_glue)?)
                    .copied()
                    .flatten()
                    .ok_or_else(past)?;
            }

            // Now glue `vtx1` and `vtx2_to_glue`; `vtx2_to_glue` will be deleted. First set
            // the surviving vertex to the midpoint, if they are far enough apart — unless
            // exactly one of the two sits on a closed face's singular pole, in which case
            // keep the pole position so gluing does not expose an unedged seam stub.
            let mut check_gaps = false;
            let tol2 = vertex::tolerance(b, vtx2_to_glue)?;
            let point1 = vertex::point(b, vtx1)?;
            let pole1 = !vertex::poles_at(k, b, vtx1, point1)?.is_empty();
            let pole2 = !vertex::poles_at(k, b, vtx2_to_glue, point2)?.is_empty();
            if pole2 && !pole1 {
                self.edit_set_point(k, b, vtx1, point2)?;
                check_gaps = true;
            } else if min_dist > (tol2 + tol2) / 4.0 {
                if !pole1 || pole2 {
                    let mid = (point1 + point2) * 0.5;
                    self.edit_set_point(k, b, vtx1, mid)?;
                }
                check_gaps = true;
            }

            let old_tol = vertex::tolerance(b, vtx2_to_glue)?;
            let s_lii = at1(&sorted1, lii_to_glue)?;
            let s_ljj = at1(&sorted2, ljj_to_glue)?;
            match self.edit_glue_vertices(k, b, vtx1, vtx2_to_glue, None) {
                Ok(()) => {}
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => {
                    // Prevent infinite loop: if the glue failed, don't mess with these two
                    // vertices anymore.
                    set_none(list1, s_lii)?;
                    set_none(&mut using2, s_ljj)?;
                    if self.ignore_problems {
                        ii += 1;
                        continue;
                    }
                    return Err(e);
                }
            }

            // status ignored upstream; passed on here (WR-658)
            update_object_tolerance(k, b, EntityRef::Vertex(vtx1), min_dist, old_tol, check_gaps)?;
            out.max_vertex_gap = smos_max(out.max_vertex_gap, min_dist);

            // Remove from our vertex list, and add to Processed list.
            out.processed.push(vtx1);
            out.deleted.push(vtx2_to_glue);
            set_none(list1, s_lii)?;
            set_none(&mut using2, s_ljj)?;
            ii += 1;
        }

        // Since we used a copy of rVertxList2, Null out the vertices we processed.
        for (v, &idx) in using2.iter().zip(&using_indices2) {
            if v.is_none() {
                set_none(list2, idx)?;
            }
        }
        Ok(out)
    }
}

/// `SmBrep::GlueVertices(keep, delete, pOptWireEdges)` (unit `topology.brep_p5`):
/// [`crate::topology::brep::p5::glue_vertices`]. Upstream only reads the wire list.
pub(crate) fn glue_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    keep: VertexId,
    delete: VertexId,
    wire_edges: Option<&[EdgeId]>,
) -> Result<()> {
    crate::topology::brep::p5::glue_vertices(k, b, Some(keep), Some(delete), wire_edges)
}

/// `SmBrep::RemoveFaces` (unit `topology.brep_p5`):
/// [`crate::topology::brep::p5::remove_faces`], with the B-rep's own editing flag
/// (`m_bEditingEnabled`).
pub(crate) fn remove_faces(k: &mut Kernel, b: &mut Brep, faces: &[FaceId]) -> Result<()> {
    let editing = b.editing_enabled();
    crate::topology::brep::p5::remove_faces(k, b, editing, faces)
}

/// `SmBrep::SqueezeEdge(edge, keep)` (unit `topology.brep_p3`,
/// [`crate::topology::brep::p3::squeeze_edge`]), notifying through the kernel
/// context's callbacks under the kernel's identities
/// ([`crate::topology::brep::p3::with_kernel_callbacks`]).
///
/// # Errors
///
/// Those of the squeeze; `SM_ERR_NULL_POINTER` for a null edge (upstream dereferences
/// it).
pub(crate) fn squeeze_edge_to(
    k: &mut Kernel,
    b: &mut Brep,
    e: Option<EdgeId>,
    keep: VertexId,
) -> Result<()> {
    let e = e.ok_or_else(|| null_defect(SQUEEZE_OP, NO_SQUEEZE_EDGE))?;
    crate::topology::brep::p3::with_kernel_callbacks(k, b, |k, b, env| {
        crate::topology::brep::p3::squeeze_edge(k, b, env, e, keep)
    })
}

/// `SmBrep::MakeVertexSplitEdge(edge, t, rpE1, rpE2, rpNewV)` (unit `topology.brep_p9`),
/// with its notifications on an arena-only state local to the call
/// ([`crate::topology::brep::p2::ArenaNotifyState`]). A refused split (`SM_ERR` with
/// the nearby endpoint) is an `SM_ERR` error: the caller only tests for `SM_SUCCESS`.
///
/// (not upstream) The state holds `b`'s own attributes for the split and gives them
/// back afterwards, so both pieces of a split edge keep its attributes
/// (`SM_NO_SPLIT_IN_BREP`), as upstream's live on the edge.
pub fn make_vertex_split_edge(
    k: &mut Kernel,
    b: &mut Brep,
    e: EdgeId,
    t: f64,
) -> Result<(Option<EdgeId>, Option<EdgeId>, Option<VertexId>)> {
    // a default record per object (upstream every object has its `SmTopology` part), in
    // the kernel's reused record map
    let (tag, records) = take_arena_records(k, b);
    let serial = k.context.issued_brep_serial(b.notify_identity());
    let mut state =
        crate::topology::brep::p2::ArenaNotifyState::with_attributes_of_reusing(records, b, serial);
    // The kernel's context is the split's own `k`; no separate object context.
    let out = crate::topology::brep::p9::make_vertex_split_edge(
        k,
        b,
        e,
        t,
        &mut state.env(None),
        &|edge, kind| local_identity(kind, edge.index()),
    );
    let restored = state.restore_attributes(b);
    k.arena_notify_records = (tag, state.into_records());
    let out = out?;
    restored?;
    if !out.split {
        return Err(named(HealFailure::EdgeNotSplit));
    }
    let [e1, e2] = out.edges.ok_or_else(|| null_defect(OP, NO_SPLIT_EDGES))?;
    Ok((Some(e1), Some(e2), out.vertex))
}

/// `SmBrep::Notify(SM_NO_PRE_EDIT, this, NULL, NULL)` ([`crate::topology::brep::p2::notify`]).
/// No Rust caller holds the B-rep's `SM_OC_BREP` cache, and the stitcher, like the rest
/// of the heal path, carries no attribute state (finding "heal: no attribute
/// state on the heal path"), so the notification runs on an empty state; `PRE_EDIT` reads
/// no topology record.
pub(crate) fn brep_notify_pre_edit(b: &mut Brep) -> Result<()> {
    use crate::topology::brep::p2;
    let mut state = p2::RegionNotifyState::new(b);
    let this = Some(p2::NotifyArg::Object(p2::brep_ref(b)));
    p2::notify(
        b,
        &mut state.env(),
        None,
        NotifyOperation::PreEdit,
        [this, None, None],
    )
}

/// `SmApiUnifyNormals`: [`Stitch::unify_normals`] with the default callback and the
/// B-rep tolerance as stitch tolerance, notifying through the kernel context's
/// callbacks under the kernel's identities
/// ([`crate::topology::brep::p3::with_kernel_callbacks`]).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null B-rep or start face, and (before anything
/// changes) inside another kernel-callback edit; those of [`Stitch::unify_normals`].
pub fn api_unify_normals(
    k: &mut Kernel,
    b: Option<&mut Brep>,
    start_face: Option<FaceId>,
    num_samples: u64,
) -> Result<Vec<FaceId>> {
    let (Some(b), Some(start_face)) = (b, start_face) else {
        return Err(SolidError::invalid_input(
            API_OP,
            "no B-rep or start face to unify the normals of",
        ));
    };
    let tol = b.tolerance();
    let mut callback = DefaultStitchCallback::new();
    let mut stitch = Stitch::new(&mut callback, tol, true, true);
    crate::topology::brep::p3::with_kernel_callbacks(k, b, |k, b, env| {
        stitch.unify_normals(k, b, start_face, num_samples, env)
    })
}

/// `SmApiSimpleFaceStitch`: [`Stitch::do_simple_face_stitch`] with the default
/// callback and the B-rep tolerance as stitch tolerance.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null B-rep; those of
/// [`Stitch::do_simple_face_stitch`].
pub fn api_simple_face_stitch(
    k: &mut Kernel,
    b: Option<&mut Brep>,
    faces_to_keep: &[FaceId],
    faces_to_delete: &[FaceId],
) -> Result<SimpleFaceStitch> {
    let b =
        b.ok_or_else(|| SolidError::invalid_input(API_OP, "no B-rep for the simple face stitch"))?;
    let tol = b.tolerance();
    let mut callback = DefaultStitchCallback::new();
    let mut stitch = Stitch::new(&mut callback, tol, true, true);
    stitch.do_simple_face_stitch(k, b, faces_to_keep, faces_to_delete)
}
