// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Defeaturing: separating a feature (a connected set of faces bounded by closed loops
//! of manifold edges) from a B-rep and filling the holes left in the base and in the
//! feature with patches (planar caps or trimmed extensions of the surrounding surfaces).
//!
//! Upstream: `source/SMLib/src/SmFeatureExecutive.cpp`,
//! `source/SMLib/inc/SmFeatureExecutive.h`; co-ported `SmTopologyTraverser::FixEdgeChainList`
//! (`SmTopologyTraverser.cpp`) and `SmEdge::GetEdgeNumberInBrep` (`SmEdge.cpp`).
//!
//! | Rust                                         | Upstream                                         |
//! |----------------------------------------------|--------------------------------------------------|
//! | [`RebuildBrepType`]                          | `SmRebuildBrepType`                              |
//! | [`FeatureLoop`]                              | `SmFeatureLoop`                                  |
//! | [`FeatureLoop::new`]                         | `SmFeatureLoop::SmFeatureLoop`                   |
//! | [`FeatureLoop::unique_patches`]              | `SmFeatureLoop::GetUniquePatches`                |
//! | [`FeatureLoop::index_in_feature`]            | `SmFeatureLoop::GetIndexInFeature`               |
//! | [`Feature`]                                  | `SmFeature`                                      |
//! | [`Feature::set_base_ext_dist`] (and the other setters) | `SmFeature::SetBaseExtDist`, `SetFeatureExtDist`, `SetBaseRBType`, `SetFeatureRBType` (both overloads each) |
//! | `collect_faces` (private)                    | `SmFeature::CollectFaces`                        |
//! | `collect_feature_loop_edges` (private)       | `SmFeature::CollectFeatureLoopEdges`             |
//! | `partition_feature` (private)                | `SmFeature::PartitionFeature`                    |
//! | `build_patches` (private)                    | `SmFeature::BuildPatches`                        |
//! | `build_patch` (private)                      | `SmFeature::BuildPatch`                          |
//! | `apply_patches` (private)                    | `SmFeature::ApplyPatches`                        |
//! | `restore_feature` (private)                  | `SmFeature::RestoreFeature`                      |
//! | `join_patches` (private)                     | `SmFeature::JoinPatches`                         |
//! | [`FeatureExecutive`]                         | `SmFeatureExecutive`                             |
//! | [`FeatureExecutive::new`]                    | `SmFeatureExecutive::SmFeatureExecutive`         |
//! | [`FeatureExecutive::add_feature_with_loops`] | `SmFeatureExecutive::AddFeature(SmFace*, SmTArray<SmFeatureLoop*>&)` |
//! | [`FeatureExecutive::add_feature_with_edges`] | `SmFeatureExecutive::AddFeature(SmFace*, SmTArray<SmEdge*>&, ..)` |
//! | [`FeatureExecutive::add_feature`]            | `SmFeatureExecutive::AddFeature(SmTArray<SmFace*>&, ..)` |
//! | `add_feature_internal` (private)             | `SmFeatureExecutive::AddFeatureInternal`         |
//! | [`FeatureExecutive::do_defeature`]           | `SmFeatureExecutive::DoDefeature`                |
//! | [`FeatureExecutive::restore_features`]       | `SmFeatureExecutive::RestoreFeatures`            |
//! | [`defeature_and_rebuild_with_edges`], [`defeature_and_rebuild`] | `SmFeatureExecutive::DefeatureAndRebuild` (both overloads) |
//! | [`FeatureExecutive::feature_breps`], [`FeatureExecutive::features`], [`FeatureExecutive::base_brep`] | `GetFeatureBreps`, `GetFeatures`, `GetBaseBrep` |
//! | [`FeatureExecutive::set_base_ext_dist`] (and the other setters) | `SmFeatureExecutive::SetBaseExtDist`, `SetFeatureExtDist`, `SetBaseRBType`, `SetFeatureRBType` |
//! | `validate_patch` (private)                   | `SmFeatureExecutive::ValidatePatch`              |
//! | `rebuild_brep` (private)                     | `SmFeatureExecutive::RebuildBrep`                |
//! | `planar_cap_rebuild` (private)               | `SmFeatureExecutive::PlanarCapRebuild`           |
//! | `ext_surface_rebuild` (private)              | `SmFeatureExecutive::ExtSurfaceRebuild`          |
//! | `trim_patches` (private)                     | `sm_TrimPatches`                                 |
//! | [`fix_edge_chain_list`]                      | `SmTopologyTraverser::FixEdgeChainList` (CO-PORTED) |
//! | [`edge_number_in_brep`]                      | `SmEdge::GetEdgeNumberInBrep` (CO-PORTED)        |
//!
//! Deviations:
//! - **Object model.** Upstream links loops, features and the executive by back
//!   pointers and owns the patch B-reps through raw pointers (a loop's base and feature
//!   patch may be the same object). Here the executive borrows the base B-rep
//!   (`m_pBaseBrep`, which upstream never deletes), owns its [`Feature`]s, each owning
//!   its [`FeatureLoop`]s and its feature B-rep, and keeps every patch B-rep in one
//!   list the loops index ([`PatchId`]); two loops sharing a patch hold the same id.
//!   [`FeatureExecutive::feature_breps`] lends the feature B-reps (upstream hands their
//!   pointers to the caller, who deletes them); [`FeatureExecutive::into_feature_breps`]
//!   gives them away.
//! - **Not ported.** `Draw` and `Dump` (display and debug output), the `SM_DEBUG_CODE`
//!   blocks, `NSidedPatchRebuild` (upstream "does not work"; its only call is commented
//!   out) and `RebuildBrepAll` (`#if 0`).
//! - **Statuses.** Upstream logs and ignores many statuses (`SE`, ignored calls): those
//!   stay ignored except for cancellations, unported calls and refused projections.
//!   Patch construction also stops on a failed Boolean or merge. Its operands
//!   may be partly edited and their attributes may not have been restored.
//!   A status upstream returns becomes the
//!   `Err` of the Rust call; `SM_ERR_ASSERT_FAILURE` (`AERN`) is
//!   [`SolidError::Upstream`] with that code. `AddFeature` returning `NULL` is `None`.
//! - **Marks.** The executive locks and releases a mark in its constructor, as
//!   upstream's local `SmNewMarkAndLock` (so the mark is not held afterwards); the
//!   marks set on the base B-rep's objects persist in the executive's [`Marks`] store,
//!   as upstream's live on the objects for the next `AddFeature`.
//! - **Curve equality.** `*pBaseCurve == *pFeatCurve` is [`Curve::approx_eq`] (the
//!   virtual `operator==`).
//! - **`RestoreFeatures`.** Upstream removes `m_sFeatures[ii]` while iterating a copy by
//!   the same index, so after the first restored feature it drops the wrong entry and
//!   keeps a deleted feature in its list (use after free,
//!   UB-277). The port removes each
//!   restored feature itself; for at most one restored feature (the only case without
//!   undefined behaviour upstream) the two agree.
//! - **`ValidatePatch`'s intersection test.** Upstream compares
//!   `sPtClass.GetClassType()` (the static class id) with `SM_PC_FACE`, so the test never
//!   rejects a patch (WR-640). The port keeps this except when two independently
//!   closed patches intersect. Their joint reconstruction checks the trimmed
//!   intersection intervals on both faces and rejects isolated contacts with
//!   retained faces away from the original rims.
//! - **Open base.** Upstream's `DoDefeature` returns success when a feature's base patch
//!   could not be built, with the feature's faces cut out of the base and the hole open
//!   (WR-656), for the caller to put back with `RestoreFeatures`.
//!   [`FeatureExecutive::do_defeature`] puts such a feature back itself and returns it
//!   ([`KeptFeature`]); when no feature comes off it refuses with `SM_ERR` and puts the
//!   base back. No base is handed back open.
//! - **Notifications.** B-rep edits run on arena-only notification records
//!   ([`crate::topology::brep::p2::ArenaNotifyState`]; a copy's records cover both
//!   B-reps), as upstream's objects notify their context. `PartitionFeature`'s and
//!   `RestoreFeature`'s `CopyFaces`, and the patch copies of `ExtSurfaceRebuild` and
//!   `ApplyPatches`, run on a [`crate::topology::brep::p2::CopyNotifyState`] holding both
//!   B-reps' own attributes, so each attribute reaches the copies as its behaviour says
//!   (`SM_NO_COPY`), as upstream's live on the objects.
//! - No recursion.
pub(crate) use ::solidcore_blend1::blend::feature_executive::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::boolean::merge::p3::BooleanDriver;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::boolean::BooleanFailure;
use crate::error::defeature::DefeatureFailure;
use crate::error::{
    ignore_status, EntityRef, Failure, Reason, Result, SolidError, SM_ERR, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::BooleanOperation;
use crate::geom::context::{with_mark_lock, MarkType, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{self, SmallTopoType};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_drop_lib::boundary_moves::refused_projection;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::topology::brep::p1 as bp1;
use crate::topology::face::p3::{
    FaceBreps, FaceIntersectOptions, FaceIntersection, IntersectObjects,
};
use crate::topology::topology_traverser::{self as traverser, Entity, Marks};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, LoopId, VertexId};

pub const OP: &str = "blend::feature_executive";

/// A defect ([`BlendFailure::Defect`]) of the executive, with the status `SM_ERR` of the
/// `SE(SM_ERR)` it replaces.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    SolidError::blend(OP, BlendFailure::Defect { why })
}

/// A defect ([`BlendFailure::Defect`]) of an object the kernel built that is not there, with
/// the status `SM_ERR_NULL_POINTER` of the `NER` it replaces.
#[track_caller]
pub fn broken_link(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// A cause about the caller's input, keeping the status `status` of the site it replaces.
#[track_caller]
pub fn input_error(cause: BlendFailure, status: i32) -> SolidError {
    Failure::new(OP, cause).with_status(status).into_error()
}

/// Why a chain start is past the sorted loop edges.
pub const CHAIN_START_PAST_EDGES: &str = "a chain start is past the sorted loop edges, though \
     the edge chaining records each start as the index where a chain begins in that list";
/// Why a loop index is past the feature's loops.
pub const LOOP_INDEX_PAST_LOOPS: &str = "a loop index is past the feature's loops, though every \
     index runs over that list and nothing removes a loop while its patches are built";
/// Why the feature has no first loop where its patches are joined.
pub const NO_FIRST_LOOP: &str = "the feature has no first loop, though its patches are joined \
     only when it has more than one loop";
/// Why the feature B-rep is gone.
pub const FEATURE_BREP_GONE: &str = "the feature B-rep is gone, though partitioning makes it \
     before any step that reads it, and only putting the feature back takes it";
/// Why a patch the loops recorded is not in the executive's list.
const PATCH_GONE: &str = "a patch id a loop recorded has no patch in the executive's list, \
     though a patch is added before its id is recorded and is taken out only while it is \
     validated";
/// Why a rebuilt loop has no base patch during the crossing check.
const LOOP_BASE_PATCH_GONE: &str = "a rebuilt loop has no base patch, though extending \
     each loop records its patch before the closed pair is compared";
/// Why a chain start of the chained loop curves is past them.
const CURVE_CHAIN_PAST_CURVES: &str = "a chain start of the chained loop curves is past \
     them, though the chaining records each start as the index where a chain begins in its \
     own list";
/// Why the boolean's primary B-rep is gone.
const PRIMARY_GONE: &str = "the exclusive-or boolean returned no result and its primary \
     B-rep is gone, though the boolean hands the primary back when it builds no new result";
/// Why the first loop has no joined base patch.
pub const JOINED_PATCH_GONE: &str = "the first loop has no base patch, though joining the \
     loops' base patches made it hold the joined patch";
/// Why a base loop edge has no copy in the feature B-rep.
const LOOP_EDGE_NOT_COPIED: &str = "a base loop edge has no edge of the same curve in the \
     feature B-rep, though that B-rep was copied from the faces along the edge, curves and all";

/// How the void a feature leaves is filled (`SmRebuildBrepType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RebuildBrepType {
    /// `SM_RB_NONE`: leave the hole (an empty patch).
    None = 0,
    /// `SM_RB_PLANAR_CAP`: a planar face on the loop edges when they are planar.
    PlanarCap = 1,
    /// `SM_RB_EXTEND_SURFACE`: G1 extensions of the surfaces along the loop edges.
    #[default]
    ExtendSurface = 2,
    /// `SM_RB_FROM_OTHER_BREP`: the extended-surface patch of the other B-rep (the
    /// feature's from the base or the base's from the feature).
    FromOtherBrep = 3,
}

/// Index of a patch B-rep in the executive's patch list.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PatchId(pub usize);

/// A closed loop of edges between a feature and its base (`SmFeatureLoop`).
#[derive(Debug, Clone)]
pub struct FeatureLoop {
    /// `m_sBaseEdges`: the loop's edges in the base B-rep.
    pub base_edges: Vec<EdgeId>,
    /// `m_sFeatEdges`: the matching edges in the feature B-rep.
    pub feat_edges: Vec<EdgeId>,
    /// `m_sBSourceFaces`: faces used to construct the most recent patch (upstream
    /// never fills it: `ExtSurfaceRebuild`'s output is `NotUsed`).
    pub b_source_faces: Vec<FaceId>,
    /// `m_eBaseRBType`.
    pub base_rb_type: RebuildBrepType,
    /// `m_eFeatRBType`.
    pub feat_rb_type: RebuildBrepType,
    /// `m_pBasePatch`.
    pub base_patch: Option<PatchId>,
    /// `m_pFeatPatch`.
    pub feat_patch: Option<PatchId>,
    /// `m_bUseBPatch`.
    pub use_b_patch: bool,
    /// `m_bUseFPatch`.
    pub use_f_patch: bool,
    /// `m_bTriedExtSurf`.
    pub tried_ext_surf: bool,
    /// `m_dBaseExtDist` (negative: estimated from the loop's size).
    pub base_ext_dist: f64,
    /// `m_dFeatExtDist`.
    pub feat_ext_dist: f64,
    /// Not upstream (#3218): why the loop's base patch was not built, when its construction
    /// said ([`DefeatureFailure`]).
    pub limit: Option<DefeatureFailure>,
    /// Not upstream: the error the loop's base patch's construction failed with, kept as the
    /// cause of [`BlendFailure::KeptFeatureLeavesBaseOpen`].
    pub cause: Option<SolidError>,
}

impl FeatureLoop {
    /// `SmFeatureLoop(rBaseEdges, eBaseRBType, eFeatRBType)` (also its private copy
    /// constructor, which copies these three only).
    #[must_use]
    pub fn new(
        base_edges: Vec<EdgeId>,
        base_rb_type: RebuildBrepType,
        feat_rb_type: RebuildBrepType,
    ) -> Self {
        Self {
            base_edges,
            feat_edges: Vec::new(),
            b_source_faces: Vec::new(),
            base_rb_type,
            feat_rb_type,
            base_patch: None,
            feat_patch: None,
            use_b_patch: true,
            use_f_patch: true,
            tried_ext_surf: false,
            base_ext_dist: -1.,
            feat_ext_dist: -1.,
            limit: None,
            cause: None,
        }
    }

    /// `GetUniquePatches`: the base and feature patches, once when they are the same
    /// (upstream then adds it even when it is `NULL`).
    #[must_use]
    pub fn unique_patches(&self) -> Vec<Option<PatchId>> {
        // If the same patch was used for both, return once
        if self.base_patch == self.feat_patch {
            return vec![self.base_patch];
        }
        // Else return the individual patches
        let mut out = Vec::new();
        if self.base_patch.is_some() {
            out.push(self.base_patch);
        }
        if self.feat_patch.is_some() {
            out.push(self.feat_patch);
        }
        out
    }

    /// `GetIndexInFeature`: this loop's index in `feature`, 0 when it is not there.
    #[must_use]
    pub fn index_in_feature(&self, feature: &Feature, this: usize) -> usize {
        if this < feature.loops.len() {
            this
        } else {
            0
        }
    }
}

/// Not upstream: a face along a loop that the base patch closes with a flat cap in a plane
/// instead of extending it. A round removed from the middle of a tangent chain leaves the next
/// round running smoothly into the gap at one of its ends, where its extension only touches
/// the others; the cap across the round's end, in the plane of that end, closes the gap there.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndCap {
    /// The face along the loop that is capped rather than extended.
    pub face: FaceId,
    /// The centre of the round's end section, in the cap's plane.
    pub origin: Point3,
    /// The cap plane's unit normal.
    pub normal: Vec3,
    /// The radius of the round's end section: the cap is open within that circle, so the
    /// section's arc along the loop bounds the piece of the cap the patch keeps.
    pub radius: f64,
}

/// Not upstream: a round's surface as [`round_section`] reads it, from its frame (an origin and
/// the frame's x and y axes, its axis their cross product).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RoundSurface {
    /// Radius `radius` about the axis through `origin`.
    Cylinder {
        /// A point of the axis.
        origin: Point3,
        /// The frame's x axis.
        x_axis: Vec3,
        /// The frame's y axis.
        y_axis: Vec3,
        /// The radius.
        radius: f64,
    },
    /// Circles of `minor_radius` about the spine, the circle of `major_radius` about `centre`
    /// square to the axis.
    Torus {
        /// The centre of the spine.
        centre: Point3,
        /// The frame's x axis.
        x_axis: Vec3,
        /// The frame's y axis.
        y_axis: Vec3,
        /// The spine's radius.
        major_radius: f64,
        /// The sections' radius (its sign ignored).
        minor_radius: f64,
    },
}

/// Not upstream: one of a round's sections, a circle square to its run: its centre, the unit
/// normal of its plane and its radius. A cylinder's sections are the circles of its radius about
/// its axis, square to it; a torus's the circles of its minor radius about its spine, in the
/// planes through its axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoundSection {
    /// The circle's centre.
    pub centre: Point3,
    /// The unit normal of its plane.
    pub normal: Vec3,
    /// Its radius.
    pub radius: f64,
}

impl RoundSection {
    /// Whether the two sections lie in one plane within `tol`.
    #[must_use]
    pub fn same_plane(&self, other: &Self, tol: f64) -> bool {
        self.normal.cross(other.normal).length() <= tol
            && (other.centre - self.centre).dot(self.normal).abs() <= tol
    }

    /// The cap across the round's end at this section, closing face `face`.
    #[must_use]
    pub fn cap(&self, face: FaceId) -> EndCap {
        EndCap {
            face,
            origin: self.centre,
            normal: self.normal,
            radius: self.radius,
        }
    }
}

/// Not upstream: shorter distances to extend a feature's neighbours by where the automatic one
/// leaves its patch open (a long round's loop extends a curved neighbour round past where it
/// meets the others): a quarter, a sixteenth and a sixty-fourth of the diagonal of `b`'s exact
/// box, longest first.
///
/// # Errors
/// The box's error.
pub fn shorter_ext_dists(k: &Kernel, b: &Brep) -> Result<[f64; 3]> {
    let size = crate::query::brep::calculate_tight_bounding_box(k, b)?
        .size()
        .length()
        .max(1e-9);
    Ok([size / 4.0, size / 16.0, size / 64.0])
}

/// Not upstream: the tolerance an edge's points are tested on a round's section with, ten times
/// the larger of the body's and the edge's.
#[must_use]
pub fn round_section_tolerance(body: f64, edge: f64) -> f64 {
    10.0 * body.max(edge)
}

/// Not upstream: the section of `surface` that every one of `points` lies on within `tol`;
/// `None` when they are not on one of its sections (or the frame has no axis).
#[must_use]
pub fn round_section(surface: &RoundSurface, points: &[Point3], tol: f64) -> Option<RoundSection> {
    let first = *points.first()?;
    match *surface {
        RoundSurface::Cylinder {
            origin,
            x_axis,
            y_axis,
            radius,
        } => {
            let z = x_axis.cross(y_axis).unitize().ok()?;
            let station = (first - origin).dot(z);
            points
                .iter()
                .all(|&q| {
                    let along = (q - origin).dot(z);
                    let off = (q - origin) - z * along;
                    (along - station).abs() <= tol && (off.length() - radius).abs() <= tol
                })
                .then_some(RoundSection {
                    centre: origin + z * station,
                    normal: z,
                    radius,
                })
        }
        RoundSurface::Torus {
            centre,
            x_axis,
            y_axis,
            major_radius,
            minor_radius,
        } => {
            let z = x_axis.cross(y_axis).unitize().ok()?;
            let flat = (first - centre) - z * (first - centre).dot(z);
            let out = flat.unitize().ok()?;
            let normal = z.cross(out).unitize().ok()?;
            let spine = centre + out * major_radius;
            let minor = minor_radius.abs();
            points
                .iter()
                .all(|&q| {
                    (q - centre).dot(normal).abs() <= tol
                        && (q - centre).dot(out) > 0.0
                        && ((q - spine).length() - minor).abs() <= tol
                })
                .then_some(RoundSection {
                    centre: spine,
                    normal,
                    radius: minor,
                })
        }
    }
}

/// A feature: connected faces of a B-rep bounded by feature loops (`SmFeature`).
#[derive(Debug, Default)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmFeature flags
pub struct Feature {
    /// `m_sFeatureLoops`.
    pub loops: Vec<FeatureLoop>,
    /// `m_sFaces`: the feature's faces in the base B-rep, and after partitioning the
    /// faces of the feature B-rep.
    pub faces: Vec<FaceId>,
    /// `m_pFBrep`: the feature B-rep made by partitioning.
    pub fbrep: Option<Brep>,
    /// `m_bIsPartitioned`.
    pub is_partitioned: bool,
    /// `m_bDefeatureReady`.
    pub defeature_ready: bool,
    /// `m_bBaseRebuilt`.
    pub base_rebuilt: bool,
    /// `m_bFeatRebuilt`.
    pub feat_rebuilt: bool,
    /// `m_bBaseWasApplied`.
    pub base_was_applied: bool,
    /// `m_bFeatWasApplied`.
    pub feat_was_applied: bool,
    /// `m_bCanRestore`.
    pub can_restore: bool,
    /// `m_bJoinedPatches`.
    pub joined_patches: bool,
    /// Two independently closed base patches crossed and were trimmed to their shared edge.
    pub trimmed_crossing_base_patches: bool,
    /// `m_bUseBPatchForF`.
    pub use_b_patch_for_f: bool,
    /// Not upstream: the faces of the base along the loops capped, not extended, by the base
    /// patch ([`EndCap`]).
    pub end_caps: Vec<EndCap>,
}

impl Feature {
    pub fn refuse_projection(&mut self, error: SolidError) {
        self.feat_rebuilt = false;
        if self.use_b_patch_for_f {
            self.base_rebuilt = false;
        }
        if !self.base_rebuilt {
            self.trimmed_crossing_base_patches = false;
            // A join is a retry. The first failure can be on any loop.
            if self.loops.iter().all(|l| l.cause.is_none()) {
                if let Some(first) = self.loops.first_mut() {
                    first.cause = Some(error);
                }
            }
        }
    }

    /// `SetBaseExtDist(double)`: every loop's base extension distance.
    pub fn set_base_ext_dist(&mut self, ext_distance: f64) {
        for l in &mut self.loops {
            l.base_ext_dist = ext_distance;
        }
    }

    /// `SetBaseExtDist(SmTArray<double>)`: one distance per loop.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` without one distance per loop.
    pub fn set_base_ext_dists(&mut self, ext_distances: &[f64]) -> Result<()> {
        if ext_distances.len() != self.loops.len() {
            return Err(SolidError::invalid_input(
                OP,
                "Need a 1-1 correspondance for FeatureLoops and dExtDistances",
            ));
        }
        for (l, &d) in self.loops.iter_mut().zip(ext_distances) {
            l.base_ext_dist = d;
        }
        Ok(())
    }

    /// `SetFeatureExtDist(double)`: every loop's feature extension distance.
    pub fn set_feature_ext_dist(&mut self, ext_distance: f64) {
        for l in &mut self.loops {
            l.feat_ext_dist = ext_distance;
        }
    }

    /// `SetFeatureExtDist(SmTArray<double>)`: one distance per loop.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` without one distance per loop.
    pub fn set_feature_ext_dists(&mut self, ext_distances: &[f64]) -> Result<()> {
        if ext_distances.len() != self.loops.len() {
            return Err(SolidError::invalid_input(
                OP,
                "Need a 1-1 correspondance for FeatureLoops and dExtDistances",
            ));
        }
        for (l, &d) in self.loops.iter_mut().zip(ext_distances) {
            l.feat_ext_dist = d;
        }
        Ok(())
    }

    /// `SetBaseRBType(SmRebuildBrepType)`: every loop's base rebuild type.
    pub fn set_base_rb_type(&mut self, rb_type: RebuildBrepType) {
        for l in &mut self.loops {
            l.base_rb_type = rb_type;
        }
    }

    /// `SetBaseRBType(SmTArray<SmRebuildBrepType>)`: one type per loop.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` without one type per loop.
    pub fn set_base_rb_types(&mut self, rb_types: &[RebuildBrepType]) -> Result<()> {
        if rb_types.len() != self.loops.len() {
            return Err(SolidError::invalid_input(
                OP,
                "Need a 1-1 correspondance for FeatureLoops and sRBTypes",
            ));
        }
        for (l, &t) in self.loops.iter_mut().zip(rb_types) {
            l.base_rb_type = t;
        }
        Ok(())
    }

    /// `SetFeatureRBType(SmRebuildBrepType)`: every loop's feature rebuild type.
    pub fn set_feature_rb_type(&mut self, rb_type: RebuildBrepType) {
        for l in &mut self.loops {
            l.feat_rb_type = rb_type;
        }
    }

    /// `SetFeatureRBType(SmTArray<SmRebuildBrepType>)`: one type per loop.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` without one type per loop.
    pub fn set_feature_rb_types(&mut self, rb_types: &[RebuildBrepType]) -> Result<()> {
        if rb_types.len() != self.loops.len() {
            return Err(SolidError::invalid_input(
                OP,
                "Need a 1-1 correspondance for FeatureLoops and sRBTypes",
            ));
        }
        for (l, &t) in self.loops.iter_mut().zip(rb_types) {
            l.feat_rb_type = t;
        }
        Ok(())
    }
}

/// A status upstream ignores, but an unported callee still surfaces.
pub fn keep_unported(r: Result<()>) -> Result<()> {
    match r {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        _ => Ok(()),
    }
}

/// A projection refusal can leave the Boolean operands partly edited.
/// Propagate it so the caller can discard the affected reconstruction.
pub fn check_patch_status(status: Result<()>) -> Result<()> {
    match status {
        Err(e) if refused_projection(&e) => Err(e),
        other => keep_unported(other),
    }
}

/// Not upstream (WR-656): a feature [`FeatureExecutive::do_defeature`] kept on the base
/// because its base patch could not be built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KeptFeature {
    /// Its index in the executive's features when the call began.
    pub feature: usize,
    /// The base loop edge of the hole it would have left open.
    pub open_loop: Option<EdgeId>,
    /// Not upstream (#3218): why that loop's base patch was not built, when its
    /// construction said ([`DefeatureFailure`]).
    pub limit: Option<DefeatureFailure>,
}

/// Not upstream (WR-656): the first loop whose base patch is not used (else the first
/// loop), the place of the hole a refused feature would leave open.
pub fn open_loop(feature: &Feature) -> Option<&FeatureLoop> {
    feature
        .loops
        .iter()
        .find(|l| !l.use_b_patch)
        .or_else(|| feature.loops.first())
}

/// Not upstream (WR-656): [`open_loop`]'s first base edge.
pub fn open_loop_edge(feature: &Feature) -> Option<EdgeId> {
    open_loop(feature)?.base_edges.first().copied()
}

/// Whether `error` is the open-base refusal (not upstream, WR-656) of
/// [`FeatureExecutive::do_defeature`]: the kept feature's limit when its construction said
/// (#3218), else `SM_ERR`, at its open loop edge.
pub fn is_open_base_refusal(error: &SolidError) -> bool {
    match error {
        // the status, not the variant: a typed failure that replaced the `Upstream` (#13790)
        e if e.upstream_status() == Some(SM_ERR)
            && e.operation() == OP
            && matches!(e.entity(), Some(EntityRef::Edge(_))) =>
        {
            true
        }
        SolidError::Failed(f) => {
            f.operation == OP
                && matches!(f.reason, Reason::Defeature(_))
                && matches!(f.entity, Some(EntityRef::Edge(_)))
        }
        _ => false,
    }
}

/// Not upstream (WR-656): the open-base refusal when no construction named a limit, at `at`,
/// keeping `cause`, the error a base patch's construction failed with.
pub fn kept_feature_refusal(at: Option<EntityRef>, cause: Option<SolidError>) -> SolidError {
    let mut f = Failure::new(OP, BlendFailure::KeptFeatureLeavesBaseOpen);
    if let Some(at) = at {
        f = f.at(at);
    }
    match cause {
        Some(c) => f.caused_by(c).into_error(),
        None => f.into_error(),
    }
}

/// Not upstream (#3218): the limit a patch's construction refused with, when `error` is one
/// ([`DefeatureFailure`]).
pub fn limit_of(error: &SolidError) -> Option<DefeatureFailure> {
    match error {
        SolidError::Failed(f) => match f.reason {
            Reason::Defeature(d) => Some(d),
            _ => None,
        },
        _ => None,
    }
}

/// Not upstream (#3218): a patch construction's refusal for `limit`, keeping `cause`.
pub fn limit_error(limit: DefeatureFailure, cause: Option<SolidError>) -> SolidError {
    let f = Failure::new(OP, Reason::Defeature(limit));
    match cause {
        Some(c) => f.caused_by(c).into_error(),
        None => f.into_error(),
    }
}

// ---- SmFeature -----------------------------------------------------------------------

/// `SmFeature::CollectFaces`: marks the loop edges, collects the faces connected to
/// `face` across unmarked edges, and checks that every loop edge has exactly two faces,
/// one of them in the feature.
pub fn collect_faces(
    k: &Kernel,
    base: &Brep,
    marks: &mut Marks,
    mark: MarkType,
    feature: &mut Feature,
    face: FaceId,
) -> Result<()> {
    // Mark the loop edges
    for l in &feature.loops {
        for &e in &l.base_edges {
            marks.mark(k, Entity::Edge(e), mark);
        }
    }
    // Collect all of the faces that make up the feature
    let mut faces = Vec::new();
    traverser::collect_faces(k, base, marks, Some(face), mark, &mut faces, None, None)?;
    feature.faces = faces;

    // Check that the loops provided bisect the BRep.
    for l in &feature.loops {
        for &e in &l.base_edges {
            let edge_faces = edge::faces(base, e, None)?;
            let [f0, f1] = edge_faces.as_slice() else {
                return Err(input_error(
                    BlendFailure::LoopDoesNotSplitBody { edge: e },
                    SM_ERR_ASSERT_FAILURE,
                ));
            };
            let m0 = marks.is_marked(k, Entity::Face(*f0), mark);
            let m1 = marks.is_marked(k, Entity::Face(*f1), mark);
            let is_bisection = (m0 && !m1) || (!m0 && m1);
            if !is_bisection {
                return Err(input_error(
                    BlendFailure::LoopDoesNotSplitBody { edge: e },
                    SM_ERR_ASSERT_FAILURE,
                ));
            }
        }
    }
    feature.defeature_ready = true;
    Ok(())
}

/// `SmFeature::CollectFeatureLoopEdges`: for each base loop edge, the first unused
/// feature B-rep edge whose curve equals its curve.
fn collect_feature_loop_edges(k: &Kernel, base: &Brep, feature: &mut Feature) -> Result<()> {
    let fbrep = feature
        .fbrep
        .as_ref()
        .ok_or_else(|| defect(FEATURE_BREP_GONE))?;
    let mut feature_edges = bp1::edges(fbrep, None)?;
    for l in &mut feature.loops {
        for &be in &l.base_edges {
            let base_curve = base.edge(be)?.curve.as_ref();
            let mut found = None;
            for (kk, &fe) in feature_edges.iter().enumerate() {
                let feat_curve = fbrep.edge(fe)?.curve.as_ref();
                // *pBaseCurve == *pFeatCurve (upstream dereferences both)
                let (Some(bc), Some(fc)) = (base_curve, feat_curve) else {
                    let edge = if base_curve.is_none() { be } else { fe };
                    return Err(input_error(
                        BlendFailure::BodyEdgeWithoutCurve { edge },
                        SM_ERR_NULL_POINTER,
                    ));
                };
                if bc.approx_eq(k, fc)? {
                    found = Some(kk);
                    break;
                }
            }
            if let Some(kk) = found {
                l.feat_edges.push(feature_edges.remove(kk));
            }
        }
        if l.feat_edges.len() != l.base_edges.len() {
            return Err(Failure::new(
                OP,
                BlendFailure::Defect {
                    why: LOOP_EDGE_NOT_COPIED,
                },
            )
            .with_status(SM_ERR_ASSERT_FAILURE)
            .into_error());
        }
    }
    Ok(())
}

/// `SmFeature::PartitionFeature`: copies the feature's faces into a new feature B-rep,
/// finds its loop edges there and removes the faces from the base.
pub fn partition_feature(k: &mut Kernel, base: &mut Brep, feature: &mut Feature) -> Result<()> {
    // No work, already partitioned
    if feature.is_partitioned {
        return Ok(());
    }
    // "Cannot partition Feature from Base": a caller may clear `defeature_ready` through
    // `features_mut`; the feature stays unpartitioned, and the caller reads `is_partitioned`
    // and passes on only unported or cancelled errors, so this is control flow
    if !feature.defeature_ready {
        return Ok(());
    }
    let fbrep = feature.fbrep.insert(new_brep(k)?);
    let save_base = base.editing_enabled();
    let save_feat = fbrep.editing_enabled();
    base.set_editing_enabled(true);
    fbrep.set_editing_enabled(true);
    let r = (|| -> Result<()> {
        // Copy faces from BaseBrep to FeatureBrep
        let fbrep = feature
            .fbrep
            .as_mut()
            .ok_or_else(|| defect(FEATURE_BREP_GONE))?;
        let (_, copied) = copy_faces_carrying(k, base, &feature.faces, fbrep, true)?;
        if !copied {
            return Err(defect(
                "copying the feature's faces into the new feature B-rep left some out, though \
                 they are faces of the base the copy reads and the merge keeps them together",
            ));
        }
        // Collect the loop edges on the Feature Brep
        keep_unported(collect_feature_loop_edges(k, base, feature))?;
        // Remove the faces from BaseBrep
        remove_faces(k, base, &feature.faces)?;
        Ok(())
    })();
    base.set_editing_enabled(save_base);
    if let Some(fb) = feature.fbrep.as_mut() {
        fb.set_editing_enabled(save_feat);
    }
    r?;
    // Update rFeature Faces
    let fbrep = feature
        .fbrep
        .as_ref()
        .ok_or_else(|| defect(FEATURE_BREP_GONE))?;
    feature.faces = bp1::faces(fbrep, None)?;
    feature.is_partitioned = true;
    feature.can_restore = true;
    Ok(())
}

/// Which of the base and feature B-reps a call works on.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Base,
    Feature,
}

/// The B-rep of `side`.
pub fn side_brep<'b>(base: &'b Brep, feature: &'b Feature, side: Side) -> Result<&'b Brep> {
    match side {
        Side::Base => Ok(base),
        Side::Feature => feature
            .fbrep
            .as_ref()
            .ok_or_else(|| broken_link(FEATURE_BREP_GONE)),
    }
}

/// The B-rep of `side`, mutably.
pub fn side_brep_mut<'b>(
    base: &'b mut Brep,
    feature: &'b mut Feature,
    side: Side,
) -> Result<&'b mut Brep> {
    match side {
        Side::Base => Ok(base),
        Side::Feature => feature
            .fbrep
            .as_mut()
            .ok_or_else(|| broken_link(FEATURE_BREP_GONE)),
    }
}

/// Not upstream (#15718): a patch that does not enclose its loop after the faces along it
/// were extended by `d`, no farther than the identity radius at the loop's vertices (the
/// largest, over the vertices of the loop `edges` in `src`, of the vertex's zone tolerance
/// summed with the patch's, `patch_zone`), is refused as
/// [`DefeatureFailure::ExtensionWithinTolerance`] naming that radius, keeping `error` as the
/// cause. Within it, a vertex of the extended boundary and the loop's vertex are one point,
/// so the extension cannot be resolved. The vertex check when merging
/// the extended faces can detect it before the patch reaches validation.
/// Any other error is returned as it is.
///
/// # Errors
///
/// Those of the topology reads.
pub fn extension_within_tolerance(
    k: &Kernel,
    src: &Brep,
    edges: &[EdgeId],
    patch_zone: f64,
    merging_extension: Option<f64>,
    error: SolidError,
) -> Result<SolidError> {
    let d = if let Some(distance) = merging_extension {
        // An unknown gap uses a nonfinite required tolerance. It
        // does not show that the short extension caused the refusal.
        let Some(BooleanFailure::MergedVertexReaches { needed, .. }) = error.boolean_failure()
        else {
            return Ok(error);
        };
        if !needed.is_finite() {
            return Ok(error);
        }
        distance
    } else if let Some(DefeatureFailure::NotEnclosed {
        extended_by: Some(d),
    }) = limit_of(&error)
    {
        d
    } else {
        return Ok(error);
    };
    let mut widest: Option<f64> = None;
    for &e in edges {
        for v in edge::vertices(src, e, None)?.into_iter().flatten() {
            let zone = tol::zone_tol3d(k, src.vertex(v)?.tolerance);
            widest = Some(widest.map_or(zone, |w| w.max(zone)));
        }
    }
    let Some(widest) = widest else {
        return Ok(error);
    };
    let identity_radius = tol::xsect_tol_3d_from_zones(k, widest, patch_zone);
    // (a NaN radius or distance passes no test: the error is kept as it is)
    let within = d <= identity_radius;
    if !within {
        return Ok(error);
    }
    Ok(limit_error(
        DefeatureFailure::ExtensionWithinTolerance {
            extended_by: d,
            identity_radius,
        },
        Some(error),
    ))
}

/// Not upstream (#3218): why a patch with a lamina edge off the loop does not close it. A
/// face carrying such an edge reaches the end of its extension; where one of its edges to
/// another patch face is proved smooth ([`tangent_all_along`] within the kernel's parallel
/// angle, `ang_tol_deg`), the neighbours meet only tangentially there and that is the
/// limit ([`DefeatureFailure::TangentNeighbours`]); otherwise they do not enclose the loop
/// ([`DefeatureFailure::NotEnclosed`]). An edge the test cannot decide is not proved
/// smooth.
fn open_piece_limit(
    k: &mut Kernel,
    patch: &mut Brep,
    loop_curves: &[LoopCurve],
    tol: f64,
    extended_by: Option<f64>,
) -> Result<DefeatureFailure> {
    use crate::query::tangent_edge::{tangent_all_along, Tangency};
    let within_deg = k.tolerances.ang_tol_deg;
    let within = within_deg * crate::math::PI / 180.0;
    for pf in bp1::faces(patch, None)? {
        let edges = face_edges(patch, pf, false)?;
        let mut open = false;
        for &e in &edges {
            if crate::topology::edgeuse::p1::edge_is_lamina(patch, e)?
                && !on_loop_curve(k, patch, e, loop_curves, tol)?
            {
                open = true;
                break;
            }
        }
        if !open {
            continue;
        }
        for &e in &edges {
            if crate::topology::edgeuse::p1::edge_is_lamina(patch, e)?
                || on_loop_curve(k, patch, e, loop_curves, tol)?
            {
                continue;
            }
            match tangent_all_along(k, patch, e, within) {
                Ok(Some(Tangency::Tangent)) => {
                    return Ok(DefeatureFailure::TangentNeighbours { within_deg });
                }
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                _ => {}
            }
        }
    }
    Ok(DefeatureFailure::NotEnclosed { extended_by })
}

/// `SmFeature::ApplyPatches`: copies the faces of every usable patch into the base
/// (when rebuilt and not yet applied) and stitches it, then likewise for the feature
/// B-rep.
pub fn apply_patches(
    k: &mut Kernel,
    base: &mut Brep,
    feature: &mut Feature,
    patches: &mut [Option<Brep>],
    material_faces: &[FaceId],
) -> Result<()> {
    if feature.base_rebuilt && !feature.base_was_applied {
        let before = if feature.trimmed_crossing_base_patches && !material_faces.is_empty() {
            Some(base.snapshot()?)
        } else {
            None
        };
        let mut rim_supports = Vec::new();
        if feature.trimmed_crossing_base_patches {
            for l in &feature.loops {
                for &e in &l.base_edges {
                    rim_supports.extend(edge::faces(base, e, None)?);
                }
            }
        }
        let mut patch_faces = Vec::new();
        for l in &feature.loops {
            let Some(pid) = l.base_patch else {
                continue;
            };
            if !l.use_b_patch {
                continue;
            }
            let patch = patches
                .get_mut(pid.0)
                .and_then(Option::as_mut)
                .ok_or_else(|| defect(PATCH_GONE))?;
            patch_faces.extend(apply_patch_faces(
                k,
                patch,
                base,
                feature.trimmed_crossing_base_patches,
            )?);
        }
        let stitched = stitch_and_orient(k, base);
        if feature.trimmed_crossing_base_patches {
            stitched?;
            remove_patch_rims(k, base, &rim_supports, &patch_faces)?;
            if let Some(before) = before {
                for &face in material_faces {
                    if !bounds_material(base, face)? {
                        base.restore(before);
                        feature.base_rebuilt = false;
                        feature.trimmed_crossing_base_patches = false;
                        let first = feature
                            .loops
                            .first_mut()
                            .ok_or_else(|| defect(NO_FIRST_LOOP))?;
                        first.limit = Some(DefeatureFailure::PatchEnclosesFace { face });
                        return Ok(());
                    }
                }
            }
        } else {
            ignore_status(stitched)?;
        }
        feature.can_restore = false;
        feature.base_was_applied = true;
    }

    if feature.feat_rebuilt && !feature.feat_was_applied {
        let fbrep = feature
            .fbrep
            .as_mut()
            .ok_or_else(|| broken_link(FEATURE_BREP_GONE))?;
        for l in &feature.loops {
            let Some(pid) = l.feat_patch else {
                continue;
            };
            if !l.use_f_patch {
                continue;
            }
            let patch = patches
                .get_mut(pid.0)
                .and_then(Option::as_mut)
                .ok_or_else(|| defect(PATCH_GONE))?;
            apply_patch_faces(k, patch, fbrep, feature.trimmed_crossing_base_patches)?;
        }
        let stitched = stitch_and_orient(k, fbrep);
        if feature.trimmed_crossing_base_patches {
            stitched?;
        } else {
            ignore_status(stitched)?;
        }
        feature.can_restore = false;
        feature.feat_was_applied = true;
    }
    Ok(())
}

pub fn apply_patch_faces(
    k: &mut Kernel,
    patch: &mut Brep,
    target: &mut Brep,
    crossing: bool,
) -> Result<Vec<FaceId>> {
    let faces = bp1::faces(patch, None)?;
    if faces.is_empty() {
        return Ok(Vec::new());
    }
    if !crossing {
        keep_unported(copy_faces_carrying(k, patch, &faces, target, true).map(drop))?;
        return Ok(Vec::new());
    }
    let copies = crate::topology::brep::p7::copy_faces_carrying_checked(
        k,
        patch,
        &faces,
        target,
        |face, cause| limit_error(DefeatureFailure::PatchFaceNotCopied { face }, Some(cause)),
    )?;
    copied_patch_faces(target, &faces, copies)
}

/// The merge may skip a face or split another. Each patch face must be
/// represented and all its pieces must survive.
pub fn copied_patch_faces(
    target: &Brep,
    faces: &[FaceId],
    copies: Vec<(FaceId, FaceId)>,
) -> Result<Vec<FaceId>> {
    let represented: std::collections::HashSet<_> = copies.iter().map(|&(from, _)| from).collect();
    let skipped = faces.iter().copied().find(|f| !represented.contains(f));
    if let Some(face) = skipped.or_else(|| {
        copies
            .iter()
            .find_map(|&(from, made)| target.face(made).is_err().then_some(from))
    }) {
        return Err(limit_error(
            DefeatureFailure::PatchFaceNotCopied { face },
            None,
        ));
    }
    Ok(copies.into_iter().map(|(_, made)| made).collect())
}

/// Stitching can keep either edge of a rim, or split it. Each rim now bounds
/// one of the copied patch faces and its original support. A seam or the shared
/// cut between the two patches has no such pair of incident faces.
///
/// # Errors
/// Propagates errors from inspecting the patch boundary, removing its redundant
/// joins or rebinding the resulting geometry.
pub fn remove_patch_rims(
    k: &mut Kernel,
    base: &mut Brep,
    supports: &[FaceId],
    patch_faces: &[FaceId],
) -> Result<()> {
    let mut rims = Vec::new();
    for &face in patch_faces {
        if base.face(face).is_ok() {
            for e in face_edges(base, face, false)? {
                if edge::faces(base, e, None)?
                    .iter()
                    .any(|f| supports.contains(f))
                {
                    rims.push(e);
                }
            }
        }
    }
    rims.sort_unstable();
    rims.dedup();
    let mut vertices = Vec::new();
    for &e in &rims {
        let (a, z) = edge_vertices(base, e)?;
        vertices.extend([a, z]);
    }
    vertices.sort_unstable();
    vertices.dedup();
    crate::topology::brep::p5::remove_topological_joins(k, base, &rims, &vertices)?;
    base.refresh_cached_topology();
    let naming = base.naming();
    crate::topology::brep::p3::rebind_geometry_owners(
        base,
        crate::topology::loopuse::notify_ref,
        |e| crate::topology::scheme_owner_identity(naming, e),
    )
}

/// `SmFeature::RestoreFeature`: copies the feature B-rep's faces back into the base,
/// stitches it and deletes the feature B-rep; false (upstream `SM_ERR`, which every caller
/// turns into another path) unless restorable.
pub fn restore_feature(k: &mut Kernel, base: &mut Brep, feature: &mut Feature) -> Result<bool> {
    if feature.can_restore {
        let mut fbrep = feature
            .fbrep
            .take()
            .ok_or_else(|| broken_link(FEATURE_BREP_GONE))?;
        let faces = bp1::faces(&fbrep, None)?;
        keep_unported(copy_faces_carrying(k, &mut fbrep, &faces, base, true).map(drop))?;
        ignore_status(stitch_and_orient(k, base))?;
        feature.is_partitioned = false;
        feature.defeature_ready = false;
        feature.can_restore = false;
        feature.base_was_applied = true;
        feature.feat_was_applied = true;
        return Ok(true);
    }
    Ok(false)
}

fn extension_pair(loops: &[FeatureLoop]) -> Option<(&FeatureLoop, &FeatureLoop)> {
    let [a, b] = loops else { return None };
    (a.base_rb_type == RebuildBrepType::ExtendSurface
        && b.base_rb_type == RebuildBrepType::ExtendSurface)
        .then_some((a, b))
}

fn bounds_material(b: &Brep, f: FaceId) -> Result<bool> {
    use crate::mass::integrator::properties::{partition_face, sheet_face};
    Ok(!partition_face(b, f)? && !sheet_face(b, f)?)
}

/// A separate cavity or component can fall wholly on the wrong side of a joint
/// patch without intersecting it. Remember its material boundary before the
/// partition opens the base. The support faces themselves will be extended.
pub fn retained_material_faces(base: &Brep, feature: &Feature) -> Result<Vec<FaceId>> {
    if extension_pair(&feature.loops).is_none() || base.regions().len() <= 2 {
        return Ok(Vec::new());
    }
    let mut feature_and_supports = feature.faces.clone();
    for l in &feature.loops {
        for &e in &l.base_edges {
            feature_and_supports.extend(edge::faces(base, e, None)?);
        }
    }
    let mut retained = Vec::new();
    for face in bp1::faces(base, None)? {
        if !feature_and_supports.contains(&face) && bounds_material(base, face)? {
            retained.push(face);
        }
    }
    Ok(retained)
}

/// Whether distinct loop patches intersect along a curve inside both sheets. The
/// intersector classifies each homogeneous interval on the two trimmed faces. A
/// shared boundary or an isolated touch cannot enclose a piece to be trimmed off.
pub fn closed_patches_cross(
    k: &Kernel,
    loops: &[FeatureLoop],
    patches: &[Option<Brep>],
) -> Result<bool> {
    let Some((left, right)) = extension_pair(loops) else {
        return Ok(false);
    };
    let trial = |l: &FeatureLoop| {
        // The intersector constructs trims and updates tolerances on its operands.
        // An independent patch must keep the original trims it will apply.
        let id = l.base_patch.ok_or_else(|| defect(LOOP_BASE_PATCH_GONE))?;
        patches
            .get(id.0)
            .and_then(Option::as_ref)
            .ok_or_else(|| defect(PATCH_GONE))?
            .clone_for_trial()
    };
    let mut a = trial(left)?;
    let mut b = trial(right)?;
    let zone = tol::brep_zone_tol_3d(k, &a, SmallTopoType::default()).max(tol::brep_zone_tol_3d(
        k,
        &b,
        SmallTopoType::default(),
    ));
    // Bounds are only an early rejection: an unavailable or empty box says
    // nothing about the two sheets. Classify them in that case as well.
    let bounds = |body: &Brep, face| {
        crate::query::face::p1::calculate_bounding_box(k, body, face, false)
            .ok()
            .filter(|extent| !extent.has_negative_volume())
    };
    let other_faces: Vec<_> = bp1::faces(&b, None)?
        .into_iter()
        .map(|g| (g, bounds(&b, g)))
        .collect();
    for f in bp1::faces(&a, None)? {
        let extent = bounds(&a, f);
        for &(g, other) in &other_faces {
            if extent
                .zip(other)
                .is_some_and(|(x, y)| x.are_disjoint(&y, zone))
            {
                continue;
            }
            let intersection = crate::topology::face::p3::face_intersect_breps(
                k,
                FaceBreps::Two(&mut a, &mut b),
                f,
                g,
                tol::approx_tol3d(k, zone),
                20.0,
                &FaceIntersectOptions {
                    want_this_classes: true,
                    want_other_classes: true,
                    ..Default::default()
                },
            )?;
            if intersects_both_interiors(&intersection) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Whether one SSI curve contains an interval in the relative interior of both faces.
fn intersects_both_interiors(intersection: &FaceIntersection) -> bool {
    let first = intersection.this_classes.iter().flatten();
    let second = intersection.other_classes.iter().flatten();
    first.zip(second).any(|(x, y)| {
        x.intervals().iter().any(|u| {
            u.mid.point_class() == PointClassType::Face
                && y.intervals().iter().any(|v| {
                    v.mid.point_class() == PointClassType::Face
                        && u.interval.min().max(v.interval.min())
                            < u.interval.max().min(v.interval.max())
                })
        })
    })
}

/// `SmFeature::JoinPatches`: piecewise-merges the loops' patches (of the base or of the
/// feature) into one, trims it, and when it validates makes it the first loop's patch.
pub fn join_patches(
    k: &mut Kernel,
    base: &mut Brep,
    feature: &mut Feature,
    patches: &mut Vec<Option<Brep>>,
    target: Side,
    crossing: bool,
) -> Result<()> {
    let base_loops = target == Side::Base;
    let mut loop_edges: Vec<EdgeId> = Vec::new();
    let mut faces: Vec<FaceId> = Vec::new();
    let mut patch = new_brep(k)?;

    // A feature join can imprint both operands before it fails. Try it on
    // copies when the base still needs the individual sheets.
    let shared = !base_loops && feature.use_b_patch_for_f;
    for l in &feature.loops {
        let tid = if base_loops {
            l.base_patch
        } else {
            l.feat_patch
        }
        .ok_or_else(|| defect(PATCH_GONE))?;
        let this = if shared {
            copy_patch(k, patches, tid)?
        } else {
            take_patch(patches, tid)?
        };
        let tol = tol::brep_zone_tol_3d(k, &this, SmallTopoType::default());

        // Merge the invalid patches together
        let (merged, this, stat) = piecewise_merge(k, patch, this, tol)?;
        if !shared {
            put_patch(patches, tid, this)?;
        } else if stat.as_ref().is_err_and(refused_projection) {
            // A refused projection calls the shared geometry itself into
            // question, even when the join has not modified the base.
            feature.base_rebuilt = false;
        }
        stat?;
        patch = merged;
        // Save edges
        let edges = if base_loops {
            &l.base_edges
        } else {
            &l.feat_edges
        };
        loop_edges.extend_from_slice(edges);
        for &f in &l.b_source_faces {
            if !faces.contains(&f) {
                faces.push(f);
            }
        }
    }

    let curves = edge_curves(side_brep(base, feature, target)?, &loop_edges)?;
    {
        let tgt = side_brep_mut(base, feature, target)?;
        let trimmed = trim_patches(k, &mut patch, &curves, tgt, &faces);
        if crossing {
            trimmed?;
        } else {
            keep_unported(trimmed)?;
        }
    }

    // Check that the patch successfully fills the void, save if good result
    let stat = {
        let tgt = side_brep_mut(base, feature, target)?;
        validate_patch(k, tgt, &mut patch, &curves, None, crossing)
    };
    keep_unported(stat.clone())?;
    // not upstream (#3218): the joined patch's limit, for the base loops that have none
    if let (true, Err(e)) = (base_loops, &stat) {
        let limit = limit_of(e);
        for l in &mut feature.loops {
            if l.limit.is_none() {
                l.limit = limit;
            }
        }
    }
    if stat.is_ok() {
        // Keep the original open loop until its replacement validates.
        for l in &mut feature.loops {
            if base_loops {
                l.use_b_patch = false;
            } else {
                l.use_f_patch = false;
            }
        }
        let pid = add_patch(patches, patch);
        let first = feature
            .loops
            .first_mut()
            .ok_or_else(|| defect(NO_FIRST_LOOP))?;
        // the replaced patch is deleted (a shared one stays with its other user here)
        if base_loops {
            first.base_patch = Some(pid);
            feature.base_rebuilt = true;
            first.use_b_patch = true;
        } else {
            first.feat_patch = Some(pid);
            feature.feat_rebuilt = true;
            first.use_f_patch = true;
        }
        feature.joined_patches = true;
    }
    stat
}

// ---- SmFeatureExecutive helpers -------------------------------------------------------

/// A loop edge's curve and interval (what `ValidatePatch` and `sm_TrimPatches` read).
pub type LoopCurve = (Curve, Extent1d);

pub fn edge_curves(b: &Brep, edges: &[EdgeId]) -> Result<Vec<LoopCurve>> {
    let mut out = Vec::new();
    for &e in edges {
        let r = b.edge(e)?;
        let c = r.curve.clone().ok_or_else(|| {
            input_error(
                BlendFailure::BodyEdgeWithoutCurve { edge: e },
                SM_ERR_NULL_POINTER,
            )
        })?;
        out.push((c, r.interval));
    }
    Ok(out)
}

/// Whether the mid point of `e`'s curve lies on one of the loop curves
/// (`DropPoint(.., SM_SO_INTERSECT)` within `tol`).
pub fn on_loop_curve(k: &Kernel, b: &Brep, e: EdgeId, curves: &[LoopCurve], tol: f64) -> Result<bool> {
    let r = b.edge(e)?;
    let curve = r.curve.as_ref().ok_or_else(|| {
        broken_link(
            "a lamina edge of the patch has no curve, though the patch's edges are cut \
                 along surfaces and copied from edges that have curves",
        )
    })?;
    on_loop_point(k, curve.evaluate_point(k, r.interval.mid())?, curves, tol)
}

/// Whether `point` lies on one of the original rim's trimmed edge curves.
fn on_loop_point(k: &Kernel, point: Point3, curves: &[LoopCurve], tol: f64) -> Result<bool> {
    for (orig, ivl) in curves {
        let drop = orig.drop_point(k, ivl, point, None, tol, None, SolverOperation::Intersect)?;
        if drop.success {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `SmFeatureExecutive::ValidatePatch`: the patch has faces, its only lamina edges lie
/// on the loop curves, and no face intersection with the target lies inside a target
/// face.
pub fn validate_patch(
    k: &mut Kernel,
    target: &mut Brep,
    patch: &mut Brep,
    loop_curves: &[LoopCurve],
    extended_by: Option<f64>,
    crossing: bool,
) -> Result<()> {
    let patch_faces = bp1::faces(patch, None)?;
    let tol = tol::brep_zone_tol_3d(k, target, SmallTopoType::default());

    // Quality test 0: Existence check
    let mut good_patch = !patch_faces.is_empty();
    if !good_patch {
        // not upstream (#3218): nothing of the faces along the loop, extended, is left on it
        return Err(limit_error(
            DefeatureFailure::NotEnclosed { extended_by },
            None,
        ));
    }

    // Quality test 1: Check that each face is only lamina along rLoopEdges
    for &pf in &patch_faces {
        if !good_patch {
            break;
        }
        for e in face_edges(patch, pf, false)? {
            if crate::topology::edgeuse::p1::edge_is_lamina(patch, e)?
                && !on_loop_curve(k, patch, e, loop_curves, tol)?
            {
                good_patch = false;
                break;
            }
        }
    }
    if !good_patch {
        // not upstream (#3218): a piece on the loop runs on to the end of its extension;
        // what bounds it, or does not, is the limit
        let limit = open_piece_limit(k, patch, loop_curves, tol, extended_by)?;
        return Err(limit_error(limit, None));
    }

    // Get bounding boxes of Faces in sFaces
    let faces = bp1::faces(target, None)?;
    let mut boxes = Vec::new();
    for &f in &faces {
        boxes.push(face_box(k, target, f));
    }

    // Quality test 2: Check that the patch isn't intersecting pBrep internally
    for &pf in &patch_faces {
        let patch_box = face_box(k, patch, pf);
        for (jj, &f) in faces.iter().enumerate() {
            // Quick check via bounding boxes
            let face_bbox = boxes.get(jj).copied().unwrap_or_else(Extent3d::new);
            let usable = !patch_box.has_negative_volume() && !face_bbox.has_negative_volume();
            if (!crossing || usable)
                && patch_box.are_disjoint(&face_bbox, if crossing { tol } else { 0.0 })
            {
                continue;
            }
            // intersect the faces (Method shouldn't force ApproxTol3d)
            let options = FaceIntersectOptions {
                want_points: crossing,
                want_this_classes: true,
                want_other_classes: crossing,
                want_cc_curves: true,
                ..FaceIntersectOptions::default()
            };
            let approx = tol::approx_tol3d(k, tol);
            let out = crate::topology::face::p3::face_intersect_breps(
                k,
                FaceBreps::Two(patch, target),
                pf,
                f,
                approx,
                20.0,
                &options,
            )?;
            if crossing && patch_meets_face(k, &out, loop_curves, tol)? {
                return Err(limit_error(
                    DefeatureFailure::PatchIntersectsFace { face: f },
                    None,
                ));
            }
            let cc_curves = out.cc_curves_3d.unwrap_or_default();
            let uv1 = out.cc_this_uv_curves.unwrap_or_default();
            let geometry = IntersectObjects {
                b: patch,
                other: target,
                side: false,
                curves_3d: &cc_curves,
                uv1: &uv1,
                uv2: &[],
            };
            // Check the midpoint of each curve classification
            for cc in out.this_classes.unwrap_or_default() {
                let curve = cc_curve(&geometry, &cc)?;
                let param = curve.natural_interval().mid();
                // FindPointClass (status ignored)
                match cc.find_point_class(k, &geometry, param, tol) {
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    _ => {}
                }
                // If the curve is internal to the face, then the new face is a bad result:
                // AERN_MSG(sPtClass.GetClassType() != SM_PC_FACE, ..). GetClassType() is the
                // static SM_COMMON class id (SmPointClassification_TYPE), not the point
                // class, so the test never fails upstream (WR record in the module docs).
            }
        }
    }
    Ok(())
}

/// Whether the new patch meets a retained face away from its original rim.
fn patch_meets_face(
    k: &Kernel,
    intersection: &FaceIntersection,
    rim: &[LoopCurve],
    tol: f64,
) -> Result<bool> {
    if intersects_both_interiors(intersection) {
        return Ok(true);
    }
    // FaceIntersect classified these points on both trimmed faces, including
    // poles and seam vertices. A new point contact would pinch the solid.
    for &point in intersection.points_3d.as_deref().unwrap_or_default() {
        if !on_loop_point(k, point, rim, tol)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `SmFeatureExecutive::PlanarCapRebuild`: a planar face for each chain of the loop
/// curves.
pub fn planar_cap_rebuild(k: &mut Kernel, patch: &mut Brep, loop_curves: &[LoopCurve]) -> Result<()> {
    let tol = patch.tolerance();
    crate::topology::brep::p2::set_tolerance(k, patch, tol, true, true)?;

    // Get copy of curves for new planar face from loop edges
    let curves: Vec<Option<Curve>> = loop_curves.iter().map(|(c, _)| Some(c.clone())).collect();
    let chained = crate::curve::curve::p4::fix_chain_curves_list(k, curves, tol, false)?;
    let n_chains = chained.chain_starts.len();
    for ii in 0..n_chains {
        let start = *chained
            .chain_starts
            .get(ii)
            .ok_or_else(|| defect(CURVE_CHAIN_PAST_CURVES))?;
        let end = if ii + 1 < n_chains {
            *chained
                .chain_starts
                .get(ii + 1)
                .ok_or_else(|| defect(CURVE_CHAIN_PAST_CURVES))?
        } else {
            chained.curves.len()
        };
        // do { .. } while (sIndexStart < sIndexEnd): at least one curve
        let end = end.max(start + 1);
        let lp = chained
            .curves
            .get(start..end)
            .ok_or_else(|| defect(CURVE_CHAIN_PAST_CURVES))?;
        // Create planar face (SER_MSG(.., "Couldn't make a planar cap. Loop edges
        // non-planar?"): the caller keeps its error as the cause of the loop's limit)
        planar_face(k, patch, lp, tol)?;
    }
    Ok(())
}

/// Two unit directions square to each other in `cap`'s plane.
fn cap_axes(cap: &EndCap) -> Result<(Vec3, Vec3)> {
    let n = cap.normal.unitize()?;
    // across from the axis the normal is least along
    let least = if n.x.abs() <= n.y.abs() && n.x.abs() <= n.z.abs() {
        Vec3::X
    } else if n.y.abs() <= n.z.abs() {
        Vec3::Y
    } else {
        Vec3::Z
    };
    let u = n.cross(least).unitize()?;
    Ok((u, n.cross(u)))
}

/// The whole circle of `cap`'s round section.
pub fn cap_section(k: &Kernel, cap: &EndCap) -> Result<Curve> {
    let (u, v) = cap_axes(cap)?;
    let circle = crate::curve::ellipse::Ellipse::new_circle(
        k,
        cap.origin,
        u,
        v,
        // the ellipse's domain is in degrees
        Extent1d::from_min_max(0.0, 360.0),
        cap.radius,
        &crate::curve::ellipse::EllipseOptions::default(),
    )?;
    Ok(Curve::from(circle))
}

/// The four sides of the square `reach` either way of `cap`'s origin in its plane.
pub fn cap_square(cap: &EndCap, reach: f64) -> Result<Vec<Curve>> {
    let (u, v) = cap_axes(cap)?;
    let corner = |a: f64, b: f64| cap.origin + u * (a * reach) + v * (b * reach);
    let corners = [
        corner(-1.0, -1.0),
        corner(1.0, -1.0),
        corner(1.0, 1.0),
        corner(-1.0, 1.0),
    ];
    Ok(corners
        .iter()
        .zip(corners.iter().cycle().skip(1))
        .map(|(&a, &b)| Curve::from(crate::curve::line::Line::from_points(a, b, 3)))
        .collect())
}

/// The requested extension, or twice the loop's box size for the automatic distance.
pub fn extension_distance(k: &Kernel, source: &Brep, loop_edges: &[EdgeId], requested: f64) -> f64 {
    if requested < 0.0 {
        let mut bounds = Extent3d::new();
        for &e in loop_edges {
            bounds = edge_box(k, source, e).union(&bounds);
        }
        2.0 * bounds.max_length()
    } else {
        requested
    }
}

/// `sm_TrimPatches`: removes the patch faces that use no loop curve and those whose
/// interior point lies in one of `faces` of `source` (or that contain one of theirs).
pub fn trim_patches(
    k: &mut Kernel,
    patch: &mut Brep,
    loop_curves: &[LoopCurve],
    source: &mut Brep,
    faces: &[FaceId],
) -> Result<()> {
    let tol = tol::brep_zone_tol_3d(k, patch, SmallTopoType::default());
    let patch_faces = bp1::faces(patch, None)?;
    let mut to_delete = Vec::new();
    let save = patch.editing_enabled();
    patch.set_editing_enabled(true);
    let r = (|| -> Result<()> {
        for &pf in &patch_faces {
            let mut delete_face = true;
            // Delete faces unless they share an edge with rLoopEdges
            for e in face_edges(patch, pf, false)? {
                if !delete_face {
                    break;
                }
                if on_loop_curve(k, patch, e, loop_curves, tol)? {
                    delete_face = false;
                }
            }
            if delete_face {
                to_delete.push(pf);
                continue;
            }

            // Get one point in this patch face
            let (puv, ppt) = match crate::topology::face::p2::points_in_face(k, patch, pf, 1) {
                Ok(p) => {
                    if let (Some(&uv), Some(&pt)) = (p.uv.first(), p.pv.first()) {
                        (uv, pt)
                    } else {
                        to_delete.push(pf);
                        continue;
                    }
                }
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => {
                    to_delete.push(pf);
                    continue;
                }
            };

            // Compare with every face that should be done already
            for &this_face in faces {
                // Classify point from patch against face in pBrep
                if point_in_face(k, source, this_face, ppt, tol, puv)? {
                    delete_face = true;
                    break;
                }
                // Get a point in the face in pBrep
                let (tuv, tpt) =
                    match crate::topology::face::p2::points_in_face(k, source, this_face, 1) {
                        Ok(p) => match (p.uv.first(), p.pv.first()) {
                            (Some(&uv), Some(&pt)) => (uv, pt),
                            _ => continue,
                        },
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => continue,
                    };
                if point_in_face(k, patch, pf, tpt, tol, tuv)? {
                    delete_face = true;
                    break;
                }
            }
            if delete_face {
                to_delete.push(pf);
            }
        }
        // Remove the faces
        ignore_status(remove_faces(k, patch, &to_delete))?;
        Ok(())
    })();
    patch.set_editing_enabled(save);
    r
}

/// `Point3DClassify(pt, tol, FALSE, pc, &uv)` gives `SM_PC_FACE` (its status ignored).
pub fn point_in_face(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    pt: Point3,
    tol: f64,
    uv: crate::geom::vector2d::Point2,
) -> Result<bool> {
    let mut pc = PointClassification::new(tol);
    let opts = crate::query::face::p1::Point3dClassifyOptions {
        guess_uv: Some(uv),
        ..Default::default()
    };
    ignore_status(crate::query::face::p1::point_3d_classify(
        k, b, f, pt, tol, false, &mut pc, opts,
    ))?;
    Ok(pc.point_class() == PointClassType::Face)
}

// ---- co-ported helpers -----------------------------------------------------------------

/// `SmTopologyTraverser::FixEdgeChainList` (CO-PORTED): orders `edges` into chains of
/// edges sharing vertices; `chain_start` gets the index of each chain's first edge.
///
/// # Errors
///
/// `SM_ERR` when edges of the list cross at a vertex (a figure 8); dangling ids.
pub fn fix_edge_chain_list(
    b: &Brep,
    edges: &mut Vec<EdgeId>,
    chain_start: &mut Vec<usize>,
) -> Result<()> {
    // No work
    let Some(&first) = edges.first() else {
        chain_start.clear();
        return Ok(());
    };
    // SER_MSG(SM_ERR, "Edge chains cannot intersect (e.g., no figure-8 allowed)")
    let figure8 = |vertex| SolidError::blend(OP, BlendFailure::LoopEdgesBranch { vertex });
    let common = |unused: &UnusedEdges, local: &[EdgeId]| -> Vec<EdgeId> {
        local
            .iter()
            .copied()
            .filter(|&e| unused.contains(e))
            .collect()
    };

    let mut chain_start_count = 0usize;
    let mut unused = UnusedEdges::new(edges.clone());
    let mut e = first; // Arbitrary starting edge
    let (start_vertex, mut v) = edge_vertices(b, e)?;

    // Reset input
    edges.clear();
    chain_start.clear();
    chain_start.push(0);

    // Check the StartVertex for too many chain Edges
    let local = vertex::edges(b, start_vertex, None)?;
    if common(&unused, &local).len() > 2 {
        return Err(figure8(start_vertex));
    }

    // Work through edges until none are left
    while !unused.is_empty() {
        chain_start_count += 1;

        // Get edges connected to this vertex
        let mut local = vertex::edges(b, v, None)?;
        // FindElement leaves the index 0 when the edge is not there
        let id = local.iter().position(|&x| x == e).unwrap_or(0);
        if id < local.len() {
            local.remove(id);
        }

        // Find Edges to be chained that connect to pVertex
        let connected = common(&unused, &local);
        if connected.len() > 1 {
            return Err(figure8(v));
        }

        // Remove Edge from list sUnusedEdges
        unused.take(e);

        // Add to output
        edges.push(e);

        // Update edge and vertex for the next iteration
        if let [next] = connected.as_slice() {
            e = *next;
            v = edge::other_vertex(b, e, Some(v))?.ok_or_else(|| {
                input_error(
                    BlendFailure::EdgeWithoutVertices { edge: e },
                    SM_ERR_NULL_POINTER,
                )
            })?;
            continue;
        }

        // Start a new chain if needed
        if let Some(first) = unused.first() {
            e = first;
            let (sv, nv) = edge_vertices(b, e)?;
            v = nv;
            chain_start.push(chain_start_count);

            // Check the StartVertex for too many chain Edges
            let local = vertex::edges(b, sv, None)?;
            if common(&unused, &local).len() > 2 {
                return Err(figure8(sv));
            }
        }
    }
    Ok(())
}

/// The edges `fix_edge_chain_list` has not chained yet, in their input order. Asking for
/// an edge, taking one and finding the first one left cost a map lookup each, not a walk
/// of the list, so ordering E edges is no longer quadratic in E (#35835). An id given
/// more than once counts once per copy, and taking an id takes its earliest copy left,
/// as removing it from the list did.
pub struct UnusedEdges {
    /// The input edges, in order.
    order: Vec<EdgeId>,
    /// For each input position, how many copies of its edge come before it.
    copy: Vec<usize>,
    /// For each edge, how many of its copies have been taken.
    taken: BTreeMap<EdgeId, usize>,
    /// For each edge, how many of its copies are left.
    left: BTreeMap<EdgeId, usize>,
    /// How many copies are left in all.
    count: usize,
    /// No position before this one is left.
    next: usize,
}

impl UnusedEdges {
    fn new(order: Vec<EdgeId>) -> Self {
        let mut left = BTreeMap::new();
        let copy = order
            .iter()
            .map(|&e| {
                let seen = left.entry(e).or_insert(0usize);
                *seen += 1;
                *seen - 1
            })
            .collect();
        Self {
            count: order.len(),
            order,
            copy,
            taken: BTreeMap::new(),
            left,
            next: 0,
        }
    }

    fn is_empty(&self) -> bool {
        self.count == 0
    }

    fn contains(&self, e: EdgeId) -> bool {
        self.left.get(&e).is_some_and(|&n| n > 0)
    }

    /// The first edge left in input order.
    fn first(&mut self) -> Option<EdgeId> {
        while let (Some(&e), Some(&copy)) = (self.order.get(self.next), self.copy.get(self.next)) {
            if copy >= self.taken.get(&e).copied().unwrap_or(0) {
                return Some(e);
            }
            self.next += 1;
        }
        None
    }

    /// Takes the earliest copy of `e` left. When none is left this takes the first edge
    /// left instead, as `FindElement`'s index 0 did.
    fn take(&mut self, e: EdgeId) {
        let e = if self.contains(e) {
            e
        } else {
            match self.first() {
                Some(first) => first,
                None => return,
            }
        };
        if let Some(n) = self.left.get_mut(&e) {
            *n -= 1;
        }
        *self.taken.entry(e).or_insert(0) += 1;
        self.count -= 1;
    }
}

/// `SmEdge::GetEdgeNumberInBrep` (CO-PORTED): the index of `e` in its B-rep's
/// `GetEdges`, 0 when it is not there.
///
/// # Errors
///
/// Those of the edge list.
pub fn edge_number_in_brep(b: &Brep, e: EdgeId) -> Result<usize> {
    Ok(bp1::edges(b, None)?
        .iter()
        .position(|&x| x == e)
        .unwrap_or(0))
}

/// `SmEdge::GetVertices(pV1, pV2)`.
pub fn edge_vertices(b: &Brep, e: EdgeId) -> Result<(VertexId, VertexId)> {
    match edge::start_end_vertices(b, e)? {
        (Some(a), Some(z)) => Ok((a, z)),
        _ => Err(input_error(
            BlendFailure::EdgeWithoutVertices { edge: e },
            SM_ERR_NULL_POINTER,
        )),
    }
}

// ---- callee wrappers ---------------------------------------------------------------------

/// `new (crContext) SmBrep()`.
pub fn new_brep(k: &mut Kernel) -> Result<Brep> {
    crate::topology::brep::p3::new_brep(k, tol::USE_DEFAULT, tol::USE_DEFAULT)
}

pub fn add_patch(patches: &mut Vec<Option<Brep>>, patch: Brep) -> PatchId {
    patches.push(Some(patch));
    PatchId(patches.len() - 1)
}

pub fn take_patch(patches: &mut [Option<Brep>], id: PatchId) -> Result<Brep> {
    patches
        .get_mut(id.0)
        .and_then(Option::take)
        .ok_or_else(|| broken_link(PATCH_GONE))
}

pub fn put_patch(patches: &mut [Option<Brep>], id: PatchId, patch: Brep) -> Result<()> {
    let slot = patches.get_mut(id.0).ok_or_else(|| defect(PATCH_GONE))?;
    *slot = Some(patch);
    Ok(())
}

/// `new SmBrep(*pPatchToCopy)`: the copy constructor.
pub fn copy_patch(k: &mut Kernel, patches: &mut [Option<Brep>], id: PatchId) -> Result<Brep> {
    let src = take_patch(patches, id)?;
    // SmBrep(crBrepToCopy, NULL, NULL, bCopyAttributes = TRUE, bAddAnalytics = TRUE)
    let mut state = crate::topology::brep::p2::ArenaNotifyState::new(&src);
    let mut env = state.env(None);
    let r = crate::topology::brep::p3::copy_brep(
        k,
        &mut env,
        &src,
        &crate::topology::loopuse::notify_ref,
        None,
        None,
        true,
        true,
    );
    put_patch(patches, id, src)?;
    r
}

/// `SmFace::GetEdges(rEdges, NULL, bTgtLoopsOnly)`.
pub fn face_edges(b: &Brep, f: FaceId, outer_only: bool) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, outer_only, None)
}

/// `SmFace::CalculateBoundingBox` (status ignored: the initialised box).
fn face_box(k: &Kernel, b: &Brep, f: FaceId) -> Extent3d {
    crate::query::face::p1::calculate_bounding_box(k, b, f, false)
        .unwrap_or_else(|_| Extent3d::new())
}

/// `SmEdge::CalculateBoundingBox(&box)` (status ignored: the initialised box).
pub fn edge_box(k: &Kernel, b: &Brep, e: EdgeId) -> Extent3d {
    let req = crate::nurbs::b_spline_curve::BoundingBoxRequest {
        normal: true,
        ..Default::default()
    };
    crate::query::edge::calculate_bounding_box(k, b, e, req, false)
        .ok()
        .and_then(|bb| bb.normal)
        .unwrap_or_default()
}

/// The curve a face-intersection classification classifies (`GetCurve`).
fn cc_curve<'c>(
    geometry: &'c IntersectObjects<'_>,
    cc: &crate::intersect::curve_class::p1::CurveClassification<
        crate::topology::face::p3::IntersectObject,
    >,
) -> Result<&'c Curve> {
    use crate::intersect::point_class::ClassGeometry;
    let handle = cc.curve().ok_or_else(|| {
        broken_link(
            "a curve classification of the face intersection names no curve, though the \
             intersection classifies each of its curves",
        )
    })?;
    geometry.curve(handle).ok_or_else(|| {
        broken_link(
            "the face intersection's geometry does not hold a curve its classification names, \
             though the classification was made of that geometry's curves",
        )
    })
}

/// `CopyFaces` from one B-rep into another with both B-reps' own attributes
/// ([`crate::topology::brep::p2::CopyNotifyState`]): each attribute goes to the new
/// objects as its behaviour says (`SM_NO_COPY`), as upstream's live on the objects.
pub fn copy_faces_carrying(
    k: &mut Kernel,
    src: &mut Brep,
    faces: &[FaceId],
    dest: &mut Brep,
    use_merge: bool,
) -> Result<(Vec<FaceId>, bool)> {
    use crate::topology::brep::p2::{copy_source_ref, CopyNotifyState};
    // (arena-only notification records for both B-reps' objects, holding both B-reps'
    // attributes: SM_NO_COPY gives each new object its source's, as upstream)
    let mut state = CopyNotifyState::with_attributes_of(src, dest)?;
    let face_ref = |f: FaceId| crate::topology::loopuse::notify_ref(EntityRef::Face(f));
    let r = crate::topology::brep::p7::copy_faces_between_stores(
        k,
        src,
        faces,
        dest,
        use_merge,
        &copy_source_ref,
        &face_ref,
        &mut state.env(None),
    );
    let restored = state.restore_attributes(src, dest);
    let r = r?;
    restored?;
    Ok(r)
}

/// `SmBrep::RemoveFaces`.
pub fn remove_faces(k: &mut Kernel, b: &mut Brep, faces: &[FaceId]) -> Result<()> {
    let editing = b.editing_enabled();
    crate::topology::brep::p5::remove_faces(k, b, editing, faces)
}

/// `SmBrep::StitchAndOrient()` (defaults).
pub fn stitch_and_orient(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    crate::topology::brep::p5::stitch_and_orient(
        k,
        b,
        &crate::topology::brep::p5::StitchAndOrientOptions::default(),
    )
}

/// `CreatePlanarFaceWith3DCurves(NULL, curves, tol, pNewFace)`.
pub fn planar_face(k: &mut Kernel, b: &mut Brep, curves: &[Curve], tol: f64) -> Result<()> {
    let mut state = crate::topology::brep::p2::ArenaNotifyState::new(b);
    let mut env = state.env(None);
    let mut marks = Marks::default();
    let this_face = |f: FaceId| crate::topology::loopuse::notify_ref(EntityRef::Face(f));
    let mut fenv = crate::topology::brep::p8::FaceBuildEnv {
        env: &mut env,
        marks: &mut marks,
        this_face: &this_face,
    };
    crate::topology::brep::p8::create_planar_face_with_3d_curves(k, b, None, curves, tol, &mut fenv)
        .map(drop)
}

/// `SmMerge(ctx, a, b, tol).PiecewiseMerge(NULL, FALSE, TRUE, ..)`: `a` with `b`'s
/// faces merged in, `b` (imprinted, not deleted) and the merge's status.
pub fn piecewise_merge(k: &mut Kernel, a: Brep, b: Brep, tol: f64) -> Result<(Brep, Brep, Result<()>)> {
    use crate::primitive::primitive_creation::model::PrimitiveModel;
    use crate::sweep::topology_sweep::access::SweepAccess;
    let mut model = PrimitiveModel::new(k, a);
    let other_id = model.add_brep(b)?;
    let merge = model.new_merge(
        PrimitiveModel::MAIN,
        PrimitiveModel::MAIN,
        other_id,
        tol,
        0.0,
    )?;
    let merged = model.piecewise_merge(merge, false, true);
    #[cfg(feature = "test-support")]
    let merged = tests::patch_refusal().map_or(merged, Err);
    model.delete_merge(merge);
    let stat = match merged {
        Ok(id) if id == PrimitiveModel::MAIN => Ok(()),
        Ok(_) => Err(defect(
            "the piecewise merge kept its result in a B-rep other than the one it merges \
             into, though a merge without a result B-rep of its own keeps it there",
        )),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(e) => Err(e),
    };
    let mut other = model.take_brep(other_id)?;
    let mut result = model.into_brep()?;
    result.refresh_cached_topology();
    other.refresh_cached_topology();
    Ok((result, other, stat))
}

/// `SmMerge(ctx, a, b).ManifoldBoolean(SM_BO_EXCLUSIVE_OR, a)`: recover
/// the primary operand only when the status permits it.
pub fn manifold_xor(k: &mut Kernel, a: Brep, b: Brep) -> Result<Brep> {
    let mut driver = crate::boolean::merge::p3::DependencyMerge::carrying_attributes();
    let mut primary = Some(a);
    let mut other = Some(b);
    driver.construct(k, &mut primary, &mut other, 0.0, 0.0, None)?;
    let mut manifold = true;
    let mut lamina_edges = 0;
    let r = driver.manifold_boolean(
        k,
        &mut primary,
        &mut other,
        &mut manifold,
        &mut lamina_edges,
        BooleanOperation::ExclusiveOr,
        None,
    );
    let mut result = xor_body(r, primary)?;
    result.refresh_cached_topology();
    Ok(result)
}

pub fn xor_body(status: Result<Option<Brep>>, primary: Option<Brep>) -> Result<Brep> {
    // Ok(None) stores the result in place. Err leaves no valid result.
    status?.or(primary).ok_or_else(|| broken_link(PRIMARY_GONE))
}
