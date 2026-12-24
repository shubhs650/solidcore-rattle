// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmFace` queries, part 2: classification of a parameter point
//! (`SmFace::PointClassify`) and of a curve (`SmFace::CurveOnClassify`) against the
//! face boundary, the two-face parameter classification of the proto topology
//! (`sm_ClassifyParamOnFaces`), and the point containment of a proto vertex.
//!
//! Upstream: `source/SMLib/src/SmFace.cpp`, `source/SMLib/src/SmProtoTopology.cpp`,
//! `source/SMLib/inc/SmProtoTopology.h`.
//!
//! | Rust                                  | Upstream                                          |
//! |---------------------------------------|---------------------------------------------------|
//! | [`point_classify`], [`point_classify_prepared`], [`PointClassifyOptions`] | `SmFace::PointClassify` |
//! | [`curve_on_classify`], [`CurveOnClassifyObjects`] | `SmFace::CurveOnClassify`             |
//! | [`curve_on_classify_mut`], [`CurveOnClassifyBrep`], [`FaceBrep`] | `SmFace::CurveOnClassify` on the face's own B-rep |
//! | [`classify_param_on_faces`]           | `sm_ClassifyParamOnFaces` (file static)           |
//! | [`proto_vertex_distance_to`]          | `SmProtoVertex::DistanceTo`                       |
//! | [`proto_vertex_capture_distance`]     | `SmProtoVertex::GetCaptureDistance`               |
//! | [`proto_vertex_contains_point`]       | `SmProtoVertex::ContainsPoint`                    |
//! | [`proto_vertex_containment_radius`]   | fork `SmProtoVertex::GetContainmentRadius`        |
//! | [`ProtoTopologyManager::capture_distance`] | `SmProtoTopologyManager::GetCaptureDistance` (already in `topology::proto_topology`) |
//! | [`face_vertices`]                     | `SmFace::GetVertices(SmTArray&, ..)` (CO-PORTED, `topology.face_p4`) |
//! | `ClassObject for EntityRef`           | the `SmObject*` of a classification of B-rep topology |
//! | [`BrepCacheFace`] | `GetFace()` of a face surface's trimmed cache (`SmTrimSrfCache::BuildTree`, `PointClassify`) |
//! | [`face_surface_cache`], [`FaceSurfaceCache`], [`note_face_surface_cache`] | `smsurf_GetSurfaceCache(GetSurface())` through `SmCacheMgrTSrf::CacheMakeOrValidate` |
//! | [`owned_surface_cache`], [`solve_surface_cache_of_face`] | `smsurf_GetSurfaceCache(pSurface)` / `GetTree` of a face-owned surface (a solve's cache) |
//! | [`surface_cache_state_of_face`] | `smsurf_GetSurfaceCache(pSurface)` of a face-owned surface without `GetTree` |
//! | [`face_cache_tree`] | `SmSurfaceCache::GetTree` of a face surface's trimmed cache |
//!
//! Deviations:
//! - **WR-305 (#1057).** `CurveOnClassify` runs the fork's `ClassifyEdgeInterval` on each
//!   interval before `ClassifyFaceInterval` (`CurveClassification::classify_edge_interval`):
//!   a straight interval along a straight edge is certified by its ends, a curved one on
//!   control points over the whole piece (the fork reads its midpoint only). Not upstream
//!   (#18065): a curved interval within a certified distance of the edge that is past the
//!   band but within the tolerance of a vertex of the edge holding one of its ends raises the
//!   edge's tolerance to that distance (cascading to its vertices) and is then classified on
//!   the edge. Every caller of `CurveOnClassify` (booleans, queries, sweep, offset, face
//!   splits) can so raise an edge's tolerance, on the B-rep it classifies on (the private copy
//!   for [`curve_on_classify`]). The raise lands while the intervals are classified in order:
//!   the edge crossings of step 1 were found at the old tolerance (still valid, as the raise
//!   only widens), and later intervals on that edge see the raised one.
//! - **Classification B-rep (temporary).** [`curve_on_classify_mut`] runs on the face's own
//!   B-rep through [`CurveOnClassifyBrep`] and makes upstream's lazy edits (UV trim curves,
//!   gap caches, the trimmed cache's tolerance growth) on it in place, in upstream order.
//!   Callers that still hold only `&Brep` use [`curve_on_classify`] /
//!   `curve_on_classify_cached`, which run the same code on a private copy of the B-rep
//!   (`SnapshotObjects` over `CurveOnClassifyCache`'s snapshot; the healer copies some of
//!   its edits back). That entry goes once its last callers are converted: the stage 3 /
//!   `ClassifyLoops` path, the `intersect::topology_solver` (its face silhouettes'
//!   `CreateCurvesByTrimming`, through `topology::face::p2`'s snapshot entry, and its
//!   range classifications on adapters that lend no live B-rep) and
//!   `blend::fillet_solver` classifications, `sm_CountContainedSamples`'
//!   `CalculateAnInternalPoint` in `query::api_queries`, the `&self`
//!   `ProtoBrep::face_curve_on_classify` (proto-topology's coincident-curve
//!   classifications), `topology::face::p3`'s `FaceBreps::Shared` callers, and the fillet
//!   session classifiers.
//! - **Object model.** The face is a record of a [`Brep`]; the functions take the
//!   B-rep and the face's id. Classification objects are [`EntityRef`]s (the face, edge
//!   or vertex). `SmFace::PointClassify`'s status is the result: `Ok(())` for
//!   `SM_SUCCESS`, a [`QueryFailure`](crate::error::query::QueryFailure) at the face with
//!   status `SM_ERR` when no loop classifies the point
//!   (the classification is still updated, as upstream).
//! - **Unused parameters.** `PointClassify`'s `sSrcZoneTol3d`,
//!   `bDoBoundaryIntersections` and `bUVSpaceOkay` are `NotUsed` upstream; they are
//!   kept in [`PointClassifyOptions`] and ignored. `bUseUVClassification` only chooses
//!   between two identical `SM_ERR` returns.
//! - **Trimmed surface cache.** A face surface keeps its trimmed cache in its cache
//!   slot ([`Surface::take_trim_cache`]; upstream's `SM_OC_TRIMSRF` queue entry), made
//!   by the first [`face_surface_cache`] and reused by later ones as
//!   `CacheMakeOrValidate` reuses it (whether it was built with the face or
//!   standalone, while the owner was cleared). A lookup made while the cache is in use
//!   (taken out of the slot) gets a cache built the same way that is not kept. The
//!   global cache queue's size limit (200 trimmed caches, least recently used out) is
//!   not modelled. `SmCacheMgr::GetObjectCache(SM_OC_TRIMSRF, surface)` of
//!   `PointClassify` is the caller's [`PointClassifyOptions::trim_cache`], else the
//!   surface's kept cache (none while it is in use). The test
//!   `GetSurface()->GetFace() == this` is "the face's surface has a face owner"
//!   (the owner of a face's surface is that face).
//! - **Out-of-bounds evaluation.** `SmTemporaryChangeValue` on the surface's
//!   `GetOutOfBoundsEnabled()` becomes a copy of the surface with out-of-bounds
//!   evaluation enabled (B-spline kinds only), used for the evaluation and the loop
//!   containment tests; the B-rep is not changed.
//! - **Loop containment.** [`crate::query::loop::contains_uv_point`] walks the loop in
//!   the B-rep, which therefore is taken mutably (`SmEdgeuse::GetOrCreateUVTrimCurve`
//!   attaches the UV trim curves the loops lack); [`point_classify`] and
//!   [`classify_param_on_faces`] take `&mut Brep`. The surface it is given is an
//!   owned copy of the face's. Its zone tolerance (`SmTol::GetZoneTol3d(pSurface)`) is
//!   the loop face's tolerance. An edge use without edge or an edge without curve is
//!   [`SolidError::InvalidInput`] (upstream dereferences them).
//!   [`point_classify_prepared`] shares the same walk over read-only topology;
//!   missing UV trims or a required cache-tree build report [`SolidError::Unported`]
//!   only when reached. Evaluation copies retain exact NURBS data and tolerances.
//! - **Inner loops left out (not upstream).** Classifying against every loop, with
//!   `Kernel::memoize_curve_caches`, an inner loop whose walk provably answers neither
//!   inside nor on the loop, cannot fail and cannot edit the B-rep
//!   (`query::loop::WalkExclusion`) is not walked: such an answer never stops
//!   the classification, so its result is the same. A face holding many holes no longer
//!   walks every hole for every point (a plate's holes placed into it one by one).
//! - **Ignored statuses.** `Evaluate1stDerivatives` of the surface and `EvaluatePoint`
//!   of the on-boundary edge curve: on failure the point stays `SmPoint3d()`
//!   ([`Vec3::UNDEF`]); [`SolidError::Unported`] still propagates. The `PointClassify`
//!   statuses `sm_ClassifyParamOnFaces` ignores are ignored the same way.
//!   Part-9 boundary views also ignore ordinary `ComputeUVPoint` failures and keep
//!   the initialized [`Point2::UNDEF`]; unported errors still propagate.
//! - **Null dereferences** upstream (a face, loop, edge use or vertex use without the
//!   object it points to) are [`SolidError::InvalidInput`]; a face without surface is
//!   `NER` ([`SolidError::null_pointer`]).
//! - **`sm_ClassifyParamOnFaces`** takes the faces' tolerances for
//!   `SmTol::GetZoneTol3d_ForXSectResult(pFace1, pFace2)` (`SM_USE_OLDTOL`:
//!   `SmFace::GetTolerance`).
//! - **`SmProtoVertex`** keeps no pointer to its manager; the manager is passed.
//! - **`CurveOnClassify`** stores handles of the caller's choosing in the curve
//!   classification; [`CurveOnClassifyObjects`] makes the face and surface handles and
//!   resolves curve and loop handles, and the caller's [`ClassGeometry`] resolves them
//!   for `ClassifyFaceInterval` (`lFaceIndx` left at its default).
//!   `SmCurveClassification::ReSet` is [`CurveClassification::reset`]; its callees
//!   `IntersectTSBound` / `IntersectEdges` (part 9, wired through borrowed boundary
//!   views) and `SmFace::GetEdges` (`topology.face_p4`) retain their dependency
//!   boundaries. `pbOptModifiedCurve` is the result. `IntersectVertices` and
//!   `ClassifyFaceInterval` call their landed implementations through the caller's
//!   classification handles and [`ClassGeometry`] callbacks.
//! - Boundary views use required handle mappings and the same [`ClassGeometry`]
//!   implementation as part 5. Lazy UV and gap calculations run on a private B-rep
//!   snapshot. Mutable healer callers explicitly retain its vertex/face and edge/face
//!   gap-cache writes, including invalidations before errors; read-only callers discard
//!   them. Geometry, topology and UV trim edits are not copied back.
//! - **Vertex/face gaps.** With `bHasBigGaps`, `IntersectVertices` reads each vertex's
//!   `GetVertexuseOfFace(pFace)->GetVertexFaceGap()` length. [`curve_on_classify`]
//!   computes them from the B-rep (on one private snapshot per call, which keeps the
//!   gap caches across both passes) for the face's vertices before the vertex
//!   intersections, and answers [`ClassGeometry::vertex_face_gap`] for them around the
//!   caller's [`ClassGeometry`]; a gap error therefore surfaces before the earlier
//!   vertices are intersected (upstream: a null dereference or the same unported
//!   callee). A vertex without a face use is unresolved (upstream dereferences null).
//! - **`IntersectTSBound`** fetches the face surface's trimmed cache itself
//!   ([`face_surface_cache`] on the classification snapshot, whose face surfaces share
//!   the B-rep's cache slots: [`Brep::clone_sharing_surface_caches`]); when it is up to
//!   date the cached branch visits only the vertex uses and edge uses of the leaf nodes
//!   the curve's box meets, under a context mark
//!   ([`crate::geom::context::Context::claim_mark`]), and makes a visited edge use's
//!   missing UV trim curve on the snapshot (`GetOrCreateUVTrimCurve`).
//!   `IntersectVertices` / `IntersectEdges` clear the surface's owner while they read
//!   the vertex/face and edge/face gaps, so the gap reads run in an owner-cleared scope
//!   ([`Brep::begin_surface_owner_cleared`]) and a cache they make is standalone.
//! - The UV trim curves `IntersectTSBound`'s `ComputeUVPoint` calls make there (upstream
//!   on the face's own B-rep) stay visible for the rest of the classification through
//!   the private `WithMadeTrimCurves` geometry. The gap caches and these trim curves
//!   share one snapshot per call, as upstream mutates the one B-rep. The healer shares
//!   that snapshot across both seam directions before applying its gap-cache values.
//!   `WithMadeTrimCurves` forwards the topology hooks (`topology_entity`,
//!   `topology_handle(_in)`, `brep_id`, `owner_entity`, the intersector mate) to the
//!   caller's geometry with the face's B-rep resolved in the snapshot, and is the
//!   [`ClassGeometryMut`] of `ClassifyFaceInterval`
//!   ([`CurveClassification::classify_face_interval_mut`]): its face queries edit the
//!   snapshot, so their UV trims and tolerance changes stay for the rest of the
//!   classification (not for the caller's B-rep).
//! - **Vertex index (#431, fork `ef9041d`).** `SmBrep::AssertValid` classifies every
//!   vertex of a face on it, and each `PointClassify` listed the face's vertices
//!   again. `point_classify_indexed` takes a `FaceVertexIndex` built once per face
//!   and tests first the vertices a box search finds near the point (all of them
//!   when none of those is at it).
//! - No recursion.
pub use ::solidcore_geometry::query::face::p2::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::point_set::PointContainment;
use crate::geom::tree::{NodeClass, NodeData};
use crate::intersect::curve_class::p1::{src_zone_tol_3d_of, CurveClassification};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::curve_class::p9::{
    BoundaryEdge, BoundaryEdgeuse, BoundaryFace, BoundaryLoop, BoundaryVertex,
    IntersectEdgesOptions, SeamEnds,
};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::query::r#loop::{contains_uv_point_with_topology, UvContainment, WalkExclusion};
use crate::surface::surface::p1::{
    get_surface_cache_with_face, get_trim_surface_cache, make_surface_cache, make_trim_srf_cache,
    make_trim_srf_cache_with_face,
};
use crate::surface::surface::{Surface, SurfaceKind, TrimCacheSlot};
use crate::surface::surface_cache::p1::{FaceContainment, SurfaceCache, SurfaceCacheState};
use crate::surface::trim_srf_cache::{CacheFace, TrimSrfCache};
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse;
use crate::topology::loopuse::QueryTopology;
use crate::topology::proto_topology::{ProtoTopologyManager, ProtoVertex};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};
pub const OP_CURVE: &str = "query::face::p2::curve_on_classify";

/// [`face_surface_cache`] of `surface`, a surface whose owner is face `f`: the face's
/// own surface, or a copy of it that kept the face as owner (an offset's extended
/// surface). The cache kept is `surface`'s own (its cache slot, shared with its
/// evaluation copies), as upstream keys it by the surface object; the face's surface
/// owner being cleared only matters when `surface` is that surface.
///
/// # Errors
///
/// Those of [`face_surface_cache`].
pub fn owned_surface_cache(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    surface: &Surface,
) -> Result<FaceSurfaceCache> {
    let cleared = b.is_surface_owner_cleared(f)
        && b.face(f)?
            .surface
            .as_ref()
            .is_some_and(|fs| fs.shares_cache_slot_with(surface));
    surface_cache_of_face(k, b, f, surface, cleared)
}

/// The cache a numerical solve on `surface` (owned by face `f`, owner key `owner`)
/// gets through `smsurf_GetSurfaceCache` / `GetTree`: the surface's trimmed cache
/// ([`owned_surface_cache`]: the one it keeps, else one made with the face and kept),
/// its tree built with the face as `GetTree` builds it ([`face_cache_tree`]), handed
/// out as a copy in the solve's handle space (`map`, with the solve's surface `handle`)
/// while the kept cache goes back to the surface. `None` when no trimmed cache could be made (the caller builds
/// the plain surface cache, as upstream falls back to it).
///
/// # Errors
///
/// Those of [`owned_surface_cache`], of the tree build and of `map`.
pub fn solve_surface_cache_of_face<O: Copy + PartialEq>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    owner: crate::geom::object::ObjectRef,
    surface: &Surface,
    handle: Option<O>,
    map: impl Fn(EntityRef) -> Result<O>,
) -> Result<Option<SurfaceCache<O>>> {
    read_surface_cache_of_face(k, b, f, owner, surface, true, |cache| {
        map_solve_cache(cache.base(), handle, map)
    })
}

/// The tree the trimmed cache of face `f`'s own surface keeps, bound to the face and
/// handed out as a copy in a solve's handle space (`map`, with the solve's surface
/// `handle`), when that tree is built and [`face_cache_tree`] would not build it again.
/// `None` otherwise (no trimmed cache, or no usable tree yet): the caller builds its own.
/// The lookup makes the kept cache when the surface has none, as
/// [`owned_surface_cache`] does.
///
/// # Errors
///
/// Those of [`owned_surface_cache`], of the face binding and of `map`.
pub fn kept_face_tree<O: Copy + PartialEq>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    handle: O,
    map: impl Fn(EntityRef) -> Result<O>,
) -> Result<Option<SurfaceCache<O>>> {
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    let Some(owner) = surface.face()? else {
        return Ok(None);
    };
    let surface = surface.clone_for_evaluation()?;
    let mut lease = owned_surface_cache(k, b, f, &surface)?;
    if !lease.trimmed || tree_needs_build(lease.cache.base())? {
        lease.release();
        return Ok(None);
    }
    let read = (|| {
        let tolerance = BrepCacheFace { b: &mut *b, f }.zone_tol_3d(k, EntityRef::Face(f))?;
        lease
            .cache
            .bind_face(owner, EntityRef::Face(f), tolerance)?;
        map_solve_cache(lease.cache.base(), Some(handle), map)
    })();
    lease.release();
    read.map(Some)
}

fn map_solve_cache<O: Copy + PartialEq>(
    base: &SurfaceCache<EntityRef>,
    handle: Option<O>,
    map: impl Fn(EntityRef) -> Result<O>,
) -> Result<SurfaceCache<O>> {
    let mut copy = base.map_handles_with_surface(&map, |entity| {
        // The kept tree uses the face's entity for its own surface. The
        // solver names the surface and its owning face separately.
        if Some(entity) == base.surface_handle() {
            Ok(handle)
        } else {
            map(entity).map(Some)
        }
    })?;
    copy.set_surface_handle(handle);
    Ok(copy)
}

/// [`solve_surface_cache_of_face`] without the solve's `GetTree`, for a reader of the
/// cache's state bits only (`GlobalPointSolve`'s fast-drop face test): the state of the
/// surface's trimmed cache as `smsurf_GetSurfaceCache` hands it out, read in place as the
/// copy in the solve's handle space (`map`) would read it
/// ([`TrimSrfCache::mapped_state`]). A kept cache is read as it is; a new one has its
/// tree only when its factory builds it (not during a Boolean operation). Upstream also
/// reuses a cache an earlier call built, with the built tree's bits; the port keeps no
/// record of that.
/// Deviation: a cache left without tree gets the face's missing UV trim curves made
/// now, which upstream's classification makes when it first needs them.
///
/// # Errors
///
/// As [`solve_surface_cache_of_face`].
pub fn surface_cache_state_of_face<O: Copy + PartialEq>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    owner: crate::geom::object::ObjectRef,
    surface: &Surface,
    map: impl Fn(EntityRef) -> O,
) -> Result<Option<SurfaceCacheState<O>>> {
    read_surface_cache_of_face(k, b, f, owner, surface, false, |cache| {
        cache.mapped_state(map)
    })
}

/// [`owned_surface_cache`] of face `f`'s `surface`, bound to the face, with its tree
/// built when `get_tree` (else the face's missing UV trim curves made), read by `read`
/// before the kept cache goes back to the surface. `None` when no trimmed cache could be
/// made.
fn read_surface_cache_of_face<T>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    owner: crate::geom::object::ObjectRef,
    surface: &Surface,
    get_tree: bool,
    read: impl FnOnce(&TrimSrfCache<EntityRef>) -> Result<T>,
) -> Result<Option<T>> {
    let mut lease = owned_surface_cache(k, b, f, surface)?;
    if !lease.trimmed {
        return Ok(None);
    }
    let built = (|| {
        let tolerance = BrepCacheFace { b: &mut *b, f }.zone_tol_3d(k, EntityRef::Face(f))?;
        lease
            .cache
            .bind_face(owner, EntityRef::Face(f), tolerance)?;
        if get_tree {
            face_cache_tree(k, b, f, &mut lease.cache)?;
        } else if lease.cache.base().tree().is_none() {
            // The state reader's face classifications are read-only
            // (`PreparedFaceQueries`), so the UV trim curves upstream's classification
            // makes on the face (`GetOrCreateUVTrimCurve`) are made here, as the tree
            // build makes them; the tree and its state bits wait for `GetTree`.
            let mut face = BrepCacheFace { b: &mut *b, f };
            let created = face.create_uv_trim_curves(k);
            // Creation may raise the owning face's tolerance even on an error.
            let refreshed = face
                .zone_tol_3d(k, EntityRef::Face(f))
                .map(|tol| lease.cache.base_mut().set_owner_zone_tol_3d(tol));
            created?;
            refreshed?;
        }
        Ok(())
    })();
    if let Err(error) = built {
        // A failed build can leave an allocated tree with unfinished nodes.
        // Drop the lease instead of publishing any part of that build.
        lease.discard();
        return Err(error);
    }
    let result = read(&lease.cache);
    lease.release();
    result.map(Some)
}

pub fn point_classify_requested(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
    opts: PointClassifyOptions<'_>,
    preparation: &crate::query::brep::RayPreparation,
) -> Result<()> {
    point_classify_with_topology(
        k,
        &mut QueryTopology::Requested(b, preparation),
        f,
        uv,
        pc,
        opts,
        None,
        None,
    )
}

/// Methods of [`FaceVertexIndex`] that need more than its own crate has.
pub trait FaceVertexIndexInBrep: Sized {
    fn new(b: &Brep, f: FaceId) -> Option<Self>;
}

impl FaceVertexIndexInBrep for FaceVertexIndex {
    /// The index of face `f`'s vertices; `None` when they cannot be listed (the
    /// classification then lists them itself, and fails as it would).
    fn new(b: &Brep, f: FaceId) -> Option<Self> {
        let vertices = face_vertices(b, f, false, None).ok()?;
        let mut points = Vec::new();
        let mut max_vertex_tol = f64::NEG_INFINITY;
        for &v in &vertices {
            let vertex = b.vertex(v).ok()?;
            points.push(Some(Extent3d::from_point(vertex.point)));
            max_vertex_tol = max2(max_vertex_tol, vertex.tolerance);
        }
        Some(Self {
            face: f,
            vertices,
            search: SpatialIndex::new(points),
            max_vertex_tol,
        })
    }
}

/// [`point_classify`] with the index of the face's vertices `vertex_index` (built by
/// [`FaceVertexIndex::new`] on the same face and topology), for `SmFace::AssertValid`
/// test 12, which reads only the class: the same class without listing the face's
/// vertices on every call. The vertex reported is upstream's (the first in
/// [`face_vertices`] order at the point) unless a vertex tolerance grew after the
/// index was built (a UV trim curve made since), when it can be a later one.
///
/// # Errors
///
/// Those of [`point_classify`].
pub fn point_classify_indexed(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
    opts: PointClassifyOptions<'_>,
    vertex_index: Option<&FaceVertexIndex>,
) -> Result<()> {
    point_classify_with_topology(
        k,
        &mut QueryTopology::Mutable(b.into()),
        f,
        uv,
        pc,
        opts,
        None,
        vertex_index,
    )
}

/// Whether a [`point_classify`] of a point in face `f` with the default trim cache option
/// would build the tree of the face surface's own trimmed cache, which
/// [`point_classify_prepared`] does not: the cache applies ([`trim_cache_applies`]) and has
/// no tree yet. A read of the surface's cache flags, its slot taken and returned at once as
/// the classification takes it.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the surface's owner.
pub(crate) fn classification_builds_tree(b: &Brep, f: FaceId) -> Result<bool> {
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(false);
    };
    let face_owned = surface.face()?.is_some();
    Ok(match surface.take_trim_cache() {
        TrimCacheSlot::Stored(cache) => {
            let builds = trim_cache_applies(&cache, face_owned) && cache.base().tree().is_none();
            Surface::store_trim_cache(*cache);
            builds
        }
        TrimCacheSlot::Empty | TrimCacheSlot::CheckedOut => false,
    })
}

// ---- sm_ClassifyParamOnFaces ----------------------------------------------------------------

/// `sm_ClassifyParamOnFaces`: which of two faces the parameter point `uv` lies on: `1`
/// when it is in `domain1` only or classifies in `face1`, `2` when it is in `domain2`
/// only or classifies in `face2`, `0` when it is on the boundary of both or classifies
/// cleanly to neither. `src_zone_tol_3d` above `SM_EFF_ZERO` is the classification
/// tolerance, else the larger face tolerance. The statuses of the face classifications
/// are ignored.
///
/// # Errors
///
/// [`SolidError::Unported`] from the classifications; their
/// [`SolidError::InvalidInput`] and [`SolidError::NotFound`] (malformed B-rep).
pub fn classify_param_on_faces(
    k: &Kernel,
    b: &mut Brep,
    uv: Point2,
    src_zone_tol_3d: f64,
    face1: FaceId,
    domain1: &Extent2d,
    face2: FaceId,
    domain2: &Extent2d,
) -> Result<i32> {
    // quick BBox containment check
    let in_face1 = domain1.contains_point(uv, EFF_ZERO);
    let in_face2 = domain2.contains_point(uv, EFF_ZERO);

    // low work case - TgtUVParam is in only one TgtFace Domain BBox
    if in_face1 && !in_face2 {
        return Ok(1);
    } else if !in_face1 && in_face2 {
        return Ok(2);
    }

    // ZoneTol3d. When input ZoneTol3d is zero - set ZoneTol3d = Max(pFace1->ZoneTol3d,
    // pFace2->ZoneTol3d)
    let src_tol = if src_zone_tol_3d > EFF_ZERO {
        src_zone_tol_3d
    } else {
        max2(fp2::tolerance(b, face1)?, fp2::tolerance(b, face2)?)
    };

    // classify sFaceUVParam against pFace1
    let mut classify = |face: FaceId| -> Result<PointClassType> {
        let mut pc = PointClassification::new(src_tol);
        let opts = PointClassifyOptions {
            src_zone_tol_3d: src_tol,
            do_boundary_intersections: true,
            use_uv_classification: true,
            uv_space_okay: true,
            ..PointClassifyOptions::default()
        };
        match point_classify(k, b, face, uv, &mut pc, opts) {
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }
                | SolidError::InvalidInput { .. }
                | SolidError::PortInvariant { .. }
                | SolidError::NotFound { .. }),
            ) => Err(e),
            _ => Ok(pc.point_class()),
        }
    };
    let pc1 = classify(face1)?;
    if pc1 == PointClassType::Face {
        return Ok(1);
    }

    // classify sFaceUVParam against pFace2
    let pc2 = classify(face2)?;
    if pc2 == PointClassType::Face {
        return Ok(2);
    }

    // when UVParam is on both FaceBndrys its probably on the XSectCrve between the
    // faces - no action required
    if pc1 == PointClassType::Edge && pc2 == PointClassType::Edge {
        return Ok(0);
    }

    // arrive here when the UVPoint did not classify cleanly to one face or the other
    Ok(0)
}

// ---- SmProtoVertex --------------------------------------------------------------------------

/// `SmProtoVertex::DistanceTo`: the distance from the proto vertex's position to
/// `position`.
#[must_use]
pub fn proto_vertex_distance_to(pv: &ProtoVertex, position: Point3) -> f64 {
    pv.position().distance(position)
}

/// `SmProtoVertex::GetCaptureDistance`: the capture distance of the owning manager.
#[must_use]
pub fn proto_vertex_capture_distance<O: ClassObject>(mgr: &ProtoTopologyManager<O>) -> f64 {
    mgr.capture_distance()
}

/// The radius of the ball around the proto vertex's position whose points are in it:
/// the larger of its own tolerance (`m_dTol`) and the manager's capture distance (the
/// SMLib fork's `SmProtoVertex::GetContainmentRadius`, split out of `ContainsPoint`).
#[must_use]
pub fn proto_vertex_containment_radius<O: ClassObject>(
    mgr: &ProtoTopologyManager<O>,
    pv: &ProtoVertex,
) -> f64 {
    // m_dTol >= Local object Tols. Takes precedence over CaptureDistance [B673]
    max2(pv.raw_tolerance(), proto_vertex_capture_distance(mgr))
}

/// `SmProtoVertex::ContainsPoint`: whether `position` is within
/// [`proto_vertex_containment_radius`] of the proto vertex's position.
#[must_use]
pub fn proto_vertex_contains_point<O: ClassObject>(
    mgr: &ProtoTopologyManager<O>,
    pv: &ProtoVertex,
    position: Point3,
) -> bool {
    pv.position()
        .closer_than(proto_vertex_containment_radius(mgr, pv), position)
}

// ---- SmFace::CurveOnClassify ------------------------------------------------------------

/// What [`curve_on_classify`] needs of the caller's classification handles.
pub trait CurveOnClassifyObjects<O: ClassObject>: ClassGeometry<O> {
    /// The handle of face `f` (`this`).
    fn face(&self, f: FaceId) -> O;
    /// The classification handle of vertex `v`.
    fn vertex(&self, v: VertexId) -> O;
    /// The classification handle of edge `e`.
    fn edge(&self, e: EdgeId) -> O;
    /// The identity of vertex use `vu`, also used by trim-cache lists.
    fn vertexuse(&self, vu: VertexuseId) -> O;
    /// The identity of edge use `eu`, also used by trim-cache lists.
    fn edgeuse(&self, eu: EdgeuseId) -> O;
    /// The handle of edge `e`'s curve, resolvable through [`ClassGeometry::curve`].
    fn edge_curve(&self, e: EdgeId) -> O;
    /// The handle of the trim curve stored on `eu`, which may be the selected
    /// edgeuse's mate. Resolvable through [`ClassGeometry::curve`].
    fn trim_curve(&self, eu: EdgeuseId) -> O;
    /// The handle of face `f`'s surface, `None` without one.
    fn face_surface(&self, f: FaceId) -> Option<O>;
    /// The loop behind a target loop handle.
    fn loop_id(&self, tgt_loop: O) -> Option<LoopId>;
}

/// The B-rep of the face a classification runs on (`SmFace`'s owning `SmBrep`), as the
/// calls so far have left it.
pub trait FaceBrep {
    /// The B-rep.
    fn brep(&self) -> &Brep;
}

impl FaceBrep for &Brep {
    fn brep(&self) -> &Brep {
        self
    }
}

impl FaceBrep for &mut Brep {
    fn brep(&self) -> &Brep {
        self
    }
}

/// What [`curve_on_classify_mut`] needs: the caller's classification handles over the
/// face's own B-rep, which the classification edits in place where upstream's `const` face
/// queries edit theirs. The adapter owns the B-rep borrow; its [`ClassGeometry`] reads
/// must read [`FaceBrep::brep`] as it is now (raised tolerances, made UV trim curves).
pub trait CurveOnClassifyBrep<O: ClassObject>:
    CurveOnClassifyObjects<O> + ClassGeometryMut<O> + FaceBrep
{
    /// The face's B-rep, mutably.
    fn brep_mut(&mut self) -> &mut Brep;
    /// The surface of face `f` the classification evaluates (`Face->GetSurface()`).
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling face id.
    fn classify_surface(&self, f: FaceId) -> Result<Option<&Surface>> {
        Ok(self.brep().face(f)?.surface.as_ref())
    }
    /// Whether a UV trim curve the classification makes on `eu` must be carried with
    /// the classification because [`ClassGeometry::curve`] cannot resolve it: `false`
    /// for an adapter that reads the B-rep it edits.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] for a dangling edge use.
    fn keeps_made_trim(&self, _eu: EdgeuseId) -> Result<bool> {
        Ok(false)
    }
}

/// The lazy B-rep query state shared by classifications of the same face, or of faces of
/// one B-rep that does not change between them (keep features' walls). Only gap
/// caches are copied back: replacing the B-rep would also replace geometry ownership
/// and unrelated topology. Keep this state alive on error, since `CalcVertexFaceGap`
/// invalidates same-face siblings before attempting the projection.
#[derive(Default)]
pub struct CurveOnClassifyCache {
    pub snapshot: Option<Brep>,
}

impl CurveOnClassifyCache {
    /// The B-rep as the queries sharing this state have left it: a copy of `b` (sharing
    /// its surface caches) made on first use.
    pub fn snapshot(&mut self, b: &Brep) -> &mut Brep {
        self.snapshot
            .get_or_insert_with(|| b.clone_sharing_surface_caches())
    }

    /// Copy back what the classification's lazy queries left on its snapshot that
    /// upstream keeps on the face's B-rep: the gap caches ([`Self::apply_gap_updates`]),
    /// the edge uses' UV trim curves and the edge and vertex tolerances
    /// `SetUVTrimCurve` raised to fit them.
    pub fn apply_uv_trim_updates(self, b: &mut Brep) -> Result<()> {
        if let Some(snapshot) = &self.snapshot {
            for (id, eu) in snapshot.edgeuses().iter() {
                if b.edgeuse(id)?.uv_trim_curve.is_none() {
                    if let Some(trim) = eu.uv_trim_curve.as_ref() {
                        // The trim `SetUVTrimCurve` made on the snapshot, owned by its
                        // edge use there; an exact copy keeps that owner (a plain
                        // clone is another object, without owner;
                        // tangency-labs/solidcore#1678).
                        b.edgeuse_mut(id)?.uv_trim_curve = Some(trim.clone_for_evaluation()?);
                    }
                }
            }
            for (id, e) in snapshot.edges().iter() {
                if e.tolerance > b.edge(id)?.tolerance {
                    b.edge_mut(id)?.tolerance = e.tolerance;
                }
            }
            for (id, v) in snapshot.vertices().iter() {
                if v.tolerance > b.vertex(id)?.tolerance {
                    b.vertex_mut(id)?.tolerance = v.tolerance;
                }
            }
        }
        self.apply_gap_updates(b)
    }

    pub fn apply_gap_updates(self, b: &mut Brep) -> Result<()> {
        if let Some(snapshot) = self.snapshot {
            for (id, vu) in snapshot.vertexuses().iter() {
                if b.vertexuse(id)?.vertex_face_gap != vu.vertex_face_gap {
                    b.vertexuse_mut(id)?.vertex_face_gap = vu.vertex_face_gap;
                }
            }
            for (id, eu) in snapshot.edgeuses().iter() {
                if b.edgeuse(id)?.max_edge_face_gap != eu.max_edge_face_gap {
                    b.edgeuse_mut(id)?.max_edge_face_gap = eu.max_edge_face_gap;
                }
            }
        }
        Ok(())
    }
}

/// `pVertex->GetVertexuseOfFace(pFace)->GetVertexFaceGap()->GetLength()`, 0 when the
/// vertex use has no vertex/face gap (`IntersectVertices`' `dMaxGap3d`), on the B-rep
/// snapshot `b` (which keeps the gap cache `GetVertexFaceGap` fills). `None` for a
/// vertex without a use on a face (upstream dereferences the null vertex use; part 5
/// reports the unresolved gap as invalid input).
fn vertex_face_gap_length(k: &Kernel, b: &mut Brep, v: VertexId, f: FaceId) -> Result<Option<f64>> {
    let Some(vu) = crate::topology::vertex::vertexuse_of_face(b, v, Some(f))? else {
        return Ok(None);
    };
    Ok(Some(
        crate::topology::vertexuse::vertex_face_gap(k, b, vu, false)?.map_or(0.0, |g| g.gap_3d),
    ))
}

/// The caller's [`ClassGeometry`] answering [`ClassGeometry::vertex_face_gap`] for the
/// vertices `IntersectVertices` intersects (their gaps computed from the B-rep, as
/// upstream's vertex pointers reach them); everything else, and the edits of its
/// surf/surf/surf block ([`ClassGeometryMut`]), is the caller's.
///
/// Every [`ClassGeometry`] and [`ClassGeometryMut`] method must be forwarded to `inner`
/// here, including any added later: a trait default would otherwise silently replace the
/// inner adapter's override.
pub struct WithVertexFaceGaps<'g, G, O> {
    inner: &'g mut G,
    gaps: Vec<(O, Option<f64>)>,
}

impl<G: ClassGeometry<O>, O: ClassObject> ClassGeometry<O> for WithVertexFaceGaps<'_, G, O> {
    fn curve(&self, o: O) -> Option<&Curve> {
        self.inner.curve(o)
    }
    fn intersect_curve(&self, o: O) -> Option<&Curve> {
        self.inner.intersect_curve(o)
    }
    fn surface(&self, o: O) -> Option<&Surface> {
        self.inner.surface(o)
    }
    fn volume(&self, o: O) -> Option<&crate::surface::volume::Volume> {
        self.inner.volume(o)
    }
    fn point(&self, o: O) -> Option<Point3> {
        self.inner.point(o)
    }
    fn classification_vertex_point(&self, vertex: O) -> Option<Point3> {
        self.inner.classification_vertex_point(vertex)
    }
    fn topology_zone_tol_3d(&self, object: O) -> Option<f64> {
        self.inner.topology_zone_tol_3d(object)
    }
    fn vertex_face_gap(&self, vertex: O, surface: &Surface, face: Option<O>) -> Option<f64> {
        match self.gaps.iter().find(|(h, _)| *h == vertex) {
            Some((_, gap)) => *gap,
            None => self.inner.vertex_face_gap(vertex, surface, face),
        }
    }
    fn topology_entity(&self, object: O) -> Option<(&Brep, EntityRef)> {
        self.inner.topology_entity(object)
    }
    fn topology_handle(&self, entity: EntityRef) -> Option<O> {
        self.inner.topology_handle(entity)
    }
    fn owner_of(
        &self,
        owner: crate::geom::object::ObjectRef,
    ) -> Option<crate::geom::object::ObjectRef> {
        self.inner.owner_of(owner)
    }
}

impl<G: ClassGeometryMut<O>, O: ClassObject> ClassGeometryMut<O> for WithVertexFaceGaps<'_, G, O> {
    fn curve_mut(&mut self, o: O) -> Option<&mut Curve> {
        self.inner.curve_mut(o)
    }
    fn topology_entity_mut(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        self.inner.topology_entity_mut(o)
    }
    fn set_filleting_edge_curve(&mut self, edge: O, curve: Curve) -> Result<()> {
        self.inner.set_filleting_edge_curve(edge, curve)
    }
    fn topology_entity_for_query(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        self.inner.topology_entity_for_query(o)
    }
}

/// Attempts to certify `vertex_face_gap <= tol_floor` (exact single-point bound) on a
/// procedural surface via its certified B-spline net so `vertex_big_gap_tolerance`
/// (`gap > tolerance`) is proven false without solving exact `S`.
fn certified_vertex_face_gap_below(
    k: &Kernel,
    b: &Brep,
    v: VertexId,
    f: FaceId,
    tol_floor: f64,
) -> Result<Option<f64>> {
    if !k.memoize_curve_caches {
        return Ok(None);
    }
    let Some(vu) = crate::topology::vertex::vertexuse_of_face(b, v, Some(f))? else {
        return Ok(None);
    };
    if b.vertexuse(vu)?.vertex_face_gap.is_init()
        || !crate::topology::vertexuse::has_vertex_face_gap(b, vu)?
    {
        return Ok(None);
    }
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    let Some(bound) = crate::heal::gap::certified_net_bound(k, surface) else {
        return Ok(None);
    };
    if bound > tol_floor {
        return Ok(None);
    }
    let v_pt = b.vertex(v)?.point;
    let mut witnesses = Vec::new();
    let vu_uv = b.vertexuse(vu)?.uv_point;
    if vu_uv.x.is_finite() && vu_uv.y.is_finite() {
        witnesses.push(vu_uv);
    }
    if let Some(eu) = crate::topology::vertexuse::edgeuse(b, vu)? {
        if let (Some(e), Some(trim)) = (eu1::edge(b, eu)?, b.edgeuse(eu)?.uv_trim_curve.as_ref()) {
            let ivl = b.edge(e)?.interval;
            for t in [ivl.min(), ivl.max()] {
                if trim.natural_interval().contains_value(t, EFF_ZERO) {
                    if let Some(p) = ignored(trim.evaluate_point(k, t))? {
                        witnesses.push(Point2::new(p.x, p.y));
                    }
                }
            }
        }
    }
    crate::heal::gap::certified_pt_srf_upper_bound(k, surface, v_pt, &witnesses, bound, tol_floor)
}

/// Net-accelerated sampled upper bound for `max_edge_face_gap <= tol_floor` on a
/// procedural surface: bounds the same 20 sample parameters that `max_edge_face_gap`
/// measures via the face's certified B-spline net so `IntersectEdges` (`gap > tolerance`)
/// avoids solving exact `S` when every sample is already bounded `<= tol_floor`.
///
/// This is a sampled measurement matching `max_edge_face_gap`, NOT a full-span curve
/// enclosure (`docs/validity-and-tolerances.md` §10).
fn sampled_edge_face_gap_below_on_net(
    k: &Kernel,
    b: &Brep,
    face: FaceId,
    edge: EdgeId,
    eu: EdgeuseId,
    tol_floor: f64,
) -> Result<Option<f64>> {
    if !k.memoize_curve_caches {
        return Ok(None);
    }
    if b.edgeuse(eu)?.max_edge_face_gap.is_init() || !eu1::has_edge_face_gap(b, eu)? {
        return Ok(None);
    }
    let Some(surface) = b.face(face)?.surface.as_ref() else {
        return Ok(None);
    };
    let Some(bound) = crate::heal::gap::certified_net_bound(k, surface) else {
        return Ok(None);
    };
    if bound > tol_floor {
        return Ok(None);
    }
    let rec = b.edge(edge)?;
    let interval = rec.interval;
    if interval.min() == interval.max() {
        return Ok(None);
    }
    let Some(curve) = rec.curve.as_ref() else {
        return Ok(None);
    };
    let uv_trim = match b.edgeuse(eu)?.uv_trim_curve.as_ref() {
        Some(t) => Some(t),
        None => match eu1::mate(b, eu)? {
            Some(m) => b.edgeuse(m)?.uv_trim_curve.as_ref(),
            None => None,
        },
    };
    let xsect_tol = crate::geom::tol::context_xsect_tol_3d(
        k,
        None,
        crate::geom::tol::SmallTopoType::NormalSize,
    );
    let mut gf = crate::heal::gap::GapFunction::crv_srf(xsect_tol, curve, &interval, surface, 20);
    gf.sampled_crv_srf_upper_bound_on_net(k, uv_trim, bound, tol_floor)
}

/// Resolve stored edge data and its optional gap on this face, on the face's B-rep
/// (whose gap cache `GetMaxEdgeFaceGap` fills).
fn boundary_edge<O: ClassObject>(
    k: &Kernel,
    objects: &mut impl CurveOnClassifyBrep<O>,
    face: FaceId,
    edge: EdgeId,
    has_big_gaps: bool,
    seam_free: bool,
    big_gap_source_zone: Option<f64>,
) -> Result<BoundaryEdge<O>> {
    let seam = if seam_free {
        None
    } else {
        seam_ends(k, objects.brep(), edge, face)?
    };
    let face_gap = if has_big_gaps {
        match crate::topology::edge::edgeuse_of_face(objects.brep(), edge, Some(face))? {
            Some(eu) => {
                let sampled_net_gap = if let Some(source_zone) = big_gap_source_zone {
                    let edge_zone = objects.brep().edge(edge)?.tolerance;
                    let summed =
                        crate::geom::tol::xsect_tol_3d_from_zones(k, edge_zone, source_zone);
                    let tol_floor = if seam.is_none() {
                        summed
                    } else {
                        source_zone.min(summed)
                    };
                    sampled_edge_face_gap_below_on_net(
                        k,
                        objects.brep(),
                        face,
                        edge,
                        eu,
                        tol_floor,
                    )?
                } else {
                    None
                };
                match sampled_net_gap {
                    Some(upper) => Some(upper),
                    None => {
                        eu1::max_edge_face_gap(k, objects.brep_mut(), eu, false)?.map(|g| g.gap_3d)
                    }
                }
            }
            None => None,
        }
    } else {
        None
    };
    let record = objects.brep().edge(edge)?;
    if record.curve.is_none() {
        return Err(SolidError::query(OP_CURVE, QueryFailure::EdgeWithoutCurve));
    }
    Ok(BoundaryEdge {
        edge: objects.edge(edge),
        curve: objects.edge_curve(edge),
        interval: record.interval,
        zone_tol_3d: record.tolerance,
        face_gap,
        // (a face known to have no seam edge has no seam to find)
        seam,
    })
}

/// Not upstream: for a seam of `face` (the face on both sides of `edge`), its two ends
/// that bound material: a vertex that is no pole of the face
/// ([`crate::topology::vertex::inside_face`]), with its point and tolerance
/// (docs/booleans.md, "Seams and poles"). `None` for an edge that is no seam.
fn seam_ends(k: &Kernel, b: &Brep, edge: EdgeId, face: FaceId) -> Result<Option<SeamEnds>> {
    k.work_counters.add_seam_test();
    if !crate::topology::edge::face_on_both_sides(b, edge, face)? {
        return Ok(None);
    }
    let (first, second) = crate::topology::edge::start_end_vertices(b, edge)?;
    let mut ends = [None, None];
    for (slot, v) in ends.iter_mut().zip([first, second]) {
        let Some(v) = v else { continue };
        k.work_counters.add_seam_test();
        if !crate::topology::vertex::inside_face(b, v, face)? {
            *slot = Some((
                b.vertex(v)?.point,
                crate::topology::vertex::tolerance(b, v)?,
            ));
        }
    }
    Ok(Some(ends))
}

/// The caller's classification objects `inner` over a private copy `snapshot` of the
/// face's B-rep `brep` (see the module Deviations: a temporary stand-in for callers that
/// hold only `&Brep`).
///
/// The topology hooks forward to the caller's geometry, with `brep`'s entities
/// resolved in the snapshot (and the snapshot's handles and B-rep id looked up as
/// `brep`'s), so the topology members the classification calls read the B-rep as
/// upstream's calls leave it. Through [`ClassGeometryMut`] the face queries of
/// `ClassifyFaceInterval` edit the snapshot, as upstream's `const` members edit the
/// face's B-rep. Entities of another B-rep resolve as the caller's geometry resolves
/// them (read-only). The UV trim curves the classification makes on the snapshot are
/// unknown to `inner`; they are carried with the classification
/// ([`CurveOnClassifyBrep::keeps_made_trim`]).
pub struct SnapshotObjects<'g, G> {
    inner: &'g G,
    brep: &'g Brep,
    snapshot: &'g mut Brep,
}

impl<'g, G> SnapshotObjects<'g, G> {
    /// `inner` over `brep`, classifying on `snapshot` (a copy of `brep` sharing its
    /// surface caches, [`Brep::clone_sharing_surface_caches`]).
    pub fn new(inner: &'g G, brep: &'g Brep, snapshot: &'g mut Brep) -> Self {
        Self {
            inner,
            brep,
            snapshot,
        }
    }
    /// `b` as the caller's geometry knows it: the snapshot stands for `brep`.
    fn caller_brep<'a>(&'a self, b: &'a Brep) -> &'a Brep {
        if core::ptr::eq(b, &raw const *self.snapshot) {
            self.brep
        } else {
            b
        }
    }
    /// An entity the caller's geometry resolved, with `brep`'s moved to the snapshot.
    fn in_snapshot<'a>(
        &'a self,
        r: Option<(&'a Brep, EntityRef)>,
    ) -> Option<(&'a Brep, EntityRef)> {
        match r {
            Some((b, e)) if core::ptr::eq(b, self.brep) => Some((&*self.snapshot, e)),
            other => other,
        }
    }
}

impl<O: ClassObject, G: ClassGeometry<O>> ClassGeometry<O> for SnapshotObjects<'_, G> {
    fn curve(&self, o: O) -> Option<&Curve> {
        self.inner.curve(o)
    }
    fn intersect_curve(&self, o: O) -> Option<&Curve> {
        self.inner.intersect_curve(o)
    }
    fn surface(&self, o: O) -> Option<&Surface> {
        self.inner.surface(o)
    }
    fn volume(&self, o: O) -> Option<&crate::surface::volume::Volume> {
        self.inner.volume(o)
    }
    fn point(&self, o: O) -> Option<Point3> {
        self.inner.point(o)
    }
    fn classification_vertex_point(&self, vertex: O) -> Option<Point3> {
        self.inner.classification_vertex_point(vertex)
    }
    fn topology_zone_tol_3d(&self, object: O) -> Option<f64> {
        // `SmTol::GetZoneTol3d` of an entity of the face's B-rep reads it as the
        // classification has left it: the trimmed cache it builds on the snapshot
        // (`smsurf_GetSurfaceCache`, upstream on the face's own B-rep) can raise vertex
        // and edge tolerances
        match self.inner.topology_entity(object) {
            Some((b, e)) if core::ptr::eq(b, self.brep) => {
                let s: &Brep = self.snapshot;
                match e {
                    EntityRef::Vertex(v) => s.vertex(v).ok().map(|v| v.tolerance),
                    EntityRef::Edge(ed) => s.edge(ed).ok().map(|ed| ed.tolerance),
                    EntityRef::Face(f) => s.face(f).ok().map(|f| f.tolerance),
                    _ => self.inner.topology_zone_tol_3d(object),
                }
            }
            _ => self.inner.topology_zone_tol_3d(object),
        }
    }
    fn vertex_face_gap(&self, vertex: O, surface: &Surface, face: Option<O>) -> Option<f64> {
        self.inner.vertex_face_gap(vertex, surface, face)
    }
    fn topology_entity(&self, object: O) -> Option<(&Brep, EntityRef)> {
        self.in_snapshot(self.inner.topology_entity(object))
    }
    fn topology_handle(&self, entity: EntityRef) -> Option<O> {
        self.inner.topology_handle(entity)
    }
    fn topology_handle_in(&self, brep: &Brep, entity: EntityRef) -> Option<O> {
        self.inner
            .topology_handle_in(self.caller_brep(brep), entity)
    }
    fn topology_intersector_mate(&self, ti: O, entity: O) -> Option<Option<O>> {
        self.inner.topology_intersector_mate(ti, entity)
    }
    fn brep_id(&self, brep: &Brep) -> Option<crate::topology::BrepId> {
        self.inner.brep_id(self.caller_brep(brep))
    }
    fn owner_entity(&self, owner: crate::geom::object::ObjectRef) -> Option<(&Brep, EntityRef)> {
        self.in_snapshot(self.inner.owner_entity(owner))
    }
    fn owner_of(
        &self,
        owner: crate::geom::object::ObjectRef,
    ) -> Option<crate::geom::object::ObjectRef> {
        self.inner.owner_of(owner)
    }
}

impl<O: ClassObject, G: CurveOnClassifyObjects<O>> CurveOnClassifyObjects<O>
    for SnapshotObjects<'_, G>
{
    fn face(&self, f: FaceId) -> O {
        self.inner.face(f)
    }
    fn vertex(&self, v: VertexId) -> O {
        self.inner.vertex(v)
    }
    fn edge(&self, e: EdgeId) -> O {
        self.inner.edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> O {
        self.inner.vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> O {
        self.inner.edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> O {
        self.inner.edge_curve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> O {
        self.inner.trim_curve(eu)
    }
    fn face_surface(&self, f: FaceId) -> Option<O> {
        self.inner.face_surface(f)
    }
    fn loop_id(&self, tgt_loop: O) -> Option<LoopId> {
        self.inner.loop_id(tgt_loop)
    }
}

impl<O: ClassObject, G: ClassGeometry<O>> ClassGeometryMut<O> for SnapshotObjects<'_, G> {
    fn curve_mut(&mut self, _o: O) -> Option<&mut Curve> {
        // the classification curve is the caller's (read-only); ClassifyFaceInterval
        // does not edit it
        None
    }
    fn topology_entity_mut(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        match self.inner.topology_entity(o) {
            Some((b, e)) if core::ptr::eq(b, self.brep) => Some((&mut *self.snapshot, e)),
            _ => None,
        }
    }
}

impl<G> FaceBrep for SnapshotObjects<'_, G> {
    fn brep(&self) -> &Brep {
        self.snapshot
    }
}

impl<O: ClassObject, G: CurveOnClassifyObjects<O>> CurveOnClassifyBrep<O>
    for SnapshotObjects<'_, G>
{
    fn brep_mut(&mut self) -> &mut Brep {
        self.snapshot
    }
    fn classify_surface(&self, f: FaceId) -> Result<Option<&Surface>> {
        // the caller's surface: its handles and gap lookups know that one
        Ok(self.brep.face(f)?.surface.as_ref())
    }
    fn keeps_made_trim(&self, eu: EdgeuseId) -> Result<bool> {
        Ok(eu1::uv_trim_curve(self.brep, eu)?.0.is_none())
    }
}

/// The classification objects `inner` (`&G` or `&mut G`) plus the UV trim curves the
/// classification made that `inner` cannot resolve (`trims`: their handles and curves;
/// empty for an adapter over the face's own B-rep).
///
/// `IntersectTSBound`'s `pVertexuse->ComputeUVPoint(sUV)` (SmCurveClass.cpp:15964,
/// `bOKToMakeUVTrimCurve = TRUE`) makes the missing UV trim curves of the vertex use's
/// edge use and its predecessor (`NormalizedEvaluate(.., bOKToMakeUVTrimCurve)`,
/// SmVertexuse.cpp:223-226) on the face's B-rep, so the edge use pass after it
/// (`pEU->GetUVTrimCurve(); NER(..)`, SmCurveClass.cpp:16092) and the interval
/// classification see them.
///
/// Every [`ClassGeometry`] and [`ClassGeometryMut`] method must be forwarded to
/// `inner` here, including any added later.
pub struct WithMadeTrimCurves<'t, O, R> {
    inner: R,
    trims: &'t [(O, Curve)],
}

impl<O: ClassObject, R: crate::reference::Reference> ClassGeometry<O> for WithMadeTrimCurves<'_, O, R>
where
    R::Target: ClassGeometry<O>,
{
    fn curve(&self, o: O) -> Option<&Curve> {
        match self.trims.iter().find(|(h, _)| *h == o) {
            Some((_, c)) => Some(c),
            None => self.inner.target().curve(o),
        }
    }
    fn intersect_curve(&self, o: O) -> Option<&Curve> {
        if self.trims.iter().any(|(h, _)| *h == o) {
            return None;
        }
        self.inner.target().intersect_curve(o)
    }
    fn surface(&self, o: O) -> Option<&Surface> {
        self.inner.target().surface(o)
    }
    fn volume(&self, o: O) -> Option<&crate::surface::volume::Volume> {
        self.inner.target().volume(o)
    }
    fn point(&self, o: O) -> Option<Point3> {
        self.inner.target().point(o)
    }
    fn classification_vertex_point(&self, vertex: O) -> Option<Point3> {
        self.inner.target().classification_vertex_point(vertex)
    }
    fn topology_zone_tol_3d(&self, object: O) -> Option<f64> {
        self.inner.target().topology_zone_tol_3d(object)
    }
    fn vertex_face_gap(&self, vertex: O, surface: &Surface, face: Option<O>) -> Option<f64> {
        self.inner.target().vertex_face_gap(vertex, surface, face)
    }
    fn topology_entity(&self, object: O) -> Option<(&Brep, EntityRef)> {
        self.inner.target().topology_entity(object)
    }
    fn topology_handle(&self, entity: EntityRef) -> Option<O> {
        self.inner.target().topology_handle(entity)
    }
    fn topology_handle_in(&self, brep: &Brep, entity: EntityRef) -> Option<O> {
        self.inner.target().topology_handle_in(brep, entity)
    }
    fn topology_intersector_mate(&self, ti: O, entity: O) -> Option<Option<O>> {
        self.inner.target().topology_intersector_mate(ti, entity)
    }
    fn brep_id(&self, brep: &Brep) -> Option<crate::topology::BrepId> {
        self.inner.target().brep_id(brep)
    }
    fn owner_entity(&self, owner: crate::geom::object::ObjectRef) -> Option<(&Brep, EntityRef)> {
        self.inner.target().owner_entity(owner)
    }
    fn owner_of(
        &self,
        owner: crate::geom::object::ObjectRef,
    ) -> Option<crate::geom::object::ObjectRef> {
        self.inner.target().owner_of(owner)
    }
}

impl<O: ClassObject, R: crate::reference::ReferenceMut> ClassGeometryMut<O> for WithMadeTrimCurves<'_, O, R>
where
    R::Target: ClassGeometryMut<O>,
{
    fn curve_mut(&mut self, o: O) -> Option<&mut Curve> {
        self.inner.target_mut().curve_mut(o)
    }
    fn topology_entity_mut(&mut self, o: O) -> Option<(&mut Brep, EntityRef)> {
        self.inner.target_mut().topology_entity_mut(o)
    }
}

/// The start of an `SmTemporaryChangeValue<SmObject*>(pSurface->m_pOwner, NULL)` scope
/// on the snapshot's face `f`: its surface loses its owner (so `GetFace()` finds no face
/// and the system zone tolerance applies), recorded on the B-rep
/// ([`Brep::begin_surface_owner_cleared`]); [`restore_surface_owner`] ends it.
fn clear_surface_owner(snapshot: &mut Brep, f: FaceId) -> Result<Option<fp2::RescueSurfaceOwner>> {
    let rescue = snapshot
        .face(f)?
        .surface
        .as_ref()
        .map(fp2::RescueSurfaceOwner::new);
    if let Some(s) = snapshot.face_mut(f)?.surface.as_mut() {
        s.set_owner(None);
    }
    snapshot.begin_surface_owner_cleared(f);
    Ok(rescue)
}

/// The end of a [`clear_surface_owner`] scope: the owner and face tolerance come back.
fn restore_surface_owner(
    snapshot: &mut Brep,
    f: FaceId,
    rescue: Option<fp2::RescueSurfaceOwner>,
) -> Result<()> {
    snapshot.end_surface_owner_cleared(f);
    if let (Some(rescue), Some(s)) = (rescue, snapshot.face_mut(f)?.surface.as_mut()) {
        rescue.restore(s);
    }
    snapshot.sync_face_surface_tolerance(f)
}

/// Build real ordered topology views; only handle identity is caller-specific.
/// UV computation uses the existing vertexuse port on the face's B-rep; the UV trim
/// curves it makes that `objects` cannot resolve are added to `made_trims`.
pub fn boundary_loops<O: ClassObject>(
    k: &Kernel,
    objects: &mut impl CurveOnClassifyBrep<O>,
    made_trims: &mut Vec<(O, Curve)>,
    face: FaceId,
    cached: bool,
) -> Result<Vec<BoundaryLoop<O>>> {
    let fu = fp2::upward_faceuse(objects.brep(), face)?
        .ok_or_else(|| SolidError::query(OP_CURVE, QueryFailure::FaceWithoutFaceuse))?;
    let loopuses = objects.brep().faceuse(fu)?.loopuses.clone();
    let mut loops = Vec::new();
    for lu in loopuses {
        let mut vertices = Vec::new();
        for vu in loopuse::vertexuses(objects.brep(), lu, None)? {
            let vu = vu.ok_or_else(|| {
                SolidError::query(OP_CURVE, QueryFailure::LoopuseWithoutVertexuse)
            })?;
            let b = objects.brep();
            let vertex = b
                .vertexuse(vu)?
                .vertex
                .ok_or_else(|| SolidError::query(OP_CURVE, QueryFailure::VertexuseWithoutVertex))?;
            let record = b.vertex(vertex)?;
            let (point, zone_tol_3d) = (record.point, record.tolerance);
            // Cached traversal supplies its own UV only for visited vertices.
            let uv = if cached {
                Point2::UNDEF
            } else {
                ignored(crate::topology::vertexuse::compute_uv_point(
                    k,
                    objects.brep_mut(),
                    vu,
                    true,
                ))?
                .unwrap_or(Point2::UNDEF)
            };
            vertices.push(BoundaryVertex {
                vertexuse: objects.vertexuse(vu),
                vertex: objects.vertex(vertex),
                uv,
                point,
                zone_tol_3d,
            });
        }
        let mut edges = Vec::new();
        for eu in loopuse::edgeuses(objects.brep(), lu, None, None)? {
            let edge = objects.brep().edgeuse(eu)?.edge.ok_or_else(|| {
                crate::error::Failure::new(OP_CURVE, QueryFailure::EdgeuseWithoutEdge)
                    .with_status(crate::error::SM_ERR_NULL_POINTER)
                    .into_error()
            })?;
            // the trim curve as of now: ComputeUVPoint above may have made it
            let (trim, owner) = eu1::uv_trim_curve(objects.brep(), eu)?;
            let trim_curve = match (trim, owner) {
                (Some(trim), Some(owner)) => {
                    let handle = objects.trim_curve(owner);
                    if objects.keeps_made_trim(eu)? && !made_trims.iter().any(|(h, _)| *h == handle)
                    {
                        made_trims.push((handle, trim.clone()));
                    }
                    Some(handle)
                }
                _ => None,
            };
            edges.push(BoundaryEdgeuse {
                edgeuse: objects.edgeuse(eu),
                edge: boundary_edge(k, objects, face, edge, false, false, None)?,
                trim_curve,
            });
        }
        loops.push(BoundaryLoop { vertices, edges });
    }
    Ok(loops)
}

/// `SmFace::CurveOnClassify`: splits the curve of `cc` into intervals at its
/// intersections with the face boundary (the trim curves of a 2D curve, else the face's
/// vertices and edges, redone once when the intersection changed the curve) and
/// classifies each interval in, out or on the face (by the interval end
/// classifications, or by point classification with `do_point_classify`). Returns
/// `pbOptModifiedCurve`: whether the curve was modified and the classification rebuilt.
///
/// Runs on a private copy of `b` (module Deviations); callers that can lend the face's
/// B-rep mutably use [`curve_on_classify_mut`].
///
/// # Errors
///
/// [`SolidError::Unported`]: the boundary intersections and interval classification (see
/// the module Deviations); `SM_ERR` when the trim boundary intersection fails;
/// [`SolidError::InvalidInput`] for a classification without (resolvable) curve or an
/// unresolvable target loop.
#[allow(clippy::fn_params_excessive_bools)] // upstream's SmBoolean arguments
pub fn curve_on_classify<O: ClassObject>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    objects: &impl CurveOnClassifyObjects<O>,
    do_point_classify: bool,
    cc: &mut CurveClassification<O>,
    has_big_gaps: bool,
    do_check_3d: bool,
    uv_space_okay: bool,
) -> Result<bool> {
    curve_on_classify_cached(
        k,
        b,
        f,
        objects,
        do_point_classify,
        cc,
        has_big_gaps,
        do_check_3d,
        uv_space_okay,
        &mut CurveOnClassifyCache::default(),
    )
}

/// The same classification with explicit query state (the private copy of `b` it runs
/// on), shared by the healer's seam directions and retained even when the
/// classification returns an error.
#[allow(clippy::fn_params_excessive_bools)] // upstream's SmBoolean arguments
pub fn curve_on_classify_cached<O: ClassObject>(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    objects: &impl CurveOnClassifyObjects<O>,
    do_point_classify: bool,
    cc: &mut CurveClassification<O>,
    has_big_gaps: bool,
    do_check_3d: bool,
    uv_space_okay: bool,
    cache: &mut CurveOnClassifyCache,
) -> Result<bool> {
    if cache.snapshot.is_none() {
        k.work_counters.add_classification_snapshot();
    }
    curve_on_classify_mut(
        k,
        f,
        &mut SnapshotObjects::new(objects, b, cache.snapshot(b)),
        do_point_classify,
        cc,
        has_big_gaps,
        do_check_3d,
        uv_space_okay,
    )
}

/// [`curve_on_classify`] on the face's own B-rep (`objects`' [`FaceBrep::brep`]): the
/// UV trim curves `ComputeUVPoint` / `GetOrCreateUVTrimCurve` make, the gap caches
/// `GetVertexFaceGap` / `GetMaxEdgeFaceGap` fill, the trimmed surface cache and the
/// tolerance growth it brings, and the edits of `ClassifyFaceInterval`'s face queries
/// stay on that B-rep, made in upstream's order.
///
/// # Errors
///
/// As [`curve_on_classify`].
#[allow(clippy::fn_params_excessive_bools)] // upstream's SmBoolean arguments
pub fn curve_on_classify_mut<O: ClassObject>(
    k: &Kernel,
    f: FaceId,
    objects: &mut impl CurveOnClassifyBrep<O>,
    do_point_classify: bool,
    cc: &mut CurveClassification<O>,
    has_big_gaps: bool,
    do_check_3d: bool,
    uv_space_okay: bool,
) -> Result<bool> {
    curve_on_classify_mut_with_seams(
        k,
        f,
        objects,
        do_point_classify,
        cc,
        has_big_gaps,
        do_check_3d,
        uv_space_okay,
        None,
    )
}

/// Not upstream: whether face `f` has a seam edge (an edge with the face on both sides,
/// [`crate::topology::edge::face_on_both_sides`]); `None` where its edges cannot be read,
/// so the vertices and edges test for themselves as before.
pub(crate) fn face_has_seam(k: &Kernel, b: &Brep, f: FaceId) -> Option<bool> {
    let mut seam = false;
    for e in face_edges(b, f, false, None).ok()? {
        k.work_counters.add_seam_test();
        seam = seam || crate::topology::edge::face_on_both_sides(b, e, f).ok()?;
    }
    Some(seam)
}

/// Not upstream: [`curve_on_classify_mut`] told whether face `f` has a seam edge
/// ([`face_has_seam`]; `None`: not known, and every edge and vertex is asked as in
/// [`curve_on_classify_mut`]). A face's seam is one of its own edges, and a pole's edges
/// are all seams, so on a face without one no edge is a seam and no vertex a pole: their
/// tests are skipped instead of each asking again (#18705). The classification's earlier
/// hint is restored before returning.
///
/// # Errors
///
/// As [`curve_on_classify_mut`].
#[allow(clippy::fn_params_excessive_bools, clippy::too_many_arguments)]
pub fn curve_on_classify_mut_with_seams<O: ClassObject>(
    k: &Kernel,
    f: FaceId,
    objects: &mut impl CurveOnClassifyBrep<O>,
    do_point_classify: bool,
    cc: &mut CurveClassification<O>,
    has_big_gaps: bool,
    do_check_3d: bool,
    uv_space_okay: bool,
    face_has_seam_known: Option<bool>,
) -> Result<bool> {
    curve_on_classify_mut_with_seams_and_own_edge(
        k,
        f,
        objects,
        do_point_classify,
        cc,
        has_big_gaps,
        do_check_3d,
        uv_space_okay,
        face_has_seam_known,
        None,
    )
}

/// [`curve_on_classify_mut_with_seams`], when the curve being classified is already known to be
/// boundary edge `own_edge` of face `f` (as in a coincident face-pair intersection). Restricting
/// the self-classification of `own_edge` on its own face to `own_edge`, its endpoints, and edges
/// of `f` adjacent to those endpoints preserves tangent-corner overlaps while preventing an
/// unrelated vertex or parallel edge of `f` across a narrow `(1e-5, 2e-5]` gap from falsely
/// splitting `own_edge` on its own face. A point or a range of `own_edge` on such an adjacent
/// edge that lies in their run to the vertex they share, proved within the tolerance, is
/// their contact at that vertex ([`crate::intersect::curve_class::shared_vertex_run`],
/// #15417): the classification names `own_edge` for this run, and its earlier value is
/// restored before returning.
#[allow(clippy::fn_params_excessive_bools, clippy::too_many_arguments)]
pub(crate) fn curve_on_classify_mut_with_seams_and_own_edge<O: ClassObject>(
    k: &Kernel,
    f: FaceId,
    objects: &mut impl CurveOnClassifyBrep<O>,
    do_point_classify: bool,
    cc: &mut CurveClassification<O>,
    has_big_gaps: bool,
    do_check_3d: bool,
    uv_space_okay: bool,
    face_has_seam_known: Option<bool>,
    own_edge: Option<EdgeId>,
) -> Result<bool> {
    let earlier = cc.seam_hint();
    cc.set_seam_hint(face_has_seam_known.map(|s| (objects.face(f), s)));
    // the own edge is named for this run: its run along a neighbour edge to the vertex
    // they share is their contact at that vertex (`curve_class::shared_vertex_run`)
    let earlier_own = cc.own_edge();
    cc.set_own_edge(own_edge.map(|e| objects.edge(e)));
    let result = curve_on_classify_body(
        k,
        f,
        objects,
        do_point_classify,
        cc,
        has_big_gaps,
        do_check_3d,
        uv_space_okay,
        own_edge,
    );
    cc.set_seam_hint(earlier);
    cc.set_own_edge(earlier_own);
    result
}

/// The body of [`curve_on_classify_mut_with_seams`].
#[allow(clippy::fn_params_excessive_bools, clippy::too_many_arguments)]
fn curve_on_classify_body<O: ClassObject>(
    k: &Kernel,
    f: FaceId,
    objects: &mut impl CurveOnClassifyBrep<O>,
    do_point_classify: bool,
    cc: &mut CurveClassification<O>,
    has_big_gaps: bool,
    do_check_3d: bool,
    uv_space_okay: bool,
    own_edge: Option<EdgeId>,
) -> Result<bool> {
    // init output
    reset_classification(k, cc)?;
    cc.set_face(Some(objects.face(f)));
    cc.set_native_material_contacts(!has_big_gaps);
    let mut modified = false;
    // the UV trim curves made by the trim boundary intersection's ComputeUVPoint calls
    // that `objects` cannot resolve (see WithMadeTrimCurves)
    let mut made_trims: Vec<(O, Curve)> = Vec::new();

    // for two iterations to allow the surf/surf/surf intersection heuristic a chance to
    // update curve and edge shapes.
    for ii in 0..2 {
        // skip 2nd classification when its not needed else set up for DoOver
        if ii > 0 {
            if cc.is_curve_current() {
                continue;
            }
            modified = true;
            reset_classification(k, cc)?;
        }

        let curve = classification_curve(&*objects, cc)?;
        if curve.dim() == 2 {
            // 2D Curve branch - work in surface's uv space directly on the Face's UVcurves
            cc.set_surface1(objects.face_surface(f));
            match intersect_ts_bound(k, objects, &mut made_trims, cc, f, do_check_3d) {
                Ok(()) => {}
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => return Err(boundary_not_intersected(e)),
            }
        } else {
            // 3D Curve Branch
            // 1st intersect face vertices with the curve
            let tgt_loops = cc
                .tgt_loops()
                .iter()
                .map(|&o| {
                    objects
                        .loop_id(o)
                        .ok_or_else(|| null(OP_CURVE, "unresolvable target loop"))
                })
                .collect::<Result<Vec<_>>>()?;
            let own_endpoints = if let Some(e) = own_edge.filter(|_| !cc.tgt_loops_only()) {
                let (v0, v1) = crate::topology::edge::start_end_vertices(objects.brep(), e)?;
                let mut vs = Vec::with_capacity(2);
                if let Some(v) = v0 {
                    vs.push(v);
                }
                if let Some(v) = v1 {
                    if !vs.contains(&v) {
                        vs.push(v);
                    }
                }
                Some((e, vs))
            } else {
                None
            };
            let vertices = if let Some((_, ref vs)) = own_endpoints {
                vs.clone()
            } else {
                face_vertices(objects.brep(), f, cc.tgt_loops_only(), Some(&tgt_loops))?
            };
            if objects.classify_surface(f)?.is_none() {
                return Err(null(OP_CURVE, "face without surface"));
            }
            // bHasBigGaps: each vertex's GetVertexuseOfFace(pFace)->GetVertexFaceGap()
            // (pFace is this face, set on the classification above)
            let gaps = if has_big_gaps {
                let source_zone = src_zone_tol_3d_of(k, Some(cc));
                let brep_xsect = if cc.doing_fillets() {
                    Some(crate::topology::vertex::corner::xsect_tol_3d_of_brep(
                        k,
                        objects.brep(),
                    ))
                } else {
                    None
                };
                // IntersectVertices reads them with the surface's owner cleared
                // (SmTemporaryChangeValue on m_pOwner), so a surface cache made for
                // them is a standalone one
                let rescue = clear_surface_owner(objects.brep_mut(), f)?;
                let mut gaps = Ok(Vec::new());
                for &v in &vertices {
                    let v_zone = objects.brep().vertex(v).map_or(0.0, |r| r.tolerance);
                    let summed = crate::geom::tol::xsect_tol_3d_from_zones(k, v_zone, source_zone);
                    let mut tol_floor = source_zone.min(summed);
                    if let Some(bx) = brep_xsect {
                        tol_floor = tol_floor.min(bx);
                    }
                    let gap_res =
                        match certified_vertex_face_gap_below(k, objects.brep(), v, f, tol_floor) {
                            Ok(Some(upper)) => Ok(Some(upper)),
                            Ok(None) => vertex_face_gap_length(k, objects.brep_mut(), v, f),
                            Err(e) => Err(e),
                        };
                    match gap_res {
                        Ok(gap) => {
                            if let Ok(g) = gaps.as_mut() {
                                g.push((objects.vertex(v), gap));
                            }
                        }
                        Err(e) => {
                            gaps = Err(e);
                            break;
                        }
                    }
                }
                restore_surface_owner(objects.brep_mut(), f, rescue)?;
                gaps?
            } else {
                Vec::new()
            };
            let vertices = vertices
                .iter()
                .map(|&v| objects.vertex(v))
                .collect::<Vec<_>>();
            // (an evaluation copy of the face's surface: the classification below edits
            // through `objects`; the copy keeps the owner, so the face tolerance)
            let surface = objects
                .classify_surface(f)?
                .ok_or_else(|| null(OP_CURVE, "face without surface"))?
                .clone_for_evaluation()?;
            // the surf/surf/surf block's edits (sm_SetXSectCurveThroughPoint on the
            // classification curve, the vertices' edge uses' UV trim curves) are made
            let mut geometry = WithVertexFaceGaps {
                inner: &mut *objects,
                gaps,
            };
            cc.intersect_vertices_mut(k, &mut geometry, &vertices, &surface, has_big_gaps, true)?;

            // 2nd intersect face edges with the curve
            let edges = if let Some((own_e, ref vs)) = own_endpoints {
                let all_edges =
                    face_edges(objects.brep(), f, cc.tgt_loops_only(), Some(&tgt_loops))?;
                let mut kept = Vec::new();
                for e in all_edges {
                    if e == own_e {
                        kept.push(e);
                        continue;
                    }
                    let (a, b) = crate::topology::edge::start_end_vertices(objects.brep(), e)?;
                    if a.is_some_and(|v| vs.contains(&v)) || b.is_some_and(|v| vs.contains(&v)) {
                        kept.push(e);
                    }
                }
                kept
            } else {
                face_edges(objects.brep(), f, cc.tgt_loops_only(), Some(&tgt_loops))?
            };
            intersect_edges(k, objects, cc, &edges, f, has_big_gaps)?;
        }
    }

    // 2. classify each interval relative to the face
    let src_zone_tol_3d = src_zone_tol_3d_of(k, Some(cc));
    let face_handle = objects.face(f);
    for ii in 0..cc.size() {
        let degenerate = classification_curve(&*objects, cc)?.is_degenerate(k, EFF_ZERO, None)?;
        let ivl = cc.at_mut(ii)?;

        // set Face_BackPtr and SrcZoneTol3d values in interval's PointClassifications
        for p in [&mut ivl.start, &mut ivl.mid, &mut ivl.end] {
            p.set_face(Some(face_handle));
            p.set_src_zone_tol_3d(src_zone_tol_3d);
        }

        // when curve is degenerate
        if degenerate {
            ivl.mid = ivl.start;
            ivl.end = ivl.start;
        }

        // low work - go to next interval
        if !do_point_classify
            && ivl.start.point_class() == PointClassType::Unknown
            && ivl.end.point_class() == PointClassType::Unknown
        {
            continue;
        }

        // WR-305: an interval running along a boundary edge between two points on it is
        // on that edge (straight pieces by their ends, curved ones by `curve_runs_along`)
        if let Some(raise) = cc.classify_edge_interval(k, &*objects, ii)? {
            // Not upstream (#18065): the interval runs along the edge at the certified distance
            // the classification found; raised on the face's B-rep (cascading to its
            // vertices) it is on the edge, else left for the face classification. Later
            // intervals on that edge see the raised tolerance (module docs)
            let edge = match objects.topology_entity(raise.edge) {
                Some((b, EntityRef::Edge(e))) if core::ptr::eq(b, objects.brep()) => Some(e),
                _ => None,
            };
            if let Some(e) = edge {
                crate::topology::edge::set_tolerance(
                    objects.brep_mut(),
                    e,
                    raise.tolerance,
                    true,
                    true,
                )?;
                cc.set_edge_interval(&raise)?;
            }
        }

        // classify the interval - avoiding point classification if possible
        if cc.at(ii)?.mid.point_class() == PointClassType::Unknown {
            cc.classify_face_interval_mut(
                k,
                &mut WithMadeTrimCurves {
                    inner: &mut *objects,
                    trims: made_trims.as_slice(),
                },
                ii,
                do_point_classify,
                face_handle,
                None,
                uv_space_okay,
                None,
            )?;
        }
    }
    Ok(modified)
}

/// The curve of `cc` (`GetCurve()`, which upstream dereferences).
fn classification_curve<'o, O: ClassObject>(
    objects: &'o impl CurveOnClassifyObjects<O>,
    cc: &CurveClassification<O>,
) -> Result<&'o Curve> {
    cc.curve()
        .and_then(|c| objects.curve(c))
        .ok_or_else(|| null(OP_CURVE, "classification without curve"))
}

/// `SmCurveClassification::ReSet()` with its defaults.
fn reset_classification<O: ClassObject>(k: &Kernel, cc: &mut CurveClassification<O>) -> Result<()> {
    cc.reset(k, &ResetOptions::default())
}

/// The face boundary's intersection with the 2D classification curve failed with `e`:
/// upstream's `SM_ERR`, with `e` kept as the cause. Its own class is `failed`
/// ([`SolidError::kind`]); whether it is a defect or a refusal is decided by its cause
/// ([`SolidError::is_defect`] and [`SolidError::is_refusal`] follow the chain).
pub fn boundary_not_intersected(e: SolidError) -> SolidError {
    crate::error::Failure::new(OP_CURVE, QueryFailure::BoundaryNotIntersected)
        .caused_by(e)
        .into_error()
}

/// `SmCurveClassification::IntersectTSBound(this, bDoCheck3d)`, on the face's B-rep
/// (see [`WithMadeTrimCurves`]).
pub fn intersect_ts_bound<O: ClassObject>(
    k: &Kernel,
    objects: &mut impl CurveOnClassifyBrep<O>,
    made_trims: &mut Vec<(O, Curve)>,
    cc: &mut CurveClassification<O>,
    face: FaceId,
    do_check_3d: bool,
) -> Result<()> {
    if objects.classify_surface(face)?.is_none() {
        return Err(SolidError::query(
            OP_CURVE,
            QueryFailure::FaceWithoutSurface,
        ));
    }
    // Face->surface and TrimCache: smsurf_GetSurfaceCache(pSurface) (made on the
    // face's B-rep); NER of a surface cache that is not a trimmed one
    let lease = face_surface_cache(k, objects.brep_mut(), face)?;
    if !lease.trimmed {
        lease.release();
        return Err(SolidError::query(OP_CURVE, QueryFailure::NoTrimmedCache));
    }
    // the cached branch reads the vertex uses' UV points from the cache
    let base = lease.cache.base();
    let cached = !base.face_was_modified
        && base.have_t_surface_cache
        && base.face_containment_done != FaceContainment::NotDone;
    let result = boundary_loops(k, objects, made_trims, face, cached).and_then(|loops| {
        let visits = {
            let surface = objects
                .classify_surface(face)?
                .ok_or_else(|| SolidError::query(OP_CURVE, QueryFailure::FaceWithoutSurface))?;
            let objects_r = &*objects;
            let cache_handle = |h: EntityRef| match h {
                EntityRef::Vertexuse(vu) => Some(objects_r.vertexuse(vu)),
                EntityRef::Edgeuse(eu) => Some(objects_r.edgeuse(eu)),
                _ => None,
            };
            let boundary = BoundaryFace {
                surface,
                loops: &loops,
                cache: &lease.cache,
                cache_handle: &cache_handle,
            };
            let geometry = WithMadeTrimCurves {
                inner: objects_r,
                trims: made_trims.as_slice(),
            };
            match cc.ts_bound_cached_visits(k, &geometry, &boundary)? {
                // no up-to-date trimmed cache: every vertex use and edge use of the face
                None => None,
                // no work - curve is outside of the domain of the surface
                Some(visits) if visits.no_nodes => return Ok(()),
                Some(visits) => Some(visits),
            }
        };
        if let Some(visits) = visits {
            return cached_ts_bound(k, objects, made_trims, cc, face, visits, do_check_3d);
        }
        // no up-to-date trimmed cache: every vertex use and edge use of the face
        for lp in loops {
            for vertex in lp.vertices {
                ts_bound_vertex(k, &*objects, made_trims, cc, face, vertex, do_check_3d)?;
            }
            for edgeuse in lp.edges {
                ts_bound_edgeuse(k, objects, made_trims, cc, face, edgeuse, false)?;
            }
        }
        Ok(())
    });
    lease.release();
    result
}

/// One vertex use of `IntersectTSBound` ([`CurveClassification::ts_bound_vertex`]), read
/// on the face's B-rep.
fn ts_bound_vertex<O: ClassObject>(
    k: &Kernel,
    objects: &impl CurveOnClassifyBrep<O>,
    made_trims: &[(O, Curve)],
    cc: &mut CurveClassification<O>,
    face: FaceId,
    vertex: BoundaryVertex<O>,
    do_check_3d: bool,
) -> Result<()> {
    let surface = objects
        .classify_surface(face)?
        .ok_or_else(|| SolidError::query(OP_CURVE, QueryFailure::FaceWithoutSurface))?;
    cc.ts_bound_vertex(
        k,
        &WithMadeTrimCurves {
            inner: objects,
            trims: made_trims,
        },
        surface,
        vertex,
        do_check_3d,
    )
}

/// One edge use of `IntersectTSBound`: its hits with the classification curve are found
/// reading the face's B-rep ([`CurveClassification::ts_bound_edgeuse_hits`]; `cached`:
/// the up-to-date trimmed cache branch) and inserted through it
/// ([`CurveClassification::insert_edgeuse_hits_mut`]), so the insertion's edits are made
/// there as upstream makes them on the face's B-rep: an edge-end vertex whose tolerance
/// is below its edge's is raised to it (`SmVertex::SetTolerance`), and a hit with large
/// gaps is refined onto the surfaces (`sm_RefineCCIToSurfaces`).
fn ts_bound_edgeuse<O: ClassObject>(
    k: &Kernel,
    objects: &mut impl CurveOnClassifyBrep<O>,
    made_trims: &[(O, Curve)],
    cc: &mut CurveClassification<O>,
    face: FaceId,
    edgeuse: BoundaryEdgeuse<O>,
    cached: bool,
) -> Result<()> {
    let hits = {
        let surface = objects
            .classify_surface(face)?
            .ok_or_else(|| SolidError::query(OP_CURVE, QueryFailure::FaceWithoutSurface))?;
        cc.ts_bound_edgeuse_hits(
            k,
            &WithMadeTrimCurves {
                inner: &*objects,
                trims: made_trims,
            },
            surface,
            edgeuse,
            cached,
        )?
    };
    cc.insert_edgeuse_hits_mut(
        k,
        &mut WithMadeTrimCurves {
            inner: &mut *objects,
            trims: made_trims,
        },
        hits,
    )
}

/// The traversals of `IntersectTSBound`'s up-to-date trimmed cache branch, under its
/// context mark (`SmNewMarkAndLock`): the vertex uses, then the edge uses, whose
/// `GetOrCreateUVTrimCurve` makes a missing UV trim curve on the face's B-rep (status
/// ignored, `SE`) and whose edge tolerance is read when it is visited.
fn cached_ts_bound<O: ClassObject>(
    k: &Kernel,
    objects: &mut impl CurveOnClassifyBrep<O>,
    made_trims: &mut Vec<(O, Curve)>,
    cc: &mut CurveClassification<O>,
    face: FaceId,
    visits: crate::intersect::curve_class::p9::CachedVisits<O>,
    do_check_3d: bool,
) -> Result<()> {
    // the face's edge uses behind the handles
    let b = objects.brep();
    let fu = fp2::upward_faceuse(b, face)?
        .ok_or_else(|| SolidError::query(OP_CURVE, QueryFailure::FaceWithoutFaceuse))?;
    let mut ids = Vec::new();
    for &lu in &b.faceuse(fu)?.loopuses {
        for eu in loopuse::edgeuses(b, lu, None, None)? {
            let edge = b.edgeuse(eu)?.edge.ok_or_else(|| {
                crate::error::Failure::new(OP_CURVE, QueryFailure::EdgeuseWithoutEdge)
                    .with_status(crate::error::SM_ERR_NULL_POINTER)
                    .into_error()
            })?;
            ids.push((objects.edgeuse(eu), eu, edge));
        }
    }

    // increment the mark on the context by 1
    let _mark_lock = k.context.claim_mark(crate::geom::context::ALL_MARKS);
    for vertex in visits.vertices {
        ts_bound_vertex(k, &*objects, made_trims, cc, face, vertex, do_check_3d)?;
    }
    for mut edgeuse in visits.edgeuses {
        let &(_, eu, edge) = ids
            .iter()
            .find(|(h, _, _)| *h == edgeuse.edgeuse)
            // the caller's adapter named a visited edge use the face's loops do not hold
            .ok_or_else(|| {
                SolidError::intersect(
                    OP_CURVE,
                    crate::error::intersect::IntersectFailure::CacheItemNotOnBoundary,
                )
            })?;
        // get/create the UVCurve for this Edgeuse
        if edgeuse.trim_curve.is_none() {
            let fetch = crate::topology::edgeuse::p3::get_or_create_uv_trim_curve(
                k,
                objects.brep_mut(),
                eu,
                false,
                false,
                true,
            )?;
            // SE: a failed status is only reported
            let _ = fetch.status;
            if let (Some(trim), Some(owner)) = eu1::uv_trim_curve(objects.brep(), eu)? {
                let handle = objects.trim_curve(owner);
                if objects.keeps_made_trim(eu)? && !made_trims.iter().any(|(h, _)| *h == handle) {
                    made_trims.push((handle, trim.clone()));
                }
                edgeuse.trim_curve = Some(handle);
            }
        }
        // SmTol::GetZoneTol3d(pE) as it is now
        edgeuse.edge = boundary_edge(k, objects, face, edge, false, false, None)?;
        ts_bound_edgeuse(k, objects, made_trims, cc, face, edgeuse, true)?;
    }
    Ok(())
}

/// `SmFace::GetEdges(SmTArray&, NULL, bTgtLoopsOnly, pOptTgtLoops)`.
fn face_edges(
    b: &Brep,
    f: FaceId,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, tgt_loops_only, tgt_loops)
}

/// `SmCurveClassification::IntersectEdges(edges, *this, bHasBigGaps)`, its gap reads on
/// the face's B-rep.
pub fn intersect_edges<O: ClassObject>(
    k: &Kernel,
    objects: &mut impl CurveOnClassifyBrep<O>,
    cc: &mut CurveClassification<O>,
    edges: &[EdgeId],
    face: FaceId,
    has_big_gaps: bool,
) -> Result<()> {
    if objects.classify_surface(face)?.is_none() {
        return Err(SolidError::query(
            OP_CURVE,
            QueryFailure::FaceWithoutSurface,
        ));
    }
    // IntersectEdges reads the edge/face gaps with the surface's owner cleared
    // (SmTemporaryChangeValue on m_pOwner)
    let seam_free = cc.face_known_seam_free();
    let big_gap_source_zone = has_big_gaps.then(|| src_zone_tol_3d_of(k, Some(cc)));
    let rescue = clear_surface_owner(objects.brep_mut(), face)?;
    let mut views = Ok(Vec::new());
    for &edge in edges {
        match boundary_edge(
            k,
            objects,
            face,
            edge,
            has_big_gaps,
            seam_free,
            big_gap_source_zone,
        ) {
            Ok(view) => {
                if let Ok(v) = views.as_mut() {
                    v.push(view);
                }
            }
            Err(e) => {
                views = Err(e);
                break;
            }
        }
    }
    let views = match views {
        Ok(v) => v,
        Err(e) => {
            restore_surface_owner(objects.brep_mut(), face, rescue)?;
            return Err(e);
        }
    };
    // the owner stays cleared over the edge loop, as upstream's SmTemporaryChangeValue;
    // the insertions refine and edit the curves through the mutable adapter
    // (bUVSpaceOkay is TRUE: the surface lifts no 2D source)
    let r = cc.intersect_edges_mut(
        k,
        objects,
        &views,
        None,
        IntersectEdgesOptions {
            has_big_gaps,
            ..IntersectEdgesOptions::default()
        },
    );
    restore_surface_owner(objects.brep_mut(), face, rescue)?;
    r
}
