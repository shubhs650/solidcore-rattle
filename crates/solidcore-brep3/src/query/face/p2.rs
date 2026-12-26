// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::p2::*;
pub(crate) use ::solidcore_geometry4::query::face::p2::*;
pub(crate) use ::solidcore_geometry6::query::face::p2::*;
pub(crate) use ::solidcore_geometry8::query::face::p2::*;
pub(crate) use ::solidcore_brep1::query::face::p2::*;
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
use crate::topology::proto_topology::ProtoVertex;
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

/// Methods of [`FaceVertexIndex`] that need more than its own crate has.
pub trait FaceVertexIndexInBrep3: Sized {
    fn new(b: &Brep, f: FaceId) -> Option<Self>;
}

impl FaceVertexIndexInBrep3 for FaceVertexIndex {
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
pub fn classification_builds_tree(b: &Brep, f: FaceId) -> Result<bool> {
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
pub fn vertex_face_gap_length(k: &Kernel, b: &mut Brep, v: VertexId, f: FaceId) -> Result<Option<f64>> {
    let Some(vu) = crate::topology::vertex::vertexuse_of_face(b, v, Some(f))? else {
        return Ok(None);
    };
    Ok(Some(
        crate::topology::vertexuse::vertex_face_gap(k, b, vu, false)?.map_or(0.0, |g| g.gap_3d),
    ))
}

/// Attempts to certify `vertex_face_gap <= tol_floor` (exact single-point bound) on a
/// procedural surface via its certified B-spline net so `vertex_big_gap_tolerance`
/// (`gap > tolerance`) is proven false without solving exact `S`.
pub fn certified_vertex_face_gap_below(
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
pub fn sampled_edge_face_gap_below_on_net(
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

/// Not upstream: for a seam of `face` (the face on both sides of `edge`), its two ends
/// that bound material: a vertex that is no pole of the face
/// ([`crate::topology::vertex::inside_face`]), with its point and tolerance
/// (docs/booleans.md, "Seams and poles"). `None` for an edge that is no seam.
pub fn seam_ends(k: &Kernel, b: &Brep, edge: EdgeId, face: FaceId) -> Result<Option<SeamEnds>> {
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

/// The start of an `SmTemporaryChangeValue<SmObject*>(pSurface->m_pOwner, NULL)` scope
/// on the snapshot's face `f`: its surface loses its owner (so `GetFace()` finds no face
/// and the system zone tolerance applies), recorded on the B-rep
/// ([`Brep::begin_surface_owner_cleared`]); [`restore_surface_owner`] ends it.
pub fn clear_surface_owner(snapshot: &mut Brep, f: FaceId) -> Result<Option<fp2::RescueSurfaceOwner>> {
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
pub fn restore_surface_owner(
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

/// `SmCurveClassification::ReSet()` with its defaults.
pub fn reset_classification<O: ClassObject + 'static>(k: &Kernel, cc: &mut CurveClassification<O>) -> Result<()> {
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

/// `SmFace::GetEdges(SmTArray&, NULL, bTgtLoopsOnly, pOptTgtLoops)`.
pub fn face_edges(
    b: &Brep,
    f: FaceId,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, tgt_loops_only, tgt_loops)
}
