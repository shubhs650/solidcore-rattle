// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::p2::*;
pub(crate) use ::solidcore_geometry4::query::face::p2::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::point_set::PointContainment;
use crate::geom::tree::{NodeClass, NodeData};
use crate::intersect::curve_class::p1::{src_zone_tol_3d_of, CurveClassification};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::query::r#loop::UvContainment;
use crate::surface::surface::{Surface, SurfaceKind, TrimCacheSlot};
use crate::surface::surface_cache::p1::{FaceContainment, SurfaceCache, SurfaceCacheState};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};

/// A face of a B-rep as the owning face of its surface's trimmed surface cache
/// ([`CacheFace`]: what `SmTrimSrfCache` reads through `GetFace()`). Handles are
/// [`EntityRef`]s; the B-rep is borrowed mutably because `CreateUVTrimCurves` and
/// `ComputeUVPoint` attach UV trim curves and the classification may too.
#[derive(Debug)]
pub struct BrepCacheFace<'a> {
    /// The B-rep holding the face.
    pub b: &'a mut Brep,
    /// The face.
    pub f: FaceId,
}

/// A face surface's cache as `smsurf_GetSurfaceCache` hands it out
/// ([`face_surface_cache`]).
#[derive(Debug)]
pub struct FaceSurfaceCache {
    /// The cache. Its handles are the face's topology ([`EntityRef`]); the surface's
    /// own handle is the face.
    pub cache: TrimSrfCache<EntityRef>,
    /// Whether [`FaceSurfaceCache::cache`] is the surface's trimmed surface cache
    /// (`SM_OC_TRIMSRF`), else the surface cache (`SM_OC_SURFACE`) the lookup falls back
    /// to when no trimmed cache could be made, wrapped as one
    /// ([`TrimSrfCache::from_base`]).
    pub trimmed: bool,
    /// Whether the cache was taken out of the surface's cache slot (the surface's own
    /// trimmed cache, put back by [`FaceSurfaceCache::release`]).
    pub kept: bool,
}

impl FaceSurfaceCache {
    /// Ends the use of the cache: the surface's own trimmed cache goes back into its
    /// cache slot (shared with every copy of the surface), with what the use did to it
    /// (a tree built on demand, a face containment computed); any other cache is
    /// dropped.
    pub fn release(self) {
        if self.kept {
            Surface::store_trim_cache(self.cache);
        }
    }

    pub fn discard(self) {
        if self.kept {
            self.cache.base().surface().delete_trim_cache();
        }
    }
}

/// [`face_surface_cache`] where it reuses the trimmed cache face `f`'s surface keeps as it
/// is, which writes nothing to `b`: that cache, taken out of the slot as
/// [`face_surface_cache`] takes it (the same steps: its surface adopts the face surface's
/// owner, `kept`), else `None` with the slot untouched (no cache kept, one in use, or one
/// the lookup deletes and makes again: a face modified while the B-rep is not edited).
/// Not upstream: lets a query on a B-rep lent copy on write
/// ([`crate::topology::BrepEdit`]) ask for the write only where the lookup makes one.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a face without surface (as [`face_surface_cache`]); those of
/// the surface copies.
pub fn stored_face_surface_cache(b: &Brep, f: FaceId) -> Result<Option<FaceSurfaceCache>> {
    let face_surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::query(OP_CACHE_FACE, QueryFailure::FaceWithoutSurface))?;
    let cleared = b.is_surface_owner_cleared(f);
    let editing = b.editing_enabled();
    // `surface_cache_of_face`'s test for reusing the stored cache as it is
    if !face_surface
        .stored_trim_cache_is(|cache| !(cache.base().face_was_modified && !cleared && !editing))
    {
        return Ok(None);
    }
    // from here `surface_cache_of_face`'s steps for a stored cache it reuses
    let surface = face_surface.clone_for_evaluation()?;
    let mut standalone = surface.clone_for_evaluation()?;
    if cleared {
        let _ = standalone.set_owner(None::<crate::geom::object::ObjectRef>);
    }
    let TrimCacheSlot::Stored(mut cache) = surface.take_trim_cache() else {
        return Ok(None);
    };
    cache
        .base_mut()
        .surface_mut()
        .adopt_owner_of(if cleared { &standalone } else { &surface });
    Ok(Some(FaceSurfaceCache {
        cache: *cache,
        trimmed: true,
        kept: true,
    }))
}

/// Whether [`face_cache_tree`] builds the tree of `base`: it has none, or its surface
/// belongs to a face whose boundary is not in the tree yet and no build is under way.
pub fn tree_needs_build(base: &SurfaceCache<EntityRef>) -> Result<bool> {
    Ok(base.tree().is_none()
        || (!base.have_t_surface_cache
            && base.surface().face()?.is_some()
            && base.face_containment_done != FaceContainment::UnderConstruction))
}

// ---- co-ported topology access ----------------------------------------------------------

/// `SmFace::GetVertices(SmTArray&, NULL, bTgtLoopsOnly, pOptTgtLoops)`
/// ([`crate::topology::face::p4::vertices`] without attribute filter): the vertices of the loop uses of the upward face use
/// selected as [`eu1::faceuse_loopuses`] selects them ([`loopuse::vertices`]: the vertex
/// of a vertex loop use, else the distinct start vertices of its edge uses in CCW
/// order), appended (a vertex shared by two loops is listed twice). None without face
/// use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`] and [`loopuse::vertices`];
/// [`SolidError::InvalidInput`] for a vertex use without vertex (upstream dereferences
/// it).
pub fn face_vertices(
    b: &Brep,
    f: FaceId,
    tgt_loops_only: bool,
    tgt_loops: Option<&[LoopId]>,
) -> Result<Vec<VertexId>> {
    crate::topology::face::p4::vertices(b, f, None, tgt_loops_only, tgt_loops)
}

/// A copy of `surface` with out-of-bounds evaluation enabled, when it is an
/// `SmBSplineSurface` (B-spline, plane, surface of revolution) without it; `None`
/// when nothing changes (`SmTemporaryChangeValue` on `GetOutOfBoundsEnabled()`).
pub fn with_out_of_bounds_enabled(surface: &Surface) -> Result<Option<Surface>> {
    let enabled = match surface.kind() {
        SurfaceKind::BSpline(s) => s.is_out_of_bounds_enabled(),
        SurfaceKind::ProceduralBlend(pb) => {
            let s = pb.net();
            s.is_out_of_bounds_enabled()
        }
        SurfaceKind::BallPatch(bp) => {
            let s = bp.net();
            s.is_out_of_bounds_enabled()
        }
        SurfaceKind::Plane(p) => p.base().is_out_of_bounds_enabled(),
        SurfaceKind::Cone(s) => s.rev().base().is_out_of_bounds_enabled(),
        SurfaceKind::Sphere(s) => s.base().base().is_out_of_bounds_enabled(),
        SurfaceKind::Torus(s) => s.base().base().is_out_of_bounds_enabled(),
        SurfaceKind::SurfOfRevolution(s) => s.base().is_out_of_bounds_enabled(),
        SurfaceKind::SurfOfExtrusion(s) => s.base().is_out_of_bounds_enabled(),
        SurfaceKind::OffsetSurface(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_) => {
            return Ok(None);
        }
    };
    if enabled {
        return Ok(None);
    }
    let mut copy = surface.clone_for_evaluation()?;
    match copy.kind_mut() {
        SurfaceKind::BSpline(s) => *s.out_of_bounds_enabled_mut() = true,
        SurfaceKind::ProceduralBlend(pb) => {
            let s = pb.net_mut();
            *s.out_of_bounds_enabled_mut() = true;
        }
        SurfaceKind::BallPatch(bp) => {
            let s = bp.net_mut();
            *s.out_of_bounds_enabled_mut() = true;
        }
        SurfaceKind::Plane(p) => *p.out_of_bounds_enabled_mut() = true,
        SurfaceKind::Cone(s) => *s.rev.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::Sphere(s) => *s.base.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::Torus(s) => *s.base.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::SurfOfRevolution(s) => *s.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::SurfOfExtrusion(s) => *s.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::OffsetSurface(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_) => {}
    }
    Ok(Some(copy))
}

// ---- SmFace::PointClassify --------------------------------------------------------------

/// The optional arguments of [`point_classify`]; [`Default`] gives upstream's
/// defaults for the defaulted ones (`bTgtLoopsOnly = FALSE`, `pOptTgtLoops = NULL`,
/// `bUVSpaceOkay = TRUE`) and `0` / `false` for the others.
#[derive(Debug)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean arguments
pub struct PointClassifyOptions<'a> {
    /// `sSrcZoneTol3d` (`NotUsed` upstream).
    pub src_zone_tol_3d: f64,
    /// `bDoBoundaryIntersections` (`NotUsed` upstream).
    pub do_boundary_intersections: bool,
    /// `bUseUVClassification` (no longer used: both of its branches return
    /// `SM_ERR`).
    pub use_uv_classification: bool,
    /// `bTgtLoopsOnly`: only classify against [`PointClassifyOptions::tgt_loops`]
    /// (default `false`: all loops of the face).
    pub tgt_loops_only: bool,
    /// `pOptTgtLoops`: with `tgt_loops_only`, the loops to classify against (`None` or
    /// empty: the outer loop).
    pub tgt_loops: Option<&'a [LoopId]>,
    /// `bUVSpaceOkay` (`NotUsed` upstream; upstream default `TRUE`).
    pub uv_space_okay: bool,
    /// The face surface's trimmed surface cache
    /// (`SmCacheMgr::GetObjectCache(SM_OC_TRIMSRF, GetSurface())`), `None` when the
    /// surface has none.
    pub trim_cache: Option<&'a mut TrimSrfCache<EntityRef>>,
}

impl Default for PointClassifyOptions<'_> {
    fn default() -> Self {
        Self {
            src_zone_tol_3d: 0.0,
            do_boundary_intersections: false,
            use_uv_classification: false,
            tgt_loops_only: false,
            tgt_loops: None,
            uv_space_okay: true,
            trim_cache: None,
        }
    }
}

pub fn cache_is_current<O: Copy + PartialEq>(cache: &SurfaceCache<O>) -> bool {
    cache.have_t_surface_cache
        && cache.face_containment_done == FaceContainment::Done
        && !cache.face_was_modified
}

/// Whether the trimmed cache `tsc` of a face surface (`face_owned`: the surface has its
/// face) is up to date, so `PointClassify` classifies by it first.
pub fn trim_cache_applies(tsc: &TrimSrfCache<EntityRef>, face_owned: bool) -> bool {
    tsc.base().have_t_surface_cache
        && tsc.base().face_containment_done == FaceContainment::Done
        && !tsc.base().face_was_modified
        && face_owned
}
