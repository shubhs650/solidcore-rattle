// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::p2::*;
pub(crate) use ::solidcore_geometry4::query::face::p2::*;
pub(crate) use ::solidcore_geometry6::query::face::p2::*;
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
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};

impl CacheFace<EntityRef> for BrepCacheFace<'_> {
    fn face(&self) -> EntityRef {
        EntityRef::Face(self.f)
    }

    fn brep_editing_enabled(&self) -> Result<bool> {
        Ok(self.b.editing_enabled())
    }

    fn set_brep_editing_enabled(&mut self, enabled: bool) -> Result<()> {
        self.b.set_editing_enabled(enabled);
        Ok(())
    }

    fn create_uv_trim_curves(&mut self, k: &Kernel) -> Result<()> {
        // No given curves. A validate-only body keeps its tolerances: a check must report
        // the gaps it finds, not hide them by growing a vertex over one (#19593).
        let adjust_tolerances = !self.b.validate_only();
        crate::topology::face::p3::create_uv_trim_curves(k, self.b, self.f, adjust_tolerances, None)
            .map(|_| ())
    }

    fn upward_loopuses(&self) -> Result<Vec<EntityRef>> {
        Ok(
            crate::topology::face::p4::upward_loopuses(self.b, self.f, false, None)?
                .into_iter()
                .map(EntityRef::Loopuse)
                .collect(),
        )
    }

    fn has_loopuses(&self) -> Result<bool> {
        crate::topology::face::p4::has_loopuses(self.b, self.f)
    }

    fn loopuse_edgeuses(&self, loopuse: EntityRef) -> Result<Vec<EntityRef>> {
        let EntityRef::Loopuse(lu) = loopuse else {
            return Err(cache_face_entity("not a loop use"));
        };
        Ok(loopuse::edgeuses(self.b, lu, None, None)?
            .into_iter()
            .map(EntityRef::Edgeuse)
            .collect())
    }

    fn loopuse_vertexuses(&self, loopuse: EntityRef) -> Result<Vec<EntityRef>> {
        let EntityRef::Loopuse(lu) = loopuse else {
            return Err(cache_face_entity("not a loop use"));
        };
        let mut out = Vec::new();
        for vu in loopuse::vertexuses(self.b, lu, None)? {
            // a null vertex use is dereferenced by ImplantVertexuse upstream
            let vu = vu.ok_or_else(|| cache_face_entity("null vertex use"))?;
            out.push(EntityRef::Vertexuse(vu));
        }
        Ok(out)
    }

    fn edgeuse_uv_trim_curve(&self, edgeuse: EntityRef) -> Result<Option<BSplineCurve>> {
        let EntityRef::Edgeuse(eu) = edgeuse else {
            return Err(cache_face_entity("not an edge use"));
        };
        // SM_CAST_PTR(SmBSplineCurve, ..): the analytic curves derive from it upstream
        Ok(match eu1::uv_trim_curve(self.b, eu)?.0.map(Curve::kind) {
            Some(CurveKind::BSpline(c)) => Some(c.clone_exact()),
            Some(CurveKind::Line(c)) => Some(c.base.clone_exact()),
            Some(CurveKind::Ellipse(c)) => Some(c.base().clone_exact()),
            Some(CurveKind::Hyperbola(c)) => Some(c.base().clone_exact()),
            Some(CurveKind::Parabola(c)) => Some(c.base().clone_exact()),
            _ => None,
        })
    }

    fn edgeuse_uv_trim_memo(
        &self,
        edgeuse: EntityRef,
    ) -> Result<Option<crate::surface::trim_srf_cache::TrimCurveMemo>> {
        let EntityRef::Edgeuse(eu) = edgeuse else {
            return Err(cache_face_entity("not an edge use"));
        };
        Ok(eu1::uv_trim_curve(self.b, eu)?
            .0
            .map(crate::surface::trim_srf_cache::TrimCurveMemo::of))
    }

    fn vertexuse_uv_point(&mut self, k: &Kernel, vertexuse: EntityRef) -> Result<Point2> {
        let EntityRef::Vertexuse(vu) = vertexuse else {
            return Err(cache_face_entity("not a vertex use"));
        };
        crate::topology::vertexuse::compute_uv_point(k, self.b, vu, true)
    }

    fn vertexuse_vertex_tolerance(&self, vertexuse: EntityRef) -> Result<f64> {
        let EntityRef::Vertexuse(vu) = vertexuse else {
            return Err(cache_face_entity("not a vertex use"));
        };
        let v = crate::topology::vertexuse::vertex(self.b, vu)?
            .ok_or_else(|| cache_face_entity("vertex use without vertex"))?;
        crate::topology::vertex::tolerance(self.b, v)
    }

    fn zone_tol_3d(&self, _k: &Kernel, object: EntityRef) -> Result<f64> {
        // SmTol::GetZoneTol3d(const SmObject*): the topology's GetTolerance
        match object {
            EntityRef::Face(f) => fp2::tolerance(self.b, f),
            EntityRef::Edge(e) => crate::topology::edge::tolerance(self.b, e),
            EntityRef::Vertex(v) => crate::topology::vertex::tolerance(self.b, v),
            EntityRef::Edgeuse(eu) => eu1::tolerance(self.b, eu),
            // no GetTolerance override: SmTopology::GetTolerance
            _ => Ok(crate::geom::tol::ZONE_TOL_3D),
        }
    }

    fn natural_uv_domain(&self) -> Result<Option<Extent2d>> {
        Ok(Some(
            fp2::surface(self.b, self.f)?
                .ok_or_else(|| SolidError::query(OP_CACHE_FACE, QueryFailure::FaceWithoutSurface))?
                // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
                .natural_uv_domain_if_built(),
        ))
    }

    fn point_classify(
        &mut self,
        k: &Kernel,
        uv_point: Point2,
        src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<EntityRef>)> {
        // SmPointClassification sPC(sSrcZoneTol3d, ..); sPC.SetSrcZoneTol3d(..)
        let mut pc = PointClassification::new(src_zone_tol_3d);
        pc.set_src_zone_tol_3d(src_zone_tol_3d);
        // PointClassify(uv, tol, FALSE, TRUE, sPC); the trimmed cache it would find is
        // the one asking (under construction, or the caller's)
        point_classify(
            k,
            self.b,
            self.f,
            uv_point,
            &mut pc,
            PointClassifyOptions {
                src_zone_tol_3d,
                do_boundary_intersections: false,
                use_uv_classification: true,
                ..PointClassifyOptions::default()
            },
        )?;
        Ok((pc.point_class() as i32, pc.object()))
    }
}

/// `smsurf_GetSurfaceCache(pFace->GetSurface())` (through
/// `SmCacheMgrTSrf::CacheMakeOrValidate`): the trimmed surface cache of face `f`'s
/// surface, else its plain surface cache wrapped as one. Like upstream's, the trimmed
/// cache is an object of the surface ([`Surface::take_trim_cache`]), made by the first
/// lookup and reused by every later one:
/// - a cache the surface already has is reused as it is (whether or not it was built
///   with the face), unless its face was modified (`m_bFaceWasModified`) and the
///   face's B-rep is not being edited, when it is deleted and made again;
/// - a new cache is built with the face ([`make_trim_srf_cache_with_face`]; this creates
///   the face's UV trim curves) unless the surface's owner is cleared
///   ([`Brep::is_surface_owner_cleared`], inside `CreateUVTrimCurve(s)`): the surface
///   then has no face upstream, so the cache is built standalone
///   ([`make_trim_srf_cache`]) and makes no UV trim curves; either way it is kept;
/// - a lookup while the cache is in use (taken out of the slot by an enclosing lookup,
///   upstream the same object, e.g. during its construction) gets a cache built the
///   same way that is not kept.
///
/// When no trimmed cache can be made, the surface cache is built fresh and not kept
/// ([`FaceSurfaceCache::trimmed`] is false). The caller ends the use with
/// [`FaceSurfaceCache::release`].
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a face without surface; those of the surface cache build
/// when neither cache can be made; [`SolidError::Unported`],
/// [`SolidError::InvalidInput`] and [`SolidError::NotFound`] from the trimmed cache
/// build.
pub fn face_surface_cache(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<FaceSurfaceCache> {
    // the cache copies the surface; the face's B-rep is changed while it is built
    let surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::query(OP_CACHE_FACE, QueryFailure::FaceWithoutSurface))?
        .clone_for_evaluation()?;
    // `GetFace()` is NULL while the owner is cleared
    let cleared = b.is_surface_owner_cleared(f);
    surface_cache_of_face(k, b, f, &surface, cleared)
}

pub fn surface_cache_of_face(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    surface: &Surface,
    cleared: bool,
) -> Result<FaceSurfaceCache> {
    let mut standalone = surface.clone_for_evaluation()?;
    if cleared {
        let _ = standalone.set_owner(None::<crate::geom::object::ObjectRef>);
    }
    let handle = Some(EntityRef::Face(f));
    match surface.take_trim_cache() {
        TrimCacheSlot::Stored(mut cache) => {
            // the cache's surface is the face's surface: its owner as it is now
            cache.base_mut().surface_mut().adopt_owner_of(if cleared {
                &standalone
            } else {
                surface
            });
            // If the face was modified and Brep editing is no longer enabled
            // then delete the old cache and create a new one.
            if !(cache.base().face_was_modified && !cleared && !b.editing_enabled()) {
                // the Face was not modified or m_bEditingEnabled == TRUE,
                // then use the old cache
                return Ok(FaceSurfaceCache {
                    cache: *cache,
                    trimmed: true,
                    kept: true,
                });
            }
            surface.delete_trim_cache();
        }
        TrimCacheSlot::CheckedOut => {
            // the enclosing lookup's cache: build one the same way, not kept
            let built = if cleared {
                get_trim_surface_cache(k, &standalone, handle)
            } else {
                get_surface_cache_with_face(k, surface, handle, &mut BrepCacheFace { b, f })
            }?;
            let trimmed = built.base().trimmed_dispatch;
            return Ok(FaceSurfaceCache {
                cache: built,
                trimmed,
                kept: false,
            });
        }
        TrimCacheSlot::Empty => {}
    }

    // next create a new SmTrimSrfCache and store it with the surface (before its tree
    // is built: lookups during the build find it in use)
    surface.check_out_trim_cache();
    let built = if cleared {
        make_trim_srf_cache(k, &standalone, handle)
    } else {
        make_trim_srf_cache_with_face(k, surface, handle, &mut BrepCacheFace { b, f })
    };
    match built {
        Ok(cache) => Ok(FaceSurfaceCache {
            cache,
            trimmed: true,
            kept: true,
        }),
        Err(e) => {
            // when construction failed - the cache is deleted
            surface.delete_trim_cache();
            match e {
                SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }
                | SolidError::InvalidInput { .. }
                | SolidError::PortInvariant { .. }
                | SolidError::NotFound { .. } => Err(e),
                // else - get or make SurfaceCache
                _ => Ok(FaceSurfaceCache {
                    cache: TrimSrfCache::from_base(make_surface_cache(
                        k,
                        if cleared { &standalone } else { surface },
                        handle,
                    )?),
                    trimmed: false,
                    kept: false,
                }),
            }
        }
    }
}

/// [`face_surface_cache`] for a caller that only needs its side effects on the face
/// (the UV trim curves a new cache creates) and the cache kept on the surface.
///
/// # Errors
///
/// Those of [`face_surface_cache`].
pub fn note_face_surface_cache(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<()> {
    face_surface_cache(k, b, f).map(FaceSurfaceCache::release)
}

/// `SmSurfaceCache::GetTree` of a face surface's trimmed cache: builds the tree with the
/// face when there is none, or when the surface belongs to a face whose boundary is
/// not in the tree yet and no build is under way.
///
/// # Errors
///
/// Those of [`TrimSrfCache::build_tree_with_face`].
pub fn face_cache_tree(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    cache: &mut TrimSrfCache<EntityRef>,
) -> Result<()> {
    if tree_needs_build(cache.base())? {
        cache.build_tree_with_face(k, &mut BrepCacheFace { b, f })?;
    }
    Ok(())
}

/// `SmFace::PointClassify`: classifies the parameter point `uv` of face `f` into `pc`:
/// [`PointClassType::Face`] with the face when inside, [`PointClassType::Edge`] /
/// [`PointClassType::Vertex`] with the edge (and its parameter) or vertex when on the
/// boundary, [`PointClassType::Unknown`] when outside (a point outside the face's UV
/// domain, outside the outer loop or inside an inner loop). The face surface's
/// trimmed surface cache answers first when it is up to date; then the point's
/// surface position is tested against every face vertex (within the larger of the
/// face, vertex and `pc` tolerances), then the point against every loop
/// (`query::loop::contains_uv_point`). With `tgt_loops_only`, only the
/// selected loops (and their vertices) are used. `pc` keeps its other members; its
/// tolerance (`GetTolerance`) enters the vertex and loop tolerances.
///
/// # Errors
///
/// A query failure at the face with status `SM_ERR` when the point is neither outside
/// nor inside nor on the checked loops (a loop that cannot classify it, or only inner
/// loops checked without the point being outside all of them); `SM_ERR_NULL_POINTER` for a face
/// without surface; those of the trimmed surface cache search, of [`face_vertices`]
/// and `query::loop::contains_uv_point`; [`SolidError::InvalidInput`] for an
/// on-boundary edge without curve.
pub fn point_classify(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
    opts: PointClassifyOptions<'_>,
) -> Result<()> {
    point_classify_with_topology(
        k,
        &mut QueryTopology::Mutable(b.into()),
        f,
        uv,
        pc,
        opts,
        None,
        None,
    )
}

/// Classify `uv` against face `f` without mutating its prepared topology.
///
/// Uses the same algorithm, tolerances, options and lazy traversal order as
/// [`point_classify`]. All UV trims actually needed by the traversal must already
/// exist (on the edge use or its mate). Early domain, cache and vertex exits do not
/// require trims. An up-to-date trim cache may be read when its tree already exists.
///
/// # Errors
///
/// Those of [`point_classify`], plus [`SolidError::Unported`] if a visited edge use
/// needs a UV trim created or an applicable trim cache needs its tree built.
pub fn point_classify_prepared(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
    opts: PointClassifyOptions<'_>,
) -> Result<()> {
    point_classify_with_topology(
        k,
        &mut QueryTopology::Prepared(b),
        f,
        uv,
        pc,
        opts,
        None,
        None,
    )
}

pub fn point_classify_live(
    k: &Kernel,
    b: crate::topology::BrepEdit<'_>,
    f: FaceId,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
    opts: PointClassifyOptions<'_>,
    cache: Option<&SurfaceCache<crate::topology::brep_cache::CacheObject>>,
) -> Result<()> {
    point_classify_with_topology(
        k,
        &mut QueryTopology::Mutable(b),
        f,
        uv,
        pc,
        opts,
        cache,
        None,
    )
}

fn classify_trim_cache<O: Copy + PartialEq>(
    k: &Kernel,
    cache: &SurfaceCache<O>,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
    entity_of: impl Fn(O) -> Result<EntityRef>,
) -> Result<bool> {
    let nodes = cache.find_uv_nodes_built(k, &Extent2d::from_point(uv), false)?;
    let tree = cache
        .tree()
        .ok_or_else(|| null(OP_CLASSIFY, "trimmed surface cache without tree"))?;
    for node in nodes {
        let node = tree.node(node)?;
        if node.child1.is_some() {
            continue;
        }
        let NodeData::Surface(aux) = &node.data else {
            return Err(null(OP_CLASSIFY, "leaf node without surface data"));
        };
        if aux.node_class == NodeClass::Outside {
            pc.set_class_object(PointClassType::Unknown, None);
            return Ok(true);
        }
        if aux.node_class == NodeClass::Inside {
            pc.set_class_object(PointClassType::Face, aux.face.map(&entity_of).transpose()?);
            pc.set_gap_3d(0.0);
            pc.set_pre_snap_param(BIG_DOUBLE);
            pc.set_uv_param(uv);
            return Ok(true);
        }
    }
    Ok(false)
}

/// `PointClassify`'s fast classification by the face surface's trimmed cache `tsc`
/// when it is up to date (`own`: the surface's own cache, whose tree is built with the
/// face when it has none): `true` when the cache decided the point.
#[allow(clippy::too_many_arguments)]
fn classify_by_trim_cache(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    f: FaceId,
    tsc: &mut TrimSrfCache<EntityRef>,
    own: bool,
    face_owned: bool,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
) -> Result<bool> {
    if !trim_cache_applies(tsc, face_owned) {
        return Ok(false);
    }
    // get every TrimSrfCache leaf node intersecting the UVPoint
    if tsc.base().tree().is_none() {
        match b {
            QueryTopology::Prepared(_) | QueryTopology::Requested(..) => {
                return Err(SolidError::Unported {
                    upstream: "SmSurfaceCache::BuildTree (prepared query requires a built tree)",
                    unit: "surface.surface_cache_p1",
                });
            }
            QueryTopology::Mutable(b) if own => face_cache_tree(k, b.edit()?, f, tsc)?,
            QueryTopology::Mutable(_) => tsc.build_tree(k)?,
        }
    }
    classify_trim_cache(k, tsc.base(), uv, pc, Ok)
}

pub fn point_classify_with_topology(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    f: FaceId,
    uv: Point2,
    pc: &mut PointClassification<EntityRef>,
    opts: PointClassifyOptions<'_>,
    prepared_cache: Option<&SurfaceCache<crate::topology::brep_cache::CacheObject>>,
    vertex_index: Option<&FaceVertexIndex>,
) -> Result<()> {
    let PointClassifyOptions {
        tgt_loops_only,
        tgt_loops,
        use_uv_classification,
        trim_cache,
        ..
    } = opts;
    let face = b.face(f)?;
    let this = EntityRef::Face(f);
    let (face_tolerance, face_uv_domain) = (face.tolerance, face.uv_domain);

    // init output - SM_PC_UNKNOWN == 'Outside' Face
    pc.set_class_object(PointClassType::Unknown, None);

    // No Work: TargetPoint outside of Face->UVDomain
    let scaled_zero = EFF_ZERO_SQRT * (1.0 + face_uv_domain.size().length());
    // Not upstream: a closed surface repeats a UV point every period, and a solve may name the
    // seam's far side. A drop the face stops short of is the same point as one whole period
    // away on the face's own chart, so classify that point but keep the stored drop (#23204).
    let mut uv = uv;
    if !face_uv_domain.contains_point(uv, scaled_zero) {
        let Some(surface) = face.surface.as_ref() else {
            return Ok(());
        };
        let nat_domain = surface.natural_uv_domain_with_nurb(k)?;
        let mut on_chart = None;
        for (axis, period) in [
            (SurfParamType::U, nat_domain.x_length()),
            (SurfParamType::V, nat_domain.y_length()),
        ] {
            if !period.is_finite() || period <= 0.0 {
                continue;
            }
            if !surface.is_closed(k, &nat_domain, axis, None, false)?.0 {
                continue;
            }
            for n in [1.0, -1.0] {
                let candidate = match axis {
                    SurfParamType::U => Point2::new(uv.x + n * period, uv.y),
                    _ => Point2::new(uv.x, uv.y + n * period),
                };
                if face_uv_domain.contains_point(candidate, scaled_zero) {
                    on_chart = Some(candidate);
                    break;
                }
            }
            if on_chart.is_some() {
                break;
            }
        }
        let Some(point) = on_chart else {
            // TargetPoint is outside of Face
            return Ok(());
        };
        uv = point;
    }

    // locals
    let surface = face.surface.as_ref();

    // The operation cache is the same cache the preceding surface solve built.
    // Consult its native fast path before the vertex/loop fallback.
    if !tgt_loops_only && surface.map_or(Ok(false), |s| s.face().map(|f| f.is_some()))? {
        let cache = prepared_cache.or_else(|| match &*b {
            QueryTopology::Requested(_, preparation) => preparation.prepared_cache(f),
            _ => None,
        });
        if let Some(cache) = cache {
            if cache_is_current(cache)
                && classify_trim_cache(k, cache, uv, pc, |object| match object {
                    crate::topology::brep_cache::CacheObject::Face(face) => {
                        Ok(EntityRef::Face(face))
                    }
                    _ => Err(SolidError::invalid_input(
                        OP_CLASSIFY,
                        "trim cache leaf without face",
                    )),
                })?
            {
                return Ok(());
            }
        }
    }

    // when doing all loops
    if !tgt_loops_only {
        let face_owned = surface.map_or(Ok(false), |s| s.face().map(|o| o.is_some()))?;
        // 1. try fast point TrimSrfCache classification.
        // First try to get the cache - will be NULL when object has no cache: the
        // caller's, else the surface's own (taken out of its slot while it is used)
        let tsc = if surface.is_some() { trim_cache } else { None };
        let own = match (&tsc, surface) {
            (None, Some(s)) => match s.take_trim_cache() {
                TrimCacheSlot::Stored(cache) => Some(*cache),
                TrimCacheSlot::Empty | TrimCacheSlot::CheckedOut => None,
            },
            _ => None,
        };
        let classified = if let Some(tsc) = tsc {
            classify_by_trim_cache(k, b, f, tsc, false, face_owned, uv, pc)
        } else if let Some(mut own) = own {
            let classified = classify_by_trim_cache(k, b, f, &mut own, true, face_owned, uv, pc);
            Surface::store_trim_cache(own);
            classified
        } else {
            Ok(false)
        };
        if classified? {
            return Ok(());
        }
    } // end when doing all loops

    // arrive here when PointClassify by TrimSrfCache failed or when bTgtLoopsOnly

    // init
    pc.set_class_object(PointClassType::Unknown, None);

    // We must enable out-of-bounds evaluation, otherwise a point outside the surface
    // domain will be classified on a boundary.
    let surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::query(OP_CLASSIFY, QueryFailure::FaceWithoutSurface))?;
    // (an owned surface: the loop classification edits the B-rep while it walks)
    let surface: Surface = if let Some(copy) = with_out_of_bounds_enabled(surface)? {
        copy
    } else {
        surface.clone_for_evaluation()?
    };
    let surface = &surface;

    // Eval Surface at TargetPoint (status ignored)
    let surf_pt = ignored(surface.evaluate_1st_derivatives(k, uv, false, false))?
        .map_or(Vec3::UNDEF, |(p, _, _)| p);

    {
        // begin Scope for TargetPoint/Vertex intersection
        // (#431) with the caller's index of this face's vertices, those a box search
        // finds within the largest vertex tolerance of the point are tested first, in
        // GetVertices order, and all of them only when none of those is at the point
        let index = vertex_index.filter(|index| !tgt_loops_only && index.face == f);
        let mut verts = match index {
            Some(index) => {
                let pad = max2(max2(face_tolerance, index.max_vertex_tol), pc.tolerance());
                index.near(surf_pt, pad)
            }
            None => face_vertices(b, f, tgt_loops_only, tgt_loops)?,
        };
        let mut searched = index.is_some();

        loop {
            // see if the target point is on a vertex location
            for v in verts {
                let vert = b.vertex(v)?;
                let mut vert_tol = max2(face_tolerance, vert.tolerance);
                vert_tol = max2(vert_tol, pc.tolerance());

                if vert.point.closer_than(vert_tol, surf_pt) {
                    pc.set_class_object(PointClassType::Vertex, Some(EntityRef::Vertex(v)));

                    // Need to calculate the deviation.
                    pc.set_deviation(vert.point.distance(surf_pt));
                    pc.set_src_zone_tol_3d(vert_tol);
                    pc.set_pre_snap_param(BIG_DOUBLE);
                    return Ok(());
                }
            } // end iter every face vertex
            if !searched {
                break;
            }
            searched = false;
            verts = face_vertices(b, f, tgt_loops_only, tgt_loops)?;
        }
    }

    // arrive here when TargetPoint is not on a vertex,
    // next: check TargetPoint Loop containment.
    let mut type_inner = PointContainment::Unknown;
    let mut type_outer = PointContainment::Unknown;
    let mut checked_outer_loop = false;
    let outer_loop = fp2::outer_loops(b, f)?.first().copied();
    let loops = fp2::loops(b, f, tgt_loops_only, tgt_loops)?;

    // no work - no loops to check
    if loops.is_empty() {
        return Ok(());
    }

    // Get tolerance
    let tol_3d = max2(face_tolerance, pc.tolerance());

    // (not upstream) with every loop classified, an inner loop's walk only decides when
    // it answers inside or on the loop, so with the curve memos' shortcuts an inner loop
    // whose walk provably answers neither, without failing or editing the B-rep, is not
    // walked (`WalkExclusion`): the same answer, where every inner loop was walked for
    // every point (each hole of a plate placed into it walking every hole placed before)
    let exclusion = if !tgt_loops_only && k.memoize_curve_caches {
        WalkExclusion::at(k, b, f, surface, uv)
    } else {
        None
    };

    // For every loop: check containment
    for l in loops {
        let is_outer = Some(l) == outer_loop;
        if !is_outer && exclusion.is_some_and(|x| x.excludes(k, b, l)) {
            continue; // neither in nor on this InnerLoop
        }

        // check TargetPoint containment
        let UvContainment {
            containment,
            on_edge,
            edge_param,
            ..
        } = contains_uv_point_with_topology(k, b, l, Some(surface), uv, tol_3d)?;
        // when checking an outerloop
        if is_outer {
            type_outer = containment;

            // remember outer loop has been checked
            checked_outer_loop = true;

            // Exit Case: when outside the outer loop - outside the face
            if type_outer == PointContainment::Outside {
                return Ok(());
            }
            // Exit Case: when on outer loop - on a Face->Edge - Get Deviation
            else if type_outer == PointContainment::OnBoundary {
                return set_on_edge(k, b, pc, on_edge, edge_param, surf_pt, tol_3d);
            }
            // arrive here when TargetPoint is 'in' OuterLoop
        } else {
            // when checking an InnerLoop branch
            type_inner = containment;

            // Exit Case: Inside an InnerLoop = Outside Face
            if type_inner == PointContainment::Inside {
                return Ok(());
            }
            // Exit Case: On an InnerLoop bound = On a Face->Edge - Get Deviation
            else if type_inner == PointContainment::OnBoundary {
                return set_on_edge(k, b, pc, on_edge, edge_param, surf_pt, tol_3d);
            }
            // arrive here when TargetPoint is 'Out' of this InnerLoop
        }
    } // end iter every Loop to Check

    // When TargetPoint is 'in' Face
    if type_outer == PointContainment::Inside
        || (tgt_loops_only && !checked_outer_loop && type_inner == PointContainment::Outside)
    {
        // inside Face
        pc.set_class_object(PointClassType::Face, Some(this));
        pc.set_pre_snap_param(BIG_DOUBLE);
        pc.set_deviation(0.0);
        pc.set_src_zone_tol_3d(tol_3d);
        pc.set_uv_param(uv);
        return Ok(());
    }

    // PointClassify() fails for BadDatabase loops that cross seam boundaries
    let _ = use_uv_classification;
    Err(no_loop_classifies(this))
}

/// The on-boundary exit of [`point_classify`]: the edge, its parameter, the gap from
/// the edge point to the surface point and the loop tolerance.
fn set_on_edge(
    k: &Kernel,
    b: &Brep,
    pc: &mut PointClassification<EntityRef>,
    on_edge: Option<EdgeId>,
    edge_param: f64,
    surf_pt: Point3,
    tol_3d: f64,
) -> Result<()> {
    pc.set_class_object(PointClassType::Edge, on_edge.map(EntityRef::Edge));
    pc.set_t_param(edge_param, false);

    // Need to calculate the deviation.
    let on_edge = on_edge.ok_or_else(|| null(OP_CLASSIFY, "on-boundary without edge"))?;
    let curve = b
        .edge(on_edge)?
        .curve
        .as_ref()
        .ok_or_else(|| null(OP_CLASSIFY, "edge without curve"))?;
    let edge_pt = ignored(curve.evaluate_point(k, edge_param))?.unwrap_or(Vec3::UNDEF);
    pc.set_deviation(edge_pt.distance(surf_pt));
    pc.set_src_zone_tol_3d(tol_3d);
    pc.set_pre_snap_param(BIG_DOUBLE);
    Ok(())
}
