// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep::ray::live` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::query::brep::ray::live::*;

use std::cell::{Cell, OnceCell, RefCell};
use std::collections::BTreeMap;
use std::sync::Arc;

use super::{cache_handle, face_surface_cache, prepare_surface_cache, FaceBuildMarks};
use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::Shape;
use crate::geom::object::ShapeMember;
use crate::geom::solution_array::SolutionArray;
use crate::intersect::point_class::PointClassification;
use crate::intersect::topology_solver::p1::{TopologyObjects, TopologySolver};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3};
use crate::query::brep::BrepIdentity;
use crate::query::face::p1::Point3dClassifyOptions;
use crate::query::face::p2::{point_classify_live, PointClassifyOptions};
use crate::surface::surface::p1::{LentSurfaceCache, SurfaceSolveContext};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::surface::surface_cache::{SurfaceCache, SurfaceCacheState};
use crate::topology::brep_cache::{BrepCache, BrepObjects, CacheObject};
use crate::topology::{Brep, BrepEdit, FaceId};

pub fn solve_mutable_ray(
    k: &Kernel,
    brep: &mut Brep,
    identity: &BrepIdentity<'_>,
    shape: &Shape,
    point: Point3,
    options: TopologySolveOptions<'_>,
) -> Result<SolutionArray<CacheObject>> {
    let objects = LiveBrepObjects::new(brep, identity, None)?;
    TopologySolver::shape_point_solve(k, &objects, shape, point, options)
}

/// The solutions of `point` against the live B-rep `brep`, its face caches read from and kept in `cache`.
pub fn solve_mutable_brep_point(
    k: &Kernel,
    brep: &mut Brep,
    identity: &BrepIdentity<'_>,
    cache: &BrepCache,
    point: Point3,
    options: TopologySolveOptions<'_>,
) -> Result<SolutionArray<CacheObject>> {
    let objects = LiveBrepObjects::new(brep, identity, Some(cache))?;
    TopologySolver::brep_point_solve(k, &objects, Some(CacheObject::Brep), point, options)
}

/// [`solve_mutable_brep_point`] with the face caches `kept` holds from the earlier
/// solves of the same B-rep (made in the same kernel and editing state), which it
/// keeps for the next: upstream's `smsurf_GetSurfaceCache` finds a face surface's
/// cache made by an earlier ray fire, so each face's cache is made once.
pub fn solve_mutable_brep_point_kept(
    k: &Kernel,
    mut brep: BrepEdit<'_>,
    identity: &BrepIdentity<'_>,
    cache: &BrepCache,
    kept: &KeptFaceCaches,
    point: Point3,
    options: TopologySolveOptions<'_>,
) -> Result<SolutionArray<CacheObject>> {
    let key = FaceCacheKey::of(k, &brep);
    let caches = kept.take(&key);
    let built_before: Vec<FaceId> = built_faces(&caches).collect();
    let objects = LiveBrepObjects::with_face_caches(brep.reborrow(), identity, Some(cache), caches);
    let solved =
        TopologySolver::brep_point_solve(k, &objects, Some(CacheObject::Brep), point, options);
    let caches = objects.into_face_caches();
    // (#6478) `built_faces` walks a `BTreeMap` in key order, so `built_before` is sorted: a
    // binary search, where a scan of it per face made every ray fire quadratic in the faces
    // with a tree (a plate with many holes, solved once per blend section).
    let built = built_faces(&caches)
        .filter(|f| built_before.binary_search(f).is_err())
        .count();
    kept.put(&key, caches, built);
    solved
}
