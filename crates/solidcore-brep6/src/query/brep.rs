// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! B-rep bounding boxes and point classification, the polygon decimation attributes,
//! and the checked surface evaluation entry points of `SM_API`.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`,
//! `source/SM_API/src/SmApiSurfaces.cpp`, `source/SMLib/inc/SmPolyDecimate.h`,
//! `source/SMLib/src/SmPolyDecimate.cpp`.
//!
//! | Rust                                         | Upstream                                       |
//! |----------------------------------------------|------------------------------------------------|
//! | [`calculate_bounding_box`], [`BoundingBoxOptions`] | `SmBrep::CalculateBoundingBox`           |
//! | [`calculate_tight_bounding_box`]             | `SmBrep::CalculateTightBoundingBox`            |
//! | [`lock_bounding_box`]                        | `SmBrep::LockBoundingBox`                      |
//! | [`unlock_bounding_box`]                      | `SmBrep::UnLockBoundingBox`                    |
//! | [`BrepQuery::point_3d_classify`]             | `SmBrep::Point3DClassify`                      |
//! | [`BrepQuery::first_face_hit`], [`Ray`], [`FaceRayHit`] | (none: the first face a ray meets, on `SmBrep::RayFire`'s solve) |
//! | [`face_hits`], [`FaceHit`]                   | (none: every face a ray meets, on `SmApiIntersectCurveFace` per face) |
//! | [`BrepQuery`], [`BrepIdentity`]              | the B-rep's `SM_OC_BREP` cache (`CacheMakeOrValidate`) and pointer identities |
//! | [`LazyBrep`]                                 | the `this` of the `const` box methods, which may edit the B-rep |
//! | [`BrepClassifier`]                           | `Point3DClassify` on a B-rep held `const` (its lazily made UV trim curves on a copy) |
//! | [`evaluate_surface_point`]                   | `SmApiEvaluateSurfacePoint`                    |
//! | [`evaluate_surface_normal`]                  | `SmApiEvaluateSurfaceNormal`                   |
//! | [`evaluate_surface_derivatives`]             | `SmApiEvaluateSurfaceDerivatives`              |
//! | [`PolyVertexClass`]                          | `SmPolyVertexClass` (`SmPoly.h`)               |
//! | [`decimate_vertex_attribute`], [`DecimateVertexData`] | `SmDecimateVertexAttr::SmDecimateVertexAttr` (`~` is `Drop`) |
//! | [`DecimateVertexData::make_copy`]            | `SmDecimateVertexAttr::MakeCopy`               |
//! | [`quadric_vertex_attribute`], [`QuadricVertexData`] | `SmQuadricVertexAttr::SmQuadricVertexAttr` (`~` is `Drop`) |
//! | [`Attribute::make_copy`] (data cloned)       | `SmQuadricVertexAttr::MakeCopy`                |
//! | [`quadric_edge_attribute`], [`QuadricEdgeData`] | `SmQuadricEdgeAttr::SmQuadricEdgeAttr` (`~` is `Drop`) |
//! | [`QuadricEdgeData::make_copy`]               | `SmQuadricEdgeAttr::MakeCopy`                  |
//!
//! Deviations:
//! - **Tolerances.** Upstream is built with `SM_USE_OLDTOL`, so the zone tolerance
//!   expansions use `GetTolerance()` of the vertex, edge and face (not
//!   `SmTol::GetZoneTol3d`).
//! - **Locked box.** `m_pLockedBoundingBox` is [`Brep::locked_bounding_box`], an
//!   `Option` instead of a heap pointer.
//! - **`const` boxes that edit.** A tight box classifies points on faces, which may
//!   attach missing UV trim curves and raise edge tolerances (upstream does this to
//!   the B-rep from its `const` methods). [`calculate_bounding_box`] and
//!   [`calculate_tight_bounding_box`] take a [`LazyBrep`]: pass `&mut Brep` for the
//!   upstream behaviour; with `&Brep` the edits are made on a private copy and lost.
//! - **Planar faces.** [`calculate_tight_bounding_box`] does not solve the tight box of a
//!   planar face with an edge curve: that box is the face's vertices and edge boxes, which
//!   the vertex and edge passes have taken, or passed over where an edge's loose box lay
//!   inside. Upstream solves it, and with it each of the face's edges again. A failure
//!   only that second solve of an edge would meet is not met.
//! - **Cone, cylinder and sphere faces.** Nor does it solve the tight box of a cone,
//!   cylinder or sphere face whose edges all have curves: such a face's box is its
//!   vertices, its edges' boxes and its analytic candidate points that classify inside it
//!   (#22664, #24861), and only those points are tested against the box so far
//!   (`query::face::p3::cone_face_into_brep_box`,
//!   `query::face::p3::sphere_face_into_brep_box`). For cones the face's levels along the
//!   axis are read from its edges' loose boxes, which give the same level for a rim square
//!   to the axis. Upstream solves the face's surface, and with it each of the face's edges
//!   again.
//! - **Passed-on statuses.** Upstream [`calculate_tight_bounding_box`] ignores the
//!   statuses of the edge and face boxes and keeps what a failed call leaves. As the
//!   fork does (60a8a51), the four statuses are passed on instead.
//! - **Point classification.** [`BrepQuery::point_3d_classify`] returns the
//!   classification instead of filling the caller's (every upstream caller constructs a
//!   fresh one just before and drops it on failure), with [`EntityRef`] objects. Its
//!   boundary solve and ray fires need the B-rep's cache and object identities, which
//!   upstream reaches through the B-rep (`CacheMakeOrValidate`): a [`BrepQuery`] holds
//!   the identities and builds the cache lazily, on the first solve that needs it (so
//!   single-region classification without boundary intersections skips it, as upstream).
//!   A caller keeps one query while
//!   the B-rep is not edited and makes a fresh one after an edit (upstream revalidates).
//!   The query also keeps the face surface caches its boundary solves and ray fires
//!   make, for its next solve, as upstream keeps each on its surface: each face's
//!   cache is built once per query, not once per solve. They serve a solve only in the
//!   kernel and editing state they were made in.
//!   [`BrepQuery::of_brep`] and [`BrepClassifier::of_brep`] resolve a lone B-rep's
//!   identities from its [`Brep::naming`] scheme and proven owner keys
//!   ([`BrepIdentity::default`] assumes [`arena_identity`]). Face boundary solves prepare
//!   face caches, and ray fires may add missing UV trim curves, which upstream's `const`
//!   method does to the B-rep itself. [`BrepClassifier`] serves callers that hold the
//!   B-rep shared and makes a private copy on the first face boundary solve or ray fire
//!   ([`Brep::clone_standing_for_self`]: its geometry keeps its owners, which the copy
//!   constructor resets, so the copy's caches still hold its curves and surfaces).
//!   A ray fire that fails with an ordinary error moves on to the next direction,
//!   as a failing status does upstream; [`SolidError::Unported`] propagates.
//! - **Out-params.** The evaluated point, normal or point and derivatives are the
//!   return value; on failure there is none (upstream evaluates into locals and leaves
//!   the caller's outputs untouched).
//! - **Pointers.** The `NULL` surface the entry points test for is `None`.
//! - **Statuses.** `SM_ERR_INVALID_INPUT` is [`SolidError::InvalidInput`]; errors of
//!   the surface evaluations pass through unchanged.
//! - **Decimation attributes.** They are [`Attribute`]s whose [`AttributeValue`] is
//!   the class's data, as for the other attribute classes; `MakeCopy` is
//!   [`Attribute::make_copy`] (same id and behaviour, no users, upstream's `new
//!   (crContext)` has no counterpart). The destructors only overwrite fields of an
//!   object being freed (`~SmDecimateVertexAttr`); `Drop` frees it. `SmQuadricEdgeAttr`'s
//!   constructor leaves `m_lSortIndex` uninitialised: it is `None` until set
//!   ([`QuadricEdgeData::sort_index`]). `SmPolyVertexClass` (`SmPoly.h`) is defined
//!   here, the only place that uses it so far.
pub(crate) use ::solidcore_geom::query::brep::*;
pub(crate) use ::solidcore_geometry4::query::brep::*;
pub(crate) use ::solidcore_geometry6::query::brep::*;
pub(crate) use ::solidcore_brep1::query::brep::*;
pub(crate) use ::solidcore_brep2::query::brep::*;
pub(crate) use ::solidcore_brep3::query::brep::*;
pub(crate) use ::solidcore_brep5::query::brep::*;
use crate::methods::*;

pub mod ray;

pub use ray::solve_mutable_brep_point;
pub use ray::solve_mutable_brep_point_kept;
pub(crate) use ray::PreparationRequest;
pub(crate) use ray::RayPreparation;
pub(crate) use ray::RaySurfaceContext;
pub(crate) use ray::{
    BrepFaceServices, CurveFaceObject, CurveFaceServices, FaceCaches, KeptFaceCaches,
    LiveBrepObjects, SideObject, SidedFaceServices,
};

use core::cell::OnceCell;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::query::QueryFailure;
use crate::error::{native_failure, EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeValue, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::api_intersectors::{
    intersect_curve_face_keeping, CurveHits, CURVE_TOLERANCE,
};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::topology_solver::p1::TopologySolver;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::{Counted, Kernel};
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::primitive::api_curves::create_line_segment;
use crate::query::api_queries::surface_closest_point;
use crate::query::edge as qe;
use crate::query::face::{p1 as qf1, p3 as qf3};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::{p1 as bp1, p2 as bp2};
use crate::topology::brep_cache::{
    arena_identity, make_brep_cache, BrepCache, BrepObjects, CacheObject, CacheSource,
};
use crate::topology::{edge, face, vertex, Brep, BrepEdit, BrepId, FaceId, NamingScheme, RegionId};

/// (Not upstream) Every point where `ray` meets a face of `b`, nearest first. The ray, as a
/// segment from its origin past the far side of `b`'s box ([`calculate_bounding_box`], the
/// default options), is solved against each face both by [`intersect_curve_face`] (its fixed
/// `0.001`, which finds a shallow crossing) and by its solve within the B-rep's zone tolerance
/// ([`brep_zone_tol_3d`], the tolerance of [`BrepQuery::first_face_hit`]; it finds a grazing
/// one), and a point found is a hit only where it lies on `b`'s boundary within that
/// tolerance: a ray passing the body farther off meets nothing, one
/// within it touches it, and one crossing a face at a grazing angle meets it at each crossing.
/// A point is a hit of every face meeting there: the face it lies in, both faces of an edge,
/// every face round a vertex. Points of one face within twice the tolerance of each other (a
/// crossing solved at both parameters of a seam or pole, or found again from a neighbouring
/// face) are one hit. So a face the ray crosses twice (a cylinder's side) gives two hits, a
/// crossing on its seam or a sphere's pole one, and a ray through an edge or a vertex, or
/// grazing an edge from outside, one hit of each face there, at one point and distance. Hits
/// at one distance are in the faces' order (`GetFaces`); [`BrepQuery::first_face_hit`] names
/// one of them, its solve's first. A hit at the ray's origin is at distance 0. Where the ray
/// lies along a face within the tolerance over a stretch, that face has no hit along the
/// stretch, its ends included, except at an end where the ray goes into or out of it: one
/// inside the face, one on its own seam or pole where no other stretch of it goes on, or one
/// on an edge whose other face the ray lies along there too (a rim grazed); not one at the
/// segment's ends. So a ray grazing a curved face within the tolerance meets it twice. Empty
/// when the ray meets no face, including a ray that starts past the box. A face whose own box
/// the ray passes clear of, by ten times the solves' larger tolerance at least, is not
/// solved: it has no hit. The solves may make missing UV trim curves on `b`.
///
/// [`intersect_curve_face`]: crate::intersect::api_intersectors::intersect_curve_face
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a corner of `b`'s box at no finite distance from the
/// ray's origin (a box with a NaN or infinite corner, or an origin so far off that the
/// distance overflows): no segment reaches past such a box. Those of the box, the segment and
/// the solves (a face without a surface among them), except a face's
/// [`IntersectFailure::NoIntersection`], which is no hit; those of the stretches'
/// evaluations, the cache, the boundary solve of each point, the faces of its vertex or edge
/// and the seam and pole checks; [`QueryFailure::Defect`] for a solved point at no finite
/// distance along the ray.
pub fn face_hits(k: &Kernel, b: &mut Brep, ray: Ray) -> Result<Vec<FaceHit>> {
    face_hits_kept(k, b, ray, &mut KeptRays::default())
}

/// What [`face_hits_kept`] keeps from one ray to the next on one B-rep: the B-rep's queries
/// ([`BrepQuery::of_brep`]), whose cache (the spatial trees of its vertices, edges and faces)
/// [`face_hits`] would otherwise build afresh for every ray to place its hits. The cache is a
/// function of the B-rep's topology and 3D geometry; the only change the rays make to the
/// B-rep, missing UV trim curves made by the solves, touches neither, and the kept trimmed
/// face caches inside the queries are checked against what they were built from before each
/// read ([`FaceCaches`]). The queries are dropped and made again when the B-rep's faces are not
/// the ones they were made for, or the B-rep is another value (a copy, a body put in its
/// place), so a caller that keeps this across a change of B-rep gets fresh queries, not stale
/// ones.
#[derive(Default)]
pub struct KeptRays {
    /// The B-rep value `query` was made for ([`Brep::value_identity`]): two bodies with the
    /// same face ids are still two bodies.
    pub body: Option<crate::topology::stamped::Origin>,
    /// The faces (`GetFaces` order) of the B-rep `query` was made for.
    pub faces: Vec<FaceId>,
    /// The B-rep's queries, made by the first ray that needed them.
    pub query: Option<BrepQuery<'static>>,
    /// The corners of the B-rep's box and its zone tolerance, as the first ray found them.
    pub frame: Option<([Point3; 8], f64)>,
    /// Each face's box for [`ray_clear_of_face`] ([`face_ray_box`]), made by the first ray that
    /// asked.
    pub boxes: std::collections::HashMap<FaceId, Option<Extent3d>>,
}

impl core::fmt::Debug for KeptRays {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("KeptRays")
            .field("body", &self.body.is_some())
            .field("faces", &self.faces.len())
            .field("query", &self.query.is_some())
            .field("frame", &self.frame.is_some())
            .field("boxes", &self.boxes.len())
            .finish()
    }
}

/// [`face_hits`], keeping the B-rep's queries in `kept` for the next ray ([`KeptRays`]): a
/// caller casting many rays at one B-rep (a scan) builds its cache once, not once a ray. The
/// hits are [`face_hits`]'.
///
/// # Errors
///
/// [`face_hits`]'.
pub fn face_hits_kept(
    k: &Kernel,
    b: &mut Brep,
    ray: Ray,
    kept: &mut KeptRays,
) -> Result<Vec<FaceHit>> {
    let faces = bp1::faces(b, None)?;
    let body = b.value_identity();
    if kept.body.as_ref() != Some(&body) || kept.faces != faces {
        kept.body = Some(body);
        kept.faces.clone_from(&faces);
        kept.query = None;
        kept.frame = None;
        kept.boxes.clear();
    }
    let (corners, tolerance) = if let Some(frame) = kept.frame {
        frame
    } else {
        let corners = calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?.corners();
        let frame = (corners, brep_zone_tol_3d(k, b, SmallTopoType::NormalSize));
        kept.frame = Some(frame);
        frame
    };
    let distances = corners.map(|c| c.distance(ray.origin));
    // (checked one by one: `f64::max` below passes a NaN over)
    if distances.iter().any(|d| !d.is_finite()) {
        return Err(SolidError::invalid_input(
            OP_FACE_HITS,
            "a corner of the box at no finite distance from the ray's origin",
        ));
    }
    let reach = distances.iter().copied().fold(0.0_f64, f64::max);
    if reach <= EFF_ZERO {
        return Ok(Vec::new());
    }
    // (finite: a finite distance is a square root, far below half the floating range)
    let far = 2.0 * reach;
    let segment: Curve = create_line_segment(ray.origin, ray.origin + ray.direction * far)?.into();
    let along_ray = |p: Point3| (p - ray.origin).dot(ray.direction);
    // each point found, with the face it was found on and whether in closed form (a plane's)
    let mut points: Vec<(FaceId, Point3, bool)> = Vec::new();
    // each stretch the ray lies along a face: the face and its range along the ray
    let mut stretches: Vec<(FaceId, f64, f64)> = Vec::new();
    let mut ends: Vec<(FaceId, Point3)> = Vec::new();
    // how far from a face a point either solve gives can lie: the larger of their tolerances
    let solve_reach = tolerance.max(CURVE_TOLERANCE);
    let far_end = ray.origin + ray.direction * far;
    for &f in &faces {
        let face_box = if let Some(face_box) = kept.boxes.get(&f) {
            *face_box
        } else {
            let face_box = face_ray_box(k, b, f)?;
            kept.boxes.insert(f, face_box);
            face_box
        };
        if ray_clear_of_box(face_box, ray, solve_reach) {
            continue;
        }
        match plane_crossing(b, f, ray, far, solve_reach)? {
            PlaneCrossing::Solve => {}
            PlaneCrossing::Clear => continue,
            PlaneCrossing::At(at) => {
                points.extend(at.into_iter().map(|p| (f, p, true)));
                continue;
            }
        }
        // each solve passed over where the segment is clear of a cylinder by its tolerance
        let within = !segment_clear_of_cylinder(b, f, ray.origin, far_end, tolerance)?;
        let plain = !segment_clear_of_cylinder(b, f, ray.origin, far_end, CURVE_TOLERANCE)?;
        // the face's trimmed cache, made by the first solve for the second
        let mut caches = FaceCaches::new();
        let found = if within {
            let first = intersect_curve_face_keeping(k, &segment, b, f, tolerance, &mut caches);
            solved(first)?
        } else {
            None
        };
        if let Some(found) = found {
            for curve in &found.curves {
                let interval = curve.natural_interval();
                let p = curve.evaluate_point(k, interval.min())?;
                let q = curve.evaluate_point(k, interval.max())?;
                let (s, t) = (along_ray(p), along_ray(q));
                stretches.push((f, s.min(t), s.max(t)));
                for (end, at) in [(p, s), (q, t)] {
                    if at > tolerance && at < far - tolerance {
                        ends.push((f, end));
                    }
                }
            }
            points.extend(found.points.into_iter().map(|p| (f, p, false)));
        }
        // the 0.001 solve finds the shallow crossings the zone-tolerance one misses; its
        // points off the body fail the boundary check below
        if plain {
            // (on the cache the first made of the face, the costly part of a solve on a blend)
            let second =
                intersect_curve_face_keeping(k, &segment, b, f, CURVE_TOLERANCE, &mut caches);
            if let Some(found) = solved(second)? {
                points.extend(found.points.into_iter().map(|p| (f, p, false)));
            }
        }
    }
    if points.is_empty() && ends.is_empty() {
        return Ok(Vec::new());
    }
    // each hit with its face's place in `faces`, for ties
    let mut hits: Vec<(Option<usize>, FaceHit)> = Vec::new();
    let query: &BrepQuery<'static> = kept.query.get_or_insert_with(|| BrepQuery::of_brep(b));
    let on_stretch = |face: FaceId, at: f64| {
        stretches
            .iter()
            .any(|&(g, s, t)| g == face && at >= s - tolerance && at <= t + tolerance)
    };
    // another stretch of the face starts where this one ends (split at its seam or pole)
    let goes_on = |face: FaceId, end: Point3| {
        ends.iter()
            .filter(|&&(g, p)| g == face && p.distance(end) <= 2.0 * tolerance)
            .count()
            > 1
    };
    // a stretch's end where the ray goes into or out of its face
    for &(f, end) in &ends {
        let at = along_ray(end);
        let entity = query.entity_at(k, b, end, tolerance)?;
        let seam_or_pole = match entity {
            Some(EntityRef::Edge(e)) => edge::face_on_both_sides(b, e, f)?,
            Some(EntityRef::Vertex(v)) => vertex::is_on_pole(k, b, v)?,
            _ => false,
        };
        let crossing = if seam_or_pole {
            !goes_on(f, end)
        } else {
            match entity {
                Some(EntityRef::Face(g)) => g == f,
                // a rim grazed: the face beyond the edge lies along the ray there too
                Some(EntityRef::Edge(e)) => edge::faces(b, e, None)?
                    .into_iter()
                    .any(|g| g != f && on_stretch(g, at)),
                _ => false,
            }
        };
        if crossing {
            add_hit(&mut hits, &faces, f, end, at, tolerance);
        }
    }
    for (found_on, point, closed_form) in points {
        let distance = hit_distance(along_ray(point))?;
        let entity = match face_class(k, b, found_on, point, tolerance)? {
            Some(PointClassType::Face) => Some(EntityRef::Face(found_on)),
            // a plane's crossing off its face, by more than the tolerance from its boundary:
            // no hit of that face's, and any other face there is crossed by its own
            Some(PointClassType::Unknown) if closed_form => continue,
            _ => query.entity_at(k, b, point, tolerance)?,
        };
        let faces_there = match entity {
            Some(EntityRef::Vertex(v)) => vertex::faces(b, v)?,
            Some(EntityRef::Edge(e)) => edge::faces(b, e, None)?,
            Some(EntityRef::Face(f)) => vec![f],
            _ => Vec::new(),
        };
        for face in faces_there {
            if !on_stretch(face, distance) {
                add_hit(&mut hits, &faces, face, point, distance, tolerance);
            }
        }
    }
    hits.sort_by(|(r, p), (s, q)| p.distance.total_cmp(&q.distance).then(r.cmp(s)));
    Ok(hits.into_iter().map(|(_, h)| h).collect())
}

/// A B-rep's queries over its cache: the identities and the `SM_OC_BREP` cache, which
/// upstream builds when a query first needs it and keeps on the B-rep
/// (`SmSAGObject::CacheMakeOrValidate`). Keep one per B-rep state and reuse it across
/// queries; edits to the B-rep invalidate it.
pub struct BrepQuery<'a> {
    pub identity: ProvenBrepIdentity<'a>,
    pub cache: OnceCell<BrepCache>,
    /// The face surface caches the classification solves made, kept for the next solve
    /// as upstream keeps them on the surfaces (`smsurf_GetSurfaceCache`).
    pub face_caches: KeptFaceCaches,
    pub bbox: OnceCell<Extent3d>,
    /// The body's cylinders ([`body_cylinders`]), read at the first classification that fires
    /// rays and kept for the next (not upstream).
    pub cylinders: OnceCell<Vec<(Point3, Vec3, f64)>>,
}

impl core::fmt::Debug for BrepQuery<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("BrepQuery")
            .field("identity", &self.identity)
            .field("cache", &self.cache)
            .finish_non_exhaustive()
    }
}

impl Default for BrepQuery<'static> {
    /// The queries of a B-rep with the default identities ([`BrepIdentity::default`]).
    fn default() -> Self {
        Self::new(BrepIdentity::default())
    }
}

impl BrepQuery<'static> {
    /// Queries of `b` at [`BrepId`] `0`, resolving records by `b`'s naming scheme and
    /// proven producer geometry-owner identities (`Brep::geometry_owner_keys`).
    #[must_use]
    pub fn of_brep(b: &Brep) -> Self {
        Self::of_brep_with_id(BrepId::from_index(0), b)
    }

    /// Queries of `b` at `brep_id`, resolving records by `b`'s naming scheme and proven
    /// producer geometry-owner identities (`Brep::geometry_owner_keys`).
    #[must_use]
    pub fn of_brep_with_id(brep_id: BrepId, b: &Brep) -> Self {
        Self::from_proven(BrepIdentity::of_brep_with_id(brep_id, b))
    }
}

impl<'a> BrepQuery<'a> {
    /// The queries of the B-rep with `identity`; its cache is built on first use.
    #[must_use]
    pub const fn new(identity: BrepIdentity<'a>) -> Self {
        Self::from_proven(ProvenBrepIdentity::plain(identity))
    }

    /// The queries of the B-rep with `identity` (proven overrides included).
    #[must_use]
    pub const fn from_proven(identity: ProvenBrepIdentity<'a>) -> Self {
        Self {
            identity,
            cache: OnceCell::new(),
            face_caches: KeptFaceCaches::new(),
            bbox: OnceCell::new(),
            cylinders: OnceCell::new(),
        }
    }

    /// Queries of `b` with `identity` as the base naming, overriding edge/face keys where
    /// `b` records a proven producer geometry-owner key (`Brep::geometry_owner_keys`)
    /// ([`ProvenBrepIdentity::new`]).
    #[must_use]
    pub fn with_proven_owners(identity: BrepIdentity<'a>, b: &Brep) -> Self {
        Self::from_proven(ProvenBrepIdentity::new(identity, b))
    }

    /// The queries over a cache the caller already holds for the B-rep.
    #[must_use]
    pub fn with_cache(identity: BrepIdentity<'a>, cache: BrepCache) -> Self {
        Self {
            identity: ProvenBrepIdentity::plain(identity),
            cache: OnceCell::from(cache),
            face_caches: KeptFaceCaches::new(),
            bbox: OnceCell::new(),
            cylinders: OnceCell::new(),
        }
    }

    /// The kept face caches of this query.
    #[must_use]
    pub const fn face_caches(&self) -> &KeptFaceCaches {
        &self.face_caches
    }

    /// Cached 3D bounding box of `b` with default options.
    ///
    /// # Errors
    ///
    /// Those of [`calculate_bounding_box`].
    pub fn bounding_box(&self, k: &Kernel, b: &mut Brep) -> Result<Extent3d> {
        if let Some(&bbox) = self.bbox.get() {
            return Ok(bbox);
        }
        let bbox = calculate_bounding_box(k, b, BoundingBoxOptions::default())?;
        Ok(*self.bbox.get_or_init(|| bbox))
    }

    /// The base identities (without proven overrides).
    #[must_use]
    pub const fn identity(&self) -> BrepIdentity<'a> {
        self.identity.base()
    }

    /// The effective [`BrepIdentity`], including any proven geometry-owner overrides
    /// recorded on the B-rep when built with [`Self::of_brep`] or
    /// [`Self::with_proven_owners`] (the same as [`BrepIdentity::of_brep`]'s
    /// [`ProvenBrepIdentity::identity`]).
    #[must_use]
    pub fn effective_identity(&self) -> BrepIdentity<'_> {
        self.identity.identity()
    }

    /// The cache of `b`, built keyed by the identities when first asked for.
    ///
    /// # Errors
    ///
    /// Those of [`make_brep_cache`].
    pub fn cache(&self, k: &Kernel, b: &Brep) -> Result<&BrepCache> {
        if let Some(cache) = self.cache.get() {
            return Ok(cache);
        }
        let identity = self.effective_identity();
        let cache = make_brep_cache(k, CacheSource::Brep(b), identity.keys)?;
        Ok(self.cache.get_or_init(|| cache))
    }

    /// Mutable ray solve used by region nesting after stitching. Keeps lazy trim
    /// preparation in the original solve order. A distance limit only clips the ray;
    /// inside it the query still returns the nearest geometric hit.
    pub fn ray_fire_live(
        &self,
        k: &Kernel,
        b: &mut Brep,
        start: Point3,
        direction: Vec3,
        tolerance: f64,
        limit: Option<f64>,
    ) -> Result<crate::topology::brep::p2::RayFireResult> {
        let identity = self.effective_identity();
        let cache = self.cache(k, b)?;
        let bbox = self.bounding_box(k, b)?;
        crate::topology::brep::p2::ray_fire_with_bbox_and_solver(
            k,
            b,
            bbox,
            start,
            direction,
            tolerance,
            limit,
            |b, point, options| {
                solve_mutable_brep_point_kept(
                    k,
                    b,
                    &identity,
                    cache,
                    &self.face_caches,
                    point,
                    options,
                )
            },
        )
    }

    /// (Not upstream) The first face of `b` that `ray` meets, with the (u, v) of the face's
    /// surface there, the surface's point and the distance along the ray; `None` when the ray
    /// meets no face. The hits are the ray fire's solve ([`bp2::ray_fire`]'s: the B-rep point
    /// solve, [`SolverOperation::Rayfire`], every solution), each a face's surface met by the
    /// ray (`GlobalLineIntersect`) inside the face's trim, at the B-rep's zone tolerance
    /// ([`brep_zone_tol_3d`]) plus the face's own, and no farther behind the origin than the
    /// solve's zero. Each is a hit of the faces at its point as [`face_hits`] finds them:
    /// those of the vertex, edge or face there at the zone tolerance, else those of the
    /// solution's own vertex, edge or face (a ray through a seam, an edge or a corner meets
    /// each face there). The first is the nearest, and of hits at one distance the one on
    /// the first face in `b`'s face order (`GetFaces`), as `face_hits` orders them. Its
    /// (u, v) is the solution's when the solution is on that face, else that of the face's
    /// surface point nearest the ray's point there; a face without one is passed over for
    /// the next hit. Its distance is the solution's, clamped at 0 (a hit within the solve's
    /// zero behind the origin is at the origin), and its point is the surface's at its
    /// (u, v). A sheet is hit from either side. The solve may make missing UV trim curves
    /// on `b`, as a ray fire does.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a hit face without a surface; those of the cache, the
    /// solve and the surface's evaluation.
    pub fn first_face_hit(&self, k: &Kernel, b: &mut Brep, ray: Ray) -> Result<Option<FaceRayHit>> {
        let cache = self.cache(k, b)?;
        self.first_face_hit_in(k, &mut BrepEdit::new(b), cache, &self.face_caches, ray)
    }

    /// (Not upstream) [`Self::first_face_hit`] walking `cache`, a B-rep cache of `b` that its
    /// caller keeps between rays (made as [`Self::cache`] makes it, for `b` as it is now),
    /// with the face surface caches `faces` holds from earlier solves of `b` unchanged since
    /// (kept for the next as this query keeps its own), instead of the ones this query
    /// makes: the same hit, without the trees of every face, and a face's trimmed cache,
    /// made again for each ray.
    ///
    /// # Errors
    ///
    /// As [`Self::first_face_hit`].
    pub fn first_face_hit_in(
        &self,
        k: &Kernel,
        b: &mut BrepEdit<'_>,
        cache: &BrepCache,
        faces: &KeptFaceCaches,
        ray: Ray,
    ) -> Result<Option<FaceRayHit>> {
        let tolerance = brep_zone_tol_3d(k, b, SmallTopoType::NormalSize);
        let identity = self.effective_identity();
        let vectors = [ray.direction];
        let solutions = solve_mutable_brep_point_kept(
            k,
            b.reborrow(),
            &identity,
            cache,
            faces,
            ray.origin,
            TopologySolveOptions {
                operation: SolverOperation::Rayfire,
                requested: SolutionRequested::All,
                tolerance_3d: tolerance,
                best_answer_so_far_sq: BIG_DOUBLE,
                opt_vectors: &vectors,
            },
        )?;
        let order = bp1::faces(b, None)?;
        let rank = |f: FaceId| order.iter().position(|&g| g == f).unwrap_or(usize::MAX);
        let all = solutions.as_slice();
        // nearest first; the solutions at one distance are taken together, and those of a
        // farther distance only when no nearer one gives a hit
        let mut nearest_first: Vec<(f64, usize)> = all
            .iter()
            .enumerate()
            .map(|(index, solution)| (solution.start.solution_value, index))
            .collect();
        nearest_first.sort_by(|p, q| p.0.total_cmp(&q.0));
        for at_one_distance in nearest_first.chunk_by(|p, q| p.0.total_cmp(&q.0).is_eq()) {
            // the faces at each solution's point as `face_hits` finds them: those of the
            // vertex, edge or face there at the zone tolerance (`entity_at`, its errors
            // returned as `face_hits` returns them), else those of the solution's own
            // vertex, edge or face
            let mut met: Vec<(usize, FaceId, f64, usize)> = Vec::new();
            for &(distance, index) in at_one_distance {
                let Some(solution) = all.get(index) else {
                    continue;
                };
                let on_ray = ray.origin + ray.direction * distance;
                let entity = match self.entity_at_in(k, b, cache, faces, on_ray, tolerance)? {
                    Some(entity) => Some(entity),
                    None => solution
                        .objects
                        .first()
                        .copied()
                        .flatten()
                        .and_then(|object| bp2::cache_entity(object).ok()),
                };
                let faces = match entity {
                    Some(EntityRef::Vertex(v)) => vertex::faces(b, v).unwrap_or_default(),
                    Some(EntityRef::Edge(e)) => edge::faces(b, e, None).unwrap_or_default(),
                    Some(EntityRef::Face(f)) => vec![f],
                    _ => Vec::new(),
                };
                for face in faces {
                    met.push((rank(face), face, distance, index));
                }
            }
            // at one distance in `GetFaces` order, as `face_hits` orders its hits
            met.sort_by_key(|hit| hit.0);
            for (_, face, distance, index) in met {
                let Some(solution) = all.get(index) else {
                    continue;
                };
                let surface = face::p2::surface(b, face)?.ok_or_else(|| {
                    SolidError::invalid_input(OP_FIRST_HIT, "a face without a surface")
                })?;
                // the solution's (u, v) when it is a solution on this face; else that of
                // the surface's point nearest the ray's point there, and a face without
                // one is passed over
                let uv = match solution.objects.first().copied().flatten() {
                    Some(CacheObject::Face(f)) if f == face => {
                        Point2::new(solution.start.param(0)?, solution.start.param(1)?)
                    }
                    _ => {
                        let on_ray = ray.origin + ray.direction * distance;
                        let nearest = surface_closest_point(k, surface, on_ray).ok();
                        let Some(&uv) = nearest.as_ref().and_then(|n| n.uvs.first()) else {
                            continue;
                        };
                        uv
                    }
                };
                return Ok(Some(FaceRayHit {
                    face,
                    uv,
                    point: surface.evaluate_point(k, uv)?,
                    distance: distance.max(0.0),
                }));
            }
        }
        Ok(None)
    }

    /// (Not upstream) The lowest dimensional vertex, edge or face of `b` within `tolerance`
    /// of `point` (the boundary solve of [`Self::point_3d_classify`]); none when it is on no
    /// face.
    pub fn entity_at(
        &self,
        k: &Kernel,
        b: &mut Brep,
        point: Point3,
        tolerance: f64,
    ) -> Result<Option<EntityRef>> {
        let cache = self.cache(k, b)?;
        self.entity_at_in(
            k,
            &mut BrepEdit::new(b),
            cache,
            &self.face_caches,
            point,
            tolerance,
        )
    }

    /// [`Self::entity_at`] walking `cache` and `faces` ([`Self::first_face_hit_in`]'s).
    fn entity_at_in(
        &self,
        k: &Kernel,
        b: &mut BrepEdit<'_>,
        cache: &BrepCache,
        faces: &KeptFaceCaches,
        point: Point3,
        tolerance: f64,
    ) -> Result<Option<EntityRef>> {
        let identity = self.effective_identity();
        let solutions = solve_mutable_brep_point_kept(
            k,
            b.reborrow(),
            &identity,
            cache,
            faces,
            point,
            TopologySolveOptions {
                operation: SolverOperation::Intersect,
                requested: SolutionRequested::Single,
                tolerance_3d: tolerance,
                best_answer_so_far_sq: 0.0,
                opt_vectors: &[],
            },
        )?;
        let Some(object) = solutions
            .get(0)
            .and_then(|s| s.objects.first().copied().flatten())
        else {
            return Ok(None);
        };
        Ok(Some(bp2::cache_entity(object)?))
    }

    /// `SmBrep::Point3DClassify`: classifies `point` (zone tolerance
    /// `point_zone_tol_3d`) against `b`, the B-rep this query was built for. With
    /// `do_boundary_intersections` the lowest dimensional vertex, edge or face the point
    /// lies on (`BrepPointSolve`, `SM_SO_INTERSECT`, single solution) is the answer when
    /// there is one. Otherwise the region: the only one when there is one, else the
    /// region a ray fire ([`bp2::ray_fire`]) from the point finds along `+x` (then `-x`
    /// when that fails), then `+y`/`-y`, then `+z`/`-z` while none was found. The ray
    /// fires may make missing UV trim curves on `b` (upstream's `const` method makes them
    /// too); a caller holding the B-rep shared classifies on a copy.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when no ray finds a region; those of the boundary solve, the region list
    /// and the classification load; errors of the ray fires that have no upstream
    /// status ([`SolidError::Unported`], a port invariant, a stale id), which are not
    /// treated as a missed ray.
    pub fn point_3d_classify(
        &self,
        k: &Kernel,
        b: &mut Brep,
        point: Point3,
        point_zone_tol_3d: f64,
        do_boundary_intersections: bool,
    ) -> Result<PointClassification<EntityRef>> {
        self.classify(
            k,
            Target::Own(b),
            point,
            point_zone_tol_3d,
            do_boundary_intersections,
        )
    }

    /// [`BrepQuery::point_3d_classify`] on `target`.
    fn classify(
        &self,
        k: &Kernel,
        mut target: Target<'_>,
        point: Point3,
        point_zone_tol_3d: f64,
        do_boundary_intersections: bool,
    ) -> Result<PointClassification<EntityRef>> {
        let identity = self.effective_identity();
        let BrepIdentity {
            brep_id,
            keys,
            owner_of,
        } = identity;

        // init output
        let mut pc = PointClassification::new(point_zone_tol_3d);
        pc.set_class_object(PointClassType::Unknown, None);
        pc.set_src_zone_tol_3d(point_zone_tol_3d);

        // Intersect the point with the boundary elements of the Brep
        if do_boundary_intersections {
            let options = TopologySolveOptions {
                operation: SolverOperation::Intersect,
                requested: SolutionRequested::Single,
                tolerance_3d: point_zone_tol_3d,
                best_answer_so_far_sq: 0.0,
                opt_vectors: &[],
            };
            // XSects point with the Brep verts, edges, and faces returning lowest dim
            // topology intersection found.
            // A face-owned surface cache needs mutable access to its actual face.
            // A shared target without faces cannot reach that lookup and can use
            // the read-only solver without copying the B-rep.
            let solutions = if matches!(&target, Target::Shared { .. })
                && target.shared().faces().ids().next().is_none()
            {
                let b = target.shared();
                let objects = BrepObjects {
                    preparation: None,
                    brep: b,
                    brep_id,
                    cache: Some(self.cache(k, b)?),
                    keys,
                    owner_of,
                };
                TopologySolver::brep_point_solve(
                    k,
                    &objects,
                    Some(CacheObject::Brep),
                    point,
                    options,
                )?
            } else {
                let b = target.mutable()?;
                let cache = self.cache(k, b)?;
                solve_mutable_brep_point_kept(
                    k,
                    b.into(),
                    &identity,
                    cache,
                    &self.face_caches,
                    point,
                    options,
                )?
            };

            // when the point is on a Brep Face
            if let Some(sol) = solutions.get(0) {
                // Just grab the first one -- we asked for Single.
                let object = sol.objects[0].ok_or_else(|| {
                    crate::error::Failure::new(OP_CLASSIFY, QueryFailure::Defect { why: "the B-rep point solve fills the first object slot of each solution it returns" }).with_status(crate::error::SM_ERR_NULL_POINTER).into_error()
                })?;
                pc.load_from_intersection(
                    point_zone_tol_3d,
                    bp2::cache_entity(object)?,
                    &sol.start,
                    0,
                    BIG_DOUBLE,
                )?;
                return Ok(pc);
            }
        } // end bDoBoundaryIntersections check

        // get Brep->Regions
        let regions = bp1::regions(target.shared(), None)?;

        // Check for special case where only one region exists then we
        // do not have to do any ray firing.
        if let [region] = regions.as_slice() {
            pc.set_class_object(PointClassType::Region, Some(EntityRef::Region(*region)));
            pc.set_gap_3d(0.0);
            pc.set_pre_snap_param(BIG_DOUBLE);
            return Ok(pc);
        }

        // Now do a ray fire to determine which region this lies in. Fire extra rays
        // only if the first rays fail: `Some(region)` on success (the region may be
        // none), `None` on failure.
        // (the solve of each ray fire builds the cache when needed; the face caches its
        // solves make are kept for the next, `bp2::ray_fire` on them)
        // the axes in firing order, those that graze a cylinder last
        let cylinders = if let Some(c) = self.cylinders.get() {
            c
        } else {
            let c = body_cylinders(target.shared())?;
            self.cylinders.get_or_init(|| c)
        };
        let rays = classify_rays(cylinders, point, point_zone_tol_3d);
        let mut fire = |direction: Vec3| -> Result<Option<Option<RegionId>>> {
            let b = target.mutable()?;
            let fired = self.cache(k, b).and_then(|cache| {
                let bbox = self.bounding_box(k, b)?;
                bp2::ray_fire_with_bbox_and_solver(
                    k,
                    b,
                    bbox,
                    point,
                    direction,
                    point_zone_tol_3d,
                    None,
                    |b, point, options| {
                        solve_mutable_brep_point_kept(
                            k,
                            b,
                            &identity,
                            cache,
                            &self.face_caches,
                            point,
                            options,
                        )
                    },
                )
            });
            Ok(native_failure(fired)?.map(|r| r.region))
        };
        let mut region = None;
        for (forward, backward) in rays {
            region = match fire(forward)? {
                Some(r) => r,
                None => fire(backward)?.flatten(),
            };
            if region.is_some() {
                break;
            }
        }

        let region =
            region.ok_or_else(|| SolidError::query(OP_CLASSIFY, QueryFailure::RegionNotFound))?;

        // load output
        pc.set_class_object(PointClassType::Region, Some(EntityRef::Region(region)));
        pc.set_deviation(0.0); // SM_USE_OLDTOL
        pc.set_pre_snap_param(BIG_DOUBLE);
        Ok(pc)
    }
}

/// The B-rep's ray queries at a shell (`SmShell::RayFire`): the shape solve reads the
/// B-rep's geometry under these identities, without the B-rep's cache (a shape has
/// its own trees), and the hits are its vertices, edges and faces.
impl crate::topology::shell::ShellRayWorld<CacheObject> for BrepQuery<'_> {
    type Objects<'a>
        = BrepObjects<'a>
    where
        Self: 'a;

    fn objects<'a>(&'a self, brep: (BrepId, &'a Brep)) -> Result<BrepObjects<'a>> {
        let (brep_id, brep) = brep;
        let identity = self.effective_identity();
        if brep_id != identity.brep_id {
            return Err(SolidError::invalid_input(
                "query::brep::BrepQuery::objects",
                "ray fire on another B-rep than the query's",
            ));
        }
        Ok(BrepObjects {
            preparation: None,
            brep,
            brep_id,
            cache: None,
            keys: identity.keys,
            owner_of: identity.owner_of,
        })
    }

    fn objects_for_preparation<'a>(
        &'a self,
        brep: (BrepId, &'a Brep),
        preparation: &'a RayPreparation,
    ) -> Result<BrepObjects<'a>> {
        let mut objects = self.objects(brep)?;
        objects.preparation = Some(preparation);
        Ok(objects)
    }

    fn solve_shape_on_view(
        &self,
        k: &Kernel,
        brep: (BrepId, &Brep),
        preparation: &RayPreparation,
        shape: &crate::geom::object::Shape,
        point: Point3,
        options: TopologySolveOptions<'_>,
    ) -> Result<crate::geom::solution_array::SolutionArray<CacheObject>> {
        let objects = self.objects_for_preparation(brep, preparation)?;
        TopologySolver::shape_point_solve(k, &objects, shape, point, options)
    }

    fn solve_shape_ray(
        &self,
        k: &Kernel,
        brep: &mut Brep,
        brep_id: BrepId,
        shape: &crate::geom::object::Shape,
        point: Point3,
        options: TopologySolveOptions<'_>,
    ) -> Result<crate::geom::solution_array::SolutionArray<CacheObject>> {
        let identity = self.effective_identity();
        if brep_id != identity.brep_id {
            return Err(SolidError::invalid_input(
                "query::brep::BrepQuery::solve_shape_ray",
                "ray fire on another B-rep",
            ));
        }
        ray::solve_mutable_ray(k, brep, &identity, shape, point, options)
    }

    fn class_entity(&self, object: CacheObject) -> Option<EntityRef> {
        bp2::cache_entity(object).ok()
    }
}

/// Point classification against a B-rep the caller holds shared: its [`BrepQuery`], and
/// a private copy for face boundary solves and ray fires, which may add missing UV trim
/// curves (upstream's `const` `Point3DClassify` adds them to the B-rep itself). The
/// copy is made when either solve first needs it. Keep one per B-rep state and classify
/// every point through it: the copy and the cache are made once.
#[derive(Debug)]
pub struct BrepClassifier<'a, 'b> {
    query: BrepQuery<'a>,
    source: &'b Brep,
    copy: Option<Brep>,
}

impl<'b> BrepClassifier<'static, 'b> {
    /// The classifier of `brep` at [`BrepId`] `0`, resolving records by `brep`'s naming
    /// scheme and proven producer geometry-owner identities ([`BrepQuery::of_brep`]).
    #[must_use]
    pub fn of_brep(brep: &'b Brep) -> Self {
        Self::of_brep_with_id(BrepId::from_index(0), brep)
    }

    /// The classifier of `brep` at `brep_id`, resolving records by `brep`'s naming
    /// scheme and proven producer geometry-owner identities
    /// ([`BrepQuery::of_brep_with_id`]).
    #[must_use]
    pub fn of_brep_with_id(brep_id: BrepId, brep: &'b Brep) -> Self {
        Self {
            query: BrepQuery::of_brep_with_id(brep_id, brep),
            source: brep,
            copy: None,
        }
    }
}

impl<'a, 'b> BrepClassifier<'a, 'b> {
    /// The classifier of `brep` with `identity` (nothing is copied or built yet).
    #[must_use]
    pub const fn new(brep: &'b Brep, identity: BrepIdentity<'a>) -> Self {
        Self {
            query: BrepQuery::new(identity),
            source: brep,
            copy: None,
        }
    }

    /// The B-rep the classifications run on (the private copy once made; its regions
    /// are the caller's).
    #[must_use]
    pub fn brep(&self) -> &Brep {
        self.copy.as_ref().unwrap_or(self.source)
    }

    /// Whether a classification has copied the B-rep.
    #[must_use]
    pub const fn has_copied(&self) -> bool {
        self.copy.is_some()
    }

    /// [`BrepQuery::point_3d_classify`] on the B-rep, copied when a face boundary solve
    /// or ray fire first needs it.
    ///
    /// # Errors
    ///
    /// Those of [`BrepQuery::point_3d_classify`].
    pub fn point_3d_classify(
        &mut self,
        k: &Kernel,
        point: Point3,
        point_zone_tol_3d: f64,
        do_boundary_intersections: bool,
    ) -> Result<PointClassification<EntityRef>> {
        let target = Target::Shared {
            source: self.source,
            copy: &mut self.copy,
        };
        self.query.classify(
            k,
            target,
            point,
            point_zone_tol_3d,
            do_boundary_intersections,
        )
    }
}
