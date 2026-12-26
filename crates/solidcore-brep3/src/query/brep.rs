// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::brep::*;
pub(crate) use ::solidcore_geometry4::query::brep::*;
pub(crate) use ::solidcore_geometry6::query::brep::*;
pub(crate) use ::solidcore_brep1::query::brep::*;
pub(crate) use ::solidcore_brep2::query::brep::*;
use crate::methods::*;

pub(crate) mod ray {
    pub(crate) use ::solidcore_geometry4::query::brep::ray::*;
    pub(crate) use ::solidcore_geometry6::query::brep::ray::*;
    pub(crate) use ::solidcore_brep1::query::brep::ray::*;
    pub(crate) use ::solidcore_brep2::query::brep::ray::*;
}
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
use crate::intersect::api_intersectors::CURVE_TOLERANCE;
use crate::intersect::point_class::{PointClassType, PointClassification};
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
pub const OP_CLASSIFY: &str = "query::brep::BrepQuery::point_3d_classify";
const OP_RAY: &str = "query::brep::Ray::new";
pub const OP_FIRST_HIT: &str = "query::brep::BrepQuery::first_face_hit";
pub const OP_FACE_HITS: &str = "query::brep::face_hits";
const OP_EVAL_POINT: &str = "query::brep::evaluate_surface_point";
const OP_EVAL_DERIVS: &str = "query::brep::evaluate_surface_derivatives";

/// The fewest edges or faces [`calculate_tight_bounding_box`] works out ahead, beside each
/// other: below it a worker's start costs about what their boxes do.
const AHEAD_FROM: usize = 8;

/// Item `i` of what was worked out ahead (`None` where nothing was, or nothing for it).
pub fn take_ahead<T>(ahead: &mut Option<Vec<Option<T>>>, i: usize) -> Option<T> {
    ahead.as_mut()?.get_mut(i)?.take()
}

/// `work` for each of `items` that `may_need` picks, worked out beside each other
/// ([`crate::beside::work_beside`]), laid out by item (`None` for the others): `None`, before
/// any item is picked, where the helper [`declines`](crate::beside::declines); for fewer
/// than [`AHEAD_FROM`] such items; or where nothing is worked out beside each other.
pub fn ahead_for<I: Copy + Sync, T: Send>(
    k: &Kernel,
    items: &[I],
    may_need: impl Fn(I) -> bool,
    work: impl Fn(&Kernel, I) -> Option<T> + Sync,
) -> Option<Vec<Option<T>>> {
    if crate::beside::declines(k) {
        return None;
    }
    let picked: Vec<usize> = (0..items.len())
        .filter(|&i| items.get(i).is_some_and(|&item| may_need(item)))
        .collect();
    if picked.len() < AHEAD_FROM {
        return None;
    }
    let made = crate::beside::work_beside(k, picked.len(), |wk, j| {
        work(wk, *items.get(*picked.get(j)?)?)
    })?;
    let mut laid: Vec<Option<T>> = (0..items.len()).map(|_| None).collect();
    for (&i, (answer, _)) in picked.iter().zip(made) {
        if let Some(slot) = laid.get_mut(i) {
            *slot = answer;
        }
    }
    Some(laid)
}

/// [`calculate_tight_bounding_box`]'s edge pass worked out ahead, beside each other
/// ([`ahead_for`]): for each of `edges` with a curve other than a line, whose loose box is
/// not inside `vertex_box` (the box of the B-rep's vertices) or the boxes worked out ahead
/// so far ([`GrownBox`]), its tight box with the work it counted. The pass then takes an
/// edge's tight box from here where it would work it out itself (its loose box not inside
/// the box so far): the same query on the same B-rep, which it only reads, so the same box. An edge whose box fails, or is
/// not worked out here, is left to the pass, which works it out (and fails there) as before.
#[allow(clippy::type_complexity)] // each edge's box, as `qe::calculate_tight_bounding_box`'s
pub fn edges_ahead(
    k: &Kernel,
    b: &Brep,
    edges: &[crate::topology::EdgeId],
    vertex_box: &Extent3d,
) -> Option<Vec<Option<(Option<Extent3d>, Counted)>>> {
    let curved = |e: crate::topology::EdgeId| {
        b.edge(e)
            .ok()
            .and_then(|edge| edge.curve.as_ref())
            .is_some_and(|c| !matches!(c.kind(), crate::curve::curve::p2::CurveKind::Line(_)))
    };
    let grown = GrownBox::new(*vertex_box);
    ahead_for(k, edges, curved, |wk, e| {
        let loose = qe::calculate_bounding_box(wk, b, e, NORMAL_BOX, false)
            .ok()?
            .normal
            .unwrap_or_default();
        if grown.holds(&loose) {
            return None;
        }
        // (the loose box is the pass's own work: only the tight box's is counted here)
        wk.work_counters.reset();
        let tight = qe::calculate_tight_bounding_box(wk, b, e).ok()?;
        if let Some(tight) = &tight {
            grown.add(tight);
        }
        Some((tight, taken_counts(wk)))
    })
}

/// The box the workers of [`edges_ahead`] and [`faces_ahead`] have seen grow: the pass's box
/// as it starts, with every box they have worked out since. An item whose loose box lies in
/// it is passed over: the pass will most likely find it inside its own box by then, and if
/// not, it works the item out itself. So it decides only how much is worked out ahead, never
/// an answer, and the order the workers take items in changes no result.
pub struct GrownBox(std::sync::Mutex<Extent3d>);

impl GrownBox {
    pub fn new(start: Extent3d) -> Self {
        Self(std::sync::Mutex::new(start))
    }

    pub fn holds(&self, b: &Extent3d) -> bool {
        let grown = self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        b.is_contained_by(&grown, 0.0)
    }

    pub fn add(&self, b: &Extent3d) {
        let mut grown = self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        *grown = grown.union(b);
    }
}

/// The counts `k` holds, taken from it (its counters left empty).
pub fn taken_counts(k: &Kernel) -> Counted {
    k.work_counters.take_counted()
}

/// What [`faces_ahead`] reads besides the B-rep: the face pass's inputs as it starts.
pub struct FaceAheadInputs<'a> {
    /// Each edge's loose box, as the edge pass keeps it.
    pub edge_boxes: &'a std::collections::HashMap<crate::topology::EdgeId, Extent3d>,
    /// The box of the vertices and edges.
    pub brep_bbox: &'a Extent3d,
    /// Whether every vertex and edge box lies within the coordinate bound.
    pub coords_checked: bool,
    /// The face memo's salt, where the pass looks faces up in it.
    pub memo_salt: Option<crate::geom::content::ContentId>,
}

/// One face's work done ahead by [`faces_ahead`], each answer with the work it counted.
#[derive(Default)]
pub struct FaceAhead {
    /// [`qf3::adds_nothing_to_brep_box`]'s answer.
    pub adds_nothing: Option<(bool, Counted)>,
    /// [`qf3::calculate_tight_bounding_box_into`]'s box, where the face adds something.
    pub tight: Option<(Extent3d, Counted)>,
}

/// `SmBrep::UnLockBoundingBox`: forgets the locked box, if any.
pub fn unlock_bounding_box(b: &mut Brep) {
    b.set_locked_bounding_box(None);
}

/// The ray directions of [`BrepQuery::point_3d_classify`], in firing order: each axis
/// forward, then backward when the forward ray fails.
const CLASSIFY_RAYS: [(Vec3, Vec3); 3] = [
    (Vec3::new(1.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0)),
    (Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, -1.0, 0.0)),
    (Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.0, -1.0)),
];

/// The cylinders among `b`'s faces' surfaces, each as its axis's origin, its direction and its
/// radius, read once for a query ([`BrepQuery::point_3d_classify`] keeps them).
///
/// # Errors
///
/// Those of reading `b`'s faces.
pub fn body_cylinders(b: &Brep) -> Result<Vec<(Point3, Vec3, f64)>> {
    let mut cylinders = Vec::new();
    for f in bp1::faces(b, None)? {
        let Some(SurfaceKind::Cone(cone)) = b.face(f)?.surface.as_ref().map(Surface::kind) else {
            continue;
        };
        if !cone.is_cylinder() {
            continue;
        }
        let position = *cone.rev().position();
        let radius = cone.radius(0.0);
        if radius.is_finite() && radius > 0.0 {
            cylinders.push((position.origin(), position.z_axis(), radius));
        }
    }
    Ok(cylinders)
}

/// [`CLASSIFY_RAYS`] in the order [`BrepQuery::point_3d_classify`] fires them from `point`
/// (not upstream): upstream's order, but an axis whose line through `point` runs tangent to
/// one of `cylinders` ([`body_cylinders`]), or along its wall, within ten times `tol` goes after the others.
/// Models are drawn on the axes, so such a line is common (a hole's rim vertex at y = 20 and a
/// boss of radius 30 about y = 50, read along x); the ray along it is solved, and right, but
/// its graze costs 16 to 43 ms where a clean crossing costs under 0.2 ms. A point whose first
/// axis grazes nothing fires exactly upstream's rays; where every axis grazes, the order is
/// upstream's.
pub fn classify_rays(cylinders: &[(Point3, Vec3, f64)], point: Point3, tol: f64) -> Vec<(Vec3, Vec3)> {
    let band = 10.0 * tol;
    let grazes = |d: Vec3| {
        cylinders.iter().any(|&(origin, axis, radius)| {
            let w = point - origin;
            let n = d.cross(axis);
            let length = n.length();
            let distance = if length > 1e-9 {
                // the distance between the ray's line and the axis
                (w.dot(n) / length).abs()
            } else {
                // along the axis: the line's distance from it
                (w - axis * w.dot(axis)).length()
            };
            (distance - radius).abs() <= band
        })
    };
    let (clean, grazing): (Vec<_>, Vec<_>) = CLASSIFY_RAYS
        .into_iter()
        .partition(|&(forward, _)| !grazes(forward));
    clean.into_iter().chain(grazing).collect()
}

/// A ray (not upstream): a finite origin and a unit direction, so a distance along it is its
/// parameter. Made only by [`Ray::new`], which refuses what is no ray.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ray {
    pub origin: Point3,
    pub direction: Vec3,
}

impl Ray {
    /// The ray from `origin` along `direction`, made unit at any finite length
    /// ([`Vec3::length_and_unit`]).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a coordinate that is not finite, or a direction of no
    /// length: one whose length is below `SM_EFF_ZERO` ([`EFF_ZERO`]).
    pub fn new(origin: Point3, direction: Vec3) -> Result<Self> {
        let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
        if !(finite(origin) && finite(direction)) {
            return Err(SolidError::invalid_input(
                OP_RAY,
                "a coordinate that is not finite",
            ));
        }
        let no_length = || SolidError::invalid_input(OP_RAY, "a direction of no length");
        let (length, direction) = direction.length_and_unit().ok_or_else(no_length)?;
        if length < EFF_ZERO {
            return Err(no_length());
        }
        Ok(Self { origin, direction })
    }

    /// Where the ray starts.
    #[must_use]
    pub const fn origin(&self) -> Point3 {
        self.origin
    }

    /// Its unit direction.
    #[must_use]
    pub const fn direction(&self) -> Vec3 {
        self.direction
    }
}

/// The first face a ray meets ([`BrepQuery::first_face_hit`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceRayHit {
    /// The face.
    pub face: FaceId,
    /// The (u, v) of the face's surface at the hit.
    pub uv: Point2,
    /// The surface's point there.
    pub point: Point3,
    /// The ray's parameter at the hit: its distance from the origin along the ray.
    pub distance: f64,
}

/// A point where a ray meets a face ([`face_hits`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceHit {
    /// The face.
    pub face: FaceId,
    /// The point on the ray where it meets the face.
    pub point: Point3,
    /// Its distance from the ray's origin along the ray.
    pub distance: f64,
}

/// The class of `point`, found on face `f`, by the face's own classifier (`SmFace::PointClassify`
/// at `tolerance`, on the parameters of the surface point nearest it, which must lie within
/// `tolerance`): [`PointClassType::Face`] inside it, away from its boundary, a point the B-rep's
/// boundary solve ([`BrepQuery::entity_at`]) would place on the face too, at a fraction of its
/// cost (one face's loops, not the whole B-rep's trees); [`PointClassType::Edge`] /
/// [`PointClassType::Vertex`] on its boundary within `tolerance`; [`PointClassType::Unknown`]
/// off it. `None` when the classifier cannot say (no surface point within `tolerance` of
/// `point`, a refusal).
///
/// # Errors
///
/// A cancellation.
pub fn face_class(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    point: Point3,
    tolerance: f64,
) -> Result<Option<PointClassType>> {
    let Some(Some(surface)) = qf1::probe(face::p2::surface(b, f))? else {
        return Ok(None);
    };
    let Ok(nearest) = surface_closest_point(k, surface, point) else {
        return Ok(None);
    };
    let Some(&uv) = nearest.uvs.first() else {
        return Ok(None);
    };
    let on_surface = qf1::probe(surface.evaluate_point(k, uv))?;
    if !on_surface.is_some_and(|p| p.distance(point) <= tolerance) {
        return Ok(None);
    }
    let Some(source) = qf1::probe(b.face(f).map(|face| face.tolerance))? else {
        return Ok(None);
    };
    let mut pc = PointClassification::new(tolerance);
    let options = crate::query::face::p2::PointClassifyOptions {
        src_zone_tol_3d: source,
        ..Default::default()
    };
    let classified = qf1::probe(crate::query::face::p2::point_classify(
        k, b, f, uv, &mut pc, options,
    ))?;
    Ok(classified.map(|()| pc.point_class()))
}

/// What [`plane_crossing`] found.
pub enum PlaneCrossing {
    /// Not answered in closed form: the solves decide.
    Solve,
    /// The ray's segment passes the plane farther off than the reach: no point.
    Clear,
    /// The segment crosses the surface at these points (a plane once, a cylinder's side at
    /// most twice), none of them within the reach of the segment's ends.
    At(Vec<Point3>),
}

/// Where `ray`, over `0..far`, crosses the surface face `f` lies on, in closed form, for a
/// plane or a cylinder: [`PlaneCrossing::Clear`] when it does not come within `reach` of it
/// there, [`PlaneCrossing::At`] the crossings. [`PlaneCrossing::Solve`] (the solves decide) for a
/// face on any other surface; a ray lying within about 3° of a plane (`|n·d| < 0.05`) or of a
/// cylinder's axis, or passing within `reach` of a cylinder's side without crossing it clearly,
/// where the solves find stretches and grazes ([`crate::surface::cone::Cone::line_crossings`]);
/// and a crossing within `reach` of either end of the segment. Whether a crossing is on the face
/// is the face's to say ([`face_class`]).
///
/// # Errors
///
/// A cancellation.
pub fn plane_crossing(b: &Brep, f: FaceId, ray: Ray, far: f64, reach: f64) -> Result<PlaneCrossing> {
    let Some(Some(surface)) = qf1::probe(face::p2::surface(b, f))? else {
        return Ok(PlaneCrossing::Solve);
    };
    let plane = match surface.kind() {
        SurfaceKind::Plane(plane) => plane,
        SurfaceKind::Cone(cone) => {
            let Some(at) = cone.line_crossings(ray.origin, ray.direction, reach) else {
                return Ok(PlaneCrossing::Solve);
            };
            // a crossing within the reach of either end is the solves' to judge; one past the
            // segment by more is none of the segment's
            if at
                .iter()
                .any(|&t| (t.abs() <= reach) || ((t - far).abs() <= reach))
            {
                return Ok(PlaneCrossing::Solve);
            }
            let on: Vec<Point3> = at
                .into_iter()
                .filter(|&t| t > 0.0 && t < far)
                .map(|t| ray.origin + ray.direction * t)
                .collect();
            return Ok(if on.is_empty() {
                PlaneCrossing::Clear
            } else {
                PlaneCrossing::At(on)
            });
        }
        _ => return Ok(PlaneCrossing::Solve),
    };
    let (origin, normal, _) = plane.is_planar();
    let across = normal.dot(ray.direction);
    if across.is_nan() || across.abs() < 0.05 {
        return Ok(PlaneCrossing::Solve);
    }
    let at = normal.dot(origin - ray.origin) / across;
    if !at.is_finite() {
        return Ok(PlaneCrossing::Solve);
    }
    // (the plane farther than `reach` from the whole segment: no point within it)
    if at * across.abs() < -reach || (at - far) * across.abs() > reach {
        return Ok(PlaneCrossing::Clear);
    }
    if at <= reach || at >= far - reach {
        return Ok(PlaneCrossing::Solve);
    }
    Ok(PlaneCrossing::At(vec![ray.origin + ray.direction * at]))
}

/// Whether `ray` passes clear of `face_box` ([`face_ray_box`]) as [`ray_clear_of_face`] asks:
/// never for no box or an empty one.
pub fn ray_clear_of_box(face_box: Option<Extent3d>, ray: Ray, reach: f64) -> bool {
    face_box.is_some_and(|face_box| {
        !face_box.has_negative_volume() && !face_box.meets_ray(ray.origin, ray.direction, reach)
    })
}

/// Whether the segment from `a` to `end` passes clear of the cylinder face `f` lies on: farther
/// than `reach` from the whole cylinder ([`crate::surface::cone::Cone::segment_misses_by`]). No
/// point of the segment is then within `reach` of the face, so a solve of it within `reach`
/// would find neither a point nor a stretch (as for [`ray_clear_of_face`]). A ray along the axis of a bore (a hole's, square to the face it is drilled in),
/// which a box does not rule out once the bore is not square to the world's axes and which
/// the solves are slow to settle beside the bore's wall, is answered without them. `false` for
/// a face on any other surface: only ever a saving.
///
/// # Errors
///
/// A cancellation.
pub fn segment_clear_of_cylinder(
    b: &Brep,
    f: FaceId,
    a: Point3,
    end: Point3,
    reach: f64,
) -> Result<bool> {
    let Some(Some(surface)) = qf1::probe(face::p2::surface(b, f))? else {
        return Ok(false);
    };
    Ok(matches!(surface.kind(), SurfaceKind::Cone(c) if c.segment_misses_by(a, end, reach)))
}

/// The distance of a hit from `along`, a solved point's distance along the ray: at least 0 (a
/// point within the solve's zero behind the origin is at the origin).
///
/// # Errors
///
/// [`QueryFailure::Defect`] for a distance that is not finite.
pub fn hit_distance(along: f64) -> Result<f64> {
    if !along.is_finite() {
        return Err(SolidError::query(
            OP_FACE_HITS,
            QueryFailure::Defect {
                why: "a point a curve/face solve gave on the ray's finite segment is at no finite distance along the ray",
            },
        ));
    }
    Ok(along.max(0.0))
}

/// Adds the hit of `face` at `point` to [`face_hits`]' `hits`, with the face's place in
/// `faces`, unless `face` has one within twice `tolerance` of it: two solved points of one
/// crossing are each within the tolerance of it.
pub fn add_hit(
    hits: &mut Vec<(Option<usize>, FaceHit)>,
    faces: &[FaceId],
    face: FaceId,
    point: Point3,
    distance: f64,
    tolerance: f64,
) {
    let again = hits
        .iter()
        .any(|(_, h)| h.face == face && h.point.distance(point) <= 2.0 * tolerance);
    if !again {
        hits.push((
            faces.iter().position(|&g| g == face),
            FaceHit {
                face,
                point,
                distance,
            },
        ));
    }
}

/// The B-rep a classification runs on: the caller's, lent mutably, or one it holds
/// shared, copied when a face boundary solve or ray fire needs it mutably.
pub enum Target<'t> {
    Own(&'t mut Brep),
    Shared {
        source: &'t Brep,
        copy: &'t mut Option<Brep>,
    },
}

impl Target<'_> {
    /// The B-rep as it stands (the copy once made: it may hold new UV trim curves).
    pub fn shared(&self) -> &Brep {
        match self {
            Self::Own(b) => b,
            Self::Shared { source, copy } => copy.as_ref().unwrap_or(source),
        }
    }

    /// The B-rep to edit, copying a shared one first: the copy stands for the B-rep
    /// ([`Brep::clone_standing_for_self`]), so its geometry keeps naming its edges and
    /// faces and the face boundary solves' and ray fires' caches hold them.
    pub fn mutable(&mut self) -> Result<&mut Brep> {
        match self {
            Self::Own(b) => Ok(b),
            Self::Shared { source, copy } => match copy {
                Some(b) => Ok(b),
                None => Ok(copy.insert(source.clone_standing_for_self()?)),
            },
        }
    }
}

/// `SmApiEvaluateSurfacePoint`: the point of `surface` at `uv`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] without a surface or for a parameter outside (or NaN
/// against) the surface's natural domain; those of [`Surface::evaluate_point`].
pub fn evaluate_surface_point(k: &Kernel, surface: Option<&Surface>, uv: Point2) -> Result<Point3> {
    checked_surface(k, surface, uv, OP_EVAL_POINT)?.evaluate_point(k, uv)
}

/// `SmApiEvaluateSurfaceDerivatives`: the point and first derivatives `(P, Du, Dv)` of
/// `surface` at `uv`, from the upper interval in both directions on a knot
/// (`Evaluate1stDerivatives(uv, TRUE, TRUE)`).
///
/// # Errors
///
/// Those of [`evaluate_surface_point`]'s input checks; those of
/// [`Surface::evaluate_1st_derivatives`].
pub fn evaluate_surface_derivatives(
    k: &Kernel,
    surface: Option<&Surface>,
    uv: Point2,
) -> Result<(Point3, Vec3, Vec3)> {
    checked_surface(k, surface, uv, OP_EVAL_DERIVS)?.evaluate_1st_derivatives(k, uv, true, true)
}

/// `SmDecimateVertexAttr(lAttributeID, eBehavior)` (upstream default
/// [`Behavior::Copy`]): sort index `0`, class not computed, vertex distance
/// `-SM_BIG_DOUBLE`, no face error, zero average normal.
#[must_use]
pub fn decimate_vertex_attribute(attribute_id: u64, behavior: Behavior) -> Attribute {
    Attribute::with_value(
        attribute_id,
        behavior,
        AttributeValue::DecimateVertex(DecimateVertexData {
            sort_index: 0,
            vertex_class: PolyVertexClass::NotComputed,
            vertex_distance: -BIG_DOUBLE,
            max_face_error: 0.0,
            average_plane_normal: Vec3::new(0.0, 0.0, 0.0),
        }),
    )
}

/// `SmQuadricVertexAttr(lAttributeID, eBehavior)` (upstream default
/// [`Behavior::Copy`]): the zero error form.
#[must_use]
pub fn quadric_vertex_attribute(attribute_id: u64, behavior: Behavior) -> Attribute {
    let zero = Vec3::new(0.0, 0.0, 0.0);
    Attribute::with_value(
        attribute_id,
        behavior,
        AttributeValue::QuadricVertex(QuadricVertexData {
            q: [zero, zero, zero],
            b: zero,
            c: 0.0,
        }),
    )
}

/// `SmQuadricEdgeAttr(lAttributeID, eBehavior)` (upstream default [`Behavior::Copy`]):
/// the origin as new point, no error, no sort index.
#[must_use]
pub fn quadric_edge_attribute(attribute_id: u64, behavior: Behavior) -> Attribute {
    Attribute::with_value(
        attribute_id,
        behavior,
        AttributeValue::QuadricEdge(QuadricEdgeData {
            new_point: Vec3::new(0.0, 0.0, 0.0),
            error: 0.0,
            sort_index: None,
        }),
    )
}
