// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::brep::*;
pub(crate) use ::solidcore_geometry4::query::brep::*;
pub(crate) use ::solidcore_geometry6::query::brep::*;
pub(crate) use ::solidcore_brep1::query::brep::*;
pub(crate) use ::solidcore_brep2::query::brep::*;
pub(crate) use ::solidcore_brep3::query::brep::*;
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
use crate::intersect::api_intersectors::{
    intersect_curve_face_keeping, CurveHits, CURVE_TOLERANCE,
};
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

/// [`calculate_tight_bounding_box`]'s face pass, its costly part worked out ahead, beside
/// each other ([`ahead_for`]): for each face the pass may solve, whether it adds nothing to
/// the box ([`qf3::adds_nothing_to_brep_box`]) and else its tight box
/// ([`qf3::calculate_tight_bounding_box_into`]), on `b` as it stands, read only
/// ([`LazyBrep::Prepared`]: a face whose box would make a UV trim or another edit is not
/// worked out). The pass decides face by face, in its order, as before (the faces skipped,
/// the memo, the cone and sphere faces, what is added to the box), and takes a face's
/// answers from here where it would work them out itself, while nothing has written to the
/// B-rep since ([`Brep::write_stamps`]): the same queries on the same B-rep, so the same
/// answers, a prepared B-rep's classifications being its own
/// ([`crate::query::face::p2::point_classify_prepared`]).
///
/// Faces the pass passes over without solving are not worked out: one in the memo, one whose
/// loose box is inside the box of the vertices and edges, or of the faces worked out ahead
/// so far ([`GrownBox`]), and cone and sphere faces, which the pass bounds by their own
/// points; nor analytic planes, which it bounds at little cost. A face whose work fails, or is not worked out here, is left to the
/// pass, which works it out (and fails there) as before.
fn faces_ahead(
    k: &Kernel,
    b: &Brep,
    faces: &[FaceId],
    inputs: &FaceAheadInputs<'_>,
) -> Option<Vec<Option<FaceAhead>>> {
    use crate::query::face::bounds_memo;
    let curved = |f: FaceId| {
        b.face(f)
            .ok()
            .and_then(|face| face.surface.as_ref())
            .is_some_and(|s| {
                !matches!(
                    s.kind(),
                    SurfaceKind::Plane(_) | SurfaceKind::Cone(_) | SurfaceKind::Sphere(_)
                )
            })
    };
    let grown = GrownBox::new(*inputs.brep_bbox);
    ahead_for(k, faces, curved, |wk, f| {
        let digest = inputs
            .memo_salt
            .and_then(|s| bounds_memo::face_digest(b, f, s));
        match digest.and_then(|d| bounds_memo::peek(wk, d)) {
            Some(bounds_memo::FaceBox::Exact(_)) => return None,
            Some(bounds_memo::FaceBox::Contained(upper))
                if upper.is_contained_by(inputs.brep_bbox, 0.0) =>
            {
                return None
            }
            _ => {}
        }
        let mut face_bbox =
            qf1::calculate_bounding_box_with_edges(wk, b, f, inputs.edge_boxes).ok()?;
        if grown.holds(&face_bbox) {
            return None;
        }
        // (the work above is the pass's own: only the answers' work is counted)
        wk.work_counters.reset();
        let adds_nothing = qf3::adds_nothing_to_brep_box(wk, b, f, inputs.coords_checked).ok()?;
        let mut ahead = FaceAhead {
            adds_nothing: Some((adds_nothing, taken_counts(wk))),
            tight: None,
        };
        if !adds_nothing
            && qf3::calculate_tight_bounding_box_into(
                wk,
                &mut LazyBrep::Prepared(b),
                f,
                &mut face_bbox,
            )
            .is_ok()
        {
            grown.add(&face_bbox);
            ahead.tight = Some((face_bbox, taken_counts(wk)));
        }
        Some(ahead)
    })
}

/// `SmBrep::CalculateTightBoundingBox`: the union of the vertex points, then of the
/// tight box of every edge and face whose loose box is not already inside the box so
/// far (the locked box is not used, nothing is expanded). A planar face with an edge
/// curve is not solved: the vertex and edge passes have taken its box; nor is a cone or
/// cylinder face whose edges all have curves, beyond its cone's candidate points (see the
/// module's deviations). The statuses of the edge and face boxes are ignored (also there).
///
/// # Errors
///
/// Those of the B-rep lists and vertex points; [`SolidError::Unported`] from the edge
/// and face boxes.
pub fn calculate_tight_bounding_box<'a>(
    k: &Kernel,
    b: impl Into<LazyBrep<'a>>,
) -> Result<Extent3d> {
    use crate::query::face::bounds_memo;

    let mut lb = b.into();
    let b = lb.get();
    let mut brep_bbox = Extent3d::new();
    let mut all_verts_in_bound = true;

    for v in bp1::vertices(b, None)? {
        let pt = vertex::point(b, v)?;
        if crate::limits::exceeds_coordinate_bound(pt.x)
            || crate::limits::exceeds_coordinate_bound(pt.y)
            || crate::limits::exceeds_coordinate_bound(pt.z)
        {
            all_verts_in_bound = false;
        }
        let v_bbox = Extent3d::from_point(pt);
        brep_bbox = brep_bbox.union(&v_bbox);
    }

    // Union all of the Tight Edge bounding boxes. Keep each edge's loose box so the face pass
    // does not recompute every curve's bounding box for each adjacent face. (not upstream)
    // cooperative cancellation once per edge and face (solidcore#3247).
    let mut edge_boxes: std::collections::HashMap<crate::topology::EdgeId, Extent3d> =
        std::collections::HashMap::new();
    let mut all_edges_in_bound = true;
    let edges = bp1::edges(b, None)?;
    // (not upstream: the edges' tight boxes worked out beside each other, `edges_ahead`)
    let mut ahead = edges_ahead(k, b, &edges, &brep_bbox);
    for (i, &e) in edges.iter().enumerate() {
        k.check_cancelled(OP_TIGHT_BOX)?;
        // (CalculateBoundingBox initialises the box first)
        let mut edge_bbox = qe::calculate_bounding_box(k, b, e, NORMAL_BOX, false)?
            .normal
            .unwrap_or_default();
        if qf3::box_exceeds_coordinate_bound(&edge_bbox) {
            all_edges_in_bound = false;
        }
        edge_boxes.insert(e, edge_bbox);
        if edge_bbox.is_contained_by(&brep_bbox, 0.0) {
            continue;
        }
        // (an edge without curve leaves the loose box)
        let tight = match take_ahead(&mut ahead, i) {
            Some((tight, counted)) => {
                k.work_counters.add_counted(&counted);
                tight
            }
            None => qe::calculate_tight_bounding_box(k, b, e)?,
        };
        if let Some(tight) = tight {
            edge_bbox = tight;
        }
        brep_bbox = brep_bbox.union(&edge_bbox);
    }

    let coords_checked = all_verts_in_bound && all_edges_in_bound;
    let prepared_only = matches!(lb, LazyBrep::Prepared(_));
    let memo_salt = bounds_memo::salt(k, b);
    let record_face_box = |lb: &LazyBrep<'_>, f: FaceId, entry: bounds_memo::FaceBox| {
        if let Some(after) = memo_salt.and_then(|s| bounds_memo::face_digest(lb.get(), f, s)) {
            bounds_memo::insert(k, after, entry);
        }
    };

    // Not upstream: the faces' boxes worked out ahead, beside each other (`faces_ahead`),
    // on the B-rep as it stands now; taken below only while nothing has written to it since.
    let faces = bp1::faces(b, None)?;
    let mut ahead = faces_ahead(
        k,
        b,
        &faces,
        &FaceAheadInputs {
            edge_boxes: &edge_boxes,
            brep_bbox: &brep_bbox,
            coords_checked,
            memo_salt: memo_salt.filter(|_| !prepared_only),
        },
    );
    let stamps = ahead.as_ref().map(|_| b.write_stamps());

    // Union all of the Tight Face bounding boxes (upstream keeps `rFaceBBox` from face
    // to face, which matters only after a failure; the fork passes failures on).
    for (i, f) in faces.into_iter().enumerate() {
        k.check_cancelled(OP_TIGHT_BOX)?;
        // Not upstream (#25037): an analytic planar face with a curved/lined edge adds nothing
        // beyond the vertices and edges already in `brep_bbox` (checked in O(1) without
        // recomputing every edge's loose box).
        if qf3::analytic_plane_adds_nothing(k, lb.get(), f, coords_checked)? {
            continue;
        }
        // Not upstream (#25037): reuse an unchanged face's memoized tight box (or certified
        // contained upper bound) from an earlier body. `LazyBrep::Prepared` skips the lookup so
        // warm entries can never hide `PreparationRequired` (missing UV trims or trim-cache trees).
        if !prepared_only {
            if let Some(d) = memo_salt.and_then(|s| bounds_memo::face_digest(lb.get(), f, s)) {
                if let Some(cached) = bounds_memo::lookup(k, d) {
                    match cached {
                        bounds_memo::FaceBox::Exact(exact) => {
                            brep_bbox = brep_bbox.union(&exact);
                            continue;
                        }
                        bounds_memo::FaceBox::Contained(upper) => {
                            if upper.is_contained_by(&brep_bbox, 0.0) {
                                continue;
                            }
                        }
                    }
                }
            }
        }
        let mut face_bbox = qf1::calculate_bounding_box_with_edges(k, lb.get(), f, &edge_boxes)?;
        if face_bbox.is_contained_by(&brep_bbox, 0.0) {
            continue;
        }
        // Not upstream: a cone, cylinder or sphere face adds to the box only its analytic
        // candidate points that classify inside it; its edges' boxes are in the box already,
        // and solving the face would solve each of its edges again (#23166, #24861). Checked
        // before `adds_nothing_to_brep_box` so cones and spheres do not run a NURBS planarity
        // PseudoBox check on every hole wall (#25037).
        match qf3::cone_face_into_brep_box(
            k,
            &mut lb,
            f,
            coords_checked,
            &edge_boxes,
            &mut brep_bbox,
        )? {
            qf3::AnalyticFaceBox::Contained(upper) => {
                record_face_box(&lb, f, bounds_memo::FaceBox::Contained(upper));
                continue;
            }
            qf3::AnalyticFaceBox::Handled => continue,
            qf3::AnalyticFaceBox::NotHandled => {}
        }
        match qf3::sphere_face_into_brep_box(
            k,
            &mut lb,
            f,
            coords_checked,
            &edge_boxes,
            &mut brep_bbox,
        )? {
            qf3::AnalyticFaceBox::Contained(upper) => {
                record_face_box(&lb, f, bounds_memo::FaceBox::Contained(upper));
                continue;
            }
            qf3::AnalyticFaceBox::Handled => continue,
            qf3::AnalyticFaceBox::NotHandled => {}
        }
        // (what was worked out ahead for this face, while the B-rep is as it was then)
        let face_ahead = take_ahead(&mut ahead, i)
            .filter(|_| stamps.as_ref() == Some(&lb.get().write_stamps()))
            .unwrap_or_default();
        // Not upstream: a planar face (e.g. a flat B-spline) adds nothing beyond its vertices
        // and edges, which the box has already.
        let adds_nothing = match face_ahead.adds_nothing {
            Some((adds_nothing, counted)) => {
                k.work_counters.add_counted(&counted);
                adds_nothing
            }
            None => qf3::adds_nothing_to_brep_box(k, lb.get(), f, coords_checked)?,
        };
        if adds_nothing {
            continue;
        }
        match face_ahead.tight {
            Some((tight, counted)) => {
                k.work_counters.add_counted(&counted);
                face_bbox = tight;
            }
            None => qf3::calculate_tight_bounding_box_into(k, &mut lb, f, &mut face_bbox)?,
        }
        record_face_box(&lb, f, bounds_memo::FaceBox::Exact(face_bbox));
        brep_bbox = brep_bbox.union(&face_bbox);
    }

    Ok(brep_bbox)
}

/// `SmBrep::LockBoundingBox(bTight)` (upstream default `FALSE`): unlocks the box, then
/// computes it ([`calculate_tight_bounding_box`] with `tight`, else
/// [`calculate_bounding_box`] with the default arguments) and locks it. On failure the
/// box stays unlocked.
///
/// # Errors
///
/// Those of the box computation.
pub fn lock_bounding_box(k: &Kernel, b: &mut Brep, tight: bool) -> Result<()> {
    if b.locked_bounding_box().is_some() {
        unlock_bounding_box(b);
    }

    let bbox = if tight {
        calculate_tight_bounding_box(k, &mut *b)?
    } else {
        calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?
    };

    // Okay, now lock it.
    b.set_locked_bounding_box(Some(bbox));
    Ok(())
}

/// The box [`ray_clear_of_face`] tests face `f` by: a function of the face alone, so a caller
/// casting many rays makes it once ([`KeptRays`]). `None` when the face has none.
///
/// # Errors
///
/// A cancellation.
pub fn face_ray_box(k: &Kernel, b: &Brep, f: FaceId) -> Result<Option<Extent3d>> {
    let Some(Some(surface)) = qf1::probe(face::p2::surface(b, f))? else {
        return Ok(None);
    };
    let face_box = if matches!(surface.kind(), SurfaceKind::Plane(_)) {
        let Some(tolerance) = qf1::probe(face::p2::tolerance(b, f))? else {
            return Ok(None);
        };
        qf1::probe(qf1::calculate_bounding_box(k, b, f, false))?.map(|mut face_box| {
            face_box.expand_absolute(tolerance.max(0.0));
            face_box
        })
    } else {
        let Some(domain) = qf1::probe(face::p2::uv_domain(b, f))? else {
            return Ok(None);
        };
        match surface.kind() {
            // the net lies in the hull of its control points over the domain, and the
            // definition (the true surface) within the bound of the net's point at the same
            // parameters, so the control points' box grown by the bound holds the definition
            SurfaceKind::ProceduralBlend(blend) if blend.bound().is_finite() => blend
                .net()
                .piece_box(&domain)
                .filter(Extent3d::is_defined)
                .map(|mut net_box| {
                    net_box.expand_absolute(blend.bound());
                    net_box
                }),
            _ => qf1::probe(surface.certified_bounding_box(k, &domain))?.flatten(),
        }
    };
    Ok(face_box)
}

/// A curve/face solve's hits, none for its [`IntersectFailure::NoIntersection`].
pub fn solved(found: Result<CurveHits>) -> Result<Option<CurveHits>> {
    match found {
        Ok(found) => Ok(Some(found)),
        Err(e)
            if matches!(
                e.intersect_failure(),
                Some(IntersectFailure::NoIntersection)
            ) =>
        {
            Ok(None)
        }
        Err(e) => Err(e),
    }
}
