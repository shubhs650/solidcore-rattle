// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::p9::*;
pub(crate) use ::solidcore_brep3::topology::brep::p9::*;
pub(crate) use ::solidcore_brep4::topology::brep::p9::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::NotifyOperation;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepQuery;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, EdgeId, FaceId, Loop, LoopId, Loopuse, LoopuseStart, RegionId, ShellId, Vertex, VertexId,
    Vertexuse, VertexuseId, VertexuseOwner,
};
use crate::EntityRef;

/// `FindInfiniteRegion`, including its optional shell and bounding box arguments.
///
/// The first call, `GetRegions`, requires the B-rep's native owning-list order.
/// An arena's allocation order cannot substitute for it. Ray selection and its
/// single shell retry follow that individual dependency call. `query` (the B-rep's
/// identities and cache) serves both the shell's ray fires and the B-rep's.
///
/// # Errors
/// Returns the owning unit's `Unported` error, without selecting a guessed region.
pub fn find_infinite_region(
    k: &mut Kernel,
    b: &mut Brep,
    query: &BrepQuery<'_>,
    shell: Option<ShellId>,
    bbox: Option<&crate::geom::extent3d::Extent3d>,
) -> Result<Option<RegionId>> {
    use crate::intersect::point_class::PointClassification;
    use crate::topology::brep_cache::CacheObject;
    use crate::topology::shell::{ShellRayInput, ShellRayState};
    let brep_id = query.identity().brep_id;
    let mut shell_to_test = shell;
    let mut supplied_box = bbox.copied();
    // The native recursive retry drops the optional shell AND bounding box. It
    // can happen only once; this loop preserves its traversal/evaluation order.
    for _ in 0..2 {
        let regions = brep_regions(b)?;
        if let [region] = regions.as_slice() {
            return Ok(Some(*region));
        }
        k.work_counters.add_infinite_region_search();
        let tolerance = b.tolerance();
        let mut state = ShellRayState {
            region: None,
            classification: PointClassification::<CacheObject>::new(tolerance),
        };
        let bounds = match supplied_box {
            Some(bounds) => bounds,
            None => qbrep::calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?,
        };
        if shell_to_test.is_none() && supplied_box.is_none() && has_offset_screw_wall(b) {
            if let Some(region) = exterior_from_planar_face(k, b, query, &bounds, &regions)? {
                return Ok(Some(region));
            }
        }
        let ray_start = bounds.max() + (bounds.max() - bounds.min()) * 0.5;
        let mut direction = Vec3::new(1.0, 1.0, 1.0);
        let parameters = [0.12345, 0.34567, 0.56789, 0.78912, 0.86571];
        let face_shell = match shell_to_test {
            Some(shell) if b.shell(shell)?.is_faceuse_shell() => Some(shell),
            _ => None,
        };
        if let Some(shell) = face_shell {
            let uses = b.shell(shell)?.get_faceuses()?;
            let mut distance = crate::math::BIG_DOUBLE;
            let mut best_edge = None;
            for pass in 0..2 {
                if pass == 1 && distance != crate::math::BIG_DOUBLE {
                    continue;
                }
                for fu in &uses {
                    let use_ = b.faceuse(*fu)?;
                    let mate = required(use_.mate, "shell faceuse without mate")?;
                    if use_.shell == b.faceuse(mate)?.shell {
                        continue;
                    }
                    let face = required(use_.face, "shell faceuse without face")?;
                    let edges = crate::topology::topology_traverser::face_edges(b, face)?;
                    if edges.is_empty() {
                        return Err(failure(TopologyFailure::NoEdgeToAimAt));
                    }
                    for edge_id in edges {
                        required(
                            b.edge(edge_id)?.curve.as_ref(),
                            "ray target edge without curve",
                        )?;
                        // Preserve short-circuiting of both calls in each pass. IsSeam
                        // may create UV trim curves, so it runs before the curve borrow.
                        let dubious = edge::is_seam(k, b, edge_id)?
                            || required(
                                b.edge(edge_id)?.curve.as_ref(),
                                "ray target edge without curve",
                            )?
                            .has_repeated_end_control_points(k, crate::geom::tol::ZONE_TOL_3D)?;
                        if (pass == 0 && dubious) || (pass == 1 && !dubious) {
                            continue;
                        }
                        let record = b.edge(edge_id)?;
                        let curve =
                            required(record.curve.as_ref(), "ray target edge without curve")?;
                        for parameter in parameters {
                            let point =
                                curve.evaluate_point(k, record.interval.evaluate(parameter))?;
                            let ray = point - ray_start;
                            let squared = ray.length_squared();
                            if squared < distance {
                                best_edge = Some(edge_id);
                                direction = ray;
                                distance = squared;
                            }
                        }
                    }
                }
            }
            direction = ray_direction(direction)?;
            let radius = bounds.sphere_bound().radius;
            let attempt = crate::topology::shell::ray_fire(
                k,
                b,
                brep_id,
                shell,
                query,
                ShellRayInput {
                    start: ray_start,
                    direction,
                    zone_tolerance: tolerance,
                    sphere_bound: Some(radius),
                    state,
                },
            );
            let success = ray_success(&attempt.status)?;
            state = attempt.state;
            if !success {
                let edge_id = best_edge.ok_or_else(|| {
                    Failure::new(OP, TopologyFailure::NoEdgeToAimAt)
                        .with_status(SM_ERR_NULL_POINTER)
                        .into_error()
                })?;
                let record = b.edge(edge_id)?;
                // (a copy: the ray fires may add UV trim curves to the B-rep)
                let curve =
                    required(record.curve.as_ref(), "ray target edge without curve")?.clone();
                let interval = record.interval;
                let point = curve.evaluate_point(k, interval.evaluate(0.789))?;
                let attempt = crate::topology::shell::ray_fire(
                    k,
                    b,
                    brep_id,
                    shell,
                    query,
                    ShellRayInput {
                        start: ray_start,
                        direction: point - ray_start,
                        zone_tolerance: tolerance,
                        sphere_bound: None,
                        state,
                    },
                );
                let success = ray_success(&attempt.status)?;
                state = attempt.state;
                if !success {
                    let point = curve.evaluate_point(k, interval.evaluate(0.189))?;
                    let start = bounds.min() - (bounds.max() - bounds.min()) * 0.5;
                    let attempt = crate::topology::shell::ray_fire(
                        k,
                        b,
                        brep_id,
                        shell,
                        query,
                        ShellRayInput {
                            start,
                            direction: point - start,
                            zone_tolerance: tolerance,
                            sphere_bound: None,
                            state,
                        },
                    );
                    let success = ray_success(&attempt.status)?;
                    state = attempt.state;
                    if !success {
                        shell_to_test = None;
                        supplied_box = None;
                        continue;
                    }
                }
            }
        } else {
            let edges = brep_edges(b)?;
            if edges.is_empty() {
                return Err(failure(TopologyFailure::NoEdgeToAimAt));
            }
            let mut distance = crate::math::BIG_DOUBLE;
            for pass in 0..6 {
                if pass >= 1 && distance != crate::math::BIG_DOUBLE {
                    break;
                }
                for edge_id in &edges {
                    // (not upstream) cooperative cancellation once per edge (solidcore#3247)
                    k.check_cancelled(OP)?;
                    let record = b.edge(*edge_id)?;
                    let curve = required(record.curve.as_ref(), "ray target edge without curve")?;
                    let big_tolerance = record.tolerance > 1.01 * b.tolerance();
                    let repeated =
                        curve.has_repeated_end_control_points(k, crate::geom::tol::ZONE_TOL_3D)?;
                    // IsSeam may create UV trim curves; reborrow the edge afterwards.
                    let seam = edge::is_seam(k, b, *edge_id)?;
                    let record = b.edge(*edge_id)?;
                    let curve = required(record.curve.as_ref(), "ray target edge without curve")?;
                    let approximated = is_intersector_approx(curve)?;
                    let round = if !big_tolerance && !repeated && !seam && !approximated {
                        0
                    } else if !big_tolerance && !repeated && !seam && approximated {
                        1
                    } else if big_tolerance && !repeated && !seam && approximated {
                        2
                    } else if big_tolerance && !repeated && seam && approximated {
                        3
                    } else if repeated {
                        4
                    } else {
                        5
                    };
                    if pass != round {
                        continue;
                    }
                    for parameter in parameters {
                        let point = curve.evaluate_point(k, record.interval.evaluate(parameter))?;
                        let ray = point - ray_start;
                        let squared = ray.length_squared();
                        if squared < distance {
                            direction = ray;
                            distance = squared;
                        }
                    }
                }
            }
            direction = ray_direction(direction)?;
            // (the rays solve on one cache: nothing edits the B-rep in between)
            let mut fire = |b: &mut Brep, start: Point3, direction: Vec3| {
                brep_ray_fire(k, query, b, start, direction, tolerance, &mut state)
            };
            if !fire(b, ray_start, direction)? {
                // Native retries use edges[0], not the closest sampled edge.
                let edge_id = *required(edges.first(), "missing first ray edge")?;
                let record = b.edge(edge_id)?;
                // (a copy: the ray fires may add UV trim curves to the B-rep)
                let curve =
                    required(record.curve.as_ref(), "ray target edge without curve")?.clone();
                let interval = record.interval;
                let point = curve.evaluate_point(k, interval.evaluate(0.789))?;
                if !fire(b, ray_start, point - ray_start)? {
                    let point = curve.evaluate_point(k, interval.evaluate(0.189))?;
                    let start = bounds.min() - (bounds.max() - bounds.min()) * 0.5;
                    if !fire(b, start, point - start)? {
                        return Err(failure(TopologyFailure::RayFoundNoRegion));
                    }
                }
            }
        }
        return Ok(state.region);
    }
    Err(SolidError::invalid_input(
        OP,
        "infinite region shell retry exceeded its single retry",
    ))
}

/// With two closed face shells of one solid, try a short ray from outside the body box
/// towards the interior of a nearby plane. The first face hit still determines the exterior.
/// A missed or ambiguous ray leaves the original search in charge.
pub fn exterior_from_planar_face(
    k: &Kernel,
    b: &mut Brep,
    query: &BrepQuery<'_>,
    bounds: &crate::geom::extent3d::Extent3d,
    regions: &[RegionId],
) -> Result<Option<RegionId>> {
    use crate::query::face::p1::probe;
    use crate::surface::surface::SurfaceKind;
    use crate::topology::face::p2::{calculate_an_internal_point_snapshot, surface};

    let [a, c] = regions else { return Ok(None) };
    let [a] = b.region(*a)?.shells.as_slice() else {
        return Ok(None);
    };
    let [c] = b.region(*c)?.shells.as_slice() else {
        return Ok(None);
    };
    for &shell in [a, c] {
        if !b.shell(shell)?.is_faceuse_shell() || !b.shell(shell)?.is_closed(b, shell)? {
            return Ok(None);
        }
    }

    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let mut best = None;
    // Look only near the outside of the box so the witness ray is short.
    // These limits affect the choice of ray, never the region classification.
    let max_travel = bounds.max_length() * 0.1;
    let mut closest = max_travel;
    for &face in b.face_list() {
        k.check_cancelled(OP)?;
        let Some(s) = surface(b, face)? else { continue };
        let SurfaceKind::Plane(plane) = s.kind() else {
            continue;
        };
        let frame = plane.position();
        let normal = frame.z_axis();
        let origin = frame.origin();
        for axis in axes {
            if normal.dot(axis).abs() < 0.999_999_999_999 {
                continue;
            }
            for outward in [axis, -axis] {
                let bound = bounds.max().dot(outward).max(bounds.min().dot(outward));
                let gap = (bound - origin.dot(outward)).abs();
                if gap < closest {
                    closest = gap;
                    best = Some((face, bound, outward));
                }
            }
        }
    }
    let Some((face, bound, outward)) = best else {
        return Ok(None);
    };
    let Some(point) = probe(calculate_an_internal_point_snapshot(k, b, face))? else {
        return Ok(None);
    };
    let tolerance = b.tolerance();
    let margin = (32.0 * tolerance).max(1.0e-5 * (1.0 + bounds.max_dimension()));
    let travel = bound - point.dot(outward) + margin;
    if !(0.0..=max_travel + margin).contains(&travel) {
        return Ok(None);
    }
    let start = point + travel * outward;
    if start.dot(outward) <= bound + tolerance {
        return Ok(None);
    }
    let hit = crate::error::native_failure(query.ray_fire_live(
        k,
        b,
        start,
        -outward,
        tolerance,
        Some(travel + margin),
    ))?;
    Ok(hit
        .filter(|hit| hit.intersection.face_object().is_some())
        .and_then(|hit| hit.region)
        .filter(|region| regions.contains(region)))
}

/// `this->RayFire(start, direction, tolerance, pRegion, sPC)` (unit `topology.brep_p2`)
/// on `query`'s cache: `Ok(true)` with the region in `state` on success, `Ok(false)` on
/// an ordinary failure (the caller tries its next ray). Errors with no upstream status
/// propagate, as for the shell ray fires. The intersection is not read
/// after the ray fires, so `state.classification` stays as it was.
fn brep_ray_fire<O>(
    k: &Kernel,
    query: &BrepQuery<'_>,
    b: &mut Brep,
    start: Point3,
    direction: Vec3,
    tolerance: f64,
    state: &mut crate::topology::shell::ShellRayState<O>,
) -> Result<bool> {
    let fired = query.ray_fire_live(k, b, start, direction, tolerance, None);
    match crate::error::native_failure(fired)? {
        Some(hit) => {
            state.region = hit.region;
            Ok(true)
        }
        None => Ok(false),
    }
}
