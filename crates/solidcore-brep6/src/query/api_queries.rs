// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::api_queries` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::api_queries::*;
pub(crate) use ::solidcore_geometry8::query::api_queries::*;
pub(crate) use ::solidcore_brep1::query::api_queries::*;
pub(crate) use ::solidcore_brep3::query::api_queries::*;
pub(crate) use ::solidcore_brep4::query::api_queries::*;
pub(crate) use ::solidcore_brep5::query::api_queries::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, segment_point_distance, CircleCircle,
};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{BrepStore, FaceKey, ObjectRef, Shape, ShapeMember};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{brep_zone_tol_3d, context_xsect_tol_3d, SmallTopoType};
use crate::geom::tools::{self, EdgePick};
use crate::heal::gap::GapFunction;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::topology_solver::p1::{CurveRef, TopologyObjects, TopologySolver};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::MODEL_TOL;
use crate::query::brep::BrepClassifier;
use crate::query::brep::{self as qbrep, BoundingBoxOptions, LazyBrep};
use crate::query::normal::{certify as certify_normal, Sense, UnitVector};
use crate::surface::surface::p1::zone_tol_3d;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p3::{evaluate_binormal, evaluate_binormal_in, BinormalOptions};
use crate::topology::{
    edge, edgeuse::p1 as eu, face::p2 as face, Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId,
    VertexId,
};

/// Closest point on a B-rep (`SmApiGetClosestPoint`); the adapter supplies its cache.
/// Solver errors, point-extraction failures and empty solution sets propagate.
pub fn get_closest_point<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    brep: O,
    point: Point3,
) -> Result<ClosestPoint> {
    brep_closest_point(k, objects, brep, point)
}

/// Single closest B-rep point (`SmApiBrepClosestPoint`).
/// Errors are those of `BrepPointSolve` and solution point extraction.
pub fn brep_closest_point<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    brep: O,
    point: Point3,
) -> Result<ClosestPoint> {
    let solutions = TopologySolver::brep_point_solve(
        k,
        objects,
        Some(brep),
        point,
        solve_options(k, SolutionRequested::Single),
    )?;
    let solution = solutions
        .as_slice()
        .first()
        .ok_or_else(|| SolidError::query(OP, QueryFailure::NoClosestPoint))?;
    Ok(ClosestPoint {
        point: solution_point(k, objects, solution, 0)?,
        distance: solution.start.solution_value,
    })
}

/// All closest B-rep points in solver order (`SmApiBrepClosestPointAll`).
/// An empty solution set is `SM_ERR`; extraction failures propagate.
pub fn brep_closest_point_all<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    brep: O,
    point: Point3,
) -> Result<Vec<ClosestPoint>> {
    let solutions = TopologySolver::brep_point_solve(
        k,
        objects,
        Some(brep),
        point,
        solve_options(k, SolutionRequested::All),
    )?;
    if solutions.is_empty() {
        return Err(SolidError::query(OP, QueryFailure::NoClosestPoint));
    }
    solutions
        .as_slice()
        .iter()
        .map(|s| {
            Ok(ClosestPoint {
                point: solution_point(k, objects, s, 0)?,
                distance: s.start.solution_value,
            })
        })
        .collect()
}

/// A B-rep points are classified against (`pTarget`).
pub struct Target<'b>(BrepClassifier<'static, 'b>);

impl<'b> Target<'b> {
    pub fn new(brep: &'b Brep) -> Self {
        Self(BrepClassifier::of_brep(brep))
    }

    /// `pTarget->Point3DClassify(point, tolerance, flag, sPC)`: the point class and
    /// whether its object is a region that is not void (`pReg != NULL &&
    /// !pReg->IsVoid()`).
    pub fn classify(
        &mut self,
        k: &Kernel,
        point: Point3,
        tolerance: f64,
        flag: bool,
    ) -> Result<(PointClassType, bool)> {
        let pc = self.0.point_3d_classify(k, point, tolerance, flag)?;
        let material = match pc.object() {
            Some(EntityRef::Region(r)) => self.0.brep().region(r)?.is_void() == 0,
            _ => false,
        };
        Ok((pc.point_class(), material))
    }
}

/// `sm_PointInSolid`: whether `point` classifies to a material region of `target`
/// (a failing classification is `false`).
fn point_in_solid(
    k: &Kernel,
    target: &mut Target<'_>,
    point: Point3,
    tolerance: f64,
) -> Result<bool> {
    Ok(ignored(target.classify(k, point, tolerance, false))?
        .is_some_and(|(class, material)| class == PointClassType::Region && material))
}

/// `SmTopologySolver::BrepCurveSolve(pTarget, curve, interval, SM_SO_INTERSECT,
/// SM_SR_ALL, tolerance, SM_BIG_DOUBLE, NULL)` through the caller's objects: every
/// solution's start parameter, and its end parameter for a range of values, in solution
/// order.
fn target_curve_crossings<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    target: O,
    curve: CurveRef<'_, O>,
    interval: &Extent1d,
    tolerance: f64,
) -> Result<Vec<f64>> {
    let solutions = TopologySolver::brep_curve_solve(
        k,
        objects,
        Some(target),
        curve,
        interval,
        TopologySolveOptions {
            operation: SolverOperation::Intersect,
            requested: SolutionRequested::All,
            tolerance_3d: tolerance,
            best_answer_so_far_sq: crate::math::BIG_DOUBLE,
            opt_vectors: &[],
        },
    )?;
    let mut params = Vec::new();
    for solution in solutions.as_slice() {
        params.push(solution.start.param(0)?);
        if solution.solution_type == SolutionType::RangeOfValues {
            params.push(solution.end.param(0)?);
        }
    }
    Ok(params)
}

/// One point on each piece of each edge of `sample` between its crossings of
/// `target`'s boundary (`sm_CountContainedSamples`' edge loop over `GetEdges`). The edges
/// come from the sample's curve tree (one object per edge curve; edges without a curve
/// are skipped, as upstream), so their order is the tree's: only the inside/outside
/// counts of the points are used.
fn edge_piece_points<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    sample: O,
    target: O,
    tolerance: f64,
) -> Result<Vec<Point3>> {
    let mut curve_objects: Vec<O> = Vec::new();
    {
        let trees = objects.brep_trees(sample)?;
        for item in trees.curves.object_list()? {
            if let Some(o) = trees.curves.list(item)?.object {
                if !curve_objects.contains(&o) {
                    curve_objects.push(o);
                }
            }
        }
    }
    let mut points = Vec::new();
    for handle in curve_objects {
        let Some(edge) = objects.curve_edge(handle)? else {
            continue;
        };
        let interval = objects.edge_interval(edge)?;
        let curve = objects.curve(handle)?;
        let mut params = vec![interval.min()];
        if let Some(crossings) = ignored(target_curve_crossings(
            k,
            objects,
            target,
            CurveRef { curve, handle },
            &interval,
            tolerance,
        ))? {
            params.extend(crossings);
        }
        params.push(interval.max());
        params.sort_by(f64::total_cmp);
        for pair in params.windows(2) {
            let &[a, b] = pair else {
                continue;
            };
            if b - a <= EFF_ZERO * (1.0 + interval.length()) {
                continue;
            }
            if let Some(mid) = ignored(curve.evaluate_point(k, 0.5 * (a + b)))? {
                points.push(mid);
            }
        }
    }
    Ok(points)
}

fn count_contained_samples<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    sample: &Brep,
    handles: [O; 2],
    target: &mut Target<'_>,
    tolerance: f64,
) -> Result<(usize, usize)> {
    let [sample_handle, target_handle] = handles;
    let mut points = Vec::new();
    for vertex in brep_vertices(sample)? {
        points.push(sample.vertex(vertex)?.point);
    }
    for face in brep_faces(sample)? {
        // SmApiFaceInternalPoint on a sample borrowed next to the classified target: on a
        // copy of the sample (module Deviations)
        if let Some(point) = ignored(face::calculate_an_internal_point_snapshot(k, sample, face))? {
            points.push(point);
        }
    }

    // One point on each piece of each edge between its crossings of the target's
    // boundary: each piece is wholly inside or outside the target.
    points.extend(edge_piece_points(
        k,
        objects,
        sample_handle,
        target_handle,
        tolerance,
    )?);

    let (mut inside, mut outside) = (0, 0);
    for point in points {
        if let Some((class, material)) = ignored(target.classify(k, point, tolerance, true))? {
            match class {
                PointClassType::Region => {
                    if material {
                        inside += 1;
                    } else {
                        outside += 1;
                    }
                }
                PointClassType::Unknown => outside += 1,
                _ => {}
            }
        }
    }
    Ok((inside, outside))
}

/// Boundary distance followed by containment/touching classification.
/// Missing point-classification/list dependencies return `Unported` rather than
/// being swallowed by upstream's ignored ordinary classification statuses.
pub fn brep_relationship<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    a: BrepRef<'_, O>,
    b: BrepRef<'_, O>,
) -> Result<BrepRelationship> {
    let solution = brep_relationship_solve(k, objects, a.handle, b.handle)?;
    brep_relationship_classify(k, objects, &solution, [a.handle, b.handle], a.brep, b.brep)
}

/// The boundary distance solve of [`brep_relationship`] (`BrepBrepSolve`, single
/// solution) on the B-reps behind `a` and `b`. A caller whose `objects` hold the
/// B-reps mutably (face caches made on demand) runs it, then
/// [`brep_relationship_classify`] on the B-reps.
///
/// # Errors
///
/// Those of the solver; `SM_ERR` without a solution.
pub fn brep_relationship_solve<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    a: O,
    b: O,
) -> Result<Solution<O>> {
    let solutions = TopologySolver::brep_brep_solve(
        k,
        objects,
        Some(a),
        Some(b),
        solve_options(k, SolutionRequested::Single),
    )?;
    solutions
        .as_slice()
        .first()
        .copied()
        .ok_or_else(|| SolidError::query(OP, QueryFailure::NoClosestPoint))
}

/// The containment and touching classification of [`brep_relationship`] after its
/// solve ([`brep_relationship_solve`]), `brep_a` and `brep_b` being the B-reps the
/// solution's objects name and `handles` their handles in `objects` (the edge-piece
/// samples solve each sample edge against the other B-rep through them).
///
/// # Errors
///
/// Those of the solution points and the point classifications.
pub fn brep_relationship_classify<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    solution: &Solution<O>,
    handles: [O; 2],
    brep_a: &Brep,
    brep_b: &Brep,
) -> Result<BrepRelationship> {
    let [ha, hb] = handles;
    let a = BrepRef {
        brep: brep_a,
        handle: (),
    };
    let b = BrepRef {
        brep: brep_b,
        handle: (),
    };
    let distance = solution.start.solution_value;
    let tolerance = crate::geom::tol::context_zone_tol_3d(k, None, SmallTopoType::NormalSize);
    let (mut target_a, mut target_b) = (Target::new(a.brep), Target::new(b.brep));
    if distance > a.brep.tolerance() + b.brep.tolerance() {
        let pa = ignored(solution_point(k, objects, solution, 0))?;
        let pb = if pa.is_some() {
            ignored(solution_point(k, objects, solution, 1))?
        } else {
            None
        };
        let relationship = if let (Some(pa), Some(pb)) = (pa, pb) {
            let bin_a = point_in_solid(k, &mut target_a, pb, tolerance)?;
            let ain_b = point_in_solid(k, &mut target_b, pa, tolerance)?;
            if bin_a {
                3
            } else if ain_b {
                4
            } else {
                0
            }
        } else {
            let (bin, bout) =
                count_contained_samples(k, objects, b.brep, [hb, ha], &mut target_a, tolerance)?;
            let (ain, aout) =
                count_contained_samples(k, objects, a.brep, [ha, hb], &mut target_b, tolerance)?;
            if bin > 0 && bout == 0 {
                3
            } else if ain > 0 && aout == 0 {
                4
            } else {
                0
            }
        };
        Ok(BrepRelationship {
            relationship,
            distance,
        })
    } else {
        let (bin, _) =
            count_contained_samples(k, objects, b.brep, [hb, ha], &mut target_a, tolerance)?;
        let (ain, _) =
            count_contained_samples(k, objects, a.brep, [ha, hb], &mut target_b, tolerance)?;
        Ok(BrepRelationship {
            relationship: if bin > 0 || ain > 0 { 2 } else { 1 },
            distance: 0.0,
        })
    }
}

/// Boundary distance through the same relationship query (`SmApiBrepDistance`).
/// Containment/classification errors propagate, even though only distance is returned.
pub fn brep_distance<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    a: BrepRef<'_, O>,
    b: BrepRef<'_, O>,
) -> Result<f64> {
    Ok(brep_relationship(k, objects, a, b)?.distance)
}

/// Finds a face (`SmApiFindFaces`); missing match is `SM_ERR`.
pub fn find_faces(
    k: &Kernel,
    brep: &mut Brep,
    id: BrepId,
    point: Point3,
    keys: &dyn Fn(CacheObject) -> ObjectRef,
    owners: &dyn Fn(ObjectRef) -> Option<ObjectRef>,
) -> Result<FaceId> {
    tools::find_face(k, brep, id, point, keys, owners)?
        .ok_or_else(|| SolidError::query(OP, QueryFailure::NoFaceAtPoint))
}

/// Interior face point (`SmApiFaceInternalPoint`). The face's line classifications run
/// on `brep` in place, so the lazy edits upstream's `const` query makes (UV trim
/// curves, gap caches, tolerance growth) stay on it. Errors from the face query
/// propagate, including explicit deferrals of its unfinished dependencies.
pub fn face_internal_point(k: &Kernel, brep: &mut Brep, face: FaceId) -> Result<Point3> {
    face::calculate_an_internal_point(k, brep, face)
}

/// Points strictly inside the material of `brep`, at most one under each face, from at most
/// `max` faces spread evenly over its face list (not upstream). From a face's interior point
/// ([`face_internal_point`]) the probe steps along the face's normal there, to either side, and
/// keeps the first point that classifies in a material region. The first step is a hundredth of
/// the body box's diagonal (at least four times the body's zone tolerance, so a small or
/// high-tolerance body still tries a step strictly outside its boundary zone); each round that
/// finds no material tries a quarter as far (a thin wall), clamped at that tolerance floor.
/// Unlike points taken from the body's box (its centre, its quarters), these lie in the material
/// of a hollow body too: a tube, a shell, a ring. A face whose point, normal or classification
/// fails gives none.
///
/// # Errors
///
/// [`QueryFailure::BrepWithoutFaces`]; those of the body's box; unported dependencies,
/// cancellation and preparation requests ([`ignored`]).
pub fn material_points(k: &Kernel, brep: &mut Brep, max: usize) -> Result<Vec<Point3>> {
    let faces = get_faces(brep)?;
    if max == 0 {
        return Ok(Vec::new());
    }
    // Every `stride`-th face, `stride` the least that leaves at most `max` of them: the length
    // over `max`, rounded up (`max` is not zero here).
    let extra = usize::from(faces.len().checked_rem(max).is_some_and(|rest| rest > 0));
    let stride = faces
        .len()
        .checked_div(max)
        .map_or(1, |whole| whole.saturating_add(extra))
        .max(1);
    let tol = brep_zone_tol_3d(k, brep, SmallTopoType::NormalSize);
    let first = 0.01 * brep_bounding_box(k, brep, false)?.size().length();
    let mut probes = Vec::new();
    for (_, &f) in faces
        .iter()
        .enumerate()
        .filter(|(i, _)| i.checked_rem(stride) == Some(0))
    {
        k.check_cancelled(OP)?;
        let Some(p) = ignored(face_internal_point(k, brep, f))? else {
            continue;
        };
        let Some(fu) = face::upward_faceuse(brep, f)? else {
            continue;
        };
        let within = face::tolerance(brep, f)?.max(tol);
        if let Some(Some(n)) = ignored(face_normal_at_point(k, brep, f, p, within, fu))? {
            probes.push((p, n.value));
        }
    }
    let mut classifier = BrepClassifier::of_brep(brep);
    let mut out = Vec::new();
    for (p, n) in probes {
        k.check_cancelled(OP)?;
        if let Some(q) = material_step(k, &mut classifier, tol, (p, n), first)? {
            out.push(q);
        }
    }
    Ok(out)
}

/// The first point of [`material_points`]' probe from `p` along `n` (either way) that lies in a
/// material region of the classifier's body, the step starting at `first` (at least `4 * tol`).
fn material_step(
    k: &Kernel,
    classifier: &mut BrepClassifier<'_, '_>,
    tol: f64,
    (p, n): (Point3, Vec3),
    first: f64,
) -> Result<Option<Point3>> {
    let min_step = 4.0 * tol;
    if !(min_step.is_finite() && min_step > 0.0) {
        return Ok(None);
    }
    let mut step = if first.is_finite() && first > min_step {
        first
    } else {
        min_step
    };
    for _ in 0..MATERIAL_STEP_ROUNDS {
        for q in [p - n * step, p + n * step] {
            let Some(pc) = ignored(classifier.point_3d_classify(k, q, tol, true))? else {
                continue;
            };
            let (PointClassType::Region, Some(EntityRef::Region(region))) =
                (pc.point_class(), pc.object())
            else {
                continue;
            };
            let material = ignored(crate::mass::integrator::properties::region_material(
                classifier.brep(),
                region,
            ))?;
            if material == Some(true) {
                return Ok(Some(q));
            }
        }
        if step <= min_step {
            break;
        }
        step = (step * 0.25).max(min_step);
    }
    Ok(None)
}

/// Trim-aware closest point on one face (`SmApiFaceClosestPoint`), the face's B-rep
/// held in `breps`. Shape construction and solver errors propagate.
pub fn face_closest_point<O: SolutionObject>(
    k: &mut Kernel,
    breps: &dyn BrepStore,
    objects: &dyn TopologyObjects<O>,
    face: FaceKey,
    point: Point3,
) -> Result<ClosestPoint> {
    let shape = Shape::new(k, breps, &[], &[face], &[], &[])?;
    face_closest_point_in_shape(k, &shape, objects, face, point)
}

/// [`face_closest_point`] on the face's shape already made (`SmShape` of the face):
/// the solve may then read the face's B-rep through `objects` mutably (face caches
/// and UV trim curves made on demand).
///
/// # Errors
///
/// Those of the solver and of the solution point.
pub fn face_closest_point_in_shape<O: SolutionObject>(
    k: &Kernel,
    shape: &Shape,
    objects: &dyn TopologyObjects<O>,
    face: FaceKey,
    point: Point3,
) -> Result<ClosestPoint> {
    let mut options = solve_options(k, SolutionRequested::Single);
    options.tolerance_3d =
        objects.face_tolerance(objects.shape_member_object(ShapeMember::Face(face))?)?;
    let solutions = TopologySolver::shape_point_solve(k, objects, shape, point, options)?;
    let solution = solutions
        .as_slice()
        .first()
        .ok_or_else(|| SolidError::query(OP, QueryFailure::NoClosestPoint))?;
    Ok(ClosestPoint {
        point: solution_point(k, objects, solution, 0)?,
        distance: solution.start.solution_value,
    })
}

/// The closest points of `probe` and the faces `faces` (as they are trimmed, their edges and
/// vertices included) and edges `edges` (over their own intervals, their vertices included) of
/// B-rep `brep`, known as `id` (not upstream): the kernel's own minimum-distance solve on the
/// exact geometry (`ShapeCurveSolve` or `ShapePointSolve` of the members' shape), never on a
/// tessellation. A curve's minimum against an edge is the curve/curve global solve over both
/// intervals, so the closest point of an arc lies inside the arc, or at one of its ends when the
/// curves come nearest past it. The probe's point is the probe curve's at the solution's
/// parameter; the members' point is the solution's point on the member it names.
///
/// # Errors
///
/// [`QueryFailure::NoClosestPoint`] when the solve finds no closest points,
/// [`QueryFailure::ClosestPointNotEvaluated`] when a point does not evaluate; those of the
/// shape, the solver and the solution point.
pub fn closest_to_members(
    k: &mut Kernel,
    brep: &mut Brep,
    id: BrepId,
    faces: &[FaceId],
    edges: &[EdgeId],
    probe: Probe<'_>,
) -> Result<MembersClosest> {
    let face_keys: Vec<FaceKey> = faces.iter().map(|f| (id, *f)).collect();
    let edge_keys: Vec<_> = edges.iter().map(|e| (id, *e)).collect();
    let shape = Shape::new(k, &(id, &*brep), &[], &face_keys, &edge_keys, &[])?;
    let query = qbrep::BrepQuery::of_brep(brep);
    let identity = query.effective_identity();
    let objects = qbrep::LiveBrepObjects::new(brep, &identity, None)?;
    let k = &*k;
    let options = solve_options(k, SolutionRequested::Single);
    let (solutions, member) = match probe {
        Probe::Curve { curve, interval } => {
            // The probe curve belongs to no B-rep the objects hold: a handle of its own kind.
            let handle = CacheObject::Other(ObjectRef {
                type_code: BSPLINE_CURVE_TYPE,
                key: ObjectKey(0),
            });
            let solutions = TopologySolver::shape_curve_solve(
                k,
                &objects,
                &shape,
                CurveRef { curve, handle },
                &interval,
                options,
            )?;
            (solutions, 1)
        }
        Probe::Point(point) => (
            TopologySolver::shape_point_solve(k, &objects, &shape, point, options)?,
            0,
        ),
    };
    first_members_closest(k, &objects, &solutions, member, probe)
}

/// [`closest_to_members`] of each of `points` and `faces` (not upstream): the faces' shape and the
/// search objects are made once for all the points, where a call a point makes them again each time.
/// Each point has its own answer: an error of its solve (no closest point, a point that does not
/// evaluate) is that point's and leaves the others measured. A stop is never a point's: it ends
/// the call at the point it comes at, and no later point is solved.
///
/// # Errors
///
/// Those of the shape and the search objects; [`crate::SolidError::Cancelled`] (or the fuel
/// running out) when the kernel's token stops a point's solve.
pub fn closest_to_points(
    k: &mut Kernel,
    brep: &mut Brep,
    id: BrepId,
    faces: &[FaceId],
    points: &[Point3],
) -> Result<Vec<Result<MembersClosest>>> {
    let face_keys: Vec<FaceKey> = faces.iter().map(|f| (id, *f)).collect();
    let shape = Shape::new(k, &(id, &*brep), &[], &face_keys, &[], &[])?;
    solve_each(k, brep, points.iter().map(|&point| (&shape, point)))
}

/// [`closest_to_members`] of each pair of `pairs`, its point against its one face (not upstream):
/// the search objects, which read the whole B-rep, are made once for all the pairs, where a call
/// a pair makes them again each time, so many faces of one body cost its size once and not once a
/// face. Answers and errors are each pair's own, as in [`closest_to_points`].
///
/// # Errors
///
/// As [`closest_to_points`].
pub fn closest_on_faces(
    k: &mut Kernel,
    brep: &mut Brep,
    id: BrepId,
    pairs: &[(FaceId, Point3)],
) -> Result<Vec<Result<MembersClosest>>> {
    let mut shapes = Vec::new();
    for &(face, point) in pairs {
        k.check_cancelled(OP)?;
        let shape = Shape::new(k, &(id, &*brep), &[], &[(id, face)], &[], &[])?;
        shapes.push((shape, point));
    }
    solve_each(k, brep, shapes.iter().map(|(shape, point)| (shape, *point)))
}

/// The closest points of each shape of `brep` and its point, over one set of search objects.
fn solve_each<'s>(
    k: &Kernel,
    brep: &mut Brep,
    probes: impl Iterator<Item = (&'s Shape, Point3)>,
) -> Result<Vec<Result<MembersClosest>>> {
    let query = qbrep::BrepQuery::of_brep(brep);
    let identity = query.effective_identity();
    let objects = qbrep::LiveBrepObjects::new(brep, &identity, None)?;
    let mut found = Vec::new();
    for (shape, point) in probes {
        let options = solve_options(k, SolutionRequested::Single);
        let one = TopologySolver::shape_point_solve(k, &objects, shape, point, options).and_then(
            |solutions| first_members_closest(k, &objects, &solutions, 0, Probe::Point(point)),
        );
        match one {
            // (a stop is the caller's, not this point's: the points after it are not solved)
            Err(e) if e.is_cancelled() => return Err(e),
            one => found.push(one),
        }
    }
    Ok(found)
}

/// A point of face `face` of B-rep `brep` (known as `id`) near `near` that keeps clear of the
/// face's edges, so a pick there finds the face alone (not upstream): the nearest such point past
/// a straight or smoothly curved edge or a corner where two edges meet square, a clear point
/// toward the face's inside past other corners. Clear means at least a margin from every edge of
/// the face except its seams (which run between two sides of the face itself): `reach`, capped at
/// half the clearance of the roomiest of the face's interior samples
/// ([`face::interior_line_samples`], the middle of each interior interval of the face's
/// constant-V and constant-U lines), so a face narrower than twice `reach` still has room. All on
/// the exact surface, trims and edges ([`closest_to_members`]), never a tessellation. A sample
/// whose clearance has no answer is left out.
///
/// The face's point nearest `near` when that is clear; else, from it toward the nearest clear
/// sample, each step dropped back onto the face, the stretch is halved until it is no longer than
/// [`CLEAR_POINT_SHARE`] of the margin, which gives a clear point `c`. The way from `c`'s nearest
/// edge point to `c` runs into the face square to that edge; the same search from the face's
/// point nearest `near` toward twice that way in from it, to a double's precision, gives the
/// point the margin in from the edge straight across from the pick (a straight or smoothly
/// curved edge). When that far point is not clear (a corner between edges), the clear point on
/// the way from it to `c` gives the second edge's way in, and the search runs from the pick
/// along both ways in, each by twice the margin the pick still lacks from its edge; when that
/// point is not clear either, the clear point on the way from the pick to `c` is the answer.
/// `None` when no point of the face is clear of its edges.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a `reach` that is not finite and positive; those of
/// [`closest_to_members`], the face's topology and its interior samples.
pub fn face_point_clear_of_edges(
    k: &mut Kernel,
    brep: &mut Brep,
    id: BrepId,
    face_id: FaceId,
    near: Point3,
    reach: f64,
) -> Result<Option<Point3>> {
    if !(reach.is_finite() && reach > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "a clear point's reach is finite and positive",
        ));
    }
    let mut edges = Vec::new();
    for e in crate::topology::topology_traverser::face_edges(brep, face_id)? {
        if !crate::topology::vertex::is_seam_edge(brep, e)? && !edges.contains(&e) {
            edges.push(e);
        }
    }
    let on_face = |k: &mut Kernel, b: &mut Brep, p: Point3| {
        closest_to_members(k, b, id, &[face_id], &[], Probe::Point(p)).map(|c| c.on_members)
    };
    // The distance from `p` to the face's edges and the edge point nearest it.
    let clearance = |k: &mut Kernel, b: &mut Brep, p: Point3| -> Result<(f64, Point3)> {
        if edges.is_empty() {
            return Ok((f64::INFINITY, p));
        }
        closest_to_members(k, b, id, &[], &edges, Probe::Point(p))
            .map(|c| (c.distance, c.on_members))
    };
    let start = on_face(k, brep, near)?;
    let (at_start, _) = clearance(k, brep, start)?;
    if at_start >= reach {
        return Ok(Some(start));
    }
    let mut samples = Vec::new();
    let mut room = at_start;
    // A sample whose clearance has no answer is left out, so one awkward point of the face does
    // not cost the whole answer; a stop or an unported path still ends the query.
    for s in face::interior_line_samples(k, brep, face_id, 0.5)? {
        let c = match clearance(k, brep, s) {
            Ok((c, _)) => c,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => continue,
        };
        room = room.max(c);
        samples.push((s, c));
    }
    if room.is_nan() || room <= 0.0 {
        return Ok(None);
    }
    let margin = reach.min(0.5 * room);
    if at_start >= margin {
        return Ok(Some(start));
    }
    let Some(sample) = samples
        .iter()
        .filter(|(_, c)| *c >= margin)
        .map(|(s, _)| *s)
        .min_by(|a, b| a.distance(start).total_cmp(&b.distance(start)))
    else {
        return Ok(None);
    };
    // The clear point nearest `outside` (not clear) on the way to `inside` (clear), the stretch
    // halved till it is no longer than `to` (0 for a double's precision). Each halving halves the
    // stretch on a flat face; on a curved one the drop onto the face may lengthen it again, so the
    // halvings stop at a double's precision either way.
    let narrow =
        |k: &mut Kernel, b: &mut Brep, mut outside: Point3, mut inside: Point3, to: f64| {
            for _ in 0..f64::MANTISSA_DIGITS {
                if outside.distance(inside) <= to {
                    break;
                }
                let mid = on_face(k, b, (outside + inside) * 0.5)?;
                if clearance(k, b, mid)?.0 >= margin {
                    inside = mid;
                } else {
                    outside = mid;
                }
            }
            Ok::<_, SolidError>(inside)
        };
    let rough = CLEAR_POINT_SHARE * margin;
    let clear = narrow(k, brep, start, sample, rough)?;
    // From `clear`'s nearest edge point to it is the way into the face, square to that edge; a
    // point twice that far in from `start` is clear past a straight or smoothly curved edge, and
    // the stretch to it crosses the margin straight across from the pick.
    let (_, foot) = clearance(k, brep, clear)?;
    let inward = (clear - foot) * 2.0;
    let across = on_face(k, brep, start + inward)?;
    if clearance(k, brep, across)?.0 >= margin {
        return narrow(k, brep, start, across, 0.0).map(Some);
    }
    // A corner: the point straight across lies too near a second edge. The clear point on the
    // way from it to `clear` gives that edge's way in the same way. Past a square corner the
    // nearest clear point lies, from `start`, along each way in by the margin `start` still
    // lacks from that edge (none when it is that far in already); the stretch to twice that
    // crosses the margin of both edges at once, there.
    let beside = narrow(k, brep, across, clear, rough)?;
    let (_, foot_beside) = clearance(k, brep, beside)?;
    let lacking = |inside: Point3, edge: Point3| {
        (inside - edge)
            .length_and_unit()
            .map(|(_, unit)| unit * (2.0 * (margin - start.distance_along(edge, unit)).max(0.0)))
    };
    let (Some(first), Some(second)) = (lacking(clear, foot), lacking(beside, foot_beside)) else {
        return narrow(k, brep, start, clear, 0.0).map(Some);
    };
    let corner = on_face(k, brep, start + first + second)?;
    if clearance(k, brep, corner)?.0 >= margin {
        return narrow(k, brep, start, corner, 0.0).map(Some);
    }
    narrow(k, brep, start, clear, 0.0).map(Some)
}

/// The minimum distance between two sets of trimmed faces of one B-rep, including their
/// boundary edges and vertices. Both witnesses are evaluated on the exact geometry named by
/// the topology solver's solution; no tessellation supplies a point or limits the search.
///
/// # Errors
/// Those of shape construction and the topology solver; [`QueryFailure::NoClosestPoint`] when
/// there is no solution, [`QueryFailure::ClosestPointNotEvaluated`] when either witness does not
/// evaluate to a finite point.
pub fn closest_between_faces(
    k: &mut Kernel,
    brep: &mut Brep,
    id: BrepId,
    first: &[FaceId],
    second: &[FaceId],
) -> Result<MembersClosest> {
    let first: Vec<FaceKey> = first.iter().map(|f| (id, *f)).collect();
    let second: Vec<FaceKey> = second.iter().map(|f| (id, *f)).collect();
    let first = Shape::new(k, &(id, &*brep), &[], &first, &[], &[])?;
    let second = Shape::new(k, &(id, &*brep), &[], &second, &[], &[])?;
    let query = qbrep::BrepQuery::of_brep(brep);
    let identity = query.effective_identity();
    let objects = qbrep::LiveBrepObjects::new(brep, &identity, None)?;
    let solutions = TopologySolver::shape_shape_solve(
        k,
        &objects,
        &first,
        &second,
        solve_options(k, SolutionRequested::Single),
    )?;
    let solution = solutions
        .as_slice()
        .first()
        .ok_or_else(|| SolidError::query(OP, QueryFailure::NoClosestPoint))?;
    let on_probe = solution_point(k, &objects, solution, 0)?;
    let on_members = solution_point(k, &objects, solution, 1)?;
    let distance = solution.start.solution_value;
    let evaluated =
        |p: Point3| !p.is_undef() && p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    if !(distance.is_finite() && distance >= 0.0 && evaluated(on_probe) && evaluated(on_members)) {
        return Err(SolidError::query(
            OP,
            QueryFailure::ClosestPointNotEvaluated,
        ));
    }
    Ok(MembersClosest {
        distance,
        on_probe,
        on_members,
    })
}

/// The distance from each of `points` to each of `faces` as it is trimmed, face by face in the
/// given order: row `f` holds one entry per point, `None` where the face's shape or the solve
/// answers with a status ([`SolidError::is_status_answer`]: no answer for that pair, which is no
/// failure of the pass), and `None` where no point of face `f` comes within `reach` of that
/// point. A cancellation, an unported stage and every other error fail the whole call.
///
/// Not upstream. A face lies inside its own box ([`face_bounding_box`]), so a point that box does
/// not hold within `reach` is further than `reach` from the face, and the face is not solved on.
/// A caller that keeps only distances within `reach` therefore reads what
/// [`face_closest_point_in_shape`] gives face by face, including the nearest face to each point
/// whenever that distance is within `reach`. The box is the kernel's own, never an approximation
/// of the face.
///
/// The faces' shapes are made while the B-rep can be read, then the solver's objects once for the
/// whole pass, where a caller looping [`face_closest_point`] makes both again for every face.
///
/// # Errors
///
/// [`QueryFailure::InvalidReach`] for a `reach` that is not finite and at least zero; those of the
/// boxes, the shapes, the solver and the solution point.
pub fn faces_closest_distances_within(
    k: &mut Kernel,
    brep: &mut Brep,
    id: BrepId,
    faces: &[FaceId],
    points: &[Point3],
    reach: f64,
) -> Result<Vec<Vec<Option<f64>>>> {
    if !reach.is_finite() || reach < 0.0 {
        return Err(SolidError::query(OP, QueryFailure::InvalidReach));
    }
    // The points each face can reach, and that face's shape, while the B-rep is still readable:
    // the solver's objects below hold it for the rest of the pass.
    let mut work = Vec::new();
    for (fi, face) in faces.iter().enumerate() {
        let box3 = face_bounding_box(&*k, brep, *face, false)?;
        let near: Vec<usize> = points
            .iter()
            .enumerate()
            .filter(|(_, p)| box3.contains_point(**p, reach))
            .map(|(j, _)| j)
            .collect();
        let shape = if near.is_empty() {
            None
        } else {
            let made = Shape::new(k, &(id, &*brep), &[], &[(id, *face)], &[], &[]);
            #[cfg(feature = "test-support")]
            let made = forced::on_shape(fi, made);
            status_is_no_answer(made)?
        };
        work.push((fi, *face, near, shape));
    }
    let query = qbrep::BrepQuery::of_brep(brep);
    let identity = query.effective_identity();
    let objects = qbrep::LiveBrepObjects::new(brep, &identity, None)?;
    let mut out = Vec::new();
    for (fi, face, near, shape) in work {
        // the index only names the pair for a forced failure in this module's tests
        #[cfg(not(feature = "test-support"))]
        let _ = fi;
        let mut row = vec![None; points.len()];
        if let Some(shape) = shape {
            for j in near {
                let Some(p) = points.get(j) else { continue };
                let solved = face_closest_point_in_shape(&*k, &shape, &objects, (id, face), *p);
                #[cfg(feature = "test-support")]
                let solved = forced::on_solve(fi, j, solved);
                let c = status_is_no_answer(solved)?;
                if let Some(slot) = row.get_mut(j) {
                    *slot = c.map(|c| c.distance);
                }
            }
        }
        out.push(row);
    }
    Ok(out)
}
