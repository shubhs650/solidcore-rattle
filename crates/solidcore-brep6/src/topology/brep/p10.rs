// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p10` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::p10::*;
pub(crate) use ::solidcore_brep3::topology::brep::p10::*;
pub(crate) use ::solidcore_brep4::topology::brep::p10::*;
use crate::methods::*;

use crate::curve::curve::p2::{BSPLINE_CURVE_TYPE, LINE_TYPE};
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef, Shape};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::heal::face_props::HealerOpType;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::curve_class::p6::{MergeContext, MergeIntervalBrep};
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::topology_solver::p1::{CurveRef, TopologySolver};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::query::face::p2::{CurveOnClassifyBrep, CurveOnClassifyObjects, FaceBrep};
use crate::surface::surface::Surface;
use crate::topology::brep::p1;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep::p9;
use crate::topology::brep_cache::{make_brep_cache, CacheObject, CacheSource};
use crate::topology::brep_data::{BrepData, TopologyData, NO_OBJECT, UNSURE};
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3::{IntersectObject, IntersectObjects};
use crate::topology::shell::{ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::{
    edge, vertex, Brep, BrepId, Edge, EdgeId, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse,
    FaceuseId, Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId,
    Vertex, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

fn create_parallel_projection_curves(
    k: &Kernel,
    b: &mut Brep,
    curve: &Curve,
    direction: Vec3,
    tol: f64,
    angle_tol: Option<f64>,
    subset: Option<&[FaceId]>,
) -> Result<ProjectionCurves> {
    // CreateParallelProjectionCurves(ctx, curve, dir, NULL, &dTol, cpdOptAngleTolRadians,
    // &s3D, &sUV, &sFacesOfCurves, pOptSubsetFaces)
    let out = p1::create_parallel_projection_curves(
        k,
        b,
        curve,
        direction,
        &p1::ParallelProjectionOptions {
            projection_distance: None,
            approx_tol_3d: Some(tol),
            angle_tol_radians: angle_tol,
            subset_faces: subset,
            want_3d: true,
            want_uv: true,
            want_faces: true,
        },
    )?;
    Ok(ProjectionCurves {
        curves_3d: out.curves_3d.unwrap_or_default(),
        uv_curves: out.uv_curves.unwrap_or_default(),
        faces: out.faces_of_uv_curves.unwrap_or_default(),
    })
}

/// The classification objects of [`merge_curves_on_surface`] over the B-rep the curves
/// merge into: the handles are those of [`IntersectObjects`] over one B-rep (side
/// `false`), curve `i` being [`IntersectObject::Curve`]`(i)` and its UV curve
/// [`IntersectObject::UvCurve`]`(i, false)`. Upstream's `MergeIntervals` edits the B-rep
/// through the classification's `SmFace*`, `SmEdge*` and `SmVertex*` pointers, so the
/// adapter holds the B-rep mutably and hands the classification read-only views of it;
/// `CurveOnClassify` classifies on that B-rep in place ([`CurveOnClassifyBrep`]).
pub struct MergeCurvesWorld<'a, 'e> {
    b: &'a mut Brep,
    curves_3d: Vec<Curve>,
    uv: Vec<Option<Curve>>,
    env: &'a mut NotifyEnv<'e>,
    curve_ref: &'a dyn Fn(EdgeId, i64) -> ObjectRef,
    /// The surfaces behind [`IntersectObject::FreeSurface`] (the intersection surface).
    free_surfaces: Vec<Surface>,
}

impl MergeCurvesWorld<'_, '_> {
    /// The read-only objects over the same B-rep and curves.
    fn view(&self) -> IntersectObjects<'_> {
        IntersectObjects {
            b: &*self.b,
            other: &*self.b,
            side: false,
            curves_3d: &self.curves_3d,
            uv1: &self.uv,
            uv2: &[],
        }
    }
}

impl ClassGeometry<IntersectObject> for MergeCurvesWorld<'_, '_> {
    fn classification_vertex_point(&self, o: IntersectObject) -> Option<Point3> {
        self.view().classification_vertex_point(o)
    }
    fn topology_zone_tol_3d(&self, o: IntersectObject) -> Option<f64> {
        self.view().topology_zone_tol_3d(o)
    }
    fn curve(&self, o: IntersectObject) -> Option<&Curve> {
        self.view().object_curve(o)
    }
    fn surface(&self, o: IntersectObject) -> Option<&Surface> {
        match o {
            IntersectObject::FreeSurface(i) => self.free_surfaces.get(i),
            _ => self.view().object_surface(o),
        }
    }
    fn volume(&self, _o: IntersectObject) -> Option<&crate::surface::volume::Volume> {
        None
    }
    fn point(&self, _o: IntersectObject) -> Option<Point3> {
        None
    }
    fn topology_entity(&self, o: IntersectObject) -> Option<(&Brep, EntityRef)> {
        self.view().object_entity(o)
    }
    fn topology_handle(&self, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle(e)
    }
    fn topology_handle_in(&self, brep: &Brep, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle_in(brep, e)
    }
}

impl CurveOnClassifyObjects<IntersectObject> for MergeCurvesWorld<'_, '_> {
    fn face(&self, f: FaceId) -> IntersectObject {
        self.view().face(f)
    }
    fn vertex(&self, v: VertexId) -> IntersectObject {
        self.view().vertex(v)
    }
    fn edge(&self, e: EdgeId) -> IntersectObject {
        self.view().edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> IntersectObject {
        self.view().vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> IntersectObject {
        self.view().edge_curve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().trim_curve(eu)
    }
    fn face_surface(&self, f: FaceId) -> Option<IntersectObject> {
        self.view().face_surface(f)
    }
    fn loop_id(&self, tgt_loop: IntersectObject) -> Option<LoopId> {
        self.view().loop_id(tgt_loop)
    }
}

impl ClassGeometryMut<IntersectObject> for MergeCurvesWorld<'_, '_> {
    fn curve_mut(&mut self, o: IntersectObject) -> Option<&mut Curve> {
        match o {
            IntersectObject::Curve(i) => self.curves_3d.get_mut(i),
            _ => None,
        }
    }
    fn topology_entity_mut(&mut self, o: IntersectObject) -> Option<(&mut Brep, EntityRef)> {
        match o {
            IntersectObject::Topology(e, _) => Some((&mut *self.b, e)),
            _ => None,
        }
    }
}

impl MergeIntervalBrep<IntersectObject> for MergeCurvesWorld<'_, '_> {
    fn growth_is_bounded(&self) -> bool {
        // this adapter also serves read-time healing of imported data, whose gap is the data's
        // own error; the curve imprint keeps upstream's growth as it did before #23891
        false
    }
    fn merge_context(&mut self, o: IntersectObject) -> Option<MergeContext<'_, IntersectObject>> {
        let IntersectObject::Topology(target, side) = o else {
            return None;
        };
        if !matches!(
            target,
            EntityRef::Vertex(_) | EntityRef::Edge(_) | EntityRef::Face(_) | EntityRef::Region(_)
        ) {
            return None;
        }
        Some(MergeContext {
            brep: &mut *self.b,
            target,
            handle: Box::new(move |e| IntersectObject::Topology(e, side)),
            notifications: NotifyEnv {
                records: &mut *self.env.records,
                attributes: &mut *self.env.attributes,
                context: self.env.context.as_deref_mut(),
                key_of: self.env.key_of,
            },
            curve_ref: self.curve_ref,
        })
    }
}

impl FaceBrep for MergeCurvesWorld<'_, '_> {
    fn brep(&self) -> &Brep {
        self.b
    }
}

impl CurveOnClassifyBrep<IntersectObject> for MergeCurvesWorld<'_, '_> {
    fn brep_mut(&mut self) -> &mut Brep {
        self.b
    }
}

impl crate::topology::brep::p2::MergeCurvesObjects<IntersectObject> for MergeCurvesWorld<'_, '_> {
    fn edge_of(&self, object: IntersectObject) -> Option<EdgeId> {
        match object {
            IntersectObject::Topology(EntityRef::Edge(e), _) => Some(e),
            _ => None,
        }
    }
    fn face_of(&self, object: IntersectObject) -> Option<FaceId> {
        match object {
            IntersectObject::Topology(EntityRef::Face(f), _) => Some(f),
            _ => None,
        }
    }
}

/// `MergeCurvesOnSurface(*pSurf, dTol, s3DCurves, &sUVCurves, sNewFaces, sCurveEdges,
/// bUseProjection)` with the header defaults for the rest (no intersection surface,
/// `bUVSpaceOkay = TRUE`; `uv_curves` `None` for a null `pOptUVCurves`):
/// [`crate::topology::brep::p2::merge_curves_on_surface`] over `b` itself, its edits
/// notified through `env` (new edge curves named by `curve_ref`, from the edge and the
/// curve's native type code). Called by `ProjectAndTrim` (`SmBrep.cpp:25074`, default
/// `bUseProjection = FALSE`) and by `blend.hcr` (`SmHCR.cpp:1229`, `TRUE`). Returns
/// the new faces and the edges of the curves.
///
/// # Errors
///
/// Those of [`crate::topology::brep::p2::merge_curves_on_surface`].
#[allow(clippy::too_many_arguments)]
pub fn merge_curves_on_surface(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    face: FaceId,
    tol: f64,
    curves_3d: &[Curve],
    uv_curves: Option<&[Curve]>,
    use_projection: bool,
) -> Result<(Vec<FaceId>, Vec<EdgeId>)> {
    // curve i is IntersectObject::Curve(i), its UV curve IntersectObject::UvCurve(i, false)
    let curves: Vec<IntersectObject> = (0..curves_3d.len()).map(IntersectObject::Curve).collect();
    let uv: Option<Vec<Option<IntersectObject>>> = uv_curves.map(|uv| {
        (0..uv.len())
            .map(|i| Some(IntersectObject::UvCurve(i, false)))
            .collect()
    });
    let mut world = MergeCurvesWorld {
        b,
        curves_3d: curves_3d.to_vec(),
        uv: uv_curves
            .unwrap_or_default()
            .iter()
            .cloned()
            .map(Some)
            .collect(),
        env,
        curve_ref,
        free_surfaces: Vec::new(),
    };
    let merged = crate::topology::brep::p2::merge_curves_on_surface(
        k,
        &mut world,
        face,
        tol,
        &curves,
        uv.as_deref(),
        crate::topology::brep::p2::MergeCurvesOptions {
            use_projection,
            ..crate::topology::brep::p2::MergeCurvesOptions::default()
        },
    )?;
    Ok((merged.new_faces, merged.edges))
}

/// `MergeCurvesOnSurface(*pSurf, dTol, s3DCurves, pOptUVCurves, sNewFaces, sCurveEdges,
/// FALSE, pOptIntersectionSurface)` (`bUVSpaceOkay = TRUE`): as
/// [`merge_curves_on_surface`], with one optional UV curve per curve (`None` for a null
/// entry of upstream's array, which leaves that curve without one) and the optional
/// intersection surface the curves came
/// from (`SmPlaneCutter::MergeIntersection`'s cutting plane), which every curve
/// classification gets as its second surface
/// ([`IntersectObject::FreeSurface`]`(0)`) for `sm_RefineCCIToSurfaces`'s
/// surface/surface/surface refinement. The curves are edited in place, as upstream's
/// refinement edits the caller's curves (`sm_SetXSectCurveThroughPoint`). Returns the
/// new faces and the edges of the curves.
///
/// # Errors
///
/// Those of [`crate::topology::brep::p2::merge_curves_on_surface`].
#[allow(clippy::too_many_arguments)]
pub fn merge_curves_on_surface_through_surface(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    face: FaceId,
    tol: f64,
    curves_3d: &mut [Curve],
    uv_curves: Option<&[Option<Curve>]>,
    intersection_surface: Option<Surface>,
) -> Result<(Vec<FaceId>, Vec<EdgeId>)> {
    // curve i is IntersectObject::Curve(i), its UV curve IntersectObject::UvCurve(i, false)
    // (none for a null entry of upstream's array)
    let curves: Vec<IntersectObject> = (0..curves_3d.len()).map(IntersectObject::Curve).collect();
    let uv: Option<Vec<Option<IntersectObject>>> = uv_curves.map(|uv| {
        uv.iter()
            .enumerate()
            .map(|(i, c)| c.as_ref().map(|_| IntersectObject::UvCurve(i, false)))
            .collect()
    });
    let has_surface = intersection_surface.is_some();
    let mut world = MergeCurvesWorld {
        b,
        curves_3d: curves_3d.to_vec(),
        uv: uv_curves.unwrap_or_default().to_vec(),
        env,
        curve_ref,
        free_surfaces: intersection_surface.into_iter().collect(),
    };
    let merged = crate::topology::brep::p2::merge_curves_on_surface(
        k,
        &mut world,
        face,
        tol,
        &curves,
        uv.as_deref(),
        crate::topology::brep::p2::MergeCurvesOptions {
            intersection_surface: has_surface.then_some(IntersectObject::FreeSurface(0)),
            ..crate::topology::brep::p2::MergeCurvesOptions::default()
        },
    );
    // the refinement's edits of the curves reach the caller's
    for (c, edited) in curves_3d.iter_mut().zip(world.curves_3d) {
        *c = edited;
    }
    let merged = merged?;
    Ok((merged.new_faces, merged.edges))
}

/// `SmBrep::ProjectAndTrim`: projects `curve` along `direction` onto the B-rep's faces
/// (or `subset_faces`), imprints the projections as edges, and unless
/// [`TrimType::Split`] removes the faces on the side of the projection plane the
/// reference point selects. Editing is enabled; the kernel context's "doing Boolean"
/// flag is set meanwhile. The merges' and face removals' B-rep edits are notified
/// through `notify`.
///
/// `curve` is one of the `SmBSplineCurve` classes (upstream `const SmBSplineCurve&`,
/// whose virtuals dispatch on the curve's class). Whole-face side classification
/// evaluates the caller's curve itself for the reference, vertex, edge-midpoint and
/// ray-fallback queries, not a knot-tuned copy.
///
/// # Errors
///
/// Those of the projection, merge, side classification and face removal;
/// [`SolidError::Unported`] for `CreateParallelProjectionCurves` and the other
/// unported steps.
pub fn project_and_trim(
    k: &mut Kernel,
    b: &mut Brep,
    env: &ProjectEnv<'_>,
    notify: &mut NotifyEnv<'_>,
    curve: &Curve,
    direction: Vec3,
    reference: Point3,
    trim_type: TrimType,
    options: &ProjectAndTrimOptions<'_>,
) -> Result<()> {
    let tol = b.tolerance() / 4.0;

    // Intersect this Brep with the plane defined by the curve and the direction.
    let projected = create_parallel_projection_curves(
        k,
        b,
        curve,
        direction,
        tol,
        options.angle_tol_radians,
        options.subset_faces,
    )?;

    b.set_editing_enabled(true);
    let previous = k.context.doing_boolean();
    k.context.set_doing_boolean(true);
    let result = project_and_trim_body(
        k, b, env, notify, curve, direction, reference, trim_type, options, &projected, tol,
    );
    // the UV trim curves the projection's face queries and the merges' edge splits
    // made, owned by their edge uses as upstream's SetUVTrimCurve does
    let bound = bind_uv_trim_owners(b, notify.key_of);
    let result = result.and(bound);
    k.context.set_doing_boolean(previous);
    result
}

fn project_and_trim_body(
    k: &mut Kernel,
    b: &mut Brep,
    env: &ProjectEnv<'_>,
    notify: &mut NotifyEnv<'_>,
    curve: &Curve,
    direction: Vec3,
    reference: Point3,
    trim_type: TrimType,
    options: &ProjectAndTrimOptions<'_>,
    projected: &ProjectionCurves,
    mut tol: f64,
) -> Result<()> {
    // Process each surface
    let mut imprinted: Vec<EdgeId> = Vec::new();
    for (ii, &face) in projected.faces.iter().enumerate() {
        let c3 = projected.curves_3d.get(ii).cloned();
        let uv = projected.uv_curves.get(ii).cloned().flatten();
        let c3: Vec<Curve> = c3.into_iter().collect();
        let uv: Vec<Curve> = uv.into_iter().collect();

        // Tolerance: max of dTol, Face tol, optional given tol.
        let face_tol = b.face(face)?.tolerance;
        if face_tol > tol {
            tol = face_tol;
        }
        if let Some(t) = options.approximation_tol_3d {
            if t > tol {
                tol = t;
            }
        }
        let curve_ref = |e: EdgeId, _type_code: i64| (env.keys)(CacheObject::Curve(e));
        let (_, edges) =
            merge_curves_on_surface(k, b, notify, &curve_ref, face, tol, &c3, Some(&uv), false)?;
        imprinted.extend(edges);
    }

    // If we're just Splitting, then we're done.
    if trim_type == TrimType::Split {
        return Ok(());
    }

    // Turn off editing for classification.
    let editing = b.editing_enabled();
    b.set_editing_enabled(false);
    let to_delete = faces_to_delete(
        k, b, env, curve, direction, reference, trim_type, tol, &imprinted,
    );
    b.set_editing_enabled(editing);
    let to_delete = to_delete?;

    // Remove the indicated Faces.
    remove_faces(k, b, notify, &to_delete)
}

/// Classifies each face against the plane of the projected curve: by the votes of
/// its vertices, else of its edges' mid-points, else by a ray along the projection
/// direction.
fn faces_to_delete(
    k: &mut Kernel,
    b: &mut Brep,
    env: &ProjectEnv<'_>,
    curve: &Curve,
    direction: Vec3,
    reference: Point3,
    trim_type: TrimType,
    tol: f64,
    imprinted: &[EdgeId],
) -> Result<Vec<FaceId>> {
    let mut to_delete = Vec::new();
    let mut edges: Vec<EdgeId> = Vec::new();

    // Native classifies against crCurveToProject itself: every reference, vertex,
    // midpoint and ray-fallback vote uses the caller's curve, whose class's virtuals
    // the solver dispatches (a caller wrapping a BSplineCurve uses `clone_exact`, so
    // its knots are not tuned).

    // First find which side the reference point is on.
    let delete_right_side = find_side_of_curve(k, curve, reference, direction, tol)?;

    for face in brep_faces(b)? {
        let vertices = face_vertices(b, face)?;

        // voting with the vertices of the face
        let mut right_votes = 0u64;
        let mut left_votes = 0u64;
        for &v in &vertices {
            let rec = b.vertex(v)?;
            let tol1 = 5.0 * (rec.tolerance + tol);
            if let Some(side) = side_vote(k, curve, rec.point, direction, tol1)? {
                if side == 1 {
                    right_votes += 1;
                } else if side == 0 {
                    left_votes += 1;
                }
                // UNSURE if point is on the plane.
            }
        }

        if right_votes == 0 && left_votes == 0 {
            // Test mid-point of all edges
            edges = face_edges(b, face)?;
            for &e in &edges {
                let rec = b.edge(e)?;
                let c = rec.curve.as_ref().ok_or_else(|| {
                    SolidError::topology(OP_PROJECT, TopologyFailure::EdgeWithoutCurve)
                })?;
                let tol1 = 5.0 * (rec.tolerance + tol);
                let p = c.evaluate_point(k, rec.interval.evaluate(0.5))?;
                if let Some(side) = side_vote(k, curve, p, direction, tol1)? {
                    if side != 0 {
                        right_votes += 1;
                    } else {
                        left_votes += 1;
                    }
                }
            }
        }

        let mut face_right_side = i32::from(right_votes >= left_votes);

        // (not upstream, #13697, WR-781) A face the curve ends inside is not cut in
        // two, and neither is one with votes on both sides. Upstream gives such a face
        // to the side with more votes, so the count of its corners decides, and the face
        // under the reference point can go to the other side. It is judged like a tie,
        // by its point nearest the reference point.
        let uncut = (right_votes > 0 && left_votes > 0) || ends_inside(b, face, imprinted)?;
        if right_votes == left_votes || uncut {
            // Make a face shape with the face and its edges and vertices. The edges
            // were collected only for a face without a vertex vote; upstream's list
            // otherwise still holds the edges of an earlier face (not upstream, WR-781).
            if right_votes > 0 || left_votes > 0 {
                edges = face_edges(b, face)?;
            }
            let edge_keys: Vec<_> = edges.iter().map(|&e| (env.brep_id, e)).collect();
            let vertex_keys: Vec<_> = vertices.iter().map(|&v| (env.brep_id, v)).collect();
            let shape = Shape::new(
                k,
                &(env.brep_id, &*b),
                &[],
                &[(env.brep_id, face)],
                &edge_keys,
                &vertex_keys,
            )?;

            // Find a ray to determine which face needs to be kept or deleted
            let bbox = qbrep::calculate_bounding_box(k, &*b, BoundingBoxOptions::default())?;
            let sphere = bbox.sphere_bound();
            let param = line_closest_point(reference, direction, sphere.center);
            let projected_center = reference + direction * param;
            let ray_start = projected_center - direction * (2.0 * sphere.radius);
            let ray_end = projected_center + direction * (2.0 * sphere.radius);
            let segment = Curve::from(BSplineCurve::create_line_segment(3, ray_start, ray_end)?);

            let cache = make_brep_cache(k, CacheSource::Brep(&*b), env.keys)?;
            let identity = qbrep::BrepIdentity {
                brep_id: env.brep_id,
                keys: env.keys,
                owner_of: env.owner_of,
            };
            let brep_tol = b.tolerance();
            // the two output vectors of the solve (uninitialised upstream)
            let vectors = [Vec3::ZERO, Vec3::ZERO];
            let solutions = {
                let objects = qbrep::LiveBrepObjects::new(b, &identity, Some(&cache))?;
                TopologySolver::shape_curve_solve(
                    k,
                    &objects,
                    &shape,
                    CurveRef {
                        curve: &segment,
                        handle: CacheObject::Other(ObjectRef {
                            type_code: BSPLINE_CURVE_TYPE,
                            key: ObjectKey(0),
                        }),
                    },
                    &segment.natural_interval(),
                    TopologySolveOptions {
                        operation: SolverOperation::Minimize,
                        requested: SolutionRequested::Single,
                        tolerance_3d: brep_tol,
                        best_answer_so_far_sq: BIG_DOUBLE,
                        opt_vectors: &vectors,
                    },
                )?
            };

            let Some(first) = solutions.as_slice().first() else {
                continue;
            };
            let p = point_from_solution(k, b, first, 1)?;
            let tol1 = 5.0 * (b.face(face)?.tolerance + tol);
            match side_vote(k, curve, p, direction, tol1)? {
                Some(side) => face_right_side = side,
                // Surface is on opposite side as point: the closest point is under
                // the curve.
                None => face_right_side = i32::from(delete_right_side == 0),
            }
        }

        if (trim_type == TrimType::KeepPoint && delete_right_side != face_right_side)
            || (trim_type == TrimType::DeletePoint && delete_right_side == face_right_side)
        {
            to_delete.push(face);
        }
    }
    Ok(to_delete)
}

/// `SmBrep::TestClosureSplitRegion(SmBoolean, SmFaceuse*, ...)` (unit
/// `topology.brep_p6`) as the edge version calls it: `Some` outputs only for
/// `SM_SUCCESS` (`eStat == SM_SUCCESS`), `None` for a native error status; Rust-side
/// refusals and unported callees propagate. Each call claims a fresh mark (upstream
/// `SmNewMarkAndLock`), so a fresh [`Marks`] record per call is equivalent.
fn test_closure_split_region_at_faceuse(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    do_infinite_region_testing: bool,
    faceuse: Option<FaceuseId>,
) -> Result<Option<(Option<ShellId>, Option<RegionId>)>> {
    // pFUStart->GetMate() dereferences a NULL face use upstream
    let fu = faceuse.ok_or(SolidError::invalid_input(
        OP_CLOSURE,
        "edge use without face use",
    ))?;
    match p6::test_closure_split_region(
        k,
        b,
        &mut Marks::default(),
        env,
        do_infinite_region_testing,
        fu,
    ) {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_failed_routine() => Ok(None),
        Err(e) => Err(e),
    }
}

fn find_and_set_infinite_region(
    k: &mut Kernel,
    b: &mut Brep,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<()> {
    // the ray fires read the geometry under the caller's names, the ones its owners
    // carry (as MakeTopologyFromData sets them)
    let keys = |object| super::p2::caller_cache_key(key_of, object);
    let query = qbrep::BrepQuery::new(qbrep::BrepIdentity {
        brep_id: BrepId::from_index(0),
        keys: &keys,
        owner_of: &qbrep::no_owner,
    });
    // SmBrep::FindAndSetInfiniteRegion() with its defaults (topology.brep_p5): no shell
    // to test, SM_VS_INFINITEREGION_SWAP, no box
    let status = super::p5::find_and_set_infinite_region(
        k,
        b,
        &query,
        None,
        p1::SetRegionVoidType::InfiniteRegionSwap,
        None,
    );
    // Lazy face queries attach new curves to typed edge-use slots. Complete the
    // native SetUVTrimCurve owner binding under the construction caller's names.
    bind_uv_trim_owners(b, key_of)?;
    status
}

/// `SmBrep::SubdivideFaceAtDiscontinuities(pFace, rResultingFaces, eContinuity)`: splits
/// `face` along the iso lines of its surface's knots of `continuity` or less
/// (`FindKnotsByMaxContinuity(eContinuity, FALSE, ..)`), first cutting the null
/// segments (spans whose curve maps to a point) out of the face's edge curves. Returns
/// `[face]` when the surface has no such knots, else the new faces of the merge
/// (`MergeCurvesOnSurface` at `SM_ZONE_TOL_3D` with projection; the face itself is not
/// listed). Editing is enabled meanwhile; edits notify through `env`, new edge curves
/// named by `curve_ref`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face without surface or an edge without curve
/// (upstream dereferences them), a failed iso line and a
/// clean-up past [`MAX_NULL_SEGMENT_REVISITS`]; `SM_ERR` for a refused edge split;
/// those of the knot search, the curve edits, [`p9::make_vertex_split_edge`] and
/// [`merge_curves_on_surface`].
pub fn subdivide_face_at_discontinuities(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    face: FaceId,
    continuity: ContinuityType,
) -> Result<Vec<FaceId>> {
    // enable Brep editing during this method
    let editing = b.editing_enabled();
    b.set_editing_enabled(true);
    let result = surface_of_face(b, face)
        .and_then(|s| s.find_knots_by_max_continuity(k, continuity, false))
        .and_then(|(u, v)| subdivide_face_body(k, b, env, curve_ref, face, &u, &v));
    b.set_editing_enabled(editing);
    result
}

/// Not upstream (#16651): [`subdivide_face_at_discontinuities`] along the iso lines at
/// the given knots of the face's surface, `u_knots` and `v_knots`, instead of those its
/// knot search finds (a chamfer's creases, [`crate::surface::procedural_blend::ProceduralBlend::chord_creases`]).
/// Only the knots strictly inside the surface's natural domain are taken, as the knot
/// search finds only interior knots.
///
/// # Errors
///
/// Those of [`subdivide_face_at_discontinuities`].
pub fn subdivide_face_at_knots(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    face: FaceId,
    u_knots: &[f64],
    v_knots: &[f64],
) -> Result<Vec<FaceId>> {
    let domain = surface_of_face(b, face)?.natural_uv_domain_with_nurb(k)?;
    let inside = |knots: &[f64], lo: f64, hi: f64| -> Vec<f64> {
        knots
            .iter()
            .copied()
            .filter(|&t| lo < t && t < hi)
            .collect()
    };
    let u_knots = inside(u_knots, domain.min().x, domain.max().x);
    let v_knots = inside(v_knots, domain.min().y, domain.max().y);
    let editing = b.editing_enabled();
    b.set_editing_enabled(true);
    let result = subdivide_face_body(k, b, env, curve_ref, face, &u_knots, &v_knots);
    b.set_editing_enabled(editing);
    result
}

fn subdivide_face_body(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
    face: FaceId,
    u_knots: &[f64],
    v_knots: &[f64],
) -> Result<Vec<FaceId>> {
    // locals
    let surface = surface_of_face(b, face)?;
    let domain = surface.natural_uv_domain_with_nurb(k)?;

    // no work - no discontinuities
    if u_knots.is_empty() && v_knots.is_empty() {
        return Ok(vec![face]);
    }

    // inform the public - Editing Brep
    face_pre_edit(b, env, face)?;

    // First remove NULL segments from boundary curves: an edge cleaned up more than
    // once is listed again at the end
    let mut edges = face_edges(b, face)?;
    let bound = edges.len().saturating_add(MAX_NULL_SEGMENT_REVISITS);
    let mut ii = 0;
    while let Some(&e) = edges.get(ii) {
        ii += 1;
        if edges.len() > bound {
            return Err(SolidError::invalid_input(
                OP_SUBDIVIDE,
                "null segment clean-up does not end",
            ));
        }
        let segments = curve_of_edge(b, e)?.null_segments(k)?;

        // When BSpline curve has an interval that maps to a point in 3 space
        let (Some(&first), Some(&second)) = (segments.first(), segments.get(1)) else {
            continue;
        };
        let mut edge_ivl = edge::interval(b, e)?;
        if !(edge_ivl.contains_value(first, 0.0) && edge_ivl.contains_value(second, 0.0)) {
            continue;
        }
        let last = segments.last().copied().unwrap_or(second);
        if are_same(edge_ivl.min(), first) {
            // Null segment at beginning of curve: trim it out of the edge interval,
            // then reparameterize to the edge's interval
            let _ = edge_ivl.set_min_max(second, edge_ivl.max());
            trim_null_segment(k, b, e, edge_ivl, &mut edges)?;
        } else if are_same(edge_ivl.max(), last) {
            // Null segment at end of curve
            let before_last = segments
                .len()
                .checked_sub(2)
                .and_then(|n| segments.get(n))
                .copied()
                .unwrap_or(first);
            let _ = edge_ivl.set_min_max(edge_ivl.min(), before_last);
            trim_null_segment(k, b, e, edge_ivl, &mut edges)?;
        } else {
            // Null segment at interior of curve: split the edge, both halves inspected
            let split = p9::make_vertex_split_edge(k, b, e, first, env, curve_ref)?;
            if !split.split {
                return Err(SolidError::topology(
                    OP_SUBDIVIDE,
                    TopologyFailure::EdgeNotSplit,
                ));
            }
            let [e1, e2] = split.edges.ok_or(SolidError::invalid_input(
                OP_SUBDIVIDE,
                "split without edges",
            ))?;
            edges.push(e1);
            edges.push(e2);
        }
    }

    // for U and V directions - build the iso lines to split the face along (the V pass
    // over the V knots: WR-589, upstream counts the U knots there)
    let mut curves_3d: Vec<Curve> = Vec::new();
    let iso_lines = u_knots
        .iter()
        .map(|&u| {
            (
                Point2::new(u, domain.min().y),
                Point2::new(u, domain.max().y),
            )
        })
        .chain(v_knots.iter().map(|&v| {
            (
                Point2::new(domain.min().x, v),
                Point2::new(domain.max().x, v),
            )
        }));
    for (start, end) in iso_lines {
        // create IsoLineCrvOnSurf (status ignored upstream; a failure is not compared)
        let line = required_subdivision_iso_line(
            surface_of_face(b, face)?.create_line_on_surf(k, start, end),
        )?;
        curves_3d.push(Curve::from(line));
    }

    // split the face at all the split isoparam lines
    face_pre_edit(b, env, face)?;
    let merged = merge_curves_on_surface(
        k,
        b,
        env,
        curve_ref,
        face,
        ZONE_TOL_3D,
        &curves_3d,
        None,
        true,
    );
    // the UV trim curves the merge made, owned by their edge uses
    let bound = bind_uv_trim_owners(b, env.key_of);
    let (new_faces, _) = merged?;
    bound?;
    Ok(new_faces)
}

/// `SmBrep::TestClosureSplitRegion` (edge version): when `test_edge` is a spine edge
/// (six or more edge uses) whose edge use loops pair up around the same edges, tests
/// each paired loop's face uses for a region they close off and splits it; with
/// `do_infinite_region_testing` the infinite region is found again. `env` is the
/// notification state the face use version's `SmBrep::Notify` calls go through.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge use without mate, radial or clockwise
/// neighbour (upstream dereferences null) or a walk that does not close;
/// [`SolidError::Unported`] for unported callees of the face use version (`topology.brep_p6`) and `FindAndSetInfiniteRegion`.
pub fn test_closure_split_region(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    do_infinite_region_testing: bool,
    test_edge: EdgeId,
) -> Result<ClosureSplit> {
    // init outputs
    let mut out = ClosureSplit::default();

    let test_eus = edge::edgeuses(b, test_edge, None, None)?;
    if test_eus.len() < 6 {
        return Ok(out); // not a spine edge.
    }

    let mut same_edge_eus1: Vec<EdgeuseId> = Vec::new();
    let mut same_edge_eus2: Vec<EdgeuseId> = Vec::new();

    let primary = eu1::primary_edgeuse(b, test_edge)?
        .ok_or(SolidError::invalid_input(OP_CLOSURE, "no primary edge use"))?;
    let bound = b.edgeuses().len() + 1;
    let too_long = || SolidError::invalid_input(OP_CLOSURE, "edge use walk does not close");

    // outer loop: start1 = all EU pairs of the given edge.
    let mut start1 = primary;
    let mut outer = 0usize;
    loop {
        let mut start2 = next_pair(b, start1)?;

        // inner loop: start2 = all other EU pairs of the given edge, past start1.
        let mut inner = 0usize;
        while start2 != primary {
            // Traverse around their loops until an edge doesn't match.
            let mut this1 = start1;
            let mut this2 = start2;
            let mut all_edges_same = true;
            let mut steps = 0usize;
            loop {
                // We know the first ones point to the same edge, so skip them.
                this1 = cw(b, this1)?;
                this2 = cw(b, this2)?;
                if eu1::edge(b, this1)? != eu1::edge(b, this2)? {
                    all_edges_same = false;
                    break;
                }
                if this1 == start1 {
                    break;
                }
                steps += 1;
                if steps > bound {
                    return Err(too_long());
                }
            }

            if all_edges_same {
                same_edge_eus1.push(this1);
                same_edge_eus2.push(this2);
            }

            // End of inner loop: move on to the next EU pair.
            start2 = next_pair(b, start2)?;
            inner += 1;
            if inner > bound {
                return Err(too_long());
            }
        }

        // End of outer loop: move on to the next EU pair.
        start1 = next_pair(b, start1)?;
        if start1 == primary {
            break;
        }
        outer += 1;
        if outer > bound {
            return Err(too_long());
        }
    }

    if same_edge_eus1.is_empty() {
        return Ok(out);
    }

    // For each, check its Faceuses to see whether it splits a region.
    for (&eu_a, &eu_b) in same_edge_eus1.iter().zip(&same_edge_eus2) {
        for eu in [eu_a, eu_b] {
            let fu = eu1::faceuse(b, eu)?;
            // Note: don't SER here; no region nesting in these calls.
            if let Some((shell, Some(region))) =
                test_closure_split_region_at_faceuse(k, b, env, false, fu)?
            {
                out.new_shells.push(shell);
                out.new_regions.push(region);
            }
        }
    }

    if do_infinite_region_testing {
        find_and_set_infinite_region(k, b, env.key_of)?;
    }
    Ok(out)
}
