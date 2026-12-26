// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::point_class::*;
pub(crate) use ::solidcore_geometry3::intersect::point_class::*;
pub(crate) use ::solidcore_geometry4::intersect::point_class::*;
pub(crate) use ::solidcore_geometry5::intersect::point_class::*;
pub(crate) use ::solidcore_geometry6::intersect::point_class::*;
use crate::methods::*;

use crate::curve::curve::p2::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::{FACE_TYPE, SPACE_BEND_TYPE, SPACE_UNBEND_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject};
use crate::geom::tol::{
    xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d, zone_tol_3d, SmallTopoType, UNINIT_TOL,
    ZONE_TOL_3D,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::{global_point_solve_starts, NoObject};
use crate::surface::surface::{Surface, TrimCacheSlot};
use crate::surface::volume::Volume;
use crate::topology::{
    edge, edgeuse, face, loopuse, vertex, vertexuse, Brep, BrepId, EdgeId, FaceId,
};

/// Resolves a chart marker without eagerly allocating its curve's control hull.
pub fn periodic_trim_witness<'a, O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &'a impl ClassGeometry<O>,
    marker: O,
) -> Result<Option<PeriodicTrimWitness<'a>>> {
    let Some((brep, EntityRef::Vertex(vertex))) = geometry.topology_entity(marker) else {
        return Ok(None);
    };
    let Some(edge) = vertex::regular_periodic_trim_edge(k, brep, vertex)? else {
        return Ok(None);
    };
    let Some(curve) = edge::curve(brep, edge)? else {
        return Ok(None);
    };
    let zone = object_zone_tol_3d(k, geometry, Some(marker))?;
    let curve_zone = edge::tolerance(brep, edge)?;
    Ok(Some(PeriodicTrimWitness {
        point: vertex::point(brep, vertex)?,
        zone,
        curve,
        interval: edge::interval(brep, edge)?,
        curve_zone,
    }))
}

/// Methods of [`PointClassification`] that need more than its own crate has.
pub trait PointClassificationInGeometry8<O: ClassObject + 'static>: Sized {
    fn gap_3d(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        opt_surface: Option<&Surface>,
    ) -> Result<f64>;
    fn find_obj_point_3d(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
    ) -> Result<Point3>;
}

impl<O: ClassObject + 'static> PointClassificationInGeometry8<O> for PointClassification<O> {
    /// The gap between the classified point and the object (`GetGap3d`): the stored
    /// gap for `opt_surface = None`, else the length of the component tangent to
    /// `opt_surface` of the offset from the object point's drop point on it to the object
    /// point (not zero where the object point lies beside the surface's boundary, or
    /// beside its face's trim when the surface belongs to a face that tests its drops).
    /// That measure needs a single drop point, found at the object's zone tolerance or at a
    /// hundred times it; without one it is not defined, and the answer is the stored gap,
    /// as for `opt_surface = None`. Upstream returns `SM_ERR` there *as the gap value*
    /// (1001.0), which its callers read as a huge gap (WR-58).
    ///
    /// # Errors
    ///
    /// Those of the object point, the surface drop and the surface evaluation (upstream
    /// ignores them and measures from an undefined point, WR-58);
    /// [`SolidError::Unported`] for unported surface or topology callees.
    fn gap_3d(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        opt_surface: Option<&Surface>,
    ) -> Result<f64> {
        // low work - full 3d gaps - no gap vector projection requested
        let Some(surface) = opt_surface else {
            return Ok(self.gap_3d);
        };

        // else - in surface gaps
        // Get Object Point
        let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
        let obj_pt_3d = self.find_obj_point_3d(k, geometry)?;
        let obj_zone_tol_3d = self.obj_zone_tol_3d(k, geometry)?;

        // find SurfaceDropPt for ObjPt
        let owner = owner_face(geometry, surface);
        let mut solutions =
            surface_global_point_solve(k, surface, owner, &uv_domain, obj_pt_3d, obj_zone_tol_3d)?;

        // when a distinct solution was not found
        if solutions.len() != 1 {
            // find point/face->surface intersection point to 100 * face->Tolerance
            solutions = surface_global_point_solve(
                k,
                surface,
                owner,
                &uv_domain,
                obj_pt_3d,
                zone_tol3d(k, obj_zone_tol_3d * 100.0),
            )?;
        }

        // still no single drop point: no in-surface measure, the stored gap answers
        let [first] = solutions.as_slice() else {
            return Ok(self.gap_3d);
        };
        let uv = Point2::new(first.param(0)?, first.param(1)?);
        let surf_pt_3d = surface.evaluate_point(k, uv)?;
        let surf_norm = surface_evaluate_normal(k, surface, uv)?;

        let gap_3d = obj_pt_3d - surf_pt_3d;
        let in_surf_gap_3d = gap_3d - gap_3d.dot(surf_norm) * surf_norm;

        Ok(in_surf_gap_3d.length())
    }

    /// The object point at the stored parameters (`FindObjPoint3d`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the parameters are not set or the classification has no point
    /// (unknown, nothing, region); the errors of the evaluations;
    /// [`SolidError::Unported`] for edge uses, faces and vertex or edge handles
    /// `geometry` cannot resolve to its B-rep.
    fn find_obj_point_3d(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
    ) -> Result<Point3> {
        if !self.are_parameters_set() {
            // the caller's classification (rule 9)
            return Err(SolidError::intersect(
                OP_FIND,
                IntersectFailure::ParametersNotSet,
            ));
        }

        // switch on classification type (`SM_CAST_PTR` is NULL for an object of
        // another kind, and `NER` returns SM_ERR_NULL_POINTER)
        match self.point_class {
            PointClassType::Point => {
                let o = self.object.ok_or_else(|| no_object(OP_FIND))?;
                geometry.point(o).ok_or_else(|| unresolved(OP_FIND))
            }
            PointClassType::Curve => {
                let o = self.cast(ClassObjectKind::Curve)?;
                let curve = geometry.curve(o).ok_or_else(|| unresolved(OP_FIND))?;
                curve.evaluate_point(k, self.t_param)
            }
            PointClassType::Surface => {
                let o = self.cast(ClassObjectKind::Surface)?;
                let surface = geometry.surface(o).ok_or_else(|| unresolved(OP_FIND))?;
                surface.evaluate_point(k, self.uv_param)
            }
            PointClassType::Volume => {
                let o = self.cast(ClassObjectKind::Volume)?;
                let volume = geometry.volume(o).ok_or_else(|| unresolved(OP_FIND))?;
                volume_evaluate_point(volume, self.uvw_param)
            }
            PointClassType::Vertex => {
                let o = self.cast(ClassObjectKind::Vertex)?;
                if let Some(p) = geometry.classification_vertex_point(o) {
                    return Ok(p);
                }
                match topology_of(geometry, o, "SmVertex::GetPoint", "topology.vertex")? {
                    (b, EntityRef::Vertex(v)) => vertex::point(b, v),
                    _ => Err(wrong_entity(OP_FIND)),
                }
            }
            PointClassType::Edge | PointClassType::Edgeuse => {
                let o = self.cast(if self.point_class == PointClassType::Edge {
                    ClassObjectKind::Edge
                } else {
                    ClassObjectKind::Edgeuse
                })?;
                let (b, e) = topology_edge(geometry, o, OP_FIND)?;
                let curve = edge::curve(b, e)?.ok_or_else(|| no_curve(OP_FIND))?;
                curve.evaluate_point(k, self.t_param)
            }
            PointClassType::Face => {
                let o = self.cast(ClassObjectKind::Face)?;
                let (b, f) = topology_face(geometry, o, OP_FIND)?;
                let surface = face::p2::surface(b, f)?.ok_or_else(|| no_surface(OP_FIND))?;
                surface.evaluate_point(k, self.uv_param)
            }
            // a classification with no object point (rule 8)
            PointClassType::Unknown | PointClassType::Nothing | PointClassType::Region => Err(
                SolidError::intersect(OP_FIND, IntersectFailure::UnsupportedObjectKind),
            ),
        }
    }
}

/// `SmSurface::EvaluateNormal(uv, TRUE, TRUE, normal)` (virtual).
fn surface_evaluate_normal(k: &Kernel, surface: &Surface, uv: Point2) -> Result<Vec3> {
    surface.evaluate_normal(k, uv, Side::Left, Side::Left)
}

// ---- callees in units not ported yet --------------------------------------------

/// `pObjSurface->GlobalPointSolve(domain, SM_SO_INTERSECT, point, tol, NULL,
/// SM_SR_SINGLE, sols)`: the solutions' start ends. For a surface whose owning face
/// the adapter resolves (`owner`), the fast drop's trim test reads the trimmed
/// surface cache the face's surface keeps and classifies on the B-rep read-only.
///
/// # Errors
///
/// Those of the point solve; [`SolidError::Unported`] when the trim test would make
/// a new trimmed cache ([`face_point_test_on`]) or the read-only classification
/// would create a UV trim curve.
pub fn surface_global_point_solve(
    k: &Kernel,
    surface: &Surface,
    owner: Option<(&Brep, FaceId)>,
    uv_domain: &Extent2d,
    point: Point3,
    zone_tol_3d: f64,
) -> Result<Vec<SolutionEnd>> {
    let Some((b, f)) = owner else {
        return global_point_solve_starts(
            k,
            surface,
            uv_domain,
            SolverOperation::Intersect,
            point,
            zone_tol_3d,
            SolutionRequested::Single,
        );
    };
    // The fast drop's trim test: `smsurf_GetSurfaceCache(this)` is looked up when the
    // first solution is tested (upstream: once its solutions are in the domain), then
    // each solution is `pFace->PointClassify(uv, tol, TRUE, FALSE, sPtClass)`.
    let mut test_on: Option<bool> = None;
    let mut classify = |k: &Kernel, uv: Point2, src_tol: f64| -> Result<bool> {
        let on = if let Some(on) = test_on {
            on
        } else {
            let on = face_point_test_on(b, f, surface)?;
            test_on = Some(on);
            on
        };
        if !on {
            return Ok(true);
        }
        let mut pc = PointClassification::new(src_tol);
        let status = crate::query::face::p2::point_classify_prepared(
            k,
            b,
            f,
            uv,
            &mut pc,
            fast_drop_classify_options(src_tol),
        );
        fast_drop_good_point(status, &pc)
    };
    face_tested_point_solve(k, surface, uv_domain, point, zone_tol_3d, &mut classify)
}

/// `GlobalPointSolve(domain, SM_SO_INTERSECT, point, tol, NULL, SM_SR_SINGLE, sols)`
/// of a face's surface whose fast-drop trim test is `classify`: the solutions' start
/// ends.
pub fn face_tested_point_solve(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    point: Point3,
    zone_tol_3d: f64,
    classify: &mut dyn FnMut(&Kernel, Point2, f64) -> Result<bool>,
) -> Result<Vec<SolutionEnd>> {
    let solutions = surface.global_point_solve_face_tested::<NoObject>(
        k,
        Some(NoObject),
        uv_domain,
        SolverOperation::Intersect,
        point,
        zone_tol_3d,
        None,
        SolutionRequested::Single,
        Some(classify),
    )?;
    Ok(solutions.as_slice().iter().map(|s| s.start).collect())
}
