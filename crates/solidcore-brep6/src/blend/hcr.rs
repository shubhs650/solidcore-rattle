// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::hcr` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::blend::hcr::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::grid::Grid;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{are_same, xsect_tol_3d_from_zones, zone_tol3d, UNINIT_TOL};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p1::IntervalPosition;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::intersect::ray_tracer::{RayFaceClassifier, RayObject, RayTracer};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::query::face::p2::BrepCacheFace;
use crate::query::face::p2::{point_classify_prepared, PointClassifyOptions};
use crate::surface::surface::p1::get_surface_cache_with_face;
use crate::surface::surface::p2::surface_cache;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::face_context::MappedCacheFace;
use crate::surface::surface_cache::p1::FaceContainment;
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::volume::Volume;
use crate::topology::{edge, edgeuse, vertex, vertexuse};
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId, RegionId, VertexId};
use crate::EntityRef;

/// `SmBrep::FindAndSetInfiniteRegion()` with upstream's default arguments (no shell to
/// test, `SM_VS_INFINITEREGION_SWAP`, no bounding box).
fn find_and_set_infinite_region(k: &mut Kernel, brep: &mut Brep) -> Result<()> {
    let query = qbrep::BrepQuery::of_brep(brep);
    crate::topology::brep::p5::find_and_set_infinite_region(
        k,
        brep,
        &query,
        None,
        crate::topology::brep::p1::SetRegionVoidType::InfiniteRegionSwap,
        None,
    )
}

/// `MergeCurvesOnSurface(*pSurface, m_dThisApproxTol3d, s3DCurves, &sUVBSCurves,
/// sNewFaces, sEdges, TRUE)` (`SmHCR.cpp:1229`): the edges of the curves, through the
/// scene's own objects as in `topology.brep_p10`. `ComputeSilhouettes` holds no
/// notification stores, so the scene's edits notify default records under its arena
/// identities ([`crate::topology::brep::p2::ArenaNotifyState`]).
fn merge_curves_on_surface(
    k: &mut Kernel,
    brep: &mut Brep,
    face: FaceId,
    approx_tol_3d: f64,
    curves: &[Curve],
    uv_curves: &[Curve],
) -> Result<Vec<EdgeId>> {
    let mut state = crate::topology::brep::p2::ArenaNotifyState::new(brep);
    let mut env = state.env(None);
    let curve_ref =
        |e: EdgeId, _type_code: i64| crate::topology::loopuse::notify_ref(EntityRef::Edge(e));
    let (_, edges) = crate::topology::brep::p10::merge_curves_on_surface(
        k,
        brep,
        &mut env,
        &curve_ref,
        face,
        approx_tol_3d,
        curves,
        Some(uv_curves),
        true,
    )?;
    Ok(edges)
}

/// Methods of [`Hcr`] that need more than its own crate has.
pub trait HcrInBrep6: Sized {
    fn new(
        k: &mut Kernel,
        env: &mut edge::NotifyEnv<'_>,
        brep: &Brep,
        source_key: &dyn Fn(EntityRef) -> ObjectRef,
        view_vector: Vec3,
        opts: HcrOptions,
    ) -> Result<Self>;
    fn with_transform(
        k: &mut Kernel,
        env: &mut edge::NotifyEnv<'_>,
        brep: &Brep,
        source_key: &dyn Fn(EntityRef) -> ObjectRef,
        view_transform: &Axis2Placement,
        opts: HcrOptions,
    ) -> Result<Self>;
    fn compute_global_visibility(&mut self, k: &mut Kernel) -> Result<()>;
    fn compute_silhouettes(&mut self, k: &mut Kernel) -> Result<()>;
}

impl HcrInBrep6 for Hcr {
    /// An HCR object looking along `view_vector` (`SmHCR(crContext, pBrep,
    /// crViewVector, ..)`).
    ///
    /// # Errors
    ///
    /// Those of [`view_transform_for_vector`] and [`Hcr::with_transform`].
    fn new(
        k: &mut Kernel,
        env: &mut edge::NotifyEnv<'_>,
        brep: &Brep,
        source_key: &dyn Fn(EntityRef) -> ObjectRef,
        view_vector: Vec3,
        opts: HcrOptions,
    ) -> Result<Self> {
        let transform = view_transform_for_vector(view_vector)?;
        Self::with_transform(k, env, brep, source_key, &transform, opts)
    }

    /// An HCR object whose scene is `brep` transformed by `view_transform`
    /// (translation ignored) so that the eye looks along +Z (`SmHCR(crContext, pBrep,
    /// crViewTransformation, ..)`, `ConstructorInit`). `env` notifies the scene copy's
    /// objects; `source_key` is the identity of `brep`'s (see the module docs).
    ///
    /// # Errors
    ///
    /// Those of the scene copy (`topology::brep::p3::copy_brep`); the transform's and
    /// `FindAndSetInfiniteRegion`'s failures are ignored as upstream, apart from
    /// [`SolidError::Unported`] from their callees.
    fn with_transform(
        k: &mut Kernel,
        env: &mut edge::NotifyEnv<'_>,
        brep: &Brep,
        source_key: &dyn Fn(EntityRef) -> ObjectRef,
        view_transform: &Axis2Placement,
        opts: HcrOptions,
    ) -> Result<Self> {
        let (vt, _) = prepare_transform(view_transform);
        // copy the original Brep
        let mut scene = copy_brep(k, env, brep, source_key)?;
        scene.set_editing_enabled(true);
        // transform the copied Brep to place the eye looking up the Z axis
        ignore_status(transform_brep(k, env, &mut scene, &vt))?;
        ignore_status(find_and_set_infinite_region(k, &mut scene))?; // [B23]
                                                                     // its status is ignored upstream (the box then stays empty)
        let scene_box = ignored(qbrep::calculate_bounding_box(
            k,
            &scene,
            BoundingBoxOptions::default(),
        ))?
        .unwrap_or_else(Extent3d::new);
        Ok(Self::from_scene(k, scene, view_transform, scene_box, opts))
    }

    /// Computes the visible and hidden pieces of every edge and silhouette of the scene
    /// (`ComputeGlobalVisibility`).
    ///
    /// # Errors
    ///
    /// Those of [`Hcr::compute_edge_visibility`], of the curve copies and of the scene
    /// B-rep queries.
    fn compute_global_visibility(&mut self, k: &mut Kernel) -> Result<()> {
        // Find silhouette curves on faces
        ignore_status(self.compute_silhouettes(k))?;

        // Attributes for curves are attached to the scene edge curves (graphics only):
        // the edge list is the first scene query.
        let edges = brep_edges(&self.scene)?;

        // Disable editing now
        self.scene.set_editing_enabled(false);

        // increment and lock an unlocked mark
        let mut marked: BTreeSet<EdgeId> = BTreeSet::new();

        // Mark back-facing lines of faces parallel to vector
        let z_vector = Vec3::new(0.0, 0.0, -1.0);
        let faces = brep_faces(&self.scene)?;
        for f in faces {
            let face = self.scene.face(f)?;
            let surface = face
                .surface
                .as_ref()
                .ok_or(undefined("face without surface"))?;
            // skip faces not parallel to viewing direction
            if !surface.is_parallel_to_vector(k, z_vector)? {
                continue;
            }
            // This face is parallel to the view vector.
            let fu = crate::topology::face::p2::upward_faceuse(&self.scene, f)?
                .ok_or(undefined("face without face use"))?;
            let loopuses = edgeuse::p1::faceuse_loopuses(&self.scene, fu, false, None)?;
            for (jj, lu) in loopuses.into_iter().enumerate() {
                let eus = crate::topology::loopuse::edgeuses(&self.scene, lu, None, None)?;
                for eu in eus {
                    let e = edgeuse::p1::edge(&self.scene, eu)?
                        .ok_or(undefined("edge use without edge"))?;
                    if jj > 0 {
                        // Inner loops are not visible:
                        marked.insert(e);
                    } else if let Some(curve) = edge::curve(&self.scene, e)? {
                        let tol = self.scene.tolerance() / 100.0;
                        if curve.is_line(k, 10, tol)?.is_some() {
                            let t = edge::interval(&self.scene, e)?.evaluate(0.5);
                            let (bin, _, _) = evaluate_binormal(k, &mut self.scene, eu, t)?;
                            if bin.z > -EFF_ZERO {
                                // Binormal is toward eye or perpendicular to the eye
                                marked.insert(e);
                            }
                        }
                    }
                }
            }
        }

        // For each invisible edge: copy it, trim the copy to Edge interval, and add it.
        let edges2 = brep_edges(&self.scene)?;
        let _ = edges;
        for &e in &edges2 {
            if marked.contains(&e) {
                let piece = self.edge_piece(k, e, None)?;
                self.invisible_curves.push(piece);
            }
        }

        // Now compute visibility for every edge that has not been marked as invisible.
        for &e in &edges2 {
            if self.for_silhouettes && !self.sil_edges.contains(&e) {
                continue;
            }
            if !marked.contains(&e) {
                self.compute_edge_visibility(k, e, None, false, &mut marked)?;
            }
        }
        Ok(())
    }

    /// Computes the silhouette curves of every non-planar scene surface, merges them
    /// into the scene as edges, and lists the silhouette and back-facing scene edges
    /// (`ComputeSilhouettes`).
    ///
    /// # Errors
    ///
    /// Those of the scene B-rep queries; [`SolidError::Unported`] from the silhouette
    /// curve walk.
    fn compute_silhouettes(&mut self, k: &mut Kernel) -> Result<()> {
        // Get SceneBrep Surfaces
        let surfaces = brep_surfaces(&self.scene)?;
        for f in surfaces {
            let face = self.scene.face(f)?;
            let surface = face
                .surface
                .as_ref()
                .ok_or(undefined("face without surface"))?;
            if b_spline_part(surface).is_none() {
                return Err(Failure::new(
                    OP,
                    BlendFailure::SurfaceWithoutBSplineForm {
                        face: f,
                        kind: surface.type_string(),
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error());
            }
            // skip Planes - they don't have silhouettes.
            if matches!(surface.kind(), SurfaceKind::Plane(_)) {
                continue;
            }
            // pick tol to limit segment sizes in DoTrace
            let sil_tol = self.approx_tol_3d.min(self.ray_offset_tolerance / 100.0);
            let uv_domain = face.uv_domain;
            // CreateSilhouetteCurves' smsurf_GetSurfaceCache(this): the face-owned
            // surface's trimmed cache, built through its scene face (a failed cache is a
            // failed call, whose status is ignored)
            let surface = surface.clone_for_evaluation()?;
            let Some(mut cache) = silhouette_cache(k, &mut self.scene, f, &surface)? else {
                continue;
            };
            let Some((curves, uv_curves)) = ignored(surface.create_silhouette_curves_with_cache(
                k,
                &mut cache,
                &uv_domain,
                self.view_vector,
                false,
                Some(sil_tol),
                Some(self.ang_tol_rad),
            ))?
            else {
                continue;
            };
            // Turn the curves into Edges in this surface's face.
            let Some(edges) = ignored(merge_curves_on_surface(
                k,
                &mut self.scene,
                f,
                self.approx_tol_3d,
                &curves,
                &uv_curves,
            ))?
            else {
                continue;
            };
            for e in edges {
                let faces = edge::faces(&self.scene, e, None)?;
                // skip edges that don't split faces
                let split = faces.len() == 2
                    && match (faces.first(), faces.get(1)) {
                        (Some(&a), Some(&b)) => same_surface(&self.scene, a, b)?,
                        _ => false,
                    };
                if !split {
                    continue;
                }
                let v1 = edge::vertex(&self.scene, e)?.ok_or(undefined("edge without vertex"))?;
                let v2 = edge::other_vertex(&self.scene, e, Some(v1))?
                    .ok_or(undefined("edge without vertex"))?;
                let p1 = self.scene.vertex(v1)?.point;
                let p2 = self.scene.vertex(v2)?.point;
                let e_box = self.edge_box(k, e)?;
                self.insert_silhouette_edge(e);
                ignore_status(self.sil_edge_tree.add_to_spatial_tree(
                    &e_box,
                    Some(e),
                    NodeGeomType::Default,
                ))?;
                self.sil_vertices.insert(v1);
                self.sil_vertices.insert(v2);
                ignore_status(self.sil_vertex_tree.add_to_spatial_tree(
                    &Extent3d::from_points(p1, p1),
                    Some(v1),
                    NodeGeomType::Default,
                ))?;
                ignore_status(self.sil_vertex_tree.add_to_spatial_tree(
                    &Extent3d::from_points(p2, p2),
                    Some(v2),
                    NodeGeomType::Default,
                ))?;
            }
        }

        // classify every edge in the scene (adding silhouettes may have split edges)
        let edges = brep_edges(&self.scene)?;
        for e in edges {
            if self.is_silhouette_edge(k, e)? {
                self.add_silhouette_edge(k, e)?;
            } else if self.is_back_facing_edge(k, e)? {
                self.back_facing_edges.insert(e);
            }
        }
        Ok(())
    }
}
