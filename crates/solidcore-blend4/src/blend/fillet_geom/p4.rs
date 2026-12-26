// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_geom::p4::*;
pub(crate) use ::solidcore_blend2::blend::fillet_geom::p4::*;
pub(crate) use ::solidcore_blend3::blend::fillet_geom::p4::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_solver::p1::{FilletSolver, FilletSurfaceGeneratorType};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::zone_tol3d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::plane::Plane;
use crate::surface::surface::p1::map_to_2d_dir;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p7::{
    make_face_with_curves, make_face_with_curves_transfer, FaceCurvesInput, NewFace,
};
use crate::topology::edge;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::trimming_tools::{trim_surface_with_model_space_curves, TrimInput};
use crate::topology::vertex;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

use super::p1::{
    cleanup_noise, join_verts_by_capping, CornerLookup, CurveObjectHandle, FilStatus, FilletBrep,
    FilletCornerType, FilletEdgeType, FilletGeomId, FilletGeomType, FilletSolverId,
};
use super::p6::join_two_fillet_verts_by_curves_resolved;

/// Retained objects and scoped edits used by `InsertIntersectionTopology`.
/// Surface bindings must identify the original object; resolving a replacement
/// surface as though it were that object is an error.
pub trait IntersectionTopologyContext {
    /// The actual face marker owned for one native scope.
    type FaceMarker;
    /// Authority for the original fillet surface, not a copied surface.
    type SurfaceBinding;

    /// The caller's kernel.
    fn kernel(&self) -> &Kernel;
    /// Resolve the executive's intersector at the native getter position.
    /// # Errors
    /// Missing live intersector context.
    fn begin_intersection(&mut self, solver: &FilletSolver) -> Result<()>;
    /// Capture the original surface at the native getter position.
    /// # Errors
    /// Unresolvable geometry or surface authority.
    fn surface_binding(
        &mut self,
        pseudo: &FilletBrep,
        geometry: FilletGeomId,
    ) -> Result<Option<Self::SurfaceBinding>>;
    /// Read the current users of the executive's actual edge attribute.
    /// # Errors
    /// Missing attribute or unresolvable users.
    fn attribute_edges(&self) -> Result<Vec<EdgeId>>;
    /// Whether `edge` is a live user of the executive's edge attribute.
    /// # Errors
    /// Missing attribute or unresolvable users.
    fn has_attribute_edge(&self, edge: EdgeId) -> Result<bool> {
        Ok(self.attribute_edges()?.contains(&edge))
    }
    /// Attach the marker, run the body, and clean up on every return. Rail scopes
    /// also restore the previous editing flag after the body.
    /// # Errors
    /// Marker setup or the body fails.
    fn with_face_scope<T>(
        &mut self,
        target: &mut Brep,
        face: FaceId,
        role: IntersectionFaceRole,
        body: impl FnOnce(&mut Self, &mut Brep, &Self::FaceMarker) -> Result<T>,
    ) -> Result<T>;
    /// Run `body` on the B-rep of the original face of solver `solver`'s rail side
    /// `side` (`pBaseFace->GetBrep()`): `target`, unless the context holds another
    /// base B-rep for that rail (a surface/surface fillet's second surface).
    /// # Errors
    /// Those of `body`, or a base B-rep the context cannot lend.
    fn with_rail_base<T>(
        &mut self,
        target: &mut Brep,
        solver: FilletSolverId,
        side: usize,
        body: impl FnOnce(&mut Self, &mut Brep) -> Result<T>,
    ) -> Result<T> {
        let _ = (solver, side);
        body(self, target)
    }
    /// Read the current tolerance through a short borrow of the managed edge.
    /// # Errors
    /// The managed edge is no longer live or belongs to another body.
    fn managed_edge_tolerance(&self, edge: EdgeId) -> Result<f64>;
    /// Merge the actual curve into its target face and associated managed edge.
    /// # Errors
    /// The native merge fails or lacks a required capability. Deleted edges are
    /// appended even on ordinary failure; the existing list is never cleared.
    #[allow(clippy::too_many_arguments)]
    fn merge_curve(
        &mut self,
        pseudo: &mut FilletBrep,
        target: &mut Brep,
        face: FaceId,
        tolerance: f64,
        pseudo_edge: EdgeId,
        managed_edge: EdgeId,
        deleted_edges: &mut Vec<EdgeId>,
    ) -> Result<()>;
    /// Process users of the still-live marker after a merge.
    /// # Errors
    /// Topology bookkeeping fails.
    fn update_topology(
        &mut self,
        pseudo: &mut FilletBrep,
        target: &mut Brep,
        marker: &Self::FaceMarker,
        face: FaceId,
    ) -> Result<()>;
    /// Register the native empty intersection against the original surface.
    /// # Errors
    /// Registration fails, or the original surface is no longer resolvable.
    fn register_intersection(
        &mut self,
        pseudo: &FilletBrep,
        target: &mut Brep,
        face: FaceId,
        surface: &Option<Self::SurfaceBinding>,
    ) -> Result<()>;
    /// Record the ordinary rail-merge failure at its native position.
    /// # Errors
    /// Error recording fails or lacks actual context.
    #[allow(clippy::too_many_arguments)]
    fn record_bad_merge(
        &mut self,
        pseudo: &FilletBrep,
        geometry: FilletGeomId,
        filleted_edge: Option<EdgeId>,
        target: &Brep,
        face: FaceId,
        rail: EdgeId,
        surface: &Option<Self::SurfaceBinding>,
    ) -> Result<()>;
}

/// Methods of [`FilletBrep`] that need more than its own crate has.
pub trait FilletBrepInBlend4Part2: Sized {
    #[allow(clippy::too_many_lines)]
    fn insert_intersection_topology_with_context(
        &mut self,
        g: FilletGeomId,
        solver: &FilletSolver,
        target: &mut Brep,
        context: &mut impl IntersectionTopologyContext,
    ) -> Result<()>;
}

impl FilletBrepInBlend4Part2 for FilletBrep {
    /// `SmFilletGeom::InsertIntersectionTopology`: merges each rail and each side curve
    /// of geometry `g` into its original face of the target B-rep through the fillet
    /// executive's topology intersector (`context`, the live executive's merge state),
    /// and registers the (empty) intersections of the fillet surface with those faces
    /// and with the faces around the filleted edge's uncapped vertices.
    ///
    /// `solver` is the geometry's actual retained solver; the context preserves
    /// surface identity and scoped marker lifetimes.
    ///
    /// # Errors
    /// Native insertion failures and missing live capabilities, with preceding
    /// topology and marker/error mutations retained.
    #[allow(clippy::too_many_lines)] // native ordered insertion routine
    fn insert_intersection_topology_with_context(
        &mut self,
        g: FilletGeomId,
        solver: &FilletSolver,
        target: &mut Brep,
        context: &mut impl IntersectionTopologyContext,
    ) -> Result<()> {
        let Some(solver_id) = self.geom(g)?.fillet_solver() else {
            return Err(no_solver(OP_INSERT, g));
        };
        if solver.executive.is_none() {
            return Err(set_up(OP_INSERT, FilletSetUp::SolverExecutive, None));
        }
        context.begin_intersection(solver)?;
        let fillet_surface = context.surface_binding(self, g)?;
        let mut deleted_edges = Vec::new();

        for ii in 0..2 {
            let geom = self.geom(g)?;
            let mut rails = vec![geom.rail(ii).ok_or_else(|| no_rail(OP_INSERT, g, ii))?];
            rails.extend_from_slice(if ii == 0 {
                &geom.other_rails1
            } else {
                &geom.other_rails2
            });
            for rail in rails {
                let face = self.fillet_edge(rail)?.original_face();
                let managed_edge = self.fillet_edge(rail)?.fillet_brep_edge();
                let curve = self
                    .brep()
                    .edge(rail)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| edge_without_curve(OP_INSERT, rail))?;
                // Native evaluates degeneracy before the nullable face/edge checks.
                if curve.is_degenerate(context.kernel(), EFF_ZERO, None)? {
                    continue;
                }
                let (Some(face), Some(managed_edge)) = (face, managed_edge) else {
                    continue;
                };
                if !context.has_attribute_edge(managed_edge)? {
                    continue;
                }
                context.with_rail_base(target, solver_id, ii, |context, target| {
                    context.with_face_scope(
                        target,
                        face,
                        IntersectionFaceRole::Rail,
                        |context, target, marker| {
                            let tolerance = context.managed_edge_tolerance(managed_edge)?;
                            let merged = context.merge_curve(
                                self,
                                target,
                                face,
                                tolerance,
                                rail,
                                managed_edge,
                                &mut deleted_edges,
                            );
                            self.fillet_edge_mut(rail)?
                                .clear_fillet_brep_edges(&deleted_edges);
                            context.update_topology(self, target, marker, face)?;
                            if let Err(error) = merged {
                                if error.is_unported_or_cancelled() {
                                    return Err(error);
                                }
                                if let Some(edgeuse) = solver.edgeuse(0)? {
                                    context.record_bad_merge(
                                        self,
                                        g,
                                        eu1::edge(target, edgeuse)?,
                                        target,
                                        face,
                                        rail,
                                        &fillet_surface,
                                    )?;
                                }
                                return Err(error);
                            }
                            context.register_intersection(self, target, face, &fillet_surface)
                        },
                    )
                })?;
            }
        }
        let side_eus = self.geom(g)?.side_eus.clone();
        for side_eu in side_eus {
            let edge = eu1::edge(self.brep(), side_eu)?.ok_or_else(|| {
                Failure::new(OP_INSERT, BlendFailure::EdgeUseWithoutEdge)
                    .at(EntityRef::Edgeuse(side_eu))
                    .into_error()
            })?;
            let face = self.fillet_edge(edge)?.original_face();
            let managed_edge = self.fillet_edge(edge)?.fillet_brep_edge();
            let Some(face) = face else {
                continue;
            };
            let Some(managed_edge) = managed_edge else {
                continue;
            };
            if !context.has_attribute_edge(managed_edge)? {
                continue;
            }
            context.with_face_scope(
                target,
                face,
                IntersectionFaceRole::Side,
                |context, target, marker| {
                    let tolerance = context.managed_edge_tolerance(managed_edge)?;
                    context.merge_curve(
                        self,
                        target,
                        face,
                        tolerance,
                        edge,
                        managed_edge,
                        &mut deleted_edges,
                    )?;
                    self.fillet_edge_mut(edge)?
                        .clear_fillet_brep_edges(&deleted_edges);
                    context.update_topology(self, target, marker, face)?;
                    context.register_intersection(self, target, face, &fillet_surface)
                },
            )?;
        }
        let mut vertex = None;
        for ii in 0..2 {
            let previous = vertex;
            vertex = solver.vertex(target, ii)?;
            if vertex == previous {
                continue;
            }
            if let Some(vertex) = vertex {
                if !self.geom(g)?.capped.get(ii).copied().unwrap_or(false) {
                    for face in vertex::faces(target, vertex)? {
                        context.register_intersection(self, target, face, &fillet_surface)?;
                    }
                }
            }
        }
        Ok(())
    }
}
