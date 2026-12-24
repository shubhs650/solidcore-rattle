// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry::intersect::point_class::*;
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
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::{global_point_solve_starts, NoObject};
use crate::surface::surface::{Surface, TrimCacheSlot};
use crate::surface::volume::Volume;
use crate::topology::{
    edge, edgeuse, face, loopuse, vertex, vertexuse, Brep, BrepId, EdgeId, FaceId,
};

/// Mutable topology and handle mapping for [`PointClassification::merge_into_brep`].
/// The target belongs to `brep`; `handle` maps its arena ids back into the caller's
/// classification handle space, including newly allocated vertices and edges.
/// This avoids a global resolver or a second topology implementation.
pub struct BrepMerge<'a, 'env, O> {
    /// Arena graph containing the classified object.
    pub brep: &'a mut Brep,
    /// Resolved target in that graph (region, face, edge or vertex).
    pub target: EntityRef,
    /// Classification handle corresponding to a topology id in this B-rep.
    pub handle: &'a dyn Fn(EntityRef) -> O,
    /// Notification storage/identities shared with the caller's other mutations.
    pub notifications: &'a mut edge::NotifyEnv<'env>,
    /// Identity of each edge's curve from its id and actual native type code, including a new split edge.
    pub curve_ref: &'a dyn Fn(EdgeId, i64) -> ObjectRef,
}

/// Actual merge context with checked identity access to newly constructed curves.
pub struct BrepMergeWithIdentity<'a, 'env, O> {
    /// Actual arena containing the classified object.
    pub brep: &'a mut Brep,
    /// Target in that arena.
    pub target: EntityRef,
    /// Caller handle for each arena entity.
    pub handle: &'a dyn Fn(EntityRef) -> O,
    /// Retained records, attributes and notification context.
    pub notifications: &'a mut edge::NotifyEnv<'env>,
    /// Legacy or actual-curve identity authority at construction.
    pub curve_identity: crate::topology::brep::p9::CurveIdentity<'a>,
}
impl<'a, 'env, O> From<BrepMerge<'a, 'env, O>> for BrepMergeWithIdentity<'a, 'env, O> {
    fn from(context: BrepMerge<'a, 'env, O>) -> Self {
        Self {
            brep: context.brep,
            target: context.target,
            handle: context.handle,
            notifications: context.notifications,
            curve_identity: crate::topology::brep::p9::CurveIdentity::Legacy(context.curve_ref),
        }
    }
}

/// The arena [`PointClassification::combine_in_brep`] writes a propagated surf/surf/surf
/// point to.
pub struct CombineBrep<'a, 'env, O> {
    /// Kernel reference for geometric checks and curve evaluations.
    pub k: &'a Kernel,
    /// Arena graph containing the classified object.
    pub brep: &'a mut Brep,
    /// Resolved target in that graph (a vertex for an `SM_PC_VERTEX` classification).
    pub target: EntityRef,
    /// Classification handle corresponding to a topology id in this B-rep.
    pub handle: &'a dyn Fn(EntityRef) -> O,
    /// Notification storage/identities shared with the caller's other mutations.
    pub notifications: &'a mut edge::NotifyEnv<'env>,
}

const OP_COMPUTE: &str = "intersect::point_class::PointClassification::compute_point_parameters";
const OP_COMBINE: &str = "intersect::point_class::PointClassification::combine";
const OP_LOAD: &str = "intersect::point_class::PointClassification::load_from_intersection";

/// Methods of [`PointClassification`] that need more than its own crate has.
pub trait PointClassificationInBrep<O: ClassObject>: Sized {
    fn brep(
        &self,
        geometry: &impl ClassGeometry<O>,
        skip: Option<BrepId>,
    ) -> Result<Option<BrepId>>;
    fn combine_in_brep(
        &mut self,
        other: &Self,
        context: CombineBrep<'_, '_, O>,
    ) -> Result<Precedence>;
    fn compute_point_parameters(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        point: Point3,
    ) -> Result<()>;
    fn compute_point_parameters_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        point: Point3,
    ) -> Result<()>;
    fn compute_point_parameters_in(
        &mut self,
        k: &Kernel,
        access: &mut impl SurfaceDrop<O>,
        point: Point3,
    ) -> Result<()>;
    fn merge_into_brep(
        &mut self,
        k: &mut Kernel,
        src_point: Point3,
        context: BrepMerge<'_, '_, O>,
    ) -> Result<MergeOutputs<O>>;
    fn merge_into_brep_with_curve_identity(
        &mut self,
        k: &mut Kernel,
        src_point: Point3,
        context: BrepMergeWithIdentity<'_, '_, O>,
    ) -> Result<MergeOutputs<O>>;
    fn load_from_intersection(
        &mut self,
        src_zone_tol_3d: f64,
        object: O,
        end: &SolutionEnd,
        offset: usize,
        pre_snap_param: f64,
    ) -> Result<()>;
}

impl<O: ClassObject> PointClassificationInBrep<O> for PointClassification<O> {
    /// The B-rep of the classification object, unless it is `skip` (`GetBrep`):
    /// `None` for geometry that no edge or face owns and for points, volumes and
    /// unclassified points.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for topology objects and owned geometry (the
    /// topology units); [`SolidError::InvalidInput`] when `geometry` cannot resolve a
    /// curve or surface handle.
    fn brep(
        &self,
        geometry: &impl ClassGeometry<O>,
        skip: Option<BrepId>,
    ) -> Result<Option<BrepId>> {
        let brep: Option<BrepId> = match self.point_class {
            PointClassType::Vertex => {
                let o = self.object.ok_or_else(|| no_object(OP_GEOMETRY))?;
                match topology_of(geometry, o, "SmVertex::GetBrep", "topology.vertex")? {
                    (b, EntityRef::Vertex(v)) => brep_id_of(geometry, vertex::brep(b, v)?)?,
                    _ => return Err(wrong_entity(OP_GEOMETRY)),
                }
            }
            PointClassType::Edge => {
                let o = self.object.ok_or_else(|| no_object(OP_GEOMETRY))?;
                match topology_of(geometry, o, "SmEdge::GetBrep", "topology.edge")? {
                    (b, EntityRef::Edge(e)) => brep_id_of(geometry, edgeuse::p1::edge_brep(b, e)?)?,
                    _ => return Err(wrong_entity(OP_GEOMETRY)),
                }
            }
            PointClassType::Face => {
                let o = self.object.ok_or_else(|| no_object(OP_GEOMETRY))?;
                match topology_of(geometry, o, "SmFace::GetBrep", "topology.face_p4")? {
                    (b, EntityRef::Face(f)) => brep_id_of(geometry, face::p4::brep(b, f)?)?,
                    _ => return Err(wrong_entity(OP_GEOMETRY)),
                }
            }
            PointClassType::Edgeuse => {
                let o = self.object.ok_or_else(|| no_object(OP_GEOMETRY))?;
                match topology_of(geometry, o, "SmEdgeuse::GetBrep", "topology.edgeuse_p1")? {
                    (b, EntityRef::Edgeuse(eu)) => brep_id_of(geometry, edgeuse::p1::brep(b, eu)?)?,
                    _ => return Err(wrong_entity(OP_GEOMETRY)),
                }
            }
            PointClassType::Curve => {
                let curve = self.curve_of(geometry, OP_GEOMETRY)?;
                // SmCurve::GetEdge, then SmEdge::GetBrep
                match curve.edge(|r| geometry.owner_of(r))? {
                    None => None,
                    Some(edge_ref) => match geometry.owner_entity(edge_ref) {
                        Some((b, EntityRef::Edge(e))) => {
                            brep_id_of(geometry, edgeuse::p1::edge_brep(b, e)?)?
                        }
                        Some(_) => return Err(wrong_entity(OP_GEOMETRY)),
                        // UNPORTED(topology.edge): SmEdge::GetBrep (of SmCurve::GetEdge; an
                        // adapter that cannot resolve the owning edge)
                        // Proof (unreachable): fires only for an adapter whose owner_entity
                        // fails on this owner; the library adapters resolve it; 0 hits in
                        // the green difftest sweep.
                        None => {
                            return Err(SolidError::unported("SmEdge::GetBrep", "topology.edge"))
                        }
                    },
                }
            }
            PointClassType::Surface => {
                let surface = self.surface_of(geometry, OP_GEOMETRY)?;
                // SmSurface::GetFace, then SmFace::GetBrep
                match surface.face()? {
                    None => None,
                    Some(face_ref) => match geometry.owner_entity(face_ref) {
                        Some((b, EntityRef::Face(f))) => {
                            brep_id_of(geometry, face::p4::brep(b, f)?)?
                        }
                        Some(_) => return Err(wrong_entity(OP_GEOMETRY)),
                        // UNPORTED(topology.face_p4): SmFace::GetBrep (of SmSurface::GetFace;
                        // an adapter that cannot resolve the owning face)
                        // Proof (unreachable): fires only for an adapter whose owner_entity
                        // fails on this owner; the library adapters resolve it; 0 hits in
                        // the green difftest sweep.
                        None => {
                            return Err(SolidError::unported("SmFace::GetBrep", "topology.face_p4"))
                        }
                    },
                }
            }
            PointClassType::Volume
            | PointClassType::Point
            | PointClassType::Nothing
            | PointClassType::Unknown
            | PointClassType::Region => None,
        };

        // skip specified breps
        Ok(match (skip, brep) {
            (Some(s), Some(b)) if s == b => None,
            _ => brep,
        })
    }

    /// `Combine(other)` with the arena `self`'s topology handle names: a surf/surf/surf
    /// point propagated to a vertex classification is written to that vertex
    /// (`SmVertex::SetPoint`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::combine`]; [`SolidError::InvalidInput`] when `target` is not a
    /// vertex; those of `SmVertex::SetPoint`.
    fn combine_in_brep(
        &mut self,
        other: &Self,
        context: CombineBrep<'_, '_, O>,
    ) -> Result<Precedence> {
        let CombineBrep {
            k,
            brep,
            target,
            handle,
            notifications,
        } = context;
        let mut moved_vertex = None;
        let precedence = self.combine_with(
            other,
            Some(&mut |object: Option<O>, point: Point3| {
                if object.is_some_and(|object| handle(target) != object) {
                    return Err(SolidError::invalid_input(
                        OP_COMBINE,
                        "target does not resolve classification object",
                    ));
                }
                let EntityRef::Vertex(v) = target else {
                    return Err(SolidError::invalid_input(
                        OP_COMBINE,
                        "combine target is not a vertex",
                    ));
                };
                let key_of = notifications.key_of;
                let this = key_of(EntityRef::Vertex(v));
                vertex::set_point(
                    brep,
                    v,
                    point,
                    notifications.records,
                    notifications.attributes,
                    notifications.context.as_deref_mut(),
                    this,
                    &|vu| key_of(EntityRef::Vertexuse(vu)),
                )?;
                moved_vertex = Some(v);
                Ok(())
            }),
        )?;
        if let Some(v) = moved_vertex {
            vertex::carry_far_edge_ends(k, brep, v, notifications)?;
            vertex::cover_merged_ends(k, brep, v)?;
        }
        Ok(precedence)
    }

    /// Projects `point` onto the classification object and stores the gap and the
    /// object's parameters there (`ComputePointParameters`): a curve, edge or edgeuse
    /// gets its `t` (the closest point, `SM_SO_MINIMIZE`; a hundred times the
    /// intersection tolerance is only `DropPoint`'s end-snapping distance), a surface or
    /// face its `uv`, a volume its `uvw`; points and vertices only get their gap and
    /// parameters zeroed.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the point does not drop onto the curve or has no single drop
    /// point on the surface (also at a hundred times the source zone tolerance) or
    /// volume; the errors of [`Curve::drop_point`] and [`Volume::global_point_solve`];
    /// [`SolidError::Unported`] for surfaces (their point solve, unit
    /// `surface.surface_p4`) and topology objects.
    fn compute_point_parameters(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        point: Point3,
    ) -> Result<()> {
        self.compute_point_parameters_in(k, &mut ReadOnlyDrop(geometry), point)
    }

    /// [`PointClassification::compute_point_parameters`] over topology it may change:
    /// the point solve of a face's surface makes the face's trimmed surface cache that
    /// its fast-drop trim test reads (`smsurf_GetSurfaceCache`, which may create the
    /// face's UV trim curves) and classifies on the B-rep that
    /// [`ClassGeometryMut::topology_entity_mut`] resolves the face to, as upstream. A
    /// face the adapter cannot resolve mutably is solved as by
    /// [`PointClassification::compute_point_parameters`].
    ///
    /// # Errors
    ///
    /// Those of [`PointClassification::compute_point_parameters`].
    fn compute_point_parameters_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        point: Point3,
    ) -> Result<()> {
        self.compute_point_parameters_in(k, &mut MutableDrop(geometry), point)
    }

    fn compute_point_parameters_in(
        &mut self,
        k: &Kernel,
        access: &mut impl SurfaceDrop<O>,
        point: Point3,
    ) -> Result<()> {
        let geometry = access.geometry();
        // init side effect values
        self.gap_3d = 0.0;
        self.t_param = 0.0;
        self.uv_param = Point2::new(0.0, 0.0);
        self.uvw_param = Point3::new(0.0, 0.0, 0.0);

        // locals
        let xsect_tol_3d = xsect_tol_3d_from_zones(
            k,
            object_zone_tol_3d(k, geometry, self.object)?,
            self.src_zone_tol_3d,
        );
        let xsect_tol_3d_100 = xsect_tol3d(k, xsect_tol_3d * 100.0);

        // branch on m_ePointClass to get geometry object and domain for upcoming point
        // drop
        let mut obj_curve: Option<(&Curve, Extent1d)> = None;
        // (the surface or face is named by its handle: its point solve may reach the
        // face's B-rep mutably)
        let mut obj_surface: Option<(DropTarget<O>, Extent2d)> = None;
        let mut obj_volume: Option<&Volume> = None;
        match self.point_class {
            PointClassType::Curve => {
                let c = self.curve_of(geometry, OP_COMPUTE)?;
                obj_curve = Some((c, c.natural_interval()));
            }
            PointClassType::Surface => {
                let s = self.surface_of(geometry, OP_COMPUTE)?;
                let o = self.object.ok_or_else(|| no_object(OP_COMPUTE))?;
                obj_surface = Some((DropTarget::Surface(o), s.natural_uv_domain_with_nurb(k)?));
            }
            PointClassType::Volume => {
                obj_volume = Some(
                    self.object
                        .and_then(|o| geometry.volume(o))
                        .ok_or_else(|| unresolved(OP_COMPUTE))?,
                );
            }
            PointClassType::Edgeuse | PointClassType::Edge => {
                let o = self.object.ok_or_else(|| no_object(OP_COMPUTE))?;
                let (b, e) = topology_edge(geometry, o, OP_COMPUTE)?;
                // a NULL curve is dereferenced by DropPoint upstream
                let c = edge::curve(b, e)?.ok_or_else(|| no_curve(OP_COMPUTE))?;
                obj_curve = Some((c, edge::interval(b, e)?));
            }
            PointClassType::Face => {
                let o = self.object.ok_or_else(|| no_object(OP_COMPUTE))?;
                let (b, f) = topology_face(geometry, o, OP_COMPUTE)?;
                // a NULL surface is dereferenced by the point solve upstream
                face::p2::surface(b, f)?.ok_or_else(|| no_surface(OP_COMPUTE))?;
                obj_surface = Some((DropTarget::Face(o), face::p2::uv_domain(b, f)?));
            }
            PointClassType::Point
            | PointClassType::Vertex
            | PointClassType::Unknown
            | PointClassType::Region
            | PointClassType::Nothing => {}
        }

        // when point classifies to an edge or curve branch
        if let Some((curve, ivl)) = obj_curve {
            // project point to edge->Curve to get dGap3d, dParam, and dDist
            let dropped = curve.drop_point(
                k,
                &ivl,
                point,
                None,
                xsect_tol_3d_100,
                None,
                SolverOperation::Minimize,
            )?;

            // If we fail then for now we'll error out (an empty search, rule 7)
            if !dropped.success {
                return Err(SolidError::intersect(OP_COMPUTE, IntersectFailure::NoFoot));
            }

            // save param and deviation
            self.gap_3d = dropped.distance;
            self.t_param = dropped.parameter;
            self.param_set = true;
        }
        // when point classifies to a face or surface branch
        else if let Some((target, uv_domain)) = obj_surface {
            // find point/face->surface intersection point to face->Tolerance
            let mut solutions =
                access.global_point_solve(k, target, &uv_domain, point, self.src_zone_tol_3d)?;
            // not upstream (WR-537): solutions that are one point are one
            one_point(
                k,
                access.geometry(),
                target,
                &mut solutions,
                self.src_zone_tol_3d,
            )?;

            // when a distinct solution was not found
            if solutions.len() != 1 {
                // find point/face->surface intersection point to 100 * face->Tolerance
                solutions = access.global_point_solve(
                    k,
                    target,
                    &uv_domain,
                    point,
                    zone_tol3d(k, self.src_zone_tol_3d * 100.0),
                )?;
                one_point(
                    k,
                    access.geometry(),
                    target,
                    &mut solutions,
                    self.src_zone_tol_3d,
                )?;

                // still no solutions - return an error (none or several: rule 7)
                if solutions.len() != 1 {
                    return Err(SolidError::intersect(
                        OP_COMPUTE,
                        IntersectFailure::NotOneFoot {
                            found: solutions.len(),
                        },
                    ));
                }
            }

            // save param and deviation
            let first = solutions.first().ok_or_else(|| unresolved(OP_COMPUTE))?;
            self.gap_3d = first.solution_value;
            self.uv_param = Point2::new(first.param(0)?, first.param(1)?);
            self.param_set = true;
        }
        // when point classifies to a volume branch
        else if let Some(volume) = obj_volume {
            let param_domain = volume.natural_param_domain()?;
            let Some(solution) = volume_global_point_solve(k, volume, point, &param_domain)? else {
                // the volume's point solve found no answer (rule 7)
                return Err(SolidError::intersect(OP_COMPUTE, IntersectFailure::NoFoot));
            };

            // save param and deviation
            self.gap_3d = solution.solution_value;
            self.uvw_param =
                Point3::new(solution.param(0)?, solution.param(1)?, solution.param(2)?);
            self.param_set = true;
        }

        Ok(())
    }

    /// `MergeIntoObject` with an explicit mutable B-rep and handle mapping.
    ///
    /// A refused edge split with a nearby endpoint changes only the classification
    /// and returns immediately, before SSS relocation and tolerance adjustment.
    /// This matches the native status/output lifecycle.
    ///
    /// # Errors
    /// Mismatched target/handle, missing target records, native operation errors,
    /// notification failures and owned dependency deferrals.
    fn merge_into_brep(
        &mut self,
        k: &mut Kernel,
        src_point: Point3,
        context: BrepMerge<'_, '_, O>,
    ) -> Result<MergeOutputs<O>> {
        self.merge_into_brep_with_curve_identity(k, src_point, context.into())
    }

    /// The same merge with checked identity issuance for actual copied curves.
    /// # Errors
    /// Original merge errors and identity failures, retaining prior edits.
    fn merge_into_brep_with_curve_identity(
        &mut self,
        k: &mut Kernel,
        src_point: Point3,
        context: BrepMergeWithIdentity<'_, '_, O>,
    ) -> Result<MergeOutputs<O>> {
        use crate::error::EntityRef;
        use crate::geom::tol::ScaledZero;
        use crate::topology::{brep::p9, vertex};
        let BrepMergeWithIdentity {
            brep: b,
            target,
            handle,
            notifications: env,
            curve_identity,
        } = context;
        let object = self.object.ok_or_else(|| no_object(OP_MERGE))?;
        // checked in each arm before its edit: the target is the classification's object
        let resolves = |kind: ClassObjectKind| {
            if object.class_kind() != kind || handle(target) != object {
                return Err(SolidError::invalid_input(
                    OP_MERGE,
                    "target does not resolve classification object",
                ));
            }
            Ok(())
        };
        let mut outputs = MergeOutputs {
            new_edges: Vec::new(),
            new_vertices: Vec::new(),
        };
        let vertex_id = match target {
            EntityRef::Region(r) => {
                resolves(ClassObjectKind::Region)?;
                let (_, v) = p9::make_shell_vertex(b, Some(r), src_point, env)?;
                outputs.new_vertices.push(handle(EntityRef::Vertex(v)));
                v
            }
            EntityRef::Face(f) => {
                resolves(ClassObjectKind::Face)?;
                let (_, v) = p9::make_vertex_loop(
                    b,
                    f,
                    src_point,
                    crate::nurbs::b_spline_surface_n_lib::p2::OrientType::Opposite,
                    env,
                )?;
                outputs.new_vertices.push(handle(EntityRef::Vertex(v)));
                v
            }
            EntityRef::Edge(e) => {
                resolves(ClassObjectKind::Edge)?;
                // Not upstream (#2621, WR-751): where the edge passes the point
                let t = split_parameter(k, b, e, self.t_param(), src_point)?;
                let split = p9::make_vertex_split_edge_with_curve_identity(
                    k,
                    b,
                    e,
                    t,
                    env,
                    curve_identity,
                )?;
                // no vertex: editing is off, or the parameter is off the edge (the caller's
                // B-rep and classification, rule 9)
                let v = split.vertex.ok_or_else(|| {
                    SolidError::intersect(OP_MERGE, IntersectFailure::EdgeNotSplit)
                })?;
                if !split.split {
                    // Native assigns these two fields directly; in particular an
                    // unset parameter flag remains unset on this early return.
                    self.point_class = PointClassType::Vertex;
                    self.object = Some(handle(EntityRef::Vertex(v)));
                    return Ok(outputs);
                }
                let edges = split.edges.ok_or_else(|| {
                    SolidError::invalid_input(OP_MERGE, "successful split has no edges")
                })?;
                for edge in edges {
                    outputs.new_edges.push(handle(EntityRef::Edge(edge)));
                }
                outputs.new_vertices.push(handle(EntityRef::Vertex(v)));
                v
            }
            EntityRef::Vertex(v) => {
                resolves(ClassObjectKind::Vertex)?;
                v
            }
            // a target a vertex cannot be merged into (rule 8)
            _ => {
                return Err(SolidError::intersect(
                    OP_MERGE,
                    IntersectFailure::UnsupportedObjectKind,
                ))
            }
        };
        let initial_point = b.vertex(vertex_id)?.point;
        let on_pole = !vertex::poles_at(k, b, vertex_id, initial_point)?.is_empty();
        self.set_class_object(
            PointClassType::Vertex,
            Some(handle(EntityRef::Vertex(vertex_id))),
        );
        let set_point = |b: &mut Brep, env: &mut edge::NotifyEnv<'_>, point| {
            let this = (env.key_of)(EntityRef::Vertex(vertex_id));
            vertex::set_point(
                b,
                vertex_id,
                point,
                env.records,
                env.attributes,
                env.context.as_deref_mut(),
                this,
                &|vu| (env.key_of)(EntityRef::Vertexuse(vu)),
            )
        };
        if self.sss_point_flag && !on_pole {
            set_point(b, env, self.sss_point)?;
        }
        let point = b.vertex(vertex_id)?.point;
        let v_tol = vertex::tolerance(b, vertex_id)?;
        let merged = if on_pole {
            // Not upstream (#29959): keep a pole vertex on its surface pole instead of
            // shifting it to the neighbourhood midpoint (which exposes an unedged seam
            // stub and fails `SmFace::Test #31`), growing its tolerance to cover the
            // merged neighbourhood around the pole.
            let gap = point.distance(src_point);
            let mut cover = max2(v_tol, self.src_zone_tol_3d() + gap);
            if self.sss_point_flag {
                cover = max2(cover, point.distance(self.sss_point));
            }
            MergedVertex {
                position: point,
                zone_tol_3d: cover,
                exact: gap < point.scaled_zero(),
            }
        } else if self.src_on_seam && !matches!(target, EntityRef::Vertex(_)) {
            // Not upstream: the source point is the vertex definition's position, which its
            // resolution put on a seam edge of the other object (`onto_seam`). A vertex this
            // merge made (an edge's split point) stays there and its tolerance grows to
            // cover the neighbourhood of the split point. The neighbourhood midpoint would
            // leave the seam by half the gap's part across it, and the vertex of the result
            // would be a near miss of the seam (`SmFace::Test #36`) once that part reaches
            // 1e-9. A vertex the object already had is merged as upstream merges it: it
            // ends edges at its own point and keeps its place when its tolerance covers the
            // source point.
            let gap = point.distance(src_point);
            MergedVertex {
                position: src_point,
                zone_tol_3d: max2(self.src_zone_tol_3d(), v_tol + gap),
                exact: gap < point.scaled_zero(),
            }
        } else {
            merge_vertex_neighborhood(
                src_point,
                self.src_zone_tol_3d(),
                point,
                v_tol,
                point.scaled_zero(),
            )
        };
        vertex::set_exact(b, vertex_id, merged.exact)?;
        if !on_pole {
            set_point(b, env, merged.position)?;
        }
        vertex::set_tolerance(b, vertex_id, merged.zone_tol_3d, true, true)?;
        // Not upstream (#21340): the merged neighbourhood is a ball of radius
        // `zone_tol_3d` around the merged position, and it holds the edge ends at the old
        // point (a split's ends lie at the split point, which the merge may move within
        // the ball). `AssertValid` takes an edge end within half the vertex tolerance, so a
        // vertex whose ends all lie inside that ball is raised to twice the farthest
        // end's bound ([`vertex::edge_end_reach`]; doubling is exact). This is grow-only
        // and at most doubles the tolerance, and later merges and classifications read the
        // larger radius (a later point within it joins this vertex). Ends outside the ball are
        // not the merge's neighbourhood: the `sss_point` move can carry a vertex off its
        // edges, and those edges' ends are moved to the vertex first (#21511,
        // [`vertex::carry_far_edge_ends`]), so the vertex still bounds them.
        if self.sss_point_flag {
            vertex::carry_far_edge_ends(k, b, vertex_id, env)?;
        }
        vertex::cover_merged_ends(k, b, vertex_id)?;
        Ok(outputs)
    }

    /// Loads the classification from an intersection of something with zone tolerance
    /// `src_zone_tol_3d` and `object` (`LoadFromIntersection`): the class from the
    /// object's kind, the gap from the solution value and the object's parameters from
    /// `end` starting at `offset`. Upstream's default `pre_snap_param` is
    /// `SM_BIG_DOUBLE`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for an object that is not a curve, surface, volume, vertex, edge or
    /// face (the source tolerance is set by then); [`SolidError::InvalidInput`] for a
    /// parameter index past the solution's parameters.
    fn load_from_intersection(
        &mut self,
        src_zone_tol_3d: f64,
        object: O,
        end: &SolutionEnd,
        offset: usize,
        pre_snap_param: f64,
    ) -> Result<()> {
        // tolerance copy
        self.set_src_zone_tol_3d(src_zone_tol_3d);

        match object.class_kind() {
            ClassObjectKind::Curve => {
                self.set_class_object(PointClassType::Curve, Some(object));
                self.set_gap_3d(end.solution_value);
                self.set_t_param(end.param(offset)?, false);
            }
            ClassObjectKind::Surface => {
                self.set_class_object(PointClassType::Surface, Some(object));
                self.set_gap_3d(end.solution_value);
                self.set_uv_param(Point2::new(
                    end.param(offset)?,
                    end.param(param_index(offset, 1)?)?,
                ));
            }
            ClassObjectKind::Volume => {
                self.set_class_object(PointClassType::Volume, Some(object));
                self.set_gap_3d(end.solution_value);
                self.set_uvw_param(Point3::new(
                    end.param(offset)?,
                    end.param(param_index(offset, 1)?)?,
                    end.param(param_index(offset, 2)?)?,
                ));
            }
            ClassObjectKind::Vertex => {
                self.set_class_object(PointClassType::Vertex, Some(object));
                self.set_gap_3d(end.solution_value);
            }
            ClassObjectKind::Edge => {
                self.set_class_object(PointClassType::Edge, Some(object));
                self.set_gap_3d(end.solution_value);
                self.set_t_param(end.param(offset)?, false);
            }
            ClassObjectKind::Face => {
                self.set_class_object(PointClassType::Face, Some(object));
                self.set_gap_3d(end.solution_value);
                self.set_uv_param(Point2::new(
                    end.param(offset)?,
                    end.param(param_index(offset, 1)?)?,
                ));
            }
            ClassObjectKind::Point
            | ClassObjectKind::Loop
            | ClassObjectKind::Region
            | ClassObjectKind::Vertexuse
            | ClassObjectKind::Edgeuse
            | ClassObjectKind::Faceuse
            | ClassObjectKind::Loopuse
            | ClassObjectKind::Other => {
                // a solution on an object the classification does not take (rule 8)
                return Err(SolidError::intersect(
                    OP_LOAD,
                    IntersectFailure::UnsupportedObjectKind,
                ));
            }
        }

        // save the preSnapParam value when Point solution comes from a curve/object
        // solution
        self.set_pre_snap_param(pre_snap_param);

        Ok(())
    }
}

/// Not upstream (#2621, WR-751): where `MergeIntoObject` splits the edge `e` for the
/// classified point `src_point`: the parameter where the edge's curve passes nearest the
/// point, from the classification's own `t` (the parameter upstream splits at), when that
/// is nearer than `t`'s point, inside the edge's interval and within the edge's tolerance
/// of the point (the point is on the edge); else `t`. A point off the edge (an offset's
/// vertex 6.3e-2 from the edge it was classified to, at the edge's end) keeps `t`: moved,
/// the split left a sliver 1.2e-3 long in place of the end vertex.
///
/// Upstream assumes the point is the edge's at `t` (`dParam = GetTParam(); // note:
/// sSrcPoint expected to = Edge->Evaluate(TParam)`, `SmPointClass.cpp:951`). It is not
/// where several surfaces meet at a grazing angle: the point is the vertex definition's,
/// the consensus of every intersection that met there, and `t` that of the one which
/// classified it to this edge, which fixes it along the edge only to the edge's accuracy
/// over the angle's sine. Split at `t`, the edge ends that far from its vertex once the
/// vertex moves to the point (2.9e-5 in #2621, where a groove flank meets a fillet's top
/// circle at 5 degrees, against the edge's 2.7e-6 from the point); split nearest the
/// point, both pieces end within the edge's accuracy of it.
fn split_parameter(k: &Kernel, b: &Brep, e: EdgeId, t: f64, src_point: Point3) -> Result<f64> {
    let Some(curve) = edge::curve(b, e)? else {
        return Ok(t);
    };
    let interval = edge::interval(b, e)?;
    let at_t = curve.evaluate_point(k, t)?.distance(src_point);
    let nearest = curve.drop_point(
        k,
        &interval,
        src_point,
        None,
        0.0,
        Some(t),
        SolverOperation::Minimize,
    )?;
    // the point must lie on the edge (within its tolerance) for the edge to pass it
    let on_edge = nearest.distance <= edge::tolerance(b, e)?;
    Ok(if nearest.success && on_edge && nearest.distance < at_t {
        nearest.parameter
    } else {
        t
    })
}

/// The fast drop's trim test of face `f`'s surface (`pFace->PointClassify(uv, tol,
/// TRUE, FALSE, ..)` in `SmSurface::GlobalPointSolve`) with the face's B-rep at hand:
/// `true` keeps the solution. Whether the test runs at all (the face's surface cache is
/// trimmed, point testing is on, its face was not modified and has loop uses;
/// `GetOwner()` is not cleared) is decided on the first call and kept in `test_on`. The face's trimmed
/// surface cache is made when it has none
/// ([`crate::query::face::p2::face_surface_cache`]).
///
/// # Errors
///
/// Those of the cache lookup and the classification's [`SolidError::Unported`].
pub fn live_face_fast_drop_test(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    test_on: &mut Option<bool>,
    uv: Point2,
    src_tol: f64,
) -> Result<bool> {
    let on = if let Some(on) = *test_on {
        on
    } else {
        // `GetOwner()` is NULL while `CreateUVTrimCurve(s)` clears it: no face
        let on = !b.is_surface_owner_cleared(f) && {
            let lease = crate::query::face::p2::face_surface_cache(k, b, f)?;
            let base = lease.cache.base();
            let on = lease.trimmed && base.point_test_enabled && !base.face_was_modified;
            lease.release();
            // a face without loop uses has no trim boundaries: no test
            on && face::p4::has_loopuses(b, f)?
        };
        *test_on = Some(on);
        on
    };
    if !on {
        return Ok(true);
    }
    let mut pc = PointClassification::new(src_tol);
    let status = crate::query::face::p2::point_classify(
        k,
        b,
        f,
        uv,
        &mut pc,
        fast_drop_classify_options(src_tol),
    );
    fast_drop_good_point(status, &pc)
}

/// [`surface_global_point_solve`] of face `f`'s surface with the face's B-rep at hand:
/// the trim test makes the face's trimmed surface cache when it has none
/// ([`crate::query::face::p2::face_surface_cache`], kept on the surface as upstream's
/// cache manager keeps it) and classifies on the B-rep, which both may change (UV trim
/// curves). The solve reads a copy of the face's surface that shares its cache slot.
///
/// # Errors
///
/// Those of the point solve, the cache lookup and the classification's
/// [`SolidError::Unported`].
fn live_surface_global_point_solve(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    uv_domain: &Extent2d,
    point: Point3,
    zone_tol_3d: f64,
) -> Result<Vec<SolutionEnd>> {
    let surface = face::p2::surface(b, f)?
        .ok_or_else(|| no_surface(OP_COMPUTE))?
        .clone_for_evaluation()?;
    let mut test_on: Option<bool> = None;
    let mut classify = |k: &Kernel, uv: Point2, src_tol: f64| -> Result<bool> {
        live_face_fast_drop_test(k, b, f, &mut test_on, uv, src_tol)
    };
    face_tested_point_solve(k, &surface, uv_domain, point, zone_tol_3d, &mut classify)
}

/// `GlobalPointSolve(domain, op, point, tol, NULL, requested, sols)` of `surface`, the
/// surface of face `f` of `b` (or a copy standing for it), with the fast drop's trim
/// test on the B-rep ([`live_face_fast_drop_test`]: the face's trimmed surface cache
/// is made when it has none): the solutions' start ends.
///
/// # Errors
///
/// Those of the point solve, the cache lookup and the classification.
#[allow(clippy::too_many_arguments)]
pub fn live_owned_surface_global_point_solve(
    k: &Kernel,
    surface: &Surface,
    b: &mut Brep,
    f: FaceId,
    uv_domain: &Extent2d,
    op: SolverOperation,
    point: Point3,
    zone_tol_3d: f64,
    requested: SolutionRequested,
) -> Result<Vec<SolutionEnd>> {
    let mut test_on: Option<bool> = None;
    let mut classify = |k: &Kernel, uv: Point2, src_tol: f64| -> Result<bool> {
        live_face_fast_drop_test(k, b, f, &mut test_on, uv, src_tol)
    };
    let solutions = surface.global_point_solve_face_tested::<NoObject>(
        k,
        Some(NoObject),
        uv_domain,
        op,
        point,
        zone_tol_3d,
        None,
        requested,
        Some(&mut classify),
    )?;
    Ok(solutions.as_slice().iter().map(|s| s.start).collect())
}

/// The surface `ComputePointParameters` drops its point on: the classification's
/// surface (`SM_PC_SURFACE`) or the surface of its face (`SM_PC_FACE`), by handle.
#[derive(Debug, Clone, Copy)]
enum DropTarget<O> {
    Surface(O),
    Face(O),
}

/// Not upstream (WR-537; the fork's tangency-labs/smlib@577f7be): a point on the seam of a face that closes on itself (a
/// whole cylinder's wall) has its parameters at both ends of the period, several
/// solutions that are one point. When every solution evaluates within `tol` of the
/// first's point, only the nearest (the first of the smallest solution values) is
/// kept; a failed evaluation keeps them all.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluations; [`SolidError::InvalidInput`] for an
/// object that does not resolve to a surface or face with a surface.
fn one_point<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    target: DropTarget<O>,
    solutions: &mut Vec<SolutionEnd>,
    tol: f64,
) -> Result<()> {
    if solutions.len() < 2 {
        return Ok(());
    }
    let surface = match target {
        DropTarget::Surface(o) => geometry.surface(o).ok_or_else(|| unresolved(OP_COMPUTE))?,
        DropTarget::Face(o) => {
            let (b, f) = topology_face(geometry, o, OP_COMPUTE)?;
            face::p2::surface(b, f)?.ok_or_else(|| no_surface(OP_COMPUTE))?
        }
    };
    let evaluate = |sol: &SolutionEnd| -> Result<Option<Point3>> {
        let uv = Point2::new(sol.param(0)?, sol.param(1)?);
        match surface.evaluate_point(k, uv) {
            Ok(p) => Ok(Some(p)),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(None),
        }
    };
    let Some(first) = solutions.first() else {
        return Ok(());
    };
    let Some(first_point) = evaluate(first)? else {
        return Ok(());
    };
    let mut best = *first;
    for sol in solutions.iter().skip(1) {
        match evaluate(sol)? {
            Some(p) if p.distance(first_point) > tol => return Ok(()),
            Some(_) => {}
            None => return Ok(()),
        }
        if sol.solution_value < best.solution_value {
            best = *sol;
        }
    }
    solutions.clear();
    solutions.push(best);
    Ok(())
}

/// How `ComputePointParameters` reaches its objects: the geometry, and the point solve
/// of its surface or face, read-only or with the face's B-rep mutable.
trait SurfaceDrop<O> {
    type Geometry: ClassGeometry<O>;
    fn geometry(&self) -> &Self::Geometry;
    fn global_point_solve(
        &mut self,
        k: &Kernel,
        target: DropTarget<O>,
        uv_domain: &Extent2d,
        point: Point3,
        zone_tol_3d: f64,
    ) -> Result<Vec<SolutionEnd>>;
}

/// Read-only access ([`PointClassification::compute_point_parameters`]).
pub struct ReadOnlyDrop<'g, G>(&'g G);

impl<O: ClassObject, G: ClassGeometry<O>> SurfaceDrop<O> for ReadOnlyDrop<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn global_point_solve(
        &mut self,
        k: &Kernel,
        target: DropTarget<O>,
        uv_domain: &Extent2d,
        point: Point3,
        zone_tol_3d: f64,
    ) -> Result<Vec<SolutionEnd>> {
        let geometry = self.0;
        let (surface, owner) = match target {
            DropTarget::Surface(o) => {
                let s = geometry.surface(o).ok_or_else(|| unresolved(OP_COMPUTE))?;
                (s, owner_face(geometry, s))
            }
            DropTarget::Face(o) => {
                let (b, f) = topology_face(geometry, o, OP_COMPUTE)?;
                let s = face::p2::surface(b, f)?.ok_or_else(|| no_surface(OP_COMPUTE))?;
                (s, Some((b, f)))
            }
        };
        surface_global_point_solve(k, surface, owner, uv_domain, point, zone_tol_3d)
    }
}

/// Mutable access ([`PointClassification::compute_point_parameters_mut`]).
pub struct MutableDrop<'g, G>(&'g mut G);

impl<O: ClassObject, G: ClassGeometryMut<O>> SurfaceDrop<O> for MutableDrop<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn global_point_solve(
        &mut self,
        k: &Kernel,
        target: DropTarget<O>,
        uv_domain: &Extent2d,
        point: Point3,
        zone_tol_3d: f64,
    ) -> Result<Vec<SolutionEnd>> {
        let face = match target {
            DropTarget::Face(o) => Some(o),
            DropTarget::Surface(o) => {
                let geometry = &*self.0;
                geometry
                    .surface(o)
                    .and_then(|s| owner_face(geometry, s))
                    .and_then(|(b, f)| geometry.topology_handle_in(b, EntityRef::Face(f)))
            }
        };
        if let Some((b, EntityRef::Face(f))) =
            face.and_then(|o| self.0.topology_entity_for_query(o))
        {
            return live_surface_global_point_solve(k, b, f, uv_domain, point, zone_tol_3d);
        }
        ReadOnlyDrop(&*self.0).global_point_solve(k, target, uv_domain, point, zone_tol_3d)
    }
}

/// The solution handle of the volume point solve, whose solutions never leave
/// [`volume_global_point_solve`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VolumeHandle;

impl SolutionObject for VolumeHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Volume
    }
}

/// `SmVolume::GlobalPointSolve(point, bFoundAnswer, solutions, &domain)` (compounding,
/// the default): the start of the first solution when one was found. A found answer
/// without a solution (upstream then reads past the empty array) is `SM_ERR`.
fn volume_global_point_solve(
    k: &Kernel,
    volume: &Volume,
    point: Point3,
    param_domain: &Extent3d,
) -> Result<Option<SolutionEnd>> {
    let (found, solutions) =
        volume.global_point_solve(k, point, Some(param_domain), true, VolumeHandle)?;
    if !found {
        return Ok(None);
    }
    solutions.get(0).map(|s| Some(s.start)).ok_or_else(|| {
        SolidError::intersect(
            OP_COMPUTE,
            IntersectFailure::Defect {
                why: "the volume's point solve found an answer and returned no solution: it \
                      returns the solution it found",
            },
        )
    })
}

/// The caller's id of the B-rep a topology `GetBrep` returned
/// ([`ClassGeometry::brep_id`]); `None` stays `None` (upstream's `NULL`).
fn brep_id_of<O>(geometry: &impl ClassGeometry<O>, brep: Option<&Brep>) -> Result<Option<BrepId>> {
    match brep {
        None => Ok(None),
        Some(b) => geometry.brep_id(b).map(Some).ok_or_else(|| {
            // DISPATCH GAP: SmBrep identity (an adapter without B-rep ids)
            SolidError::unported("SmBrep identity of GetBrep", "topology.brep_p1")
        }),
    }
}

fn param_index(offset: usize, i: usize) -> Result<usize> {
    offset
        .checked_add(i)
        .ok_or_else(|| SolidError::invalid_input(OP_LOAD, "parameter index overflow"))
}

// ---- SmSpaceBend / SmSpaceUnbend type queries --------------------------------------

/// `SmSpaceBend::GetTypeString`.
pub const SPACE_BEND_TYPE_STRING: &str = "SmSpaceBend_TYPE";

/// `SmSpaceUnbend::GetTypeString`.
pub const SPACE_UNBEND_TYPE_STRING: &str = "SmSpaceUnbend_TYPE";

/// `SmSpaceBend::GetType`.
#[must_use]
pub const fn space_bend_type() -> i64 {
    SPACE_BEND_TYPE
}

/// `SmSpaceUnbend::GetType`.
#[must_use]
pub const fn space_unbend_type() -> i64 {
    SPACE_UNBEND_TYPE
}

/// `SmSpaceBend::IsKindOf`: its own type, then `SmObject`'s.
#[must_use]
pub const fn space_bend_is_kind_of(t: i64) -> bool {
    t == SPACE_BEND_TYPE || object::is_kind_of(t)
}

/// `SmSpaceUnbend::IsKindOf`: its own type, then `SmObject`'s.
#[must_use]
pub const fn space_unbend_is_kind_of(t: i64) -> bool {
    t == SPACE_UNBEND_TYPE || object::is_kind_of(t)
}
