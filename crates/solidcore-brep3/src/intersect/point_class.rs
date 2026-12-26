// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::point_class::*;
pub(crate) use ::solidcore_geometry3::intersect::point_class::*;
pub(crate) use ::solidcore_geometry4::intersect::point_class::*;
pub(crate) use ::solidcore_geometry5::intersect::point_class::*;
pub(crate) use ::solidcore_geometry6::intersect::point_class::*;
pub(crate) use ::solidcore_geometry8::intersect::point_class::*;
pub(crate) use ::solidcore_brep2::intersect::point_class::*;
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

/// Methods of [`PointClassification`] that need more than its own crate has.
pub trait PointClassificationInBrep3<O: ClassObject + 'static>: Sized {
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
}

impl<O: ClassObject + 'static> PointClassificationInBrep3<O> for PointClassification<O> {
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
}
