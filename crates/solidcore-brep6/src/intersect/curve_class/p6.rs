// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p6::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p6::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p6::*;
pub(crate) use ::solidcore_geometry9::intersect::curve_class::p6::*;
pub(crate) use ::solidcore_brep2::intersect::curve_class::p6::*;
use crate::methods::*;

use super::p1::{
    compute_face_point_class, compute_face_point_class_in, missing_defect, src_zone_tol_3d_of,
    MutableParams, PointParams, ReadOnlyParams, EDGE_NO_VERTEX, EVAL_1ST,
};
use super::p3::{
    are_coincident_maybe, classify_crv_loc_by_index, connect_intervals, point_class_loc_by_index,
    Coincident,
};
use super::p5::ClassGeometryMut;
use super::{
    curve_is_degenerate, fix_problems_by_squeezing, squeeze_out_smallest_interval,
    CurveClassification, CurveInterval, IntervalPosition,
};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::BooleanFailure;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::tol::{gap_past_bound, xsect_tol_3d_from_zones, zone_tol3d, ScaledZero};
use crate::intersect::point_class::{
    object_zone_tol_3d, BrepMergeWithIdentity, ClassGeometry, ClassObject, ClassObjectKind,
    MergeOutputs, PointClassType as Pc, PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p9::EdgeInFaceInput;
use crate::topology::face::p4::FindVertexSectorArgs;
use crate::topology::{
    edge, edge as topo_edge, vertex as topo_vertex, Brep, EdgeId, VertexId, VertexuseId,
};

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep6Part5<O: ClassObject + 'static>: Sized {
    fn homogenize_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        other: &mut Self,
    ) -> Result<()>;
    fn insert_curve_interval_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        input: &CurveInterval<O>,
    ) -> Result<()>;
    fn merge_interval_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        index: usize,
        vertices_only: bool,
        other: Option<&CurveClassification<O>>,
    ) -> Result<MergeIntervalOutput<O>>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep6Part5<O> for CurveClassification<O> {
    /// [`CurveClassification::homogenize`] over topology the boundary point drops may
    /// change: a drop onto a face makes the face's trimmed surface cache on the B-rep
    /// [`ClassGeometryMut::topology_entity_mut`] resolves it to and keeps it, as
    /// upstream (see [`PointClassification::compute_point_parameters_mut`]).
    ///
    /// # Errors
    /// Those of [`CurveClassification::homogenize`].
    fn homogenize_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        other: &mut Self,
    ) -> Result<()> {
        self.homogenize_in(k, &mut MutableParams(geometry), other)
    }

    /// [`CurveClassification::insert_curve_interval`] moving the vertex of a vertex
    /// classification a combined surf/surf/surf point propagates to
    /// (`SmVertex::SetPoint`) in the B-rep a [`MergeIntervalBrep`] hands out.
    ///
    /// # Errors
    /// Those of [`CurveClassification::insert_curve_interval`], without the deferral of
    /// the move; [`SolidError::InvalidInput`] for a vertex the adapter cannot resolve
    /// mutably.
    fn insert_curve_interval_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        input: &CurveInterval<O>,
    ) -> Result<()> {
        self.insert_curve_interval_in(&mut Mutable { k, g: geometry }, input)
    }

    /// [`Self::merge_interval_with`] editing the B-reps behind the classification's
    /// topology handles through [`MergeIntervalBrep`]: the end vertices are merged
    /// (`MergePointClass`), and the interval becomes a wire edge in a region, an edge
    /// in a face (splitting it when both ends lie on one loop) or updates the
    /// tolerance of the coincident edge.
    ///
    /// # Errors
    /// Those of [`Self::merge_interval_with`] and of the B-rep operations;
    /// [`SolidError::InvalidInput`] for a topology handle the adapter cannot resolve
    /// mutably and for the inputs upstream dereferences as null or as an object of
    /// another kind (an interval whose ends are not vertices after merging them).
    fn merge_interval_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        index: usize,
        vertices_only: bool,
        other: Option<&CurveClassification<O>>,
    ) -> Result<MergeIntervalOutput<O>> {
        self.merge_interval_in(&mut Mutable { k, g: geometry }, index, vertices_only, other)
    }
}

/// Mutable access to the B-reps of a classification's topology handles, for the
/// edits of [`CurveClassification::merge_interval_mut`] and
/// [`CurveClassification::merge_point_class_mut`] (upstream edits the objects behind
/// its `SmVertex*`, `SmEdge*`, `SmFace*` and `SmRegion*` pointers).
pub trait MergeIntervalBrep<O>: ClassGeometryMut<O> {
    /// The mutable context of topology handle `object` (a vertex, edge, face or
    /// region); `None` for a handle the adapter cannot resolve (an invalid-input error
    /// for the caller).
    fn merge_context(&mut self, object: O) -> Option<MergeContext<'_, O>>;
    /// Actual-curve identity successor. Existing providers keep their old context;
    /// actual issuers override this method without manufacturing a legacy callback.
    fn merge_context_with_curve_identity(
        &mut self,
        object: O,
    ) -> Option<MergeContextWithIdentity<'_, O>> {
        self.merge_context(object).map(Into::into)
    }
    /// Not upstream (#23891): whether the merge's tolerance growth is bounded by the two
    /// inputs' certificates (validity §8). `true` for a construction, whose curves and
    /// surfaces stand for the same exact entities within their stored tolerances; `false`
    /// for the seam merge, the curve imprint (which also serves read-time healing of
    /// imported data), the self-merge of a body's own self-intersection curves, and a
    /// read-only adapter, which keep upstream's growth (`BrepSeamObjects`,
    /// `MergeCurvesWorld`, `SelfMergeObjects`). A bounded merge refuses a gap past the
    /// sum.
    fn growth_is_bounded(&self) -> bool {
        true
    }
}

/// `pc.MergeIntoObject(srcPoint)` on the B-rep a [`MergeIntervalBrep`] hands out for the
/// classification's object ([`PointClassification::merge_into_brep`]); a classification
/// without object or of an object that is not a vertex, edge, face or region returns
/// [`PointClassification::merge_into_object`]'s error, as upstream.
///
/// # Errors
/// Those of [`PointClassification::merge_into_brep`]; [`SolidError::InvalidInput`] for
/// an object the adapter cannot resolve mutably.
pub fn merge_into_object_mut<O: ClassObject + 'static>(
    k: &mut Kernel,
    geometry: &mut impl MergeIntervalBrep<O>,
    pc: &mut PointClassification<O>,
    src_point: Point3,
) -> Result<MergeOutputs<O>> {
    Mutable { k, g: geometry }.merge_into_object(pc, src_point)
}

/// A mutable adapter: the B-rep edits are made.
pub struct Mutable<'a, G> {
    pub(super) k: &'a mut Kernel,
    pub(super) g: &'a mut G,
}

/// The context of `object`, and the arena entity of each of `members` that belongs to
/// the same B-rep (`None` for one of another B-rep).
fn context_with<'g, O: ClassObject + 'static, G: MergeIntervalBrep<O>>(
    g: &'g mut G,
    object: O,
    members: &[O],
) -> Result<(MergeContextWithIdentity<'g, O>, Vec<Option<EntityRef>>)> {
    let mut ids = Vec::new();
    for &m in members {
        let (_, e) = g.topology_entity(m).ok_or_else(unresolved_mut)?;
        ids.push(e);
    }
    let ctx = g
        .merge_context_with_curve_identity(object)
        .ok_or_else(unresolved_mut)?;
    let ids = members
        .iter()
        .zip(ids)
        .map(|(&m, e)| ((ctx.handle)(e) == m).then_some(e))
        .collect();
    Ok((ctx, ids))
}

impl<O: ClassObject + 'static, G: MergeIntervalBrep<O>> Imprint<O> for Mutable<'_, G> {
    type Geometry = G;
    fn kernel(&self) -> &Kernel {
        self.k
    }
    fn geometry(&self) -> &G {
        self.g
    }
    fn merge_into_object(
        &mut self,
        pc: &mut PointClassification<O>,
        src_point: Point3,
    ) -> Result<MergeOutputs<O>> {
        let topology = pc.object().filter(|o| {
            matches!(
                o.class_kind(),
                ClassObjectKind::Region
                    | ClassObjectKind::Face
                    | ClassObjectKind::Edge
                    | ClassObjectKind::Vertex
            )
        });
        let Some(object) = topology else {
            // no object, or not topology: upstream's error returns, before any edit
            return pc.merge_into_object(self.k, src_point);
        };
        let MergeContextWithIdentity {
            brep,
            target,
            handle,
            mut notifications,
            curve_identity,
        } = self
            .g
            .merge_context_with_curve_identity(object)
            .ok_or_else(unresolved_mut)?;
        pc.merge_into_brep_with_curve_identity(
            self.k,
            src_point,
            BrepMergeWithIdentity {
                brep,
                target,
                handle: &*handle,
                notifications: &mut notifications,
                curve_identity,
            },
        )
    }
    fn compute_face_point_class(
        &mut self,
        point: Point3,
        src_zone_tol_3d: f64,
        face: O,
        pc: &mut PointClassification<O>,
    ) -> Result<()> {
        let g = &*self.g;
        let mut ids = pc.map_objects(&mut |o| {
            g.topology_entity(o)
                .map(|(_, e)| e)
                .ok_or_else(unresolved_mut)
        })?;
        let (ctx, _) = context_with(&mut *self.g, face, &[])?;
        let EntityRef::Face(f) = ctx.target else {
            return Err(wrong_target("handle does not name a face"));
        };
        compute_face_point_class_in(self.k, ctx.brep, f, point, src_zone_tol_3d, &mut ids)?;
        *pc = ids.map_objects(&mut |e| Ok((ctx.handle)(e)))?;
        Ok(())
    }
    fn set_do_filleting_geometry(
        &mut self,
        this: &CurveClassification<O>,
        index: usize,
        other: Option<&CurveClassification<O>>,
        todo: u64,
    ) -> Result<()> {
        super::p7::set_do_filleting_geometry_mut(self.k, self.g, index, this, other, todo)
    }
    fn set_do_filleting_geometry_linked(
        &mut self,
        this: &CurveClassification<O>,
        index: usize,
        other: &CurveClassification<O>,
        todo: u64,
    ) -> Result<()> {
        super::p7::set_do_filleting_geometry_mut_linked(self.k, self.g, index, this, other, todo)
    }
    fn classify_face_interval(
        &mut self,
        cc: &mut CurveClassification<O>,
        index: usize,
        face: O,
        old_face: O,
    ) -> Result<()> {
        cc.classify_face_interval_mut(
            self.k,
            self.g,
            index,
            true,
            face,
            Some(old_face),
            true,
            None,
        )
    }
    fn glue_vertices(&mut self, survivor: O, deleted: O) -> Result<()> {
        // the B-rep of the vertex to delete (pEndPntClass->GetBrep())
        let (ctx, ids) = context_with(&mut *self.g, deleted, &[survivor])?;
        let EntityRef::Vertex(d) = ctx.target else {
            return Err(wrong_target("handle does not name a vertex"));
        };
        let s = member_vertex(ids.first())?;
        crate::topology::brep::p5::glue_vertices(self.k, ctx.brep, Some(s), Some(d), None)
    }
    fn make_wire_edge(
        &mut self,
        region: O,
        start: O,
        end: O,
        curve: Curve,
        interval: &Extent1d,
    ) -> Result<O> {
        let (mut ctx, ids) = context_with(&mut *self.g, region, &[start, end])?;
        let EntityRef::Region(r) = ctx.target else {
            return Err(wrong_target("handle does not name a region"));
        };
        let s = member_vertex(ids.first())?;
        let e = member_vertex(ids.get(1))?;
        let new_e = crate::topology::brep::p3::make_wire_edge(
            self.k,
            ctx.brep,
            &mut ctx.notifications,
            Some(r),
            s,
            e,
            curve,
            interval,
            OrientType::Same,
        )?;
        Ok((ctx.handle)(EntityRef::Edge(new_e)))
    }
    fn find_vertex_sector(
        &mut self,
        face: O,
        query: SectorQuery<'_, O>,
    ) -> Result<Option<VertexuseId>> {
        let (ctx, ids) = context_with(&mut *self.g, face, &[query.vertex])?;
        let EntityRef::Face(f) = ctx.target else {
            return Err(wrong_target("handle does not name a face"));
        };
        let v = match ids.first() {
            // a vertex of another B-rep has no vertex use on this face
            Some(None) => return Ok(None),
            e => member_vertex(e)?,
        };
        let sector = crate::topology::face::p4::find_vertex_sector(
            self.k,
            ctx.brep,
            f,
            FindVertexSectorArgs {
                vertex: v,
                curve: query.curve,
                uv_curve: query.uv_curve,
                param_at_vertex: query.param_at_vertex,
                param_ivl_end: query.param_ivl_end,
                orientation: query.orientation,
                zone_tol_3d: query.zone_tol_3d,
                validate_sector: false,
                uv_space_okay: true,
            },
        )?;
        Ok(sector.vertexuse)
    }
    fn make_edge_in_face_with_vu(
        &mut self,
        face: O,
        vertexuses: [VertexuseId; 2],
        curve: Curve,
        uv_curve: Option<Curve>,
        interval: Extent1d,
        curve_zone_tol_3d: f64,
    ) -> Result<(O, Option<O>)> {
        let (mut ctx, _) = context_with(&mut *self.g, face, &[])?;
        let EntityRef::Face(f) = ctx.target else {
            return Err(wrong_target("handle does not name a face"));
        };
        let [start, end] = vertexuses;
        let made = crate::topology::brep::p9::make_edge_in_face_with_vu_with_curve_identity(
            self.k,
            ctx.brep,
            EdgeInFaceInput {
                face: Some(f),
                vertices: [Some(start), Some(end)],
                curve: Some(curve),
                uv_trim: uv_curve,
                drop_fail: None,
                interval,
                orientation: OrientType::Same,
                curve_zone_tol_3d,
            },
            &mut ctx.notifications,
            ctx.curve_identity,
        )?;
        Ok((
            (ctx.handle)(EntityRef::Edge(made.edge)),
            made.face.map(|f| (ctx.handle)(EntityRef::Face(f))),
        ))
    }
    fn set_edge_tolerance(&mut self, edge: O, tolerance: f64) -> Result<()> {
        let (ctx, _) = context_with(&mut *self.g, edge, &[])?;
        let EntityRef::Edge(e) = ctx.target else {
            return Err(wrong_target("handle does not name an edge"));
        };
        topo_edge::set_tolerance(ctx.brep, e, tolerance, true, true)
    }
    fn growth_is_bounded(&self) -> bool {
        self.g.growth_is_bounded()
    }
    fn set_vertex_exact(&mut self, vertex: O, exact: bool) -> Result<()> {
        let (ctx, _) = context_with(&mut *self.g, vertex, &[])?;
        let EntityRef::Vertex(v) = ctx.target else {
            return Err(wrong_target("handle does not name a vertex"));
        };
        topo_vertex::set_exact(ctx.brep, v, exact)
    }
    fn refresh_vertex_tolerance(&mut self, vertex: O) -> Result<()> {
        let (ctx, _) = context_with(&mut *self.g, vertex, &[])?;
        let EntityRef::Vertex(v) = ctx.target else {
            return Err(wrong_target("handle does not name a vertex"));
        };
        topo_vertex::refresh_tolerance(ctx.brep, v, false)
    }
    fn combine(
        &mut self,
        target: &mut PointClassification<O>,
        other: &PointClassification<O>,
    ) -> Result<Precedence> {
        let g = &mut *self.g;
        target.combine_setting_vertex_point(other, &mut |object, point| {
            // `(SmVertex *)m_pObject`: no vertex is undefined behaviour upstream
            let object = object.ok_or_else(|| null_object("classification has no vertex"))?;
            let ctx = g.merge_context(object).ok_or_else(unresolved_mut)?;
            let EntityRef::Vertex(v) = ctx.target else {
                return Err(wrong_target("handle does not name a vertex"));
            };
            let env = ctx.notifications;
            let key_of = env.key_of;
            topo_vertex::set_point(
                ctx.brep,
                v,
                point,
                env.records,
                env.attributes,
                env.context,
                key_of(EntityRef::Vertex(v)),
                &|vu| key_of(EntityRef::Vertexuse(vu)),
            )
        })
    }
}
