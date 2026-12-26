// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry9::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_brep3::intersect::curve_class::p7::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_box, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{span, Nurbs};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::native_affine::{exact_four_products_zero, of_line};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{eff_zero_ang_rad, scaled_zero, xsect_tol_3d_from_zones, ScaledZero};
use crate::intersect::curve_class::p3::{curve_is_degenerate, straight_run_on_line};
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::query::face::p2 as qf2;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

use super::p1::{
    get_curve_curve_angle, missing_defect, src_zone_tol_3d_of,
    xsect_tol_2d_or_3d_for_classify_pair, CurveClassification, CurveInterval, IntervalPosition,
    TouchData, PC_NO_OBJECT,
};

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep6Part6<O: ClassObject + 'static>: Sized {
    #[allow(clippy::too_many_arguments)]
    fn classify_face_interval_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        index: usize,
        do_point_classify: bool,
        face: O,
        old_face: Option<O>,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep6Part6<O> for CurveClassification<O> {
    /// [`CurveClassification::classify_face_interval`] with mutable access to the
    /// B-rep behind the face handle: the face queries (`SmFace::EdgeCurveOnClassify`,
    /// `Point3DClassify`, `FindVertexSector`, `PointClassify`) run on the B-rep that
    /// [`ClassGeometryMut::topology_entity_mut`] resolves the face handle to, so the
    /// UV trim curves and caches they make stay there, as upstream's `const` members
    /// leave them on the face's B-rep.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::classify_face_interval`]; a face handle that
    /// resolves read-only but not mutably keeps the read-only path's behaviour.
    #[allow(clippy::too_many_arguments)] // upstream's arguments
    fn classify_face_interval_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        index: usize,
        do_point_classify: bool,
        face: O,
        old_face: Option<O>,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<()> {
        self.classify_face_interval_with(
            k,
            &mut Mutable(geometry),
            index,
            do_point_classify,
            face,
            old_face,
            uv_space_okay,
            face_index,
        )
    }
}

/// [`set_do_filleting_geometry`] with mutable access to the B-rep behind the topology
/// handles: the vertex and edge modifications are applied directly to the entities.
///
/// # Errors
///
/// Those of [`set_do_filleting_geometry`].
pub fn set_do_filleting_geometry_mut<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &mut impl ClassGeometryMut<O>,
    index: usize,
    this: &CurveClassification<O>,
    other: Option<&CurveClassification<O>>,
    todo: u64,
) -> Result<()> {
    set_do_filleting_geometry_with(k, &mut Mutable(geometry), index, this, other, todo, false)
}

/// The linked-peer operation over actual mutable topology.
/// # Errors
/// The shared fillet geometry operation fails or lacks editing context.
pub(super) fn set_do_filleting_geometry_mut_linked<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &mut impl ClassGeometryMut<O>,
    index: usize,
    this: &CurveClassification<O>,
    other: &CurveClassification<O>,
    todo: u64,
) -> Result<()> {
    set_do_filleting_geometry_with(
        k,
        &mut Mutable(geometry),
        index,
        this,
        Some(other),
        todo,
        true,
    )
}

/// A mutable adapter: the face queries run on the B-rep that
/// [`ClassGeometryMut::topology_entity_mut`] resolves the face handle to. A face handle
/// it cannot resolve falls back to [`ReadOnly`].
pub struct Mutable<'g, G>(&'g mut G);

impl<O: ClassObject + 'static, G: ClassGeometryMut<O>> FaceQueries<O> for Mutable<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn find_vertex_sector(
        &mut self,
        k: &Kernel,
        face: O,
        vertex: O,
        curve: &Curve,
        uv_curve: Option<&Curve>,
        from: f64,
        to: f64,
        direction: OrientType,
        src_zone_tol_3d: f64,
        uv_space_okay: bool,
    ) -> Result<EndInside> {
        let unresolved = || {
            // DISPATCH GAP: the adapter cannot resolve the face or vertex handle to its
            // `Brep` entity (`ClassGeometry::topology_entity`).
            SolidError::unported("SmFace::FindVertexSector", "topology.face_p4")
        };
        let v = {
            let geometry = &*self.0;
            let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved)?;
            same_brep_vertex(geometry, b, vertex).ok_or_else(unresolved)??
        };
        let Some(v) = v else {
            return Ok(EndInside::default());
        };
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).find_vertex_sector(
                k,
                face,
                vertex,
                curve,
                uv_curve,
                from,
                to,
                direction,
                src_zone_tol_3d,
                uv_space_okay,
            );
        };
        let r = find_vertex_sector_in(
            k,
            b,
            f,
            v,
            curve,
            uv_curve,
            from,
            to,
            direction,
            src_zone_tol_3d,
            uv_space_okay,
        )?;
        Ok(r)
    }
    fn edge_curve_on_classify(
        &mut self,
        k: &Kernel,
        face: O,
        edge: O,
        edge_param: f64,
        curve: &Curve,
        interval: &Extent1d,
        direction: OrientType,
        src_zone_tol_3d: f64,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<EndInside> {
        let unresolved = || {
            // DISPATCH GAP: the adapter cannot resolve the face or edge handle to its
            // `Brep` entity (`ClassGeometry::topology_entity`).
            SolidError::unported("SmFace::EdgeCurveOnClassify", "query.face_p1")
        };
        let e = {
            let geometry = &*self.0;
            let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved)?;
            same_brep_edge(geometry, b, edge).ok_or_else(unresolved)??
        };
        let Some(e) = e else {
            return Ok(EndInside::default());
        };
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).edge_curve_on_classify(
                k,
                face,
                edge,
                edge_param,
                curve,
                interval,
                direction,
                src_zone_tol_3d,
                uv_space_okay,
                face_index,
            );
        };
        let r = edge_curve_on_classify_in(
            k,
            b,
            f,
            e,
            edge_param,
            curve,
            interval,
            direction,
            src_zone_tol_3d,
            uv_space_okay,
            face_index,
        )?;
        Ok(r)
    }
    fn point_classify(
        &mut self,
        k: &Kernel,
        face: O,
        uv: Point2,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        use_uv: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()> {
        resolve_face(&*self.0, face).ok_or_else(unresolved_uv)?;
        let mut pc = point_class.map_objects(&mut |o| {
            self.0
                .topology_entity(o)
                .map(|(_, e)| e)
                .ok_or_else(unresolved_uv)
        })?;
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).point_classify(
                k,
                face,
                uv,
                src_zone_tol_3d,
                do_xsects,
                use_uv,
                point_class,
            );
        };
        let r = qf2::point_classify(
            k,
            b,
            f,
            uv,
            &mut pc,
            point_classify_options(src_zone_tol_3d, do_xsects, use_uv),
        );
        let geometry = &*self.0;
        let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved_uv)?;
        *point_class =
            pc.map_objects(&mut |e| geometry.topology_handle_in(b, e).ok_or_else(unresolved_uv))?;
        r
    }
    fn point_3d_classify(
        &mut self,
        k: &Kernel,
        face: O,
        point: Point3,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()> {
        resolve_face(&*self.0, face).ok_or_else(unresolved_3d)?;
        let mut pc = point_class.map_objects(&mut |o| {
            self.0
                .topology_entity(o)
                .map(|(_, e)| e)
                .ok_or_else(unresolved_3d)
        })?;
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).point_3d_classify(
                k,
                face,
                point,
                src_zone_tol_3d,
                do_xsects,
                point_class,
            );
        };
        let r = qf1::point_3d_classify(
            k,
            b,
            f,
            point,
            src_zone_tol_3d,
            do_xsects,
            &mut pc,
            qf1::Point3dClassifyOptions::default(),
        );
        let geometry = &*self.0;
        let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved_3d)?;
        *point_class =
            pc.map_objects(&mut |e| geometry.topology_handle_in(b, e).ok_or_else(unresolved_3d))?;
        r
    }
}

impl<O: ClassObject + 'static, G: ClassGeometryMut<O>> FilletAccess<O> for Mutable<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn set_vertex_point(&mut self, k: &Kernel, vertex: O, point: Point3) -> Result<()> {
        match self.0.topology_entity_mut(vertex) {
            Some((b, EntityRef::Vertex(v))) => {
                // `onto_seam` only refines upstream's `point`: a query it cannot answer
                // leaves `point` as upstream sets it (cancellation still propagates).
                let point = ignored(onto_seam(k, b, v, point))?.unwrap_or(point);
                b.vertex_mut(v)?.point = point;
                Ok(())
            }
            _ => ReadOnly(&*self.0).set_vertex_point(k, vertex, point),
        }
    }
    fn set_edge_curve(&mut self, edge: O, curve: Curve) -> Result<()> {
        self.0.set_filleting_edge_curve(edge, curve)
    }
}

/// [`resolve_face`], mutably for the classification queries
/// ([`ClassGeometryMut::topology_entity_for_query`]).
fn resolve_face_mut<O: ClassObject + 'static>(
    geometry: &mut impl ClassGeometryMut<O>,
    face: O,
) -> Option<(&mut Brep, FaceId)> {
    match geometry.topology_entity_for_query(face)? {
        (b, EntityRef::Face(f)) => Some((b, f)),
        _ => None,
    }
}
