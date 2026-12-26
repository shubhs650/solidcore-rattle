// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::p7::*;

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

use super::p1::missing_defect;
use super::p1::src_zone_tol_3d_of;
use super::p1::CurveClassification;
use super::p1::CurveInterval;
use super::p1::IntervalPosition;
use super::p1::TouchData;
use super::p1::PC_NO_OBJECT;

impl<O: ClassObject + 'static> CurveClassification<O> {
    /// The point classification at interval boundary `index` (`0 ..= size()`) and its
    /// curve parameter (`GetPointClassByIndex`): the start of interval `index`, or the
    /// end of the last interval for `index == size()`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index > size()` or an empty classification
    /// (upstream reads outside the intervals).
    pub fn point_class_by_index(&self, index: usize) -> Result<(&PointClassification<O>, f64)> {
        let size = self.size();
        if size == 0 || index > size {
            return Err(bad_boundary());
        }
        if index == size {
            let ivl = self.at(index - 1)?;
            return Ok((&ivl.end, ivl.interval.max()));
        }
        let ivl = self.at(index)?;
        Ok((&ivl.start, ivl.interval.min()))
    }

    /// Where [`CurveClassification::point_class_by_index`]'s pointer points: the
    /// interval, and whether it is that interval's end (else its start).
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_by_index`].
    pub fn point_class_by_index_interval(&self, index: usize) -> Result<(usize, bool)> {
        let size = self.size();
        if size == 0 || index > size {
            return Err(bad_boundary());
        }
        if index == size {
            return Ok((index - 1, true));
        }
        Ok((index, false))
    }

    /// [`CurveClassification::point_class_by_index`], mutable.
    ///
    /// # Errors
    ///
    /// As [`CurveClassification::point_class_by_index`].
    pub fn point_class_by_index_mut(
        &mut self,
        index: usize,
    ) -> Result<(&mut PointClassification<O>, f64)> {
        let size = self.size();
        if size == 0 || index > size {
            return Err(bad_boundary());
        }
        if index == size {
            let ivl = self.at_mut(index - 1)?;
            let param = ivl.interval.max();
            return Ok((&mut ivl.end, param));
        }
        let ivl = self.at_mut(index)?;
        let param = ivl.interval.min();
        Ok((&mut ivl.start, param))
    }

    /// The interval end classifications to vertices and edges, each boundary once, in
    /// curve order (`GetPointClassifiesConnectedTo`): all of them for an empty
    /// `targets`, else those whose object is connected to one of `targets` (the touch
    /// then records which). Touches carry `loop_dir` [`CrvDirOnFaceType::Uninit`]
    /// and, without targets, `loop_index` [`UNDEF_LOOP_INDEX`].
    ///
    /// [`CrvDirOnFaceType::Uninit`]: super::p1::CrvDirOnFaceType::Uninit
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an empty classification (upstream reads its
    /// missing first interval); those of [`PointClassification::is_connected_to_any`].
    pub fn point_classifies_connected_to(
        &self,
        geometry: &impl ClassGeometry<O>,
        targets: &[O],
    ) -> Result<Vec<TouchData<O>>> {
        // locals
        let mut touches = Vec::new();
        let mut found_index = UNDEF_LOOP_INDEX;
        let first = self.at(0).map_err(|_| empty_classification(OP_GEOM))?;

        let push = |touches: &mut Vec<TouchData<O>>, param: f64, index: usize, found_index: u64| {
            touches.push(TouchData {
                connected_to: if targets.is_empty() {
                    None
                } else {
                    usize::try_from(found_index)
                        .ok()
                        .and_then(|i| targets.get(i).copied())
                },
                loop_dir: super::p1::CrvDirOnFaceType::Uninit,
                loop_index: found_index,
                param,
                pt_classify_index: index as u64,
                pt_classify: None,
            });
        };

        // When First Interval Start Edge/Vertex Object is connected to a target
        if is_vertex_or_edge(&first.start)
            && (targets.is_empty()
                || connected_any(geometry, &first.start, targets, &mut found_index)?)
        {
            push(&mut touches, first.interval.min(), 0, found_index);
        }

        // for every Interval End
        for (ii, ivl) in self.intervals().iter().enumerate() {
            if is_vertex_or_edge(&ivl.end)
                && (targets.is_empty()
                    || connected_any(geometry, &ivl.end, targets, &mut found_index)?)
            {
                push(&mut touches, ivl.interval.max(), ii + 1, found_index);
            }
        }

        Ok(touches)
    }

    /// Whether an interval interior is classified to a face (`IsCrossingFace`; upstream
    /// default `pOptTgtFace = NULL`): to `target_face`, or to any face for `None`.
    #[must_use]
    pub fn is_crossing_face(&self, target_face: Option<O>) -> bool {
        self.intervals().iter().any(|ivl| {
            ivl.mid.point_class() == PointClassType::Face
                && (target_face.is_none() || ivl.mid.object() == target_face)
        })
    }

    /// The resolved surface 1, if any.
    pub fn surface1_geometry<'g>(
        &self,
        geometry: &'g impl ClassGeometry<O>,
    ) -> Result<Option<&'g Surface>> {
        match self.surface1() {
            Some(s) => geometry
                .surface(s)
                .map(Some)
                .ok_or(SolidError::invalid_input(
                    OP_GEOM,
                    "unresolved surface handle",
                )),
            None => Ok(None),
        }
    }
}

/// The classification curve `m_cpCurve` of a [`FaceIntervalContext`].
pub fn context_curve<'g, O: ClassObject + 'static>(
    geometry: &'g impl ClassGeometry<O>,
    ctx: &FaceIntervalContext<O>,
) -> Result<&'g Curve> {
    let c = ctx.curve.ok_or(SolidError::invalid_input(
        OP_FACE,
        "no classification curve",
    ))?;
    geometry.curve(c).ok_or(SolidError::invalid_input(
        OP_FACE,
        "unresolved curve handle",
    ))
}

/// The classification's surface-1 UV curve (`GetUVCurve1()`) of a
/// [`FaceIntervalContext`].
pub fn context_uv_curve1<'g, O: ClassObject + 'static>(
    geometry: &'g impl ClassGeometry<O>,
    ctx: &FaceIntervalContext<O>,
) -> Result<Option<&'g Curve>> {
    match ctx.uv_curve1 {
        Some(c) => geometry.curve(c).map(Some).ok_or(SolidError::invalid_input(
            OP_FACE,
            "unresolved UV curve handle",
        )),
        None => Ok(None),
    }
}

/// `*m_cpCurve` and `GetUVCurve1()` of a [`FaceIntervalContext`], copied out of the
/// adapter (in that order: the first unresolved one is the error).
pub fn context_curves<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    ctx: &FaceIntervalContext<O>,
) -> Result<(Curve, Option<Curve>)> {
    let curve = context_curve(geometry, ctx)?.clone();
    let uv_curve = context_uv_curve1(geometry, ctx)?.cloned();
    Ok((curve, uv_curve))
}

fn is_vertex_or_edge<O: ClassObject + 'static>(pc: &PointClassification<O>) -> bool {
    matches!(
        pc.point_class(),
        PointClassType::Vertex | PointClassType::Edge
    )
}

/// `IsConnectedTo(crTgtOwners, lFoundIndx)`: on a match the found index is updated.
fn connected_any<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    pc: &PointClassification<O>,
    targets: &[O],
    found_index: &mut u64,
) -> Result<bool> {
    match pc.is_connected_to_any(geometry, targets)? {
        Some(i) => {
            *found_index = i as u64;
            Ok(true)
        }
        None => Ok(false),
    }
}

// ---- callees in units not ported yet ---------------------------------------------------

/// The B-rep edge behind edge handle `edge` ([`ClassGeometry::topology_entity`]); an
/// adapter without that hook keeps the deferral on `upstream`.
pub fn edge_of<'g, O: ClassObject + 'static>(
    geometry: &'g impl ClassGeometry<O>,
    edge: O,
    upstream: &'static str,
) -> Result<(&'g Brep, EdgeId)> {
    match geometry.topology_entity(edge) {
        Some((b, EntityRef::Edge(e))) => Ok((b, e)),
        Some(_) => Err(SolidError::invalid_input(OP_GEOM, "handle is not an edge")),
        None => Err(SolidError::unported(upstream, "topology.edge")),
    }
}

/// The B-rep vertex behind vertex handle `vertex`; an adapter without the
/// [`ClassGeometry::topology_entity`] hook keeps the deferral on `upstream`.
pub fn vertex_of<'g, O: ClassObject + 'static>(
    geometry: &'g impl ClassGeometry<O>,
    vertex: O,
    upstream: &'static str,
) -> Result<(&'g Brep, VertexId)> {
    match geometry.topology_entity(vertex) {
        Some((b, EntityRef::Vertex(v))) => Ok((b, v)),
        Some(_) => Err(SolidError::invalid_input(OP_GEOM, "handle is not a vertex")),
        None => Err(SolidError::unported(upstream, "topology.vertex")),
    }
}

/// `SmEdge::GetCurve`; a `NULL` curve is dereferenced by every caller.
pub fn edge_curve<O: ClassObject + 'static>(geometry: &impl ClassGeometry<O>, edge: O) -> Result<&Curve> {
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetCurve")?;
    edge::curve(b, e)?
        .ok_or_else(|| SolidError::intersect(OP_GEOM, IntersectFailure::EdgeWithoutCurve))
}

/// `SmEdge::GetInterval` (of the edge object of a classification; a `NULL` edge is
/// dereferenced upstream).
pub fn edge_interval<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    edge: Option<O>,
) -> Result<Extent1d> {
    // every caller passes the object of a point classified to an edge
    let edge = edge.ok_or_else(|| missing_defect(OP_GEOM, PC_NO_OBJECT))?;
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetInterval")?;
    edge::interval(b, e)
}

/// `SmVertex::GetPoint`.
pub fn vertex_point<O: ClassObject + 'static>(geometry: &impl ClassGeometry<O>, vertex: O) -> Result<Point3> {
    let (b, v) = vertex_of(geometry, vertex, "SmVertex::GetPoint")?;
    vertex::point(b, v)
}

/// The B-rep and face behind face handle `face` ([`ClassGeometry::topology_entity`]);
/// `None` for an adapter that cannot resolve it.
pub fn resolve_face<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    face: O,
) -> Option<(&Brep, FaceId)> {
    match geometry.topology_entity(face)? {
        (b, EntityRef::Face(f)) => Some((b, f)),
        _ => None,
    }
}

/// The edge behind edge handle `edge` when it is one of B-rep `b`'s: `Some(None)` for
/// an edge of another B-rep (no edge use on a face of `b`), `None` for a handle the
/// adapter cannot resolve.
pub fn same_brep_edge<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    b: &Brep,
    edge: O,
) -> Option<Result<Option<EdgeId>>> {
    let (edge_brep, entity) = geometry.topology_entity(edge)?;
    let EntityRef::Edge(e) = entity else {
        return Some(Err(SolidError::invalid_input(
            OP_FACE,
            "edge class object not an edge",
        )));
    };
    Some(Ok(core::ptr::eq(core::ptr::from_ref(b), core::ptr::from_ref(edge_brep)).then_some(e)))
}

/// `PointClassify(uv, sSrcZoneTol3d, bDoXSects, bUseUV, pc)`'s arguments (the others
/// at their defaults).
pub fn point_classify_options(
    src_zone_tol_3d: f64,
    do_xsects: bool,
    use_uv: bool,
) -> qf2::PointClassifyOptions<'static> {
    qf2::PointClassifyOptions {
        src_zone_tol_3d,
        do_boundary_intersections: do_xsects,
        use_uv_classification: use_uv,
        ..qf2::PointClassifyOptions::default()
    }
}

/// Not upstream (tangency-labs/solidcore#3339): whether edge handle `edge` is a seam, an
/// edge with the same face on both sides (`topology::edge::face_on_both_sides`); `false`
/// for a handle the adapter does not resolve to a B-rep edge.
pub fn seam_edge<O: ClassObject + 'static>(geometry: &impl ClassGeometry<O>, edge: O) -> Result<bool> {
    let Some((b, EntityRef::Edge(e))) = geometry.topology_entity(edge) else {
        return Ok(false);
    };
    for f in edge::faces(b, e, None)? {
        if edge::face_on_both_sides(b, e, f)? {
            return Ok(true);
        }
    }
    Ok(false)
}
