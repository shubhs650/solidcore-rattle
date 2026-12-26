// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p6::*;

use super::p1::compute_face_point_class;
use super::p1::missing_defect;
use super::p1::src_zone_tol_3d_of;
use super::p1::EDGE_NO_VERTEX;
use super::p1::EVAL_1ST;
use super::p3::connect_intervals;
use super::p3::Coincident;
use super::CurveClassification;
use super::CurveInterval;
use super::IntervalPosition;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::BooleanFailure;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::tol::{gap_past_bound, xsect_tol_3d_from_zones, zone_tol3d, ScaledZero};
use crate::intersect::point_class::object_zone_tol_3d;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::MergeOutputs;
use crate::intersect::point_class::PointClassType as Pc;
use crate::intersect::point_class::PointClassification;
use crate::intersect::point_class::Precedence;
use crate::kernel::Kernel;
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::{
    edge, edge as topo_edge, vertex as topo_vertex, Brep, EdgeId, VertexId, VertexuseId,
};

/// A `FindVertexSector` call of `MergeInterval` (its other arguments are constant:
/// `bValidateSector = FALSE`, `bUVSpaceOkay` at its default `TRUE`).
pub struct SectorQuery<'c, O> {
    pub vertex: O,
    pub curve: &'c Curve,
    pub uv_curve: Option<&'c Curve>,
    pub param_at_vertex: f64,
    pub param_ivl_end: f64,
    pub orientation: OrientType,
    pub zone_tol_3d: f64,
}

/// A read-only adapter: every B-rep edit defers.
pub struct ReadOnly<'a, G> {
    pub k: &'a Kernel,
    pub g: &'a G,
}

/// The object of a classification `MergeInterval` casts to `kind` (`(SmFace*)`,
/// `(SmVertex*)`, `(SmEdge*)`): a missing object or one of another kind is undefined
/// behaviour upstream.
pub fn object_of<O: ClassObject + 'static>(
    pc: &PointClassification<O>,
    kind: ClassObjectKind,
    what: &'static str,
) -> Result<O> {
    pc.object()
        .filter(|o| o.class_kind() == kind)
        .ok_or_else(|| null_object(what))
}

pub fn face_object<O: ClassObject + 'static>(pc: &PointClassification<O>) -> Result<O> {
    object_of(
        pc,
        ClassObjectKind::Face,
        "classification object is not a face",
    )
}

pub fn edge_object<O: ClassObject + 'static>(pc: &PointClassification<O>) -> Result<O> {
    object_of(
        pc,
        ClassObjectKind::Edge,
        "classification object is not an edge",
    )
}

pub fn entity_of<'g, O: ClassObject + 'static>(
    g: &'g impl ClassGeometry<O>,
    o: O,
    upstream: &'static str,
) -> Result<(&'g Brep, EntityRef)> {
    g.topology_entity(o)
        .ok_or_else(|| SolidError::invalid_input(OP, upstream))
}

/// `pFace->GetSurface()` (dereferenced upstream).
pub fn face_surface<O: ClassObject + 'static>(g: &impl ClassGeometry<O>, f: O) -> Result<&Surface> {
    match entity_of(g, f, "unresolved face (SmFace::GetSurface)")? {
        (b, EntityRef::Face(f)) => crate::topology::face::p2::surface(b, f)?
            .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::FaceWithoutSurface)),
        _ => Err(wrong_target("handle does not name a face")),
    }
}
