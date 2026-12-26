// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::face::p2::*;
pub(crate) use ::solidcore_geometry4::query::face::p2::*;
pub(crate) use ::solidcore_geometry6::query::face::p2::*;
pub(crate) use ::solidcore_geometry8::query::face::p2::*;
pub(crate) use ::solidcore_brep1::query::face::p2::*;
pub(crate) use ::solidcore_brep3::query::face::p2::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::point_set::PointContainment;
use crate::geom::tree::{NodeClass, NodeData};
use crate::intersect::curve_class::p1::{src_zone_tol_3d_of, CurveClassification};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::curve_class::p9::{
    BoundaryEdge, BoundaryEdgeuse, BoundaryFace, BoundaryLoop, BoundaryVertex,
    IntersectEdgesOptions, SeamEnds,
};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::query::r#loop::{contains_uv_point_with_topology, UvContainment, WalkExclusion};
use crate::surface::surface::p1::{
    get_surface_cache_with_face, get_trim_surface_cache, make_surface_cache, make_trim_srf_cache,
    make_trim_srf_cache_with_face,
};
use crate::surface::surface::{Surface, SurfaceKind, TrimCacheSlot};
use crate::surface::surface_cache::p1::{FaceContainment, SurfaceCache, SurfaceCacheState};
use crate::surface::trim_srf_cache::{CacheFace, TrimSrfCache};
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse;
use crate::topology::loopuse::QueryTopology;
use crate::topology::proto_topology::{ProtoTopologyManager, ProtoVertex};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};

/// `SmProtoVertex::GetCaptureDistance`: the capture distance of the owning manager.
#[must_use]
pub fn proto_vertex_capture_distance<O: ClassObject + 'static>(mgr: &ProtoTopologyManager<O>) -> f64 {
    mgr.capture_distance()
}

/// The radius of the ball around the proto vertex's position whose points are in it:
/// the larger of its own tolerance (`m_dTol`) and the manager's capture distance (the
/// SMLib fork's `SmProtoVertex::GetContainmentRadius`, split out of `ContainsPoint`).
#[must_use]
pub fn proto_vertex_containment_radius<O: ClassObject + 'static>(
    mgr: &ProtoTopologyManager<O>,
    pv: &ProtoVertex,
) -> f64 {
    // m_dTol >= Local object Tols. Takes precedence over CaptureDistance [B673]
    max2(pv.raw_tolerance(), proto_vertex_capture_distance(mgr))
}

/// `SmProtoVertex::ContainsPoint`: whether `position` is within
/// [`proto_vertex_containment_radius`] of the proto vertex's position.
#[must_use]
pub fn proto_vertex_contains_point<O: ClassObject + 'static>(
    mgr: &ProtoTopologyManager<O>,
    pv: &ProtoVertex,
    position: Point3,
) -> bool {
    pv.position()
        .closer_than(proto_vertex_containment_radius(mgr, pv), position)
}
