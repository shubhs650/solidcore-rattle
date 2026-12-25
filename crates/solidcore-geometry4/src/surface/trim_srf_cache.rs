// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::trim_srf_cache` has in this crate, besides all that the crates below have under this name.


use std::sync::Arc;
use crate::curve::curve_cache::CurveCacheOptions;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::tree::{NodeClass, NodeData, NodeId, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface_cache::p1::{self as sc, FaceContainment, SurfaceCacheOptions};
use crate::surface::surface_cache::BezierAux2d;
use crate::surface::surface_cache::SurfaceCacheState;

/// `SmTrimSrfCache_TYPE` (`SURF_BASE_TYPE + 120`).
pub const TYPE: i64 = 15120;

/// `SmTrimSrfCache::GetTypeString`.
pub const TYPE_STRING: &str = "SmTrimSrfCache_TYPE";

/// `SM_ZONE_TOL_3D`.
pub const ZONE_TOL_3D: f64 = crate::geom::tol::ZONE_TOL_3D;

/// `SM_SS_UMIN`.
pub const SS_UMIN: u64 = 1;
/// `SM_SS_VMIN`.
pub const SS_VMIN: u64 = 2;
/// `SM_SS_UMAX`.
pub const SS_UMAX: u64 = 4;
/// `SM_SS_VMAX`.
pub const SS_VMAX: u64 = 8;
/// `SM_SS_NONE`.
pub const SS_NONE: u64 = 0;

/// `SM_PC_UNKNOWN` (`SmPointClassificationType`).
pub const POINT_CLASS_UNKNOWN: i32 = 100;
/// `SM_PC_FACE`.
pub const POINT_CLASS_FACE: i32 = 102;
/// `SM_PC_EDGE`.
pub const POINT_CLASS_EDGE: i32 = 103;
/// `SM_PC_VERTEX`.
pub const POINT_CLASS_VERTEX: i32 = 104;

pub const OP_CLASSIFY: &str = "surface::trim_srf_cache::TrimSrfCache::point_classify";
pub const OP_EU: &str = "surface::trim_srf_cache::TrimSrfCache::implant_edgeuse";
pub const OP_VU: &str = "surface::trim_srf_cache::TrimSrfCache::implant_vertexuse";
pub const OP_GET_TREE: &str = "surface::trim_srf_cache::TrimSrfCache::get_tree_with_face";
pub const OP_BUILD: &str = "surface::trim_srf_cache::TrimSrfCache::build_tree_with_face";

/// `SmTrimSrfCache::IsKindOf`: the trimmed surface cache or a base type.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == TYPE || sc::is_kind_of(t)
}

pub fn invalid(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::InvalidInput { operation, reason }
}

/// What `ImplantVertexuse` reads from the vertex use (see the module deviations).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VertexuseInput<O> {
    /// The vertex use (stored in the node vertex lists).
    pub vertexuse: O,
    /// `SmVertexuse::ComputeUVPoint`.
    pub uv_point: Point2,
    /// `GetVertex()->GetTolerance()`.
    pub vertex_tolerance: f64,
}

/// What `ImplantEdgeuse` reads from the edge use, transferred into the cache for
/// later child reimplantation without copying the curve.
#[derive(Debug)]
pub struct EdgeuseInput<O> {
    /// The edge use stored in the node lists.
    pub edgeuse: O,
    /// The exact `GetUVTrimCurve()` geometry; `None` preserves the native null error.
    pub uv_trim_curve: Option<BSplineCurve>,
    /// The zone tolerance of the edge reached through the curve's owning edge use.
    /// Supply `Some` for an owned UV curve, resolved from its actual B-rep; `None`
    /// is only for an ownerless standalone curve and retains the system tolerance.
    pub owner_zone_tol_3d: Option<f64>,
}

/// Exact UV input and its resolved owner context, retained together across
/// subdivision and handle mapping.
#[derive(Debug, Clone)]
pub struct EdgeuseGeometry {
    pub curve: BSplineCurve,
    pub owner_zone_tol_3d: Option<f64>,
}
