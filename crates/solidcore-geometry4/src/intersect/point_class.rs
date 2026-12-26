// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::point_class::*;
pub(crate) use ::solidcore_geometry3::intersect::point_class::*;

use crate::error::intersect::IntersectFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::{FACE_TYPE, SPACE_BEND_TYPE, SPACE_UNBEND_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject};
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::UNINIT_TOL;
use crate::geom::tol::ZONE_TOL_3D;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::NoObject;
use crate::topology::edge;
use crate::topology::edgeuse;
use crate::topology::face;
use crate::topology::loopuse;
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::FaceId;
pub const OP_FIND: &str = "intersect::point_class::PointClassification::find_obj_point_3d";
pub const OP_MERGE: &str = "intersect::point_class::PointClassification::merge_into_object";
pub const OP_GEOMETRY: &str = "intersect::point_class::ClassGeometry";

/// Which operand of [`PointClassification::combine`] takes precedence (upstream
/// returns a reference to it).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Precedence {
    /// `*this`: the classification `combine` was called on.
    This,
    /// `crPointClass`: the argument.
    Other,
}

/// The topology created by [`PointClassification::merge_into_object`]
/// (`pOptNewEdges`, `pOptNewVertices`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MergeOutputs<O> {
    /// The two edges from splitting an edge (one reused, one new).
    pub new_edges: Vec<O>,
    /// The new vertex, if any.
    pub new_vertices: Vec<O>,
}

/// The position, tolerance and exactness of a merged vertex.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MergedVertex {
    pub position: Point3,
    pub zone_tol_3d: f64,
    pub exact: bool,
}

/// The tail of `MergeIntoObject`: the vertex position (and tolerance) whose local
/// neighbourhood includes both the vertex's (`v_point`, `v_zone_tol_3d`) and the
/// source point's (`src_point`, `src_zone_tol_3d`), with the smallest tolerance.
pub fn merge_vertex_neighborhood(
    src_point: Point3,
    src_zone_tol_3d: f64,
    v_point: Point3,
    v_zone_tol_3d: f64,
    scaled_zero: f64,
) -> MergedVertex {
    let mut gap_3d = v_point - src_point;
    let gap_size = gap_3d.length();

    // TRUE = vertex is representing just one point location
    let exact = gap_size < scaled_zero;

    let (position, zone_tol_3d) = if gap_size < scaled_zero {
        // use VertexPt and max ZoneTol3d
        (v_point, max2(src_zone_tol_3d, v_zone_tol_3d))
    } else if src_zone_tol_3d >= v_zone_tol_3d + gap_size {
        // use SrcPt location and ZoneTol3d
        (src_point, src_zone_tol_3d)
    } else if v_zone_tol_3d >= src_zone_tol_3d + gap_size {
        // use VertexPt location and ZoneTol3d
        (v_point, v_zone_tol_3d)
    } else {
        // place final vertex location to minimize final ZoneTol3d size while making
        // final local neighborhood include both input local neighborhoods
        gap_3d /= gap_size;
        (
            0.5 * (src_point - src_zone_tol_3d * gap_3d + v_point + v_zone_tol_3d * gap_3d),
            0.5 * (src_zone_tol_3d + gap_size + v_zone_tol_3d),
        )
    };
    MergedVertex {
        position,
        zone_tol_3d,
        exact,
    }
}

/// `SmVertex::GetPoint`.
pub fn vertex_point<O>(_vertex: O) -> Result<Point3> {
    // DISPATCH GAP: SmVertex::GetPoint (topology.vertex, green)
    // Proof (unreachable): adapter-less free fn used only by
    // PointClassification::merge_into_object (Vertex arm); library callers use the
    // B-rep-carrying variants (merge_into_brep, Mutable); 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmVertex::GetPoint",
        "topology.vertex",
    ))
}

/// `SmVertex::SetPoint`.
pub fn set_vertex_point<O>(_vertex: O, _point: Point3) -> Result<()> {
    // DISPATCH GAP: SmVertex::SetPoint (topology.vertex, green)
    // Proof (unreachable): adapter-less free fn used only by
    // PointClassification::merge_into_object (Vertex arm); library callers use the
    // B-rep-carrying variants (merge_into_brep, Mutable); 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmVertex::SetPoint",
        "topology.vertex",
    ))
}

/// `SmVertex::SetTolerance(zone_tol_3d)` (defaults `bUpdateOnlyIfLarger = TRUE`, ...).
pub fn set_vertex_tolerance<O>(_vertex: O, _zone_tol_3d: f64) -> Result<()> {
    // DISPATCH GAP: SmVertex::SetTolerance (topology.vertex, green)
    // Proof (unreachable): adapter-less free fn used only by
    // PointClassification::merge_into_object (Vertex arm); library callers use the
    // B-rep-carrying variants (merge_into_brep, Mutable); 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmVertex::SetTolerance",
        "topology.vertex",
    ))
}

/// `SmVertex::SetExact`.
pub fn set_vertex_exact<O>(_vertex: O, _exact: bool) -> Result<()> {
    // DISPATCH GAP: SmVertex::SetExact (topology.vertex, green)
    // Proof (unreachable): adapter-less free fn used only by
    // PointClassification::merge_into_object (Vertex arm); library callers use the
    // B-rep-carrying variants (merge_into_brep, Mutable); 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmVertex::SetExact",
        "topology.vertex",
    ))
}

/// `SmTol::GetScaledZero(const SmVertex&)`.
pub fn vertex_scaled_zero<O>(_vertex: O) -> Result<f64> {
    // DISPATCH GAP: SmTol::GetScaledZero(const SmVertex&) (SmVertex::GetPoint;
    // topology.vertex, green)
    // Proof (unreachable): adapter-less free fn used only by
    // PointClassification::merge_into_object (Vertex arm); library callers use the
    // B-rep-carrying variants (merge_into_brep, Mutable); 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmVertex::GetPoint",
        "topology.vertex",
    ))
}

/// `SmTol::GetZoneTol3d(const SmVertex*)`.
pub fn vertex_tolerance<O>(_vertex: O) -> Result<f64> {
    // DISPATCH GAP: SmVertex::GetTolerance (topology.vertex, green)
    // Proof (unreachable): adapter-less free fn used only by
    // PointClassification::merge_into_object (Vertex arm); library callers use the
    // B-rep-carrying variants (merge_into_brep, Mutable); 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmVertex::GetTolerance",
        "topology.vertex",
    ))
}

/// A handle whose entity is not of the handle's kind (upstream's unchecked cast).
pub const fn wrong_entity(op: &'static str) -> SolidError {
    SolidError::invalid_input(op, "topology handle resolves to an entity of another kind")
}

// ---- helpers ----------------------------------------------------------------------

pub fn unresolved(op: &'static str) -> SolidError {
    SolidError::invalid_input(op, "classification object handle does not resolve")
}

/// The classification has no object, or none of its class's kind (upstream's `NER` on
/// `m_pObject` or its cast): the caller's classification (rule 9), `SM_ERR_NULL_POINTER`.
pub fn no_object(op: &'static str) -> SolidError {
    SolidError::intersect(op, IntersectFailure::NoClassObject)
}

/// A face of the caller's body with no surface (rule 9; upstream's `NER`,
/// `SM_ERR_NULL_POINTER`).
pub fn no_surface(op: &'static str) -> SolidError {
    SolidError::intersect(op, IntersectFailure::FaceWithoutSurface)
}

/// An edge of the caller's body with no curve (rule 9; upstream's `NER`,
/// `SM_ERR_NULL_POINTER`).
pub fn no_curve(op: &'static str) -> SolidError {
    SolidError::intersect(op, IntersectFailure::EdgeWithoutCurve)
}

/// An edge use with no edge: a link the kernel keeps on every edge use (upstream's `NER`,
/// `SM_ERR_NULL_POINTER`).
pub fn edge_use_without_edge(op: &'static str) -> SolidError {
    Failure::new(
        op,
        IntersectFailure::Defect {
            why: "the edge use has no edge, a link the kernel sets when it makes the use",
        },
    )
    .with_status(SM_ERR_NULL_POINTER)
    .into_error()
}
