// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch::p2` has in this crate, besides all that the crates below have under this name.


use super::p1::sort_by_param;
use super::p1::AdvancedStitch;
use super::p1::DefaultStitchCallback;
use super::p1::SplitReason;
use crate::curve::curve::Curve;
use crate::error::heal::HealFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::NotifyOperation;
use crate::geom::tol::{update_object_tolerance, within_contact_tol, zone_tol3d, TopologyToUpdate};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, BIG_DOUBLE, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::brep::p1::{self as bp1, SetRegionVoidType};
use crate::topology::brep::p6::{every_shell_closed, InfiniteHalf};
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, RegionId, ShellId, VertexId};
use crate::{Result, SolidError};

pub const OP: &str = "heal::stitch::p2";

/// A null pointer upstream dereferences (undefined behaviour there).
pub fn deref(what: &'static str) -> SolidError {
    SolidError::invalid_input(OP, what)
}

/// A defect ([`HealFailure::Defect`]) with the status `SM_ERR` of the `SE(SM_ERR)` it
/// replaces.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    Failure::new(OP, HealFailure::Defect { why }).into_error()
}

/// The edge's curve; upstream dereferences a null curve pointer.
pub fn curve_of(b: &Brep, e: EdgeId) -> Result<&Curve> {
    edge::curve(b, e)?.ok_or_else(|| deref("edge without curve"))
}

/// Which of `DoStitching`'s optional min-gap outputs the caller asks for
/// (`pdMinUnstitchedVertGap` / `pdMinUnstitchedEdgeGap` non-null).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MinGapRequest {
    /// Report the smallest gap between vertices that were not glued.
    pub vertex: bool,
    /// Report the smallest gap between edges that were not glued (also makes the
    /// midpoint drop collect every solution).
    pub edge: bool,
}

/// The result of [`Stitch::do_stitching`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stitching {
    /// Number of edge glue attempts (`rlStitchedEdges`).
    pub stitched_edges: u64,
    /// Number of lamina edges left (`rlLaminaEdges`).
    pub lamina_edges: u64,
    /// Max gap between coincident vertices considered for gluing (`rdMaxVertexGap`).
    pub max_vertex_gap: f64,
    /// Max gap between coincident edges considered for gluing (`rdMaxEdgeGap`).
    pub max_edge_gap: f64,
    /// Min gap between vertices that were not glued, when requested.
    pub min_unstitched_vert_gap: Option<f64>,
    /// Min gap between edges that were not glued, when requested.
    pub min_unstitched_edge_gap: Option<f64>,
}

/// What the stitcher closed, as the entities it glued (solidcore#2975).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ClosedGapKind {
    /// A vertex pair glued into the kept vertex.
    Vertex {
        /// The vertex the glue kept.
        kept: VertexId,
        /// The vertex the glue deleted.
        deleted: VertexId,
    },
    /// An edge pair glued into the kept edge.
    Edge {
        /// The edge the glue kept.
        kept: EdgeId,
        /// The edge the glue deleted.
        deleted: EdgeId,
    },
    /// A vertex pair one edge was squeezed into (the kept vertex stays).
    Squeezed {
        /// The vertex the squeeze kept.
        kept: VertexId,
        /// The vertex the squeeze closed over.
        deleted: VertexId,
    },
    /// A vertex dropped onto an edge and split there, with the vertex its split created.
    Split {
        /// The edge the vertex was dropped onto and split.
        edge: EdgeId,
        /// The vertex the split created.
        created: VertexId,
    },
}

/// A closure's certified geometry bound and tolerance accounting (solidcore#2975).
/// The bound includes floating-point rounding. For edges it bounds both directed
/// Hausdorff distances via an endpoint-to-endpoint parameter correspondence; it
/// need not be the tightest Hausdorff bound. Unsupported enclosures return an
/// error from the reporting operation, never a sampled estimate as a certificate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosedGap {
    /// What the stitcher closed.
    pub kind: ClosedGapKind,
    /// Certified upper bound on the gap, in model units. A squeeze bounds the
    /// whole removed curve's distance to the kept point; a split bounds the source
    /// point's distance to the original curve at the split parameter.
    pub gap: f64,
    /// Upper bound on `max(tolerance_after - tolerance_before, 0)`, rounded up.
    /// Exactly zero when the surviving entity's stored tolerance did not grow.
    pub growth: f64,
    /// The surviving entity's own stored tolerance before this closure. For a
    /// split this is the new vertex's tolerance before its explicit adjustment.
    pub tolerance_before: f64,
    /// The surviving entity's stored tolerance after this closure.
    pub tolerance_after: f64,
}
