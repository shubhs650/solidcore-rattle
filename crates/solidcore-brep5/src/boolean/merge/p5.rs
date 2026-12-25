// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p5` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::boolean::merge::p1::{self, VertexCopy};
use crate::boolean::merge::p2::{self, MergeContext, TopologyCopy};
use crate::boolean::topology_intersector::p1::Relations;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::geom::context::{Context, MarkType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO};
use crate::topology::brep::p4::{self, DeleteEnv};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::topology_traverser::{collect_wire_edges, Entity, Marks};
use crate::topology::{
    edge, face, vertex, vertexuse, Brep, EdgeId, EdgeuseId, RegionId, ShellId, VertexId,
};

pub const OP: &str = "boolean::merge::p5::process_wires_and_shell_vertices";

/// The region a point classified to, and whether it is void (`pRegion->IsVoid()` as a
/// C++ condition: `UNSURE` is non-zero).
pub struct LocatedRegion {
    pub id: RegionId,
    pub is_void: bool,
}

/// The deletion environment over the caller-owned records, attributes and primary
/// identities of `copy`.
pub fn delete_env<'a>(copy: &'a mut VertexCopy<'_>) -> DeleteEnv<'a> {
    DeleteEnv {
        records: &mut *copy.records,
        attributes: &mut *copy.attributes,
        key_of: copy.destination_key,
        context: None,
    }
}

pub fn midpoint(k: &Kernel, b: &Brep, id: EdgeId) -> Result<Point3> {
    let edge = b.edge(id)?;
    let curve = edge
        .curve
        .as_ref()
        .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::EdgeWithoutCurve))?;
    curve.evaluate_point(k, edge.interval.evaluate(0.5))
}

pub fn removes_primary(operation: BooleanOperation) -> bool {
    matches!(
        operation,
        BooleanOperation::Union
            | BooleanOperation::Intersection
            | BooleanOperation::Difference
            | BooleanOperation::Slice
    )
}

pub fn remove_in_region(operation: BooleanOperation, is_void: bool) -> bool {
    (matches!(
        operation,
        BooleanOperation::Union | BooleanOperation::Difference | BooleanOperation::Slice
    ) && !is_void)
        || (operation == BooleanOperation::Intersection && is_void)
}

pub fn keep_other(operation: BooleanOperation, is_void: bool) -> bool {
    match operation {
        BooleanOperation::Union => is_void,
        BooleanOperation::Difference | BooleanOperation::Slice | BooleanOperation::Intersection => {
            !is_void
        }
        BooleanOperation::ExclusiveOr
        | BooleanOperation::Merge
        | BooleanOperation::PartialMerge => true,
        _ => false,
    }
}

/// The kernels of the wire stage: the primary kernel reads the primary marks, the
/// other kernel the other marks, and an other-operand edge is merged (`MergeEdge`)
/// with the primary kernel and notified through the source context.
pub trait StageKernels {
    fn primary(&self) -> &Kernel;
    fn other(&self) -> &Kernel;
    /// `SmBrep::DeleteEdge(edge)` on the primary B-rep, notified through the
    /// primary kernel's context and the copy's records, attributes and identities.
    fn delete_edge(&mut self, brep: &mut Brep, edge: EdgeId) -> Result<()>;
    /// `SmBrep::DeleteVertex(vertex)` on the primary B-rep (as `delete_edge`).
    fn delete_vertex(&mut self, brep: &mut Brep, vertex: VertexId) -> Result<()>;
    fn merge_edge(
        &mut self,
        brep: &mut Brep,
        other: &mut Brep,
        relations: &mut Relations,
        edgeuse: Option<EdgeuseId>,
        region: RegionId,
    ) -> Result<()>;
}
