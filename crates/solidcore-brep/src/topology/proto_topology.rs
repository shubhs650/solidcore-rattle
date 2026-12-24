// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry::topology::proto_topology::*;

pub mod p1;
pub mod p2;
pub mod p3;

pub use p1::{
    DeclaredContact, EdgeDefId, EdgeDefinition, OwningRecords, OwningTopology, ProtoEdge,
    ProtoEdgeId, ProtoFace, ProtoFaceId, ProtoGeometry, ProtoTopologyManager, ProtoVertex,
    ProtoVertexId, SeamStraddle, VertexDefId, VertexDefinition,
};
pub use p2::ProtoBrep;
