// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::topology::proto_topology::p1::*;

pub mod proto;

pub use assembly::{Assembly, AssemblyInstance};
pub use copy_brep_map::CopyBrepMap;
pub use owning_topology::{destroy_topology, OwningRecords, OwningTopology};
pub use proto::{
    DeclaredContact, EdgeDefId, EdgeDefinition, ProtoEdge, ProtoEdgeId, ProtoFace, ProtoFaceId,
    ProtoGeometry, ProtoTopology, ProtoTopologyManager, ProtoVertex, ProtoVertexId, SeamStraddle,
    VertexDefId, VertexDefinition,
};
