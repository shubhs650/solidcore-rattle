// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::topology::proto_topology::*;

pub mod p1;
pub mod p2;
pub mod p3;

pub use p1::DeclaredContact;
pub use p1::EdgeDefId;
pub use p1::EdgeDefinition;
pub use p1::OwningRecords;
pub use p1::OwningTopology;
pub use p1::ProtoEdge;
pub use p1::ProtoEdgeId;
pub use p1::ProtoFace;
pub use p1::ProtoFaceId;
pub use p1::ProtoTopologyManager;
pub use p1::ProtoVertex;
pub use p1::ProtoVertexId;
pub use p1::SeamStraddle;
pub use p1::VertexDefId;
pub use p1::VertexDefinition;
