// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::proto_topology::*;
pub(crate) use ::solidcore_brep1::topology::proto_topology::*;
pub(crate) use ::solidcore_brep3::topology::proto_topology::*;
pub(crate) use ::solidcore_brep4::topology::proto_topology::*;
pub(crate) use ::solidcore_brep5::topology::proto_topology::*;

pub mod p1;
pub mod p2;
pub mod p3;

pub(crate) use p1::DeclaredContact;
pub(crate) use p1::EdgeDefId;
pub(crate) use p1::EdgeDefinition;
pub(crate) use p1::OwningRecords;
pub(crate) use p1::OwningTopology;
pub(crate) use p1::ProtoEdge;
pub(crate) use p1::ProtoEdgeId;
pub(crate) use p1::ProtoFace;
pub(crate) use p1::ProtoFaceId;
pub use p1::ProtoGeometry;
pub(crate) use p1::ProtoTopologyManager;
pub(crate) use p1::ProtoVertex;
pub(crate) use p1::ProtoVertexId;
pub(crate) use p1::SeamStraddle;
pub(crate) use p1::VertexDefId;
pub(crate) use p1::VertexDefinition;
pub use p2::ProtoBrep;
