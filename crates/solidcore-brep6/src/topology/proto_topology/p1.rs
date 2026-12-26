// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::proto_topology::p1::*;
pub(crate) use ::solidcore_brep1::topology::proto_topology::p1::*;
pub(crate) use ::solidcore_brep3::topology::proto_topology::p1::*;
pub(crate) use ::solidcore_brep4::topology::proto_topology::p1::*;
pub(crate) use ::solidcore_brep5::topology::proto_topology::p1::*;

pub(crate) mod api_transform {
    pub(crate) use ::solidcore_brep4::topology::proto_topology::p1::api_transform::*;
    pub(crate) use ::solidcore_brep5::topology::proto_topology::p1::api_transform::*;
}
pub(crate) mod owning_topology {
    pub(crate) use ::solidcore_geometry1::topology::proto_topology::p1::owning_topology::*;
    pub(crate) use ::solidcore_brep1::topology::proto_topology::p1::owning_topology::*;
}
pub mod proto;

pub(crate) use assembly::{Assembly, AssemblyInstance};
pub(crate) use copy_brep_map::CopyBrepMap;
pub(crate) use owning_topology::{destroy_topology, OwningRecords, OwningTopology};
pub(crate) use proto::DeclaredContact;
pub(crate) use proto::EdgeDefId;
pub(crate) use proto::EdgeDefinition;
pub(crate) use proto::ProtoEdge;
pub(crate) use proto::ProtoEdgeId;
pub(crate) use proto::ProtoFace;
pub(crate) use proto::ProtoFaceId;
pub use proto::ProtoGeometry;
pub(crate) use proto::ProtoTopology;
pub(crate) use proto::ProtoTopologyManager;
pub(crate) use proto::ProtoVertex;
pub(crate) use proto::ProtoVertexId;
pub(crate) use proto::SeamStraddle;
pub(crate) use proto::VertexDefId;
pub(crate) use proto::VertexDefinition;
