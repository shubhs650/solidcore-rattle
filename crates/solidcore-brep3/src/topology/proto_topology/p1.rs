// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::proto_topology::p1::*;
pub(crate) use ::solidcore_brep1::topology::proto_topology::p1::*;

pub(crate) mod owning_topology {
    pub(crate) use ::solidcore_geometry1::topology::proto_topology::p1::owning_topology::*;
    pub(crate) use ::solidcore_brep1::topology::proto_topology::p1::owning_topology::*;
}
pub mod proto;
pub(crate) use copy_brep_map::CopyBrepMap;
pub(crate) use owning_topology::{destroy_topology, OwningRecords, OwningTopology};
pub use proto::DeclaredContact;
pub(crate) use proto::EdgeDefId;
pub use proto::ProtoEdge;
pub(crate) use proto::ProtoEdgeId;
pub use proto::ProtoFace;
pub(crate) use proto::ProtoFaceId;
pub use proto::ProtoVertex;
pub(crate) use proto::ProtoVertexId;
pub use proto::SeamStraddle;
pub(crate) use proto::VertexDefId;
pub use proto::VertexDefinition;
