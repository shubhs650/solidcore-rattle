// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::topology::proto_topology::p1::*;

pub mod api_transform;
pub mod assembly;
pub mod proto;

pub use assembly::{Assembly, AssemblyInstance};
pub use copy_brep_map::CopyBrepMap;
pub use owning_topology::{destroy_topology, OwningRecords, OwningTopology};
pub use proto::DeclaredContact;
pub use proto::EdgeDefId;
pub use proto::ProtoEdge;
pub use proto::ProtoEdgeId;
pub use proto::ProtoFace;
pub use proto::ProtoFaceId;
pub use proto::ProtoTopology;
pub use proto::ProtoVertex;
pub use proto::ProtoVertexId;
pub use proto::SeamStraddle;
pub use proto::VertexDefId;
pub use proto::VertexDefinition;
