// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::proto_topology::p1::*;

pub mod copy_brep_map;
pub mod owning_topology;
pub use copy_brep_map::CopyBrepMap;
pub use owning_topology::{destroy_topology, OwningRecords, OwningTopology};
