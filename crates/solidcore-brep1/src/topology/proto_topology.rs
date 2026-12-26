// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::proto_topology::*;

pub mod p1;

pub use p1::OwningRecords;
pub use p1::OwningTopology;
