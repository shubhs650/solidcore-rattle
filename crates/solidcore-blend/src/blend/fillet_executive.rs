// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_executive::*;
pub use ::solidcore_blend2::blend::fillet_executive::*;
pub use ::solidcore_blend3::blend::fillet_executive::*;
pub use ::solidcore_blend4::blend::fillet_executive::*;
pub use ::solidcore_blend5::blend::fillet_executive::*;
pub use ::solidcore_blend6::blend::fillet_executive::*;
pub use ::solidcore_blend7::blend::fillet_executive::*;

pub mod api;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod session;
pub use solidcore_kernel::blend::fillet_executive::supported;
pub mod topology_changes;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::{FilletLaw, FilletLawKind};
pub use p3::{FitKind, FitSize, NoRoomReason};
