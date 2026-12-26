// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_corner::*;
pub use ::solidcore_blend2::blend::fillet_corner::*;
pub use ::solidcore_blend3::blend::fillet_corner::*;
pub use ::solidcore_blend4::blend::fillet_corner::*;

pub use solidcore_kernel::blend::fillet_corner::g1;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod topology;
