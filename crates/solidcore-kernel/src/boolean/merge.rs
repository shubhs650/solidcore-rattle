// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::boolean::merge::*;
pub use ::solidcore_brep4::boolean::merge::*;
pub use ::solidcore_brep5::boolean::merge::*;
pub use ::solidcore_brep6::boolean::merge::*;
pub use ::solidcore_brep7::boolean::merge::*;
pub use ::solidcore_brep8::boolean::merge::*;

pub mod coincident_edges;
pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;

pub use p1::MergeOptions;
