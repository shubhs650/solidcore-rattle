// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::query::face::*;
pub use ::solidcore_geometry4::query::face::*;
pub use ::solidcore_geometry6::query::face::*;
pub use ::solidcore_geometry8::query::face::*;
pub use ::solidcore_brep1::query::face::*;
pub use ::solidcore_brep2::query::face::*;
pub use ::solidcore_brep3::query::face::*;
pub use ::solidcore_brep5::query::face::*;
pub use ::solidcore_brep6::query::face::*;

pub mod bounds_memo {
    pub use ::solidcore_geometry4::query::face::bounds_memo::*;
    pub use ::solidcore_geometry6::query::face::bounds_memo::*;
    pub use ::solidcore_brep1::query::face::bounds_memo::*;
}
pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;

// Supported public paths; numbered modules are implementation partitions.
pub use bounds_memo::key_of_face;
pub use p1::{calculate_bounding_box, calculate_shell_bounding_box};
