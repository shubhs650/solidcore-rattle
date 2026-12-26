// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::heal::*;
pub use ::solidcore_geometry1::heal::*;
pub use ::solidcore_geometry4::heal::*;
pub use ::solidcore_geometry6::heal::*;
pub use ::solidcore_geometry7::heal::*;
pub use ::solidcore_geometry8::heal::*;
pub use ::solidcore_brep1::heal::*;
pub use ::solidcore_brep2::heal::*;
pub use ::solidcore_brep3::heal::*;
pub use ::solidcore_brep4::heal::*;
pub use ::solidcore_brep5::heal::*;
pub use ::solidcore_brep6::heal::*;
pub use ::solidcore_brep7::heal::*;

pub mod bad_gaps;
pub mod coincident_edges {
    pub use ::solidcore_brep5::heal::coincident_edges::*;
    pub use ::solidcore_brep7::heal::coincident_edges::*;
}
pub mod curve_cusps;
pub mod face_props;
pub mod gap;
pub mod heal_data;
pub mod partial_coincidence;
pub mod periodic_seams;
pub mod stitch;
pub mod tolerance_defects;
