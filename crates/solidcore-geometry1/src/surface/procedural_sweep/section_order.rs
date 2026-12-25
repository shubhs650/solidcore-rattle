// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::section_order` has in this crate, besides all that the crates below have under this name.


pub mod cylinder_slab;
pub use cylinder_slab::{slab_cylinder_band, CylinderSlab};
use crate::blend::fillet_section::interval::box3::{
    boxed, cross, dot, norm, scale as scale_box, subtract, Box3,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::error::{Result, SolidError};
use crate::kernel::CancelToken;
use crate::math::Vec3;
