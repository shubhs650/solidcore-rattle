// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_standard_solver` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_standard_solver::*;
pub use ::solidcore_blend3::blend::fillet_standard_solver::*;

pub mod p1;
pub mod p2;
pub mod surface_surface {
    pub use ::solidcore_blend1::blend::fillet_standard_solver::surface_surface::*;
    pub use ::solidcore_blend3::blend::fillet_standard_solver::surface_surface::*;
}
pub mod touch_circle;
