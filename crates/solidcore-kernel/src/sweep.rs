// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::sweep::*;
pub use ::solidcore_geometry5::sweep::*;
pub use ::solidcore_geometry6::sweep::*;
pub use ::solidcore_geometry7::sweep::*;
pub use ::solidcore_geometry10::sweep::*;
pub use ::solidcore_brep2::sweep::*;
pub use ::solidcore_brep3::sweep::*;
pub use ::solidcore_brep4::sweep::*;
pub use ::solidcore_brep5::sweep::*;
pub use ::solidcore_brep7::sweep::*;

pub mod analytic_revolution;
pub mod rotational_sweep_geometry;
pub mod section_blend {
    pub use ::solidcore_geometry4::sweep::section_blend::*;
    pub use ::solidcore_geometry5::sweep::section_blend::*;
    pub use ::solidcore_geometry6::sweep::section_blend::*;
    pub use ::solidcore_geometry7::sweep::section_blend::*;
    pub use ::solidcore_geometry10::sweep::section_blend::*;
}
pub mod skin_ends;
pub mod topology_sweep;
pub mod trans_sweep_geometry;
