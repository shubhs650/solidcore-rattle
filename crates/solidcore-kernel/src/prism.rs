// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::prism::*;
pub use ::solidcore_geometry2::prism::*;
pub use ::solidcore_geometry3::prism::*;
pub use ::solidcore_geometry4::prism::*;
pub use ::solidcore_geometry5::prism::*;
pub use ::solidcore_geometry6::prism::*;
pub use ::solidcore_geometry7::prism::*;
pub use ::solidcore_geometry9::prism::*;
pub use ::solidcore_geometry10::prism::*;
pub use ::solidcore_brep2::prism::*;
pub use ::solidcore_brep5::prism::*;
pub use ::solidcore_brep7::prism::*;
pub use ::solidcore_brep8::prism::*;

pub mod inset;
pub mod measure;
pub mod profile;
pub mod read {
    pub use ::solidcore_geometry4::prism::read::*;
    pub use ::solidcore_geometry5::prism::read::*;
    pub use ::solidcore_geometry6::prism::read::*;
    pub use ::solidcore_geometry10::prism::read::*;
    pub use ::solidcore_brep8::prism::read::*;
}
