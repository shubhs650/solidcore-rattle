// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::primitive::*;
pub(crate) use ::solidcore_geometry5::primitive::*;
pub(crate) use ::solidcore_geometry10::primitive::*;
pub(crate) use ::solidcore_brep2::primitive::*;
pub(crate) use ::solidcore_brep3::primitive::*;
pub(crate) use ::solidcore_brep4::primitive::*;
pub(crate) use ::solidcore_brep5::primitive::*;
pub(crate) use ::solidcore_brep7::primitive::*;

pub(crate) mod api_curves {
    pub(crate) use ::solidcore_base::primitive::api_curves::*;
    pub(crate) use ::solidcore_geometry5::primitive::api_curves::*;
    pub(crate) use ::solidcore_geometry10::primitive::api_curves::*;
}
pub mod api_primitives;
pub mod api_surface_ops;
pub mod api_trim_ops;
pub mod primitive_creation;
