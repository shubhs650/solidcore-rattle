// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::blend_corner::*;
pub(crate) use ::solidcore_geometry2::blend::blend_corner::*;
pub(crate) use ::solidcore_geometry3::blend::blend_corner::*;
pub(crate) use ::solidcore_geometry5::blend::blend_corner::*;
pub(crate) use ::solidcore_geometry7::blend::blend_corner::*;
pub(crate) use ::solidcore_geometry10::blend::blend_corner::*;

pub mod event;
pub(crate) mod mixed {
    pub(crate) use ::solidcore_geometry1::blend::blend_corner::mixed::*;
    pub(crate) use ::solidcore_geometry2::blend::blend_corner::mixed::*;
    pub(crate) use ::solidcore_geometry3::blend::blend_corner::mixed::*;
    pub(crate) mod algebra {
        pub(crate) use ::solidcore_geometry1::blend::blend_corner::mixed::algebra::*;
        pub(crate) use ::solidcore_geometry2::blend::blend_corner::mixed::algebra::*;
        pub(crate) use ::solidcore_geometry3::blend::blend_corner::mixed::algebra::*;
    }
}
pub(crate) mod on_face {
    pub(crate) use ::solidcore_geometry5::blend::blend_corner::on_face::*;
    pub(crate) use ::solidcore_geometry7::blend::blend_corner::on_face::*;
    pub(crate) use ::solidcore_geometry10::blend::blend_corner::on_face::*;
}
pub mod patch;
pub mod proved_trim;
pub mod tight_spec;
