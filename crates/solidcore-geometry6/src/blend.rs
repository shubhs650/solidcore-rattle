// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::*;
pub(crate) use ::solidcore_geom::blend::*;
pub(crate) use ::solidcore_geometry1::blend::*;
pub(crate) use ::solidcore_geometry2::blend::*;
pub(crate) use ::solidcore_geometry3::blend::*;
pub(crate) use ::solidcore_geometry4::blend::*;
pub(crate) use ::solidcore_geometry5::blend::*;

pub(crate) mod blend_corner {
    pub(crate) use ::solidcore_geometry1::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry2::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry3::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry5::blend::blend_corner::*;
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
}
pub mod blend_setback;
pub mod fillet_exact;
pub(crate) mod fillet_law {
    pub(crate) use ::solidcore_geometry3::blend::fillet_law::*;
    pub(crate) use ::solidcore_geometry5::blend::fillet_law::*;
    pub(crate) mod radii {
        pub(crate) use ::solidcore_geometry3::blend::fillet_law::radii::*;
        pub(crate) use ::solidcore_geometry5::blend::fillet_law::radii::*;
    }
}
pub mod fillet_section;
pub mod foot_blend;
pub(crate) mod round_room {
    pub(crate) use ::solidcore_base::blend::round_room::*;
    pub(crate) use ::solidcore_geometry1::blend::round_room::*;
}
