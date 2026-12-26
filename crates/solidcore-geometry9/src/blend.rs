// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::*;
pub(crate) use ::solidcore_geom::blend::*;
pub(crate) use ::solidcore_geometry1::blend::*;
pub(crate) use ::solidcore_geometry2::blend::*;
pub(crate) use ::solidcore_geometry3::blend::*;
pub(crate) use ::solidcore_geometry4::blend::*;
pub(crate) use ::solidcore_geometry5::blend::*;
pub(crate) use ::solidcore_geometry6::blend::*;
pub(crate) use ::solidcore_geometry7::blend::*;
pub(crate) use ::solidcore_geometry8::blend::*;

pub(crate) mod blend_corner {
    pub(crate) use ::solidcore_geometry1::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry2::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry3::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry5::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry7::blend::blend_corner::*;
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
    }
}
pub(crate) mod blend_setback {
    pub(crate) use ::solidcore_geometry4::blend::blend_setback::*;
    pub(crate) use ::solidcore_geometry5::blend::blend_setback::*;
    pub(crate) use ::solidcore_geometry6::blend::blend_setback::*;
    pub(crate) mod qp {
        pub(crate) use ::solidcore_geometry4::blend::blend_setback::qp::*;
        pub(crate) use ::solidcore_geometry5::blend::blend_setback::qp::*;
    }
}
pub mod fillet_exact;
pub mod fillet_law;
pub mod fillet_section;
pub(crate) mod foot_blend {
    pub(crate) use ::solidcore_geometry1::blend::foot_blend::*;
    pub(crate) use ::solidcore_geometry4::blend::foot_blend::*;
    pub(crate) use ::solidcore_geometry6::blend::foot_blend::*;
}
pub(crate) mod round_room {
    pub(crate) use ::solidcore_base::blend::round_room::*;
    pub(crate) use ::solidcore_geometry1::blend::round_room::*;
}
