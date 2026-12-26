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
pub(crate) use ::solidcore_geometry9::blend::*;
pub(crate) use ::solidcore_geometry10::blend::*;
pub(crate) use ::solidcore_brep1::blend::*;
pub(crate) use ::solidcore_brep2::blend::*;
pub(crate) use ::solidcore_brep3::blend::*;
pub(crate) use ::solidcore_brep4::blend::*;
pub(crate) use ::solidcore_brep5::blend::*;
pub(crate) use ::solidcore_brep6::blend::*;
pub(crate) use ::solidcore_brep7::blend::*;

pub(crate) mod blend_corner {
    pub(crate) use ::solidcore_geometry1::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry2::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry3::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry5::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry7::blend::blend_corner::*;
    pub(crate) use ::solidcore_geometry10::blend::blend_corner::*;
    pub(crate) use ::solidcore_brep1::blend::blend_corner::*;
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
    pub(crate) mod tight_spec {
        pub(crate) use ::solidcore_geometry3::blend::blend_corner::tight_spec::*;
        pub(crate) use ::solidcore_brep1::blend::blend_corner::tight_spec::*;
    }
}
pub(crate) mod blend_setback {
    pub(crate) use ::solidcore_geometry4::blend::blend_setback::*;
    pub(crate) use ::solidcore_geometry5::blend::blend_setback::*;
    pub(crate) use ::solidcore_geometry6::blend::blend_setback::*;
    pub(crate) use ::solidcore_geometry10::blend::blend_setback::*;
    pub(crate) mod qp {
        pub(crate) use ::solidcore_geometry4::blend::blend_setback::qp::*;
        pub(crate) use ::solidcore_geometry5::blend::blend_setback::qp::*;
    }
    pub(crate) mod scale {
        pub(crate) use ::solidcore_geometry4::blend::blend_setback::scale::*;
        pub(crate) use ::solidcore_geometry10::blend::blend_setback::scale::*;
    }
}
pub(crate) mod definition_check {
    pub(crate) use ::solidcore_geometry1::blend::definition_check::*;
    pub(crate) use ::solidcore_brep4::blend::definition_check::*;
}
pub(crate) mod fillet_classification {
    pub(crate) use ::solidcore_brep5::blend::fillet_classification::*;
    pub(crate) use ::solidcore_brep7::blend::fillet_classification::*;
}
pub(crate) mod fillet_cliff_overflow {
    pub(crate) use ::solidcore_brep4::blend::fillet_cliff_overflow::*;
    pub(crate) use ::solidcore_brep5::blend::fillet_cliff_overflow::*;
    pub(crate) use ::solidcore_brep6::blend::fillet_cliff_overflow::*;
    pub(crate) use ::solidcore_brep7::blend::fillet_cliff_overflow::*;
}
pub(crate) mod fillet_exact {
    pub(crate) use ::solidcore_base::blend::fillet_exact::*;
    pub(crate) use ::solidcore_geometry3::blend::fillet_exact::*;
    pub(crate) use ::solidcore_geometry6::blend::fillet_exact::*;
    pub(crate) use ::solidcore_geometry9::blend::fillet_exact::*;
    pub(crate) use ::solidcore_geometry10::blend::fillet_exact::*;
    pub(crate) mod class {
        pub(crate) use ::solidcore_base::blend::fillet_exact::class::*;
        pub(crate) use ::solidcore_geometry3::blend::fillet_exact::class::*;
        pub(crate) use ::solidcore_geometry6::blend::fillet_exact::class::*;
        pub(crate) use ::solidcore_geometry9::blend::fillet_exact::class::*;
    }
}
pub(crate) mod fillet_law {
    pub(crate) use ::solidcore_geometry3::blend::fillet_law::*;
    pub(crate) use ::solidcore_geometry5::blend::fillet_law::*;
    pub(crate) use ::solidcore_geometry7::blend::fillet_law::*;
    pub(crate) use ::solidcore_geometry9::blend::fillet_law::*;
    pub(crate) use ::solidcore_geometry10::blend::fillet_law::*;
    pub(crate) mod arc_length {
        pub(crate) use ::solidcore_geometry5::blend::fillet_law::arc_length::*;
        pub(crate) use ::solidcore_geometry7::blend::fillet_law::arc_length::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_law::arc_length::*;
    }
    pub(crate) mod radii {
        pub(crate) use ::solidcore_geometry3::blend::fillet_law::radii::*;
        pub(crate) use ::solidcore_geometry5::blend::fillet_law::radii::*;
        pub(crate) use ::solidcore_geometry7::blend::fillet_law::radii::*;
        pub(crate) use ::solidcore_geometry9::blend::fillet_law::radii::*;
    }
}
pub mod fillet_overflow;
pub(crate) mod fillet_section {
    pub(crate) use ::solidcore_base::blend::fillet_section::*;
    pub(crate) use ::solidcore_geom::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry1::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry2::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry3::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry4::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry5::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry6::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry7::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry8::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry9::blend::fillet_section::*;
    pub(crate) use ::solidcore_geometry10::blend::fillet_section::*;
    pub(crate) mod certificate {
        pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry3::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry4::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry6::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry7::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry8::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry9::blend::fillet_section::certificate::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_section::certificate::*;
    }
    pub(crate) mod definition {
        pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition::*;
        pub(crate) use ::solidcore_geometry8::blend::fillet_section::definition::*;
    }
    pub(crate) mod definition_box {
        pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
        pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::*;
        pub(crate) use ::solidcore_geometry6::blend::fillet_section::definition_box::*;
        pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::*;
        pub(crate) use ::solidcore_geometry8::blend::fillet_section::definition_box::*;
        pub(crate) use ::solidcore_geometry9::blend::fillet_section::definition_box::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_section::definition_box::*;
        pub(crate) mod rows {
            pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::rows::*;
            pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::rows::*;
            pub(crate) use ::solidcore_geometry10::blend::fillet_section::definition_box::rows::*;
        }
    }
    pub(crate) mod feet_tm {
        pub(crate) use ::solidcore_geometry4::blend::fillet_section::feet_tm::*;
        pub(crate) use ::solidcore_geometry5::blend::fillet_section::feet_tm::*;
        pub(crate) use ::solidcore_geometry9::blend::fillet_section::feet_tm::*;
    }
    pub(crate) mod recertify {
        pub(crate) use ::solidcore_geometry3::blend::fillet_section::recertify::*;
        pub(crate) use ::solidcore_geometry5::blend::fillet_section::recertify::*;
        pub(crate) use ::solidcore_geometry7::blend::fillet_section::recertify::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_section::recertify::*;
    }
    pub(crate) mod section {
        pub(crate) use ::solidcore_geometry5::blend::fillet_section::section::*;
        pub(crate) use ::solidcore_geometry7::blend::fillet_section::section::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_section::section::*;
    }
    pub(crate) mod setback_station {
        pub(crate) use ::solidcore_geometry5::blend::fillet_section::setback_station::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_section::setback_station::*;
    }
    pub(crate) mod shared_profile {
        pub(crate) use ::solidcore_geometry2::blend::fillet_section::shared_profile::*;
        pub(crate) use ::solidcore_geometry8::blend::fillet_section::shared_profile::*;
    }
    pub(crate) mod smooth_interior_plan {
        pub(crate) use ::solidcore_geometry5::blend::fillet_section::smooth_interior_plan::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_section::smooth_interior_plan::*;
    }
    pub(crate) mod station {
        pub(crate) use ::solidcore_geom::blend::fillet_section::station::*;
        pub(crate) use ::solidcore_geometry2::blend::fillet_section::station::*;
        pub(crate) use ::solidcore_geometry3::blend::fillet_section::station::*;
        pub(crate) use ::solidcore_geometry6::blend::fillet_section::station::*;
        pub(crate) use ::solidcore_geometry8::blend::fillet_section::station::*;
        pub(crate) use ::solidcore_geometry9::blend::fillet_section::station::*;
    }
    pub(crate) mod tay {
        pub(crate) use ::solidcore_geom::blend::fillet_section::tay::*;
        pub(crate) use ::solidcore_geometry2::blend::fillet_section::tay::*;
        pub(crate) use ::solidcore_geometry6::blend::fillet_section::tay::*;
    }
    pub(crate) mod taylor_model {
        pub(crate) use ::solidcore_geometry1::blend::fillet_section::taylor_model::*;
        pub(crate) use ::solidcore_geometry2::blend::fillet_section::taylor_model::*;
    }
    pub(crate) mod wall_plane {
        pub(crate) use ::solidcore_geometry5::blend::fillet_section::wall_plane::*;
        pub(crate) use ::solidcore_geometry7::blend::fillet_section::wall_plane::*;
        pub(crate) use ::solidcore_geometry10::blend::fillet_section::wall_plane::*;
    }
}
pub(crate) mod foot_blend {
    pub(crate) use ::solidcore_geometry1::blend::foot_blend::*;
    pub(crate) use ::solidcore_geometry4::blend::foot_blend::*;
    pub(crate) use ::solidcore_geometry6::blend::foot_blend::*;
    pub(crate) use ::solidcore_brep2::blend::foot_blend::*;
    pub(crate) use ::solidcore_brep3::blend::foot_blend::*;
    pub(crate) use ::solidcore_brep4::blend::foot_blend::*;
    pub(crate) use ::solidcore_brep6::blend::foot_blend::*;
    pub(crate) mod bead_end {
        pub(crate) use ::solidcore_geometry1::blend::foot_blend::bead_end::*;
        pub(crate) use ::solidcore_brep3::blend::foot_blend::bead_end::*;
        pub(crate) use ::solidcore_brep4::blend::foot_blend::bead_end::*;
    }
}
pub(crate) mod hcr {
    pub(crate) use ::solidcore_brep4::blend::hcr::*;
    pub(crate) use ::solidcore_brep6::blend::hcr::*;
}
pub(crate) mod ids {
    pub(crate) use ::solidcore_base::blend::ids::*;
    pub(crate) use ::solidcore_brep1::blend::ids::*;
}
pub(crate) mod round_room {
    pub(crate) use ::solidcore_base::blend::round_room::*;
    pub(crate) use ::solidcore_geometry1::blend::round_room::*;
    pub(crate) use ::solidcore_brep2::blend::round_room::*;
}
