// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Intersections of surfaces that need no topology.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_base::*;
pub(crate) use ::solidcore_geom::*;
pub(crate) use ::solidcore_geometry1::*;
pub(crate) use ::solidcore_geometry2::*;
pub(crate) use ::solidcore_geometry3::*;
pub(crate) use ::solidcore_geometry4::*;
pub(crate) use ::solidcore_geometry5::*;
pub(crate) use ::solidcore_geometry6::*;
pub(crate) use ::solidcore_geometry7::*;
pub(crate) use ::solidcore_geometry8::*;
pub(crate) use ::solidcore_geometry9::*;
pub(crate) use ::solidcore_geometry10::*;

pub(crate) mod error {
    pub(crate) use ::solidcore_base::error::*;
    pub(crate) mod blend {
        pub(crate) use ::solidcore_base::error::blend::*;
        pub(crate) use no_room::FitKind;
    }
}
pub(crate) mod kernel {
    pub(crate) use ::solidcore_base::kernel::*;
    pub(crate) use ::solidcore_geometry4::kernel::*;
    pub(crate) use ::solidcore_geometry6::kernel::*;
}
pub(crate) mod math {
    pub(crate) use ::solidcore_base::math::*;
    pub(crate) use ::solidcore_geom::math::*;
}
pub(crate) mod topology {
    pub(crate) use ::solidcore_base::topology::*;
    pub(crate) use ::solidcore_geom::topology::*;
    pub(crate) use ::solidcore_geometry1::topology::*;
    pub(crate) use ::solidcore_geometry3::topology::*;
    pub(crate) use ::solidcore_geometry4::topology::*;
    pub(crate) use ::solidcore_geometry5::topology::*;
    pub(crate) use ::solidcore_geometry6::topology::*;
    pub(crate) use ::solidcore_geometry7::topology::*;
    pub(crate) use ::solidcore_geometry8::topology::*;
    pub(crate) use ::solidcore_geometry10::topology::*;
    pub(crate) mod brep {
        pub(crate) use ::solidcore_base::topology::brep::*;
        pub(crate) use ::solidcore_geom::topology::brep::*;
        pub(crate) use ::solidcore_geometry1::topology::brep::*;
        pub(crate) use ::solidcore_geometry4::topology::brep::*;
        pub(crate) use ::solidcore_geometry6::topology::brep::*;
        pub(crate) use ::solidcore_geometry10::topology::brep::*;
        pub(crate) mod dome {
            pub(crate) use ::solidcore_base::topology::brep::dome::*;
            pub(crate) use crate::error::dome::DomeRefusal;
            pub(crate) use crate::error::dome::DomeShape;
        }
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
            pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
            pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
        }
        pub(crate) mod validation {
            pub(crate) use ::solidcore_geom::topology::brep::validation::*;
            pub(crate) use ::solidcore_geometry1::topology::brep::validation::*;
        }
    }
    pub(crate) mod brep_constructor {
        pub(crate) use ::solidcore_geometry5::topology::brep_constructor::*;
        pub(crate) use ::solidcore_geometry10::topology::brep_constructor::*;
    }
    pub(crate) mod edge {
        pub(crate) use ::solidcore_base::topology::edge::*;
        pub(crate) use ::solidcore_geometry3::topology::edge::*;
        pub(crate) use ::solidcore_geometry4::topology::edge::*;
        pub(crate) use ::solidcore_geometry6::topology::edge::*;
    }
    pub(crate) mod edgeuse {
        pub(crate) use ::solidcore_geometry4::topology::edgeuse::*;
        pub(crate) use ::solidcore_geometry6::topology::edgeuse::*;
        pub(crate) use ::solidcore_geometry7::topology::edgeuse::*;
        pub(crate) use ::solidcore_geometry8::topology::edgeuse::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::topology::edgeuse::p1::*;
            pub(crate) use ::solidcore_geometry6::topology::edgeuse::p1::*;
            pub(crate) use ::solidcore_geometry8::topology::edgeuse::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::topology::edgeuse::p2::*;
            pub(crate) use ::solidcore_geometry6::topology::edgeuse::p2::*;
            pub(crate) use ::solidcore_geometry8::topology::edgeuse::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::topology::edgeuse::p3::*;
            pub(crate) use ::solidcore_geometry6::topology::edgeuse::p3::*;
            pub(crate) use ::solidcore_geometry7::topology::edgeuse::p3::*;
            pub(crate) use ::solidcore_geometry8::topology::edgeuse::p3::*;
        }
    }
    pub(crate) mod face {
        pub(crate) use ::solidcore_base::topology::face::*;
        pub(crate) use ::solidcore_geometry1::topology::face::*;
        pub(crate) use ::solidcore_geometry3::topology::face::*;
        pub(crate) use ::solidcore_geometry4::topology::face::*;
        pub(crate) use ::solidcore_geometry6::topology::face::*;
        pub(crate) use ::solidcore_geometry7::topology::face::*;
        pub(crate) use ::solidcore_geometry8::topology::face::*;
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_base::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry3::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry4::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry6::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry8::topology::face::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry6::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry7::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry8::topology::face::p3::*;
        }
        pub(crate) mod p4 {
            pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
            pub(crate) use ::solidcore_geometry6::topology::face::p4::*;
        }
    }
    pub(crate) mod geometry_write {
        pub(crate) use ::solidcore_geometry4::topology::geometry_write::*;
        pub(crate) use ::solidcore_geometry5::topology::geometry_write::*;
        pub(crate) use ::solidcore_geometry6::topology::geometry_write::*;
    }
    pub(crate) mod loopuse {
        pub(crate) use ::solidcore_geometry4::topology::loopuse::*;
        pub(crate) use ::solidcore_geometry6::topology::loopuse::*;
        pub(crate) use ::solidcore_geometry7::topology::loopuse::*;
        pub(crate) use ::solidcore_geometry8::topology::loopuse::*;
    }
    pub(crate) mod shell {
        pub(crate) use ::solidcore_base::topology::shell::*;
        pub(crate) use ::solidcore_geometry4::topology::shell::*;
        pub(crate) use ::solidcore_geometry6::topology::shell::*;
    }
    pub(crate) mod vertex {
        pub(crate) use ::solidcore_geometry3::topology::vertex::*;
        pub(crate) use ::solidcore_geometry4::topology::vertex::*;
        pub(crate) use ::solidcore_geometry6::topology::vertex::*;
        pub(crate) use ::solidcore_geometry8::topology::vertex::*;
    }
    pub(crate) mod vertexuse {
        pub(crate) use ::solidcore_geometry4::topology::vertexuse::*;
        pub(crate) use ::solidcore_geometry6::topology::vertexuse::*;
        pub(crate) use ::solidcore_geometry8::topology::vertexuse::*;
    }
}
pub(crate) mod beside {
    pub(crate) use ::solidcore_base::beside::*;
    pub(crate) use ::solidcore_geometry6::beside::*;
}
pub(crate) mod blend {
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
    pub(crate) mod blend_corner {
        pub(crate) use ::solidcore_geometry1::blend::blend_corner::*;
        pub(crate) use ::solidcore_geometry2::blend::blend_corner::*;
        pub(crate) use ::solidcore_geometry3::blend::blend_corner::*;
        pub(crate) use ::solidcore_geometry5::blend::blend_corner::*;
        pub(crate) use ::solidcore_geometry7::blend::blend_corner::*;
        pub(crate) use ::solidcore_geometry10::blend::blend_corner::*;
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
    }
    pub(crate) mod round_room {
        pub(crate) use ::solidcore_base::blend::round_room::*;
        pub(crate) use ::solidcore_geometry1::blend::round_room::*;
    }
}
pub(crate) mod curve {
    pub(crate) use ::solidcore_base::curve::*;
    pub(crate) use ::solidcore_geom::curve::*;
    pub(crate) use ::solidcore_geometry1::curve::*;
    pub(crate) use ::solidcore_geometry2::curve::*;
    pub(crate) use ::solidcore_geometry3::curve::*;
    pub(crate) use ::solidcore_geometry4::curve::*;
    pub(crate) use ::solidcore_geometry5::curve::*;
    pub(crate) use ::solidcore_geometry6::curve::*;
    pub(crate) use ::solidcore_geometry7::curve::*;
    pub(crate) use ::solidcore_geometry8::curve::*;
    pub(crate) use ::solidcore_geometry9::curve::*;
    pub(crate) use ::solidcore_geometry10::curve::*;
    pub(crate) mod arc {
        pub(crate) use ::solidcore_geometry4::curve::arc::*;
        pub(crate) use ::solidcore_geometry9::curve::arc::*;
        pub(crate) use ::solidcore_geometry10::curve::arc::*;
    }
    pub(crate) mod arc_length_enclosure {
        pub(crate) use ::solidcore_geometry5::curve::arc_length_enclosure::*;
        pub(crate) use ::solidcore_geometry9::curve::arc_length_enclosure::*;
    }
    pub(crate) mod blend {
        pub(crate) use ::solidcore_geometry5::curve::blend::*;
        pub(crate) use ::solidcore_geometry7::curve::blend::*;
        pub(crate) use ::solidcore_geometry10::curve::blend::*;
    }
    pub(crate) mod composite_curve {
        pub(crate) use ::solidcore_geometry4::curve::composite_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::composite_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::composite_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::composite_curve::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::curve::composite_curve::p1::*;
            pub(crate) use ::solidcore_geometry6::curve::composite_curve::p1::*;
            pub(crate) use ::solidcore_geometry8::curve::composite_curve::p1::*;
            pub(crate) use ::solidcore_geometry9::curve::composite_curve::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::curve::composite_curve::p2::*;
            pub(crate) use ::solidcore_geometry6::curve::composite_curve::p2::*;
            pub(crate) use ::solidcore_geometry8::curve::composite_curve::p2::*;
            pub(crate) use ::solidcore_geometry9::curve::composite_curve::p2::*;
        }
    }
    pub(crate) mod contact {
        pub(crate) use ::solidcore_geometry4::curve::contact::*;
        pub(crate) use ::solidcore_geometry6::curve::contact::*;
    }
    pub(crate) mod crv_in_volume {
        pub(crate) use ::solidcore_geometry4::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry5::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry6::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry8::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry9::curve::crv_in_volume::*;
    }
    pub(crate) mod crv_on_surf {
        pub(crate) use ::solidcore_geometry4::curve::crv_on_surf::*;
        pub(crate) use ::solidcore_geometry6::curve::crv_on_surf::*;
        pub(crate) use ::solidcore_geometry8::curve::crv_on_surf::*;
        pub(crate) use ::solidcore_geometry9::curve::crv_on_surf::*;
    }
    pub(crate) mod curve {
        pub(crate) use ::solidcore_geom::curve::curve::*;
        pub(crate) use ::solidcore_geometry1::curve::curve::*;
        pub(crate) use ::solidcore_geometry2::curve::curve::*;
        pub(crate) use ::solidcore_geometry3::curve::curve::*;
        pub(crate) use ::solidcore_geometry4::curve::curve::*;
        pub(crate) use ::solidcore_geometry5::curve::curve::*;
        pub(crate) use ::solidcore_geometry6::curve::curve::*;
        pub(crate) use ::solidcore_geometry7::curve::curve::*;
        pub(crate) use ::solidcore_geometry8::curve::curve::*;
        pub(crate) use ::solidcore_geometry9::curve::curve::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p1::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p1::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p1::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry3::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry4::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p3::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p3::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p3::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p3::*;
        }
        pub(crate) mod p4 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p4::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p4::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p4::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p4::*;
        }
        pub(crate) mod p5 {
            pub(crate) use ::solidcore_geom::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry3::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry4::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p5::*;
        }
        pub(crate) mod p6 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p6::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p6::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p6::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p6::*;
        }
        pub(crate) mod p7 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p7::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p7::*;
        }
        pub(crate) mod p8 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p8::*;
        }
        pub(crate) mod p9 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p9::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p9::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p9::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p9::*;
        }
        pub(crate) mod projected_pair {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair::*;
        }
        pub(crate) mod projected_pair_all {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_all::*;
        }
        pub(crate) mod projected_pair_ellipse {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_ellipse::*;
        }
        pub(crate) mod projected_pair_monotone {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_monotone::*;
        }
        pub(crate) mod turning {
            pub(crate) use ::solidcore_geometry4::curve::curve::turning::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::turning::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::turning::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::turning::*;
        }
    }
    pub(crate) mod curve_cache {
        pub(crate) use ::solidcore_geom::curve::curve_cache::*;
        pub(crate) use ::solidcore_geometry4::curve::curve_cache::*;
        pub(crate) use ::solidcore_geometry6::curve::curve_cache::*;
        pub(crate) use ::solidcore_geometry8::curve::curve_cache::*;
    }
    pub(crate) mod ellipse {
        pub(crate) use ::solidcore_geometry4::curve::ellipse::*;
        pub(crate) use ::solidcore_geometry6::curve::ellipse::*;
        pub(crate) use ::solidcore_geometry8::curve::ellipse::*;
        pub(crate) use ::solidcore_geometry9::curve::ellipse::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::curve::ellipse::p1::*;
            pub(crate) use ::solidcore_geometry6::curve::ellipse::p1::*;
            pub(crate) use ::solidcore_geometry8::curve::ellipse::p1::*;
            pub(crate) use ::solidcore_geometry9::curve::ellipse::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::curve::ellipse::p2::*;
            pub(crate) use ::solidcore_geometry6::curve::ellipse::p2::*;
            pub(crate) use ::solidcore_geometry8::curve::ellipse::p2::*;
            pub(crate) use ::solidcore_geometry9::curve::ellipse::p2::*;
        }
    }
    pub(crate) mod fit_projection {
        pub(crate) use ::solidcore_base::curve::fit_projection::*;
        pub(crate) use ::solidcore_geometry4::curve::fit_projection::*;
        pub(crate) use ::solidcore_geometry10::curve::fit_projection::*;
    }
    pub(crate) mod from_parameters {
        pub(crate) use ::solidcore_geometry5::curve::from_parameters::*;
        pub(crate) use ::solidcore_geometry6::curve::from_parameters::*;
        pub(crate) use ::solidcore_geometry7::curve::from_parameters::*;
        pub(crate) use ::solidcore_geometry10::curve::from_parameters::*;
    }
    pub(crate) mod geodesic_offset {
        pub(crate) use ::solidcore_geometry5::curve::geodesic_offset::*;
        pub(crate) use ::solidcore_geometry7::curve::geodesic_offset::*;
        pub(crate) use ::solidcore_geometry9::curve::geodesic_offset::*;
        pub(crate) use ::solidcore_geometry10::curve::geodesic_offset::*;
    }
    pub(crate) mod hermite_curve {
        pub(crate) use ::solidcore_geometry1::curve::hermite_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::hermite_curve::*;
    }
    pub(crate) mod hyperbola {
        pub(crate) use ::solidcore_geometry3::curve::hyperbola::*;
        pub(crate) use ::solidcore_geometry6::curve::hyperbola::*;
        pub(crate) use ::solidcore_geometry9::curve::hyperbola::*;
    }
    pub(crate) mod iso_curve {
        pub(crate) use ::solidcore_geometry4::curve::iso_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::iso_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::iso_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::iso_curve::*;
    }
    pub(crate) mod length_bound {
        pub(crate) use ::solidcore_geometry2::curve::length_bound::*;
        pub(crate) use ::solidcore_geometry4::curve::length_bound::*;
        pub(crate) use ::solidcore_geometry7::curve::length_bound::*;
        pub(crate) use ::solidcore_geometry9::curve::length_bound::*;
    }
    pub(crate) mod line {
        pub(crate) use ::solidcore_geometry3::curve::line::*;
        pub(crate) use ::solidcore_geometry6::curve::line::*;
        pub(crate) use ::solidcore_geometry8::curve::line::*;
        pub(crate) use ::solidcore_geometry9::curve::line::*;
    }
    pub(crate) mod native_affine {
        pub(crate) use ::solidcore_geometry4::curve::native_affine::*;
        pub(crate) use ::solidcore_geometry6::curve::native_affine::*;
    }
    pub(crate) mod offset_curve {
        pub(crate) use ::solidcore_geometry4::curve::offset_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::offset_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::offset_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::offset_curve::*;
    }
    pub(crate) mod parabola {
        pub(crate) use ::solidcore_geometry3::curve::parabola::*;
        pub(crate) use ::solidcore_geometry9::curve::parabola::*;
    }
    pub(crate) mod path {
        pub(crate) use ::solidcore_geometry5::curve::path::*;
        pub(crate) use ::solidcore_geometry7::curve::path::*;
        pub(crate) use ::solidcore_geometry9::curve::path::*;
        pub(crate) use ::solidcore_geometry10::curve::path::*;
    }
    pub(crate) mod projected_curve {
        pub(crate) use ::solidcore_geometry4::curve::projected_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::projected_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::projected_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::projected_curve::*;
    }
    pub(crate) mod proximity {
        pub(crate) use ::solidcore_geometry4::curve::proximity::*;
        pub(crate) use ::solidcore_geometry5::curve::proximity::*;
        pub(crate) use ::solidcore_geometry6::curve::proximity::*;
        pub(crate) use ::solidcore_geometry7::curve::proximity::*;
        pub(crate) use ::solidcore_geometry8::curve::proximity::*;
        pub(crate) use ::solidcore_geometry9::curve::proximity::*;
    }
    pub(crate) mod step_edge {
        pub(crate) use ::solidcore_geometry5::curve::step_edge::*;
        pub(crate) use ::solidcore_geometry7::curve::step_edge::*;
        pub(crate) use ::solidcore_geometry10::curve::step_edge::*;
    }
    pub(crate) mod tangent_field {
        pub(crate) use ::solidcore_geometry4::curve::tangent_field::*;
        pub(crate) use ::solidcore_geometry6::curve::tangent_field::*;
        pub(crate) use ::solidcore_geometry8::curve::tangent_field::*;
        pub(crate) use ::solidcore_geometry9::curve::tangent_field::*;
    }
}
pub(crate) mod eval {
    pub(crate) use ::solidcore_base::eval::*;
    pub(crate) use ::solidcore_geom::eval::*;
    pub(crate) use ::solidcore_geometry1::eval::*;
    pub(crate) use ::solidcore_geometry2::eval::*;
    pub(crate) use ::solidcore_geometry3::eval::*;
    pub(crate) use ::solidcore_geometry4::eval::*;
    pub(crate) use ::solidcore_geometry5::eval::*;
    pub(crate) use ::solidcore_geometry7::eval::*;
    pub(crate) use ::solidcore_geometry10::eval::*;
    pub(crate) mod agreement {
        pub(crate) use ::solidcore_geometry5::eval::agreement::*;
        pub(crate) use ::solidcore_geometry7::eval::agreement::*;
    }
    pub(crate) mod constraint {
        pub(crate) use ::solidcore_base::eval::constraint::*;
        pub(crate) use ::solidcore_geometry2::eval::constraint::*;
    }
    pub(crate) mod form {
        pub(crate) use ::solidcore_base::eval::form::*;
        pub(crate) use ::solidcore_geometry3::eval::form::*;
    }
    pub(crate) mod form_guide_curves {
        pub(crate) use ::solidcore_geometry1::eval::form_guide_curves::*;
        pub(crate) use ::solidcore_geometry2::eval::form_guide_curves::*;
        pub(crate) use ::solidcore_geometry3::eval::form_guide_curves::*;
    }
    pub(crate) mod forms_view_queries {
        pub(crate) use ::solidcore_base::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry1::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry2::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry3::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry5::eval::forms_view_queries::*;
        pub(crate) mod native_face {
            pub(crate) use ::solidcore_geometry2::eval::forms_view_queries::native_face::*;
            pub(crate) use ::solidcore_geometry3::eval::forms_view_queries::native_face::*;
            pub(crate) use ::solidcore_geometry5::eval::forms_view_queries::native_face::*;
        }
    }
    pub(crate) mod geometry {
        pub(crate) use ::solidcore_geom::eval::geometry::*;
        pub(crate) use ::solidcore_geometry1::eval::geometry::*;
    }
    pub(crate) mod label {
        pub(crate) use ::solidcore_geometry3::eval::label::*;
        pub(crate) use ::solidcore_geometry4::eval::label::*;
    }
    pub(crate) mod normal_section {
        pub(crate) use ::solidcore_geometry2::eval::normal_section::*;
        pub(crate) use ::solidcore_geometry4::eval::normal_section::*;
    }
    pub(crate) mod outline {
        pub(crate) use ::solidcore_geometry2::eval::outline::*;
        pub(crate) use ::solidcore_geometry10::eval::outline::*;
    }
    pub(crate) mod pcurve {
        pub(crate) use ::solidcore_base::eval::pcurve::*;
        pub(crate) use ::solidcore_geom::eval::pcurve::*;
        pub(crate) use ::solidcore_geometry3::eval::pcurve::*;
        pub(crate) use ::solidcore_geometry7::eval::pcurve::*;
    }
    pub(crate) mod query {
        pub(crate) use ::solidcore_geometry3::eval::query::*;
        pub(crate) use ::solidcore_geometry4::eval::query::*;
    }
    pub(crate) mod ray_spline {
        pub(crate) use ::solidcore_base::eval::ray_spline::*;
        pub(crate) use ::solidcore_geometry1::eval::ray_spline::*;
    }
    pub(crate) mod ray_tensor {
        pub(crate) use ::solidcore_base::eval::ray_tensor::*;
        pub(crate) use ::solidcore_geom::eval::ray_tensor::*;
        pub(crate) use ::solidcore_geometry1::eval::ray_tensor::*;
    }
    pub(crate) mod spline {
        pub(crate) use ::solidcore_base::eval::spline::*;
        pub(crate) use ::solidcore_geometry1::eval::spline::*;
    }
    pub(crate) mod vec {
        pub(crate) use ::solidcore_geom::eval::vec::*;
        pub(crate) use ::solidcore_geometry1::eval::vec::*;
    }
    pub(crate) use spline::MAX_EVAL_KNOTS;
    pub(crate) use spline::MAX_EVAL_POINTS;
    pub(crate) use spline::MAX_SPLINE_DEGREE;
}
pub(crate) mod geom {
    pub(crate) use ::solidcore_base::geom::*;
    pub(crate) use ::solidcore_geom::geom::*;
    pub(crate) use ::solidcore_geometry1::geom::*;
    pub(crate) use ::solidcore_geometry2::geom::*;
    pub(crate) use ::solidcore_geometry3::geom::*;
    pub(crate) use ::solidcore_geometry4::geom::*;
    pub(crate) use ::solidcore_geometry5::geom::*;
    pub(crate) use ::solidcore_geometry6::geom::*;
    pub(crate) use ::solidcore_geometry7::geom::*;
    pub(crate) use ::solidcore_geometry8::geom::*;
    pub(crate) use ::solidcore_geometry9::geom::*;
    pub(crate) use ::solidcore_geometry10::geom::*;
    pub(crate) mod a_object {
        pub(crate) use ::solidcore_geom::geom::a_object::*;
        pub(crate) use ::solidcore_geometry4::geom::a_object::*;
        pub(crate) use ::solidcore_geometry6::geom::a_object::*;
    }
    pub(crate) mod attribute {
        pub(crate) use ::solidcore_geom::geom::attribute::*;
        pub(crate) use ::solidcore_geometry6::geom::attribute::*;
    }
    pub(crate) mod certificates {
        pub(crate) use ::solidcore_geom::geom::certificates::*;
        pub(crate) use ::solidcore_geometry6::geom::certificates::*;
    }
    pub(crate) mod certified {
        pub(crate) use ::solidcore_base::geom::certified::*;
        pub(crate) use ::solidcore_geom::geom::certified::*;
    }
    pub(crate) mod check_memo {
        pub(crate) use ::solidcore_geom::geom::check_memo::*;
        pub(crate) use ::solidcore_geometry6::geom::check_memo::*;
        pub(crate) use ::solidcore_geometry7::geom::check_memo::*;
    }
    pub(crate) mod content {
        pub(crate) use ::solidcore_geom::geom::content::*;
        pub(crate) use ::solidcore_geometry1::geom::content::*;
    }
    pub(crate) mod context {
        pub(crate) use ::solidcore_base::geom::context::*;
        pub(crate) use ::solidcore_geom::geom::context::*;
        pub(crate) use ::solidcore_geometry6::geom::context::*;
        pub(crate) use ::solidcore_geometry7::geom::context::*;
    }
    pub(crate) mod datum {
        pub(crate) use ::solidcore_base::geom::datum::*;
        pub(crate) use ::solidcore_geom::geom::datum::*;
        pub(crate) use ::solidcore_geometry4::geom::datum::*;
        pub(crate) use ::solidcore_geometry5::geom::datum::*;
        pub(crate) use ::solidcore_geometry7::geom::datum::*;
        pub(crate) use ::solidcore_geometry10::geom::datum::*;
        pub(crate) mod curve {
            pub(crate) use ::solidcore_geom::geom::datum::curve::*;
            pub(crate) use ::solidcore_geometry5::geom::datum::curve::*;
            pub(crate) use ::solidcore_geometry10::geom::datum::curve::*;
        }
        pub(crate) mod surface {
            pub(crate) use ::solidcore_geom::geom::datum::surface::*;
            pub(crate) use ::solidcore_geometry4::geom::datum::surface::*;
        }
    }
    pub(crate) mod form_fill {
        pub(crate) use ::solidcore_base::geom::form_fill::*;
        pub(crate) use ::solidcore_geom::geom::form_fill::*;
        pub(crate) use ::solidcore_geometry3::geom::form_fill::*;
        pub(crate) use ::solidcore_geometry5::geom::form_fill::*;
        pub(crate) use ::solidcore_geometry10::geom::form_fill::*;
        pub(crate) mod basis {
            pub(crate) use ::solidcore_base::geom::form_fill::basis::*;
            pub(crate) use ::solidcore_geom::geom::form_fill::basis::*;
        }
        pub(crate) mod linkage {
            pub(crate) use ::solidcore_base::geom::form_fill::linkage::*;
            pub(crate) use ::solidcore_geom::geom::form_fill::linkage::*;
            pub(crate) use ::solidcore_geometry5::geom::form_fill::linkage::*;
        }
        pub(crate) mod quad_cap {
            pub(crate) use ::solidcore_geom::geom::form_fill::quad_cap::*;
            pub(crate) use ::solidcore_geometry10::geom::form_fill::quad_cap::*;
        }
        pub(crate) mod regularity {
            pub(crate) use ::solidcore_geom::geom::form_fill::regularity::*;
            pub(crate) use ::solidcore_geometry3::geom::form_fill::regularity::*;
        }
    }
    pub(crate) mod geom_utility {
        pub(crate) use ::solidcore_base::geom::geom_utility::*;
        pub(crate) use ::solidcore_geom::geom::geom_utility::*;
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_base::geom::geom_utility::p2::*;
            pub(crate) use ::solidcore_geom::geom::geom_utility::p2::*;
        }
    }
    pub(crate) mod global_solver {
        pub(crate) use ::solidcore_geom::geom::global_solver::*;
        pub(crate) use ::solidcore_geometry6::geom::global_solver::*;
        pub(crate) use ::solidcore_geometry8::geom::global_solver::*;
    }
    pub(crate) mod grid {
        pub(crate) use ::solidcore_geom::geom::grid::*;
        pub(crate) use ::solidcore_geometry10::geom::grid::*;
    }
    pub(crate) mod hash_table {
        pub(crate) use ::solidcore_geom::geom::hash_table::*;
        pub(crate) use ::solidcore_geometry7::geom::hash_table::*;
    }
    pub(crate) mod krawczyk {
        pub(crate) use ::solidcore_geom::geom::krawczyk::*;
        pub(crate) use ::solidcore_geometry1::geom::krawczyk::*;
        pub(crate) use ::solidcore_geometry2::geom::krawczyk::*;
    }
    pub(crate) mod object {
        pub(crate) use ::solidcore_geom::geom::object::*;
        pub(crate) use ::solidcore_geometry4::geom::object::*;
        pub(crate) use ::solidcore_geometry6::geom::object::*;
        pub(crate) use ::solidcore_geometry10::geom::object::*;
    }
    pub(crate) mod ordered_solve {
        pub(crate) use ::solidcore_base::geom::ordered_solve::*;
        pub(crate) use ::solidcore_geom::geom::ordered_solve::*;
    }
    pub(crate) mod spline_interpolation {
        pub(crate) use ::solidcore_base::geom::spline_interpolation::*;
        pub(crate) use ::solidcore_geom::geom::spline_interpolation::*;
    }
    pub(crate) mod spline_space {
        pub(crate) use ::solidcore_base::geom::spline_space::*;
        pub(crate) use ::solidcore_geom::geom::spline_space::*;
    }
    pub(crate) mod tol {
        pub(crate) use ::solidcore_base::geom::tol::*;
        pub(crate) use ::solidcore_geom::geom::tol::*;
        pub(crate) use ::solidcore_geometry6::geom::tol::*;
        pub(crate) use ::solidcore_geometry8::geom::tol::*;
        pub(crate) use ::solidcore_geometry9::geom::tol::*;
        pub(crate) use ::solidcore_geometry10::geom::tol::*;
    }
    pub(crate) mod transform {
        pub(crate) use ::solidcore_geom::geom::transform::*;
        pub(crate) use ::solidcore_geometry4::geom::transform::*;
        pub(crate) use ::solidcore_geometry5::geom::transform::*;
    }
}
pub(crate) mod heal {
    pub(crate) use ::solidcore_base::heal::*;
    pub(crate) use ::solidcore_geometry1::heal::*;
    pub(crate) use ::solidcore_geometry4::heal::*;
    pub(crate) use ::solidcore_geometry6::heal::*;
    pub(crate) use ::solidcore_geometry7::heal::*;
    pub(crate) use ::solidcore_geometry8::heal::*;
    pub(crate) mod gap {
        pub(crate) use ::solidcore_geometry1::heal::gap::*;
        pub(crate) use ::solidcore_geometry4::heal::gap::*;
        pub(crate) use ::solidcore_geometry6::heal::gap::*;
        pub(crate) use ::solidcore_geometry7::heal::gap::*;
        pub(crate) use ::solidcore_geometry8::heal::gap::*;
    }
}
pub mod intersect;
pub(crate) mod mass {
    pub(crate) use ::solidcore_geometry2::mass::*;
    pub(crate) use ::solidcore_geometry3::mass::*;
    pub(crate) use ::solidcore_geometry6::mass::*;
    pub(crate) mod integrator {
        pub(crate) use ::solidcore_geometry2::mass::integrator::*;
        pub(crate) use ::solidcore_geometry6::mass::integrator::*;
    }
    pub(crate) mod loop_area {
        pub(crate) use ::solidcore_geometry2::mass::loop_area::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_area::*;
    }
    pub(crate) mod loop_moments {
        pub(crate) use ::solidcore_geometry3::mass::loop_moments::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_moments::*;
    }
}
pub(crate) mod nurbs {
    pub(crate) use ::solidcore_base::nurbs::*;
    pub(crate) use ::solidcore_geom::nurbs::*;
    pub(crate) use ::solidcore_geometry1::nurbs::*;
    pub(crate) use ::solidcore_geometry2::nurbs::*;
    pub(crate) use ::solidcore_geometry3::nurbs::*;
    pub(crate) use ::solidcore_geometry4::nurbs::*;
    pub(crate) use ::solidcore_geometry5::nurbs::*;
    pub(crate) use ::solidcore_geometry6::nurbs::*;
    pub(crate) use ::solidcore_geometry7::nurbs::*;
    pub(crate) use ::solidcore_geometry8::nurbs::*;
    pub(crate) use ::solidcore_geometry9::nurbs::*;
    pub(crate) use ::solidcore_geometry10::nurbs::*;
    pub(crate) mod b_spline_curve {
        pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p1::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p1::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p2::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p2::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p2::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve::p3::*;
        }
        pub(crate) mod trim_image {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::trim_image::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::trim_image::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::trim_image::*;
        }
    }
    pub(crate) mod b_spline_curve_n_lib {
        pub(crate) use ::solidcore_geom::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve_n_lib::*;
    }
    pub(crate) mod b_spline_surface {
        pub(crate) use ::solidcore_base::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_base::nurbs::b_spline_surface::p1::*;
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p1::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::p1::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface::p2::*;
        }
    }
    pub(crate) mod b_spline_surface_n_lib {
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p1::*;
            pub(crate) use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::p2::*;
        }
    }
    pub(crate) mod certificate {
        pub(crate) use ::solidcore_geometry4::nurbs::certificate::*;
        pub(crate) use ::solidcore_geometry7::nurbs::certificate::*;
        pub(crate) use ::solidcore_geometry10::nurbs::certificate::*;
    }
    pub(crate) mod crv_fit {
        pub(crate) use ::solidcore_geometry1::nurbs::crv_fit::*;
        pub(crate) use ::solidcore_geometry2::nurbs::crv_fit::*;
        pub(crate) use ::solidcore_geometry3::nurbs::crv_fit::*;
    }
    pub(crate) mod curve_enclosure {
        pub(crate) use ::solidcore_geom::nurbs::curve_enclosure::*;
        pub(crate) use ::solidcore_geometry2::nurbs::curve_enclosure::*;
        pub(crate) use ::solidcore_geometry3::nurbs::curve_enclosure::*;
    }
    pub(crate) mod gordon {
        pub(crate) use ::solidcore_geometry3::nurbs::gordon::*;
        pub(crate) use ::solidcore_geometry4::nurbs::gordon::*;
        pub(crate) use ::solidcore_geometry6::nurbs::gordon::*;
        pub(crate) use ::solidcore_geometry10::nurbs::gordon::*;
    }
    pub(crate) mod math {
        pub(crate) use ::solidcore_base::nurbs::math::*;
        pub(crate) use ::solidcore_geometry1::nurbs::math::*;
    }
    pub(crate) mod network {
        pub(crate) use ::solidcore_geometry3::nurbs::network::*;
        pub(crate) use ::solidcore_geometry5::nurbs::network::*;
        pub(crate) use ::solidcore_geometry7::nurbs::network::*;
        pub(crate) use ::solidcore_geometry10::nurbs::network::*;
        pub(crate) mod sources {
            pub(crate) use ::solidcore_geometry5::nurbs::network::sources::*;
            pub(crate) use ::solidcore_geometry7::nurbs::network::sources::*;
            pub(crate) use ::solidcore_geometry10::nurbs::network::sources::*;
        }
    }
    pub(crate) mod srf_adv {
        pub(crate) use ::solidcore_geometry1::nurbs::srf_adv::*;
        pub(crate) use ::solidcore_geometry2::nurbs::srf_adv::*;
    }
    pub(crate) mod srf_deviation {
        pub(crate) use ::solidcore_geometry2::nurbs::srf_deviation::*;
        pub(crate) use ::solidcore_geometry7::nurbs::srf_deviation::*;
    }
    pub(crate) mod srf_offset {
        pub(crate) use ::solidcore_geometry1::nurbs::srf_offset::*;
        pub(crate) use ::solidcore_geometry2::nurbs::srf_offset::*;
    }
    pub(crate) mod srf_rebuild {
        pub(crate) use ::solidcore_geometry2::nurbs::srf_rebuild::*;
        pub(crate) use ::solidcore_geometry6::nurbs::srf_rebuild::*;
    }
    pub(crate) mod srf_tool {
        pub(crate) use ::solidcore_geometry1::nurbs::srf_tool::*;
        pub(crate) use ::solidcore_geometry2::nurbs::srf_tool::*;
    }
}
pub(crate) mod offset {
    pub(crate) use ::solidcore_geometry1::offset::*;
    pub(crate) use ::solidcore_geometry2::offset::*;
    pub(crate) use ::solidcore_geometry3::offset::*;
    pub(crate) use ::solidcore_geometry4::offset::*;
    pub(crate) use ::solidcore_geometry5::offset::*;
    pub(crate) use ::solidcore_geometry6::offset::*;
    pub(crate) use ::solidcore_geometry7::offset::*;
    pub(crate) use ::solidcore_geometry8::offset::*;
    pub(crate) use ::solidcore_geometry9::offset::*;
    pub(crate) use ::solidcore_geometry10::offset::*;
    pub(crate) mod construction {
        pub(crate) use ::solidcore_geometry1::offset::construction::*;
        pub(crate) use ::solidcore_geometry2::offset::construction::*;
        pub(crate) use ::solidcore_geometry3::offset::construction::*;
        pub(crate) use ::solidcore_geometry5::offset::construction::*;
        pub(crate) use ::solidcore_geometry6::offset::construction::*;
        pub(crate) use ::solidcore_geometry7::offset::construction::*;
        pub(crate) mod sheets {
            pub(crate) use ::solidcore_geometry2::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry3::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry5::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry6::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry7::offset::construction::sheets::*;
            pub(crate) mod revolution {
                pub(crate) use ::solidcore_geometry2::offset::construction::sheets::revolution::*;
                pub(crate) use ::solidcore_geometry5::offset::construction::sheets::revolution::*;
                pub(crate) use ::solidcore_geometry7::offset::construction::sheets::revolution::*;
            }
        }
    }
    pub(crate) mod draft {
        pub(crate) use ::solidcore_geometry4::offset::draft::*;
        pub(crate) use ::solidcore_geometry6::offset::draft::*;
        pub(crate) use ::solidcore_geometry8::offset::draft::*;
        pub(crate) use ::solidcore_geometry9::offset::draft::*;
        pub(crate) use ::solidcore_geometry10::offset::draft::*;
        pub(crate) mod definition {
            pub(crate) use ::solidcore_geometry4::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry6::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry8::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry9::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry10::offset::draft::definition::*;
        }
    }
}
pub(crate) mod primitive {
    pub(crate) use ::solidcore_base::primitive::*;
    pub(crate) use ::solidcore_geometry5::primitive::*;
    pub(crate) use ::solidcore_geometry10::primitive::*;
    pub(crate) mod api_curves {
        pub(crate) use ::solidcore_base::primitive::api_curves::*;
        pub(crate) use ::solidcore_geometry5::primitive::api_curves::*;
        pub(crate) use ::solidcore_geometry10::primitive::api_curves::*;
    }
}
pub(crate) mod prism {
    pub(crate) use ::solidcore_base::prism::*;
    pub(crate) use ::solidcore_geometry2::prism::*;
    pub(crate) use ::solidcore_geometry3::prism::*;
    pub(crate) use ::solidcore_geometry4::prism::*;
    pub(crate) use ::solidcore_geometry5::prism::*;
    pub(crate) use ::solidcore_geometry6::prism::*;
    pub(crate) use ::solidcore_geometry7::prism::*;
    pub(crate) use ::solidcore_geometry9::prism::*;
    pub(crate) use ::solidcore_geometry10::prism::*;
    pub(crate) mod profile {
        pub(crate) use ::solidcore_base::prism::profile::*;
        pub(crate) use ::solidcore_geometry2::prism::profile::*;
        pub(crate) use ::solidcore_geometry3::prism::profile::*;
        pub(crate) use ::solidcore_geometry4::prism::profile::*;
        pub(crate) use ::solidcore_geometry5::prism::profile::*;
        pub(crate) use ::solidcore_geometry6::prism::profile::*;
        pub(crate) use ::solidcore_geometry7::prism::profile::*;
        pub(crate) use ::solidcore_geometry9::prism::profile::*;
        pub(crate) use ::solidcore_geometry10::prism::profile::*;
        pub(crate) mod line_family {
            pub(crate) use ::solidcore_geometry2::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry3::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry4::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry5::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry7::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry9::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry10::prism::profile::line_family::*;
            pub(crate) mod clip {
                pub(crate) use ::solidcore_geometry5::prism::profile::line_family::clip::*;
                pub(crate) use ::solidcore_geometry7::prism::profile::line_family::clip::*;
                pub(crate) use ::solidcore_geometry9::prism::profile::line_family::clip::*;
                pub(crate) use ::solidcore_geometry10::prism::profile::line_family::clip::*;
            }
        }
    }
    pub(crate) mod read {
        pub(crate) use ::solidcore_geometry4::prism::read::*;
        pub(crate) use ::solidcore_geometry5::prism::read::*;
        pub(crate) use ::solidcore_geometry6::prism::read::*;
        pub(crate) use ::solidcore_geometry10::prism::read::*;
    }
}
pub(crate) mod profile {
    pub(crate) use ::solidcore_base::profile::*;
    pub(crate) use crate::profile_count;
    pub(crate) use crate::profile_scope;
}
pub(crate) mod query {
    pub(crate) use ::solidcore_geom::query::*;
    pub(crate) use ::solidcore_geometry1::query::*;
    pub(crate) use ::solidcore_geometry3::query::*;
    pub(crate) use ::solidcore_geometry4::query::*;
    pub(crate) use ::solidcore_geometry5::query::*;
    pub(crate) use ::solidcore_geometry6::query::*;
    pub(crate) use ::solidcore_geometry7::query::*;
    pub(crate) use ::solidcore_geometry8::query::*;
    pub(crate) use ::solidcore_geometry9::query::*;
    pub(crate) mod api_queries {
        pub(crate) use ::solidcore_geometry3::query::api_queries::*;
        pub(crate) use ::solidcore_geometry8::query::api_queries::*;
    }
    pub(crate) mod brep {
        pub(crate) use ::solidcore_geom::query::brep::*;
        pub(crate) use ::solidcore_geometry4::query::brep::*;
        pub(crate) use ::solidcore_geometry6::query::brep::*;
        pub(crate) mod ray {
            pub(crate) use ::solidcore_geometry4::query::brep::ray::*;
            pub(crate) use ::solidcore_geometry6::query::brep::ray::*;
        }
    }
    pub(crate) mod curve_surface_gap {
        pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry6::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::*;
        pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::*;
        pub(crate) mod cone_residual {
            pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::cone_residual::*;
            pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::cone_residual::*;
        }
        pub(crate) mod polynomial_pieces {
            pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::polynomial_pieces::*;
            pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::polynomial_pieces::*;
        }
    }
    pub(crate) mod distance_bound {
        pub(crate) use ::solidcore_geometry4::query::distance_bound::*;
        pub(crate) use ::solidcore_geometry5::query::distance_bound::*;
        pub(crate) use ::solidcore_geometry8::query::distance_bound::*;
        pub(crate) use ::solidcore_geometry9::query::distance_bound::*;
    }
    pub(crate) mod edge {
        pub(crate) use ::solidcore_geometry4::query::edge::*;
        pub(crate) use ::solidcore_geometry6::query::edge::*;
        pub(crate) use ::solidcore_geometry8::query::edge::*;
    }
    pub(crate) mod face {
        pub(crate) use ::solidcore_geometry3::query::face::*;
        pub(crate) use ::solidcore_geometry4::query::face::*;
        pub(crate) use ::solidcore_geometry6::query::face::*;
        pub(crate) use ::solidcore_geometry8::query::face::*;
        pub(crate) mod bounds_memo {
            pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
            pub(crate) use ::solidcore_geometry6::query::face::bounds_memo::*;
        }
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::query::face::p1::*;
            pub(crate) use ::solidcore_geometry6::query::face::p1::*;
            pub(crate) use ::solidcore_geometry8::query::face::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::query::face::p2::*;
            pub(crate) use ::solidcore_geometry4::query::face::p2::*;
            pub(crate) use ::solidcore_geometry6::query::face::p2::*;
            pub(crate) use ::solidcore_geometry8::query::face::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::query::face::p3::*;
            pub(crate) use ::solidcore_geometry6::query::face::p3::*;
            pub(crate) use ::solidcore_geometry8::query::face::p3::*;
        }
    }
    pub(crate) mod r#loop {
        pub(crate) use ::solidcore_geometry4::query::r#loop::*;
        pub(crate) use ::solidcore_geometry5::query::r#loop::*;
        pub(crate) use ::solidcore_geometry6::query::r#loop::*;
        pub(crate) use ::solidcore_geometry8::query::r#loop::*;
    }
}
pub mod surface;
pub(crate) mod sweep {
    pub(crate) use ::solidcore_geometry4::sweep::*;
    pub(crate) use ::solidcore_geometry5::sweep::*;
    pub(crate) use ::solidcore_geometry6::sweep::*;
    pub(crate) use ::solidcore_geometry7::sweep::*;
    pub(crate) use ::solidcore_geometry10::sweep::*;
    pub(crate) mod section_blend {
        pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry5::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry6::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry7::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry10::sweep::section_blend::*;
    }
}

pub(crate) use beside::{count_apart, work_out_beside, works_alone, Beside};
pub(crate) use error::EntityRef;
pub(crate) use error::Result;
pub(crate) use error::SolidError;
pub(crate) use kernel::Caches;
pub(crate) use kernel::CancelToken;
pub(crate) use kernel::Kernel;
pub(crate) use kernel::KernelOptions;
pub(crate) use kernel::Rng;
pub(crate) use kernel::Tolerances;
pub(crate) use math::Point2;
pub(crate) use math::Point3;
pub(crate) use math::Transform;
pub(crate) use math::Vec2;
pub(crate) use math::Vec3;
pub(crate) use topology::Brep;
pub(crate) use topology::BrepId;
pub(crate) use topology::EdgeId;
pub(crate) use topology::FaceId;
pub(crate) use topology::LoopId;
pub(crate) use topology::ShellId;
pub(crate) use topology::VertexId;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_base::methods::*;
    pub(crate) use ::solidcore_geom::methods::*;
    pub(crate) use ::solidcore_geometry1::methods::*;
    pub(crate) use ::solidcore_geometry2::methods::*;
    pub(crate) use ::solidcore_geometry3::methods::*;
    pub(crate) use ::solidcore_geometry4::methods::*;
    pub(crate) use ::solidcore_geometry5::methods::*;
    pub(crate) use ::solidcore_geometry6::methods::*;
    pub(crate) use ::solidcore_geometry7::methods::*;
    pub(crate) use ::solidcore_geometry8::methods::*;
    pub(crate) use ::solidcore_geometry9::methods::*;
    pub(crate) use ::solidcore_geometry10::methods::*;
    pub use crate::intersect::surface_drop_lib::knot_lines::KnotLinesInIntersect;
    pub use crate::intersect::surface_drop_lib::p3::SurfaceInIntersect;
    pub use crate::intersect::surface_intersector::p1::TsectPntInIntersect;
    pub use crate::surface::sphere::SphereInIntersect;
    pub use crate::surface::surf_of_extrusion::p2::SurfOfExtrusionInIntersect;
    pub use crate::surface::surf_of_revolution::p2::SurfOfRevolutionInIntersect;
    pub use crate::surface::surface::p2::SurfaceInIntersectPart2;
    pub use crate::surface::surface::p7::SurfaceInIntersectPart3;
}
