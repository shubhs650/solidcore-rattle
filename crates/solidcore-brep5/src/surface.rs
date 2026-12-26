// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::*;
pub(crate) use ::solidcore_geom::surface::*;
pub(crate) use ::solidcore_geometry1::surface::*;
pub(crate) use ::solidcore_geometry2::surface::*;
pub(crate) use ::solidcore_geometry3::surface::*;
pub(crate) use ::solidcore_geometry4::surface::*;
pub(crate) use ::solidcore_geometry5::surface::*;
pub(crate) use ::solidcore_geometry6::surface::*;
pub(crate) use ::solidcore_geometry7::surface::*;
pub(crate) use ::solidcore_geometry8::surface::*;
pub(crate) use ::solidcore_geometry9::surface::*;
pub(crate) use ::solidcore_geometry10::surface::*;
pub(crate) use ::solidcore_intersect::surface::*;
pub(crate) use ::solidcore_brep1::surface::*;
pub(crate) use ::solidcore_brep2::surface::*;
pub(crate) use ::solidcore_brep3::surface::*;
pub(crate) use ::solidcore_brep4::surface::*;

pub(crate) mod b_spline_volume {
    pub(crate) use ::solidcore_geometry4::surface::b_spline_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::b_spline_volume::*;
    pub(crate) use ::solidcore_geometry6::surface::b_spline_volume::*;
}
pub(crate) mod b_spline_volume_n_lib {
    pub(crate) use ::solidcore_geometry4::surface::b_spline_volume_n_lib::*;
    pub(crate) use ::solidcore_geometry8::surface::b_spline_volume_n_lib::*;
    pub(crate) use ::solidcore_geometry9::surface::b_spline_volume_n_lib::*;
}
pub(crate) mod ball_patch {
    pub(crate) use ::solidcore_geometry4::surface::ball_patch::*;
    pub(crate) use ::solidcore_geometry5::surface::ball_patch::*;
    pub(crate) use ::solidcore_geometry8::surface::ball_patch::*;
    pub(crate) use ::solidcore_geometry9::surface::ball_patch::*;
}
pub(crate) mod bend_volume {
    pub(crate) use ::solidcore_geom::surface::bend_volume::*;
    pub(crate) use ::solidcore_geometry4::surface::bend_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::bend_volume::*;
    pub(crate) use ::solidcore_geometry9::surface::bend_volume::*;
}
pub(crate) mod bspline_coincide {
    pub(crate) use ::solidcore_geometry1::surface::bspline_coincide::*;
    pub(crate) use ::solidcore_geometry2::surface::bspline_coincide::*;
    pub(crate) use ::solidcore_geometry4::surface::bspline_coincide::*;
    pub(crate) use ::solidcore_geometry6::surface::bspline_coincide::*;
    pub(crate) mod extrusion {
        pub(crate) use ::solidcore_geometry4::surface::bspline_coincide::extrusion::*;
        pub(crate) use ::solidcore_geometry6::surface::bspline_coincide::extrusion::*;
    }
}
pub(crate) mod cone {
    pub(crate) use ::solidcore_geometry4::surface::cone::*;
    pub(crate) use ::solidcore_geometry5::surface::cone::*;
    pub(crate) use ::solidcore_geometry6::surface::cone::*;
    pub(crate) use ::solidcore_geometry7::surface::cone::*;
    pub(crate) use ::solidcore_geometry8::surface::cone::*;
    pub(crate) use ::solidcore_geometry9::surface::cone::*;
    pub(crate) use ::solidcore_geometry10::surface::cone::*;
    pub(crate) mod continued {
        pub(crate) use ::solidcore_geometry5::surface::cone::continued::*;
        pub(crate) use ::solidcore_geometry10::surface::cone::continued::*;
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::surface::cone::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::cone::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::cone::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::cone::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry5::surface::cone::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::cone::p2::*;
        pub(crate) use ::solidcore_geometry7::surface::cone::p2::*;
        pub(crate) use ::solidcore_geometry8::surface::cone::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::cone::p2::*;
        pub(crate) use ::solidcore_geometry10::surface::cone::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::surface::cone::p3::*;
        pub(crate) use ::solidcore_geometry5::surface::cone::p3::*;
        pub(crate) use ::solidcore_geometry6::surface::cone::p3::*;
        pub(crate) use ::solidcore_geometry7::surface::cone::p3::*;
        pub(crate) use ::solidcore_geometry9::surface::cone::p3::*;
        pub(crate) use ::solidcore_geometry10::surface::cone::p3::*;
    }
    pub(crate) mod ray {
        pub(crate) use ::solidcore_geometry5::surface::cone::ray::*;
        pub(crate) use ::solidcore_geometry9::surface::cone::ray::*;
    }
}
pub(crate) mod continued {
    pub(crate) use ::solidcore_geometry5::surface::continued::*;
    pub(crate) use ::solidcore_geometry10::surface::continued::*;
}
pub(crate) mod curve_bounded_surface {
    pub(crate) use ::solidcore_geometry4::surface::curve_bounded_surface::*;
    pub(crate) use ::solidcore_geometry6::surface::curve_bounded_surface::*;
    pub(crate) use ::solidcore_geometry8::surface::curve_bounded_surface::*;
    pub(crate) use ::solidcore_geometry9::surface::curve_bounded_surface::*;
}
pub(crate) mod distance_bound {
    pub(crate) use ::solidcore_geometry4::surface::distance_bound::*;
    pub(crate) use ::solidcore_geometry5::surface::distance_bound::*;
    pub(crate) use ::solidcore_geometry8::surface::distance_bound::*;
    pub(crate) use ::solidcore_geometry9::surface::distance_bound::*;
}
pub(crate) mod extend {
    pub(crate) use ::solidcore_base::surface::extend::*;
    pub(crate) use ::solidcore_geometry3::surface::extend::*;
    pub(crate) use ::solidcore_geometry4::surface::extend::*;
    pub(crate) use ::solidcore_geometry5::surface::extend::*;
    pub(crate) use ::solidcore_geometry6::surface::extend::*;
    pub(crate) use ::solidcore_geometry7::surface::extend::*;
    pub(crate) use ::solidcore_geometry8::surface::extend::*;
    pub(crate) use ::solidcore_geometry9::surface::extend::*;
    pub(crate) use ::solidcore_geometry10::surface::extend::*;
    pub(crate) mod analytic {
        pub(crate) use ::solidcore_geometry5::surface::extend::analytic::*;
        pub(crate) use ::solidcore_geometry7::surface::extend::analytic::*;
        pub(crate) use ::solidcore_geometry10::surface::extend::analytic::*;
    }
    pub(crate) mod ball {
        pub(crate) use ::solidcore_geometry5::surface::extend::ball::*;
        pub(crate) use ::solidcore_geometry10::surface::extend::ball::*;
    }
    pub(crate) mod blend {
        pub(crate) use ::solidcore_geometry5::surface::extend::blend::*;
        pub(crate) use ::solidcore_geometry7::surface::extend::blend::*;
        pub(crate) use ::solidcore_geometry10::surface::extend::blend::*;
    }
    pub(crate) mod measure {
        pub(crate) use ::solidcore_geometry3::surface::extend::measure::*;
        pub(crate) use ::solidcore_geometry4::surface::extend::measure::*;
    }
    pub(crate) mod sides {
        pub(crate) use ::solidcore_geometry5::surface::extend::sides::*;
        pub(crate) use ::solidcore_geometry7::surface::extend::sides::*;
        pub(crate) use ::solidcore_geometry10::surface::extend::sides::*;
    }
}
pub(crate) mod face_pair {
    pub(crate) use ::solidcore_geometry3::surface::face_pair::*;
    pub(crate) use ::solidcore_geometry4::surface::face_pair::*;
    pub(crate) use ::solidcore_geometry6::surface::face_pair::*;
}
pub(crate) mod face_pair_cylinder {
    pub(crate) use ::solidcore_geometry3::surface::face_pair_cylinder::*;
    pub(crate) use ::solidcore_geometry7::surface::face_pair_cylinder::*;
}
pub(crate) mod face_surface {
    pub(crate) use ::solidcore_geometry5::surface::face_surface::*;
    pub(crate) use ::solidcore_geometry7::surface::face_surface::*;
    pub(crate) use ::solidcore_geometry10::surface::face_surface::*;
}
pub(crate) mod from_parameters {
    pub(crate) use ::solidcore_geometry5::surface::from_parameters::*;
    pub(crate) use ::solidcore_geometry7::surface::from_parameters::*;
    pub(crate) use ::solidcore_geometry10::surface::from_parameters::*;
}
pub(crate) mod implicit {
    pub(crate) use ::solidcore_geometry2::surface::implicit::*;
    pub(crate) use ::solidcore_geometry3::surface::implicit::*;
    pub(crate) use ::solidcore_geometry6::surface::implicit::*;
    pub(crate) use ::solidcore_geometry8::surface::implicit::*;
    pub(crate) use ::solidcore_geometry9::surface::implicit::*;
    pub(crate) use ::solidcore_geometry10::surface::implicit::*;
}
pub(crate) mod mid_joint {
    pub(crate) use ::solidcore_geometry5::surface::mid_joint::*;
    pub(crate) use ::solidcore_geometry7::surface::mid_joint::*;
}
pub(crate) mod normal_cone {
    pub(crate) use ::solidcore_geometry5::surface::normal_cone::*;
    pub(crate) use ::solidcore_geometry7::surface::normal_cone::*;
    pub(crate) use ::solidcore_geometry10::surface::normal_cone::*;
}
pub(crate) mod offset_definition {
    pub(crate) use ::solidcore_geometry4::surface::offset_definition::*;
    pub(crate) use ::solidcore_geometry6::surface::offset_definition::*;
    pub(crate) use ::solidcore_geometry8::surface::offset_definition::*;
    pub(crate) use ::solidcore_geometry9::surface::offset_definition::*;
}
pub mod offset_surface;
pub(crate) mod offset_wall {
    pub(crate) use ::solidcore_geometry5::surface::offset_wall::*;
    pub(crate) use ::solidcore_geometry7::surface::offset_wall::*;
    pub(crate) use ::solidcore_geometry10::surface::offset_wall::*;
}
pub(crate) mod plane {
    pub(crate) use ::solidcore_geometry4::surface::plane::*;
    pub(crate) use ::solidcore_geometry5::surface::plane::*;
    pub(crate) use ::solidcore_geometry6::surface::plane::*;
    pub(crate) use ::solidcore_geometry7::surface::plane::*;
    pub(crate) use ::solidcore_geometry8::surface::plane::*;
    pub(crate) use ::solidcore_geometry9::surface::plane::*;
    pub(crate) use ::solidcore_geometry10::surface::plane::*;
    pub(crate) use ::solidcore_intersect::surface::plane::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::surface::plane::p1::*;
        pub(crate) use ::solidcore_geometry5::surface::plane::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::plane::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::plane::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::plane::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;
        pub(crate) use ::solidcore_geometry5::surface::plane::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::plane::p2::*;
        pub(crate) use ::solidcore_geometry8::surface::plane::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::plane::p2::*;
        pub(crate) use ::solidcore_intersect::surface::plane::p2::*;
    }
    pub(crate) mod spline_section {
        pub(crate) use ::solidcore_geometry5::surface::plane::spline_section::*;
        pub(crate) use ::solidcore_geometry7::surface::plane::spline_section::*;
        pub(crate) use ::solidcore_geometry10::surface::plane::spline_section::*;
    }
}
pub(crate) mod procedural_blend {
    pub(crate) use ::solidcore_base::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry4::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry5::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry6::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry8::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry9::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry10::surface::procedural_blend::*;
    pub(crate) use ::solidcore_brep1::surface::procedural_blend::*;
    pub(crate) use ::solidcore_brep4::surface::procedural_blend::*;
    pub(crate) mod bead {
        pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
        pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
    }
    pub(crate) mod convert {
        pub(crate) use ::solidcore_geometry5::surface::procedural_blend::convert::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_blend::convert::*;
        pub(crate) use ::solidcore_geometry10::surface::procedural_blend::convert::*;
    }
    pub(crate) mod corner {
        pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;
        pub(crate) use ::solidcore_geometry6::surface::procedural_blend::corner::*;
        pub(crate) use ::solidcore_geometry8::surface::procedural_blend::corner::*;
        pub(crate) use ::solidcore_geometry9::surface::procedural_blend::corner::*;
        pub(crate) use ::solidcore_geometry10::surface::procedural_blend::corner::*;
        pub(crate) use ::solidcore_brep1::surface::procedural_blend::corner::*;
    }
    pub(crate) mod exact {
        pub(crate) use ::solidcore_geometry4::surface::procedural_blend::exact::*;
        pub(crate) use ::solidcore_geometry6::surface::procedural_blend::exact::*;
        pub(crate) use ::solidcore_geometry8::surface::procedural_blend::exact::*;
        pub(crate) use ::solidcore_geometry9::surface::procedural_blend::exact::*;
    }
    pub(crate) mod offset {
        pub(crate) use ::solidcore_geometry5::surface::procedural_blend::offset::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_blend::offset::*;
        pub(crate) use ::solidcore_geometry10::surface::procedural_blend::offset::*;
    }
}
pub(crate) mod procedural_sweep {
    pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry6::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry10::surface::procedural_sweep::*;
    pub(crate) mod cylinder_section {
        pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::cylinder_section::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::cylinder_section::*;
        pub(crate) use ::solidcore_geometry10::surface::procedural_sweep::cylinder_section::*;
    }
    pub(crate) mod meridian_separator {
        pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::meridian_separator::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::meridian_separator::*;
    }
    pub(crate) mod record {
        pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::record::*;
        pub(crate) use ::solidcore_geometry10::surface::procedural_sweep::record::*;
    }
    pub(crate) mod refined_net {
        pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::refined_net::*;
        pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::refined_net::*;
        pub(crate) use ::solidcore_geometry6::surface::procedural_sweep::refined_net::*;
    }
    pub(crate) mod section_order {
        pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::section_order::*;
        pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::section_order::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::section_order::*;
    }
}
pub(crate) mod reach {
    pub(crate) use ::solidcore_geometry5::surface::reach::*;
    pub(crate) use ::solidcore_geometry7::surface::reach::*;
    pub(crate) use ::solidcore_geometry10::surface::reach::*;
}
pub(crate) mod recognise {
    pub(crate) use ::solidcore_geometry5::surface::recognise::*;
    pub(crate) use ::solidcore_geometry7::surface::recognise::*;
    pub(crate) use ::solidcore_geometry9::surface::recognise::*;
    pub(crate) use ::solidcore_geometry10::surface::recognise::*;
}
pub(crate) mod relief_field {
    pub(crate) use ::solidcore_geometry4::surface::relief_field::*;
    pub(crate) use ::solidcore_geometry7::surface::relief_field::*;
}
pub(crate) mod side {
    pub(crate) use ::solidcore_geometry3::surface::side::*;
    pub(crate) use ::solidcore_geometry4::surface::side::*;
    pub(crate) use ::solidcore_geometry6::surface::side::*;
    pub(crate) use ::solidcore_geometry9::surface::side::*;
}
pub(crate) mod sphere {
    pub(crate) use ::solidcore_geometry4::surface::sphere::*;
    pub(crate) use ::solidcore_geometry6::surface::sphere::*;
    pub(crate) use ::solidcore_geometry8::surface::sphere::*;
    pub(crate) use ::solidcore_geometry9::surface::sphere::*;
    pub(crate) use ::solidcore_intersect::surface::sphere::*;
}
pub(crate) mod spline_seam {
    pub(crate) use ::solidcore_geometry4::surface::spline_seam::*;
    pub(crate) use ::solidcore_geometry10::surface::spline_seam::*;
}
pub(crate) mod srf_in_volume {
    pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::srf_in_volume::*;
    pub(crate) use ::solidcore_geometry6::surface::srf_in_volume::*;
    pub(crate) use ::solidcore_geometry8::surface::srf_in_volume::*;
    pub(crate) use ::solidcore_geometry9::surface::srf_in_volume::*;
    pub(crate) use ::solidcore_geometry10::surface::srf_in_volume::*;
}
pub(crate) mod step_window {
    pub(crate) use ::solidcore_geometry5::surface::step_window::*;
    pub(crate) use ::solidcore_geometry7::surface::step_window::*;
    pub(crate) use ::solidcore_geometry8::surface::step_window::*;
    pub(crate) use ::solidcore_geometry9::surface::step_window::*;
    pub(crate) use ::solidcore_geometry10::surface::step_window::*;
}
pub(crate) mod surf_of_extrusion {
    pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::*;
    pub(crate) use ::solidcore_geometry5::surface::surf_of_extrusion::*;
    pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::*;
    pub(crate) use ::solidcore_geometry7::surface::surf_of_extrusion::*;
    pub(crate) use ::solidcore_geometry8::surface::surf_of_extrusion::*;
    pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::*;
    pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::*;
    pub(crate) use ::solidcore_intersect::surface::surf_of_extrusion::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::surf_of_extrusion::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::p2::*;
        pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::p2::*;
        pub(crate) use ::solidcore_intersect::surface::surf_of_extrusion::p2::*;
    }
    pub(crate) mod plane_patch {
        pub(crate) use ::solidcore_geometry5::surface::surf_of_extrusion::plane_patch::*;
        pub(crate) use ::solidcore_geometry7::surface::surf_of_extrusion::plane_patch::*;
        pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::plane_patch::*;
    }
}
pub(crate) mod surf_of_revolution {
    pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::*;
    pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::*;
    pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::*;
    pub(crate) use ::solidcore_geometry7::surface::surf_of_revolution::*;
    pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::*;
    pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::*;
    pub(crate) use ::solidcore_geometry10::surface::surf_of_revolution::*;
    pub(crate) use ::solidcore_intersect::surface::surf_of_revolution::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p2::*;
        pub(crate) use ::solidcore_geometry10::surface::surf_of_revolution::p2::*;
        pub(crate) use ::solidcore_intersect::surface::surf_of_revolution::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p3::*;
        pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p3::*;
        pub(crate) use ::solidcore_geometry7::surface::surf_of_revolution::p3::*;
        pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::p3::*;
        pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p3::*;
    }
}
pub(crate) mod surface {
    pub(crate) use ::solidcore_base::surface::surface::*;
    pub(crate) use ::solidcore_geom::surface::surface::*;
    pub(crate) use ::solidcore_geometry2::surface::surface::*;
    pub(crate) use ::solidcore_geometry3::surface::surface::*;
    pub(crate) use ::solidcore_geometry4::surface::surface::*;
    pub(crate) use ::solidcore_geometry5::surface::surface::*;
    pub(crate) use ::solidcore_geometry6::surface::surface::*;
    pub(crate) use ::solidcore_geometry7::surface::surface::*;
    pub(crate) use ::solidcore_geometry8::surface::surface::*;
    pub(crate) use ::solidcore_geometry9::surface::surface::*;
    pub(crate) use ::solidcore_geometry10::surface::surface::*;
    pub(crate) use ::solidcore_intersect::surface::surface::*;
    pub(crate) use ::solidcore_brep2::surface::surface::*;
    pub(crate) use ::solidcore_brep3::surface::surface::*;
    pub(crate) use ::solidcore_brep4::surface::surface::*;
    pub(crate) mod approximate {
        pub(crate) use ::solidcore_geometry3::surface::surface::approximate::*;
        pub(crate) use ::solidcore_geometry5::surface::surface::approximate::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::approximate::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::approximate::*;
    }
    pub(crate) mod assert_valid {
        pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::*;
        pub(crate) use ::solidcore_geometry5::surface::surface::assert_valid::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::assert_valid::*;
        pub(crate) use ::solidcore_geometry10::surface::surface::assert_valid::*;
        pub(crate) use ::solidcore_intersect::surface::surface::assert_valid::*;
        pub(crate) use ::solidcore_brep2::surface::surface::assert_valid::*;
        pub(crate) mod wrapped {
            pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::wrapped::*;
            pub(crate) use ::solidcore_intersect::surface::surface::assert_valid::wrapped::*;
            pub(crate) use ::solidcore_brep2::surface::surface::assert_valid::wrapped::*;
        }
    }
    pub(crate) mod certified_line {
        pub(crate) use ::solidcore_base::surface::surface::certified_line::*;
        pub(crate) use ::solidcore_geometry2::surface::surface::certified_line::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::certified_line::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::certified_line::*;
    }
    pub(crate) mod exact_pieces {
        pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;
        pub(crate) use ::solidcore_geometry5::surface::surface::exact_pieces::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::exact_pieces::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::exact_pieces::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::exact_pieces::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::exact_pieces::*;
        pub(crate) use ::solidcore_geometry10::surface::surface::exact_pieces::*;
    }
    pub(crate) mod fold_certificate {
        pub(crate) use ::solidcore_geometry4::surface::surface::fold_certificate::*;
        pub(crate) use ::solidcore_geometry5::surface::surface::fold_certificate::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::fold_certificate::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::fold_certificate::*;
        pub(crate) mod analytic {
            pub(crate) use ::solidcore_geometry5::surface::surface::fold_certificate::analytic::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::fold_certificate::analytic::*;
        }
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geom::surface::surface::p1::*;
        pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p1::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p1::*;
        pub(crate) use ::solidcore_geometry10::surface::surface::p1::*;
    }
    pub(crate) mod p10 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p10::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p10::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p10::*;
    }
    pub(crate) mod p11 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p11::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p11::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p11::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_base::surface::surface::p2::*;
        pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
        pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p2::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p2::*;
        pub(crate) use ::solidcore_geometry10::surface::surface::p2::*;
        pub(crate) use ::solidcore_intersect::surface::surface::p2::*;
        pub(crate) use ::solidcore_brep3::surface::surface::p2::*;
        pub(crate) use ::solidcore_brep4::surface::surface::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p3::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p3::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::p3::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p3::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p3::*;
        pub(crate) use ::solidcore_geometry10::surface::surface::p3::*;
    }
    pub(crate) mod p4 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p4::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p4::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p4::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p4::*;
    }
    pub(crate) mod p5 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p5::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p5::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::p5::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p5::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p5::*;
        pub(crate) use ::solidcore_geometry10::surface::surface::p5::*;
    }
    pub(crate) mod p6 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p6::*;
        pub(crate) use ::solidcore_geometry5::surface::surface::p6::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p6::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::p6::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p6::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p6::*;
    }
    pub(crate) mod p7 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p7::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p7::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p7::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p7::*;
        pub(crate) use ::solidcore_intersect::surface::surface::p7::*;
    }
    pub(crate) mod p8 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p8::*;
        pub(crate) use ::solidcore_geometry5::surface::surface::p8::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p8::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p8::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p8::*;
    }
    pub(crate) mod p9 {
        pub(crate) use ::solidcore_geometry4::surface::surface::p9::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::p9::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::p9::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::p9::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::p9::*;
    }
    pub(crate) mod trim_row_gap {
        pub(crate) use ::solidcore_geometry4::surface::surface::trim_row_gap::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::trim_row_gap::*;
    }
}
pub(crate) mod surface_cache {
    pub(crate) use ::solidcore_geometry4::surface::surface_cache::*;
    pub(crate) use ::solidcore_geometry5::surface::surface_cache::*;
    pub(crate) use ::solidcore_geometry6::surface::surface_cache::*;
    pub(crate) use ::solidcore_geometry8::surface::surface_cache::*;
    pub(crate) use ::solidcore_geometry9::surface::surface_cache::*;
    pub(crate) use ::solidcore_geometry10::surface::surface_cache::*;
    pub(crate) mod face_context {
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::face_context::*;
        pub(crate) use ::solidcore_geometry10::surface::surface_cache::face_context::*;
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::surface::surface_cache::p1::*;
        pub(crate) use ::solidcore_geometry5::surface::surface_cache::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_cache::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_cache::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::surface::surface_cache::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::p2::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_cache::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_cache::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::surface::surface_cache::p3::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::p3::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_cache::p3::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_cache::p3::*;
    }
}
pub(crate) mod surface_point_solve {
    pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::*;
    pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::*;
    pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::*;
    pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::*;
    pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::*;
    pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
        pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p1::*;
        pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p2::*;
        pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::p2::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p3::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p3::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::p3::*;
    }
}
pub(crate) mod torus {
    pub(crate) use ::solidcore_geometry4::surface::torus::*;
    pub(crate) use ::solidcore_geometry6::surface::torus::*;
    pub(crate) use ::solidcore_geometry8::surface::torus::*;
    pub(crate) use ::solidcore_geometry9::surface::torus::*;
}
pub(crate) mod trim_srf_cache {
    pub(crate) use ::solidcore_geometry4::surface::trim_srf_cache::*;
    pub(crate) use ::solidcore_geometry6::surface::trim_srf_cache::*;
    pub(crate) use ::solidcore_geometry8::surface::trim_srf_cache::*;
    pub(crate) use ::solidcore_geometry9::surface::trim_srf_cache::*;
}
pub(crate) mod twist_volume {
    pub(crate) use ::solidcore_geom::surface::twist_volume::*;
    pub(crate) use ::solidcore_geometry4::surface::twist_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::twist_volume::*;
    pub(crate) use ::solidcore_geometry9::surface::twist_volume::*;
}
pub(crate) mod unbend_volume {
    pub(crate) use ::solidcore_geom::surface::unbend_volume::*;
    pub(crate) use ::solidcore_geometry4::surface::unbend_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::unbend_volume::*;
    pub(crate) use ::solidcore_geometry9::surface::unbend_volume::*;
}
pub(crate) mod volume {
    pub(crate) use ::solidcore_geom::surface::volume::*;
    pub(crate) use ::solidcore_geometry4::surface::volume::*;
    pub(crate) use ::solidcore_geometry5::surface::volume::*;
    pub(crate) use ::solidcore_geometry6::surface::volume::*;
    pub(crate) use ::solidcore_geometry8::surface::volume::*;
    pub(crate) use ::solidcore_geometry9::surface::volume::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geom::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry4::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry5::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry8::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry9::surface::volume::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::surface::volume::p2::*;
        pub(crate) use ::solidcore_geometry5::surface::volume::p2::*;
        pub(crate) use ::solidcore_geometry8::surface::volume::p2::*;
        pub(crate) use ::solidcore_geometry9::surface::volume::p2::*;
    }
}
