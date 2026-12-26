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

pub(crate) mod b_spline_volume {
    pub(crate) use ::solidcore_geometry4::surface::b_spline_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::b_spline_volume::*;
    pub(crate) use ::solidcore_geometry6::surface::b_spline_volume::*;
}
pub mod b_spline_volume_n_lib;
pub mod ball_patch;
pub(crate) mod bend_volume {
    pub(crate) use ::solidcore_geom::surface::bend_volume::*;
    pub(crate) use ::solidcore_geometry4::surface::bend_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::bend_volume::*;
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
pub mod cone;
pub mod curve_bounded_surface;
pub mod distance_bound;
pub mod extend;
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
}
pub(crate) mod from_parameters {
    pub(crate) use ::solidcore_geometry5::surface::from_parameters::*;
    pub(crate) use ::solidcore_geometry7::surface::from_parameters::*;
}
pub mod implicit;
pub(crate) mod mid_joint {
    pub(crate) use ::solidcore_geometry5::surface::mid_joint::*;
    pub(crate) use ::solidcore_geometry7::surface::mid_joint::*;
}
pub(crate) mod normal_cone {
    pub(crate) use ::solidcore_geometry5::surface::normal_cone::*;
    pub(crate) use ::solidcore_geometry7::surface::normal_cone::*;
}
pub mod offset_definition;
pub mod offset_surface;
pub(crate) mod offset_wall {
    pub(crate) use ::solidcore_geometry5::surface::offset_wall::*;
    pub(crate) use ::solidcore_geometry7::surface::offset_wall::*;
}
pub mod plane;
pub mod procedural_blend;
pub(crate) mod procedural_sweep {
    pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry6::surface::procedural_sweep::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::*;
    pub(crate) mod cylinder_section {
        pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::cylinder_section::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::cylinder_section::*;
    }
    pub(crate) mod meridian_separator {
        pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::meridian_separator::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::meridian_separator::*;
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
}
pub(crate) mod recognise {
    pub(crate) use ::solidcore_geometry5::surface::recognise::*;
    pub(crate) use ::solidcore_geometry7::surface::recognise::*;
}
pub(crate) mod relief_field {
    pub(crate) use ::solidcore_geometry4::surface::relief_field::*;
    pub(crate) use ::solidcore_geometry7::surface::relief_field::*;
}
pub(crate) mod side {
    pub(crate) use ::solidcore_geometry3::surface::side::*;
    pub(crate) use ::solidcore_geometry4::surface::side::*;
    pub(crate) use ::solidcore_geometry6::surface::side::*;
}
pub mod sphere;
pub mod srf_in_volume;
pub mod step_window;
pub mod surf_of_extrusion;
pub mod surf_of_revolution;
#[allow(clippy::module_inception)]
pub mod surface;
pub mod surface_cache;
pub mod surface_point_solve;
pub mod torus;
pub mod trim_srf_cache;
pub(crate) mod twist_volume {
    pub(crate) use ::solidcore_geom::surface::twist_volume::*;
    pub(crate) use ::solidcore_geometry4::surface::twist_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::twist_volume::*;
}
pub(crate) mod unbend_volume {
    pub(crate) use ::solidcore_geom::surface::unbend_volume::*;
    pub(crate) use ::solidcore_geometry4::surface::unbend_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::unbend_volume::*;
}
pub mod volume;
