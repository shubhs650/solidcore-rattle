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

pub(crate) mod b_spline_volume {
    pub(crate) use ::solidcore_geometry4::surface::b_spline_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::b_spline_volume::*;
    pub(crate) use ::solidcore_geometry6::surface::b_spline_volume::*;
}
pub(crate) mod ball_patch {
    pub(crate) use ::solidcore_geometry4::surface::ball_patch::*;
    pub(crate) use ::solidcore_geometry5::surface::ball_patch::*;
}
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
pub(crate) mod curve_bounded_surface {
    pub(crate) use ::solidcore_geometry4::surface::curve_bounded_surface::*;
    pub(crate) use ::solidcore_geometry6::surface::curve_bounded_surface::*;
}
pub(crate) mod distance_bound {
    pub(crate) use ::solidcore_geometry4::surface::distance_bound::*;
    pub(crate) use ::solidcore_geometry5::surface::distance_bound::*;
}
pub mod extend;
pub(crate) mod face_pair {
    pub(crate) use ::solidcore_geometry3::surface::face_pair::*;
    pub(crate) use ::solidcore_geometry4::surface::face_pair::*;
    pub(crate) use ::solidcore_geometry6::surface::face_pair::*;
}
pub mod face_pair_cylinder;
pub mod face_surface;
pub mod from_parameters;
pub(crate) mod implicit {
    pub(crate) use ::solidcore_geometry2::surface::implicit::*;
    pub(crate) use ::solidcore_geometry3::surface::implicit::*;
    pub(crate) use ::solidcore_geometry6::surface::implicit::*;
}
pub mod mid_joint;
pub mod normal_cone;
pub(crate) mod offset_definition {
    pub(crate) use ::solidcore_geometry4::surface::offset_definition::*;
    pub(crate) use ::solidcore_geometry6::surface::offset_definition::*;
}
pub(crate) mod offset_surface {
    pub(crate) use ::solidcore_geometry4::surface::offset_surface::*;
    pub(crate) use ::solidcore_geometry6::surface::offset_surface::*;
}
pub mod offset_wall;
pub mod plane;
pub mod procedural_blend;
pub mod procedural_sweep;
pub mod reach;
pub mod recognise;
pub mod relief_field;
pub(crate) mod side {
    pub(crate) use ::solidcore_geometry3::surface::side::*;
    pub(crate) use ::solidcore_geometry4::surface::side::*;
    pub(crate) use ::solidcore_geometry6::surface::side::*;
}
pub(crate) mod sphere {
    pub(crate) use ::solidcore_geometry4::surface::sphere::*;
    pub(crate) use ::solidcore_geometry6::surface::sphere::*;
}
pub(crate) mod srf_in_volume {
    pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::srf_in_volume::*;
    pub(crate) use ::solidcore_geometry6::surface::srf_in_volume::*;
}
pub mod step_window;
pub mod surf_of_extrusion;
pub mod surf_of_revolution;
#[allow(clippy::module_inception)]
pub mod surface;
pub(crate) mod surface_cache {
    pub(crate) use ::solidcore_geometry4::surface::surface_cache::*;
    pub(crate) use ::solidcore_geometry5::surface::surface_cache::*;
    pub(crate) use ::solidcore_geometry6::surface::surface_cache::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::surface::surface_cache::p1::*;
        pub(crate) use ::solidcore_geometry5::surface::surface_cache::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::surface::surface_cache::p2::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::surface::surface_cache::p3::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::p3::*;
    }
}
pub mod surface_point_solve;
pub(crate) mod torus {
    pub(crate) use ::solidcore_geometry4::surface::torus::*;
    pub(crate) use ::solidcore_geometry6::surface::torus::*;
}
pub(crate) mod trim_srf_cache {
    pub(crate) use ::solidcore_geometry4::surface::trim_srf_cache::*;
    pub(crate) use ::solidcore_geometry6::surface::trim_srf_cache::*;
}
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
pub(crate) mod volume {
    pub(crate) use ::solidcore_geom::surface::volume::*;
    pub(crate) use ::solidcore_geometry4::surface::volume::*;
    pub(crate) use ::solidcore_geometry5::surface::volume::*;
    pub(crate) use ::solidcore_geometry6::surface::volume::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geom::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry4::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry5::surface::volume::p1::*;
        pub(crate) use ::solidcore_geometry6::surface::volume::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::surface::volume::p2::*;
        pub(crate) use ::solidcore_geometry5::surface::volume::p2::*;
    }
}
