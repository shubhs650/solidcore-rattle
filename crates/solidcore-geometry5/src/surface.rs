// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::*;
pub(crate) use ::solidcore_geom::surface::*;
pub(crate) use ::solidcore_geometry1::surface::*;
pub(crate) use ::solidcore_geometry2::surface::*;
pub(crate) use ::solidcore_geometry3::surface::*;
pub(crate) use ::solidcore_geometry4::surface::*;

pub mod b_spline_volume;
pub mod ball_patch;
pub mod bend_volume;
pub(crate) mod bspline_coincide {
    pub(crate) use ::solidcore_geometry1::surface::bspline_coincide::*;
    pub(crate) use ::solidcore_geometry2::surface::bspline_coincide::*;
    pub(crate) use ::solidcore_geometry4::surface::bspline_coincide::*;
}
pub mod cone;
pub mod continued;
pub mod distance_bound;
pub mod extend;
pub(crate) mod face_pair {
    pub(crate) use ::solidcore_geometry3::surface::face_pair::*;
    pub(crate) use ::solidcore_geometry4::surface::face_pair::*;
}
pub mod face_surface;
pub mod from_parameters;
pub(crate) mod implicit {
    pub(crate) use ::solidcore_geometry2::surface::implicit::*;
    pub(crate) use ::solidcore_geometry3::surface::implicit::*;
}
pub mod mid_joint;
pub mod normal_cone;
pub mod offset_wall;
pub mod plane;
pub mod procedural_blend;
pub mod procedural_sweep;
pub mod reach;
pub mod recognise;
pub(crate) mod side {
    pub(crate) use ::solidcore_geometry3::surface::side::*;
    pub(crate) use ::solidcore_geometry4::surface::side::*;
}
pub mod srf_in_volume;
pub mod step_window;
pub mod surf_of_extrusion;
pub mod surf_of_revolution;
#[allow(clippy::module_inception)]
pub mod surface;
pub mod surface_cache;
pub(crate) mod surface_point_solve {
    pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::*;
    pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
        pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p1::*;
    }
}
pub mod twist_volume;
pub mod unbend_volume;
pub mod volume;
