// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::*;
pub(crate) use ::solidcore_geom::surface::*;
pub(crate) use ::solidcore_geometry1::surface::*;
pub(crate) use ::solidcore_geometry2::surface::*;
pub(crate) use ::solidcore_geometry3::surface::*;
pub(crate) use ::solidcore_geometry4::surface::*;
pub(crate) use ::solidcore_geometry5::surface::*;

pub mod b_spline_volume;
pub(crate) mod ball_patch {
    pub(crate) use ::solidcore_geometry4::surface::ball_patch::*;
    pub(crate) use ::solidcore_geometry5::surface::ball_patch::*;
}
pub(crate) mod bend_volume {
    pub(crate) use ::solidcore_geom::surface::bend_volume::*;
    pub(crate) use ::solidcore_geometry4::surface::bend_volume::*;
    pub(crate) use ::solidcore_geometry5::surface::bend_volume::*;
}
pub mod bspline_coincide;
pub mod cone;
pub mod curve_bounded_surface;
pub(crate) mod distance_bound {
    pub(crate) use ::solidcore_geometry4::surface::distance_bound::*;
    pub(crate) use ::solidcore_geometry5::surface::distance_bound::*;
}
pub mod extend;
pub mod face_pair;
pub mod implicit;
pub mod offset_definition;
pub mod offset_surface;
pub mod plane;
pub mod procedural_blend;
pub mod procedural_sweep;
pub mod side;
pub mod sphere;
pub mod srf_in_volume;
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
