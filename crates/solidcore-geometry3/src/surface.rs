// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::*;
pub(crate) use ::solidcore_geom::surface::*;
pub(crate) use ::solidcore_geometry1::surface::*;
pub(crate) use ::solidcore_geometry2::surface::*;

pub(crate) mod bspline_coincide {
    pub(crate) use ::solidcore_geometry1::surface::bspline_coincide::*;
    pub(crate) use ::solidcore_geometry2::surface::bspline_coincide::*;
}
pub mod extend;
pub mod face_pair;
pub mod face_pair_cylinder;
pub mod implicit;
pub mod mid_sheet;
pub(crate) mod procedural_blend {
    pub(crate) use ::solidcore_base::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
    pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
    pub(crate) mod bead {
        pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
        pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
    }
}
pub mod procedural_sweep;
pub mod side;
#[allow(clippy::module_inception)]
pub mod surface;
