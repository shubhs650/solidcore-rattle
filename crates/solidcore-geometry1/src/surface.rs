// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::*;
pub(crate) use ::solidcore_geom::surface::*;

pub mod bspline_coincide;
pub mod cone_gap;
pub mod cylinder_circle;
pub mod procedural_blend;
pub mod procedural_sweep;
pub(crate) mod surface {
    pub(crate) use ::solidcore_base::surface::surface::*;
    pub(crate) use ::solidcore_geom::surface::surface::*;
}
