// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::*;
pub(crate) use ::solidcore_geom::surface::*;
pub(crate) use ::solidcore_geometry1::surface::*;

pub mod bspline_coincide;
pub mod cylinder_wall;
pub mod implicit;
pub mod procedural_blend;
pub mod ruled_strip;
#[allow(clippy::module_inception)]
pub mod surface;
pub mod surface_point_solve;
