// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry9::surface::*;

pub mod cone;
pub mod continued;
pub mod extend;
pub mod face_evaluation;
pub mod face_surface;
pub mod from_parameters;
pub mod implicit;
pub mod normal_cone;
pub mod offset_surface;
pub mod offset_wall;
pub mod plane;
pub mod procedural_blend;
pub mod procedural_sweep;
pub mod reach;
pub mod recognise;
pub mod spline_seam;
pub mod srf_in_volume;
pub mod step_seam;
pub mod step_window;
pub mod surf_of_extrusion;
pub mod surf_of_revolution;
#[allow(clippy::module_inception)]
pub mod surface;
pub mod surface_cache;
