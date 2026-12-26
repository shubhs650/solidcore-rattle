// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::*;

pub mod plane_patch;

pub(crate) use p1::CurveOrientType;
pub(crate) use p1::GeneratorIntersection;
