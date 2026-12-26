// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::*;
pub(crate) use ::solidcore_geometry5::surface::surf_of_extrusion::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::*;
pub(crate) use ::solidcore_geometry7::surface::surf_of_extrusion::*;
pub(crate) use ::solidcore_geometry8::surface::surf_of_extrusion::*;
pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::*;
pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p1::*;
    pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p1::*;
    pub(crate) use ::solidcore_geometry8::surface::surf_of_extrusion::p1::*;
    pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::p1::*;
}
pub mod p2;
pub(crate) mod plane_patch {
    pub(crate) use ::solidcore_geometry5::surface::surf_of_extrusion::plane_patch::*;
    pub(crate) use ::solidcore_geometry7::surface::surf_of_extrusion::plane_patch::*;
    pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::plane_patch::*;
}

pub(crate) use p1::{CurveOrientType, GeneratorIntersection, SurfOfExtrusion};
pub(crate) use p2::{ExtrusionIntersection, IntersectTarget};
