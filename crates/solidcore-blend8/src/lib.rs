// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! solidcore's blend layer: fillets, chamfers, rounds, their corners and setbacks. Part 8 of 8, mostly `blend`.
//!
//! A part of `solidcore-blend`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_blend1::*;
pub(crate) use ::solidcore_blend2::*;
pub(crate) use ::solidcore_blend3::*;
pub(crate) use ::solidcore_blend4::*;
pub(crate) use ::solidcore_blend5::*;
pub(crate) use ::solidcore_blend6::*;
pub(crate) use ::solidcore_blend7::*;

pub mod blend;

pub(crate) use solidcore_kernel::{
    boolean, curve, error, eval, geom, heal, intersect, kernel, mass, math, nurbs, offset,
    primitive, profile, query, surface, topology,
};
pub(crate) use solidcore_kernel::{Brep, EntityRef, Kernel, Point3, Result, SolidError, Vec3};
pub(crate) use solidcore_sweep::{prism, sweep};

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_blend1::methods::*;
    pub(crate) use ::solidcore_blend2::methods::*;
    pub(crate) use ::solidcore_blend3::methods::*;
    pub(crate) use ::solidcore_blend4::methods::*;
    pub(crate) use ::solidcore_blend5::methods::*;
    pub(crate) use ::solidcore_blend6::methods::*;
    pub(crate) use ::solidcore_blend7::methods::*;
}
