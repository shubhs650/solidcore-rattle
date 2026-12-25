// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! solidcore's blend layer: fillets, chamfers, rounds, their corners and setbacks. Part 3 of 6, mostly `blend`.
//!
//! A part of `solidcore-blend`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_blend2::*;

pub mod blend;

pub use solidcore_kernel::{
    boolean, curve, error, eval, geom, heal, intersect, kernel, mass, math, nurbs, offset,
    primitive, profile, query, surface, topology,
};
pub use solidcore_kernel::{Brep, EntityRef, Kernel, Point3, Result, SolidError, Vec3};
pub use solidcore_sweep::{prism, sweep};

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_blend2::methods::*;
    pub use crate::blend::fillet_geom::p1::FilletGeomInBlend3;
    pub use crate::blend::fillet_geom::p2::FilletBrepInBlend3;
    pub use crate::blend::fillet_geom::p3::FilletBrepInBlend3Part2;
    pub use crate::blend::fillet_geom::p4::FilletBrepInBlend3Part3;
    pub use crate::blend::fillet_geom::p5::FilletBrepInBlend3Part4;
    pub use crate::blend::fillet_geom::p6::FilletBrepInBlend3Part5;
}
