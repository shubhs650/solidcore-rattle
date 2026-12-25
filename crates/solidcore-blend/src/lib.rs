// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! # solidcore-blend
//!
//! Fillets, chamfers, rounds, their corners and setbacks, and fillet removal
//! (docs/generic-blend.md). A layer of the kernel: it builds on `solidcore-kernel` and
//! nothing below it names it.
//!
//! The modules keep their paths: the kernel's modules are re-exported under their own names,
//! so `crate::<module>::…` resolves as it did, and `blend` joins the kernel's parts of it with
//! this crate's.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_blend6::*;

#[cfg(any(test, feature = "test-support"))]
pub mod blend;
#[cfg(any(test, feature = "test-support"))]
#[cfg(test)]
pub mod kernel_tests;

pub(crate) use solidcore_kernel::{
    boolean, curve, error, eval, geom, heal, intersect, kernel, mass, math, nurbs, offset,
    primitive, profile, query, surface, topology,
};
pub(crate) use solidcore_kernel::{Brep, EntityRef, Kernel, Point3, Result, SolidError, Vec3};
pub(crate) use solidcore_sweep::{prism, sweep};

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_blend6::methods::*;
}
