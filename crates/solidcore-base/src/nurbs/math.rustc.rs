// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::math` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::if_not_else)]


use crate::error::{nurbs::NurbsFailure, Result, SolidError};
use crate::math::Vec3;

/// `NL_NOZ`: the `z` value marking a 2D control point (`+DBL_MAX`).
pub const NOZ: f64 = f64::MAX;
/// `NL_NOW`: the `w` value marking a non-rational control point (`-DBL_MAX`).
pub const NOW: f64 = -f64::MAX;

/// The unit roundoff of `f64`, `u = 2^-53` (half [`f64::EPSILON`]), for rounding to nearest.
/// Not upstream: shared by the kernel's certified bounds and [`gamma`].
pub const UNIT: f64 = f64::EPSILON * 0.5;

/// `gamma_n = n u / (1 - n u)`, `u = UNIT`: the relative error bound of a chain
/// of `n` rounded floating operations (Higham, the standard model). Not upstream: the one
/// copy every certified bound in the kernel uses.
#[must_use]
pub fn gamma(n: usize) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let nu = n as f64 * UNIT;
    nu / (1.0 - nu)
}
