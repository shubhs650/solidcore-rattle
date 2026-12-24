// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::ray_spline` has in this crate, besides all that the crates below have under this name.
#![allow(missing_docs)]


use super::ray_tensor::Interval as I;

pub use solidcore_nurbs::clamped::MAX_CONTROLS;
use solidcore_nurbs::clamped::MAX_KNOTS;
