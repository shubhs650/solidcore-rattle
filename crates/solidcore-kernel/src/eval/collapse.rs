// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::collapse` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub use ::solidcore_geometry1::eval::collapse::*;
 // NaN-refusing tests

use super::spline::{
    linear, onto_knots, rotation_derivative, EvalCurve, EvalSurface, Partials, MAX_PARTIAL_ORDER,
    MAX_SPLINE_DEGREE,
};
use super::vec::VecExt;
use super::{Curve2, EvalError};
use crate::blend::fillet_section::interval::Ivl;
use crate::math::Vec3;
use crate::nurbs::crv_deviation::norm_up;
use crate::nurbs::math::{gamma, UNIT};

#[cfg(test)]
pub mod tests;
