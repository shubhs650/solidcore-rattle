// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::srf_match` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub use ::solidcore_geometry2::nurbs::srf_match::*;
 // NaN-refusing tests

use crate::error::{Result, SolidError};
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::crv_basic::Boundary;
use crate::nurbs::crv_fit::p1::interp_given_params;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::CPoint;
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::{insert_knot, insert_knots};
use crate::nurbs::srf_tool::p2::elevate_degree;

#[cfg(test)]
pub mod tests;
