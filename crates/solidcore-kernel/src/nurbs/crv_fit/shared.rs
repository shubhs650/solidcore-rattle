// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::crv_fit::shared` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::nurbs::crv_fit::shared::*;

use crate::error::nurbs::NurbsFailure;
use crate::error::query::QueryFailure;
use crate::error::{Result, SolidError};
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_deviation::{
    certified_distance_by_span, certified_rational_distance_by_span, SpanDistance,
};
use crate::nurbs::crv_fit::end_directions::free_normal_matrix;
use crate::nurbs::knots::{KnotVector, Side, MAX_DEGREE};
use crate::nurbs::math::{CPoint, NOW, NOZ};

#[cfg(test)]
#[path = "shared_tests.rs"]
pub mod tests;
