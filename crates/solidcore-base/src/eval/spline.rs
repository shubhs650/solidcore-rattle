// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::spline` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]


use crate::math::det;
use crate::math::{det3, Vec3};
use crate::nurbs::math::NOW;
use crate::nurbs::math::NOZ;

/// The highest spline degree the evaluator takes (`solidcore-nurbs`, shared with the applications).
pub use solidcore_nurbs::MAX_SPLINE_DEGREE;
/// Most knots in one evaluable knot vector, and most control points in one evaluable surface
/// (`solidcore-nurbs`, shared with the applications).
pub use solidcore_nurbs::{MAX_EVAL_KNOTS, MAX_EVAL_POINTS};
