// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::srf_deviation` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::srf_deviation::*;

use crate::error::query::QueryFailure;
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::crv_deviation::norm_up;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::{decompose_to_bez, insert_knots};
use crate::nurbs::srf_tool::p2::elevate_degree;
use crate::offset::construction::bernstein::{Bernstein2, Binomials, Bounded};

/// [`certified_distance`] under `k`: the same bound, the work polling `k`'s cancel token at each
/// row of patches.
///
/// # Errors
/// As [`certified_distance`]; `Cancelled` when `k` is cancelled.
pub fn certified_distance_in(k: &Kernel, a: &Surface, b: &Surface) -> Result<f64> {
    distance(a, b, &|| k.check_cancelled(OP))
}

/// [`certified_rational_distance`] under `k`: the same bound, the work polling `k`'s cancel
/// token before each stage of cutting a surface into patches, at each patch and before each
/// quartering.
///
/// # Errors
/// As [`certified_rational_distance`]; `Cancelled` when `k` is cancelled.
pub fn certified_rational_distance_in(
    k: &Kernel,
    r: &Surface,
    p: &Surface,
    want: f64,
) -> Result<f64> {
    rational_distance(r, p, want, &|| k.check_cancelled(OP_RATIONAL))
}
