// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::integrator` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::mass::integrator::*;

use crate::error::mass::MassFailure;
use crate::geom::tol::are_same;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ};
use crate::{Kernel, Result, SolidError};

/// [`integrate`] that checks `k`'s cancellation as it evaluates.
pub fn integrate_with_kernel<F>(
    k: &Kernel,
    a: f64,
    b: f64,
    accuracy: f64,
    evaluate: F,
) -> Result<f64>
where
    F: FnMut(f64) -> Result<f64>,
{
    integrate_rounded_with_kernel(k, a, b, accuracy, None, None, evaluate)
}

/// [`integrate_with_kernel`] for an integrand whose samples are each within `rounding`
/// of its exact value, when that is known ([`OdeOptions::rounding`]): its value is within
/// the accuracy by the step control's estimates, or, where the accuracy asks for less
/// than the integrand resolves, the integration is refused as unachievable (`SM_ERR`,
/// [`OP_STEP_CONTROL`]). With
/// `rate`, the integral's size per unit of `x` over the whole range `[a, b]` is part of
/// ([`OdeOptions::rate`]), each step is held to its share of that range plus its own
/// increment, so the steps of every piece of the range err together by at most the
/// accuracy times `rate` × the range plus the integral; `None`: upstream's error scale.
pub fn integrate_rounded_with_kernel<F>(
    k: &Kernel,
    a: f64,
    b: f64,
    accuracy: f64,
    rounding: Option<f64>,
    rate: Option<f64>,
    mut evaluate: F,
) -> Result<f64>
where
    F: FnMut(f64) -> Result<f64>,
{
    k.check_cancelled(OP)?;
    let mut eval_calls = 0u64;
    integrate_scalar(a, b, accuracy, rounding, rate, |t| {
        eval_calls += 1;
        if (eval_calls & 63) == 1 {
            k.check_cancelled(OP)?;
        }
        evaluate(t)
    })
}
