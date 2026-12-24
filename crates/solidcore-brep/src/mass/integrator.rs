// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::integrator` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry::mass::integrator::*;

use crate::error::mass::MassFailure;
use crate::geom::tol::are_same;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ};
use crate::{Kernel, Result, SolidError};

/// One accepted adaptive step.
#[derive(Debug, Clone, PartialEq)]
pub struct OdeStep {
    /// New component values.
    pub values: Vec<f64>,
    /// New independent variable.
    pub x: f64,
    /// Step actually taken.
    pub taken: f64,
    /// Proposed next step.
    pub next: f64,
}

/// Methods of [`OdeIntegrator`] that need more than its own crate has.
pub trait OdeIntegratorInBrep: Sized {
    fn step<F>(
        &self,
        y: &[f64],
        dydx: &[f64],
        x: f64,
        htry: f64,
        accuracy: f64,
        scale: &mut [f64],
        evaluate: F,
    ) -> Result<OdeStep>
    where
        F: FnMut(f64, &[f64], &mut [f64]) -> Result<()>,;
}

impl OdeIntegratorInBrep for OdeIntegrator {
    /// `RungeKutta5thOrderStep`; also applies the upstream in-place scale floor.
    fn step<F>(
        &self,
        y: &[f64],
        dydx: &[f64],
        x: f64,
        htry: f64,
        accuracy: f64,
        scale: &mut [f64],
        mut evaluate: F,
    ) -> Result<OdeStep>
    where
        F: FnMut(f64, &[f64], &mut [f64]) -> Result<()>,
    {
        let mut scratch = CashKarpScratch::default();
        let step = Self::step_in(
            y,
            dydx,
            x,
            htry,
            x + htry,
            accuracy,
            scale,
            &mut evaluate,
            &mut scratch,
            StepControl {
                quadrature: false,
                rounding: None,
                rate: None,
            },
        )?;
        Ok(OdeStep {
            values: core::mem::take(&mut scratch.temp),
            x: step.x,
            taken: step.taken,
            next: step.next,
        })
    }
}

/// `SmIntegrator::IntegrateIt`. Intervals shorter than `EFF_ZERO` return zero without
/// evaluating the function.
///
/// Any error of [`OdeIntegrator::integrate`] (an evaluator error, non-finite derivative
/// or control, unachievable accuracy, step underflow below `minimum_step`, or exceeding
/// `max_steps`) is returned (WR-94): upstream returns `0.0` with success instead.
///
/// Not upstream: each step is accepted on the larger of the embedded estimate and the
/// fifth divided difference of its samples ([`OdeOptions::quadrature`]); upstream reads
/// the embedded estimate alone, which vanishes where `g''''` changes sign.
pub fn integrate<F>(a: f64, b: f64, accuracy: f64, evaluate: F) -> Result<f64>
where
    F: FnMut(f64) -> Result<f64>,
{
    integrate_scalar(a, b, accuracy, None, None, evaluate)
}

// Precise geometric and mass properties built on the integrator (documented by its
// inner docs, whose links resolve in the module itself).
pub mod properties;
