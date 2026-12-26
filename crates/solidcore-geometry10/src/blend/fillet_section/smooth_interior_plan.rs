// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::smooth_interior_plan` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::blend::fillet_section::smooth_interior_plan::*;
use crate::methods::*;

use super::interval::Ivl;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::surface::procedural_blend::ProceduralBlend;
use crate::{Result, SolidError};

/// Immutable correction planning state; it does not change the borrowed surface.
///
/// The caller supplies the **complete initial** station partition, including
/// endpoints and every crossing/leader/law knot. This API cannot certify that
/// discovery is complete. Refinement must retain this plan rather than recreate
/// it from the refined net's knots. The borrow prevents transforming the support
/// definition or attaching the plan to a different surface.
pub struct SmoothInteriorPlan<'a> {
    definition: &'a ProceduralBlend,
    stations: Vec<CorrectionStation>,
}

impl<'a> SmoothInteriorPlan<'a> {
    /// Freezes widths and checks numerical G2 rail compatibility at each station.
    ///
    /// This is an explicit preparation request, not a flag enabling corrected evaluation.
    /// No threshold is supplied by the caller: checks use 512 machine epsilons
    /// times the measured jet scale. Passing them does not prove exact vanishing
    /// of rational coefficients, or the absence of an interior singularity.
    ///
    /// # Errors
    /// Refuses non-G2 definitions, invalid partitions,
    /// unrepresentable widths, nonfinite/singular rail jets, or rail jumps that
    /// violate the required vanishing orders. Propagates station solve errors.
    pub fn prepare(k: &Kernel, definition: &'a ProceduralBlend, initial: &[f64]) -> Result<Self> {
        if definition.order() != 2 {
            return Err(SolidError::invalid_input(OP, "this correction plan supports G2 only; G3 needs a separate third-order face-smoothness proof"));
        }
        if initial.len() < 2
            || initial.iter().any(|x| !x.is_finite())
            || initial.windows(2).any(|w| match w {
                [a, b] => a >= b,
                _ => true,
            })
        {
            return Err(SolidError::invalid_input(
                OP,
                "initial stations must be finite and strictly increasing, including both endpoints",
            ));
        }
        let domain = definition.leader().natural_interval();
        if initial.first().is_none_or(|s| *s < domain.min())
            || initial.last().is_none_or(|s| *s > domain.max())
        {
            return Err(SolidError::invalid_input(
                OP,
                "initial station partition lies outside the leader domain",
            ));
        }
        let mut stations = Vec::new();
        for window in initial.windows(3) {
            let [a, s, b] = window else { continue };
            let left = (Ivl::from(*s) - Ivl::from(*a)).lo;
            let right = (Ivl::from(*b) - Ivl::from(*s)).lo;
            let lambda = (Ivl::from(left.min(right)) * Ivl::from(0.5)).lo;
            if !lambda.is_finite() || lambda <= 0.0 {
                return Err(SolidError::invalid_input(
                    OP,
                    "station spacing cannot represent a positive correction width",
                ));
            }
            let rail_jumps = [
                checked_rail(k, definition, *s, 0.0)?,
                checked_rail(k, definition, *s, 1.0)?,
            ];
            stations.push(CorrectionStation {
                s: *s,
                lambda,
                rail_jumps,
            });
        }
        Ok(Self {
            definition,
            stations,
        })
    }

    /// Stations in the original deterministic partition order.
    #[must_use]
    pub fn stations(&self) -> &[CorrectionStation] {
        &self.stations
    }

    /// Takes the full sided section jumps at an interior station and section height.
    ///
    /// # Errors
    /// Invalid station index/height, or a solve error.
    pub fn jump_at(&self, k: &Kernel, station: usize, t: f64) -> Result<JumpJet> {
        if !t.is_finite() || !(0.0..=1.0).contains(&t) {
            return Err(SolidError::invalid_input(OP, "a height in [0,1] required"));
        }
        let station = self
            .stations
            .get(station)
            .ok_or_else(|| SolidError::invalid_input(OP, "unknown correction station"))?;
        let a = self
            .definition
            .evaluate_definition_sided(k, station.s, t, 2, 2, true)?;
        let b = self
            .definition
            .evaluate_definition_sided(k, station.s, t, 2, 2, false)?;
        jumps(&a, &b)
    }
}

fn checked_rail(k: &Kernel, pb: &ProceduralBlend, s: f64, t: f64) -> Result<JumpJet> {
    let a = pb.evaluate_definition_sided(k, s, t, 2, 2, true)?;
    let b = pb.evaluate_definition_sided(k, s, t, 2, 2, false)?;
    check_rail_jets(&a, &b)
}
