// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::refined_net` has in this crate, besides all that the crates below have under this name.


use super::{atan_ivl, lift_error_bound, ProceduralSweep, ScrewAxialLift};
use crate::blend::fillet_section::interval::box3::{
    add, boxed, cross, dot, norm, scale, subtract, Box3,
};
use crate::blend::fillet_section::interval::{sin_cos_certified, tan_certified, Ivl};
use crate::error::{Result, SolidError};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::CPoint;
use crate::nurbs::srf_basic::Surface as Nurbs;
use std::f64::consts::TAU;

pub mod cubic;

pub const OP: &str = "surface::procedural_sweep::refined_net";

pub fn bad(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

pub fn atan(x: Ivl) -> Ivl {
    let endpoint = |value: f64| {
        let y = atan_ivl(Ivl::from(value.abs()));
        if value < 0.0 {
            Ivl::new(-y.hi, -y.lo)
        } else {
            y
        }
    };
    Ivl::new(endpoint(x.lo).lo, endpoint(x.hi).hi)
}

/// Bound the rational point error globally using the maximum component error
/// of the homogeneous points, the minimum stored weight and the ideal
/// Euclidean reach. Positive B-spline basis functions sum to one.
#[derive(Default)]
pub struct CoefficientError {
    numerator: f64,
    weight: f64,
    ideal_reach: f64,
    min_actual_weight: Option<f64>,
}

impl CoefficientError {
    pub fn include(&mut self, h: Box3, w: Ivl, actual: CPoint) -> Result<()> {
        if !w.is_finite()
            || w.lo <= 0.0
            || !actual.w.is_finite()
            || actual.w <= 0.0
            || h.iter().any(|x| !x.is_finite())
        {
            return Err(bad("invalid homogeneous screw coefficient"));
        }
        let delta = subtract(
            h,
            [
                Ivl::from(actual.x),
                Ivl::from(actual.y),
                Ivl::from(actual.z),
            ],
        );
        self.numerator = self.numerator.max(norm(delta).hi);
        self.weight = self.weight.max((Ivl::from(actual.w) - w).mag());
        self.ideal_reach = self.ideal_reach.max((norm(h) / w).hi);
        self.min_actual_weight = Some(self.min_actual_weight.map_or(actual.w, |a| a.min(actual.w)));
        Ok(())
    }

    pub fn bound(&self) -> Ivl {
        (Ivl::from(self.numerator) + Ivl::from(self.weight) * Ivl::from(self.ideal_reach))
            / Ivl::from(self.min_actual_weight.unwrap_or(0.0))
    }
}

/// Pointwise distance of two positive-weight nets in the same parameter chart.
pub(super) fn chart_distance(actual: &Nurbs, rebuilt: &Nurbs) -> Result<Option<Ivl>> {
    if actual.array_sizes() != rebuilt.array_sizes()
        || actual.degrees() != rebuilt.degrees()
        || actual.u_knots() != rebuilt.u_knots()
        || actual.v_knots() != rebuilt.v_knots()
    {
        return Ok(None);
    }
    let mut error = CoefficientError::default();
    for (stored, expected) in actual.rows().flatten().zip(rebuilt.rows().flatten()) {
        if [stored.w, expected.w]
            .into_iter()
            .any(|w| !(w.is_finite() && w > 0.0))
        {
            return Ok(None);
        }
        error.include(
            [
                Ivl::from(expected.x),
                Ivl::from(expected.y),
                Ivl::from(expected.z),
            ],
            Ivl::from(expected.w),
            *stored,
        )?;
    }
    Ok(Some(error.bound()))
}
