// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::meridian_separator` has in this crate, besides all that the crates below have under this name.


use super::section_order::{Affine, Flank};
use super::{NormalOffsetSource, ProceduralSweep};
use crate::blend::fillet_section::interval::{sin_cos_certified, tan_certified, Ivl};
use crate::blend::fillet_section::tay::Tay;
use crate::error::{Result, SolidError};
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::knots::linear_basis_quotient_rounding;

pub const OP: &str = "surface::procedural_sweep::meridian_separator";

pub fn invalid(message: &'static str) -> SolidError {
    SolidError::invalid_input(OP, message)
}

#[derive(Clone, Copy)]
pub struct Chart {
    pub center: Ivl,
    pub width: Ivl,
    pub center_tangent: Ivl,
    pub phase_tangent: Ivl,
    pub swap: bool,
}

pub fn chart(sweep: &ProceduralSweep, station: f64, correction: Ivl) -> Option<Chart> {
    let (a, b, swap) = sweep.definition_map();
    if a != [0.0, 0.0] || b != [1.0, 1.0] {
        return None;
    }
    let station = Ivl::from(station);
    let angle = station - correction;
    let (span, &half) = sweep
        .stations()
        .windows(2)
        .zip(sweep.half_angles())
        .find(|(span, _)| matches!(span, [a, b] if *a <= angle.lo && angle.hi <= *b))?;
    let [first, last] = *span else {
        return None;
    };
    let first = Ivl::from(first);
    let last = Ivl::from(last);
    let center = (first + last) / Ivl::from(2.0);
    let width = last - first;
    let center_tangent = tan_certified(Ivl::from(half) / Ivl::from(2.0));
    let phase_tangent = tan_certified((station - center) / Ivl::from(2.0));
    if !center_tangent.lo.is_finite()
        || center_tangent.lo <= 0.0
        || !center_tangent.hi.is_finite()
        || !phase_tangent.mag().is_finite()
    {
        return None;
    }
    Some(Chart {
        center,
        width,
        center_tangent,
        phase_tangent,
        swap,
    })
}

impl Chart {
    pub fn parameter(self, q: Tay<Ivl>) -> Result<Tay<Ivl>> {
        let constant = |c| Tay::of_terms(c, Ivl::from(0.0));
        let a = constant(self.phase_tangent);
        let d = constant(Ivl::from(1.0)) - a * q;
        if d.at(0).lo <= 0.0 {
            return Err(invalid("the fixed meridian has no regular angular chart"));
        }
        Ok(constant(self.center)
            + constant(self.width / (Ivl::from(2.0) * self.center_tangent)) * (a + q) / d)
    }
}

pub fn coordinate(v: Vec3) -> [Ivl; 3] {
    [Ivl::from(v.x), Ivl::from(v.y), Ivl::from(v.z)]
}

/// Whether every point lies within `tolerance` of the specified radial meridian,
/// on its positive half. A spline with positive weights inherits the bound
/// when its Euclidean control points pass this test.
#[must_use]
pub fn controls_in_meridian(
    points: &[Vec3],
    [origin, axis, radial]: [Vec3; 3],
    station: f64,
    tolerance: f64,
) -> bool {
    let (sin, cos) = sin_cos_certified(Ivl::from(station));
    let angular = axis.cross(radial);
    !points.is_empty()
        && points.iter().all(|point| {
            let dot = |e: Vec3| {
                coordinate(*point)
                    .into_iter()
                    .zip(coordinate(origin))
                    .zip(coordinate(e))
                    .fold(Ivl::from(0.0), |sum, ((p, o), e)| sum + (p - o) * e)
            };
            let (x, y) = (dot(radial), dot(angular));
            let signed = y * cos - x * sin;
            signed.mag() <= tolerance && (x * cos + y * sin).lo > 0.0
        })
}

pub fn closest(value: Ivl) -> (f64, f64) {
    let mid = value.mid();
    (mid, (value - Ivl::from(mid)).mag())
}
