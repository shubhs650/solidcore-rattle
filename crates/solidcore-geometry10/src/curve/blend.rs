// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Blend curves: the curve from the end of one curve to the end of another that meets each in
//! position (G0), in tangent direction too (G1), or in curvature too (G2).
//!
//! Not upstream. The blend is one Bézier curve (a clamped B-spline with no inner knot) on
//! `[0, 1]`, of the least degree whose control points carry both ends' conditions. An end met at
//! G`k` fixes the `k + 1` control points nearest it, so the degree `n` is the sum of the two
//! orders plus one: 1 from G0 to G0, 3 from G1 to G1, 5 from G2 to G2. At a curve's end `p`,
//! with `c'` and `c''` its derivatives there taken leaving the curve (`c'` turned round at its
//! start), and `h` the end's shape factor times the chord between the two ends:
//!
//! ```text
//! P0 = p,   P1 = P0 + h c' / |c'|,   P2 = λ² c'' / (n (n - 1)) + 2 P1 - P0,   λ = n h / |c'|
//! ```
//!
//! The blend's first and second derivatives there are then `λ c'` and `λ² c''`, the curve's own
//! derivatives under the change of parameter `t = t0 ± λ u`. A change of parameter keeps the
//! tangent, the curvature and the osculating plane, so the end is met at G1 and G2 (the Bézier
//! end derivatives, `n (P1 - P0)` and `n (n - 1) (P2 - 2 P1 + P0)`; Farin, *Curves and Surfaces
//! for CAGD*, on geometric continuity). The second curve's end is met in the same way, its
//! control points counted from the blend's last. From G1 to G1 the blend is the cubic Hermite
//! curve ([`crate::curve::hermite_curve::HermiteCurve`]) with end derivatives `3 h c' / |c'|`.
//!
//! The result is checked, not trusted: each end's continuity is measured on the curve built
//! ([`evaluate_curve_continuity`], its geometric G2 test, at the kernel's angle tolerance
//! [`ANG_TOL_DEG`]), and a blend that does not meet an end at the contact asked is refused.
//!
//! Deviations: none (not a port). Bounded: at most degree 5, six control points, no loop.

#![allow(clippy::neg_cmp_op_on_partial_ord)]pub(crate) use ::solidcore_geometry5::curve::blend::*;
pub(crate) use ::solidcore_geometry7::curve::blend::*;
use crate::methods::*;
 // NaN-refusing tests

use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::geom_utility::p2::{evaluate_curve_continuity, ContinuityType, CurveEval};
use crate::geom::tol::{ANG_TOL_DEG, ZONE_TOL_3D};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};

fn jet(k: &Kernel, curve: &Curve, end: End) -> Result<Jet> {
    let span = curve.natural_interval();
    let t = match end {
        End::Start => span.min(),
        End::End => span.max(),
    };
    if !t.is_finite() {
        return Err(SolidError::invalid_input(
            OP,
            "a curve end that is not at a finite parameter",
        ));
    }
    let d = curve.evaluate(k, t, 2, end == End::End, false)?;
    let (Some(&point), Some(&first), Some(&second)) = (d.first(), d.get(1), d.get(2)) else {
        return Err(SolidError::invalid_input(
            OP,
            "a curve without a second derivative at its end",
        ));
    };
    if !(finite(point) && finite(first) && finite(second)) {
        return Err(SolidError::invalid_input(
            OP,
            "a curve whose end or derivatives there are not finite",
        ));
    }
    let first = match end {
        End::Start => -first,
        End::End => first,
    };
    Ok(Jet {
        point,
        first,
        second,
    })
}

/// The blend from `from`'s end to `to`'s end ([`BlendCurve`]): one Bézier curve of the least
/// degree that carries both contacts (the module's construction), its continuity at each end
/// measured and at least the contact asked.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a shape factor not finite and positive at G1 or G2, a
/// curve end that is not finite, ends no farther apart than [`ZONE_TOL_3D`], a zero-length
/// tangent at an end met at G1 or G2, or control points that are not finite;
/// [`SolidError::PortInvariant`] for a blend whose measured continuity at an end is less than
/// the contact asked; [`SolidError::Cancelled`]; those of the curves' evaluations and of
/// [`BSplineCurve::create_canonical`].
pub fn blend_curve(k: &Kernel, from: &BlendEnd<'_>, to: &BlendEnd<'_>) -> Result<BlendCurve> {
    k.check_cancelled(OP)?;
    for e in [from, to] {
        if e.contact != Contact::G0 && !(e.shape.is_finite() && e.shape > 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "a shape factor that is not finite and positive",
            ));
        }
    }
    let a = jet(k, from.curve, from.end)?;
    let b = jet(k, to.curve, to.end)?;
    let chord = a.point.distance(b.point);
    if !(chord > ZONE_TOL_3D) {
        return Err(SolidError::invalid_input(
            OP,
            "the ends coincide: no curve joins them",
        ));
    }
    let n = from.contact.order() + to.contact.order() + 1;
    let mut points = inner(&a, from.contact, from.shape, chord, n)?;
    let mut back = inner(&b, to.contact, to.shape, chord, n)?;
    back.reverse();
    points.extend(back);
    if points.len() != n + 1 || !points.iter().all(|&p| finite(p)) {
        return Err(SolidError::invalid_input(
            OP,
            "control points that are not finite",
        ));
    }
    let curve = Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim: 3,
        degree: n,
        control_points: &points,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[n + 1, n + 1],
        knots: &[0.0, 1.0],
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?);
    k.check_cancelled(OP)?;
    let three = |d: Vec<Vec3>| -> Result<[Vec3; 3]> {
        match d.as_slice() {
            [p, d1, d2, ..] => Ok([*p, *d1, *d2]),
            _ => Err(SolidError::invalid_input(
                OP,
                "a blend without a second derivative at its end",
            )),
        }
    };
    let [p0, d0, dd0] = three(curve.evaluate(k, 0.0, 2, false, false)?)?;
    let [p1, d1, dd1] = three(curve.evaluate(k, 1.0, 2, true, false)?)?;
    // the blend leaves the first end along its first derivative, the second end along the
    // first derivative turned round
    let measured = [measure(&a, [p0, d0, dd0])?, measure(&b, [p1, -d1, dd1])?];
    for (m, e) in measured.iter().zip([from, to]) {
        if reached(*m) < Some(e.contact.order()) {
            return Err(SolidError::PortInvariant {
                operation: OP,
                reason: "the blend built does not meet an end at the contact asked",
            });
        }
    }
    Ok(BlendCurve {
        curve,
        degree: n,
        control_points: points,
        measured,
    })
}
