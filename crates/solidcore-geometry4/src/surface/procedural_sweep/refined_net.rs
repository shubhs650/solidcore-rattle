// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::refined_net` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::refined_net::*;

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

pub fn cubic_subdivisions(d: &ProceduralSweep, limit: usize, budget: f64) -> Result<usize> {
    let motion = d.screw().ok_or_else(|| bad("expected a screw motion"))?;
    cubic::subdivisions(&d.taus, motion.pitch(), limit, budget)
}

/// Choose a uniform subdivision of each original span. Across a cell of parameter
/// width 1/n, the turn advances at most 4 tau/n since atan has derivative at most one.
pub fn subdivisions(d: &ProceduralSweep, max_spans: usize, budget: f64) -> Result<usize> {
    let max_pieces = max_spans
        .checked_div(d.taus.len())
        .ok_or_else(|| bad("a screw refinement needs angular spans"))?;
    let motion = d.screw().ok_or_else(|| bad("expected a screw motion"))?;
    let lambda = Ivl::from(motion.pitch().abs()) / Ivl::checked(TAU, TAU);
    let tau = d.taus.iter().copied().fold(0.0_f64, f64::max);
    for n in 1..=max_pieces {
        let sub_tau = tan_certified(Ivl::from(tau) / Ivl::from(n as f64));
        if (lambda * Ivl::from(lift_error_bound(sub_tau.hi))).hi <= budget {
            return Ok(n);
        }
    }
    Err(bad("screw refinement exceeds its station budget"))
}

#[derive(Clone, Copy)]
pub struct Column {
    pub sin: Ivl,
    pub cos: Ivl,
    pub weight: Ivl,
    pub radial_scale: Ivl,
    pub lift: Ivl,
}

/// The ideal arc coefficients for a restriction of an original span. The
/// circle's middle control point is divided by C = B / sqrt(A D), where
/// A, B, D are the restricted denominator's Bernstein coefficients.
pub fn subarc(a: Ivl, b: Ivl, parent: Ivl, tau: Ivl, lambda: Ivl) -> Result<[Column; 3]> {
    let one = Ivl::from(1.0);
    let two = Ivl::from(2.0);
    let half = Ivl::from(0.5);
    let c = (one - tau * tau) / (one + tau * tau);
    let polar =
        |s: Ivl, t: Ivl| (one - s) * (one - t) + c * ((one - s) * t + s * (one - t)) + s * t;
    let weights = [polar(a, a), polar(a, b), polar(b, b)];
    if weights.iter().any(|w| !w.is_finite() || w.lo <= 0.0) {
        return Err(bad("screw subarc denominator is not positive"));
    }
    let [w0, w1, w2] = weights;
    let [lo, hi] = [a, b].map(|s| parent + two * atan(tau * (two * s - one)));
    let column = |angle, weight, radial_scale| {
        let (sin, cos) = sin_cos_certified(angle);
        Column {
            sin,
            cos,
            weight,
            radial_scale,
            lift: lambda * angle,
        }
    };
    Ok([
        column(lo, w0, one),
        column((lo + hi) * half, w1, (w0 * w2).sqrt() / w1),
        column(hi, w2, one),
    ])
}

pub struct RefinedNet {
    pub net: BSplineSurface,
    pub normal_offset_error: f64,
    pub fitted_profile_error: f64,
}

/// Enclose evaluation rounding of a degree-(1,2) tensor net with simple
/// profile knots and double internal turn knots. The actual local knot widths feed the shared
/// degree-one quotient bound. For a quadratic Bezier cell every quotient in
/// the two Cox levels has that same denominator; the endpoint basis values
/// are products of two quotients, and the middle is their two-product sum.
/// The returned bound is physical distance, including rational division.
pub fn net_evaluation_rounding(net: &BSplineSurface) -> Result<f64> {
    use crate::nurbs::knots::linear_basis_quotient_rounding;
    use crate::nurbs::math::{gamma, UNIT};
    let bad = |reason| SolidError::invalid_input(OP, reason);
    let c = net.canonical()?;
    let (u_degree, v_degree) = (c.u_degree, c.v_degree);
    let largest_degree = u_degree.max(v_degree);
    if !matches!((u_degree, v_degree), (1, 2 | 3) | (2 | 3, 1)) {
        return Err(bad(
            "runtime bound requires a linear profile and a quadratic or cubic angular chart",
        ));
    }
    let count = |knots: &[f64], multiplicities: &[usize], degree: usize| -> Result<usize> {
        if knots.len() < 2
            || knots.len() != multiplicities.len()
            || multiplicities.iter().enumerate().any(|(i, &m)| {
                m != if i == 0 || i + 1 == knots.len() {
                    degree + 1
                } else {
                    degree
                }
            })
        {
            return Err(bad("runtime bound requires Bezier cell multiplicities"));
        }
        knots
            .len()
            .checked_sub(1)
            .and_then(|n| n.checked_mul(degree))
            .and_then(|n| n.checked_add(1))
            .ok_or_else(|| bad("runtime dimensions overflow"))
    };
    let (nu, nv, control) = net.control_points()?;
    if nu != count(&c.u_knots, &c.u_multiplicities, u_degree)?
        || nv != count(&c.v_knots, &c.v_multiplicities, v_degree)?
    {
        return Err(bad("runtime bound has unexpected control dimensions"));
    }
    let mut wmin = f64::INFINITY;
    let mut wmax = 0.0_f64;
    let mut hmax = 0.0_f64;
    for h in &control {
        if !(h.w.is_finite() && h.w > 0.0 && h.x.is_finite() && h.y.is_finite() && h.z.is_finite())
        {
            return Err(bad(
                "runtime bound requires finite positive homogeneous weights",
            ));
        }
        wmin = wmin.min(h.w);
        wmax = wmax.max(h.w);
        hmax = hmax.max(h.x.abs()).max(h.y.abs()).max(h.z.abs());
    }
    let tiny = Ivl::from(f64::from_bits(1));
    let u = Ivl::from(UNIT);
    let one = Ivl::from(1.0);
    // The stored chart may swap the two axes. Use the larger operation count.
    let g = gamma(if largest_degree == 3 { 20 } else { 14 });
    let gamma_sum = Ivl::checked(g, g);
    let max_quotient = |knots: &[f64]| -> Result<Ivl> {
        let mut result = Ivl::from(0.0);
        for pair in knots.windows(2) {
            let [a, b] = *pair else {
                return Err(bad("invalid knot span"));
            };
            let current = linear_basis_quotient_rounding(Ivl::from(b) - Ivl::from(a));
            if !current.hi.is_finite() || current.hi >= 0.5 {
                return Err(bad("basis quotient rounding is not proved below one half"));
            }
            result = result.hull(current);
        }
        Ok(result)
    };
    let quadratic_error = |en: Ivl| -> Result<Ivl> {
        let product = Ivl::from(2.0) * en + en * en + u * (one + en) * (one + en) + tiny;
        let middle =
            Ivl::from(2.0) * product + u * (Ivl::from(2.0) + Ivl::from(2.0) * product) + tiny;
        if !middle.hi.is_finite() || middle.hi >= 0.5 {
            return Err(bad("quadratic basis rounding is not proved below one half"));
        }
        Ok(middle)
    };
    let eu = max_quotient(&c.u_knots)?;
    let ev = max_quotient(&c.v_knots)?;
    let cubic_error = |q: Ivl| -> Result<Ivl> {
        let quadratic = quadratic_error(q)?;
        let product = quadratic + q + quadratic * q + u * (one + quadratic) * (one + q) + tiny;
        let both = Ivl::from(2.0) * product;
        let total = both + u * (Ivl::from(2.0) + both) + tiny;
        if !total.hi.is_finite() || total.hi >= 0.5 {
            return Err(bad("cubic basis rounding is not proved below one half"));
        }
        Ok(total)
    };
    let extend_error = |degree, q| match degree {
        3 => cubic_error(q),
        2 => quadratic_error(q),
        _ => Ok(q),
    };
    let eu = extend_error(u_degree, eu)?;
    let ev = extend_error(v_degree, ev)?;
    let tensor = eu + ev + eu * ev + u * (one + eu) * (one + ev) + tiny;
    let terms = Ivl::from(if largest_degree == 3 { 8.0 } else { 6.0 });
    let bottom = Ivl::from(if largest_degree == 3 { 64.0 } else { 32.0 }) * tiny;
    let factor = terms * tensor + gamma_sum * (one + terms * tensor);
    let eh = factor * Ivl::from(hmax) + bottom;
    let ew = factor * Ivl::from(wmax) + bottom;
    let den = Ivl::from(wmin) - ew;
    if den.lo < f64::MIN_POSITIVE {
        return Err(bad("runtime weight denominator not normal and positive"));
    }
    // Surface::eval forms reciprocal_w then multiplies each coordinate, so
    // division-to-Euclidean has two roundings. Prove the reciprocal normal
    // even at the largest possible denominator before applying gamma_2.
    let reciprocal_min = one / (Ivl::from(wmax) + ew);
    if reciprocal_min.lo < f64::MIN_POSITIVE {
        return Err(bad("runtime weight reciprocal is not proved normal"));
    }
    let magnitude = Ivl::from(hmax) / Ivl::from(wmin);
    let g2 = gamma(2);
    let error =
        (eh + magnitude * ew) / den + Ivl::checked(g2, g2) * (Ivl::from(hmax) + eh) / den + tiny;
    let distance = (Ivl::from(3.0) * error * error).sqrt();
    if !distance.hi.is_finite() {
        return Err(bad("runtime evaluation error is not finite"));
    }
    Ok(distance.hi)
}
