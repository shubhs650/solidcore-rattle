// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::gordon` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::gordon::*;

use core::cmp::Ordering;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::vector2d::Point2;
use crate::limits::try_reserve_total;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::basis_basic::COMPATIBLE_KNOT_TOL;
use crate::nurbs::certificate::Node;
use crate::nurbs::certificate::RailSpans;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_deviation::{certified_distance, interpolation_bound};
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::crv_tool::p2::make_compatible_knot_tol;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, CPoint};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::extract_iso_crv;
use crate::nurbs::srf_tool::p4::make_compatible_uv;

/// The fewest curves of a network each way.
pub const MIN_CURVES: usize = 2;
/// The most curves of a network each way.
pub const MAX_CURVES: usize = 64;

/// The highest cross degree (the degree across the curves of one family).
pub const CROSS_DEGREE: usize = 3;

/// A Gordon surface and the bound it is certified to: no input curve is farther than `bound`
/// from the surface's iso-curve at its parameter.
#[derive(Debug, Clone)]
pub struct Gordon {
    /// The surface: u along the u-curves, v along the v-curves.
    pub surface: BSplineSurface,
    /// The largest certified distance between an input curve and its iso-curve.
    pub bound: f64,
}

/// Why a network has no Gordon surface here.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NetworkRefusal {
    /// A curve is rational: the Boolean sum of control nets is exact for polynomial curves
    /// only.
    Rational,
    /// u-curve `u` and v-curve `v` do not cross once: `count` crossings found.
    Crossings {
        /// The u-curve.
        u: usize,
        /// The v-curve.
        v: usize,
        /// How many crossings the intersector found.
        count: usize,
    },
    /// The crossings along one family do not increase from curve to curve (the curves are
    /// not in order, or do not run one way).
    Order,
    /// At the network's common parameters u-curve `u` and v-curve `v` are not proved within
    /// the tolerance: `gap` bounds how far apart they are there.
    Gap {
        /// The u-curve.
        u: usize,
        /// The v-curve.
        v: usize,
        /// The certified bound of their distance at the common parameters.
        gap: f64,
    },
    /// The surface is built but an input curve is not proved within the tolerance of it:
    /// `bound`, the largest certified distance.
    PastTolerance {
        /// The largest certified distance.
        bound: f64,
    },
}

/// `(x, y, z)` of a polynomial control point.
pub fn point(c: CPoint) -> Vec3 {
    Vec3::new(c.x, c.y, c.z)
}

/// The curve of degree `p` through `points` at `params` on `knots` (global interpolation).
pub fn through(points: &[Vec3], params: &[f64], knots: &[f64], p: usize) -> Result<Curve> {
    interp_given_params(points, params, &KnotVector::from_slice(knots)?, p)
}

/// Whether `t` increases strictly.
pub fn increasing(t: &[f64]) -> bool {
    t.windows(2).all(|w| matches!(w, [a, b] if a < b))
}

/// The surface whose net is `net[i][j]` (`i` along u), degrees `p`, `q`, knots `u`, `v`.
pub fn surface(net: Vec<Vec<Vec3>>, p: usize, q: usize, u: &[f64], v: &[f64]) -> Result<Surface> {
    let net = net
        .into_iter()
        .map(|row| row.into_iter().map(CPoint::from_point).collect())
        .collect();
    Surface::new(net, p, q, u.to_vec(), v.to_vec())
}

/// An empty `Vec` with room for `count + 1` values, reserved fallibly: a count past the
/// addressable or the allocation bound ([`try_reserve_total`]) is refused.
pub fn room<T>(count: usize) -> Result<Vec<T>> {
    let len = count
        .checked_add(1)
        .ok_or_else(|| bad("a count past the addressable"))?;
    let mut v = Vec::new();
    if !try_reserve_total(&mut v, len) {
        return Err(bad("an allocation past the bound"));
    }
    Ok(v)
}

/// A network prepared for its Gordon surface: each family on one degree, knot vector and
/// domain; the crossings (on u-curve `kk` at `u_cross[kk][l]`, on v-curve `l` at
/// `v_cross[kk][l]`); and the common parameters (the means, the outer curves' at the families'
/// ends), in order.
pub struct Network {
    pub cu: Vec<Curve>,
    pub dv: Vec<Curve>,
    pub u_cross: Vec<Vec<f64>>,
    pub v_cross: Vec<Vec<f64>>,
    pub u_at: Vec<f64>,
    pub v_at: Vec<f64>,
}

/// The most points a span between two crossings is refitted through, doubling from
/// [`REFIT_FIRST`]: a resource bound.
pub const REFIT_MOST: usize = 64;
/// The points a span between two crossings is first refitted through.
pub const REFIT_FIRST: usize = 8;

/// The monotone cubic through `(xs[i], ys[i])` (both increasing) at `t`: Hermite pieces with
/// the Fritsch-Butland slopes (F. N. Fritsch and J. Butland, "A method for constructing local
/// monotone piecewise cubic interpolants", SIAM J. Sci. Stat. Comput. 5 (1984)), which keep
/// it increasing, C1. `t` is within `xs` (the callers sample between its ends).
pub fn monotone(xs: &[f64], ys: &[f64], t: f64) -> Result<f64> {
    let n = xs.len();
    if n < 2 || ys.len() != n {
        return Err(bad("a reparameterisation of fewer than two points"));
    }
    // the piece holding t
    let mut i = 0;
    while i + 2 < n && xs.get(i + 1).is_some_and(|&x| t > x) {
        i += 1;
    }
    let at = |j: usize| -> Result<(f64, f64)> {
        match (xs.get(j), ys.get(j)) {
            (Some(&x), Some(&y)) => Ok((x, y)),
            _ => Err(bad("a reparameterisation's point")),
        }
    };
    let secant = |j: usize| -> Result<(f64, f64)> {
        let ((x0, y0), (x1, y1)) = (at(j)?, at(j + 1)?);
        Ok((x1 - x0, (y1 - y0) / (x1 - x0)))
    };
    // the slope at point j: the secant at the ends; inside, zero where the secants differ in
    // sign, else Fritsch-Butland's weighted harmonic mean
    let slope = |j: usize| -> Result<f64> {
        if j == 0 {
            return Ok(secant(0)?.1);
        }
        if j + 1 == n {
            return Ok(secant(j - 1)?.1);
        }
        let ((h0, d0), (h1, d1)) = (secant(j - 1)?, secant(j)?);
        if d0 * d1 <= 0.0 {
            return Ok(0.0);
        }
        Ok(3.0 * (h0 + h1) / ((2.0 * h1 + h0) / d0 + (h1 + 2.0 * h0) / d1))
    };
    let ((x0, y0), (x1, y1)) = (at(i)?, at(i + 1)?);
    let h = x1 - x0;
    let s = (t - x0) / h;
    let (m0, m1) = (slope(i)?, slope(i + 1)?);
    let (s2, s3) = (s * s, s * s * s);
    Ok((2.0 * s3 - 3.0 * s2 + 1.0) * y0
        + (s3 - 2.0 * s2 + s) * h * m0
        + (-2.0 * s3 + 3.0 * s2) * y1
        + (s3 - s2) * h * m1)
}

/// The refit's sites on the common parameters `at`: `per_span` even steps to each span between
/// two of them, each common parameter itself a site (exactly), the last included.
pub fn samples(at: &[f64], per_span: usize) -> Result<Vec<f64>> {
    let mut params = Vec::new();
    for w in at.windows(2) {
        if let [a, b] = w {
            let (a, b) = (*a, *b);
            for i in 0..per_span {
                #[allow(clippy::cast_precision_loss)] // at most REFIT_MOST
                let f = i as f64 / per_span as f64;
                params.push(a + (b - a) * f);
            }
        }
    }
    params.push(
        at.last()
            .copied()
            .ok_or_else(|| bad("no common parameters"))?,
    );
    Ok(params)
}

/// One family refitted so its crossings sit at the common parameters `at`: each curve `c` of
/// `curves` (its own crossing parameters `own[c]`, the ends its domain's) sampled at its
/// monotone map from `at` to its own ([`monotone`]) at the sites [`samples`] places, and
/// interpolated at the sites at its own degree with averaged knots: the crossings are
/// interpolation sites, so they land on the common parameters exactly, and every curve of the
/// family gets the same knots.
pub fn refit_family(
    curves: &[Curve],
    own: &[Vec<f64>],
    at: &[f64],
    per_span: usize,
) -> Result<Vec<BSplineCurve>> {
    let params = samples(at, per_span)?;
    let mut out = Vec::new();
    for (c, ys) in curves.iter().zip(own) {
        let p = c.degree();
        let knots = interp_knot_vector(&params, p)?;
        let mut points = Vec::new();
        for &t in &params {
            points.push(c.eval(monotone(at, ys, t)?, Side::Left)?);
        }
        out.push(BSplineCurve::from_gw_nurb(
            3,
            &through(&points, &params, &knots, p)?,
        ));
    }
    Ok(out)
}
