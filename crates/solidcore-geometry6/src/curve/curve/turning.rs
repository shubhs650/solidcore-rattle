// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::turning` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::turning::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};

/// The parameter ranges, each clamped to `[lo, hi]` and in increasing order, that may
/// hold a root of `piece`'s numerator.
///
/// A sub-interval is dropped when every coefficient exceeds its error bound in the same
/// sign: the numerator then has that sign over the whole sub-interval (the convex hull
/// property of the Bernstein form). It is kept as a range once
///
/// - the coordinate's change over it is at most
///   `width * max (|c| + e) / w_min^2 <= EPSILON * scale`, under its rounding, or
/// - every coefficient is within its error bound (the numerator is zero to within its
///   rounding, as where the coordinate is constant), and its hull is flat
///   ([`hull_is_flat`]): the coordinate's ends are then within `4 p + EPSILON * scale`
///   of its extreme over it, `p` the rounding of its control points, or
/// - no double lies strictly between its ends `ta` and `tb` (their computed midpoint
///   rounds to one of them), so the ends are every parameter in it that can be evaluated.
///   A width test against ulps of `t` alone would accept a range with a double inside,
///   whose interior extreme the ends miss (knots near `2^52`, spans a few ulps wide).
///
/// Without the second rule a stretch where the numerator is zero to within rounding is
/// never dropped and the first takes a width under `1 / (C p^2 (w_max / w_min)^2)`, so it
/// would be tiled into that many ranges.
///
/// The first rule's `change` is four roundings (`s1 - s0` is exact, both being dyadic),
/// covered by the factor `1 + gamma_6`; `EPSILON * scale` is exact. It divides by `w_min`
/// twice rather than by `w_min^2`, which overflows for weights past about `1e154` and
/// would make `change` zero.
///
/// Every node's coefficients, points and bounds are checked finite (a halving can
/// overflow past about `9e307`), so the `max` folds never see a NaN; a node that is not
/// finite refuses with `InvalidInput`. The kernel's cancel token is polled every
/// [`CANCEL_POLL`] subdivisions.
pub fn isolate(
    k: &Kernel,
    piece: &Piece,
    lo: f64,
    hi: f64,
    nodes: &mut usize,
    out: &mut Vec<(f64, f64)>,
) -> Result<()> {
    if !(piece.scale.is_finite() && piece.w_min > 0.0 && piece.w_min.is_finite()) {
        return Err(SolidError::invalid_input(
            OP,
            "a coordinate's derivative has a non-finite coefficient or weight bound",
        ));
    }
    let span = piece.t1 - piece.t0;
    let at = |s: f64| {
        if s >= 1.0 {
            piece.t1
        } else {
            piece.t0 + s * span
        }
    };
    let mut stack = vec![Node {
        s0: 0.0,
        s1: 1.0,
        num: piece.num.clone(),
        x: piece.x.clone(),
        w: piece.w.clone(),
        depth: 0,
    }];
    while let Some(node) = stack.pop() {
        let (ta, tb) = (at(node.s0), at(node.s1));
        if tb < lo || ta > hi {
            continue;
        }
        let c = &node.num;
        if !(c.is_finite() && node.x.is_finite() && node.w.is_finite()) {
            return Err(SolidError::invalid_input(
                OP,
                "a coordinate's derivative has a non-finite coefficient or weight bound",
            ));
        }
        let above = c.v.iter().zip(&c.e).all(|(&v, &e)| v > e);
        let below = c.v.iter().zip(&c.e).all(|(&v, &e)| v < -e);
        if above || below {
            continue;
        }
        let big = c.v.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        let err = c.e.iter().fold(0.0_f64, |m, e| m.max(*e));
        let change =
            (node.s1 - node.s0) * ((big + err) / piece.w_min) / piece.w_min * (1.0 + gamma(6));
        let mid_t = 0.5 * ta + 0.5 * tb;
        let zero = c.v.iter().zip(&c.e).all(|(&v, &e)| v.abs() <= e);
        if change <= f64::EPSILON * piece.scale
            || (zero && hull_is_flat(&node.x, &node.w, piece.scale))
            || mid_t <= ta
            || mid_t >= tb
        {
            out.push((ta.max(lo).min(hi), tb.max(lo).min(hi)));
            continue;
        }
        if node.depth >= MAX_DEPTH {
            return Err(SolidError::invalid_input(
                OP,
                "a coordinate's turning point was not isolated within the subdivision depth",
            ));
        }
        *nodes += 1;
        if *nodes % CANCEL_POLL == 0 {
            k.check_cancelled(OP)?;
        }
        if *nodes > MAX_NODES {
            return Err(SolidError::invalid_input(
                OP,
                "a coordinate's turning points need more subdivisions than allowed",
            ));
        }
        let (nl, nr) = node.num.halve();
        let (xl, xr) = node.x.halve();
        let (wl, wr) = node.w.halve();
        let mid = 0.5 * (node.s0 + node.s1);
        let depth = node.depth + 1;
        // Right first, so the left half is taken next: ranges come out in order.
        stack.push(Node {
            s0: mid,
            s1: node.s1,
            num: nr,
            x: xr,
            w: wr,
            depth,
        });
        stack.push(Node {
            s0: node.s0,
            s1: mid,
            num: nl,
            x: xl,
            w: wl,
            depth,
        });
    }
    Ok(())
}

/// Methods of [`Curve2`] that need more than its own crate has.
pub trait Curve2InGeometry6: Sized {
    fn monotone_breaks(&self, k: &Kernel) -> Result<Vec<f64>>;
}

impl Curve2InGeometry6 for crate::eval::Curve2 {
    /// Knot boundaries and the ends of the isolated U and V turning ranges, in parameter order.
    /// Between these stations each coordinate is monotone up to the rounding of its extrema.
    /// The isolator is the same one that supplies spline extrema to the tight bounding box.
    ///
    /// # Errors
    /// Invalid spline data or a turning range that exceeds the isolation budget.
    fn monotone_breaks(&self, k: &Kernel) -> Result<Vec<f64>> {
        let invalid = || SolidError::invalid_input(OP, "invalid trim curve");
        let nl = crate::eval::spline::nl_curve2(self).ok_or_else(invalid)?;
        let [lo, hi] = self.interval().ok_or_else(invalid)?;
        let mut breaks: Vec<_> = nl
            .knots()
            .iter()
            .copied()
            .filter(|t| *t >= lo && *t <= hi)
            .collect();
        if nl.degree() > 1 {
            let mut ranges = Vec::new();
            for axis in 0..2 {
                let mut nodes = 0;
                for piece in bspline_pieces(&nl, None, |p| coordinate(p, axis))?
                    .iter()
                    .flatten()
                {
                    isolate(k, piece, lo, hi, &mut nodes, &mut ranges)?;
                }
            }
            breaks.extend(ranges.into_iter().flat_map(|(a, b)| [a, b]));
        }
        breaks.sort_by(f64::total_cmp);
        breaks.dedup();
        Ok(breaks)
    }
}
