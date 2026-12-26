// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::proximity` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::proximity::*;
pub(crate) use ::solidcore_geometry5::curve::proximity::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::length_bound::Span;
use crate::error::Result;
use crate::geom::certified::{next_down, next_up};
use crate::geom::context::ProofWork;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::gamma;

/// The enclosing form of `curve`: `None` for a kind without one (module docs).
pub fn form(curve: &Curve) -> Option<Form<'_>> {
    let spline = match curve.kind() {
        CurveKind::Line(l) => return Some(Form::Line(l)),
        CurveKind::BSpline(c) => c,
        CurveKind::Ellipse(c) => c.base(),
        CurveKind::Hyperbola(c) => c.base(),
        CurveKind::Parabola(c) => c.base(),
        _ => return None,
    };
    spline.nurb.is_some().then_some(Form::Spline(spline))
}

/// A whole native piece's convex hull, including each coordinate's outward
/// rounding allowance. No sampled or approximation box participates in separation.
pub fn native_piece_box(curve: &Curve, domain: &Extent1d) -> Option<Extent3d> {
    let points = curve.piece_hull_points(domain)?;
    let mut bounds = Extent3d::new();
    for (p, error) in points {
        if !(p.x.is_finite()
            && p.y.is_finite()
            && p.z.is_finite()
            && error.is_finite()
            && error >= 0.0)
        {
            return None;
        }
        bounds.add_point(Vec3::new(
            next_down(p.x - error),
            next_down(p.y - error),
            next_down(p.z - error),
        ));
        bounds.add_point(Vec3::new(
            next_up(p.x + error),
            next_up(p.y + error),
            next_up(p.z + error),
        ));
    }
    bounds.is_defined().then_some(bounds)
}

/// Methods of [`PieceBallPrep`] that need more than its own crate has.
pub trait PieceBallPrepInGeometry6<'c>: Sized {
    fn of(curve: &'c Curve, a: f64, b: f64) -> Result<Option<Self>>;
}

impl<'c> PieceBallPrepInGeometry6<'c> for PieceBallPrep<'c> {
    /// Prepares `curve` over `[a, b]`, returning `None` wherever [`Curve::hull_breaks`] would.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    fn of(curve: &'c Curve, a: f64, b: f64) -> Result<Option<Self>> {
        if !(a.is_finite() && b.is_finite() && a <= b) {
            return Ok(None);
        }
        let Some(f) = form(curve) else {
            return Ok(None);
        };
        match f {
            Form::Line(line) => Ok(Some(Self(PieceBallPrepInner::Line {
                line,
                bounds: (a < b).then_some((a, b)),
            }))),
            Form::Spline(c) => {
                let Some(cuts) = soft(spline_breaks_observed(c, a, b, None))? else {
                    return Ok(None);
                };
                let mut intervals = Vec::new();
                let mut states = Vec::new();
                for w in cuts.windows(2) {
                    if let [x, y] = *w {
                        if x < y {
                            intervals.push((x, y));
                            states.push(SpanState::Unloaded);
                        }
                    }
                }
                Ok(Some(Self(PieceBallPrepInner::Spline {
                    curve: c,
                    intervals,
                    states,
                    loaded: Vec::new(),
                })))
            }
        }
    }
}

impl Curve {
    /// Proves that two native curves have no common point. Each parameter rectangle
    /// is discarded only when outward native hull boxes separate it on a coordinate axis.
    /// Subdivision changes the enclosure, never a geometric tolerance. Unsupported
    /// definitions or exhausted work leave separation unproved.
    ///
    /// # Errors
    /// The kernel's cancellation.
    pub fn proved_disjoint(
        &self,
        k: &Kernel,
        interval: Extent1d,
        other: &Self,
        other_interval: Extent1d,
    ) -> Result<bool> {
        self.proved_apart(k, interval, other, other_interval, 0.0)
    }

    /// Not upstream (#27249): proves that no point of this curve over `interval` lies within
    /// `gap` of a point of `other` over `other_interval`, as [`Curve::proved_disjoint`]
    /// proves them disjoint (`gap` 0): a parameter rectangle is discarded only when the
    /// outward native hull boxes of its two pieces are farther apart than `gap` on a
    /// coordinate axis, the sum each side is compared with rounded up. A `gap` that is not
    /// finite and non-negative proves nothing.
    ///
    /// # Errors
    /// The kernel's cancellation.
    pub fn proved_apart(
        &self,
        k: &Kernel,
        interval: Extent1d,
        other: &Self,
        other_interval: Extent1d,
        gap: f64,
    ) -> Result<bool> {
        if !(gap.is_finite() && gap >= 0.0) {
            return Ok(false);
        }
        // `side + gap` rounded up: the boxes are apart only past it
        let past = |side: f64| {
            let sum = side + gap;
            if gap > 0.0 {
                next_up(sum)
            } else {
                sum
            }
        };
        for (curve, domain) in [(self, interval), (other, other_interval)] {
            let natural = curve.natural_interval();
            if !(domain.min().is_finite()
                && domain.max().is_finite()
                && natural.min() <= domain.min()
                && domain.min() < domain.max()
                && domain.max() <= natural.max())
            {
                return Ok(false);
            }
        }
        let mut work = vec![(interval, other_interval, 0_usize)];
        let mut visits = 0;
        while let Some((a, b, depth)) = work.pop() {
            k.check_cancelled(OP_DISJOINT)?;
            visits += 1;
            if visits > MAX_PIECES {
                return Ok(false);
            }
            let (Some(x), Some(y)) = (native_piece_box(self, &a), native_piece_box(other, &b))
            else {
                return Ok(false);
            };
            let (lo, hi, other_lo, other_hi) = (x.min(), x.max(), y.min(), y.max());
            if past(hi.x) < other_lo.x
                || past(other_hi.x) < lo.x
                || past(hi.y) < other_lo.y
                || past(other_hi.y) < lo.y
                || past(hi.z) < other_lo.z
                || past(other_hi.z) < lo.z
            {
                continue;
            }
            // Twice the one-parameter depth allows alternating splits of both curves.
            if depth >= 2 * DEPTH {
                return Ok(false);
            }
            let split_first = x.size().length_squared() >= y.size().length_squared();
            let domain = if split_first { a } else { b };
            let mid = domain.mid();
            if !(domain.min() < mid && mid < domain.max()) {
                return Ok(false);
            }
            for piece in [
                Extent1d::from_min_max(domain.min(), mid),
                Extent1d::from_min_max(mid, domain.max()),
            ] {
                work.push(if split_first {
                    (piece, b, depth + 1)
                } else {
                    (a, piece, depth + 1)
                });
            }
        }
        Ok(true)
    }

    /// A cone holding every tangent direction of this curve over `[a, b]` (`a < b`), from
    /// its control points: a line's direction; for a B-spline (and a conic by its rational
    /// B-spline) the tangent of a Bezier piece with positive weights is a combination with
    /// non-negative coefficients of the differences `P_j - P_i`, `i < j`, of its control
    /// points (Floater, "Derivatives of rational Bezier curves", CAGD 9, 1992), so the cone
    /// about the chord that holds those differences, each widened by the `asin` of its
    /// points' rounding over its length, holds the tangent. `None` for a kind without a
    /// hull, a piece of no length, a difference no longer than its rounding (its direction
    /// is not known), or a cone of a quarter turn or more.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    pub fn tangent_cone(&self, a: f64, b: f64) -> Result<Option<TangentCone>> {
        if !(a.is_finite() && b.is_finite() && a < b) {
            return Ok(None);
        }
        let Some(form) = form(self) else {
            return Ok(None);
        };
        let sqrt3 = 3.0_f64.sqrt();
        // the pieces' control points, each piece with the rounding of its points
        let mut pieces: Vec<(Vec<Vec3>, f64)> = Vec::new();
        match &form {
            Form::Line(l) => {
                let Some([(p, ep), (q, eq)]) = l.segment_over(&Extent1d::from_min_max(a, b)) else {
                    return Ok(None);
                };
                pieces.push((vec![p, q], ep.max(eq)));
            }
            Form::Spline(c) => {
                let Some(cuts) = soft(spline_breaks(c, a, b))? else {
                    return Ok(None);
                };
                for w in cuts.windows(2) {
                    let [x, y] = *w else { continue };
                    if y <= x {
                        continue;
                    }
                    let Some(hull) =
                        soft(Span::of(c, 0.5 * (x + y)))?.and_then(|span| span.hull(x, y))
                    else {
                        return Ok(None);
                    };
                    pieces.push(hull);
                }
            }
        }
        let (Some(first), Some(last)) = (
            pieces.first().and_then(|(p, _)| p.first().copied()),
            pieces.last().and_then(|(p, _)| p.last().copied()),
        ) else {
            return Ok(None);
        };
        let rounding = pieces.iter().fold(0.0_f64, |m, (_, e)| m.max(*e)) * sqrt3;
        let chord = last - first;
        let length = chord.length();
        if length.is_nan() || length <= 2.0 * rounding {
            return Ok(None);
        }
        let axis = chord / length;
        // the chord's own direction to its rounding
        let mut half_angle = det::asin((2.0 * rounding / length).min(1.0));
        let own = half_angle;
        for (points, _) in &pieces {
            for (i, &p) in points.iter().enumerate() {
                for &q in points.iter().skip(i + 1) {
                    let d = q - p;
                    let len = d.length();
                    if len.is_nan() || len <= 2.0 * rounding {
                        return Ok(None);
                    }
                    let wide = angle(axis, d) + det::asin((2.0 * rounding / len).min(1.0)) + own;
                    half_angle = half_angle.max(wide * (1.0 + gamma(8)));
                }
            }
        }
        if half_angle.is_nan() || half_angle >= 0.5 * std::f64::consts::PI {
            return Ok(None);
        }
        Ok(Some(TangentCone {
            axis,
            half_angle,
            ends: [first, last],
            rounding,
        }))
    }

    /// The parameters to cut `[a, b]` at so that each piece has one hull (a line whole, a
    /// B-spline or a conic at its knots); `None` for a kind without a hull or a curve that
    /// cannot be read.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    pub fn hull_breaks(&self, a: f64, b: f64) -> Result<Option<Vec<f64>>> {
        if !(a.is_finite() && b.is_finite() && a <= b) {
            return Ok(None);
        }
        let Some(form) = form(self) else {
            return Ok(None);
        };
        soft(form.breaks(a, b))
    }

    /// A ball that holds the piece of this curve over `[a, b]`: the middle of the piece's
    /// chord, and half the chord plus the piece's hull radius about it (module docs, "A
    /// tube"), the middle's and the length's rounding included. `None` where the piece has
    /// no certified hull.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    pub fn piece_ball(&self, a: f64, b: f64) -> Result<Option<(Vec3, f64)>> {
        if !(a.is_finite() && b.is_finite() && a <= b) {
            return Ok(None);
        }
        let Some(form) = form(self) else {
            return Ok(None);
        };
        let Some(tube) = soft(form.tube(a, b))?.flatten() else {
            return Ok(None);
        };
        Ok(ball_from_tube(tube))
    }

    /// Not upstream (#19680): a segment and a radius that enclose the piece of this curve
    /// over `[a, b]`: every point of the piece within the radius of the segment between the
    /// two points (module docs, "A tube"), rounding included. `None` where the piece has no
    /// certified hull.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    pub fn piece_tube(&self, a: f64, b: f64) -> Result<Option<([Vec3; 2], f64)>> {
        if !(a.is_finite() && b.is_finite() && a <= b) {
            return Ok(None);
        }
        let Some(form) = form(self) else {
            return Ok(None);
        };
        Ok(soft(form.tube(a, b))?
            .flatten()
            .filter(|t| t.rho.is_finite())
            .map(|t| ([t.a, t.b], t.rho)))
    }
}

impl Curve {

    /// Whether the proofs here can enclose this curve at all (a line, or a B-spline form
    /// with its NURB: a B-spline, ellipse, hyperbola or parabola). Of any other kind
    /// ([`Curve::proved_near`] and [`Curve::proved_together`]) nothing is proved.
    pub fn can_be_proved(&self) -> bool {
        form(self).is_some()
    }
}
