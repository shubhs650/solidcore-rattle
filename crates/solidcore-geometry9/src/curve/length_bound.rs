// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::length_bound` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::curve::length_bound::*;
pub(crate) use ::solidcore_geometry4::curve::length_bound::*;
pub(crate) use ::solidcore_geometry7::curve::length_bound::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::curve::CurveFailure;
use crate::error::query::QueryFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::PI;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::side::Bracket;
use cad_geom::interval::{norm3_upper, round_up, Ivl};

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part12: Sized {
    fn length_bound(&self, k: &Kernel, interval: &Extent1d, width: f64) -> Result<Bracket>;
    fn length_reached(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        width: f64,
    ) -> Result<Reached>;
    fn proved_length_at_most(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        limit: f64,
        most: usize,
    ) -> Result<Option<bool>>;
}

impl CurveInGeometry9Part12 for Curve {
    /// The arc length over `interval`, certified: the exact length lies in the bracket.
    /// `width` is the widest bracket asked: a B-spline's pieces are halved until the
    /// bracket is that narrow, or until no halving narrows it (the widest piece is mostly
    /// its own rounding), or they reach [`MAX_PIECES`]. A bracket that cannot be as narrow
    /// as asked because of its rounding (a line's or an arc's as found, a B-spline's at
    /// that stop) is refused, naming the narrowest it proves; one still wider than asked at
    /// [`MAX_PIECES`] is refused, naming the width it reached. A returned bracket is always
    /// at most `width` wide.
    ///
    /// # Errors
    ///
    /// [`CurveFailure::LengthBelowFloor`] (a [`SolidError::Failed`]) for a width below the
    /// narrowest its rounding allows, [`CurveFailure::LengthPastPieceCap`] for one the
    /// curve would need more than [`MAX_PIECES`] for; `Unsupported` for a kind it does not
    /// enclose (module docs); `InvalidInput` for an interval or width that is not finite,
    /// or a malformed curve; those of the evaluations and the parameter conversions.
    fn length_bound(&self, k: &Kernel, interval: &Extent1d, width: f64) -> Result<Bracket> {
        self.length_reached(k, interval, width)?.accepted()
    }

    /// The narrowest length bracket reached for `width`, whether or not it is that narrow: the
    /// bracket [`Curve::length_bound`] would return, or the one it refuses with its reason. A
    /// caller whose own result is judged against its accuracy, not each bracket's width (the
    /// arc-length enclosure, [`Curve::enclose_parameter_at_length`]), takes the bracket as it
    /// stands: it is certified either way.
    ///
    /// # Errors
    ///
    /// As [`Curve::length_bound`], except the refusals for a width not reached.
    fn length_reached(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        width: f64,
    ) -> Result<Reached> {
        let (a, b) = (interval.min(), interval.max());
        if !(a.is_finite() && b.is_finite() && width.is_finite() && width >= 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "an interval or width not finite",
            ));
        }
        if b - a <= 0.0 {
            return Ok(Reached {
                bracket: Bracket {
                    lower: 0.0,
                    upper: 0.0,
                },
                refusal: None,
            });
        }
        match self.kind() {
            CurveKind::Line(_) => {
                let (p, q) = (self.evaluate_point(k, a)?, self.evaluate_point(k, b)?);
                // a line's point is `P0 + t D`: one product and one sum, so each end is within
                // gamma_3 of its size of the exact point
                let e = gamma(3) * (1.0 + p.max_dimension().max(q.max_dimension()));
                let chord = (q - p).length();
                let slack = 2.0 * 3.0_f64.sqrt() * e + gamma(4) * chord;
                Ok(at_floor(
                    Bracket {
                        lower: (chord - slack).max(0.0),
                        upper: chord + slack,
                    },
                    width,
                    1,
                ))
            }
            CurveKind::Ellipse(el) if el.is_circle() => {
                let (bracket, pieces) =
                    arc_bound(k, self, el.base(), el.x_radius().max(el.y_radius()), a, b)?;
                Ok(at_floor(bracket, width, pieces))
            }
            CurveKind::Ellipse(el) => spline_bound(k, el.base(), a, b, width),
            CurveKind::BSpline(c) => spline_bound(k, c, a, b, width),
            CurveKind::Parabola(c) => spline_bound(k, c.base(), a, b, width),
            CurveKind::Hyperbola(c) => spline_bound(k, c.base(), a, b, width),
            _ => Err(SolidError::Unsupported {
                operation: OP,
                reason: "no certified length for this curve kind",
            }),
        }
    }

    /// Not upstream: whether the arc length over `interval` is at most `limit`, certified,
    /// stopping as soon as the enclosure settles it (module docs): `Some(true)`
    /// where the length is proved at most `limit`, `Some(false)` where it is proved more.
    ///
    /// `most` bounds the work: a B-spline's pieces are halved at most that many times (and never
    /// past [`MAX_PIECES`]). `None` where neither end settles it within that: a kind it does not
    /// enclose (module docs), or a B-spline whose pieces reach `most` or whose widest piece is
    /// mostly its own rounding. Never a guess: `None` is "no bound settles it here", so a caller
    /// asks within the work it can spend and reads `None` as "not proved", never as "no".
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an interval or limit that is not finite, or a malformed curve; those
    /// of the evaluations and the parameter conversions.
    fn proved_length_at_most(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        limit: f64,
        most: usize,
    ) -> Result<Option<bool>> {
        let (a, b) = (interval.min(), interval.max());
        if !(a.is_finite() && b.is_finite() && limit.is_finite() && limit >= 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "an interval or limit not finite",
            ));
        }
        if b - a <= 0.0 {
            return Ok(Some(true));
        }
        let bracket = match self.kind() {
            CurveKind::Line(_) => {
                let (p, q) = (self.evaluate_point(k, a)?, self.evaluate_point(k, b)?);
                // as `length_bound`'s line: one product and one sum per end
                let e = gamma(3) * (1.0 + p.max_dimension().max(q.max_dimension()));
                let chord = (q - p).length();
                let slack = 2.0 * 3.0_f64.sqrt() * e + gamma(4) * chord;
                Bracket {
                    lower: (chord - slack).max(0.0),
                    upper: chord + slack,
                }
            }
            CurveKind::Ellipse(el) if el.is_circle() => {
                arc_bound(k, self, el.base(), el.x_radius().max(el.y_radius()), a, b)?.0
            }
            CurveKind::Ellipse(el) => return spline_at_most(k, el.base(), a, b, limit, most),
            CurveKind::BSpline(c) => return spline_at_most(k, c, a, b, limit, most),
            CurveKind::Parabola(c) => return spline_at_most(k, c.base(), a, b, limit, most),
            CurveKind::Hyperbola(c) => return spline_at_most(k, c.base(), a, b, limit, most),
            _ => return Ok(None),
        };
        Ok(settles(bracket, limit))
    }
}

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part13: Sized {
    fn proved_within(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Curve,
        other_interval: &Extent1d,
        budget: f64,
    ) -> Result<bool>;
    fn ends_with_rounding(
        &self,
        k: &Kernel,
        interval: &Extent1d,
    ) -> Result<Option<(Vec3, Vec3, f64)>>;
}

impl CurveInGeometry9Part13 for Curve {
    /// Not upstream (#17098): whether `self` over `interval` and `other` over
    /// `other_interval` are proved within `budget` of each other: every point of each within
    /// `budget` of a point of the other (their Hausdorff distance), rounding included.
    ///
    /// A curve of length at most `L` whose ends are `c` apart lies in the ellipse with its
    /// ends as foci and major axis `L` (the sum of a point's distances to the ends is at most
    /// the length through it), every point of which is within the semi-minor axis
    /// `b = sqrt(L^2 - c^2) / 2` of the chord between the ends; and every point of the chord
    /// is within `b` of the curve, which crosses the chord's normal plane there inside that
    /// ellipse. So each curve is within its `b` of its chord, and the two chords, paired end
    /// to end either way round, within the larger end distance of each other (the triangle
    /// inequality along both segments). `L` is [`Curve::length_bound`]'s upper end, asked as
    /// narrow as the budget needs; an end is a line's [`Line::segment_over`](crate::curve::line::Line::segment_over)
    /// point, or an evaluated point within its degree's rounding (module docs). `false` when
    /// no bound fits the budget: a kind without a certified length or end, a length bracket
    /// that cannot be that narrow, or curves farther apart.
    ///
    /// # Errors
    ///
    /// Those of the evaluations; cancellation and unported callees of the length bound
    /// (its refusals and unsupported kinds are `false`).
    fn proved_within(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Curve,
        other_interval: &Extent1d,
        budget: f64,
    ) -> Result<bool> {
        if !(budget.is_finite() && budget > 0.0) {
            return Ok(false);
        }
        let (Some(a), Some(b)) = (
            self.ends_with_rounding(k, interval)?,
            other.ends_with_rounding(k, other_interval)?,
        ) else {
            return Ok(false);
        };
        let dist = |p: Vec3, q: Vec3| {
            crate::nurbs::crv_deviation::norm_up(p.x - q.x, p.y - q.y, p.z - q.z)
                .map(|d| d * (1.0 + gamma(2)))
        };
        let (Some(a0b0), Some(a1b1), Some(a0b1), Some(a1b0)) = (
            dist(a.0, b.0),
            dist(a.1, b.1),
            dist(a.0, b.1),
            dist(a.1, b.0),
        ) else {
            return Ok(false);
        };
        let ends = a0b0.max(a1b1).min(a0b1.max(a1b0)) + 2.0 * (a.2 + b.2);
        // what is left of the budget for the two curves' distances to their chords
        let room = (budget - ends) / (2.0 * (1.0 + gamma(4)));
        if room.is_nan() || room <= 0.0 {
            return Ok(false);
        }
        for (curve, ivl, (p, q, e)) in [(self, interval, a), (other, other_interval, b)] {
            let Some(chord) = dist(p, q) else {
                return Ok(false);
            };
            // the exact chord is at least the computed one less both ends' rounding
            let chord = ((chord - 2.0 * e) * (1.0 - gamma(4))).max(0.0);
            // the longest length whose semi-minor axis is `room`
            let longest = (chord * chord + 4.0 * room * room).sqrt() * (1.0 - gamma(4));
            let width = longest - chord;
            if width.is_nan() || width <= 0.0 {
                return Ok(false);
            }
            let upper = match curve.length_bound(k, ivl, width) {
                Ok(bracket) => bracket.upper,
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Err(_) => return Ok(false),
            };
            let semi_minor =
                ((upper * upper - chord * chord).max(0.0)).sqrt() * 0.5 * (1.0 + gamma(4));
            if semi_minor.is_nan() || semi_minor > room {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The ends of `self` over `interval` and how far each can be from the exact one: a
    /// line's [`Line::segment_over`](crate::curve::line::Line::segment_over), the
    /// B-spline-based kinds' evaluated ends within their degree's rounding; `None` for
    /// another kind or a line end without a bound.
    fn ends_with_rounding(
        &self,
        k: &Kernel,
        interval: &Extent1d,
    ) -> Result<Option<(Vec3, Vec3, f64)>> {
        let degree = match self.kind() {
            CurveKind::Line(l) => {
                return Ok(l
                    .segment_over(interval)
                    .map(|[(p, ep), (q, eq)]| (p, q, ep.max(eq))));
            }
            CurveKind::Ellipse(el) => el.base().degree()?,
            CurveKind::BSpline(c) => c.degree()?,
            CurveKind::Parabola(c) => c.base().degree()?,
            CurveKind::Hyperbola(c) => c.base().degree()?,
            _ => return Ok(None),
        };
        let p = self.evaluate_point(k, interval.min())?;
        let q = self.evaluate_point(k, interval.max())?;
        let e = evaluation_rounding(degree, p.max_dimension().max(q.max_dimension()));
        Ok(e.is_finite().then_some((p, q, e)))
    }
}

/// A circular arc of radius `r` over `[a, b]` of `curve`, whose B-spline is `base`: its
/// pieces between knots, halved, each less than a quarter turn, summed as `2 r asin(c /
/// 2r)` of their chords (module docs), with the count of those pieces.
fn arc_bound(
    k: &Kernel,
    curve: &Curve,
    base: &BSplineCurve,
    r: f64,
    a: f64,
    b: f64,
) -> Result<(Bracket, usize)> {
    if !(r.is_finite() && r > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "a radius not finite and positive",
        ));
    }
    let p = base.degree()?;
    let mut ends = Vec::new();
    for w in breaks(base, a, b)?.windows(2) {
        let [lo, hi] = w else { continue };
        ends.push(*lo);
        ends.push(0.5 * (lo + hi));
    }
    ends.push(b);
    let points = ends
        .iter()
        .map(|&t| curve.evaluate_point(k, t))
        .collect::<Result<Vec<_>>>()?;
    let size = points.iter().fold(0.0_f64, |m, x| m.max(x.max_dimension()));
    let e = evaluation_rounding(p, size);
    let (mut lower, mut upper) = (0.0_f64, 0.0_f64);
    for w in points.windows(2) {
        let [x, y] = w else { continue };
        let c = (*y - *x).length();
        // the chord to its points' rounding and its own
        let slack = 2.0 * 3.0_f64.sqrt() * e + gamma(4) * c;
        let angle = |c: f64| 2.0 * det::asin((c / (2.0 * r)).clamp(0.0, 1.0));
        let (lo, hi) = (angle((c - slack).max(0.0)), angle(c + slack));
        if hi >= 0.5 * PI {
            // a piece of a quarter turn or more: the halving did not reach the knots'
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "an arc piece of a quarter turn or more",
            });
        }
        lower += r * lo;
        upper += r * hi;
    }
    let n = points.len() + 8;
    Ok((
        Bracket {
            lower: (lower * (1.0 - gamma(n))).max(0.0),
            upper: upper * (1.0 + gamma(n)),
        },
        points.len().saturating_sub(1),
    ))
}
