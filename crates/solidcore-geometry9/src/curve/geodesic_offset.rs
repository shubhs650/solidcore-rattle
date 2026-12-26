// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A curve on a surface offset along the surface: the curve whose points lie a given geodesic
//! distance from the curve, each reached by the geodesic that leaves the curve square to it in
//! the surface's tangent plane. A band of constant width on the surface, as a chamfer's or a
//! shoulder's boundary needs.
//!
//! Not upstream. The construction, every step the surface's own derivatives:
//! - Stations at even steps of the curve's interval asked, its ends included. At each, the
//!   curve's point dropped onto the surface (its foot `(u, v)`), the unit normal
//!   `n = S_u x S_v / |S_u x S_v|`, the curve's tangent taken into the tangent plane, and the
//!   direction square to it there, `w = n x t` (to the left about `n`) or `-w` (to the right).
//! - From the foot along `w`, the geodesic of length `distance`: in arc length `s`,
//!   `x'' = S_u u'' + S_v v'' + Q` with `Q = S_uu u'^2 + 2 S_uv u'v' + S_vv v'^2` normal to the
//!   surface, so `[E F; F G] (u'', v'') = -(S_u . Q, S_v . Q)` (`E`, `F`, `G` the first
//!   fundamental form; each derivative read on the spans the geodesic runs into, as a rational
//!   sphere's quarters differ at their knots), integrated by the classical fourth-order
//!   Runge-Kutta rule from
//!   `(u, v)` and the parameter direction of `w`, each step cut where it meets one of the
//!   surface's knot lines (its seam included) so that every step reads one span, where the
//!   equation is smooth (a rational circle's second derivatives jump at its quarters). The
//!   step count doubles from 16 until two
//!   successive end points lie within a tenth of the tolerance of each other (at most
//!   [`MAX_STEPS`]). A geodesic crosses a periodic surface's seam; one leaving the surface's
//!   parameter box elsewhere is refused, and so is one whose steps run more than 2^20 times
//!   round a periodic surface (past that a knot line's copy is not resolved).
//! - Where neighbouring ends run back against the curve's direction carried along the
//!   geodesics to them (the offset's own direction there), the offset folds over itself and is
//!   refused.
//! - The offset is the cubic B-spline interpolating the geodesics' end points at the stations'
//!   own parameters. It is measured at the middle of every span: the geodesic shot from the
//!   curve there against the spline's point there. While the worst is past the tolerance the
//!   stations double (from 17, at most [`MAX_STATIONS`]).
//!
//! What holds: at every station the offset passes through the end of the geodesic of length
//! `distance` (to the integration's tolerance); between stations its distance from the shot
//! geodesics' ends is measured at the span middles and returned ([`GeodesicOffset::worst`]).
//! Measured, not proved.
//!
//! [`geodesic_end`] gives one station's geodesic end and the curve's tangent carried to it (the
//! offset's own point and direction there), as the construction shoots them; [`geodesic_from`]
//! one geodesic from a point along a direction, as a curve, built the same way.
pub(crate) use ::solidcore_geometry5::curve::geodesic_offset::*;
pub(crate) use ::solidcore_geometry7::curve::geodesic_offset::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::SolidError;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;

/// Methods of [`Shoot`] that need more than its own crate has.
pub trait ShootInGeometry9<'a>: Sized {
    fn new(
        k: &'a Kernel,
        surface: &'a Surface,
        domain: &'a Extent2d,
        curve: Option<&'a Curve>,
        distance: f64,
        side: Side,
        tolerance: f64,
    ) -> Result<Self>;
}

impl<'a> ShootInGeometry9<'a> for Shoot<'a> {
    /// The geodesics of `curve`'s offset by `distance` to `side` along `surface` over `domain`,
    /// each settled to a tenth of `tolerance`.
    fn new(
        k: &'a Kernel,
        surface: &'a Surface,
        domain: &'a Extent2d,
        curve: Option<&'a Curve>,
        distance: f64,
        side: Side,
        tolerance: f64,
    ) -> Result<Self> {
        if !(distance.is_finite() && distance > 0.0) {
            return Err(invalid("a distance finite and positive"));
        }
        if !(tolerance.is_finite() && tolerance > 0.0) {
            return Err(invalid("a tolerance finite and positive"));
        }
        let period = |along: SurfParamType| -> Result<f64> {
            let side = if along == SurfParamType::U {
                domain.u_interval()
            } else {
                domain.v_interval()
            };
            Ok(
                if surface
                    .is_periodic(k, domain, along)
                    .map_err(GeodesicError::Kernel)?
                {
                    side.length()
                } else {
                    0.0
                },
            )
        };
        // the knot lines (a surface with none to read is integrated without cuts), and, for a
        // geodesic that stops at the box ([`Shoot::stops_at_sides`]), the box's sides where the
        // surface does not run on across them: it is cut there and stops
        // (`Shoot::integrate_over`)
        let periods = (period(SurfParamType::U)?, period(SurfParamType::V)?);
        let knots = |along: SurfParamType, period: f64| -> Vec<f64> {
            let mut knots = surface
                .knots_with_nurb(k, along, None)
                .map(|(knots, _)| knots)
                .unwrap_or_default();
            if curve.is_none() && period == 0.0 {
                let side = if along == SurfParamType::U {
                    domain.u_interval()
                } else {
                    domain.v_interval()
                };
                for end in [side.min(), side.max()] {
                    if !knots.contains(&end) {
                        knots.push(end);
                    }
                }
            }
            knots
        };
        let shoot = Shoot {
            k,
            surface,
            domain,
            periods,
            knots: (
                knots(SurfParamType::U, periods.0),
                knots(SurfParamType::V, periods.1),
            ),
            curve,
            distance,
            side,
            settle: tolerance * 0.1,
        };
        Ok(shoot)
    }
}

/// Methods of [`Shoot`] that need more than its own crate has.
pub trait ShootInGeometry9Part2: Sized {
    fn leaving(&self, s: [f64; 4], left: f64) -> Result<bool>;
    fn derivs(&self, uv: Point2, given2: (f64, f64)) -> Result<Derivs>;
    fn rate(&self, s: [f64; 4], from: [f64; 4]) -> Result<Option<[f64; 4]>>;
    fn integrate(&self, start: [f64; 4], steps: usize) -> Result<(Point2, (f64, f64))>;
    fn integrate_over(
        &self,
        start: [f64; 4],
        steps: usize,
        distance: f64,
    ) -> Result<(Point2, (f64, f64), Option<f64>)>;
    fn end_at(&self, t: f64) -> Result<(Point3, Vec3)>;
}

impl ShootInGeometry9Part2 for Shoot<'_> {
    /// Whether state `s`, `left` short of its geodesic's end, leaves the box here: it lies on
    /// (or past) a side that is not a periodic seam (a step was cut there, its parameter put
    /// on the side), moving out across it fast enough to pass the side by more than the
    /// settling over the length left. (A state moving out slower than that runs along the side
    /// to the integration's resolution, as a ruling or a circle on a box's side does, its rate
    /// across the side a rounding off zero: it is not stopped, and its steps hold it on the
    /// side, [`Shoot::held`].) The distance from a side of
    /// constant u grows at `|du/ds| |S_u x S_v| / |S_v|` (the parallelogram's height over the
    /// side), and from one of constant v at `|dv/ds| |S_u x S_v| / |S_u|`.
    fn leaving(&self, s: [f64; 4], left: f64) -> Result<bool> {
        let [u, v, a, b] = s;
        let [across_u, across_v] = self.sides_out(s);
        if across_u.is_none() && across_v.is_none() {
            return Ok(false);
        }
        // past the box's own tolerance: already off the surface
        let Some(at) = self.inside(Point2::new(u, v)) else {
            return Ok(true);
        };
        let d = self.derivs(at, (a, b))?;
        let area = d.su.cross(d.sv).length();
        let height =
            |rate: Option<f64>, along: Vec3| rate.map_or(0.0, |r| r * area / along.length());
        let speed = height(across_u, d.sv).max(height(across_v, d.su));
        // NaN (a side of no length) counts as leaving
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        Ok(!(speed * left <= self.settle))
    }

    /// The derivatives at `uv`, read on the spans a line moving along `(a, b)` runs into (at
    /// a knot a surface's derivatives differ from one span to the next, as a rational
    /// circle's quarters do).
    fn derivs(&self, uv: Point2, (a, b): (f64, f64)) -> Result<Derivs> {
        // On a periodic surface's seam, moving out of the box: read the spans across the seam
        // (past the box's end there is no span to read).
        let across = |x: f64, d: f64, lo: f64, hi: f64, period: f64| {
            if period > 0.0 && d < 0.0 && x <= lo {
                x + period
            } else if period > 0.0 && d > 0.0 && x >= hi {
                x - period
            } else {
                x
            }
        };
        let (ui, vi) = (self.domain.u_interval(), self.domain.v_interval());
        let uv = Point2::new(
            across(uv.x, a, ui.min(), ui.max(), self.periods.0),
            across(uv.y, b, vi.min(), vi.max(), self.periods.1),
        );
        let side = |d: f64| {
            if d < 0.0 {
                crate::nurbs::knots::Side::Right
            } else {
                crate::nurbs::knots::Side::Left
            }
        };
        let d = self
            .surface
            .evaluate(
                self.k,
                uv,
                2,
                2,
                EvaluateFlags {
                    u_side: side(a),
                    v_side: side(b),
                    non_zero_tangents: false,
                    ..EvaluateFlags::default()
                },
            )
            .map_err(GeodesicError::Kernel)?;
        let at = |i: usize, j: usize| -> Result<Vec3> {
            d.get(i)
                .and_then(|r| r.get(j))
                .copied()
                .ok_or_else(|| invalid("a surface's derivatives"))
        };
        Ok(Derivs {
            p: at(0, 0)?,
            su: at(1, 0)?,
            sv: at(0, 1)?,
            suu: at(2, 0)?,
            suv: at(1, 1)?,
            svv: at(0, 2)?,
        })
    }

    /// The geodesic equation's right-hand side at state `(u, v, a, b)`: `(a, b, a', b')`, for a
    /// step from state `from`; `None` where the state lies outside the box. A step lives in one
    /// span (it is cut at knot lines): a stage rounded past a knot line from `from` is read on
    /// the line, on `from`'s side.
    fn rate(&self, s: [f64; 4], from: [f64; 4]) -> Result<Option<[f64; 4]>> {
        let [u, v, a, b] = s;
        let read = |x: f64, x0: f64, velocity: f64, knots: &[f64], period: f64| -> Result<_> {
            Ok(knot_on_way(x0, x, 1.0, knots, period)?
                .map_or((x, velocity), |(_, at)| (at, x0 - x)))
        };
        let (ue, ua) = read(u, from[0], a, &self.knots.0, self.periods.0)?;
        let (ve, vb) = read(v, from[1], b, &self.knots.1, self.periods.1)?;
        let Some(at) = self.inside(Point2::new(ue, ve)) else {
            return Ok(None);
        };
        let d = self.derivs(at, (ua, vb))?;
        let q = d.suu * (a * a) + d.suv * (2.0 * a * b) + d.svv * (b * b);
        // [E F; F G] (a', b') = -(S_u . Q, S_v . Q)
        let (e, f, g) = (d.su.dot(d.su), d.su.dot(d.sv), d.sv.dot(d.sv));
        let det = e * g - f * f;
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
        if !(det > 0.0) {
            return Err(invalid("a surface singular on the offset's way"));
        }
        let (ru, rv) = (-d.su.dot(q), -d.sv.dot(q));
        Ok(Some([
            a,
            b,
            (g * ru - f * rv) / det,
            (e * rv - f * ru) / det,
        ]))
    }

    /// The end of the geodesic of length `distance` from state `start` in `steps` equal steps of
    /// the classical Runge-Kutta rule, and its parameter direction there; refused where it
    /// leaves the box.
    fn integrate(&self, start: [f64; 4], steps: usize) -> Result<(Point2, (f64, f64))> {
        let (end, along, stopped) = self.integrate_over(start, steps, self.distance)?;
        if stopped.is_some() {
            return Err(leaves());
        }
        Ok((end, along))
    }

    /// [`Shoot::integrate`] for a geodesic of length `distance`, stopped where it leaves the box
    /// across a side that is not a periodic seam: its end there, its direction, and the length
    /// it ran where it stopped there (`None` where it ran all of `distance`). The length run is
    /// added up step by step, not read as `distance` less what is left: a short run of a long
    /// length would round away.
    fn integrate_over(
        &self,
        start: [f64; 4],
        steps: usize,
        distance: f64,
    ) -> Result<(Point2, (f64, f64), Option<f64>)> {
        #[allow(clippy::cast_precision_loss)] // at most MAX_STEPS
        let h = distance / steps as f64;
        let add = |s: [f64; 4], r: [f64; 4], f: f64| {
            let mut out = s;
            for (x, r) in out.iter_mut().zip(r) {
                *x += r * f;
            }
            out
        };
        // the state with the parameters `hold` names put back where they are held
        let pin = |mut s: [f64; 4], hold: [Option<f64>; 2]| {
            for (x, at) in s.iter_mut().zip(hold) {
                if let Some(at) = at {
                    *x = at;
                }
            }
            s
        };
        // one step, its stages and end holding the parameters [`Shoot::held`] names; `None`
        // where a stage lies outside the box
        let step = |s: [f64; 4], h: f64| -> Result<Option<[f64; 4]>> {
            let hold = self.held(s);
            let Some(k1) = self.rate(s, s)? else {
                return Ok(None);
            };
            let Some(k2) = self.rate(pin(add(s, k1, 0.5 * h), hold), s)? else {
                return Ok(None);
            };
            let Some(k3) = self.rate(pin(add(s, k2, 0.5 * h), hold), s)? else {
                return Ok(None);
            };
            let Some(k4) = self.rate(pin(add(s, k3, h), hold), s)? else {
                return Ok(None);
            };
            let mut next = s;
            for (((x, a), (b, c)), d) in next.iter_mut().zip(k1).zip(k2.into_iter().zip(k3)).zip(k4)
            {
                *x += h / 6.0 * (a + 2.0 * b + 2.0 * c + d);
            }
            Ok(Some(pin(next, hold)))
        };
        // A step across a knot line (where the surface's second derivatives jump, as at a
        // rational circle's quarters and a periodic surface's seam) is cut there and the state
        // put on the line itself, so every step reads the derivatives of one span only: the
        // rule's order holds only where the geodesic equation is smooth over the step. A knot
        // just past a step's end (up to half a step on) is reached in one longer step, so no
        // step ends a rounding's width short of a knot and reads the span behind it.
        let mut s = start;
        let mut left = distance;
        let mut ran = 0.0;
        let most = steps.saturating_mul(MAX_CUTS);
        for _ in 0..most {
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // stops on NaN too
            if !(left > CUT_MARGIN * h) {
                break;
            }
            self.poll()?;
            // on a side of the box, moving out: a geodesic from a point leaves the surface here
            // (moving out slower, its step holds it on the side: [`Shoot::held`])
            if self.stops_at_sides() && self.leaving(s, left)? {
                return self.stopped(s, ran);
            }
            let hh = h.min(left);
            // a step one of whose stages runs out of the box: an offset's geodesic leaves the
            // surface (refused); one from a point is cut where the state's own direction meets
            // the box's side (a knot line), or a knot before it
            let (next, out) = match step(s, hh)? {
                Some(next) => (next, false),
                None if !self.stops_at_sides() => return Err(leaves()),
                None => {
                    let [u, v, a, b] = s;
                    (pin([u + hh * a, v + hh * b, a, b], self.held(s)), true)
                }
            };
            let mut knot = self.first_knot(s, next, (left / hh).min(1.5))?;
            if out {
                // the side the step runs out across, where it comes before the first knot: one
                // nearer than the knots' margin (a sliver of a long step) is still cut at, as
                // only a state on the side moving out ends the geodesic
                if let Some(side) = self.side_on_way(s, next) {
                    if knot.is_none_or(|(f, _, _)| side.0 < f) {
                        knot = Some(side);
                    }
                }
            }
            if let Some((f, axis, at)) = knot {
                // where the step meets the knot: Newton's rule on the parameter along the
                // geodesic, its rate the state's own (du/ds, dv/ds)
                let mut cut = (f * hh).min(left);
                let mut part = step(s, cut)?.ok_or_else(leaves)?;
                for _ in 0..NEWTON_CUTS {
                    let (Some(x), Some(rate)) = (part.get(axis), part.get(axis + 2)) else {
                        break;
                    };
                    let fix = (at - x) / rate;
                    if !fix.is_finite() || fix == 0.0 {
                        break;
                    }
                    cut = (cut + fix).max(0.0).min(left);
                    part = step(s, cut)?.ok_or_else(leaves)?;
                }
                s = part;
                if let Some(x) = s.get_mut(axis) {
                    *x = at;
                }
                left -= cut;
                ran += cut;
            } else if out {
                return Err(leaves());
            } else {
                s = next;
                left -= hh;
                ran += hh;
            }
        }
        if left > CUT_MARGIN * h {
            if self.stops_at_sides() && self.leaving(s, left)? {
                return self.stopped(s, ran);
            }
            s = step(s, left)?.ok_or_else(leaves)?;
        }
        let [u, v, a, b] = s;
        Ok((
            self.inside(Point2::new(u, v)).ok_or_else(leaves)?,
            (a, b),
            None,
        ))
    }

    /// The end of the geodesic of length `distance` leaving the curve at its parameter `t`,
    /// square to it, to the side asked, and the curve's unit tangent in the surface carried
    /// along the geodesic to that end (the offset's own direction there, in the tangent plane at
    /// the end). The tangent leaves as `w x n` to the left (`-(w x n)` to the right) of the
    /// geodesic's direction `w`; carried along a geodesic it keeps that angle to the geodesic's
    /// direction, so at the end it is the same expression in the end's `w` and `n`.
    fn end_at(&self, t: f64) -> Result<(Point3, Vec3)> {
        let k = self.k;
        let curve = self.curve.ok_or_else(|| invalid("a station of no curve"))?;
        let c = curve
            .evaluate(k, t, 1, false, true)
            .map_err(GeodesicError::Kernel)?;
        let (Some(&p), Some(&tangent)) = (c.first(), c.get(1)) else {
            return Err(invalid("a curve's derivatives"));
        };
        let foot = self
            .surface
            .drop_point::<NoObject>(k, p, self.domain, &DropPointOptions::default())
            .map_err(GeodesicError::Kernel)?;
        if !foot.success {
            return Err(invalid(
                "a station of the curve with no foot on the surface",
            ));
        }
        let uv = foot.result_uv;
        let d = self.derivs(uv, (0.0, 0.0))?;
        let n =
            d.su.cross(d.sv)
                .unitize()
                .map_err(|_| invalid("a surface singular on the offset's way"))?;
        let along = (tangent - n * tangent.dot(n))
            .unitize()
            .map_err(|_| invalid("a curve with no tangent along the surface at a station"))?;
        let across = n
            .cross(along)
            .unitize()
            .map_err(|_| invalid("a curve with no tangent along the surface at a station"))?;
        let w = match self.side {
            Side::Left => across,
            Side::Right => -across,
        };
        let (a, b) = Self::parameter_direction(&d, w)?;
        let start = [uv.x, uv.y, a, b];
        let mut steps = FIRST_STEPS;
        let mut last = self.derivs(self.integrate(start, steps)?.0, (0.0, 0.0))?.p;
        while steps < MAX_STEPS {
            steps *= 2;
            let (end, (a, b)) = self.integrate(start, steps)?;
            // read on the spans the geodesic arrives from
            let d = self.derivs(end, (-a, -b))?;
            let next = d.p;
            if next.distance(last) <= self.settle {
                let n =
                    d.su.cross(d.sv)
                        .unitize()
                        .map_err(|_| invalid("a surface singular on the offset's way"))?;
                let w = d.su * a + d.sv * b;
                let carried = match self.side {
                    Side::Left => w.cross(n),
                    Side::Right => n.cross(w),
                }
                .unitize()
                .map_err(|_| invalid("a surface singular on the offset's way"))?;
                return Ok((next, carried));
            }
            last = next;
        }
        Err(GeodesicError::Kernel(SolidError::NotConverged {
            operation: OP,
            iterations: u32::try_from(MAX_STEPS).unwrap_or(u32::MAX),
        }))
    }
}
