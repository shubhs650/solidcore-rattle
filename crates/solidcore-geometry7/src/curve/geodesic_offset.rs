// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::geodesic_offset` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::curve::geodesic_offset::*;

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

/// A curve offset along a surface ([`geodesic_offset`]).
#[derive(Clone, Debug)]
pub struct GeodesicOffset {
    /// The offset, a cubic B-spline on the curve's own parameters.
    pub curve: Curve,
    /// The largest distance found, at the middle of each span, between the offset and the end
    /// of the geodesic shot from the curve there.
    pub worst: f64,
    /// The stations the offset was built through.
    pub stations: usize,
}

/// One offset's geodesics: what each shot needs.
pub struct Shoot<'a> {
    pub k: &'a Kernel,
    pub surface: &'a Surface,
    pub domain: &'a Extent2d,
    /// The surface's period along u and v over `domain` (0: not periodic).
    pub periods: (f64, f64),
    /// The surface's distinct knots along u and v, its ends included.
    pub knots: (Vec<f64>, Vec<f64>),
    /// The curve the geodesics leave (none for one geodesic from a point: [`geodesic_from`]).
    pub curve: Option<&'a Curve>,
    pub distance: f64,
    pub side: Side,
    /// How close two successive end points must lie for the integration to have settled.
    pub settle: f64,
}

impl Shoot<'_> {
    /// `uv` taken into the parameter box, across a periodic surface's seam where it runs over
    /// one; `None` where it lies outside the box (by more than `EFF_ZERO_DEG`, the tolerance
    /// [`Extent2d::contains_periodic_point`] reads a zero as).
    pub fn inside(&self, uv: Point2) -> Option<Point2> {
        let (inside, at) =
            self.domain
                .contains_periodic_point(uv, self.periods.0, self.periods.1, 0.0);
        inside.then_some(at)
    }

    /// Whether the geodesics stop where they leave the box, across a side that is not a
    /// periodic seam: one geodesic from a point does ([`geodesic_from`]: the part on the
    /// surface); an offset's may not leave it ([`geodesic_offset`]: refused).
    pub fn stops_at_sides(&self) -> bool {
        self.curve.is_none()
    }

    /// One step's poll of the caller's cancellation (the analytic evaluations a step makes
    /// take no kernel). A geodesic from a point spends the caller's fuel too, a poll a step; an
    /// offset's geodesics leave the fuel to the offset's callers, who account for it.
    pub fn poll(&self) -> Result<()> {
        let polled = if self.stops_at_sides() {
            self.k.check_cancelled(OP)
        } else {
            self.k.check_real_cancelled(OP)
        };
        polled.map_err(GeodesicError::Kernel)
    }

    /// For u and for v, the rate across a side of the box that state `s` lies on (or past),
    /// moving out across it, where the side is not a periodic seam.
    pub fn sides_out(&self, s: [f64; 4]) -> [Option<f64>; 2] {
        let [u, v, a, b] = s;
        let out = |x: f64, rate: f64, side: Extent1d, period: f64| {
            (period == 0.0 && ((x <= side.min() && rate < 0.0) || (x >= side.max() && rate > 0.0)))
                .then_some(rate.abs())
        };
        [
            out(u, a, self.domain.u_interval(), self.periods.0),
            out(v, b, self.domain.v_interval(), self.periods.1),
        ]
    }

    /// The parameters a step from state `s` holds where they are: for a geodesic from a point
    /// ([`Shoot::stops_at_sides`]) that [`Shoot::leaving`] did not stop, the parameter across
    /// each side it lies on moving out (slower than that rule stops it, so it runs along the
    /// side: its drift out over the length left is within the settling). Its stages stay on the
    /// side rather than drift past the box's tolerance and be refused. An offset's geodesics
    /// hold none (main's march).
    pub fn held(&self, s: [f64; 4]) -> [Option<f64>; 2] {
        if !self.stops_at_sides() {
            return [None, None];
        }
        let [across_u, across_v] = self.sides_out(s);
        [across_u.map(|_| s[0]), across_v.map(|_| s[1])]
    }

    /// The parameter direction `(a, b)` with `S_u a + S_v b = w`, by its normal equations.
    pub fn parameter_direction(d: &Derivs, w: Vec3) -> Result<(f64, f64)> {
        let (e, f, g) = (d.su.dot(d.su), d.su.dot(d.sv), d.sv.dot(d.sv));
        let det = e * g - f * f;
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
        if !(det > 0.0) {
            return Err(invalid("a surface singular on the offset's way"));
        }
        let (wu, wv) = (w.dot(d.su), w.dot(d.sv));
        Ok(((g * wu - f * wv) / det, (e * wv - f * wu) / det))
    }

    /// [`Shoot::integrate_over`]'s result for a geodesic stopped at state `s` on a side of the
    /// box, having run `ran`.
    pub fn stopped(&self, s: [f64; 4], ran: f64) -> Result<(Point2, (f64, f64), Option<f64>)> {
        let [u, v, a, b] = s;
        let end = self.inside(Point2::new(u, v)).ok_or_else(leaves)?;
        Ok((end, (a, b), Some(ran)))
    }

    /// The fraction of the way from state `s` to state `next` (by the parameters, linearly, at
    /// most the whole way, more than 0) where it first meets a side of the box that is not a
    /// periodic seam, moving out across it, with the side's parameter (0: u, 1: v) and value:
    /// the side a step whose stage ran out of the box crosses, however near `s` (the knots'
    /// [`CUT_MARGIN`] not applied).
    pub fn side_on_way(&self, s: [f64; 4], next: [f64; 4]) -> Option<(f64, usize, f64)> {
        let [u0, v0, _, _] = s;
        let [u1, v1, _, _] = next;
        let side = |x0: f64, x1: f64, ivl: Extent1d, period: f64| -> Option<(f64, f64)> {
            let dx = x1 - x0;
            if period > 0.0 || dx == 0.0 || !dx.is_finite() {
                return None;
            }
            let at = if dx > 0.0 { ivl.max() } else { ivl.min() };
            let f = (at - x0) / dx;
            (f > 0.0 && f <= 1.0).then_some((f, at))
        };
        let u = side(u0, u1, self.domain.u_interval(), self.periods.0).map(|(f, at)| (f, 0, at));
        let v = side(v0, v1, self.domain.v_interval(), self.periods.1).map(|(f, at)| (f, 1, at));
        match (u, v) {
            (Some(a), Some(b)) => Some(if b.0 < a.0 { b } else { a }),
            (a, b) => a.or(b),
        }
    }

    /// The fraction of the way from state `s` to state `next` (by the parameters, linearly, up
    /// to `reach` times the way) where the first knot line after `s` lies, if any, with its
    /// parameter (0: u, 1: v) and its value on the way (a periodic surface's knot a whole
    /// period on as needed); refused as [`knot_on_way`] refuses.
    pub fn first_knot(
        &self,
        s: [f64; 4],
        next: [f64; 4],
        reach: f64,
    ) -> Result<Option<(f64, usize, f64)>> {
        let [u0, v0, _, _] = s;
        let [u1, v1, _, _] = next;
        let u =
            knot_on_way(u0, u1, reach, &self.knots.0, self.periods.0)?.map(|(f, at)| (f, 0, at));
        let v =
            knot_on_way(v0, v1, reach, &self.knots.1, self.periods.1)?.map(|(f, at)| (f, 1, at));
        Ok(match (u, v) {
            (Some(a), Some(b)) => Some(if b.0 < a.0 { b } else { a }),
            (a, b) => a.or(b),
        })
    }
}
