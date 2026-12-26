// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::cone::p2::*;
pub(crate) use ::solidcore_geometry6::surface::cone::p2::*;
use crate::methods::*;

use super::Cone;
use crate::curve::curve::Curve;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_plane_intersect, line_point_distance, shell_sort_double_array,
};
use crate::geom::geom_utility::p2::{circle_plane_intersect, CurveIntersection};
use crate::geom::tol::{approx_tol3d, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::implicit;
use crate::surface::surf_of_revolution::p1::circle_direction_is_lost;

/// The sweep iso curve of `s` at `knot`; the inner `Err` is the error of a construction
/// that failed (upstream `return FALSE`; an unported dependency or a cancellation still
/// propagates as the outer error).
pub fn iso_curve(
    k: &Kernel,
    s: &BSplineSurface,
    sweep: SurfParamType,
    knot: f64,
) -> Result<std::result::Result<BSplineCurve, SolidError>> {
    match s.create_iso_parametric_curve(k, sweep, knot, IsoCurveOptions::default()) {
        Ok(iso) => Ok(Ok(iso.curve)),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        Err(e) => Ok(Err(e)),
    }
}

/// Methods of [`Cone`] that need more than its own crate has.
pub trait ConeInGeometry7: Sized {
    #[must_use]
    fn moved_parameter_gap(&self, moved: &Self, shift: f64) -> Option<f64>;
}

impl ConeInGeometry7 for Cone {
    /// Not upstream (solidcore#3472): a bound on how far `moved`'s NURB point at each parameter
    /// of this cone's NURB domain lies from this cone's NURB point there moved `shift` along
    /// its axis, read from the two NURBs alone; for [`Self::moved_along_axis_to_apex`], which
    /// builds the NURB of this cone's sweep anew and reparameterises it onto this domain, so
    /// the parameters keep their points only where this cone's NURB is the one so built (not
    /// where its arcs have other weights).
    ///
    /// PROVEN: where both NURBs share the swap, the degree and the knots of the sweep
    /// direction (exactly) and its weights (to `EFF_ZERO`, see below), and each runs the
    /// generator as one linear span (degree 1,
    /// knots `[a, a, b, b]`, `moved`'s holding this one's to `EFF_ZERO` of its span, the rows
    /// read on as lines past it) with each sweep row's two weights
    /// equal, a point at the sweep parameter `u` and generator parameter `t` is
    /// `Σ c_i(u) X_i(t)`: `c_i = N_i w_i / Σ N_j w_j` the same non-negative coefficients
    /// summing to 1 on both (weights positive), `X_i(t)` the row's Euclidean ends
    /// interpolated at `t`. So the gap `moved − (this + shift z)` is `Σ c_i D_i(t)` with
    /// `D_i(t) = X'_i(t) − X_i(t) − shift z` affine in `t`: at most the largest `|D_i|` at
    /// this cone's two generator ends. Each coordinate of a computed `D_i` is within about
    /// `30 u S` of the exact one (`u = ε / 2`, `S` the largest coordinate read: the quotients
    /// `H / w`, the interpolation's ratio, product and sums, the shift), so the largest is
    /// grown by `4 ε` of itself for the norm, by `64 ε S` and by `4 √MIN_POSITIVE` for squares
    /// that underflow.
    ///
    /// Weights a rounding apart (#31521: an arc's weight is its half angle's cosine, so a cone
    /// made between two faces and one built anew for its angles can differ in the last bits):
    /// with every ratio `w'_i / w_i` in `[1 - δ, 1 + δ]`, `c'_i / c_i` lies between
    /// `(1 - δ) / (1 + δ)` and its inverse, so `|c'_i - c_i| <= c_i 2 δ / (1 - δ)`. The gap is
    /// `Σ c_i D_i(t) + Σ (c'_i - c_i) X'_i(t)`, its second sum at most
    /// `2 δ / (1 - δ) max |X'_i(t)|`: `4 δ` of the largest is added, the rest covering its
    /// rounding (`δ` is at most `EFF_ZERO`, and grown by `ε` for the computed ratio's).
    ///
    /// `None` where any of that does not hold (also for a NURB reparameterised in another way,
    /// its sweep knots a rounding apart, or with other weights: refused, so the caller keeps its
    /// cone), the net mixes rational and plain rows, a weight is not positive, a point is 2D
    /// or a value not a number.
    #[must_use]
    fn moved_parameter_gap(&self, moved: &Self, shift: f64) -> Option<f64> {
        use crate::nurbs::math::{CPoint, NOW, NOZ};
        // (sweep degree, generator degree, sweep knots, generator knots, sweep count)
        fn split(
            n: &crate::nurbs::srf_basic::Surface,
            swap: bool,
        ) -> (usize, usize, &[f64], &[f64], usize) {
            let (p, q) = n.degrees();
            let (rows, cols, _, _) = n.array_sizes();
            if swap {
                (q, p, n.v_knots(), n.u_knots(), cols + 1)
            } else {
                (p, q, n.u_knots(), n.v_knots(), rows + 1)
            }
        }
        let swap = self.rev.swap_uv;
        let (own, net) = (self.rev.base.gw_nurb()?, moved.rev.base.gw_nurb()?);
        // (one rationality for the whole net, as its evaluation reads it)
        if moved.rev.swap_uv != swap || own.is_rational() != net.is_rational() {
            return None;
        }
        let (degree, own_gen_degree, knots, own_gen, count) = split(own, swap);
        let (moved_degree, gen_degree, moved_knots, gen, moved_count) = split(net, swap);
        // (`==` on the slices: exact, and a knot not a number is unequal)
        if degree != moved_degree
            || own_gen_degree != 1
            || gen_degree != 1
            || knots != moved_knots
            || count != moved_count
        {
            return None;
        }
        let ends = |g: &[f64]| match *g {
            [a0, a, b, b1] if a0 == a && b == b1 && a < b => Some((a, b)),
            _ => None,
        };
        let ((a, b), (a2, b2)) = (ends(own_gen)?, ends(gen)?);
        let at = |n: &crate::nurbs::srf_basic::Surface, i: usize, j: usize| {
            if swap {
                n.cpt(j, i).ok()
            } else {
                n.cpt(i, j).ok()
            }
        };
        let euclid = |c: CPoint, w: f64| Vec3::new(c.x, c.y, c.z) * (1.0 / w);
        let step = shift * self.rev.position.z_axis();
        let (mut gap, mut size) = (0.0_f64, step.x.abs().max(step.y.abs()).max(step.z.abs()));
        // how far the two nets' weights are apart, and `moved`'s rows from the origin
        let (mut spread, mut reach) = (0.0_f64, 0.0_f64);
        // this cone's generator ends on `moved`'s span, which holds them (to `EFF_ZERO`: a
        // cone that already ends at its apex is run on to it again, its end a rounding off)
        let lambda = (a - a2) / (b2 - a2);
        let mu = (b - a2) / (b2 - a2);
        if !(lambda >= -EFF_ZERO && mu <= 1.0 + EFF_ZERO) {
            return None;
        }
        for i in 0..count {
            let (o0, o1, m0, m1) = (
                at(own, i, 0)?,
                at(own, i, 1)?,
                at(net, i, 0)?,
                at(net, i, 1)?,
            );
            // (exact: the same weight on each net's two, or all four not rational with the net)
            if o0.w != o1.w
                || m0.w != m1.w
                || (o0.w == NOW) == own.is_rational()
                || (m0.w == NOW) != (o0.w == NOW)
            {
                return None;
            }
            if o0.w != m0.w {
                // (not a number refuses: `max` would drop it)
                let off = (m0.w / o0.w - 1.0).abs() + f64::EPSILON;
                if off.is_nan() || off > EFF_ZERO {
                    return None;
                }
                spread = spread.max(off);
            }
            if [o0, o1, m0, m1].iter().any(|c| c.z == NOZ) {
                return None;
            }
            let w = if o0.w == NOW { 1.0 } else { o0.w };
            if !(w > 0.0 && w.is_finite()) {
                return None;
            }
            let moved_w = if m0.w == NOW { 1.0 } else { m0.w };
            let (x0, x1) = (euclid(o0, w), euclid(o1, w));
            let (y0, y1) = (euclid(m0, moved_w), euclid(m1, moved_w));
            for (x, l) in [(x0, lambda), (x1, mu)] {
                let y = y0 + (y1 - y0) * l;
                reach = reach.max(y.length());
                let d = (y - x - step).length();
                // (not a number refuses: `max` would drop it)
                if !d.is_finite() {
                    return None;
                }
                gap = gap.max(d);
            }
            for v in [x0, x1, y0, y1] {
                size = size.max(v.x.abs().max(v.y.abs()).max(v.z.abs()));
            }
        }
        // (`4 √MIN_POSITIVE` for squares in the norm that underflow)
        let bound = gap * (1.0 + 4.0 * f64::EPSILON)
            + 64.0 * f64::EPSILON * size
            + 4.0 * spread * reach
            + 4.0 * f64::MIN_POSITIVE.sqrt();
        bound.is_finite().then_some(bound)
    }
}
