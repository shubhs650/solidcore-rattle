// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::knot_lines` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::knot_lines::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::knot_lines::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::knot_lines::*;
pub(crate) use ::solidcore_geometry9::intersect::surface_drop_lib::knot_lines::*;
use crate::methods::*;

use crate::error::{ignored, Result};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::surface::surface::p1::evaluate_1st_derivatives;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;

/// Methods of [`KnotLines`] that need more than its own crate has.
pub trait KnotLinesInIntersect: Sized {
    fn of_trace(k: &Kernel, surface: &Surface, uv_domain: &Extent2d) -> Result<Self>;
    #[must_use]
    fn crossed_sorted(&self, a: Point2, b: Point2) -> Vec<(f64, KnotLine)>;
}

impl KnotLinesInIntersect for KnotLines {
    /// The lines of `surface` inside `uv_domain` where a surface/surface trace may turn a
    /// corner (module docs): those of [`KnotLines::of`]; for a surface of extrusion those
    /// of its B-spline base, from which it is evaluated; for a surface of revolution those
    /// of its base in the profile's direction (#18488).
    ///
    /// # Errors
    ///
    /// As [`KnotLines::of`], and those of making a revolution's base NURB.
    fn of_trace(k: &Kernel, surface: &Surface, uv_domain: &Extent2d) -> Result<Self> {
        match surface.kind() {
            SurfaceKind::SurfOfExtrusion(e) => Self::of_net(None, e.base(), uv_domain),
            SurfaceKind::SurfOfRevolution(r) => {
                let mut lines = Self::of_net(None, surface.analytic_base_with_nurb(k)?, uv_domain)?;
                // the sweep circle's arc ends are no lines of the surface: a line there,
                // the nearest ahead, would hide the profile's (`ahead_within_zero`); the
                // profile runs in v, or in u with `swap_uv` (`gen_dir_param_extent`)
                if r.swap_uv() {
                    lines.v.clear();
                } else {
                    lines.u.clear();
                }
                Ok(lines)
            }
            _ => Self::of(surface, uv_domain),
        }
    }

    /// All lines with `a` strictly outside parameter zero on one side and `b` strictly on the
    /// other side, sorted by ascending fraction along the straight step from `a` to `b`.
    ///
    /// A point `a` already within parameter zero of a knot line is on that line, not approaching
    /// it from the other side, so departing steps from a knot line are not clipped back onto it.
    #[must_use]
    fn crossed_sorted(&self, a: Point2, b: Point2) -> Vec<(f64, KnotLine)> {
        let mut out = Vec::new();
        for (direction, knots, from, to, zero) in [
            (SurfParamType::U, &self.u, a.x, b.x, self.zero[0]),
            (SurfParamType::V, &self.v, a.y, b.y, self.zero[1]),
        ] {
            for &knot in knots {
                let separates =
                    (from < knot - zero && knot < to) || (to < knot && knot < from - zero);
                if !separates {
                    continue;
                }
                let fraction = (knot - from) / (to - from);
                if fraction.is_finite() {
                    out.push((fraction, KnotLine { direction, knot }));
                }
            }
        }
        out.sort_by(|(fa, _), (fb, _)| fa.total_cmp(fb));
        out
    }
}
