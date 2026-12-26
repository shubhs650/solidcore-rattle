// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::clamped_sliver` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::clamped_sliver::*;

use core::cmp::Ordering;

use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::curve::line::Line;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::is_dog_leg;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::mass::enclosure::partials_over;

use super::p1::DropPt;

/// The pole flag of a span's `end` for [`is_clamped_sliver`]: `saved`'s where `end` is
/// the point restored from the trace's stack (same parameter and UV point and tangent),
/// else `end`'s own. The restore takes only the parameter, the UV data and the knot-line
/// flags, so the flag `end` carries is the last point dropped, which can be a midpoint
/// off the pole while the restored point is on it.
pub fn restored_pole(end: &DropPt, saved: &DropPt) -> Option<bool> {
    if end.t == saved.t && end.uv_pd == saved.uv_pd {
        saved.on_pole
    } else {
        end.on_pole
    }
}

/// Refine a boundary span before moving its controls if the trace
/// samples missed an excursion. Once the clamped polygon fits in
/// the UV tolerance box, leave an ordinary projection to the bounded
/// fix-up. Subdivision can keep a tangent pointing out of the domain
/// even after the whole span has collapsed. A trim with one budget may
/// also need a contained control hull for its gap enclosure. This
/// guides subdivision only. The final movement and containment checks
/// still apply, including at the short-span floor.
pub fn refine_boundary_span(
    start: &DropPt,
    end: &DropPt,
    domain: &Extent2d,
    uv_tol: Vec2,
    combined_error: bool,
) -> bool {
    let Some(points) = polygon(start, end, end.t - start.t) else {
        return false;
    };
    let [_, b, c, _] = points;
    (!domain.contains_point(b, 0.) || !domain.contains_point(c, 0.))
        && (combined_error
            || (!clamped_box_within(domain, points, uv_tol.x, uv_tol.y)
                && !super::boundary_moves::span_inside(points.map(Into::into), domain)))
}

/// The Bezier polygon `sm_AddToCurve` makes of the span from `start` to `end`, before its
/// clamp, made the same way; `None` for a span of no length.
pub fn polygon(start: &DropPt, end: &DropPt, scale: f64) -> Option<[Point2; 4]> {
    if scale.is_nan() || scale <= 0.0 || end.t.partial_cmp(&start.t) != Some(Ordering::Greater) {
        return None;
    }
    let p1 = start.uv_pd[0];
    let d1 = start.uv_pd[1] * scale;
    let p4 = end.uv_pd[0];
    let d2 = end.uv_pd[1] * scale;
    let p2 = p1 + d1 / 3.0;
    let p3 = p4 - d2 / 3.0;
    Some([p1, p2, p3, p4])
}

/// The polygon `sm_AddToCurve` makes of the span from `start` to `end` with tangent
/// scale `scale`, where it lies in `uv_domain`, so that its clamp does not move it.
pub fn polygon_in_domain(
    uv_domain: &Extent2d,
    start: &DropPt,
    end: &DropPt,
    scale: f64,
) -> Option<[Point2; 4]> {
    polygon(start, end, scale).filter(|q| q.iter().all(|&p| uv_domain.clamp_point(p) == p))
}

/// Whether `add_span_with_policy` straightens `polygon`, the span from `start` to `end`
/// (its dog-leg test, made the same way): an end on a pole, or not known to be off one,
/// with a dog-leg polygon. The straightening moves the polygon, so a stretch proved on
/// the polygon as made would not be proved on the one added.
pub fn straightened(start: &DropPt, end: &DropPt, polygon: [Point2; 4]) -> bool {
    let [p1, p2, p3, p4] = polygon;
    (start.on_pole != Some(false) || end.on_pole != Some(false))
        && is_dog_leg(p1, p2, p3, p4, 35.0, 45.0)
}
