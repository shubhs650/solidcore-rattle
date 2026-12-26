// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Spans of a dropped curve that clamping into the domain collapses to a point (not
//! upstream).
//!
//! Upstream: none. The drop's span loop (`SmSurface::DropCurve`,
//! `source/SMLib/src/SmSurfaceDropLib.cpp`) adds every span it accepts with
//! `sm_AddToCurve`, which this guards.
//!
//! | Rust                       | Upstream |
//! |----------------------------|----------|
//! | [`is_clamped_sliver`]      | none     |
//! | [`is_knot_line_pole_sliver`] | none   |
//! | [`Span`], [`Span::stretch`] | none    |
//! | [`gap_within`]             | none     |
//! | `polygon_in_domain` (private) | none  |
//! | `fix_up_moves` (private)   | none     |
//! | `straightened` (private)   | none     |
//!
//! **The defect.** `sm_AddToCurve` makes a span's Bezier polygon from its Hermite data:
//! `P1 = uv(t0)`, `P2 = P1 + h uv'(t0) / 3`, `P3 = P4 - h uv'(t1) / 3`, `P4 = uv(t1)`, and
//! then clamps `P1` and `P4` into the domain only. Where a curve end lies a little outside
//! the domain (by less than the drop's tolerance), the span that covers that sliver gets
//! both ends clamped onto the boundary while `P2` and `P3` keep the unclamped tangent:
//! the span runs out of the domain and back, an S whose UV image doubles back on itself.
//! The fix-up of the flush (`sm_FixBoundaryCurves`) moves the polygon onto the boundary
//! only where the curve runs along it, so the S stays in the trim. The drop's own span
//! test does not see it: it clamps its samples into the domain before measuring them.
//!
//! **The rule here.** A span is a *clamped sliver* when
//! 1. neither end is on a pole (the pole's dog-leg straightening moves those polygons),
//! 2. a control point of its polygon lies outside the domain (the span leaves it: a span
//!    clamping never moves is a genuine piece of the trim, however short),
//! 3. the box of its four control points, each clamped into the domain, is no wider than
//!    the drop's UV tolerance in either coordinate: clamping is monotone in each
//!    coordinate and the span lies in the convex hull of its polygon, so the span clamped
//!    into the domain lies in that box (exact: the box is of the polygon `sm_AddToCurve`
//!    would emit, made by the same operations), and
//! 4. the curve piece it replaces lies in a box ([`Curve::certified_bounding_box`]) whose
//!    diagonal, rounded up, is within the drop's 3D tolerance.
//!
//! Such a span carries no trim information inside the domain: its clamped image is one
//! UV point to within the UV tolerance. The drop leaves it out where it is the first or
//! the last span of a curve, and the neighbouring span takes over its parameter range
//! ([`Span::stretch`]): the same polygon, so the span joins its neighbour at the clamped end
//! point it already had, over the neighbour's range and the sliver's. A sliver between
//! two spans is added as before, and so is a sliver whose stretched neighbour's polygon
//! leaves the domain: that neighbour has the same defect, and stretched to the curve's end
//! it would lose the flush's fix-up of the knot it shared with the sliver (the neighbours
//! of an interior knot on the boundary move onto it; those of an end knot are only
//! clamped), which can make its fold larger than the sliver's. Only a neighbour whose
//! polygon neither the clamp nor the fix-up moves takes over: its polygon lies in the
//! domain, the fix-up's tests (made the same way) leave the point next to the knot it
//! keeps where it is (`fix_up_moves`), and it is not a dog-leg polygon with an end on a
//! pole, which the straightening moves (`straightened`). Any span after a first one was
//! left out is added as before: at most one first span is left out, and a last span is left out only after another was
//! added. A clamped sliver is left out only where the trace has no bounded boundary fix-up
//! (whose budget each span added spends). A *knot-line pole sliver*
//! ([`is_knot_line_pole_sliver`]) is an analogous first or last micro-span split off at a
//! surface `C0` knot line whose UV polygon collapses inside `uv_tol_x` by `uv_tol_y` and
//! whose 3D curve piece fits in `tol_3d`; leaving it out and stretching its interior
//! neighbour (only where [`Span::stretch`] certifies the stretched span within `tol_3d`)
//! applies on bounded surfaces too, avoiding collapsed control polygons past an extended
//! surface's boundary knot.
//!
//! **The stretch enclosure.** Stretching keeps the neighbour's polygon bit for bit (its
//! tangents are scaled by the neighbour's own length, [`Span::tangent_scale`]) over the
//! longer knot range `from..to`, which reparametrises it: the point it shows at each
//! curve parameter moves. The stretched span is accepted only where its image on the
//! surface is proved within the drop's 3D tolerance of the curve at every parameter,
//! with no sampling ([`gap_within`]). With `q` the Bezier polygon's curve in UV and
//! `L = to - from`, the gap `D(tau) = S(q(tau)) - C(from + tau L)` over a piece `I` of
//! the Bezier parameter lies in the centred (mean value) form
//! `D(m) + D'(I) (I - m)`, `m` the piece's midpoint, in rounded interval arithmetic:
//! `q` and `q'` by their Bernstein forms (cut to the domain, which holds the polygon and
//! so the curve), the surface's point and first partials over a UV box from its affine
//! map (a plane) or its rational net ([`partials_over`]: a B-spline's net, the NURB a
//! cone, sphere, torus, surface of revolution or extrusion is evaluated on), and the
//! curve's point and derivative from its rational net ([`curve_derivs_over`]) or, for a
//! line, its affine map. A net with an interior knot of multiplicity above its degree
//! (where it may jump) is not enclosed, so `D` is continuous and piecewise smooth across
//! the knots of either; the derivative enclosures hold both one-sided derivatives at a
//! knot, so the form holds on every piece. The farthest point of the enclosure, rounded up,
//! bounds the gap over the piece; a piece whose bound exceeds the tolerance is bisected
//! (an explicit queue, at most [`MAX_ENCLOSURE_PIECES`] pieces). A surface or curve
//! kind with no enclosure (a procedural surface, any other curve), a box that is not
//! proved, or a proof that needs more pieces keeps the sliver: a first span is added
//! back ahead of its neighbour, and a last span is added as before, so the curve is the
//! one the trace builds without this rule. The drop's reported deviation stays the
//! trace's measure of the spans it tested. A first span left out is likewise added back
//! where no span follows it, and before the trace stops at a failing span or end point,
//! so the end shortcut and the failure record see the curve the trace built. The end
//! shortcut (a trace that walks off the domain just short of the curve's end moves the
//! last knot to the end) moves a stretched last span's end only where the stretch is
//! proved over that longer range too; else the span keeps the range it was proved on.
//! The quantity proved is the gap between the stretched span's image and the curve at
//! the same parameter (`<=` the tolerance); the drop's reported deviation stays the
//! trace's measure against the drop points.
//!
//! Deviations: not upstream (above). The centred enclosure bisects with an explicit
//! queue (no recursion) and gives up past [`MAX_ENCLOSURE_PIECES`] pieces, keeping the
//! sliver.
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::clamped_sliver::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::clamped_sliver::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::clamped_sliver::*;
use crate::methods::*;

use core::cmp::Ordering;

use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::is_dog_leg;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::mass::enclosure::partials_over;
use crate::surface::surface::p2::{Surface, SurfaceKind};

use super::p1::DropPt;

/// The closest point on a bounded plane stays at its corner exactly
/// when the displacement to the curve has a nonpositive dot product
/// with both inward axes. Bound each dot product over the entire span
/// using the derivative and the end it increases towards. Equal dropped
/// endpoints alone do not rule out an excursion back onto the face.
pub fn stays_at_corner(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    domain: &Extent2d,
    start: &DropPt,
    end: &DropPt,
) -> bool {
    let uv = start.uv_pd[0];
    let (a, b) = (domain.min(), domain.max());
    if uv != end.uv_pd[0]
        || !(uv.x == a.x || uv.x == b.x)
        || !(uv.y == a.y || uv.y == b.y)
        || !matches!(surface.kind(), SurfaceKind::Plane(_))
        || start.t.partial_cmp(&end.t) != Some(Ordering::Less)
    {
        return false;
    }
    let Some([corner, du, dv]) =
        SurfaceNet::of(k, surface).and_then(|plane| plane.partials(uv.x.into(), uv.y.into()))
    else {
        return false;
    };
    let Some(c) = CurveNet::of(curve, start.t, end.t) else {
        return false;
    };
    let Some(tangent) = c.derivative(Ivl::new(start.t, end.t)) else {
        return false;
    };
    let behind = |axis: IV3, lower: bool| {
        let inward = |v: IV3| {
            let d = v.x * axis.x + v.y * axis.y + v.z * axis.z;
            if lower {
                d
            } else {
                Ivl::new(-d.hi, -d.lo)
            }
        };
        let slope = inward(tangent);
        let at = if slope.lo >= 0. {
            c.point(end.t.into())
        } else if slope.hi <= 0. {
            c.point(start.t.into())
        } else {
            c.point(Ivl::new(start.t, end.t))
        };
        at.is_some_and(|p| inward(sub3(p, corner)).hi < 0.)
    };
    behind(du, uv.x == a.x) && behind(dv, uv.y == a.y)
}

/// Methods of [`Span`] that need more than its own crate has.
pub trait SpanInGeometry8: Sized {
    #[allow(clippy::too_many_arguments)]
    fn stretch(
        &self,
        k: &Kernel,
        surface: &Surface,
        curve: &Curve,
        uv_domain: &Extent2d,
        from: f64,
        to: f64,
        uv_tol: (f64, f64),
        tol_3d: f64,
    ) -> Result<Option<Self>>;
}

impl SpanInGeometry8 for Span {
    /// This span stretched to run over `from..to` (module docs, the stretch enclosure),
    /// where the range contains its own with one end in common, its polygon lies in
    /// `uv_domain`, the drop's flush leaves that polygon where it is (it is not one
    /// `add_span_with_policy` straightens, [`straightened`], and the fix-up with the
    /// `uv_tol` band does not move the point next to the end in common,
    /// [`fix_up_moves`]), and the image on `surface` of the stretched span is proved
    /// within `tol_3d` of `curve` at every parameter ([`gap_within`]). `None` otherwise,
    /// including where a certified box fails: the proof is then not made, and the sliver
    /// is kept, so the drop builds the curve it builds without this rule.
    ///
    /// # Errors
    ///
    /// [`SolidError::Cancelled`](crate::error::SolidError::Cancelled) when the kernel's
    /// token is cancelled during the proof.
    #[allow(clippy::too_many_arguments)] // the span, the geometry, the range and the tolerance
    fn stretch(
        &self,
        k: &Kernel,
        surface: &Surface,
        curve: &Curve,
        uv_domain: &Extent2d,
        from: f64,
        to: f64,
        uv_tol: (f64, f64),
        tol_3d: f64,
    ) -> Result<Option<Self>> {
        let one_end_common = (from == self.start.t) != (to == self.end.t);
        let contains_own = from <= self.start.t && self.end.t <= to;
        if !one_end_common || !contains_own || self.pole_polygon.is_some() {
            return Ok(None);
        }
        let Some(polygon) =
            polygon_in_domain(uv_domain, &self.start, &self.end, self.tangent_scale)
        else {
            return Ok(None);
        };
        if straightened(&self.start, &self.end, polygon) {
            return Ok(None);
        }
        let [p1, p2, p3, p4] = polygon;
        let (knot, ours) = if from == self.start.t {
            (p1, p2)
        } else {
            (p4, p3)
        };
        if fix_up_moves(uv_domain, knot, ours, uv_tol.0, uv_tol.1) {
            return Ok(None);
        }
        if !gap_within(k, surface, curve, uv_domain, polygon, from, to, tol_3d)? {
            return Ok(None);
        }
        let mut start = self.start;
        let mut end = self.end;
        start.t = from;
        end.t = to;
        Ok(Some(Self {
            start,
            end,
            tangent_scale: self.tangent_scale,
            pole_polygon: None,
            stretched: true,
        }))
    }
}

/// Methods of [`SurfaceNet`] that need more than its own crate has.
pub trait SurfaceNetInGeometry8: Sized {
    fn of(k: &Kernel, surface: &Surface) -> Option<Self>;
}

impl SurfaceNetInGeometry8 for SurfaceNet {
    /// The enclosure of `surface`: a plane's map; the net of a B-spline, and the NURB of a
    /// cone, sphere, torus, surface of revolution or extrusion (the net the surface is
    /// evaluated on, as [`Surface::certified_bounding_box`] takes it); `None` for any
    /// other kind or a surface with a procedural definition (evaluated exactly, not on its
    /// net).
    fn of(k: &Kernel, surface: &Surface) -> Option<Self> {
        if surface.procedural_definition().is_some() {
            return None;
        }
        if let SurfaceKind::Plane(plane) = surface.kind() {
            let (su, sv) = (plane.uv_scale().x, plane.uv_scale().y);
            Some(Self::Plane {
                o: plane.position().origin(),
                x: plane.position().x_axis(),
                y: plane.position().y_axis(),
                scale: (su, sv),
            })
        } else {
            use crate::surface::surface::exact_pieces::{
                exact_nurbs_surface, exact_nurbs_surface_data,
            };
            let b = exact_nurbs_surface(k, surface).ok()??;
            Self::continuous(exact_nurbs_surface_data(&b).ok()?)
        }
    }
}

/// Whether the cubic Bezier `polygon` in UV, run over `from..to`, has its image on
/// `surface` within `tol_3d` of `curve` at every parameter, proved with no sampling
/// (module docs, the stretch enclosure). `false` where the surface or curve kind has no
/// enclosure, a piece's partials are not proved, or the proof needs more than
/// [`MAX_ENCLOSURE_PIECES`] pieces. A box that is not proved (an enclosure's error, a
/// NaN, a piece outside the domain) fails the proof; the kernel's cancel token is polled
/// at every piece.
///
/// # Errors
///
/// [`SolidError::Cancelled`](crate::error::SolidError::Cancelled) when the token is
/// cancelled.
#[allow(clippy::too_many_arguments)] // the geometry, the polygon, the range and the tolerance
pub fn gap_within(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv_domain: &Extent2d,
    polygon: [Point2; 4],
    from: f64,
    to: f64,
    tol_3d: f64,
) -> Result<bool> {
    Ok(
        gap_bound(k, surface, curve, uv_domain, polygon, from, to, tol_3d)?
            .upper()
            .is_some(),
    )
}

/// A boundary intersection has one spatial budget. Even if all quarter
/// checks pass, the normal offset and lateral error can peak together
/// between them. Only a proved violation calls for a smaller step here, so the search
/// stops after [`MAX_SEARCH_PIECES`]: finishing the proof of a fit would change nothing.
pub fn span_exceeds_budget(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    domain: &Extent2d,
    start: &DropPt,
    end: &DropPt,
    tol: f64,
) -> Result<bool> {
    let Some(points) = polygon_in_domain(domain, start, end, end.t - start.t) else {
        return Ok(false);
    };
    let range = (start.t, end.t);
    let gap = enclose_gap(
        k,
        surface,
        curve,
        domain,
        points,
        range,
        tol,
        MAX_SEARCH_PIECES,
    )?;
    Ok(gap == SpanGap::Outside)
}

/// The largest proved gap across the pieces of a span, if every piece is within
/// the tolerance. The caller can use the remainder to budget later changes.
#[allow(clippy::too_many_arguments)] // the geometry, the polygon, the range and the tolerance
pub fn gap_bound(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv_domain: &Extent2d,
    polygon: [Point2; 4],
    from: f64,
    to: f64,
    tol_3d: f64,
) -> Result<SpanGap> {
    let range = (from, to);
    enclose_gap(
        k,
        surface,
        curve,
        uv_domain,
        polygon,
        range,
        tol_3d,
        MAX_ENCLOSURE_PIECES,
    )
}

/// The enclosure of [`gap_bound`], given up as [`SpanGap::Unknown`] past `max_pieces`.
#[allow(clippy::too_many_arguments)] // the geometry, the polygon, the range and the limits
pub fn enclose_gap(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv_domain: &Extent2d,
    polygon: [Point2; 4],
    (from, to): (f64, f64),
    tol_3d: f64,
    max_pieces: usize,
) -> Result<SpanGap> {
    if from.partial_cmp(&to) != Some(Ordering::Less)
        || !from.is_finite()
        || !to.is_finite()
        || tol_3d.partial_cmp(&0.0) != Some(Ordering::Greater)
    {
        return Ok(SpanGap::Unknown);
    }
    if !polygon.iter().all(|p| p.x.is_finite() && p.y.is_finite()) {
        return Ok(SpanGap::Unknown);
    }
    let Some(net) = SurfaceNet::of(k, surface) else {
        return Ok(SpanGap::Unknown);
    };
    let Some(cn) = CurveNet::of(curve, from, to) else {
        return Ok(SpanGap::Unknown);
    };
    let (d_lo, d_hi) = (uv_domain.min(), uv_domain.max());
    let length = Ivl::from(to) - Ivl::from(from);
    // the gap D(tau) = S(q(tau)) - C(from + tau (to - from)) over a piece [a, b] of the
    // Bezier parameter lies in D(m) + D'([a, b]) ([a, b] - m), m = (a + b) / 2 (the mean
    // value form; D is continuous and piecewise smooth across the knots of either)
    let gap_over = |a: f64, b: f64| -> Option<(f64, f64)> {
        let piece = Ivl::new(a, b);
        let m = 0.5 * (a + b);
        let ([u, v], [du, dv]) = bezier(polygon, piece);
        let (u, v) = (cut(u, d_lo.x, d_hi.x)?, cut(v, d_lo.y, d_hi.y)?);
        let [_, su, sv] = net.partials(u, v)?;
        let t = cut(Ivl::from(from) + piece * length, from, to)?;
        let dc = scale3(cn.derivative(t)?, length);
        let slope = sub3(add3(scale3(su, du), scale3(sv, dv)), dc);
        let ([um, vm], _) = bezier(polygon, Ivl::from(m));
        let (um, vm) = (cut(um, d_lo.x, d_hi.x)?, cut(vm, d_lo.y, d_hi.y)?);
        let [sm, _, _] = net.partials(um, vm)?;
        let tm = cut(Ivl::from(from) + Ivl::from(m) * length, from, to)?;
        let cm = cn.point(tm)?;
        let offset = piece - Ivl::from(m);
        let centre = sub3(sm, cm);
        let bound = norm_up(add3(centre, scale3(slope, offset)));
        let lower = super::boundary_moves::norm_down(centre);
        bound.is_finite().then_some((lower, bound))
    };
    // Visit siblings before descending. An endpoint exactly at the
    // tolerance can use up the piece budget without ever resolving,
    // hiding a proved violation in another part of the span.
    let mut todo = std::collections::VecDeque::from([(0.0_f64, 1.0_f64)]);
    let mut pieces = 0usize;
    let mut max_gap = 0.0_f64;
    while let Some((a, b)) = todo.pop_front() {
        k.check_cancelled(GAP_OP)?;
        pieces += 1;
        if pieces > max_pieces {
            return Ok(SpanGap::Unknown);
        }
        if let Some((lower, upper)) = gap_over(a, b) {
            if lower > tol_3d {
                return Ok(SpanGap::Outside);
            }
            if upper <= tol_3d {
                max_gap = max_gap.max(upper);
                continue;
            }
        }
        let mid = 0.5 * (a + b);
        if !(a < mid && mid < b) {
            return Ok(SpanGap::Unknown);
        }
        todo.push_back((a, mid));
        todo.push_back((mid, b));
    }
    Ok(SpanGap::Within(max_gap))
}
