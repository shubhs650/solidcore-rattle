// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Keeps a dropped UV curve inside its domain without moving it off its 3D curve by more
//! than the tolerance the drop has left: a certified form of the boundary fix-up of
//! [`super::p1::fix_boundary_curves`] (not upstream).
//!
//! Upstream: `sm_FixBoundaryCurves` (`source/SMLib/src/SmSurfaceDropLib.cpp`), which this
//! replaces where the surface is a B-spline, a surface of extrusion, or an offset of one.
//!
//! | Rust                            | Upstream               |
//! |---------------------------------|------------------------|
//! | [`fix_boundary_curves_bounded`] | `sm_FixBoundaryCurves` |
//! | [`MoveBound`]                   | none                   |
//!
//! **The defect.** `sm_FixBoundaryCurves` moves both control-polygon neighbours of an
//! interior knot point within the UV tolerance of a domain boundary onto the knot's
//! coordinate, however far they are from it. For a curve running along the boundary that
//! makes it an exact isoline. A curve that only reaches the boundary at a shallow angle is
//! flattened onto it over a whole span instead. That happened to the mated crease edge of
//! the `HoodCorner` sheet thickened by 2 (tangency-labs/solidcraft#15282): it runs into the
//! corner of each face's shrunk surface, and its UV trims came out 4.5e-4 off the 3D curve
//! at a 2e-5 tolerance. Where the drop's own tangent fix-up (`FixBoundaryTangents`) had
//! zeroed the cross-boundary tangent of the short last span only, the flattening was what
//! kept the polygon collinear through the knot.
//!
//! **When it applies.** Upstream's fix-up is made first. It is kept as it is where every
//! span it moved is proved within the budget (below), and the largest of those bounds is
//! reported ([`MoveBound::spent`]) for the drop to add to the deviation it returns: no
//! move is kept unbounded or uncounted. Where the trace already accepted a short span over
//! the tolerance (a negative budget), no move can bring the curve back within it, and the
//! drop already reports a deviation over the tolerance: upstream's fix-up is then kept
//! where every span it moved is proved at all, and that bound is counted the same way, so
//! the reported deviation still bounds the curve. Otherwise the rule below replaces it; for the
//! `HoodCorner` crease the flattened span moved 4.5e-4 at a 2e-5 tolerance. The kernel's
//! cancel token is polled between spans and before each enclosure.
//!
//! **The rule here.** A polygon holding a number that is not finite, or a domain that is
//! empty or not a number, is refused. Then:
//! 1. knot points outside the domain are snapped onto it, and the inner neighbour of an end
//!    knot point on a boundary is clamped into the domain, as upstream does;
//! 2. at an interior knot point within the UV tolerance of a boundary, in the coordinate
//!    across it, upstream's move (both neighbours onto the knot's coordinate: an exact
//!    isoline, collinear through the knot) is made when its bound fits what is left of the
//!    budget of both spans — except where the knot lies strictly inside the domain and both
//!    neighbours, brought into the domain as step 5 brings them (in both coordinates, along
//!    themselves), lie strictly on opposite sides of the knot (an oblique monotone crossing,
//!    which flattening would bend into an S-cusp);
//! 3. otherwise the polygon is made collinear through the knot again, C1 with the knots'
//!    spacing (`(B - K) h_prev = (K - A) h_next` in that coordinate), by moving one
//!    neighbour onto the line through the knot and the other neighbour: the one of the two
//!    choices that stays in the domain and fits the budget, the smaller bound first, and
//!    neither where it would make the polygon turn more through the knot than it does
//!    (tangency-labs/solidcraft#26766: a polygon that is collinear there with legs not in
//!    the knots' ratio, as a trim that took a short end span out of the 3D curve leaves
//!    it, is G1 as it is, and spacing one coordinate by the knots bends it), shrink its leg
//!    to nothing (its span would have no derivative at the knot), or bend its span's other
//!    end, where that leaves its knot along the boundary, into a cusp-scale curve (that
//!    knot's handles did not move, so no later check can restore them);
//! 4. otherwise neither neighbour moves for the collinearity;
//! 5. every control point still outside the domain is brought into it, so the curve (in the
//!    convex hull of its control points) lies in the domain, as upstream's moves left it: an
//!    interior knot point's handle is shortened towards the knot point along itself, so the
//!    stored tangent must keep its direction. A change to either axis can tighten the
//!    bend at the opposite end of the span. All other points are clamped;
//! 6. check both ends of each edited span. Even an exact contact can
//!    acquire a tight bend when flattened. A repair must not introduce
//!    one. A terminal clamp must also avoid tightening an existing bend.
//!    Then prove the total move against the traced polygon span by span.
//!    Every accepted edit must fit the budget. A negative budget signals
//!    that the trace accepted a short span over tolerance. When neither
//!    repair succeeds, keep the original only if every traced span is
//!    proved inside and the shared proposal either failed its geometry
//!    check or only shortened steep crossings. An unchanged span costs
//!    nothing. The drop adds the largest accepted bound ([`MoveBound::spent`])
//!    to the deviation it returns.
//!
//! **The bound.** Moving control point `P_j` of a cubic Bezier span by `delta_j` moves its
//! UV point at `t` by at most `sum_j b_j |delta_j|`, `b_j = max B_j` (1 for the ends, 4/9
//! inside). The drop's deviation is measured on the traced span with points outside the
//! domain clamped into it (`DropPt::test_span_accuracy`), so the moved span `c'` is compared
//! with the clamped traced span `clamp(c)`: both lie in the domain and in the bounding box
//! `X` of the old and new control points, so the segment between their points lies in
//! `X` intersected with the domain, and clamping does not lengthen a distance (the
//! domain is convex):
//! `|S(c'(t)) - S(clamp(c(t)))| <= sup |S_u| sum_j b_j |du_j| + sup |S_v| sum_j b_j |dv_j|`,
//! suprema over that box. They come from the B-spline net's first partials enclosed in
//! rounded interval arithmetic ([`crate::mass::enclosure::partials_over`]); for an offset
//! `S + d n` of a net (the drop runs on offset faces before they are made B-splines),
//! `|d| |N_axis| / |N|` is added (`N = S_u x S_v`; `n_axis` is `N_axis` less its part
//! along `n`, over `|N|`), from the net's second partials with `|N|` proved positive, and
//! only over the net's own domain and over boxes holding no C0 knot of the net inside
//! them (the normal jumps across one). A surface, or an offset's base, that carries a
//! procedural definition is evaluated exactly, not through its net, so it has no bound.
//! Its drop instead preserves the traced Hermite jets and proves the whole UV control
//! polygon inside the domain (`p2::BoundaryPolicy::Preserve`, #17016); it never uses an
//! unbounded boundary flattening. The budget is the drop's 3D tolerance less the largest
//! deviation it measured while tracing (that deviation is sampled, as upstream's span test
//! samples it; only the moves are bounded).
//!
//! Not bounded: the straightening of a dog-leg span that starts or ends on a pole
//! (`sm_AddToCurve`'s pole fix-up, upstream code in
//! [`super::p2::add_to_curve_bounded`]) moves the span before the polygon is fixed up
//! here, and its move is not part of the bound.
//!
//! Deviations: not upstream (above). Used for B-spline surfaces, surfaces of extrusion,
//! and offsets of them; other nonprocedural surfaces keep upstream's
//! [`super::p1::fix_boundary_curves`].

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::Point3;
use crate::mass::enclosure::partials_over;
use crate::surface::surface::exact_pieces::exact_nurbs_surface_data;

use super::p1::propose_boundary_curves;
use core::cell::Cell;

pub const OP: &str = "intersect::surface_drop_lib::fix_boundary_curves_bounded";

/// A repair replaces the whole polygon. Reject a mismatch before writing
/// even the common prefix, including when restoring an earlier proposal.
pub fn copy_polygon(output: &mut [Point3], input: &[Point3]) -> Result<()> {
    if output.len() != input.len() {
        return Err(SolidError::intersect(
            "intersect::surface_drop_lib::copy_polygon",
            IntersectFailure::PointCountNotTaken { given: input.len() },
        ));
    }
    output.copy_from_slice(input);
    Ok(())
}

/// The bounded fix could not certify a move, including invalid input at
/// the last flush. Neither a seam split nor a fallback may discard it.
pub fn refused_move(error: &SolidError) -> bool {
    matches!(
        error.intersect_failure(),
        Some(
            IntersectFailure::MoveNotProved { .. }
                | IntersectFailure::NotFinite
                | IntersectFailure::EmptyDomain
        )
    )
}

/// A failed projection proof is different from finding no curve. Neither
/// the base tracer nor a coincident-face merge can use a partial boundary.
#[must_use]
pub fn refused_projection(e: &SolidError) -> bool {
    refused_move(e)
        || matches!(
            e.intersect_failure(),
            Some(IntersectFailure::UvPolygonNotInDomain | IntersectFailure::BoundaryFixRefused)
        )
}

/// The largest Bernstein basis value of an interior control point of a cubic Bezier span
/// (`B_1(1/3) = B_2(2/3) = 4/9`), rounded up.
pub fn interior_basis_max() -> f64 {
    round_up(4.0 / 9.0)
}

/// Why [`MoveBound::speed_over_or_why`] proves no bound over a box.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpeedRefusal {
    /// The box runs past the domain of an offset's net (or is empty).
    PastNet,
    /// The box holds a knot line of an offset's net where the net is only C0 (its normal may
    /// jump there).
    C0Knot,
    /// A knot line in the box parts the offset's net: a knot past the degree's multiplicity
    /// whose two rows there are not one ([`MoveBound::speed_over_across_knots`]).
    KnotParts,
    /// A weight of the rows about a knot line in the box is not positive.
    KnotWeights,
    /// The net's legs across a knot line in the box are in no positive ratio: it turns there.
    KnotTurns,
    /// The offset's jump across the knot lines in the box, as proved, is not under the
    /// budget (the net is G1 there only to more than rounding).
    KnotJump,
    /// The net's partials are not proved over the box (its weights not proved positive, or a
    /// bound not finite).
    PartialsUnproved,
    /// An offset's `|S_u x S_v|` is not proved positive over the box.
    NormalUnproved,
}

pub type IV3 = V3<Ivl>;

/// An upper bound of `|v|`, rounding included.
pub fn norm_up(v: IV3) -> f64 {
    let (x, y, z) = (v.x.mag(), v.y.mag(), v.z.mag());
    round_up(round_up(round_up(x * x + y * y) + z * z).sqrt())
}

/// A lower bound of `|v|`, rounding included (0 where a component's enclosure holds 0
/// in every component).
pub fn norm_down(v: IV3) -> f64 {
    let sq = |c: Ivl| {
        if c.lo > 0.0 {
            round_down(c.lo * c.lo)
        } else if c.hi < 0.0 {
            round_down(c.hi * c.hi)
        } else {
            0.0
        }
    };
    let s = round_down(round_down(sq(v.x) + sq(v.y)) + sq(v.z));
    if s > 0.0 {
        round_down(s.sqrt())
    } else {
        0.0
    }
}

pub fn cross(a: IV3, b: IV3) -> IV3 {
    V3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

/// Whether a knot of multiplicity at least `degree` (the surface is only C0 across it)
/// lies strictly inside `i`. A degree-0 or non-finite knot vector counts as one.
pub fn has_c0_knot_inside(knots: &[f64], degree: usize, i: Ivl) -> bool {
    if degree == 0 {
        return true;
    }
    let mut run = 0usize;
    let mut last = f64::NAN;
    for &k in knots {
        if !k.is_finite() {
            return true;
        }
        run = if k == last { run + 1 } else { 1 };
        last = k;
        if run >= degree && i.lo < k && k < i.hi {
            return true;
        }
    }
    false
}

/// The distinct inner knots (not the knot vector's first or last value: the net's domain ends)
/// of multiplicity at least `degree` strictly inside `(lo, hi)`, in order (the lines
/// [`has_c0_knot_inside`] finds inside the net's domain).
pub fn c0_lines_inside(knots: &[f64], degree: usize, lo: f64, hi: f64) -> Vec<f64> {
    let (Some(&first), Some(&end)) = (knots.first(), knots.last()) else {
        return Vec::new();
    };
    let mut out: Vec<f64> = Vec::new();
    let mut run = 0usize;
    let mut last = f64::NAN;
    for &k in knots {
        run = if k == last { run + 1 } else { 1 };
        last = k;
        if run == degree.max(1) && lo < k && k < hi && first < k && k < end {
            out.push(k);
        }
    }
    out
}

pub fn plus(a: IV3, b: IV3) -> IV3 {
    V3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}

/// Maximum midpoint splits in [`MoveBound::span_bound_within`].
pub const MAX_SPAN_BOUND_SPLITS: usize = 32;

/// Maximum bisection depth in [`MoveBound::span_bound_within`].
pub const MAX_SPAN_BOUND_DEPTH: u8 = 10;

/// Outward-rounded midpoint `(a + b) / 2`.
fn ivl_mid(a: Ivl, b: Ivl) -> Ivl {
    (a + b).mul_f64(0.5)
}

/// Outward-rounded de Casteljau midpoint split of a cubic Bezier coordinate.
pub fn split_cubic_ivl(c: [Ivl; 4]) -> ([Ivl; 4], [Ivl; 4]) {
    let q0 = c[0];
    let q1 = ivl_mid(c[0], c[1]);
    let q2 = ivl_mid(c[1], c[2]);
    let q3 = ivl_mid(c[2], c[3]);
    let r1 = ivl_mid(q1, q2);
    let r2 = ivl_mid(q2, q3);
    let s = ivl_mid(r1, r2);
    ([q0, q1, r1, s], [s, r2, q3, c[3]])
}

/// Hull of four intervals.
pub fn hull4(c: [Ivl; 4]) -> Ivl {
    c[0].hull(c[1]).hull(c[2]).hull(c[3])
}

/// Monotone clamp of an interval into `[lo, hi]` without panicking on unordered or NaN bounds.
pub fn clamp_ivl(x: Ivl, lo: f64, hi: f64) -> Ivl {
    let clamp_scalar = |v: f64| {
        if v < lo {
            lo
        } else if v > hi {
            hi
        } else {
            v
        }
    };
    Ivl::new(clamp_scalar(x.lo), clamp_scalar(x.hi))
}

/// Upper bound on `|new(t) - clamp(old(t))|` (or `|new(t) - old(t)|` when `new` is not known to
/// lie inside the domain) for one coordinate of a cubic Bezier sub-span.
pub fn coord_move_bound(
    old: [Ivl; 4],
    new: [Ivl; 4],
    clamped_old: Ivl,
    clamped_new: Ivl,
    new_in_dom: bool,
) -> Option<f64> {
    let interior = interior_basis_max();
    let b_max: [f64; 4] = [1.0, interior, interior, 1.0];
    let mut sum = 0.0_f64;
    let mut max_d = 0.0_f64;
    for ((&o, &n), b) in old.iter().zip(&new).zip(b_max) {
        let d = if o.lo == o.hi && n.lo == n.hi && o.lo == n.lo {
            0.0
        } else {
            (n - o).mag()
        };
        if !d.is_finite() {
            return None;
        }
        if d > max_d {
            max_d = d;
        }
        if d != 0.0 {
            sum = round_up(sum + round_up(b * d));
        }
    }
    if !(sum.is_finite() && max_d.is_finite()) {
        return None;
    }
    let mut best = sum.min(max_d);
    if new_in_dom {
        let clamped_diff = if clamped_old.lo == clamped_old.hi
            && clamped_new.lo == clamped_new.hi
            && clamped_old.lo == clamped_new.lo
        {
            0.0
        } else {
            (clamped_new - clamped_old).mag()
        };
        if !clamped_diff.is_finite() {
            return None;
        }
        best = best.min(clamped_diff);
    }
    Some(best)
}

/// One parameter axis of a UV point (`x` = u, `y` = v).
#[derive(Clone, Copy)]
pub enum Axis {
    U,
    V,
}

/// A knot can move even if neither handle may be projected.
/// Report that edit to the caller of either boundary fix-up.
pub fn clamp_uv(p: &mut Point3, dom: &Extent2d) -> bool {
    let before = (p.x, p.y);
    p.x = dom.u_interval().clamp_value(p.x);
    p.y = dom.v_interval().clamp_value(p.y);
    (p.x, p.y) != before
}

pub fn coord(p: Point3, axis: Axis) -> f64 {
    match axis {
        Axis::U => p.x,
        Axis::V => p.y,
    }
}

pub fn with_coord(mut p: Point3, axis: Axis, c: f64) -> Point3 {
    match axis {
        Axis::U => p.x = c,
        Axis::V => p.y = c,
    }
    p
}

/// Both legs must travel at least as far along the boundary as across it.
pub fn runs_along([a, knot, b]: [Point3; 3], axis: Axis) -> bool {
    let along = match axis {
        Axis::U => Axis::V,
        Axis::V => Axis::U,
    };
    [a, b].into_iter().all(|p| {
        (coord(p, axis) - coord(knot, axis)).abs()
            <= super::p1::RUNS_ALONG * (coord(p, along) - coord(knot, along)).abs()
    })
}

/// An interior knot point's handle `p` brought within `[lo, hi]` across `axis`, the polygon's
/// tangent at the knot point `k_pt` keeping its direction: a handle past a bound is shortened
/// towards `k_pt` along itself until it is on that bound (moving its coordinate across alone
/// turns the tangent, a corner where the curve was smooth). Its coordinate along stays between
/// the knot point's and its own. A knot point on that bound leaves no shorter handle, and the
/// handle is put on the bound, as an exact boundary contact is flattened. A handle within the
/// bounds, or whose coordinate across is not a number, is returned as it is.
/// The flag says whether a shortening kept its direction. A later
/// projection may deliberately replace the rounded component.
pub(super) fn handle_into(
    p: Point3,
    k_pt: Point3,
    axis: Axis,
    (lo, hi): (f64, f64),
) -> (Point3, bool) {
    let c = coord(p, axis);
    let bound = if c < lo {
        lo
    } else if c > hi {
        hi
    } else {
        return (p, true);
    };
    let kc = coord(k_pt, axis);
    // the fraction of the handle kept: in (0, 1) for a knot point strictly inside
    let s = (bound - kc) / (c - kc);
    let on = with_coord(p, axis, bound);
    let q = if s > 0.0 && s < 1.0 {
        let along = match axis {
            Axis::U => Axis::V,
            Axis::V => Axis::U,
        };
        let (ka, pa) = (coord(k_pt, along), coord(p, along));
        let a = Extent1d::from_min_max(ka, pa).clamp_value(ka + s * (pa - ka));
        with_coord(on, along, a)
    } else {
        on
    };
    (q, kc == bound || same_direction(p, k_pt, q))
}

/// An interior knot point's handle `p` brought into `dom` in both coordinates, its tangent at
/// `k_pt` keeping its direction: [`handle_into`] across u, then across v from that handle (which
/// stays inside u, between it and `k_pt`). A handle outside both is shortened by the smaller of
/// the two fractions, onto the nearer bound; a knot point on a bound the handle is past puts it
/// on that bound, as [`handle_into`] does.
pub fn handle_into_domain(p: Point3, k_pt: Point3, dom: &Extent2d) -> (Point3, bool) {
    let (lo, hi) = (dom.min(), dom.max());
    let (q, u) = handle_into(p, k_pt, Axis::U, (lo.x, hi.x));
    let (r, v) = handle_into(q, k_pt, Axis::V, (lo.y, hi.y));
    (r, u && v)
}

/// The hull usually decides. A curve can also touch the boundary
/// between knots with both inner controls outside the domain.
pub fn coordinate_inside(points: [f64; 4], lo: f64, hi: f64) -> bool {
    use crate::surface::bspline_coincide::cubic_at_least;
    points.iter().all(|v| v.is_finite())
        && cubic_at_least(points, lo)
        && cubic_at_least(points.map(|v| -v), -hi)
}

/// A short handle can lose a component when added to a much larger knot
/// coordinate. Compare the stored directions, even for subnormal lengths.
fn same_direction(before: Point3, knot: Point3, after: Point3) -> bool {
    use crate::math::{det, EFF_ZERO_RAD};
    let angle = |p: Point3| det::atan2(p.y - knot.y, p.x - knot.x);
    let turn = (angle(before) - angle(after)).abs();
    turn.min(core::f64::consts::TAU - turn) < EFF_ZERO_RAD
}

/// Prove the curve is inside, even if its control polygon is not.
pub fn span_inside(span: [Point3; 4], dom: &Extent2d) -> bool {
    let (lo, hi) = (dom.min(), dom.max());
    coordinate_inside(span.map(|p| p.x), lo.x, hi.x)
        && coordinate_inside(span.map(|p| p.y), lo.y, hi.y)
}

/// Whether projecting the handles onto the line through the knot
/// would reverse the tangent or bend a crossing into a cusp-scale curve.
///
/// Keep the displacement estimate `3 d² / (2 |kc - a|)` for a handle at `a` moved across
/// to the knot at `kc`. Also check the bend left at the knot. In a cubic `[_, p, a, k]`
/// after flattening, the tangent runs along the boundary at speed `3 d`, and the second
/// derivative across it is `6 (p - kc)`. The radius there is `3 d² / (2 |p - kc|)`, half
/// the estimate on a straight crossing. Here `d` is the handle's length along the boundary.
/// Compare both radii with the same fraction of the domain extent as before.
///
/// The neighbours are judged as they are kept where they are not flattened: brought into the
/// domain in both coordinates along themselves ([`handle_into_domain`]). Judged as given, a
/// neighbour outside the domain would fail the in-domain test and be flattened, its tangent
/// lost (at a corner, one the other axis' pass shortened onto its own bound only is still
/// outside this one).
///
/// Test #13 measures that radius on the surface, not in (u, v): a move across of `c` is
/// `L_across c` there and a step along of `d` is `L_along d` (`L` the parameter's speed), so
/// the induced radius is `L_along^2 / L_across` times the one in (u, v) and the cusp scale
/// `L_along` times. Where the surface is faster across the knot's coordinate than along it the
/// (u, v) estimate overstates the radius by `L_across / L_along`, which the drop's UV
/// tolerances give: `uv_tol = approx_tol_3d / (L + 1)` per parameter, so `ratio` is
/// `uv_tol_along / uv_tol_across`. The cusp scale is widened by that ratio only on a strongly
/// uneven surface ([`uneven_widening`]); everywhere else the (u, v) estimate stands as upstream.
///
/// On such a surface a knot where one side already lies on the knot's coordinate (`a == kc` or
/// `b == kc`: a span that arrives along the boundary, its tangent across zeroed by
/// [`super::p1::DropPt::fix_boundary_tangents`]) and the other side crosses away from it does
/// not turn back either: that is the corner the drop puts on a C0 knot line of the surface,
/// where the span leaving the line takes the other side's tangent. Only the crossing side can
/// then induce the radius.
pub fn flattening_would_cusp(
    [prev, left, k_pt, right, next]: [Point3; 5],
    axis: Axis,
    dom: &Extent2d,
    (uv_tol_x, uv_tol_y): (f64, f64),
) -> bool {
    // A handle directly across the boundary loses its entire
    // tangent when projected, even if the other leg points forward.
    if [left, right]
        .into_iter()
        .any(|h| collapses_leg(h, k_pt, axis, coord(k_pt, axis)))
    {
        return true;
    }
    let [a_pt, b_pt] = [left, right].map(|p| handle_into_domain(p, k_pt, dom).0);
    let (lo, hi) = (dom.min(), dom.max());
    let (l, h, along_axis) = match axis {
        Axis::U => (lo.x, hi.x, Axis::V),
        Axis::V => (lo.y, hi.y, Axis::U),
    };
    // Flattening leaves only the along-boundary component of each
    // tangent. If both handles lie on the same side of the knot, those
    // tangents would point in opposite directions, even at an exact contact.
    let [start, at, end] = [left, k_pt, right].map(|p| coord(p, along_axis));
    if at < start.min(end) || at > start.max(end) {
        return true;
    }
    let Some(scale) = cusp_scale(axis, dom, (uv_tol_x, uv_tol_y)) else {
        return false;
    };
    let (a, kc, b) = (coord(a_pt, axis), coord(k_pt, axis), coord(b_pt, axis));
    let widen = match axis {
        Axis::U => uneven_widening(uv_tol_y, uv_tol_x),
        Axis::V => uneven_widening(uv_tol_x, uv_tol_y),
    };
    // A flat side (`a == kc` or `b == kc`) counts as not turning back only on a strongly
    // uneven surface (the corner below); elsewhere the crossing must be strict, as upstream.
    let turn = (kc - a) * (b - kc);
    let not_turning_back = if widen.is_some() {
        turn >= 0.0
    } else {
        turn > 0.0
    };
    let monotone_in_domain =
        l < kc && kc < h && l <= a && a <= h && l <= b && b <= h && not_turning_back;
    if !monotone_in_domain {
        return false;
    }
    let along = |p| coord(k_pt, along_axis) - coord(p, along_axis);
    let tight = |d: f64, c: f64| bends_tightly(d, kc - c, scale);
    // The estimate compares with keeping the clipped handles. The proposed flat
    // span uses the original along coordinate. Only judge ends that would move.
    let bends =
        |handle, other| coord(handle, axis) != kc && tight(along(handle), coord(other, axis));
    tight(along(a_pt), a) || tight(along(b_pt), b) || bends(left, prev) || bends(right, next)
}

/// The radius under which [`flattening_would_cusp`] counts a bend across `axis` as a cusp:
/// `1e-4` of the domain's extent along the boundary, widened on a strongly uneven surface
/// ([`uneven_widening`]); `None` where that extent is not finite and positive.
fn cusp_scale(axis: Axis, dom: &Extent2d, (uv_tol_x, uv_tol_y): (f64, f64)) -> Option<f64> {
    let (lo, hi) = (dom.min(), dom.max());
    let (along_dom, widen) = match axis {
        Axis::U => (hi.y - lo.y, uneven_widening(uv_tol_y, uv_tol_x)),
        Axis::V => (hi.x - lo.x, uneven_widening(uv_tol_x, uv_tol_y)),
    };
    let scale = along_dom * 1e-4 * widen.unwrap_or(1.0);
    (along_dom.is_finite() && along_dom > 0.0).then_some(scale)
}

/// Whether a cubic leaving a knot along the boundary by `d`, its next control point `offset`
/// across from the knot, bends there with a radius `3 d² / (2 |offset|)` under `scale`.
fn bends_tightly(d: f64, offset: f64, scale: f64) -> bool {
    3.0 * d * d < 2.0 * offset.abs() * scale
}

/// Whether moving a handle of a knot point across `axis` to `c` shrinks a leg that has a
/// length to nothing: its span would have no derivative at `k_pt`, a turn [`turns_more`]
/// cannot compare.
pub fn collapses_leg(handle: Point3, k_pt: Point3, axis: Axis, c: f64) -> bool {
    let moved = with_coord(handle, axis, c);
    (moved.x, moved.y) == (k_pt.x, k_pt.y) && (handle.x, handle.y) != (k_pt.x, k_pt.y)
}

/// A cubic leaves its end along d = B - A. Its radius there is
/// 3 |d|² / (2 h), where h is C's distance from that tangent line.
/// Measure one leg in the existing U and V cusp scales so that the
/// axis-aligned cases reduce to the same test as `bends_tightly`.
/// Return the cusp scale divided by the end radius. Values above one
/// indicate tight bends. A stationary end is checked separately.
fn end_bend([a, b, c]: [Point3; 3], dom: &Extent2d, uv_tol: (f64, f64)) -> f64 {
    use crate::math::det;
    let scaled = |axis, d: f64| {
        if d == 0. {
            0.
        } else {
            cusp_scale(axis, dom, uv_tol).map_or(f64::INFINITY, |s| d / s)
        }
    };
    let (x, y) = (b.x - a.x, b.y - a.y);
    let len = det::hypot(x, y);
    if len == 0. {
        return 0.;
    }
    let height = ((x / len) * (c.y - a.y) - (y / len) * (c.x - a.x)).abs();
    (height / len) / (1.5 * det::hypot(scaled(Axis::V, x), scaled(Axis::U, y)))
}

/// Reject a lost tangent or a new tight bend. With `guard_tightening`,
/// compare already-tight bends against the whole traced leg as well.
pub fn invalid_end(
    before: [Point3; 3],
    after: [Point3; 3],
    guard_tightening: bool,
    dom: &Extent2d,
    uv_tol: (f64, f64),
) -> bool {
    if before == after {
        return false;
    }
    let [a, b, _] = after;
    if (b.x, b.y) == (a.x, a.y) {
        return (before[0].x, before[0].y) != (before[1].x, before[1].y);
    }
    let bend = |points| end_bend(points, dom, uv_tol);
    let next = bend(after);
    if next <= 1.0 {
        return false;
    }
    // Clipping or flattening the tangent alone can cross the limit.
    // Terminal clamps and shorter spacing edits must also avoid
    // tightening a bend that was already below the radius limit.
    let traced = bend(before);
    if guard_tightening || traced <= 1.0 {
        return next > traced;
    }
    // Interior crossings may already bend tightly. Keep the traced
    // direction through the knot and isolate the far pole's effect.
    let prior = bend([a, b, before[2]]);
    next > prior && (a.x == b.x || a.y == b.y || prior <= 1.0)
}

/// The next knot can move the far handle of a span we just flattened.
/// Check the resulting polygon against the crossing we would keep. Restoring
/// the traced handles can affect only the adjacent knots. Step back one to
/// recheck the preceding span. Each restoration removes one flattening.
/// Returns false if the clipped crossing cannot keep its direction.
pub fn check_flattenings(
    polygon: &mut [Point3],
    traced: &[Point3],
    dom: &Extent2d,
    uv_tol: (f64, f64),
) -> bool {
    let mut i = 3;
    while let Some([prev, left, knot, right, next]) = polygon.get_mut(i - 2..=i + 2) {
        let Some([a, _, b]) = traced.get(i - 1..=i + 1) else {
            break;
        };
        let [(a, kept_a), (b, kept_b)] = [*a, *b].map(|p| handle_into_domain(p, *knot, dom));
        let unsafe_flat = |axis| {
            let c = coord(*knot, axis);
            coord(*left, axis) == c
                && coord(*right, axis) == c
                && (coord(a, axis) != c || coord(b, axis) != c)
                && flattening_would_cusp(
                    [
                        *prev,
                        with_coord(*left, axis, coord(a, axis)),
                        *knot,
                        with_coord(*right, axis, coord(b, axis)),
                        *next,
                    ],
                    axis,
                    dom,
                    uv_tol,
                )
        };
        if unsafe_flat(Axis::U) || unsafe_flat(Axis::V) {
            if !kept_a || !kept_b {
                return false;
            }
            *left = a;
            *right = b;
            i = (i - 3).max(3);
        } else {
            i += 3;
        }
    }
    true
}

/// Least `uv_tol_along / uv_tol_across` at which the boundary fix-ups measure their cusp guard
/// on the surface instead of in (u, v). The drop's UV tolerances are `approx_tol_3d / (L + 1)`
/// per parameter (`L` its speed), so the ratio is how much faster the surface is across a
/// boundary than along it. Below this the (u, v) estimate is close enough and ordinary drops
/// keep upstream's flattening exactly; T-5017's shell faces run at 24.
pub(super) const UNEVEN_SURFACE_RATIO: f64 = 4.0;

/// The factor a boundary fix-up widens its cusp scale by, `tol_along / tol_across`, when that
/// reaches [`UNEVEN_SURFACE_RATIO`]; `None` (keep the (u, v) estimate) otherwise.
pub fn uneven_widening(tol_along: f64, tol_across: f64) -> Option<f64> {
    let ratio = tol_along / tol_across;
    (ratio.is_finite() && ratio >= UNEVEN_SURFACE_RATIO).then_some(ratio)
}

/// The four control points of span `s`.
pub fn span_of(poly: &[Point3], s: usize) -> Option<[Point3; 4]> {
    match poly.get(3 * s..3 * s + 4) {
        Some(&[a, b, c, d]) => Some([a, b, c, d]),
        _ => None,
    }
}

/// The turn of the UV polygon through the knot point `k_pt`, from its leg `a_pt -> k_pt`
/// to its leg `k_pt -> b_pt`, as `(|cross|, dot)` of the two legs: the turn's sine and
/// cosine times the legs' lengths. A leg of no length gives `(0, 0)`.
pub fn turn_through(a_pt: Point3, k_pt: Point3, b_pt: Point3) -> (f64, f64) {
    let (ax, ay) = (k_pt.x - a_pt.x, k_pt.y - a_pt.y);
    let (bx, by) = (b_pt.x - k_pt.x, b_pt.y - k_pt.y);
    ((ax * by - ay * bx).abs(), ax * bx + ay * by)
}

/// Whether the turn `new` is a larger angle than the turn `old` (each as
/// [`turn_through`] gives it, an angle in `[0, pi]`): the sign of the sine of their
/// difference, `sin(new) cos(old) - cos(new) sin(old)`, which the legs' lengths scale by
/// a positive number. A turn with a leg of no length is no larger and no smaller.
pub fn turns_more(new: (f64, f64), old: (f64, f64)) -> bool {
    new.0 * old.1 - new.1 * old.0 > 0.0
}
