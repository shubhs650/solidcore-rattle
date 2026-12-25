// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::curved_strip` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::curve::curve::p2::Curve;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::solution_array::SolutionObject;
use crate::intersect::curve_class::p1::CurveInterval;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::nurbs_crv::{is_clamped, nonempty_spans};
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::nurbs::srf_tool::p1::{extract_patch, snap as patch_snap};
use crate::query::curve_surface_gap::curve_uv_gap_bound;
use crate::surface::implicit::{off_surface_bound, AnalyticSupport, Implicit};
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::uv_copy_3d;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::EntityRef;

use super::coincident_strip::FacePairIntersection;

pub const OP: &str = "boolean::topology_intersector::curved_strip::drop_strip_crossings";

/// The active probe run's perturbations ([`crate::kernel::StripProbeRun`]): what is added
/// to the strip's bound, the curve's gap and N's piece's gap, and whether a synthetic
/// event lies on N's piece. None outside the crate's unit tests.
#[cfg(feature = "test-support")]
pub fn perturbed(k: &Kernel) -> ([f64; 3], bool) {
    k.strip_probe
        .lock()
        .ok()
        .and_then(|p| p.active)
        .map_or(([0.0; 3], false), |r| (r.extra, r.event_on_n))
}

/// See the test build's version: no perturbation. Outside the crate's unit tests this is
/// identically `([0.0; 3], false)`, so every use of it is a no-op there: `x + 0.0` and
/// `x − 0.0` are `x` for the finite values it meets, and the synthetic event is
/// `false && …`.
#[cfg(not(feature = "test-support"))]
pub fn perturbed(_k: &Kernel) -> ([f64; 3], bool) {
    ([0.0; 3], false)
}

/// Where two intervals of a run meet: the edge of A both classify the point on (as
/// classified, not yet read on A's B-rep), and its parameters there as each reads it.
#[derive(Clone, Copy)]
pub struct Junction<O> {
    pub edge: O,
    pub t: [f64; 2],
}

/// The most intervals one run joins.
pub const MAX_RUN: usize = 4;

/// Where interval `a` of a curve meets the next one `b` on face A, when they are one run
/// (module docs): `a` ends where `b` starts, at the same parameter, both ends classified on
/// one edge, and `b` runs inside the face. `None` otherwise.
pub fn run_junction<O: ClassObject + PartialEq + 'static>(
    a: &CurveInterval<O>,
    b: &CurveInterval<O>,
) -> Option<Junction<O>> {
    let on_edge = |c: &PointClassification<O>| {
        (c.point_class() == PointClassType::Edge)
            .then(|| c.object())
            .flatten()
    };
    let (ea, eb) = (on_edge(&a.end)?, on_edge(&b.start)?);
    let joined = a.interval.max().to_bits() == b.interval.min().to_bits()
        && ea == eb
        && b.mid.point_class() == PointClassType::Face;
    joined.then_some(Junction {
        edge: ea,
        t: [a.end.t_param(), b.start.t_param()],
    })
}

/// Face A: its B-rep and id, its surface, the surface's net and the net's certified
/// distance from the surface `ε`.
pub struct FaceA<'b> {
    pub b: &'b Brep,
    pub fa: FaceId,
    pub surface: &'b Surface,
    pub net: BSplineSurface,
    pub net_bound: f64,
}

/// Where an interval's end lies on A's B-rep: on an edge at its parameter, at a vertex,
/// or elsewhere (another B-rep, a face, nothing).
#[derive(Clone, Copy, Debug)]
pub enum EndOn {
    Edge(EdgeId, f64),
    Vertex(VertexId),
    Elsewhere,
}

/// [`EndOn`] of a point classification read on A's B-rep `b`.
pub fn end_on<O: ClassObject + 'static>(
    brep: &impl ClassGeometry<O>,
    b: &Brep,
    end: &PointClassification<O>,
) -> EndOn {
    match end.point_class() {
        PointClassType::Edge => match end.object().and_then(|o| edge_of(brep, b, o)) {
            Some(e) => EndOn::Edge(e, end.t_param()),
            None => EndOn::Elsewhere,
        },
        PointClassType::Vertex => match end.object().and_then(|o| vertex_of(brep, b, o)) {
            Some(x) => EndOn::Vertex(x),
            None => EndOn::Elsewhere,
        },
        _ => EndOn::Elsewhere,
    }
}

/// Whether an interval end `at` is an event on N's certified `piece` other than at V: on
/// edge `n` at a parameter inside `piece` (its ends included; a parameter that is not a
/// number counts as inside), or at N's end `w` away from V (parameter `tw`) when `piece`
/// reaches `tw`. An end at V itself is E's end, kept as an event by the drop.
pub fn event_in_piece(
    at: EndOn,
    n: EdgeId,
    v: VertexId,
    w: Option<VertexId>,
    tw: f64,
    piece: Extent1d,
) -> bool {
    let inside = |t: f64| !(t < piece.min() || t > piece.max());
    match at {
        EndOn::Edge(e, t) => e == n && inside(t),
        EndOn::Vertex(x) => x != v && Some(x) == w && inside(tw),
        EndOn::Elsewhere => false,
    }
}

/// Which end of an edge running from `start` to `end` is the vertex `v`: `Some(true)` at
/// its start, `Some(false)` at its end; `None` when neither is, or both are (a closed
/// edge, whose two pieces either may be the strip's).
pub fn end_at(start: Option<VertexId>, end: Option<VertexId>, v: VertexId) -> Option<bool> {
    match (start == Some(v), end == Some(v)) {
        (true, false) => Some(true),
        (false, true) => Some(false),
        _ => None,
    }
}

/// The box closing the junction of two pieces whose ends' boxes are `a` and `b` and whose
/// UV points there are `pa` and `pb` (one 3D point): the box of both boxes, which holds
/// the segment between the points. `None` when the points are half the net's `domain` or
/// more apart in u or in v, or are not numbers: across a periodic seam they are a period
/// apart, and the segment is not the strip's boundary.
pub fn junction(
    a: Extent2d,
    b: Extent2d,
    pa: Point2,
    pb: Point2,
    domain: &Extent2d,
) -> Option<Extent2d> {
    let (lo, hi) = (domain.min(), domain.max());
    let near =
        (pa.x - pb.x).abs() < 0.5 * (hi.x - lo.x) && (pa.y - pb.y).abs() < 0.5 * (hi.y - lo.y);
    near.then(|| union(a, b))
}

/// The UV point of a UV curve or trim at `t`.
pub fn uv_at(k: &Kernel, uv: &Curve, t: f64) -> Result<Point2> {
    let q = uv.evaluate_point(k, t)?;
    Ok(Point2::new(q.x, q.y))
}

/// Whether `bound` plus the net's `net_bound`, grown by its roundings, is within `reach`
/// (not a number is not within).
fn within(bound: f64, net_bound: f64, reach: f64) -> bool {
    (bound + net_bound) * (1.0 + 4.0 * f64::EPSILON) <= reach
}

/// Whether the 3D curve `curve` lies within `reach` of A's surface at its UV curve `uv`'s
/// points over `range`: [`curve_uv_gap_bound`] against A's net, plus the net's bound.
/// Either curve not a B-spline (or a kind derived from one), or a gap not enclosed, is
/// not within.
pub fn gap_within(
    k: &Kernel,
    a: &FaceA<'_>,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    reach: f64,
    floor: f64,
) -> Result<bool> {
    let (Some(c), Some(w)) = (curve.b_spline_base(), uv.b_spline_base()) else {
        return Ok(false);
    };
    let Some(gap) = curve_uv_gap_bound(k, c, w, a.surface, range, floor)? else {
        return Ok(false);
    };
    Ok(within(gap, a.net_bound, reach))
}

/// The number of equal parameter pieces each boundary piece's hull is taken over, and of
/// equal slabs in u the strip is enclosed over.
const PIECES: u32 = 32;

/// The most pieces [`piece_boxes`] halves, over all of one curve's pieces.
const MAX_SPLITS: u32 = 64;

/// The boxes of the hulls of `uv` over [`PIECES`] equal pieces of `ivl` in parameter
/// order, each widened by its points' errors: every point of `uv` over `ivl` lies in one.
/// The hulls are those of a 3D copy of `uv` ([`uv_copy_3d`]: its `u` and `v` at the same
/// parameters), so a UV curve kept 2D has them too. A piece whose box reaches past the
/// net's `domain` ([`inside_domain`]) is halved, and its halves' boxes taken in its place,
/// at most [`MAX_SPLITS`] times: the hull of a shorter piece lies closer to the curve, so a
/// curve inside the domain whose control polygon reaches past it (a UV curve bending
/// sharply at its end on the domain's edge) gets boxes inside it. The boxes still hold
/// every point of `uv` over `ivl` and stay in parameter order. `None` when a hull cannot be
/// taken or is not finite.
///
/// # Errors
///
/// Those of the copy.
pub fn piece_boxes(uv: &Curve, ivl: Extent1d, domain: &Extent2d) -> Result<Option<Vec<Extent2d>>> {
    let (lo, hi) = (ivl.min(), ivl.max());
    if !(lo <= hi && lo.is_finite() && hi.is_finite()) {
        return Ok(None);
    }
    let Some(uv) = uv_copy_3d(uv)? else {
        return Ok(None);
    };
    Ok(hull_boxes(&uv, lo, hi, domain))
}

/// [`piece_boxes`] of the 3D copy `uv` over `[lo, hi]`.
fn hull_boxes(uv: &Curve, lo: f64, hi: f64, domain: &Extent2d) -> Option<Vec<Extent2d>> {
    let mut boxes = Vec::new();
    let mut splits = MAX_SPLITS;
    let mut a = lo;
    for i in 1..=PIECES {
        // (the last piece ends at `hi` exactly: the pieces cover the interval)
        let b = if i == PIECES {
            hi
        } else {
            lo + (hi - lo) * (f64::from(i) / f64::from(PIECES))
        };
        let b = b.max(a);
        // (the pieces still to box, the next one last: the boxes keep parameter order)
        let mut pending = vec![(a, b)];
        while let Some((p, q)) = pending.pop() {
            let piece = hull_box(uv, p, q)?;
            let m = 0.5 * (p + q);
            if splits > 0 && !inside_domain(&piece, domain) && p < m && m < q {
                splits -= 1;
                pending.push((m, q));
                pending.push((p, m));
            } else {
                boxes.push(piece);
            }
        }
        a = b;
    }
    Some(boxes)
}

/// The box of the hull of the 3D copy `uv` over `[a, b]`, widened by its points' errors;
/// `None` when the hull cannot be taken or is not finite.
fn hull_box(uv: &Curve, a: f64, b: f64) -> Option<Extent2d> {
    let mut piece = Extent2d::new();
    for (q, err) in uv.piece_hull_points(&Extent1d::from_min_max(a, b))? {
        if !(q.x.is_finite() && q.y.is_finite() && err.is_finite()) {
            return None;
        }
        piece.add_point(Point2::new(q.x - err, q.y - err));
        piece.add_point(Point2::new(q.x + err, q.y + err));
    }
    (piece.min().x <= piece.max().x).then_some(piece)
}

/// Whether `box_uv` lies in the net's natural `domain` within the extraction's snapping (it
/// snaps a bound to a knot within 1e-8: [`net_cut`] widens past it).
fn inside_domain(box_uv: &Extent2d, domain: &Extent2d) -> bool {
    let widen = |a: f64| 2.0e-8 * (1.0 + a.abs());
    let (n_lo, n_hi) = (domain.min(), domain.max());
    let (lo, hi) = (box_uv.min(), box_uv.max());
    n_lo.x - widen(n_lo.x) <= lo.x
        && n_lo.y - widen(n_lo.y) <= lo.y
        && hi.x <= n_hi.x + widen(n_hi.x)
        && hi.y <= n_hi.y + widen(n_hi.y)
}

/// The boxes at a piece's two ends: (at its parameter's start, at its end) when
/// `start_first`, else swapped.
pub fn ends(boxes: &[Extent2d], start_first: bool) -> (Extent2d, Extent2d) {
    let first = boxes.first().copied().unwrap_or_default();
    let last = boxes.last().copied().unwrap_or_default();
    if start_first {
        (first, last)
    } else {
        (last, first)
    }
}

/// The box of two boxes: it holds every segment between their points (where two pieces'
/// ends meet across a gap).
fn union(a: Extent2d, b: Extent2d) -> Extent2d {
    let mut u = a;
    u.add_point(b.min());
    u.add_point(b.max());
    u
}

/// The strip cut into [`PIECES`] equal slabs of the boxes' span in u, each the slab times
/// the span in v of the boxes meeting it (`None` for a slab no box meets). A vertical
/// line through the strip meets it between points of its boundary on that line, and each
/// such point lies in a box meeting the slab, so the strip over a slab lies in its box.
fn slabs(boxes: &[Extent2d]) -> Vec<Option<Extent2d>> {
    let mut span = Extent2d::new();
    for bx in boxes {
        span.add_point(bx.min());
        span.add_point(bx.max());
    }
    let (u0, u1) = (span.min().x, span.max().x);
    let mut out = Vec::new();
    let mut a = u0;
    for i in 1..=PIECES {
        let b = if i == PIECES {
            u1
        } else {
            u0 + (u1 - u0) * (f64::from(i) / f64::from(PIECES))
        };
        let b = b.max(a);
        let mut v: Option<(f64, f64)> = None;
        for bx in boxes {
            if bx.min().x <= b && a <= bx.max().x {
                let (lo, hi) = v.unwrap_or_else(|| (bx.min().y, bx.max().y));
                v = Some((lo.min(bx.min().y), hi.max(bx.max().y)));
            }
        }
        out.push(v.map(|(lo, hi)| Extent2d::from_bounds(a, lo, b, hi)));
        a = b;
    }
    out
}

/// Whether A's net plus its bound `net_bound` lies within `tol` of B's surface
/// (`implicit`) over the strip whose boundary lies in `boxes` (module docs): every slab
/// of [`slabs`] meets a box, lies in the net's domain, and its sub-patch's
/// [`off_surface_bound`] plus `net_bound`, grown by its roundings, is within `tol`.
///
/// # Errors
///
/// Cancellation (polled at every slab).
pub fn strip_within(
    k: &Kernel,
    net: &BSplineSurface,
    net_bound: f64,
    boxes: &[Extent2d],
    implicit: &Implicit,
    tol: f64,
) -> Result<bool> {
    let mut worst = 0.0_f64;
    for slab in slabs(boxes) {
        k.check_cancelled(OP)?;
        let Some(slab) = slab else {
            return Ok(false);
        };
        let Some(bound) = net_bound_over(net, &slab, implicit) else {
            return Ok(false);
        };
        worst = worst.max(bound);
        if !within(worst, net_bound, tol) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The most edges a chain E ([`Strip::beside`]) runs along.
pub const MAX_CHAIN: usize = 8;

/// A chain of edges E the strip may lie beside: its edges from the curve's end at E,
/// the vertex X it starts at (on the first edge's side away from the chain), its end V
/// away from the curve's end at E, the curve's far end, the curve's parameters at its
/// two ends (at E first), and the first edge's parameter at the curve's end on it when
/// that end lies on it rather than at X, or the edge N0 of A at X (not in the chain) and
/// its parameter when that end lies on N0 instead.
#[derive(Clone)]
pub struct Candidate {
    pub chain: Vec<EdgeId>,
    pub x: VertexId,
    pub v: VertexId,
    pub far: Far,
    pub t: [f64; 2],
    pub e_at_x: Option<f64>,
    pub near: Option<(EdgeId, f64)>,
}

/// The piece of a side edge N of A ([`Strip::side_piece`]) from its end at the chain to
/// the curve's end on it: the box and UV point at each of its two ends, the boxes of the
/// piece, and its 3D curve, trim, range and tolerance (for its gap).
pub struct Side<'b> {
    pub at_end: (Extent2d, Point2),
    pub at_curve: (Extent2d, Point2),
    pub boxes: Vec<Extent2d>,
    pub gap: (&'b Curve, &'b Curve, [f64; 2], f64),
    pub junctions: usize,
}

/// Where the curve's end at E lies: at a vertex X (an end of the candidate E), or on the
/// edge E at E's parameter. The second is the classification of a curve that runs
/// within the tolerance of E from E's end and leaves it: the curve's interval in A then
/// starts where it leaves E, on E.
#[derive(Clone, Copy)]
pub enum XOn {
    Vertex(VertexId),
    Edge(EdgeId, f64),
}

/// Where the curve ends away from E: on A's boundary edge N at N's parameter, or at a
/// vertex.
#[derive(Clone, Copy)]
pub enum Far {
    Edge(EdgeId, f64),
    Vertex(VertexId),
}

/// A's net and its certified distance `ε` from A's surface: a B-spline surface is its own
/// net, `ε` the bound of the definition it is kept as the net of (a round's, a corner's, a
/// draft's, a section blend's or a sweep's) or 0 for a plain one; a procedural blend its
/// net with the net's bound. `None` for every other kind, and for a bound that is not a
/// finite number at least 0.
pub fn net_of(surface: &Surface) -> Option<(BSplineSurface, f64)> {
    let net = match surface.kind() {
        SurfaceKind::BSpline(b) => b,
        SurfaceKind::ProceduralBlend(pb) => pb.net(),
        _ => return None,
    };
    let bound = match surface.procedural_definition() {
        Some(definition) => definition.bound(),
        None if matches!(surface.kind(), SurfaceKind::BSpline(_)) => 0.0,
        // (a procedural blend always has its definition)
        None => return None,
    };
    // (`clone` fixes the knots up, which can move near-coincident ones: the net certified
    // is the face's own)
    (bound >= 0.0 && bound.is_finite()).then(|| (net.clone_exact(), bound))
}

/// The bound of [`off_surface_bound`] over the net's sub-patch covering `box_uv`: the
/// net's knots in u and in v must be finite and non-decreasing (each knot insertion's
/// ratio then lies in `[0, 1]`, as the rounding count assumes) and clamped with end
/// multiplicity exactly `d + 1` (the extraction takes the net as clamped: on an unclamped
/// net its patch at an end on the valid domain's end knot is not A, and above `d + 1` A's
/// point at the domain end is a control point the cut drops), the box
/// must lie in the net's domain within the extraction's snapping (a box past it would
/// hold points of no face, or of the surface across a seam), and the sub-patch is
/// extracted over the box widened by that snapping and must cover the box; else `None`.
///
/// The sub-patch is A's own surface over its domain, by construction: it is cut by
/// [`extract_patch`] from A's NURB directly, its ends first snapped here as the extraction
/// would, and refused unless each snapped end is a fixed point of that snap (so the
/// extraction's snap moves nothing and no reparametrisation rescales or shifts its knots;
/// where A has knots closer than the snapping, a second snap could move an end to an
/// earlier knot and shift the patch off A), and it is never passed through a knot fixup (`copy_sub_patch` and
/// `from_gw_nurb` spread knots closer than 1.2e-8 without moving the control points, a
/// different surface the bound would not count). Its knots must then be bit-equal to A's
/// inside its domain and its ends the snapped box's, else `None`.
///
/// A bound that cannot be made is `None` too, a refusal: the drop is then not decided and
/// the pair goes down today's path (an interior knot of multiplicity `d + 1` makes the
/// Bézier decomposition fail, and that must not fail the boolean).
pub fn net_bound_over(net: &BSplineSurface, box_uv: &Extent2d, implicit: &Implicit) -> Option<f64> {
    let cut = net_cut(net, box_uv)?;
    // (borrowed: no knot fixup)
    off_surface_bound(&BSplineSurface::from_nurb(cut, true), implicit, net)
        .ok()
        .flatten()
}

/// [`net_bound_over`]'s sub-patch of `net` covering `box_uv`, its knots `net`'s own;
/// `None` where there is none, and for a net whose knots do not meet
/// [`net_bound_over`]'s conditions (unclamped, non-monotone, non-finite, or an end
/// multiplicity other than `d + 1`).
pub fn net_cut(net: &BSplineSurface, box_uv: &Extent2d) -> Option<NurbSurface> {
    let nurb = net.gw_nurb()?;
    let natural = net.natural_uv_domain();
    let (n_lo, n_hi) = (natural.min(), natural.max());
    // (the extraction snaps a bound to a knot within 1e-8: widen past it, and check)
    let widen = |a: f64| 2.0e-8 * (1.0 + a.abs());
    let (lo, hi) = (box_uv.min(), box_uv.max());
    if !inside_domain(box_uv, &natural) {
        return None;
    }
    // (A's points are its surface's over its domain: the box is cut to the domain, the
    // hulls' errors may reach past it)
    let (lo, hi) = (
        Point2::new(lo.x.max(n_lo.x), lo.y.max(n_lo.y)),
        Point2::new(hi.x.min(n_hi.x), hi.y.min(n_hi.y)),
    );
    if !(lo.x <= hi.x && lo.y <= hi.y) {
        return None;
    }
    let (_, _, r, s) = nurb.array_sizes();
    let uk = nurb.u_knots().get(..=r)?;
    let vk = nurb.v_knots().get(..=s)?;
    // the extraction takes the net as clamped: at an end on `k_p` or `k_{r-p}` of an
    // unclamped net its patch is not A (its domain `[k_0, k_r]` is wider than the valid
    // `[k_p, k_{r-p}]` too), so only clamped nets are cut, as `srf_piece_box` requires
    let (p, q) = nurb.degrees();
    if !is_clamped(uk, p) || !is_clamped(vk, q) {
        return None;
    }
    // and as a net of finite, non-decreasing knots (each insertion's ratio in [0, 1], as
    // the rounding count assumes) whose ends have multiplicity exactly `d + 1` (a first
    // or last point with no support is still A's point at the domain end, and the cut
    // would drop it), else no cut
    if !knots_fit_a_cut(uk, p, nurb.n()) || !knots_fit_a_cut(vk, q, nurb.m()) {
        return None;
    }
    // the widened box in the domain (as `copy_sub_patch` cut it), each end snapped as
    // `extract_patch` snaps it: to the first of the knots `0..r` within its tolerance
    let snap = |x: f64, knots: &[f64]| {
        let mut x = x;
        let _ = patch_snap(
            &mut x,
            knots,
            isize::try_from(knots.len().saturating_sub(1)).unwrap_or(0),
        );
        x
    };
    let rect = Rectangle {
        ul: snap((lo.x - widen(lo.x)).max(n_lo.x), uk),
        ur: snap((hi.x + widen(hi.x)).min(n_hi.x), uk),
        vb: snap((lo.y - widen(lo.y)).max(n_lo.y), vk),
        vt: snap((hi.y + widen(hi.y)).min(n_hi.y), vk),
    };
    // the extraction snaps each end again: only where that snap is the identity is its
    // patch A over `rect` (a knot within the tolerance of a snapped end would move it,
    // and the reparametrisation back to `rect` would shift the patch off A)
    let fixed = snap(rect.ul, uk) == rect.ul
        && snap(rect.ur, uk) == rect.ur
        && snap(rect.vb, vk) == rect.vb
        && snap(rect.vt, vk) == rect.vt;
    if !fixed {
        return None;
    }
    let cut = extract_patch(nurb, rect).ok()?;
    let (_, _, cr, cs) = cut.array_sizes();
    let (p, q) = cut.degrees();
    let own = knots_are_nets(cut.u_knots().get(..=cr)?, uk, p, rect.ul, rect.ur)
        && knots_are_nets(cut.v_knots().get(..=cs)?, vk, q, rect.vb, rect.vt);
    let covers = rect.ul <= lo.x && rect.vb <= lo.y && hi.x <= rect.ur && hi.y <= rect.vt;
    (own && covers).then_some(cut)
}

/// Whether a clamped knot vector of degree `d` with last control index `n` can be cut:
/// `n + d + 2` finite, non-decreasing knots ([`nonempty_spans`], as `srf_piece_box`
/// requires) whose first and last values occur exactly `d + 1` times, and whose range
/// `last − first` is finite (each insertion's ratio divides by a span: an overflowing one
/// is infinite and the ratio 0, a cut that is not the net's).
fn knots_fit_a_cut(knots: &[f64], d: usize, n: usize) -> bool {
    let len = knots.len();
    let simple_end = |i: Option<usize>| {
        i.and_then(|i| Some((knots.get(i)?, knots.get(i.checked_add(1)?)?)))
            .is_some_and(|(a, b)| a < b)
    };
    let finite_range = match (knots.first(), knots.last()) {
        (Some(&a), Some(&b)) => (b - a).is_finite(),
        _ => false,
    };
    nonempty_spans(knots, d, n).is_some()
        && finite_range
        && simple_end(Some(d))
        && simple_end(len.checked_sub(d.saturating_add(2)))
}

/// Whether the knots `cut` of a patch of degree `d` cut from a net with knots `net` over
/// `[a, b]` are the net's own: `d + 1` of `a`, the net's knots strictly between `a` and
/// `b` bit for bit, and `d + 1` of `b`.
fn knots_are_nets(cut: &[f64], net: &[f64], d: usize, a: f64, b: f64) -> bool {
    let ends = d.saturating_add(1);
    let Some(inner) = cut.len().checked_sub(ends) else {
        return false;
    };
    let (Some(head), Some(tail), Some(mid)) = (
        cut.get(..ends),
        cut.get(inner..),
        cut.get(ends.min(inner)..inner),
    ) else {
        return false;
    };
    inner >= ends
        && head.iter().all(|&k| k == a)
        && tail.iter().all(|&k| k == b)
        && mid
            .iter()
            .copied()
            .eq(net.iter().copied().filter(|&k| a < k && k < b))
}

/// Whether edge `e`'s UV trim `trim` on `surface` meets the edge at parameter `t`: at an
/// end of the edge's interval it meets the end's vertex within `tol` plus the vertex's
/// tolerance (the edge's curve and its trims each end within that of the vertex), inside
/// the interval the edge's curve within `tol` plus the edge's tolerance. A cheap filter
/// before the certified gap ([`gap_within`]).
///
/// # Errors
///
/// Those of the topology walk and of the evaluations.
pub fn trim_meets(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    surface: &Surface,
    trim: &Curve,
    t: f64,
    tol: f64,
) -> Result<bool> {
    let rec = b.edge(e)?;
    let (Some(curve), ivl, edge_tol) = (rec.curve.as_ref(), rec.interval, rec.tolerance) else {
        return Ok(false);
    };
    let end = if t == ivl.min() {
        edge::start_vertex(b, e)?
    } else if t == ivl.max() {
        edge::end_vertex(b, e)?
    } else {
        None
    };
    match end {
        Some(v) => uv_meets(
            k,
            surface,
            trim,
            t,
            vertex::point(b, v)?,
            tol + vertex::tolerance(b, v)?,
        ),
        None => uv_meets(
            k,
            surface,
            trim,
            t,
            curve.evaluate_point(k, t)?,
            tol + edge_tol,
        ),
    }
}

/// Whether the surface's point at `uv_curve(t)` lies within `reach` of `p`.
pub fn uv_meets(
    k: &Kernel,
    surface: &Surface,
    uv_curve: &Curve,
    t: f64,
    p: Point3,
    reach: f64,
) -> Result<bool> {
    let q = uv_curve.evaluate_point(k, t)?;
    let s = surface.evaluate_point(k, Point2::new(q.x, q.y))?;
    Ok(s.distance(p) <= reach)
}

/// Whether a curve interval can be a strip's curve on its face: it runs inside the face
/// and one of its ends is a vertex or on an edge (the end at E).
pub fn shape_fits<O: ClassObject + 'static>(ivl: &CurveInterval<O>) -> bool {
    let on_boundary = |c: &PointClassification<O>| {
        matches!(
            c.point_class(),
            PointClassType::Vertex | PointClassType::Edge
        )
    };
    ivl.mid.point_class() == PointClassType::Face
        && (on_boundary(&ivl.start) || on_boundary(&ivl.end))
}

/// An edge use of edge `e` on face `fa`, where the edge meets the face once: its uses
/// on the face are one use and its mate (the face's two sides). `None` for none, or for
/// a use besides those (a seam, the face on both sides of the edge).
fn single_edgeuse_on(b: &Brep, e: EdgeId, fa: FaceId) -> Result<Option<EdgeuseId>> {
    let mut found: Option<(EdgeuseId, Option<EdgeuseId>)> = None;
    for eu in edge::edgeuses(b, e, None, None)? {
        if eu1::face(b, eu)? != Some(fa) {
            continue;
        }
        match found {
            None => found = Some((eu, eu1::mate(b, eu)?)),
            Some((first, mate)) => {
                if eu != first && Some(eu) != mate {
                    return Ok(None);
                }
            }
        }
    }
    Ok(found.map(|(eu, _)| eu))
}

/// The UV trim curve on face `fa` of edge `e`'s single edge use there, as the B-rep holds
/// it (none is made: a missing trim refuses the strip).
pub fn trim_on(b: &Brep, e: EdgeId, fa: FaceId) -> Result<Option<&Curve>> {
    match single_edgeuse_on(b, e, fa)? {
        // (its own or its mate's: both on the face)
        Some(eu) => Ok(eu1::uv_trim_curve(b, eu)?.0),
        None => Ok(None),
    }
}

/// The vertex a classification object of A's B-rep names (a vertex or its use).
pub fn vertex_of<O: ClassObject + 'static>(brep: &impl ClassGeometry<O>, b: &Brep, o: O) -> Option<VertexId> {
    match ClassGeometry::topology_entity(brep, o)? {
        (ob, EntityRef::Vertex(v)) if core::ptr::eq(core::ptr::from_ref(ob), core::ptr::from_ref(b)) => Some(v),
        (ob, EntityRef::Vertexuse(vu)) if core::ptr::eq(core::ptr::from_ref(ob), core::ptr::from_ref(b)) => vertexuse::vertex(b, vu).ok()?,
        _ => None,
    }
}

/// The edge a classification object of A's B-rep names (an edge or its use).
pub fn edge_of<O: ClassObject + 'static>(brep: &impl ClassGeometry<O>, b: &Brep, o: O) -> Option<EdgeId> {
    match ClassGeometry::topology_entity(brep, o)? {
        (ob, EntityRef::Edge(e)) if core::ptr::eq(core::ptr::from_ref(ob), core::ptr::from_ref(b)) => Some(e),
        (ob, EntityRef::Edgeuse(eu)) if core::ptr::eq(core::ptr::from_ref(ob), core::ptr::from_ref(b)) => eu1::edge(b, eu).ok()?,
        _ => None,
    }
}
