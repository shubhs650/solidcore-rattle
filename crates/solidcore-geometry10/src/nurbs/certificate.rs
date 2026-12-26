// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::nurbs::certificate::*;
pub(crate) use ::solidcore_geometry7::nurbs::certificate::*;
use crate::methods::*;

use std::collections::btree_map::Entry;
use std::collections::BTreeMap;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};
use crate::query::distance_bound::{BezierPatches, Piece};
use crate::surface::surface::Surface;

/// Per direction (u, then v) the ends of the patches' domain (`rects`, their rectangles) where
/// the surface closes on itself across them: its two boundary curves in that direction within
/// `zone` by [`Surface::is_closed`] over that domain (module docs, "Across a closed surface's
/// seam"). `None` for a direction that does not close.
fn seams(
    k: &Kernel,
    surf: &Surface,
    rects: &[[f64; 4]],
    zone: f64,
) -> Result<[Option<[f64; 2]>; 2]> {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for &[u0, u1, v0, v1] in rects {
        lo = [lo[0].min(u0), lo[1].min(v0)];
        hi = [hi[0].max(u1), hi[1].max(v1)];
    }
    let mut out = [None, None];
    for (i, (slot, param)) in out
        .iter_mut()
        .zip([SurfParamType::U, SurfParamType::V])
        .enumerate()
    {
        let (Some(&l), Some(&h)) = (lo.get(i), hi.get(i)) else {
            continue;
        };
        if l < h {
            let domain =
                Extent2d::from_points(Point2::new(lo[0], lo[1]), Point2::new(hi[0], hi[1]));
            if surf.is_closed(k, &domain, param, Some(zone), false)?.0 {
                *slot = Some([l, h]);
            }
        }
    }
    Ok(out)
}

/// The proved bound of the distance between the surface `surf` (its Bézier patches `patches`,
/// [`BezierPatches::of`], decomposed once by a caller that bounds many spans on it) and the rail
/// `rail_curve` (its spans about `p`, [`RailSpans::about`]) between the nodes `a` and `b`
/// (module docs).
/// A patch is translated about `p` only when a piece of the correspondence lies in it: a span
/// meets a few of a surface's patches, and each piece is the same bits as among every patch
/// translated ([`BezierPatches::pieces_about`] without a box).
/// The correspondence starts as the line between them (the short way across a closed
/// surface's seam where they lie on either side of it); a piece whose bound is above `tol` is
/// halved at the rail's middle parameter, its new node the rail's point there found on the
/// surface (by projection, not trusted: the bound holds for any correspondence), at most
/// [`MAX_HALVINGS`] times, unless an end of it or the rail's middle is farther than `tol` from
/// the other (module docs). Returns the largest bound over the pieces.
///
/// # Errors
///
/// `Unsupported` for a rail whose weights are not proved positive, a patch the span's pieces
/// lie in whose weights are not (a patch the span does not meet is not read), or a node
/// outside the surface's patches; those of the pieces and evaluations.
#[allow(clippy::too_many_arguments)]
pub fn span_bound(
    k: &Kernel,
    surf: &Surface,
    patches: &BezierPatches,
    rail_curve: &crate::curve::curve::Curve,
    rail: &RailSpans,
    p: Point3,
    a: Node,
    b: Node,
    tol: f64,
) -> Result<f64> {
    let rail_at = |t| rail_curve.evaluate_point(k, t);
    Ok(bound_reaching(k, surf, patches, &rail_at, rail, p, a, b, tol)?.0)
}

/// [`span_bound`], and how many of the surface's patches it translated about `p`; `rail_at` the
/// rail curve's point at a parameter.
#[allow(clippy::too_many_arguments)]
pub fn bound_reaching(
    k: &Kernel,
    surf: &Surface,
    patches: &BezierPatches,
    rail_at: &dyn Fn(f64) -> Result<Point3>,
    rail: &RailSpans,
    p: Point3,
    a: Node,
    b: Node,
    tol: f64,
) -> Result<(f64, usize)> {
    bound_reaching_pieces(
        k,
        surf,
        patches,
        rail_at,
        rail,
        p,
        a,
        b,
        tol,
        &mut Vec::new(),
        false,
    )
}

/// [`bound_reaching`], each final piece of the correspondence and its bound pushed to `pieces`
/// (in no order). Past [`MAX_SEGMENTS`] the pieces are not all there (the bound is infinite).
/// `merge_close` (a pcurve): crossings of a piece closer together than rounding are one cut
/// ([`cut`]), new nodes are moved onto knots within rounding of them ([`snapped`]), and a piece
/// is not taken across a closed surface's seam (a pcurve runs along the line between its nodes
/// in the surface's parameters; [`proved_polyline`] tries an end on a seam at both sides).
#[allow(clippy::too_many_arguments)]
fn bound_reaching_pieces(
    k: &Kernel,
    surf: &Surface,
    patches: &BezierPatches,
    rail_at: &dyn Fn(f64) -> Result<Point3>,
    rail: &RailSpans,
    p: Point3,
    a: Node,
    b: Node,
    tol: f64,
    pieces: &mut Vec<(Segment, f64)>,
    merge_close: bool,
) -> Result<(f64, usize)> {
    let rects = patches.rectangles()?;
    let slack = patches.slack();
    // the patches translated about `p`, each on the first piece that lies in it
    let mut reached: BTreeMap<usize, Piece> = BTreeMap::new();
    let seams = if merge_close {
        [None, None]
    } else {
        seams(k, surf, &rects, k.tolerances.zone_tol_3d)?
    };
    let lines = knot_lines(&rects);
    let bi = Binomials::new();
    let rail_knots = rail.knots();
    let mut worst = 0.0_f64;
    let mut work = vec![Segment {
        uv0: a.uv,
        t0: a.t,
        uv1: b.uv,
        t1: b.t,
        depth: 0,
    }];
    let mut budget = MAX_SEGMENTS;
    while let Some(seg) = work.pop() {
        k.check_cancelled(OP)?;
        // past its most pieces the span is not proved: an infinite bound (the caller adds a
        // station there, or refuses)
        let Some(left) = budget.checked_sub(1) else {
            return Ok((f64::INFINITY, reached.len()));
        };
        budget = left;
        if let Some(parts) = across_seam(seg, &seams) {
            work.extend(parts);
            continue;
        }
        if let Some(parts) = cut(seg, &lines, &rail_knots, merge_close) {
            // For a pcurve (`merge_close`), a piece whose line is still far from the rail is
            // halved first, at the rail's middle found on the surface, so that its cuts' nodes
            // (on the line) lie near the rail: cut first, they slide off it, and no halving
            // brings an end back.
            if merge_close && seg.depth < MAX_HALVINGS {
                if let Some(halves) =
                    halved_onto_rail(k, surf, rail_at, seg, tol, &lines, &rail_knots)?
                {
                    work.extend(halves);
                    continue;
                }
            }
            work.extend(parts);
            continue;
        }
        let uv_mid = Point2::new(0.5 * (seg.uv0.x + seg.uv1.x), 0.5 * (seg.uv0.y + seg.uv1.y));
        let t_mid = 0.5 * (seg.t0 + seg.t1);
        let index = rects
            .iter()
            .position(|&[u0, u1, v0, v1]| {
                u0 <= uv_mid.x && uv_mid.x <= u1 && v0 <= uv_mid.y && uv_mid.y <= v1
            })
            .ok_or_else(|| failed("a node outside the surface's patches"))?;
        let piece = match reached.entry(index) {
            Entry::Occupied(e) => e.into_mut(),
            Entry::Vacant(e) => e.insert(patches.piece_about(index, p)?),
        };
        let (range, span) = rail
            .spans
            .iter()
            .find(|(ab, _)| ab[0] <= t_mid && t_mid <= ab[1])
            .ok_or_else(|| failed("a node outside the rail's spans"))?;
        let bound = interval_bound(
            piece, span, *range, rail.err, seg.uv0, seg.uv1, seg.t0, seg.t1, &bi,
        )? + slack;
        if bound > tol && seg.depth < MAX_HALVINGS {
            // An end farther than the tolerance from its rail point (a cut's node on the line
            // where the correspondence slides, or any other) stays an end of one half, and `D`
            // there is the first or last control point of that half's bound: no halving brings
            // it within the tolerance, so the piece's bound stands (the caller adds a station
            // there). The distance only steers, as the rail middle's below: an end that does not
            // evaluate is taken as on the rail, and the piece is halved as before.
            let off = |uv: Point2, t: f64| match (surf.evaluate_point(k, uv), rail_at(t)) {
                (Ok(on_surface), Ok(on_rail)) => on_surface.distance(on_rail) > tol,
                _ => false,
            };
            if off(seg.uv0, seg.t0) || off(seg.uv1, seg.t1) {
                worst = worst.max(bound);
                pieces.push((seg, bound));
                continue;
            }
            // the rail's middle found on the surface: the new node (its line midpoint where the
            // projection fails). Where the rail's middle is itself farther than the tolerance
            // from the surface, no correspondence can bring the piece within it: halving would
            // only spend pieces, so the piece's bound stands (the caller adds a station there).
            // a pcurve's new node is moved onto a rail knot within rounding of it (a piece
            // there would be of rounding's length); the halves still share it
            let t_mid = if merge_close {
                snapped(t_mid, &rail_knots)
            } else {
                t_mid
            };
            let q = rail_at(t_mid)?;
            let found = node_on(k, surf, q).ok();
            if found.is_some_and(|(_, d)| d > tol) {
                worst = worst.max(bound);
                pieces.push((seg, bound));
                continue;
            }
            let uv = found.map_or(uv_mid, |(uv, _)| uv);
            let uv = if merge_close {
                onto_lines(uv, &lines)
            } else {
                uv
            };
            let depth = seg.depth + 1;
            work.push(Segment {
                uv0: seg.uv0,
                t0: seg.t0,
                uv1: uv,
                t1: t_mid,
                depth,
            });
            work.push(Segment {
                uv0: uv,
                t0: t_mid,
                uv1: seg.uv1,
                t1: seg.t1,
                depth,
            });
            continue;
        }
        worst = worst.max(bound);
        pieces.push((seg, bound));
    }
    Ok((worst, reached.len()))
}

/// The two halves of `seg` at the rail's middle found on the surface, where the line's middle
/// is farther than `tol` from the rail's and the rail's middle has a foot on the surface within
/// `tol` (the distances only steer); `None` otherwise.
fn halved_onto_rail(
    k: &Kernel,
    surf: &Surface,
    rail_at: &dyn Fn(f64) -> Result<Point3>,
    seg: Segment,
    tol: f64,
    lines: &[Vec<f64>; 2],
    rail_knots: &[f64],
) -> Result<Option<[Segment; 2]>> {
    let uv_mid = Point2::new(0.5 * (seg.uv0.x + seg.uv1.x), 0.5 * (seg.uv0.y + seg.uv1.y));
    let t_mid = snapped(0.5 * (seg.t0 + seg.t1), rail_knots);
    let q = rail_at(t_mid)?;
    let near = surf
        .evaluate_point(k, uv_mid)
        .is_ok_and(|on| on.distance(q) <= tol);
    if near {
        return Ok(None);
    }
    let Ok((uv, d)) = node_on(k, surf, q) else {
        return Ok(None);
    };
    if d > tol {
        return Ok(None);
    }
    let uv = onto_lines(uv, lines);
    let depth = seg.depth + 1;
    Ok(Some([
        Segment {
            uv0: seg.uv0,
            t0: seg.t0,
            uv1: uv,
            t1: t_mid,
            depth,
        },
        Segment {
            uv0: uv,
            t0: t_mid,
            uv1: seg.uv1,
            t1: seg.t1,
            depth,
        },
    ]))
}

/// Not upstream: a pcurve of the rail on the surface whose every point is proved within `tol`
/// of the rail's point at the same parameter. It is the correspondence [`span_bound`] bounds
/// from `a` to `b`, halved until every piece's bound is within `tol` (its new nodes the rail's
/// middles found on the surface): on each piece the surface's parameters are linear in the
/// rail's, so the pcurve is the degree-1 spline through the nodes. `rail_at` is the rail
/// curve's point at a parameter. Returns the nodes in order of `t`, from `a.t` to `b.t`.
///
/// Every piece lies in one of the rail's spans and one of the surface's patches ([`cut`]); a
/// node within rounding of a knot is moved onto it ([`snapped`]), the ends' surface parameters
/// included (not their `t`: the pcurve runs over all of `[a.t, b.t]`). An end on a seam where
/// the surface closes is tried at both sides of it, pairs whose ends differ first: a closed
/// rim round a full turn has its two ends at one point, and its pcurve runs from one side of
/// the seam to the other.
///
/// `None` where that is not proved: a piece whose bound stays above `tol` after
/// [`MAX_HALVINGS`] halvings, more than [`MAX_SEGMENTS`] pieces, two nodes closer than
/// [`CLOSE_CUTS`] of the interval in `t` (one knot twice to a checker), or pieces that do not
/// join end to end in the surface's parameters (one that crosses a seam, which no single
/// pcurve follows).
///
/// # Errors
///
/// Those of [`span_bound`].
#[allow(clippy::too_many_arguments)]
pub fn proved_polyline(
    k: &Kernel,
    surf: &Surface,
    patches: &BezierPatches,
    rail_at: &dyn Fn(f64) -> Result<Point3>,
    rail: &RailSpans,
    p: Point3,
    a: Node,
    b: Node,
    tol: f64,
) -> Result<Option<Vec<Node>>> {
    // a NaN tolerance or interval proves nothing
    if !(a.t < b.t && tol > 0.0) {
        return Ok(None);
    }
    let rects = patches.rectangles()?;
    let lines = knot_lines(&rects);
    let closed = seams(k, surf, &rects, k.tolerances.zone_tol_3d)?;
    let (a_sides, b_sides) = (
        seam_sides(onto_lines(a.uv, &lines), &closed),
        seam_sides(onto_lines(b.uv, &lines), &closed),
    );
    let mut pairs: Vec<(Point2, Point2)> = a_sides
        .iter()
        .flat_map(|&ua| b_sides.iter().map(move |&ub| (ua, ub)))
        .collect();
    // stable: the found ends first where they differ
    pairs.sort_by_key(|(ua, ub)| ua == ub);
    for (ua, ub) in pairs {
        let (a, b) = (Node { t: a.t, uv: ua }, Node { t: b.t, uv: ub });
        if let Some(nodes) = polyline_between(k, surf, patches, rail_at, rail, p, a, b, tol)? {
            return Ok(Some(nodes));
        }
    }
    Ok(None)
}

/// [`proved_polyline`] with its ends' surface parameters as given.
#[allow(clippy::too_many_arguments)]
fn polyline_between(
    k: &Kernel,
    surf: &Surface,
    patches: &BezierPatches,
    rail_at: &dyn Fn(f64) -> Result<Point3>,
    rail: &RailSpans,
    p: Point3,
    a: Node,
    b: Node,
    tol: f64,
) -> Result<Option<Vec<Node>>> {
    let mut pieces = Vec::new();
    let (worst, _) = bound_reaching_pieces(
        k,
        surf,
        patches,
        rail_at,
        rail,
        p,
        a,
        b,
        tol,
        &mut pieces,
        true,
    )?;
    // a NaN bound proves nothing
    if worst.is_nan() || worst > tol {
        return Ok(None);
    }
    // a cut where two knot lines cross at one point leaves a piece of no length: it covers no
    // parameter, and is dropped
    pieces.retain(|(seg, _)| !(seg.t0 == seg.t1 && seg.uv0 == seg.uv1));
    pieces.sort_by(|x, y| x.0.t0.total_cmp(&y.0.t0));
    let shortest = CLOSE_CUTS * (b.t - a.t);
    let mut nodes = vec![a];
    for (seg, _) in &pieces {
        let Some(last) = nodes.last() else {
            return Ok(None);
        };
        // each piece starts where the one before it ended, in the rail's parameter and the
        // surface's (the cuts and halvings share their ends exactly), and is longer than
        // rounding in `t`
        if seg.t0 != last.t || seg.uv0 != last.uv || seg.t1 - seg.t0 <= shortest || seg.t1.is_nan()
        {
            return Ok(None);
        }
        nodes.push(Node {
            t: seg.t1,
            uv: seg.uv1,
        });
    }
    let ends = nodes
        .last()
        .is_some_and(|z| z.t == b.t && z.uv == b.uv && nodes.len() > 1);
    Ok(ends.then_some(nodes))
}

/// The Bézier patches of `surf` that [`span_bound`] takes, decomposed once for every span a
/// caller bounds on it ([`BezierPatches::of`]).
///
/// # Errors
///
/// Those of [`BezierPatches::of`].
pub fn patches_of(k: &Kernel, surf: &Surface) -> Result<BezierPatches> {
    BezierPatches::of(k, surf)
}

/// The surface's point nearest `q` that the certificate starts from, and its parameters: a
/// node, not trusted (the bound holds whatever it is).
///
/// # Errors
///
/// Those of the projection.
pub fn node_on(k: &Kernel, surf: &Surface, q: Point3) -> Result<(Point2, f64)> {
    let c = crate::query::api_queries::surface_closest_point(k, surf, q)?;
    let uv = c
        .uvs
        .first()
        .copied()
        .ok_or_else(|| failed("a rail point with no foot on the loft"))?;
    Ok((uv, c.closest.distance))
}
