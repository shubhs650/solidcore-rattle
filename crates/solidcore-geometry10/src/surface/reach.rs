// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A bounded surface continued straight past the sides of its box where what it cuts lies
//! beyond them: the tool a split takes from a face whose surface ends inside what it cuts
//! (#32917; Split Body's #15508).
//!
//! **The model.** A face tool is its surface over its own box, continued past exactly those
//! sides of the box where a cut by it would end inside the target, until each such side has
//! left the target's box. An unbounded surface (a plane, a cylinder's or a cone's height) runs
//! on by itself; a bounded one (a B-spline's knot box) does not, so its cut stops at its edge.
//!
//! - **Which sides:** those whose iso-curve meets what is cut off its rim, asked of the B-rep
//!   ([`crate::query::tool_reach::sides_meeting`]): this module is the surface half, given
//!   the sides.
//! - **How** ([`continued_across`]): each such side by the kernel's one extension, Ruled
//!   ([`Surface::extended_sides`] with [`Continuity::Ruled`]): every row runs on straight along
//!   its end tangent, tangent continuous across the side, exact at any distance (one span by
//!   degree elevation of a line). Over the source's box the result is the source: its net and
//!   knots kept bit for bit, or, for a rational net whose end weights differ in ratio, within
//!   the bound the extension proves ([`Continued::source`], at most a quarter of the
//!   tolerance). It is the rule the other tools already keep: a plane, a cylinder or cone
//!   along its axis, and an open sketch curve's end tangent all run on straight.
//! - **How far:** from a 64th of `R`, the diagonal of the box holding the region and the
//!   surface, doubling until the continuation's far side is proved outside the box holding both the
//!   region and the source: the control points of a thin piece along it, cut along the side
//!   until each piece's box misses that box (an axis plane apart from it). Every ruling starts
//!   inside that box, and a box is convex, so past its far end a ruling never comes back:
//!   every distance past the exit makes the same cut, and the doubling cannot change it. A distance
//!   whose rounding passes the tolerance (`R 2^n ε > tol`) is past what a straight ruling can
//!   mean at the part's size: the doubling stops there ([`doublings`], with the tolerance
//!   left to the strip's evaluation, a quarter of it over its degree).
//! - **Refused, with the reason** ([`NotContinued`]), never a crack and never a silent miss: a
//!   side that closes to a point or turns round an axis; the extension's own refusals; a
//!   continuation that folds before it leaves the region (its normal proved nonzero on every
//!   piece of the strip whose box meets the region, `certify_regular` at distance 0, else the
//!   fold found on a ruling); one whose far side never leaves (a ruling with no direction); a
//!   rational net whose product form rounds the source past a quarter of the tolerance.
//!
//! Not upstream: no counterpart in SMLib. Deviations: none. No recursion: the pieces are
//! cut on work lists bounded by [`MAX_DEPTH`].
pub(crate) use ::solidcore_geometry5::surface::reach::*;
pub(crate) use ::solidcore_geometry7::surface::reach::*;
use crate::methods::*;

use crate::blend::fillet_section::station::{as_b_spline, Nurbs};
use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::nurbs_enclosure::nurbs_partials_over_box;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::offset::construction::sheets::{certify_regular, Regularity};
use crate::surface::extend::SideExtension;
use crate::surface::extend::{Continuity, ExtendRefusal};
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;

/// The iso-curve of `s` along side `side` of its box `dom`, exactly (a B-spline's own row).
///
/// # Errors
///
/// Those of [`Surface::create_iso_parametric_curve`].
pub fn side_curve(k: &Kernel, s: &Surface, dom: &Extent2d, side: BoxSide) -> Result<Curve> {
    let param = if side.is_u() {
        SurfParamType::U
    } else {
        SurfParamType::V
    };
    Ok(
        s.create_iso_parametric_curve(k, param, side.at(dom), 0.0, Some(dom), false)?
            .curve,
    )
}

/// `s` continued straight (Ruled) past each side of `sides` until its far side there is
/// proved outside `region`, as the module docs say, or why not. `tol` is the tolerance of what
/// the continuation cuts.
///
/// # Errors
///
/// The kernel's errors from the extension (other than its refusals, which are
/// [`NotContinued`]), the boxes, the regularity proof and the splits.
pub fn continued_across(
    k: &Kernel,
    s: &Surface,
    sides: &[BoxSide],
    region: &Extent3d,
    tol: f64,
) -> Result<std::result::Result<Continued, NotContinued>> {
    let source = s.natural_uv_domain_with_nurb(k)?;
    for side in sides {
        if s.side_diameter(k, &source, *side)?.upper <= 0.0 {
            return Ok(Err(NotContinued::ClosesToPoint));
        }
    }
    let Some(net) = as_b_spline(k, s)? else {
        return Ok(Err(NotContinued::NoNet));
    };
    let Some(own) = net.piece_box(&source) else {
        return Ok(Err(NotContinued::NoNet));
    };
    let size = own.union(region).size();
    let reach = size.length().max(tol);
    let mut region = *region;
    region.expand_absolute(tol);
    // The exit is proved against the box holding the source too: every ruling starts in it, so
    // one whose far end is outside it never comes back into it (a box is convex), and every
    // distance past that makes the same cut. Outside the region alone, a ruling that starts
    // beside it could still be on its way in.
    let bound = own.union(&region);
    // Evaluating a strip whose control points are about `D` across rounds by about `p D ε`
    // (`p` its degree), so the doubling stops where that passes the quarter of the tolerance
    // the source is kept to.
    let p = net
        .degree(SurfParamType::U)
        .max(net.degree(SurfParamType::V))
        .max(1);
    let budget = 0.25 * tol / p as f64;
    // From a 64th of `R`, so the distance taken is within twice the least that leaves: every
    // distance past the exit makes the same cut, and the shortest keeps the strip's net
    // nearest the source's (a long one can make a net SMLib refuses as doubling back).
    let mut distance = reach / START_DIVISOR;
    for _ in 0..doublings(reach, budget) + START_HALVINGS {
        let e = match s.extended_sides(k, sides, Continuity::Ruled, distance) {
            Ok(e) => e,
            Err(SolidError::ExtendRefused {
                refusal,
                distance: d,
                ..
            }) => {
                return Ok(Err(match refusal {
                    ExtendRefusal::WeightVanishes => NotContinued::WeightVanishes(d),
                    ExtendRefusal::PastPole | ExtendRefusal::PastApex => {
                        NotContinued::ClosesToPoint
                    }
                    ExtendRefusal::OverATurn => NotContinued::RoundAxis,
                    _ => NotContinued::NotExact(d),
                }))
            }
            Err(e) => return Err(e),
        };
        let mut reached = [None; 4];
        for ((done, side), slot) in e.sides.iter().zip(BoxSide::ALL).zip(reached.iter_mut()) {
            if !sides.contains(&side) {
                continue;
            }
            match done {
                SideExtension::Extended(_) => *slot = Some(distance),
                SideExtension::Collapsed | SideExtension::UpToLimit(_) => {
                    return Ok(Err(NotContinued::ClosesToPoint))
                }
                SideExtension::AroundAxis => return Ok(Err(NotContinued::RoundAxis)),
                SideExtension::Unchanged => return Ok(Err(NotContinued::NotExact(None))),
                // a closed direction, or a plane's unbounded side: nothing to continue
                SideExtension::Closed | SideExtension::Unbounded | SideExtension::NotAsked => {}
            }
        }
        if e.source > 0.25 * tol || e.extension > 0.25 * tol {
            return Ok(Err(NotContinued::NotExact(None)));
        }
        let grown = e.surface;
        let dom = grown.natural_uv_domain_with_nurb(k)?;
        let Some(grown_net) = as_b_spline(k, &grown)? else {
            return Ok(Err(NotContinued::NoNet));
        };
        let mut out = true;
        for (side, slot) in BoxSide::ALL.into_iter().zip(&reached) {
            if slot.is_some() && !far_side_out(&grown_net, &source, &dom, side, &bound) {
                out = false;
                break;
            }
        }
        if !out {
            distance *= 2.0;
            continue;
        }
        for (side, slot) in BoxSide::ALL.into_iter().zip(&reached) {
            if slot.is_none() {
                continue;
            }
            if let Some(why) = strip_folds(k, &grown, &grown_net, &source, &dom, side, &region)? {
                return Ok(Err(why));
            }
        }
        let pieces = outside_pieces(k, &grown, &source, &reached)?;
        return Ok(Ok(Continued {
            surface: grown,
            pieces,
            reach: reached,
            source: e.source,
        }));
    }
    // the loop doubles after each distance it tries
    Ok(Err(NotContinued::NoDirection(0.5 * distance)))
}

/// Why the strip of `grown` past `side` is refused for folding inside `region`, or `None`:
/// every piece whose box meets the region proved regular (`certify_regular` at distance 0:
/// its normal nowhere zero), cut in halves [`MAX_DEPTH`] times at most. The pieces still not
/// proved are all found before anything is said ([`unproved_span`]), so a distance said is to
/// the nearest of them, whatever order they were cut in; between the side and the farthest of
/// them the rulings are looked along for a fold ([`fold_on_rulings`]).
fn strip_folds(
    k: &Kernel,
    grown: &Surface,
    net: &BSplineSurface,
    source: &Extent2d,
    dom: &Extent2d,
    side: BoxSide,
    region: &Extent3d,
) -> Result<Option<NotContinued>> {
    let Some(nurb) = net.gw_nurb() else {
        return Ok(Some(NotContinued::NoNet));
    };
    let whole = strip(source, dom, side);
    let mut work = vec![(whole, 0usize)];
    let mut unproved = Vec::new();
    while let Some((b, depth)) = work.pop() {
        if misses(net, &b, region) {
            continue;
        }
        let r = certify_regular(
            k,
            nurb,
            0.0,
            Some([b.u_min(), b.u_max(), b.v_min(), b.v_max()]),
        )?;
        if r == Regularity::Regular {
            continue;
        }
        if depth < MAX_DEPTH {
            for h in halves(&b, None) {
                work.push((h, depth + 1));
            }
            continue;
        }
        unproved.push(b);
    }
    let Some(span) = unproved_span(&unproved, side, side.at(source)) else {
        return Ok(None);
    };
    fold_on_rulings(k, grown, net, source, &whole, span, side).map(Some)
}

/// A fold of the strip `whole` past `side`, where pieces of it from `span[0]` to `span[1]`
/// (across the side, [`unproved_span`]) are not proved regular: on [`FOLD_RULINGS`] rulings
/// across the whole strip, each looked along from the side as far as `span[1]`, the point where
/// the normal turns against the side's normal there (bracketed in [`FOLD_STEPS`] steps, then
/// halved), where the normal has vanished there ([`FOLD_VANISHES`]), and its distance from the
/// side, the least on any of them ([`NotContinued::Folds`]); none found, the distance from the
/// side to `span[0]` on the middle ruling ([`NotContinued::NotProvedRegular`]).
///
/// A turn alone is no fold: along a straight ruling the normal is `a + λ b`, and where `b` is
/// not against `a` it turns past a right angle without ever vanishing, the strip twisting but
/// regular. On a ruling the turn is passed once at most, so one whose normal is still there
/// where it turns has no fold.
pub fn fold_on_rulings(
    k: &Kernel,
    grown: &Surface,
    net: &BSplineSurface,
    source: &Extent2d,
    whole: &Extent2d,
    span: [f64; 2],
    side: BoxSide,
) -> Result<NotContinued> {
    let cn = Nurbs::of(net)?;
    let at = side.at(source);
    // (along the side, across it) as (u, v)
    let uv = |t: f64, s: f64| {
        if side.is_u() {
            Point2::new(s, t)
        } else {
            Point2::new(t, s)
        }
    };
    let normal = |p: Point2| -> Option<Vec3> {
        let d = nurbs_partials_over_box(&cn, p.x, p.x, p.y, p.y, 1, 0).ok()?;
        let (su, sv) = (d.at(1, 0), d.at(0, 1));
        let su = Vec3::new(su.x.mid(), su.y.mid(), su.z.mid());
        let sv = Vec3::new(sv.x.mid(), sv.y.mid(), sv.z.mid());
        Some(su.cross(sv))
    };
    // the rulings across the whole strip along the side, so the nearest fold is among them
    let (t0, t1) = if side.is_u() {
        (whole.v_min(), whole.v_max())
    } else {
        (whole.u_min(), whole.u_max())
    };
    let [near, far] = span;
    let mut least: Option<f64> = None;
    for i in 0..FOLD_RULINGS {
        let t = t0 + (t1 - t0) * (i as f64) / ((FOLD_RULINGS - 1) as f64);
        let Some(n0) = normal(uv(t, at)) else {
            continue;
        };
        let turned = |s: f64| normal(uv(t, s)).is_some_and(|n| n.dot(n0) <= 0.0);
        let mut lo = at;
        let mut hi = None;
        for j in 1..=FOLD_STEPS {
            let s = at + (far - at) * (j as f64) / (FOLD_STEPS as f64);
            if turned(s) {
                hi = Some(s);
                break;
            }
            lo = s;
        }
        let Some(mut hi) = hi else { continue };
        for _ in 0..FOLD_HALVINGS {
            let m = 0.5 * (lo + hi);
            if turned(m) {
                hi = m;
            } else {
                lo = m;
            }
        }
        // a fold only where the normal is gone: past the turn it is a twist
        let gone = normal(uv(t, hi)).is_some_and(|n| n.length() <= FOLD_VANISHES * n0.length());
        if !gone {
            continue;
        }
        let p0 = grown.evaluate_point(k, uv(t, at))?;
        let p = grown.evaluate_point(k, uv(t, hi))?;
        let d = p.distance(p0);
        least = Some(least.map_or(d, |l: f64| l.min(d)));
    }
    if let Some(d) = least {
        return Ok(NotContinued::Folds(d));
    }
    let mid = 0.5 * (t0 + t1);
    let p0 = grown.evaluate_point(k, uv(mid, at))?;
    let p = grown.evaluate_point(k, uv(mid, near))?;
    Ok(NotContinued::NotProvedRegular(p.distance(p0)))
}

/// The pieces of `grown` outside the box `source` (the strips past the sides `reached` names
/// and the corners between two of them), each split off exactly at the source's sides.
fn outside_pieces(
    k: &Kernel,
    grown: &Surface,
    source: &Extent2d,
    reached: &[Option<f64>; 4],
) -> Result<Vec<Surface>> {
    let [u_lo, u_hi, v_lo, v_hi] = reached.map(|r| r.is_some());
    // the columns across u: (piece, whether it is the source's own column)
    let mut columns: Vec<(Surface, bool)> = Vec::new();
    let mut rest = grown.copy(k)?;
    if u_lo {
        let (low, high) = rest.split_at(k, source.u_min(), SurfParamType::U)?;
        columns.push((low, false));
        rest = high;
    }
    if u_hi {
        let (low, high) = rest.split_at(k, source.u_max(), SurfParamType::U)?;
        columns.push((low, true));
        columns.push((high, false));
    } else {
        columns.push((rest, true));
    }
    let mut out = Vec::new();
    for (column, own) in columns {
        let mut rest = column;
        let mut cells: Vec<(Surface, bool)> = Vec::new();
        if v_lo {
            let (low, high) = rest.split_at(k, source.v_min(), SurfParamType::V)?;
            cells.push((low, false));
            rest = high;
        }
        if v_hi {
            let (low, high) = rest.split_at(k, source.v_max(), SurfParamType::V)?;
            cells.push((low, true));
            cells.push((high, false));
        } else {
            cells.push((rest, true));
        }
        for (cell, own_row) in cells {
            if !(own && own_row) {
                out.push(cell);
            }
        }
    }
    Ok(out)
}
