// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::boundary_moves` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::boundary_moves::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::boundary_moves::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::mass::enclosure::partials_over;
use crate::surface::surface::exact_pieces::exact_nurbs_surface_data;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;

use super::p1::propose_boundary_curves;
use core::cell::Cell;

/// Methods of [`MoveBound`] that need more than its own crate has.
pub trait MoveBoundInGeometry6: Sized {
    fn span_bound_within(
        &self,
        k: &Kernel,
        old: [Point3; 4],
        new: [Point3; 4],
        dom: &Extent2d,
        limit: f64,
    ) -> Result<Option<f64>>;
}

impl MoveBoundInGeometry6 for MoveBound {
    /// Certified upper bound of how far the surface image of a cubic Bezier span moves from
    /// `clamp_dom(old(t))` to `new(t)` when proved within `limit`, or `None` otherwise.
    ///
    /// Uses the single-box [`Self::span_bound`] first; only when that returns a finite bound
    /// above a positive `limit` does it bisect the Bezier pair by outward-rounded de Casteljau
    /// subdivision (explicit stack, bounded split count) so varying surface speeds along the
    /// span (for example near a sphere pole) and domain clamping of `old(t)` tighten the proof.
    fn span_bound_within(
        &self,
        k: &Kernel,
        old: [Point3; 4],
        new: [Point3; 4],
        dom: &Extent2d,
        limit: f64,
    ) -> Result<Option<f64>> {
        let Some(coarse) = self.span_bound(old, new, dom) else {
            return Ok(None);
        };
        if coarse == 0.0 || (coarse.is_finite() && coarse <= limit) {
            return Ok(Some(coarse));
        }
        if limit <= 0.0 || !limit.is_finite() {
            return Ok(None);
        }
        let u_moved = old.iter().zip(&new).any(|(o, n)| o.x != n.x);
        let v_moved = old.iter().zip(&new).any(|(o, n)| o.y != n.y);
        let new_in_dom = new.iter().all(|p| {
            dom.u_min() <= p.x && p.x <= dom.u_max() && dom.v_min() <= p.y && p.y <= dom.v_max()
        });
        let init = (
            old.map(|p| Ivl::from(p.x)),
            old.map(|p| Ivl::from(p.y)),
            new.map(|p| Ivl::from(p.x)),
            new.map(|p| Ivl::from(p.y)),
            0u8,
        );
        let mut stack = vec![init];
        let mut splits = 0usize;
        let mut worst = 0.0_f64;
        while let Some((ou, ov, nu, nv, depth)) = stack.pop() {
            k.check_cancelled(OP)?;
            let clamped_ou = clamp_ivl(hull4(ou), dom.u_min(), dom.u_max());
            let clamped_nu = clamp_ivl(hull4(nu), dom.u_min(), dom.u_max());
            let box_u = clamped_ou.hull(clamped_nu);
            let clamped_ov = clamp_ivl(hull4(ov), dom.v_min(), dom.v_max());
            let clamped_nv = clamp_ivl(hull4(nv), dom.v_min(), dom.v_max());
            let box_v = clamped_ov.hull(clamped_nv);
            let Some((lu, lv)) = self.lipschitz(box_u, box_v) else {
                return Ok(None);
            };
            let du = if u_moved {
                let Some(d) = coord_move_bound(ou, nu, clamped_ou, clamped_nu, new_in_dom) else {
                    return Ok(None);
                };
                d
            } else {
                0.0
            };
            let dv = if v_moved {
                let Some(d) = coord_move_bound(ov, nv, clamped_ov, clamped_nv, new_in_dom) else {
                    return Ok(None);
                };
                d
            } else {
                0.0
            };
            let term_u = if du == 0.0 { 0.0 } else { round_up(du * lu) };
            let term_v = if dv == 0.0 { 0.0 } else { round_up(dv * lv) };
            let piece = if term_u == 0.0 && term_v == 0.0 {
                0.0
            } else {
                round_up(term_u + term_v)
            };
            if piece.is_finite() && piece <= limit {
                worst = worst.max(piece);
                continue;
            }
            if depth >= MAX_SPAN_BOUND_DEPTH || splits >= MAX_SPAN_BOUND_SPLITS {
                return Ok(None);
            }
            splits += 1;
            let (ou_l, ou_r) = split_cubic_ivl(ou);
            let (ov_l, ov_r) = split_cubic_ivl(ov);
            let (nu_l, nu_r) = split_cubic_ivl(nu);
            let (nv_l, nv_r) = split_cubic_ivl(nv);
            stack.push((ou_r, ov_r, nu_r, nv_r, depth + 1));
            stack.push((ou_l, ov_l, nu_l, nv_l, depth + 1));
        }
        Ok(Some(worst))
    }
}

/// [`super::p1::fix_boundary_curves`] with every move bounded as the module docs say;
/// `knots` are the breakpoints (one per knot point of the polygon). Returns whether a
/// boundary adjustment was made (set where upstream sets it).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a polygon of `3k` points (as
/// [`super::p1::fix_boundary_curves`]) or a breakpoint count other than its knot points';
/// [`IntersectFailure::UvPolygonNotInDomain`] if neither repair nor the trace
/// itself can preserve the shape inside the domain, [`IntersectFailure::MoveNotProved`]
/// when a required repair exceeds the budget or lacks a displacement proof.
/// These refusals and invalid numeric inputs set [`MoveBound::refused`].
/// [`SolidError::Cancelled`] when the kernel's cancel token fires (polled between spans and
/// before each enclosure).
pub fn fix_boundary_curves_bounded(
    k: &Kernel,
    ctrl_poly: &mut [Point3],
    knots: &[f64],
    uv_domain: &Extent2d,
    uv_tol_x: f64,
    uv_tol_y: f64,
    bound: &MoveBound,
) -> Result<bool> {
    let num_pts = ctrl_poly.len();
    if num_pts < 4 {
        return Ok(false);
    }
    let num_spans = num_pts / 3;
    if 3 * num_spans >= num_pts {
        return Err(SolidError::invalid_input(
            OP,
            "control polygon of 3k points reads past its end",
        ));
    }
    if knots.len() != num_spans + 1 {
        return Err(SolidError::invalid_input(
            OP,
            "a breakpoint count other than the polygon's knot points",
        ));
    }
    let refuse = |cause: IntersectFailure| {
        bound.refused.set(true);
        SolidError::intersect(OP, cause)
    };
    let (dlo, dhi) = (uv_domain.min(), uv_domain.max());
    if !(dlo.x <= dhi.x && dlo.y <= dhi.y) {
        // the caller's domain (rule 9)
        return Err(refuse(IntersectFailure::EmptyDomain));
    }
    if ctrl_poly
        .iter()
        .any(|p| !(p.x.is_finite() && p.y.is_finite()))
    {
        // the caller's polygon (rule 9)
        return Err(refuse(IntersectFailure::NotFinite));
    }
    let bad = || SolidError::invalid_input(OP, "control point index");
    let (lo, hi) = (uv_domain.min(), uv_domain.max());
    let traced = ctrl_poly.to_vec();

    // 0. The shared boundary fix-up, kept where every span it moved is proved within the budget, or
    // proved at all where the trace already left the tolerance (a negative budget), and it
    // does not flatten a strictly monotone in-domain crossing at an interior knot into an
    // S-bend; the largest of those bounds is counted (module docs). `valid_repair` proves
    // every span of it inside, not only those about a crossing the guards kept.
    let mut upstream = traced.clone();
    let proposal = propose_boundary_curves(&mut upstream, &traced, uv_domain, uv_tol_x, uv_tol_y)?;
    let limit = if bound.proved_span.get() {
        bound.budget.max(0.0)
    } else if bound.budget < 0.0 {
        f64::INFINITY
    } else {
        bound.budget
    };
    let uv_tol = (uv_tol_x, uv_tol_y);
    let valid = |candidate: &[Point3]| valid_repair(Some(k), &traced, candidate, uv_domain, uv_tol);
    let proposal_valid = match proposal {
        Some(edited) if valid(&upstream)? => {
            if let Some(spent) = polygon_bound(k, bound, &traced, &upstream, uv_domain, limit)? {
                copy_polygon(ctrl_poly, &upstream)?;
                bound.spent.set(bound.spent.get().max(spent));
                return Ok(edited.changed);
            }
            true
        }
        _ => false,
    };

    // Reuse the rejected proposal's storage. No partial edits may escape
    // on refusal or cancellation, even when the caller retries in place.
    let output = ctrl_poly;
    copy_polygon(&mut upstream, &traced)?;
    let ctrl_poly = upstream.as_mut_slice();
    let mut changed = false;

    // 1. upstream's knot snaps and end clamps
    for ii in 0..=num_spans {
        let this_pt = 3 * ii;
        let point = ctrl_poly.get_mut(this_pt).ok_or_else(bad)?;
        changed |= clamp_uv(point, uv_domain);
        let knot = *point;
        if ii == 0 || ii == num_spans {
            let n = if ii == 0 { this_pt + 1 } else { this_pt - 1 };
            let next = ctrl_poly.get_mut(n).ok_or_else(bad)?;
            if knot.x < lo.x + uv_tol_x || knot.x > hi.x - uv_tol_x {
                next.x = uv_domain.u_interval().clamp_value(next.x);
                changed = true;
            }
            if knot.y < lo.y + uv_tol_y || knot.y > hi.y - uv_tol_y {
                next.y = uv_domain.v_interval().clamp_value(next.y);
                changed = true;
            }
        }
    }

    // 2.-4. the interior knot points on a boundary
    for ii in 1..num_spans {
        let knot = *ctrl_poly.get(3 * ii).ok_or_else(bad)?;
        let (h_prev, h_next) = match (knots.get(ii - 1), knots.get(ii), knots.get(ii + 1)) {
            (Some(a), Some(b), Some(c)) => (b - a, c - b),
            _ => return Err(bad()),
        };
        for (axis, l, h, tol) in [
            (Axis::U, lo.x, hi.x, uv_tol_x),
            (Axis::V, lo.y, hi.y, uv_tol_y),
        ] {
            let kc = coord(knot, axis);
            if !(kc < l + tol || kc > h - tol) {
                continue;
            }
            // upstream sets the flag whenever the knot is on a boundary
            changed = true;
            fix_interior(
                k,
                ctrl_poly,
                &traced,
                ii,
                axis,
                (l, h),
                (h_prev, h_next),
                uv_domain,
                (uv_tol_x, uv_tol_y),
                bound,
            )?;
        }
    }

    // 5. every control point into the domain: an interior knot point's handles shortened
    // towards it, so its tangent keeps its direction ([`handle_into_domain`]), then every point
    // clamped
    let mut preserves = true;
    for ii in 1..num_spans {
        let k_pt = *ctrl_poly.get(3 * ii).ok_or_else(bad)?;
        for j in [3 * ii - 1, 3 * ii + 1] {
            let p = ctrl_poly.get_mut(j).ok_or_else(bad)?;
            let (q, kept) = handle_into_domain(*p, k_pt, uv_domain);
            preserves &= kept;
            if q != *p {
                *p = q;
                changed = true;
            }
        }
    }
    for p in ctrl_poly.iter_mut() {
        changed |= clamp_uv(p, uv_domain);
    }

    // 6. the total move of every span, against the traced polygon
    let repair_valid =
        preserves && check_flattenings(ctrl_poly, &traced, uv_domain, uv_tol) && valid(ctrl_poly)?;
    if repair_valid {
        if let Some(spent) = polygon_bound(k, bound, &traced, ctrl_poly, uv_domain, bound.budget)? {
            copy_polygon(output, ctrl_poly)?;
            bound.spent.set(bound.spent.get().max(spent));
            return Ok(changed);
        }
    }
    // A valid proposal that needs a projection or an end clamp
    // must pass the movement proof. A steep crossing can stay as traced.
    if (!proposal_valid || proposal.is_some_and(|p| !p.required))
        && polygon_inside(Some(k), &traced, uv_domain)?
    {
        return Ok(false);
    }
    // If either curve was geometrically usable, the reason for
    // refusing it was the movement proof, even if the other failed.
    Err(refuse(if proposal_valid || repair_valid {
        IntersectFailure::MoveNotProved {
            budget: bound.budget,
        }
    } else {
        IntersectFailure::UvPolygonNotInDomain
    }))
}

/// Check both ends of every stored cubic, including a one-span trim.
/// A clamp can change the terminal tangent even when the next pole stays put.
pub fn valid_repair(
    k: Option<&Kernel>,
    before: &[Point3],
    after: &[Point3],
    dom: &Extent2d,
    uv_tol: (f64, f64),
) -> Result<bool> {
    let spans = after.len() / 3;
    for i in 0..spans {
        let (Some([a, b, c, d]), Some([p, q, r, s])) = (span_of(before, i), span_of(after, i))
        else {
            return Ok(false);
        };
        if invalid_end([a, b, c], [p, q, r], i == 0, dom, uv_tol)
            || invalid_end([d, c, b], [s, r, q], i + 1 == spans, dom, uv_tol)
        {
            return Ok(false);
        }
    }
    polygon_inside(k, after, dom)
}

/// Prove all traced spans before undoing a domain-breaking repair.
pub fn polygon_inside(
    k: Option<&Kernel>,
    polygon: &[Point3],
    dom: &Extent2d,
) -> Result<bool> {
    for i in 0..polygon.len() / 3 {
        if let Some(k) = k {
            k.check_cancelled(OP)?;
        }
        if !span_of(polygon, i).is_some_and(|s| span_inside(s, dom)) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The largest bound of a span's move from `traced` to `moved`, `None` where a span that
/// moved is not proved within `limit` (a span that did not move needs nothing
/// certified, whatever the limit). Polls the cancel token before each span's enclosure.
fn polygon_bound(
    k: &Kernel,
    bound: &MoveBound,
    traced: &[Point3],
    moved: &[Point3],
    dom: &Extent2d,
    limit: f64,
) -> Result<Option<f64>> {
    let mut spent = 0.0_f64;
    for s in 0..traced.len() / 3 {
        k.check_cancelled(OP)?;
        let (Some(old), Some(new)) = (span_of(traced, s), span_of(moved, s)) else {
            return Err(SolidError::invalid_input(OP, "control point index"));
        };
        match bound.span_bound_within(k, old, new, dom, limit)? {
            Some(b) => spent = spent.max(b),
            None => return Ok(None),
        }
    }
    Ok(Some(spent))
}

/// The moves of the neighbours of interior knot point `ii` across one boundary (module
/// docs, steps 2 to 4), each tried against the span as traced (`traced`).
#[allow(clippy::too_many_arguments)] // one knot's geometry, the domain and the bound
fn fix_interior(
    k: &Kernel,
    ctrl_poly: &mut [Point3],
    traced: &[Point3],
    ii: usize,
    axis: Axis,
    (l, h): (f64, f64),
    (h_prev, h_next): (f64, f64),
    dom: &Extent2d,
    uv_tol: (f64, f64),
    bound: &MoveBound,
) -> Result<()> {
    let bad = || SolidError::invalid_input(OP, "control point index");
    let this_pt = 3 * ii;
    let (Some(prev_span), Some(next_span)) = (span_of(ctrl_poly, ii - 1), span_of(ctrl_poly, ii))
    else {
        return Err(bad());
    };
    let (Some(old_prev), Some(old_next)) = (span_of(traced, ii - 1), span_of(traced, ii)) else {
        return Err(bad());
    };
    let [k_prev, p_prev, a_pt, k_pt] = prev_span;
    let [_, b_pt, p_next, k_next] = next_span;
    let (kc, a, b) = (coord(k_pt, axis), coord(a_pt, axis), coord(b_pt, axis));
    let set = |poly: &mut [Point3], i: usize, c: f64| -> Result<()> {
        let p = poly.get_mut(i).ok_or_else(bad)?;
        *p = with_coord(*p, axis, c);
        Ok(())
    };
    // the bound of a span moved to `new`, if it fits (the cancel token polled first)
    let fits = |old: [Point3; 4], new: [Point3; 4]| -> Result<Option<f64>> {
        k.check_cancelled(OP)?;
        bound.span_bound_within(k, old, new, dom, bound.budget)
    };
    let with = |span: [Point3; 4], j: usize, c: f64| {
        let mut out = span;
        if let Some(p) = out.get_mut(j) {
            *p = with_coord(*p, axis, c);
        }
        out
    };

    // Apply step 5 to the far handle before choosing a handle edit.
    // Interior handles shorten towards their knot before the clamp.
    let bends = |[start, outer, inner, join]: [Point3; 4],
                 [far, handle, moved]: [Point3; 3],
                 terminal: bool| {
        let handle = if terminal {
            handle
        } else {
            handle_into_domain(handle, far, dom).0
        };
        let clipped = Point3::new(
            dom.u_interval().clamp_value(handle.x),
            dom.v_interval().clamp_value(handle.y),
            handle.z,
        );
        // A spacing edit can restore a shallow arrival that already
        // bends tightly. Only the across coordinate changes.
        let shorter =
            (coord(moved, axis) - kc).abs() < (coord(inner, axis) - coord(join, axis)).abs();
        invalid_end(
            [join, inner, outer],
            [k_pt, moved, clipped],
            shorter,
            dom,
            uv_tol,
        ) || invalid_end(
            [start, outer, inner],
            [far, clipped, moved],
            terminal,
            dom,
            uv_tol,
        )
    };
    // 2. upstream's move: both neighbours onto the knot's coordinate, except where doing so
    // would bend a strictly monotone in-domain crossing into a cusp-scale curve
    let cusp = flattening_would_cusp([p_prev, a_pt, k_pt, b_pt, p_next], axis, dom, uv_tol);
    // Just inside the boundary one handle can already run parallel
    // to it. Flattening the other can introduce a cusp. In that case
    // continue the crossing tangent with the knot spacing instead.
    // A knot on the boundary still needs both handles on its line.
    let one_parallel = (a == kc) != (b == kc);
    let would_bend = one_parallel
        && kc > l
        && kc < h
        && (bends(
            old_prev,
            [k_prev, p_prev, with_coord(a_pt, axis, kc)],
            ii == 1,
        ) || bends(
            [old_next[3], old_next[2], old_next[1], old_next[0]],
            [k_next, p_next, with_coord(b_pt, axis, kc)],
            ii + 1 == ctrl_poly.len() / 3,
        ));
    if !cusp && !would_bend && (kc == l || kc == h || runs_along([a_pt, k_pt, b_pt], axis)) {
        let flat_a = fits(old_prev, with(prev_span, 2, kc))?;
        let flat_b = fits(old_next, with(next_span, 1, kc))?;
        if flat_a.is_some() && flat_b.is_some() {
            set(ctrl_poly, this_pt - 1, kc)?;
            set(ctrl_poly, this_pt + 1, kc)?;
            return Ok(());
        }
    }

    // A cusp with one side on the knot's coordinate is a corner: a span along the boundary
    // meets one crossing away from it. Collinear through the knot would put the crossing side
    // on the coordinate (step 2's flattening) or tilt the side along the boundary onto the
    // crossing's slope, so the corner stays as traced.
    let uneven = match axis {
        Axis::U => uneven_widening(uv_tol.1, uv_tol.0),
        Axis::V => uneven_widening(uv_tol.0, uv_tol.1),
    }
    .is_some();
    if cusp && uneven && (a == kc || b == kc) {
        return Ok(());
    }

    // 3. collinear through the knot again, C1 with the knots' spacing
    if !(h_prev > 0.0 && h_next > 0.0 && h_prev.is_finite() && h_next.is_finite()) {
        return Ok(());
    }
    // Changing only the across coordinate cannot align two legs that
    // reverse along the boundary. Keep the traced direction in that case.
    let along = match axis {
        Axis::U => Axis::V,
        Axis::V => Axis::U,
    };
    let [u, knot, v] = [a_pt, k_pt, b_pt].map(|p| coord(p, along));
    if knot < u.min(v) || knot > u.max(v) {
        return Ok(());
    }
    let inside = |c: f64| c.is_finite() && l <= c && c <= h;
    let new_b = kc + (kc - a) * (h_next / h_prev);
    let new_a = kc - (b - kc) * (h_prev / h_next);
    // the spacing is the polygon's own only where it is C1 at the knot: a move that would
    // make it turn more through the knot than it does is not one towards collinearity; nor
    // may a move leave a span no derivative at the knot or introduce a cusp at either end
    let now = turn_through(a_pt, k_pt, b_pt);
    let move_b = if inside(new_b)
        && inside(a)
        && !turns_more(turn_through(a_pt, k_pt, with_coord(b_pt, axis, new_b)), now)
        && !collapses_leg(b_pt, k_pt, axis, new_b)
        && !bends(
            [old_next[3], old_next[2], old_next[1], old_next[0]],
            [k_next, p_next, with_coord(b_pt, axis, new_b)],
            ii + 1 == ctrl_poly.len() / 3,
        ) {
        fits(old_next, with(next_span, 1, new_b))?
    } else {
        None
    };
    let move_a = if inside(new_a)
        && inside(b)
        && !turns_more(turn_through(with_coord(a_pt, axis, new_a), k_pt, b_pt), now)
        && !collapses_leg(a_pt, k_pt, axis, new_a)
        && !bends(
            old_prev,
            [k_prev, p_prev, with_coord(a_pt, axis, new_a)],
            ii == 1,
        ) {
        fits(old_prev, with(prev_span, 2, new_a))?
    } else {
        None
    };
    match (move_a, move_b) {
        (Some(ca), Some(cb)) if ca < cb => {
            set(ctrl_poly, this_pt - 1, new_a)?;
        }
        (_, Some(_)) => set(ctrl_poly, this_pt + 1, new_b)?,
        (Some(_), None) => set(ctrl_poly, this_pt - 1, new_a)?,
        // 4. nothing fits: no move for the collinearity
        (None, None) => {}
    }
    Ok(())
}
