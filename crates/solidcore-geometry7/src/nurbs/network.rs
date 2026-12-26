// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::network` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::network::*;
pub(crate) use ::solidcore_geometry5::nurbs::network::*;

use crate::error::nurbs::NurbsFailure;
use crate::error::{Result, SolidError};
use crate::geom::certified::above;
use crate::geom::spline_space::{
    contract, embed, tensor_fit, Cond, Interpolant, Linear, Monotone, Space, MAX_END_FACTOR,
};
use crate::kernel::Kernel;
use crate::math::{clamp_to, det, Vec3, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint};
use crate::nurbs::srf_basic::Surface;
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::offset::construction::bernstein::{
    cross_bounded, deriv_u3_bounded, deriv_v3_bounded, dot_bounded, Bernstein2, Binomials, Bounded,
    Bounded3,
};
use crate::query::api_queries::point_distance;

pub mod sources;

/// The common cubic space of a direction and each target's control points in it, refined
/// where the fit misses (#24604).
///
/// The start mesh cuts each interval of `base` (increasing, from 0 to 1) into `m₀` equal parts,
/// `m₀ = ⌈MIN_SPANS / intervals⌉`. Each round fits every target in the mesh's space and checks
/// it at [`SAMPLES`] of every span, the quarter points and the midpoint; every span where a
/// target is off by more than its tolerance at one of them is split in half, and the mesh is
/// graded ([`Mesh::grade`]). A G2 end gets one more knot in its end span, room for its second
/// derivative. `ders` counts the derivatives at each end; a target that gives fewer there (a
/// cross-boundary field at a corner, which is fitted free, #23840) is matched with values
/// inside the end span in their place. A mesh that fits on its start is the start mesh, so
/// such a network is built as with equal spans, bit for bit.
///
/// A fit that returns is within its tolerance at the quarter points and the midpoint of every
/// span. That is a sampled check, not a bound (`u` runs across a span):
/// - where the error has the shape of the Hermite remainder `u²(1 − u)²`, the midpoint is its
///   peak;
/// - where the target is a quartic on a span that the fit takes as one cubic piece, the error
///   there is `u (1 − u) q(u)` with `q` quadratic (the fit meets the target at every break),
///   and it is at most 1.8601 times the largest of its three samples: the Lebesgue constant
///   `max Σᵢ |u (1 − u) ℓᵢ(u) / (uᵢ (1 − uᵢ))|`, `ℓᵢ` the quadratic Lagrange basis on
///   `uᵢ = 1/4, 1/2, 3/4`, reached at `u = 0.128` and `0.872`. The quarter points alone give no
///   such constant: `u (1 − u)(u − 1/4)(u − 3/4)` is 0 at both;
/// - a feature narrower than a quarter of a span that lies between the samples and the breaks
///   is not seen.
///
/// The level `K` is the last one equal spans doubled reached: the smallest `k` with
/// `intervals m₀ 2^k · 2 > MAX_SPANS`. Up to it a span is split freely. The rules below judge a
/// span's misfit at its quarter points only. [`KINK_QUARTER`] and the length floor are
/// quarter-point values: the same kink reads 1.035 times as much at the midpoint, and so does a
/// lean's end-span misfit on equal spans. Judged with them, a midpoint miss refuses networks
/// that a check at the quarter points builds (a declared corner of 1.01° between lines of 18.4
/// to 18.8 mm, at 1e-4 mm). So a span at `K` or past it that misses only at its midpoint is
/// split, and refused as not fitted only where the floors of the last item forbid the split.
///
/// A span at `K` or past it that misses at a quarter point beside a joint where its target
/// breaks ([`breaks_at_joint`]: a corner, or a field that jumps) refuses the network at once:
/// the misfit there falls with `h` or not at all, and a coarser span across the joint only
/// lowers it on this side, so the miss is a miss on equal spans at this level too. A tangent
/// joint is split as any span is.
/// Any other miss at `K` or past it is judged only when both its neighbours are at `K` or past
/// it, as on equal spans at `K`: the misfit beside a jump of a derivative depends on the spans
/// on both sides, and a coarser neighbour makes it larger. A coarser neighbour is split with
/// it instead, and the miss is judged in a later round. A miss that is judged refuses the
/// network instead of splitting under the conditions below.
///
/// A span whose quarter-point misses the target's leaning ends account for is split instead,
/// down to the numerical floors below: the end span, and the spans beside it that the end
/// slope's error carries into ([`lean_responses`]). The error falls with the end span's width,
/// so narrowing compensates for an increased tangent strength without widening the tolerance.
/// An end span with two derivatives goes down to [`G2_LEAN_FLOOR`], not [`G2_END_FLOOR`], when
/// the leans account for every sample that misses, the midpoint included.
///
/// - half the target's polyline through the span's ends and its quarter points is shorter than
///   `L* = tol / (2 · 0.0766 sin(TANGENT_TOL / 2))` (about 746 tol). A kink of angle `θ` at a
///   break of equal spans leaves `2 · 0.0766 · L sin(θ/2)` in a span of length `L`
///   ([`KINK_QUARTER`]), so a span split only while half its polyline is at least `L*` does not
///   fit a kink above [`TANGENT_TOL`] there. Inside a span, on graded spans and near the
///   network's end a kink leaves less, so an undeclared kink up to about 1.3 times
///   `TANGENT_TOL`, and larger ones in the first spans from an end, can be fitted past `K`. The
///   polyline, not the chord, so that a hairpin is split;
/// - it is an end span at an end where a target gives two derivatives and its half width is
///   below [`G2_END_FLOOR`] ([`G2_LEAN_FLOOR`] for a miss the leans account for; the mesh is
///   shared, so a miss of any target there counts, and grading leaves an end span below the
///   general floor as it is), or any span whose half width is below `2 BREAK_GAP`
///   ([`BREAK_GAP`]).
///
/// More than [`MAX_SPANS`] spans refuse as the worst misfit of the round. Each round that does
/// not return splits a span or refuses, so at most `MAX_SPANS` rounds run; the kernel's cancel
/// token is polled each round and for each target.
#[allow(clippy::too_many_lines)] // one refinement loop: fit, check, refuse or split
pub fn fit_direction(
    k: &Kernel,
    base: &[f64],
    ders: [usize; 2],
    targets: &mut [Target],
    periodic: bool,
) -> Step<(Space, Vec<Vec<Vec3>>)> {
    let intervals = base.len().saturating_sub(1).max(1);
    // `intervals` is at least 1: a ceiling division, by a divisor that is never 0
    let m0 = (MIN_SPANS + intervals - 1)
        .checked_div(intervals)
        .unwrap_or(1);
    // The last level of equal spans: at most 6, as `intervals m₀` is at least MIN_SPANS.
    let mut last = 0u32;
    for level in 0..u32::BITS {
        last = level;
        let spans = intervals
            .checked_mul(m0)
            .and_then(|n| n.checked_mul(1usize.checked_shl(level)?))
            .and_then(|n| n.checked_mul(2));
        if spans.is_none_or(|n| n > MAX_SPANS) {
            break;
        }
    }
    let mut mesh = Mesh {
        base,
        m0: u64::try_from(m0).map_err(|_| internal("a span count"))?,
        spans: Vec::new(),
    };
    for interval in 0..base.len().saturating_sub(1) {
        for index in 0..mesh.m0 {
            mesh.spans.push(Span {
                interval,
                level: 0,
                index,
            });
        }
    }
    let kink = 2.0 * KINK_QUARTER * det::sin(TANGENT_TOL / 2.0);
    // The joints where a target breaks, each side read at the last level of equal spans of its
    // base interval: grading does not cross them.
    let mut corners: Vec<f64> = Vec::new();
    let level_k = mesh.parts(last)? as f64;
    for tg in targets.iter_mut() {
        k.check_cancelled(OP)?;
        let joints = tg.joints.clone();
        for j in joints {
            let at = base.iter().position(|b| (b - j).abs() <= BREAK_GAP);
            let side = |d: isize| {
                let i = at?;
                Some((base.get(i.checked_add_signed(d)?)? - base.get(i)?).abs())
            };
            let (Some(l), Some(r)) = (side(-1), side(1)) else {
                continue;
            };
            if breaks_at(tg, j, [l / level_k, r / level_k])? {
                corners.push(j);
            }
        }
    }
    let mut worst_seen: Option<Worst> = None;
    for _ in 0..=MAX_SPANS {
        k.check_cancelled(OP)?;
        let breaks = mesh.breaks()?;
        let spans = breaks.len().saturating_sub(1);
        let mut space = Space::with_breaks(3, &breaks)?;
        let br = |k: usize| breaks.get(k).copied().unwrap_or(0.0);
        let mid = |k: usize| (br(k) + br(k + 1)) / 2.0;
        let mut extra = Vec::new();
        if ders[0] >= 2 {
            extra.push(mid(0));
        }
        if ders[1] >= 2 {
            extra.push(mid(spans.saturating_sub(1)));
        }
        space = space.refined(&extra)?;
        let mut fits: Vec<EndFit> = Vec::new();
        let mut ctrls = Vec::new();
        let mut worst: Option<Worst> = None;
        let mut misses: Vec<Miss> = Vec::new();
        let mut givens: Vec<[usize; 2]> = Vec::new();
        for (ti, tg) in targets.iter_mut().enumerate() {
            k.check_cancelled(OP)?;
            let given = [0, 1].map(|e| {
                tg.ders
                    .get(e)
                    .map_or(0, Vec::len)
                    .min(ders.get(e).copied().unwrap_or(0))
            });
            givens.push(given);
            let fi = if let Some(fi) = fits.iter().position(|f| f.given == given) {
                fi
            } else {
                fits.push(EndFit::new(&space, &breaks, ders, given, periodic)?);
                fits.len() - 1
            };
            let fit = fits.get(fi).ok_or_else(|| internal("an end fit index"))?;
            let data: Vec<Vec3> = fit
                .interp
                .conds()
                .iter()
                .zip(&fit.kinds)
                .map(|(c, (end, order))| match order {
                    0 => (tg.value)(c.t),
                    o => tg
                        .ders
                        .get(*end)
                        .and_then(|d| d.get(o - 1))
                        .copied()
                        .ok_or_else(|| internal("a derivative is missing")),
                })
                .collect::<Step<_>>()?;
            let what = Some(tg.what);
            let ctrl = fit
                .interp
                .fit(&data)
                .map_err(|e| fit_failed(e.into(), what))?;
            let responses = lean_responses(fit, tg).map_err(|e| fit_failed(e, what))?;
            for s in 0..spans {
                let h = br(s + 1) - br(s);
                // A lean at the crossing this span ends at, if it accounts for a misfit here:
                // the end slope error leaves at most LEAN_PEAK h |d1| sin θ in the end span
                // (G2_LEAN_PEAK with two derivatives), and
                // that is at least the part of the misfit past the tolerance, so without the lean
                // the span would be within it.
                let end = match (s == 0, s + 1 == spans) {
                    (true, _) => Some(0),
                    (_, true) => Some(1),
                    _ => None,
                };
                let lean = end.and_then(|e| tg.lean.get(e).copied().flatten());
                let two = end.and_then(|e| given.get(e)).is_some_and(|n| *n >= 2);
                let peak = if two { G2_LEAN_PEAK } else { LEAN_PEAK };
                let (mut miss, mut quarter) = (0.0f64, 0.0f64);
                // only a target with a leaning end can have a miss the lean accounts for
                let mut leaned = !responses.is_empty();
                let mut leaned_all = leaned;
                for q in SAMPLES {
                    let t = br(s) + h * q;
                    let off = space.eval(&ctrl, t, 0)?.distance((tg.value)(t)?);
                    if off > tg.tol {
                        miss = miss.max(off);
                        let mut carried = 0.0;
                        for e in &responses {
                            carried += space.eval(e, t, 0)?.length();
                        }
                        let accounted = off - tg.tol <= carried;
                        leaned_all &= accounted;
                        // the late-miss rules judge the quarter points only
                        if q != 0.5 {
                            quarter = quarter.max(off);
                            leaned &= accounted;
                        }
                        if worst.as_ref().is_none_or(|(w, ..)| off / tg.tol > *w) {
                            let lean = lean.filter(|l| peak * h * l.slope >= off - tg.tol);
                            worst = Some((off / tg.tol, tg.what, off, tg.joint, lean));
                        }
                    }
                }
                if miss > 0.0 {
                    misses.push(Miss {
                        span: s,
                        target: ti,
                        off: miss,
                        ratio: miss / tg.tol,
                        quarter,
                        leaned,
                        leaned_all,
                    });
                }
            }
            ctrls.push(ctrl);
        }
        let Some(worst) = worst else {
            return Ok((space, ctrls));
        };
        // Misses at the last level of equal spans or past it, the worst first: refuse where
        // splitting would build what equal spans refused.
        let mut late: Vec<Miss> = misses
            .iter()
            .filter(|m| mesh.spans.get(m.span).is_some_and(|sp| sp.level >= last))
            .copied()
            .collect();
        late.sort_by(|a, b| b.ratio.total_cmp(&a.ratio));
        // An end where some target gives two derivatives: its end span has a floor.
        let g2 = [0, 1].map(|e| givens.iter().any(|g| g.get(e).is_some_and(|n| *n >= 2)));
        let mut cut = vec![false; mesh.spans.len()];
        for m in &misses {
            if let Some(c) = cut.get_mut(m.span) {
                *c = true;
            }
        }
        for Miss {
            span: s,
            target: ti,
            off,
            quarter,
            leaned,
            leaned_all,
            ..
        } in late
        {
            let (lo, hi) = (br(s), br(s + 1));
            let h = hi - lo;
            let end = match (s == 0, s + 1 == spans) {
                (true, _) => Some(0),
                (_, true) => Some(1),
                _ => None,
            };
            let two = end.and_then(|e| g2.get(e)).copied().unwrap_or(false);
            let g2_floor = if leaned_all {
                G2_LEAN_FLOOR
            } else {
                G2_END_FLOOR
            };
            let floor = (two && h / 2.0 < g2_floor) || h / 2.0 < 2.0 * BREAK_GAP;
            // A miss at the midpoint only is split, unless a floor forbids it: the rules below
            // take quarter-point values (KINK_QUARTER, the length floor).
            if quarter <= 0.0 {
                if floor {
                    let tg = targets.get(ti).ok_or_else(|| internal("a target index"))?;
                    return refuse(NetworkSurfaceRefusal::NotFitted {
                        what: tg.what,
                        off,
                        joint: named(tg.joint),
                    });
                }
                continue;
            }
            let off = quarter;
            {
                let tg = targets
                    .get_mut(ti)
                    .ok_or_else(|| internal("a target index"))?;
                // A corner first: a coarser span across it lowers the misfit on this side, so a
                // miss here is a miss on equal spans at this level too.
                if breaks_at_joint(tg, lo, hi)? {
                    return refuse(NetworkSurfaceRefusal::NotFitted {
                        what: tg.what,
                        off,
                        joint: named(tg.joint),
                    });
                }
            }
            // A miss is judged only between spans at the last level or past it, where equal
            // spans had the same mesh on both sides: the misfit beside a jump of a derivative
            // depends on the spans on both sides. A coarser neighbour is split with it instead.
            let mut coarse = false;
            for j in [s.checked_sub(1), s.checked_add(1)].into_iter().flatten() {
                if mesh.spans.get(j).is_some_and(|sp| sp.level < last) {
                    coarse = true;
                    if let Some(c) = cut.get_mut(j) {
                        *c = true;
                    }
                }
            }
            if coarse {
                continue;
            }
            let tg = targets
                .get_mut(ti)
                .ok_or_else(|| internal("a target index"))?;
            // Grade a lean's boundary layer rather than applying the interior kink's length
            // floor to it, within the numerical floors; the sampled fit decides when it is
            // close enough.
            if leaned && !floor {
                continue;
            }
            let refusal = NetworkSurfaceRefusal::NotFitted {
                what: tg.what,
                off,
                joint: named(tg.joint),
            };
            let mut length = 0.0;
            let mut prev: Option<Vec3> = None;
            for t in [lo, lo + h * 0.25, lo + h * 0.75, hi] {
                let p = (tg.value)(t)?;
                if let Some(q) = prev {
                    length += p.distance(q);
                }
                prev = Some(p);
            }
            if !gt(length / 2.0 * kink, tg.tol) || floor {
                return refuse(refusal);
            }
        }
        mesh.split(&cut)?;
        mesh.grade(&corners, g2)?;
        if mesh.spans.len() > MAX_SPANS {
            return refuse(not_fitted(worst));
        }
        worst_seen = Some(worst);
    }
    Err(worst_seen.map_or_else(
        || internal("a fit that neither fits nor misses"),
        |w| Stop::Refused(not_fitted(w)),
    ))
}

/// A surface through a curve network (see the module documentation): curves `u` in one
/// direction, `v` (possibly none) in the other. A refusal names the curves by their family and
/// their index in `u` or `v`.
///
/// # Errors
///
/// `InvalidInput` for tolerances that are not finite and positive; those of the surface's
/// construction. A failure of the spline space is not an error but the refusal
/// [`NetworkSurfaceRefusal::FitFailed`], which keeps its reason.
pub fn network_surface(
    k: &Kernel,
    u: Vec<NetworkCurve>,
    v: Vec<NetworkCurve>,
    tol: Tolerances,
) -> Result<std::result::Result<BSplineSurface, NetworkSurfaceRefusal>> {
    Ok(network_surface_with_sides(k, u, v, tol)?.map(|(s, _)| s))
}

/// [`network_surface`] with the curves at the surface's sides, as the network placed them
/// ([`NetworkSides`]): which curves a caller proves the sides on, and whether the surface is
/// closed round.
///
/// # Errors
///
/// As [`network_surface`].
pub fn network_surface_with_sides(
    k: &Kernel,
    u: Vec<NetworkCurve>,
    v: Vec<NetworkCurve>,
    tol: Tolerances,
) -> Result<std::result::Result<(BSplineSurface, NetworkSides), NetworkSurfaceRefusal>> {
    surface_within(k, u, v, tol, FOLD_EXTRA_CELLS)
}

/// [`network_surface_with_sides`] with `extra` cells of the fold check's work ([`check_folds`]).
pub fn surface_within(
    k: &Kernel,
    u: Vec<NetworkCurve>,
    v: Vec<NetworkCurve>,
    tol: Tolerances,
    extra: usize,
) -> Result<std::result::Result<(BSplineSurface, NetworkSides), NetworkSurfaceRefusal>> {
    match build(k, u, v, tol, extra).map_err(|e| fit_failed(e, None)) {
        Ok(s) => Ok(Ok(s)),
        Err(Stop::Refused(r)) => Ok(Err(r)),
        Err(Stop::Failed(e)) => Err(e),
    }
}

fn build(
    k: &Kernel,
    u: Vec<NetworkCurve>,
    v: Vec<NetworkCurve>,
    tol: Tolerances,
    extra: usize,
) -> Step<(BSplineSurface, NetworkSides)> {
    if !(tol.cross > 0.0 && tol.cross.is_finite() && tol.fit > 0.0 && tol.fit.is_finite()) {
        return Err(Stop::Failed(bad("the tolerances must be positive")));
    }
    if u.len() > MAX_NETWORK_CURVES || v.len() > MAX_NETWORK_CURVES {
        return refuse(NetworkSurfaceRefusal::TooManyCurves);
    }
    let id = |family: Family, index: usize| CurveId { family, index };
    let mut us: Vec<Track> = u
        .into_iter()
        .enumerate()
        .map(|(i, c)| Track::new(id(Family::U, i), c))
        .collect::<Step<_>>()?;
    let mut vs: Vec<Track> = v
        .into_iter()
        .enumerate()
        .map(|(i, c)| Track::new(id(Family::V, i), c))
        .collect::<Step<_>>()?;
    // Closed curves (their ends within the crossing tolerance) are the rings of a tube: the
    // surface is periodic along them. They go in the u-direction, whose curves are then all
    // closed (a point may stand for a ring of no size, the apex of a cone), and carry no
    // continuity condition yet; the curves across a tube lie inside the network, so they carry
    // none either. Closed curves both ways would close the surface both ways (a torus).
    for t in us.iter_mut().chain(vs.iter_mut()).filter(|t| !t.point) {
        t.closed = t
            .pts
            .first()
            .zip(t.pts.last())
            .is_some_and(|(a, b)| a.distance(*b) <= tol.cross);
    }
    let first_closed = |ts: &[Track]| ts.iter().find(|t| t.closed).map(|t| t.id);
    match (first_closed(&us), first_closed(&vs)) {
        (Some(u), Some(v)) => return refuse(NetworkSurfaceRefusal::ClosedBothWays { u, v }),
        (None, Some(_)) => std::mem::swap(&mut us, &mut vs),
        _ => {}
    }
    let closed = first_closed(&us).is_some();
    if closed {
        let open = us.iter().find(|t| !t.closed && !t.point).map(|t| t.id);
        if let (Some(closed), Some(open)) = (first_closed(&us), open) {
            return refuse(NetworkSurfaceRefusal::ClosedAndOpen { closed, open });
        }
        if let Some(t) = us.iter().find(|t| t.condition.is_some()) {
            return refuse(NetworkSurfaceRefusal::ClosedConditioned { curve: t.id });
        }
        if let Some(t) = vs.iter().find(|t| t.condition.is_some()) {
            return refuse(NetworkSurfaceRefusal::ConditionInside { curve: t.id });
        }
    }
    let conditioned = |ts: &[Track]| ts.iter().any(|t| t.condition.is_some());
    let both = conditioned(&us) && conditioned(&vs);
    if both {
        // Conditions on curves of both directions meet at corners: two curves each way, and
        // G1 only (the corners of G2 on both are not built yet).
        if us.len() < 2 || vs.len() < 2 {
            return refuse(NetworkSurfaceRefusal::ConditionsBothWays);
        }
        if us
            .iter()
            .chain(&vs)
            .any(|t| t.continuity() == Continuity::G2)
        {
            return refuse(NetworkSurfaceRefusal::CurvatureBothWays);
        }
    }
    // Conditions go on the u-curves (on both directions when both carry some), and there are
    // two u-curves where possible.
    if !closed
        && ((conditioned(&vs) && !both) || (us.len() < 2 && vs.len() >= 2 && !conditioned(&us)))
    {
        std::mem::swap(&mut us, &mut vs);
    }
    let size = us
        .iter()
        .chain(&vs)
        .flat_map(|t| t.pts.iter())
        .fold(None, |acc: Option<(Vec3, Vec3)>, p| {
            Some(acc.map_or((*p, *p), |(lo, hi)| lo_hi(lo, hi, *p)))
        });
    let size = size.map_or(0.0, |(lo, hi)| lo.distance(hi));
    match (us.len(), vs.len()) {
        (0, _) | (1, 0) => return refuse(NetworkSurfaceRefusal::TooFewCurves),
        (1, _) if !conditioned(&us) => return refuse(NetworkSurfaceRefusal::OneCurve),
        _ => {}
    }
    let (nu, nv) = (us.len(), vs.len());
    // A side collapsed to a point: one at most, with another curve beside it in its own direction,
    // and the curves the other way (if any) running from it to the far side.
    let points = |ts: &[Track]| ts.iter().filter(|t| t.point).count();
    match (points(&us), points(&vs)) {
        (0, 0) => {}
        (1, 0) if nu >= 2 && nv != 1 => {}
        (0, 1) if nv >= 2 && nu >= 2 => {}
        _ => return refuse(NetworkSurfaceRefusal::PointMisplaced),
    }

    // Crossings: x[i][j] where u-curve i meets v-curve j (s along u-curve i, r along v-curve j).
    // Where one of them is a point, the crossing is that point itself, so that every curve
    // through it is moved onto it and the side stays collapsed.
    let mut x: Vec<Vec<Crossing>> = Vec::new();
    for a in &mut us {
        let mut row = Vec::new();
        for b in &mut vs {
            let mut c = closest(a, b, tol.cross)?;
            if a.point {
                c.at = a.point(0.0)?;
            } else if b.point {
                c.at = b.point(0.0)?;
            }
            row.push(c);
        }
        x.push(row);
    }
    // The first curve of a direction that is not a point (orders are read along it).
    let first_curve = |ts: &[Track]| ts.iter().position(|t| !t.point).unwrap_or(0);
    if closed {
        seams(&mut us, &mut x, nv)?;
    }

    // Order and orient: the u-curves in their order along the first v-curve, each v-curve running
    // from the first u-curve to the last; likewise the v-curves along the first u-curve.
    if nv >= 1 && nu >= 2 {
        let mut order: Vec<usize> = (0..nu).collect();
        let j0 = first_curve(&vs);
        let r_at = |i: usize| cross_at(&x, i, j0).map_or(0.0, |c| c.r);
        order.sort_by(|a, b| r_at(*a).total_cmp(&r_at(*b)));
        us = reorder(us, &order);
        x = reorder(x, &order);
        for (j, vj) in vs.iter_mut().enumerate() {
            // A point runs no way: nothing to orient.
            if vj.point {
                continue;
            }
            let rs: Vec<f64> = (0..nu)
                .map(|i| cross_at(&x, i, j).map(|c| c.r))
                .collect::<Step<_>>()?;
            match direction(&rs) {
                Some(true) => {}
                Some(false) => {
                    vj.flipped = !vj.flipped;
                    for row in &mut x {
                        if let Some(c) = row.get_mut(j) {
                            c.r = 1.0 - c.r;
                        }
                    }
                }
                None => return refuse(NetworkSurfaceRefusal::OutOfOrder { curve: vj.id }),
            }
        }
    } else if nv >= 1 {
        // One conditioned u-curve: each v-curve starts on it.
        if let Some(row) = x.first_mut() {
            for (vj, c) in vs.iter_mut().zip(row.iter_mut()) {
                if c.r > 0.5 {
                    vj.flipped = !vj.flipped;
                    c.r = 1.0 - c.r;
                }
            }
        }
    }
    if nv >= 2 {
        let mut order: Vec<usize> = (0..nv).collect();
        let i0 = first_curve(&us);
        let s_at = |j: usize| cross_at(&x, i0, j).map_or(0.0, |c| c.s);
        order.sort_by(|a, b| s_at(*a).total_cmp(&s_at(*b)));
        vs = reorder(vs, &order);
        for row in &mut x {
            *row = reorder(std::mem::take(row), &order);
        }
        for (ui, row) in us.iter_mut().zip(x.iter_mut()) {
            if ui.point {
                continue;
            }
            if closed {
                // a ring's crossings run from its seam (the first curve across, at 0) round
                // it: three or more give its direction; fewer, [`ring_directions`]
                let ss: Vec<f64> = row.iter().skip(1).map(|c| c.s).collect();
                if nv >= 3 {
                    match direction(&ss) {
                        Some(true) => {}
                        Some(false) => flip_ring(ui, row),
                        None => return refuse(NetworkSurfaceRefusal::OutOfOrder { curve: ui.id }),
                    }
                }
                continue;
            }
            let ss: Vec<f64> = row.iter().map(|c| c.s).collect();
            match direction(&ss) {
                Some(true) => {}
                Some(false) => {
                    ui.flipped = !ui.flipped;
                    for c in row.iter_mut() {
                        c.s = 1.0 - c.s;
                    }
                }
                None => return refuse(NetworkSurfaceRefusal::OutOfOrder { curve: ui.id }),
            }
        }
    }
    if closed && nv < 3 {
        ring_directions(&mut us, &mut x)?;
    } else if nv < 2 {
        // No order along the u-curves: each runs the way the one before it does.
        for i in 1..nu {
            let (prev_point, this_point) = (track(&mut us, i - 1)?.point, track(&mut us, i)?.point);
            if this_point || prev_point {
                continue;
            }
            let prev = track(&mut us, i - 1)?;
            let (ps, pe) = (prev.point(0.0)?, prev.point(1.0)?);
            let this = track(&mut us, i)?;
            let (s, e) = (this.point(0.0)?, this.point(1.0)?);
            if s.distance(ps) + e.distance(pe) > s.distance(pe) + e.distance(ps) {
                this.flipped = !this.flipped;
                if let Some(row) = x.get_mut(i) {
                    for c in row.iter_mut() {
                        c.s = 1.0 - c.s;
                    }
                }
            }
        }
    }
    // Where every curve of a loft ends at one point, that point ([`Network::meet`]).
    let mut meet: [Option<Vec3>; 2] = [None, None];
    // (a ring has no ends)
    if nv == 0 && !closed {
        // A loft passes through the curves in turn, so along each end it runs through their ends
        // in turn. Two neighbours that meet at an end (cross there, within the crossing
        // tolerance) hold it still for one step; unless every curve ends at that point it then
        // has to move on, and a smooth path through a point it stands still at overshoots back
        // past it: the surface folds out past its curves. Curves that meet end to end are the
        // sides of a patch, not sections across it.
        for (slot, e) in meet.iter_mut().zip([0.0, 1.0]) {
            let ends: Vec<Vec3> = us.iter_mut().map(|t| t.point(e)).collect::<Step<_>>()?;
            if let Some(first) = common_end(&ends, tol.cross)? {
                // the side of a three-sided patch: the first curve's end stands for it
                if ends.len() >= 2 {
                    *slot = Some(first);
                }
                continue;
            }
            let meet =
                |a: Vec3, b: Vec3| -> Step<bool> { Ok(point_distance(a, b)?.value <= tol.cross) };
            for (i, w) in ends.windows(2).enumerate() {
                if let [a, b] = w {
                    if meet(*a, *b)? {
                        let (a, b) = (track(&mut us, i)?.id, track(&mut us, i + 1)?.id);
                        return refuse(NetworkSurfaceRefusal::MeetAtEnd { a, b });
                    }
                }
            }
        }
    }

    // A point is a side: the first or last curve of its direction.
    for ts in [&us, &vs] {
        for (i, t) in ts.iter().enumerate() {
            if t.point && i != 0 && i + 1 != ts.len() {
                return refuse(NetworkSurfaceRefusal::PointInside { curve: t.id });
            }
        }
    }
    // Conditions only on the first and last u-curve.
    for (i, t) in us.iter().enumerate() {
        if t.condition.is_some() && i != 0 && i + 1 != nu {
            return refuse(NetworkSurfaceRefusal::ConditionInside { curve: t.id });
        }
    }
    let end_order = [
        us.first().map_or(0, |t| t.continuity().order()),
        if nu >= 2 {
            us.last().map_or(0, |t| t.continuity().order())
        } else {
            0
        },
    ];
    // Conditions only on the first and last v-curve.
    for (j, t) in vs.iter().enumerate() {
        if t.condition.is_some() && j != 0 && j + 1 != nv {
            return refuse(NetworkSurfaceRefusal::ConditionInside { curve: t.id });
        }
    }
    let end_order_v = [
        vs.first().map_or(0, |t| t.continuity().order()),
        if nv >= 2 {
            vs.last().map_or(0, |t| t.continuity().order())
        } else {
            0
        },
    ];

    // Network parameters (a point has no positions along it to average).
    let rows: Vec<Vec<f64>> = x
        .iter()
        .zip(&us)
        .filter(|(_, t)| !t.point)
        .map(|(row, _)| row.iter().map(|c| c.s).collect())
        .collect();
    let v_ids: Vec<CurveId> = vs.iter().map(|t| t.id).collect();
    let ubar = if closed && nv >= 1 {
        // round a ring and back to its seam: the first curve across again, at 1
        let rows: Vec<Vec<f64>> = rows
            .iter()
            .map(|r| r.iter().copied().chain([1.0]).collect())
            .collect();
        let mut round = network_params(&rows, nv + 1, &v_ids)?;
        round.pop();
        round
    } else {
        network_params(&rows, nv, &v_ids)?
    };
    let vbar: Vec<f64> = if nv == 0 {
        chord_params(&mut us)?
    } else if nu >= 2 {
        let cols: Vec<Vec<f64>> = (0..nv)
            .filter(|j| vs.get(*j).is_some_and(|t| !t.point))
            .map(|j| {
                (0..nu)
                    .map(|i| cross_at(&x, i, j).map(|c| c.r))
                    .collect::<Step<_>>()
            })
            .collect::<Step<_>>()?;
        let u_ids: Vec<CurveId> = us.iter().map(|t| t.id).collect();
        network_params(&cols, nu, &u_ids)?
    } else {
        // One conditioned curve, crossed at the start of every v-curve.
        for (j, vj) in vs.iter().enumerate() {
            if cross_at(&x, 0, j)?.r * vj.length > tol.cross {
                let u0 = track(&mut us, 0)?.id;
                return refuse(NetworkSurfaceRefusal::MustStartOn { v: vj.id, u: u0 });
            }
        }
        vec![0.0]
    };
    // Likewise with curves both ways, where every u-curve ends at one point and no v-curve
    // crosses them there: two curves that meet at one end and a curve across their other ends
    // (solidcraft#17053). The side there is that point, as in a loft. Only one v-curve leaves
    // an end uncrossed: two or more cross at both ends, and one crossing at an end is placed
    // at it exactly ([`network_params`]).
    if !closed && nu >= 2 && nv >= 1 && points(&us) == 0 && points(&vs) == 0 {
        for (slot, e) in meet.iter_mut().zip([0.0, 1.0]) {
            if !ubar.contains(&e) {
                let ends: Vec<Vec3> = us.iter_mut().map(|t| t.point(e)).collect::<Step<_>>()?;
                *slot = common_end(&ends, tol.cross)?;
            }
        }
    }

    // A point is placed evenly: its crossings sit at the network parameters themselves.
    for (i, row) in x.iter_mut().enumerate() {
        for (j, c) in row.iter_mut().enumerate() {
            if us.get(i).is_some_and(|t| t.point) {
                c.s = ubar.get(j).copied().unwrap_or(c.s);
            }
            if vs.get(j).is_some_and(|t| t.point) {
                c.r = vbar.get(i).copied().unwrap_or(c.r);
            }
        }
    }

    let ends = |ts: &[Track]| Some([ts.first()?.id, ts.last()?.id]);
    let Some(u_ends) = ends(&us) else {
        return refuse(NetworkSurfaceRefusal::TooFewCurves);
    };
    // One open v-curve is a side only where it crosses the u-curves at their ends (its network
    // parameter is then that end exactly, [`network_params`]); crossing them partway, it lies
    // inside the surface.
    let inside = !closed && nv == 1 && ubar.first().is_some_and(|x| *x > 0.0 && *x < 1.0);
    let v_ends = ends(&vs)
        .filter(|_| !inside)
        .map(|[first, last]| [first, if closed { first } else { last }]);
    let sides = NetworkSides {
        closed,
        u_ends,
        v_ends,
    };
    let network = Network {
        x,
        ubar,
        vbar,
        nu,
        nv,
        size,
        end_order,
        end_order_v,
        both,
        meet,
        closed,
    };
    let mut made = construct(k, &mut us, &mut vs, &network, tol)?;
    if closed {
        // The seam: the clamped net's first and last columns are the surface at 0 and 1, the
        // same curve to rounding by the periodic fits; one curve exactly, so that the face's
        // seam edge is one edge.
        if let Some(first) = made.net.first().cloned() {
            if let Some(last) = made.net.last_mut() {
                *last = first;
            }
        }
    }
    if made.checks.is_empty() {
        return Ok((surface(&made.su, &made.sv, &made.net)?, sides));
    }
    let mut at_one = || at_strength_one(k, &mut us, &mut vs, &network, tol);
    check_folds(k, &made, &mut at_one, extra)?;
    Ok((surface(&made.su, &made.sv, &made.net)?, sides))
}

/// [`construct`] with every tangent strength set to 1, then put back: the surface the fold
/// check compares with ([`check_folds`]).
fn at_strength_one<'a>(
    kernel: &Kernel,
    us: &mut [Track<'a>],
    vs: &mut [Track<'a>],
    network: &Network,
    tol: Tolerances,
) -> Step<Made> {
    let mut given = Vec::new();
    for t in us.iter_mut().chain(vs.iter_mut()) {
        if let Some(c) = t.condition.as_mut() {
            given.push(c.strength);
            c.strength = 1.0;
        }
    }
    let made = construct(kernel, us, vs, network, tol);
    let mut given = given.into_iter();
    for t in us.iter_mut().chain(vs.iter_mut()) {
        if let Some(c) = t.condition.as_mut() {
            c.strength = given.next().unwrap_or(1.0);
        }
    }
    made
}

/// The strength-dependent part of [`build`]: the placements, the operators, the conditions'
/// fields, the fits and the sum, as a net with its spaces.
#[allow(clippy::too_many_lines)] // one construction, kept in the shape it was moved in
fn construct<'a>(
    kernel: &Kernel,
    mut us: &mut [Track<'a>],
    mut vs: &mut [Track<'a>],
    network: &Network,
    tol: Tolerances,
) -> Step<Made> {
    let Network {
        x,
        ubar,
        vbar,
        nu,
        nv,
        size,
        end_order,
        end_order_v,
        both,
        meet,
        closed: _,
    } = network;
    let (nu, nv, size, end_order, end_order_v, both) =
        (*nu, *nv, *size, *end_order, *end_order_v, *both);
    // Placements: each curve through its crossings at the network parameters, its speed where
    // it ends on a conditioned curve of the other direction scaled by that curve's tangent
    // strength. Conditions sit only on first and last curves: a curve's first node is its
    // crossing with the first curve across (network parameter 0), its last node its crossing
    // with the last one (1) where there are two or more ([`place_nodes`]).
    let ends_on = |ts: &[Track]| {
        let n = ts.len();
        [
            ts.first().map_or(1.0, Track::strength),
            if n >= 2 {
                ts.last().map_or(1.0, Track::strength)
            } else {
                1.0
            },
        ]
    };
    let (ends_u, ends_v) = (ends_on(vs), ends_on(us));
    let mut up = Vec::new();
    let periodic = network.closed;
    for (i, t) in us.iter_mut().enumerate() {
        let mut cross: Vec<(f64, f64, Vec3)> = (0..nv)
            .map(|j| {
                let c = cross_at(x, i, j)?;
                Ok((param(ubar, j)?, c.s, c.at))
            })
            .collect::<Step<_>>()?;
        // round a ring and back to its seam
        let count = match cross.first() {
            Some(&(_, _, at)) if periodic => {
                cross.push((1.0, 1.0, at));
                nv + 1
            }
            _ => nv,
        };
        let nodes = place_nodes(&cross, count);
        up.push(placement(t, &nodes, &cross, ends_u, periodic)?);
    }
    let mut vp = Vec::new();
    for (j, t) in vs.iter_mut().enumerate() {
        let cross: Vec<(f64, f64, Vec3)> = (0..nu)
            .map(|i| {
                let c = cross_at(x, i, j)?;
                Ok((param(vbar, i)?, c.r, c.at))
            })
            .collect::<Step<_>>()?;
        let nodes = place_nodes(&cross, nu);
        vp.push(placement(t, &nodes, &cross, ends_v, false)?);
    }

    // The operators across: Π_v over the u-curves and Π_u over the v-curves, each with the end
    // conditions of the curves it interpolates; and the plain ones (values at the crossings only)
    // the corrections are interpolated with. With conditions on the u-curves only, Π_u is plain.
    let across_v = Across::new(vbar, end_order)?;
    // Round rings, both periodic: the v-curves carry no conditions there.
    let across_u = match nv {
        0 => None,
        _ if periodic => Some(Across::periodic(ubar)?),
        _ => Some(Across::new(ubar, end_order_v)?),
    };
    let plain_u = match nv {
        0 => None,
        _ if periodic => Some(Across::periodic(ubar)?),
        _ => Some(Across::new(ubar, [0, 0])?),
    };
    let plain_v = if end_order_v == [0, 0] {
        None
    } else {
        Some(Across::new(vbar, [0, 0])?)
    };
    // A corner where conditioned curves of both directions meet needs one tangent plane for the
    // two faces (#23840). It is checked before the crossing curves are checked against each
    // face, which would otherwise name one of the two curves as leaving the other's face.
    for (eu, &ou) in end_order.iter().enumerate() {
        for (ev, &ov) in end_order_v.iter().enumerate() {
            if ou == 0 || ov == 0 {
                continue;
            }
            let i = if eu == 0 { 0 } else { nu.saturating_sub(1) };
            let j = if ev == 0 { 0 } else { nv.saturating_sub(1) };
            let fu = end_frame(us, &up, i, param(ubar, j)?)?;
            let fv = end_frame(vs, &vp, j, param(vbar, i)?)?;
            // the angle between the two tangent planes, whichever way each normal points
            let sin = fu.n.cross(fv.n).length().clamp(0.0, 1.0);
            if sin > det::sin(TANGENT_TOL) {
                return refuse(NetworkSurfaceRefusal::CreasedCorner {
                    u: track(us, i)?.id,
                    v: track(vs, j)?.id,
                    degrees: det::asin(sin).to_degrees(),
                });
            }
        }
    }

    // Cross-boundary conditions: for each conditioned end, the frame along it, the natural
    // derivatives, and the corrections that make them agree with the crossing curves.
    let ends = end_conditions(
        us,
        &up,
        vbar,
        vs,
        &vp,
        ubar,
        end_order,
        size,
        plain_u.as_ref(),
    )?;
    let ends_v = if end_order_v == [0, 0] {
        vec![None, None]
    } else {
        end_conditions(
            vs,
            &vp,
            ubar,
            us,
            &up,
            vbar,
            end_order_v,
            size,
            plain_v.as_ref(),
        )?
    };

    // The v-direction fields at each u-curve's crossing: the end derivatives of its fit.
    let mut cross_ders_v: Vec<[Vec3; 2]> = vec![[Vec3::ZERO; 2]; nu];
    for cond in ends_v.iter().flatten() {
        for (i, cd) in cross_ders_v.iter_mut().enumerate() {
            let (d1, _) = cond.derivatives(vs, &vp, plain_v.as_ref(), param(vbar, i)?)?;
            if let Some(slot) = cd.get_mut(cond.end) {
                *slot = d1;
            }
        }
    }
    // The fitting tolerance of each field (first cross derivative): 1e-4 of its size; and per
    // conditioned end of each family, for the fold check.
    let mut field_tols: Vec<f64> = Vec::new();
    let (mut tol_u, mut tol_v) = ([0.0f64; 2], [0.0f64; 2]);
    // How each curve leans out of the faces of the conditioned curves it crosses, at its ends.
    let (u_ids, v_ids): (Vec<CurveId>, Vec<CurveId>) = (
        us.iter().map(|t| t.id).collect(),
        vs.iter().map(|t| t.id).collect(),
    );
    let leans = |ends: &[Option<EndCondition>], ids: &[CurveId], k: usize| {
        [0, 1].map(|e| {
            let c = ends.get(e)?.as_ref()?;
            let &(slope, degrees) = c.lean.get(k)?;
            Some(Lean {
                boundary: *ids.get(c.curve)?,
                slope,
                degrees,
                strength: c.strength,
            })
        })
    };

    // Fit the u-direction: the u-curves, then each condition's first and second derivatives.
    // The fields take no derivative at their ends: at a corner the surface's twist is not theirs.
    let mut base_u: Vec<f64> = vec![0.0, 1.0];
    base_u.extend(ubar.iter().copied());
    if let Some(au) = &across_u {
        base_u.extend(au.knots());
    }
    if let Some(au) = &plain_u {
        base_u.extend(au.knots());
    }
    let u_joints = joint_breaks(us, &up, tol.cross);
    base_u.extend(u_joints.iter().flatten());
    let base_u = sorted_breaks(base_u);
    let (u_space, u_ctrl) = {
        let us_cell = std::cell::RefCell::new(&mut us);
        let up_ref = &up;
        let mut targets: Vec<Target> = Vec::new();
        for i in 0..nu {
            let (cid, joint) = {
                let tracks = borrowed(&us_cell)?;
                let t = tracks.get(i).ok_or_else(|| internal("a curve index"))?;
                (t.id, t.joint)
            };
            let cell = &us_cell;
            let cd = cross_ders_v.get(i).copied().unwrap_or([Vec3::ZERO; 2]);
            // the v-direction field where a conditioned v-curve ends this curve
            let ders = [0, 1].map(|e| {
                if end_order_v.get(e).copied().unwrap_or(0) >= 1 {
                    cd.get(e).copied().into_iter().collect()
                } else {
                    Vec::new()
                }
            });
            targets.push(Target {
                what: Fitted::Curve(cid),
                value: Box::new(move |t| {
                    let mut tracks = borrowed(cell)?;
                    let place = up_ref.get(i).ok_or_else(|| internal("a placement index"))?;
                    place.point(track(&mut tracks, i)?, t)
                }),
                ders,
                tol: tol.fit,
                joint,
                joints: u_joints.get(i).cloned().unwrap_or_default(),
                lean: leans(&ends_v, &v_ids, i),
            });
        }
        for cond in ends.iter().flatten() {
            let cid = borrowed(&us_cell)?
                .get(cond.curve)
                .map(|t| t.id)
                .ok_or_else(|| internal("a curve index"))?;
            let scale = cond.scale(&mut borrowed(&us_cell)?, up_ref, plain_u.as_ref())?;
            for order in 1..=cond.order {
                let cell = &us_cell;
                let au = plain_u.as_ref();
                let tolerance = scale.get(order - 1).copied().unwrap_or(1e-9) * 1e-4;
                if order == 1 {
                    field_tols.push(tolerance);
                    if let Some(slot) = tol_u.get_mut(cond.end) {
                        *slot = tolerance;
                    }
                }
                targets.push(Target {
                    what: Fitted::CrossTangent(cid),
                    value: Box::new(move |t| {
                        let mut tracks = borrowed(cell)?;
                        let (d1, d2) = cond.derivatives(&mut tracks, up_ref, au, t)?;
                        Ok(if order == 1 { d1 } else { d2 })
                    }),
                    ders: [Vec::new(), Vec::new()],
                    tol: tolerance,
                    joint: None,
                    joints: u_joints.get(cond.curve).cloned().unwrap_or_default(),
                    lean: [None, None],
                });
            }
        }
        fit_direction(kernel, &base_u, end_order_v, &mut targets, periodic)?
    };
    // Which fitted function is which: the u-curves, then per conditioned end its derivatives.
    let mut der_index: [[Option<usize>; 2]; 2] = [[None; 2]; 2];
    let mut next = nu;
    for cond in ends.iter().flatten() {
        for order in 1..=cond.order {
            if let Some(slot) = der_index
                .get_mut(cond.end)
                .and_then(|e| e.get_mut(order - 1))
            {
                *slot = Some(next);
            }
            next += 1;
        }
    }
    // The derivative data at each crossing of a conditioned boundary, exactly as the fitted
    // functions take them there.
    let mut cross_ders: Vec<[[Vec3; 2]; 2]> = vec![[[Vec3::ZERO; 2]; 2]; nv];
    for cond in ends.iter().flatten() {
        for (j, cd) in cross_ders.iter_mut().enumerate() {
            let (d1, d2) = cond.derivatives(us, &up, plain_u.as_ref(), param(ubar, j)?)?;
            if let Some(slot) = cd.get_mut(cond.end) {
                *slot = [d1, d2];
            }
        }
    }
    // The u-conditions whose strength is above 1, for the fold check on the built surface.
    let mut folds: Vec<FoldCheck> = Vec::new();
    for cond in ends.iter().flatten().filter(|c| c.strength > 1.0) {
        folds.push(FoldCheck {
            curve: track(us, cond.curve)?.id,
            strength: cond.strength,
            along_u: true,
            end: cond.end,
            tol: tol_u.get(cond.end).copied().unwrap_or(0.0),
        });
    }
    let nu_ctrl = u_space.count();
    let v_op_space = across_v.space().clone();
    let Some(across_u) = across_u else {
        // Curves in one direction only: the skinned surface.
        let mut pu = skinned(&across_v, &u_ctrl, &der_index, &[None, None], nu_ctrl)?;
        // Where every curve ends at one point the patch has three sides, and the side there
        // is that point: stored once, in every row. Each curve is fitted from its own end,
        // and two curves that end in one point, computed apart, end a rounding apart (one
        // sketch point read through two sketch planes: 9e-13 on a body 7000 long,
        // solidcraft#24714). Left so, the net has a fourth side of that length whose
        // direction is the rounding's: the surface turns through an angle along it, its
        // normal there is not the patch's, and no offset of the face is regular, while the
        // face over it has one vertex there. The curves' ends are within the crossing
        // tolerance of the point, as `build` found them to meet; what the surface leaves
        // each curve by is for the caller's bound of the curve from the surface, as the fit's is.
        collapse_sides(&mut pu, meet);
        return Ok(Made {
            su: u_space,
            sv: v_op_space,
            net: pu,
            checks: folds,
        });
    };

    // Fit the v-direction: the v-curves, with the conditioned ends' derivatives.
    let mut base_v: Vec<f64> = vec![0.0, 1.0];
    base_v.extend(vbar.iter().copied());
    base_v.extend(across_v.knots());
    if let Some(av) = &plain_v {
        base_v.extend(av.knots());
    }
    let v_joints = joint_breaks(vs, &vp, tol.cross);
    base_v.extend(v_joints.iter().flatten());
    let base_v = sorted_breaks(base_v);
    let (v_space, v_ctrl) = {
        let vs_cell = std::cell::RefCell::new(&mut vs);
        let vp_ref = &vp;
        let mut targets: Vec<Target> = Vec::new();
        for (j, cd) in cross_ders.iter().enumerate() {
            let (cid, joint) = {
                let tracks = borrowed(&vs_cell)?;
                let t = tracks.get(j).ok_or_else(|| internal("a curve index"))?;
                (t.id, t.joint)
            };
            let cell = &vs_cell;
            let take = |e: usize| -> Vec<Vec3> {
                let n = end_order.get(e).copied().unwrap_or(0);
                cd.get(e)
                    .map(|d| d.iter().take(n).copied().collect())
                    .unwrap_or_default()
            };
            let ders = [take(0), take(1)];
            targets.push(Target {
                what: Fitted::Curve(cid),
                value: Box::new(move |t| {
                    let mut tracks = borrowed(cell)?;
                    let place = vp_ref.get(j).ok_or_else(|| internal("a placement index"))?;
                    place.point(track(&mut tracks, j)?, t)
                }),
                ders,
                tol: tol.fit,
                joint,
                joints: v_joints.get(j).cloned().unwrap_or_default(),
                lean: leans(&ends, &u_ids, j),
            });
        }
        for cond in ends_v.iter().flatten() {
            let cid = borrowed(&vs_cell)?
                .get(cond.curve)
                .map(|t| t.id)
                .ok_or_else(|| internal("a curve index"))?;
            let scale = cond.scale(&mut borrowed(&vs_cell)?, vp_ref, plain_v.as_ref())?;
            let cell = &vs_cell;
            let av = plain_v.as_ref();
            let tolerance = scale.first().copied().unwrap_or(1e-9) * 1e-4;
            field_tols.push(tolerance);
            if let Some(slot) = tol_v.get_mut(cond.end) {
                *slot = tolerance;
            }
            targets.push(Target {
                what: Fitted::CrossTangent(cid),
                value: Box::new(move |t| {
                    let mut tracks = borrowed(cell)?;
                    cond.derivatives(&mut tracks, vp_ref, av, t).map(|d| d.0)
                }),
                ders: [Vec::new(), Vec::new()],
                tol: tolerance,
                joint: None,
                joints: v_joints.get(cond.curve).cloned().unwrap_or_default(),
                lean: [None, None],
            });
        }
        fit_direction(kernel, &base_v, end_order, &mut targets, false)?
    };
    // Which fitted function is which: the v-curves, then per conditioned end its field.
    let mut der_index_v: [Option<usize>; 2] = [None; 2];
    for (k, cond) in ends_v.iter().flatten().enumerate() {
        if let Some(slot) = der_index_v.get_mut(cond.end) {
            *slot = Some(nv + k);
        }
    }
    for cond in ends_v.iter().flatten().filter(|c| c.strength > 1.0) {
        folds.push(FoldCheck {
            curve: track(vs, cond.curve)?.id,
            strength: cond.strength,
            along_u: false,
            end: cond.end,
            tol: tol_v.get(cond.end).copied().unwrap_or(0.0),
        });
    }
    // The twist at each corner where conditioned curves of both directions meet
    // (`twist[eu][ev]`, #23840): the mean of the two fitted fields' derivatives there, exact from
    // their splines. The weights add to 1 ([`Weighted`]), so the twist cancels from the surface
    // and any value gives the same surface up to the fit. The mean is chosen because it makes
    // each residual's slope at the corner half the faces' disagreement, not all of it on one
    // side: that halves the misfit the corner cell holds and so doubles the cell
    // ([`fit_weighted`]).
    let mut twist = [[Vec3::ZERO; 2]; 2];
    if both {
        for cu in ends.iter().flatten() {
            for cv in ends_v.iter().flatten() {
                let fu = der_index
                    .get(cu.end)
                    .and_then(|e| e.first())
                    .copied()
                    .flatten()
                    .and_then(|k| u_ctrl.get(k))
                    .ok_or_else(|| internal("a u-field"))?;
                let fv = der_index_v
                    .get(cv.end)
                    .copied()
                    .flatten()
                    .and_then(|k| v_ctrl.get(k))
                    .ok_or_else(|| internal("a v-field"))?;
                let du = u_space.eval(fu, cv.end as f64, 1)?;
                let dv = v_space.eval(fv, cu.end as f64, 1)?;
                if let Some(slot) = twist.get_mut(cu.end).and_then(|r| r.get_mut(cv.end)) {
                    *slot = (du + dv) * 0.5;
                }
            }
        }
    }
    let twist_at = |eu: usize, ev: usize| {
        twist
            .get(eu)
            .and_then(|r| r.get(ev))
            .copied()
            .unwrap_or(Vec3::ZERO)
    };
    // With conditions both ways, each u-field's coarse part: its values at the crossings and the
    // corners' twists (Π_u of those data), in the u-direction's space.
    let mut coarse_u: [Option<Vec<Vec3>>; 2] = [None, None];
    if both {
        for cond in ends.iter().flatten() {
            let c = across_u.fit(|d| match d {
                Datum::Curve(j) => cross_ders
                    .get(j)
                    .and_then(|cd| cd.get(cond.end))
                    .map(|e| e[0])
                    .ok_or_else(|| internal("a crossing")),
                Datum::Der { end, order: 1 } => Ok(twist_at(cond.end, end)),
                _ => Ok(Vec3::ZERO),
            })?;
            if let Some(slot) = coarse_u.get_mut(cond.end) {
                *slot = Some(embed(across_u.space(), &c, &u_space)?);
            }
        }
    }
    let pu = skinned(&across_v, &u_ctrl, &der_index, &coarse_u, nu_ctrl)?;
    // Each v-field's coarse part across v (Π_v of its values at the u-curves and the corners'
    // twists): P_uv's data along that end, and with conditions both ways the field P_v carries
    // (in the v-direction's space).
    let mut cols_v: [Option<Vec<Vec3>>; 2] = [None, None];
    let mut coarse_v: [Option<Vec<Vec3>>; 2] = [None, None];
    for cond in ends_v.iter().flatten() {
        let col = across_v.fit(|d| match d {
            Datum::Curve(i) => Ok(cross_ders_v
                .get(i)
                .and_then(|cd| cd.get(cond.end))
                .copied()
                .unwrap_or(Vec3::ZERO)),
            Datum::Der { end, order: 1 } => Ok(twist_at(end, cond.end)),
            _ => Ok(Vec3::ZERO),
        })?;
        if both {
            if let Some(slot) = coarse_v.get_mut(cond.end) {
                *slot = Some(embed(&v_op_space, &col, &v_space)?);
            }
        }
        if let Some(slot) = cols_v.get_mut(cond.end) {
            *slot = Some(col);
        }
    }
    let nv_ctrl = v_space.count();
    // P_v: across u, row by row of the v-direction control points.
    let mut pv_rows: Vec<Vec<Vec3>> = Vec::new();
    for b in 0..nv_ctrl {
        pv_rows.push(across_u.fit(|d| {
            match d {
                Datum::Curve(j) => v_ctrl
                    .get(j)
                    .and_then(|c| c.get(b))
                    .copied()
                    .ok_or_else(|| internal("a v-curve")),
                Datum::Der { end, order: 1 } => {
                    if let Some(c) = coarse_v.get(end).and_then(Option::as_ref) {
                        return Ok(c.get(b).copied().unwrap_or(Vec3::ZERO));
                    }
                    Ok(der_index_v
                        .get(end)
                        .copied()
                        .flatten()
                        .and_then(|k| v_ctrl.get(k))
                        .and_then(|c| c.get(b))
                        .copied()
                        .unwrap_or(Vec3::ZERO))
                }
                _ => Ok(Vec3::ZERO),
            }
        })?);
    }
    // P_uv: the crossing points (and cross derivatives) across v, then across u.
    let mut cols: Vec<Vec<Vec3>> = Vec::new();
    for (j, cd) in cross_ders.iter().enumerate() {
        cols.push(across_v.fit(|d| {
            match d {
                Datum::Curve(i) => cross_at(x, i, j).map(|c| c.at),
                Datum::Der { end, order } => Ok(cd
                    .get(end)
                    .and_then(|e| e.get(order.wrapping_sub(1)))
                    .copied()
                    .unwrap_or(Vec3::ZERO)),
                Datum::Zero => Ok(Vec3::ZERO),
            }
        })?);
    }
    let nvop = v_op_space.count();
    let mut puv_rows: Vec<Vec<Vec3>> = Vec::new();
    for b in 0..nvop {
        puv_rows.push(across_u.fit(|d| {
            match d {
                Datum::Curve(j) => cols
                    .get(j)
                    .and_then(|c| c.get(b))
                    .copied()
                    .ok_or_else(|| internal("a crossing")),
                Datum::Der { end, order: 1 } => Ok(cols_v
                    .get(end)
                    .and_then(Option::as_ref)
                    .and_then(|c| c.get(b))
                    .copied()
                    .unwrap_or(Vec3::ZERO)),
                _ => Ok(Vec3::ZERO),
            }
        })?);
    }
    // Into the common space KU × KV and summed.
    let u_op_space = across_u.space().clone();
    let pu_full: Vec<Vec<Vec3>> = pu
        .iter()
        .map(|col| embed(&v_op_space, col, &v_space))
        .collect::<Result<_>>()?;
    let pv_cols = transpose(
        &pv_rows
            .iter()
            .map(|row| embed(&u_op_space, row, &u_space))
            .collect::<Result<Vec<_>>>()?,
    );
    let puv_rows_u: Vec<Vec<Vec3>> = puv_rows
        .iter()
        .map(|row| embed(&u_op_space, row, &u_space))
        .collect::<Result<_>>()?;
    let puv_cols: Vec<Vec<Vec3>> = transpose(&puv_rows_u)
        .iter()
        .map(|col| embed(&v_op_space, col, &v_space))
        .collect::<Result<_>>()?;
    let mut net = Vec::new();
    for a in 0..nu_ctrl {
        let col: Vec<Vec3> = (0..nv_ctrl)
            .map(|b| {
                let get = |m: &Vec<Vec<Vec3>>| {
                    m.get(a)
                        .and_then(|c| c.get(b))
                        .copied()
                        .unwrap_or(Vec3::ZERO)
                };
                get(&pu_full) + get(&pv_cols) - get(&puv_cols)
            })
            .collect();
        net.push(col);
    }
    // A side where every u-curve ends at one point is that point, as in a loft above.
    collapse_sides(&mut net, meet);
    if !both {
        return Ok(Made {
            su: u_space,
            sv: v_space,
            net,
            checks: folds,
        });
    }

    // Conditions both ways (#23840): `net` is the coarse Boolean sum C. Each field's residual
    // over its coarse part is added with Gregory's weight ([`Weighted`]).
    let flag = |order: [usize; 2]| [order[0] >= 1, order[1] >= 1];
    let mut terms: Vec<Weighted> = Vec::new();
    let mut rho_u: [Option<Vec<Vec3>>; 2] = [None, None];
    let mut rho_v: [Option<Vec<Vec3>>; 2] = [None, None];
    for cond in ends.iter().flatten() {
        let field = der_index
            .get(cond.end)
            .and_then(|e| e.first())
            .copied()
            .flatten()
            .and_then(|k| u_ctrl.get(k))
            .ok_or_else(|| internal("a u-field"))?;
        let coarse = coarse_u
            .get(cond.end)
            .and_then(Option::as_ref)
            .ok_or_else(|| internal("a coarse u-field"))?;
        let rho: Vec<Vec3> = field.iter().zip(coarse).map(|(f, c)| *f - *c).collect();
        let datum = Datum::Der {
            end: cond.end,
            order: 1,
        };
        let beta = across_v.fit(|d| Ok(if d == datum { 1.0 } else { 0.0 }))?;
        terms.push(Weighted {
            along_u: true,
            beta_space: v_op_space.clone(),
            beta,
            rho_space: u_space.clone(),
            rho: rho.clone(),
            family: flag(end_order),
            crossing: flag(end_order_v),
        });
        if let Some(slot) = rho_u.get_mut(cond.end) {
            *slot = Some(rho);
        }
    }
    for cond in ends_v.iter().flatten() {
        let field = der_index_v
            .get(cond.end)
            .copied()
            .flatten()
            .and_then(|k| v_ctrl.get(k))
            .ok_or_else(|| internal("a v-field"))?;
        let coarse = coarse_v
            .get(cond.end)
            .and_then(Option::as_ref)
            .ok_or_else(|| internal("a coarse v-field"))?;
        let rho: Vec<Vec3> = field.iter().zip(coarse).map(|(f, c)| *f - *c).collect();
        let datum = Datum::Der {
            end: cond.end,
            order: 1,
        };
        let beta = across_u.fit(|d| Ok(if d == datum { 1.0 } else { 0.0 }))?;
        terms.push(Weighted {
            along_u: false,
            beta_space: u_op_space.clone(),
            beta,
            rho_space: v_space.clone(),
            rho: rho.clone(),
            family: flag(end_order_v),
            crossing: flag(end_order),
        });
        if let Some(slot) = rho_v.get_mut(cond.end) {
            *slot = Some(rho);
        }
    }
    // The corners, each with the size of its smallest cell: along each edge the fit's cross
    // derivative is off by at most CORNER_PEAK |ρ'| ε ([`fit_weighted`]), with ρ' the other
    // field's residual slope at the corner, kept within the fields' tolerance.
    let tol_der = field_tols.iter().copied().fold(f64::INFINITY, f64::min);
    let mut corners: Vec<Corner> = Vec::new();
    for cu in ends.iter().flatten() {
        for cv in ends_v.iter().flatten() {
            let at = [cv.end as f64, cu.end as f64];
            let slope = |rho: &[Option<Vec<Vec3>>; 2], end: usize, space: &Space, x: f64| {
                rho.get(end)
                    .and_then(Option::as_ref)
                    .map_or(Ok(0.0), |r| space.eval(r, x, 1).map(Vec3::length))
            };
            let steep = slope(&rho_u, cu.end, &u_space, at[0])?
                .max(slope(&rho_v, cv.end, &v_space, at[1])?);
            corners.push(Corner {
                u: track(us, cu.curve)?.id,
                v: track(vs, cv.curve)?.id,
                at,
                cell: if gt(steep, 0.0) {
                    tol_der / (CORNER_PEAK * steep)
                } else {
                    f64::INFINITY
                },
            });
        }
    }
    let (fu, fv, weighted) = fit_weighted(&terms, &corners, &u_space, &v_space, tol.fit, tol_der)?;
    let mut net = embed_net(&net, &u_space, &v_space, &fu, &fv)?;
    for (col, add) in net.iter_mut().zip(&weighted) {
        for (p, w) in col.iter_mut().zip(add) {
            *p += *w;
        }
    }
    collapse_sides(&mut net, meet);
    Ok(Made {
        su: fu,
        sv: fv,
        net,
        checks: folds,
    })
}

/// The fold check's work: the kernel's cancel token, polled once per cell, and the cells left.
struct FoldWork<'k> {
    k: &'k Kernel,
    left: usize,
}

impl FoldWork<'_> {
    /// One cell's work: `Ok(false)` when the budget has run out; a cancel stops the
    /// construction.
    fn spend(&mut self) -> Step<bool> {
        self.k.check_cancelled(OP_FOLDS)?;
        if self.left == 0 {
            return Ok(false);
        }
        self.left -= 1;
        Ok(true)
    }
}

/// A tangent strength above 1 that folds the built surface is refused (see the module
/// documentation for the derivation): [`NetworkSurfaceRefusal::StrengthFolds`] where the
/// surface is shown to fold at the requested strengths and to be regular at strength 1, with
/// the largest strength shown to fit; [`NetworkSurfaceRefusal::StrengthNotProved`] where
/// neither is shown, or the work ran out. `at_one` builds the surface with every strength at
/// 1, only when the requested surface is not shown regular everywhere. `extra` is the cells
/// the check may enclose beyond one per patch of each surface ([`FOLD_EXTRA_CELLS`]).
fn check_folds(
    k: &Kernel,
    made: &Made,
    at_one: &mut dyn FnMut() -> Step<Made>,
    extra: usize,
) -> Step<()> {
    let Some(first) = made.checks.first() else {
        return Ok(());
    };
    let orients = orientations(&made.checks);
    let b = Binomials::new();
    let mut work = FoldWork { k, left: extra };
    let not_proved = |c: &FoldCheck, largest: f64| {
        refuse(NetworkSurfaceRefusal::StrengthNotProved {
            curve: c.curve,
            strength: c.strength,
            largest,
        })
    };
    // At the requested strengths alone: a surface shown regular on every cell builds.
    let patches = fold_patches(&made.su, &made.sv, &made.net, 0.0)?;
    work.left = work.left.saturating_add(patches.len());
    let mut stack = first_cells(patches, None)?;
    let mut shown = true;
    while let Some(cell) = stack.pop() {
        if !work.spend()? {
            return not_proved(first, 1.0);
        }
        match cell_sign(&cell.d, &orients, cell.h, &b)? {
            FoldSign::Regular => {}
            _ if cell.level < FOLD_LEVELS => stack.extend(cell.quarters()),
            _ => {
                shown = false;
                break;
            }
        }
    }
    if shown {
        return Ok(());
    }
    // Against strength 1, both surfaces in one space so that their patches are the same.
    let one = compared_with(at_one(), first)?;
    let (Ok(cu), Ok(cv)) = (
        Space::new(
            made.su.degree(),
            merged_knots(made.su.knots(), one.su.knots()),
        ),
        Space::new(
            made.sv.degree(),
            merged_knots(made.sv.knots(), one.sv.knots()),
        ),
    ) else {
        return not_proved(first, 1.0);
    };
    // Boehm insertion: each insertion moves a coefficient by at most `8 u M` (`M` the net's
    // largest coordinate, which convex combinations keep) and carries its error in a convex
    // combination: at most `γ_{9 n}` of `M` after `n` insertions each way.
    let common = |m: &Made| -> Step<Vec<FoldPatch>> {
        let size = m.net.iter().flatten().fold(0.0f64, |a, c| {
            a.max(c.x.abs()).max(c.y.abs()).max(c.z.abs())
        });
        let inserted = cu.knots().len().saturating_sub(m.su.knots().len())
            + cv.knots().len().saturating_sub(m.sv.knots().len());
        let net = embed_net(&m.net, &m.su, &m.sv, &cu, &cv)?;
        fold_patches(&cu, &cv, &net, gamma(9 * inserted) * size)
    };
    let (Ok(at_sigma), Ok(at_one)) = (common(made), common(&one)) else {
        return not_proved(first, 1.0);
    };
    work.left = work.left.saturating_add(at_sigma.len());
    let mut stack = first_cells(at_sigma, Some(at_one))?;
    let mut cells: Vec<(FoldCell, bool)> = Vec::new();
    let outcome = loop {
        let Some(cell) = stack.pop() else {
            break if cells.is_empty() {
                FoldOutcome::Regular
            } else {
                FoldOutcome::Strength {
                    cells: std::mem::take(&mut cells),
                }
            };
        };
        if !work.spend()? {
            break FoldOutcome::Spent;
        }
        let sigma = cell_sign(&cell.d, &orients, cell.h, &b)?;
        if sigma == FoldSign::Regular {
            continue;
        }
        let one = match &cell.one {
            Some(o) => cell_sign(o, &orients, cell.h, &b)?,
            None => FoldSign::Open,
        };
        if one == FoldSign::Regular && (sigma == FoldSign::Folds || cell.level == FOLD_LEVELS) {
            cells.push((cell, sigma == FoldSign::Folds));
        } else if cell.level < FOLD_LEVELS {
            stack.extend(cell.quarters());
        }
        // else strength 1 is not shown regular on this last cell either: not the strength's
    };
    let cells = match outcome {
        FoldOutcome::Regular => return Ok(()),
        FoldOutcome::Spent => return not_proved(first, 1.0),
        FoldOutcome::Strength { cells } => cells,
    };
    let folds = cells.iter().any(|c| c.1);
    // The largest strength that fits: the surface at `1 + τ (σ − 1)` for every strength `σ` is
    // estimated as strength 1's plus `τ` times the change to the requested one, exact at both
    // ends (and for a loft of G1 curves, which is linear in the strengths). On the cells found
    // it is regular at τ = 0; bisection gives the largest τ shown regular on all of them.
    let (mut good, mut bad) = (0.0, 1.0);
    'bisect: for _ in 0..FOLD_BISECTIONS {
        let mid = (good + bad) / 2.0;
        let mut fits = true;
        'cells: for (cell, _) in &cells {
            let Some(one) = &cell.one else {
                fits = false;
                break;
            };
            let blend = |o: &Bounded, s: &Bounded| -> Result<Bounded> {
                o.add_scaled(&s.sub(o, &b)?, mid, &b)
            };
            let mut d = [one[0].clone(), one[1].clone()];
            for (slot, (o, s)) in d.iter_mut().zip(one.iter().zip(&cell.d)) {
                let [ox, oy, oz] = o;
                let [sx, sy, sz] = s;
                *slot = [blend(ox, sx)?, blend(oy, sy)?, blend(oz, sz)?];
            }
            let mut stack = vec![FoldCell {
                rect: cell.rect,
                h: cell.h,
                level: cell.level,
                d,
                one: None,
            }];
            while let Some(c) = stack.pop() {
                if !work.spend()? {
                    break 'bisect;
                }
                match cell_sign(&c.d, &orients, c.h, &b)? {
                    FoldSign::Regular => {}
                    _ if c.level < FOLD_LEVELS => stack.extend(c.quarters()),
                    _ => {
                        fits = false;
                        break 'cells;
                    }
                }
            }
        }
        if fits {
            good = mid;
        } else {
            bad = mid;
        }
    }
    // Named: the check nearest the cells that fold (all found, if none folds), across its
    // curve; the first of those as near.
    let gap = |c: &FoldCheck| {
        cells
            .iter()
            .filter(|(_, f)| *f == folds)
            .map(|(cell, _)| {
                let [u0, u1, v0, v1] = cell.rect;
                let (lo, hi) = if c.along_u { (v0, v1) } else { (u0, u1) };
                let line = c.end as f64;
                (lo - line).abs().min((hi - line).abs())
            })
            .fold(f64::INFINITY, f64::min)
    };
    let named = made
        .checks
        .iter()
        .fold(first, |n, c| if gap(c) < gap(n) { c } else { n });
    let largest = 1.0 + good * (named.strength - 1.0);
    if folds {
        refuse(NetworkSurfaceRefusal::StrengthFolds {
            curve: named.curve,
            strength: named.strength,
            largest,
        })
    } else {
        not_proved(named, largest)
    }
}
