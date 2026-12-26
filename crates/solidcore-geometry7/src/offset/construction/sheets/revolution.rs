// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::sheets::revolution` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::offset::construction::sheets::revolution::*;
pub(crate) use ::solidcore_geometry5::offset::construction::sheets::revolution::*;


pub(crate) use joint::MAX_ORDER;

use super::{
    breakpoints, greville_of, interpolate_1d_held, invalid, joint_meets, judge_patches,
    offset_patches, patch_evals, patches, point_and_normal_in, positive, prove_patches,
    record_bound, sample_tables, sampled_patch_bound, smooth_pole_boundary, span_of, strip_of,
    Binomials, CertifiedOffset, PatchEval, PatchProof, PoleSide, ProofJob, DEGREE,
    MAX_REGULARITY_PATCHES, MAX_ROUNDS, MAX_SPANS, OP,
};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, MAX_DERIVATIVE};
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::insert_knots;
use crate::nurbs::srf_tool::p2::elevate_degree;
use crate::surface::offset_definition::offset_partials;

/// The certified offset of `s` by `d` built as a surface of revolution ([`recognise`]), within
/// `tol` at every parameter, in `s`'s parametrisation; `None` where the general net is built in
/// its place: where `s` is not one, where a pole of it has no offset (neither a common tangent
/// plane nor a regular meridian), and (#28777 review) where the turned construction fails for
/// any other reason than a cancel, as main built the general net for every surface: a failure
/// ([`Refusal::Failed`]), and a base, or the spans its joints hold, over [`MAX_SPANS`] spans or
/// [`MAX_REGULARITY_PATCHES`] patches ([`Refusal::OverBudget`]: [`MAX_SPANS`] does not count
/// the spans the base brings to the general net, which may still build it).
///
/// # Errors
///
/// A cancel or an empty fuel tank.
pub fn revolution_offset(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
) -> Result<Option<CertifiedOffset>> {
    revolution_offset_or_general(k, s, d, tol, Budget::FULL)
}

/// [`revolution_offset`] within `budget`.
///
/// # Errors
///
/// Those of [`revolution_offset`], with `budget` for its.
pub fn revolution_offset_or_general(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
    budget: Budget,
) -> Result<Option<CertifiedOffset>> {
    match turned(k, s, d, tol, budget) {
        Ok(made) => Ok(made),
        Err(Refusal::Failed(_) | Refusal::OverBudget(_)) => Ok(None),
        Err(Refusal::Stopped(e)) => Err(e),
    }
}

/// The turned construction within `budget`, saying why it made no net ([`Refusal`]).
pub fn turned(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
    budget: Budget,
) -> Result<Option<CertifiedOffset>, Refusal> {
    if !positive(d.abs()) || !positive(tol) {
        return Ok(None);
    }
    let Some(rev) = recognise(s) else {
        return Ok(None);
    };
    let b = Binomials::new();
    // (#28777 review) the net's spans and patches are at least the base's own (it keeps every
    // breakpoint of the base's and the circles' knots, refinement and holds only add), so a base
    // that is over the budget alone is refused here, before its patches are decomposed. Where it
    // has a pole, the strip beside the pole says first whether the pole has an offset here or the
    // general net is built instead, in work linear in the pole's circle spans
    let (p, q) = s.degrees();
    let base_spans = |knots: &[f64], deg: usize| -> Result<usize> {
        Ok(breakpoints(knots, deg)?.0.len().saturating_sub(1))
    };
    let (base_u, base_v) = (base_spans(s.u_knots(), p)?, base_spans(s.v_knots(), q)?);
    if over_budget(base_u, base_v, budget) {
        return if poles_have_offsets(k, s, &rev, d, tol)? {
            Err(Refusal::OverBudget(not_converged(0)))
        } else {
            Ok(None)
        };
    }
    let (ub, vb, ps) = patches(s)?;
    let evals = patch_evals(&ps);
    // the profile's parameter: the base's v, or its u where the circles run along v
    let (profile_knots, profile_deg) = if rev.swapped {
        (s.u_knots(), s.p())
    } else {
        (s.v_knots(), s.q())
    };
    let (pb, pb_mults) = breakpoints(profile_knots, profile_deg)?;
    let smooth: Vec<bool> = pb_mults
        .iter()
        .zip(1..)
        .map(|(&m, at)| {
            // (#28777 review) a cancel polled at each of the profile's joints
            k.check_cancelled(OP)?;
            if m == profile_deg {
                joint_meets(&ps, rev.swapped, at, d, tol, &b)
            } else {
                Ok(false)
            }
        })
        .collect::<Result<_>>()?;
    // the generator: the base at the circles' start
    let circle_start = rev
        .knots
        .first()
        .copied()
        .ok_or_else(|| invalid("circle knots"))?;
    // the pole rows. A smooth pole's offset is one point on the axis, from the common tangent
    // plane: its column is clamped there. A sharp pole's profile is regular there (only the
    // turn degenerates): its offset is a circle of radius `d cos a` about the axis, its point on
    // the generator the profile's offset along the meridian's limit normal (the pole patch's
    // once-divided form), taken as any other; a pole with neither is not this construction's
    let pole_sides = if rev.swapped {
        [PoleSide::U0, PoleSide::U1]
    } else {
        [PoleSide::V0, PoleSide::V1]
    };
    let profile_ends = [
        profile_knots
            .first()
            .copied()
            .ok_or_else(|| invalid("profile knots"))?,
        profile_knots
            .last()
            .copied()
            .ok_or_else(|| invalid("profile knots"))?,
    ];
    let mut pole_points = [None, None];
    for (((on, side), slot), end) in rev
        .poles
        .iter()
        .zip(pole_sides)
        .zip(&mut pole_points)
        .zip(profile_ends)
    {
        if *on {
            if let Some((pole, n)) = smooth_pole_boundary(k, &ps, side, d, tol)? {
                *slot = Some(pole + n * d);
            } else {
                let (u, v) = if rev.swapped {
                    (end, circle_start)
                } else {
                    (circle_start, end)
                };
                if point_and_normal_in(&ub, &vb, &evals, u, v).is_err() {
                    return Ok(None);
                }
            }
        }
    }
    let e0 = *rev
        .dirs
        .first()
        .ok_or_else(|| invalid("circle directions"))?;
    // The profile's continuity at each interior breakpoint, and the net's degree along it: a
    // profile of degree `p` carries at most `C^(p - 1)` at a knot, the order the net is built to
    // keep (at most [`MAX_ORDER`]); its degree is one more, so that its own inserted knots carry
    // it too, and at least the circles' [`DEGREE`]. At a breakpoint of multiplicity `m < p` the
    // base is `C^(p - m)` (its offset `G^(p - m)`: a plane curve's offset keeps its geometric
    // continuity, [`joint`]); at one of multiplicity `p` it is `G1` where [`joint_meets`] proved
    // its joint tangent continuous, a crease otherwise.
    let target = profile_deg.saturating_sub(1).clamp(1, MAX_ORDER);
    let net_deg = (target + 1).max(DEGREE);
    let joints: Vec<Joint> = pb
        .iter()
        .skip(1)
        .zip(pb_mults.iter().zip(&smooth))
        .map(|(&t, (&m, &tangent))| {
            k.check_cancelled(OP)?;
            let order = match profile_deg.checked_sub(m) {
                Some(c) if c > 0 => c.min(target),
                Some(0) if tangent => 1,
                _ => {
                    return Err(invalid(
                        "a crease inside the face: its offset is not one surface",
                    ))
                }
            };
            let [before, after] = profile_jets(s, &rev, e0, circle_start, t, d, order)?;
            Ok(Joint {
                at: t,
                order,
                sides: joint::one_jet(&before, &after, order)?,
            })
        })
        .collect::<Result<_>>()?;
    // (#28777 review) the holds' spans are mandatory too: the net's knots without any refinement
    // are the base's with the knots each span's two joints need ([`profile_net_knots`]), and every
    // later net holds them, so counted before the profile is interpolated and a net is built
    let circle_spans = if rev.swapped { base_v } else { base_u };
    let held_knots = profile_net_knots(&pb, &joints, net_deg, &[])?;
    let held_spans = breakpoints(&held_knots, net_deg)?.0.len().saturating_sub(1);
    if over_budget(circle_spans, held_spans, budget) {
        return Err(Refusal::OverBudget(not_converged(0)));
    }
    let mut extra_profile: Vec<f64> = Vec::new();
    let mut extra_circle: Vec<f64> = Vec::new();
    // The knots are first refined by sampling the exact offset on each patch
    // ([`sampled_patch_bound`], a fraction of a proof's cost), along the profile only: along its
    // circles the net is the offset exactly. The net sampling settles is then proved, and refined
    // by its proofs where it is not within `tol`. Sampling decides only which net is proved, never
    // its bound; where a sample fails or sampling spends its budget, the proofs start again from
    // the base's own knots, as they did without it.
    let mut sampling = true;
    let (mut sampled_rounds, mut proved_rounds) = (0, 0);
    loop {
        if sampling && sampled_rounds == budget.rounds {
            sampling = false;
            extra_profile.clear();
            extra_circle.clear();
        }
        if !sampling && proved_rounds == budget.rounds {
            break;
        }
        k.check_cancelled(OP)?;
        let kp = profile_net_knots(&pb, &joints, net_deg, &extra_profile)?;
        let gp = greville_of(&kp, net_deg);
        let last = gp.len().saturating_sub(1);
        // the profile's offset at the Greville abscissae, as (along the axis, from it, 0)
        let mut values = Vec::with_capacity(gp.len());
        for (j, &t) in gp.iter().enumerate() {
            // (#28777 review) a cancel polled at each Greville point: a profile of thousands
            // of spans evaluates as many exact offsets a round
            k.check_cancelled(OP)?;
            let clamp = match j {
                0 => pole_points[0],
                _ if j == last => pole_points[1],
                _ => None,
            };
            let at = if let Some(q) = clamp {
                q
            } else {
                let (u, v) = if rev.swapped {
                    (t, circle_start)
                } else {
                    (circle_start, t)
                };
                let (point, n) = point_and_normal_in(&ub, &vb, &evals, u, v)?;
                point + n * d
            };
            let rel = at - rev.origin;
            let r = if clamp.is_some() { 0.0 } else { rel.dot(e0) };
            values.push(Vec3::new(rel.dot(rev.axis), r, 0.0));
        }
        let held = joint_rows(&kp, &joints, net_deg)?;
        let mut profile = interpolate_1d_held(net_deg, &kp, &gp, &values, &held)?;
        // a pole's control point on the axis exactly, the circle rows on it one point
        for (on, end) in pole_points.iter().zip([0, profile.len().saturating_sub(1)]) {
            if let (Some(_), Some(c), Some(v)) = (on, profile.get_mut(end), values.get(end)) {
                *c = *v;
            }
        }
        let g = turned_net(&rev, &profile, net_deg, &kp, &extra_circle, pole_points)?;
        // certify it as any net, against the base
        let (gub, _) = breakpoints(g.u_knots(), g.p())?;
        let (gvb, _) = breakpoints(g.v_knots(), g.q())?;
        // the budget counts every span of the net, the base's and the ones its joints hold as
        // well as the ones refinement adds, before a patch of it is built, and so does their
        // product, the patches the net holds ([`MAX_REGULARITY_PATCHES`], as the regularity
        // test's): sampling past either starts the proofs from the base's own knots, the proofs
        // past it refuse
        if over_budget(
            gub.len().saturating_sub(1),
            gvb.len().saturating_sub(1),
            budget,
        ) {
            if sampling {
                sampling = false;
                extra_profile.clear();
                extra_circle.clear();
                continue;
            }
            break;
        }
        let gpatches = offset_patches(&g)?;
        // the patches to prove, row by row, each row's cancel check where a loop proving them
        // makes it; a malformed net that stops the walk is met after the proofs of the patches
        // before it, as a loop would meet it, a cancel at once
        let mut jobs: Vec<ProofJob<'_>> = Vec::new();
        let mut walk = Ok(());
        'rows: for (iu, row) in gpatches.iter().enumerate() {
            let (Some(&a), Some(&bb)) = (gub.get(iu), gub.get(iu + 1)) else {
                walk = Err(invalid("offset u breakpoint"));
                break;
            };
            // a cancel stops here: no queued proof is run for an operation no one waits for
            k.check_cancelled(OP)?;
            for (iv, gpatch) in row.iter().enumerate() {
                let (Some(&c), Some(&e)) = (gvb.get(iv), gvb.get(iv + 1)) else {
                    walk = Err(invalid("offset v breakpoint"));
                    break 'rows;
                };
                let (um, vm) = (0.5 * (a + bb), 0.5 * (c + e));
                let Some(spatch) = ps
                    .get(span_of(&ub, um))
                    .and_then(|r| r.get(span_of(&vb, vm)))
                else {
                    walk = Err(invalid("no base patch under an offset patch"));
                    break 'rows;
                };
                jobs.push(ProofJob {
                    spatch,
                    sub: [a, bb, c, e],
                    gpatch,
                    mid: (um, vm),
                });
            }
        }
        if sampling {
            sampled_rounds += 1;
            let tables = sample_tables(gpatches.iter().flatten());
            let judged = match judge_patches(k, &jobs, |j| {
                sampled_patch_bound(&ub, &vb, &evals, j.sub, j.gpatch, d, tol, j.mid, &tables)
                    .map(|(bound, _)| (bound, j.mid))
            }) {
                Ok(judged) => Some(judged),
                Err(e) if e.is_cancelled() || e.is_out_of_fuel() => {
                    return Err(Refusal::Stopped(e))
                }
                Err(_) => None,
            };
            walk?;
            k.check_cancelled(OP)?;
            let Some(judged) = judged else {
                // a sample failed: the proofs decide from the base's own knots
                sampling = false;
                extra_profile.clear();
                extra_circle.clear();
                continue;
            };
            let mut worst: f64 = 0.0;
            let mut add: Vec<f64> = Vec::new();
            for (bound, (um, vm)) in judged {
                worst = worst.max(bound);
                if bound > tol {
                    add.push(if rev.swapped { um } else { vm });
                }
            }
            if worst <= tol {
                // settled: this net is proved next
                sampling = false;
                continue;
            }
            add.sort_by(f64::total_cmp);
            add.dedup();
            add.retain(|x| !extra_profile.contains(x));
            extra_profile.extend(add);
            extra_profile.sort_by(f64::total_cmp);
            if extra_profile.len() > budget.spans {
                sampling = false;
                extra_profile.clear();
                extra_circle.clear();
            }
            continue;
        }
        proved_rounds += 1;
        let proofs: Vec<PatchProof> = prove_patches(k, &jobs, d, tol, &b)?;
        walk?;
        // a cancel that came while the proofs ran (they take no kernel) is met before the net
        // is accepted
        k.check_cancelled(OP)?;
        let mut worst: f64 = 0.0;
        let mut splits: [Vec<f64>; 2] = [Vec::new(), Vec::new()];
        for proof in &proofs {
            for (dir, split) in splits.iter_mut().zip(proof.splits) {
                dir.extend(split);
            }
            worst = worst.max(proof.bound);
        }
        if worst <= tol {
            let record_bound =
                record_bound(k, &ub, &vb, &ps, &gub, &gvb, &gpatches, &proofs, d, &b)?;
            return Ok(Some(CertifiedOffset {
                surface: g,
                bound: worst,
                record_bound,
                circle_joints: true,
            }));
        }
        // the splits, in the base's u and v, to the profile's and the circles' parameters
        let [su, sv] = splits;
        let (to_profile, to_circle) = if rev.swapped { (su, sv) } else { (sv, su) };
        for (extra, mut add) in [
            (&mut extra_profile, to_profile),
            (&mut extra_circle, to_circle),
        ] {
            add.sort_by(f64::total_cmp);
            add.dedup();
            add.retain(|x| !extra.contains(x));
            extra.extend(add);
            extra.sort_by(f64::total_cmp);
        }
        if extra_profile.len() > budget.spans || extra_circle.len() > budget.spans {
            break;
        }
    }
    // (#28777 review) not certified within the budget: [`revolution_offset`] builds the general
    // net in its place, as main did
    Err(Refusal::Failed(not_converged(proved_rounds)))
}

/// Whether every pole of `rev` has an offset in this construction: a common tangent plane
/// ([`smooth_pole_boundary`]) or a meridian regular at the circles' start, read from the strip of
/// `s` beside the pole alone ([`strip_of`], which polls the cancel token), as
/// [`turned`] reads it from the patches of a base within its budget.
///
/// # Errors
///
/// A cancel; those of the strip's decomposition and arithmetic.
fn poles_have_offsets(k: &Kernel, s: &Nurb, rev: &Revolution, d: f64, tol: f64) -> Result<bool> {
    let sides = if rev.swapped {
        [PoleSide::U0, PoleSide::U1]
    } else {
        [PoleSide::V0, PoleSide::V1]
    };
    let end = |knots: &[f64]| match (knots.first(), knots.last()) {
        (Some(&lo), Some(&hi)) => Ok([lo, hi]),
        _ => Err(invalid("no knots")),
    };
    let ([u0, u1], [v0, v1]) = (end(s.u_knots())?, end(s.v_knots())?);
    for (on, side) in rev.poles.iter().zip(sides) {
        if !*on {
            continue;
        }
        let Some(strip) = strip_of(k, s, [u0, u1, v0, v1], side)? else {
            return Ok(false);
        };
        if smooth_pole_boundary(k, &strip, side, d, tol)?.is_some() {
            continue;
        }
        let (u, v) = match side {
            PoleSide::U0 | PoleSide::V0 => (u0, v0),
            PoleSide::U1 => (u1, v0),
            PoleSide::V1 => (u0, v1),
        };
        let regular = strip
            .first()
            .and_then(|row| row.first())
            .is_some_and(|patch| PatchEval::of(patch).point_and_normal(u, v).is_ok());
        if !regular {
            return Ok(false);
        }
    }
    Ok(true)
}
