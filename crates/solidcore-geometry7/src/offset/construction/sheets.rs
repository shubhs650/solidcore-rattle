// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::sheets` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::offset::construction::sheets::*;
pub(crate) use ::solidcore_geometry3::offset::construction::sheets::*;
pub(crate) use ::solidcore_geometry5::offset::construction::sheets::*;
pub(crate) use ::solidcore_geometry6::offset::construction::sheets::*;

use crate::blend::fillet_section::certificate::nurbs_partials_over_box;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::{Result, SolidError};
use crate::geom::certified::{next_down, next_up};
use crate::geom::nurbs_enclosure::{knot_cuts, partials_over_piece, Shift};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::nurbs_srf::{decompose_srf, srf_band_bezier};
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};

use super::bernstein::{
    add3_bounded, basis_table, cross, cross_bounded, deriv_u3, deriv_u3_bounded, deriv_v3,
    deriv_v3_bounded, div_v1_3, div_v1_3_bounded, dot, dot_bounded, eval3, flip_v3, mul3,
    mul3_bounded, restrict3, rounded_up, scale3, scale3_bounded, sub3, sub3_bounded, transpose_uv3,
    unbounded3, Bernstein2, Bernstein3, Binomials, Bounded, Bounded3, MAX_DEGREE,
};

pub mod revolution;

/// (#28777 review) The point the side `side` of the parameter box `uv_box` of `s` collapses
/// to, where it does: the strip's boundary control points coincide to rounding
/// ([`collapsed_pole`] on [`strip_of`]), so the boundary is one point and every derivative
/// along it vanishes there. That is all the limits of the normal at a collapsed boundary need
/// (`N = S_u x S_v` vanishes there and its first-order part `N1` gives the normal, turning or
/// not); whether the offset collapses there too is [`smooth_pole_boundary`]'s question, the
/// construction's. Work linear in the side's spans ([`strip_of`]), the cancel token polled at
/// each of its patches. `None` where the side does not collapse, or the box has no strip.
///
/// # Errors
///
/// A cancel; those of the Bezier decomposition.
pub fn collapsed_on_side(
    k: &Kernel,
    s: &Nurb,
    uv_box: [f64; 4],
    side: PoleSide,
) -> Result<Option<Vec3>> {
    match strip_of(k, s, uv_box, side)? {
        Some(ps) => collapsed_pole(k, &ps, side),
        None => Ok(None),
    }
}

/// [`patch_proof`] of every job, in the jobs' order ([`judge_patches`]).
///
/// # Errors
///
/// Those of [`patch_proof`].
pub fn prove_patches(
    k: &Kernel,
    jobs: &[ProofJob<'_>],
    d: f64,
    tol: f64,
    b: &Binomials,
) -> Result<Vec<PatchProof>> {
    judge_patches(k, jobs, |j| {
        patch_proof(j.spatch, j.sub, j.gpatch, d, tol, b, j.mid)
    })
}

/// `offset_net_bound`: the distance of the net `g` from the offset `S + d n` of the base `s`,
/// proved from the two numbers alone: the sheet's certificate on each patch, the smaller of the
/// patch's bound and its quarter patches' (no tolerance, so a writer and a reader that hold the
/// same numbers prove the same value). `g`'s parameters reach `s`'s by `map` (the affine map of
/// each direction, `(a, b)` with `b > 0`, the orientation the offset definition gives the net).
/// Each patch of `g` must lie in one patch of `s` once mapped; a net whose patch crosses a base
/// breakpoint is refused, not certified.
///
/// # Errors
///
/// `InvalidInput` for a net with a weight that is not positive, a net not of degree 3 to [`MAX_NET_DEGREE`] in each direction, a non-finite or zero distance, or a
/// patch that crosses a breakpoint of the base; `Degenerate` where a normal vanishes; a
/// cancel.
pub fn offset_net_bound(
    k: &Kernel,
    s: &Nurb,
    g: &Nurb,
    map: [AxisMap; 2],
    d: f64,
) -> Result<f64> {
    use crate::geom::certificates::{proved_once, Rigor};
    // check-once: a pure function of these numbers (it reads no tolerance), proved once where the
    // sheet is built and read back by the record's writer and reader and by every later stage
    // that meets the same numbers, on any kernel sharing the certificates
    let key = offset_net_key(k, s, g, map, d);
    // (it proves whatever "Certify geometry" says: a fast run's proof serves the certified run)
    proved_once(k, key, Rigor::Proved, || {
        prove_offset_net_bound(k, s, g, map, d)
    })
}

/// [`offset_net_bound`] proved now.
fn prove_offset_net_bound(
    k: &Kernel,
    s: &Nurb,
    g: &Nurb,
    map: [AxisMap; 2],
    d: f64,
) -> Result<f64> {
    let base = (s, patches);
    net_bound_by(k, base, g, map, d, |spatch, sub, gpatch, b, worst| {
        let forms = error_forms_for_patch(spatch, sub, gpatch, d, b)?;
        Ok(include_patch_bound(worst, forms.bound(d), || {
            forms.quarter_bound(d).0
        }))
    })
}

/// The bound a record made before #28777 states for these numbers, bit for bit: then
/// [`offset_net_bound`] left the rounding of its forms out ([`ErrorForms::bound_unrounded`])
/// and divided out a weight that is the same on a whole base patch
/// ([`divide_constant_weight`]), so what it stored can lie below what is proved now. A reader
/// compares a stored bound the proof passes with this, to tell such a record from a net its
/// definition does not describe. Never a certificate.
///
/// # Errors
///
/// Those of [`offset_net_bound`]; `InvalidInput` for a net with a weight other than one or not
/// bicubic, which no such record holds.
pub fn offset_net_bound_unrounded(
    k: &Kernel,
    s: &Nurb,
    g: &Nurb,
    map: [AxisMap; 2],
    d: f64,
) -> Result<f64> {
    let net = polynomial_form(g)?;
    if net.is_rational() || net.degrees() != (DEGREE, DEGREE) {
        return Err(invalid("a net is a polynomial bicubic spline"));
    }
    let base = (s, |s: &Nurb| patches_by(s, divide_constant_weight));
    net_bound_by(k, base, g, map, d, |spatch, sub, gpatch, b, worst| {
        let forms = error_forms_by(ErrorForms::new_unmoved, spatch, sub, gpatch, d, b)?;
        Ok(include_patch_bound(worst, forms.bound_unrounded(d), || {
            // the quarters in the order `quarter_bound` takes them
            let [low_u, high_u] = forms.halves(true);
            let [q00, q01] = low_u.halves(false);
            let [q10, q11] = high_u.halves(false);
            [q00, q10, q01, q11]
                .iter()
                .map(|q| q.bound_unrounded(d))
                .fold(0.0, f64::max)
        }))
    })
}

/// The certified offset of `s` by `d` along its normal (`S_u x S_v`, as the NURB's),
/// to within `tol` at every parameter, over `s`'s whole domain and in its
/// parametrisation (`O(u, v) = S(u, v) + d n(u, v)`).
///
/// # Errors
///
/// `InvalidInput` for a surface with a crease inside it (the normal jumps), a weight
/// that is not positive or a 2D net; [`SolidError::Degenerate`] where the normal
/// vanishes; [`SolidError::NotConverged`] when no certificate within `tol` is reached
/// in [`MAX_ROUNDS`] rounds or [`MAX_SPANS`] spans (a pole, or a fold the regularity
/// test let through).
pub fn certified_offset(k: &Kernel, s: &Nurb, d: f64, tol: f64) -> Result<CertifiedOffset> {
    // (#28775) a surface of revolution's offset turned as one, its profile's offset the only
    // thing approximated
    if let Some(made) = revolution::revolution_offset(k, s, d, tol)? {
        return Ok(made);
    }
    offset_net(k, s, d, tol, Judge::Proved, false)?.ok_or_else(|| invalid("an unbudgeted net"))
}

/// [`certified_offset`] at `tol`, unless its net needs more knots than its budget
/// ([`RELAX_AFTER_PER_SPAN`]): then fitted again from the start at `coarsest` (where that
/// is coarser), whose bound the net states. `coarsest` no finer than `tol`.
///
/// # Errors
///
/// Those of [`certified_offset`].
pub fn certified_offset_within(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
    coarsest: f64,
) -> Result<CertifiedOffset> {
    // (#28775) a surface of revolution's offset turned as one at `tol`: its net is its profile's
    // offset turned, never a runaway fit of the base
    if let Some(made) = revolution::revolution_offset(k, s, d, tol)? {
        return Ok(made);
    }
    general_offset_within(k, s, d, tol, coarsest)
}

/// [`certified_offset_within`]'s general net ([`offset_net`]), without the turned construction:
/// for a base [`revolution::revolution_offset`] has already declined.
fn general_offset_within(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
    coarsest: f64,
) -> Result<CertifiedOffset> {
    let unbudgeted = |tol| {
        offset_net(k, s, d, tol, Judge::Proved, false)?.ok_or_else(|| invalid("an unbudgeted net"))
    };
    if coarsest > tol {
        if let Some(made) = offset_net(k, s, d, tol, Judge::Proved, true)? {
            return Ok(made);
        }
        return unbudgeted(coarsest);
    }
    unbudgeted(tol)
}

/// [`certified_offset`] for "Certify geometry" off: the same net, refined until the
/// distance from the exact offset sampled on every patch ([`SAMPLES`] by [`SAMPLES`]
/// middles), times [`SAMPLED_BOUND_FACTOR`], is within `tol`; that is the bound it states,
/// not proved. Where sampling does not reach `tol` in the budget, or a sample fails, the
/// net is [`certified_offset`]'s, proved, so nothing it builds is refused here that the
/// certified construction would build. The flag says which: `true` for a sampled net.
///
/// # Errors
///
/// A cancel or an empty fuel tank; those of [`certified_offset`].
pub fn sampled_offset(k: &Kernel, s: &Nurb, d: f64, tol: f64) -> Result<(CertifiedOffset, bool)> {
    sampled_offset_within(k, s, d, tol, tol)
}

/// Whether the offset of `s` by `d`, sampled to `tol` ([`sampled_offset`]'s net), needs more
/// knots than its budget ([`RELAX_AFTER_PER_SPAN`]): a runaway fit, which an offset gives a
/// coarser tolerance before it builds anything ([`certified_offset_within`]). `false` where the
/// net cannot be made (the offset's own construction then says why).
///
/// # Errors
///
/// A cancel or an empty fuel tank.
pub fn offset_fit_runs_away(k: &Kernel, s: &Nurb, d: f64, tol: f64) -> Result<bool> {
    match remembered_sampled_net(k, s, d, tol) {
        Ok(made) => Ok(made.is_none()),
        Err(e) if e.is_cancelled() || e.is_out_of_fuel() => Err(e),
        Err(_) => Ok(false),
    }
}

/// [`offset_net`] sampled at `tol` with its knot budget, remembered ([`SampledNetMemo`]).
fn remembered_sampled_net(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
) -> Result<Option<CertifiedOffset>> {
    let key = sampled_net_key(k, s, d, tol);
    if let Some(hit) = key.and_then(|key| remembered(k, key)) {
        return Ok(hit.net());
    }
    let made = offset_net(k, s, d, tol, Judge::Sampled, true)?;
    if let Some(key) = key {
        let kept = Sampled::of(made.clone());
        with_sampled_nets(k, |memo| {
            if memo.entries.len() >= MOST_SAMPLED_NETS {
                memo.entries.clear();
            }
            memo.entries.insert(key, kept);
        });
    }
    Ok(made)
}

/// [`sampled_offset`] at `tol`, fitted again at `coarsest` where its net needs more knots
/// than its budget, as [`certified_offset_within`].
///
/// # Errors
///
/// Those of [`sampled_offset`].
pub fn sampled_offset_within(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
    coarsest: f64,
) -> Result<(CertifiedOffset, bool)> {
    // (#28775) a surface of revolution's net is proved as cheaply as sampled
    if let Some(made) = revolution::revolution_offset(k, s, d, tol)? {
        return Ok((made, false));
    }
    let budgeted = coarsest > tol;
    // the net the runaway detection sampled at `tol` before the operation built anything
    // ([`offset_fit_runs_away`]), taken again instead of fitted twice: a budgeted fit that
    // stays in its budget is the unbudgeted one, bit for bit
    let first = match sampled_net_key(k, s, d, tol).and_then(|key| remembered(k, key)) {
        Some(Sampled::Net(made)) => Ok(Some(made)),
        Some(Sampled::RanAway) if budgeted => Ok(None),
        _ => offset_net(k, s, d, tol, Judge::Sampled, budgeted),
    };
    let sampled = match first {
        Ok(Some(made)) => Ok(made),
        Ok(None) => offset_net(k, s, d, coarsest, Judge::Sampled, false)
            .and_then(|made| made.ok_or_else(|| invalid("an unbudgeted net"))),
        Err(e) => Err(e),
    };
    match sampled {
        Ok(made) => Ok((made, true)),
        Err(e) if e.is_cancelled() || e.is_out_of_fuel() => Err(e),
        Err(_) => Ok((general_offset_within(k, s, d, tol, coarsest)?, false)),
    }
}

/// [`certified_offset`] and [`sampled_offset`]: the net refined until every patch is within
/// `tol`, judged as `judge` says.
fn offset_net(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
    judge: Judge,
    budgeted: bool,
) -> Result<Option<CertifiedOffset>> {
    if !positive(d.abs()) || !positive(tol) {
        return Err(invalid("a zero offset distance or tolerance"));
    }
    let b = Binomials::new();
    let (p, q) = s.degrees();
    let (sub, sub_mults) = breakpoints(s.u_knots(), p)?;
    let (svb, svb_mults) = breakpoints(s.v_knots(), q)?;
    let (ub, vb, ps) = patches(s)?;
    let evals = patch_evals(&ps);
    // the joints at multiplicity p (q) proved tangent continuous (an exact extension's)
    let smooth = |mults: &[usize], deg: usize, along_u: bool| -> Result<Vec<bool>> {
        mults
            .iter()
            .zip(1..)
            .map(|(&m, at)| {
                if m == deg {
                    joint_meets(&ps, along_u, at, d, tol, &b)
                } else {
                    Ok(false)
                }
            })
            .collect()
    };
    let smooth_u = smooth(&sub_mults, p, true)?;
    let smooth_v = smooth(&svb_mults, q, false)?;
    // a base closed on itself tangent continuously: its offset is closed so too
    let seams = [seam_meets(s, true, d, tol)?, seam_meets(s, false, d, tol)?];
    // On a smooth order-1 polar cap boundary, the exact offset is one constant point
    // `pole + n_apex * d` across all patches touching that boundary; evaluating it once from
    // the common tangent plane avoids narrow-span derivative noise and spline ringing.
    let mut pole_clamps: Vec<(PoleSide, Vec3)> = Vec::new();
    for side in [PoleSide::U0, PoleSide::U1, PoleSide::V0, PoleSide::V1] {
        if let Some((pole, n_apex)) = smooth_pole_boundary(k, &ps, side, d, tol)? {
            pole_clamps.push((side, pole + n_apex * d));
        }
    }
    let mut extra_u: Vec<f64> = Vec::new();
    let mut extra_v: Vec<f64> = Vec::new();
    // the knots each direction may take before a budgeted fit gives up at `tol`
    let allowed = |breaks: &[f64]| {
        breaks
            .len()
            .saturating_sub(1)
            .saturating_mul(RELAX_AFTER_PER_SPAN)
            .max(RELAX_AFTER_MIN)
    };
    let (allowed_u, allowed_v) = (allowed(&sub), allowed(&svb));
    for _round in 0..MAX_ROUNDS {
        k.check_cancelled(OP)?;
        if budgeted && (extra_u.len() > allowed_u || extra_v.len() > allowed_v) {
            return Ok(None);
        }
        let ku = offset_knots(&sub, &sub_mults, &smooth_u, p, &extra_u)?;
        let kv = offset_knots(&svb, &svb_mults, &smooth_v, q, &extra_v)?;
        let gu = greville(&ku);
        let gv = greville(&kv);
        let (nu_g, nv_g) = (gu.len(), gv.len());
        // the exact offset at the net's Greville points, a row of them per item
        let grid: Vec<Vec<Vec3>> = each_beside(k, nu_g, |wk, i| -> Result<Vec<Vec3>> {
            wk.check_cancelled(OP)?;
            let &u = gu
                .get(i)
                .ok_or_else(|| invalid("offset u Greville point"))?;
            let mut row = Vec::new();
            for (j, &v) in gv.iter().enumerate() {
                let clamped = pole_clamps.iter().find_map(|&(side, q)| {
                    let on = match side {
                        PoleSide::U0 => i == 0,
                        PoleSide::U1 => i + 1 == nu_g,
                        PoleSide::V0 => j == 0,
                        PoleSide::V1 => j + 1 == nv_g,
                    };
                    on.then_some(q)
                });
                let pt = if let Some(q) = clamped {
                    q
                } else {
                    let (point, n) = point_and_normal_in(&ub, &vb, &evals, u, v)?;
                    point + n * d
                };
                row.push(pt);
            }
            Ok(row)
        })?;
        let g = interpolate(&grid, &gu, &gv, &ku, &kv, &pole_clamps, seams)?;
        let (gub, _) = breakpoints(&ku, DEGREE)?;
        let (gvb, _) = breakpoints(&kv, DEGREE)?;
        // a sampled fit needs each patch only while it judges it (the records of a proved one are
        // made from them all), so its patches are made a row at a time, by the row's own item
        let rows = match judge {
            Judge::Sampled => PatchRows::of(&g, &gub, &gvb)?,
            Judge::Proved => None,
        };
        let gp = match rows {
            Some(_) => Vec::new(),
            None => offset_patches(&g)?,
        };
        let tables = GridTables::up_to(DEGREE, &core::array::from_fn(sample_at));
        // each patch judged, a row of them per item: its bound, the splits it asks for and
        // (proved) its certificates. The cancel token is polled before each patch (#28777
        // review, docs/offset-and-shell.md §8.7), so a cancel stops the judging at the next
        // patch, not after the row.
        let spans = gub.len().saturating_sub(1);
        let judged = each_beside(k, spans, |wk, iu| -> Result<Vec<Judged>> {
            let made = rows.as_ref().map(|rows| rows.row(iu)).transpose()?;
            let (Some(row), Some(&a), Some(&bb)) = (
                made.as_ref().or_else(|| gp.get(iu)),
                gub.get(iu),
                gub.get(iu + 1),
            ) else {
                return Err(invalid("offset u breakpoint"));
            };
            let mut out = Vec::new();
            for (iv, gpatch) in row.iter().enumerate() {
                wk.check_cancelled(OP)?;
                let (Some(&c), Some(&e)) = (gvb.get(iv), gvb.get(iv + 1)) else {
                    return Err(invalid("offset v breakpoint"));
                };
                let um = 0.5 * (a + bb);
                let vm = 0.5 * (c + e);
                let spatch = ps
                    .get(span_of(&ub, um))
                    .and_then(|r| r.get(span_of(&vb, vm)))
                    .ok_or_else(|| invalid("no base patch under an offset patch"))?;
                out.push(match judge {
                    Judge::Proved => {
                        let proof =
                            patch_proof(spatch, [a, bb, c, e], gpatch, d, tol, &b, (um, vm))?;
                        (proof.bound, proof.splits, Some(proof))
                    }
                    Judge::Sampled => {
                        let (bound, splits) = sampled_patch_bound(
                            &ub,
                            &vb,
                            &evals,
                            [a, bb, c, e],
                            gpatch,
                            d,
                            tol,
                            (um, vm),
                            &tables,
                        )?;
                        (bound, splits, None)
                    }
                });
            }
            Ok(out)
        })?;
        // a cancel that came while the last patches were judged is met here, before their net
        // is accepted
        k.check_cancelled(OP)?;
        let mut worst: f64 = 0.0;
        let mut split_u: Vec<f64> = Vec::new();
        let mut split_v: Vec<f64> = Vec::new();
        let mut proofs: Vec<PatchProof> = Vec::new();
        for row in judged {
            for (bound, splits, proof) in row {
                proofs.extend(proof);
                split_u.extend(splits[0]);
                split_v.extend(splits[1]);
                worst = worst.max(bound);
            }
        }
        if worst <= tol {
            // the bound the sheet's record states, from this round's certificates (a sampled
            // net has none: its record states the sampled bound)
            let record_bound = match judge {
                Judge::Proved => record_bound(k, &ub, &vb, &ps, &gub, &gvb, &gp, &proofs, d, &b)?,
                Judge::Sampled => None,
            };
            return Ok(Some(CertifiedOffset {
                surface: g,
                bound: worst,
                record_bound,
                circle_joints: false,
            }));
        }
        for (extra, mut add) in [(&mut extra_u, split_u), (&mut extra_v, split_v)] {
            add.sort_by(f64::total_cmp);
            add.dedup();
            extra.extend(add);
            if extra.len() > MAX_SPANS {
                break;
            }
        }
        if extra_u.len() > MAX_SPANS || extra_v.len() > MAX_SPANS {
            break;
        }
    }
    Err(SolidError::NotConverged {
        operation: OP,
        iterations: u32::try_from(MAX_ROUNDS).unwrap_or(u32::MAX),
    })
}

/// Whether the offset of `s` by `d` (along its NURB normal) is regular over the
/// parameter box `uv_box` (`[u0, u1, v0, v1]`; `None`: the whole domain).
///
/// # Errors
///
/// Those of the Bezier decomposition; `InvalidInput` for a weight that is not
/// positive or a 2D net.
pub fn certify_regular(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
) -> Result<Regularity> {
    certify_regular_knowing(k, s, d, uv_box, None)
}

/// [`certify_regular`], given what [`least_wall`] found for the same `s`, `d` and
/// `uv_box` (`None`: not looked for). A fold names that radius instead of searching for it
/// again, so a caller that has run [`proved_singular`] on the face does not pay for the
/// search twice.
///
/// # Errors
///
/// Those of [`certify_regular`].
pub fn certify_regular_knowing(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
    least: Option<LeastWall>,
) -> Result<Regularity> {
    certify_regular_on(k, s, d, uv_box, &WholeBox, least)
}

/// [`certify_regular_knowing`] over the part of the parameter box `uv_box` that `face`
/// covers: the patches proved off the face are left out, a fold counts only at a point
/// proved on the face, and the largest wall is the smallest radius of curvature on the face
/// (#20961: a fill's height field runs past its trimmed loop, where nothing holds its
/// curvature, so a fold there says nothing of the face's offset). `least`, when given, is
/// that radius over the face, found before. A patch the region cannot place is kept, so an
/// unknown region only makes the test as strict as over the whole box.
///
/// # Errors
///
/// Those of [`certify_regular`].
pub fn certify_regular_on(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
    face: &dyn FaceRegion,
    least: Option<LeastWall>,
) -> Result<Regularity> {
    certify_regular_counted(k, s, d, uv_box, face, least, &mut 0)
}

/// [`certify_regular_on`] (over the whole box where `face` is `None`) with its whole budget
/// spent before it gives up: it goes on past a point where the normal vanishes (#3767), so it
/// names a fold elsewhere on the face that [`certify_regular_on`] leaves unnamed there. Seconds,
/// not milliseconds, on such a face: for a caller whose answer turns on whether the face folds
/// (solidcraft#36479).
///
/// # Errors
///
/// Those of [`certify_regular`].
pub fn certify_regular_in_full(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
    face: Option<&dyn FaceRegion>,
) -> Result<Regularity> {
    let face = face.unwrap_or(&WholeBox);
    certify_regular_giving_up(k, s, d, uv_box, face, None, &mut 0, usize::MAX)
}

/// [`certify_regular_on`], adding to `examined` each box it searches: the tests bound with it
/// the work spent next to a point the parameters cannot split.
pub fn certify_regular_counted(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
    face: &dyn FaceRegion,
    least: Option<LeastWall>,
    examined: &mut usize,
) -> Result<Regularity> {
    certify_regular_giving_up(k, s, d, uv_box, face, least, examined, MAX_FEW_STEP_BOXES)
}

/// [`certify_regular_counted`], giving up after `few_step_boxes` boxes a few steps of the
/// parameters across once a box is left uncertified.
#[allow(
    clippy::too_many_arguments,
    reason = "certify_regular_on's six, the count and the cap"
)]
fn certify_regular_giving_up(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
    face: &dyn FaceRegion,
    least: Option<LeastWall>,
    examined: &mut usize,
    few_step_boxes: usize,
) -> Result<Regularity> {
    let b = Binomials::new();
    let keep = face.needs_reach();
    let mut region = Vec::new();
    // each patch with whether it lies on the face whole, and its first box's larger side
    let reach = |forms: &RegularityForms, g: &Option<Geometry>, scale: f64| {
        g.as_ref().map_or(Reach::NONE, |g| {
            let mut r = g.reach(&forms.x2, scale);
            if forms.pole_factored {
                r.stretch = 0.0;
            }
            r
        })
    };
    // each entry with, for a patch of the surface's own, whether its forms certify it, worked
    // out with the forms (`None` for a part split off one, judged when it is taken)
    let mut stack: Vec<(RegularityEntry, Option<Result<bool>>)> = Vec::new();
    let pieces = patches_in(s, uv_box)?;
    // each piece's forms, its local net, its geometry and whether its forms certify it, a run
    // of pieces per item (on threads beside each other: a big net has hundreds of thousands)
    let runs = runs_of(&pieces)?;
    let prepared = each_beside(k, runs.len(), |wk, run| -> Result<Vec<PreparedPatch>> {
        let mine = runs.get(run).ok_or_else(|| invalid("a run of patches"))?;
        mine.iter()
            .map(|piece| {
                wk.check_cancelled(OP)?;
                let span = &piece.span;
                let mut forms = RegularityForms::new(span, d, &b)?;
                let mut local_net = if forms.pole_factored {
                    None
                } else {
                    Some(own_frame(span)?)
                };
                let mut geometry = if keep {
                    Some(Geometry::of(span, &b)?)
                } else {
                    None
                };
                // the span's forms restricted to the box: their derivatives stay in the span's
                // parameters, so the reach is scaled by the span's side
                if let Some(within) = piece.within {
                    forms = forms.restricted(within);
                    local_net = local_net.map(|(p, w)| {
                        (
                            p.each_ref().map(|c| restricted(c, within)),
                            w.map(|w| restricted(&w, within)),
                        )
                    });
                    geometry = geometry.map(|g| g.restricted(within));
                }
                let certified = forms.certified(&b);
                Ok((forms, local_net, geometry, certified))
            })
            .collect()
    })?;
    for (piece, (forms, local_net, geometry, certified)) in
        pieces.into_iter().zip(prepared.into_iter().flatten())
    {
        let [u0, u1, v0, v1] = piece.span.range;
        let scale = (u1 - u0).max(v1 - v0);
        // Placed with the box widened to hold the forms' domain: the forms are restricted to
        // `within`, a few ulps wider than the box, and each split halves the forms' domain and
        // the box apart, so a part's box and its forms' domain differ at an end by up to that
        // margin ([`Piece::slack`]). A part is dropped only where its widened box, and so its
        // forms' domain, holds no point of the face; the forms' domains tile `within`, so every
        // point of the face in the box lies in the domain of forms that are kept and proved.
        let slack = piece.slack();
        let inside = match face.place(placed(piece.range, slack), &reach(&forms, &geometry, scale))
        {
            Place::Outside => continue,
            Place::Inside => true,
            Place::Unknown => false,
        };
        stack.push((
            (
                forms.middle(),
                forms,
                local_net,
                geometry,
                piece.range,
                inside,
                scale,
                None,
                slack,
            ),
            Some(certified),
        ));
        region.push((piece, inside));
    }
    // the search's budget: each of the surface's patches whole, and the splits past them
    let budget = (*examined)
        .saturating_add(stack.len())
        .saturating_add(MAX_REGULARITY_PATCHES);
    // the face's net, for the fold witness (none: no fold is proved)
    let net = witness_net(s).ok();
    // the point of the face where a fold is proved
    let mut fold: Option<[f64; 2]> = None;
    // a patch left uncertified: its box is as small as the parameters go in both directions, or
    // in one once its narrow patch has made MAX_COLLAPSED_SPLITS splits
    let mut unsplittable = false;
    // each narrow patch's count of splits, its halves naming it by index
    let mut narrow_splits: Vec<usize> = Vec::new();
    // the boxes a few steps of the parameters across searched since a box was left uncertified
    let mut few_steps_searched = 0usize;
    while let Some((
        (middle, forms, local_net, geometry, range, inside, scale, patch, slack),
        certified,
    )) = stack.pop()
    {
        k.check_cancelled(OP)?;
        *examined += 1;
        let certified = match certified {
            Some(certified) => certified?,
            None => forms.certified(&b)?,
        };
        if certified {
            continue;
        }
        let [u0, u1, v0, v1] = range;
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        if middle < 0.0
            && net.as_ref().is_some_and(|n| proved_fold(n, d, um, vm))
            && (inside || face.contains(um, vm))
        {
            // a point of the face where the offset folds, proved
            fold = Some([um, vm]);
            break;
        }
        if *examined > budget {
            // the budget spent: not certified, and no fold proved
            return Ok(Regularity::NotCertified);
        }
        // #3767: once a box has been left uncertified the face is not proved regular, whatever the
        // rest of the search finds, and only a fold could still be named. Next to a point where
        // the normal vanishes, every box for thousands of steps of the parameters about it is too
        // small for its forms to part the normal's length from zero, and none proves a fold: split
        // down to single steps they spent the whole budget, 2-7 s a proof. Once a narrow patch's
        // worth of boxes a few steps across (`few_step_boxes`) has been searched with
        // nothing found, the search is making no progress, and its answer is the one a spent
        // budget gives.
        if unsplittable && within_few_steps(range) {
            few_steps_searched += 1;
            if few_steps_searched > few_step_boxes {
                return Ok(Regularity::NotCertified);
            }
        }
        let (split_u, split_v) = (u0 < um && um < u1, v0 < vm && vm < v1);
        // A box the parameters cannot split in one direction or in both is narrow: its forms
        // are still quartered, under its narrow patch's cap (#3447: where a round runs out its
        // net has no normal, and 59,868 copies of that one patch spent the budget, 12 s a proof).
        let narrow = !(split_u && split_v);
        // the narrow patch this box is a half of, or a new one where it first became narrow
        let patch = if narrow {
            let at = patch.unwrap_or_else(|| {
                narrow_splits.push(0);
                narrow_splits.len() - 1
            });
            match narrow_splits.get_mut(at) {
                Some(n) if *n < MAX_COLLAPSED_SPLITS => *n += 1,
                _ => {
                    unsplittable = true;
                    continue;
                }
            }
            Some(at)
        } else {
            None
        };
        let (do_u, do_v) = forms.preferred_split_axes(split_u, split_v);
        // Quartered (or bisected along the steeper axis when `x2` varies strongly one way) in
        // the forms' own parameters, also where the box is narrow: its forms halve there as
        // anywhere, so a patch whose forms vary along its narrow direction is still refined
        // (#3447 review). The range is halved only where the parameters split it, and kept
        // whole in the narrow direction, so the trim checks stay conservative.
        let (u_low, u_high) = if split_u {
            ((u0, um), (um, u1))
        } else {
            ((u0, u1), (u0, u1))
        };
        let (v_low, v_high) = if split_v {
            ((v0, vm), (vm, v1))
        } else {
            ((v0, v1), (v0, v1))
        };
        let ranges: Vec<[f64; 4]> = match (do_u, do_v) {
            (true, true) => vec![
                [u_low.0, u_low.1, v_low.0, v_low.1],
                [u_high.0, u_high.1, v_low.0, v_low.1],
                [u_low.0, u_low.1, v_high.0, v_high.1],
                [u_high.0, u_high.1, v_high.0, v_high.1],
            ],
            (true, false) => vec![[u_low.0, u_low.1, v0, v1], [u_high.0, u_high.1, v0, v1]],
            (false, true) => vec![[u0, u1, v_low.0, v_low.1], [u0, u1, v_high.0, v_high.1]],
            (false, false) => Vec::new(),
        };
        let child_forms: Vec<RegularityForms> = match (do_u, do_v) {
            (true, true) => forms.quarters().into_iter().collect(),
            (true, false) => forms.halves_u().into_iter().collect(),
            (false, true) => forms.halves_v().into_iter().collect(),
            (false, false) => Vec::new(),
        };
        let child_geoms: Vec<Option<Geometry>> = match (&geometry, do_u, do_v) {
            (Some(g), true, true) => g.quarters().into_iter().map(Some).collect(),
            (Some(g), true, false) => g.halves_u().into_iter().map(Some).collect(),
            (Some(g), false, true) => g.halves_v().into_iter().map(Some).collect(),
            (None, _, _) => vec![None; ranges.len()],
            (_, false, false) => Vec::new(),
        };
        let child_nets: Vec<Option<LocalNet>> = match &local_net {
            Some(ln) => match split_local_net(ln, do_u, do_v) {
                Ok(nets) => nets.into_iter().map(Some).collect(),
                Err(_) => vec![None; ranges.len()],
            },
            None => vec![None; ranges.len()],
        };
        let mut quarters: Vec<RegularityEntry> = Vec::new();
        for (((mut q, ln), mut g), r) in child_forms
            .into_iter()
            .zip(child_nets)
            .zip(child_geoms)
            .zip(ranges)
        {
            let mut child_scale = scale;
            if !q.pole_factored && q.rounding_drowns_patch() {
                if let Some((ref p_loc, ref w_loc)) = ln {
                    if let Ok(rebuilt) = RegularityForms::from_bounded(p_loc, w_loc.as_ref(), d, &b)
                    {
                        if rebuilt.q0.is_finite()
                            && rebuilt.q1.is_finite()
                            && rebuilt.x2.is_finite()
                            && rebuilt.max_error_ratio() < q.max_error_ratio()
                        {
                            let rebuilt_geom = match &g {
                                Some(geom) => geom
                                    .with_rebuilt_frob(p_loc, w_loc.as_ref(), &b)
                                    .ok()
                                    .map(Some),
                                None => Some(None),
                            };
                            if let Some(new_g) = rebuilt_geom {
                                q = rebuilt;
                                g = new_g;
                                child_scale = (r[1] - r[0]).max(r[3] - r[2]);
                            }
                        }
                    }
                }
            }
            let place = if inside {
                Place::Inside
            } else {
                face.place(placed(r, slack), &reach(&q, &g, child_scale))
            };
            if place != Place::Outside {
                quarters.push((
                    q.middle(),
                    q,
                    ln,
                    g,
                    r,
                    place == Place::Inside,
                    child_scale,
                    patch,
                    slack,
                ));
            }
        }
        // the least middle first: a fold is found before the budget runs out along Q = 0
        quarters.sort_by(|a, b| b.0.total_cmp(&a.0));
        stack.extend(quarters.into_iter().map(|q| (q, None)));
    }
    let Some(fold) = fold else {
        return Ok(if unsplittable {
            Regularity::NotCertified
        } else {
            Regularity::Regular
        });
    };
    let found = match least {
        Some(least) => least,
        None => largest_wall_on(&region, d.signum(), face, fold)?,
    };
    // The least radius found by sampling may lie far from the fold and be no less than the
    // distance, which cannot be the largest wall: a radius that drops to nothing between
    // the samples (where two control points meet the surface comes to a crease, and the
    // sample on it has no normal) is not seen. The fold's own point has a radius below the
    // distance on that side, so the search from there names one that is.
    // The point named is the one whose radius is named (#33871): the fold's own point can curve
    // far less tightly than the wall it names, and a user looking there cannot find the bend.
    let named = if found.radius < d.abs() {
        found
    } else {
        let from_fold = wall_from(&region, d.signum(), face, fold);
        if from_fold.radius < found.radius {
            from_fold
        } else {
            found
        }
    };
    let largest = named.radius;
    let [u, v] = named.at;
    let at = net.as_ref().and_then(|n| surface_point(n, u, v));
    Ok(if largest.is_finite() {
        Regularity::Folds { largest, at }
    } else {
        Regularity::NotCertified
    })
}

/// A proof that the offset of `s` by `d` (along its NURB normal) over the parameter box
/// `uv_box` is no regular surface, or `None` where none was found. Where the surface attains
/// a radius of curvature `r` on the displaced side, the offset's radius there is `r - |d|`:
/// at most `resolution` (the smallest length the model tells apart), the offset collapses
/// there onto a line or point (a round inset by its radius); below `-resolution`, it folds
/// over itself. The radius is the least found by sampling each patch on a 9 x 9 grid and a
/// pattern search about the least sample, at a point of the surface (one where the normal
/// vanishes is passed over), so it is attained; its rounding, a few ulps of `r`, is far
/// below any resolution. Unlike [`certify_regular`], it refuses nothing it has not seen.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a distance or resolution that is not finite or a
/// negative resolution; those of the Bezier decomposition.
pub fn proved_singular(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
    resolution: f64,
) -> Result<Option<Singular>> {
    check_reach(d, resolution)?;
    let Some(radius) = least_wall(k, s, d, uv_box)? else {
        return Ok(None);
    };
    Ok(singular_at(radius, d, resolution))
}

/// The least radius of curvature [`proved_singular`] samples on the side of `s` that `d`
/// displaces it to, over `uv_box`: the radius it and [`certify_regular_knowing`] name.
/// `None` for an empty region or a distance of zero, where neither looks for one.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a distance that is not finite; those of the Bezier
/// decomposition.
pub fn least_wall(k: &Kernel, s: &Nurb, d: f64, uv_box: Option<[f64; 4]>) -> Result<Option<f64>> {
    Ok(least_wall_at(k, s, d, uv_box)?.map(|least| least.radius))
}

/// [`least_wall`] with the parameter point where the radius was found, the point a fold
/// refusal naming that radius names ([`certify_regular_knowing`]).
///
/// # Errors
///
/// Those of [`least_wall`].
pub fn least_wall_at(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    uv_box: Option<[f64; 4]>,
) -> Result<Option<LeastWall>> {
    if !d.is_finite() {
        return Err(invalid("a distance or resolution that is not finite"));
    }
    let region = patches_in(s, uv_box)?;
    if region.is_empty() || !positive(d.abs()) {
        return Ok(None);
    }
    largest_wall(k, &region, d.signum()).map(Some)
}

/// The smallest radius of curvature on the side `side` over `region`: a 9 x 9 sample
/// grid per patch, then a pattern search about the smallest sample. A point where the
/// normal vanishes says nothing of the curvature; infinite where no sample bends that way.
fn largest_wall(k: &Kernel, region: &[Piece], side: f64) -> Result<LeastWall> {
    // each patch's least sampled radius and where, a run of patches per item (on threads
    // beside each other: a big net has hundreds of thousands of patches, 81 samples each)
    let runs = runs_of(region)?;
    let tables = wall_tables(region.iter());
    let sampled = each_beside(k, runs.len(), |_, run| -> Result<Vec<(f64, f64, f64)>> {
        let mine = runs.get(run).ok_or_else(|| invalid("a run of patches"))?;
        Ok(mine
            .iter()
            .map(|patch| sampled_least(&Derivatives::of(patch), &tables, side, |_, _| true))
            .collect())
    })?;
    // the first patch with the least radius, as one pass over them in order takes it
    let mut best: Option<(f64, usize, f64, f64)> = None;
    for (i, (r, s, t)) in sampled.into_iter().flatten().enumerate() {
        if best.is_none_or(|b| r < b.0) {
            best = Some((r, i, s, t));
        }
    }
    let (r, i, s, t) = best.ok_or_else(|| invalid("no patch"))?;
    let patch = region.get(i).ok_or_else(|| invalid("no patch"))?;
    Ok(descend(
        &Derivatives::of(patch),
        patch,
        true,
        &WholeBox,
        side,
        (r, s, t),
    ))
}
