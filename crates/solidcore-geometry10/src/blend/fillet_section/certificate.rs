// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry4::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry8::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry9::blend::fillet_section::certificate::*;
use crate::methods::*;

use super::definition_box::{definition_partials_over_box, GnDefFace, GnDefs};
use super::form::{binom, gn_form_normalized, GnSectionFormT};
use super::interval::{cmax, cmin, round_down, round_up, Ivl};
use super::series::{GnScalar, Ser, Trunc, VSer, MAX_E, MAX_S, TAYLOR, VZ};
use super::shared_profile::{SharedProfile, StationRule};
use super::station::{
    gn_evaluate_point_ref, gn_evaluate_vn, gn_jacobian_ref, gn_solve_station_with, gn_top_jets,
    knot, smax, solve4, span, GnIncremental, GnStation, GnSystem, Nurbs, Partials, StationOptions,
};
use super::tay::{
    gn_half_angle, gn_invert, gn_target, tay_sqrt, GnAreaCells, Ring, Tay, TayN, TayScalar, TAY,
};
use super::taylor_model::{Tm, TmN};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::geom::krawczyk::{contraction_in, k_operator, radii_in};
pub(crate) use crate::geom::nurbs_enclosure::{
    at1, below_continuity, knot_cuts, partials_hull, partials_over_piece, pw_at, Shift, IZ,
};
pub(crate) use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_box, nurbs_partials_over_box_about, nurbs_partials_over_box_centred,
    nurbs_partials_over_piece, nurbs_partials_over_piece_about,
};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
pub(crate) use crate::nurbs::curve_enclosure::{
    curve_derivs_over, curve_derivs_over_about, curve_derivs_over_centred, NurbsCurve,
};
use crate::surface::surface::Surface;

/// `SM_GN_TRY(a)`: a failed evaluation proves nothing, the enclosing function returns
/// `Ok($none)` (the fork's `return SM_SUCCESS` with its outputs as they stand).
macro_rules! gn_try {
    ($e:expr, $none:expr) => {
        match $e {
            Ok(v) => v,
            // a cancel (#2136) is never a failed evaluation: it ends the operation
            Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => return Err(e),
            // a foot past its face's domain end is refused by name (#14284)
            Err(e) if is_foot_past_domain_end(&e) => return Err(e),
            Err(_) => return Ok($none),
        }
    };
}

/// Takes the feet's Taylor models of the level's pending pieces ([`absorb_piece`]) where
/// the level's floor ([`gate`]) is at most the target, their rows from them met with the
/// interval ones they held, and folds the level's certifying terms again. A pending piece
/// they do not prove leaves the level unproved, as does a floor over the target (as the
/// interval terms leave it). `pieces`: the level's, in the order they were folded in.
///
/// # Errors
///
/// A cancel.
fn resolve_pending(
    k: &Kernel,
    acc: &mut LevelAcc,
    pieces: &mut [CertifiedPiece],
    sc: &SpanCtx<'_, '_, '_>,
    vary: Option<&mut GnVarying>,
    lb: f64,
) -> Result<()> {
    acc.lazy.pending = false;
    if gate(acc, sc.level, lb) > sc.level.target {
        acc.proved = false;
        acc.proved_old = false;
        return Ok(());
    }
    let mut vary = vary;
    let ld = acc.rows.x.len();
    let which: Vec<usize> = (0..pieces.len())
        .filter(|&i| acc.pieces.get(i).is_some_and(|h| h.pending))
        .collect();
    let mut ahead = FeetAhead::new(k, sc.feet, which);
    for i in 0..pieces.len() {
        if !acc.pieces.get(i).is_some_and(|h| h.pending) {
            continue;
        }
        k.check_cancelled(OP_CERTIFY_SPAN)?;
        ahead.ready(i, pieces);
        let (Some(held), Some(p)) = (acc.pieces.get_mut(i), pieces.get_mut(i)) else {
            break;
        };
        ahead.take_tight(i, p, sc.feet)?;
        let Some(pr) = held_tight(k, vary.as_deref_mut(), sc, p, ld, Some(held)) else {
            acc.proved = false;
            acc.proved_old = false;
            return Ok(());
        };
        *held = pr;
    }
    refold(acc, pieces, sc.level.l_jets);
    Ok(())
}

/// Takes the feet's Taylor models ([`take_tight`], #14405) for every piece of the level
/// that holds the interval enclosure's terms, its rows' terms from their series met with
/// those it held, and folds the level's certifying terms again: as though each piece had
/// taken them at once. A piece proved stays proved (its terms are never looser).
///
/// # Errors
///
/// A cancel.
fn tighten_feet(
    k: &Kernel,
    acc: &mut LevelAcc,
    pieces: &mut [CertifiedPiece],
    sc: &SpanCtx<'_, '_, '_>,
    vary: Option<&mut GnVarying>,
) -> Result<()> {
    let mut vary = vary;
    let ld = acc.rows.x.len();
    let which: Vec<usize> = (0..pieces.len())
        .filter(|&i| {
            pieces
                .get(i)
                .is_some_and(|p| p.tight.is_none() && p.inputs.is_some())
        })
        .collect();
    let mut ahead = FeetAhead::new(k, sc.feet, which);
    for i in 0..pieces.len().min(acc.pieces.len()) {
        if pieces
            .get(i)
            .is_none_or(|p| p.tight.is_some() || p.inputs.is_none())
        {
            continue;
        }
        k.check_cancelled(OP_CERTIFY_SPAN)?;
        ahead.ready(i, pieces);
        let (Some(held), Some(p)) = (acc.pieces.get_mut(i), pieces.get_mut(i)) else {
            break;
        };
        ahead.take_tight(i, p, sc.feet)?;
        if let Some(ps) = p.tight.as_deref().and_then(|t| t.series.as_ref()) {
            if let Some(pr) = tight_rows(k, vary.as_deref_mut(), sc, p.s, ps, ld, Some(held)) {
                *held = pr;
            }
        }
    }
    refold(acc, pieces, sc.level.l_jets);
    acc.lazy.feet = false;
    Ok(())
}

/// Closes a level whose pieces are all proved by the certificate's terms (`acc.proved`):
/// its bound folded into `bound_out` (and the thumbweight over the span into `vary` where
/// it lowers that), and whether a finer level goes on ([`gn_certify_span`]); with the
/// level certified (its bound finite). `pieces`: the level's, as folded into `acc`.
///
/// The bound is first the one of the pieces' terms as held (the interval ones where they
/// prove a piece); where that is not at the target, the level is tightened, the arc's
/// rows first ([`tighten_level`]: their Taylor models), then the feet ([`tighten_feet`]:
/// the feet's Taylor models, and the rows from their series), each followed by the bound
/// again. A level the held terms certify the tighter ones certify (their bound is no
/// larger), so the level's verdict, and `bound_out` wherever it is over the target, are
/// those of every piece's tightest terms; the Taylor models are only taken where they can
/// change it.
///
/// The levels are steered as before #14405, by the interval enclosure's terms and the
/// fork's interval row terms (`acc.m4_old`, `acc.uv4_old`, `acc.uv4_fork_old`,
/// `acc.rows_old`): a level they do not prove goes on to the next one, the fork's term's
/// bound not finite skips it, and the halving that decides whether a finer level is worth
/// its cost compares their bounds. Only the stop at the target reads the certificate's
/// bound, which is never over theirs (each term is the tighter of the two, or theirs): so
/// a span the interval terms certify from a given level, these certify at the same level
/// or a coarser one, and a span takes no more levels than it did.
///
/// Not the fork's (#13383), on an equal area section: the interval row terms are the
/// fork's form, but their area sums off the cells' grid are taken over the interval
/// widened by `tay::snap_out` (a superset, so the terms may be a little wider
/// than the fork's), and a span with varying rows also stops at [`varying_rows_floor`]
/// over the target, which the fork does not port. Neither changes what certifies a level.
///
/// # Errors
///
/// A cancel while taking the feet's Taylor models.
#[allow(clippy::too_many_arguments)]
fn close_level(
    k: &Kernel,
    acc: &mut LevelAcc,
    pieces: &mut [CertifiedPiece],
    sc: &SpanCtx<'_, '_, '_>,
    bound_out: &mut f64,
    last: &mut f64,
    mut vary: Option<&mut GnVarying>,
    lb: f64,
) -> Result<(Flow, bool)> {
    let (ctx, bar, o) = (sc.level, sc.bar, sc.o);
    let (h, l_jets, arc, rows_vary) = (ctx.h, ctx.l_jets, ctx.arc, ctx.rows_vary);
    // the level's bound with the varying rows' terms `rows` and the uv curves' term `uv`
    // (#2690: taken with each parameter's own term, `uv4`, to certify, and with the
    // fork's, `uv4_fork`, to steer the levels as the fork does, so that no span takes more
    // levels or pieces than there)
    let level_bound = |m4: &[[f64; MAX_E + 1]; 2], rows: &GnRowTerms, uv: &[f64; 2]| -> f64 {
        let mut bound = 0.0_f64;
        let mut da = 0.0_f64;
        for (m4f, &uvf) in m4.iter().zip(uv) {
            let mut sum = 0.0_f64;
            for &m4fk in m4f.iter().take(l_jets + 1) {
                sum += h * h * h * h / 384.0 * m4fk;
            }
            da = cmax(da, sum);
            bound = cmax(
                bound,
                cmax(
                    if rows_vary { 0.0 } else { sum },
                    h * h * h * h / 384.0 * uvf,
                ),
            );
        }
        // the arc: no fixed section, every row's remainder (the varying rows' bound with
        // A = 0)
        if arc {
            da = 0.0;
        }
        if rows_vary {
            let kh = h * h * h * h / 384.0;
            for (j, wj) in bar.w.iter().enumerate() {
                let (Some(&lj), Some(&yj), Some(&xj)) =
                    (rows.w_lo.get(j), rows.y.get(j), rows.x.get(j))
                else {
                    break;
                };
                let den = lj - kh * yj;
                let num = wj.hi * da + kh * xj + kh * yj * rows.r;
                let positive = den > 0.0;
                bound = if positive {
                    cmax(bound, num / den)
                } else {
                    f64::INFINITY
                };
                if !positive {
                    break;
                }
            }
        }
        bound
    };
    // the certificate's bound (#14405): with the pieces' terms as held, and where that is
    // not at the target, with every piece's tighter terms (the bound and the level's
    // verdict then as though every piece had taken them at once)
    let mut certified = false;
    loop {
        if level_bound(&acc.m4, &acc.rows, &acc.uv4_fork).is_finite() {
            certified = true;
            // certified by each parameter's own term, never larger than the fork's
            let bound = round_up(level_bound(&acc.m4, &acc.rows, &acc.uv4) * (1.0 + 1.0e-12));
            if bound < *bound_out {
                // the thumbweight over the span, proved at the level whose bound is returned
                if let Some(v) = vary.as_deref_mut() {
                    let ([lo, hi], [rlo, rhi]) = (v.w, acc.rows.w);
                    v.w = [cmin(lo, rlo), cmax(hi, rhi)];
                }
            }
            *bound_out = cmin(*bound_out, bound);
            if *bound_out <= ctx.target {
                return Ok((Flow::Stop, true));
            }
        }
        // the tighter terms where the held ones are not at the target: the arc's first,
        // then the feet's (#14405)
        if acc.lazy.arc {
            tighten_level(acc, pieces, ctx, o);
        } else if acc.lazy.feet && gate(acc, ctx, lb) <= ctx.target {
            tighten_feet(k, acc, pieces, sc, vary.as_deref_mut())?;
        } else {
            break;
        }
        if !acc.proved {
            return Ok((Flow::Next, certified));
        }
    }
    // steered by the fork's interval terms: a level they do not prove goes on
    if !acc.proved_old {
        return Ok((Flow::Next, certified));
    }
    if !level_bound(&acc.m4_old, &acc.rows_old, &acc.uv4_fork_old).is_finite() {
        return Ok((Flow::Skip, certified));
    }
    let bound = round_up(level_bound(&acc.m4_old, &acc.rows_old, &acc.uv4_old) * (1.0 + 1.0e-12));
    // the bound no finer level goes under: over the target, no level certifies the span
    // (the jets' least terms where the bound takes the jets' sum; with a varying
    // thumbweight, through its rows, `varying_rows_floor`; the fork's f916a8d ports no
    // least terms for varying rows). Steering, the uv curves' least term is the fork's
    // form, as the levels are the fork's; to the target, it is each parameter's own
    // (#2690), the form the certified bound takes: the fork's is not under that bound, and
    // stopped a re-certificate a level short of the bound its construction proved on the
    // span's halves (#15010)
    let k4 = h * h * h * h / 384.0;
    let uv_lo = match ctx.halving {
        Halving::Steers => &acc.uv4_lo_fork,
        Halving::Ignored => &acc.uv4_lo,
    };
    let mut lower = 0.0_f64;
    let mut da_lo = 0.0_f64;
    for (m4lf, &uvl) in acc.m4_lo.iter().zip(uv_lo) {
        let mut sum = 0.0_f64;
        for &m in m4lf.iter().take(l_jets + 1) {
            sum += k4 * m;
        }
        da_lo = cmax(da_lo, sum);
        lower = cmax(lower, cmax(if rows_vary { 0.0 } else { sum }, k4 * uvl));
    }
    if let (true, false, Some(v)) = (rows_vary, arc, vary.as_deref()) {
        lower = cmax(lower, varying_rows_floor(v.n, bar, &acc.rows_old, da_lo));
    }
    if round_down(lower * (1.0 - 1.0e-12)) > ctx.target {
        return Ok((Flow::Stop, certified));
    }
    // once proved, one finer level more only where the last one halved the bound (or, to
    // the target, while over it)
    if ctx.halving == Halving::Steers && bound > 0.5 * *last {
        return Ok((Flow::Stop, certified));
    }
    *last = bound;
    Ok((Flow::Next, certified))
}

/// `sm_GnCertifySpan`: the certified bound on the Hermite span between two stations, or
/// infinity where the span is not proved. The Hermite remainder is `h^4 / 384` times the
/// jets' largest fourth s-derivative over the span, bounded on its pieces
/// ([`gn_fourth_over`] on each): the span cut in `2^L` equal pieces, L raised (to 6 at
/// most) until every piece is proved and, over the target, while that halves the bound, so
/// that a long span's bound follows its derivatives, not the width of one enclosure over
/// it. The feet's uv curves are Hermite interpolants of the same stations, and the face at
/// a uv curve's point is off the face's true foot by at most `|S_u| |du| + |S_v| |dv|`,
/// each uv error `h^4 / 384 |x''''|` of its own parameter: that bound counts too (an
/// edge's curve against its face).
///
/// Every level's bound is at least the same sum with each term's least value at the
/// pieces' middles (every piece's enclosure holds its middle's value): once that is over
/// the target no finer level certifies the span, and the bound so far is returned for the
/// caller to halve the span.
///
/// Not the fork's (#2690): a level is certified by the uv curves' term taken per parameter
/// (`|S_u| |du| + |S_v| |dv|`), never larger than the fork's; the levels are steered (that
/// least value, and going on only where a level halved the bound) by the fork's term, so
/// a span takes at most the fork's levels and is certified at the same level or sooner.
/// With an equal area thumbweight (#13383) the fork's row terms take their area sums off
/// the cells' grid over a widened interval, which can make them a little wider than the
/// fork's (see [`close_level`]): there the comparison with the fork's levels holds where
/// the widening changes no level's verdict, as on the cases measured in #13383.
///
/// # Errors
///
/// `InvalidInput` when `n` exceeds `SM_GN_MAXE`.
#[allow(clippy::too_many_arguments)]
pub fn gn_certify_span(
    k: &Kernel,
    faces_n: [&Nurbs; 2],
    leader_n: &NurbsCurve,
    faces: [&Surface; 2],
    center: &BSplineCurve,
    a: &GnStation,
    b: &GnStation,
    r: [f64; 2],
    side: [f64; 2],
    n: usize,
    target: f64,
    vary: Option<&mut GnVarying>,
    law: Option<&GnLaw<'_>>,
    defs: Option<&mut GnDefs<'_>>,
) -> Result<f64> {
    let mut reuse = SpanReuse::default();
    gn_certify_span_reusing(
        k, faces_n, leader_n, faces, center, a, b, r, side, n, target, vary, law, defs, &mut reuse,
    )
}

/// [`gn_certify_span`] taking from and giving to its neighbours ([`SpanReuse`]), not the
/// fork's. `reuse.inherit`: the span is a half of one the caller halved, and that span's
/// finest proved level ([`CertifiedLevel`]) has pieces that meet this span and cover it.
/// Their bounds hold over every point of them, so over this span; they are its level one
/// coarser than theirs was (the span is half as long), taken without an enclosure, and the
/// levels go on from the next one as [`gn_certify_span`]'s do. The pieces' row terms are
/// taken again about this span's first station. Otherwise the levels start at
/// `reuse.start` (the caller's guess from the span before; a level not tried bounds
/// nothing, so the bound returned holds as [`gn_certify_span`]'s). A level's end stations
/// that the level before solved (every other one, at the same parameter from the same
/// seed) are taken from it.
///
/// # Errors
///
/// As [`gn_certify_span`].
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn gn_certify_span_reusing(
    k: &Kernel,
    faces_n: [&Nurbs; 2],
    leader_n: &NurbsCurve,
    faces: [&Surface; 2],
    center: &BSplineCurve,
    a: &GnStation,
    b: &GnStation,
    r: [f64; 2],
    side: [f64; 2],
    n: usize,
    target: f64,
    mut vary: Option<&mut GnVarying>,
    law: Option<&GnLaw<'_>>,
    mut defs: Option<&mut GnDefs<'_>>,
    reuse: &mut SpanReuse<'_>,
) -> Result<f64> {
    crate::profile::profile_scope!(k, "blend::certificate::gn_certify_span");
    // the series' orders are checked once (the fork leaves them to its callers)
    Trunc::new(4 + TAYLOR, n)?;
    let mut bound_out = f64::INFINITY;
    let h = b.s - a.s;
    let mut last = f64::INFINITY;
    // the varying thumbweight's fixed one wb and point O: the first station's
    let mut bar = GnSectionFormT::<Ivl> {
        w: Vec::new(),
        g: [Vec::new(), Vec::new()],
    };
    let mut o = [0.0_f64; 3];
    // the ball's circle (n = 1, cc08236): its arc's rows all vary along s, about the first
    // station's centre
    let arc = n == 1;
    let rows_vary = vary.is_some() || arc;
    let l_jets = if arc { 0 } else { n }; // the jets graded on their own: the arc's rails only
    if let Some(v) = vary.as_deref() {
        if !(a.w.is_finite() && b.w.is_finite()) {
            return Err(SolidError::blend(
                OP,
                BlendFailure::SectionNotProved(SectionProof::BoundFinite),
            ));
        }
        bar = gn_form_normalized(v.n, Ivl::from(a.w));
        for (q, oq) in o.iter_mut().enumerate() {
            *oq = a.f[0].a.get(q).map_or(f64::NAN, |c| c.at(0, 0));
        }
    }
    if arc {
        bar.w = vec![Ivl::from(0.0); 3];
        for (q, oq) in o.iter_mut().enumerate() {
            *oq = a.v.a.get(q).map_or(f64::NAN, |c| c.at(0, 0));
        }
    }
    let touch = matches!(law, Some(GnLaw::Curve { .. }));
    let ctx = LevelCtx {
        h,
        l_jets,
        arc,
        rows_vary,
        touch,
        target,
        halving: if reuse.to_target {
            Halving::Ignored
        } else {
            Halving::Steers
        },
    };
    // the touch circle of a varying ball takes the centre's s-derivative: one order more
    let extra = usize::from(arc && touch);
    // the feet's Taylor models (#14405), on a blend by its definition from its partials'
    // Taylor expansion (`definition_partials_tm`); not where the thumbweight varies, whose
    // rows' interval terms, not the feet's, keep its levels over the target (the tilted
    // pipe's round of wr698_gn_round_is_its_definition took 2.7 times as long with them)
    let tm_faces = vary.is_none();
    let feet = FeetCtx {
        k,
        faces_n,
        leader_n,
        r,
        side,
        n: l_jets,
        order: 4 + TAYLOR + extra,
        law,
        rows_vary,
        on: tm_faces,
        defs: defs
            .as_deref()
            .filter(|d| d.faces.iter().any(Option::is_some))
            .map(|d| core::cell::RefCell::new(d.clone())),
    };
    let sc = SpanCtx {
        a,
        b,
        bar: &bar,
        o,
        level: &ctx,
        feet: &feet,
    };
    // a lower bound on every level's certified bound, from the pieces' middles so far: the
    // feet's Taylor models are taken only while it is at most the target (#14405)
    let mut lb = 0.0_f64;
    // a halved span's pieces over this half: its level one coarser than theirs
    let mut start = reuse.start.min(SPAN_MAX_LEVEL);
    let inherit = reuse.inherit;
    // (`SpanReuse::reads_start` makes the same test: the section build takes a span worked
    // out ahead from another start where this one does not read it)
    if let Some(pieces) = inherit.and_then(|l| covering(l, a.s, b.s)) {
        start = inherit.map_or(1, |l| l.level.max(1));
        let mut acc = LevelAcc::new(bar.w.len());
        let mut own_pieces: Vec<CertifiedPiece> = pieces.into_iter().cloned().collect();
        for p in &mut own_pieces {
            // a piece's least terms are at its middle: only a piece inside the span steers
            let steer = p.s[0] >= a.s && p.s[1] <= b.s;
            absorb_piece(k, &mut acc, p, steer, &sc, vary.as_deref_mut(), &mut lb);
            if !acc.proved {
                break;
            }
        }
        if acc.proved && acc.lazy.pending {
            resolve_pending(k, &mut acc, &mut own_pieces, &sc, vary.as_deref_mut(), lb)?;
        }
        if acc.proved {
            let mut own = CertifiedLevel {
                level: start - 1,
                pieces: own_pieces,
            };
            let (flow, certified) = close_level(
                k,
                &mut acc,
                &mut own.pieces,
                &sc,
                &mut bound_out,
                &mut last,
                vary.as_deref_mut(),
                lb,
            )?;
            if certified {
                reuse.first = reuse.first.or(Some(own.level));
                reuse.kept = Some(own);
            }
            if matches!(flow, Flow::Stop) {
                return Ok(bound_out);
            }
        }
    }
    // no level certifies a span whose least values are over the target: a caller that only
    // halves it is answered at once
    let stop_over = reuse.over_is_halved;
    if stop_over && lb > target {
        return Ok(bound_out);
    }
    // the last level whose end stations were all solved, and those stations
    let mut solved_ends: Option<(u32, Vec<GnStation>)> = None;
    for level in start..=SPAN_MAX_LEVEL {
        k.check_cancelled(OP_CERTIFY_SPAN)?;
        let pieces = 1_usize << level;
        let coarser = match &solved_ends {
            Some((l, e)) if l + 1 == level => Some(e),
            _ => None,
        };
        // the pieces' end stations
        let mut ends = Vec::new();
        ends.push(*a);
        let mut solved = true;
        let mut i = 1;
        while i < pieces && solved {
            k.check_cancelled(OP_CERTIFY_SPAN)?;
            // every other end is the coarser level's, at the same s from the same seed
            let known = coarser.filter(|_| i % 2 == 0).and_then(|e| e.get(i / 2));
            if let Some(st) = known {
                ends.push(*st);
                i += 1;
                continue;
            }
            let t = i as f64 / pieces as f64;
            let s = a.s + t * h;
            let mut seed = [0.0_f64; 4];
            for (c, sc) in seed.iter_mut().enumerate() {
                let ac = a.x.get(c).map_or(f64::NAN, |x| x.at(0, 0));
                let bc = b.x.get(c).map_or(f64::NAN, |x| x.at(0, 0));
                *sc = (1.0 - t) * ac + t * bc;
            }
            let sm = gn_try!(center.evaluate_point(s), bound_out);
            let point = Trunc::new(0, 0)?;
            let tol = 1.0e-9 * smax(1.0, sm.length());
            let end_r = gn_try!(law_series(law, s, 0, false), bound_out);
            match gn_solve_station_with(
                k,
                faces,
                center,
                s,
                seed,
                r,
                side,
                point,
                tol,
                StationOptions {
                    law: end_r.as_ref(),
                    rule: law.and_then(GnLaw::rule),
                    ..StationOptions::default()
                },
            )
            .0
            {
                Ok((st, _)) => ends.push(st),
                // a cancel (#2136) is not an unsolved piece: it ends the operation
                Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => {
                    return Err(e)
                }
                Err(_) => solved = false,
            }
            i += 1;
        }
        if !solved {
            continue;
        }
        ends.push(*b);
        solved_ends = Some((level, ends.clone()));
        let mut acc = LevelAcc::new(bar.w.len());
        let mut level_pieces = Vec::new();
        // (the pieces' enclosures worked out ahead, beside each other, a batch at a time:
        // only without definitions to enclose, whose faces keep what they solved)
        let ahead_piece = |wk: &Kernel, i: usize| {
            let (Some(ea), Some(eb)) = (ends.get(i), ends.get(i + 1)) else {
                return Err(SolidError::invalid_input(
                    OP_CERTIFY_SPAN,
                    "a piece past the level's ends",
                ));
            };
            piece_ahead(
                wk, faces_n, leader_n, faces, center, ea, eb, r, side, l_jets, law, extra,
            )
        };
        let mut ahead = PiecesAhead::new(k, pieces, defs.is_none(), &ahead_piece);
        for (i, (ea, eb)) in ends.iter().zip(ends.iter().skip(1)).enumerate() {
            if !acc.proved {
                break;
            }
            k.check_cancelled(OP_CERTIFY_SPAN)?;
            // the piece's enclosures ([`gn_fourth_over_series`]'s); the middle's also where
            // the piece's is not proved, for its feet's Taylor models (#14405)
            let always = tm_faces && gate(&acc, &ctx, lb) <= target;
            let pe = match ahead.take(i) {
                Some(Ok(AheadPiece::Both(pe))) => Ok(*pe),
                Some(Ok(AheadPiece::Unproved)) => piece_middle(
                    k, faces_n, leader_n, faces, center, ea, eb, r, side, l_jets, law, extra, None,
                    always, None,
                ),
                Some(Err(e)) => Err(e),
                None => piece_enclosures(
                    k,
                    faces_n,
                    leader_n,
                    faces,
                    center,
                    ea,
                    eb,
                    r,
                    side,
                    l_jets,
                    law,
                    extra,
                    defs.as_deref_mut(),
                    always,
                ),
            };
            let pe = gn_try!(pe, bound_out);
            let (fourth, series) = match (&pe.e5, &pe.mid) {
                (Some(e5), Some((mid, e4))) => fourth_of(e5, e4, eb.s - ea.s, l_jets, *mid),
                _ => (UNPROVED_FOURTH, None),
            };
            let inputs = match pe.mid {
                Some((mid, e4)) if tm_faces => Some(Box::new(PieceInputs {
                    at: span_at(faces_n, ea, eb),
                    mid,
                    e4,
                })),
                _ => None,
            };
            let mut piece = CertifiedPiece {
                s: [ea.s, eb.s],
                fourth,
                series: if rows_vary {
                    series.map(Box::new)
                } else {
                    None
                },
                tight: None,
                inputs,
            };
            absorb_piece(
                k,
                &mut acc,
                &mut piece,
                true,
                &sc,
                vary.as_deref_mut(),
                &mut lb,
            );
            level_pieces.push(piece);
            if stop_over && lb > target {
                return Ok(bound_out);
            }
        }
        if acc.proved && acc.lazy.pending {
            resolve_pending(k, &mut acc, &mut level_pieces, &sc, vary.as_deref_mut(), lb)?;
        }
        if !acc.proved {
            continue;
        }
        let mut own = CertifiedLevel {
            level,
            pieces: level_pieces,
        };
        let (flow, certified) = close_level(
            k,
            &mut acc,
            &mut own.pieces,
            &sc,
            &mut bound_out,
            &mut last,
            vary.as_deref_mut(),
            lb,
        )?;
        if certified {
            reuse.first = reuse.first.or(Some(own.level));
            reuse.kept = Some(own);
        }
        if matches!(flow, Flow::Stop) {
            break;
        }
    }
    Ok(bound_out)
}
