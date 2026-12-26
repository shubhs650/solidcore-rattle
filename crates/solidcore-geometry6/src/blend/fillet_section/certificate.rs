// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry4::blend::fillet_section::certificate::*;

use super::definition_box::GnDefFace;
use super::definition_box::GnDefs;
use super::form::{binom, gn_form_normalized, GnSectionFormT};
use super::interval::{cmax, cmin, round_down, round_up, Ivl};
use super::series::{GnScalar, Ser, Trunc, VSer, MAX_E, MAX_S, TAYLOR, VZ};
use super::shared_profile::{SharedProfile, StationRule};
use super::station::gn_evaluate_point_ref;
use super::station::gn_evaluate_vn;
use super::station::gn_jacobian_ref;
use super::station::gn_top_jets;
use super::station::knot;
use super::station::smax;
use super::station::solve4;
use super::station::span;
use super::station::GnIncremental;
use super::station::GnStation;
use super::station::GnSystem;
use super::station::Nurbs;
use super::station::Partials;
use super::station::StationOptions;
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

/// Methods of [`EndContinuation`] that need more than its own crate has.
pub trait EndContinuationInGeometry6: Sized {
    #[must_use]
    fn of(surface: &Surface) -> Self;
}

impl EndContinuationInGeometry6 for EndContinuation {
    /// The directions `surface`'s kind is a line in: a plane both; a cone (a cylinder among
    /// them) its generator direction (the NURB's v, or u where its parameters are swapped),
    /// with its apex where it has one; an extrusion its extrusion direction (likewise); none
    /// for every other kind.
    #[must_use]
    fn of(surface: &Surface) -> Self {
        use crate::surface::surface::p2::SurfaceKind;
        let along = |swapped: bool| Self {
            u: swapped,
            v: !swapped,
            apex: None,
        };
        match surface.kind() {
            SurfaceKind::Plane(_) => Self {
                u: true,
                v: true,
                apex: None,
            },
            SurfaceKind::Cone(c) => {
                let canonical = c.canonical();
                let mut e = along(canonical.swap_uv);
                if !c.is_cylinder() {
                    let (o, z) = (canonical.origin.origin(), canonical.origin.z_axis());
                    e.apex = Some(ConeAxis {
                        origin: [o.x, o.y, o.z],
                        axis: [z.x, z.y, z.z],
                    });
                }
                e
            }
            SurfaceKind::SurfOfExtrusion(e) => along(e.swap_uv()),
            _ => Self::default(),
        }
    }
}

/// Not upstream: the enclosures of a level's pieces ([`gn_certify_span_reusing`]) worked out
/// ahead on worker threads beside each other ([`crate::beside::work_beside`]), a batch of up
/// to [`pieces_ahead_batch`] from the piece the level needs next. A piece's enclosures read
/// the faces, the leader, the law and its two end stations alone, so a worker works out
/// the ones the level would, bit for bit: the level takes them in its own order, adds the
/// work each counted as it takes it, and decides every piece as before. The pieces of a
/// batch past the one where the level stops are dropped, their work not counted.
pub struct PiecesAhead<'a> {
    k: &'a Kernel,
    /// A piece's enclosures on a worker's kernel.
    work: &'a (dyn Fn(&Kernel, usize) -> Result<AheadPiece> + Sync + 'a),
    /// The level's pieces.
    pieces: usize,
    /// Whether pieces are worked out ahead (off once a batch is not).
    on: bool,
    /// The batch held, from piece `from`.
    from: usize,
    held: Vec<Option<AheadMade>>,
}

impl<'a> PiecesAhead<'a> {
    /// The ahead of a level of `pieces` pieces; working nothing out ahead where `allowed` is
    /// not, for fewer than [`PIECES_AHEAD_FROM`] pieces, or where the helper declines
    /// ([`crate::beside::declines_within`]: a span worked out ahead beside others shares its
    /// pieces over the same workers, [`crate::beside::work_beside_within`]).
    pub fn new(
        k: &'a Kernel,
        pieces: usize,
        allowed: bool,
        work: &'a (dyn Fn(&Kernel, usize) -> Result<AheadPiece> + Sync + 'a),
    ) -> Self {
        let on = allowed && pieces >= PIECES_AHEAD_FROM && !crate::beside::declines_within(k);
        Self {
            k,
            work,
            pieces,
            on,
            from: 0,
            held: Vec::new(),
        }
    }

    /// Piece `i`'s enclosures worked out ahead, its work added to the kernel's counts; `None`
    /// where they were not (the level works them out itself).
    pub fn take(&mut self, i: usize) -> Option<Result<AheadPiece>> {
        if !self.on {
            return None;
        }
        if i < self.from || i >= self.from + self.held.len() {
            let count = self.pieces.saturating_sub(i).min(pieces_ahead_batch());
            let work = self.work;
            let Some(made) =
                crate::beside::work_beside_within(self.k, count, |wk, j| work(wk, i + j))
            else {
                self.on = false;
                return None;
            };
            self.from = i;
            self.held = made.into_iter().map(Some).collect();
        }
        let (made, counted) = self.held.get_mut(i - self.from)?.take()?;
        self.k.work_counters.add_counted(&counted);
        Some(made)
    }
}

/// `sm_GnVarying`: a section whose thumbweight varies along s (the equal area one,
/// resolved per station): its order, `r1 r2`, and I's enclosures on their grid.
#[derive(Clone, Debug, PartialEq)]
pub struct GnVarying {
    /// `n`.
    pub n: usize,
    /// `r1`, `r2` (the fork's `dRR` is their product, rounded; the certificate takes it
    /// in intervals from the radii).
    pub r: [f64; 2],
    /// `pCells`: I's enclosures, computed once per cell.
    pub cells: GnAreaCells,
    /// The thumbweight's proved enclosure, `[lo, hi]`, over every span certified with this
    /// ([`gn_certify_span`]: the union of its pieces' [`GnRowTerms::w`] at each level whose
    /// bound it returns); `[inf, -inf]` before any. Not upstream.
    pub w: [f64; 2],
}

impl GnVarying {
    /// Takes in what `other`, a copy of this one that certified other spans, worked out: the
    /// enclosures of I it computed that this one has not ([`GnAreaCells::absorb`]), and its
    /// thumbweight's enclosure (the union). Not upstream.
    pub fn absorb(&mut self, other: &GnVarying) {
        self.cells.absorb(&other.cells);
        let ([lo, hi], [olo, ohi]) = (self.w, other.w);
        self.w = [cmin(lo, olo), cmax(hi, ohi)];
    }
}

/// The equal area thumbweight over a piece: an interval that holds, for every s of the
/// piece, the root w of `I(w) = Tg(s)` (`tg0`, the target's enclosure over the piece), by
/// interval Newton about the float root `guess` on intervals of w widened from it; `None`
/// where no step proves it (from `sm_GnRowTermsOver`, shared with the volume enclosure,
/// #13644).
pub fn gn_w_root(k: &Kernel, cells: &mut GnAreaCells, guess: f64, tg0: Ivl) -> Option<Ivl> {
    let phi = cells.at(k, guess) - tg0;
    let mut rho = 1.0e-12 * (1.0 + guess.abs());
    for _ in 0..40 {
        let w = Ivl::new(guess - rho, guess + rho);
        if w.hi >= 1.0 {
            return None;
        }
        // `held`: the interval (holding w, so the guess) over which `d1` holds I'; off the
        // cells' grid the wider one the sum is kept by (#13383), where the root's
        // interval Newton test is taken: `nn` inside it holds the root for every s
        let (series, held) = cells.over_held(k, w);
        let d1 = series.at(1);
        if d1.hi < 0.0 {
            let nn = Ivl::from(guess) - phi / d1;
            if nn.lo > held.lo && nn.hi < held.hi {
                return Some(nn);
            }
        }
        rho *= 4.0;
    }
    None
}

/// `sm_GnRowTermsOver`: the row terms over one piece, folded into `rt` (largest X, Y, R;
/// least W); `false` where w's enclosure or a term is not proved. `f`, `centre`: the
/// feet's and V's series over the piece (to order `K = 4 + SM_GN_TAYLOR` in s); `fm`,
/// `cm`: at its middle (to K - 1); `d`: s less the middle over the piece.
#[allow(clippy::too_many_arguments)]
pub fn gn_row_terms_over(
    k: &Kernel,
    vary: &mut GnVarying,
    f: &[VSer<Ivl>; 2],
    centre: &VSer<Ivl>,
    fm: &[VSer<Ivl>; 2],
    cm: &VSer<Ivl>,
    d: Ivl,
    guess: f64,
    bar: &GnSectionFormT<Ivl>,
    o: [f64; 3],
    rt: &mut GnRowTerms,
) -> bool {
    const K: usize = 4 + TAYLOR;
    let n = vary.n;
    let u = gn_half_angle(&gn_wedge_cos_over(f, centre, fm, cm, vary.r, d));
    let tg = gn_target(&u);
    let Some(w0) = gn_w_root(k, &mut vary.cells, guess, tg.at(0)) else {
        return false;
    };
    let [w_lo, w_hi] = rt.w;
    rt.w = [cmin(w_lo, w0.lo), cmax(w_hi, w0.hi)];
    let over_w0 = vary.cells.over(k, w0);
    let sw = gn_invert(&tg, &over_w0, w0);
    let form = gn_form_normalized(n, sw);
    // the jets c'_ik as series in s over the piece
    let mut c = [[[Tay::<Ivl>::zero(); 3]; MAX_E + 1]; 2];
    let mut r_max = 0.0_f64;
    for (cf, (ff, ffm)) in c.iter_mut().zip(f.iter().zip(fm)) {
        let mut sum = 0.0_f64;
        for (kk, ck) in cf.iter_mut().enumerate().take(n + 1) {
            let mut sq = 0.0_f64;
            for (q, ckq) in ck.iter_mut().enumerate() {
                let mut ac_mid = [IZ; K];
                for (i, a) in ac_mid.iter_mut().enumerate() {
                    *a = vat(ffm, q, i, kk);
                }
                *ckq = centred(&ac_mid, vat(ff, q, K, kk), K, d);
                if kk == 0 {
                    let oq = o.get(q).copied().unwrap_or(f64::NAN);
                    ckq.set(0, ckq.at(0) - Ivl::from(oq));
                }
                sq += ckq.at(0).mag() * ckq.at(0).mag();
            }
            sum += crate::geom::vector3d::sqrt(sq);
        }
        r_max = cmax(r_max, sum);
    }
    for (j, wj) in form.w.iter().enumerate() {
        let mut sq = 0.0_f64;
        for q in 0..3 {
            // the coefficient of sigma^4 of sum_ik dg_ikj c'_ik
            let mut s4 = IZ;
            for ((gf, bf), cf) in form.g.iter().zip(&bar.g).zip(&c) {
                for ((gk, bk), ck) in gf.iter().zip(bf).zip(cf).take(n + 1) {
                    let (Some(&g), Some(&b), Some(ckq)) = (gk.get(j), bk.get(j), ck.get(q)) else {
                        continue;
                    };
                    let mut dg = g;
                    dg.set(0, dg.at(0) - b);
                    for i in 0..=TAY {
                        s4 = s4 + dg.at(i) * ckq.at(TAY - i);
                    }
                }
            }
            sq += s4.mag() * s4.mag();
        }
        let dx = 24.0 * crate::geom::vector3d::sqrt(sq);
        let dy = 24.0 * wj.at(TAY).mag();
        let dwlo = wj.at(0).lo;
        if !(dx.is_finite() && dy.is_finite() && dwlo > 0.0) {
            return false;
        }
        let (Some(xj), Some(yj), Some(lj)) = (rt.x.get_mut(j), rt.y.get_mut(j), rt.w_lo.get_mut(j))
        else {
            return false;
        };
        *xj = cmax(*xj, dx);
        *yj = cmax(*yj, dy);
        *lj = cmin(*lj, dwlo);
    }
    if !r_max.is_finite() {
        return false;
    }
    rt.r = cmax(rt.r, r_max);
    true
}

/// What a piece's feet Taylor models take from its span: the faces, the leader, the
/// offsets and sides, the jets graded and the series' order, the radius law, whether the
/// span's rows vary, and whether they are taken at all (#14405).
pub struct FeetCtx<'a, 'l> {
    pub k: &'a Kernel,
    pub faces_n: [&'a Nurbs; 2],
    pub leader_n: &'a NurbsCurve,
    pub r: [f64; 2],
    pub side: [f64; 2],
    pub n: usize,
    pub order: usize,
    pub law: Option<&'a GnLaw<'l>>,
    pub rows_vary: bool,
    /// Whether the feet's Taylor models are taken at all (a thumbweight that does not
    /// vary).
    pub on: bool,
    /// The blends by their definition among the faces, for their partials' models (their
    /// own copy: the pieces' stations they solve are cached there).
    pub defs: Option<core::cell::RefCell<GnDefs<'a>>>,
}

/// What [`feet_tm`] reads of a span's [`FeetCtx`] (all of it but the kernel).
#[derive(Clone, Copy)]
pub struct FeetTm<'a, 'l> {
    pub faces_n: [&'a Nurbs; 2],
    pub leader_n: &'a NurbsCurve,
    pub r: [f64; 2],
    pub side: [f64; 2],
    pub n: usize,
    pub order: usize,
    pub law: Option<&'a GnLaw<'l>>,
}

impl<'a, 'l> FeetTm<'a, 'l> {
    pub fn of(fc: &FeetCtx<'a, 'l>) -> Self {
        Self {
            faces_n: fc.faces_n,
            leader_n: fc.leader_n,
            r: fc.r,
            side: fc.side,
            n: fc.n,
            order: fc.order,
            law: fc.law,
        }
    }
}

/// [`take_tight`] with the feet Taylor models of the piece's inputs from `tm`.
pub fn take_tight_with(
    p: &mut CertifiedPiece,
    fc: &FeetCtx<'_, '_>,
    tm: impl FnOnce(&PieceInputs) -> Result<Option<Enclosure>>,
) -> Result<()> {
    let Some(inp) = p.inputs.take() else {
        return Ok(());
    };
    let Some(e5) = tm(&inp)? else {
        return Ok(());
    };
    let [s0, s1] = p.s;
    let (fourth_tm, series_tm) = fourth_of(&e5, &inp.e4, s1 - s0, fc.n, inp.mid);
    let series = if fc.rows_vary {
        let Some(mut t) = series_tm else {
            return Ok(());
        };
        if let Some(o) = p.series.as_deref() {
            if !(meet_vser(&mut t.f[0], &o.f[0])
                && meet_vser(&mut t.f[1], &o.f[1])
                && meet_vser(&mut t.v, &o.v))
            {
                return Ok(());
            }
        }
        Some(t)
    } else {
        None
    };
    p.tight = Some(Box::new(TightPiece {
        fourth: meet_fourth(&p.fourth, &fourth_tm),
        series,
    }));
    Ok(())
}

/// What a span's levels share: its stations, the varying thumbweight's fixed form and the
/// point O the rows are taken about, what it knows for every level, and what its pieces'
/// feet Taylor models take.
pub struct SpanCtx<'s, 'a, 'l> {
    pub a: &'s GnStation,
    pub b: &'s GnStation,
    pub bar: &'s GnSectionFormT<Ivl>,
    pub o: [f64; 3],
    pub level: &'s LevelCtx,
    pub feet: &'s FeetCtx<'a, 'l>,
}

/// The varying rows' terms of the piece `[s0, s1]` from its series `ps` (`None` where not
/// proved), about the span's first station.
fn vary_terms(
    k: &Kernel,
    v: &mut GnVarying,
    sc: &SpanCtx<'_, '_, '_>,
    s01: [f64; 2],
    ps: &PieceSeries,
    ld: usize,
) -> Option<GnRowTerms> {
    // the root's guess at the piece's middle: the stations' thumbweights, linearly
    let t = (ps.mid - sc.a.s) / sc.level.h;
    let d = Ivl::new(s01[0], s01[1]) - Ivl::from(ps.mid);
    let guess = (1.0 - t) * sc.a.w + t * sc.b.w;
    let mut terms = no_rows(ld);
    let proved = gn_row_terms_over(
        k, v, &ps.f, &ps.v, &ps.fm, &ps.vm, d, guess, sc.bar, sc.o, &mut terms,
    );
    proved.then_some(terms)
}

/// The rows a piece holds from its feet Taylor models' series `ps` (the piece's tighter
/// terms, met with those it held: `held`): the varying rows' and the arc's, both ways.
#[allow(clippy::too_many_arguments)]
pub fn tight_rows(
    k: &Kernel,
    vary: Option<&mut GnVarying>,
    sc: &SpanCtx<'_, '_, '_>,
    s01: [f64; 2],
    ps: &PieceSeries,
    ld: usize,
    held: Option<&PieceRows>,
) -> Option<PieceRows> {
    let mut pr = PieceRows {
        vary: None,
        arc: None,
        tight: true,
        pending: false,
    };
    if let Some(v) = vary {
        let t = vary_terms(k, v, sc, s01, ps, ld);
        let h = held.and_then(|h| h.vary.as_ref());
        pr.vary = match (t, h) {
            (Some(t), Some(h)) => Some(meet_rows(&t, h)),
            (Some(t), None) => Some(t),
            (None, Some(h)) => Some(h.clone()),
            (None, None) => return None,
        };
    }
    if sc.level.arc {
        let d = Ivl::new(s01[0], s01[1]) - Ivl::from(ps.mid);
        let t = arc_terms_over(&ps.f, &ps.v, &ps.fm, &ps.vm, d, sc.o, sc.level.touch).tight;
        let t = match held.and_then(|h| h.arc) {
            Some(h) => h.meet(t),
            None => t,
        };
        if !t.proves() {
            return None;
        }
        pr.arc = Some(t);
    }
    Some(pr)
}

/// A lower bound on every level's certified bound for the span, from piece `p`'s middle
/// (#14405): every piece holding the middle bounds the jets', the feet's and the arc rows'
/// fourth derivatives there from above, so each level's bound is at least the bound of
/// their least values there (the varying thumbweight's rows are not counted). It decides
/// only whether the feet's Taylor models are taken: over the target, no terms certify the
/// span, and taking them could not change its verdict.
fn piece_least(p: &CertifiedPiece, sc: &SpanCtx<'_, '_, '_>) -> f64 {
    let ctx = sc.level;
    let h = ctx.h;
    let k4 = h * h * h * h / 384.0;
    // the least values from the middle's point enclosure (the fourth terms' least parts)
    let from_e4 = p.inputs.as_deref().map(|inp| {
        let [s0, s1] = p.s;
        fourth_of(&inp.e4, &inp.e4, s1 - s0, ctx.l_jets, inp.mid)
    });
    let (fourth, series) = match (&from_e4, p.tight.as_deref()) {
        (Some((f, s)), _) => (f, s.as_ref()),
        (None, Some(t)) => (&t.fourth, t.series.as_ref()),
        (None, None) => (&p.fourth, p.series.as_deref()),
    };
    let (_, _, m4_lo, uv4_lo, _, _) = fourth;
    let mut lb = jets_uv_bound(ctx, m4_lo, uv4_lo);
    if ctx.arc {
        if let Some([xl, yl, wh]) = series.and_then(|ps| arc_least_at(ps, sc.o, ctx.touch)) {
            for ((&x, &y), &w) in xl.iter().zip(&yl).zip(&wh) {
                // den = w_lo - kh y is at most w_hi - kh y_lo, num at least kh x_lo
                let den = round_up(w - k4 * y);
                if den > 0.0 {
                    lb = cmax(lb, round_down(k4 * x / den));
                }
            }
        }
    }
    round_down(lb * (1.0 - 1.0e-12))
}

/// Folds piece `p` of the span into `acc`: its interval terms into the steering ones
/// (their least values at its middle only where `steer`: the middle lies in the span), and
/// the terms it holds into the certifying ones. It holds the interval terms where they
/// prove it (the arc's Taylor models at once where only those prove its rows, #14405), or
/// its feet's Taylor models' where already taken; otherwise it is pending (its feet's
/// Taylor models taken once the level's pieces are in, [`resolve_pending`]) where those can
/// still bring the level to the target ([`gate`]), and not proved where not. Its floor
/// terms go into the level's ([`piece_floor`]).
pub fn absorb_piece(
    k: &Kernel,
    acc: &mut LevelAcc,
    p: &mut CertifiedPiece,
    steer: bool,
    sc: &SpanCtx<'_, '_, '_>,
    vary: Option<&mut GnVarying>,
    lb: &mut f64,
) {
    let mut vary = vary;
    if steer && sc.feet.on {
        *lb = cmax(*lb, piece_least(p, sc));
    }
    let ctx = sc.level;
    let ld = acc.rows.x.len();
    // the interval enclosure's terms: they steer
    let old_feet = fold_feet(
        &mut acc.m4_old,
        &mut acc.uv4_old,
        &mut acc.uv4_fork_old,
        &p.fourth,
        ctx.l_jets,
    );
    let (_, _, pm_lo, puv_lo, _, puv_lo_fork) = &p.fourth;
    if steer {
        for (lf, plf) in acc.m4_lo.iter_mut().zip(pm_lo) {
            for (l, &pl) in lf.iter_mut().zip(plf) {
                *l = cmax(*l, pl);
            }
        }
        for (l, &pl) in acc.uv4_lo.iter_mut().zip(puv_lo) {
            *l = cmax(*l, pl);
        }
        for (l, &pl) in acc.uv4_lo_fork.iter_mut().zip(puv_lo_fork) {
            *l = cmax(*l, pl);
        }
    }
    let ps_old = p.series.as_deref().filter(|_| old_feet);
    let vary_old: Option<GnRowTerms> = match (vary.as_deref_mut(), ps_old) {
        (Some(v), Some(ps)) => vary_terms(k, v, sc, p.s, ps, ld),
        _ => None,
    };
    let arc_old = match ps_old {
        Some(ps) if ctx.arc => {
            let d = Ivl::new(p.s[0], p.s[1]) - Ivl::from(ps.mid);
            Some(arc_terms_interval(
                &ps.f, &ps.v, &ps.fm, &ps.vm, d, sc.o, ctx.touch,
            ))
        }
        _ => None,
    };
    let mut old_ok = old_feet;
    if vary.is_some() {
        match &vary_old {
            Some(t) => fold_rows(&mut acc.rows_old, t),
            None => old_ok = false,
        }
    }
    if ctx.arc {
        old_ok = old_ok && arc_old.is_some_and(|t| t.fold(&mut acc.rows_old));
    }
    if !old_ok {
        acc.proved_old = false;
    }
    // the terms it holds: the interval ones where they prove it, else the tighter ones
    let mut held: Option<PieceRows> = None;
    let prev = old_feet.then(|| PieceRows {
        vary: vary_old.clone(),
        arc: arc_old,
        tight: false,
        pending: false,
    });
    if p.tight.is_none() && old_feet {
        let mut pr = PieceRows {
            vary: None,
            arc: None,
            tight: false,
            pending: false,
        };
        let mut ok = vary.is_none() || vary_old.is_some();
        pr.vary = vary_old;
        if ok && ctx.arc {
            match (arc_old, ps_old) {
                (Some(t), _) if t.proves() => pr.arc = Some(t),
                (Some(t), Some(ps)) => {
                    // the arc's Taylor models where only they prove its rows
                    let d = Ivl::new(p.s[0], p.s[1]) - Ivl::from(ps.mid);
                    let tt = t.meet(arc_terms_taylor(
                        &ps.f, &ps.v, &ps.fm, &ps.vm, d, sc.o, ctx.touch,
                    ));
                    pr.tight = true;
                    ok = tt.proves();
                    pr.arc = Some(tt);
                }
                _ => ok = false,
            }
        }
        if ok {
            held = Some(pr);
        }
    }
    piece_floor(acc, p, ctx.l_jets);
    if held.is_none() && p.tight.is_some() {
        // its feet's Taylor models already taken (a halved span's piece): their rows
        held = held_tight(k, vary, sc, p, ld, prev.as_ref());
    }
    if held.is_none()
        && p.tight.is_none()
        && p.inputs.is_some()
        && gate(acc, ctx, *lb) <= ctx.target
    {
        // the interval terms do not prove it: its feet's Taylor models, once the level's
        // other pieces are in, where they can still bring it to the target
        let (vary, arc) = prev.map_or((None, None), |pr| (pr.vary, pr.arc));
        acc.pieces.push(PieceRows {
            vary,
            arc,
            tight: true,
            pending: true,
        });
        acc.lazy.pending = true;
        return;
    }
    let Some(pr) = held else {
        acc.proved = false;
        acc.proved_old = false;
        acc.pieces.push(PieceRows {
            vary: None,
            arc: None,
            tight: true,
            pending: false,
        });
        return;
    };
    let fourth = p.tight.as_deref().map_or(&p.fourth, |t| &t.fourth);
    acc.proved &= fold_feet(
        &mut acc.m4,
        &mut acc.uv4,
        &mut acc.uv4_fork,
        fourth,
        ctx.l_jets,
    );
    if let Some(t) = &pr.vary {
        fold_rows(&mut acc.rows, t);
    }
    if let Some(t) = &pr.arc {
        acc.proved = acc.proved && t.fold(&mut acc.rows);
        if !pr.tight {
            acc.lazy.arc = true;
        }
    }
    if p.tight.is_none() && p.inputs.is_some() {
        acc.lazy.feet = true;
    }
    if !acc.proved {
        acc.proved_old = false;
    }
    acc.pieces.push(pr);
    if acc.lazy.pending && gate(acc, ctx, *lb) > ctx.target {
        // over the target whatever the pending pieces take: not proved, as the interval
        // terms leave it
        acc.proved = false;
    }
}

/// The rows piece `p` holds from its feet's Taylor models where taken ([`tight_rows`], met
/// with `held`); with rows that do not vary, none to take. `None` where not proved.
pub fn held_tight(
    k: &Kernel,
    vary: Option<&mut GnVarying>,
    sc: &SpanCtx<'_, '_, '_>,
    p: &CertifiedPiece,
    ld: usize,
    held: Option<&PieceRows>,
) -> Option<PieceRows> {
    let t = p.tight.as_deref()?;
    match &t.series {
        Some(ps) => tight_rows(k, vary, sc, p.s, ps, ld, held),
        None if !sc.level.rows_vary => Some(PieceRows {
            vary: None,
            arc: None,
            tight: true,
            pending: false,
        }),
        None => None,
    }
}
