// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry4::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry8::blend::fillet_section::certificate::*;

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

/// `sm_GnEnclose`: the feet's series over `S = [a.s, b.s]` (a point when they are one
/// station), to order `order_s` in s and `n` in tau, enclosed; `None` where Krawczyk's test
/// fails on S (or an evaluation fails: nothing is proved). `defs`: the faces that are
/// blends by their definitions, enclosed over the boxes (c5b6bb7).
///
/// # Errors
///
/// `InvalidInput` when `order_s` or `n` exceeds the series' size.
#[allow(clippy::too_many_arguments)]
pub fn gn_enclose(
    k: &Kernel,
    faces_n: [&Nurbs; 2],
    leader_n: &NurbsCurve,
    a: &GnStation,
    b: &GnStation,
    r: [f64; 2],
    side: [f64; 2],
    n: usize,
    order_s: usize,
    law: Option<&GnLaw<'_>>,
    defs: Option<&mut GnDefs<'_>>,
) -> Result<Option<Enclosure>> {
    let at = span_at(faces_n, a, b);
    gn_enclose_over(
        k,
        faces_n,
        leader_n,
        &at,
        r,
        side,
        n,
        order_s,
        law,
        defs,
        [EndContinuation::default(); 2],
    )
}

/// `sm_GnEncloseOver` (c5b6bb7): the feet's series over `at.s`, to order `order_s` in s and
/// `n` in tau, enclosed; `None` where Krawczyk's test fails on S (or an evaluation fails:
/// nothing is proved). The centre's residual is evaluated once: the iterations keep the
/// centre.
///
/// **Across a knot line below `C^2` (not the fork's, tangency-labs/solidcraft#14284).** The
/// piecewise enclosure ([`SpanAt::piecewise`], no definitions) for a use of order 1 or less
/// (`order_s` here; `gn_enclose_over_using`'s `use_order` where the caller asks for more
/// orders than its own use takes, as the definition box's centred form does) whose box (the
/// guesses' hull, or a box the one solve's iterations form, #15183) crosses a face's knot line below
/// [`FEET_BOX_CONTINUITY`] by count (a rational circle's doubled quarter knot is `C^0` by
/// count, `C^1` only to rounding) takes the feet cell by cell instead of refusing them: each
/// polynomial piece of such a face the box touches, continued over the whole box, is the
/// face exactly on its own closed span, and those spans cover the box, so every foot is a
/// root of some cell's continued system, and each continued system is smooth, so Krawczyk's
/// operator is exact on it. A first pass solves each cell from the guesses; `H` is the hull
/// of the first box (the guesses' hull, where every cell starts) and the boxes it proves
/// (none proved: `None`). A second pass decides every cell of `H` over `H` itself: `K(H)`
/// inside `H` (a unique root of that cell's system in `H`, its box `K(H)` tightened) or
/// `K(H)` off `H` in some coordinate (no root in `H`). Every root of a cell's system in `H`
/// is in its `K(H)`, so every foot in `H` is in the box of its cell. The result is the hull
/// of the enclosures of the cells whose root's box meets the cell's own closed span (a root
/// outside it is not on the face): the feet that exist in `H`. `None` there (no cell proved
/// in the first pass, or every cell of `H` excluded or off its own span) is, as everywhere
/// here, "not proved", never "no foot": no caller infers an absence from it (the one caller
/// on this path, the definition box's `partials_on`, refuses the box).
/// Roots of two cells kept whose boxes meet are hulled: one foot seen from both sides of the
/// line, or two feet within one box, each enclosed; uniqueness is not claimed then. It is
/// refused (`Unsupported`, by name) where a cell of `H` is not decided, where two kept
/// roots' boxes are apart (two feet the hull would join across a gap), or where `H` touches more than `CELL_PIECES_PER_DIRECTION` (2) pieces of
/// a face in a direction (it spans a whole piece: the span is to be cut); a box past a face's
/// end its kind does not continue is refused `FootPastDomainEnd` as the one solve refuses it,
/// and past an end it continues each cell there is the end span continued (#14284, a cone's
/// part kept off its apex). So a pass costs
/// at most 16 solves, one per cell, whatever the nets' knot counts, with no recursion. These
/// refusals say why a box is not proved at its width, never that the feet are not there:
/// the definition box passes them on, the tangent-edge margin halves its piece on any
/// failure, and a certificate's levels cut the span on it (`SM_GN_TRY`). A
/// box that crosses no such
/// line, a use of order 2 or more (a mean-value form of a definition over its box, which
/// needs the face `C^2` across it), and an enclosure with definitions take the one solve
/// over the hull of the cells' partials as before. Where the guesses' hull misses such a line
/// and the one solve's contraction forms a box across it (#15183: a root on the line, just
/// outside the guesses), that box is one the one solve can never prove (`knot_cuts` refuses
/// its partials), so the loop stops there before evaluating anything over it, and the cell
/// path starts from the hull of the first box and that one, each face's cells listed from
/// the hull (`from_the_crossing`).
///
/// # Errors
///
/// `InvalidInput` when `order_s` or `n` exceeds the series' size; `Unsupported` where the
/// cells across a knot line are refused (above).
#[allow(clippy::too_many_arguments)]
pub fn gn_enclose_over(
    k: &Kernel,
    faces_n: [&Nurbs; 2],
    leader_n: &NurbsCurve,
    at: &SpanAt,
    r: [f64; 2],
    side: [f64; 2],
    n: usize,
    order_s: usize,
    law: Option<&GnLaw<'_>>,
    defs: Option<&mut GnDefs<'_>>,
    ends: [EndContinuation; 2],
) -> Result<Option<Enclosure>> {
    gn_enclose_over_using(
        k, faces_n, leader_n, at, r, side, n, order_s, law, defs, ends, order_s,
    )
}

/// `sm_GnFourthOver`: the bound on the jets' fourth s-derivatives over `[a.s, b.s]`, per
/// face and jet (`m4[f][k]`, infinite where not proved), and on the feet's uv curves',
/// each parameter's times the face's partial in it over the span's box,
/// `|S_u| |u''''| + |S_v| |v''''|` (`uv4[f]`; the fork's is
/// `(|S_u| + |S_v|) max(|u''''|, |v''''|)`, #2690), in their Taylor form at the
/// interval's middle m: `c''''(s)` is within `sum_{j<M} c^(4+j)(m) (s - m)^j / j!` plus the
/// remainder `c^(4+M)(interval) (h/2)^M / M!`, `M = SM_GN_TAYLOR`, the derivatives at the
/// middle enclosed on that one point and the remainder's over the interval.
///
/// # Errors
///
/// `InvalidInput` when `n` exceeds `SM_GN_MAXE`.
#[allow(clippy::too_many_arguments)]
pub fn gn_fourth_over(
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
) -> Result<Fourth> {
    let (fourth, _) = gn_fourth_over_series(
        k, faces_n, leader_n, faces, center, a, b, r, side, n, None, 0, None,
    )?;
    Ok(fourth)
}

/// [`gn_fourth_over`] with the series of [`PieceSeries`] (`None` where they are not all
/// proved, as the fork's out-params are then not all set), and the fork's `pLaw` and
/// `lExtra` (0d43b4c): a ball whose radius varies, and the orders in s the series take
/// past `4 + SM_GN_TAYLOR` (the touch circle's m'); and its `pDefs` (c5b6bb7): the faces
/// that are blends by their definitions, enclosed over the boxes.
///
/// # Errors
///
/// `InvalidInput` when `n` exceeds `SM_GN_MAXE`.
#[allow(clippy::too_many_arguments)]
pub fn gn_fourth_over_series(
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
    law: Option<&GnLaw<'_>>,
    extra: usize,
    defs: Option<&mut GnDefs<'_>>,
) -> Result<(Fourth, Option<PieceSeries>)> {
    let pe = piece_enclosures(
        k, faces_n, leader_n, faces, center, a, b, r, side, n, law, extra, defs, false,
    )?;
    let h = b.s - a.s;
    Ok(match (pe.e5, pe.mid) {
        (Some(e5), Some((mid, e4))) => fourth_of(&e5, &e4, h, n, mid),
        _ => (UNPROVED_FOURTH, None),
    })
}

/// The enclosures of [`gn_fourth_over_series`], in its order: the piece's, then the middle's
/// station and its point enclosure, the latter (`always` false) only where the piece's is
/// proved, as the fork; `always`, also where it is not (the feet's Taylor models start from
/// the middle's).
#[allow(clippy::too_many_arguments)]
pub fn piece_enclosures(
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
    law: Option<&GnLaw<'_>>,
    extra: usize,
    defs: Option<&mut GnDefs<'_>>,
    always: bool,
) -> Result<PieceEnclosures> {
    let mut defs = defs;
    let e5 = gn_enclose(
        k,
        faces_n,
        leader_n,
        a,
        b,
        r,
        side,
        n,
        4 + TAYLOR + extra,
        law,
        defs.as_deref_mut(),
    )?;
    piece_middle(
        k, faces_n, leader_n, faces, center, a, b, r, side, n, law, extra, defs, always, e5,
    )
}

/// [`piece_enclosures`] after the piece's own enclosure `e5`: the middle's station and its
/// point enclosure, where `e5` is proved or `always`.
#[allow(clippy::too_many_arguments)]
pub fn piece_middle(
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
    law: Option<&GnLaw<'_>>,
    extra: usize,
    defs: Option<&mut GnDefs<'_>>,
    always: bool,
    e5: Option<Enclosure>,
) -> Result<PieceEnclosures> {
    let mut out = PieceEnclosures { e5, mid: None };
    if out.e5.is_none() && !always {
        return Ok(out);
    }
    // the middle's station, and the series there
    let mid = 0.5 * (a.s + b.s);
    let mut seed = [0.0_f64; 4];
    for (c, sc) in seed.iter_mut().enumerate() {
        let ac = a.x.get(c).map_or(f64::NAN, |x| x.at(0, 0));
        let bc = b.x.get(c).map_or(f64::NAN, |x| x.at(0, 0));
        *sc = 0.5 * (ac + bc);
    }
    let sm = gn_try!(center.evaluate_point(mid), out);
    let point = Trunc::new(0, 0)?;
    let tol = 1.0e-9 * smax(1.0, sm.length());
    let mid_r = gn_try!(law_series(law, mid, 0, false), out);
    let (smid, _) = gn_try!(
        gn_solve_station_with(
            k,
            faces,
            center,
            mid,
            seed,
            r,
            side,
            point,
            tol,
            StationOptions {
                law: mid_r.as_ref(),
                rule: law.and_then(GnLaw::rule),
                ..StationOptions::default()
            }
        )
        .0,
        out
    );
    let e4 = gn_enclose(
        k,
        faces_n,
        leader_n,
        &smid,
        &smid,
        r,
        side,
        n,
        4 + TAYLOR - 1 + extra,
        law,
        defs,
    )?;
    out.mid = e4.map(|e| (mid, e));
    Ok(out)
}

/// [`piece_enclosures`] of the piece from `a` to `b` without definitions, its middle's taken
/// only where the piece's is proved ([`AheadPiece`]).
#[allow(clippy::too_many_arguments)]
pub fn piece_ahead(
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
    law: Option<&GnLaw<'_>>,
    extra: usize,
) -> Result<AheadPiece> {
    let e5 = gn_enclose(
        k,
        faces_n,
        leader_n,
        a,
        b,
        r,
        side,
        n,
        4 + TAYLOR + extra,
        law,
        None,
    )?;
    if e5.is_none() {
        return Ok(AheadPiece::Unproved);
    }
    piece_middle(
        k, faces_n, leader_n, faces, center, a, b, r, side, n, law, extra, None, false, e5,
    )
    .map(|pe| AheadPiece::Both(Box::new(pe)))
}

/// Takes piece `p`'s feet Taylor models ([`super::feet_tm::gn_enclose_tm`]) where they are
/// still to take: its terms from them met with the interval enclosure's ([`TightPiece`]).
/// Where they are not proved, or a series' enclosure misses the interval one's (which
/// cannot be for the same feet), the piece keeps its interval terms; either way there is
/// nothing more to take.
fn take_tight(p: &mut CertifiedPiece, fc: &FeetCtx<'_, '_>) -> Result<()> {
    take_tight_with(p, fc, |inp| {
        let mut held = fc.defs.as_ref().map(core::cell::RefCell::borrow_mut);
        let defs = match held.as_deref_mut() {
            Some(d) => {
                let [a, b] = &mut d.faces;
                [a.as_mut(), b.as_mut()]
            }
            None => [None, None],
        };
        feet_tm(fc.k, &FeetTm::of(fc), inp, defs)
    })
}

/// A piece's feet Taylor models over its inputs ([`super::feet_tm::gn_enclose_tm`]), on `k`;
/// `defs`: the faces that are blends by their definition, their partials' models from it.
fn feet_tm(
    k: &Kernel,
    ft: &FeetTm<'_, '_>,
    inp: &PieceInputs,
    defs: [Option<&mut GnDefFace<'_>>; 2],
) -> Result<Option<Enclosure>> {
    super::feet_tm::gn_enclose_tm(
        k,
        ft.faces_n,
        ft.leader_n,
        &inp.at,
        ft.r,
        ft.side,
        ft.n,
        ft.order,
        ft.law,
        inp.mid,
        &inp.e4.x,
        defs,
    )
}

/// Methods of [`FeetAhead`] that need more than its own crate has.
pub trait FeetAheadInGeometry9<'a, 'l>: Sized {
    fn ready(&mut self, i: usize, pieces: &[CertifiedPiece]);
    fn take_tight(&mut self, i: usize, p: &mut CertifiedPiece, fc: &FeetCtx<'_, '_>) -> Result<()>;
}

impl<'a, 'l> FeetAheadInGeometry9<'a, 'l> for FeetAhead<'a, 'l> {
    /// Works out the batch from piece `i` where `i` is listed and not held.
    fn ready(&mut self, i: usize, pieces: &[CertifiedPiece]) {
        if !self.on || self.held.iter().any(|&(j, _)| j == i) {
            return;
        }
        let Some(from) = self.which.iter().position(|&j| j == i) else {
            return;
        };
        let batch: Vec<usize> = self
            .which
            .iter()
            .skip(from)
            .take(pieces_ahead_batch())
            .copied()
            .collect();
        let ft = self.ft;
        let made = crate::beside::work_beside_within(self.k, batch.len(), |wk, b| {
            let inp = pieces.get(*batch.get(b)?)?.inputs.as_deref()?;
            Some(feet_tm(wk, &ft, inp, [None, None]))
        });
        let Some(made) = made else {
            self.on = false;
            self.held.clear();
            return;
        };
        self.held = batch
            .iter()
            .zip(made)
            .map(|(&j, (tm, counted))| (j, tm.map(|tm| (tm, counted))))
            .collect();
    }

    /// [`take_tight`] of piece `i`, its feet's Taylor models taken from the batch where they
    /// were worked out ahead (their work added to the kernel's counts).
    fn take_tight(&mut self, i: usize, p: &mut CertifiedPiece, fc: &FeetCtx<'_, '_>) -> Result<()> {
        let made = self
            .held
            .iter_mut()
            .find(|(j, _)| *j == i)
            .and_then(|(_, made)| made.take());
        match made {
            Some((tm, counted)) => {
                self.k.work_counters.add_counted(&counted);
                take_tight_with(p, fc, |_| tm)
            }
            None => take_tight(p, fc),
        }
    }
}
