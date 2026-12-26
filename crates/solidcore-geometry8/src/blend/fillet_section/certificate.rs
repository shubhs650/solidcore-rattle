// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry4::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::certificate::*;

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

/// A face's partials over `[ua, ub] x [va, vb]`, enclosed (`sm_FacePartialsOver`,
/// c5b6bb7): a NURBS face's piece `(ku, kv)`, continued; a blend by its definition's on
/// the piece of its net along s that `(ku, kv)` is in
/// ([`super::definition_box::definition_partials_over_box`]).
///
/// # Errors
///
/// Those of [`nurbs_partials_over_piece`] and
/// [`super::definition_box::definition_partials_over_box`].
#[allow(clippy::too_many_arguments)]
pub fn face_partials_over(
    k: &Kernel,
    cn: &Nurbs,
    def: Option<&mut GnDefFace<'_>>,
    ku: usize,
    kv: usize,
    ua: f64,
    ub: f64,
    va: f64,
    vb: f64,
    lk: usize,
) -> Result<Partials<Ivl>> {
    if let Some(d) = def {
        return definition_partials_over_box(k, d, cn, ku, kv, ua, ub, va, vb, lk);
    }
    nurbs_partials_over_piece(cn, ku, kv, ua, ub, va, vb, lk)
}

/// [`gn_enclose_over`] for a caller whose use of the result takes partials of order
/// `use_order` (at most `order_s`): the definition box's centred form asks for one order
/// more than its caller uses, to bound the rest, and where the feet's box crosses a knot it
/// returns those partials point by point. A use of order 1 or less takes a box across a
/// knot line below `C^2` cell by cell (see [`gn_enclose_over`]).
///
/// # Errors
///
/// As [`gn_enclose_over`].
#[allow(clippy::too_many_arguments)]
pub fn gn_enclose_over_using(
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
    use_order: usize,
) -> Result<Option<Enclosure>> {
    crate::profile::profile_scope!(k, "blend::certificate::gn_enclose_over");
    let divert = at.piecewise && use_order <= 1 && defs.is_none();
    let enclose = |cells: [FaceCell; 2], over: Option<[Ivl; 4]>| {
        enclose_over_cells(
            k, faces_n, leader_n, at, r, side, n, order_s, law, None, ends, cells, over, false,
        )
    };
    let (_, x0) = guess_box(at);
    if divert {
        let low = low_lines_in(faces_n, &x0);
        if low.iter().any(|&l| l) {
            return enclose_by_cells(faces_n, ends, at.s, &x0, low, enclose);
        }
    }
    let cells = [FaceCell::Hull; 2];
    match enclose_over_cells(
        k, faces_n, leader_n, at, r, side, n, order_s, law, defs, ends, cells, None, divert,
    )? {
        Inner::Proved(e) => {
            let (enc, _) = *e;
            Ok(Some(enc))
        }
        // the one solve formed a box across such a line (#15183): from the hull of its first
        // box and that one, cell by cell, each face's cells listed from the hull
        Inner::Crosses(b) => {
            let (x1, low) = from_the_crossing(faces_n, &x0, &b);
            enclose_by_cells(faces_n, ends, at.s, &x1, low, enclose)
        }
        Inner::Excluded | Inner::Straddles(_) | Inner::Unproved => Ok(None),
    }
}

/// The feet over `at` (piecewise, no definitions, order `order_s` in s and `n` in tau) where
/// their first box crosses a face's knot line below [`FEET_BOX_CONTINUITY`] (T-4812): each
/// face whose part of the box crosses such a line taken on the one polynomial piece the
/// point `held` (its `(u, v)`) lies in, continued over the box; the other face as
/// [`gn_enclose_over_using`] takes it, the hull of its parts. One solve, no cells: the
/// continued piece is smooth, so Krawczyk's operator is exact on its system at any order.
///
/// Only for a caller that knows every foot over `at.s` lies in that piece's closed span,
/// where the continued piece is the face: the definition box's net piece, between two of
/// its stations (`partials_on` in [`super::definition_box`] states why). `None` where no
/// face's first box crosses such a line (not this case), where Krawczyk's test fails, or
/// where the root it proves does not meet the piece's closed span (not on the face). With
/// the enclosure, which faces were taken on their held piece (the others hulled): a hulled
/// face's part of the box may still cross a knot line of `C^2` or more by count, where the
/// part is only as smooth as that line ([`every_crossing_face_held`]).
///
/// # Errors
///
/// As [`gn_enclose_over`]; a box past a face's end its kind does not continue is refused
/// by name (`FootPastDomainEnd`).
#[allow(clippy::too_many_arguments)]
pub fn gn_enclose_on_held_pieces(
    k: &Kernel,
    faces_n: [&Nurbs; 2],
    leader_n: &NurbsCurve,
    at: &SpanAt,
    r: [f64; 2],
    side: [f64; 2],
    n: usize,
    order_s: usize,
    law: Option<&GnLaw<'_>>,
    ends: [EndContinuation; 2],
    held: [[f64; 2]; 2],
) -> Result<Option<(Enclosure, [bool; 2])>> {
    let (_, x0) = guess_box(at);
    let low = low_lines_in(faces_n, &x0);
    if !low.iter().any(|&l| l) {
        return Ok(None);
    }
    let [n0, n1] = faces_n;
    let [[u0, v0], [u1, v1]] = held;
    let cell = |n: &Nurbs, low: bool, u: f64, v: f64| {
        if low {
            FaceCell::Piece(span(&n.u, n.p, n.nu, u), span(&n.v, n.q, n.nv, v))
        } else {
            FaceCell::Hull
        }
    };
    let [l0, l1] = low;
    let cells = [cell(n0, l0, u0, v0), cell(n1, l1, u1, v1)];
    match enclose_over_cells(
        k, faces_n, leader_n, at, r, side, n, order_s, law, None, ends, cells, None, false,
    )? {
        Inner::Proved(e) => {
            let (enc, b) = *e;
            let [c0, c1] = cells;
            let on = meets_own_cell(n0, c0, &b, 0) && meets_own_cell(n1, c1, &b, 1);
            Ok(on.then_some((enc, low)))
        }
        Inner::Excluded | Inner::Straddles(_) | Inner::Crosses(_) | Inner::Unproved => Ok(None),
    }
}

/// [`gn_enclose_over`]'s one solve: each face's partials by its cell ([`FaceCell`]), the
/// feet's box from the guesses (Krawczyk's iterations, as the fork) or, with `over`, that
/// box decided by one Krawczyk step: its `K` inside it (proved), off it in some coordinate
/// (excluded), else not proved.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn enclose_over_cells(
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
    cells: [FaceCell; 2],
    over: Option<[Ivl; 4]>,
    divert: bool,
) -> Result<Inner> {
    let s = at.s;
    let tr = Trunc::new(order_s, n)?;
    // a ball whose radius varies: its law over the span (0d43b4c)
    let rule = law.and_then(GnLaw::rule);
    let law_r = match law {
        Some(law @ GnLaw::Curve { .. }) => {
            Some(gn_try!(law_series_over(law, s, order_s), Inner::Unproved))
        }
        _ => None,
    };
    let law_r = law_r.as_ref();
    let (leader, tangent) = if at.piecewise && at.leader.is_none() {
        gn_try!(leader_series_piecewise(leader_n, s, tr), Inner::Unproved)
    } else {
        gn_try!(
            leader_series_over(leader_n, s, tr, at.leader),
            Inner::Unproved
        )
    };
    let [ku0, ku1] = at.ku;
    let [kv0, kv1] = at.kv;
    let mut defs = defs;
    let mut partials_over = |xl: [f64; 4], xh: [f64; 4], lk: usize| -> Result<[Partials<Ivl>; 2]> {
        let [n0, n1] = faces_n;
        let [l0, l1, l2, l3] = xl;
        let [h0, h1, h2, h3] = xh;
        // A plain reborrow: the prover knows no bound between the lifetimes in a closure's captures.
        let (d0, d1) = match &mut defs {
            Some(d) => {
                let d: &mut GnDefs<'_> = d;
                let [a0, a1] = &mut d.faces;
                (a0.as_mut(), a1.as_mut())
            }
            None => (None, None),
        };
        if at.piecewise && d0.is_none() && d1.is_none() {
            let [e0, e1] = ends;
            let [c0, c1] = cells;
            let one = |n: &Nurbs, e: EndContinuation, f: usize, uv: [f64; 4], cell: FaceCell| {
                let [ua, ub, va, vb] = uv;
                match cell {
                    FaceCell::Hull => nurbs_partials_over_box_ending(
                        n,
                        e,
                        ua,
                        ub,
                        va,
                        vb,
                        lk,
                        FEET_BOX_CONTINUITY,
                    )
                    .map_err(|err| name_foot_past_end(err, f, s, [[ua, ub], [va, vb]], n)),
                    // a cell's piece continued over the box, never past the face's knots
                    // a cell's piece continued over the box: past the net's end only in a
                    // direction the kind continues and only the end span there (#14284's
                    // continuation), a cone's part kept off its apex
                    FaceCell::Piece(ku, kv) => {
                        let (u0, u1) = (knot(&n.u, n.p as isize), knot(&n.u, n.nu as isize));
                        let (v0, v1) = (knot(&n.v, n.q as isize), knot(&n.v, n.nv as isize));
                        let ok = |k: usize,
                                  knots: &[f64],
                                  p: usize,
                                  nn: usize,
                                  lo: f64,
                                  hi: f64,
                                  d0: f64,
                                  d1: f64,
                                  on: bool| {
                            let low_end = lo >= d0 || (on && p == 1 && k == span(knots, p, nn, d0));
                            let high_end =
                                hi <= d1 || (on && p == 1 && k == span(knots, p, nn, d1));
                            low_end && high_end
                        };
                        let named = |err| name_foot_past_end(err, f, s, [[ua, ub], [va, vb]], n);
                        let past_end = || {
                            named(SolidError::Unsupported {
                                operation: OP,
                                reason: FOOT_PAST_END,
                            })
                        };
                        let continued = ua <= ub
                            && va <= vb
                            && ok(ku, &n.u, n.p, n.nu, ua, ub, u0, u1, e.u)
                            && ok(kv, &n.v, n.q, n.nv, va, vb, v0, v1, e.v);
                        if !continued {
                            return Err(past_end());
                        }
                        let past = ua < u0 || ub > u1 || va < v0 || vb > v1;
                        if let (true, Some(cone)) = (past, e.apex) {
                            let domain = [u0, u1, v0, v1];
                            let part = [ua, ub, va, vb];
                            if !back_to_the_end_off_the_axis(n, ku, kv, part, domain, cone)? {
                                return Err(past_end());
                            }
                        }
                        nurbs_partials_over_piece(n, ku, kv, ua, ub, va, vb, lk)
                    }
                }
            };
            return Ok([
                one(n0, e0, 0, [l0, h0, l1, h1], c0)?,
                one(n1, e1, 1, [l2, h2, l3, h3], c1)?,
            ]);
        }
        Ok([
            face_partials_over(k, n0, d0, ku0, kv0, l0, h0, l1, h1, lk)?,
            face_partials_over(k, n1, d1, ku1, kv1, l2, h2, l3, h3, lk)?,
        ])
    };

    // the feet's box: Krawczyk's operator from the guesses' hull, or over the box given
    let (mut xm, mut bx_) = guess_box(at);
    if let Some(h) = over {
        bx_ = h;
        xm = h.map(Ivl::mid);
    }
    let mut y = [[0.0_f64; 4]; 4];
    let mut cm = [[IZ; 4]; 4];
    let mut q = f64::INFINITY;
    // the norm q is taken in: the maximum norm (`None`), or scaled by the unknowns' own
    // scales (#13692, [`contraction_in`])
    let mut scales: Option<[f64; 4]> = None;
    let mut proved = false;
    // G at the box's centre (which the iterations keep) for every s in the span
    let sg = {
        let pc = gn_try!(partials_over(xm, xm, 2), Inner::Unproved);
        let [pc0, pc1] = &pc;
        gn_try!(
            gn_evaluate_point_ref(
                [pc0, pc1],
                &xm.map(Ivl::from),
                &leader,
                &tangent,
                r,
                side,
                law_r,
                rule
            ),
            Inner::Unproved
        )
    };
    let mut it = 0;
    while it < 8 && !proved {
        it += 1;
        // the Jacobian over the box
        let pb = gn_try!(
            partials_over(bx_.map(|x| x.lo), bx_.map(|x| x.hi), 2),
            Inner::Unproved
        );
        let [pb0, pb1] = &pb;
        let jac = gn_try!(
            gn_jacobian_ref([pb0, pb1], &bx_, &leader, &tangent, r, side, law_r, rule),
            Inner::Unproved
        );
        let jm = jac.map(|row| row.map(Ivl::mid));
        y = gn_try!(inverse4(&jm), Inner::Unproved);
        (cm, q, scales) = contraction_in(&y, &jac, &jm);
        let kk = k_operator(&xm, &y, &sg, &cm, &bx_);
        let verdict = classify_k(&kk, &bx_);
        let inside = q < 1.0 && verdict == KVerdict::Inside;
        if inside {
            for (xi, ki) in bx_.iter_mut().zip(&kk) {
                *xi = Ivl::new(cmax(xi.lo, ki.lo), cmin(xi.hi, ki.hi));
            }
            proved = true;
        } else if over.is_some() {
            // over a given box, one step decides: every root in it is in K, so K off the
            // box in some coordinate is no root there
            return Ok(match verdict {
                KVerdict::Off => Inner::Excluded,
                // K meets the box: widened over K, the box may take it inside (the second
                // pass's next round); a step that does not contract decides nothing
                KVerdict::Straddles if q < 1.0 => Inner::Straddles(kk),
                KVerdict::Straddles | KVerdict::Inside => Inner::Unproved,
            });
        } else {
            let contracts = q < 1.0;
            if !contracts {
                return Ok(Inner::Unproved); // the span is too long for its Jacobian to be one preconditioner's
            }
            // the next box from the contraction: K's radii are at most d + |C| w for a box
            // of radii w about the centre, d those of Y G, so the box of radii
            // w = (I - |C|)^-1 d holds its K; a half more, to clear rounding and the change
            // of C with the box
            let mut d = [0.0_f64; 4];
            for (di, yi) in d.iter_mut().zip(&y) {
                let mut v = IZ;
                for (&yij, &gj) in yi.iter().zip(&sg) {
                    v = v + Ivl::from(yij) * gj;
                }
                *di = (v - Ivl::from(v.mid())).mag() + v.mid().abs();
            }
            let mut w = d;
            for _ in 0..200 {
                let mut wn = [0.0_f64; 4];
                for ((wni, &di), ci) in wn.iter_mut().zip(&d).zip(&cm) {
                    *wni = di;
                    for (cij, &wj) in ci.iter().zip(&w) {
                        *wni += cij.mag() * wj;
                    }
                }
                w = wn;
            }
            for ((xi, &wi), &mi) in bx_.iter_mut().zip(&w).zip(&xm) {
                let rr = 1.5 * wi + 1.0e-12 * (1.0 + mi.abs());
                if !rr.is_finite() {
                    return Ok(Inner::Unproved);
                }
                *xi = Ivl::new(mi - rr, mi + rr);
            }
            // a box across a knot line below C^2, for a use of order 1 or less: the one solve
            // can never prove it (`knot_cuts` refuses its partials, so the next step's Jacobian
            // is refused and nothing is proved), so it goes cell by cell (#15183). Decided by
            // where the box lies, before anything is evaluated over it
            if divert && cells == [FaceCell::Hull; 2] && over.is_none() {
                let [f0, f1] = faces_n;
                if crosses_low_line_at(f0, &bx_, 0) || crosses_low_line_at(f1, &bx_, 1) {
                    return Ok(Inner::Crosses(bx_));
                }
            }
        }
    }
    if !proved {
        return Ok(Inner::Unproved);
    }
    // tighten the proved box (not the fork's): Krawczyk's operator again, about the box's
    // own centre and with the Jacobian over the box, intersected with it, while that
    // shrinks the box by a tenth or more. Every root in a box is in its K, so the box
    // keeps the feet; its C (over a box that holds the final one) still bounds the
    // coefficients' solve, and a narrower box is a smaller q, so the coefficients'
    // enclosures (rho / (1 - q) at every order) are tighter
    for _ in 0..TIGHTEN_STEPS {
        let width = |b: &[Ivl; 4]| b.iter().map(|x| x.hi - x.lo).fold(0.0_f64, cmax);
        let w0 = width(&bx_);
        let xc = bx_.map(Ivl::mid);
        let Ok(pc) = partials_over(xc, xc, 2) else {
            break;
        };
        let [pc0, pc1] = &pc;
        let Ok(sgc) = gn_evaluate_point_ref(
            [pc0, pc1],
            &xc.map(Ivl::from),
            &leader,
            &tangent,
            r,
            side,
            law_r,
            rule,
        ) else {
            break;
        };
        let Ok(pb) = partials_over(bx_.map(|x| x.lo), bx_.map(|x| x.hi), 2) else {
            break;
        };
        let [pb0, pb1] = &pb;
        let Ok(jac) = gn_jacobian_ref([pb0, pb1], &bx_, &leader, &tangent, r, side, law_r, rule)
        else {
            break;
        };
        let jmc = jac.map(|row| row.map(Ivl::mid));
        let Ok(yc) = inverse4(&jmc) else {
            break;
        };
        let (cc, qc, sc) = contraction_in(&yc, &jac, &jmc);
        let contracts = qc < 1.0;
        if !contracts {
            break;
        }
        let mut next = bx_;
        let mut empty = false;
        let kc = k_operator(&xc, &yc, &sgc, &cc, &bx_);
        for (xi, kv) in next.iter_mut().zip(kc) {
            let lo = cmax(xi.lo, kv.lo);
            let hi = cmin(xi.hi, kv.hi);
            let holds = lo <= hi;
            if !holds {
                empty = true;
            }
            *xi = Ivl::new(lo, hi);
        }
        if empty {
            break;
        }
        // the C and q over the box just shrunk hold for the narrower one
        y = yc;
        cm = cc;
        q = qc;
        scales = sc;
        bx_ = next;
        let shrank = width(&bx_) < 0.9 * w0;
        if !shrank {
            break;
        }
    }

    // the feet's Taylor coefficients over the span, order by order: x = -Y R + C x,
    // |x| <= rho
    let lk = tr.s() + tr.e() + 1;
    let pk = gn_try!(
        partials_over(bx_.map(|x| x.lo), bx_.map(|x| x.hi), lk),
        Inner::Unproved
    );
    let sysk = system(&pk, &leader, &tangent, r, side, law_r, rule);
    let mut sx = bx_.map(Ser::constant);
    // the highest power of eps solved for (the section's jets of order n are the face
    // curve's)
    let eps_solved = if n >= 1 {
        cmin_usize(tr.e(), n - 1)
    } else {
        tr.e()
    };
    let need_top = n >= 1 && n <= tr.e();
    let (mut f, v, nrm) = if tr.s() + tr.e() >= 1 {
        let mut series = GnIncremental::new(&sysk);
        for tot in 1..=(tr.s() + tr.e()) {
            // this order's coefficients are those with i + k = tot, k <= eps_solved: G's at
            // them depend only on x's at lower or equal powers of sigma and eps, so G is
            // computed only there (bit for bit the whole truncation's, `Trunc::computing`),
            // and incrementally (`GnIncremental`) so lower orders are not recomputed
            let eps = cmin_usize(eps_solved, tot);
            if tot > tr.s() + eps {
                continue;
            }
            let sg = gn_try!(
                series.evaluate_g(&sx, tr.computing(tot, eps)),
                Inner::Unproved
            );
            for i in 0..=cmin_usize(tr.s(), tot) {
                let k = tot - i;
                // the section's jets of order n are the face curve's (gn_top_jets, 3bc54a4)
                if k > tr.e() || (n >= 1 && k >= n) {
                    continue;
                }
                let mut yr = [IZ; 4];
                for (yrr, yrow) in yr.iter_mut().zip(&y) {
                    let mut v = IZ;
                    for (&yrc, gc) in yrow.iter().zip(sg) {
                        v = v - Ivl::from(yrc) * gc.at(i, k);
                    }
                    *yrr = v;
                }
                // 1 - q rounded down: the quotient rounded up is then at least the exact one
                let gap = round_down(1.0 - q);
                if !gap.is_finite() || gap <= 0.0 {
                    return Ok(Inner::Unproved);
                }
                // |x| <= rho per unknown, in the norm q was taken in (#13692)
                let rho = radii_in(&yr.map(Ivl::mag), gap, scales.as_ref());
                if !rho.iter().all(|r| r.is_finite()) {
                    return Ok(Inner::Unproved);
                }
                for ((sxr, &yrr), crow) in sx.iter_mut().zip(&yr).zip(&cm) {
                    let mut v = yrr;
                    for (&crc, &rc) in crow.iter().zip(&rho) {
                        v = v + crc * Ivl::new(-rc, rc);
                    }
                    sxr.set(i, k, v);
                }
            }
        }
        gn_try!(series.evaluate_final(&sx, tr, need_top), Inner::Unproved);
        series.into_fv(tr, need_top)
    } else {
        let (_, f, v, nrm) = gn_try!(gn_evaluate_vn(&sysk, &sx, tr), Inner::Unproved);
        (f, v, need_top.then_some(nrm))
    };
    if let Some(nrm) = nrm {
        gn_top_jets(n, tr, &nrm, &mut f);
    }
    // the faces' first partials over the box: |S_u| |du| + |S_v| |dv| bounds |dS| for a uv
    // step (du, dv) (#2690: kept apart, where the fork sums them)
    let mut ds = [[0.0_f64; 2]; 2];
    let mut ds_lo = [[0.0_f64; 2]; 2];
    for ((dsf, dsl), pf) in ds.iter_mut().zip(ds_lo.iter_mut()).zip(&pk) {
        let su = pf.at(1, 0);
        let sv = pf.at(0, 1);
        let du = crate::geom::vector3d::sqrt(
            su.x.mag() * su.x.mag() + su.y.mag() * su.y.mag() + su.z.mag() * su.z.mag(),
        );
        let dv = crate::geom::vector3d::sqrt(
            sv.x.mag() * sv.x.mag() + sv.y.mag() * sv.y.mag() + sv.z.mag() * sv.z.mag(),
        );
        *dsf = [du, dv];
        let lu = crate::geom::vector3d::sqrt(
            su.x.mig() * su.x.mig() + su.y.mig() * su.y.mig() + su.z.mig() * su.z.mig(),
        );
        let lv = crate::geom::vector3d::sqrt(
            sv.x.mig() * sv.x.mig() + sv.y.mig() * sv.y.mig() + sv.z.mig() * sv.z.mig(),
        );
        *dsl = [lu, lv];
    }
    Ok(Inner::Proved(Box::new((
        Enclosure {
            f,
            x: sx,
            ds,
            ds_lo,
            v,
        },
        bx_,
    ))))
}
