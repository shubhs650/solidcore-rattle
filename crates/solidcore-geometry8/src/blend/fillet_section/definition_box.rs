// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A face that is a blend by its definition, enclosed over a box of its `(u, v)` for the
//! certificate of a blend on it (not upstream): its feet over the box's s by
//! Krawczyk's operator on the faces under them (every polynomial piece the feet's box
//! covers, hulled), then its arc in rounded interval arithmetic, in the centred form where
//! one order more is held. The blend certificate reads a constant-radius circular section
//! between NURBS faces. The volume enclosure also reads circular sections with a single
//! linear radius span and constant-radius G^n sections with a fixed or the equal area
//! thumbweight.
//!
//! Not in the pinned upstream: the SolidCraft fork's `source/SMLib/src/SmFilletSection.cpp`
//! (tangency-labs/smlib@c5b6bb7, smlib#101, merged at 852dd8c). A round of one radius
//! is built on such a face as its definition (WR-714), the inner one too.
//!
//! | Rust                                  | Fork (`SmFilletSection.cpp`)                     |
//! |---------------------------------------|--------------------------------------------------|
//! | [`DefPiece`]                          | `sm_GnDefPiece`                                  |
//! | [`GnDefFace`], [`GnDefs`]             | `sm_GnDefFace`, `sm_GnDefs`                      |
//! | [`definition_enclosable`]             | `sm_DefinitionEnclosable`                        |
//! | [`gn_def_face_of`]                    | `sm_GnDefFaceOf`                                 |
//! | `def_piece_at` (private)              | `sm_DefPieceAt`                                  |
//! | [`bern_taylor_over`]                  | `sm_BernTaylorOver`                              |
//! | [`definition_partials_naive`]         | `sm_DefinitionPartialsNaive`                     |
//! | [`definition_partials_over_box`]      | `sm_DefinitionPartialsOverBox`                   |
//! | [`definition_partials_tm`]            | none (the feet's Taylor models, not the fork's)  |
//!
//! Deviations:
//! - **Ownership.** `sm_GnDefFace` points at the definition and its supports; here they
//!   are borrowed for the certificate's lifetime. Its pieces' cache is a `Vec` grown to
//!   the net's knot count on first use, as the fork's.
//! - **Out-params.** Every function returns its results; `SM_ERR` is
//!   [`SolidError::sm_err`], which the certificate takes as nothing proved.
//! - **Bounds.** The enclosure of the inner definition's feet takes no definition of its
//!   own (its supports are NURBS faces), so the nesting is one deep.
//! - **Pieces (#2570).** The fork takes, over every box, the faces' and the leader's
//!   polynomial pieces at the station in the middle of the net's piece the box is in,
//!   continued: the surfaces only where the net has a station wherever a foot crosses a
//!   knot line or the leader's knot, which a net with knots removed, refitted or edited
//!   does not, and a box past a station continues the pieces across it. Here every box
//!   is cut at the leader's knots it crosses, and its feet's box at the faces' knot lines,
//!   each part enclosed on its own pieces (exact there) and the hull taken: the
//!   definition piecewise, whatever the net. A part whose feet cross a knot line takes
//!   the direct enclosure, not the centred form. The net's piece only seeds the feet,
//!   except where a part's feet's box crosses a face's knot line below `C^2` at order 2 or
//!   more and is not proved there (T-4812, a support's tangent extension seam): that part
//!   takes the face's piece at the net's piece's middle station, continued, the fork's
//!   reading, on the station invariant (`on_the_held_pieces`).
pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::*;
use crate::methods::*;

use super::certificate::{
    every_crossing_face_held, feet_cross_a_knot, gn_enclose_on_held_pieces, gn_enclose_over_using,
    gn_w_root, is_foot_past_domain_end, knot_cuts, law_series, no_part_of_the_box,
    onto_leader_ends, partials_hull, Enclosure, EndContinuation, GnLaw, NurbsCurve, SpanAt,
};
use super::definition::{t2_pow, tv_dot, T2Of, TvOf};
use super::feet_tm::Ft;
use super::form::{gn_form, gn_form_t, GnSectionForm};
use super::interval::{cmax, cmin, Ivl};
use super::section::{gn_equal_area_w, GN_MAX_ORDER, GN_THUMBWEIGHT_EQUAL_AREA};
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::{
    as_b_spline, gn_solve_station_with, knot, smax, Nurbs, Partials, StationOptions,
};
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, GnAreaCells, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::NOW;
use crate::surface::procedural_blend::{ProceduralBlend, PROCEDURAL_BLEND_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};
use std::sync::Arc;

/// [`gn_def_face_of`], also for a chamfer's chord ([`definition_enclosable_chord_or_arc`]): the
/// gap check of an offset's loops (#20432).
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for a definition that is neither; those of [`gn_def_face_of`].
pub fn gn_chord_or_arc_face_of<'a>(k: &Kernel, surface: &'a Surface) -> Result<GnDefFace<'a>> {
    match surface.kind() {
        SurfaceKind::ProceduralBlend(d) if definition_enclosable_chord_or_arc(surface) => {
            let mut face = def_face(k, d)?;
            face.ends_cut = true;
            Ok(face)
        }
        _ => Err(SolidError::invalid_input(
            OP,
            "a blend by its definition that is not enclosed (only the ball's circle or the chord between its rails, of one radius between NURBS faces, is)",
        )),
    }
}

/// The face of the definition `def`, which the caller's check took.
pub fn def_face<'a>(k: &Kernel, def: &'a ProceduralBlend) -> Result<GnDefFace<'a>> {
    let (Some(s0), Some(s1)) = (def.support(0), def.support(1)) else {
        return Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the definition has no support on a side, though the enclosable check \
                      just found both",
            },
        ));
    };
    let nurbs_of = |s: &Surface| -> Result<Nurbs> {
        let bs = as_b_spline(k, s)?.ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "a support has no NURBS form, though the enclosable check found \
                              it a B-spline surface",
                },
            )
        })?;
        Nurbs::of(&bs)
    };
    let sup_n = [nurbs_of(s0)?, nurbs_of(s1)?];
    let (a, b, swapped) = def.definition_map();
    let order = def.order() as usize;
    let n = if order >= 2 { order } else { 0 };
    let equal_area = n >= 2 && def.def.thumbweight == GN_THUMBWEIGHT_EQUAL_AREA;
    Ok(GnDefFace {
        def,
        sup: [s0, s1],
        sup_n,
        leader: NurbsCurve::of(def.leader())?,
        r: [
            def.offset(0).unwrap_or(f64::NAN),
            def.offset(1).unwrap_or(f64::NAN),
        ],
        law: def.law().map(GnLaw::of).transpose()?,
        side: [
            def.side(0).unwrap_or(f64::NAN),
            def.side(1).unwrap_or(f64::NAN),
        ],
        closes: def.definition().shared.map(GnLaw::SharedProfile),
        a,
        b,
        swapped,
        pieces: Vec::new(),
        failed: Vec::new(),
        ends: [EndContinuation::of(s0), EndContinuation::of(s1)],
        n,
        form: (n >= 2 && !equal_area).then(|| Arc::new(gn_form(n, def.def.thumbweight))),
        area: equal_area.then(|| {
            let mut cells = GnAreaCells::default();
            cells.order = n;
            cells
        }),
        ends_cut: false,
    })
}

/// `sm_DefPieceAt`: the station at the middle of the net's piece `kk` along s, solved
/// once: the feet's Taylor terms there (the guesses over the piece; the fork's also names
/// the faces' and the leader's pieces there, which the enclosure does not take).
///
/// # Errors
///
/// `SM_ERR` for a piece that is not one (an index outside, or two equal knots) or whose
/// station did not solve; those of the seeds' and the leader's evaluations. A later read of
/// a failed piece returns the failure recorded when it failed ([`solve_piece`]).
pub fn def_piece_at(k: &Kernel, d: &mut GnDefFace<'_>, net: &Nurbs, kk: usize) -> Result<DefPiece> {
    let knots = if d.swapped { &net.v } else { &net.u };
    let (Some(&k0), Some(&k1)) = (knots.get(kk), knots.get(kk + 1)) else {
        return Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the net's piece index is past its knots: the certificate takes it from \
                      the knot cuts of the same net",
            },
        ));
    };
    let piece = k1 > k0;
    if !piece {
        return Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the net's piece has two equal knots: the knot cuts name only spans of \
                      positive length",
            },
        ));
    }
    if d.pieces.len() < knots.len() {
        d.pieces.resize(knots.len(), DefPiece::NONE);
    }
    if d.failed.len() < knots.len() {
        d.failed.resize(knots.len(), None);
    }
    let state = d.pieces.get(kk).map_or(-1, |p| p.state);
    if state == 0 {
        let mut p = DefPiece::NONE;
        p.state = -1;
        p.s = d.a[0] + d.b[0] * 0.5 * (k0 + k1);
        if let Some(slot) = d.pieces.get_mut(kk) {
            *slot = p;
        }
        match solve_piece(k, d, p.s) {
            Ok(ax) => {
                p.ax = ax;
                p.state = 1;
                if let Some(slot) = d.pieces.get_mut(kk) {
                    *slot = p;
                }
            }
            // the piece stays failed (-1, as upstream), and later reads report `later`
            Err(pair) => {
                let (now, later) = *pair;
                if let Some(slot) = d.failed.get_mut(kk) {
                    *slot = Some(later);
                }
                return Err(now);
            }
        }
    }
    match (d.pieces.get(kk), d.failed.get(kk)) {
        (Some(p), _) if p.state == 1 => Ok(*p),
        // the piece's station failed on an earlier call: the failure that call recorded
        (Some(_), Some(Some(e))) => Err(e.clone()),
        _ => Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "a failed piece has no slot or no recorded failure: both are sized to \
                      the knots above, and a piece fails only where its failure is recorded",
            },
        )),
    }
}

/// `sm_DefPieceAt`'s solve: the feet at the station `s` in the middle of a piece of the
/// net, their first s-derivatives and their second over 2.
///
/// # Errors
///
/// A pair (boxed): the error this read returns, and the one every later read of the piece returns
/// (not upstream's, which keeps only that the piece failed). A seed's or the leader's
/// evaluation fails with its own error now, and later as the cause of an `SM_ERR` defect of
/// this operation (`SM_ERR` there before); the station's solve fails as
/// `StationDidNotConverge` with the solve's error its cause, the same now and later.
fn solve_piece(
    k: &Kernel,
    d: &GnDefFace<'_>,
    s: f64,
) -> std::result::Result<[[f64; 4]; 3], Box<(SolidError, SolidError)>> {
    let def = d.def;
    let set_up = || -> Result<([f64; 4], Trunc, f64)> {
        let mut seed = [0.0_f64; 4];
        for f in 0..2 {
            let w = def
                .seed(f)
                .ok_or_else(|| {
                    SolidError::blend(
                        OP,
                        BlendFailure::Defect {
                            why: "the definition has no seed for a face: a blend by its \
                                  definition always holds both seeds",
                        },
                    )
                })?
                .evaluate_point(s)?;
            if let Some(x) = seed.get_mut(2 * f) {
                *x = w.x;
            }
            if let Some(x) = seed.get_mut(2 * f + 1) {
                *x = w.y;
            }
        }
        let l = def.leader().evaluate_point(s)?;
        let tr = Trunc::new(2, 0)?;
        Ok((seed, tr, 1.0e-9 * smax(1.0, l.length())))
    };
    let (seed, tr, tol) = set_up().map_err(|e| {
        let later = Failure::new(
            OP,
            BlendFailure::Defect {
                why: "the station at a piece's middle was not set up: a seed or the leader \
                      did not evaluate at the middle of a piece of the definition's own net",
            },
        )
        .caused_by(e.clone())
        .into_error();
        Box::new((e, later))
    })?;
    let station = law_series(d.law.as_ref(), s, tr.s(), false).and_then(|radius| {
        let opts = StationOptions {
            law: radius.as_ref(),
            rule: d.closes.as_ref().and_then(GnLaw::rule),
            ..StationOptions::default()
        };
        gn_solve_station_with(k, d.sup, def.leader(), s, seed, d.r, d.side, tr, tol, opts).0
    });
    match station {
        Ok((st, _)) => {
            let mut ax = [[0.0_f64; 4]; 3];
            for (i, row) in ax.iter_mut().enumerate() {
                for (q, x) in row.iter_mut().enumerate() {
                    *x = st.x.get(q).map_or(f64::NAN, |sq| sq.at(i, 0));
                }
            }
            Ok(ax)
        }
        Err(e) => {
            // the solve's error is the cause, and its numbers are kept where it reports them
            let (residual, step, iterations) = match e.blend_failure() {
                Some(&BlendFailure::StationDidNotConverge {
                    residual,
                    step,
                    iterations,
                    ..
                }) => (residual, step, iterations),
                _ => (None, None, None),
            };
            let failed = Failure::new(
                OP,
                BlendFailure::StationDidNotConverge {
                    s,
                    residual,
                    tolerance: tol,
                    step,
                    iterations,
                },
            )
            .caused_by(e)
            .into_error();
            Err(Box::new((failed.clone(), failed)))
        }
    }
}

/// `sm_DefinitionPartialsNaive`: the definition's partials over the box
/// `[ua, ub] x [va, vb]` of its `(u, v)`, to total order `lk`, enclosed: `P[a][b]` holds
/// `d^(a+b) S / du^a dv^b` at every point of the box (at a station inside it, where the
/// definition is only as smooth as its faces and its leader, both sides' partials). The
/// box's s is cut at the leader's knots it crosses, each part enclosed on its own
/// ([`partials_on`]), and the hull taken. No station invariant is assumed: a net with knots
/// removed, refitted or edited is enclosed on its definition all the same (#2570); `(ku,
/// kv)` names the net's piece whose middle station seeds the feet. Refused where the feet's
/// box crosses a face's knot line below [`super::certificate::FEET_BOX_CONTINUITY`] for
/// `lk >= 2` and the face's piece the net's piece holds does not prove it either
/// (`on_the_held_pieces`; for `lk <= 1` such a box is taken cell by cell,
/// [`super::certificate::gn_enclose_over`], and refused by name, `Unsupported`, only where a
/// cell is not decided, two feet are apart or the box runs past the knots), or a box lies
/// past a face's or the leader's knots.
///
/// # Errors
///
/// `SM_ERR` where an enclosure is not proved, or `lk` is past `SM_GN_MAXS`;
/// [`SolidError::Unsupported`] for a box past the leader's knots.
#[allow(clippy::too_many_arguments)]
pub fn definition_partials_naive(
    k: &Kernel,
    d: &mut GnDefFace<'_>,
    net: &Nurbs,
    ku: usize,
    kv: usize,
    ua: f64,
    ub: f64,
    va: f64,
    vb: f64,
    lk: usize,
) -> Result<Partials<Ivl>> {
    let kk = if d.swapped { kv } else { ku };
    let (s, t) = net_box_st(d, net, ua, ub, va, vb)?;
    let mut out: Option<Partials<Ivl>> = None;
    for (part, leader) in leader_parts(d, s)? {
        let (p, _, _) = partials_on(k, d, net, kk, part, leader, t, lk, lk)?;
        out = Some(match out {
            None => p,
            Some(h) => partials_hull(h, &p, lk),
        });
    }
    out.ok_or_else(|| no_part_of_the_box(OP))
}

/// The definition's partials over `s x t` (`s` on the leader's piece `leader`), to total
/// order `lk` in its `(u, v)`, enclosed, whether its feet's box crosses a knot line of
/// a face (where the definition is only as smooth as the face), and whether the feet were
/// enclosed on the faces' pieces the net's piece holds with every face whose feet cross a
/// knot line on its held piece (`on_the_held_pieces` and
/// [`super::certificate::every_crossing_face_held`]: the definition there is that of those
/// pieces continued, smooth across the line; a hulled face across a line of `C^2` or more
/// is not, so such a part is not held). Its feet's series in s
/// over `s` are enclosed by Krawczyk's operator on the faces it rolls on themselves
/// ([`super::certificate::gn_enclose_over`] piecewise: the feet's box cut at the faces' knot
/// lines, each part on its own piece, hulled) and the leader's piece, seeded from the
/// station in the middle of the net's piece `kk` along s; then the arc in `(sigma, dt)` over
/// t, as `EvaluateDefinition` makes it (the circle's centre the ball's: a constant radius),
/// in rounded interval arithmetic. `use_lk`: the order the caller's own use takes (the
/// centred form asks for `lk = use_lk + 1`); at 1 or less a feet's box across a knot line
/// below `C^2` is taken cell by cell ([`gn_enclose_over_using`]).
///
/// # Errors
///
/// `SM_ERR` where an enclosure is not proved, or `lk` is past `SM_GN_MAXS`; the cell path's
/// named refusals (`Unsupported`) and `FootPastDomainEnd` as they come.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn partials_on(
    k: &Kernel,
    d: &mut GnDefFace<'_>,
    net: &Nurbs,
    kk: usize,
    s: Ivl,
    leader: usize,
    t: Ivl,
    lk: usize,
    use_lk: usize,
) -> Result<(Partials<Ivl>, bool, bool)> {
    let most = d.max_partials_order();
    if lk > most {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionUnsupported(SectionLimit::OrderPastSeries { order: lk, most }),
        ));
    }
    // the net's piece that holds the part: the caller names the piece its own box's middle is
    // in, and a box across a knot of the net puts a part of it on the next piece
    let kk = holding_piece(d, net, kk, s);
    let piece = def_piece_at(k, d, net, kk)?;
    // the feet over s, guessed at its ends from the piece's middle
    let [x0, x1, x2] = piece.ax;
    let mut at = SpanAt {
        s,
        xa: [0.0; 4],
        xb: [0.0; 4],
        ku: [0; 2],
        kv: [0; 2],
        leader: Some(leader),
        piecewise: true,
    };

    let da = s.lo - piece.s;
    let db = s.hi - piece.s;
    for (q, (xa, xb)) in at.xa.iter_mut().zip(at.xb.iter_mut()).enumerate() {
        let (c0, c1, c2) = (
            x0.get(q).copied().unwrap_or(f64::NAN),
            x1.get(q).copied().unwrap_or(f64::NAN),
            x2.get(q).copied().unwrap_or(f64::NAN),
        );
        *xa = c0 + da * (c1 + da * c2);
        *xb = c0 + db * (c1 + db * c2);
    }
    let [n0, n1] = &d.sup_n;
    let feet_order = lk + usize::from(d.law.is_some());
    let mut on_piece: Option<[bool; 2]> = None;
    let e = match gn_enclose_over_using(
        k,
        [n0, n1],
        &d.leader,
        &at,
        d.r,
        d.side,
        d.n,
        feet_order,
        d.enclosure_law(),
        None,
        d.ends,
        use_lk,
    ) {
        Ok(Some(e)) => e,
        // a foot past its support's domain end, refused by name (#14284)
        Err(e) if is_foot_past_domain_end(&e) => return Err(e),
        // the feet across a knot line below C^2, refused by name (cell by cell, #14284)
        Err(e @ SolidError::Unsupported { .. }) => return Err(e),
        // the enclosure not proved over the feet's box (a narrower box may prove it); across a
        // face's knot line below C^2, on the face's piece the net's piece holds (T-4812)
        Ok(None) => match on_the_held_pieces(k, d, net, kk, &piece, &at, feet_order)? {
            Some((e, p)) => {
                on_piece = Some(p);
                e
            }
            None => match reseeded(k, d, net, kk, &piece, &at, feet_order, use_lk)? {
                Some((e, p)) => {
                    on_piece = p;
                    e
                }
                None => {
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::SectionNotProved(SectionProof::Enclosure),
                    ))
                }
            },
        },
        // any other failure of the enclosure, kept as the cause
        Err(e) => {
            return Err(
                Failure::new(OP, BlendFailure::SectionNotProved(SectionProof::Enclosure))
                    .caused_by(e)
                    .into_error(),
            )
        }
    };
    let crossed = feet_cross_a_knot([n0, n1], &e).iter().any(|&c| c);
    // held only where every face whose feet cross a knot line is on its held piece: a face
    // the held enclosure hulled may cross a line of C^2 or more, past which the definition is
    // only as smooth as that line (T-4812 kernel review)
    let held = on_piece.is_some_and(|p| every_crossing_face_held([n0, n1], &e, p));

    let sum = match (&d.form, &mut d.area) {
        (Some(form), _) => form_over(&e, form, d.n, t, lk)?,
        (None, Some(cells)) => equal_area_over(k, cells, &e, d.n, d.r, t, lk)?,
        (None, None) => arc_over(&e, t, lk, d.def.order() == 0, d.law.is_some())?,
    };

    // to the surface's (u, v): d/du = b_s d/ds (b_t d/dt when swapped), d/dv the other
    let mut out = Partials::default();
    let mut fa = 1.0_f64;
    for a in 0..=lk {
        if a > 0 {
            fa *= a as f64;
        }
        let mut fb = 1.0_f64;
        for b in 0..=(lk - a) {
            if b > 0 {
                fb *= b as f64;
            }
            let (i, j) = if d.swapped { (b, a) } else { (a, b) };
            let mut scale = Ivl::from(fa * fb);
            for _ in 0..i {
                scale = scale * Ivl::from(d.b[0]);
            }
            for _ in 0..j {
                scale = scale * Ivl::from(d.b[1]);
            }
            let [sx, sy, sz] = &sum.a;
            out.set(
                a,
                b,
                V3 {
                    x: sx.at(i, j) * scale,
                    y: sy.at(i, j) * scale,
                    z: sz.at(i, j) * scale,
                },
            );
        }
    }
    Ok((out, crossed, held))
}

/// [`partials_on`]'s enclosure of the part `at` tried again where neither its guesses nor the
/// held pieces prove it, with the feet at the part's ends solved there ([`solve_piece`]) as
/// the guesses instead of the piece's middle station's second-order series: over the feet's
/// box (the held flags `None`), then on the held pieces (their flags). `None` where a solve
/// fails, the guesses do not change, or neither proves it. The guesses only centre the box
/// Krawczyk's operator is tried on, so a better guess changes what is proved, never what a
/// proof means. The middle's series is good on a traced net's short pieces; a closed-form
/// net's pieces are the offset fit's long spans (#27669), where a part 1.2 to 1.7 from its
/// piece's middle is guessed 2e-4 to 1.2e-3 off while its box is about 3e-7 wide, and
/// halving the part does not shrink that miss.
#[allow(clippy::too_many_arguments)]
fn reseeded(
    k: &Kernel,
    d: &GnDefFace<'_>,
    net: &Nurbs,
    kk: usize,
    piece: &DefPiece,
    at: &SpanAt,
    lk: usize,
    use_lk: usize,
) -> Result<Option<(Enclosure, Option<[bool; 2]>)>> {
    // a stop the caller asked for (a cancel, the work budget spent) passes through, even as
    // the cause of a station that did not solve; any other failed solve is no better guess
    let (xa, xb) = match (solve_piece(k, d, at.s.lo), solve_piece(k, d, at.s.hi)) {
        (Ok([xa, _, _]), Ok([xb, _, _])) => (xa, xb),
        (Err(pair), _) | (_, Err(pair)) => {
            let (now, _) = *pair;
            return match stop_in(&now) {
                Some(stop) => Err(stop),
                None => Ok(None),
            };
        }
    };
    if xa == at.xa && xb == at.xb {
        return Ok(None);
    }
    let mut at = *at;
    at.xa = xa;
    at.xb = xb;
    let [n0, n1] = &d.sup_n;
    match gn_enclose_over_using(
        k,
        [n0, n1],
        &d.leader,
        &at,
        d.r,
        d.side,
        d.n,
        lk,
        d.enclosure_law(),
        None,
        d.ends,
        use_lk,
    ) {
        Ok(Some(e)) => Ok(Some((e, None))),
        Err(e) if is_foot_past_domain_end(&e) => Err(e),
        Err(e @ SolidError::Unsupported { .. }) => Err(e),
        Err(e) if stop_in(&e).is_some() => Err(e),
        Ok(None) | Err(_) => {
            Ok(on_the_held_pieces(k, d, net, kk, piece, &at, lk)?.map(|(e, p)| (e, Some(p))))
        }
    }
}

/// The feet of the definition's part `at` where [`partials_on`]'s enclosure is not proved
/// and its first feet's box crosses a face's knot line below
/// [`super::certificate::FEET_BOX_CONTINUITY`] (T-4812): each such face on the one
/// polynomial piece that holds the feet at the net's piece `kk`'s middle station, continued
/// over the box ([`super::certificate::gn_enclose_on_held_pieces`]). `None` for any other
/// part: no such line, or the part's middle outside the net's piece.
///
/// Why every foot over the part lies in that piece. The net is built with a station
/// wherever a foot crosses a knot line of a face it rolls on, and its knots are those
/// stations (the station invariant [`super::certificate::span_at`] relies on for a net
/// face), so between two of its knots the feet stay on one polynomial piece of each face:
/// the one they are in at the piece's middle station, which lies strictly between two
/// stations and so on no line. The part is that piece of the net, up to the box padding:
/// its middle is inside the piece's range (to the stations' placement tolerance), so it
/// reaches past a station by at most half its width, as the caller's feet's box does. Past
/// a station the face's piece continued is what the net's piece continued is (the
/// certificate's own reading of a net face past a knot of its box), and up to it the
/// piece's polynomial is the face, so every foot is a root of the continued system;
/// Krawczyk's operator proves that system's root unique in the box, so it encloses the
/// feet, and their s-series is the one-sided one the net's piece takes. A root off the
/// piece's closed span is not on the face and is refused. Without a knot line below
/// `C^2` in the box, or at order 1 or less (the cell path), nothing changes.
#[allow(clippy::too_many_arguments)]
fn on_the_held_pieces(
    k: &Kernel,
    d: &GnDefFace<'_>,
    net: &Nurbs,
    kk: usize,
    piece: &DefPiece,
    at: &SpanAt,
    lk: usize,
) -> Result<Option<(Enclosure, [bool; 2])>> {
    // A law round's net may have been refitted across a support knot. Its net
    // stations cannot certify which support piece contains the feet.
    if d.law.is_some() {
        return Ok(None);
    }
    let knots = if d.swapped { &net.v } else { &net.u };
    let (Some(&k0), Some(&k1)) = (knots.get(kk), knots.get(kk + 1)) else {
        return Ok(None);
    };
    let (e0, e1) = (d.a[0] + d.b[0] * k0, d.a[0] + d.b[0] * k1);
    let (lo, hi) = (cmin(e0, e1), cmax(e0, e1));
    let pad = 1.0e-12 * (1.0 + cmax(lo.abs(), hi.abs()));
    let m = at.s.mid();
    if !(m >= lo - pad && m <= hi + pad) {
        return Ok(None);
    }
    let [x0, _, _] = piece.ax;
    let [u0, v0, u1, v1] = x0;
    let [n0, n1] = &d.sup_n;
    gn_enclose_on_held_pieces(
        k,
        [n0, n1],
        &d.leader,
        at,
        d.r,
        d.side,
        d.n,
        lk,
        d.closes.as_ref(),
        d.ends,
        [[u0, v0], [u1, v1]],
    )
}

/// `sm_DefinitionPartialsOverBox`: [`definition_partials_naive`] in the centred form where
/// the box has room and one order more is held: the partials at the middle plus the next
/// order's over the box times the box's half widths (the mean value theorem), within the
/// direct enclosure, whose interval arithmetic widens with the box much more than the
/// centred form's does. The box's s is cut at the leader's knots it crosses and each part
/// taken on its own, then the hull (#2570); a part whose feet cross a knot line of a face,
/// where the definition is not smooth to the order the mean value theorem takes, is the
/// direct enclosure alone.
///
/// # Errors
///
/// `SM_ERR` where an enclosure is not proved, or the two enclosures do not meet.
#[allow(clippy::too_many_arguments)]
pub fn definition_partials_over_box(
    k: &Kernel,
    d: &mut GnDefFace<'_>,
    net: &Nurbs,
    ku: usize,
    kv: usize,
    ua: f64,
    ub: f64,
    va: f64,
    vb: f64,
    lk: usize,
) -> Result<Partials<Ivl>> {
    Ok(definition_partials_over_box_centred(k, d, net, ku, kv, ua, ub, va, vb, lk)?.0)
}

/// [`definition_partials_over_box`], also returning the underlying smooth midpoint and
/// next-order box partials ([`CentredPartials`]) when the box lies on a single leader
/// piece without crossing any support knot line.
#[allow(clippy::too_many_arguments)]
pub fn definition_partials_over_box_centred(
    k: &Kernel,
    d: &mut GnDefFace<'_>,
    net: &Nurbs,
    ku: usize,
    kv: usize,
    ua: f64,
    ub: f64,
    va: f64,
    vb: f64,
    lk: usize,
) -> Result<(Partials<Ivl>, Option<CentredPartials>)> {
    crate::profile::profile_scope!(k, "blend::certificate::definition_partials_over_box");
    if !(lk < d.max_partials_order() && (ub > ua || vb > va)) {
        return Ok((
            definition_partials_naive(k, d, net, ku, kv, ua, ub, va, vb, lk)?,
            None,
        ));
    }
    let kk = if d.swapped { kv } else { ku };
    let (s, t) = net_box_st(d, net, ua, ub, va, vb)?;
    let [ua, ub, va, vb] = if d.ends_cut {
        onto_net(net, [ua, ub, va, vb])
    } else {
        [ua, ub, va, vb]
    };
    let parts = leader_parts(d, s)?;
    let single_mid = (parts.len() == 1).then_some((0.5 * (ua + ub), 0.5 * (va + vb)));
    let mut out: Option<Partials<Ivl>> = None;
    let mut centred: Option<CentredPartials> = None;
    for (part, leader) in parts {
        let (p, c) = centred_on_with(k, d, net, kk, part, leader, t, lk, single_mid)?;
        if single_mid.is_some() {
            centred = c;
        }
        out = Some(match out {
            None => p,
            Some(h) => partials_hull(h, &p, lk),
        });
    }
    Ok((out.ok_or_else(|| no_part_of_the_box(OP))?, centred))
}

/// [`definition_partials_over_box`] on one part `s x t` (`s` on the leader's piece
/// `leader`).
#[allow(clippy::too_many_arguments)]
fn centred_on_with(
    k: &Kernel,
    d: &mut GnDefFace<'_>,
    net: &Nurbs,
    kk: usize,
    s: Ivl,
    leader: usize,
    t: Ivl,
    lk: usize,
    exact_uv_mid: Option<(f64, f64)>,
) -> Result<(Partials<Ivl>, Option<CentredPartials>)> {
    let (wide, crossed, _) = partials_on(k, d, net, kk, s, leader, t, lk + 1, lk)?;
    if crossed {
        return Ok((wide, None));
    }
    let (s_mid, t_mid, du, dv, kept_uv) = if let Some((u_mid, v_mid)) = exact_uv_mid {
        let (pm, qm) = if d.swapped {
            (Ivl::from(v_mid), Ivl::from(u_mid))
        } else {
            (Ivl::from(u_mid), Ivl::from(v_mid))
        };
        let sm = Ivl::from(d.a[0]) + Ivl::from(d.b[0]) * pm;
        let tm = Ivl::from(d.a[1]) + Ivl::from(d.b[1]) * qm;
        // Exact offsets in (u, v) from (u_mid, v_mid); use box_st's s, t mapped back if
        // needed, or directly when d.b is non-zero.
        let dp = (s - sm) / Ivl::from(d.b[0]);
        let dq = (t - tm) / Ivl::from(d.b[1]);
        let (du, dv) = if d.swapped { (dq, dp) } else { (dp, dq) };
        (sm, tm, du, dv, Some((u_mid, v_mid)))
    } else {
        let (sm, tm) = (s.mid(), t.mid());
        let dp = (s - Ivl::from(sm)) / Ivl::from(d.b[0]);
        let dq = (t - Ivl::from(tm)) / Ivl::from(d.b[1]);
        let (du, dv) = if d.swapped { (dq, dp) } else { (dp, dq) };
        (Ivl::from(sm), Ivl::from(tm), du, dv, None)
    };
    let (mid, _, _) = partials_on(k, d, net, kk, s_mid, leader, t_mid, lk, lk)?;
    let mut out = Partials::default();
    for a in 0..=lk {
        for b in 0..=(lk - a) {
            let (cm, cu, cv, cw) = (
                mid.at(a, b),
                wide.at(a + 1, b),
                wide.at(a, b + 1),
                wide.at(a, b),
            );
            let comps = [
                (cm.x, cu.x, cv.x, cw.x),
                (cm.y, cu.y, cv.y, cw.y),
                (cm.z, cu.z, cv.z, cw.z),
            ];
            let mut got = [Ivl::from(0.0); 3];
            for (g, (m, u, v, w)) in got.iter_mut().zip(comps) {
                let c = m + u * du + v * dv;
                let x = Ivl::new(cmax(c.lo, w.lo), cmin(c.hi, w.hi));
                let meet = x.lo <= x.hi;
                if !meet {
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::Defect {
                            why: "the centred form's and the wide enclosure of one partial are \
                                  disjoint: both enclose the definition's partial over the \
                                  part, so one of them is not an enclosure",
                        },
                    ));
                }
                *g = x;
            }
            let [x, y, z] = got;
            out.set(a, b, V3 { x, y, z });
        }
    }
    let extra = kept_uv.map(|(u_mid, v_mid)| CentredPartials {
        mid,
        wide,
        u_mid,
        v_mid,
    });
    Ok((out, extra))
}

pub(crate) mod rows {
    pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::rows::*;
    pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::rows::*;
}
