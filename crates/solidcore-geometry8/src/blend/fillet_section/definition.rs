// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A blend's definition evaluated exactly (opt-in, not upstream): one station solve at s
//! (the feet by Newton from the definition's seeds, then their series in s and in tau),
//! then the section exact in t, all as truncated Taylor series in `(sigma, dt)`, so the
//! partials are exact to rounding. The stations solved last are kept in the kernel's
//! station memo, so a row of points at one s (a grid's row, quadrature, an isocurve)
//! solves once.
//!
//! Not in the pinned upstream: the SolidCraft fork's `source/SMLib/src/SmFilletSection.cpp`
//! (`SmProceduralBlend::EvaluateDefinition` and its helpers, tangency-labs/smlib@014f66f,
//! c6d9b9a and 0136260, smlib#79 step 7, merged at 5e8c9c1).
//!
//! | Rust                                  | Fork (`SmFilletSection.cpp`)                     |
//! |---------------------------------------|--------------------------------------------------|
//! | [`T2Of`], [`T2`] and their operators  | `sm_T2Of`, `sm_T2`, `operator+ - *`, `sm_T2Scale` (c5b6bb7: over `double` or `sm_Ivl`) |
//! | [`T2Scalar`]                          | `sm_PositiveFinite`, `sm_PowOf` (c5b6bb7)        |
//! | [`t2_pow`]                            | `sm_T2Pow`                                       |
//! | [`TvOf`], [`Tv`] and their operators, [`tv_dot`], [`tv_of`] | `sm_TVT`, `sm_TV`, `sm_TVZeroOf`, `operator+ - *`, `sm_TVScale`, `sm_TVDot`, `sm_TVOf` |
//! | [`bern_taylor`]                       | `sm_BernTaylor`                                  |
//! | [`StationMemo`], [`STATION_MEMO`]     | `sm_StationMemo`, `t_asMemo`, `t_lMemoNext`, `SM_STATION_MEMO` |
//! | [`evaluate_definition`]               | `SmProceduralBlend::EvaluateDefinition` (its `bBefore`, c5b6bb7) |
//!
//! Deviations:
//! - **The memo.** The fork's `thread_local` 4-slot memo (64 slots here, [`STATION_MEMO`])
//!   is a field of [`crate::kernel::Kernel`] (`blend_station_memo`), a `RefCell`: the definition is
//!   evaluated through `&Kernel`, as every surface is. It is borrowed only to look a
//!   station up and to store one, never across a solve, so a nested support's own
//!   evaluations use it meanwhile, as in the fork. A hit returns what a fresh solve from
//!   the same seeds gives (the key is the definition's identity, s and the truncation).
//!   The identity is the definition's own allocation, not a kernel's count, so a kernel
//!   evaluating a definition another kernel made never takes a station of its own
//!   definitions for it (#2388).
//! - **The memo's thumbweight.** The fork keeps a pointer to the slot it hit or filled
//!   and writes the equal area thumbweight's series there; here the slot's index. Nothing
//!   evaluates a surface between the two, so it is the same slot. The slot keeps the
//!   section's form at that series, which the fork builds again at every point of the row
//!   (a pure function of the order and the series: the same form), and the area integral's
//!   series at the root is summed once per root ([`super::section::gn_area_series`]).
//! - **Out-params.** `sm_T2Pow` and `EvaluateDefinition` return theirs; the partials are
//!   `d[i][j]`, not one flat array.
//! - **Bounds.** `T2` reads 0 past its orders (the fork's operands always share them).
pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition::*;

use crate::math::det;
use core::cmp::Ordering;

use super::form::{gn_form, gn_form_t, Bern, GnSectionFormT};
use super::interval::Ivl;
use super::section::gn_equal_area_w;
use super::series::{Ser, Trunc, VSer, MAX_E, MAX_K, MAX_S};
use super::shared_profile::StationRule;
use super::station::{
    feet_on_knots, foot_pieces, gn_solve_station_with, may_kink, FootPiece, GnStation,
    StationOptions,
};
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, Ring, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionDegeneracy};
use crate::error::{Result, SolidError};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::surface::procedural_blend::{
    count_evaluation, count_solve, BlendDefinition, DefinitionIdentity, ProceduralBlend,
};
use crate::surface::surface::Surface;
use std::sync::Arc;

/// `SmProceduralBlend::EvaluateDefinition`: the blend's definition at `(s, t)` and its
/// partials to `ls` in s and `lt` in t: `d[i][j] = d^(i+j) S / ds^i dt^j`.
///
/// Where s is one of its stations (a support's knot line under a foot, a knot of the
/// leader or the law) the definition is only as smooth as they are there: its partials on
/// the side after s, or with `before` on the side before it (c5b6bb7). A foot on a knot
/// line takes its support's partials on the piece it moves into along s (comes from, with
/// `before`), the way the seed moves; the station is solved again with those sides where
/// that is not the piece a solve without sides takes.
///
/// One station solve: the feet by Newton from the seeds, then their series in s (and in
/// tau for the G^n jets) order by order, as the G^n section's stations are built. The
/// section is then exact in t: n = 0 (a chamfer, #2486), the chord `(1 - t) rho_1 + t
/// rho_2` between the feet; n >= 2, `sum_ik c_ik(s) phi_ik(t)`, `phi_ik` the
/// section's rational functions over its common weight (the equal area thumbweight
/// resolved as a series in s at this station, c6d9b9a); n = 1, the rational quadratic arc
/// from the first rail to the second on the circle the balls' envelope touches the ball
/// along: about `m + ((rho - m) . m' / m' . m') m'`, in the plane square to the spine's
/// tangent `m'`, weights 1, `cos(theta / 2)`, 1.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for partials past what the series hold; `SM_ERR` where the
/// radius law is not positive, the station does not solve, or the section degenerates;
/// those of the seeds', the law's and the leader's evaluations.
#[allow(clippy::too_many_lines)]
pub fn evaluate_definition(
    k: &Kernel,
    pb: &ProceduralBlend,
    s: f64,
    t: f64,
    ls: usize,
    lt: usize,
    before: bool,
) -> Result<Vec<Vec<Vec3>>> {
    let def = pb.definition();
    count_evaluation(k);
    let n = def.order as usize;
    // the station: the jets to order n in tau (G^n), or the rails and the centre one
    // order more in s (the circle's m')
    // (n = 0, the chord: the rails to order s, #2486)
    let (ts, te) = match n {
        0 => (ls, 0),
        1 => (ls + 1, 0),
        _ => (ls, n),
    };
    if ls > 64 || lt > 64 || ts > MAX_S || te > MAX_E || ts + te + 1 > MAX_K {
        return Err(SolidError::invalid_input(
            OP,
            "partials of this order are past what its definition's series hold",
        ));
    }
    let tr = Trunc::new(ts, te)?;
    let mut seed = [0.0_f64; 4];
    for (f, sd) in def.seeds.iter().enumerate() {
        let w = sd.evaluate_point(s)?;
        if let Some(x) = seed.get_mut(2 * f) {
            *x = w.x;
        }
        if let Some(x) = seed.get_mut(2 * f + 1) {
            *x = w.y;
        }
    }
    let mut r = def.offsets;
    let rule = def
        .chamfer
        .and_then(crate::surface::procedural_blend::chamfer::ChamferDefinition::station_setbacks)
        .map(StationRule::EqualSetback)
        .or_else(|| def.shared.map(StationRule::SharedProfile));
    let mut law_ser = Ser::constant(0.0_f64);
    let mut law: Option<&Ser<f64>> = None;
    if let Some(curve) = &def.law {
        let d = curve.evaluate(s, ts, !before, false)?;
        let mut fact = 1.0_f64;
        for i in 0..=ts {
            if i > 0 {
                fact *= i as f64;
            }
            let di = d.get(i).ok_or_else(|| {
                SolidError::blend(
                    OP,
                    BlendFailure::Defect {
                        why: "the radius law's evaluation returned fewer derivatives than \
                              asked: a B-spline curve's evaluation returns every order up to \
                              the one asked",
                    },
                )
            })?;
            law_ser.set(i, 0, di.x / fact);
        }
        // the law's value: its series' constant term, the value divided by 0! = 1 (exact)
        let d0 = law_ser.at(0, 0);
        if d0.partial_cmp(&0.0) != Some(Ordering::Greater) {
            // "its radius law is not positive here"
            return Err(SolidError::blend(
                OP,
                BlendFailure::RadiusLawNotPositive { s, radius: d0 },
            ));
        }
        r = [d0, d0];
        law = Some(&law_ser);
    }

    // the memo: a station solved at this s, to this truncation, for this definition
    let identity = &def.identity;
    let mut slot: Option<usize> = None;
    let mut at: Option<Arc<GnStation>> = None;
    let mut memo_form: Option<Arc<GnSectionFormT<Tay<f64>>>> = None;
    {
        let memo = k.blend_station_memo.borrow();
        for (m, e) in memo.slots.iter().enumerate() {
            let same = e
                .identity
                .as_ref()
                .is_some_and(|i| Arc::ptr_eq(i, identity));
            if same && e.s == s && e.ts == ts && e.te == te && (!e.sided || e.before == before) {
                at.clone_from(&e.station);
                memo_form.clone_from(&e.form);
                slot = Some(m);
                break;
            }
        }
    }
    let at = if let Some(st) = at {
        st
    } else {
        let l = def.leader.evaluate_point(s)?;
        let [s0, s1] = &def.supports;
        let faces = [s0.as_ref(), s1.as_ref()];
        // (a nested support's own evaluations use the memo meanwhile: the station is
        // kept only once solved)
        let tol = 1.0e-9 * smax(1.0, l.length());
        // (its jets of order n and up the face curves' normal parts for n >= 2, 3bc54a4)
        let top = if def.order >= 2 {
            def.order as usize
        } else {
            0
        };
        // a foot on a knot line of its support: the support's partials there on the
        // piece the foot moves into along s (comes from, `before`), as the stations'
        // series were taken; the way it moves is the seed's (the stations' feet and
        // their s-derivatives, interpolated)
        let mut dir = [0.0_f64; 4];
        for (f, sd) in def.seeds.iter().enumerate() {
            let w = sd.evaluate(s, 1, !before, false)?;
            let w1 = w.get(1).copied().ok_or_else(|| {
                SolidError::blend(
                    OP,
                    BlendFailure::Defect {
                        why: "the seed's evaluation to first order returned no derivative: \
                                  a B-spline curve's evaluation returns every order up to the \
                                  one asked",
                    },
                )
            })?;
            if let Some(x) = dir.get_mut(2 * f) {
                *x = w1.x;
            }
            if let Some(x) = dir.get_mut(2 * f + 1) {
                *x = w1.y;
            }
        }
        // a seed that stands on such a line (at one of the definition's stations, placed
        // where a foot crosses the line) names its pieces before the solve: a support is
        // only as smooth across the line as its knot allows, and where its normal differs
        // on the two sides a solve that takes the piece each iterate's value is in has
        // no fixed point on the line (each piece's foot lies on the other's side)
        let (mut seeded, _) = feet_on_knots(k, faces, seed, dir, before, tr.s() + tr.e() + 1)?;
        // the same at a C0 line the seed is off: the foot keeps its span's piece (Build's),
        // named on that line (the pin) while the solve starts from the seed
        let (pieces, kink_station) = span_pieces(k, def, faces, s, before)?;
        let mut pin = seed;
        let mut kept = [false; 4];
        for (q, piece) in pieces.iter().enumerate() {
            let (Some(pc), Some(&x), Some(p), Some(side), Some(keep)) = (
                piece,
                seed.get(q),
                pin.get_mut(q),
                seeded.get_mut(q),
                kept.get_mut(q),
            ) else {
                continue;
            };
            if *side != 0 {
                continue;
            }
            let end = match (pc.lo_kink, pc.hi_kink) {
                (true, true) if x - pc.lo <= pc.hi - x => Some((pc.lo, 1)),
                (_, true) => Some((pc.hi, -1)),
                (true, false) => Some((pc.lo, 1)),
                (false, false) => None,
            };
            if let Some((line, into)) = end {
                (*p, *side, *keep) = (line, into, true);
            }
        }
        let pinned = seeded.iter().any(|&q| q != 0);
        let opts = StationOptions {
            law,
            rule,
            top,
            sides: pinned.then_some(seeded),
            pin: Some(pin),
            before,
        };
        let (solved, steps) =
            gn_solve_station_with(k, faces, &def.leader, s, seed, r, def.sides, tr, tol, opts);
        count_solve(k, steps);
        let mut st = solved?.0;
        let on = st.x.map(|x| x.at(0, 0));
        let (mut sides, other) = feet_on_knots(k, faces, on, dir, before, tr.s() + tr.e() + 1)?;
        // the side matters only at one of the definition's stations: a foot on a knot
        // line, s a station where a foot's pieces on its two sides differ, or s a knot of
        // the leader or the law; elsewhere the station is the same from either side
        let mut sided = kink_station || sides.iter().any(|&q| q != 0);
        // (a foot kept on its span's piece keeps it)
        let mut again = on;
        for (q, &keep) in kept.iter().enumerate() {
            if let (true, Some(x), Some(side), Some(&line), Some(&was)) = (
                keep,
                again.get_mut(q),
                sides.get_mut(q),
                pin.get(q),
                seeded.get(q),
            ) {
                (*x, *side) = (line, was);
            }
        }
        // (solved again where the feet's pieces are not the ones the solve took: the
        // spans of their values without sides, the seed's with them)
        if if pinned { sides != seeded } else { other } {
            let opts = StationOptions {
                law,
                rule,
                top,
                sides: Some(sides),
                pin: Some(again),
                before,
            };
            let (solved, steps) =
                gn_solve_station_with(k, faces, &def.leader, s, on, r, def.sides, tr, tol, opts);
            count_solve(k, steps);
            st = solved?.0;
        }
        // (the leader's derivatives to order s + 1 enter, its unit tangent's; the law's
        // to order s; a curve is C^(p - multiplicity) at a knot, its derivatives to
        // that order the same either side)
        let along = [
            (Some(&def.leader), ts + 1, false),
            (def.law.as_ref(), ts, true),
        ];
        for (curve, used, is_law) in along {
            if sided {
                break;
            }
            let Some(curve) = curve else {
                continue;
            };
            // (the same at every station: kept with the definition's identity)
            let (knots, mult, deg) = identity.knots(curve, is_law)?;
            let deg = *deg;
            let mut m = 1;
            while m + 1 < knots.len() && m < mult.len() {
                let (Some(&km), Some(&mm)) = (knots.get(m), mult.get(m)) else {
                    break;
                };
                let on_knot = (s - km).abs() <= 1.0e-9 * (1.0 + km.abs());
                // used > p - multiplicity, in signed arithmetic
                if on_knot && used + mm > deg {
                    sided = true;
                }
                m += 1;
            }
        }
        let st = Arc::new(st);
        let mut memo = k.blend_station_memo.borrow_mut();
        let m = memo.next;
        memo.next = (memo.next + 1) % STATION_MEMO;
        let entry = MemoSlot {
            identity: Some(Arc::clone(identity)),
            s,
            ts,
            te,
            before,
            sided,
            station: Some(Arc::clone(&st)),
            form: None,
        };
        if let Some(e) = memo.slots.get_mut(m) {
            *e = entry;
        } else {
            memo.slots.push(entry);
        }
        slot = Some(m);
        st
    };

    let mut sum = Tv::zero(ls, lt);
    if n >= 2 && def.thumbweight == super::section::GN_THUMBWEIGHT_EQUAL_AREA {
        // the equal area thumbweight of this station's own wedge, as a series in s (the
        // builder's rule, sm_GnStationThumbweight, to every order asked): w(s) solves
        // I(w) = target(u(s)), u half the angle between the ball's radii to its contacts
        if ls > TAY {
            return Err(SolidError::invalid_input(
                OP,
                "partials of this order are past what its thumbweight's series holds",
            ));
        }
        // (kept with the station: the root is the costly part, and a row of points
        // shares it)
        let [r0, r1] = def.offsets;
        let form = if let Some(form) = memo_form {
            form
        } else {
            let u = gn_half_angle(&gn_wedge_cos::<f64>(&at.f, &at.v, r0 * r1, ls));
            let w0 = gn_equal_area_w(k, n, u.at(0))?;
            let d = super::section::gn_area_series(k, n, w0);
            if d.at(1).partial_cmp(&0.0) != Some(Ordering::Less) {
                // "the section's area does not fall with its thumbweight"
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::SectionDegenerate(SectionDegeneracy::AreaDoesNotFall),
                ));
            }
            let ws = gn_invert(&gn_target(&u), &d, w0);
            let form = Arc::new(gn_form_t::<Tay<f64>>(n, ws));
            if let Some(m) = slot {
                let mut memo = k.blend_station_memo.borrow_mut();
                if let Some(e) = memo.slots.get_mut(m) {
                    e.form = Some(Arc::clone(&form));
                }
            }
            form
        };
        // a row of the form in (sigma, dt): sum_j g_j(sigma) B_j(t0 + dt)
        let deg = form.w.len();
        let basis: Vec<Vec<f64>> = (0..deg)
            .map(|j| {
                let mut unit = vec![0.0; deg];
                if let Some(x) = unit.get_mut(j) {
                    *x = 1.0;
                }
                bern_taylor(&unit, t, lt)
            })
            .collect();
        let row = |g: &[Tay<f64>]| -> T2 {
            let mut sr = T2::new(ls, lt, 0.0);
            for (gj, bj) in g.iter().zip(&basis) {
                for i in 0..=ls {
                    for (q, &bq) in bj.iter().enumerate().take(lt + 1) {
                        sr.set(i, q, sr.at(i, q) + gj.at(i) * bq);
                    }
                }
            }
            sr
        };
        let inv_w = t2_pow(&row(&form.w), -1.0)?;
        for (ff, gf) in at.f.iter().zip(&form.g) {
            for (kk, gk) in gf.iter().enumerate().take(n + 1) {
                sum = sum.add(&tv_of(ff, kk, ls, lt).times(&row(gk).mul(&inv_w)));
            }
        }
    } else if n >= 2 {
        let form = gn_form(n, def.thumbweight);
        let mut w = T2::new(0, lt, 0.0);
        for (j, &x) in bern_taylor(&form.w, t, lt).iter().enumerate() {
            w.set(0, j, x);
        }
        let inv_w = t2_pow(&w, -1.0)?;
        for (ff, gf) in at.f.iter().zip(&form.g) {
            for (kk, gk) in gf.iter().enumerate().take(n + 1) {
                let mut sn = T2::new(0, lt, 0.0);
                for (j, &x) in bern_taylor(gk, t, lt).iter().enumerate() {
                    sn.set(0, j, x);
                }
                let phi1 = sn.mul(&inv_w);
                let mut phi = T2::new(ls, lt, 0.0);
                for j in 0..=lt {
                    phi.set(0, j, phi1.at(0, j));
                }
                sum = sum.add(&tv_of(ff, kk, ls, lt).times(&phi));
            }
        }
    } else if n == 0 {
        // the chord (#2486): (1 - t) rho_1 + t rho_2, exact in t
        let [f0, f1] = &at.f;
        let rho1 = tv_of(f0, 0, ls, lt);
        let rho2 = tv_of(f1, 0, ls, lt);
        let mut a = T2::new(ls, lt, 1.0 - t);
        let mut b = T2::new(ls, lt, t);
        if lt >= 1 {
            a.set(0, 1, -1.0);
            b.set(0, 1, 1.0);
        }
        sum = rho1.times(&a).add(&rho2.times(&b));
    } else {
        // the centre to one order more, for its tangent m'
        let m1 = tv_of(&at.v, 0, ls + 1, lt);
        let mut sd = Tv::zero(ls, lt);
        let mut sm = Tv::zero(ls, lt);
        for ((dc, mc), m1c) in sd.a.iter_mut().zip(sm.a.iter_mut()).zip(&m1.a) {
            for i in 0..=ls {
                dc.set(i, 0, (i + 1) as f64 * m1c.at(i + 1, 0));
                mc.set(i, 0, m1c.at(i, 0));
            }
        }
        let [f0, f1] = &at.f;
        let rho1 = tv_of(f0, 0, ls, lt);
        let rho2 = tv_of(f1, 0, ls, lt);
        let inv_dd = t2_pow(&tv_dot(&sd, &sd), -1.0)?;
        // the touch circle's centre: the ball's moved along m' by
        // (rho - m) . m' / m' . m' (zero where r is constant)
        let mc = sm.add(&sd.times(&tv_dot(&rho1.sub(&sm), &sd).mul(&inv_dd)));
        let b1 = rho1.sub(&mc);
        let b2 = rho2.sub(&mc);
        let i1 = t2_pow(&tv_dot(&b1, &b1), -0.5)?;
        let i2 = t2_pow(&tv_dot(&b2, &b2), -0.5)?;
        // cos^2(theta / 2)
        let half = tv_dot(&b1, &b2)
            .mul(&i1)
            .mul(&i2)
            .add(&T2::new(ls, lt, 1.0))
            .scale(0.5);
        let w = t2_pow(&half, 0.5)?;
        let inv_w2 = t2_pow(&half, -1.0)?;
        // the middle control point, where the tangents at the rails meet
        let p1 = mc.add(&rho1.add(&rho2).scale(0.5).sub(&mc).times(&inv_w2));
        let t0 = t;
        let table = [
            [(1.0 - t0) * (1.0 - t0), -2.0 * (1.0 - t0), 1.0],
            [2.0 * t0 * (1.0 - t0), 2.0 - 4.0 * t0, -2.0],
            [t0 * t0, 2.0 * t0, 1.0],
        ];
        let mut bs = [
            T2::new(ls, lt, 0.0),
            T2::new(ls, lt, 0.0),
            T2::new(ls, lt, 0.0),
        ];
        for (b, row) in bs.iter_mut().zip(&table) {
            for (j, &x) in row.iter().enumerate().take(lt + 1) {
                b.set(0, j, x);
            }
        }
        let [b0, bm, b2s] = &bs;
        let wb1 = w.mul(bm);
        let inv_den = t2_pow(&b0.add(&wb1).add(b2s), -1.0)?;
        sum = rho1
            .times(b0)
            .add(&p1.times(&wb1))
            .add(&rho2.times(b2s))
            .times(&inv_den);
    }
    let mut out = vec![vec![Vec3::ZERO; lt + 1]; ls + 1];
    let mut fi = 1.0_f64;
    for (i, row) in out.iter_mut().enumerate() {
        if i > 0 {
            fi *= i as f64;
        }
        let mut fj = 1.0_f64;
        for (j, slot) in row.iter_mut().enumerate() {
            if j > 0 {
                fj *= j as f64;
            }
            let [x, y, z] = &sum.a;
            *slot = Vec3::new(x.at(i, j), y.at(i, j), z.at(i, j)) * (fi * fj);
        }
    }
    Ok(out)
}

/// The pieces [`foot_pieces`] the feet take over the seed span holding `s`, by the seeds at
/// its middle (the span `before` names where s is one of the seeds' inner knots, the
/// definition's stations, within the margin a station is placed by); and whether s is such a
/// station whose two spans hold a foot on pieces a kink parts, so that the definition's two
/// sides differ there.
fn span_pieces(
    k: &Kernel,
    def: &BlendDefinition,
    faces: [&Surface; 2],
    s: f64,
    before: bool,
) -> Result<([Option<FootPiece>; 4], bool)> {
    let none = ([None; 4], false);
    if !faces.into_iter().any(may_kink) {
        return Ok(none);
    }
    let Some(seed) = def.seeds.first() else {
        return Ok(none);
    };
    let (knots, _, _) = def.identity.seed_knots(seed)?;
    let on = |kn: f64| (s - kn).abs() <= 1.0e-9 * (1.0 + kn.abs());
    let station = knots
        .iter()
        .enumerate()
        .skip(1)
        .take(knots.len().saturating_sub(2))
        .find(|&(_, &kn)| on(kn))
        .map(|(i, _)| i);
    let mid = |i: usize| -> Result<Option<[f64; 4]>> {
        let (Some(&a), Some(&b)) = (knots.get(i), knots.get(i + 1)) else {
            return Ok(None);
        };
        let m = 0.5 * (a + b);
        let mut x = [0.0_f64; 4];
        for (f, sd) in def.seeds.iter().enumerate() {
            let w = sd.evaluate_point(m)?;
            if let Some(u) = x.get_mut(2 * f) {
                *u = w.x;
            }
            if let Some(v) = x.get_mut(2 * f + 1) {
                *v = w.y;
            }
        }
        Ok(Some(x))
    };
    let span = match station {
        Some(i) if before => i.checked_sub(1),
        Some(i) => Some(i),
        None => knots
            .windows(2)
            .position(|w| matches!(w, [a, b] if s >= *a && s <= *b)),
    };
    let Some(span) = span else {
        return Ok(none);
    };
    let Some(x) = mid(span)? else {
        return Ok(none);
    };
    let pieces = foot_pieces(k, faces, x)?;
    let Some(i) = station else {
        return Ok((pieces, false));
    };
    // the span on the station's other side
    let other = if before { Some(i) } else { i.checked_sub(1) };
    let Some(y) = other.map(mid).transpose()?.flatten() else {
        return Ok((pieces, false));
    };
    let others = foot_pieces(k, faces, y)?;
    // (adjacent pieces: a crossing station parts the seeds' spans at every line a foot crosses)
    let parted = pieces.iter().zip(&others).any(|(a, b)| match (a, b) {
        (Some(a), Some(b)) => (a.hi == b.lo && a.hi_kink) || (b.hi == a.lo && a.lo_kink),
        _ => false,
    });
    Ok((pieces, parted))
}
