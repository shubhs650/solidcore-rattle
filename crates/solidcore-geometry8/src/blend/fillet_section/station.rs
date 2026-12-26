// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::station` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_section::station::*;
use crate::methods::*;

use std::borrow::Cow;
use std::sync::Arc;

use super::interval::Ivl;
use super::series::{inv_sqrt_scalar, GnScalar, InvSqrtSeries, Ser, Trunc, VSer, MAX_K, MAX_S, V3};
use super::shared_profile::StationRule;
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{NurbCell, SurfParamType};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_flat, knot, span, Mat};
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_into, MAX_STACK_DEG};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOW;
use crate::nurbs::nurbs_crv::MAX_DERIV;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::{Surface, SurfaceKind};

/// The `SmBSplineSurface` a surface is (an analytic surface is one: a plane, a cone or
/// cylinder, a sphere, a torus, a surface of revolution or of extrusion), with its NURB;
/// `None` for any other kind (`IsKindOf(SmBSplineSurface_TYPE)` false).
///
/// # Errors
///
/// Those of making the NURB.
pub fn as_b_spline<'a>(k: &Kernel, s: &'a Surface) -> Result<Option<Cow<'a, BSplineSurface>>> {
    Ok(match s.kind_with_nurb(k)? {
        SurfaceKind::BSpline(b) => Some(Cow::Borrowed(b)),
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net();
            Some(Cow::Borrowed(b))
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net();
            Some(Cow::Borrowed(b))
        }
        SurfaceKind::Plane(p) => Some(p.base_with_nurb()?),
        SurfaceKind::Cone(c) => Some(Cow::Borrowed(c.rev().base())),
        SurfaceKind::SurfOfRevolution(r) => Some(Cow::Borrowed(r.base())),
        SurfaceKind::Sphere(sp) => Some(Cow::Borrowed(sp.base().base())),
        SurfaceKind::Torus(t) => Some(Cow::Borrowed(t.base().base())),
        SurfaceKind::SurfOfExtrusion(e) => Some(e.base_with_nurb(k)?),
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => None,
    })
}

/// `sm_SurfacePartials`: the partials of a face's surface at `uv` up to total order `lk`:
/// a NURBS (every analytic surface is one, evaluated in its net's parameters) by its net,
/// continued past its knots; any other surface, and a blend by its definition (whose net
/// is only its approximation, 014f66f), by its own evaluator, a definition as S whatever
/// [`NetScope`] the caller is in (#2510).
///
/// # Errors
///
/// `SM_ERR` for `lk > MAX_K`; those of [`Nurbs::of`] and the surface's evaluator.
pub fn surface_partials(k: &Kernel, s: &Surface, uv: Point2, lk: usize) -> Result<Partials<f64>> {
    surface_partials_sided(k, s, uv, lk, [0, 0])
}

/// [`surface_partials`] with its `lSideU`, `lSideV` (3bc54a4): at a NURBS face's knot
/// line, -1 the piece before it, +1 the piece after it ([`sided_span`]).
///
/// # Errors
///
/// As [`surface_partials`].
pub fn surface_partials_sided(
    k: &Kernel,
    s: &Surface,
    uv: Point2,
    lk: usize,
    sides: [i32; 2],
) -> Result<Partials<f64>> {
    surface_partials_pinned(k, s, uv, uv, lk, sides)
}

/// [`surface_partials_sided`] with the pieces a side names chosen at `pin`, not at `uv`
/// (not the fork's): a sided station solve keeps, for every iterate, the pieces its sides
/// name at its seed, which its callers place on the knot line. Chosen at each iterate,
/// an iterate as far from the line as the margin of [`sided_span`] took the other piece,
/// and Newton cycled between the two (feet 2e-9 off the old boundary of a face's
/// extension, which is only G1 there: the station failed). A coordinate without a side
/// takes the span of `uv`, as [`surface_partials_sided`].
///
/// # Errors
///
/// As [`surface_partials`].
pub fn surface_partials_pinned(
    k: &Kernel,
    s: &Surface,
    uv: Point2,
    pin: Point2,
    lk: usize,
    sides: [i32; 2],
) -> Result<Partials<f64>> {
    if lk > MAX_K {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionUnsupported(SectionLimit::OrderPastSeries {
                order: lk,
                most: MAX_K,
            }),
        ));
    }
    let definition = matches!(s.kind(), SurfaceKind::ProceduralBlend(_));
    let bs = if definition { None } else { as_b_spline(k, s)? };
    if let Some(bs) = bs {
        let n = NurbsMemo::of(k, &bs)?;
        let at = |x: f64, p: f64, side: i32| if side == 0 { x } else { p };
        let ku = sided_span(&n.u, n.p, n.nu, at(uv.x, pin.x, sides[0]), sides[0]);
        let kv = sided_span(&n.v, n.q, n.nv, at(uv.y, pin.y, sides[1]), sides[1]);
        return Ok(nurbs_partials(&n, ku, kv, uv.x, uv.y, lk));
    }
    // Evaluate(crUV, lK, lK, lSideU >= 0, lSideV >= 0, TRUE, sD, FALSE): a side, the upper
    // interval of a parameter (FromLeft TRUE) or the lower one (c5b6bb7)
    let side_of = |q: i32| if q < 0 { Side::Right } else { Side::Left };
    let flags = EvaluateFlags {
        u_side: side_of(sides[0]),
        v_side: side_of(sides[1]),
        only_upper_half: true,
        non_zero_tangents: false,
    };
    // a station is its definition's, exact to rounding inside any caller's scope: a face
    // that is a definition is solved on S, never its net (#2510)
    let d = {
        let _exact = NetScope::exact(k);
        s.evaluate(k, uv, lk, lk, flags)?
    };
    let mut out = Partials::with_order(lk);
    for a in 0..=lk {
        for b in 0..=(lk - a) {
            let v = d.get(a).and_then(|r| r.get(b)).copied().ok_or_else(|| {
                SolidError::blend(
                    OP,
                    BlendFailure::Defect {
                        why: "the surface's evaluation returned fewer partials than asked: it \
                              returns every partial up to the orders asked",
                    },
                )
            })?;
            out.set(a, b, V3::from_vec3(v));
        }
    }
    Ok(out)
}

/// `sm_GnSolveStation` with all its options ([`StationOptions`]), its `pC` and `pN`
/// ([`StationCurves`]) and the Newton steps taken (counted even where the solve fails).
#[allow(clippy::too_many_arguments)]
pub fn gn_solve_station_with(
    k: &Kernel,
    faces: [&Surface; 2],
    leader: &BSplineCurve,
    s: f64,
    seed: [f64; 4],
    r: [f64; 2],
    side: [f64; 2],
    tr: Trunc,
    tol: f64,
    opts: StationOptions<'_>,
) -> (Result<(GnStation, StationCurves)>, u32) {
    let mut steps = 0_u32;
    let st = solve_station_body(
        k, faces, leader, s, seed, r, side, tr, tol, opts, &mut steps,
    );
    (st, steps)
}

/// The body of [`gn_solve_station_counted`].
#[allow(clippy::too_many_arguments)]
fn solve_station_body(
    k: &Kernel,
    faces: [&Surface; 2],
    leader: &BSplineCurve,
    s: f64,
    seed: [f64; 4],
    r: [f64; 2],
    side: [f64; 2],
    tr: Trunc,
    tol: f64,
    opts: StationOptions<'_>,
    steps: &mut u32,
) -> Result<(GnStation, StationCurves)> {
    let law = opts.law;
    let rule = opts.rule;
    // (the shared profile's equation stands for the heights only where one ball of one
    // radius closes on both tubes)
    if rule.and_then(StationRule::shared_profile).is_some() && (r[0] != r[1] || law.is_some()) {
        return Err(SolidError::invalid_input(
            OP,
            "a station on a shared profile has a ball of one radius",
        ));
    }
    let sides = opts.sides.unwrap_or([0, 0, 0, 0]);
    let pin = opts.pin.unwrap_or(seed);
    if tr.s() > MAX_S {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionUnsupported(SectionLimit::OrderPastSeries {
                order: tr.s(),
                most: MAX_S,
            }),
        ));
    }
    let lk = tr.s() + tr.e() + 1;
    let (l, t) = leader_series_sided(leader, s, tr, opts.before)?;
    let [f0, f1] = faces;
    // (a side names a piece at the seed, on the knot line: every iterate keeps it)
    let partials_at = |x: &[f64; 4], order: usize| -> Result<[Partials<f64>; 2]> {
        Ok([
            surface_partials_pinned(
                k,
                f0,
                Point2::new(x[0], x[1]),
                Point2::new(pin[0], pin[1]),
                order,
                [sides[0], sides[1]],
            )?,
            surface_partials_pinned(
                k,
                f1,
                Point2::new(x[2], x[3]),
                Point2::new(pin[2], pin[3]),
                order,
                [sides[2], sides[3]],
            )?,
        ])
    };

    // the feet at tau = 1, by Newton (the leader at sigma = 0 only)
    let mut x = seed;
    let mut converged = false;
    let mut it = 0;
    // the last iteration's residual and step, for a station that does not converge
    let mut last: Option<(f64, f64)> = None;
    while it < 50 && !converged {
        *steps += 1;
        let pp = partials_at(&x, 2)?;
        let [p0, p1] = &pp;
        let (g, jac) = gn_linearize_ref([p0, p1], &x, &l, &t, r, side, law, rule)?;
        let mut b = [0.0_f64; 4];
        let mut res = 0.0_f64;
        for (bi, gi) in b.iter_mut().zip(&g) {
            *bi = -gi;
            res = smax(res, bi.abs());
        }
        let dx = solve4(&jac, &b)?;
        // (each foot's move in space and its distance from the origin, before the step)
        let [d0, d1, d2, d3] = dx;
        let (move0, far0) = foot_move(p0, d0, d1);
        let (move1, far1) = foot_move(p1, d2, d3);
        let rounding = STATION_ROUNDING_ULPS * f64::EPSILON * smax(1.0, smax(far0, far1));
        let mut step = 0.0_f64;
        for (xq, &dq) in x.iter_mut().zip(&dx) {
            *xq += dq;
            step = smax(step, dq.abs() / (1.0 + xq.abs()));
        }
        // converged: the residual within the tolerance and the step at rounding: of the
        // parameters, or of the feet's coordinates (#25627)
        if res <= tol && (step <= STATION_STEP || smax(move0, move1) <= rounding) {
            converged = true;
        }
        last = Some((res, step));
        it += 1;
    }
    if !converged {
        return Err(SolidError::blend(
            OP,
            BlendFailure::StationDidNotConverge {
                s,
                residual: last.map(|(res, _)| res),
                tolerance: tol,
                step: last.map(|(_, step)| step),
                iterations: u32::try_from(it).ok(),
            },
        ));
    }

    // the series, order by order: each coefficient of G is J x[i][k] plus the lower ones'
    let pp = partials_at(&x, lk)?;
    let [p0, p1] = &pp;
    let sys = GnSystem {
        p: [p0, p1],
        leader: l,
        tangent: t,
        r,
        side,
        hold: false,
        law,
        rule,
    };
    let mut sx = x.map(Ser::constant);
    let jac = gn_jacobian_ref([p0, p1], &x, &sys.leader, &sys.tangent, r, side, law, rule)?;
    // (the coefficients of one total degree do not enter each other's: one evaluation
    // solves them all; G is computed only at that degree and below, and at the powers of
    // eps solved for, bit for bit the whole truncation's there (`Trunc::computing`), and
    // not at all at an order with none to solve)
    let eps_solved = if opts.top >= 1 {
        tr.e().min(opts.top - 1)
    } else {
        tr.e()
    };
    let (mut f, v, n) = if tr.s() + tr.e() >= 1 {
        let mut series = GnIncremental::new(&sys);
        for tot in 1..=(tr.s() + tr.e()) {
            let eps = eps_solved.min(tot);
            if tot > tr.s() + eps {
                continue;
            }
            let g = series.evaluate_g(&sx, tr.computing(tot, eps))?;
            for i in 0..=tr.s().min(tot) {
                let kk = tot - i;
                // (to order lTop - 1 in eps with lTop: gn_top_jets)
                if kk > tr.e() || (opts.top >= 1 && kk >= opts.top) {
                    continue;
                }
                let b = [
                    g[0].at(i, kk),
                    g[1].at(i, kk),
                    g[2].at(i, kk),
                    g[3].at(i, kk),
                ]
                .map(|v| -v);
                let y = solve4(&jac, &b)?;
                for (sq, &yq) in sx.iter_mut().zip(&y) {
                    sq.set(i, kk, yq);
                }
            }
        }
        series.finish_vn(&sx, tr)?
    } else {
        let (_, f, v, n) = gn_evaluate_vn(&sys, &sx, tr)?;
        (f, v, n)
    };
    let curves = StationCurves { c: f, n };
    gn_top_jets(opts.top, tr, &n, &mut f);
    let zero = V3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    Ok((
        GnStation {
            s,
            x: sx,
            f,
            v,
            w: f64::NAN,
            wds: f64::NAN,
            steps: *steps,
            before: [0; 4],
            sided: false,
            xl: [Ser::constant(0.0); 4],
            fl: [VSer::constant(zero); 2],
            vl: VSer::constant(zero),
            wdsl: f64::NAN,
        },
        curves,
    ))
}

/// `sm_FeetOnKnots` (c5b6bb7): the feet `x` of a station that stand on a knot line of
/// their face (within the margin a crossing station is placed by, `Build`'s), moving
/// along s as `dir` says, where the face's partials to order `partials` differ on the
/// line's two sides (it is `C^(p - multiplicity)` there): the side of that line each foot
/// coordinate is taken on (+-1, [`sided_span`]'s; 0 off such a line), the piece it moves
/// into as s grows, or with `before` the one it comes from; and whether some foot's side
/// is not the piece a solve without sides takes there (the span the foot's value is in,
/// [`span`]'s), so that the station is solved again with these sides.
///
/// # Errors
///
/// Those of a face's NURB and its knots.
pub fn feet_on_knots(
    k: &Kernel,
    faces: [&Surface; 2],
    x: [f64; 4],
    dir: [f64; 4],
    before: bool,
    partials: usize,
) -> Result<([i32; 4], bool)> {
    let mut sides = [0_i32; 4];
    let mut other = false;
    for (f, face) in faces.into_iter().enumerate() {
        // SM_CAST_PTR(SmBSplineSurface, apFace[f]) (a blend by its definition: its net)
        let Some(bs) = as_b_spline(k, face)? else {
            continue;
        };
        // (the full knot vectors and degrees [`Nurbs::of`] gathers, as the memo kept them
        // for this face's NURB; read again where they cannot be gathered)
        let memo = NurbsMemo::of(k, &bs).ok();
        for c in 0..2 {
            let param = if c == 0 {
                SurfParamType::U
            } else {
                SurfParamType::V
            };
            // GetKnotsPointers' full knot vector
            let (kv, ord): (Cow<'_, [f64]>, usize) = match &memo {
                Some(n) if c == 0 => (Cow::Borrowed(n.u.as_slice()), n.p + 1),
                Some(n) => (Cow::Borrowed(n.v.as_slice()), n.q + 1),
                None => {
                    let (knots, mult) = bs.knots(param, None)?;
                    (Cow::Owned(full_knots(&knots, &mult)), bs.degree(param) + 1)
                }
            };
            let q = 2 * f + c;
            let xq = x.get(q).copied().unwrap_or(f64::NAN);
            let mut m = ord;
            while m + ord < kv.len() {
                let km = knot(&kv, m as isize);
                if (xq - km).abs() <= 1.0e-9 * (1.0 + km.abs()) {
                    // the face is C^(p - multiplicity) across the line: partials to that
                    // order agree on its sides
                    let mult_m = kv.iter().filter(|&&kj| kj == km).count();
                    let smooth = (partials as i64) <= (ord as i64 - 1) - mult_m as i64;
                    if smooth {
                        break;
                    }
                    let d = dir.get(q).copied().unwrap_or(f64::NAN);
                    let mut side = if d < 0.0 { -1 } else { 1 };
                    if before {
                        side = -side;
                    }
                    if let Some(sq) = sides.get_mut(q) {
                        *sq = side;
                    }
                    if (side < 0 && xq >= km) || (side > 0 && xq < km) {
                        other = true;
                    }
                    break;
                }
                m += 1;
            }
        }
    }
    Ok((sides, other))
}

/// The pieces [`FootPiece`] the feet `x` lie in on their supports: none for a support that
/// [`may_kink`] says cannot turn at its knots, nor for a foot on a knot line (within the
/// margin a crossing station is placed by, [`feet_on_knots`]'s), which names no piece.
///
/// # Errors
///
/// Those of a face's NURB.
pub fn foot_pieces(
    k: &Kernel,
    faces: [&Surface; 2],
    x: [f64; 4],
) -> Result<[Option<FootPiece>; 4]> {
    let mut pieces = [None; 4];
    for (f, face) in faces.into_iter().enumerate() {
        if !may_kink(face) {
            continue;
        }
        let Some(bs) = as_b_spline(k, face)? else {
            continue;
        };
        let n = NurbsMemo::of(k, &bs)?;
        for c in 0..2 {
            let (kv, p, count) = if c == 0 {
                (&n.u, n.p, n.nu)
            } else {
                (&n.v, n.q, n.nv)
            };
            let q = 2 * f + c;
            let xq = x.get(q).copied().unwrap_or(f64::NAN);
            let j = span(kv, p, count, xq);
            let (lo, hi) = (knot(kv, j as isize), knot(kv, j as isize + 1));
            let on = |kn: f64| (xq - kn).abs() <= 1.0e-9 * (1.0 + kn.abs());
            if on(lo) || on(hi) {
                continue;
            }
            // inside the domain (knots p and count bound it), of multiplicity at least p
            let (first, last) = (knot(kv, p as isize), knot(kv, count as isize));
            let kink = |kn: f64| {
                kn > first
                    && kn < last
                    && kv.iter().filter(|&&kj| kj == kn).count() >= p
                    && knot_line_turns_memo(
                        k,
                        &n,
                        c,
                        kn,
                        x.get(2 * f + 1 - c).copied().unwrap_or(f64::NAN),
                    )
            };
            if let Some(slot) = pieces.get_mut(q) {
                *slot = Some(FootPiece {
                    lo,
                    hi,
                    lo_kink: kink(lo),
                    hi_kink: kink(hi),
                });
            }
        }
    }
    Ok(pieces)
}
