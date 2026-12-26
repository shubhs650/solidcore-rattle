// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A blend by its definition re-certified (#2388): its net B proved within the
//! definition's bound ε of S again, as a blend rebuilt from a record must be before it is
//! an operand. A net that is not proved within ε, or is not a net of its definition's
//! stations, is refused.
//!
//! Not upstream. The fork's `SmBallPatch::IsOnSphere` is the same check for the Ball's
//! sphere patch, which an exact algebraic identity settles; a rolling-ball round has
//! none, so the round's own certificate is run again.
//!
//! The net is the construction's (`Build`): along s, on each span between two stations, the
//! cubic Hermite interpolant of the section's rows at its stations; across, the section's
//! exact rational form. The stations are the seeds' knots (the seeds are the feet's
//! Hermite curves on them, and are never cut). So for each piece of B:
//!
//! - its span's stations are solved again from the definition, and the span's Hermite
//!   rows H built from them ([`NetForm::span`], the construction's own);
//! - `|B - H|` is bounded on the piece by its control nets: with both rational Bezier
//!   patches of the same degrees, Bernstein bases `N`, points `P_i`, `Q_i` and positive
//!   weights `w_i`, `v_i`, `B - H = sum_ij N_i N_j [w_i v_j (P_i - Q_i) + (Q_i - c)
//!   (w_i v_j - v_i w_j)] / (W V)` for any point c, so
//!   `|B - H| <= max |P_i - Q_i| + max |Q_i - c| max |w_i v_j - v_i w_j| / (min w min v)`;
//! - `|H - S|` on the span is the round's own certificate ([`gn_certify_span`]), asked for
//!   what ε leaves after that.
//!
//! A piece past the section's range `[0, 1]` (a round extended across its section,
//! [`crate::surface::extend::blend`]) is compared with H continued: its rows cut by
//! blossoms at the piece's range (the rounding of that extrapolation counted), and
//! `|H - S|` there is the certificate's bound on `[0, 1]` times the growth of
//! docs/definitions-and-certificates.md 6.4 ([`section_growth`]).
//!
//! The bound is their sum with the floor ([`precision_floor`]), a forward error bound of
//! computing H, at most ε, or the net is refused. A blend stores ε as its certificate, the
//! net's rounding off its rows and three floors: H computed again is within two floors of
//! the H the net was made of. A net cut or reparametrized
//! after it was built (`SplitAt`, `Reparameterize`, `Reverse`, `SwapUV`) is a piece of the
//! same Hermite net: H is cut to the piece, in homogeneous coordinates, before the nets
//! are compared.
//!
//! A round built in closed form between a plane and a wall pushed out of it
//! ([`super::wall_plane`]) is not such a Hermite net: its certificate is the closed form's
//! ([`super::wall_plane::closed_form_distance`]), tried first.
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_geometry3::blend::fillet_section::recertify::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::recertify::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::recertify::*;
use crate::methods::*;

use crate::math::det;
use core::cmp::Ordering;

use super::certificate::{gn_certify_span, gn_certify_span_reusing, NurbsCurve, SpanReuse};
use super::continuation::{growth, section_degree, section_weight_range};
use super::section::{
    certificate_faces, crosses_knot, inner_knots, net_of_spans, param, section_law, varying,
    NetForm, StationSystem, GN_THUMBWEIGHT_EQUAL_AREA,
};
use super::series::Trunc;
use super::station::{as_b_spline, GnStation, Nurbs, STATION_ROUNDING_ULPS, STATION_STEP};
use crate::error::blend::{BlendFailure, SectionInput, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::surface::procedural_blend::ProceduralBlend;
use crate::surface::surface::Surface;

/// The floor of a blend's bound: a forward error bound of how S and its net are computed,
/// `E = G (D + gamma_K M)`:
///
/// - D, the stations: Newton stops after a step of at most `STATION_STEP (1 + |x|)` in each
///   foot parameter ([`STATION_STEP`]), which bounds the feet's error in the parameters;
///   in space a foot is then within `L_u eta_u + L_v eta_v` of its root, `L` the support's
///   derivative bounds and `eta = STATION_STEP (1 + max |knot|)`, the worse support; or
///   (#25627) after a step that moves each foot by at most `STATION_ROUNDING_ULPS` units in
///   the last place of its coordinates ([`STATION_ROUNDING_ULPS`]), which bounds its error in
///   space by `STATION_ROUNDING_ULPS * EPSILON * max(1, M_abs)`, `M_abs` the net's largest
///   coordinate about the origin (the feet lie on the net's boundary rows); D is the larger
///   of the two; the jets and the centre are smooth functions of the feet and move with
///   them to first order;
/// - `gamma_K M`, the rows: each control point of the net is a sum of at most `2 (n + 1)`
///   products of the section's coefficients with the jets (or the arc's rows), then a
///   Hermite point (two operations), its division by its weight and the weight's scale (two
///   more): `K = 2 (n + 1) + 6` operations on coordinates of at most M, the net's largest
///   coordinate;
/// - G, the rows' weights: a homogeneous error becomes a Euclidean one divided by the
///   weight, at most the net's weight ratio `w_max / w_min` times its size.
///
/// At part scale (a round and knots of tens of millimetres) it is about 1e-10, the stations'
/// parameter term; the rows' is about 1e-14. Only a round far from the origin, where the
/// rounding of its coordinates passes that, gets a larger floor.
///
/// # Errors
///
/// `SM_ERR` for a support or net without NURBS data; those of [`Nurbs::of`].
pub fn precision_floor(
    k: &Kernel,
    supports: [&Surface; 2],
    order: u32,
    net: &BSplineSurface,
) -> Result<f64> {
    // (in the round's own frame: M its size about its centre)
    let (points, weights, centre) = net_points(net)?;
    let m = points
        .iter()
        .fold(0.0_f64, |a, p| a.max((*p - centre).length()));
    let (w_lo, w_hi) = weights
        .iter()
        .fold((f64::INFINITY, 0.0_f64), |(lo, hi), &w| {
            (lo.min(w), hi.max(w))
        });
    let g = w_hi / w_lo;
    let mut d = 0.0_f64;
    for s in supports {
        let b = as_b_spline(k, s)?.ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::SectionUnsupported(SectionLimit::FaceNotNurbs),
            )
        })?;
        let nf = Nurbs::of(&b)?;
        let (lu, lv) = derivative_bounds(&nf);
        let reach = |kv: &[f64]| kv.iter().fold(0.0_f64, |a, &x| a.max(x.abs()));
        let (eu, ev) = (
            STATION_STEP * (1.0 + reach(&nf.u)),
            STATION_STEP * (1.0 + reach(&nf.v)),
        );
        d = d.max(lu * eu + lv * ev);
    }
    // (a station stopped at the rounding of its feet's coordinates, #25627)
    let far = points.iter().fold(0.0_f64, |a, p| a.max(p.length()));
    d = d.max(STATION_ROUNDING_ULPS * f64::EPSILON * far.max(1.0));
    let n = order as usize;
    let floor = g * (d + gamma(2 * (n + 1) + 6) * m);
    if floor.is_finite() {
        Ok(floor)
    } else {
        Err(SolidError::blend(
            OP,
            BlendFailure::SectionNotProved(SectionProof::BoundFinite),
        ))
    }
}

/// [`ProceduralBlend::recertify`]: the net's certified distance from the definition, at
/// most the definition's bound.
///
/// # Errors
///
/// `InvalidInput` where the net is not proved within the bound, or is not a net of its
/// definition's stations (its degrees, a piece across a station or past the seeds, a piece
/// past the section whose rows' weights past it are not positive or whose section's weight vanishes, the
/// seeds' stations differing, a foot crossing a face's knot line inside a span);
/// `SM_ERR` for a support that is not a NURBS surface or is itself a blend by its
/// definition (its definition is not enclosed yet); those of the station solves and the
/// certificate.
///
/// The work is done in the round's own frame ([`frame_of`]): the blend is moved by
/// minus its centre (supports, leader and net), so the certificate's enclosures, the
/// net's distance from its rows and the floor follow the round's size, not where it lies;
/// the move's own rounding is added to the net's distance.
pub fn recertify(k: &Kernel, pb: &ProceduralBlend) -> Result<f64> {
    Ok(recertify_with_thumbweight(k, pb)?.0)
}

/// [`recertify`], with the equal area thumbweight's proved enclosure `[lo, hi]` over every
/// span recertified ([`GnVarying::w`](super::certificate::GnVarying::w), from the certificate's interval Newton roots); `None`
/// for any other section (a constant thumbweight is its own).
///
/// # Errors
///
/// Those of [`recertify`].
pub fn recertify_with_thumbweight(
    k: &Kernel,
    pb: &ProceduralBlend,
) -> Result<(f64, Option<[f64; 2]>)> {
    crate::profile::profile_scope!(k, "blend::certificate::recertify");
    let (centre, shift, reach) = frame_of(pb.net())?;
    let local = pb.translated(k, centre * -1.0)?;
    recertify_in_frame(k, &local, pb.bound(), shift, reach)?.ok_or_else(|| {
        SolidError::invalid_input(OP, "the net is not within its bound of its definition")
    })
}

/// The bound of a blend whose net was edited after it was built (#17015: a fillet's join
/// at a corner sets an end row of it to its neighbour's), proved as [`recertify`] proves
/// a net, against `ceiling` in place of its old bound: the largest over its spans of the
/// certificate, the net's distance from its rows and the floor, plus two floors more, as
/// `Build` stores its bound (rows computed again are within two floors of these). A later
/// [`recertify`] against it takes each span's certificate no further than this one did,
/// so it proves it again.
///
/// `None` where the edited net is not proved within `ceiling` of its definition.
///
/// # Errors
///
/// Those of [`recertify`] other than a net not proved within its bound (a net that is not
/// one of its definition's stations, the station solves, the certificate); `InvalidInput`
/// for a bound that is not finite.
pub fn rebound(k: &Kernel, pb: &ProceduralBlend, ceiling: f64) -> Result<Option<f64>> {
    let (centre, shift, reach) = frame_of(pb.net())?;
    let local = pb.translated(k, centre * -1.0)?;
    let Some((achieved, _)) = recertify_in_frame(k, &local, ceiling, shift, reach)? else {
        return Ok(None);
    };
    let floor = precision_floor(k, local.supports(), local.definition().order, local.net())?;
    let bound = achieved + 2.0 * floor;
    if bound.is_finite() {
        Ok(Some(bound))
    } else {
        Err(SolidError::invalid_input(
            OP,
            "the edited net's bound is not finite",
        ))
    }
}

/// [`recertify_with_thumbweight`] of a blend already in its own frame, against `bound`,
/// its net's distance from its rows taken as at least `shift` more; `reach` is the blend's
/// farthest control point from the origin before moving to its own frame.
/// `None` where the net is not proved within `bound`.
#[allow(clippy::too_many_lines)]
fn recertify_in_frame(
    k: &Kernel,
    pb: &ProceduralBlend,
    bound: f64,
    shift: f64,
    reach: f64,
) -> Result<Option<(f64, Option<[f64; 2]>)>> {
    // a round between a plane and a wall pushed out of it, built in closed form on the
    // profile: its own certificate, the build's (`wall_plane`); any other net, or one it
    // does not prove, as below
    match super::wall_plane::closed_form_distance(k, pb, bound, shift, reach) {
        Ok(Some(achieved)) => return Ok(Some((achieved, None))),
        Err(e) if e.is_cancelled() || e.is_out_of_fuel() => return Err(e),
        Ok(None) | Err(_) => {}
    }
    let d = pb.definition();
    let n = d.order as usize;
    let equal_area = n >= 2 && d.thumbweight == GN_THUMBWEIGHT_EQUAL_AREA;
    let net_form = NetForm {
        n,
        thumbweight: d.thumbweight,
        equal_area,
        law: d.law.is_some(),
    };
    let ld = net_form.width();
    let [s0, s1] = pb.supports();
    let faces = [s0, s1];
    let ([n0, n1], mut defs) = certificate_faces(k, faces, n, d.law.is_some())?;
    let any_defs = defs.faces.iter().any(Option::is_some);
    let face_n = [&n0, &n1];
    let leader_n = NurbsCurve::of(&d.leader)?;
    let law = section_law(d.law.as_ref(), d.chamfer, d.shared)?;

    // the stations: the seeds' knots
    let [seed0, seed1] = &d.seeds;
    let sigma = seed0.knots(None)?.0;
    if seed1.knots(None)?.0 != sigma || sigma.len() < 2 {
        return Err(SolidError::invalid_input(
            OP,
            "the seeds are not on one set of stations",
        ));
    }
    let r = match &d.law {
        Some(curve) => {
            let first = sigma.first().copied().unwrap_or(f64::NAN);
            let r0 = curve.evaluate_point(first)?.x;
            [r0, r0]
        }
        None => d.offsets,
    };
    let tr = Trunc::new(
        if d.law.is_some() { 2 } else { 1 },
        if n >= 2 { n } else { 0 },
    )?;
    let system = StationSystem {
        faces,
        leader: &d.leader,
        r,
        side: d.sides,
        tr,
        n,
        equal_area,
        law: law.as_ref(),
    };

    // each piece's span
    let pieces = pieces(pb, ld, 3)?;
    let floor = precision_floor(k, faces, d.order, pb.net())?;
    let mut span_of = Vec::new();
    let mut used = vec![false; sigma.len()];
    for piece in &pieces {
        let mid = 0.5 * (piece.s[0] + piece.s[1]);
        let span = sigma
            .windows(2)
            .position(|w| matches!(w, [a, b] if *a <= mid && mid <= *b))
            .ok_or_else(|| SolidError::invalid_input(OP, "a piece of the net is past its seeds"))?;
        let (Some(&a), Some(&b)) = (sigma.get(span), sigma.get(span + 1)) else {
            return Err(SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "a piece's span has no station at an end: the span is the position of \
                          a pair of stations",
                },
            ));
        };
        let room_s = |x: f64| map_rounding(d.map_a[0], d.map_b[0], (x - d.map_a[0]) / d.map_b[0]);
        let along = piece.s[0] >= a - room_s(a) && piece.s[1] <= b + room_s(b);
        if !along {
            return Err(SolidError::invalid_input(
                OP,
                "a piece of the net runs across a station of its definition",
            ));
        }
        // (across, a piece may lie past the section's [0, 1]: the continued section's
        // growth covers it below; only an unbounded range is refused here)
        if !(piece.t[0].is_finite() && piece.t[1].is_finite() && piece.t[0] < piece.t[1]) {
            return Err(SolidError::invalid_input(
                OP,
                "a piece of the net has no range across the section",
            ));
        }
        span_of.push(span);
        for i in [span, span + 1] {
            if let Some(u) = used.get_mut(i) {
                *u = true;
            }
        }
    }

    // the stations the pieces need, on the pieces after them and (but the first) before
    let stations = definition_stations(k, &system, [seed0, seed1], &sigma, &used)?;
    let solved: Vec<GnStation> = stations.iter().flatten().copied().collect();
    let mut vary = varying(n, r, &solved, equal_area);

    // span by span: the nets compared, then the certificate for what the bound leaves
    let mut achieved = 0.0_f64;
    let spans: Vec<usize> = {
        let mut s = span_of.clone();
        s.sort_unstable();
        s.dedup();
        s
    };
    for span in spans {
        k.check_cancelled(OP)?;
        let (Some(Some(a)), Some(Some(b))) = (stations.get(span), stations.get(span + 1)) else {
            return Err(SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "a span's station is not solved: the stations at both ends of every \
                          piece's span are marked needed and solved",
                },
            ));
        };
        // a foot crossing a face's knot line inside the span: the construction puts a
        // station there, so this net is not its
        refuse_knot_crossing(face_n, a, b)?;
        let (ra, rb) = (net_form.station_rows(a)?, net_form.station_rows(b)?);
        let (homog, w) = net_form.span(a, &ra, b, &rb);
        let h = b.s - a.s;
        // the net's distance from the rows, over the pieces in the section's range and over
        // those past it (a different bound each)
        let mut delta_in: Option<f64> = None;
        let mut delta_out: Option<f64> = None;
        // past the section's range [0, 1], where it has pieces: the continued section's
        // growth over the rows (module docs); `reach` the farthest |2 t - 1| and `v_lo` the
        // least weight of the rows there, `across` the t range of those pieces
        let mut reach = 0.0_f64;
        let mut v_lo = f64::INFINITY;
        let mut across: Option<[f64; 2]> = None;
        let room_lo = -map_rounding(d.map_a[1], d.map_b[1], (0.0 - d.map_a[1]) / d.map_b[1]);
        let room_hi = 1.0 + map_rounding(d.map_a[1], d.map_b[1], (1.0 - d.map_a[1]) / d.map_b[1]);
        for (piece, _) in pieces.iter().zip(&span_of).filter(|(_, &sp)| sp == span) {
            // H on the piece: cut along s, then across
            let mut cut: Vec<Vec<Hpt>> = Vec::new();
            let lo = ((piece.s[0] - a.s) / h).max(0.0);
            let hi = ((piece.s[1] - a.s) / h).min(1.0);
            let grid = span_grid(&homog, &w, ld);
            let mut columns: Vec<Vec<Hpt>> = Vec::new();
            for j in 0..ld {
                let col: Vec<Hpt> = grid
                    .iter()
                    .map(|row| row.get(j).copied().unwrap_or((Vec3::ZERO, f64::NAN)))
                    .collect();
                columns.push(sub_curve(&col, lo, hi));
            }
            let beyond = piece.t[0] < room_lo || piece.t[1] > room_hi;
            let mut rounding = 0.0_f64;
            for i in 0..4 {
                let row: Vec<Hpt> = columns
                    .iter()
                    .map(|c| c.get(i).copied().unwrap_or((Vec3::ZERO, f64::NAN)))
                    .collect();
                if beyond {
                    let (x, e) = extrapolate_curve(&row, piece.t[0], piece.t[1])?;
                    rounding = rounding.max(e);
                    cut.push(x);
                } else {
                    cut.push(sub_curve(&row, piece.t[0].max(0.0), piece.t[1].min(1.0)));
                }
            }
            let mut dist = net_distance(&piece.net, &cut)?;
            if beyond {
                // the cut rows are off the exact ones by `rounding` in each homogeneous
                // coordinate (two for a point's three): a point `N / W` moves by at most
                // `(2 e + |P| e) / W_min`, `W` convex in the weights, `P` in the points
                let flat: Vec<Hpt> = cut.iter().flatten().copied().collect();
                let w_min = flat.iter().fold(f64::INFINITY, |m, q| m.min(q.1)) - rounding;
                let reach_p = flat
                    .iter()
                    .fold(0.0_f64, |m, &(p, wq)| m.max(p.length() / wq));
                if w_min.partial_cmp(&0.0) != Some(Ordering::Greater) {
                    return Err(SolidError::invalid_input(
                        OP,
                        "a weight of the definition's rows past the section is not positive",
                    ));
                }
                dist += rounding * (2.0 + reach_p) / w_min;
                v_lo = v_lo.min(w_min);
                reach = reach.max(
                    (2.0 * piece.t[0] - 1.0)
                        .abs()
                        .max((2.0 * piece.t[1] - 1.0).abs()),
                );
                across = Some(match across {
                    Some([x, y]) => [x.min(piece.t[0]), y.max(piece.t[1])],
                    None => piece.t,
                });
            }
            let slot = if beyond {
                &mut delta_out
            } else {
                &mut delta_in
            };
            *slot = Some(slot.map_or(dist, |x| x.max(dist)));
        }
        // the bound proved: the certificate's, the net's distance from these rows, and how
        // far these rows may be from the exact ones (the floor). Over the pieces in the
        // section's range it is the certificate plus their distance; over those past it,
        // the certificate grown by the continued section's growth (Chebyshev's extremal
        // property) plus theirs.
        let delta_in = delta_in.map(|x| x + shift);
        let delta_out = delta_out.map(|x| x + shift);
        let v_hi = w.iter().fold(0.0_f64, |m, &x| m.max(x));
        // the growth is known before the certificate unless the thumbweight is the equal
        // area one, enclosed by the certificate itself (stated limit: then the certificate
        // steers by the pieces in range, and a landing the growth takes over the bound is
        // refused below, never accepted)
        let early = match (across, equal_area) {
            (Some(ext), false) => Some(section_growth(
                d.order,
                ld,
                reach,
                ext,
                [v_hi, v_lo],
                Some([d.thumbweight, d.thumbweight]),
            )?),
            _ => None,
        };
        let mut target = f64::INFINITY;
        if let Some(x) = delta_in {
            target = target.min(bound - x - floor);
        }
        if let (Some(x), Some(g)) = (delta_out, early) {
            target = target.min((bound - x - floor) / g);
        }
        if delta_out.is_some() && early.is_none() {
            target = target.min(bound - delta_out.unwrap_or(0.0) - floor);
        }
        if target.partial_cmp(&0.0) != Some(Ordering::Greater) {
            return Ok(None);
        }
        // to the target: the bound was proved before, and the levels' halving guess must
        // not stop this run a level short of it where its rounding differs from that run's
        let mut reuse = SpanReuse {
            to_target: true,
            ..SpanReuse::default()
        };
        let certified = gn_certify_span_reusing(
            k,
            face_n,
            &leader_n,
            faces,
            &d.leader,
            a,
            b,
            r,
            d.sides,
            n,
            target,
            if equal_area { Some(&mut vary) } else { None },
            law.as_ref(),
            if any_defs { Some(&mut defs) } else { None },
            &mut reuse,
        )?;
        let late = match (across, early) {
            (Some(ext), None) => Some(section_growth(
                d.order,
                ld,
                reach,
                ext,
                [v_hi, v_lo],
                Some(vary.w),
            )?),
            _ => early,
        };
        let mut total = 0.0_f64;
        if let Some(x) = delta_in {
            total = total.max(certified + x + floor);
        }
        if let (Some(x), Some(g)) = (delta_out, late) {
            total = total.max(certified * g + x + floor);
        }
        if !matches!(
            total.partial_cmp(&bound),
            Some(Ordering::Less | Ordering::Equal)
        ) {
            return Ok(None);
        }
        achieved = achieved.max(total);
    }
    let [lo, hi] = vary.w;
    Ok(Some((
        achieved,
        (equal_area && lo <= hi).then_some([lo, hi]),
    )))
}

/// The stations of a definition at `sigma`, its seeds' knots, where `needed`: each solved
/// from the seeds on the pieces after it and (but the first) on the pieces before it, the
/// feet's sides there the seeds' own.
///
/// # Errors
///
/// Those of the seeds' evaluations and the station solves.
fn definition_stations(
    k: &Kernel,
    system: &StationSystem<'_>,
    seeds: [&BSplineCurve; 2],
    sigma: &[f64],
    needed: &[bool],
) -> Result<Vec<Option<GnStation>>> {
    let mut stations: Vec<Option<GnStation>> = vec![None; sigma.len()];
    for (j, (&s, &needed)) in sigma.iter().zip(needed).enumerate() {
        if !needed {
            continue;
        }
        k.check_cancelled(OP)?;
        let mut seed = [0.0_f64; 4];
        let mut after = [0_i32; 4];
        let mut before = [0_i32; 4];
        for (f, sd) in seeds.into_iter().enumerate() {
            let p = sd.evaluate_point(s)?;
            let right = sd.evaluate(s, 1, false, false)?;
            let left = sd.evaluate(s, 1, true, false)?;
            let (Some(dr), Some(dl)) = (right.get(1), left.get(1)) else {
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::Defect {
                        why: "a seed's evaluation to first order returned no derivative: a \
                              B-spline curve's evaluation returns every order up to the one \
                              asked",
                    },
                ));
            };
            for (c, (x, (r1, l1))) in [(p.x, (dr.x, dl.x)), (p.y, (dr.y, dl.y))]
                .into_iter()
                .enumerate()
            {
                let q = 2 * f + c;
                if let (Some(sq), Some(aq), Some(bq)) =
                    (seed.get_mut(q), after.get_mut(q), before.get_mut(q))
                {
                    *sq = x;
                    *aq = sign(r1);
                    *bq = -sign(l1);
                }
            }
        }
        let mut st = system.solve_after(k, s, seed, Some(after))?;
        st.before = before;
        if j > 0 {
            system.solve_before(k, &mut st)?;
        }
        if let Some(slot) = stations.get_mut(j) {
            *slot = Some(st);
        }
    }
    Ok(stations)
}

/// The net of a definition on its own stations, the seeds' knots (#2487): the
/// construction's Hermite rows there ([`NetForm::span`], joined as `Build` joins them,
/// [`net_of_spans`]) over the definition's (s, t), each span certified
/// ([`gn_certify_span`], refined toward `target`), and the net's bound as `Build` stores
/// it: the certificate's, the net's rounding off its rows and three floors. A definition
/// made from another (the offset of a round, its supports offset and its radius moved)
/// takes its net here, in its own parameters (the identity map).
///
/// # Errors
///
/// `InvalidInput` for seeds on different stations, a foot crossing a face's knot line
/// between two of them, or a span not proved; those of [`certificate_faces`] (a support the
/// certificate does not enclose), the station solves and the net.
pub fn net_of_definition(
    k: &Kernel,
    pb: &ProceduralBlend,
    target: f64,
) -> Result<(BSplineSurface, f64)> {
    let (ss, spans, certified, ld, _) = spans_of_definition(k, pb, target, None)?;
    let net = net_of_spans(&ss, &spans, ld)?;
    let faces = pb.supports();
    let bound = certified
        + stored_net_distance(&net, &spans, ld)?
        + 3.0 * precision_floor(k, faces, pb.definition().order, &net)?;
    Ok((net, bound))
}

/// The span of a definition's net from its station `first` to the next, solved and
/// certified as [`net_of_definition`] does each.
///
/// # Errors
///
/// Those of [`net_of_definition`].
pub(crate) fn span_of_definition(
    k: &Kernel,
    pb: &ProceduralBlend,
    first: usize,
    target: f64,
) -> Result<DefinitionSpan> {
    let (_, mut spans, certified, ld, stations) = spans_of_definition(k, pb, target, Some(first))?;
    let (homog, weights) = spans.pop().ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the definition's span has no rows: its two stations were solved, so \
                      their span was built",
            },
        )
    })?;
    Ok(DefinitionSpan {
        homog,
        weights,
        certified,
        ld,
        stations,
    })
}

/// The spans of a definition's net on its stations (all, or only the one from station
/// `only`), each certified ([`SpansOfDefinition`]).
fn spans_of_definition(
    k: &Kernel,
    pb: &ProceduralBlend,
    target: f64,
    only: Option<usize>,
) -> Result<SpansOfDefinition> {
    let d = pb.definition();
    let n = d.order as usize;
    let equal_area = n >= 2 && d.thumbweight == GN_THUMBWEIGHT_EQUAL_AREA;
    let net_form = NetForm {
        n,
        thumbweight: d.thumbweight,
        equal_area,
        law: d.law.is_some(),
    };
    let ld = net_form.width();
    let faces = pb.supports();
    let ([n0, n1], mut defs) = certificate_faces(k, faces, n, d.law.is_some())?;
    let any_defs = defs.faces.iter().any(Option::is_some);
    let leader_n = NurbsCurve::of(&d.leader)?;
    let law = section_law(d.law.as_ref(), d.chamfer, d.shared)?;
    let [seed0, seed1] = &d.seeds;
    let sigma = seed0.knots(None)?.0;
    if seed1.knots(None)?.0 != sigma || sigma.len() < 2 {
        return Err(SolidError::invalid_input(
            OP,
            "the seeds are not on one set of stations",
        ));
    }
    let r = match &d.law {
        Some(curve) => {
            let first = sigma.first().copied().unwrap_or(f64::NAN);
            let r0 = curve.evaluate_point(first)?.x;
            [r0, r0]
        }
        None => d.offsets,
    };
    let tr = Trunc::new(
        if d.law.is_some() { 2 } else { 1 },
        if n >= 2 { n } else { 0 },
    )?;
    let system = StationSystem {
        faces,
        leader: &d.leader,
        r,
        side: d.sides,
        tr,
        n,
        equal_area,
        law: law.as_ref(),
    };
    let needed: Vec<bool> = (0..sigma.len())
        .map(|j| only.is_none_or(|i| j == i || Some(j) == i.checked_add(1)))
        .collect();
    let stations = definition_stations(k, &system, [seed0, seed1], &sigma, &needed)?;
    let solved: Vec<GnStation> = stations.into_iter().flatten().collect();
    // (every needed station is solved, or the solve's error is returned: fewer than two
    // only where the span asked for starts at the last station)
    if solved.len() < 2 {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionInputInvalid(SectionInput::SpanPastLastStation),
        ));
    }
    let mut vary = varying(n, r, &solved, equal_area);
    let mut spans = Vec::new();
    let mut certified = 0.0_f64;
    for (a, b) in solved.iter().zip(solved.iter().skip(1)) {
        k.check_cancelled(OP)?;
        refuse_knot_crossing([&n0, &n1], a, b)?;
        let (ra, rb) = (net_form.station_rows(a)?, net_form.station_rows(b)?);
        spans.push(net_form.span(a, &ra, b, &rb));
        let c = gn_certify_span(
            k,
            [&n0, &n1],
            &leader_n,
            faces,
            &d.leader,
            a,
            b,
            r,
            d.sides,
            n,
            target,
            if equal_area { Some(&mut vary) } else { None },
            law.as_ref(),
            if any_defs { Some(&mut defs) } else { None },
        )?;
        if !c.is_finite() {
            return Err(SolidError::invalid_input(
                OP,
                "a span of the definition's net is not proved",
            ));
        }
        certified = certified.max(c);
    }
    let ss: Vec<f64> = solved.iter().map(|st| st.s).collect();
    Ok((ss, spans, certified, ld, solved))
}
