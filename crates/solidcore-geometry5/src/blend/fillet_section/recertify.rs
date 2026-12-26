// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::recertify` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::blend::fillet_section::recertify::*;

use crate::math::det;
use core::cmp::Ordering;

use super::certificate::NurbsCurve;
use super::certificate::SpanReuse;
use super::continuation::{growth, section_degree, section_weight_range};
use super::section::crosses_knot;
use super::section::inner_knots;
use super::section::net_of_spans;
use super::section::param;
use super::section::section_law;
use super::section::NetForm;
use super::section::GN_THUMBWEIGHT_EQUAL_AREA;
use super::series::Trunc;
use super::station::GnStation;
use super::station::Nurbs;
use super::station::STATION_ROUNDING_ULPS;
use super::station::STATION_STEP;
use crate::error::blend::{BlendFailure, SectionInput, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::srf_tool::p1::decompose_to_bez;

pub const OP: &str = "blend::fillet_section::recertify";

/// A homogeneous control point `(w P, w)`.
pub type Hpt = (Vec3, f64);

/// A Bezier patch over the definition's (s, t): its homogeneous control points
/// `[i along s][j along t]` and its box.
pub struct Piece {
    pub net: Vec<Vec<Hpt>>,
    pub s: [f64; 2],
    pub t: [f64; 2],
}

/// The largest rounding of `a + b x` (its two operations, each within half an ulp, and
/// the operands' size).
pub fn map_rounding(a: f64, b: f64, x: f64) -> f64 {
    4.0 * f64::EPSILON * (a.abs() + (b * x).abs())
}

/// One Bezier curve of homogeneous points cut to `[lo, hi]` of its `[0, 1]` (de Casteljau,
/// at hi, then the left part at lo / hi).
pub fn sub_curve(pts: &[Hpt], lo: f64, hi: f64) -> Vec<Hpt> {
    let split = |p: &[Hpt], tau: f64| -> (Vec<Hpt>, Vec<Hpt>) {
        let mut level: Vec<Hpt> = p.to_vec();
        let mut left = Vec::new();
        let mut right = Vec::new();
        while let (Some(&first), Some(&last)) = (level.first(), level.last()) {
            left.push(first);
            right.push(last);
            level = level
                .windows(2)
                .map(|w| match w {
                    [(pa, wa), (pb, wb)] => {
                        (*pa * (1.0 - tau) + *pb * tau, wa * (1.0 - tau) + wb * tau)
                    }
                    _ => (Vec3::ZERO, 0.0),
                })
                .collect();
        }
        right.reverse();
        (left, right)
    };
    let (left, _) = if hi < 1.0 {
        split(pts, hi)
    } else {
        (pts.to_vec(), Vec::new())
    };
    if lo > 0.0 && hi > 0.0 {
        split(&left, lo / hi).1
    } else {
        left
    }
}

/// One Bezier curve of homogeneous points re-expressed over `[lo, hi]` of its parameter,
/// where that range may lie outside `[0, 1]`: the same rational polynomial continued. Its
/// control points are the blossom `b(lo^(d-i), hi^i)`, each by de Casteljau steps at `lo`
/// then `hi` (an affine step is valid at any parameter). Returns the points and `E`, a
/// bound of how far each of their four homogeneous coordinates is from the exact ones: a
/// step `(1 - tau) a + tau b` is four operations on coordinates of at most `M` (the input's
/// largest, `Lambda^k M` after k steps, `Lambda = max (|1 - tau| + |tau|)`), so by the
/// recurrence `e_(k+1) <= Lambda e_k + gamma_4 Lambda^(k+1) M` the d steps are within
/// `d gamma_4 Lambda^d M`.
pub fn extrapolate_curve(pts: &[Hpt], lo: f64, hi: f64) -> Result<(Vec<Hpt>, f64)> {
    let d = pts.len().checked_sub(1).ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "a Bezier curve to re-express has no control point: the net's pieces \
                          are cubic along s, of the section's width across",
            },
        )
    })?;
    let mut out = Vec::new();
    for i in 0..=d {
        let mut level: Vec<Hpt> = pts.to_vec();
        for step in 0..d {
            let tau = if step < d - i { lo } else { hi };
            level = level
                .windows(2)
                .map(|w| match w {
                    [(pa, wa), (pb, wb)] => {
                        (*pa * (1.0 - tau) + *pb * tau, wa * (1.0 - tau) + wb * tau)
                    }
                    _ => (Vec3::ZERO, 0.0),
                })
                .collect();
        }
        out.push(level.first().copied().ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "de Casteljau's steps left no point: d steps from d + 1 \
                                  points leave one",
                },
            )
        })?);
    }
    let size = pts
        .iter()
        .fold(0.0_f64, |m, &(p, w)| m.max(p.length()).max(w.abs()));
    let lambda = [lo, hi]
        .iter()
        .fold(1.0_f64, |m, &tau| m.max((1.0 - tau).abs() + tau.abs()));
    let exp = i32::try_from(d).map_err(|_| {
        SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "a Bezier piece's degree does not fit an exponent: the net's pieces are \
                      of the section's degree, a few",
            },
        )
    })?;
    #[allow(clippy::cast_precision_loss)]
    let err = d as f64 * gamma(4) * det::powi(lambda, exp) * size;
    if err.is_finite() {
        Ok((out, err))
    } else {
        Err(SolidError::invalid_input(
            OP,
            "the definition's rows are not finite past the section",
        ))
    }
}

/// `|B - H|` over a piece, from the two patches' control nets (module docs).
///
/// # Errors
///
/// `InvalidInput` where the nets differ in size or a weight is not positive.
pub fn net_distance(b: &[Vec<Hpt>], h: &[Vec<Hpt>]) -> Result<f64> {
    let flat = |n: &[Vec<Hpt>]| -> Vec<Hpt> { n.iter().flatten().copied().collect() };
    let (pb, ph) = (flat(b), flat(h));
    if pb.len() != ph.len() || pb.is_empty() {
        return Err(SolidError::invalid_input(
            OP,
            "the net is not of its definition's degrees",
        ));
    }
    let positive = |p: &[Hpt]| p.iter().all(|&(_, w)| w > 0.0 && w.is_finite());
    if !positive(&pb) || !positive(&ph) {
        return Err(SolidError::invalid_input(
            OP,
            "a weight of the net is not positive",
        ));
    }
    let euclid = |(p, w): Hpt| p * (1.0 / w);
    let c = ph.first().map_or(Vec3::ZERO, |&q| euclid(q));
    let mut d_points = 0.0_f64;
    let mut reach = 0.0_f64;
    for (&x, &y) in pb.iter().zip(&ph) {
        d_points = d_points.max((euclid(x) - euclid(y)).length());
        reach = reach.max((euclid(y) - c).length());
    }
    let mut cross = 0.0_f64;
    for (i, &(_, wi)) in pb.iter().enumerate() {
        let vi = ph.get(i).map_or(f64::NAN, |q| q.1);
        for (j, &(_, wj)) in pb.iter().enumerate() {
            let vj = ph.get(j).map_or(f64::NAN, |q| q.1);
            cross = cross.max((wi * vj - vi * wj).abs());
        }
    }
    let w_min = pb.iter().map(|q| q.1).fold(f64::INFINITY, f64::min);
    let v_min = ph.iter().map(|q| q.1).fold(f64::INFINITY, f64::min);
    let d = d_points + reach * cross / (w_min * v_min);
    if d.is_finite() {
        Ok(d)
    } else {
        Err(SolidError::invalid_input(OP, "the net is not finite"))
    }
}

/// A NURBS surface's derivative bounds `(max |S_u|, max |S_v|)`: degree times the largest
/// control point difference over its knot span, times the square of the weights' ratio
/// for a rational surface (the rational derivative's bound, Farin).
pub fn derivative_bounds(n: &Nurbs) -> (f64, f64) {
    let at = |i: usize, j: usize| -> (Vec3, f64) {
        let q = 4 * (i * n.nv + j);
        let c = |o: usize| n.pw.get(q + o).copied().unwrap_or(f64::NAN);
        let w = c(3);
        (Vec3::new(c(0), c(1), c(2)) * (1.0 / w), w)
    };
    let (mut w_lo, mut w_hi) = (f64::INFINITY, 0.0_f64);
    for i in 0..n.nu {
        for j in 0..n.nv {
            let w = at(i, j).1;
            w_lo = w_lo.min(w);
            w_hi = w_hi.max(w);
        }
    }
    let ratio = (w_hi / w_lo) * (w_hi / w_lo);
    let knot = |kv: &[f64], i: usize| kv.get(i).copied().unwrap_or(f64::NAN);
    #[allow(clippy::cast_precision_loss)]
    let (p, q) = (n.p as f64, n.q as f64);
    let (mut lu, mut lv) = (0.0_f64, 0.0_f64);
    for i in 0..n.nu {
        for j in 0..n.nv {
            if i + 1 < n.nu {
                let span = knot(&n.u, i + n.p + 1) - knot(&n.u, i + 1);
                if span > 0.0 {
                    lu = lu.max(p * (at(i + 1, j).0 - at(i, j).0).length() / span);
                }
            }
            if j + 1 < n.nv {
                let span = knot(&n.v, j + n.q + 1) - knot(&n.v, j + 1);
                if span > 0.0 {
                    lv = lv.max(q * (at(i, j + 1).0 - at(i, j).0).length() / span);
                }
            }
        }
    }
    (lu * ratio, lv * ratio)
}

/// The round's own frame: the centre of its net's control points' box (its certificate,
/// net's distance from its rows and floor are taken in coordinates about it, so they follow
/// the round's size, not where it lies), the rounding of moving the blend there (subtracting
/// the centre rounds each coordinate once, by at most `u |x - c|`, in the net and in the
/// supports, so the net and S move by at most `gamma_1` times the net's size about the
/// centre, divided by the least weight: twice that between them), and its farthest control
/// point from the origin before that move (the coordinate magnitude at which the stored
/// numbers were rounded).
pub fn frame_of(net: &BSplineSurface) -> Result<(Vec3, f64, f64)> {
    let (points, weights, centre) = net_points(net)?;
    let m = points
        .iter()
        .fold(0.0_f64, |a, p| a.max((*p - centre).length()));
    let reach = points.iter().fold(0.0_f64, |a, p| a.max(p.length()));
    let (w_lo, w_hi) = weights
        .iter()
        .fold((f64::INFINITY, 0.0_f64), |(lo, hi), &w| {
            (lo.min(w), hi.max(w))
        });
    Ok((centre, 2.0 * gamma(1) * (w_hi / w_lo) * m, reach))
}

/// A span's Hermite rows ([`NetForm::span`]) as a grid `[i along s][j across]`.
pub fn span_grid(homog: &[Vec3], w: &[f64], ld: usize) -> Vec<Vec<Hpt>> {
    (0..4)
        .map(|i| {
            (0..ld)
                .map(|j| {
                    let at = i * ld + j;
                    (
                        homog.get(at).copied().unwrap_or(Vec3::ZERO),
                        w.get(at).copied().unwrap_or(f64::NAN),
                    )
                })
                .collect()
        })
        .collect()
}

/// How far the net `Build` stores is from the Hermite rows it was made of, span by span
/// (`spans`, each [`NetForm::span`]'s): its control points are the rows divided by their
/// weights and its weights scaled, each rounded, so the net is off the rows by those
/// roundings, which the definition's bound takes in.
///
/// # Errors
///
/// `SM_ERR` where the net is not the spans' (its size); those of [`net_distance`].
pub fn stored_net_distance(
    net: &BSplineSurface,
    spans: &[(Vec<Vec3>, Vec<f64>)],
    ld: usize,
) -> Result<f64> {
    let (nu, nv, stored) = net.control_points()?;
    if nv != ld || nu != 3 * spans.len() + 1 {
        return Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the net is not its spans' size: it is built from those spans, three \
                      rows each and one more, of the section's width",
            },
        ));
    }
    let mut d = 0.0_f64;
    for (k, (h, w)) in spans.iter().enumerate() {
        let b: Vec<Vec<Hpt>> = (0..4)
            .map(|i| {
                (0..ld)
                    .map(|j| {
                        stored
                            .get((3 * k + i) * ld + j)
                            .map_or((Vec3::ZERO, f64::NAN), |c| {
                                (Vec3::new(c.x, c.y, c.z), if c.w == NOW { 1.0 } else { c.w })
                            })
                    })
                    .collect()
            })
            .collect();
        d = d.max(net_distance(&b, &span_grid(h, w, ld))?);
    }
    Ok(d)
}

/// The growth, past the section's `[0, 1]` over `ext`, of a distance from the continued
/// section proved on `[0, 1]` ([`gn_certify_span`]): [`growth`] with `m` twice the
/// section's degree (the rows are of it), `x` the farthest `|2 t - 1|` (`reach`), the
/// section's weight over `[0, 1]` and `ext` ([`section_weight_range`]) and `V = [max,
/// min]` the rows' over `[0, 1]` and over the part past it. `thumbweight` is the G^n
/// section's proved enclosure of its thumbweight (`None` where not yet enclosed).
///
/// # Errors
///
/// `ExtendRefused` where the section's weight vanishes past `[0, 1]`; `InvalidInput` for rows
/// not of the section's degree, a thumbweight not enclosed, a weight of the rows not
/// positive or a growth not finite.
pub fn section_growth(
    order: u32,
    ld: usize,
    reach: f64,
    ext: [f64; 2],
    [v_hi, v_lo]: [f64; 2],
    thumbweight: Option<[f64; 2]>,
) -> Result<f64> {
    let degree = section_degree(order);
    if ld != degree + 1 {
        return Err(SolidError::invalid_input(
            OP,
            "the net's rows are not of its section's degree",
        ));
    }
    let (w_hi, w_lo) = section_weight_range(order, [0.0, 1.0], ext, || {
        thumbweight.ok_or_else(|| {
            SolidError::invalid_input(OP, "the thumbweight is not enclosed over the section")
        })
    })?;
    if !(v_lo > 0.0 && v_hi.is_finite()) {
        return Err(SolidError::invalid_input(
            OP,
            "a weight of the definition's rows past the section is not positive",
        ));
    }
    let g = growth(2 * degree, reach, (w_hi, w_lo), (v_hi, v_lo));
    if g.is_finite() {
        Ok(g)
    } else {
        Err(SolidError::invalid_input(
            OP,
            "the continued section's growth past its range is not finite",
        ))
    }
}

/// Refuses a span between stations `a` and `b` over which a foot crosses a knot line of
/// its face (`face_n`): the construction puts a station there.
///
/// # Errors
///
/// `InvalidInput` naming the crossing.
pub fn refuse_knot_crossing(face_n: [&Nurbs; 2], a: &GnStation, b: &GnStation) -> Result<()> {
    for (f, nf) in face_n.iter().enumerate() {
        for c in 0..2 {
            let q = 2 * f + c;
            let (xa, xb) = (param(a, q, 0, 0), param(b, q, 0, 0));
            if inner_knots(nf, c)
                .iter()
                .any(|&dk| crosses_knot(xa, xb, dk))
            {
                return Err(SolidError::invalid_input(
                    OP,
                    "a foot crosses a face's knot line between two stations",
                ));
            }
        }
    }
    Ok(())
}

/// One span of a definition's net, as [`net_of_definition`] makes it: its homogeneous rows
/// `W P` and weights `W` (4 along s by `ld` across, `[i * ld + j]`, from the lower station
/// to the higher), its certificate and `ld`.
#[derive(Clone)]
pub struct DefinitionSpan {
    pub homog: Vec<Vec3>,
    pub weights: Vec<f64>,
    pub certified: f64,
    pub ld: usize,
    /// The span's two stations, the lower s first.
    pub stations: Vec<GnStation>,
}

/// The stations' s, the spans, the largest certificate, the width across and the stations.
pub type SpansOfDefinition = (
    Vec<f64>,
    Vec<(Vec<Vec3>, Vec<f64>)>,
    f64,
    usize,
    Vec<GnStation>,
);

/// -1, 0 or +1.
pub fn sign(x: f64) -> i32 {
    if x > 0.0 {
        1
    } else if x < 0.0 {
        -1
    } else {
        0
    }
}
