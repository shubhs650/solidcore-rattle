// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A screw-swept wall cut by a cylinder on the screw's axis (not upstream;
//! docs/design/screw-surface-record.md, the addendum): the exact intersection, in closed form.
//!
//! The wall's net turns every profile control point on an exact rational quadratic arc, and at
//! one net parameter across the turns every row turns by the same angle and lifts by the same
//! amount ([`super`]'s module docs: `B - S` is the same for every profile point). So the net's
//! point at `(w, t)` lies exactly as far from the axis as the profile's point `P(w)`. A cylinder of
//! radius `R` on the axis therefore meets the wall where `|P(w)|_axis = R`: at each such `w₀`, the
//! net's whole iso curve `B(w₀, ·)` lies on the cylinder, to the root's accuracy and rounding. The
//! intersection is those iso curves, clipped to the cylinder face's heights; on the wall each is a
//! straight line of its parameters.
//!
//! The cases taken: a screw sweep (live, or its label) longer than a half-turn piece with no radial
//! law (a law moves the profile off its radius as it turns), a cylinder whose axis is the
//! screw's within a thousandth of `tolerance` over the wall's reach, whose face and surface go
//! round the whole turn, and a profile that either crosses the radius inside its spans, each
//! crossing simple and at an angle (straight spans in closed form, curved ones isolated in
//! Bernstein form, [`curve_crossings`]), or stays strictly away from it (certified on the net's
//! own control grid, not on the label's profile). Where that fails, and on a shorter wall, a
//! profile that only touches the radius ([`touch`]): the contact is the one iso curve at its
//! farthest or nearest point, a tangent curve. Anything else is `None`, and the general
//! intersection runs as before.
//!
//! Deviations: none (no upstream counterpart). No recursion; the work is bounded: the roots in
//! closed form per straight span or by at most [`ISOLATION_DEPTH`] halvings per curved one, [`SAMPLES`] evaluations and [`BISECTIONS`] steps per clip, and
//! the seam's samples and bisections per crossing; a miss reads each control point of the net
//! once (rows times spans), with a cancellation check per span.

use super::section_order::{Affine, Flank};
use super::{Motion, ProceduralSweep};
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface::p2::TsectCurveType;

/// Samples along a helix to check that its height runs one way.
const SAMPLES: usize = 256;

/// Bisection steps per crossing: enough to reach the last bit of a parameter.
const BISECTIONS: usize = 128;

/// How far, relative to the radius, a span may be from the conditions of an exact arc
/// ([`on_cylinder`]): rounding of the net's construction and of extracting the iso curve.
pub const ARC_SLACK: f64 = 1e-11;

/// The most a wall laid out in half-turn pieces turns (`Walls::Pieces`: half a turn, the last
/// piece up to an eighth longer), radians, with room for rounding: a wall turning further is a
/// joined one, cut in closed form.
pub const PIECE_TURN: f64 = 0.5625 * std::f64::consts::TAU + 1e-9;

/// The most crossings taken; a profile that crosses the radius more often goes the general way.
const MAX_ROOTS: usize = 8;

pub struct AngularSector {
    pub opposite_end: Vec3,
    pub sense: f64,
    pub width: f64,
}

/// A certified normal-offset wall has a fitted linear profile whose radius
/// is strictly monotone in this class. Prove it on the written controls.
/// A root coincident with an internal knot is still the one crossing: both
/// linear spans agree there. The constructed iso curve is checked separately.
pub fn monotone_crossing(
    profile: &BSplineCurve,
    origin: Point3,
    axis: Vec3,
    radius: f64,
    lo: f64,
    hi: f64,
) -> Result<Option<Vec<f64>>> {
    type Box3 = [Ivl; 3];
    let c = profile.canonical()?;
    if c.degree != 1
        || c.control_points.len() != c.knots.len()
        || !c.weights.is_empty()
        || !(lo < hi)
    {
        return Ok(None);
    }
    let box_point = |p: Vec3| [Ivl::from(p.x), Ivl::from(p.y), Ivl::from(p.z)];
    let subtract = |[a, b, c]: Box3, [x, y, z]: Box3| [a - x, b - y, c - z];
    let dot = |[a, b, c]: Box3, [x, y, z]: Box3| a * x + b * y + c * z;
    let k = box_point(axis);
    let o = box_point(origin);
    let radial = |p: Point3| {
        let v = subtract(box_point(p), o);
        let height = dot(v, k);
        subtract(v, k.map(|d| d * height))
    };
    let mut sense = 0.0;
    for span in c.control_points.windows(2) {
        let [a, b] = *span else { continue };
        let (a, b) = (radial(a), radial(b));
        let direction = subtract(b, a);
        let derivatives = [dot(a, direction), dot(b, direction)];
        let sign = if derivatives.iter().all(|e| e.lo > 0.0) {
            1.0
        } else if derivatives.iter().all(|e| e.hi < 0.0) {
            -1.0
        } else {
            return Ok(None);
        };
        if sense != 0.0 && sense != sign {
            return Ok(None);
        }
        sense = sign;
    }
    let gap = |w: f64| -> Result<f64> {
        let q = profile.evaluate_point(w)? - origin;
        Ok((q - axis * q.dot(axis)).length() - radius)
    };
    if !(sense * gap(lo)? < 0.0 && sense * gap(hi)? > 0.0) {
        return Ok(None);
    }
    let (mut a, mut b) = (lo, hi);
    for _ in 0..BISECTIONS {
        let mid = 0.5 * a + 0.5 * b;
        if !(a < mid && mid < b) {
            break;
        }
        if sense * gap(mid)? <= 0.0 {
            a = mid;
        } else {
            b = mid;
        }
    }
    let crossing = if gap(a)?.abs() < gap(b)?.abs() { a } else { b };
    Ok((lo < crossing && crossing < hi).then(|| vec![crossing]))
}

/// The profile parameters in `[lo, hi]` where a profile of straight spans (degree 1) crosses
/// the cylinder of `radius` about the axis through `origin` along `axis`, in closed form: on a span
/// from `A` to `B`, with `a`, `d` the radial parts of `A − origin` and `B − A`, the crossings of
/// `|a + d s| = radius` are the roots of `|d|² s² + 2 a·d s + |a|² − radius² = 0` in `s ∈ [0, 1]`.
/// `None` (take the general way) for a profile of another degree; for a root at a span's end or
/// within `tolerance` of the stretch's ends, where a vertex or a face's edge meets the radius; for a
/// double root or one where the profile meets the radius at less than a thousandth of a radian
/// (a tangent or near-tangent contact); or for more than [`MAX_ROOTS`] crossings.
///
/// # Errors
///
/// Those of reading the profile.
pub fn line_crossings(
    profile: &BSplineCurve,
    origin: Point3,
    axis: Vec3,
    radius: f64,
    lo: f64,
    hi: f64,
    tolerance: f64,
) -> Result<Option<Vec<f64>>> {
    let c = profile.canonical()?;
    // one control point per unique knot: every inner knot single, so span i runs between
    // knots i and i + 1
    if c.degree != 1
        || c.control_points.len() != c.knots.len()
        || !c.weights.iter().all(|&w| w == 1.0)
        || !(lo < hi)
    {
        return Ok(None);
    }
    let radial = |v: Vec3| v - axis * v.dot(axis);
    let mut roots = Vec::new();
    for (i, pair) in c.control_points.windows(2).enumerate() {
        let [pa, pb] = *pair else {
            continue;
        };
        let (Some(&k0), Some(&k1)) = (c.knots.get(i), c.knots.get(i + 1)) else {
            return Ok(None);
        };
        let a = radial(pa - origin);
        let d = radial(pb - pa);
        let (qa, qb, qc) = (d.dot(d), 2.0 * a.dot(d), a.dot(a) - radius * radius);
        let length = d.length();
        if !(qa > 0.0) {
            // a span along the axis: on the radius everywhere or nowhere
            if (a.length() - radius).abs() <= tolerance {
                return Ok(None);
            }
            continue;
        }
        let disc = qb * qb - 4.0 * qa * qc;
        if !disc.is_finite() {
            return Ok(None);
        }
        // tangent or nearly: the radius touches the span (its foot within tolerance of it)
        let closest = (a - d * (a.dot(d) / qa)).length();
        if (closest - radius).abs() <= tolerance {
            return Ok(None);
        }
        if disc <= 0.0 {
            continue;
        }
        let root = disc.sqrt();
        // the two roots without cancellation
        let q = -0.5 * (qb + qb.signum() * root);
        for s in [q / qa, qc / q] {
            if !s.is_finite() {
                continue;
            }
            let reach = tolerance / length;
            if s < -reach || s > 1.0 + reach {
                continue;
            }
            if s <= reach || s >= 1.0 - reach {
                // at the profile's own end, within the tolerance of the radius: the crossing is
                // that end, whose iso curve is the wall's edge (a vertex on the cylinder);
                // anywhere else a span's end on the radius goes the general way
                let end = if s <= reach { k0 } else { k1 };
                let at = if s <= reach { a } else { a + d };
                let near = |x: f64| (end - x).abs() <= 8.0 * f64::EPSILON * (1.0 + x.abs());
                if (at.length() - radius).abs() <= tolerance && (near(lo) || near(hi)) {
                    roots.push(if near(lo) { lo } else { hi });
                    continue;
                }
                return Ok(None);
            }
            let w = k0 + (k1 - k0) * s;
            if w <= lo + tolerance || w >= hi - tolerance {
                if w > lo - tolerance && w < hi + tolerance {
                    return Ok(None);
                }
                continue;
            }
            // the profile's angle with the radius there: a grazing crossing goes the general way
            let at = a + d * s;
            let sine = (at.dot(d) / (at.length() * length)).abs();
            if !(sine > 1e-3) {
                return Ok(None);
            }
            roots.push(w);
        }
    }
    if roots.len() > MAX_ROOTS {
        return Ok(None);
    }
    roots.sort_by(f64::total_cmp);
    roots.dedup();
    Ok(Some(roots))
}

/// Subdivisions of a Bézier piece's `[0, 1]` before a crossing that is not yet isolated is taken
/// for a touch: a span `2^-48` of the piece, far below any profile the radius crosses at an angle.
const ISOLATION_DEPTH: u32 = 48;

/// One Bézier piece of a profile, over its parameters `[k0, k1]`: the Bernstein coefficients over
/// `[0, 1]` of `f(s) = |X⊥(s) - W(s) o⊥|² - R² W(s)²` ([`curve_crossings`]) and of `W`.
pub struct RadiusPiece {
    k0: f64,
    k1: f64,
    coefficients: Vec<Ivl>,
    weights: Vec<Ivl>,
}

/// The pieces of `profile` over `range` ([`RadiusPiece`]); `None` where it has none to read.
///
/// # Errors
///
/// Those of reading the profile.
fn radius_pieces(
    profile: &BSplineCurve,
    origin: Point3,
    axis: Vec3,
    radius: f64,
    [lo, hi]: [f64; 2],
) -> Result<Option<Vec<RadiusPiece>>> {
    let c = profile.canonical()?;
    if !(lo < hi) || c.knots.len() != c.knot_multiplicities.len() {
        return Ok(None);
    }
    let mut knots = Vec::new();
    for (&u, &m) in c.knots.iter().zip(&c.knot_multiplicities) {
        knots.extend(std::iter::repeat_n(u, m));
    }
    let mut ctrl = Vec::new();
    for (i, q) in c.control_points.iter().enumerate() {
        let w = c.weights.get(i).copied().unwrap_or(1.0);
        ctrl.push([q.x * w, q.y * w, q.z * w, w]);
    }
    let Some(spans) = crate::eval::query::bezier_spans(&knots, &ctrl, [lo, hi]) else {
        return Ok(None);
    };
    let (ax, ox) = (
        [Ivl::from(axis.x), Ivl::from(axis.y), Ivl::from(axis.z)],
        [
            Ivl::from(origin.x),
            Ivl::from(origin.y),
            Ivl::from(origin.z),
        ],
    );
    let r2 = Ivl::from(radius) * Ivl::from(radius);
    let mut pieces = Vec::new();
    for ([k0, k1], piece) in spans {
        let degree = piece.len().saturating_sub(1);
        if degree == 0 || !(k0 < k1) {
            return Ok(None);
        }
        // each control point's radial part, relative to the axis, homogeneous: X - W o, less its
        // part along the axis
        let radial: Vec<([Ivl; 3], Ivl)> = piece
            .iter()
            .map(|h| {
                let w = Ivl::from(h[3]);
                let v = [
                    Ivl::from(h[0]) - w * ox[0],
                    Ivl::from(h[1]) - w * ox[1],
                    Ivl::from(h[2]) - w * ox[2],
                ];
                let along = v[0] * ax[0] + v[1] * ax[1] + v[2] * ax[2];
                (
                    [
                        v[0] - along * ax[0],
                        v[1] - along * ax[1],
                        v[2] - along * ax[2],
                    ],
                    w,
                )
            })
            .collect();
        // f's Bernstein coefficients, degree 2p: c_k = sum_{i+j=k} C(p,i) C(p,j) / C(2p,k) a_i.b_j
        let binomial = |n: usize, k: usize| -> f64 {
            (0..k).fold(1.0, |acc, j| acc * (n - j) as f64 / (j + 1) as f64)
        };
        let mut coefficients = vec![Ivl::from(0.0); 2 * degree + 1];
        for (i, (vi, wi)) in radial.iter().enumerate() {
            for (j, (vj, wj)) in radial.iter().enumerate() {
                let scale = Ivl::from(binomial(degree, i)) * Ivl::from(binomial(degree, j))
                    / Ivl::from(binomial(2 * degree, i + j));
                let term = vi[0] * vj[0] + vi[1] * vj[1] + vi[2] * vj[2] - r2 * *wi * *wj;
                if let Some(slot) = coefficients.get_mut(i + j) {
                    *slot = *slot + scale * term;
                }
            }
        }
        // the weight's Bernstein coefficients, degree p, for [`within_radius`]
        let weights: Vec<Ivl> = radial.iter().map(|(_, w)| *w).collect();
        pieces.push(RadiusPiece {
            k0,
            k1,
            coefficients,
            weights,
        });
    }
    Ok(Some(pieces))
}

/// The sign every coefficient of `v` has, 0 where they have not one strict sign.
fn strict(v: &[Ivl]) -> f64 {
    if v.iter().all(|x| x.lo > 0.0) {
        1.0
    } else if v.iter().all(|x| x.hi < 0.0) {
        -1.0
    } else {
        0.0
    }
}

/// The Bernstein coefficients of the two halves of `[0, 1]`.
fn halve(v: &[Ivl]) -> (Vec<Ivl>, Vec<Ivl>) {
    let mut row = v.to_vec();
    let (mut left, mut right) = (Vec::new(), Vec::new());
    let half = Ivl::from(0.5);
    while let (Some(&first), Some(&last)) = (row.first(), row.last()) {
        left.push(first);
        right.push(last);
        row = row
            .iter()
            .zip(row.iter().skip(1))
            .map(|(a, b)| (*a + *b) * half)
            .collect();
    }
    right.reverse();
    (left, right)
}

/// Whether a stretch with coefficients `v` of `f` and `w` of `W` ([`RadiusPiece`]) lies within
/// `tolerance` of the radius: its distance from it is within `|f| / (W² R)`, for
/// `f = W² (d² - R²)` and `d + R >= R`, and Bernstein coefficients enclose `f` and `W`.
fn within_radius(v: &[Ivl], w: &[Ivl], radius: f64, tolerance: f64) -> bool {
    let f = v
        .iter()
        .fold(0.0_f64, |m, x| m.max(x.lo.abs()).max(x.hi.abs()));
    let w_min = w.iter().fold(f64::INFINITY, |m, x| m.min(x.lo));
    w_min > 0.0
        && (Ivl::from(f) / (Ivl::from(w_min) * Ivl::from(w_min) * Ivl::from(radius))).hi
            <= tolerance
}

/// Whether a stretch with coefficients `v` of `f`, all of one strict sign, and `w` of `W`
/// ([`RadiusPiece`]) stays farther than `distance` from the radius: `|d² - R²| = |f| / W²` is over
/// `2 R distance + distance²` there.
fn clear_of_radius(v: &[Ivl], w: &[Ivl], radius: f64, distance: f64) -> bool {
    let f = v
        .iter()
        .fold(f64::INFINITY, |m, x| m.min(x.lo.abs()).min(x.hi.abs()));
    let w_max = w.iter().fold(0.0_f64, |m, x| m.max(x.hi));
    let (r, t, w) = (Ivl::from(radius), Ivl::from(distance), Ivl::from(w_max));
    f > ((Ivl::from(2.0) * r * t + t * t) * w * w).hi
}

/// The profile parameter in `(lo, hi)` where the profile touches the cylinder of `radius` about
/// the axis through `origin` along `axis` and stays on one side of it (a round wire whose outermost
/// point is on a rod's surface, #36481); `None` where it does anything else.
///
/// Every stretch of the profile is shown to be on one side of the radius and clear of it by a
/// quarter of `tolerance` ([`clear_of_radius`]), or within `tolerance` of it ([`within_radius`]):
/// it is halved until it is one of them, so a profile that stops just short of the radius is not
/// passed over. The latter must join to one band
/// inside the profile, no wider than a contact's: the profile is on the same side before it and
/// after it, and its distance from the axis turns once in it, at right angles to the radius
/// (within a thousandth of a radian), and bends away from it on both sides. The touch is that turn,
/// found by bisection.
///
/// # Errors
///
/// Those of reading the profile.
pub fn touch(
    profile: &BSplineCurve,
    origin: Point3,
    axis: Vec3,
    radius: f64,
    lo: f64,
    hi: f64,
    tolerance: f64,
) -> Result<Option<f64>> {
    let Some(pieces) = radius_pieces(profile, origin, axis, radius, [lo, hi])? else {
        return Ok(None);
    };
    // the band's parameters, and the side of the profile everywhere else
    let mut band: Option<(f64, f64)> = None;
    let mut side = 0.0;
    for piece in pieces {
        let at = |s: f64| {
            if s == 1.0 {
                piece.k1
            } else {
                piece.k0 + (piece.k1 - piece.k0) * s
            }
        };
        let mut stack = vec![(0.0_f64, 1.0_f64, piece.coefficients, piece.weights, 0_u32)];
        // (the first half is taken first, so the stretches come in order)
        while let Some((s0, s1, v, w, depth)) = stack.pop() {
            let sign = strict(&v);
            if within_radius(&v, &w, radius, tolerance) {
                match band.as_mut() {
                    None => band = Some((at(s0), at(s1))),
                    Some(b) if b.1 == at(s0) => b.1 = at(s1),
                    Some(_) => return Ok(None),
                }
                continue;
            }
            if sign != 0.0 && clear_of_radius(&v, &w, radius, 0.25 * tolerance) {
                if side != 0.0 && side != sign {
                    return Ok(None);
                }
                side = sign;
                continue;
            }
            let mid = 0.5 * (s0 + s1);
            if depth >= ISOLATION_DEPTH || !(s0 < mid && mid < s1) {
                return Ok(None);
            }
            let (left, right) = halve(&v);
            let (w_left, w_right) = halve(&w);
            stack.push((mid, s1, right, w_right, depth + 1));
            stack.push((s0, mid, left, w_left, depth + 1));
        }
    }
    let Some((mut a, mut b)) = band else {
        return Ok(None);
    };
    if side == 0.0 || !(a > lo + tolerance && b < hi - tolerance) {
        return Ok(None);
    }
    // the profile's angle with the circle of its radius: the rate its distance grows at
    let rate = |w: f64| -> Result<Option<f64>> {
        let d = profile.evaluate(w, 1, true, false)?;
        let (Some(&p), Some(&t)) = (d.first(), d.get(1)) else {
            return Ok(None);
        };
        let at = (p - origin) - axis * (p - origin).dot(axis);
        // (over the whole tangent: a profile in a plane through the axis runs along it at the touch)
        let sine = at.dot(t) / (at.length() * t.length());
        Ok(sine.is_finite().then_some(sine))
    };
    // outside the radius it comes nearer and leaves; inside it, the other way round
    let (Some(before), Some(after)) = (rate(a)?, rate(b)?) else {
        return Ok(None);
    };
    if !(side * before < 0.0 && side * after > 0.0) {
        return Ok(None);
    }
    let ends = [(a, before), (b, after)];
    for _ in 0..BISECTIONS {
        let mid = 0.5 * a + 0.5 * b;
        if !(a < mid && mid < b) {
            break;
        }
        let Some(at_mid) = rate(mid)? else {
            return Ok(None);
        };
        if side * at_mid < 0.0 {
            a = mid;
        } else {
            b = mid;
        }
    }
    let w = 0.5 * a + 0.5 * b;
    if rate(w)?.is_none_or(|sine| sine.abs() > 1e-3) {
        return Ok(None);
    }
    // half way out the profile has turned from the radius half as far as at the band's end: a
    // stretch that lies along the radius has not, and is a strip the surfaces share, no touch
    for (end, turned) in ends {
        let Some(half) = rate(0.5 * w + 0.5 * end)? else {
            return Ok(None);
        };
        if !(half / turned >= 0.25) {
            return Ok(None);
        }
    }
    Ok(Some(w))
}

/// [`line_crossings`] for a profile of any degree (a fitted flank, an arc): where its distance
/// from the axis is `radius`, each crossing certified simple, or `None` where one is not (a
/// touch, a crossing at a span's end or within `tolerance` of `[lo, hi]`'s ends, or one at a
/// grazing angle), so the general intersection runs.
///
/// On each Bézier piece (homogeneous `X(s)`, weight `W(s)`, `s` in `[0, 1]`) the crossings are
/// the roots of `f(s) = |X⊥(s) - W(s) o⊥|² - R² W(s)²`, a polynomial of twice the degree, formed
/// in Bernstein form with rounded intervals. A stretch of `[0, 1]` whose coefficients hold one
/// strict sign holds no root (Bernstein coefficients enclose the polynomial); one whose
/// derivative's coefficients hold one strict sign and whose end values hold strictly opposite
/// signs holds exactly one, a simple root. Anything else is halved, down to
/// [`ISOLATION_DEPTH`]; a stretch still unresolved there is a touch, and the whole is `None`.
/// Each isolated root is then found to the last bit on the profile's own distance by bisection.
pub fn curve_crossings(
    profile: &BSplineCurve,
    origin: Point3,
    axis: Vec3,
    radius: f64,
    lo: f64,
    hi: f64,
    tolerance: f64,
) -> Result<Option<Vec<f64>>> {
    let Some(pieces) = radius_pieces(profile, origin, axis, radius, [lo, hi])? else {
        return Ok(None);
    };
    let gap = |w: f64| -> Result<f64> {
        let q = profile.evaluate_point(w)? - origin;
        Ok((q - axis * q.dot(axis)).length() - radius)
    };
    let mut roots = Vec::new();
    for RadiusPiece {
        k0,
        k1,
        coefficients,
        weights,
    } in pieces
    {
        let within_tolerance =
            |v: &[Ivl], w: &[Ivl]| -> bool { within_radius(v, w, radius, tolerance) };
        let first_piece = k0 <= lo;
        let last_piece = k1 >= hi;
        // the stretches of [0, 1], each with its coefficients, its weight's, and its depth
        let mut stack = vec![(0.0_f64, 1.0_f64, coefficients, weights, 0_u32)];
        let mut isolated: Vec<(f64, f64, f64)> = Vec::new();
        let mut bands: Vec<(f64, f64)> = Vec::new();
        while let Some((s0, s1, v, w, depth)) = stack.pop() {
            if strict(&v) != 0.0 {
                continue;
            }
            // a stretch at an end of the profile that lies within the tolerance of the radius: the
            // profile runs along the cylinder there (a vertex on the radius, a flank leaving it
            // square), a band whatever it crosses inside it; a band within the profile counts only
            // where it joins one at an end (below)
            let at_end = (first_piece && s0 == 0.0) || (last_piece && s1 == 1.0);
            if at_end && within_tolerance(&v, &w) {
                bands.push((s0, s1));
                continue;
            }
            let derivative: Vec<Ivl> = v
                .iter()
                .zip(v.iter().skip(1))
                .map(|(a, b)| *b - *a)
                .collect();
            let (Some(&f0), Some(&f1)) = (v.first(), v.last()) else {
                return Ok(None);
            };
            let ends = (strict(&[f0]), strict(&[f1]));
            if strict(&derivative) != 0.0 && ends.0 != 0.0 && ends.1 == -ends.0 {
                isolated.push((s0, s1, ends.0));
                continue;
            }
            if within_tolerance(&v, &w) {
                bands.push((s0, s1));
                continue;
            }
            let mid = 0.5 * (s0 + s1);
            if depth >= ISOLATION_DEPTH || !(s0 < mid && mid < s1) {
                return Ok(None);
            }
            let (left, right) = halve(&v);
            let (w_left, w_right) = halve(&w);
            stack.push((mid, s1, right, w_right, depth + 1));
            stack.push((s0, mid, left, w_left, depth + 1));
        }
        // the bands, joined where they meet: each must reach an end of the profile, where the
        // profile's end is the crossing (its iso curve, the wall's own edge, lies within the
        // tolerance of the cylinder); a band inside the profile is a touch, and the whole goes
        // the general way
        bands.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut joined: Vec<(f64, f64)> = Vec::new();
        for (s0, s1) in bands {
            match joined.last_mut() {
                Some(last) if last.1 == s0 => last.1 = s1,
                _ => joined.push((s0, s1)),
            }
        }
        for (s0, s1) in joined {
            // a band over a whole piece: the profile may lie on the radius (the wall on the
            // cylinder, a coincident region, not a crossing), so the whole goes the general way
            if s0 == 0.0 && s1 == 1.0 {
                return Ok(None);
            }
            if first_piece && s0 == 0.0 {
                roots.push(lo);
            } else if last_piece && s1 == 1.0 {
                roots.push(hi);
            } else {
                return Ok(None);
            }
        }
        for (s0, s1, sign) in isolated {
            let (mut a, mut b) = (k0 + (k1 - k0) * s0, k0 + (k1 - k0) * s1);
            if s0 == 0.0 {
                a = k0;
            }
            if s1 == 1.0 {
                b = k1;
            }
            // `sign` is f's sign at the stretch's start: the distance less the radius has it too
            for _ in 0..BISECTIONS {
                let mid = 0.5 * a + 0.5 * b;
                if !(a < mid && mid < b) {
                    break;
                }
                if sign * gap(mid)? > 0.0 {
                    a = mid;
                } else {
                    b = mid;
                }
            }
            let w = 0.5 * a + 0.5 * b;
            if w <= lo + tolerance || w >= hi - tolerance {
                if w > lo - tolerance && w < hi + tolerance {
                    return Ok(None);
                }
                continue;
            }
            // the profile's angle with the radius there: a grazing crossing goes the general way
            let d = profile.evaluate(w, 1, true, false)?;
            let (Some(&p), Some(&t)) = (d.first(), d.get(1)) else {
                return Ok(None);
            };
            let at = (p - origin) - axis * (p - origin).dot(axis);
            let along = t - axis * t.dot(axis);
            let sine = (at.dot(along) / (at.length() * along.length())).abs();
            if !(sine > 1e-3) {
                return Ok(None);
            }
            roots.push(w);
        }
    }
    if roots.len() > MAX_ROOTS {
        return Ok(None);
    }
    roots.sort_by(f64::total_cmp);
    roots.dedup();
    Ok(Some(roots))
}

/// The parameters in `[lo, hi]` where `height` lies within `[h_lo, h_hi]`, when that is one
/// interval and `height` runs one way over `[lo, hi]` (checked at [`SAMPLES`] samples); `None`
/// when no stretch lies within or the height does not run one way.
pub fn clip(
    height: &dyn Fn(f64) -> Result<f64>,
    lo: f64,
    hi: f64,
    h_lo: f64,
    h_hi: f64,
) -> Result<Option<(f64, f64)>> {
    let at = |i: usize| {
        if i == SAMPLES {
            hi
        } else {
            lo + (hi - lo) * (i as f64) / (SAMPLES as f64)
        }
    };
    let mut values = Vec::new();
    for i in 0..=SAMPLES {
        values.push(height(at(i))?);
    }
    let rising = values.windows(2).all(|w| matches!(w, [a, b] if a < b));
    let falling = values.windows(2).all(|w| matches!(w, [a, b] if a > b));
    if !(rising || falling) {
        return Ok(None);
    }
    // The parameter where the height reaches `h`, by bisection between `a` and `b`.
    let reach = |h: f64| -> Result<f64> {
        let (mut a, mut b) = (lo, hi);
        for _ in 0..BISECTIONS {
            let mid = 0.5 * (a + b);
            if !(a < mid && mid < b) {
                break;
            }
            let below = height(mid)? < h;
            if below == rising {
                a = mid;
            } else {
                b = mid;
            }
        }
        Ok(0.5 * (a + b))
    };
    let (Some(&first), Some(&last)) = (values.first(), values.last()) else {
        return Ok(None);
    };
    let (lowest, highest) = if rising { (first, last) } else { (last, first) };
    if highest <= h_lo || lowest >= h_hi {
        return Ok(None);
    }
    let start = if lowest < h_lo {
        Some(reach(h_lo)?)
    } else {
        None
    };
    let end = if highest > h_hi {
        Some(reach(h_hi)?)
    } else {
        None
    };
    let (q0, q1) = if rising {
        (start.unwrap_or(lo), end.unwrap_or(hi))
    } else {
        (end.unwrap_or(lo), start.unwrap_or(hi))
    };
    Ok((q0 < q1).then_some((q0, q1)))
}

/// How far `curve` lies from the cylinder of `radius` about the axis through `origin` along the
/// unit `axis`, when its projection onto the plane square to the axis is a chain of exact circular
/// arcs about the axis: degree 2, each Bézier span `(q0, q1, q2)` with weights `(w0, w1, w2)` having
/// its ends at `radius`, its middle point where the end tangents meet (`q0 · (q1 − q0) = 0`,
/// `q2 · (q1 − q2) = 0`) and `w1² / (w0 w2) = (1 + cos θ) / 2`, `θ` the arc's angle (the conditions of
/// a rational quadratic circle). Each holds to [`ARC_SLACK`] of the radius; the answer is the
/// largest end's distance from the radius. `None` for a curve of another form.
///
/// # Errors
///
/// Those of reading the curve.
pub fn on_cylinder(
    curve: &BSplineCurve,
    origin: Point3,
    axis: Vec3,
    radius: f64,
) -> Result<Option<f64>> {
    let c = curve.canonical()?;
    let n = c.control_points.len();
    let inner_double = c
        .knot_multiplicities
        .iter()
        .skip(1)
        .take(c.knot_multiplicities.len().saturating_sub(2))
        .all(|&m| m >= 2);
    if c.degree != 2 || n < 3 || n % 2 == 0 || !inner_double {
        return Ok(None);
    }
    let weight = |i: usize| -> f64 {
        if c.weights.is_empty() {
            1.0
        } else {
            c.weights.get(i).copied().unwrap_or(f64::NAN)
        }
    };
    let radial = |i: usize| -> Option<Vec3> {
        let q = *c.control_points.get(i)? - origin;
        Some(q - axis * q.dot(axis))
    };
    let slack = ARC_SLACK * radius;
    let mut worst = 0.0_f64;
    for s in 0..(n - 1) / 2 {
        let (Some(q0), Some(q1), Some(q2)) = (radial(2 * s), radial(2 * s + 1), radial(2 * s + 2))
        else {
            return Ok(None);
        };
        let (w0, w1, w2) = (weight(2 * s), weight(2 * s + 1), weight(2 * s + 2));
        let ends = (q0.length() - radius)
            .abs()
            .max((q2.length() - radius).abs());
        let tangents = (q0.dot(q1 - q0).abs() / radius).max(q2.dot(q1 - q2).abs() / radius);
        let cos = q0.dot(q2) / (radius * radius);
        let weights = (w1 * w1 / (w0 * w2) - 0.5 * (1.0 + cos)).abs() * radius;
        if !(ends <= slack
            && tangents <= slack
            && weights <= slack
            && w0 > 0.0
            && w1 > 0.0
            && w2 > 0.0
            && cos > 0.0)
        {
            return Ok(None);
        }
        worst = worst.max(ends);
    }
    Ok(Some(worst))
}

/// The parameters in `(lo, hi)` where `angle` (in `(-pi, pi]`) wraps through `pi`, the
/// cylinder's seam: found between `samples` samples, where the angle jumps by more than a half
/// turn, by bisection on the side it is continuous with. `None` for a step of more than a
/// quarter turn between samples that is not a wrap (the samples are too few to follow it).
pub fn seam_cuts(
    angle: &dyn Fn(f64) -> Result<f64>,
    lo: f64,
    hi: f64,
    samples: usize,
) -> Result<Option<Vec<f64>>> {
    use std::f64::consts::{FRAC_PI_2, PI};
    let at = |i: usize| {
        if i == samples {
            hi
        } else {
            lo + (hi - lo) * (i as f64) / (samples as f64)
        }
    };
    let mut cuts = Vec::new();
    let mut previous = angle(lo)?;
    for i in 1..=samples {
        let current = angle(at(i))?;
        let step = current - previous;
        if step.abs() > PI {
            let (mut a, mut b, fa) = (at(i - 1), at(i), previous);
            for _ in 0..BISECTIONS {
                let mid = 0.5 * (a + b);
                if !(a < mid && mid < b) {
                    break;
                }
                if (angle(mid)? - fa).abs() < PI {
                    a = mid;
                } else {
                    b = mid;
                }
            }
            cuts.push(0.5 * (a + b));
        } else if step.abs() > FRAC_PI_2 {
            return Ok(None);
        }
        previous = current;
    }
    Ok(Some(cuts))
}
