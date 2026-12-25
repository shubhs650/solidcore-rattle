// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Not upstream: fitting an intersection edge's ends to its proto vertices before
//! `SmEdgeDefinition::Imprint` makes the edge (the SolidCraft fork's changes).
//!
//! A cylinder minus a screw-swept thread groove crosses the shaft's rim at a grazing angle
//! (3 degrees for an M33x3.5 external or an M10x1.5 internal thread), so where the groove
//! flank's curve meets the rim is only known along the rim to the tolerance over the
//! angle's sine. The proto vertex there comes from another intersection and lies a few
//! tolerances off the flank/end-face curve's end: inside the curve (the edge then runs
//! past its vertex along the rim, "Face has partially Coincident Edges", `SmFace` test #34,
//! tangency-labs/solidcore#435) or past it (the edge stops short, and the gap goes into
//! the vertex tolerance, #410).
//!
//! | Rust | Fork |
//! |------|------|
//! | [`ProtoTopologyManager::fit_edge_def_ends_to_proto_vertices`] | the block at the top of `SmEdgeDefinition::Imprint` (tangency-labs/smlib b43876f, a8caccd, ffaf4e8) |
//! | `trim_end_to_proto_vertex` | b43876f: `Imprint` moves an interval end to the curve's point nearest its proto vertex |
//! | `extend_end_to_proto_vertex` | a8caccd: `SmEdgeDefinition::ExtendEndToProtoVertex` |
//! | `extended_curve` | a8caccd: `sm_CreateExactlyExtendedCurve` |
//! | `analytic_of_continued_nurb` | bec8a0b: `sm_AnalyticOfContinuedNurb` |
//! | `ieee_remainder` (private) | `std::remainder` |
//!
//! Deviations: the fork's `GetOwner() != NULL` checks have no counterpart (curves live in
//! the owner's store behind handles, none of them owned by an edge yet); replaced curves
//! stay in that store, as the curves `ProtoTopologyManager::proto_edge_split` replaces do.
//! WR-452 (trim) and WR-453 (extend) are always on (upstream has neither; the WR-453
//! flag `imprint_extends_edge_to_proto_vertex` was retired by #14246); both carry the fork's
//! correction ffaf4e8 (WR-498, #1480, #470): an end goes to its proto vertex's position
//! only when the proto vertex is one vertex in each B-rep.
//! The fork's `sm_CreateExactlyExtendedCurve` (a8caccd) continues any `SmBSplineCurve`
//! kind and makes the analytic ones plain B-splines; `extended_curve` continues a plain
//! B-spline only. Its correction bec8a0b (WR-601) continues a line, circle or ellipse as
//! that kind and no other analytic kind, so the port is the fork at bec8a0b.

#![allow(clippy::neg_cmp_op_on_partial_ord)]use crate::methods::*;
 // the fork's NaN-safe tests

use super::dangling;
use super::ignore_soft;
use super::EdgeDefId;
use super::{ProtoVertexId, Result};
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{Failure, Reason, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::are_same;
use crate::intersect::point_class::{ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::surface::p4::NoObject;

pub const OP: &str = "topology::proto_topology::p2::imprint_ends";

/// Continued 3d/UV curves and extended interval computed by
/// `plan_extend_end_to_proto_vertex`.
pub struct PlannedExtension {
    pub curve_3d: Curve,
    pub uv_curves: [Option<Curve>; 2],
    pub interval: Extent1d,
}

/// How far ahead of a curve's end, as a fraction of the interval, a proto vertex may lie
/// for the curve to be continued to it.
pub const MAX_EXTENSION_FRACTION: f64 = 0.05;

/// Not upstream (#3062): a quadric's equation about a point `o`, `f(x) = y.M.y + 2 m.y + c`
/// with `y = x - o`, and how a bound of `|f|` bounds the distance from the surface
/// ([`QuadricKind`]).
struct Quadric {
    o: Vec3,
    m: [[f64; 3]; 3],
    lin: Vec3,
    c: f64,
    kind: QuadricKind,
}

/// A quadric's kind, for its distance bound: a plane's `|f|` (its normal unit); a sphere's
/// and a cylinder's or cone's from `f = (d - R)(d + R)`, `d` the distance from the centre or
/// the axis and `R` the radius (a cone's least along the span), by [`radial_off`], a cone's
/// then over `sqrt(1 + tan^2)`, as its surface is that far from a point `d - R` off it
/// radially.
pub enum QuadricKind {
    Plane,
    Sphere {
        radius: f64,
    },
    Cone {
        axis: Vec3,
        radius: f64,
        tan_angle: f64,
    },
}

/// The quadric of a plane, cylinder, cone or sphere; `None` for any other surface.
fn quadric_of(surface: &crate::surface::surface::Surface) -> Option<Quadric> {
    use crate::surface::implicit::{AnalyticSupport, Implicit};
    Some(match AnalyticSupport::of(surface)?.implicit() {
        Implicit::Plane { origin, normal } => Quadric {
            o: origin,
            m: [[0.0; 3]; 3],
            lin: normal * 0.5,
            c: 0.0,
            kind: QuadricKind::Plane,
        },
        Implicit::Sphere { centre, radius } => Quadric {
            o: centre,
            m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            lin: Vec3::ZERO,
            c: -radius * radius,
            kind: QuadricKind::Sphere { radius },
        },
        // |y|^2 - (y.a)^2 - (r + t y.a)^2
        Implicit::Cone {
            origin,
            axis,
            radius,
            tan_angle,
        } => {
            let a = [axis.x, axis.y, axis.z];
            let s = 1.0 + tan_angle * tan_angle;
            let mut m = [[0.0; 3]; 3];
            for (row, ai) in m.iter_mut().zip(a) {
                for (x, aj) in row.iter_mut().zip(a) {
                    *x = -s * ai * aj;
                }
            }
            for (i, row) in m.iter_mut().enumerate() {
                if let Some(x) = row.get_mut(i) {
                    *x += 1.0;
                }
            }
            Quadric {
                o: origin,
                m,
                lin: axis * (-radius * tan_angle),
                c: -radius * radius,
                kind: QuadricKind::Cone {
                    axis,
                    radius,
                    tan_angle,
                },
            }
        }
        Implicit::Torus { .. } => return None,
    })
}

/// `C(n, k)`.
fn binomial(n: usize, k: usize) -> f64 {
    let mut r = 1.0_f64;
    for i in 0..k {
        #[allow(clippy::cast_precision_loss)]
        let f = (n - i) as f64 / (i + 1) as f64;
        r *= f;
    }
    r
}

/// The product of two polynomials in Bernstein form over `[0, 1]`, of degrees
/// `a.len() - 1` and `b.len() - 1`.
fn bernstein_product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let (p, q) = (a.len().saturating_sub(1), b.len().saturating_sub(1));
    let mut c = vec![0.0; p + q + 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            if let Some(slot) = c.get_mut(i + j) {
                *slot += binomial(p, i) * binomial(q, j) / binomial(p + q, i + j) * x * y;
            }
        }
    }
    c
}

/// De Casteljau's split of homogeneous control points at `u`: the part over `[u, 1]` when
/// `upper`, else over `[0, u]`.
fn de_casteljau(pts: &[[f64; 4]], u: f64, upper: bool) -> Vec<[f64; 4]> {
    let mut row = pts.to_vec();
    let mut lower = Vec::new();
    let mut higher = Vec::new();
    while let (Some(first), Some(last)) = (row.first().copied(), row.last().copied()) {
        lower.push(first);
        higher.push(last);
        if row.len() == 1 {
            break;
        }
        row = row
            .windows(2)
            .map(|w| {
                let p = w.first().copied().unwrap_or_default();
                let q = w.get(1).copied().unwrap_or_default();
                [
                    p[0] + u * (q[0] - p[0]),
                    p[1] + u * (q[1] - p[1]),
                    p[2] + u * (q[2] - p[2]),
                    p[3] + u * (q[3] - p[3]),
                ]
            })
            .collect();
    }
    if upper {
        higher.reverse();
        higher
    } else {
        lower
    }
}

/// Not upstream (#20691): a bound of `|d - r|` from `|f| <= f_over` where
/// `f = (d - r)(d + r)`, `d >= 0`, `r >= r_min > 0`: `|d - r| = |f| / (d + r)` and
/// `d + r >= max(r_min, 2 r_min - |d - r|)`, so `|d - r| (2 r_min - |d - r|) <= f_over`.
/// Where `f_over < r_min^2` that is `|d - r| <= f_over / (r_min + sqrt(r_min^2 - f_over))`
/// (the other root exceeds `r_min`, where `|f| >= |d - r| r_min > r_min^2`), about
/// `f_over / 2 r_min`; else `f_over / r_min`. Returns the bound and whether
/// `|d - r| < r_min`.
///
/// Rounding (#20854). The computed `disc = fl(fl(r_min^2) - f_over)` is within
/// `gamma(2) (r_min^2 + |disc|)` of `r_min^2 - f_over`, an error `sqrt` would amplify where
/// `disc` is near zero; `below`, `disc` less `gamma(4)` of that (enough to cover the
/// rounding of `below`'s own two operations and its subtraction), is at most
/// `r_min^2 - f_over`, so its root, and the bound with it, can only err upward. The root,
/// the sum, the quotient and the product each round by at most `u`, which the raise by
/// `gamma(6)` (itself rounded) covers. Where `below` is not positive, `f_over / r_min`.
pub fn radial_off(f_over: f64, r_min: f64) -> (f64, bool) {
    use crate::nurbs::math::gamma;
    let r2 = r_min * r_min;
    let disc = r2 - f_over;
    let below = disc - gamma(4) * (r2 + disc.abs());
    let raise = 1.0 + gamma(6);
    if below > 0.0 {
        (f_over / (r_min + below.sqrt()) * raise, true)
    } else {
        (f_over / r_min * raise, false)
    }
}

/// Not upstream (#3062): a certified bound of how far `curve` over `[from, to]` (inside one
/// of its spans) lies from each of `surfaces` (planes, cylinders, cones, spheres), with no
/// sampling. The span's Bézier form, its homogeneous control points `(X, W)` cut to the
/// interval by de Casteljau, composes with each quadric to the polynomial
/// `F = Y.M.Y + 2 m.Y W + c W^2`, `Y = X - o W`, in Bernstein form. `|f| = |F| / W^2` is at
/// most the largest coefficient's size, with their rounding (`gamma`), over the least weight
/// coefficient squared, and the distance follows ([`QuadricKind`]). `None` where a surface
/// is of another kind, the curve is no B-spline, a weight coefficient is not positive, or a
/// cone's radius along the span is not bounded away from zero.
pub fn span_off_surfaces(
    curve: &Curve,
    from: f64,
    to: f64,
    surfaces: [&crate::surface::surface::Surface; 2],
) -> Option<f64> {
    let CurveKind::BSpline(bs) = curve.kind() else {
        return None;
    };
    let (lo, hi) = (from.min(to), from.max(to));
    let segments = bs.gw_nurb()?.decompose_bez().ok()?;
    let segment = segments.iter().find(|seg| {
        let kn = seg.knots();
        kn.first()
            .is_some_and(|a| *a <= lo + EFF_ZERO * (1.0 + lo.abs()))
            && kn
                .last()
                .is_some_and(|b| *b >= hi - EFF_ZERO * (1.0 + hi.abs()))
    })?;
    let (a, b) = (*segment.knots().first()?, *segment.knots().last()?);
    if !(b > a) {
        return None;
    }
    let mut pts: Vec<[f64; 4]> = segment
        .cpts()
        .iter()
        .map(|c| {
            if c.w == crate::nurbs::math::NOW {
                [c.x, c.y, c.z, 1.0]
            } else {
                [c.x, c.y, c.z, c.w]
            }
        })
        .collect();
    let (u0, u1) = ((lo - a) / (b - a), (hi - a) / (b - a));
    pts = de_casteljau(&pts, u0.clamp(0.0, 1.0), true);
    let u = if u0 < 1.0 {
        ((u1 - u0) / (1.0 - u0)).clamp(0.0, 1.0)
    } else {
        1.0
    };
    pts = de_casteljau(&pts, u, false);
    let w: Vec<f64> = pts.iter().map(|p| p[3]).collect();
    let w_min = w.iter().copied().fold(f64::INFINITY, f64::min);
    if !(w_min > 0.0) {
        return None;
    }
    let n = pts.len().saturating_sub(1);
    let mut worst = 0.0_f64;
    for surface in surfaces {
        let q = quadric_of(surface)?;
        let y: Vec<[f64; 3]> = pts
            .iter()
            .map(|p| {
                [
                    p[0] - q.o.x * p[3],
                    p[1] - q.o.y * p[3],
                    p[2] - q.o.z * p[3],
                ]
            })
            .collect();
        let comp =
            |i: usize| -> Vec<f64> { y.iter().map(|v| v.get(i).copied().unwrap_or(0.0)).collect() };
        let mut f = vec![0.0; 2 * n + 1];
        let mut f_abs = vec![0.0; 2 * n + 1];
        let mut add = |terms: Vec<f64>, factor: f64| {
            for ((slot, abs), t) in f.iter_mut().zip(f_abs.iter_mut()).zip(terms) {
                *slot += factor * t;
                *abs += (factor * t).abs();
            }
        };
        for (i, row) in q.m.iter().enumerate() {
            for (j, mij) in row.iter().enumerate() {
                if *mij != 0.0 {
                    add(bernstein_product(&comp(i), &comp(j)), *mij);
                }
            }
        }
        for (i, li) in [q.lin.x, q.lin.y, q.lin.z].iter().enumerate() {
            if *li != 0.0 {
                add(bernstein_product(&comp(i), &w), 2.0 * li);
            }
        }
        if q.c != 0.0 {
            add(bernstein_product(&w, &w), q.c);
        }
        let rounding =
            crate::nurbs::math::gamma(8 * (n + 1) + 16) * f_abs.iter().copied().fold(0.0, f64::max);
        let f_bound = f.iter().fold(0.0_f64, |m, x| m.max(x.abs())) + rounding;
        let f_over = f_bound / (w_min * w_min);
        let off = match q.kind {
            QuadricKind::Plane => f_over,
            QuadricKind::Sphere { radius } => radial_off(f_over, radius).0,
            QuadricKind::Cone {
                axis,
                radius,
                tan_angle,
            } => {
                // the radius along the span, `r + t (x - o).a`, at least its least over the
                // Euclidean control points (the span is their convex combination)
                let along =
                    |v: &[f64; 3], wi: f64| (v[0] * axis.x + v[1] * axis.y + v[2] * axis.z) / wi;
                let mut h_lo = f64::INFINITY;
                let mut h_hi = f64::NEG_INFINITY;
                for (v, wi) in y.iter().zip(&w) {
                    let h = along(v, *wi);
                    h_lo = h_lo.min(h);
                    h_hi = h_hi.max(h);
                }
                let r_min = (radius + tan_angle * h_lo).min(radius + tan_angle * h_hi);
                if !(r_min > 0.0) {
                    return None;
                }
                // Within `r_min` of the axis's distance, the point's foot on its generator
                // line in its half plane through the axis lies on the cone, not past its apex.
                match radial_off(f_over, r_min) {
                    (radial, true) => radial / tan_angle.mul_add(tan_angle, 1.0).sqrt(),
                    (radial, false) => radial,
                }
            }
        };
        worst = worst.max(off);
    }
    Some(worst)
}

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// Not upstream (#29959): a copy of the clamped 3D B-spline curve `curve` whose end (or
/// start) control point is `point`, tapering the shift `Δ = point - end` smoothly across
/// interior control points near the moved end with the cubic Hermite smoothstep
/// `α(u) = (1 - u)²(1 + 2u)` over chord length `L = min(sqrt(0.06 · |Δ| · L_total), 0.25 · L_total)`.
///
/// Moving only the end control point when the first control leg is comparable to `|Δ|`
/// bends that leg sideways and injects an artificial curvature radius `O(|Δ|)` that fails
/// `SmBSplineCurve::Test #14` (`Bad CurveCusp`). With `0 ≤ α(u) ≤ 1`, partition of unity
/// (for non-rational or positive-weight rational curves) still bounds every point's move
/// by `|Δ|`, `α'(0) = 0` preserves the end tangent direction, the opposite end (and its
/// adjacent tangent control point when `pts.len() ≥ 4`) stays untouched, and the added
/// curvature `≤ 6|Δ|/L² ≈ 100 / L_total` stays two orders of magnitude below the cusp
/// threshold across scales.
pub fn curve_with_end_point_tapered(curve: &Curve, at_end: bool, point: Vec3) -> Option<Curve> {
    let CurveKind::BSpline(src) = curve.kind() else {
        return None;
    };
    let degree = src.degree().ok()?;
    let (knots, mults) = src.knots(None).ok()?;
    if degree < 1
        || knots.len() < 2
        || mults.len() != knots.len()
        || mults.first() != Some(&(degree + 1))
        || mults.last() != Some(&(degree + 1))
    {
        return None;
    }
    let (mut pts, wts) = src.control_polygon().ok()?;
    let rational = !wts.is_empty();
    let n = pts.len();
    let slot = if at_end { n.checked_sub(1)? } else { 0 };
    let old_end = *pts.get(slot)?;
    let delta = point - old_end;
    let dist = delta.length();
    if !(dist > 0.0) || n <= 2 || (rational && !wts.iter().all(|&w| w > 0.0)) {
        *pts.get_mut(slot)? = point;
    } else {
        // Cumulative chord length along the control polygon from the moved end.
        let mut chord = Vec::new();
        chord.push(0.0);
        let mut acc = 0.0;
        for step in 1..n {
            let prev = if at_end { n - step } else { step - 1 };
            let curr = if at_end { n - 1 - step } else { step };
            let (Some(&p_curr), Some(&p_prev)) = (pts.get(curr), pts.get(prev)) else {
                return None;
            };
            acc += p_curr.distance(p_prev);
            chord.push(acc);
        }
        let total_len = acc;
        // Keep the opposite end and (when present) its adjacent tangent control fixed.
        let movable = if n >= 4 { n - 2 } else { n - 1 };
        let taper_len = crate::geom::vector3d::sqrt(0.06 * dist * total_len).min(0.25 * total_len);
        *pts.get_mut(slot)? = point;
        if taper_len > 0.0 {
            for (step, &s) in chord.iter().enumerate().take(movable).skip(1) {
                if s >= taper_len {
                    break;
                }
                let u = s / taper_len;
                let one_minus_u = 1.0 - u;
                let alpha = one_minus_u * one_minus_u * (1.0 + 2.0 * u);
                let idx = if at_end { n - 1 - step } else { step };
                if let Some(p) = pts.get_mut(idx) {
                    *p += delta * alpha;
                }
            }
        }
    }
    let moved = BSplineCurve::create_canonical(&CanonicalData {
        dim: src.dim(),
        degree,
        control_points: &pts,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mults,
        knots: &knots,
        knot_type: KnotType::Unspecified,
        weights: rational.then_some(wts.as_slice()),
        trim: None,
    })
    .ok()?;
    Some(Curve::from(moved))
}

/// Not upstream (#29959): [`curve_with_end_point`] for a UV curve in [`move_end_to_pole`].
/// When the moved end lands on a singular pole side (`pole_bit` is `Some`) of an
/// intersector-form B-spline and the end Bezier span forms a pole dog-leg
/// (`SmEdgeuse::Test #20`), aligns the two pole-side control points with the inner two
/// along the degenerate pole coordinate (as `surface_drop_lib::straighten_pole` does),
/// provided the adjusted control points stay inside `dom` and
/// [`trim_same_parameter_gap_bound_within`] certifies that the straightened UV curve stays
/// within `edge_tol` of `curve_3d` over the entire `interval`. If that whole-span bound
/// is not proved within `edge_tol`, the straightening is refused and only the pole endpoint
/// is moved.
#[allow(clippy::too_many_arguments)]
pub fn uv_curve_with_end_point(
    k: &Kernel,
    surface: &crate::surface::surface::Surface,
    dom: &crate::geom::extent2d::Extent2d,
    curve_3d: &Curve,
    interval: Extent1d,
    curve: &Curve,
    at_end: bool,
    point: Vec3,
    pole_bit: Option<u32>,
    edge_tol: f64,
) -> Result<Option<Curve>> {
    let CurveKind::BSpline(src) = curve.kind() else {
        return Ok(None);
    };
    let Ok(degree) = src.degree() else {
        return Ok(None);
    };
    let Ok((knots, mults)) = src.knots(None) else {
        return Ok(None);
    };
    if degree < 1
        || knots.len() < 2
        || mults.len() != knots.len()
        || mults.first() != Some(&(degree + 1))
        || mults.last() != Some(&(degree + 1))
    {
        return Ok(None);
    }
    let Ok((mut pts, wts)) = src.control_polygon() else {
        return Ok(None);
    };
    let rational = !wts.is_empty();
    let n = pts.len();
    let Some(slot) = (if at_end { n.checked_sub(1) } else { Some(0) }) else {
        return Ok(None);
    };
    let Some(end_slot) = pts.get_mut(slot) else {
        return Ok(None);
    };
    *end_slot = point;

    let build_uv = |control_points: &[Vec3]| -> Option<Curve> {
        BSplineCurve::create_canonical(&CanonicalData {
            dim: src.dim(),
            degree,
            control_points,
            form: BSplineCurveForm::Unspecified,
            knot_multiplicities: &mults,
            knots: &knots,
            knot_type: KnotType::Unspecified,
            weights: rational.then_some(wts.as_slice()),
            trim: None,
        })
        .ok()
        .map(Curve::from)
    };

    if let Some(bit) = pole_bit {
        if edge_tol.is_finite()
            && edge_tol > 0.0
            && n >= 4
            && ignore_soft(src.is_intersector_approx())?.unwrap_or(false)
        {
            let base = if at_end { n - 4 } else { 0 };
            if let (Some(&c0), Some(&c1), Some(&c2), Some(&c3)) = (
                pts.get(base),
                pts.get(base + 1),
                pts.get(base + 2),
                pts.get(base + 3),
            ) {
                let (p1, p2, p3, p4) = (
                    Point2::new(c0.x, c0.y),
                    Point2::new(c1.x, c1.y),
                    Point2::new(c2.x, c2.y),
                    Point2::new(c3.x, c3.y),
                );
                if crate::geom::geom_utility::p1::is_dog_leg(p1, p2, p3, p4, 35.0, 45.0) {
                    // On a V-pole (`SS_VMIN`/`SS_VMAX`), U is the degenerate coordinate;
                    // on a U-pole (`SS_UMIN`/`SS_UMAX`), V is the degenerate coordinate.
                    let direction = if bit == SS_VMIN || bit == SS_VMAX {
                        crate::nurbs::b_spline_surface::p1::SurfParamType::U
                    } else {
                        crate::nurbs::b_spline_surface::p1::SurfParamType::V
                    };
                    let [s0, s1, s2, s3] = crate::intersect::surface_drop_lib::p2::straighten_pole(
                        [p1, p2, p3, p4],
                        !at_end,
                        direction,
                    );
                    let (end_i, adj_i, new_end, new_adj) = if at_end {
                        (base + 3, base + 2, s3, s2)
                    } else {
                        (base, base + 1, s0, s1)
                    };
                    if dom.contains_point(new_end, 0.0) && dom.contains_point(new_adj, 0.0) {
                        let mut cand_pts = pts.clone();
                        if let Some(slot_end) = cand_pts.get_mut(end_i) {
                            *slot_end = Vec3::new(new_end.x, new_end.y, 0.0);
                        }
                        if let Some(slot_adj) = cand_pts.get_mut(adj_i) {
                            *slot_adj = Vec3::new(new_adj.x, new_adj.y, 0.0);
                        }
                        if let Some(candidate) = build_uv(&cand_pts) {
                            let floor = (1e-3 * edge_tol).max(1e-12);
                            let span_ok =
                                crate::query::curve_surface_gap::trim_same_parameter_gap_bound_within(
                                    k,
                                    surface,
                                    curve_3d,
                                    &candidate,
                                    [interval.min(), interval.max()],
                                    floor,
                                    [edge_tol, edge_tol],
                                    None,
                                )?
                                .is_some_and(|g| g.is_finite() && g <= edge_tol);
                            if span_ok {
                                return Ok(Some(candidate));
                            }
                        }
                    }
                }
            }
        }
    }

    Ok(build_uv(&pts))
}

/// `sm_CreateExactlyExtendedCurve` (a8caccd): a copy of a clamped B-spline curve whose end
/// (or start) span is continued exactly, its polynomial unchanged, to `new_end`, outside
/// the natural interval. The span is made one Bezier segment (its inner knot raised to the
/// degree, which leaves the curve as it is) and that segment's polynomial is taken over
/// the longer interval by de Casteljau's subdivision at a parameter outside `[0, 1]`, in
/// homogeneous coordinates so a rational curve keeps its shape. No control points are
/// added. `None` for another curve kind, an unclamped curve, or a `new_end` that is not
/// outside the natural interval.
///
/// A line, circle or ellipse is continued too (bec8a0b, WR-601), over its NURB, and comes
/// back as that kind ([`analytic_of_continued_nurb`]), or `None` when that fails (as for a
/// parabola or a hyperbola).
pub fn extended_curve(k: &Kernel, curve: &Curve, at_end: bool, new_end: f64) -> Option<Curve> {
    let src: std::borrow::Cow<'_, BSplineCurve> = match curve.kind() {
        CurveKind::BSpline(src) => std::borrow::Cow::Borrowed(src),
        CurveKind::Line(line) => line.base_with_nurb().ok()?,
        CurveKind::Ellipse(ellipse) => std::borrow::Cow::Borrowed(ellipse.base()),
        _ => return None,
    };
    let natural = src.natural_interval();
    if if at_end {
        !(new_end > natural.max())
    } else {
        !(new_end < natural.min())
    } {
        return None;
    }
    let mut copy = src.copy();
    let bs = &mut copy;
    let degree = bs.degree().ok()?;
    let (mut knots, mut mults) = bs.knots(None).ok()?;
    let mut num = knots.len();
    if degree < 1
        || num < 2
        || mults.len() != num
        || mults.first() != Some(&(degree + 1))
        || mults.last() != Some(&(degree + 1))
        || !are_same(*knots.first()?, natural.min())
        || !are_same(*knots.last()?, natural.max())
    {
        return None;
    }

    // The end span's inner knot, up to the degree: the span is then one Bezier segment.
    let inner = if at_end { num - 2 } else { 1 };
    if inner != 0 && inner != num - 1 && *mults.get(inner)? < degree {
        let insert = vec![*knots.get(inner)?; degree - *mults.get(inner)?];
        bs.insert_knots(&insert).ok()?;
        (knots, mults) = bs.knots(None).ok()?;
        num = knots.len();
        if mults.len() != num || num < 2 {
            return None;
        }
    }

    let (mut pts, wts) = bs.control_polygon().ok()?;
    let rational = !wts.is_empty();
    if pts.len() < degree + 1 || (rational && wts.len() != pts.len()) {
        return None;
    }
    // The segment over [a, b] in Bezier form, homogeneous; s = the new end on its [0, 1].
    let (a, b) = if at_end {
        (*knots.get(num - 2)?, *knots.get(num - 1)?)
    } else {
        (*knots.first()?, *knots.get(1)?)
    };
    if !(b - a > 0.0) {
        return None;
    }
    let s = (new_end - a) / (b - a);
    let first = if at_end { pts.len() - 1 - degree } else { 0 };
    let mut h: Vec<Vec3> = Vec::new();
    let mut hw: Vec<f64> = Vec::new();
    for i in 0..=degree {
        let w = if rational { *wts.get(first + i)? } else { 1.0 };
        h.push(*pts.get(first + i)? * w);
        hw.push(w);
    }
    // de Casteljau at s: the end piece's points are the first of each level (from a to the
    // new end), the start piece's the last of each level (from the new start to b).
    let mut new_pts = vec![Vec3::new(0.0, 0.0, 0.0); degree + 1];
    let mut new_wts = vec![0.0; degree + 1];
    for level in 0..=degree {
        let slot = if at_end { level } else { degree - level };
        let src_i = if at_end { 0 } else { degree - level };
        *new_pts.get_mut(slot)? = *h.get(src_i)?;
        *new_wts.get_mut(slot)? = *hw.get(src_i)?;
        for i in 0..degree - level {
            let (h0, h1) = (*h.get(i)?, *h.get(i + 1)?);
            let (w0, w1) = (*hw.get(i)?, *hw.get(i + 1)?);
            *h.get_mut(i)? = h0 * (1.0 - s) + h1 * s;
            *hw.get_mut(i)? = w0 * (1.0 - s) + w1 * s;
        }
    }
    let mut weights = wts;
    for i in 0..=degree {
        let w = *new_wts.get(i)?;
        if !(w > 0.0) {
            return None;
        }
        *pts.get_mut(first + i)? = *new_pts.get(i)? / w;
        if rational {
            *weights.get_mut(first + i)? = w;
        }
    }
    if at_end {
        *knots.last_mut()? = new_end;
    } else {
        *knots.first_mut()? = new_end;
    }

    let extended = BSplineCurve::create_canonical(&CanonicalData {
        dim: bs.dim(),
        degree,
        control_points: &pts,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mults,
        knots: &knots,
        knot_type: KnotType::Unspecified,
        weights: rational.then_some(weights.as_slice()),
        trim: None,
    })
    .ok()?;
    // An analytic curve (a line, circle or ellipse) continued is that curve still: the
    // same kind over the continued NURB, not a plain B-spline in its place (bec8a0b).
    if !matches!(curve.kind(), CurveKind::BSpline(_)) {
        return analytic_of_continued_nurb(k, curve, at_end, &extended);
    }
    Some(Curve::from(extended))
}

/// `sm_AnalyticOfContinuedNurb` (bec8a0b, WR-601): the continued NURB `nurb` of the
/// analytic `curve` made that kind again. A circle or ellipse keeps its frame, radii and
/// inside-out sense, its angular domain carried on to the new end (`at_end`: its end was
/// continued, else its start); a line runs between the continued ends over the same
/// interval. The new curve takes `nurb` as its NURB, so its parameter is the continued
/// one; it must evaluate as `nurb` does at nine points from end to end, or this is
/// `None`, as for any other kind and an inside-out line.
fn analytic_of_continued_nurb(
    k: &Kernel,
    curve: &Curve,
    at_end: bool,
    nurb: &BSplineCurve,
) -> Option<Curve> {
    use crate::curve::ellipse::EllipseOptions;
    let nat = nurb.natural_interval();
    let start = nurb.evaluate_point(nat.min()).ok()?;
    let end = nurb.evaluate_point(nat.max()).ok()?;

    let kind = match curve.kind() {
        CurveKind::Ellipse(e) => {
            let pos = e.position();
            let inside_out = e.inside_out();
            let dom = e.step_interval();
            // The angular end the continued NURB end is: the max when the NURB runs the
            // angle's way.
            let at_max = at_end != inside_out;
            let d = (if at_end { end } else { start }) - pos.origin();
            let ang = crate::math::rad_to_deg(det::atan2(
                d.dot(pos.y_axis()) / e.y_radius(),
                d.dot(pos.x_axis()) / e.x_radius(),
            ));
            let old = if at_max { dom.max() } else { dom.min() };
            let delta = ieee_remainder(ang - old, 360.0);
            if if at_max {
                !(delta > 0.0)
            } else {
                !(delta < 0.0)
            } {
                return None;
            }
            let mut new_dom = dom;
            if at_max {
                new_dom.set_max(old + delta).ok()?;
            } else {
                new_dom.set_min(old + delta).ok()?;
            }
            let max_dom = e.max_analytic_domain();
            if !(new_dom.length() <= 360.0)
                || !(new_dom.min() >= max_dom.min())
                || !(new_dom.max() <= max_dom.max())
            {
                return None;
            }
            let opts = EllipseOptions {
                dim: curve.dim(),
                nurb: Some(nurb),
                inside_out,
            };
            let made = if e.is_circle_class() {
                crate::curve::ellipse::Ellipse::new_circle(
                    k,
                    pos.origin(),
                    pos.x_axis(),
                    pos.y_axis(),
                    new_dom,
                    e.x_radius(),
                    &opts,
                )
            } else {
                crate::curve::ellipse::Ellipse::new(
                    k,
                    pos.origin(),
                    pos.x_axis(),
                    pos.y_axis(),
                    new_dom,
                    e.x_radius(),
                    e.y_radius(),
                    &opts,
                )
            };
            Curve::from(made.ok()?)
        }
        CurveKind::Line(line) if !line.inside_out() => Curve::from(
            crate::curve::line::Line::create_line_segment(curve.dim(), start, end, Some(&nat))
                .ok()?,
        ),
        _ => return None,
    };

    // The same curve over the same parameter, to round-off.
    let kind_nat = kind.natural_interval();
    if !are_same(kind_nat.min(), nat.min()) || !are_same(kind_nat.max(), nat.max()) {
        return None;
    }
    let zero = ANALYTIC_TOL_SCALE
        * EFF_ZERO
        * (1.0 + crate::math::max2(start.max_dimension(), end.max_dimension()));
    for ii in 0..=8_u32 {
        let t = nat.evaluate(f64::from(ii) / 8.0);
        let on_nurb = nurb.evaluate_point(t).ok()?;
        let on_kind = kind.evaluate_point(k, t).ok()?;
        if !(on_nurb.distance(on_kind) <= zero) {
            return None;
        }
    }
    Some(kind)
}

/// C's `remainder(x, y)` (IEEE 754): `x - n y` for the integer `n` nearest `x / y`, ties
/// to even. The result is exact; `n` is corrected when the rounded quotient misses it.
pub fn ieee_remainder(x: f64, y: f64) -> f64 {
    if !x.is_finite() || !(y.abs() > 0.0) || y.is_nan() {
        return f64::NAN;
    }
    if y.is_infinite() {
        return x;
    }
    let y = y.abs();
    let mut n = (x / y).round_ties_even();
    let mut r = x - n * y;
    let half = 0.5 * y;
    if r > half || (r == half && n % 2.0 != 0.0) {
        n += 1.0;
        r = x - n * y;
    } else if r < -half || (r == -half && n % 2.0 != 0.0) {
        n -= 1.0;
        r = x - n * y;
    }
    if r == 0.0 {
        return 0.0_f64.copysign(x);
    }
    r
}
