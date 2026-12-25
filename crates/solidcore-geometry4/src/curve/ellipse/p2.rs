// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::{self as curve_base, CIRCLE_TYPE, ELLIPSE_TYPE};
use crate::curve::line::{CurveLocationType, Line};
use crate::error::curve::{CurveFailure, FastDropBlock};
use crate::error::{ignore_status, Failure, Result, SolidError};
use crate::geom::assert_array::labels::POLAR_CONVERSION_TYPE;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, line_coplanar_circle_intersect_distinct,
    line_coplanar_ellipse_touch, line_plane_intersect, point_project_to_plane,
    transform_point_to_start_plane, vector_project_to_plane, CircleCircle,
};
use crate::geom::geom_utility::p2::{intersect_two_planes, PlanesIntersection};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::are_same;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::is_zero;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::SmallTopoType;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    HALF_PI, PI, TWO_PI,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOW;

pub const OP_SET_UP: &str = "curve::ellipse::p2::Ellipse::set_up_polar_conversion";

/// Largest number of whole-turn shifts [`Ellipse::set_up_polar_conversion`] applies
/// to move the NURB's angles next to the STEP interval (upstream loops without a
/// bound).
pub const MAX_PERIOD_SHIFTS: usize = 1 << 20;
pub const OP_TO_NURBS: &str = "curve::ellipse::p2::PolarConversion::convert_to_nurbs_parameter";
pub const OP_ANGLE: &str = "curve::ellipse::p2::PolarConversion::angle_param_to_nurb_param";
pub const OP_EVAL_STEP: &str = "curve::ellipse::p2::Ellipse::evaluate_step";
pub const OP_DROP: &str = "curve::ellipse::p2::Ellipse::drop_point_fast";
pub const OP_TRANSFORM: &str = "curve::ellipse::p2::Ellipse::transform";
pub const OP_MIRROR: &str = "curve::ellipse::p2::Ellipse::create_mirror_curve";

/// `SM_SINE_10DEG`: the sine of 10 degrees (near-parallel checks).
pub const SINE_10DEG: f64 = 0.173_648_177_666_930_35;

/// An index into a table that upstream reads unchecked.
pub fn table(v: &[f64], i: usize, operation: &'static str) -> Result<f64> {
    v.get(i).copied().ok_or_else(|| {
        SolidError::invalid_input(
            operation,
            "polar conversion table is shorter than its knot list",
        )
    })
}

/// The handle of an ellipse in its own global solve: a curve with the given natural
/// interval (the solver's duplicate test reads it).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParamHandle(pub Extent1d);

impl SolutionObject for ParamHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// `SmCurve::GlobalPointSolve(Interval, SM_SO_INTERSECT, Point, dTol, NULL, NULL,
/// SM_SR_ALL, rSolutions)` of the line `line`: for `SM_SO_INTERSECT` the solve
/// returns the line's `DropPointFast` (which never fails for that operation; its
/// solutions name no object here).
pub fn line_global_point_solve<O: Copy>(
    line: &Line,
    interval: &Extent1d,
    point: Point3,
    tol: f64,
) -> Result<Vec<Solution<O>>> {
    line.drop_point_fast(interval, SolverOperation::Intersect, point, tol, None, None)
}

/// A curve of a two-curve solve: its index (`0` this, `1` the other) and natural
/// interval (the solvers' duplicate tests read it).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IndexHandle(pub usize, pub Extent1d);

impl SolutionObject for IndexHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.1)
    }
}

// ---- the ellipse ----------------------------------------------------------------------

/// The optional inputs of [`Ellipse::new`] (the defaulted constructor arguments).
#[derive(Debug, Clone, Copy)]
pub struct EllipseOptions<'a> {
    /// Image-space dimension, 2 or 3 (default `3`).
    pub dim: u64,
    /// A B-spline whose NURB is copied instead of making one (`pOptNurb`): its ends
    /// are the ellipse's ends, it lies in the ellipse plane. It is kept only when its
    /// polar conversion can be set up.
    pub nurb: Option<&'a BSplineCurve>,
    /// `TRUE`: the NURB tangent is the negated STEP tangent (sphere and torus
    /// generating curves).
    pub inside_out: bool,
}

impl Default for EllipseOptions<'_> {
    fn default() -> Self {
        Self {
            dim: 3,
            nurb: None,
            inside_out: false,
        }
    }
}

/// The canonical data of an ellipse ([`Ellipse::canonical`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EllipseCanonical {
    /// Center, unit X axis (to the 0 degree point) and unit Y axis (to the 90 degree
    /// point).
    pub position: Axis2Placement,
    /// Radius at the 0 degree point.
    pub radius_x: f64,
    /// Radius at the 90 degree point.
    pub radius_y: f64,
    /// The STEP (angular) domain in degrees.
    pub domain: Extent1d,
    /// Whether the NURB and STEP parameterisations run in opposite directions.
    pub inside_out: bool,
}

/// Result of [`Ellipse::transform_point_to_start_plane`].
#[derive(Debug, Clone, PartialEq)]
pub struct EllipseStartPlanePoint {
    /// The point rotated about the ellipse's Z axis onto its X/Z half plane.
    pub point: Point3,
    /// `rlNumAngles`: `0` for a point on the Z axis, `1` off the seam, `2` on the seam
    /// of a closed ellipse.
    pub num_angles: usize,
    /// The angle(s) in degrees rotating the plane point back to the point (as
    /// `smgu_TransformPointToStartPlane` wrote them; two for a point on the axis).
    pub angles_deg: Vec<f64>,
    /// The angle is inside the STEP domain.
    pub inside: bool,
}

/// Result of [`Ellipse::intersect_with_ellipse`] and [`Ellipse::intersect_with_line`].
#[derive(Debug, Clone, PartialEq)]
pub struct EllipseIntersection<O> {
    /// Intersections found (`start.parameters`: `[this param, other param]`, both NURB
    /// parameters).
    pub solutions: Vec<Solution<O>>,
    /// Whether the general curve/curve intersector must be called.
    pub needs_more_intersections: bool,
}

/// Whether the two candidate crossings are close enough that upstream's merge (ten
/// times the intersection tolerance) would have made them one point.
pub fn crossings_merged_upstream(points: &[Point3], tol: f64) -> bool {
    match points {
        [a, b] => a.distance(*b) <= tol * 10.0,
        _ => false,
    }
}

/// The most halvings [`foot_in_first_quadrant`]'s bracket can take before its ends are adjacent
/// doubles: each halves its width, which starts below `2^1025` and is under the smallest double
/// spacing, `2^-1074`, after 2100 (the ends are positive doubles, so then the midpoint is one). The bracket stops earlier when it no longer changes the
/// foot, so the bound is never what ends the search.
const FOOT_HALVINGS: usize = 2100;

/// The angle (radians, in atan2's range `[-π, π]`) of the point of the ellipse
/// `(rx cos t, ry sin t)` nearest the point of local coordinates `(dx, dy)` in the ellipse's
/// frame: the orthogonal foot point. `start` is the caller's affine angle,
/// `atan2(dy / ry, dx / rx)`, and is returned for a circle (`rx == ry`, bit for bit: there the
/// affine angle is the foot exactly) and for radii or a point that are not finite and positive.
///
/// The affine angle is the foot point only for a point exactly on the curve. For a point a
/// distance `e` off it, it lies along the curve by about `e (rx / ry) |sin t cos t|` from the
/// foot: on the very eccentric section of a plane nearly parallel to a cylinder's axis (radii
/// `R / sin φ` and `R`) a rounding-level `e` puts it millimetres away.
///
/// The foot is found as in Eberly's "Distance from a Point to an Ellipse, an Ellipsoid, or a
/// Hyperellipsoid" (Geometric Tools): by symmetry it lies in the point's quadrant, so the point is
/// folded into the first and the axes are swapped to make the first radius the larger; there the
/// foot is the one root of a strictly decreasing function, found by halving a bracket
/// ([`foot_in_first_quadrant`]), and the point's signs are put back. So the search ends by
/// construction, its result is the global nearest point to rounding (also inside the evolute,
/// where Newton's method from the affine angle can stop at another foot), and the angle stays in
/// the point's quadrant: its sine takes the sign of `dy`, so the vertex on the negative x axis is
/// `-π` for a `dy` below zero or `-0`, as atan2 gives it.
#[must_use]
pub fn foot_angle(dx: f64, dy: f64, rx: f64, ry: f64, start: f64) -> f64 {
    #[allow(clippy::float_cmp)] // an identity, not a tolerance: a circle's affine angle is its foot
    if rx == ry {
        return start;
    }
    if !(rx > 0.0
        && ry > 0.0
        && rx.is_finite()
        && ry.is_finite()
        && dx.is_finite()
        && dy.is_finite())
    {
        return start;
    }
    let (c, s) = if rx > ry {
        foot_in_first_quadrant(dx.abs(), dy.abs(), rx, ry)
    } else {
        let (s, c) = foot_in_first_quadrant(dy.abs(), dx.abs(), ry, rx);
        (c, s)
    };
    let t = det::atan2(s.copysign(dy), c.copysign(dx));
    if t.is_finite() {
        t
    } else {
        start
    }
}

/// The foot of the point `(y0, y1)`, `y0, y1 ≥ 0`, on the ellipse of radii `e0 > e1 > 0`, as
/// `(x0 / e0, x1 / e1)` (its cosine and sine): Eberly's construction (see [`foot_angle`]).
///
/// Off the axes the foot is `x_i = e_i² y_i / (λ + e_i²)` for the Lagrange multiplier `λ` with
/// `Σ (x_i / e_i)² = 1`. In `u = λ / e1² + 1`, with `z_i = y_i / e_i`, `r0 = (e0 / e1)²` and
/// `q = r0 − 1` (computed as `((e0 − e1) / e1) ((e0 + e1) / e1)`), that is
/// `G(u) = (r0 z0 / (u + q))² + (z1 / u)² − 1 = 0`, and `G` falls strictly for `u > 0`, where
/// the foot's coordinates keep the point's signs. `G(z1) ≥ 0`; `G(1)` has the sign of
/// `z0² + z1² − 1` (outside or inside); and `G(|(r0 z0, z1)|) ≤ 0` because `q ≥ 0`. So the root
/// lies in `[z1, 1]` for a point inside and in `[1, |(r0 z0, z1)|]` outside, and halving keeps it
/// bracketed by the sign of `G` at the midpoint. (In `u` rather than Eberly's `u − 1` the root
/// keeps its relative precision near 0, for a point just off the major axis inside the evolute's
/// cusps.) The halving stops when the midpoint is an end (the ends are adjacent doubles), or when
/// the ends give the same `u + q` and `z1 / u`: correctly rounded `+` and `/` are monotone, so
/// every `u` between them then gives the same foot.
///
/// On an axis the foot is closed form: on the minor axis (`y0 = 0`) the minor vertex; on the
/// major axis (`y1 = 0`) the major vertex, unless the point is inside the evolute's cusps
/// (`e0 y0 < e0² − e1²`), where the two nearest points are off the axis at
/// `x0 = e0² y0 / (e0² − e1²)`; this returns the one with `x1 > 0`, and [`foot_angle`] gives it
/// the sign of `dy` (so of `-0`). Radii whose squared ratio overflows make an ellipse flat to
/// doubles, solved in units of `e0` ([`flat_foot`]); a point so far out that
/// `|(r0 z0, z1)|` overflows takes the foot whose normal is along it; and a point whose `z0` or
/// `z1` overflows returns NaN, for [`foot_angle`] to keep its start.
fn foot_in_first_quadrant(y0: f64, y1: f64, e0: f64, e1: f64) -> (f64, f64) {
    if y1 > 0.0 {
        if y0 <= 0.0 {
            return (0.0, 1.0);
        }
        let (z0, z1) = (y0 / e0, y1 / e1);
        let g = z0 * z0 + z1 * z1 - 1.0;
        if g == 0.0 {
            return (z0, z1);
        }
        let r0 = (e0 / e1) * (e0 / e1);
        let q = ((e0 - e1) / e1) * ((e0 + e1) / e1);
        if !(r0.is_finite() && q.is_finite()) {
            return flat_foot(z0, y1 / e0 * (e1 / e0));
        }
        let n0 = r0 * z0;
        let top = det::hypot(n0, z1);
        if !top.is_finite() {
            // so far out that the bracket's top overflows: the foot's normal is along the
            // point (the limit of the root as the point recedes); NaN if `z0` or `z1` itself
            // overflowed, for `foot_angle` to keep its start
            let (fc, fs) = (z0, z1 / r0);
            let h = det::hypot(fc, fs);
            return (fc / h, fs / h);
        }
        let (mut lo, mut hi) = if g < 0.0 { (z1, 1.0) } else { (1.0, top) };
        for _ in 0..FOOT_HALVINGS {
            #[allow(clippy::float_cmp)] // exact: every u in the bracket rounds to the same foot
            if lo + q == hi + q && z1 / lo == z1 / hi {
                break;
            }
            let mid = 0.5 * lo + 0.5 * hi;
            #[allow(clippy::float_cmp)] // exact: the bracket's ends are adjacent doubles
            if mid == lo || mid == hi {
                break;
            }
            let (a, b) = (n0 / (mid + q), z1 / mid);
            let gm = a * a + b * b - 1.0;
            if gm > 0.0 {
                lo = mid;
            } else if gm < 0.0 {
                hi = mid;
            } else {
                return (a, b);
            }
        }
        let u = 0.5 * lo + 0.5 * hi;
        return (n0 / (u + q), z1 / u);
    }
    // on the major axis, in units of `e0` so that no product leaves the doubles: inside the
    // cusp, `y0 / e0 < 1 - (e1 / e0)²`, the foot is off the axis at `c = (y0 / e0) / (1 - k²)`
    let (z0, k) = (y0 / e0, e1 / e0);
    let den = (1.0 - k) * (1.0 + k);
    if z0 < den {
        let c = z0 / den;
        return (c, (1.0 - c * c).max(0.0).sqrt());
    }
    (1.0, 0.0)
}

/// [`foot_in_first_quadrant`] for an ellipse flat to doubles (`(e0 / e1)²` overflows), in units of
/// `e0`: the curve is `(cos t, k sin t)` with `k = e1 / e0` below about 1e-154, and the point is
/// `(z0, v)`, `z0 = y0 / e0 > 0`, `v = y1 / e0 > 0`, given as `z0` and `w = k v`. Its squared
/// distance is `cos² t - 2 z0 cos t - 2 w sin t + k² sin² t` plus a constant, and `k² sin² t`
/// (below 1e-308) is dropped. On the unit circle the minimum of what is left is at
/// `(c, s) = (z0 / (λ + 1), w / λ)` for the one `λ > 0` with `c² + s² = 1` (Lagrange), and
/// `G(λ) = (z0 / (λ + 1))² + (w / λ)² - 1` falls strictly there: `G(w) ≥ 0` and
/// `G(|(z0, w)|) ≤ 0`, so it is bracketed and halved as the main case is. The minor-axis term
/// `w` matters only for a point about `e0² / e1` from the curve; where it underflows to 0 the
/// foot is the point's projection onto the major axis, `c = min(z0, 1)`. A `w` or bracket that
/// overflows takes the limit of the point receding along its own direction.
fn flat_foot(z0: f64, w: f64) -> (f64, f64) {
    if w <= 0.0 {
        let c = z0.min(1.0);
        return (c, (1.0 - c * c).max(0.0).sqrt());
    }
    let m = z0.max(w);
    let top = det::hypot(z0, w);
    if !top.is_finite() {
        if !m.is_finite() {
            return (0.0, 1.0);
        }
        let h = det::hypot(z0 / m, w / m);
        return (z0 / m / h, w / m / h);
    }
    let (mut lo, mut hi) = (w, top);
    for _ in 0..FOOT_HALVINGS {
        #[allow(clippy::float_cmp)] // exact: every λ in the bracket rounds to the same foot
        if lo + 1.0 == hi + 1.0 && w / lo == w / hi {
            break;
        }
        let mid = 0.5 * lo + 0.5 * hi;
        #[allow(clippy::float_cmp)] // exact: the bracket's ends are adjacent doubles
        if mid == lo || mid == hi {
            break;
        }
        let (a, b) = (z0 / (mid + 1.0), w / mid);
        let gm = a * a + b * b - 1.0;
        if gm > 0.0 {
            lo = mid;
        } else if gm < 0.0 {
            hi = mid;
        } else {
            return (a, b);
        }
    }
    let l = 0.5 * lo + 0.5 * hi;
    (z0 / (l + 1.0), w / l)
}
