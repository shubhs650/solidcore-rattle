// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p3::*;
use crate::methods::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::{PropertyAnalysis, PropertyAnalysisOptions};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::{labels, AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance, point_project_to_plane,
    segment_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject, SolutionType};
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::tol3d;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{max2, max3, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::analysis::analysis_key;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_curve::p2::{BoundingBoxRequest, ControlPointForm};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::geom::dist_cpt_cpt;
use crate::nurbs::nurbs_crv::to_euclid;

/// Cosine of `SM_CONTINUITY_ANGLE` (1 degree), as written in `AssertValid`.
pub const COSINE_TOL: f64 = 0.999_847_695_156_391_3;
pub const OP_POLE: &str = "nurbs::b_spline_curve::p3::BSplineCurve::has_internal_pole";
pub const OP_JOIN: &str = "nurbs::b_spline_curve::p3::BSplineCurve::join_with";
pub const OP_SUBDIV: &str = "nurbs::b_spline_curve::p3::BSplineCurve::subdivide_at_discontinuity";
pub const OP_GAP: &str = "nurbs::b_spline_curve::p3::BSplineCurve::trim_gap";
pub const OP_ASSERT: &str = "nurbs::b_spline_curve::p3::BSplineCurve::assert_valid";

/// Which end points [`BSplineCurve::trim_gap`] moves (`CrvToFix`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GapFix {
    /// `0`: both curves to the midpoint of the extended curves' intersection ends.
    Both = 0,
    /// `1`: both curves to this curve's initial end point.
    ToThis = 1,
    /// `2`: both curves to the other curve's initial end point.
    ToOther = 2,
}

/// A curve of [`global_curve_intersect`] in its solutions (`0`: the first curve, `1`:
/// the second, `2` / `3`: their analytic replacements) and the natural interval of
/// the curve (upstream's objects are the curves, whose natural intervals
/// `IdenticalSolutions` reads).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GapCurve(pub u8, pub Extent1d);

impl SolutionObject for GapCurve {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.1)
    }
}

/// What the intersection step of [`BSplineCurve::trim_gap`]
/// ([`BSplineCurve::trim_gap_intersection`]) found.
#[derive(Debug)]
pub enum GapIntersection {
    /// The closest ends are farther apart than `d_min` (`trim_gap` returns `false`).
    TooLarge,
    /// The closest ends are within `SM_EFF_ZERO` squared: no gap (`trim_gap` returns
    /// `true`).
    NoGap,
    /// An evaluation or extension failed (`trim_gap` returns `false`).
    Failed,
    /// The extended curves and their intersection.
    Intersected(Box<GapCurves>),
}

/// The extended curves of [`BSplineCurve::trim_gap`] and their intersection.
#[derive(Debug)]
pub struct GapCurves {
    /// This curve and the other, each extended past its end at the gap.
    pub curves: [BSplineCurve; 2],
    /// The intersection tolerance: five times the squared gap, as upstream.
    pub tolerance: f64,
    /// The solutions of the intersection: type, start and end (a range's end; a point
    /// solution's end is unset).
    pub solutions: Vec<(SolutionType, SolutionEnd, SolutionEnd)>,
    /// Per curve, whether the gap is at its start, and whether at its end.
    pub ends: [[bool; 2]; 2],
    /// Per curve, its start and end points before the extension.
    pub end_points: [[Point3; 2]; 2],
}

/// The property `SmCurve::GlobalPropertyAnalysis` minimizes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurveProperty {
    /// `SM_CP_MINIMIZE_FIRST_DERIVATIVE`.
    MinimizeFirstDerivative,
    /// `SM_CP_MINIMIZE_RADIUS_OF_CURVATURE`.
    MinimizeRadiusOfCurvature,
}

const BOUNDED_CURVE_TOL_DIVISOR: f64 = 10_000.0;

/// The speed tolerance and solution spacing for a bounded curve with bounding-box
/// diagonal `size_xyz` and parameter span `size_t`. The speed tolerance is a
/// ten-thousandth of its average speed. The spacing is its size over at least 20.
pub fn bounded_scale(size_xyz: f64, size_t: f64) -> (f64, f64) {
    (
        (size_xyz / size_t) / BOUNDED_CURVE_TOL_DIVISOR,
        size_xyz / max2(20., size_t),
    )
}

/// Size a curvature radius by the box diagonal over at most one parameter unit.
/// The entire box gives the length scale when the curve's span is shorter.
pub fn bounded_radius_tol(size_xyz: f64, size_t: f64) -> f64 {
    (size_xyz / size_t.max(1.0)) / BOUNDED_CURVE_TOL_DIVISOR
}

/// Where [`BSplineCurve::split_sharp_ends`] finds a radius below its splitting threshold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SmallRadius {
    /// Nowhere: the test passes.
    Nowhere,
    /// At the start (`0`) or the end (`1`) of the natural interval.
    End(usize),
    /// Inside the curve, or the curve cannot be sized or searched.
    Elsewhere,
}

/// The most cuts [`BSplineCurve::split_sharp_ends`] makes at the ends of one curve: a bound
/// on its work (as many as a double's interval halves towards its end), past which the
/// curve is used as given.
pub const SHARP_END_CUTS: usize = 53;

/// The analysed curve in the solutions of [`global_property_analysis`] (unread).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SelfCurve;

impl SolutionObject for SelfCurve {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
}

/// Exact minimum first-derivative speed over a clamped, non-rational, strictly increasing
/// degree-1 B-spline curve over its full natural domain `domain` (not upstream).
///
/// On every span `[u_i, u_{i+1}]` of such a curve, `C'(t) = (P_i - P_{i-1}) / (u_{i+1} - u_i)`
/// is constant and `C''(t) == 0 == C'''(t)`. Returns `Some(min_speed)` only when every span
/// has finite positive parameter length `> EFF_ZERO`, finite non-zero speed `>= EFF_ZERO`,
/// finite positive `speed^3`, and finite `speed^2 < BIG_DOUBLE` so `GlobalPropertyAnalysis`
/// cannot fail and `MinimizeRadiusOfCurvature` yields no solutions.
#[allow(clippy::float_cmp)] // exact bit equality of clamped knots and equal weights
pub fn linear_bspline_min_speed(curve: &BSplineCurve, domain: &Extent1d) -> Option<f64> {
    let cur = curve.nurb.as_ref()?;
    if cur.degree() != 1 {
        return None;
    }
    let cpts = cur.cpts();
    let knots = cur.knots();
    let n_cpts = cpts.len();
    if n_cpts < 2 || knots.len() != n_cpts + 2 {
        return None;
    }
    let u0 = *knots.first()?;
    let u1 = *knots.get(1)?;
    let un = *knots.get(n_cpts)?;
    let un1 = *knots.get(n_cpts + 1)?;
    if !u0.is_finite()
        || !un.is_finite()
        || u0 != u1
        || un != un1
        || u0 != domain.min()
        || un != domain.max()
    {
        return None;
    }
    let w0 = cpts.first()?.w;
    if !w0.is_finite() || w0 <= 0.0 {
        return None;
    }
    for c in cpts {
        if c.w != w0 || !c.x.is_finite() || !c.y.is_finite() || !c.z.is_finite() {
            return None;
        }
    }
    let mut min_speed = f64::INFINITY;
    for i in 0..(n_cpts - 1) {
        let ta = *knots.get(i + 1)?;
        let tb = *knots.get(i + 2)?;
        if !ta.is_finite() || !tb.is_finite() || tb <= ta {
            return None;
        }
        let dt = tb - ta;
        if !dt.is_finite() || dt <= EFF_ZERO {
            return None;
        }
        let p0 = to_euclid(*cpts.get(i)?);
        let p1 = to_euclid(*cpts.get(i + 1)?);
        let d = (p1 - p0) / dt;
        let speed_sq = d.dot(d);
        let speed = speed_sq.sqrt();
        let speed3 = speed * speed * speed;
        if !speed.is_finite()
            || !speed_sq.is_finite()
            || !speed3.is_finite()
            || speed < EFF_ZERO
            || speed3 <= 0.0
            || speed_sq >= BIG_DOUBLE
        {
            return None;
        }
        min_speed = min_speed.min(speed);
    }
    min_speed.is_finite().then_some(min_speed)
}

/// `SmCurve::AssertValid(pAList, eTestLevel, SM_NO_WALK, pTestRequests)` of `curve`
/// (reporting for `key`); a B-spline here has no owner.
pub fn curve_assert_valid(
    curve: &BSplineCurve,
    list: Option<&mut AssertArray>,
    key: ObjectKey,
) -> Result<bool> {
    crate::curve::curve::p4::assert_valid_base(
        None,
        curve.dim(),
        "SmBSplineCurve",
        list,
        false,
        key,
    )
}

/// Not upstream (fork tangency-labs/smlib ecf1963, WR-668, opt-in): what the fork's
/// `sm_IsZeroSpeedTangentEnd` reads from a curve's edge, which a Rust curve does not
/// point back to. The edge check and edge-use check build it from the edge before
/// checking its curve or a UV trim of it ([`DerivedOverrides::edge_ends`]).
#[derive(Debug, Clone)]
pub struct EdgeEnds {
    /// The edge's interval (`pEdge->GetInterval()`).
    pub interval: Extent1d,
    /// At the edge's start (`[0]`) and end (`[1]`) parameter: whether at least two
    /// faces of the edge's uses have their normals, at their UV trims' points there,
    /// parallel to the first one's within `SM_CONTINUITY_ANGLE` (`false` where an
    /// evaluation fails, as the fork; an [`SolidError::Unported`] is kept and passed on
    /// only when the end is consulted).
    pub faces_tangent: [Result<bool>; 2],
    /// Not in the fork (tangency-labs/solidcraft#26442): whether a face of the edge's
    /// uses lies on a plane, excluding edges supported entirely by multiple planes
    /// (whose intersection is a line; coplanar faces use `faces_tangent`).
    pub bounds_plane: bool,
}

/// Whether end `end` (0: the start, 1: the end) of `curve` is a zero-speed tangent
/// end (the fork's `sm_IsZeroSpeedTangentEnd`, WR-668): its two end control points
/// coincide to `scaled_zero` and its second derivative there does not vanish, and
/// the end is a vertex of its edge at which the edge's faces are tangent.
///
/// Not in the fork (tangency-labs/solidcraft#26442): at a vertex of an edge that bounds
/// a planar outline ([`EdgeEnds::bounds_plane`]), except at an intersection of
/// planes, whatever the angle between its faces. A
/// planar outline drawn with cubics whose handle on a shared point is collapsed (as
/// fonts draw letters) has that point for a zero-speed end, and no polynomial or
/// rational curve traces the same points with a non-zero speed there: near the end the
/// curve is `P + 3 u^2 a + u^3 b` (`u` the parameter's distance from the end), its
/// tangent `a` (the second derivative's direction, which must not vanish) and its
/// radius of curvature growing as `u`, so as the square root of the arc length, where
/// a regular curve's radius tends to a positive limit. The exact outline is the
/// planar face's boundary; the radius test still reads it past the stretch that growth
/// puts below the tolerance ([`zero_speed_radius_stretch`]), and a curve whose second
/// derivative vanishes there as well (coincident points that stop the curve) stays a
/// fault.
///
/// # Errors
///
/// A [`SolidError::Unported`] of the edge's face evaluations.
pub fn is_zero_speed_tangent_end(
    curve: &BSplineCurve,
    end: usize,
    scaled_zero: f64,
    edge_ends: Option<&EdgeEnds>,
) -> Result<bool> {
    let Some(cur) = curve.nurb.as_ref() else {
        return Ok(false);
    };
    if cur.n() < 2 {
        return Ok(false);
    }
    let n = cur.n();
    let (i_end, i_next) = if end == 0 { (0, 1) } else { (n, n - 1) };
    let pw = cur.cpts();
    let (Some(&p_end), Some(&p_next)) = (pw.get(i_end), pw.get(i_next)) else {
        return Ok(false);
    };
    let cpt_dist = dist_cpt_cpt(p_end, p_next);
    if !is_zero_to_tol(cpt_dist, scaled_zero) {
        return Ok(false);
    }

    // the second derivative there (`sPV[2].Length() <= dScaledZero` refuses the end, so
    // a NaN length does not)
    let ivl = curve.natural_interval();
    let param = if end == 0 { ivl.min() } else { ivl.max() };
    match curve.evaluate(param, 2, end == 0, false) {
        Ok(pv) => match pv.get(2).map(|d2| d2.length().partial_cmp(&scaled_zero)) {
            Some(Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)) | None => {
                return Ok(false);
            }
            Some(_) => {}
        },
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(false),
    }

    // the end is a vertex of the curve's edge
    let Some(edge) = edge_ends else {
        return Ok(false);
    };
    let edge_end = if end == 0 {
        edge.interval.min()
    } else {
        edge.interval.max()
    };
    if (edge_end - param).abs() > EFF_ZERO * (1.0 + ivl.length()) {
        return Ok(false);
    }

    // A planar boundary permits zero speed; UV radius exemptions still require a surface certificate.
    if edge.bounds_plane {
        return Ok(true);
    }

    // the edge's faces tangent there
    match edge.faces_tangent.get(end) {
        Some(Ok(t)) => Ok(*t),
        Some(Err(e)) => Err(e.clone()),
        None => Ok(false),
    }
}

/// The stretch from a zero-speed end `end` (0: the start, 1: the end) of `curve`
/// within which its radius of curvature is below `radius_tol` by its growth there,
/// `r = rate |t - t_end|`, `rate = 2 |C''|^3 / |C'' x C'''|` (the fork's
/// `sm_ZeroSpeedRadiusStretch`, WR-668): `radius_tol / rate`. `None` when the radius
/// does not grow so: `C'' x C'''` vanishes at the end, the stretch is not shorter
/// than the curve, or at the stretch's far end the radius is off `radius_tol` by more
/// than half of it.
///
/// Not upstream (#17744): the curve is read with the end's control point subtracted from
/// every control point (the same curve, moved). At the stretch's far end `C' x C''` is
/// about `|C'' x C'''| t² / 2`; read at the curve's own coordinates, `C'` carries their
/// rounding times the basis' derivatives, which swamps it where the stretch is short (a
/// G3 round's end rib 40 mm from the origin, stretch 1.9e-6: about 7e-13 against 1e-12).
///
/// # Errors
///
/// A [`SolidError::Unported`] of the evaluations (none for a B-spline).
pub fn zero_speed_radius_stretch(
    curve: &BSplineCurve,
    end: usize,
    radius_tol: f64,
) -> Result<Option<f64>> {
    let mut local = curve.clone();
    if let Some(cur) = local.nurb.as_mut() {
        let i = if end == 0 { 0 } else { cur.n() };
        if let Some(o) = cur.cpts().get(i).map(|p| p.to_euclid()) {
            for pw in cur.cpts_mut() {
                *pw = pw.translate(-o);
            }
        }
    }
    let curve = &local;
    let ivl = curve.natural_interval();
    let param = if end == 0 { ivl.min() } else { ivl.max() };
    let pv = match curve.evaluate(param, 3, end == 0, false) {
        Ok(pv) => pv,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let (Some(&d2), Some(&d3)) = (pv.get(2), pv.get(3)) else {
        return Ok(None);
    };
    let cross = d2.cross(d3).length();
    let d2_len = d2.length();
    if cross <= EFF_ZERO * d2_len * d2_len {
        return Ok(None);
    }
    let stretch = radius_tol * cross / (2.0 * d2_len * d2_len * d2_len);
    // (`!(stretch < length)`: a NaN stretch is no stretch)
    if stretch.partial_cmp(&ivl.length()) != Some(std::cmp::Ordering::Less) {
        return Ok(None);
    }
    let at_param = if end == 0 {
        param + stretch
    } else {
        param - stretch
    };
    let at = match curve.evaluate(at_param, 2, true, false) {
        Ok(at) => at,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let (Some(&a1), Some(&a2)) = (at.get(1), at.get(2)) else {
        return Ok(None);
    };
    let speed = a1.length();
    let at_cross = a1.cross(a2).length();
    if at_cross.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return Ok(None);
    }
    if (speed * speed * speed / at_cross - radius_tol).abs() > 0.5 * radius_tol {
        return Ok(None);
    }
    Ok(Some(stretch))
}

/// The most dyadic pieces [`stretch_clears_on_surface`] certifies a zero-speed stretch in:
/// out to `2^-52` of the stretch from its end.
pub const STRETCH_PIECES: i32 = 52;

/// The UV extent, in units of `ε` times the trim's largest control point, that the sliver
/// [`stretch_clears_on_surface`] leaves to a certified extent bound instead of the radius
/// bound may have: the radius enclosure's coefficients carry absolute widths of a few
/// `ε |P|` (the trim's own rounding), and a piece whose image shrinks to that cannot clear.
pub const STRETCH_SLIVER_ULPS: f64 = 1024.0;

/// Whether a first fundamental form is positive definite: no direction of zero length
/// (not a singular point of its surface) (the fork's `sm_IsPositiveDefinite`).
pub fn is_positive_definite(efg: [f64; 3]) -> bool {
    efg[0] > 0.0 && efg[0] * efg[2] - efg[1] * efg[1] > 0.0
}

/// A copy of `trim` with its control points mapped by [`trim_metric`]'s `l` (the
/// fork's `sm_MappedTrim`): linear, so it maps homogeneous control points as it maps
/// cartesian ones. `None` when the copy has no NURB.
pub fn mapped_trim(trim: &BSplineCurve, l: [f64; 3]) -> Option<BSplineCurve> {
    let mut copy = trim.clone();
    let nurb = copy.nurb.as_mut()?;
    for pw in nurb.cpts_mut() {
        let (x, y) = (pw.x, pw.y);
        pw.x = l[0] * x + l[1] * y;
        pw.y = l[2] * y;
    }
    Some(copy)
}

/// `SmCurve::IsAnalytic` of a B-spline: the base `FALSE` (`SmBSplineCurve` does not
/// override it; see [`crate::curve::curve::Curve::is_analytic`]).
pub const fn curve_is_analytic(_curve: &BSplineCurve) -> bool {
    false
}

/// `SmCurve::IsBounded` of a B-spline: the base `TRUE` (`SmBSplineCurve` does not
/// override it; see [`crate::curve::curve::Curve::is_bounded`]).
pub const fn curve_is_bounded(_curve: &BSplineCurve) -> bool {
    true
}

/// Lower bounds, over a whole curve, of its speed (in its own parameter) and of its radius
/// of curvature ([`span_bounds`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpanBounds {
    /// No point of the curve moves slower than this.
    pub speed: f64,
    /// No point of the curve has a smaller radius of curvature (infinite for a polygon).
    pub radius: f64,
}

/// Not upstream (tangency-labs/solidcraft#11574): closed-form lower bounds of the speed
/// and of the radius of curvature of a B-spline of degree 1 or 2 whose interior knots all
/// have multiplicity equal to the degree, so that each span is a rational Bezier segment
/// of that degree: a straight segment, or a conic arc (a circle drawn as a NURB is one).
/// `None` for any other curve, or a weight not above 0.
///
/// On a straight segment from `P0` to `P1` with weights `w0, w1`, the derivative is
/// `w0 w1 (P1 - P0) / W(s)^2`, so the speed is at least `w0 w1 |P1 - P0| / (w_max^2 L)` on
/// a span of length `L`, and the radius of curvature is infinite (a corner at a knot is the
/// kink test's).
///
/// On a quadratic segment with points `P0, P1, P2`, weights `w0, w1, w2` and weight function
/// `W(s) = sum w_i B_i(s)`, the derivative is `N(s) / W(s)^2`, `N` the quadratic with
/// Bernstein coefficients `2 w0 w1 (P1 - P0)`, `w0 w2 (P2 - P0)`, `2 w1 w2 (P2 - P1)`
/// (the hodograph of a rational Bezier curve), so `|N|` is at least the distance `h` from
/// the origin to their convex hull, and `W` lies between the smallest and largest weight.
/// The cross product of the first two derivatives is `4 w0 w1 w2 (P1 - P0) x (P2 - P1) /
/// W^3`. So the speed is at least `h / (w_max^2 L)` on a span of length `L`, and the radius
/// of curvature `|C'|^3 / |C' x C''|` at least `(h / w_max^2)^3 w_min^3 / (4 w0 w1 w2
/// |(P1 - P0) x (P2 - P1)|)`, which is infinite on a straight segment. Both are computed
/// with each segment's weights divided by its largest, which changes neither.
pub fn span_bounds(cur: &crate::nurbs::crv_basic::Curve) -> Option<SpanBounds> {
    let degree = cur.degree();
    if !(degree == 1 || degree == 2) {
        return None;
    }
    let knots = cur.knots();
    let cpts = cur.cpts();
    // the distinct knot values, each with its count: both ends `degree + 1`, every interior
    // one `degree`
    let mut values: Vec<(f64, usize)> = Vec::new();
    for &u in knots {
        match values.last_mut() {
            Some((v, count)) if *v == u => *count += 1,
            _ => values.push((u, 1)),
        }
    }
    let last = values.len().checked_sub(1)?;
    let shaped = values.len() >= 2
        && values.iter().enumerate().all(|(i, &(u, count))| {
            u.is_finite()
                && count
                    == if i == 0 || i == last {
                        degree + 1
                    } else {
                        degree
                    }
        });
    if !shaped || cpts.len() != degree * last + 1 {
        return None;
    }
    let point = |i: usize| -> Option<(Vec3, f64)> {
        let (p, w) = cpts.get(i)?.to_euclid_and_w();
        let w = if w == crate::nurbs::math::NOW { 1.0 } else { w };
        (w.is_finite() && w > 0.0 && p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .then_some((p, w))
    };
    let mut bounds = SpanBounds {
        speed: f64::INFINITY,
        radius: f64::INFINITY,
    };
    for (s, span) in values.windows(2).enumerate() {
        let &[(a, _), (b, _)] = span else {
            return None;
        };
        let length = b - a;
        if length.is_nan() || length <= 0.0 {
            return None;
        }
        // A segment's weights are divided by their largest, which leaves the curve as it
        // is (a rational curve is the same for weights all scaled by one factor) and keeps
        // their products from underflowing; a term that is still not finite gives `None`,
        // so the curve is searched as before.
        let (speed, radius) = if degree == 1 {
            let (Some((p0, w0)), Some((p1, w1))) = (point(s), point(s + 1)) else {
                return None;
            };
            let w_max = w0.max(w1);
            let (w0, w1) = (w0 / w_max, w1 / w_max);
            (w0 * w1 * (p1 - p0).length() / length, f64::INFINITY)
        } else {
            let (Some((p0, w0)), Some((p1, w1)), Some((p2, w2))) =
                (point(2 * s), point(2 * s + 1), point(2 * s + 2))
            else {
                return None;
            };
            let w_max = w0.max(w1).max(w2);
            let (w0, w1, w2) = (w0 / w_max, w1 / w_max, w2 / w_max);
            let h = origin_distance_to_triangle(
                (p1 - p0) * (2.0 * w0 * w1),
                (p2 - p0) * (w0 * w2),
                (p2 - p1) * (2.0 * w1 * w2),
            );
            let w_min = w0.min(w1).min(w2);
            let turn = (p1 - p0).cross(p2 - p1).length();
            let radius = if turn > 0.0 {
                det::powi(h, 3) * det::powi(w_min, 3) / (4.0 * w0 * w1 * w2 * turn)
            } else {
                f64::INFINITY
            };
            (h / length, radius)
        };
        if !(speed.is_finite() && speed >= 0.0 && radius >= 0.0) || radius.is_nan() {
            return None;
        }
        bounds.speed = bounds.speed.min(speed);
        bounds.radius = bounds.radius.min(radius);
    }
    Some(bounds)
}

/// Whether a lower bound of a curve property clears the tolerance a test reads: by a
/// relative margin of `1e-9`, far above the rounding of the few dozen operations of
/// [`span_bounds`] and far below any tolerance a test compares with.
pub fn bound_clears(bound: f64, tol: f64) -> bool {
    bound >= tol * (1.0 + 1e-9)
}

/// The most pieces [`enclosed_bounds`] cuts one knot span into (halving it while its
/// enclosure does not clear the goal).
const ENCLOSED_PIECES: usize = 8;

/// Not upstream (tangency-labs/solidcraft#11574, for every degree): lower bounds of the speed
/// and of the radius of curvature of `curve` over `domain`, proved in rounded interval
/// arithmetic, for a curve [`span_bounds`] does not cover (degree 3 and up, or knots under
/// the degree's multiplicity). On each knot span the curve is a rational polynomial, whose
/// first two derivatives over a piece of it are enclosed in boxes
/// ([`curve_derivs_over_centred`](crate::nurbs::curve_enclosure::curve_derivs_over_centred)):
/// the speed is at least the box of `C'`'s distance from the origin, and the radius of
/// curvature `|C'|^3 / |C' x C''|` at least that distance cubed over the largest length of
/// the box of `C' x C''`. A piece whose bounds do not clear `speed_goal` and `radius_goal` is
/// halved, up to [`ENCLOSED_PIECES`] pieces a span. `None` when the curve has no NURBS data,
/// a degree the searches cannot take, an enclosure fails, or a piece's speed is not proved
/// positive: the searches then run.
pub fn enclosed_bounds(
    curve: &BSplineCurve,
    domain: &Extent1d,
    speed_goal: f64,
    radius_goal: f64,
) -> Option<SpanBounds> {
    use crate::blend::fillet_section::interval::Ivl;
    use crate::nurbs::curve_enclosure::{curve_derivs_over_centred, NurbsCurve};
    let cn = NurbsCurve::of(curve).ok()?;
    // a degree the searches cannot take (their Bezier segments, `sm_CreateBezSegments`) fails
    // the tests as the fork does (issue_2009): the searches run and fail
    if cn.p >= crate::nurbs::nurbs_crv::MAX_DEGREE {
        return None;
    }
    let (lo, hi) = (domain.min(), domain.max());
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return None;
    }
    // a piece's bounds: the speed's and the radius's, both proved
    let piece = |k: usize, a: f64, b: f64| -> Option<(f64, f64)> {
        let d = curve_derivs_over_centred(&cn, Ivl::new(a, b), 2, Some(k)).ok()?;
        let (d1, d2) = (d.get(1)?, d.get(2)?);
        let sq = |x: Ivl| x * x;
        let mig = |x: Ivl| Ivl::from(x.mig());
        let speed = (sq(mig(d1.x)) + sq(mig(d1.y)) + sq(mig(d1.z))).sqrt().lo;
        if !(speed.is_finite() && speed > 0.0) {
            return None;
        }
        let cross = [
            d1.y * d2.z - d1.z * d2.y,
            d1.z * d2.x - d1.x * d2.z,
            d1.x * d2.y - d1.y * d2.x,
        ];
        let turn = (sq(Ivl::from(cross[0].mag()))
            + sq(Ivl::from(cross[1].mag()))
            + sq(Ivl::from(cross[2].mag())))
        .sqrt()
        .hi;
        let radius = if turn == 0.0 {
            f64::INFINITY
        } else if turn.is_finite() {
            let s = Ivl::from(speed);
            (s * s * s / Ivl::from(turn)).lo
        } else {
            0.0
        };
        Some((
            speed,
            if radius.is_nan() {
                0.0
            } else {
                radius.max(0.0)
            },
        ))
    };
    let mut bounds = SpanBounds {
        speed: f64::INFINITY,
        radius: f64::INFINITY,
    };
    let mut any = false;
    for k in cn.p..cn.n {
        let (Some(&u0), Some(&u1)) = (cn.u.get(k), cn.u.get(k + 1)) else {
            return None;
        };
        // a repeated knot has no span; a span outside the domain is not the test's
        if u0.is_nan() || u1.is_nan() || u0 >= u1 || u1 <= lo || u0 >= hi {
            continue;
        }
        let (a, b) = (u0.max(lo), u1.min(hi));
        let mut parts = 1usize;
        let (speed, radius) = loop {
            let mut got = Some((f64::INFINITY, f64::INFINITY));
            for i in 0..parts {
                let pa = if i == 0 {
                    a
                } else {
                    a + (b - a) * i as f64 / parts as f64
                };
                let pb = if i + 1 == parts {
                    b
                } else {
                    a + (b - a) * (i + 1) as f64 / parts as f64
                };
                got = match (got, piece(k, pa, pb)) {
                    (Some((s0, r0)), Some((s1, r1))) => Some((s0.min(s1), r0.min(r1))),
                    _ => None,
                };
                if got.is_none() {
                    break;
                }
            }
            let clears = got
                .is_some_and(|(s, r)| bound_clears(s, speed_goal) && bound_clears(r, radius_goal));
            if clears || parts >= ENCLOSED_PIECES {
                break got?;
            }
            parts *= 2;
        };
        bounds.speed = bounds.speed.min(speed);
        bounds.radius = bounds.radius.min(radius);
        any = true;
    }
    any.then_some(bounds)
}

/// The most pieces [`curve_box_diagonal`] halves on one curve.
const BOX_HALVINGS: usize = 256;

/// How far, relative to the control box's diagonal, a piece's enclosure may pass the box
/// known to be reached by the curve before [`curve_box_diagonal`] halves the piece.
const BOX_SLACK: f64 = 1e-6;

/// Not upstream (tangency-labs/solidcraft#29630): the diagonal of the box of `curve` itself
/// over `domain`, where `control_diagonal` is that of its control points' box. The control
/// points' box depends on how the curve is written: raising the degree or inserting a knot
/// changes it and leaves the curve as it is, so a length read from it gives one shape two
/// answers. A parabola `x = L (2 t - 1)^2` has `x` in `[0, L]`, but written with degree 4 its
/// control points run from `-L / 3` to `L`.
///
/// The result is never below the true diagonal: every piece of the curve is enclosed in
/// rounded intervals
/// ([`curve_derivs_over_centred`](crate::nurbs::curve_enclosure::curve_derivs_over_centred)),
/// and the box holds every enclosure. A piece is halved while its enclosure passes the box
/// the curve is proved to reach (the enclosures of its points at the pieces' ends and middles)
/// by more than [`BOX_SLACK`], up to [`BOX_HALVINGS`] halvings. It is never above
/// `control_diagonal`, which is returned where the curve cannot be enclosed.
pub fn curve_box_diagonal(curve: &BSplineCurve, domain: &Extent1d, control_diagonal: f64) -> f64 {
    enclosed_box_diagonal(curve, domain, control_diagonal * BOX_SLACK)
        .filter(|d| d.is_finite())
        .map_or(control_diagonal, |d| d.min(control_diagonal))
}

/// [`curve_box_diagonal`]'s enclosure; `None` when the curve has no NURBS data, a degree the
/// searches cannot take, or an enclosure fails.
fn enclosed_box_diagonal(curve: &BSplineCurve, domain: &Extent1d, slack: f64) -> Option<f64> {
    use crate::blend::fillet_section::interval::Ivl;
    use crate::nurbs::curve_enclosure::{curve_derivs_over_centred, NurbsCurve};
    let mut cn = NurbsCurve::of(curve).ok()?;
    // `of` merges knots within the knot tolerance; the radius search reads them as stored, and
    // the box has to be that curve's
    let stored = curve.nurb_ref().ok()?.knots();
    if stored.len() != cn.u.len() {
        return None;
    }
    cn.u = stored.to_vec();
    if cn.p >= crate::nurbs::nurbs_crv::MAX_DEGREE {
        return None;
    }
    let (lo, hi) = (domain.min(), domain.max());
    // the curve's coordinates over a piece of the knot span `k`
    let over = |k: usize, a: f64, b: f64| -> Option<[Ivl; 3]> {
        let d = curve_derivs_over_centred(&cn, Ivl::new(a, b), 0, Some(k)).ok()?;
        let p = d.first()?;
        let c = [p.x, p.y, p.z];
        c.iter()
            .all(|i| i.lo.is_finite() && i.hi.is_finite())
            .then_some(c)
    };
    // per axis: values the curve is proved to go down to and up to
    let mut reached = [(f64::INFINITY, f64::NEG_INFINITY); 3];
    let reach = |reached: &mut [(f64, f64); 3], point: [Ivl; 3]| {
        for (r, c) in reached.iter_mut().zip(point) {
            *r = (r.0.min(c.hi), r.1.max(c.lo));
        }
    };
    let mut pieces = std::collections::VecDeque::new();
    for k in cn.p..cn.n {
        let (&u0, &u1) = (cn.u.get(k)?, cn.u.get(k + 1)?);
        // a repeated knot has no span; a span outside the domain is not the curve's
        if u0.is_nan() || u1.is_nan() || u0 >= u1 || u1 <= lo || u0 >= hi {
            continue;
        }
        let (a, b) = (u0.max(lo), u1.min(hi));
        reach(&mut reached, over(k, a, a)?);
        reach(&mut reached, over(k, b, b)?);
        pieces.push_back((k, a, b));
    }
    if pieces.is_empty() {
        return None;
    }
    let mut held = [(f64::INFINITY, f64::NEG_INFINITY); 3];
    let mut halvings = 0usize;
    while let Some((k, a, b)) = pieces.pop_front() {
        let piece = over(k, a, b)?;
        let passes = piece
            .iter()
            .zip(&reached)
            .any(|(c, r)| c.lo < r.0 - slack || c.hi > r.1 + slack);
        let m = 0.5 * (a + b);
        if passes && halvings < BOX_HALVINGS && a < m && m < b {
            halvings += 1;
            reach(&mut reached, over(k, m, m)?);
            pieces.push_back((k, a, m));
            pieces.push_back((k, m, b));
            continue;
        }
        for (h, c) in held.iter_mut().zip(piece) {
            *h = (h.0.min(c.lo), h.1.max(c.hi));
        }
    }
    let [x, y, z] = held.map(|(lo, hi)| hi - lo);
    Some(Vec3::new(x, y, z).length())
}

/// The distance from the origin to the triangle `a, b, c` (any of them may coincide): to
/// its plane where the origin projects inside it, else to the nearest of its sides (the
/// triangle's Voronoi regions; Ericson, *Real-Time Collision Detection*, 5.1.5).
fn origin_distance_to_triangle(a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let segment = |p: Vec3, q: Vec3| {
        let d = q - p;
        let len2 = d.dot(d);
        let t = if len2 > 0.0 {
            (-p.dot(d) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p + d * t).length()
    };
    let sides = || segment(a, b).min(segment(b, c)).min(segment(c, a));
    let (ab, ac) = (b - a, c - a);
    let normal = ab.cross(ac);
    let n2 = normal.dot(normal);
    if n2.is_nan() || n2 <= 0.0 {
        return sides();
    }
    // the origin's projection onto the plane, in barycentric coordinates
    let ap = -a;
    let (v, w) = (ap.cross(ac).dot(normal) / n2, ab.cross(ap).dot(normal) / n2);
    if v >= 0.0 && w >= 0.0 && v + w <= 1.0 {
        let d = a.dot(normal).abs() / n2.sqrt();
        if d.is_finite() {
            return d;
        }
    }
    sides()
}

/// The `SM_ASSERT_*_REPORT` macros of `AssertValid` (`SM_LEVEL_0` tests, so the
/// predicate always runs): `true` when `passed`; otherwise, with a list, a report for
/// test `test_index` (tolerance `tol`, value `val`, then `set` applied) is added
/// unless an equal one is there.
pub fn report(
    list: &mut Option<&mut AssertArray>,
    key: ObjectKey,
    test_index: u64,
    passed: bool,
    tol: f64,
    val: f64,
    set: impl FnOnce(&mut AssertReport),
) -> Result<bool> {
    if passed {
        if let Some(l) = list.as_deref_mut() {
            l.set_last_add(false);
        }
        return Ok(true);
    }
    if let Some(l) = list.as_deref_mut() {
        let mut r = AssertReport::new(ReportSpec {
            reporter: Some(key),
            test_index,
            test_class: labels::B_SPLINE_CURVE_TYPE,
            owner: Some(key),
            owner_type: labels::B_SPLINE_CURVE_TYPE,
            owner_type_string: Some("SmBSplineCurve"),
            other: None,
            other_type: 0,
            other_type_string: Some("NULL"),
            tol3d: tol3d(tol),
            value: val,
            list_index: 0,
            message: None,
        })?;
        set(&mut r);
        l.add_unique_delete_duplicate(r);
    }
    Ok(false)
}

/// `SM_ASSERT_BOOLEAN_REPORT`: [`report`] without tolerance and value.
pub fn bool_report(
    list: &mut Option<&mut AssertArray>,
    key: ObjectKey,
    test_index: u64,
    passed: bool,
) -> Result<bool> {
    report(
        list,
        key,
        test_index,
        passed,
        UNDEF_DOUBLE,
        UNDEF_DOUBLE,
        |_| {},
    )
}
