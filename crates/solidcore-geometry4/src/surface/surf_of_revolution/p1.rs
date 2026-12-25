// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p1` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::CurvePropertyType;
use crate::curve::ellipse::EllipseOptions;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, transform_point_to_start_plane, StartPlanePoint,
};
use crate::geom::geom_utility::p2::{intersect_two_planes, PlanesIntersection};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{are_same, is_zero, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::det;
use crate::math::{rad_to_deg, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest as CurveBoxRequest};
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, SurfParamType,
};
use crate::surface::surface::p2::scale_step_angular_derivatives;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p2::SURF_OF_REVOLUTION_TYPE;

pub const OP_GEN: &str = "surface::surf_of_revolution::p1::SurfOfRevolution::gen_curve";
pub const OP_CANONICAL: &str = "surface::surf_of_revolution::p1::SurfOfRevolution::create_canonical";
pub const OP_REBUILD: &str =
    "surface::surf_of_revolution::p1::SurfOfRevolution::rebuild_polar_converter";
pub const OP_DIRECTRIX: &str =
    "surface::surf_of_revolution::p1::SurfOfRevolution::create_directrix_at_generator_param";
pub const OP_EVAL_STEP: &str = "surface::surf_of_revolution::p1::SurfOfRevolution::evaluate_step";
pub const OP_ISO_CIRCLES: &str = "surface::surf_of_revolution::p1::test_for_iso_circles";
pub const OP_XPLANE: &str = "surface::surf_of_revolution::p1::SurfOfRevolution::intersect_with_plane";

/// The generator's handle in `IntersectWithPlane`'s property analysis: its natural
/// interval (what upstream reads through the curve pointer).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenHandle(pub Extent1d);

impl SolutionObject for GenHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

pub const fn not_b_spline() -> SolidError {
    SolidError::invalid_input(OP_GEN, "generator is not derived from SmBSplineCurve")
}

/// The outputs of [`test_for_iso_circles`] (`sm_TestForIsoCircles`).
#[allow(clippy::struct_excessive_bools)] // upstream's six independent out-flags
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IsoCircles {
    /// Every tested non-degenerate iso curve is a circular arc (`rbFoundCircles`).
    pub found_circles: bool,
    /// They lie on parallel planes (`rbParallelPlanes`).
    pub parallel_planes: bool,
    /// They lie on one plane (`rbSamePlane`).
    pub same_plane: bool,
    /// Their centres are on one axis (`rbCoaxialCenters`).
    pub coaxial_centers: bool,
    /// Their planes share one line (`rbCommonAxis`, torus minor circles).
    pub common_axis: bool,
    /// They all start and end on the same planes (`rbPlanarGenCurve`).
    pub planar_gen_curve: bool,
    /// Radius of the first non-degenerate iso curve (`rdRadius`).
    pub radius: Option<f64>,
    /// Its start and end angles in degrees (`rAngles`).
    pub angles: Option<Extent1d>,
    /// Its reference frame (`rReferenceFrame`).
    pub reference_frame: Option<Axis2Placement>,
    /// A point of the common line of the iso planes (`rCommonLinePoint`).
    pub common_line_point: Option<Point3>,
    /// Its unit direction (`rCommonLineVec`).
    pub common_line_vec: Option<Vec3>,
    /// Not upstream (#15039): the conditioning of the first iso curve's end angle, as
    /// [`end_angle_conditioning`] gives it; `None` where it could not be read.
    pub end_conditioning: Option<f64>,
}

/// Not upstream: whether a circle of radius `near`, its centre's coordinates up to
/// `coordinate`, gives a direction (its x-axis, the angles measured on it) too rounded to use
/// at the radius `far` of another circle of the same revolution. A direction taken from a
/// circle's points carries their rounding over the circle's radius, so it moves a point at
/// `far` by `f64::EPSILON * coordinate * far / near`; lost is where that passes the
/// analytic checks' tolerance there, `10 * EFF_ZERO * (1 + size)` (test 8 of a surface of
/// revolution, [`crate::surface::surface::assert_valid`]), the size taken as `coordinate + far`.
pub fn circle_direction_is_lost(near: f64, far: f64, coordinate: f64) -> bool {
    far > near
        && f64::EPSILON * coordinate * (far / near) > 10.0 * EFF_ZERO * (1.0 + coordinate + far)
}

/// The first entry of an evaluation.
pub fn first(v: &[Vec3]) -> Result<Vec3> {
    v.first()
        .copied()
        .ok_or(SolidError::invalid_input(OP_EVAL_STEP, "empty evaluation"))
}

// ---- sm_TestForIsoCircles --------------------------------------------------------------

/// Not upstream (#15039): how far `IsArc`'s end angle moves, in radians times the radius,
/// per unit each of its four points moves, summed over the points: `S` with `|δθ| <= S δ /
/// r` when every point is within `δ` of its exact place. `IsArc` (`is_arc_base`) fits the
/// circle through its samples at `0`, `0.45` and `0.9` of `curve`'s interval and reads the
/// end point's angle from the first sample, so with the samples at angles `α_1 = 0`, `α_2`,
/// `α_3` and the end at `T` on the circle of radius `r` (read off `frame`, the fit's):
/// a sample moved along its normal `n_i` moves the centre and radius by `M⁻¹`, `M` the rows
/// `(cos α_i, sin α_i, 1)` (the circumcircle `n_i · (δp_i - δc) = δr`); a move along a
/// tangent does not move the centre. The angle `θ = ∠(p_e - c) - ∠(p_1 - c)` moves by
/// `(t_e · δp_e - t_1 · δp_1 + (t_1 - t_e) · δc) / r`, so with `w = (t_1 - t_e)ᵀ M⁻¹` (its
/// first two rows) `S = 1 + sqrt(1 + w_1²) + |w_2| + |w_3|`. A move out of the circle's
/// plane moves `θ` only to second order. This is the first-order sensitivity; it is 6.02
/// for a half turn sampled uniformly, 5.98 for one of two rational quarter turns, and grows
/// without bound as two samples close in, so it is read from the fit, not assumed.
///
/// `None` where a sample cannot be evaluated or `M` is singular.
pub fn end_angle_conditioning(
    curve: &BSplineCurve,
    frame: &Axis2Placement,
    end_ang_deg: f64,
) -> Option<f64> {
    let interval = curve.natural_interval();
    let (c, x, y) = (frame.origin(), frame.x_axis(), frame.y_axis());
    let mut alpha = [0.0_f64; 3];
    for (a, at) in alpha.iter_mut().zip([0.0, 0.45, 0.9]) {
        let d = curve.evaluate_point(interval.evaluate(at)).ok()? - c;
        *a = det::atan2(y.dot(d), x.dot(d));
    }
    let [a1, a2, a3] = alpha;
    let end = end_ang_deg.to_radians();
    // M⁻¹ by its cofactors: M = [[cos a_i, sin a_i, 1]] (rows i)
    let rows = [
        [det::cos(a1), det::sin(a1), 1.0],
        [det::cos(a2), det::sin(a2), 1.0],
        [det::cos(a3), det::sin(a3), 1.0],
    ];
    let [[m00, m01, m02], [m10, m11, m12], [m20, m21, m22]] = rows;
    let det = m00 * (m11 * m22 - m12 * m21) - m01 * (m10 * m22 - m12 * m20)
        + m02 * (m10 * m21 - m11 * m20);
    if det.abs().partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
        return None;
    }
    // the first two rows of M⁻¹ (columns i are the samples)
    let inv0 = [
        (m11 * m22 - m12 * m21) / det,
        (m02 * m21 - m01 * m22) / det,
        (m01 * m12 - m02 * m11) / det,
    ];
    let inv1 = [
        (m12 * m20 - m10 * m22) / det,
        (m00 * m22 - m02 * m20) / det,
        (m02 * m10 - m00 * m12) / det,
    ];
    // t_1 - t_e, tangents at the first sample and the end
    let (g0, g1) = (-det::sin(a1) + det::sin(end), det::cos(a1) - det::cos(end));
    let mut w = [0.0; 3];
    for ((wi, a), b) in w.iter_mut().zip(inv0).zip(inv1) {
        *wi = g0 * a + g1 * b;
    }
    let [w1, w2, w3] = w;
    let s = 1.0 + (1.0 + w1 * w1).sqrt() + w2.abs() + w3.abs();
    s.is_finite().then_some(s)
}

#[cfg(feature = "test-support")]
thread_local! {
    /// Iso curves [`test_for_iso_circles`] made on this thread, for the tests' work counts.
    pub static ISO_CURVES_TESTED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// WR-743: nearly parallel iso-circle planes (`tilt` = |n1 x n2|) are one plane when every point of
/// each circle is within `tol_3d` of the other circle's plane: that circle's centre offset from the
/// other plane plus its own radius * tilt. Each circle is bounded by its own radius.
pub fn circles_in_one_plane(
    (o1, n1, r1): (Point3, Vec3, f64),
    (o2, n2, r2): (Point3, Vec3, f64),
    tilt: f64,
    tol_3d: f64,
) -> bool {
    let d = o2 - o1;
    d.dot(n1).abs() + r2 * tilt <= tol_3d && d.dot(n2).abs() + r1 * tilt <= tol_3d
}

/// The rotation a sweep window of `span_deg` degrees makes (#2928): a revolution turns
/// at most once, so a window past a whole turn by no more than the rounding of its
/// ends' angles (`SM_EFF_ZERO` relative to the turn, the scale of its ends, which lie
/// within [-360, 360]) is that whole turn. A STEP window of a whole turn whose ends sit
/// a rounding error either side of ±180° (u -180.0000000000005 to 179.99999999999955)
/// spans 360.00000000000006: built as is, its sweep circle is refused past 360.
/// Any other span is kept, so a window more than a rounding error past a turn is
/// still refused by the circle.
pub fn sweep_span_deg(span_deg: f64) -> f64 {
    const TURN: f64 = 360.0;
    if span_deg > TURN && span_deg - TURN <= EFF_ZERO * TURN {
        TURN
    } else {
        span_deg
    }
}
