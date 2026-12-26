// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::ellipse::p2::*;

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
use crate::geom::tol::{
    are_same, are_same_to_tol, context_zone_tol_3d, is_zero, is_zero_to_tol, SmallTopoType,
};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    HALF_PI, PI, TWO_PI,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOW;

/// Only a private query Kernel has an owner; source-frame observers do not.
pub fn charge_query(k: &Kernel, amount: Option<u64>, operation: &'static str) -> Result<()> {
    crate::nurbs::crv_basic::charge_conic_work(k.context.proof_work(), amount, operation)
}

pub fn charge_compact_source(
    k: &Kernel,
    source: Option<&crate::nurbs::crv_basic::Curve>,
    operation: &'static str,
) -> Result<()> {
    if let Some(work) = k.context.proof_work() {
        // EXACT native-copy half: compact32N+8K, wrapper120 and N+K events.
        let cost = match source {
            Some(source) => u64::try_from(source.cpts().len())
                .ok()
                .and_then(|n| n.checked_mul(33))
                .and_then(|n| {
                    n.checked_add(u64::try_from(source.knots().len()).ok()?.checked_mul(9)?)
                })
                .and_then(|n| n.checked_add(120)),
            None => Some(0),
        };
        crate::nurbs::crv_basic::charge_conic_work(Some(work), cost, operation)?;
    }
    Ok(())
}

/// The weight of control point `i` of `curve`'s NURB, `1` for a non-rational NURB.
///
/// # Errors
///
/// `InvalidInput` when the NURB has no control point `i` (a polar table that does not
/// match its curve); those of the NURB.
pub fn span_weight(curve: &Ellipse, i: usize) -> Result<f64> {
    let p = curve.base.control_points()?.get(i).ok_or_else(|| {
        SolidError::invalid_input(
            OP_TO_NURBS,
            "polar conversion table has more spans than its curve",
        )
    })?;
    Ok(if p.w == NOW { 1.0 } else { p.w })
}

// ---- the polar conversion table -------------------------------------------------------

/// The table converting between the polar (STEP) angles of a circular degree 2
/// B-spline and its NURB parameters (`SmPolarConversion`): matching lists of the
/// natural knots and their angles in degrees, and per span whether the conversion is
/// exact (constant span weights).
///
/// Conversion within a span uses (CAGD, Hoschek/Lasser, p. 157)
/// `cos(angle) = ((1-t)^2 + 2t(1-t)cos(theta) + t^2 cos(2 theta)) / ((1-t)^2 +
/// 2t(1-t)cos(theta) + t^2)` with `theta` half the span angle.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PolarConversion {
    /// `m_bPolarConversionPossible`: the tables are set up.
    pub possible: bool,
    /// `m_vNaturalKnots`.
    pub natural_knots: Vec<f64>,
    /// `m_vAngles`: the angle (degrees) of every natural knot.
    pub angles: Vec<f64>,
    /// `m_vExactConversion`: per span, `TRUE` when the span weights are constant.
    pub exact_conversion: Vec<bool>,
    /// `m_cpCurve != NULL` (the curve is always the owning ellipse, borrowed).
    pub has_curve: bool,
}

impl PolarConversion {
    /// `SmPolarConversion_TYPE` (`CONT_BASE_TYPE + 84`).
    pub const TYPE: i64 = POLAR_CONVERSION_TYPE;

    /// An empty table without curve; conversion not possible (`SmPolarConversion()`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            possible: false,
            natural_knots: Vec::new(),
            angles: Vec::new(),
            exact_conversion: Vec::new(),
            has_curve: false,
        }
    }

    /// Whether the tables are set up (`IsPolarConversionPossible`).
    #[must_use]
    pub const fn is_polar_conversion_possible(&self) -> bool {
        self.possible
    }

    /// Sets the "tables are set up" flag (`SetPolarConversionPossible`).
    pub fn set_polar_conversion_possible(&mut self, possible: bool) {
        self.possible = possible;
    }

    /// `SetContext`: only a non-borrowed curve takes the context; the curve here is
    /// always borrowed and contexts are not modelled, so nothing changes.
    pub fn set_context(&mut self) {}

    /// `"SmPolarConversion"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmPolarConversion"
    }

    /// `SmPolarConversion_TYPE` (`GetClassType`).
    #[must_use]
    pub const fn class_type(&self) -> i64 {
        Self::TYPE
    }

    /// The natural knots (`m_vNaturalKnots`).
    #[must_use]
    pub fn natural_knots(&self) -> &[f64] {
        &self.natural_knots
    }

    /// The angle in degrees of every natural knot (`m_vAngles`).
    #[must_use]
    pub fn angles(&self) -> &[f64] {
        &self.angles
    }

    /// Per span, whether the conversion is exact (`m_vExactConversion`).
    #[must_use]
    pub fn exact_conversion(&self) -> &[bool] {
        &self.exact_conversion
    }

    /// Whether the table has been attached to a curve (`m_cpCurve != NULL`).
    #[must_use]
    pub const fn has_curve(&self) -> bool {
        self.has_curve
    }

    /// `operator==`: same flag and table sizes, knots and angles equal within
    /// `SM_EFF_ZERO` (the exactness flags are only counted, as upstream).
    #[must_use]
    pub fn approx_eq(&self, other: &Self) -> bool {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return true;
        }

        // check equivalence of these objects (bHasCurve is FALSE: the curve is borrowed)
        let mut rtn = self.possible == other.possible
            && self.natural_knots.len() == other.natural_knots.len()
            && self.angles.len() == other.angles.len()
            && self.exact_conversion.len() == other.exact_conversion.len();

        // check real array values
        if rtn {
            for (a, b) in self.natural_knots.iter().zip(&other.natural_knots) {
                if !rtn {
                    break;
                }
                rtn &= is_zero(a - b);
            }
            for (a, b) in self.angles.iter().zip(&other.angles) {
                if !rtn {
                    break;
                }
                rtn &= is_zero(a - b);
            }
        }
        rtn
    }

    /// The NURB parameter of the angle `angle_deg` in the span from
    /// `start_nurb`/`start_angle_deg` to `end_nurb`/`end_angle_deg` whose first and last
    /// weights are `end_weights` (`AngleParamToNurbParam`): the root `s` in `[0, 1]` of
    /// the span's quadratic, taken to the span's own weights and scaled to the span.
    /// Angles within `SM_EFF_ZERO_DEG` of an end give that end.
    ///
    /// The quadratic is that of a span in standard form, its end weights equal
    /// (Hoschek/Lasser; see [`PolarConversion`]). Not upstream, which uses `s` for every
    /// span: an arc split off a longer arc away from its middle has end weights
    /// `w0 != w2`. The rational quadratic `(B0 w0 P0 + B1 w1 P1 + B2 w2 P2) / (B0 w0 + B1
    /// w1 + B2 w2)`, `B = ((1 - u)^2, 2 u (1 - u), u^2)`, is unchanged as a point set
    /// under `u = l s / ((1 - s) + l s)`, `l > 0`: then `1 - u = (1 - s) / ((1 - s) + l
    /// s)`, so `B(u)` is `((1 - s)^2, 2 l s (1 - s), l^2 s^2)` over the common factor
    /// `((1 - s) + l s)^2`, which cancels, and in `s` the weights are `(w0, l w1, l^2
    /// w2)`. With `l = sqrt(w0 / w2)` the end weights are equal: the span in `s` is in
    /// standard form. Equal end weights give `l = 1` and `u = s`.
    ///
    /// On short spans (`|theta| < 0.1` rad, `< ~11.5` deg) or angles close to the span
    /// start (`|angle - start| < 0.01` rad, `< ~0.57` deg) on any valid arc span
    /// (`|theta| < pi / 2`), the quadratic's `1 - cos(theta)` and `cos(a) - 1` terms suffer
    /// catastrophic cancellation (on a `0.0018` deg seam span of a large sphere, losing ~10
    /// digits and leaving point inversion off beyond Ellipse test 1's tolerance). In that
    /// regime the equivalent half-angle identity `tan(a / 2) = s sin(theta) / ((1 - s) + s
    /// cos(theta))` rearranges to `s / (1 - s) = sin(a / 2) / sin(theta - a / 2)` and
    /// combines with the end-weight reparameterization into
    /// `u = l sin(a / 2) / (sin(theta - a / 2) + l sin(a / 2))`, written directly from
    /// `(angle - start) / 2` and `(end - angle) / 2` with no cancellation. Outside that
    /// regime the quadratic keeps at least ~14 digits of angular accuracy (distance error
    /// `< 2e-14 * R`, well inside `EFF_ZERO * (1 + R)`) and preserves existing rounding.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the angle is outside the span, the quadratic has no real root in
    /// `[0, 1]`, or the half-angle ratio does not land in `[0, 1]`; `InvalidInput` when an
    /// end weight is not positive and finite (not an arc).
    pub fn angle_param_to_nurb_param(
        start_nurb: f64,
        end_nurb: f64,
        start_angle_deg: f64,
        end_angle_deg: f64,
        angle_deg: f64,
        end_weights: (f64, f64),
    ) -> Result<f64> {
        // locals
        let theta = (end_angle_deg - start_angle_deg) / 2.0 * PI / 180.0;
        let angle_tol = EFF_ZERO_DEG;

        // watch out for periodicity
        let ivl = Extent1d::from_min_max(
            min2(start_angle_deg, end_angle_deg),
            max2(start_angle_deg, end_angle_deg),
        );
        let inside = ivl.contains_value(angle_deg, 0.0); // Note, don't check 'periodic'. [B90]
        let unclamped = angle_deg;
        let angle_deg = ivl.clamp_value(angle_deg);

        if !inside {
            return Err(SolidError::curve(
                OP_ANGLE,
                CurveFailure::AngleOutsideArc {
                    angle_deg: unclamped,
                    start_deg: start_angle_deg,
                    end_deg: end_angle_deg,
                },
            ));
        }

        // take the standard form's T to the span's own weights (see above)
        let (w0, w2) = end_weights;
        let lambda = (w0 / w2).sqrt();
        if !(w0 > 0.0 && w2 > 0.0 && lambda.is_normal()) {
            return Err(SolidError::invalid_input(
                OP_ANGLE,
                "the span's end weights are not positive and finite",
            ));
        }

        // quick convert end parameters
        if (angle_deg - start_angle_deg).abs() < angle_tol {
            return Ok(start_nurb);
        } else if (angle_deg - end_angle_deg).abs() < angle_tol {
            return Ok(end_nurb);
        }

        // Convert to radians relative to the start of the span.
        let angle_rad = (angle_deg - start_angle_deg) * PI / 180.0;

        // Where `1 - cos(theta)` or `cos(angle_rad) - 1` would cancel in the quadratic
        // (short spans or angles near `start_angle_deg` on a valid `< 180` deg span), use
        // the exact cancellation-free half-angle form.
        if theta.abs() < HALF_PI && (theta.abs() < 0.1 || angle_rad.abs() < 1e-2) {
            let half_deg_to_rad = 0.5 * PI / 180.0;
            let s_start = det::sin((angle_deg - start_angle_deg) * half_deg_to_rad);
            let s_end = det::sin((end_angle_deg - angle_deg) * half_deg_to_rad);
            let num = lambda * s_start;
            let denom = s_end + num;
            let t = num / denom;
            if !denom.is_finite() || denom == 0.0 || !(0.0..=1.0).contains(&t) {
                return Err(SolidError::curve(
                    OP_ANGLE,
                    CurveFailure::AngleHasNoNurbParameter { angle_deg },
                ));
            }
            return Ok((end_nurb - start_nurb) * t + start_nurb);
        }

        let cos_angle = det::cos(angle_rad);
        let cos_theta = det::cos(theta);
        let a = 2.0 * cos_angle * (1.0 - cos_theta) - 1.0 + 2.0 * cos_theta - det::cos(2.0 * theta);
        let b = 2.0 * cos_angle * (-1.0 + cos_theta) + 2.0 - 2.0 * cos_theta;
        let c = cos_angle - 1.0;

        let mut d = b * b - 4.0 * a * c;
        if d < 0.0 {
            return Err(SolidError::curve(
                OP_ANGLE,
                CurveFailure::AngleHasNoNurbParameter { angle_deg },
            ));
        }

        d = d.sqrt();
        let mut t = (-b + d) / (2.0 * a);
        if !(0.0..=1.0).contains(&t) {
            t = (-b - d) / (2.0 * a);
            if !(0.0..=1.0).contains(&t) {
                return Err(SolidError::curve(
                    OP_ANGLE,
                    CurveFailure::AngleHasNoNurbParameter { angle_deg },
                ));
            }
        }

        let t = lambda * t / ((1.0 - t) + lambda * t);
        Ok((end_nurb - start_nurb) * t + start_nurb)
    }
}

/// An ellipse or circle (`SmEllipse`): `E(s) = O + rx cos(s) X + ry sin(s) Y` for the
/// angle `s` (degrees) in the STEP domain (`-360 <= min <= max <= 360`, at most 360
/// long), plus its rational quadratic B-spline and the polar conversion table between
/// the two parameterisations. `inside_out` ellipses (sphere and torus generating
/// curves) run their NURB opposite to the STEP domain.
#[derive(Debug, Clone)]
pub struct Ellipse {
    /// The `SmBSplineCurve` base object.
    pub base: BSplineCurve,
    /// `m_vPosition`: origin, X axis and Y axis.
    pub position: Axis2Placement,
    /// `m_vAnalDomain`: the angular domain in degrees.
    pub anal_domain: Extent1d,
    /// `m_dRadiusAtXAxis`.
    pub radius_x: f64,
    /// `m_dRadiusAtYAxis`.
    pub radius_y: f64,
    /// `m_vPolarConverter`.
    pub polar: PolarConversion,
    /// `m_bInsideOut`.
    pub inside_out: bool,
    /// The object is an `SmCircle` (the derived class; unit `curve.ellipse_p1`).
    pub circle: bool,
}

impl Ellipse {
    /// Not upstream: the same ellipse by definition, exactly (IEEE `==`; a NaN
    /// refuses): the same B-spline part ([`BSplineCurve::same_definition`]), and
    /// placement, domain, radii, polar conversion table, `inside_out` and the circle
    /// marker equal.
    #[must_use]
    pub fn same_definition(&self, other: &Self) -> bool {
        self.base.same_definition(&other.base)
            && self.position == other.position
            && self.anal_domain == other.anal_domain
            && self.radius_x == other.radius_x
            && self.radius_y == other.radius_y
            && self.polar == other.polar
            && self.inside_out == other.inside_out
            && self.circle == other.circle
    }

    /// Exact evaluation copy without the B-spline copy constructor's knot fix-up.
    pub fn clone_exact_bounded(&self) -> Self {
        Self {
            base: self.base.clone_exact(),
            position: self.position,
            anal_domain: self.anal_domain,
            radius_x: self.radius_x,
            radius_y: self.radius_y,
            polar: self.polar.clone(),
            inside_out: self.inside_out,
            circle: self.circle,
        }
    }

    /// `SmEllipse_TYPE` (`CURV_BASE_TYPE + 22`).
    pub const TYPE: i64 = ELLIPSE_TYPE;

    // ---- construction -----------------------------------------------------------------

    /// The empty ellipse of dimension `dim` that `ReadFromDB` fills (`SmEllipse(lDim,
    /// cpContext)`): no NURB, the identity placement, the "inside out" domain, zero
    /// radii, an empty polar table; `m_bInsideOut`, uninitialised upstream, is
    /// `false`.
    #[must_use]
    pub const fn empty(dim: u64) -> Self {
        Self {
            base: BSplineCurve::new(dim),
            position: Axis2Placement::IDENTITY,
            anal_domain: Extent1d::new(),
            radius_x: 0.0,
            radius_y: 0.0,
            polar: PolarConversion::new(),
            inside_out: false,
            circle: false,
        }
    }

    // ---- access -----------------------------------------------------------------------

    /// The `SmBSplineCurve` base object.
    #[must_use]
    pub const fn base(&self) -> &BSplineCurve {
        &self.base
    }

    /// Enables evaluation beyond the natural interval, without changing the NURB
    /// or STEP domain (inherited `SmBSplineCurve::SetOutOfBoundsEnabled`).
    pub fn set_out_of_bounds_enabled(&mut self, enabled: bool) {
        self.base.set_out_of_bounds_enabled(enabled);
    }

    /// The `SmBSplineCurve` base object, mutable (for the base-class edits).
    pub fn base_mut(&mut self) -> &mut BSplineCurve {
        &mut self.base
    }

    /// The polar conversion table (`m_vPolarConverter`).
    #[must_use]
    pub const fn polar_converter(&self) -> &PolarConversion {
        &self.polar
    }

    /// The STEP (angular) domain in degrees (`GetSTEPInterval`).
    #[must_use]
    pub const fn step_interval(&self) -> Extent1d {
        self.anal_domain
    }

    /// Replaces the STEP domain without touching the NURB (`SetSTEPInterval`; can
    /// make the curve inconsistent, meant for very temporary changes).
    pub fn set_step_interval(&mut self, domain: Extent1d) {
        self.anal_domain = domain;
    }

    /// Always `2` (`GetDegree`).
    #[must_use]
    pub const fn degree(&self) -> usize {
        2
    }

    /// The start of the STEP domain in degrees (`GetStartAngleDeg`).
    #[must_use]
    pub const fn start_angle_deg(&self) -> f64 {
        self.anal_domain.min()
    }

    /// The end of the STEP domain in degrees (`GetEndAngleDeg`).
    #[must_use]
    pub const fn end_angle_deg(&self) -> f64 {
        self.anal_domain.max()
    }

    /// The placement: center, X axis and Y axis (`GetPosition`).
    #[must_use]
    pub const fn position(&self) -> &Axis2Placement {
        &self.position
    }

    /// The radius at the 0 degree point (`GetXRadius`).
    #[must_use]
    pub const fn x_radius(&self) -> f64 {
        self.radius_x
    }

    /// The radius at the 90 degree point (`GetYRadius`).
    #[must_use]
    pub const fn y_radius(&self) -> f64 {
        self.radius_y
    }

    /// Whether the NURB runs opposite to the STEP domain (`GetInsideOut`).
    #[must_use]
    pub const fn inside_out(&self) -> bool {
        self.inside_out
    }

    /// Always `true` (`IsAnalytic`).
    #[must_use]
    pub const fn is_analytic(&self) -> bool {
        true
    }

    /// Always [`SurfParamType::Neither`]: an ellipse is never a domain boundary
    /// (`IsDomainBoundary`).
    #[must_use]
    pub const fn is_domain_boundary(&self) -> SurfParamType {
        SurfParamType::Neither
    }

    /// `SmEllipse_TYPE`, or `SmCircle_TYPE` for a circle (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        if self.circle {
            CIRCLE_TYPE
        } else {
            Self::TYPE
        }
    }

    /// `SmEllipse_TYPE` (`GetClassType`).
    #[must_use]
    pub const fn class_type() -> i64 {
        Self::TYPE
    }

    /// `"SmEllipse_TYPE"`, or `"SmCircle_TYPE"` for a circle (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        if self.circle {
            "SmCircle_TYPE"
        } else {
            "SmEllipse_TYPE"
        }
    }

    /// `"SmEllipse"`, or `"SmCircle"` for a circle (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        if self.circle {
            "SmCircle"
        } else {
            "SmEllipse"
        }
    }

    /// True for `SmEllipse_TYPE` and the types of its bases (`IsKindOf`).
    #[must_use]
    pub fn is_kind_of(t: i64) -> bool {
        t == Self::TYPE || t == BSplineCurve::TYPE || curve_base::is_kind_of(t)
    }

    /// The canonical data: placement, radii, STEP domain and inside-out flag
    /// (`GetCanonical`).
    #[must_use]
    pub const fn canonical(&self) -> EllipseCanonical {
        EllipseCanonical {
            position: self.position,
            radius_x: self.radius_x,
            radius_y: self.radius_y,
            domain: self.anal_domain,
            inside_out: self.inside_out,
        }
    }

    /// The largest analytic domain (`GetMaxAnalyticDomain`): the domain when it spans
    /// 360 degrees, `[0, 360]` when it starts at or after 0, `[-360, 0]` when it ends at
    /// or before 0, else `[min, min + 360]`.
    #[must_use]
    pub fn max_analytic_domain(&self) -> Extent1d {
        let ivl = self.anal_domain;

        if ivl.length() > 360.0 - EFF_ZERO {
            return ivl;
        }

        if ivl.min() > 0.0 - EFF_ZERO {
            return Extent1d::from_min_max(0.0, 360.0);
        }

        if ivl.max() < 0.0 + EFF_ZERO {
            return Extent1d::from_min_max(-360.0, 0.0);
        }

        let min = ivl.min();
        Extent1d::from_min_max(min, min + 360.0)
    }

    /// True when the radii agree within the scaled zero (`IsCircle`).
    #[must_use]
    pub fn is_circle(&self) -> bool {
        let scaled_zero = EFF_ZERO * (1.0 + max2(self.x_radius().abs(), self.y_radius().abs()));

        // TRUE when radii are equal
        (self.x_radius() - self.y_radius()).abs() < scaled_zero
    }

    /// True when the larger radius is below half of `tol` or the arc (larger radius
    /// times the swept angle) is shorter than `tol`, with `tol` at least `SM_EFF_ZERO`
    /// (`IsDegenerate`; the interval argument is not used upstream).
    #[must_use]
    pub fn is_degenerate(&self, tol: f64) -> bool {
        let tol = max2(tol, EFF_ZERO);

        // characterize the arc radius and length
        let max_radius = max2(self.radius_x, self.radius_y);
        let arc_length = max_radius * self.anal_domain.length() * PI / 180.0;

        // check for small radius or short interval
        (max_radius < tol / 2.0) || (arc_length < tol)
    }

    /// Interval-aware degeneracy check for [`crate::curve::curve::Curve::is_degenerate`].
    ///
    /// - For `None` or the full natural interval, delegates to [`Self::is_degenerate`].
    /// - For a proper sub-interval `[u0, u1]` inside the underlying NURBS domain, extracts
    ///   the exact rational B-spline segment over `[u0, u1]` by knot insertion and proves
    ///   degeneracy from its control-polygon convex-hull enclosure: every control point must
    ///   have finite positive weight (guaranteeing convex-hull containment of the entire
    ///   sub-arc) and the Euclidean control-polygon bounding-box diagonal must be strictly
    ///   below `max(tol3d, SM_EFF_ZERO * (1 + max |coord|))`.
    /// - Returns `Ok(false)` conservatively when no valid NURB enclosure is available or the
    ///   interval is invalid or outside the curve's natural domain.
    ///
    /// # Errors
    ///
    /// Propagates cancellation or [`SolidError::Unported`] from the NURB operations.
    pub fn is_degenerate_on_interval(
        &self,
        tol3d: f64,
        interval: Option<&Extent1d>,
    ) -> Result<bool> {
        if self.is_degenerate(tol3d) {
            return Ok(true);
        }
        let Some(ivl) = interval else {
            return Ok(false);
        };
        if ivl.are_equal(&self.base.natural_interval(), 0.0) {
            return Ok(false);
        }
        let cur = match self.base.nurb_ref() {
            Err(e) if !e.is_unported_or_cancelled() => return Ok(false),
            r => r?,
        };
        let (u_min, u_max) = cur.param_bounds();
        let (u0, u1) = (ivl.min(), ivl.max());
        if !u0.is_finite() || !u1.is_finite() || u0 > u1 || u0 < u_min || u1 > u_max {
            return Ok(false);
        }
        if u0 == u1 {
            return Ok(true);
        }
        // Fast O(1) lower-bound reject without allocating a trimmed NURB: the chord between
        // the sub-arc's endpoints cannot exceed its diameter, so endpoints separated by at
        // least `tol_hi` prove the sub-arc is not degenerate.
        if let (Ok(p0), Ok(p1)) = (cur.eval(u0, Side::Left), cur.eval(u1, Side::Left)) {
            let scaled_zero = EFF_ZERO * (1.0 + max2(p0.max_dimension(), p1.max_dimension())) * 2.0;
            let tol_hi = max2(tol3d, scaled_zero);
            if p0.distance_squared(p1) >= tol_hi * tol_hi {
                return Ok(false);
            }
        }
        let seg = match cur.extract_seg(u0, u1) {
            Err(e) if !e.is_unported_or_cancelled() => return Ok(false),
            r => r?,
        };
        if seg.cpts().is_empty() {
            return Ok(false);
        }
        for cp in seg.cpts() {
            if cp.w != NOW && !(cp.w.is_finite() && cp.w > 0.0) {
                return Ok(false);
            }
            let p = cp.to_euclid();
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Ok(false);
            }
        }
        let b = match seg.bbox() {
            Err(e) if !e.is_unported_or_cancelled() => return Ok(false),
            r => r?,
        };
        let bx = Extent3d::from_bounds(b.xl, b.yb, b.zn, b.xr, b.yt, b.zf);
        let scaled_zero = EFF_ZERO * (1.0 + bx.max_dimension());
        let tol = max2(tol3d, scaled_zero);
        let diag = b.diagonal();
        Ok(diag.is_finite() && diag < tol)
    }

    // ---- comparison -------------------------------------------------------------------

    /// `operator==`: equal B-spline bases, placements equal within the scaled zero,
    /// equal domains, radii equal within `SM_EFF_ZERO`, equal polar tables and the same
    /// inside-out flag.
    #[must_use]
    pub fn approx_eq(&self, other: &Self) -> bool {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return true;
        }

        // first check the base
        if !self.base.approx_eq(&other.base) {
            return false;
        }

        // check equivalence of these objects
        self.position.approx_eq(&other.position)
            && self.anal_domain.are_same(&other.anal_domain)
            && is_zero(self.radius_x - other.radius_x)
            && is_zero(self.radius_y - other.radius_y)
            && self.polar.approx_eq(&other.polar)
            && self.inside_out == other.inside_out
    }

    // ---- evaluation -------------------------------------------------------------------

    /// The point and derivatives `1..=num_derivs` (at most 3) at the STEP angle
    /// `step_param` (degrees), mapped into the domain periodically or else clamped to
    /// it; derivatives are per degree (`EvaluateSTEP`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for more than 3 derivatives.
    pub fn evaluate_step(&self, step_param: f64, num_derivs: usize) -> Result<Vec<Vec3>> {
        if num_derivs > 3 {
            return Err(SolidError::curve(
                OP_EVAL_STEP,
                CurveFailure::TooManyDerivatives {
                    asked: num_derivs,
                    most: 3,
                },
            ));
        }
        Ok(self.eval_step(step_param, num_derivs))
    }

    /// The point at the STEP angle `step_param` (degrees) (`EvaluateSTEPPoint`).
    ///
    /// # Errors
    ///
    /// None (the status of [`Self::evaluate_step`] with no derivatives).
    pub fn evaluate_step_point(&self, step_param: f64) -> Result<Point3> {
        Ok(self.step_point(step_param))
    }

    /// [`Self::evaluate_step`] without derivatives.
    pub fn step_point(&self, step_param: f64) -> Point3 {
        self.eval_step(step_param, 0)
            .first()
            .copied()
            .unwrap_or(Vec3::UNDEF)
    }

    /// The body of `EvaluateSTEP` for `num_derivs <= 3`.
    fn eval_step(&self, step_param: f64, num_derivs: usize) -> Vec<Vec3> {
        let mut t = step_param;
        let c = self.anal_domain.contains_periodic_value(t, 360.0, -1.0);
        t = c.periodic_value;
        if !c.contained {
            t = self.anal_domain.clamp_periodic_value(t, 360.0, -1.0);
        }

        // get input in radians
        let angle_rad = t * PI / 180.0;
        let cos_u = det::cos(angle_rad);
        let sin_u = det::sin(angle_rad);
        let o = self.position.origin();
        let x = self.position.x_axis();
        let y = self.position.y_axis();
        let rx = self.radius_x;
        let ry = self.radius_y;

        let mut out = Vec::with_capacity(num_derivs + 1);

        // eval position
        out.push(o + rx * cos_u * x + ry * sin_u * y);

        if num_derivs > 0 {
            let un_scaled = -rx * sin_u * x + ry * cos_u * y;
            out.push(un_scaled * PI / 180.0);
        }

        if num_derivs > 1 {
            let un_scaled = -rx * cos_u * x - ry * sin_u * y;
            out.push(un_scaled * PI / 180.0 * PI / 180.0);
        }

        if num_derivs > 2 {
            let un_scaled = rx * sin_u * x - ry * cos_u * y;
            out.push(un_scaled * PI / 180.0 * PI / 180.0 * PI / 180.0);
        }
        out
    }

    /// The ellipse angle in degrees of `point` (in the ellipse plane) and, when
    /// `classify`, its location (`STEPInversion`). The angle is that of the point's foot on
    /// the ellipse ([`foot_angle`], from upstream's `atan2(rx / ry * y, x)` of the point's
    /// local coordinates; not upstream, which returns that affine angle itself, off the foot
    /// along the curve by about `e (rx / ry) |sin t cos t|` for a point `e` off it), in
    /// `[0, 360)`, mapped periodically into the domain; on a closed ellipse a point within the
    /// approximation tolerance (`zone_tol / 100`; `zone_tol == 0` uses the context
    /// zone tolerance) of the end point at the domain end returns the domain start.
    /// The location is exterior outside the arc or farther than the scaled zero from
    /// the ellipse, the seam at the start of a closed ellipse, else interior.
    #[must_use]
    pub fn step_inversion(
        &self,
        k: &Kernel,
        point: Point3,
        classify: bool,
        zone_tol: f64,
    ) -> (f64, Option<CurveLocationType>) {
        let center = self.position.origin();
        let x_axis = self.position.x_axis();
        let y_axis = self.position.y_axis();

        // First, find its local coordinates with respect to axes of ellipse
        let vec = point - center;
        let dx = vec.dot(x_axis);
        let dy = vec.dot(y_axis);

        // get dAngleParam in radians [-Pi, +Pi]
        let mut angle_param = 0.0;
        if self.radius_y != 0.0 {
            angle_param = foot_angle(
                dx,
                dy,
                self.radius_x,
                self.radius_y,
                det::atan2(self.radius_x / self.radius_y * dy, dx),
            );
        }

        // convert to degrees, in [ 0, 360 ) strictly positive result [B630]
        if angle_param < 0.0 {
            angle_param += TWO_PI;
        }
        let mut angular_param = angle_param * (180.0 / PI);

        // watch out for periodicity - map output to proper period
        let c = self
            .anal_domain
            .contains_periodic_value(angular_param, 360.0, -1.0);
        let in_arc = c.contained;
        angular_param = c.periodic_value;

        // return min seam values for closed ellipses (only when min and max actually coincide
        // in 3D, not on an open near-full arc such as [0, 359.9999] deg where the slit is
        // wider than scaled zero, #30054). Test the cheap angle condition first so interior
        // points skip the seam endpoint `cos`/`sin` and context tolerance lookup.
        if are_same_to_tol(self.anal_domain.max(), angular_param, EFF_ZERO_DEG) {
            // Get 3d tolerance [B630] (no edge)
            let mut z_tol = 0.0;
            if zone_tol != 0.0 {
                z_tol = zone_tol;
            }
            if z_tol == 0.0 {
                // Because sometimes an edge has 0.0 tol
                z_tol = context_zone_tol_3d(k, None, SmallTopoType::NormalSize);
            }
            let approx_tol = z_tol / 100.;

            // Calculate end point on Ellipse
            let angle_rad = self.anal_domain.max() * PI / 180.0;
            let cos_u = det::cos(angle_rad);
            let sin_u = det::sin(angle_rad);
            let end = self.position.origin()
                + self.radius_x * cos_u * self.position.x_axis()
                + self.radius_y * sin_u * self.position.y_axis();

            let scale = self.position.origin().max_dimension()
                + max2(self.radius_x.abs(), self.radius_y.abs());
            if is_zero_to_tol(end.distance(point), approx_tol)
                && same_point_angles(self, self.anal_domain.length(), 360.0, scale)
            {
                angular_param = self.anal_domain.min();
            }
        }

        // when asked - classify the point
        let loc = classify.then(|| {
            // 1st check point is in angular sweep
            let mut loc = if in_arc {
                // then check point/curve distance
                let ellipse_point = self.step_point(angular_param);
                let dist = ellipse_point.distance(point);
                let scaled_zero = EFF_ZERO * (1.0 + ellipse_point.max_dimension());
                if dist > scaled_zero {
                    CurveLocationType::Exterior
                } else {
                    CurveLocationType::Interior
                }
            } else {
                CurveLocationType::Exterior
            };

            // check for seam values
            if are_same(self.anal_domain.min(), angular_param)
                && are_same(self.anal_domain.length(), 360.0)
            {
                loc = CurveLocationType::Seam;
            }
            loc
        });

        (angular_param, loc)
    }

    /// Rotates `point` about the ellipse's Z axis onto its X/Z half plane
    /// (`TransformPointToStartPlane`: `smgu_TransformPointToStartPlane` over the
    /// placement and STEP domain); a point within the scaled zero of the axis has no
    /// angle (`num_angles` 0).
    ///
    /// # Errors
    ///
    /// The errors of `smgu_TransformPointToStartPlane`.
    pub fn transform_point_to_start_plane(
        &self,
        point: Point3,
        dist_tol_3d: f64,
        snap_to_seams: bool,
    ) -> Result<EllipseStartPlanePoint> {
        // pass the call along
        let sp = transform_point_to_start_plane(
            point,
            &self.position,
            &self.anal_domain,
            dist_tol_3d,
            snap_to_seams,
        )?;
        let mut num_angles = sp.angles_deg.len();

        // low work - point is on the axis to within tolerance - e.g. an ambiguous center point
        let scaled_zero = EFF_ZERO * (1.0 + point.max_dimension());
        if sp.dist_to_z_axis < scaled_zero {
            // Point is on the axis of revolution - no unique solutions
            num_angles = 0;
        }

        Ok(EllipseStartPlanePoint {
            point: sp.point,
            num_angles,
            angles_deg: sp.angles_deg,
            inside: sp.inside,
        })
    }

    /// Where a line in this circle's plane that overlaps it by less than the contact
    /// tolerance touches it (not upstream, #14599): the line `(point, vector)` crosses the
    /// circle at the line parameters `crossings` and stays within `near` of it between
    /// them, so the curves touch along that whole stretch. Where an end of the arc
    /// (`interval`) within `near` of the line, or an end of the line (`line_interval`),
    /// lies on the stretch (to `near` along it), they touch at that end, the one nearest
    /// `midpoint`, as the line parameter of its projection; otherwise at `midpoint`. An arc
    /// that starts on the line inside the stretch then touches it at its start, not a
    /// point further along it.
    ///
    /// # Errors
    ///
    /// The arc's evaluation.
    pub fn touch_at_an_end(
        &self,
        interval: &Extent1d,
        line: &Line,
        line_interval: &Extent1d,
        (point, vector): (Point3, Vec3),
        crossings: [f64; 2],
        midpoint: f64,
        near: f64,
    ) -> Result<f64> {
        let length_sq = vector.length_squared();
        let length = vector.length();
        let [lo, hi] = crossings;
        let mut ends = Vec::with_capacity(4);
        for t in [interval.min(), interval.max()] {
            let p = self.base.evaluate_point(t)?;
            let s = (p - point).dot(vector) / length_sq;
            if p.distance(point + s * vector) <= near {
                ends.push(s);
            }
        }
        for t in [line_interval.min(), line_interval.max()] {
            ends.push((line.evaluate_point(t) - point).dot(vector) / length_sq);
        }
        let on_stretch = |s: f64| (lo - s) * length <= near && (s - hi) * length <= near;
        Ok(ends
            .into_iter()
            .filter(|&s| on_stretch(s))
            .min_by(|a, b| (a - midpoint).abs().total_cmp(&(b - midpoint).abs()))
            .unwrap_or(midpoint))
    }

    /// Whether the point at `t` on this ellipse lies within `tol` of the ellipse point
    /// of one of the `earlier` solutions (not upstream: see the module docs, "Two
    /// crossings stay two").
    pub fn repeats_solution<O>(&self, earlier: &[Solution<O>], t: f64, tol: f64) -> Result<bool> {
        let p = self.base.evaluate_point(t)?;
        for s in earlier {
            if self.base.evaluate_point(s.start.parameters[0])?.distance(p) <= tol {
                return Ok(true);
            }
        }
        Ok(false)
    }

    // ---- edits ------------------------------------------------------------------------

    /// Makes the ellipse 3D (`ConvertTo3D`): nothing for a 3D ellipse; else the
    /// dimension becomes 3 and the NURB's `z` values `0` (`SmBSplineCurve::ConvertTo3D`,
    /// whose status is ignored: an ellipse without NURB only changes its dimension).
    pub fn convert_to_3d(&mut self) {
        if self.base.dim == 3 {
            return;
        }
        self.base.dim = 3;

        // convert the underlying Nurb
        let _ = self.base.convert_to_3d();
    }
}

/// Not upstream (#18461): whether the angles `a_deg` and `b_deg` of `e` are one point to the
/// scaled zero of coordinates as large as `scale`, `SM_EFF_ZERO * (1 + scale)`: the chord
/// between them, at most the larger radius times the angle between them, is within it. An
/// angle measured from a point is off by the rounding of its coordinates over the radius, so
/// a small ellipse far from the origin cannot tell such angles apart. The angles are never
/// more than `SM_EFF_ZERO_DEG` apart, the angle within which the table set-up takes a knot's
/// angle as an interval end: an ellipse no larger than the zero has every angle at one point.
#[must_use]
pub fn same_point_angles(e: &Ellipse, a_deg: f64, b_deg: f64, scale: f64) -> bool {
    // (a radius may be signed)
    let radius = max2(e.radius_x.abs(), e.radius_y.abs());
    let apart_deg = (a_deg - b_deg).abs();
    apart_deg <= EFF_ZERO_DEG && radius * (apart_deg * PI / 180.0) <= EFF_ZERO * (1.0 + scale)
}

/// Not upstream: the content digest ([`crate::geom::content`]).
impl crate::geom::content::Content for Ellipse {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            base,
            position,
            anal_domain,
            radius_x,
            radius_y,
            polar,
            inside_out,
            circle,
        } = self;
        d.tag(0xE11);
        base.content(d)?;
        position.content(d)?;
        anal_domain.content(d)?;
        d.f64(*radius_x);
        d.f64(*radius_y);
        polar.content(d)?;
        d.bool(*inside_out);
        d.bool(*circle);
        Some(())
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]).
impl crate::geom::content::Content for PolarConversion {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            possible,
            natural_knots,
            angles,
            exact_conversion,
            has_curve,
        } = self;
        d.tag(0x9C);
        d.bool(*possible);
        d.f64s(natural_knots);
        d.f64s(angles);
        d.usize(exact_conversion.len());
        for &x in exact_conversion {
            d.bool(x);
        }
        d.bool(*has_curve);
        Some(())
    }
}
