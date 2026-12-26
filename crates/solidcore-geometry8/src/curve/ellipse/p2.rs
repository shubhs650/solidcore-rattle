// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmEllipse`, part 2: the ellipse object ([`Ellipse`]) and its polar conversion
//! table ([`PolarConversion`]) with the table set-up and the angle to NURB parameter
//! conversion, STEP evaluation and inversion, the fast point drop, the circle/circle
//! and circle/line intersectors, transforms and the small queries.
//!
//! Upstream: `source/SMLib/src/SmEllipse.cpp`, `source/SMLib/inc/SmEllipse.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`PolarConversion`], [`PolarConversion::new`]     | `SmPolarConversion`, `SmPolarConversion()`       |
//! | `Drop` (implicit)                                 | `~SmPolarConversion`                             |
//! | [`PolarConversion::approx_eq`]                    | `SmPolarConversion::operator==`                  |
//! | [`PolarConversion::set_context`]                  | `SmPolarConversion::SetContext`                  |
//! | [`PolarConversion::is_polar_conversion_possible`], [`PolarConversion::set_polar_conversion_possible`] | `IsPolarConversionPossible`, `SetPolarConversionPossible` |
//! | [`PolarConversion::TYPE`], [`PolarConversion::class_string`], [`PolarConversion::class_type`] | `SmPolarConversion_TYPE`, `GetClassString`, `GetClassType` |
//! | [`Ellipse::set_up_polar_conversion`]              | `SmPolarConversion::SetUpPolarConversion(this, TRUE, ..)` |
//! | [`PolarConversion::convert_to_nurbs_parameter`]   | `SmPolarConversion::ConvertToNURBSParameter`     |
//! | [`PolarConversion::angle_param_to_nurb_param`]    | `SmPolarConversion::AngleParamToNurbParam` (private) |
//! | [`Ellipse`], [`Ellipse::empty`]                   | `SmEllipse`, `SmEllipse(lDimension, cpContext)`  |
//! | `Drop` (implicit)                                 | `~SmEllipse`                                     |
//! | [`Ellipse::new`], [`EllipseOptions`]              | `SmEllipse(Center, XAxis, YAxis, AnalDomain, ..)` (co-ported from `curve.ellipse_p1`) |
//! | [`Ellipse::approx_eq`]                            | `operator==`                                     |
//! | [`Ellipse::convert_to_3d`]                        | `ConvertTo3D`                                    |
//! | [`Ellipse::convert_t_from_step_to_nurbs`]         | `ConvertTFromSTEPToNURBS`                        |
//! | [`Ellipse::step_inversion`]                       | `STEPInversion`                                  |
//! | [`Ellipse::canonical`], [`EllipseCanonical`]      | `GetCanonical`                                   |
//! | [`Ellipse::max_analytic_domain`]                  | `GetMaxAnalyticDomain`                           |
//! | [`Ellipse::transform_point_to_start_plane`], [`EllipseStartPlanePoint`] | `TransformPointToStartPlane` |
//! | [`Ellipse::drop_point_fast`]                      | `DropPointFast`                                  |
//! | [`Ellipse::evaluate_step_point`], [`Ellipse::evaluate_step`] | `EvaluateSTEPPoint`, `EvaluateSTEP`   |
//! | [`Ellipse::intersect_with_ellipse`], [`EllipseIntersection`] | `IntersectWithEllipse`                |
//! | [`Ellipse::intersect_with_line`]                  | `IntersectWithLine`                              |
//! | [`Ellipse::is_circle`], [`Ellipse::is_degenerate`] | `IsCircle`, `IsDegenerate`                      |
//! | [`Ellipse::transform`]                            | `Transform`                                      |
//! | [`Ellipse::is_kind_of`]                           | `IsKindOf`                                       |
//! | [`Ellipse::TYPE`], [`Ellipse::type_code`], [`Ellipse::class_type`], [`Ellipse::type_string`], [`Ellipse::class_string`] | `GetType`, `GetClassType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`Ellipse::step_interval`], [`Ellipse::set_step_interval`], [`Ellipse::degree`] | `GetSTEPInterval`, `SetSTEPInterval`, `GetDegree` (inline) |
//! | [`Ellipse::start_angle_deg`], [`Ellipse::end_angle_deg`], [`Ellipse::position`] | `GetStartAngleDeg`, `GetEndAngleDeg`, `GetPosition` (inline) |
//! | [`Ellipse::x_radius`], [`Ellipse::y_radius`], [`Ellipse::inside_out`] | `GetXRadius`, `GetYRadius`, `GetInsideOut` (inline) |
//! | [`Ellipse::set_out_of_bounds_enabled`]             | inherited `SmBSplineCurve::SetOutOfBoundsEnabled` |
//! | [`Ellipse::is_analytic`], [`Ellipse::is_domain_boundary`] | `IsAnalytic`, `IsDomainBoundary` (inline)  |
//! | [`MAX_PERIOD_SHIFTS`]                             | no counterpart (loop bound)                      |
//!
//! Deviations:
//! - **Derived class.** `SmEllipse` derives from `SmBSplineCurve`; the base object is
//!   the [`Ellipse::base`] field; the ellipse (and `SmCircle`, unit `curve.ellipse_p1`)
//!   joins [`crate::curve::curve::Curve`] as [`curve_base::CurveKind::Ellipse`]. The
//!   methods here act on an ellipse without owner: `GetEdge` is `NULL`, so
//!   `STEPInversion` uses the context zone tolerance (here the kernel's,
//!   [`context_zone_tol_3d`] of no context: the default `SmContext` has the system
//!   tolerance).
//! - **Polar converter.** `m_cpCurve` always points at the owning ellipse
//!   ("borrowed"), so it is not stored: [`PolarConversion`] keeps only whether it has
//!   been attached to a curve, and its methods take the curve as an argument. The
//!   non-borrowed converters of the `SmPolarConversion` copy constructor, `CopyFrom`
//!   and `ReadFromDB` (unit `curve.ellipse_p1`) are not modelled, so
//!   `operator==` never compares curves (its `bHasCurve` is always false).
//!   `SetUpPolarConversion` changes the ellipse's STEP interval, so it is
//!   [`Ellipse::set_up_polar_conversion`]; its `crIntervalDeg` and `crPlacement`
//!   arguments are `NotUsed` and dropped. The `SmCircle::IsArc` branch for a curve
//!   that is not an ellipse is unreachable (the curve is always an [`Ellipse`]).
//!   An ellipse without NURB ([`Ellipse::empty`], or one whose NURB build failed) is not set up: upstream makes
//!   the NURB lazily inside `GetKnots`, re-entering the set-up; here that is
//!   `SM_ERR`.
//!   Its two `while` loops that shift the NURB's angles by whole turns towards the
//!   STEP interval are bounded: where upstream would loop forever (a shift that no
//!   longer changes the midpoint, from STEP angles beyond about 2^61 (~2.3e18) degrees) or for more
//!   than [`MAX_PERIOD_SHIFTS`] shifts, the set-up returns
//!   [`SolidError::NotConverged`] with the converter left impossible and the saved
//!   STEP interval restored, so the temporary full-circle domain does not leak.
//!   An open arc's (WR-719, the fork's cbeb14b) end angles are its ends' own polar angles rather than
//!   `STEPInversion`'s, whose seam rule turns an end just short of 360 into 0.
//!   A NURB end angle keeps the STEP interval's end where the two are one point to the
//!   scaled zero of the end point's coordinates (`SM_EFF_ZERO * (1 + |p|)`), or where they
//!   are within upstream's 1e-9 degrees (#18461) and the STEP end point itself lies within
//!   `10 * SM_EFF_ZERO * (1 + |p|)` of the NURB end (solidcraft#27978: on a huge near-line
//!   ellipse, 1e-9 degrees is tenths of a micrometre, so an affine-angle end must not
//!   override the exact foot-angle end). A measured angle is off by the rounding of the
//!   point's coordinates over the radius, which grows with the distance from the origin, so
//!   a small arc far from it keeps its own interval through `same_point_angles`.
//!   [`PolarConversion::angle_param_to_nurb_param`] takes the span's end weights and
//!   maps the standard-form root to the span's own parameter, exact for a span whose
//!   end weights differ (an arc split off a longer arc away from its middle); upstream
//!   uses the standard-form root for every span.
//! - **Notifications.** `SmBSplineCurve::SetFromGwNurb` and `Transform` send
//!   `SM_NO_POST_EDIT`, whose `SmEllipse::Notify` override rebuilds the polar
//!   converter (status ignored); the port calls [`Ellipse::set_up_polar_conversion`]
//!   at those points. The other notifications only drop caches and are omitted.
//! - **Circles a hair less than tangent.** [`Ellipse::intersect_with_ellipse`] takes a
//!   contact tolerance apart from `tol` (WR-787, #15429): coplanar circles overlapping past
//!   touching by less than it touch at one point; zero keeps upstream's two crossings.
//!   [`Ellipse::intersect_with_line`] takes the same contact tolerance for a line in the
//!   circle's plane (#14599); a line tilted out of it keeps upstream's crossings.
//! - **Two crossings stay two.** `IntersectWithLine` and `IntersectWithEllipse` find
//!   their candidate points with `smgu_LineCoPlanarCircleIntersect` at ten times the
//!   intersection tolerance, which upstream also uses to merge the line's two
//!   crossings into one: crossings up to ten tolerances apart became a single point
//!   mid-chord, off the circle, and both were lost. The port keeps the ten-fold band for
//!   finding the line and merges the crossings only when the merged point lies on the
//!   circle within the intersection tolerance ([`line_coplanar_circle_intersect_distinct`]). Where upstream would have merged
//!   them, a solution of the second crossing that repeats one of the first (both
//!   dropped onto the end of a short arc) is not added again.
//! - **A line's touch between two flank points (#18828).**
//!   `Ellipse::touch_between_line_flanks` is not upstream: for an ellipse that is no
//!   circle `IntersectWithLine` leaves the line to the general intersector, which returns
//!   a tangent line's touch as two points on its flanks. It certifies the one touch they
//!   stand for by the circle's contact rule read on the ellipse's support function
//!   ([`line_coplanar_ellipse_touch`]), for `curve.curve_p8` to replace them with.
//! - **A point's angle is its foot** (not upstream). `STEPInversion` and the open arc's own
//!   end angles take the angle of the point's nearest point on the ellipse ([`foot_angle`]) in
//!   place of upstream's affine angle `atan2(rx / ry * y, x)`, which is off the foot along the
//!   curve by about `e (rx / ry) |sin t cos t|` for a point `e` off it: millimetres on the very
//!   eccentric section of a plane a hair off a cylinder's axis. A circle keeps upstream's angle
//!   bit for bit. For an off-curve point this redefines the inversion as the nearest point,
//!   which the classification's distance test reads (upstream's own test of the inversion,
//!   `my_test_analytic_curve`, inverts only points of the curve).
//! - **Co-port.** The geometric constructor belongs to unit `curve.ellipse_p1`; it is
//!   ported here because every method of this unit needs an ellipse with its NURB
//!   (made by `MakeNurb`, `p1`).
//! - **Arguments.** Out-params become return values; `SmContext` arguments and the
//!   arguments upstream marks `NotUsed` (`EvaluateSTEP`'s `bFromLeft` and zone
//!   tolerance, `IsDegenerate`'s interval, `ConvertToNURBSParameter`'s zone tolerance
//!   is passed through but unused) are dropped. Solutions name `this` (and the other
//!   curve) through optional caller-supplied object ids. Methods that read the
//!   context tolerance take the [`Kernel`].
//! - **Statuses.** Calls whose status upstream ignores keep upstream's values, except
//!   that [`SolidError::Unported`] is always propagated. Upstream outputs written
//!   before a failing status (partial solution arrays) are not returned.
//! - **Back-edges.** `SmCurve::LocalPropertyAnalysis` (`curve.curve_p5`) runs on the
//!   ellipse's B-spline base (the ellipse evaluates through it). `SmCurve::GlobalPointSolve` and
//!   `SmCurve::GlobalCoincidenceChecker` of the ellipse are
//!   [`curve_base::Curve::global_point_solve`] and
//!   [`curve_base::Curve::global_coincidence_checker`] on copies of the ellipses as
//!   curve kinds (taking the [`Kernel`]). These query copies preserve knots exactly,
//!   since copy-constructor cleanup can collapse a nonzero parameter interval. The
//!   line's `GlobalPointSolve(SM_SO_INTERSECT)` of `IntersectWithLine` is the line's
//!   `DropPointFast`, which handles every intersection. `SmCurve::LocalCurveSolve` (unit
//!   `curve.curve_p3`) evaluates the ellipse through its B-spline base and the line
//!   through [`curve_base::Curve`] (its Newton equations, `SmFindCCNormalENFO`, are
//!   unit `curve.curve_p5`). `ConvertToNURBSParameter` always reports an exact
//!   conversion when it succeeds, so `DropPointFast`'s refinement call is never
//!   reached.
pub(crate) use ::solidcore_geometry4::curve::ellipse::p2::*;
pub(crate) use ::solidcore_geometry6::curve::ellipse::p2::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::{self as curve_base, CIRCLE_TYPE, ELLIPSE_TYPE};
use crate::curve::curve::p3::local_curve_solve;
use crate::curve::curve::p4::is_closed_base;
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

// ---- back-edges -----------------------------------------------------------------------

/// `SmCurve::LocalPropertyAnalysis(Interval, SM_CP_POINT_INVERSION, dGuess, NULL,
/// &Point, bFoundAnswer, sSolution)` of `curve`: whether an answer was found and its
/// parameter.
fn local_point_inversion(
    k: &Kernel,
    curve: &Ellipse,
    interval: &Extent1d,
    guess: f64,
    point: Point3,
) -> Result<(bool, f64)> {
    // (the ellipse evaluates through its NURB)
    let mut solution: Solution<()> = Solution::new();
    let found = crate::curve::curve::p5::local_property_analysis(
        k,
        curve.base(),
        interval,
        curve_base::CurvePropertyType::PointInversion,
        guess,
        None,
        &[point],
        &mut solution,
    )?;
    Ok((found, solution.start.param(0)?))
}

/// `SmCurve::GlobalPointSolve(Interval, SM_SO_INTERSECT, Point, dTol, NULL, NULL,
/// SM_SR_ALL, rSolutions)` of the ellipse `curve` ([`curve_base::Curve::global_point_solve`]
/// on a copy of the ellipse as a curve kind); only the solution parameters are used,
/// the solutions name no object.
pub fn ellipse_global_point_solve<O: Copy>(
    k: &Kernel,
    curve: &Ellipse,
    interval: &Extent1d,
    point: Point3,
    tol: f64,
) -> Result<Vec<Solution<O>>> {
    let c = curve_base::Curve::from(curve.clone_exact_bounded());
    let opts = GlobalPointSolveOptions {
        handle: Some(ParamHandle(curve.base.natural_interval())),
        ..GlobalPointSolveOptions::default()
    };
    let sols = c.global_point_solve(
        k,
        interval,
        SolverOperation::Intersect,
        point,
        tol,
        SolutionRequested::All,
        &opts,
    )?;
    Ok(sols
        .as_slice()
        .iter()
        .map(|s| {
            let mut r: Solution<O> = Solution::new();
            r.solution_type = s.solution_type;
            r.num_variables = s.num_variables;
            r.start = s.start;
            r.end = s.end;
            r.num_objects = s.num_objects;
            r.nodes = s.nodes;
            r
        })
        .collect())
}

/// `SmCurve::LocalCurveSolve(Interval, Other, OtherInterval, SM_SO_MINIMIZE, dTol,
/// &dDist, NULL, dGuess0, dGuess1, bFoundAnswer, sSol)` of `curve` with the ellipse
/// `other`: whether an answer was found and the solution.
fn local_curve_solve_ellipse<O: Copy>(
    k: &Kernel,
    curve: &Ellipse,
    interval: &Extent1d,
    other: &Ellipse,
    other_interval: &Extent1d,
    tol: f64,
    target_distance: f64,
    guesses: [f64; 2],
) -> Result<(bool, Solution<O>)> {
    // (the ellipses evaluate through their B-spline base)
    local_curve_solve(
        k,
        &curve.base,
        interval,
        &other.base,
        other_interval,
        SolverOperation::Minimize,
        tol,
        Some(target_distance),
        None,
        guesses,
        [None, None],
    )
}

/// [`local_curve_solve_ellipse`] with the line `other`.
fn local_curve_solve_line<O: Copy>(
    k: &Kernel,
    curve: &Ellipse,
    interval: &Extent1d,
    other: &Line,
    other_interval: &Extent1d,
    tol: f64,
    target_distance: f64,
    guesses: [f64; 2],
) -> Result<(bool, Solution<O>)> {
    // (the line evaluates through the curve dispatch, as its virtual Evaluate)
    let other = curve_base::Curve::from(other.clone_exact_bounded());
    local_curve_solve(
        k,
        &curve.base,
        interval,
        &other,
        other_interval,
        SolverOperation::Minimize,
        tol,
        Some(target_distance),
        None,
        guesses,
        [None, None],
    )
}

/// `SmCurve::GlobalCoincidenceChecker(Interval, Other, OtherInterval, dTol,
/// bNeedsMoreWork, rSolutions, FALSE)` of `curve` with `other`
/// ([`curve_base::Curve::global_coincidence_checker`] on copies of the ellipses as
/// curve kinds); the solutions name `objects` (`[this, other]`).
fn global_coincidence_checker<O: Copy>(
    k: &Kernel,
    curve: &Ellipse,
    interval: &Extent1d,
    other: &Ellipse,
    other_interval: &Extent1d,
    tol: f64,
    objects: [Option<O>; 2],
) -> Result<(bool, Vec<Solution<O>>)> {
    let a = curve_base::Curve::from(curve.clone_exact_bounded());
    let b = curve_base::Curve::from(other.clone_exact_bounded());
    let handles = [
        Some(IndexHandle(0, curve.base.natural_interval())),
        Some(IndexHandle(1, other.base.natural_interval())),
    ];
    let r = a.global_coincidence_checker(k, interval, &b, other_interval, tol, false, handles)?;
    let name =
        |h: Option<IndexHandle>| h.and_then(|IndexHandle(i, _)| objects.get(i).copied().flatten());
    let sols = r
        .solutions
        .iter()
        .map(|s| {
            let mut out: Solution<O> = Solution::new();
            out.solution_type = s.solution_type;
            out.num_variables = s.num_variables;
            out.start = s.start;
            out.end = s.end;
            out.num_objects = s.num_objects;
            for (d, h) in out.objects.iter_mut().zip(s.objects) {
                *d = name(h);
            }
            out.nodes = s.nodes;
            out
        })
        .collect();
    Ok((r.additional_work_needed, sols))
}

/// Methods of [`PolarConversion`] that need more than its own crate has.
pub trait PolarConversionInGeometry8Part2: Sized {
    fn convert_to_nurbs_parameter(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        polar_param_deg: f64,
        zone_tol: f64,
    ) -> Result<(f64, bool)>;
    fn convert_to_nurbs_parameter_into(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        polar_param_deg: f64,
        _zone_tol: f64,
        written: &mut Option<f64>,
    ) -> Result<(f64, bool)>;
}

impl PolarConversionInGeometry8Part2 for PolarConversion {
    /// The NURB parameter of the polar (STEP) angle `polar_param_deg` of `curve` (the
    /// ellipse owning this table) and whether the conversion is exact
    /// (`ConvertToNURBSParameter`). The first guess maps the STEP interval linearly
    /// onto the knot range; with the tables set up, the angle (clamped to their range)
    /// is converted in its span. The guess is kept when its point is within
    /// `SM_EFF_ZERO` of the STEP point, otherwise refined by point inversion. The zone
    /// tolerance is not used.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a table without curve or knots (upstream dereferences
    /// them); the errors of [`Self::angle_param_to_nurb_param`] and of the
    /// evaluations and of the point inversion (`SmCurve::LocalPropertyAnalysis`).
    fn convert_to_nurbs_parameter(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        polar_param_deg: f64,
        zone_tol: f64,
    ) -> Result<(f64, bool)> {
        let mut written = None;
        self.convert_to_nurbs_parameter_into(k, curve, polar_param_deg, zone_tol, &mut written)
    }

    /// The body of [`Self::convert_to_nurbs_parameter`]; `written` follows upstream's
    /// writes to the out-parameter `rdNurbsParameter`.
    fn convert_to_nurbs_parameter_into(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        polar_param_deg: f64,
        _zone_tol: f64,
        written: &mut Option<f64>,
    ) -> Result<(f64, bool)> {
        charge_query(k, Some(64), OP_TO_NURBS)?;
        if !self.has_curve {
            return Err(SolidError::InvalidInput {
                operation: OP_TO_NURBS,
                reason: "polar converter has no curve",
            });
        }

        // init output (rbExactConversion = FALSE; every successful path below ends
        // with an exact conversion)
        let mut polar_deg = polar_param_deg;

        // locals
        let step_ivl = curve.step_interval();
        let inside_out = curve.inside_out();
        let angle_tol = EFF_ZERO_DEG;
        let first_knot = table(&self.natural_knots, 0, OP_TO_NURBS)?;
        let last_knot = table(
            &self.natural_knots,
            self.natural_knots.len().saturating_sub(1),
            OP_TO_NURBS,
        )?;

        // when bInsideOut the NurbDomain is opposite to the StepDomain
        let mut nurbs_guess = if inside_out {
            last_knot
                + (polar_deg - step_ivl.min()) / (step_ivl.max() - step_ivl.min())
                    * (first_knot - last_knot)
        } else {
            first_knot
                + (polar_deg - step_ivl.min()) / (step_ivl.max() - step_ivl.min())
                    * (last_knot - first_knot)
        };

        // when exact conversions tables are initialized - get a translation or a better
        // guess (rdNurbsParameter and the exactness found here are overwritten below)
        if self.possible {
            let first_angle = table(&self.angles, 0, OP_TO_NURBS)?;
            let last_angle = table(
                &self.angles,
                self.angles.len().saturating_sub(1),
                OP_TO_NURBS,
            )?;
            let mut angle_range = Extent1d::from_value(first_angle);
            angle_range.add_value(last_angle);
            let inside = angle_range.contains_value(polar_deg, angle_tol);
            if !inside {
                // Note, don't clamp 'periodic'. [B90]
                polar_deg = angle_range.clamp_value(polar_deg);
            }

            // check first angle boundary
            if are_same_to_tol(polar_deg, first_angle, angle_tol) {
                nurbs_guess = first_knot;
                *written = Some(nurbs_guess);
            } else {
                // for every arc interval
                for ii in 1..self.angles.len() {
                    charge_query(k, Some(1), OP_TO_NURBS)?;
                    let angle = table(&self.angles, ii, OP_TO_NURBS)?;

                    // check interval other bound
                    if are_same_to_tol(polar_deg, angle, angle_tol) {
                        nurbs_guess = table(&self.natural_knots, ii, OP_TO_NURBS)?;
                        *written = Some(nurbs_guess);
                        break;
                    }

                    // check interval interior
                    if (!inside_out && polar_deg <= angle) || (inside_out && polar_deg >= angle) {
                        // Try cheap exact conversion when possible (the span's control
                        // points are 2 ii - 2 to 2 ii, the knots inside being double)
                        charge_query(k, Some(32), OP_TO_NURBS)?;
                        nurbs_guess = Self::angle_param_to_nurb_param(
                            table(&self.natural_knots, ii - 1, OP_TO_NURBS)?,
                            table(&self.natural_knots, ii, OP_TO_NURBS)?,
                            table(&self.angles, ii - 1, OP_TO_NURBS)?,
                            angle,
                            polar_deg,
                            (span_weight(curve, ii * 2 - 2)?, span_weight(curve, ii * 2)?),
                        )?;
                        *written = Some(nurbs_guess);
                        break;
                    }
                }
            }
        }

        // for tolerance purposes - always refine the current guess with a NewtonRaphson
        // solution: get Target 3DPoint and see if current guess is good enough
        charge_query(k, Some(48 + 16), OP_TO_NURBS)?;
        let step_pnt = curve.step_point(polar_deg);
        curve.base.charge_query_point(k, OP_TO_NURBS)?;
        let nurb_pnt = curve.base.evaluate_point(nurbs_guess)?;
        let dist = (nurb_pnt - step_pnt).length();

        let nurbs_param = if dist < EFF_ZERO * (1.0 + nurb_pnt.max_dimension()) {
            // current guess is good enough
            nurbs_guess
        } else {
            // Find closest point on Curve to GuessPoint
            let (found, param) = local_point_inversion(
                k,
                curve,
                &curve.base.natural_interval(),
                nurbs_guess,
                step_pnt,
            )?;
            if !found && !step_ivl.contains_value(polar_deg, angle_tol) {
                // the caller's angle off the arc (the tables, which clamp it, are not set
                // up): its point is on the full ellipse, not on the bounded NURB
                return Err(SolidError::curve(
                    OP_TO_NURBS,
                    CurveFailure::AngleOutsideArc {
                        angle_deg: polar_deg,
                        start_deg: step_ivl.min(),
                        end_deg: step_ivl.max(),
                    },
                ));
            }
            if !found {
                return Err(SolidError::curve(
                    OP_TO_NURBS,
                    CurveFailure::Defect {
                        why: "the point inversion found no NURB parameter for a point the \
                              ellipse's own analytic form puts on it, started from the \
                              conversion's guess within the same curve",
                    },
                ));
            }
            param
        };
        charge_query(k, Some(0), OP_TO_NURBS)?;
        *written = Some(nurbs_param);
        Ok((nurbs_param, true))
    }
}

/// Methods of [`Ellipse`] that need more than its own crate has.
pub trait EllipseInGeometry8Part2: Sized {
    fn new(
        k: &Kernel,
        center: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        domain: Extent1d,
        radius_x: f64,
        radius_y: f64,
        opts: &EllipseOptions<'_>,
    ) -> Result<Self>;
    fn set_from_gw_nurb(
        &mut self,
        k: &Kernel,
        gw_nurb: Option<&crate::nurbs::crv_basic::Curve>,
    ) -> Result<()>;
    fn notify_post_edit(&mut self, k: &Kernel) -> Result<()>;
    fn set_up_polar_conversion(&mut self, k: &Kernel) -> Result<()>;
    fn convert_t_from_step_to_nurbs(&self, k: &Kernel, step_param: f64) -> Result<f64>;
    fn drop_point_fast<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing: Option<Vec3>,
        tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
    ) -> Result<Vec<Solution<O>>>;
    fn intersect_with_ellipse<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        this_obj: Option<O>,
        other_obj: Option<O>,
    ) -> Result<EllipseIntersection<O>>;
    fn intersect_with_line<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        line: &Line,
        other_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        this_obj: Option<O>,
        line_obj: Option<O>,
    ) -> Result<EllipseIntersection<O>>;
    fn touch_between_line_flanks(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        line: &Line,
        line_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        flanks: [[f64; 2]; 2],
    ) -> Result<Option<[f64; 3]>>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
}

impl EllipseInGeometry8Part2 for Ellipse {
    /// The ellipse centred at `center` with radius `radius_x` along `x_axis` and
    /// `radius_y` along `y_axis` (axes made orthonormal by `SetCanonical`, status
    /// ignored) over the angular domain `domain` (degrees) (constructor, co-ported
    /// from unit `curve.ellipse_p1`). The NURB is copied from `opts.nurb` when its
    /// polar conversion can be set up, else made by [`Self::make_nurb`] (status
    /// ignored: a failure leaves no NURB); the form is `SM_CF_ELLIPTIC_ARC`.
    ///
    /// # Errors
    ///
    /// None but [`SolidError::Unported`] (never produced for an ellipse without
    /// owner).
    fn new(
        k: &Kernel,
        center: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        domain: Extent1d,
        radius_x: f64,
        radius_y: f64,
        opts: &EllipseOptions<'_>,
    ) -> Result<Self> {
        let mut e = Self {
            base: BSplineCurve::new(opts.dim),
            position: Axis2Placement::new(center, x_axis, y_axis),
            anal_domain: domain,
            radius_x,
            radius_y,
            polar: PolarConversion::new(),
            inside_out: opts.inside_out,
            circle: false,
        };

        // make the associated NURB curve
        let mut call_make_nurb = true;
        if let Some(nurb) = opts.nurb {
            // copy and save the gw_CURVE
            let stat = e.set_from_gw_nurb(k, nurb.gw_nurb());
            charge_query(k, Some(0), OP_SET_UP)?;

            // If problems there, call MakeNurb().
            if stat.is_ok() && e.polar.is_polar_conversion_possible() {
                call_make_nurb = false;
            }
        }

        if call_make_nurb {
            ignore_status(e.make_nurb(k))?;
            charge_query(k, Some(0), OP_SET_UP)?;
        }

        // set form factor
        charge_query(k, Some(0), OP_SET_UP)?;
        e.base.form = BSplineCurveForm::EllipticArc;
        Ok(e)
    }

    /// `SmBSplineCurve::SetFromGwNurb` followed by the `SM_NO_POST_EDIT` notification,
    /// which rebuilds the polar converter (status ignored).
    fn set_from_gw_nurb(
        &mut self,
        k: &Kernel,
        gw_nurb: Option<&crate::nurbs::crv_basic::Curve>,
    ) -> Result<()> {
        charge_compact_source(k, gw_nurb, OP_SET_UP)?;
        self.base.set_from_gw_nurb(gw_nurb)?;
        self.notify_post_edit(k)
    }

    /// `Notify(SM_NO_POST_EDIT, ..)`: recompute the polar converter (status ignored).
    fn notify_post_edit(&mut self, k: &Kernel) -> Result<()> {
        let result = ignore_status(self.set_up_polar_conversion(k));
        charge_query(k, Some(0), OP_SET_UP)?;
        result
    }

    /// Sets up the polar conversion table from the NURB (`m_vPolarConverter
    /// .SetUpPolarConversion(this, TRUE, ..)`), assuming the zero angle is the start
    /// of the curve. The table is attached and marked impossible; it stays so when the
    /// interior knots are not all double. Otherwise, for a domain shorter than 360
    /// degrees, the STEP domain is re-derived from the NURB end points (moved to the
    /// period overlapping the old domain most, ends within `1000 SM_EFF_ZERO` snapped
    /// back); then every natural knot gets its angle (ends mapped to the domain ends,
    /// others snapped to -360, 0 or 360 within `SM_EFF_ZERO_DEG`) and every span its
    /// exactness flag, and the STEP domain becomes the range of the first and last
    /// angles.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB or when the end knots are not triple; the errors of the
    /// evaluations (the STEP domain may already be changed, as upstream).
    fn set_up_polar_conversion(&mut self, k: &Kernel) -> Result<()> {
        let mut pc = core::mem::take(&mut self.polar);
        let r = set_up_polar_conversion(&mut pc, self, k);
        self.polar = pc;
        r
    }

    /// The NURB parameter of the STEP angle `step_param` in degrees
    /// (`ConvertTFromSTEPToNURBS`: the polar converter's
    /// [`PolarConversion::convert_to_nurbs_parameter`]).
    ///
    /// # Errors
    ///
    /// As [`PolarConversion::convert_to_nurbs_parameter`].
    fn convert_t_from_step_to_nurbs(&self, k: &Kernel, step_param: f64) -> Result<f64> {
        Ok(self
            .polar
            .convert_to_nurbs_parameter(k, self, step_param, 0.0)?
            .0)
    }

    /// The closest point(s) of a circle or circular arc over `interval` (NURB domain)
    /// to `test_point` (`DropPointFast`): the point's angle about the axis converted to
    /// a NURB parameter and clamped to `interval` (both seam angles on a closed circle
    /// unless `in_pointing` picks one; both domain ends for a point on the axis). For
    /// [`SolverOperation::Minimize`] a solution farther than `target_distance + tol`
    /// (when given) is dropped, for [`SolverOperation::Intersect`] one farther than
    /// `tol`; [`SolutionRequested::Single`] keeps the nearer of two (the first on a
    /// tie). The solutions name `this`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the polar conversion is not set up, the ellipse is not a circle or
    /// the operation is neither (callers then run the general point solver); the
    /// errors of the conversions and evaluations.
    fn drop_point_fast<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing: Option<Vec3>,
        tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
    ) -> Result<Vec<Solution<O>>> {
        // init outputs
        let mut solutions = Vec::new();
        let mut solution_capacity = 0;

        // no work - no polar conversion
        if !self.polar.is_polar_conversion_possible() {
            return Err(SolidError::curve(
                OP_DROP,
                CurveFailure::FastDropUnavailable {
                    reason: FastDropBlock::NoPolarConversion,
                },
            ));
        }

        // no work - not a circle or circular arc
        if !self.is_circle() {
            return Err(SolidError::curve(
                OP_DROP,
                CurveFailure::FastDropUnavailable {
                    reason: FastDropBlock::NotACircle,
                },
            ));
        }

        // no work - operation not minimize or intersect
        if operation != SolverOperation::Minimize && operation != SolverOperation::Intersect {
            return Err(SolidError::curve(
                OP_DROP,
                CurveFailure::FastDropUnavailable {
                    reason: FastDropBlock::Operation,
                },
            ));
        }

        // get angle of TestPoint in ellipse coordinate system as a side effect of
        // rotating TestPoint about ellipse's Z-Axis to the X/Z Plane
        charge_query(k, Some(40 + 16), OP_DROP)?;
        let sp = self.transform_point_to_start_plane(test_point, tol, false)?;
        let mut num_angles = sp.num_angles;
        let mut angles_deg = [
            sp.angles_deg.first().copied().unwrap_or(0.0),
            sp.angles_deg.get(1).copied().unwrap_or(0.0),
        ];

        // lNumAngles == 2 TestPoint is on seam of closed ellipse
        // and we are given an cpOptInPointingVector
        if num_angles == 2 {
            // when Optional Interior Pointing Vector is given - use it to select desired solution
            if let Some(v) = in_pointing {
                let dot = v.dot(self.position.y_axis());
                if dot > EFF_ZERO_SQRT {
                    // Keep start parameter of periodic surface
                    num_angles = 1;
                } else if dot < -EFF_ZERO_SQRT {
                    // Keep end parameter of periodic surface
                    num_angles = 1;
                    angles_deg[0] = angles_deg[1];
                }
            }
        }

        // Check for case where point is on Z_AXIS of the ellipse
        if num_angles == 0 {
            angles_deg = [self.start_angle_deg(), self.end_angle_deg()];
            num_angles = 2;
        }

        // initialize solution object
        charge_query(k, Some(512 + 64), OP_DROP)?;
        let mut sol = Solution::new();
        sol.solution_type = SolutionType::SingleValue;
        sol.num_objects = 1;
        sol.objects[0] = this;
        sol.nodes[0] = None;
        sol.num_variables = 1;

        // Parameter-space tolerance for inside-domain checks
        let param_tol = EFF_ZERO_DEG;

        // In case of two solutions, if one is better, use it: compare solution values. [220629]
        let mut dists = [0.0; 2];

        // For every angle, convert the angle to curve parameter and set up the Solutions.
        for (angle, dist) in angles_deg.iter().zip(dists.iter_mut()).take(num_angles) {
            charge_query(k, Some(16), OP_DROP)?;
            // clamp angle to full curve analytic extent - so convert angle will work
            let clamped_angle = if num_angles == 1 {
                self.anal_domain
                    .clamp_periodic_value(*angle, 360.0, param_tol)
            } else {
                self.anal_domain.clamp_value(*angle)
            };

            // convert angle to curve parameter value
            let (mut t, exact) =
                self.polar
                    .convert_to_nurbs_parameter(k, self, clamped_angle, tol)?;

            // clamp parameter to given Nurb interval - which may be a subset of the full curve interval
            t = interval.clamp_value(t);

            // when the conversion is not exact
            if !exact {
                charge_query(k, Some(48 + 16), OP_DROP)?;
                let pnt = self.step_point(clamped_angle);

                // refine parameter value with NewtonRaphson iteration
                let (found, refined) = local_point_inversion(k, self, interval, t, pnt)?;
                if found {
                    t = refined;
                }
            }

            // reclamp point and get 3DPoint
            t = interval.clamp_value(t);
            self.base.charge_query_point(k, OP_DROP)?;
            let pnt = self.base.evaluate_point(t)?;

            // get testPoint/ProjectedPoint gap
            *dist = pnt.distance(test_point);

            // skip points too far away
            if (operation == SolverOperation::Minimize
                && target_distance.is_some_and(|d| *dist > d + tol))
                || (operation == SolverOperation::Intersect && *dist > tol)
            {
                continue;
            }

            // save the solution
            sol.start.solution_value = *dist;
            sol.start.parameters[0] = t;
            curve_base::proof_vec_capacity(
                k.context.proof_work(),
                &mut solutions,
                &mut solution_capacity,
                1,
                512,
                OP_DROP,
            )?;
            solutions.push(sol);
        }

        // Chose the value to use when only one solution is requested
        if requested == SolutionRequested::Single && solutions.len() > 1 {
            charge_query(k, Some(512 + 8), OP_DROP)?;
            // Note: if the two values are equal, use the first.
            if dists[1] < dists[0] {
                solutions.remove(0);
            } else {
                solutions.truncate(1);
            }
        }
        charge_query(k, Some(0), OP_DROP)?;
        Ok(solutions)
    }

    /// Intersections of this ellipse over `interval` with `other` over
    /// `other_interval` (NURB domains) within `tol` (`IntersectWithEllipse`; circles
    /// only). Non-circles, and circles in planes less than 10 degrees apart but not
    /// parallel, need the general intersector; the same curve has no intersections.
    /// Parallel planes farther apart than `tol` and circles that miss give none.
    /// Coplanar circles that overlap past touching by less than `contact_tol` touch at
    /// one point (WR-787, #15429; zero keeps upstream's two crossings).
    /// Otherwise each candidate point is dropped onto both curves and refined with the
    /// local curve solver. Solutions name `this_obj` and `other_obj`.
    ///
    /// # Errors
    ///
    /// The errors of the plane and circle intersections; [`SolidError::Unported`]
    /// from the general point solver and the local curve solver (their Newton equations,
    /// `curve.curve_p5`) and the coincidence checker (`curve.curve_p6`).
    fn intersect_with_ellipse<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        this_obj: Option<O>,
        other_obj: Option<O>,
    ) -> Result<EllipseIntersection<O>> {
        // init output
        let mut out = EllipseIntersection {
            solutions: Vec::new(),
            needs_more_intersections: true,
        };

        // Right now this method only works with two circles.
        if !self.is_circle() || !other.is_circle() {
            return Ok(out);
        }

        // no work - the same curve does not self intersect
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            out.needs_more_intersections = false;
            return Ok(out);
        }

        // locals
        let this_normal = self.position.z_axis();
        let this_center = self.position.origin();
        let other_normal = other.position.z_axis();
        let other_center = other.position.origin();

        let mut intersection_points: Vec<Point3> = Vec::new();
        // Two crossings upstream would have merged into one (see the module docs):
        // the second one may not add a solution the first already gave.
        let mut merged_upstream = false;

        // Check for coplanar circles: use the sine of the angle, not the cosine.
        let cross = this_normal.cross(other_normal);
        let sine_ang = cross.length();

        let exactly_parallel = sine_ang <= EFF_ZERO_SQRT; // about 0.0000573 degrees
        let nearly_parallel = sine_ang < SINE_10DEG;

        if exactly_parallel {
            // Circles are on the same or parallel planes

            // Check whether it's the same plane.  Project OtherCenter to ThisPlane.
            let proj_pnt = point_project_to_plane(other_center, this_center, this_normal);
            let dist_from_plane = proj_pnt.distance(other_center);

            // no work - no intersections
            if dist_from_plane > tol {
                out.needs_more_intersections = false;
                return Ok(out);
            }

            // intersect two coplanar circles
            match circle_coplanar_circle_intersect_in_contact(
                this_normal,
                this_center,
                self.x_radius(),
                other_center,
                other.x_radius(),
                tol,
                contact_tol,
            )? {
                // no intersections - all done
                CircleCircle::None => {
                    out.needs_more_intersections = false;
                    return Ok(out);
                }
                CircleCircle::Tangent(p) => intersection_points.push(p),
                CircleCircle::Crossing(p0, p1) => {
                    intersection_points.push(p0);
                    intersection_points.push(p1);
                }
                // check for coincident circles
                CircleCircle::Coincident => {
                    let (_needs_more_work, sols) = global_coincidence_checker(
                        k,
                        self,
                        interval,
                        other,
                        other_interval,
                        tol,
                        [this_obj, other_obj],
                    )?;
                    out.solutions = sols;
                    out.needs_more_intersections = false;
                    return Ok(out);
                }
            }
        } else {
            if nearly_parallel {
                // Don't use analytical intersection because the angle is too small
                // between the planes.
                return Ok(out);
            }

            // Get the line of intersection of the two planes and see if it intersects
            // this ellipse.
            let (line_pnt, line_vec) =
                match intersect_two_planes(this_center, this_normal, other_center, other_normal)? {
                    PlanesIntersection::Line { point, direction } => (point, direction),
                    // Unreachable: here the sine of the planes' angle is at least that of
                    // 10 degrees (`nearly_parallel` returned above), and the planes'
                    // intersection calls them parallel only below `SM_EFF_ZERO`. Planes that do
                    // not cross take the nearly parallel exit. Kept an error, so no path
                    // returns an empty answer as if it were checked.
                    PlanesIntersection::Parallel { .. } => {
                        return Err(SolidError::curve(
                            "curve::ellipse::p2::Ellipse::intersect_with_ellipse",
                            CurveFailure::Defect {
                                why: "the planes' intersection called the ellipses' planes \
                                      parallel after the nearly parallel exit, which takes \
                                      every pair whose angle is below 10 degrees",
                            },
                        ));
                    }
                };

            // intersect circle with line of intersections
            let line_params = line_coplanar_circle_intersect_distinct(
                line_pnt,
                line_vec,
                this_center,
                this_normal,
                self.x_radius(),
                tol * 10.0,
                tol,
                0.0,
            )?;

            // no intersections
            if line_params.is_empty() {
                out.needs_more_intersections = false;
                return Ok(out);
            }

            // Use each line intersection as a guess point for iteration.
            for p in &line_params {
                // get the 3d intersection point
                intersection_points.push(line_pnt + *p * line_vec);
            }
            merged_upstream = crossings_merged_upstream(&intersection_points, tol);
        }

        // Drop point onto each curve to get the intersection point.
        let mut sol = Solution::new();
        sol.num_objects = 2;
        sol.objects[0] = this_obj;
        sol.objects[1] = other_obj;
        sol.num_variables = 2;
        sol.solution_type = SolutionType::SingleValue;

        let mut first_candidate_end = 0;
        for (candidate, ip) in intersection_points.iter().enumerate() {
            if candidate == 1 {
                first_candidate_end = out.solutions.len();
            }
            let solutions1: Vec<Solution<O>> =
                ellipse_global_point_solve(k, self, interval, *ip, tol * 10.0)?;

            if solutions1.is_empty() {
                continue;
            }

            let solutions2: Vec<Solution<O>> =
                ellipse_global_point_solve(k, other, other_interval, *ip, tol * 10.0)?;

            // Check every combination
            for s1 in &solutions1 {
                for s2 in &solutions2 {
                    sol.start.parameters[0] = s1.start.parameters[0];
                    sol.start.parameters[1] = s2.start.parameters[0];

                    let mut p1 = self.base.evaluate_point(sol.start.parameters[0])?;
                    let mut p2 = other.base.evaluate_point(sol.start.parameters[1])?;

                    let mut dist = p1.distance(p2);

                    let scaled_zero = EFF_ZERO * (1.0 + p1.max_dimension());

                    // Do refinement in any case.
                    if dist < tol * 100.0 // close enough to be a contender
                        && dist > tol / 100.0
                    // far enough to need refinement
                    {
                        let (_found, sol2): (bool, Solution<O>) = local_curve_solve_ellipse(
                            k,
                            self,
                            interval,
                            other,
                            other_interval,
                            tol,
                            dist,
                            [sol.start.parameters[0], sol.start.parameters[1]],
                        )?;

                        // If the result of the refinement is better than the original
                        // point-drops, use it when the parameters are within range.
                        let t1 = sol2.start.parameters[0];
                        let t2 = sol2.start.parameters[1];
                        if interval.contains_value(t1, EFF_ZERO)
                            && other_interval.contains_value(t2, EFF_ZERO)
                        {
                            p1 = self.base.evaluate_point(t1)?;
                            p2 = other.base.evaluate_point(t2)?;

                            let dist2 = p1.distance(p2);

                            if dist2 < dist {
                                dist = dist2;
                                sol.start.parameters[0] = sol2.start.parameters[0];
                                sol.start.parameters[1] = sol2.start.parameters[1];
                            }
                        }
                    }

                    // All refined if necessary; see about using this result.
                    if dist <= tol + scaled_zero
                        && !(merged_upstream
                            && candidate == 1
                            && self.repeats_solution(
                                out.solutions.get(..first_candidate_end).unwrap_or(&[]),
                                sol.start.parameters[0],
                                tol,
                            )?)
                    {
                        sol.start.solution_value = dist;
                        out.solutions.push(sol);
                    }
                }
            }
        }

        out.needs_more_intersections = false;
        Ok(out)
    }

    /// Intersections of this ellipse over `interval` with `line` over
    /// `other_interval` (NURB domains) within `tol` (`IntersectWithLine`; circles
    /// only). A line more than 10 degrees out of the circle's plane is tried at its
    /// plane crossing; otherwise the line projected into the plane is intersected with
    /// the circle (a line perpendicular to the plane needs the general intersector,
    /// one that misses gives none). Each candidate point is dropped onto both curves
    /// and, when the line is not exactly in the plane, refined with the local curve
    /// solver. A line in the circle's plane (up to `SM_EFF_ZERO_SQRT`) that overlaps the
    /// circle past touching by less than `contact_tol` touches it at one point (WR-787,
    /// #14599; zero keeps upstream's two crossings): at an end of the arc or the line that
    /// lies on the stretch between the two crossings, else at the chord's midpoint.
    /// Solutions name `this_obj` and `line_obj`; `start.parameters` holds
    /// `[ellipse param, line param]`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` from the plane intersection of a line parallel to the plane or a zero
    /// line vector; [`SolidError::Unported`] from the general point solver and the
    /// local curve solver (their Newton equations, `curve.curve_p5`).
    fn intersect_with_line<O: Copy>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        line: &Line,
        other_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        this_obj: Option<O>,
        line_obj: Option<O>,
    ) -> Result<EllipseIntersection<O>> {
        // init output
        let mut out = EllipseIntersection {
            solutions: Vec::new(),
            needs_more_intersections: true,
        };

        // Right now this method works only with circles.
        if !self.is_circle() {
            return Ok(out);
        }

        let this_normal = self.position.z_axis();
        let this_center = self.position.origin();

        let start = line.line_point();
        let line_vec = line.line_vector() * line.line_scale();

        let mut intersection_points: Vec<Point3> = Vec::new();
        // Two crossings upstream would have merged into one (see the module docs):
        // the second one may not add a solution the first already gave.
        let mut merged_upstream = false;
        let mut may_need_refinement = false;

        // Check to see if circles and line are somewhat on the same plane.
        let d_tol = EFF_ZERO * (1.0 + start.max_dimension());
        let dot = if line_vec.length_squared() < d_tol * d_tol {
            BIG_DOUBLE
        } else {
            let tmp_lv = line_vec.unitize()?;
            this_normal.dot(tmp_lv)
        };

        if dot.abs() > SINE_10DEG {
            // Line is not within 10 degrees of this ellipse's plane: only one
            // intersection possible, where the line intersects the plane.
            let line_param = line_plane_intersect(start, line_vec, this_center, this_normal)?;
            intersection_points.push(start + line_param * line_vec);
            may_need_refinement = true;
        } else {
            if dot.abs() > EFF_ZERO_SQRT {
                may_need_refinement = true; // not exactly in plane.
            }

            // Project the line to the plane of the ellipse.
            let line_plane_pnt = point_project_to_plane(start, this_center, this_normal);
            let line_plane_vec = vector_project_to_plane(line_vec, this_normal);

            if line_plane_vec.length_squared() < EFF_ZERO_SQ {
                out.needs_more_intersections = true; // Line is perp to plane.
                return Ok(out);
            }

            // Intersect the projected line with the ellipse. Only a line in the plane can
            // touch the circle: a tilted one meets it where it pierces the plane, at one of
            // the crossings, and the chord's midpoint lies off the line (#14599).
            let contact = if may_need_refinement {
                0.0
            } else {
                contact_tol
            };
            let intersect = |contact: f64| {
                line_coplanar_circle_intersect_distinct(
                    line_plane_pnt,
                    line_plane_vec,
                    this_center,
                    this_normal,
                    self.x_radius(),
                    tol * 10.0,
                    tol,
                    contact,
                )
            };
            let mut line_params = intersect(contact)?;
            if let ([touch], [t0, t1]) = (&mut line_params[..], &intersect(0.0)?[..]) {
                // a touch where upstream crosses twice: at a curve's end on that stretch
                *touch = self.touch_at_an_end(
                    interval,
                    line,
                    other_interval,
                    (line_plane_pnt, line_plane_vec),
                    [*t0, *t1],
                    *touch,
                    contact + tol,
                )?;
            }
            if line_params.is_empty() {
                out.needs_more_intersections = false;
                return Ok(out);
            }
            for p in &line_params {
                intersection_points.push(line_plane_pnt + *p * line_plane_vec);
            }
            merged_upstream = crossings_merged_upstream(&intersection_points, tol);
        }

        // Drop point onto each curve to get the intersection point.
        let mut sol = Solution::new();
        sol.num_objects = 2;
        sol.objects[0] = this_obj;
        sol.objects[1] = line_obj;
        sol.num_variables = 2;
        sol.solution_type = SolutionType::SingleValue;

        let mut first_candidate_end = 0;
        for (candidate, ip) in intersection_points.iter().enumerate() {
            if candidate == 1 {
                first_candidate_end = out.solutions.len();
            }
            // (a failing status returns SM_SUCCESS upstream; Unported propagates)
            let solutions2: Vec<Solution<O>> =
                match line_global_point_solve(line, other_interval, *ip, tol * 10.0) {
                    Ok(s) => s,
                    Err(
                        e @ (SolidError::Unported { .. }
                        | SolidError::Cancelled { .. }
                        | SolidError::OutOfFuel { .. }),
                    ) => return Err(e),
                    Err(_) => return Ok(out),
                };

            if solutions2.is_empty() {
                continue;
            }

            let solutions1: Vec<Solution<O>> =
                match ellipse_global_point_solve(k, self, interval, *ip, tol * 10.0) {
                    Ok(s) => s,
                    Err(
                        e @ (SolidError::Unported { .. }
                        | SolidError::Cancelled { .. }
                        | SolidError::OutOfFuel { .. }),
                    ) => return Err(e),
                    Err(_) => return Ok(out),
                };

            // Check every combination
            for s1 in &solutions1 {
                for s2 in &solutions2 {
                    sol.start.parameters[0] = s1.start.parameters[0]; // ellipse
                    sol.start.parameters[1] = s2.start.parameters[0]; // line

                    let p1 = self.base.evaluate_point(sol.start.parameters[0])?;
                    let p2 = line.evaluate_point(sol.start.parameters[1]);

                    let mut dist = p1.distance(p2);

                    let scaled_zero = EFF_ZERO * (1.0 + p1.max_dimension());

                    if may_need_refinement
                        && dist < tol * 10.0 // close enough to be a contender
                        && dist > tol / 100.0
                    // far enough to need refinement
                    {
                        let (found, sol2): (bool, Solution<O>) = local_curve_solve_line(
                            k,
                            self,
                            interval,
                            line,
                            other_interval,
                            tol,
                            dist,
                            [sol.start.parameters[0], sol.start.parameters[1]],
                        )?;

                        // note: sSol2.m_vStart.m_dSolutionValue is positive definite
                        if found && sol2.start.solution_value <= tol + scaled_zero {
                            dist = sol2.start.solution_value;
                            sol.start.parameters[0] = sol2.start.parameters[0];
                            sol.start.parameters[1] = sol2.start.parameters[1];
                        }
                    }

                    if dist <= tol + scaled_zero
                        && !(merged_upstream
                            && candidate == 1
                            && self.repeats_solution(
                                out.solutions.get(..first_candidate_end).unwrap_or(&[]),
                                sol.start.parameters[0],
                                tol,
                            )?)
                    {
                        sol.start.solution_value = dist;
                        out.solutions.push(sol);
                    }
                }
            }
        }

        out.needs_more_intersections = false;
        Ok(out)
    }

    /// Not upstream (#18828): the touch of `line` with this ellipse (no circle) that two
    /// point solutions of the general curve/curve intersector, `flanks` (`[ellipse
    /// parameter, line parameter]` each), stand for, as `[ellipse parameter, line
    /// parameter, distance]`.
    ///
    /// The general intersector meets a line tangent to an ellipse at a double root, where
    /// its local solves stop on either side of the touch, as far out as the curves stay
    /// within its zero of each other (2.4e-5 to 2.7e-5 from the touch on an ellipse of
    /// in-plane radius of curvature 11), so the touch comes back as two points on its
    /// flanks. Two such points are one touch when the line lies in the ellipse's plane (to
    /// `SM_EFF_ZERO_SQRT`) and touches the ellipse by the circle's contact rule
    /// ([`line_coplanar_ellipse_touch`] with `contact_tol`): then the line stays outside
    /// the ellipse, or enters it by no more than the contact tolerance, which the contact
    /// rule reads as one touch, as it does for a circle; either way the two points are not
    /// two crossings to keep. The touch is the support point's drop onto the line, dropped onto
    /// both curves as [`Ellipse::intersect_with_line`] drops its candidates; it must lie
    /// between the two flank points on both curves (or at one of them) and within `tol` of
    /// both (the scaled zero added). `None` when any of that fails, for a circle (which
    /// the analytic intersector already decides), or for a line out of the plane. `None`
    /// too when the touch rule or a point solve fails: the two points were a valid answer
    /// before this was asked, so they stand, as [`Ellipse::intersect_with_line`] keeps
    /// what it has when a point solve fails.
    ///
    /// # Errors
    ///
    /// Those of the evaluations; an unported path or a cancellation of a point solve.
    fn touch_between_line_flanks(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        line: &Line,
        line_interval: &Extent1d,
        tol: f64,
        contact_tol: f64,
        flanks: [[f64; 2]; 2],
    ) -> Result<Option<[f64; 3]>> {
        if self.is_circle() {
            return Ok(None);
        }
        let normal = self.position.z_axis();
        let start = line.line_point();
        let line_vec = line.line_vector() * line.line_scale();
        let length = line_vec.length();
        if length <= EFF_ZERO * (1.0 + start.max_dimension()) {
            return Ok(None);
        }
        if normal.dot(line_vec).abs() > EFF_ZERO_SQRT * length {
            return Ok(None);
        }
        // (a line too short against the radii to have a direction certifies nothing)
        let Ok(Some(t)) = line_coplanar_ellipse_touch(
            start,
            line_vec,
            self.position.origin(),
            self.position.x_axis(),
            self.position.y_axis(),
            [self.x_radius(), self.y_radius()],
            contact_tol,
        ) else {
            return Ok(None);
        };
        let candidate =
            point_project_to_plane(start, self.position.origin(), normal) + t * line_vec;
        let between = |v: f64, a: f64, b: f64| min2(a, b) <= v && v <= max2(a, b);
        let on_line: Vec<Solution<()>> =
            match line_global_point_solve(line, line_interval, candidate, tol * 10.0) {
                Ok(s) => s,
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => return Err(e),
                Err(_) => return Ok(None),
            };
        let on_ellipse: Vec<Solution<()>> =
            match ellipse_global_point_solve(k, self, interval, candidate, tol * 10.0) {
                Ok(s) => s,
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => return Err(e),
                Err(_) => return Ok(None),
            };
        let mut best: Option<[f64; 3]> = None;
        for s1 in &on_ellipse {
            for s2 in &on_line {
                let (u, w) = (s1.start.parameters[0], s2.start.parameters[0]);
                if !(between(u, flanks[0][0], flanks[1][0])
                    && between(w, flanks[0][1], flanks[1][1]))
                {
                    continue;
                }
                let p1 = self.base.evaluate_point(u)?;
                let dist = p1.distance(line.evaluate_point(w));
                let scaled_zero = EFF_ZERO * (1.0 + p1.max_dimension());
                if dist <= tol + scaled_zero && best.is_none_or(|b| dist < b[2]) {
                    best = Some([u, w, dist]);
                }
            }
        }
        Ok(best)
    }

    /// Scales the ellipse uniformly by `scale` about the global origin (optional),
    /// then rotates and moves it by `rotate_n_move` (`Transform`): the placement and
    /// radii change, and the NURB (if any) is transformed, rebuilding the polar
    /// converter. The identity placement with no or unit scale changes nothing.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a non-uniform or zero scale, or when the scaled placement or the
    /// NURB transform fails.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // check input and get scaling value - only allow uniform scaling
        let mut d_scale = 1.0;
        if let Some(s) = scale {
            if !are_same(s.x, s.y) || !are_same(s.x, s.z) {
                return Err(SolidError::curve(
                    OP_TRANSFORM,
                    CurveFailure::NonUniformScale { scale: s },
                ));
            }
            if s.x.abs() < EFF_ZERO {
                return Err(SolidError::curve(
                    OP_TRANSFORM,
                    CurveFailure::ZeroScale { scale: s.x },
                ));
            }
            d_scale = s.x;
        }

        // scale current ellipse placement
        let mut ell_place = Axis2Placement::IDENTITY;
        ell_place
            .set_canonical(
                self.position.origin() * d_scale,
                self.position.x_axis(),
                self.position.y_axis(),
            )
            .map_err(|e| {
                Failure::new(OP_TRANSFORM, CurveFailure::PlacementNotSet)
                    .caused_by(e)
                    .into_error()
            })?;

        // apply rotation to scaled placement
        let tmp = ell_place.transform_axis2_placement(rotate_n_move);

        // update ellipse placement
        self.position = tmp;

        // update ellipse size
        self.radius_x *= d_scale;
        self.radius_y *= d_scale;

        // apply transformation to underlying Nurb, which notifies the polar converter
        if self.base.nurb.is_some() {
            self.base.transform(rotate_n_move, scale).map_err(|e| {
                Failure::new(OP_TRANSFORM, CurveFailure::NurbNotTransformed)
                    .caused_by(e)
                    .into_error()
            })?;
            self.notify_post_edit(k)?;
        }
        Ok(())
    }
}

/// `SmPolarConversion::SetUpPolarConversion(cpQuadCircle, .., ..)` of `pc` for the
/// ellipse `e`: the ellipse's own table (taken out for the call), or the table of a
/// surface of revolution that owns the circle
/// ([`crate::surface::surf_of_revolution::SurfOfRevolution`]).
pub fn set_up_polar_conversion(
    pc: &mut PolarConversion,
    e: &mut Ellipse,
    k: &Kernel,
) -> Result<()> {
    charge_query(k, Some(64), OP_SET_UP)?;
    // init state
    pc.possible = false;

    // store the curve
    pc.has_curve = true;

    // no work - not a degree 2 curve (GetDegree is always 2)

    // get curve knots (a NURB-less ellipse would make its NURB here, re-entering)
    if e.base.nurb.is_none() {
        return Err(SolidError::curve(
            OP_SET_UP,
            CurveFailure::EllipseWithoutNurb,
        ));
    }
    if let Some(work) = k.context.proof_work() {
        let count = e.base.nurb.as_ref().map_or(0, |n| n.knots().len());
        // Two output Vec growth/copy envelopes and actual knot scans.
        let cost = u64::try_from(count)
            .ok()
            .and_then(|n| n.checked_mul(98))
            .and_then(|n| n.checked_add(432));
        crate::nurbs::crv_basic::charge_conic_work(Some(work), cost, OP_SET_UP)?;
    }
    let (knots, multiplicities) = e.base.knots(None)?;
    pc.natural_knots = knots;

    // no work - start/end knots are not full multiplicities
    if multiplicities.first().copied() != Some(3) || multiplicities.last().copied() != Some(3) {
        return Err(SolidError::curve(
            OP_SET_UP,
            CurveFailure::EndKnotsNotClamped,
        ));
    }

    let cnt = pc.natural_knots.len();

    // no work - internal knots not double - no conversion possible
    for m in multiplicities.iter().take(cnt.saturating_sub(1)).skip(1) {
        charge_query(k, Some(1), OP_SET_UP)?;
        if *m != 2 {
            return Ok(());
        }
    }

    // locals
    let inside_out = e.inside_out();
    let mut span_start_angle;
    let mut span_end_angle = 0.0;

    // We have to make sure that the interval contains all of the angles that the
    // Nurbs curve requires. If it's already a full circle, then there's no problem.
    let mut anal_ivl = e.step_interval();

    if anal_ivl.length() < 360.0 - EFF_ZERO {
        charge_query(k, Some(64), OP_SET_UP)?;
        let idx = if inside_out { cnt.saturating_sub(1) } else { 0 };
        let lowest_angle_param = table(&pc.natural_knots, idx, OP_SET_UP)?;
        let idx = if inside_out { 0 } else { cnt.saturating_sub(1) };
        let highest_angle_param = table(&pc.natural_knots, idx, OP_SET_UP)?;

        // Temporarily set the curve's domain to a full circle, so that STEPInversion()
        // won't bump into the limits.
        e.set_step_interval(Extent1d::from_min_max(0.0, 360.0));

        let adjusted = (|| -> Result<Extent1d> {
            // Get Polar angle about ZAxis from XAxis in degrees.
            e.base.charge_query_point(k, OP_SET_UP)?;
            let pnt1 = e.base.evaluate_point(lowest_angle_param)?;
            e.base.charge_query_point(k, OP_SET_UP)?;
            let pnt2 = e.base.evaluate_point(highest_angle_param)?;

            // WR-719 (the fork's cbeb14b): STEPInversion() on the full
            // circle set above takes a point at its seam's end (360, to its zone tolerance /
            // 100 and 1e-4 deg) as the seam's start (0): right for a closed curve, whose end
            // is its start, but an open arc ending that near the seam (an ellipse trimmed
            // 1.2e-6 deg short of 360) had its end angle made 360, its analytic domain then
            // disagreeing with its NURB by the gap. An open arc's ends are their own polar
            // angles, as STEPInversion() computes them before that rule.
            let (mut lowest_deg, mut highest_deg);
            if is_closed_base(k, &e.base, &e.base.natural_interval(), 0.0)? {
                charge_query(k, Some(32), OP_SET_UP)?;
                lowest_deg = e.step_inversion(k, pnt1, false, 0.0).0;
                charge_query(k, Some(32), OP_SET_UP)?;
                highest_deg = e.step_inversion(k, pnt2, false, 0.0).0;
            } else {
                let own_angle = |pnt: Point3| {
                    let vec = pnt - e.position.origin();
                    let (dx, dy) = (vec.dot(e.position.x_axis()), vec.dot(e.position.y_axis()));
                    let mut angle = foot_angle(
                        dx,
                        dy,
                        e.radius_x,
                        e.radius_y,
                        det::atan2(e.radius_x / e.radius_y * dy, dx),
                    );
                    if angle < 0.0 {
                        angle += TWO_PI;
                    }
                    rad_to_deg(angle)
                };
                lowest_deg = own_angle(pnt1);
                highest_deg = own_angle(pnt2);
            }

            // STEPInversion will snap dHighestDeg to Min param according to tolerance.
            // Only account for noise here. [B630]
            if highest_deg <= lowest_deg + EFF_ZERO {
                highest_deg += 360.0; // closed curve.
            }
            let whole_turn = highest_deg - lowest_deg >= 360.0 - EFF_ZERO;

            // Move to period of greatest overlap with input sAnalIvl.
            let input_mid = anal_ivl.mid();
            let mut this_mid = (lowest_deg + highest_deg) / 2.0;

            // Upstream loops without a bound; a shift that no longer changes the midpoint
            // (beyond about 2^61 degrees) would never end.
            let stuck = || SolidError::NotConverged {
                operation: OP_SET_UP,
                iterations: u32::try_from(MAX_PERIOD_SHIFTS).unwrap_or(u32::MAX),
            };
            let mut shifts = 0usize;
            while this_mid > input_mid + 180.0 + EFF_ZERO {
                charge_query(k, Some(8), OP_SET_UP)?;
                let next_mid = this_mid - 360.0;
                shifts += 1;
                if next_mid == this_mid || shifts > MAX_PERIOD_SHIFTS {
                    return Err(stuck());
                }
                lowest_deg -= 360.0;
                highest_deg -= 360.0;
                this_mid = next_mid;
            }
            while this_mid < input_mid - 180.0 - EFF_ZERO {
                charge_query(k, Some(8), OP_SET_UP)?;
                let next_mid = this_mid + 360.0;
                shifts += 1;
                if next_mid == this_mid || shifts > MAX_PERIOD_SHIFTS {
                    return Err(stuck());
                }
                lowest_deg += 360.0;
                highest_deg += 360.0;
                this_mid = next_mid;
            }

            // watch out for tolerance creep: a measured end that is the STEP end to rounding
            // keeps the STEP end, by its angle (upstream, guarded so a tiny angle change on
            // a huge near-line ellipse does not keep an end point farther off the NURB end
            // than scaled point zero, solidcraft#27978) or, not upstream (#18461), where the
            // two are one point to the scaled zero of the measured point's coordinates. A NURB
            // of a whole turn keeps its own ends there: the STEP interval is short of a turn
            // here, by the rounding of the coordinates over a small radius, and taking an end
            // of it opened the circle, so its seam was no longer closed (solidcraft#29879)
            let same_end = |measured_deg: f64, step_deg: f64, pnt: Point3| {
                let change_deg = measured_deg - step_deg;
                let within_angle = change_deg < EFF_ZERO * 1000.0
                    && change_deg > -EFF_ZERO * 1000.0
                    && (e.step_point(step_deg) - pnt).length()
                        <= EFF_ZERO * 10.0 * (1.0 + pnt.max_dimension());
                within_angle
                    || !whole_turn
                        && same_point_angles(e, measured_deg, step_deg, pnt.max_dimension())
            };
            if same_end(lowest_deg, anal_ivl.min(), pnt1) {
                lowest_deg = anal_ivl.min();
            }
            if same_end(highest_deg, anal_ivl.max(), pnt2) {
                highest_deg = anal_ivl.max();
            }

            // (SetMinMax's status is ignored upstream)
            let _ = anal_ivl.set_min_max(lowest_deg, highest_deg);
            Ok(anal_ivl)
        })();
        match adjusted {
            Ok(interval) => anal_ivl = interval,
            Err(error) => {
                e.set_step_interval(anal_ivl);
                return Err(error);
            }
        }
        e.set_step_interval(anal_ivl);
    }

    // Tolerance is around 6 decimal places of accuracy (unused for an ellipse: the
    // placement and radius come from the curve).
    let nurb_ivl = e.base.natural_interval();
    e.base.charge_query_point(k, OP_SET_UP)?;
    let _pnt1 = e.base.evaluate_point(nurb_ivl.min())?;
    e.base.charge_query_point(k, OP_SET_UP)?;
    let _pnt2 = e.base.evaluate_point(nurb_ivl.evaluate(0.4567))?;

    // get curve control points and weights
    if let Some(work) = k.context.proof_work() {
        let count = e.base.nurb.as_ref().map_or(0, |n| n.cpts().len());
        // Points24N +retained weights8N +nonrational shadow8N, headers72,
        // and three actual map/initialization events per point.
        let cost = u64::try_from(count)
            .ok()
            .and_then(|n| n.checked_mul(43))
            .and_then(|n| n.checked_add(72));
        crate::nurbs::crv_basic::charge_conic_work(Some(work), cost, OP_SET_UP)?;
    }
    let (control_polygon, weights) = e.base.control_polygon()?;

    // UPSTREAM QUIRK: for a non-rational NURB, SmBSplineCurve::GetControlPolygon sizes the
    // weights array and then resets it, which zeroes the buffer and sets its size to 0;
    // the loop below still reads the buffer, so it sees weights of 0.0 (a constant span,
    // an exact conversion).
    let weights = if weights.is_empty() {
        vec![0.0; control_polygon.len()]
    } else {
        weights
    };

    // Clear cached array values
    pc.angles.clear();
    pc.exact_conversion.clear();
    let mut angle_capacity = 0;
    let mut exact_capacity = 0;
    curve_base::proof_vec_capacity(
        k.context.proof_work(),
        &mut pc.angles,
        &mut angle_capacity,
        cnt,
        8,
        OP_SET_UP,
    )?;
    curve_base::proof_vec_capacity(
        k.context.proof_work(),
        &mut pc.exact_conversion,
        &mut exact_capacity,
        cnt.saturating_sub(1),
        8,
        OP_SET_UP,
    )?;

    let angle_tol = EFF_ZERO_DEG;

    // for every span boundary
    for ii in 0..cnt {
        charge_query(k, Some(16), OP_SET_UP)?;
        e.base.charge_query_point(k, OP_SET_UP)?;
        // get Polar angle about ZAxis from XAxis in degrees watching out for periodicity
        let pnt2 = e
            .base
            .evaluate_point(table(&pc.natural_knots, ii, OP_SET_UP)?)?;
        charge_query(k, Some(32), OP_SET_UP)?;
        let (mut angle_deg, _) = e.step_inversion(k, pnt2, false, 0.0);

        // when knots match up with Interval endPoints - use the sAnalIvl end value when appropriate
        let mut end_pt = false;
        if ii == 0
            && ((angle_deg - anal_ivl.min()).abs() < angle_tol
                || (angle_deg - anal_ivl.max()).abs() < angle_tol)
        {
            // bInsideOut: the Nurb and Step parameterizations are switched
            angle_deg = if inside_out {
                anal_ivl.max()
            } else {
                anal_ivl.min()
            };
            end_pt = true;
        }
        if ii + 1 == cnt
            && ((angle_deg - anal_ivl.max()).abs() < angle_tol
                || (angle_deg - anal_ivl.min()).abs() < angle_tol)
        {
            angle_deg = if inside_out {
                anal_ivl.min()
            } else {
                anal_ivl.max()
            };
            end_pt = true;
        }

        if !end_pt {
            // snap values to -360, 0, and 360
            if (angle_deg + 360.0).abs() < angle_tol {
                angle_deg = -360.0;
            } else if angle_deg.abs() < angle_tol {
                angle_deg = 0.0;
            } else if (angle_deg - 360.0).abs() < angle_tol {
                angle_deg = 360.0;
            }
        }

        // save the angle value in the angle array
        span_start_angle = span_end_angle;
        span_end_angle = angle_deg;
        pc.angles.push(angle_deg);

        // skip interval classification for 1st boundary
        if ii == 0 {
            continue;
        }

        // set the exactConversion status for each interval (not Boundary)
        // to TRUE when weights are constant - FALSE otherwise
        let weight_a = table(&weights, ii * 2 - 2, OP_SET_UP)?;
        let weight_b = table(&weights, ii * 2 - 1, OP_SET_UP)?;
        let weight_c = table(&weights, ii * 2, OP_SET_UP)?;
        let cos_half_ang = det::cos((span_end_angle - span_start_angle) / 2.0 * PI / 180.0);
        pc.exact_conversion
            .push(are_same(weight_a, weight_c) && are_same(weight_b / weight_c, cos_half_ang));
    }

    // (upstream's "something went wrong" check of the table sizes is gone: the loop above
    // writes one angle per knot and, from the second knot on, one exactness flag per span,
    // and the full-multiplicity check gives at least one knot)

    // Reset the curve's analytic interval to what we've calculated.
    anal_ivl.init();
    anal_ivl.add_value(table(&pc.angles, 0, OP_SET_UP)?);
    anal_ivl.add_value(table(&pc.angles, cnt.saturating_sub(1), OP_SET_UP)?);
    e.set_step_interval(anal_ivl);

    // all done - conversion tables are set up
    charge_query(k, Some(16), OP_SET_UP)?;
    pc.possible = true;
    Ok(())
}
