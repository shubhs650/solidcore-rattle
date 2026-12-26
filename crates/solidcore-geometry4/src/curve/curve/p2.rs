// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p2::*;

use crate::curve::conic::Conic;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::hyperbola::Hyperbola;
use crate::curve::line::Line;
use crate::curve::parabola::Parabola;
use crate::error::curve::{BaseCurveMethod, CurveFailure, FastDropBlock};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::resolve_object_zone_tol_3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::ObjectZoneTol;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ParameterDomains, Solution, SolutionObject, SolutionType};
use crate::geom::tol::SmallTopoType;
use crate::geom::tree::{AuxDataType, NodeData, Tree, TreeNode};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{acos, Point3, Vec3};
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve::BSplineCurveForm;
use crate::nurbs::b_spline_curve::CanonicalData;
use crate::nurbs::b_spline_curve::Ends;
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_curve::NurbCircleParam;
use crate::nurbs::b_spline_curve::ProjectionType;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::gamma;
use crate::topology::database_io::DatabaseReader;
/// `SmCircle_TYPE`.
pub const CIRCLE_TYPE: i64 = CURV_BASE_TYPE + 21;
/// `SmEllipse_TYPE`.
pub const ELLIPSE_TYPE: i64 = CURV_BASE_TYPE + 22;
/// `SmCompositeCurve_TYPE`.
pub const COMPOSITE_CURVE_TYPE: i64 = CURV_BASE_TYPE + 32;
/// `SmOffsetCurve_TYPE`.
pub const OFFSET_CURVE_TYPE: i64 = CURV_BASE_TYPE + 36;
/// `SmProjectedCurve_TYPE`.
pub const PROJECTED_CURVE_TYPE: i64 = CURV_BASE_TYPE + 37;
/// `SmIsoCurve_TYPE`.
pub const ISO_CURVE_TYPE: i64 = CURV_BASE_TYPE + 45;
/// `SmCrvOnSurf_TYPE`.
pub const CRV_ON_SURF_TYPE: i64 = CURV_BASE_TYPE + 48;
/// `SmTangentField_TYPE`.
pub const TANGENT_FIELD_TYPE: i64 = CURV_BASE_TYPE + 50;
/// `SmCrvInVolume_TYPE`.
pub const CRV_IN_VOLUME_TYPE: i64 = CURV_BASE_TYPE + 53;

/// Every class derived from `SmCurve` (their `IsKindOf(SmCurve_TYPE)` is true).
const CURVE_CLASS_TYPES: [i64; 16] = [
    TYPE,
    LINE_TYPE,
    CONIC_TYPE,
    CIRCLE_TYPE,
    ELLIPSE_TYPE,
    PARABOLA_TYPE,
    HYPERBOLA_TYPE,
    COMPOSITE_CURVE_TYPE,
    BSPLINE_CURVE_TYPE,
    HERMITE_CURVE_TYPE,
    OFFSET_CURVE_TYPE,
    PROJECTED_CURVE_TYPE,
    ISO_CURVE_TYPE,
    CRV_ON_SURF_TYPE,
    TANGENT_FIELD_TYPE,
    CRV_IN_VOLUME_TYPE,
];

/// `SmEdge_TYPE` (`TOPO_BASE_TYPE + 16`).
pub const EDGE_TYPE: i64 = 16016;
/// `SmEdgeuse_TYPE` (`TOPO_BASE_TYPE + 5`).
pub const EDGEUSE_TYPE: i64 = 16005;

/// `SmCurve::GetTypeString`.
pub const TYPE_STRING: &str = "SmCurve_TYPE";
/// `SmCurve::GetClassString`.
pub const CLASS_STRING: &str = "SmCurve";

/// Whether `t` is the type of an `SmCurve` class (`IsKindOf(SmCurve_TYPE)` of an
/// object of that type).
pub fn is_curve_class(t: i64) -> bool {
    CURVE_CLASS_TYPES.contains(&t)
}

pub const OP_EDGE: &str = "curve::curve::p2::Curve::edge";
pub const OP_SPLIT: &str = "curve::curve::p2::Curve::create_by_split_curve";
pub const OP_BASE: &str = "curve::curve::p2::Curve";
const OP_STACK: &str = "curve::curve::p2::stack";
const OP_ADD: &str = "curve::curve::p2::add_to_curve";
const OP_FLUSH: &str = "curve::curve::p2::flush_crv";
pub const OP_GEOM: &str = "curve::curve::p2::evaluate_geometric";
pub const OP_READ: &str = "curve::curve::p2::Curve::read_from_db";
pub const OP_GS: &str = "curve::curve::p2::CurvePropertyGs";
pub const OP_EVAL: &str = "curve::curve::p2::Curve::evaluate";

/// `SM_ERR` of a base-class default: the curve kind does not implement `method`.
pub fn base_err(method: BaseCurveMethod) -> SolidError {
    SolidError::curve(OP_BASE, CurveFailure::BaseCurveMethod { method })
}

/// The `SM_NO_CHANGE_OWNER` notification [`Curve::set_owner`] asks the caller to
/// deliver (caller the curve; data the new owner, its B-rep, the old owner).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OwnerChange {
    /// `pData1`: the new owner (`None` = owner removed).
    pub new_owner: Option<ObjectRef>,
    /// `pData2`: the new owner edge's B-rep (`SM_NO_GET_BREP`), if any.
    pub new_owner_brep: Option<ObjectRef>,
    /// `pData3`: the previous owner.
    pub old_owner: Option<ObjectRef>,
}

/// Result of [`Curve::intersect_with_line`] (`IntersectWithLine`).
#[derive(Debug, Clone, PartialEq)]
pub struct LineIntersection {
    /// Intersections found (`[curve param, line param]`).
    pub solutions: Vec<Solution<ObjectRef>>,
    /// Whether the general curve/curve intersector must be called.
    pub needs_more_intersections: bool,
}

/// Result of [`evaluate_continuity`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveContinuity {
    /// The continuity found.
    pub continuity: ContinuityType,
    /// `pOptThisEval`: position, first and second derivative of this curve.
    pub this_eval: [Vec3; 3],
    /// `pOptOtherEval`: position, first and second derivative of the other curve.
    pub other_eval: [Vec3; 3],
}

/// Result of [`euclidian_step_off`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepOff {
    /// `SM_SUCCESS` (`true`) or the `SM_ERR` of leaving the interval or not
    /// converging (`false`).
    pub converged: bool,
    /// `bClampped`: stopped because the search left the interval.
    pub clamped: bool,
    /// `rdEndParam`: the parameter found (the best one so far on failure).
    pub end_param: f64,
}

/// Result of [`Curve::surface_max_distance_between`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceGap {
    /// `rdMaxDistanceFound`: the largest gap seen.
    pub max_distance: f64,
    /// `pOptCurveT`: curve parameter of that gap.
    pub curve_param: f64,
    /// `pOptSurfParam`: surface parameters of that gap.
    pub surface_param: Point2,
}

// ---- file-static helpers --------------------------------------------------------------

/// `sm_ConvertToParameterDelta`: the parameter step along `tangent` whose
/// projection matches `delta` (`0` for a zero tangent).
#[must_use]
pub fn convert_to_parameter_delta(tangent: Vec3, delta: Vec3) -> f64 {
    let tan_len = tangent.length();
    if tan_len < EFF_ZERO {
        return 0.0;
    }
    let unit_tan = tangent / tan_len;
    let dot = unit_tan.dot(delta);
    dot / tan_len
}

/// `sm_PushPoint`: appends `[t, pos.x, pos.y, pos.z, tan.x, tan.y, tan.z]` to
/// `stack`.
pub fn push_point(t: f64, pv: [Vec3; 2], stack: &mut Vec<f64>) {
    let [pos, tan] = pv;
    stack.extend_from_slice(&[t, pos.x, pos.y, pos.z, tan.x, tan.y, tan.z]);
}

/// `sm_PopStack`: removes the last `[t, pos, tan]` entry of `stack`.
///
/// # Errors
///
/// `SM_ERR` when the stack holds fewer than 7 values.
pub fn pop_stack(stack: &mut Vec<f64>) -> Result<(f64, [Vec3; 2])> {
    let entry = stack_look(stack)?;
    stack.truncate(stack.len() - 7);
    Ok(entry)
}

/// `sm_StackLook`: the last `[t, pos, tan]` entry of `stack`, left in place.
///
/// # Errors
///
/// `SM_ERR` when the stack holds fewer than 7 values.
pub fn stack_look(stack: &[f64]) -> Result<(f64, [Vec3; 2])> {
    let Some(&[t, x0, y0, z0, x1, y1, z1]) = stack.last_chunk() else {
        return Err(SolidError::curve(
            OP_STACK,
            CurveFailure::StackTooShort {
                values: stack.len(),
            },
        ));
    };
    Ok((t, [Vec3::new(x0, y0, z0), Vec3::new(x1, y1, z1)]))
}

/// `sm_AddToCurve`: appends the cubic Bezier span of the Hermite data
/// `last_pv`/`curr_pv` over `[last_t, curr_t]` to the piecewise Bezier control
/// polygon `cntrl_poly` and knot vector `knots`.
///
/// # Errors
///
/// `SM_ERR` (arrays unchanged) when the span does not continue the existing curve
/// in parameter or position.
pub fn add_to_curve(
    last_pv: [Vec3; 2],
    curr_pv: [Vec3; 2],
    last_t: f64,
    curr_t: f64,
    cntrl_poly: &mut Vec<Point3>,
    knots: &mut Vec<f64>,
) -> Result<()> {
    // locals
    let scale = curr_t - last_t;
    let p1 = last_pv[0];
    let p4 = curr_pv[0];
    let d1 = last_pv[1] * scale;
    let d2 = curr_pv[1] * scale;

    // convert Hermite params into a Bezier cubic polygon
    let p2 = p1 + d1 / 3.0;
    let p3 = p4 - d2 / 3.0;

    // when adding intervals to an existing Curve start - check for continuity
    if let (Some(&last_knot), Some(&last_pt)) = (knots.last(), cntrl_poly.last()) {
        // if curve is discontinuous in either param or XYZ space
        let knot_scale = 100.0 * (1.0 + last_t.abs());
        let pnt_scale = 100.0 * (1.0 + p1.max_dimension());
        if (last_knot - last_t).abs() > knot_scale * EFF_ZERO
            || p1.distance(last_pt) > pnt_scale * EFF_ZERO
        {
            // signal an error for now
            return Err(SolidError::curve(
                OP_ADD,
                CurveFailure::PieceNotContinuous {
                    knot_gap: (last_knot - last_t).abs(),
                    point_gap: p1.distance(last_pt),
                },
            ));
        }
    } else if !knots.is_empty() {
        // knots without control points: upstream reads past the polygon
        return Err(SolidError::InvalidInput {
            operation: OP_ADD,
            reason: "knots without control points",
        });
    }

    // when starting the curve
    if knots.is_empty() {
        // add the 1st control polygon point and start param
        knots.push(last_t);
        cntrl_poly.push(p1);
    }

    // add end param value
    knots.push(curr_t);

    // add middle and end control polygon points
    cntrl_poly.push(p2);
    cntrl_poly.push(p3);
    cntrl_poly.push(p4);
    Ok(())
}

/// `sm_FlushCrv`: builds the curve of a piecewise cubic Bezier control polygon and
/// its knots (one per span end). With `create_analytics`, a polygon of more than 5
/// points whose spans lie on one circle (to `10000 * EFF_ZERO` scaled) becomes an
/// exact quadratic arc when that arc matches the polygon's span ends within `tol`
/// (the arrays are then left as they are); otherwise the cubic B-spline is built
/// and both arrays are cleared. `None` (nothing built) for empty knots.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] when the polygon does not have `3 * (knots - 1) + 1`
/// points (upstream reads past it); those of the vector, frame, arc and canonical
/// constructions (`SER`), and that of the arc's `EditParameterization`, which upstream
/// ignores and the fork passes on (tangency-labs/smlib 8311f8e).
pub fn flush_crv(
    tol: f64,
    cntrl_poly: &mut Vec<Point3>,
    knots: &mut Vec<f64>,
    create_analytics: bool,
) -> Result<Option<BSplineCurve>> {
    let (Some(&first_knot), Some(&last_knot)) = (knots.first(), knots.last()) else {
        return Ok(None);
    };
    if cntrl_poly.len() != 3 * (knots.len() - 1) + 1 {
        return Err(SolidError::InvalidInput {
            operation: OP_FLUSH,
            reason: "control polygon size does not match the knots",
        });
    }
    let poly = |i: usize| cntrl_poly.get(i).copied().unwrap_or(Vec3::UNDEF);

    // Test to see if points are on an arc.
    if cntrl_poly.len() > 5 && create_analytics {
        let p1 = poly(0);
        let v1 = poly(1) - p1;
        let p2 = poly(3);
        let v2 = p2 - poly(2);
        let mut norm = v1.cross(v2);
        if norm.length_squared() > EFF_ZERO_SQ {
            norm = norm.unitize()?;
            let line_vec1 = norm.cross(v1);
            let line_vec2 = norm.cross(v2);
            let mut is_circle = true;
            let mut total_angle = 0.0;
            if let Ok((param1, _param2)) = line_line_closest_point(p1, line_vec1, p2, line_vec2) {
                let cent = p1 + param1 * line_vec1;
                let radius = cent.distance(p1);
                let last = poly(cntrl_poly.len() - 1);
                let mut size = p1.distance(p2) + p2.distance(last);
                size = max2(size, EFF_ZERO * (1.0 + p2.max_dimension()));
                let analytic_tol =
                    10000.0 * EFF_ZERO * (1.0 + p1.max_dimension() + p2.max_dimension());
                let mut ii = 3;
                while ii < cntrl_poly.len() {
                    let test_radius = cent.distance(poly(ii));
                    if (test_radius - radius).abs() > analytic_tol || radius > 100.0 * size {
                        // Avoid Making Really big circles.
                        is_circle = false;
                        break;
                    }
                    let vec1 = poly(ii - 3) - cent;
                    let vec2 = poly(ii) - cent;
                    if vec1.length_squared() > EFF_ZERO_SQ && vec2.length_squared() > EFF_ZERO_SQ {
                        total_angle += vec1.angle_between(vec2)?;
                    }
                    ii += 3;
                }

                if is_circle {
                    let x_axis = (poly(0) - cent).unitize()?;
                    let reference = poly(3) - cent;
                    let cross = x_axis.cross(reference);
                    let mut y_axis = cross.cross(x_axis);
                    if y_axis.length_squared() > EFF_ZERO_SQ {
                        y_axis = y_axis.unitize()?;
                        let mut ref_frame = Axis2Placement::IDENTITY;
                        ref_frame.set_canonical(cent, x_axis, y_axis)?;
                        if total_angle > PI * 2.0 {
                            total_angle = PI * 2.0;
                        }
                        total_angle *= 180.0 / PI;
                        let mut arc = BSplineCurve::create_circle_segment(
                            3,
                            &ref_frame,
                            radius,
                            0.0,
                            total_angle,
                            NurbCircleParam::Quadratic,
                        )?;
                        let ivl = Extent1d::from_min_max(first_knot, last_knot);
                        // status ignored upstream (passed on as the fork, 8311f8e)
                        arc.edit_parameterization(&ivl)?;
                        // Check whether the approximation is accurate.
                        let mut good_approximation = true;
                        let tol_sq = tol * tol;
                        for (jj, &param) in knots.iter().enumerate() {
                            let pnt = poly(jj * 3);
                            let test_pnt = arc.evaluate_point(param)?;
                            let dist_sq = test_pnt.distance_squared(pnt);
                            if dist_sq > tol_sq {
                                good_approximation = false;
                            }
                        }
                        if good_approximation {
                            return Ok(Some(arc));
                        }
                    }
                }
            }
        }
    }

    let k = knots.len();
    let mut knot_mult = vec![3usize; k];
    if let Some(m) = knot_mult.first_mut() {
        *m = 4;
    }
    if let Some(m) = knot_mult.last_mut() {
        *m = 4;
    }
    let new_bsp = BSplineCurve::create_canonical(&CanonicalData {
        dim: 3,
        degree: 3,
        control_points: cntrl_poly,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &knot_mult,
        knots,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;

    knots.clear();
    cntrl_poly.clear();
    Ok(Some(new_bsp))
}

/// `sm_UnitizeTangent`: the unit first derivative of `pvv` (position, first,
/// second derivative); for a zero first derivative the unit second derivative
/// when it points along `gap_vec` (towards the other curve), else zero. Also
/// returns the length of the first derivative.
#[must_use]
pub fn unitize_tangent(pvv: [Vec3; 3], gap_vec: Vec3) -> (Vec3, f64) {
    let mut len = pvv[1].length();
    let first_len = len;

    if len > EFF_ZERO {
        return (pvv[1] / len, first_len);
    }

    // a zero first derivative: use the 2nd derivative when it heads along the gap
    let dot = pvv[2].dot(gap_vec);
    if dot > EFF_ZERO {
        len = pvv[2].length();
        if len > EFF_ZERO {
            return (pvv[2] / len, first_len);
        }
        len = gap_vec.length();
        if len > EFF_ZERO {
            return (gap_vec / len, first_len);
        }
    }
    (Vec3::ZERO, first_len)
}

/// `sm_GetProjSignedAngle`: the counter-clockwise angle about `plane_normal` from
/// `pt1 - center` to `pt2 - center` (`-PI..=PI`), or [`BIG_DOUBLE`] when either
/// vector is zero or the second points against `side_direction`.
///
/// # Errors
///
/// Those of [`Vec3::ccw_angle_between`] (whose status upstream ignores; it cannot
/// fail for these non-zero vectors).
pub fn proj_signed_angle(
    pt1: Point3,
    pt2: Point3,
    center: Point3,
    plane_normal: Vec3,
    side_direction: Vec3,
) -> Result<f64> {
    // get and check Vec1 - nonZero
    let vec1 = pt1 - center;
    if vec1.length_squared() < EFF_ZERO_SQ {
        return Ok(BIG_DOUBLE);
    }

    // get and check Vec2 - nonZero and pointing in direction of sSideDirection
    let vec2 = pt2 - center;
    if vec2.length_squared() < EFF_ZERO_SQ || vec2.dot(side_direction) < 0.0 {
        return Ok(BIG_DOUBLE);
    }

    // get and return CCW angle in radians
    plane_normal.ccw_angle_between(vec1, vec2)
}

/// `sm_Output`: appends a tessellation point (parameter, position, tangent) to the
/// requested outputs.
pub fn output(
    pv: [Vec3; 2],
    param: f64,
    params: Option<&mut Vec<f64>>,
    points: Option<&mut Vec<Point3>>,
    tangents: Option<&mut Vec<Vec3>>,
) {
    if let Some(p) = params {
        p.push(param);
    }
    if let Some(p) = points {
        p.push(pv[0]);
    }
    if let Some(t) = tangents {
        t.push(pv[1]);
    }
}

/// Verdict of [`test_step`] on a tessellation step (`SmTessStepTestResultType`);
/// discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TessStepResult {
    /// `SM_ST_NOT_TESTED`.
    NotTested = 0,
    /// `SM_ST_ACCEPT_STEP`.
    Accept = 1,
    /// `SM_ST_CUT_STEP`.
    Cut = 2,
    /// `SM_ST_INCREASE_STEP`.
    Increase = 3,
}

/// `sm_TestStep`: tests the tessellation step of parameter length `step` from
/// `cur` to `next` (position, first derivative) against the maximum squared
/// distance, the chord height (of the Hermite span) and the tangent angle in
/// degrees; each test is skipped when its tolerance is at most `EFF_ZERO`.
#[must_use]
pub fn test_step(
    step: f64,
    cur: [Vec3; 2],
    next: [Vec3; 2],
    chord_height_tol: f64,
    angle_tol_deg: f64,
    max_dist_sq: f64,
) -> TessStepResult {
    let mut result = TessStepResult::Increase;

    // First do the distance checks because they are the easiest.
    if max_dist_sq > EFF_ZERO {
        let dist_sq = cur[0].distance_squared(next[0]);
        if dist_sq > max_dist_sq {
            return TessStepResult::Cut;
        }
        result = if dist_sq < max_dist_sq / 4.0 {
            TessStepResult::Increase
        } else {
            TessStepResult::Accept
        };
    }

    // Use a temporary hermite approximation to this segment.
    if chord_height_tol > EFF_ZERO {
        let herm = HermiteCurve::new(cur[0], cur[1] * step, next[0], next[1] * step, 3);
        let chord_height = herm.chord_height();
        if chord_height > chord_height_tol {
            return TessStepResult::Cut;
        }
        result = if chord_height < chord_height_tol / 2.0 && result != TessStepResult::Accept {
            TessStepResult::Increase
        } else {
            TessStepResult::Accept
        };
    }

    if angle_tol_deg > EFF_ZERO {
        if cur[1].length_squared() < EFF_ZERO_SQ || next[1].length_squared() < EFF_ZERO_SQ {
            return TessStepResult::Accept;
        }
        let Ok(angle_rad) = cur[1].angle_between(next[1]) else {
            return TessStepResult::Accept;
        };
        let angle_span = angle_rad * 180.0 / PI;
        if angle_span > angle_tol_deg {
            return TessStepResult::Cut;
        }
        result = if angle_span < angle_tol_deg / 2.0 && result != TessStepResult::Accept {
            TessStepResult::Increase
        } else {
            TessStepResult::Accept
        };
    }
    result
}

/// `sm_FindTestParams`: parameters to test in `[start, end]`: three per knot span
/// (at quarters), three in the partial spans at the ends when longer than
/// `EFF_ZERO_SQRT` (else the end itself), or the three quarter points when the
/// range lies in one span; `[start, end]` without knots.
#[must_use]
pub fn find_test_params(start: f64, end: f64, knots: &[f64]) -> Vec<f64> {
    let mut params = Vec::new();
    let n = knots.len();
    if n == 0 {
        params.push(start);
        params.push(end);
        return params;
    }
    let knot = |i: usize| knots.get(i).copied().unwrap_or(0.0);
    let mut l_start = 0;
    while knot(l_start) < start - EFF_ZERO && l_start < n - 1 {
        l_start += 1;
    }
    let mut l_end = n - 1;
    while l_end > 0 && knot(l_end) - EFF_ZERO > end {
        l_end -= 1;
    }

    // If same interval test 3 middle points of interval and return
    if l_start >= l_end {
        params.push(start + 0.25 * (end - start));
        params.push(start + 0.50 * (end - start));
        params.push(start + 0.75 * (end - start));
        return params;
    }

    // Add 3 start points first, if there's a gap between dParamStart and first knot.
    let mut delta = knot(l_start) - start;
    if delta > EFF_ZERO_SQRT {
        params.push(start + 0.25 * delta);
        params.push(start + 0.50 * delta);
        params.push(start + 0.75 * delta);
    } else {
        params.push(start);
    }

    // Add 3 points between each knot pair.
    for k in l_start + 1..=l_end {
        delta = knot(k) - knot(k - 1);
        params.push(knot(k - 1) + 0.25 * delta);
        params.push(knot(k - 1) + 0.50 * delta);
        params.push(knot(k - 1) + 0.75 * delta);
    }

    // Add 3 points at end if there's a gap.
    delta = end - knot(l_end);
    if delta > EFF_ZERO_SQRT {
        params.push(knot(l_end) + 0.25 * delta);
        params.push(knot(l_end) + 0.50 * delta);
        params.push(knot(l_end) + 0.75 * delta);
    } else {
        params.push(end);
    }
    params
}

// ---- evaluator objects ----------------------------------------------------------------

/// The arc-length integrand of a B-spline (`SmLengthIFEO`): the length of the
/// first derivative.
#[derive(Debug, Clone, Copy)]
pub struct LengthIntegrand<'a> {
    curve: &'a BSplineCurve,
}

impl<'a> LengthIntegrand<'a> {
    /// The integrand of `curve` (`SmLengthIFEO(const SmBSplineCurve&)`).
    #[must_use]
    pub const fn new(curve: &'a BSplineCurve) -> Self {
        Self { curve }
    }

    /// `|C'(t)|` (`Evaluate`, exact tangent values).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::evaluate`].
    pub fn evaluate(&self, t: f64) -> Result<f64> {
        let pv = self.curve.evaluate(t, 1, true, false)?;
        // The function being integrated is the first derivative of the curve
        Ok(at(&pv, 1).length())
    }
}

// ---- global solvers -------------------------------------------------------------------

/// The curve property a [`CurvePropertyGs`] looks for (`SmCurvePropertyType`);
/// discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CurvePropertyType {
    /// `SM_CP_PERPENDICULAR_TO_VECTOR`.
    PerpendicularToVector = 0,
    /// `SM_CP_INFLECTION_POINTS`.
    InflectionPoints = 1,
    /// `SM_CP_RADIUS_OF_CURVATURE`.
    RadiusOfCurvature = 2,
    /// `SM_CP_FIRST_DERIVATIVE_LENGTH`.
    FirstDerivativeLength = 3,
    /// `SM_CP_PARALLEL_TO_VECTOR`.
    ParallelToVector = 4,
    /// `SM_CP_SILHOUETTE_VECTOR`.
    SilhouetteVector = 5,
    /// `SM_CP_SILHOUETTE_POINT`.
    SilhouettePoint = 6,
    /// `SM_CP_X_NORMAL`.
    XNormal = 7,
    /// `SM_CP_Y_NORMAL`.
    YNormal = 8,
    /// `SM_CP_Z_NORMAL`.
    ZNormal = 9,
    /// `SM_CP_XYZ_NORMAL`.
    XyzNormal = 10,
    /// `SM_CP_MINIMIZE_FIRST_DERIVATIVE`.
    MinimizeFirstDerivative = 11,
    /// `SM_CP_MAXIMIZE_FIRST_DERIVATIVE`.
    MaximizeFirstDerivative = 12,
    /// `SM_CP_MINIMIZE_RADIUS_OF_CURVATURE`.
    MinimizeRadiusOfCurvature = 13,
    /// `SM_CP_MAXIMIZE_RADIUS_OF_CURVATURE`.
    MaximizeRadiusOfCurvature = 14,
    /// `SM_CP_PLANE_CLASSIFY`.
    PlaneClassify = 15,
    /// `SM_CP_PLANE_INTERSECTION`.
    PlaneIntersection = 16,
    /// `SM_CP_MINIMIZE_ANGLE_TO_PLANE`.
    MinimizeAngleToPlane = 17,
    /// `SM_CP_MINIMIZE_DIRECTED_ANGLE`.
    MinimizeDirectedAngle = 18,
    /// `SM_CP_MINIMIZE_CCW_ANGLE`.
    MinimizeCcwAngle = 19,
    /// `SM_CP_PROJECTED_POINT_MINIMIZE`.
    ProjectedPointMinimize = 20,
    /// `SM_CP_PROJECTED_POINT_MAXIMIZE`.
    ProjectedPointMaximize = 21,
    /// `SM_CP_CYLINDER_INTERSECTION`.
    CylinderIntersection = 22,
    /// `SM_CP_DISTANCE_TO_POINT`.
    DistanceToPoint = 23,
    /// `SM_CP_TANGENT_TO_CIRCLE`.
    TangentToCircle = 24,
    /// `SM_CP_POINT_INVERSION`.
    PointInversion = 25,
    /// `SM_CP_MAXIMA_TO_LINE`.
    MaximaToLine = 26,
    /// `SM_CP_MAXIMA_TO_PLANE`.
    MaximaToPlane = 27,
    /// `SM_CP_PROJECTED_TANGENT_THROUGH_POINT`.
    ProjectedTangentThroughPoint = 28,
}

impl CurvePropertyType {
    /// Every property, in upstream order.
    pub const ALL: [Self; 29] = [
        Self::PerpendicularToVector,
        Self::InflectionPoints,
        Self::RadiusOfCurvature,
        Self::FirstDerivativeLength,
        Self::ParallelToVector,
        Self::SilhouetteVector,
        Self::SilhouettePoint,
        Self::XNormal,
        Self::YNormal,
        Self::ZNormal,
        Self::XyzNormal,
        Self::MinimizeFirstDerivative,
        Self::MaximizeFirstDerivative,
        Self::MinimizeRadiusOfCurvature,
        Self::MaximizeRadiusOfCurvature,
        Self::PlaneClassify,
        Self::PlaneIntersection,
        Self::MinimizeAngleToPlane,
        Self::MinimizeDirectedAngle,
        Self::MinimizeCcwAngle,
        Self::ProjectedPointMinimize,
        Self::ProjectedPointMaximize,
        Self::CylinderIntersection,
        Self::DistanceToPoint,
        Self::TangentToCircle,
        Self::PointInversion,
        Self::MaximaToLine,
        Self::MaximaToPlane,
        Self::ProjectedTangentThroughPoint,
    ];

    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }

    /// The property with upstream value `code`, if any.
    #[must_use]
    pub fn from_code(code: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.code() == code)
    }
}

/// Whether `node` is part of a curve decomposition tree (`SM_AD_BEZIER_CURVE` or
/// `SM_AD_CURVE_DATA`).
pub const fn is_curve_aux<O>(node: &TreeNode<O>) -> bool {
    matches!(
        node.aux_type,
        AuxDataType::BezierCurve | AuxDataType::CurveData
    )
}

/// Whether `node` has data (`m_pData != NULL`).
pub const fn has_data<O>(node: &TreeNode<O>) -> bool {
    !matches!(node.data, NodeData::None)
}

/// `SmBezierAux1d::m_dMaxTurningAngleDeg` of a curve tree node.
pub fn span_max_turning_angle_deg<O>(tree: &Tree<O>, node: &TreeNode<O>) -> Result<f64> {
    Ok(tree.curve_aux(node)?.max_turning_angle_deg)
}

/// `SmBezierAux1d::GetEnds` of a curve tree node (start and end point, as stored
/// by the curve cache when it built the tree).
pub fn span_ends<O>(tree: &Tree<O>, node: &TreeNode<O>) -> Result<(Point3, Point3)> {
    let [start, end] = tree.curve_aux(node)?.ends;
    Ok((start, end))
}

/// The corners of `SmBezierSpan::GetPseudoBox` of a curve tree node.
pub fn span_pseudo_box_corners<O>(tree: &Tree<O>, node: &TreeNode<O>) -> Result<[Point3; 8]> {
    Ok(tree.curve_span(node)?.pseudo_box.corners())
}

/// Angle measure of the `MINIMIZE_*ANGLE*` properties for the unit projected
/// vector `vec` (`dCosTheta` upstream).
pub fn property_angle(
    prop: CurvePropertyType,
    o1: Vec3,
    o2: Vec3,
    vec: Vec3,
) -> Result<f64> {
    if prop == CurvePropertyType::MinimizeAngleToPlane {
        Ok(PI / 2.0 - acos(vec.dot(o2).abs()))
    } else {
        // SM_CP_MINIMIZE_DIRECTED_ANGLE
        let mut cos_theta = o1.ccw_angle_between(o2, vec)?;
        if cos_theta > PI {
            cos_theta = 2.0 * PI - cos_theta; // make range 0 to -180
        }
        if prop == CurvePropertyType::MinimizeCcwAngle && cos_theta < 0.0 {
            cos_theta += 2.0 * PI;
        }
        Ok(cos_theta)
    }
}

/// `GetKnots`' out-parameters with its status. The classifying overrides
/// (`SmCrvOnSurf`, `SmCrvInVolume`) write the base curve's knots and multiplicities
/// before their classification can fail (`SER`), and their own callers ignore the
/// status and read what was written.
#[derive(Debug, Clone, PartialEq)]
pub struct KnotsWithStatus {
    /// `rKnots`.
    pub knots: Vec<f64>,
    /// `pOptMults`.
    pub mults: Vec<usize>,
    /// The returned status: `Err` (never [`SolidError::Unported`]) for a failing one.
    pub status: Result<()>,
}

impl KnotsWithStatus {
    /// A successful `GetKnots`.
    #[must_use]
    pub const fn success(knots: Vec<f64>, mults: Vec<usize>) -> Self {
        Self {
            knots,
            mults,
            status: Ok(()),
        }
    }

    /// The lists, or the failing status.
    ///
    /// # Errors
    ///
    /// The failing status.
    pub fn into_result(self) -> Result<(Vec<f64>, Vec<usize>)> {
        self.status?;
        Ok((self.knots, self.mults))
    }
}

/// The lists a caller that ignores `GetKnots`' status reads: what was written, also on a
/// failing status; empty when nothing was (an error before the out-parameters, as
/// `ignored`).
///
/// # Errors
///
/// [`SolidError::Unported`].
pub fn knots_ignoring_status(r: Result<KnotsWithStatus>) -> Result<(Vec<f64>, Vec<usize>)> {
    Ok(ignored(r)?.map_or_else(Default::default, |r| (r.knots, r.mults)))
}
