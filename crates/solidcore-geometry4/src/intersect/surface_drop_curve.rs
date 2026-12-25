// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_curve` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::knots_ignoring_status;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::line::Line;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_lib::p3::TraceOptions;
use crate::intersect::surface_tracer::NextPoint;
use crate::intersect::surface_tracer::TracePoint;
use crate::intersect::surface_tracer::TracePointId;
use crate::intersect::surface_tracer::TracePointType;
use crate::math::{EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::drop_vectors;
use crate::surface::surface_point_solve::p3::EmptyAnswer;

/// `NUM_TEST_POINTS` of `ComputeSpanDeviation`.
pub const NUM_TEST_POINTS: usize = 5;

pub const OP_CPV: &str = "intersect::surface_drop_curve::SurfaceDropCurve::compute_point_values";
pub const OP_STEP: &str = "intersect::surface_drop_curve::SurfaceDropCurve::step_size";
pub const OP_BOUNDARY: &str = "intersect::surface_drop_curve::SurfaceDropCurve::boundary_start_points";
pub const OP_TRACE2: &str = "intersect::surface_drop_curve::SurfaceDropCurve::trace_curve_2";

/// `smos_Fabs`.
pub fn fabs(a: f64) -> f64 {
    if a < 0.0 {
        -a
    } else {
        a
    }
}

/// `smos_Max`: `a > b ? a : b`.
pub fn max2(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min`: `a < b ? a : b`.
pub fn min2(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `SmBoolean bFromLeft` as a span side.
pub const fn side(from_left: bool) -> Side {
    if from_left {
        Side::Left
    } else {
        Side::Right
    }
}

/// The objects of the curve solves (no solution keeps one).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoObject;

impl SolutionObject for NoObject {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
}

/// The UV point of a surface solution's start parameters.
pub fn start_uv(s: &Solution<NoObject>) -> Point2 {
    Point2::new(
        s.start.parameters.first().copied().unwrap_or(0.0),
        s.start.parameters.get(1).copied().unwrap_or(0.0),
    )
}

/// The foot `FindBoundaryStartPoints` takes from the drop of the point just past a
/// singular start, the `jj`th solution or else the first. Not upstream (#23057): when
/// the drop proved that no surface point lies within its bound
/// ([`EmptyAnswer::NoPointWithinTarget`]; the curve lies on the surface and the bound
/// is the curve-on-surface distance), the curve leaves the surface there and the
/// start starts nothing (`None`), as an empty step-off drop of a several-solution
/// start does. An empty drop not proved so (unbounded, no candidate, or a tree solve
/// that failed) leaves the singularity unresolved: the drop found no foot (rule 7).
pub fn singular_step_off(found: &[Point2], answer: EmptyAnswer, jj: usize) -> Result<Option<Point2>> {
    let pick = if found.len() > jj {
        found.get(jj)
    } else {
        found.first()
    };
    match (pick, answer) {
        (Some(p), _) => Ok(Some(*p)),
        (None, EmptyAnswer::NoPointWithinTarget) => Ok(None),
        (None, EmptyAnswer::Unproved) => {
            Err(SolidError::intersect(OP_BOUNDARY, IntersectFailure::NoFoot))
        }
    }
}

// ---- static helpers -----------------------------------------------------------------------

/// What [`test_point`] found (`sm_TestPoint`'s outputs).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PointTest {
    /// `rbGoodPoint`: the 3D point is within the tolerance of the surface normal line
    /// at the surface point.
    pub good_point: bool,
    /// `rdSurfDropDist`: the distance from the 3D point to the surface along the
    /// normal line (`0` when not good).
    pub surf_drop_dist: f64,
    /// `rdSurfNormLineDist`: the distance from the 3D point to the normal line (`0`
    /// when not good).
    pub surf_norm_line_dist: f64,
}

/// `sm_AddBreak`: inserts `new_break` into the sorted `breaks` unless a value within
/// `100 * SM_EFF_ZERO * (1 + |new_break|)` is already there.
pub fn add_break(breaks: &mut Vec<f64>, new_break: f64) {
    let scaled_zero = EFF_ZERO * 100.0 * (1.0 + fabs(new_break));

    // find newBreak values position in the rBreaks list
    let mut insertion = breaks.len();
    for (ii, &b) in breaks.iter().enumerate() {
        // skip duplicate values
        if fabs(new_break - b) < scaled_zero {
            return;
        }

        // mark target index
        if new_break < b {
            insertion = ii;
            break;
        }
    }

    // insert new value
    breaks.insert(insertion, new_break);
}

/// `pv[i]` of an evaluation (zero when missing).
pub fn at(pv: &[Vec3], i: usize) -> Vec3 {
    pv.get(i).copied().unwrap_or(Vec3::ZERO)
}

/// `a[i]`, `InvalidInput` out of range.
pub fn index(a: &[f64], i: usize) -> Result<f64> {
    a.get(i)
        .copied()
        .ok_or(SolidError::invalid_input(OP_BOUNDARY, "index out of range"))
}

/// `a[i] = v`, `InvalidInput` out of range.
pub fn set_index(a: &mut [f64], i: usize, v: f64) -> Result<()> {
    let slot = a
        .get_mut(i)
        .ok_or(SolidError::invalid_input(OP_BOUNDARY, "index out of range"))?;
    *slot = v;
    Ok(())
}

/// `a[i]` of UV points, `InvalidInput` out of range.
pub fn index2(a: &[Point2], i: usize) -> Result<Point2> {
    a.get(i)
        .copied()
        .ok_or(SolidError::invalid_input(OP_BOUNDARY, "index out of range"))
}

/// `conts[i] <= SM_CT_C0`.
pub fn is_c0(conts: &[ContinuityType], i: usize) -> Result<bool> {
    let c = conts
        .get(i)
        .copied()
        .ok_or(SolidError::invalid_input(OP_BOUNDARY, "index out of range"))?;
    Ok(c as i32 <= ContinuityType::C0 as i32)
}
