// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p3::PointSolveOptions;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::ang_tol_rad;
use crate::geom::tol::are_parallel;
use crate::geom::tol::are_perpendicular;
use crate::geom::tol::are_same;
use crate::geom::tol::eff_zero;
use crate::geom::tol::scaled_zero_sq_of;
use crate::geom::tol::ScaledZero;
use crate::geom::tol::UNINIT_TOL;
use crate::geom::tol::ZONE_TOL_3D;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::IntersectionPointType;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::face::p2 as face_p2;
use crate::topology::EdgeuseId;
use crate::EntityRef;

use super::p1::IntervalPosition;

pub const OP_CC: &str = "intersect::curve_class::p2::CurveClassification";
pub const OP_INSERT: &str = "intersect::curve_class::p2::insert_at";
pub const OP_RESET: &str = "intersect::curve_class::p2::reset";
pub const OP_CONNECT: &str = "intersect::curve_class::p2::connect_intervals";
pub const OP_EDIT: &str = "intersect::curve_class::p2::edit_interval";

/// `lMaxRecursion` of `sm_RefineCCIToSurfaces`.
pub const MAX_REFINE_RECURSION: u64 = 5;

/// The arguments of [`CurveClassification::reset`] (`ReSet`), with upstream's defaults
/// from [`Default`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResetOptions<O> {
    /// `cpOptCurve` (default `NULL`): with `uv_curve`, `None` for both keeps the current
    /// curve and only resets the intervals.
    pub curve: Option<O>,
    /// `cpOptInterval` (default `NULL`): the interval of the new curve, required with a
    /// new curve.
    pub interval: Option<Extent1d>,
    /// `cpOptUVCurve` (default `NULL`).
    pub uv_curve: Option<O>,
    /// `sZoneTol3d`, an `SmZoneTol3d` (default `SM_ZONE_TOL_3D`): the zone tolerance of
    /// the curve's source, given to the first interval's point classifications.
    pub zone_tol_3d: f64,
    /// `bIsCurveOwned` (default `FALSE`).
    pub is_curve_owned: bool,
    /// `bIsCurveCurrent` (default `TRUE`).
    pub is_curve_current: bool,
    /// `cpSurface1` (default `NULL`).
    pub surface1: Option<O>,
    /// `cpSurface2` (default `NULL`).
    pub surface2: Option<O>,
    /// `cpUVCurve2` (default `NULL`).
    pub uv_curve2: Option<O>,
    /// `cpTI` (default `NULL`).
    pub ti: Option<O>,
}

impl<O> Default for ResetOptions<O> {
    fn default() -> Self {
        Self {
            curve: None,
            interval: None,
            uv_curve: None,
            zone_tol_3d: ZONE_TOL_3D,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            uv_curve2: None,
            ti: None,
        }
    }
}

/// The result of [`refine_cci_to_surfaces`] (its out-params; the status is always
/// `SM_SUCCESS` when no error is returned).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RefineCci {
    /// `bSSSPointFlag`: use the surf/surf/surf intersection point.
    pub sss_point_flag: bool,
    /// `vSSSPoint` out: the surf/surf/surf point (the caller's value unless set).
    pub sss_point: Point3,
    /// `dDeviation`: the largest curve / surf/surf/surf point distance.
    pub deviation: f64,
    /// `lRecursionCount` out: the recursion counter after the call.
    pub recursion_count: u64,
}

/// An interval index the caller gave that is not below the classification's `size` (rule 9;
/// upstream's `SER(SM_ERR)`).
#[track_caller]
pub fn index_past_end(op: &'static str, index: usize, size: usize) -> SolidError {
    SolidError::intersect(op, IntersectFailure::IntervalIndexPastEnd { index, size })
}

/// A new interval end the caller gave outside the range its neighbours `allowed` (rule 9;
/// upstream's `SER(SM_ERR)`).
#[track_caller]
pub fn outside_range(op: &'static str, param: f64, allowed: &Extent1d) -> SolidError {
    SolidError::intersect(
        op,
        IntersectFailure::ParameterOutsideRange {
            param,
            min: allowed.min(),
            max: allowed.max(),
        },
    )
}
