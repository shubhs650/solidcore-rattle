// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_tracer` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::is_zero;
use crate::geom::tree::{NodeData, SurfaceAux, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;

/// `SM_UNDEF_ULONG`.
const UNDEF_ULONG: u64 = 123_456_789;

/// `NUM_TEST_POINTS` of `ComputeSpanDeviation`.
pub const NUM_TEST_POINTS: usize = 5;
/// `NUM_ISO_TEST_POINTS` of `TestIsoCurve`.
pub const NUM_ISO_TEST_POINTS: usize = 10;

pub const OP_TRACE: &str = "intersect::surface_tracer::trace_curve";
pub const OP_REVERSE: &str = "intersect::surface_tracer::SurfaceTracer::reverse_curve_direction";
pub const OP_BOUNDARY: &str = "intersect::surface_tracer::find_boundary_start_points";
pub const OP_POINT: &str = "intersect::surface_tracer::SurfaceTracer::point";
pub const OP_HOOK: &str = "intersect::surface_tracer::SurfaceTrace";

/// The kind of a trace point (`SmTracePointType`); discriminants are upstream's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(i32)]
pub enum TracePointType {
    /// `SM_TP_UNDEF`.
    #[default]
    Undef = 0,
    /// `SM_TP_NORMAL`.
    Normal = 1,
    /// `SM_TP_SINGULARITY`: the trace meets a singularity here.
    Singularity = 2,
    /// `SM_TP_TANGENT_POINT`: an isolated tangent point.
    TangentPoint = 3,
    /// `SM_TP_TANGENT_LINE`.
    TangentLine = 4,
}

impl TracePointType {
    /// The enumerator of an upstream value, `None` outside the enum.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        Some(match code {
            0 => Self::Undef,
            1 => Self::Normal,
            2 => Self::Singularity,
            3 => Self::TangentPoint,
            4 => Self::TangentLine,
            _ => return None,
        })
    }
}

/// One sample of a traced curve (`SmTracePnt`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TracePoint {
    /// `m_dCurveParameter`.
    pub curve_parameter: f64,
    /// `m_v3DCurvePV`: 3D position, 3D tangent (not unitized), unused.
    pub curve_3d: [Vec3; 3],
    /// `m_vUVCurvePV`: UV position, UV tangent, unused.
    pub curve_uv: [Vec2; 3],
    /// `m_vSurfacePV`: `[0][0]` position, `[1][0]` `S_u`, `[0][1]` `S_v`, `[1][1]`
    /// `S_uv`, `[2][0]` `S_uu`, `[0][2]` `S_vv`, `[2][2]` the unit normal.
    pub surface: [[Vec3; 3]; 3],
    /// `m_dSurfDropDist`: curve point to surface drop point distance along the
    /// normal line.
    pub surf_drop_dist: f64,
    /// `m_dSurfNormLineDist`: curve point to surface normal line distance.
    pub surf_norm_line_dist: f64,
    /// `m_ePointType`.
    pub point_type: TracePointType,
    /// `m_lUserLong`.
    pub user_long: u64,
    /// `m_dUserDouble1`.
    pub user_double1: f64,
    /// `m_dUserDouble2`.
    pub user_double2: f64,
}

impl Default for TracePoint {
    fn default() -> Self {
        Self::new()
    }
}

impl TracePoint {
    /// `SmTracePnt()`: undefined scalars and type; zero vectors (upstream leaves
    /// them uninitialised).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            curve_parameter: UNDEF_DOUBLE,
            curve_3d: [Vec3::ZERO; 3],
            curve_uv: [Vec2::ZERO; 3],
            surface: [[Vec3::ZERO; 3]; 3],
            surf_drop_dist: UNDEF_DOUBLE,
            surf_norm_line_dist: UNDEF_DOUBLE,
            point_type: TracePointType::Undef,
            user_long: UNDEF_ULONG,
            user_double1: UNDEF_DOUBLE,
            user_double2: UNDEF_DOUBLE,
        }
    }

    /// A fresh block of `m_vTrcPntMgr` (`GetNewElement`: zero-filled memory, no
    /// constructor run): every field zero, type [`TracePointType::Undef`].
    #[must_use]
    pub const fn zeroed() -> Self {
        Self {
            curve_parameter: 0.0,
            curve_3d: [Vec3::ZERO; 3],
            curve_uv: [Vec2::ZERO; 3],
            surface: [[Vec3::ZERO; 3]; 3],
            surf_drop_dist: 0.0,
            surf_norm_line_dist: 0.0,
            point_type: TracePointType::Undef,
            user_long: 0,
            user_double1: 0.0,
            user_double2: 0.0,
        }
    }

    /// `~SmTracePnt`: resets the scalars and the type (the vectors are kept).
    pub fn reset(&mut self) {
        self.curve_parameter = UNDEF_DOUBLE;
        self.surf_drop_dist = UNDEF_DOUBLE;
        self.surf_norm_line_dist = UNDEF_DOUBLE;
        self.point_type = TracePointType::Undef;
        self.user_long = UNDEF_ULONG;
        self.user_double1 = UNDEF_DOUBLE;
        self.user_double2 = UNDEF_DOUBLE;
    }

    /// `SmPoint3d(m_vUVCurvePV[0])`.
    pub fn uv_point_3d(&self) -> Point3 {
        Vec3::from(self.curve_uv[0])
    }
}

/// The object of the boundary solutions of
/// [`SurfaceTrace::find_solutions_on_boundary_curve`]: the boundary iso curve.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BoundaryCurve {
    /// The curve's natural interval (`SmCurve::GetNaturalInterval`), when known.
    pub natural_interval: Option<Extent1d>,
}

impl SolutionObject for BoundaryCurve {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        self.natural_interval
    }
}

/// A trace point in the tracer's arena (`SmTracePnt*` into `m_vTrcPntMgr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TracePointId(pub usize);

/// `smos_Min`.
pub fn min2(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Fabs`.
pub fn fabs(a: f64) -> f64 {
    if a < 0.0 {
        -a
    } else {
        a
    }
}

/// What [`SurfaceTrace::compute_next_point`] found (`ComputeNextPoint`'s outputs).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct NextPoint {
    /// `rbFoundGoodPoint`: the step satisfies the tolerances.
    pub found_good_point: bool,
    /// `rdDeviationFound`: the span deviation.
    pub deviation: f64,
    /// `rdAngleFoundRad`: the tangent angle change.
    pub angle_rad: f64,
    /// `rbClipped`: the step would cross the domain boundary and was clipped (or
    /// ended at a singularity).
    pub clipped: bool,
    /// `rbBoundaryHit`: the current point is on the boundary and the step leaves.
    pub boundary_hit: bool,
}
