// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::line::Line;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_OUTSIDE_OF_DOMAIN};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Point3;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;

use super::p1::not_b_spline;

pub const OP_ADJUST: &str = "surface::surf_of_revolution::p2::SurfOfRevolution::adjust_step_uv_domain";
pub const OP_STEP_INV: &str = "surface::surf_of_revolution::p2::SurfOfRevolution::step_inversion";
pub const OP_TRIM: &str = "surface::surf_of_revolution::p2::SurfOfRevolution::trim_with_domain";

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

use crate::error::surface::SurfaceFailure;

/// The error of [`SurfOfRevolution::step_inversion_with_outputs`] for a point whose
/// rotation into the generator's plane does not drop onto the generator (upstream
/// `SM_ERR` after setting `SM_LT_EXTERIOR`): an answer, not a failure, in the
/// SolidCraft fork (tangency-labs/smlib dfc7cb6, `SM_ERR_NOT_WITHIN_TOLERANCE`). Its
/// cause, [`SurfaceFailure::PointNotOnGenerator`], from this inversion.
pub fn is_off_generator(e: &SolidError) -> bool {
    matches!(
        e.surface_failure(),
        Some(SurfaceFailure::PointNotOnGenerator)
    ) && e.operation() == OP_STEP_INV
}

/// The off-surface failure of `operation` (status `SM_ERR_NOT_WITHIN_TOLERANCE`): an
/// analytic inversion's answer that the point is off the surface (tangency-labs/smlib dfc7cb6).
pub fn not_within_tolerance(operation: &'static str) -> SolidError {
    SolidError::surface(operation, SurfaceFailure::PointOffSurface)
}

/// The solution object of solves whose solutions name no object.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NoHandle;

impl SolutionObject for NoHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
}

/// The outputs of [`SurfOfRevolution::step_inversion_with_outputs`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepInversionOutputs {
    /// STEP parameters: angle in degrees, generator parameter (`rdAnalUVParameter`).
    pub uv: Point2,
    /// The point's location (`reLocation`).
    pub location: LocationType,
    /// The point is in the sweep interval (upstream returns `SM_ERR` otherwise).
    pub inside: bool,
}

/// A curve named by the solutions of a curve intersection: its natural interval (the
/// solvers' duplicate tests read it through the object, as upstream does).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(pub Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}
