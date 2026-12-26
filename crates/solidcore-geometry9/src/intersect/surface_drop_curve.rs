// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_curve::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_curve::*;
pub(crate) use ::solidcore_geometry7::intersect::surface_drop_curve::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_curve::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::knots_ignoring_status;
use crate::curve::curve::p5::make_curve_cache;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::curve::Curve;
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
use crate::intersect::surface_drop_lib::p3::{DropSolveContext, TraceOptions};
use crate::intersect::surface_tracer::{
    flush_curve_in, trace_curve_base, NextPoint, SurfaceTrace, SurfaceTracer, TraceOutput,
    TracePoint, TracePointId, TracePointType,
};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::drop_vectors;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::surface_point_solve::p3::EmptyAnswer;

/// Methods of [`SurfaceDropCurve`] that need more than its own crate has.
pub trait SurfaceDropCurveInGeometry9<'s>: Sized {
    fn trace_curve_2(
        &mut self,
        k: &Kernel,
        start: TracePointId,
        out: &mut TraceOutput,
    ) -> Result<()>;
}

impl<'s> SurfaceDropCurveInGeometry9<'s> for SurfaceDropCurve<'s> {
    /// `SmSurfaceDropCurve::TraceCurve2`: appends `start` to the curve points and drops
    /// the curve from its parameter to the next break onto the G1 sub-domain around
    /// it (`DropCurve`); one UV curve (of a seam pair, the one starting nearer
    /// `start`) is added to `out`, otherwise the base tracer
    /// ([`trace_curve_base`]) traces and flushes the curve.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without breaks; `InvalidInput` for an unknown `start`;
    /// those of the domain intersection and the flush. A refused boundary
    /// proof returns its error without queuing this start for a later trace.
    fn trace_curve_2(
        &mut self,
        k: &Kernel,
        start: TracePointId,
        out: &mut TraceOutput,
    ) -> Result<()> {
        self.trace_curve_2_in::<NoObject>(k, start, out, None, None)
    }
}
