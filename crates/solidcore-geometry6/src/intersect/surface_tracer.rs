// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_tracer` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_tracer::*;

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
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
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;

/// The base members of a surface tracer (`SmSurfaceTracer`'s data).
#[derive(Debug, Clone)]
pub struct SurfaceTracer<'s> {
    /// `m_cpSurface`: the surface the curves are traced on.
    pub surface: &'s Surface,
    /// `m_vUVDomain`: the domain traced in.
    pub uv_domain: Extent2d,
    /// `m_dThisAngTolRad`: largest tangent angle change between two trace points.
    pub ang_tol_rad: f64,
    /// `m_dThisApproxTol3d`: largest curve deviation between two trace points.
    pub approx_tol_3d: f64,
    /// `m_vTrcPntMgr`: every trace point made.
    pub points: Vec<TracePoint>,
    /// `m_pStartPoint`: start of the interior trace in progress.
    pub start_point: Option<TracePointId>,
    /// `m_vCurvePoints`: the trace points of the curve being traced, in order.
    pub curve_points: Vec<TracePointId>,
    /// `m_dCurveTraceDirection`: `1` forward, `-1` backward.
    pub curve_trace_direction: f64,
    /// `m_bCurveIsClosed`.
    pub curve_is_closed: bool,
    /// `m_vStartPoints`: start points of the curves still to trace.
    pub start_points: Vec<TracePointId>,
}

impl<'s> SurfaceTracer<'s> {

    /// `GetThisApproxTol3d`.
    #[must_use]
    pub const fn approx_tol_3d(&self) -> f64 {
        self.approx_tol_3d
    }

    /// `GetThisAngTolRad`.
    #[must_use]
    pub const fn ang_tol_rad(&self) -> f64 {
        self.ang_tol_rad
    }

    /// `m_vTrcPntMgr.GetNewElement()` filled with `point`.
    pub fn new_point(&mut self, point: TracePoint) -> TracePointId {
        self.points.push(point);
        TracePointId(self.points.len() - 1)
    }

    /// The trace point `id`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an id this tracer did not make.
    pub fn point(&self, id: TracePointId) -> Result<&TracePoint> {
        self.points
            .get(id.0)
            .ok_or(SolidError::invalid_input(OP_POINT, "unknown trace point"))
    }

    /// The trace point `id`, mutable.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an id this tracer did not make.
    pub fn point_mut(&mut self, id: TracePointId) -> Result<&mut TracePoint> {
        self.points
            .get_mut(id.0)
            .ok_or(SolidError::invalid_input(OP_POINT, "unknown trace point"))
    }

    /// The number of trace points made.
    #[must_use]
    pub fn point_count(&self) -> usize {
        self.points.len()
    }

    /// The node before `id` in the circular curve point list
    /// (`m_vCurvePoints.GetPrevNode`): the last node before the first.
    pub fn prev_curve_point(&self, id: TracePointId) -> Option<TracePointId> {
        let i = self.curve_points.iter().position(|&p| p == id)?;
        if i == 0 {
            self.curve_points.last().copied()
        } else {
            self.curve_points.get(i - 1).copied()
        }
    }

    /// `SmSurfaceTracer::ComputeStepSize`: the old step, or a hundredth of the
    /// smaller domain side when the old step is zero.
    #[must_use]
    pub fn compute_step_size(&self, old_step_size: f64) -> f64 {
        // Surface UVDomain of interest
        let uv_size = self.uv_domain.size();

        // default step size - expect derived classes to compute this differently
        if is_zero(old_step_size) {
            min2(uv_size.x, uv_size.y) * 1.0e-2
        } else {
            old_step_size
        }
    }

    /// `AddPointToCurve`: appends `id` to the curve points.
    pub fn add_point_to_curve(&mut self, id: TracePointId) {
        self.curve_points.push(id);
    }

    /// `AddStartPoint`: appends `id` to the start points unless a start point lies
    /// within `SM_EFF_ZERO` (squared UV distance) of it; two singular points match
    /// only when their 3D tangents are parallel and point the same way.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for unknown ids.
    pub fn add_start_point(&mut self, id: TracePointId) -> Result<()> {
        let start = *self.point(id)?;
        let mut found_match = false;

        // for every startpoint
        for &p in &self.start_points {
            // get dist to candidate point
            let tsp = self.point(p)?;
            let dist_uv1_sq = start.curve_uv[0].distance_squared(tsp.curve_uv[0]);

            // when candidate points are near one another
            if dist_uv1_sq < EFF_ZERO {
                // when both points mark a surface singularity
                if start.point_type == TracePointType::Singularity {
                    if tsp.point_type == TracePointType::Singularity {
                        // points are the same when tangents are the same
                        let cross = start.curve_3d[1].cross(tsp.curve_3d[1]);
                        if cross.length_squared() < EFF_ZERO_SQ
                            && start.curve_3d[1].dot(tsp.curve_3d[1]) > 0.0
                        {
                            found_match = true; // Yes the tangents match
                            break;
                        }
                    }
                } else {
                    // not singularity just distance check is fine
                    found_match = true;
                    break;
                }
            }
        }

        // when candidate point is unique
        if !found_match {
            self.start_points.push(id);
        }
        Ok(())
    }

    /// `SmSurfaceTracer::ReverseCurveDirection`: reverses the curve points, their
    /// tangents and their parameters (the new first point has parameter `0`).
    ///
    /// # Errors
    ///
    /// [`IntersectFailure::NoCurveToReverse`] (`SM_ERR_NULL_POINTER`) for an empty curve:
    /// the kernel's own callers reverse only a curve with points.
    pub fn reverse_curve_direction(&mut self) -> Result<()> {
        if self.curve_points.is_empty() {
            return Err(SolidError::intersect(
                OP_REVERSE,
                IntersectFailure::NoCurveToReverse,
            ));
        }

        // Grab points in m_vCurvePoints list into an array, and empty the list.
        let pnts = core::mem::take(&mut self.curve_points);

        let mut curr_param = 0.0;
        for i in (1..=pnts.len()).rev() {
            let id = *pnts
                .get(i - 1)
                .ok_or(SolidError::invalid_input(OP_REVERSE, "index"))?;
            let prev_param = if i > 1 {
                let prev = *pnts
                    .get(i - 2)
                    .ok_or(SolidError::invalid_input(OP_REVERSE, "index"))?;
                Some(self.point(prev)?.curve_parameter)
            } else {
                None
            };
            let pnt = self.point_mut(id)?;
            pnt.curve_3d[1] = -pnt.curve_3d[1];
            pnt.curve_3d[2] = -pnt.curve_3d[2];
            pnt.curve_uv[1] = -pnt.curve_uv[1];
            pnt.curve_uv[2] = -pnt.curve_uv[2];
            let delta_param = match prev_param {
                Some(p) => pnt.curve_parameter - p,
                None => 0.0,
            };
            pnt.curve_parameter = curr_param;
            curr_param += delta_param;
            self.curve_points.push(id);
        }
        Ok(())
    }
}

/// The curves [`SurfaceTrace::do_trace`] (and the helpers adding to its arrays)
/// produce: one entry per traced curve in each array.
#[derive(Debug, Clone, Default)]
pub struct TraceOutput {
    /// `p3DCurves`: the 3D curves.
    pub curves_3d: Vec<Curve>,
    /// `pSurfaceUVCurves`: the UV curves.
    pub uv_curves: Vec<Curve>,
    /// `pMaxDropDists`: the largest curve to surface drop distance of each curve.
    pub max_drop_dists: Vec<f64>,
    /// `pDeviations`: the largest curve to surface normal line distance of each
    /// curve.
    pub deviations: Vec<f64>,
}

/// `sm_FlushCrv`: a cubic of `dim` through the Bezier control points `cntrl_poly`
/// with the unique knots `knots` (full multiplicity), appended to `curves`;
/// nothing for fewer than two knots.
pub fn flush_crv(
    dim: u64,
    cntrl_poly: &[Point3],
    knots: &[f64],
    curves: &mut Vec<Curve>,
) -> Result<()> {
    // no work - not enough points
    if knots.len() < 2 {
        return Ok(());
    }

    // Set up knot vector: cubic, full multiplicities.
    let num_mults = knots.len();
    let mut knot_mult = vec![3_usize; num_mults];
    if let Some(m) = knot_mult.first_mut() {
        *m = 4;
    }
    if let Some(m) = knot_mult.last_mut() {
        *m = 4;
    }

    // Create the curve.
    let new_bsp = BSplineCurve::create_canonical(&CanonicalData {
        dim,
        degree: 3,
        control_points: cntrl_poly,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &knot_mult,
        knots,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;

    // set output
    curves.push(Curve::from(new_bsp));
    Ok(())
}

/// A new normal trace point at `uv` offered to the start points.
pub fn add_boundary_start_point(t: &mut SurfaceTracer<'_>, uv: Point2) -> Result<()> {
    let mut p = TracePoint::zeroed();
    p.point_type = TracePointType::Normal;
    p.curve_uv[0] = uv;
    let id = t.new_point(p);
    t.add_start_point(id)
}
