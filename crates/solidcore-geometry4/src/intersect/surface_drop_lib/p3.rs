// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p3::*;

use crate::error::intersect::IntersectFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_intersector::sphere_span;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::CreateUvTrimCurvePathType;
use crate::surface::surface::p2::DropCurveFailArgs;
use crate::surface::surface::p2::DropOutcome;
use crate::surface::surface::p2::UNSURE;
use crate::surface::surface::p5::within_a_pole;
use crate::topology::ObjectHandle;

use super::boundary_moves::uneven_widening;
use super::knot_lines::derivative_jumps;
use super::p1::remove_duplicate_drop_point_solutions;
use super::p1::DropFailRecord;
use super::p2::PointOutcome;
use super::p2::SS_NONE;

/// `SM_ERR_NOT_CONVERGING` (`SmMessages.h`).
pub(crate) use crate::error::SM_ERR_NOT_CONVERGING;

/// `SM_ERR_DEGENERATE_SURFACE` (`SmMessages.h`): the drop domain is degenerate.
pub(crate) use crate::error::SM_ERR_DEGENERATE_SURFACE;

/// `SM_ERR_BAD_FIND_DEGEN_PARAM` (`SmMessages.h`): `FindDegenParamForDirection` failed
/// for a start point on a pole (recorded only).
pub(crate) use crate::error::SM_ERR_BAD_FIND_DEGEN_PARAM;

/// Most drop points the span subdivision stack of [`Surface::drop_curve_base`] holds
/// (upstream: unbounded).
pub const MAX_SPAN_DEPTH: usize = 64;

/// A span shorter than `1/SHORT_SPAN_DIVISOR` of the drop interval passes the accuracy test
/// whatever its samples say (upstream), unless [`span_proved_off`] proves it off the curve.
pub const SHORT_SPAN_DIVISOR: f64 = 8000.0;

/// Most short steps the trace may add through subdivision or by accepting a
/// failed accuracy test at the floor: as many as would cover the interval
/// at the floor's length (not upstream, #30139).
pub const MAX_SHORT_SPANS: usize = 8000;

/// The operation of a drop the boundary fix-up refused (`boundary_moves`).
pub const OP_REFUSED: &str = "intersect::surface_drop_lib::fix_boundary_curves_bounded";
pub const OP: &str = "intersect::surface_drop_lib::Surface::drop_curve_base";

/// What [`Surface::drop_curve_base`] made (`DropCurve`'s outputs).
#[derive(Debug, Clone)]
pub struct DropCurveOut {
    /// `rdMaxDropToSurf`: the largest distance between the curve and the surface along
    /// the dropped curves.
    pub max_drop_to_surf: f64,
    /// `rdMaxApproxDev`: the largest deviation of the curve from the surface normal
    /// lines through the dropped curves.
    pub max_approx_dev: f64,
    /// `rUVCurves`: the UV curves (usually one; two for a curve along a seam).
    pub uv_curves: Vec<BSplineCurve>,
}

/// How many drops [`knot_line_crossing`] / [`seam_crossing`] makes at most: the false
/// position step with the Illinois rule at least halves the bracket every second step, so
/// this is past what a bracket of doubles holds.
pub const MAX_CROSSING_DROPS: usize = 128;

/// Not upstream: the share of the drop's UV tolerances within which the drop point of a
/// curve knot counts as beside a `C0` knot line of the surface ([`knot_beside_line`]): half,
/// as far as the walk lets a span end sit off the line it folds onto.
pub const KNOT_FOLD_SHARE: f64 = 0.5;

/// Most seam crossings [`Surface::drop_curve_base`] follows inside one curve cache span.
pub const MAX_SEAM_CROSSINGS: usize = 128;

/// Which closed-surface seam axis(es) a solved span endpoint actually crossed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrossedSeam {
    pub u: bool,
    pub v: bool,
}

impl CrossedSeam {
    pub const fn from_axis(axis: SurfParamType) -> Self {
        Self {
            u: matches!(axis, SurfParamType::U),
            v: matches!(axis, SurfParamType::V),
        }
    }
}

/// The outcome upstream stores for a failed `GetNextPoint` (see the module notes).
pub fn status_of(e: &SolidError) -> PointOutcome {
    if let Some(code) = e.upstream_status() {
        return PointOutcome::from_status(code);
    }
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => {
            PointOutcome::InvalidInput
        }
        SolidError::NotConverged { .. } => PointOutcome::NotConverging,
        _ => PointOutcome::Failed,
    }
}

/// An `SmBoolean` member read as a truth value (`UNSURE` is true).
pub const fn truthy(b: Option<bool>) -> bool {
    !matches!(b, Some(false))
}

/// An `SmBoolean` argument of `SmDropCurveFail::Set`.
pub fn sm_bool(b: bool) -> i32 {
    i32::from(b)
}

/// A solution index past the drop's solutions: its loops run over the solutions found, after
/// the check that there is one (`SM_ERR`).
fn no_such_solution() -> SolidError {
    SolidError::intersect(
        OP,
        IntersectFailure::Defect {
            why: "the drop read a solution past those it found, though its loops run over \
                  the solutions found",
        },
    )
}

/// The start UV of solution `i` (`sSolutions[i].m_vStart[0..2]`).
pub fn start_uv<O: SolutionObject>(sols: &SolutionArray<O>, i: usize) -> Result<Point2> {
    sols.get(i)
        .map(|s| Point2::new(s.start.parameters[0], s.start.parameters[1]))
        .ok_or_else(no_such_solution)
}

/// Sets parameter `p` of solution `i`'s start.
pub fn set_start_param<O: SolutionObject>(
    sols: &mut SolutionArray<O>,
    i: usize,
    p: usize,
    value: f64,
) -> Result<()> {
    let s = sols.get_mut(i).ok_or_else(no_such_solution)?;
    let slot = s.start.parameters.get_mut(p).ok_or_else(|| {
        SolidError::intersect(
            OP,
            IntersectFailure::Defect {
                why: "a drop solution has no u or v start parameter, though a surface \
                      solution's start holds both",
            },
        )
    })?;
    *slot = value;
    Ok(())
}

/// `sSolutions.Add(sSolutions[i])`: the index of the copy.
pub fn add_copy<O: SolutionObject>(sols: &mut SolutionArray<O>, i: usize) -> Result<usize> {
    let s = sols.get_at(i)?;
    sols.add(&s);
    Ok(sols.len() - 1)
}

/// The locals the `SM_SET*_DROP_CURVE_FAIL` macros record.
pub struct FailState<'a, O> {
    pub uv_domain: Extent2d,
    pub interval: Extent1d,
    pub approx_tol_3d: f64,
    pub keep_all: i32,
    pub degen_curve: i32,
    pub degen_surf_u: i32,
    pub degen_surf_v: i32,
    pub contained: i32,
    pub closed_u: i32,
    pub closed_v: i32,
    pub closure: SurfParamType,
    pub pole_points: Option<&'a [Point3]>,
    pub pole_normals: Option<&'a [Vec3]>,
    pub singularities: u64,
    pub approx_singularities: u64,
    pub surface: Option<O>,
    pub curve: Option<O>,
}

/// The output values the macros record at the time of the call.
pub struct FailOut<'a, O> {
    pub rd_max_drop: f64,
    pub rd_max_dev: f64,
    pub max_drop: f64,
    pub solutions: Option<&'a SolutionArray<O>>,
    pub ctrl_poly: Option<&'a [Point3]>,
    pub knots: Option<&'a [f64]>,
    pub uv_curves: Option<&'a [BSplineCurve]>,
}

impl<O: SolutionObject> FailState<'_, O> {
    /// A discontinuity can flush the polygon before the final trace
    /// step. A failed domain proof must stop either flush with the same
    /// pending geometry. Keep the upstream handling of other statuses.
    pub fn trace_status(
        &self,
        result: Result<()>,
        record: &mut Option<DropFailRecord<'_, O>>,
        out: &FailOut<'_, O>,
        propagate: bool,
    ) -> Result<()> {
        let Err(error) = result else {
            return Ok(());
        };
        let boundary = super::boundary_moves::refused_move(&error);
        if boundary
            || matches!(
                error.intersect_failure(),
                Some(IntersectFailure::UvPolygonNotInDomain)
            )
        {
            // An inconclusive proof need not mean that the curve left
            // the domain. Retain the step's status in the record and the typed cause in the error.
            let path = path_of(record.as_ref());
            let status = error.sm_status().unwrap_or(crate::error::SM_ERR);
            self.set(record, 3, DropOutcome::from_status(status), path, out);
            if boundary && !propagate {
                return Err(
                    Failure::new(OP_REFUSED, IntersectFailure::BoundaryFixRefused)
                        .caused_by(error)
                        .into_error(),
                );
            }
            return Err(error);
        }
        if propagate {
            Err(error)
        } else {
            ignore_status(Err::<(), _>(error))
        }
    }

    /// `SM_SET<level>_DROP_CURVE_FAIL(status, path)`: level 1 records the inputs and the
    /// degeneracy checks, level 2 adds the surface closure and poles, levels 3 and 4 add
    /// the solutions and UV curves (level 3 also the growing polygon and knots).
    pub fn set(
        &self,
        record: &mut Option<DropFailRecord<'_, O>>,
        level: u8,
        outcome: DropOutcome,
        path: CreateUvTrimCurvePathType,
        out: &FailOut<'_, O>,
    ) {
        let Some(r) = record.as_mut() else {
            return;
        };
        let mut args = DropCurveFailArgs {
            outcome,
            from_call: 1,
            create_path_type: path,
            has_context: true,
            uv_domain: self.uv_domain,
            surface: self.surface,
            curve: self.curve,
            interval: self.interval,
            approx_tol_3d: self.approx_tol_3d,
            max_drop_to_surf_arg: out.rd_max_drop,
            max_approx_dev: out.rd_max_dev,
            uv_curves_arg: None,
            keep_all_drop_curves: self.keep_all,
            degen_curve: self.degen_curve,
            degen_surf_u: self.degen_surf_u,
            degen_surf_v: self.degen_surf_v,
            drop_domain_is_contained: self.contained,
            max_drop_to_surf: out.max_drop,
            ..DropCurveFailArgs::default()
        };
        if level >= 2 {
            args.closed_u = self.closed_u;
            args.closed_v = self.closed_v;
            args.srf_closure = self.closure;
            args.srf_pole_points = self.pole_points;
            args.srf_pole_normals = self.pole_normals;
            args.singularities = self.singularities;
            args.approx_singularities = self.approx_singularities;
        }
        if level >= 3 {
            args.solutions = out.solutions;
            args.uv_curves = out.uv_curves;
        }
        if level == 3 {
            args.ctrl_poly = out.ctrl_poly;
            args.knots = out.knots;
        }
        r.fail.set(&args);
    }
}

/// The current path type of the record (`pDropCurveFail->m_eCreatePathType`).
pub fn path_of<O>(record: Option<&DropFailRecord<'_, O>>) -> CreateUvTrimCurvePathType {
    record.map_or(CreateUvTrimCurvePathType::Unknown, |r| {
        r.fail.create_path_type
    })
}

/// Sets the record's path type when it is still unknown.
pub fn default_path<O>(record: &mut Option<DropFailRecord<'_, O>>, path: CreateUvTrimCurvePathType) {
    if let Some(r) = record.as_mut() {
        if r.fail.create_path_type == CreateUvTrimCurvePathType::Unknown {
            r.fail.create_path_type = path;
        }
    }
}

#[derive(Clone, Copy, Default)]
pub struct TraceOptions {
    /// Interior drops continue from the opposite side of a closed seam.
    pub split_at_seams: bool,
    /// Only intersection trims have one shared spatial error limit.
    pub combined_error: bool,
}

// The normal and transverse maxima may occur at different points.
// Their norm covers both even when the intervals already agree.
pub fn projection_gap(normal: f64, lateral: f64) -> Option<f64> {
    if !normal.is_finite() || !lateral.is_finite() {
        return None;
    }
    if normal == 0. || lateral == 0. {
        return Some(normal.abs().max(lateral.abs()));
    }
    crate::nurbs::crv_deviation::norm_up(normal, lateral, 0.)
}
