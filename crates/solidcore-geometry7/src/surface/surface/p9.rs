// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p9::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p9::*;

use std::borrow::Cow;
use super::p2::{merge_double_arrays, Surface, SurfaceKind};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{Solution, SolutionObject, SolutionType, SortKey};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_SQRT;
use crate::math::{max2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface_cache::{BezierPatch, SolveModes};
/// The tolerance of the edge owning `curve` (`pCurveOwner->GetTolerance()` in
/// `sm_ClassifyCurveSurfaceXSectPoint`), through a face-aware caller's `queries` and
/// the curve's `handle`, or else the edge's tolerance recorded on the curve
/// (`topology::edge::evaluation_curve`'s copy carries it); `None` for a curve no edge
/// owns, or when neither resolves it.
///
/// # Errors
///
/// Those of the caller's edge resolution.
pub fn curve_edge_tolerance<O>(
    curve: &Curve,
    handle: Option<O>,
    queries: Option<&dyn crate::surface::surface_cache::face_context::FaceQueries<O>>,
) -> Result<Option<f64>> {
    if curve
        .owner()
        .is_none_or(|o| o.type_code != crate::geom::assert_array::labels::EDGE_TYPE)
    {
        return Ok(None);
    }
    match (queries, handle) {
        (Some(queries), Some(handle)) => queries.curve_edge_tolerance(handle).transpose(),
        _ => Ok(curve.owner_zone_tol_3d()),
    }
}
