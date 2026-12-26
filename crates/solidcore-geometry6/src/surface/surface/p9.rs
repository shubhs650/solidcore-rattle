// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p9::*;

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

/// The `SmBSplineCurve` part of an iso curve as upstream types it: the B-spline
/// itself, a circle's B-spline or a line's NURB.
pub fn iso_base(curve: &Curve) -> Result<BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(c) => Ok(c.copy()),
        CurveKind::Ellipse(c) => Ok(c.base().copy()),
        CurveKind::Line(c) => Ok(c.base_with_nurb()?.into_owned()),
        _ => Err(SolidError::invalid_input(OP, "unexpected iso curve kind")),
    }
}
