// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p9` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;
use super::p2::merge_double_arrays;
use crate::curve::curve::p3::PointSolveOptions;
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
use crate::math::EFF_ZERO_SQRT;
use crate::math::{max2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface_cache::BezierPatch;

pub const OP: &str = "surface::surface::p9::find_tessellation_splits";
pub const MAX_SPLITS: usize = 1_000_000;

pub fn check_count(n: usize) -> Result<()> {
    if n > MAX_SPLITS {
        return Err(SolidError::invalid_input(
            OP,
            "tessellation split limit exceeded",
        ));
    }
    Ok(())
}

// ---- curve/surface leaf solver -----------------------------------------------------

pub struct CsiIntersection {
    pub uv: Point2,
    pub parameter: f64,
    pub deviation: f64,
}
