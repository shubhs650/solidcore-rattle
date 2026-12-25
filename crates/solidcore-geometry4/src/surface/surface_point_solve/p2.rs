// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_closest_point, vec_lin_comb_two_vectors};
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::TerminationReason;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType, SortKey};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3};
use crate::math::{min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::surface::surface::p7::chained;

use super::p1::control_point;
use super::p1::ErrorNormType;
use super::p1::MAX_NET_STARTS;

pub const OP_ROUGH: &str = "surface::surface_point_solve::p2::SurfPtGlobalSolver::find_rough_guess";
pub const OP_POLY: &str = "surface::surface_point_solve::p2::SurfPtGlobalSolver::find_polygon_guess";
pub const OP_SOLVE: &str = "surface::surface_point_solve::p2::SurfPtGlobalSolver::solve";
pub const OP_ADJUST: &str = "surface::surface_point_solve::p2::SurfPtSolveStepper::adjust_step";
pub const OP_LINE_B: &str =
    "surface::surface_point_solve::p2::SurfPtSolveStepper::line_search_bracketted";

/// The result of [`SurfPtGlobalSolver::find_rough_guess`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoughGuess {
    /// The UV guess (`rUVGuess`).
    pub uv: Point2,
    /// The best control point's u index (`rlBestIdxU`; `0` without a control net).
    pub best_idx_u: usize,
    /// The best control point's v index (`rlBestIdxV`).
    pub best_idx_v: usize,
}

/// The result of [`SurfPtGlobalSolver::find_polygon_guess`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PolygonGuess {
    /// The UV guess (`rUVGuess`; undefined when the control net could not be read
    /// and the guess is not suspicious, as upstream).
    pub uv: Point2,
    /// The best control point's u index (`rlBestIdxU`).
    pub best_idx_u: usize,
    /// The best control point's v index (`rlBestIdxV`).
    pub best_idx_v: usize,
    /// The control net may be far from the surface (`rbSuspicious`).
    pub suspicious: bool,
}

/// `sOtherSol.m_apObjects[0] = m_pSrf`.
pub fn set_first_object<O: SolutionObject>(sol: &mut Solution<O>, surface_obj: Option<O>) {
    if let Some(slot) = sol.objects.first_mut() {
        *slot = surface_obj;
    }
}
