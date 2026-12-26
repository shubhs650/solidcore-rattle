// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p2::*;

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
use crate::kernel::Kernel;
use crate::math::{min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::p7::chained;
use crate::surface::surface::{Surface, SurfaceKind};

use super::p1::control_point;
use super::p1::ErrorNormType;
use super::p1::SurfPtGlobalSolver;
use super::p1::MAX_NET_STARTS;

impl SurfPtGlobalSolver<'_> {

    /// `RefineGuessPolygonLeg` with its status: the guess, `None` on failure.
    pub fn leg_or_none(&self, idx_u: usize, idx_v: usize) -> Result<Option<Point2>> {
        match self.refine_guess_polygon_leg(idx_u, idx_v) {
            Ok(g) => Ok(Some(g)),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(None),
        }
    }
}
