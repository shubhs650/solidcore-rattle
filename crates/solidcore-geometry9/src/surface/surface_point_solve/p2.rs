// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p2::*;
pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::p2::*;
pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p2::*;
use crate::methods::*;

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
use crate::surface::surface::p2::SurfaceEval;
use crate::surface::surface::p7::chained;
use crate::surface::surface::{Surface, SurfaceKind};

use super::p1::{
    control_point, ErrorNormType, SurfPtGlobalSolver, SurfPtSolveStepper, MAX_NET_STARTS,
};

/// Methods of [`SurfPtGlobalSolver`] that need more than its own crate has.
pub trait SurfPtGlobalSolverInGeometry9: Sized {
    fn solve<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        surface_obj: Option<O>,
    ) -> Result<SolutionArray<O>>;
}

impl SurfPtGlobalSolverInGeometry9 for SurfPtGlobalSolver<'_> {
    /// The main global solve (`Solve`): a rough guess, refined and handed to the
    /// local solver over each crease sub-domain (the whole domain: crease splitting is
    /// off upstream); a result that is the wrong kind of extremum (or not on the
    /// surface for intersect, or pushing a boundary for normalise) is retried from a
    /// grid-refined guess; the best solution is returned with its across-seam
    /// partners, unless a target distance bounds it out (a minimum farther than the
    /// target, or a maximum nearer, by more than the tolerance: #20438). Every request
    /// is answered with that one candidate (`eSolutionRequested` is `NotUsed`
    /// upstream). Out-of-bounds evaluation is enabled for the solve. `surface_obj` is
    /// the caller's handle for the surface.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a rough guess; [`SolidError::Unported`]:
    /// `SmSurface::LocalPointSolve` (`surface.surface_p5`); those of the guesses and
    /// the tests.
    fn solve<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        surface_obj: Option<O>,
    ) -> Result<SolutionArray<O>> {
        // We have to enable out-of-bounds evaluations.  Otherwise, the evaluators
        // will silently clamp, leading to wrong answers.
        Ok(self.solve_with_omitted(k, surface_obj)?.0)
    }
}
