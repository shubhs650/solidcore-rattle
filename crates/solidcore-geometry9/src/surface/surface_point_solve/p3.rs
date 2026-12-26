// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p3::*;
pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p3::*;
use crate::methods::*;

use super::p1::ErrorNormType;
use super::p2::with_out_of_bounds_enabled_in_place;
use super::{SurfPtGlobalSolver, SurfPtSolveStepper};
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::local_property_analysis;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::error::{native_failure, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::TerminationReason;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p1::zone_tol_3d;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part21: Sized {
    fn global_point_solve_1<O: SolutionObject>(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        op: SolverOperation,
        point: Point3,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        surface_object: Option<O>,
    ) -> Result<SolutionArray<O>>;
}

impl SurfaceInGeometry9Part21 for Surface {
    /// The new global surface-point solve (`GlobalPointSolve_1`).
    ///
    /// Not upstream (#20438): when the solver drops its one candidate, a minimum
    /// farther than `target_distance` by more than the tolerance
    /// ([`SurfPtGlobalSolver::dropped_beyond_target`]), that candidate need not be the
    /// nearest point (#20483), so the tree solve answers instead
    /// ([`Surface::global_point_solve_0`], with the cache's point testing off as the
    /// new solver has none; on a curve-bounded surface's basis, which its evaluations
    /// pass to; on an ownerless copy with a cache of its own, so a face's surface needs
    /// no trimmed cache): it bounds every candidate by the target, so it finds a nearer
    /// point within the target and is empty only when there is none. Its solutions are
    /// shaped by `requested` as the tree solve shapes them. A tree solve that fails as
    /// upstream can (a STEP surface has no decomposition tree; a failed evaluation)
    /// keeps the drop.
    ///
    /// # Errors
    ///
    /// Those of [`SurfPtGlobalSolver::new`] and [`SurfPtGlobalSolver::solve`], and the
    /// unported, cancelled and port-defect errors of [`Surface::global_point_solve_0`]
    /// when the tree solve answers.
    fn global_point_solve_1<O: SolutionObject>(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        op: SolverOperation,
        point: Point3,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        surface_object: Option<O>,
    ) -> Result<SolutionArray<O>> {
        Ok(self
            .global_point_solve_1_answer(
                k,
                domain,
                op,
                point,
                distance_tolerance,
                target_distance,
                requested,
                surface_object,
            )?
            .0)
    }
}
