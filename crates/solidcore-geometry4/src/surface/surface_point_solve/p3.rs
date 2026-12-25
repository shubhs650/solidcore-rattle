// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p3` has in this crate, besides all that the crates below have under this name.


use super::p1::ErrorNormType;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::{native_failure, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::TerminationReason;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::surface::p4::NoObject;

/// The steps of [`leave_saddle_along`]'s golden-section search: each keeps
/// the golden ratio's 0.618 of the bracket, and 0.618^80 < 2e-17, so the bracket ends below
/// the rounding of a parameter as large as the line's length.
pub const GOLDEN_STEPS: usize = 80;

/// A surface's partials at a point and its gap `S - P` to the point the distance is taken
/// from: what [`leave_saddle_along`] reads the distance's Hessian from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SaddlePartials {
    /// `S - P`.
    pub gap: Vec3,
    /// `Su`.
    pub su: Vec3,
    /// `Sv`.
    pub sv: Vec3,
    /// `Suu`.
    pub suu: Vec3,
    /// `Suv`.
    pub suv: Vec3,
    /// `Svv`.
    pub svv: Vec3,
}

/// Whether the iteration's step failed, and its termination reason (`FindNextStep`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NextStep {
    /// The step failed: [`TerminationReason::UnableToConverge`] (upstream's
    /// `SM_ERR_NOT_CONVERGING`) or [`TerminationReason::OutOfBounds`] (its
    /// `SM_ERR_OUTSIDE_OF_DOMAIN`). [`TerminationReason::OutOfBounds`] is also the reason of
    /// a step that did not fail, so the reason alone does not say which.
    pub failed: bool,
    /// The reason, including when the step failed.
    pub reason: TerminationReason,
}

impl NextStep {
    pub const fn success(reason: TerminationReason) -> Self {
        Self {
            failed: false,
            reason,
        }
    }

    pub const fn failure(reason: TerminationReason) -> Self {
        Self {
            failed: true,
            reason,
        }
    }
}

/// A local point solve, including the best iterate when convergence was not attained.
#[derive(Debug, Clone)]
pub struct LocalPointSolve<O: Copy> {
    /// Upstream's `rbFoundSolution`, independent of the termination reason.
    pub found: bool,
    /// The best solution, with the caller's surface handle.
    pub solution: Solution<O>,
    /// Upstream's `cbi_Reason`.
    pub reason: TerminationReason,
    /// Upstream's `cbi_IterCount` (zero for the starting-guess shortcut).
    pub iterations: i32,
}

/// Ignore ordinary upstream statuses while always propagating missing dependencies.
pub fn boundary_or_false(value: Result<bool>) -> Result<bool> {
    match value {
        Ok(v) => Ok(v),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
    }
}

/// Not upstream (#23057): why a global point solve answered with no solution, for a
/// caller that must tell "no surface point within the target" from a solve that found
/// nothing without proving it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EmptyAnswer {
    /// Any answer that is not proved empty: solutions, no candidate, or a tree solve
    /// that failed as upstream can (the global solver's drop stands unproved).
    Unproved,
    /// The global solver's minimum lay beyond the target distance by more than the
    /// tolerance, and the tree solve answered with none, every leaf of its tree
    /// excluded by its box's distance (none reached the leaf solve, whose one guess may
    /// find nothing): no point of the surface lies within the target.
    NoPointWithinTarget,
}

/// A surface-point solve whose target omissions carry their distance certificate.
///
/// A missing certificate does not authorize discarding a candidate: the bound-aware
/// entry retains it in `solutions`. It is still a surface point, not a proof of a hit
/// or of the nearest point; callers must check its geometric distance.
#[derive(Debug, Clone)]
pub struct BoundedPointSolve<O: Copy> {
    /// The solutions, including an unproved target omission retained conservatively.
    pub solutions: SolutionArray<O>,
    /// A certified lower bound over the whole solve domain, when the target omitted
    /// every candidate. Every point in that domain is at least this far away.
    pub dropped_lower_bound: Option<f64>,
}
