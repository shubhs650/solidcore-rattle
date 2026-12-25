// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p5` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::nurbs::BSplineFailure;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd, TerminationReason};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    OwnDomains, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::geom::vector2d::Vec2;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use super::p2::B_SPLINE_SURFACE_TYPE;
use super::p4::NoObject;
use super::p7::DropVerdict;

pub const OP_SING: &str = "surface::surface::p5::Surface::is_singularity";
pub const OP_ISO: &str = "surface::surface::p5::Surface::create_iso_parametric_curve";
pub const OP_LPS0: &str = "surface::surface::p5::Surface::local_point_solve_0";
pub const OP_DROP: &str = "surface::surface::p5::Surface::drop_point";
pub const OP_SP_LOCAL: &str = "surface::surface::p5::sp_local_solve";
pub const OP_FILTER: &str = "surface::surface::p5::filter_solution";

/// `SM_SS_NONE` (`SmTypes.h`): no singular sides.
pub const SS_NONE: u64 = 0;
/// `SM_SS_UMIN`.
pub const SS_UMIN: u64 = 1;
/// `SM_SS_VMIN`.
pub const SS_VMIN: u64 = 2;
/// `SM_SS_UMAX`.
pub const SS_UMAX: u64 = 4;
/// `SM_SS_VMAX`.
pub const SS_VMAX: u64 = 8;
/// `SM_SS_UNKNOWN`: singularities not yet tested.
pub const SS_UNKNOWN: u64 = 16;

/// Not upstream (#32208): whether `point` lies within `tol_3d` of the pole of one of the
/// singular sides `sides` (the `SS_*` bits), whose points `poles` are `[UMinPole, VMinPole,
/// UMaxPole, VMaxPole]` as [`Surface::is_singularity_with_poles`] reads them.
///
/// [`Surface::is_singularity_with_poles`] also reads a point as singular by its derivatives
/// alone: where one parametric speed, scaled by its domain length, is below `ZONE_TOL_3D`
/// times the other and falls toward a pole. That band does not shrink with any tolerance.
/// On a cone 20 high with a base radius of 15 it holds every circle up to about 4.4e-5 in
/// radius, so a point 2.5e-5 from the apex, two and a half zone tolerances off it, is
/// singular there; the band grows with the surface's size. A caller that asks whether a point is at the pole, where its parameter
/// along the pole is undetermined, asks this too: the pole is one point only within the
/// tolerance.
#[must_use]
pub fn within_a_pole(point: Point3, sides: u64, poles: &[Point3; 4], tol_3d: f64) -> bool {
    [SS_UMIN, SS_VMIN, SS_UMAX, SS_VMAX]
        .into_iter()
        .zip(poles)
        .any(|(side, &pole)| (sides & side) != 0 && point.closer_than(tol_3d, pole))
}

/// `SM_XSECT_TOL_3D` (`2 * SM_ZONE_TOL_3D`).
pub const XSECT_TOL_3D: f64 = 2.0 * ZONE_TOL_3D;

/// The value `SmContinuityType` takes in upstream's ordered comparisons.
pub const fn ct(c: ContinuityType) -> i32 {
    c as i32
}

/// The `SmSurface::Evaluate` flags of a full-matrix (upper half) evaluation.
pub const fn upper_flags(u_side: Side, v_side: Side, non_zero_tangents: bool) -> EvaluateFlags {
    EvaluateFlags {
        u_side,
        v_side,
        only_upper_half: true,
        non_zero_tangents,
    }
}

/// An entry of an evaluation result.
pub fn at(m: &[Vec<Vec3>], i: usize, j: usize, op: &'static str) -> Result<Vec3> {
    m.get(i)
        .and_then(|r| r.get(j))
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "evaluation result too short"))
}

// ---- IsSingularity ----------------------------------------------------------------------------

/// The result of [`Surface::is_singularity`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Singularity {
    /// The `SmBoolean` return value. Upstream returns the status of a failing evaluation
    /// as is, so a failed evaluation reads `true` with `direction`
    /// [`SurfParamType::Neither`].
    pub singular: bool,
    /// `reSingularDirection`: [`SurfParamType::U`] (a degenerate `v` iso curve),
    /// [`SurfParamType::V`], [`SurfParamType::Both`] or [`SurfParamType::Neither`].
    pub direction: SurfParamType,
}

// ---- LocalPointSolve --------------------------------------------------------------------------

/// The result of [`Surface::local_point_solve`].
#[derive(Debug, Clone, Copy)]
pub struct PointSolve<O> {
    /// `rbFoundAnswer`.
    pub found: bool,
    /// `rSolution`: type, value, `[u, v]` and `m_lNumVariables = 2`.
    pub solution: Solution<O>,
}

/// The result of [`Surface::local_point_solve_0`].
#[derive(Debug, Clone, Copy)]
pub struct PointSolve0<O> {
    /// `rbFoundAnswer`.
    pub found: bool,
    /// `rSolution` (`m_lNumVariables` is left at `0`).
    pub solution: Solution<O>,
    /// `eReason_0`.
    pub reason: TerminationReason,
    /// `iIterCount_0`.
    pub iterations: i32,
}

/// What the Newton solve of `SmFindPSNormalENFO` produced.
pub struct PsSolve {
    /// `bFoundSolution`.
    pub found: bool,
    /// `sSolutionVector`.
    pub solution: [f64; 2],
    /// `sLS.GetTerminationReason()`.
    pub reason: TerminationReason,
    /// `sLS.m_lCurrentIteration`.
    pub iterations: i32,
}

// ---- DropPoint --------------------------------------------------------------------------------

/// The optional arguments of [`Surface::drop_point`].
#[derive(Debug, Clone, Copy)]
pub struct DropPointOptions {
    /// `pOptGuessUV`: when given, only local solves are tried before the global one and
    /// the solution nearest it wins.
    pub guess_uv: Option<Point2>,
    /// `eOperationType` (default [`SolverOperation::Minimize`]).
    pub operation: SolverOperation,
    /// `pOptTgtSeamSide`: selects the solution on the seam side whose inward tangent best
    /// matches this vector.
    pub tgt_seam_side: Option<Vec3>,
    /// Whether the full solution array is wanted (`pOptSolutionArray != NULL`).
    pub want_solutions: bool,
}

impl Default for DropPointOptions {
    fn default() -> Self {
        Self {
            guess_uv: None,
            operation: SolverOperation::Minimize,
            tgt_seam_side: None,
            want_solutions: false,
        }
    }
}

/// The result of [`Surface::drop_point`].
#[derive(Debug, Clone)]
pub struct DropPoint<O> {
    /// `rbSuccess`.
    pub success: bool,
    /// `rResultUV`: the drop point (the guess, or undefined, when none was found).
    pub result_uv: Point2,
    /// `rdGap`: the drop distance (`SM_BIG_DOUBLE` when none was found).
    pub gap: f64,
    /// `rbIsMultivalued`.
    pub is_multivalued: bool,
    /// The solution array as upstream leaves it (`pOptSolutionArray`, or its local array):
    /// the solutions before a best one was picked.
    pub solutions: SolutionArray<O>,
}

// ---- CoverOtherCoincidentSurface --------------------------------------------------------------

/// The result of [`Surface::cover_other_coincident_surface_deferring_trims`].
#[derive(Debug, Clone, PartialEq)]
pub struct CoverOtherCoincident {
    /// `pCoveringSurf`: which surface covers the other: `Some(false)` this one,
    /// `Some(true)` the other, `None` when neither can.
    pub covering_is_other: Option<bool>,
    /// `rdMaxDist`: as the last `CoverCoincidentSurface` call left it (`SM_BIG_DOUBLE`
    /// when none ran or none reported).
    pub max_dist: f64,
    /// `pOptMergedDomain`: the union of both retained domains in the covering surface's
    /// final NURBS parameters; only meaningful with a covering surface, and only when a
    /// merged domain was asked for.
    pub merged_domain: Option<Extent2d>,
    /// The faces whose `SmFace::RemoveUVTrimCurves` the successful
    /// `CoverCoincidentSurface` calls ran upstream (a face-owned covering surface), in
    /// call order, for the caller holding the B-rep to run
    /// (`topology::face::p1::remove_uv_trim_curves`).
    pub remove_uv_trim_curves_of: Vec<ObjectRef>,
}

/// What one `SmSurface::CoverCoincidentSurface` call reports.
pub struct CoverCoincident {
    /// `bSuccess`.
    pub success: bool,
    /// `rdMaxDist`.
    pub max_dist: f64,
    /// `pOptSTEPDomain`: the covered domain projected onto the covering surface, in STEP
    /// coordinates, when asked for.
    pub step_domain: Option<Extent2d>,
}

/// The state `CoverOtherCoincidentSurface`'s `Cover` lambda updates.
pub struct CoverState {
    /// `sDomain0`: this surface's domain.
    pub domain0: Extent2d,
    /// `sDomain1`: the other surface's domain.
    pub domain1: Extent2d,
    /// `rdMaxDist`.
    pub max_dist: f64,
    /// `*pOptMergedDomain`.
    pub merged: Option<Extent2d>,
    /// The faces whose UV trim curves the caller deletes.
    pub trims: Vec<ObjectRef>,
    /// `bAcrossWrappedSeams` (the fork's tangency-labs/smlib@b518bbe).
    pub across_wrapped_seams: bool,
}
