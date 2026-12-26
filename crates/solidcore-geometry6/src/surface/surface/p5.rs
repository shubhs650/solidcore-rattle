// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p5::*;

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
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
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use super::p2::B_SPLINE_SURFACE_TYPE;
use super::p4::NoObject;
use super::p7::DropVerdict;
use super::{Surface, SurfaceKind};

// ---- CreateIsoParametricCurve -----------------------------------------------------------------

/// The result of [`Surface::create_iso_parametric_curve`].
#[derive(Debug, Clone)]
pub struct IsoParametricCurve {
    /// `rpNewIsoCurve`: the 3D iso curve (exact for planes and B-splines, else a
    /// piecewise Hermite approximation).
    pub curve: Curve,
    /// `pOptMaxGap3d`: the achieved maximum gap.
    pub max_gap_3d: f64,
    /// `pOptUVIsoCurve`: the 2D UV line, when asked for and built.
    pub uv_iso_curve: Option<Curve>,
}

pub fn curve_operand<O: SolutionObject>(
    base: &GlobalSolver<'_, O>,
    slot: usize,
    curve: Option<&Curve>,
) -> Option<(O, super::p1::OperandDomain)> {
    base.tree(slot)
        .ok()
        .and_then(|t| t.owner_object().ok().flatten())
        .zip(curve)
        .map(|(h, c)| (h, super::p1::OperandDomain::Curve(c.natural_interval())))
}

pub fn surface_operand<O: SolutionObject>(
    base: &GlobalSolver<'_, O>,
    slot: usize,
    cache: Option<&crate::surface::surface_cache::SurfaceCache<O>>,
    surface: Option<&Surface>,
) -> Option<(O, super::p1::OperandDomain)> {
    let handle = base
        .tree(slot)
        .ok()
        .and_then(|t| t.owner_object().ok().flatten())
        .or_else(|| cache.and_then(crate::surface::surface_cache::SurfaceCache::surface_handle));
    handle.zip(surface).map(|(h, s)| {
        (
            h,
            // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
            super::p1::OperandDomain::Surface(s.natural_uv_domain_if_built()),
        )
    })
}
