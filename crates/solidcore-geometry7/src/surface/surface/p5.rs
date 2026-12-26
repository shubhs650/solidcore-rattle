// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p5::*;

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

use super::p1::SurfaceSolveContext;
use super::p2::B_SPLINE_SURFACE_TYPE;
use super::p4::NoObject;
use super::p7::DropVerdict;
use super::{Surface, SurfaceKind};

/// The face solve context of
/// [`Surface::cover_other_coincident_surface_deferring_trims_with_context`]: one context
/// lending the faces of both surfaces, and each surface's handle in it.
pub struct CoverSolveContext<'c, O: Copy + PartialEq> {
    /// The solve context (`smsurf_GetSurfaceCache` of either surface sees its face).
    pub context: &'c mut dyn SurfaceSolveContext<O>,
    /// The handles of this surface and of the other one in `context`.
    pub handles: [Option<O>; 2],
}

impl<O: Copy + PartialEq> core::fmt::Debug for CoverSolveContext<'_, O> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("CoverSolveContext").finish_non_exhaustive()
    }
}

/// The context and the handle of surface `index` (`0` this, `1` the other) in it, for
/// one `CoverCoincidentSurface` call.
pub fn cover_context<'a, O: Copy + PartialEq>(
    context: &'a mut Option<CoverSolveContext<'_, O>>,
    index: usize,
) -> Option<(&'a mut dyn SurfaceSolveContext<O>, Option<O>)> {
    context.as_mut().map(|c| {
        let handle = c.handles.get(index).copied().flatten();
        (&mut *c.context as &mut dyn SurfaceSolveContext<O>, handle)
    })
}
