// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p11` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p11::*;

use crate::curve::composite_curve::CompositeCurve;
use crate::curve::crv_on_surf::{CrvOnSurf, CONTINUITY_ANGLE};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd, TerminationReason};
use crate::geom::pseudo_box::{Projection, PseudoBox};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::tree::{NodeData, NodeId, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use crate::surface::surface_cache::p1::{BezierPatch, SurfaceCache};

use super::p1::is_node_valid;
use super::p1::surface_to_evaluate;
use super::p2::original_surface;
use super::p2::set_up_breaks;
use super::p5::DropPointOptions;
use super::p6::ScLocalSolveNodes;
use super::{Surface, SurfaceKind};

/// The patch of a surface tree node and the surfaces it refers to: the cache's
/// surface for `sm_GetOriginalSurface` / `sm_GetSurfaceToEvaluate` and the patch's
/// `mBA_pSurface`.
pub struct PatchView<'c, O> {
    pub patch: BezierPatch<O>,
    pub eval: &'c Surface,
    pub patch_surface: &'c Surface,
}

/// Resolves the patch of surface node `id` in `cache` (upstream casts `m_pData` and
/// reads `mBA_pSurface`; the tree's original surface must be the cache's).
pub fn patch_view<'c, O: SolutionObject>(
    op: &'static str,
    tree: &Tree<O>,
    cache: &'c SurfaceCache<O>,
    id: NodeId,
) -> Result<PatchView<'c, O>> {
    let node = tree.node(id)?;
    let patch = cache.patch(id)?.clone();
    if Some(surface_to_evaluate(tree, node)?) != cache.surface_handle() {
        return Err(SolidError::invalid_input(
            op,
            "surface cache does not own the tree's surface",
        ));
    }
    let handle = match node.data {
        NodeData::Surface(aux) => aux.surface,
        _ => None,
    };
    let patch_surface = cache.node_surface(handle)?;
    Ok(PatchView {
        patch,
        eval: cache.surface(),
        patch_surface,
    })
}

// ---- IntersectSurfaceBoundaries --------------------------------------------------------------

/// The boundary curves of the other surface lying on this one, found by
/// [`Surface::intersect_surface_boundaries`] (upstream's output arrays; the UV
/// curves are always `NULL` and the types always `SM_TC_TANGENT`, so they are not
/// returned).
#[derive(Debug, Clone, Default)]
pub struct BoundaryIntersections {
    /// `pOpt3DCurves`: the trimmed copies of the other surface's boundary curves.
    pub curves_3d: Vec<Curve>,
    /// `pOptDeviations`: the drop distance of each curve's middle point.
    pub deviations: Vec<f64>,
}

/// The lifted curve of [`Surface::lift_curve`].
#[derive(Debug, Clone)]
pub struct LiftedCurve {
    /// `rp3dCurve`: the 3D curve `surface(uv_curve(interval))`, an `SmBSplineCurve`:
    /// a B-spline, or the analytic iso curve (line or conic) `sm_ExtractIsoCurve` made.
    pub curve: Curve,
    /// `rdMaxApproxDev`: the largest distance from the curve to the surface.
    pub max_approx_dev: f64,
}
