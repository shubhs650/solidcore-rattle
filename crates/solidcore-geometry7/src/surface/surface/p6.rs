// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry5::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p6::*;
use crate::methods::*;

use std::sync::{Arc, Mutex, OnceLock};

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::solution_array::{
    Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use super::p2::{DerivSurfDefinition, TangencyType};
use super::p4::NoObject;
use super::p5::DropPointOptions;
use super::{Surface, SurfaceKind};
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo};

/// The key of a memoised closure test of `surface`, or `None` when it must not be
/// memoised: the memo is off ([`Kernel::memoize_curve_caches`]), or the surface is not a
/// pure value. Only B-spline, cone and torus surfaces run
/// [`base_is_closed`](super::p7::base_is_closed) on their own value alone (a plane and a
/// sphere answer in closed form; the other kinds hold curves, other surfaces or volumes).
pub fn closed_memo_key(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    param: SurfParamType,
    opt_tol: Option<f64>,
    want_continuity: bool,
) -> Option<ClosedMemoKey> {
    if !matches!(
        surface.kind(),
        SurfaceKind::BSpline(_) | SurfaceKind::Cone(_) | SurfaceKind::Torus(_)
    ) {
        return None;
    }
    let (lo, hi) = (uv_domain.min(), uv_domain.max());
    Some(ClosedMemoKey {
        kernel: CurveMemoKey::of_kernel(k)?,
        domain: [
            lo.x.to_bits(),
            lo.y.to_bits(),
            hi.x.to_bits(),
            hi.y.to_bits(),
        ],
        param,
        tol: opt_tol.map(f64::to_bits),
        want_continuity,
    })
}

/// The key of a memoised [`Surface::continuities`], or `None` when it must not be
/// memoised: the memo is off ([`Kernel::memoize_curve_caches`]), or the surface is not a
/// pure value. B-spline, plane, cone, sphere and torus surfaces are computed on their own
/// value only (the kinds the singularities memo takes too); the other kinds hold curves,
/// other surfaces or volumes with state of their own, and are computed each time.
pub fn continuity_memo_key(k: &Kernel, surface: &Surface) -> Option<CurveMemoKey> {
    let pure_kind = matches!(
        surface.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
    );
    if pure_kind {
        CurveMemoKey::of_kernel(k)
    } else {
        None
    }
}
