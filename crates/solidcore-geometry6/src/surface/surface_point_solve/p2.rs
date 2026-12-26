// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p2::*;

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
use super::p1::MAX_NET_STARTS;

/// A copy of `surface` with out-of-bounds evaluation enabled, when it is an
/// `SmBSplineSurface` (B-spline, plane, surface of revolution) without it; `None`
/// when nothing changes (`SmTemporaryChangeValue` on `GetOutOfBoundsEnabled()`).
pub fn with_out_of_bounds_enabled(surface: &Surface) -> Result<Option<Surface>> {
    let enabled = match surface.kind() {
        SurfaceKind::BSpline(b) => b.is_out_of_bounds_enabled(),
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net();
            b.is_out_of_bounds_enabled()
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net();
            b.is_out_of_bounds_enabled()
        }
        SurfaceKind::Plane(p) => p.base().is_out_of_bounds_enabled(),
        SurfaceKind::Cone(s) => s.rev().base().is_out_of_bounds_enabled(),
        SurfaceKind::Sphere(s) => s.base().base().is_out_of_bounds_enabled(),
        SurfaceKind::Torus(s) => s.base().base().is_out_of_bounds_enabled(),
        SurfaceKind::SurfOfRevolution(s) => s.base().is_out_of_bounds_enabled(),
        SurfaceKind::SurfOfExtrusion(s) => s.base().is_out_of_bounds_enabled(),
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => {
            return Ok(None);
        }
    };
    if enabled {
        return Ok(None);
    }
    let mut copy = surface.clone_for_evaluation()?;
    match copy.kind_mut() {
        SurfaceKind::BSpline(b) => *b.out_of_bounds_enabled_mut() = true,
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net_mut();
            *b.out_of_bounds_enabled_mut() = true;
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net_mut();
            *b.out_of_bounds_enabled_mut() = true;
        }
        SurfaceKind::Plane(p) => *p.out_of_bounds_enabled_mut() = true,
        SurfaceKind::Cone(s) => *s.rev.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::Sphere(s) => *s.base.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::Torus(s) => *s.base.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::SurfOfRevolution(s) => *s.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::SurfOfExtrusion(s) => *s.base_mut().out_of_bounds_enabled_mut() = true,
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => {}
    }
    Ok(Some(copy))
}

/// Runs `f` with out-of-bounds evaluation enabled on `surface` itself when it is an
/// `SmBSplineSurface` (B-spline, plane, surface of revolution) without it, and restores
/// the flag after (`SmTemporaryChangeValue` on `GetOutOfBoundsEnabled()`, in place as
/// upstream). The nesting check of [`with_out_of_bounds_enabled`]'s copy still runs, so
/// errors stay the same.
///
/// # Errors
///
/// Those of [`Surface::check_evaluation_copy_depth`] and of `f`.
pub fn with_out_of_bounds_enabled_in_place<R>(
    surface: &Surface,
    f: impl FnOnce() -> Result<R>,
) -> Result<R> {
    let Some(base) = out_of_bounds_base(surface) else {
        return f();
    };
    if base.is_out_of_bounds_enabled() {
        return f();
    }
    surface.check_evaluation_copy_depth(0)?;
    base.set_out_of_bounds_enabled_in_place(true);
    let result = f();
    base.set_out_of_bounds_enabled_in_place(false);
    // a NURB a cone, sphere, torus or surface of revolution made inside `f` is kept as
    // a made kind copied while the flag was set (`Surface::kind_with_nurb`); upstream
    // restores the flag on that one object, so restore it on the made kind too
    if let Some(made) = out_of_bounds_base(surface) {
        made.set_out_of_bounds_enabled_in_place(false);
    }
    result
}

/// The `SmBSplineSurface` part whose `m_bOutOfBoundsEnabled` an evaluation of `surface`
/// reads, `None` for the kinds not derived from it.
fn out_of_bounds_base(surface: &Surface) -> Option<&BSplineSurface> {
    match surface.kind() {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net();
            Some(b)
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net();
            Some(b)
        }
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::Cone(s) => Some(s.rev().base()),
        SurfaceKind::Sphere(s) => Some(s.base().base()),
        SurfaceKind::Torus(s) => Some(s.base().base()),
        SurfaceKind::SurfOfRevolution(s) => Some(s.base()),
        SurfaceKind::SurfOfExtrusion(s) => Some(s.base()),
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => None,
    }
}
