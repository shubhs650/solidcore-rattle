// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry5::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry6::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry8::surface::plane::p2::*;
pub(crate) use ::solidcore_geometry9::surface::plane::p2::*;
use crate::methods::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::p2::foot_angle;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{self, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::{line_coplanar_ellipse_intersect, CoplanarEllipse};
use crate::geom::global_solver::{GlobalSolve, GlobalSolver, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{
    ObjectKind, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol, within_contact_tol, ZONE_TOL_3D};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest};
use crate::nurbs::knots::Side;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::{evaluate_1st_derivatives, SurfaceIntersectContext};
use crate::surface::surface::p2::{
    base_global_surface_intersect_into, SurfaceIntersection, TsectCurveType,
};
use crate::surface::surface::p7::base_evaluate_normal;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p1::{is_grazing_intersection, Plane};

/// `SmPlane::GlobalSurfaceIntersect` of `this` (whose kind is `plane`) over `uv_domain`
/// with `other` over `other_uv_domain`: the plane/plane special case
/// ([`Plane::intersect_with_plane`]) when `other` is a plane, then the general
/// `SmSurface::GlobalSurfaceIntersect` when that is not complete (or for any other
/// surface kind).
///
/// The result is set in `out` (upstream's output arrays): on an error `out` keeps what
/// the failing special case appended before it; the general intersection resets it
/// first.
///
/// # Errors
///
/// Those of [`Plane::intersect_with_plane`], and its warning's error
/// ([`stop_on_warning`]); [`SolidError::Unported`] from the general intersector.
#[allow(clippy::too_many_arguments)]
pub(crate) fn global_surface_intersect_into<O: SolutionObject + Copy + PartialEq>(
    k: &Kernel,
    this: &Surface,
    plane: &Plane,
    uv_domain: &Extent2d,
    other: &Surface,
    other_uv_domain: &Extent2d,
    use_surface_edges: [bool; 2],
    approx_tol_3d: Option<f64>,
    ang_tol_rad: Option<f64>,
    context: Option<SurfaceIntersectContext<'_, O>>,
    out: &mut SurfaceIntersection,
) -> Result<()> {
    // assume special case intersections will be complete
    let mut need_nurb_intersection = true;
    // (each special case resets the outputs on entry)
    *out = SurfaceIntersection::default();

    // switch on OtherSurface Type looking for cheap special intersection case
    match other.kind_with_nurb(k)? {
        // plane/plane special case intersection
        SurfaceKind::Plane(other_plane) => {
            // (whether each plane has a face: SmSurface::GetFace, and its tolerance)
            let owners = [PlaneOwner::of(this)?, PlaneOwner::of(other)?];
            (need_nurb_intersection, *out) = stop_on_warning(plane.intersect_with_plane_owned(
                k,
                uv_domain,
                other_plane,
                other_uv_domain,
                approx_tol_3d,
                owners,
            )?)?;
        }
        // cone/plane special case intersection (SmCone_TYPE and SmCylinder_TYPE):
        // SmCone::IntersectWithPlane, which hides the surface of revolution's; the
        // orders and the UV curves are swapped
        SurfaceKind::Cone(cone) => {
            // the plane's boxes take its face's tolerance; the zone tolerances of the
            // cone's face (`other`) and the plane's (`this`) are for WR-510 only
            let (need, mut x) = cone.intersect_with_plane_owned(
                k,
                other_uv_domain,
                plane,
                PlaneOwner::of(this)?,
                uv_domain,
                approx_tol_3d,
                [other.owner_zone_tol_3d(), this.owner_zone_tol_3d()],
            )?;
            core::mem::swap(&mut x.surface1_uv_curves, &mut x.surface2_uv_curves);
            (need_nurb_intersection, *out) = (need, x);
        }
        // SurfOfRevolution/plane special case intersection: the orders and the UV
        // curves are swapped, also in a partial output (the surface of revolution's
        // edge flags and angle tolerance are not used by it)
        SurfaceKind::SurfOfRevolution(rev) => {
            // the plane's boxes take its face's tolerance
            let need = rev.intersect_with_plane_owned_using_into(
                k,
                plane,
                PlaneOwner::of(this)?,
                uv_domain,
                approx_tol_3d,
                &SurfOfRevolution::own_sweep_iso,
                crate::surface::surf_of_revolution::p3::revolved_contact_tol(
                    k,
                    [Some(this), Some(other)],
                ),
                out,
            );
            core::mem::swap(&mut out.surface1_uv_curves, &mut out.surface2_uv_curves);
            need_nurb_intersection = need?;
        }
        // sphere/plane special case intersection: the orders and the UV curves are
        // swapped
        SurfaceKind::Sphere(sphere) => {
            // the plane's boxes take its face's tolerance
            let (need, mut x) = sphere.intersect_with_plane_owned(
                k,
                other_uv_domain,
                plane,
                PlaneOwner::of(this)?,
                uv_domain,
                approx_tol_3d,
            )?;
            core::mem::swap(&mut x.surface1_uv_curves, &mut x.surface2_uv_curves);
            (need_nurb_intersection, *out) = (need, x);
        }
        // SurfOfExtrusion/plane special case intersection: the orders and the UV curves
        // are swapped
        SurfaceKind::SurfOfExtrusion(ext) => {
            let mut x = ext.intersect_with_plane_on(
                k,
                other,
                other_uv_domain,
                plane,
                PlaneOwner::of(this)?,
                uv_domain,
                approx_tol_3d,
            )?;
            core::mem::swap(&mut x.surface1_uv_curves, &mut x.surface2_uv_curves);
            need_nurb_intersection = x.needs_more_intersections;
            *out = SurfaceIntersection::from(x);
        }
        // Not upstream (WR-721, #2405): the torus's own plane section, as for a surface of
        // revolution (upstream has no SmTorus case: the default branch)
        SurfaceKind::Torus(torus) => {
            // the plane's boxes take its face's tolerance
            let need = torus.intersect_with_plane_owned_into(
                k,
                plane,
                PlaneOwner::of(this)?,
                uv_domain,
                approx_tol_3d,
                out,
            );
            core::mem::swap(&mut out.surface1_uv_curves, &mut out.surface2_uv_curves);
            need_nurb_intersection = need?;
        }
        SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => {}
    }

    // If we're here, then analytic intersection were not found - do general intersection
    if need_nurb_intersection {
        base_global_surface_intersect_into(
            k,
            this,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            context,
            out,
        )?;
    }

    // all done
    Ok(())
}
