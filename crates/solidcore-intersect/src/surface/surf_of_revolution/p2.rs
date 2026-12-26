// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::p2::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p2::*;
pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p2::*;
pub(crate) use ::solidcore_geometry10::surface::surf_of_revolution::p2::*;
use crate::methods::*;

use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_OUTSIDE_OF_DOMAIN};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::surface::p1::SurfaceIntersectContext;
use crate::surface::surface::p2::{
    base_global_surface_intersect_into, Surface, SurfaceIntersection, SurfaceKind,
    B_SPLINE_SURFACE_TYPE,
};

use super::p1::{
    gen_adjust_step_interval, gen_base, gen_base_mut, gen_max_analytic_domain, gen_step_interval,
    not_b_spline, SurfOfRevolution, SweepIsoFn,
};
use super::p3::{intersect_revolved_into, revolved_contact_tol};

use crate::error::surface::SurfaceFailure;

/// Methods of [`SurfOfRevolution`] that need more than its own crate has.
pub trait SurfOfRevolutionInIntersect: Sized {
    fn global_surface_intersect(
        &self,
        this: &Surface,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_in<O: SolutionObject + Copy + PartialEq>(
        &self,
        this: &Surface,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
    ) -> Result<SurfaceIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_into<O: SolutionObject + Copy + PartialEq>(
        &self,
        this: &Surface,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
        out: &mut SurfaceIntersection,
    ) -> Result<()>;
}

impl SurfOfRevolutionInIntersect for SurfOfRevolution {
    /// The intersection curves of this surface over `uv_domain` with `other` over
    /// `other_uv_domain` (`GlobalSurfaceIntersect`): the special cases of a plane or
    /// another surface of revolution ([`Self::intersect_with_plane`],
    /// [`Self::intersect_with_surf_of_revolution`]) and, where they need more, the
    /// general surface intersection ([`base_global_surface_intersect`](crate::surface::surface::p2::base_global_surface_intersect)), which
    /// resets the output arrays first (`SmSurfaceIntersector::DoIntersection`).
    ///
    /// # Errors
    ///
    /// Those of the special cases; [`SolidError::Unported`] from the general
    /// intersection (`SmAdvSurfaceIntersector`).
    fn global_surface_intersect(
        &self,
        this: &Surface,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
    ) -> Result<SurfaceIntersection> {
        self.global_surface_intersect_in::<crate::surface::surface::p4::NoObject>(
            this,
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_in<O: SolutionObject + Copy + PartialEq>(
        &self,
        this: &Surface,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
    ) -> Result<SurfaceIntersection> {
        let mut out = SurfaceIntersection::default();
        self.global_surface_intersect_into(
            this,
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            context,
            &mut out,
        )?;
        Ok(out)
    }

    /// [`Self::global_surface_intersect_in`] into `out` (upstream's output arrays). On an
    /// error `out` keeps what the failing intersection appended before it, as upstream
    /// leaves its output arrays. The general intersection, when a special case needs
    /// more, resets them first (`SmSurfaceIntersector::DoIntersection`).
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_into<O: SolutionObject + Copy + PartialEq>(
        &self,
        this: &Surface,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        context: Option<SurfaceIntersectContext<'_, O>>,
        out: &mut SurfaceIntersection,
    ) -> Result<()> {
        let mut need_nurb_intersection = true;
        match other.kind_with_nurb(k)? {
            SurfaceKind::Plane(p) => {
                need_nurb_intersection = self.intersect_with_plane_owned_using_into(
                    k,
                    p,
                    PlaneOwner::NoFace,
                    other_uv_domain,
                    approx_tol_3d,
                    &Self::own_sweep_iso,
                    revolved_contact_tol(k, [Some(this), Some(other)]),
                    out,
                )?;
            }
            SurfaceKind::Cone(c) if c.type_code() == crate::surface::surface::p2::CONE_TYPE => {
                need_nurb_intersection = self.intersect_with_cone_into(
                    k,
                    uv_domain,
                    c.as_ref(),
                    other_uv_domain,
                    approx_tol_3d,
                    revolved_contact_tol(k, [Some(this), Some(other)]),
                    out,
                )?;
            }
            SurfaceKind::SurfOfRevolution(o) => {
                need_nurb_intersection = intersect_revolved_into(
                    self,
                    k,
                    uv_domain,
                    o.as_ref(),
                    other_uv_domain,
                    approx_tol_3d,
                    revolved_contact_tol(k, [Some(this), Some(other)]),
                    out,
                )?;
            }
            SurfaceKind::Sphere(o) => {
                need_nurb_intersection = self.intersect_with_sphere_into(
                    k,
                    uv_domain,
                    o.as_ref(),
                    other_uv_domain,
                    approx_tol_3d,
                    revolved_contact_tol(k, [Some(this), Some(other)]),
                    out,
                )?;
            }
            // (an SmCylinder is not SmCone_TYPE, an SmTorus not SmSurfOfRevolution_TYPE:
            // the default branch)
            SurfaceKind::Torus(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => {}
        }

        // If we're here, then analytic intersections were not found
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
        Ok(())
    }
}
