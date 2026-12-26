// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::sphere` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::sphere::*;
pub(crate) use ::solidcore_geometry6::surface::sphere::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_coplanar_circle_intersect, point_project_to_plane,
    shell_sort_double_array, triangle_decomposition,
};
use crate::geom::geom_utility::p2::{
    sphere_circle_sphere_circle_intersect, ContinuityType, CurveIntersection,
};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, min2, rad_to_deg, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_PARAM, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::math::gamma;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::cone::Cone;
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::IsoCircles;
use crate::surface::surf_of_revolution::RevolutionIsoCurve;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, Surface, SurfaceIntersection, SurfaceKind, TsectCurveType,
    SPHERE_TYPE,
};
use crate::surface::torus::Torus;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`Sphere`] that need more than its own crate has.
pub trait SphereInGeometry8: Sized {
    fn make_nurb(&mut self, k: &Kernel) -> Result<()>;
    fn rebuild_polar_converter(&mut self, k: &Kernel) -> Result<()>;
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
        want_uv_iso_curve: bool,
    ) -> Result<RevolutionIsoCurve>;
    fn transform_notifying(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
}

impl SphereInGeometry8 for Sphere {
    /// Makes the NURB (`SmSurfOfRevolution::MakeNurb`), the polar converter rebuilt
    /// from the sphere's iso circles.
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::make_nurb`].
    fn make_nurb(&mut self, k: &Kernel) -> Result<()> {
        let shape = self.shape();
        self.base
            .make_nurb_with_sweep_params_using(k, None, &|s, k, p, t| {
                converter_circle(s, shape, k, p, t)
            })
    }

    /// `RebuildPolarConverter` with the sphere's iso circles.
    fn rebuild_polar_converter(&mut self, k: &Kernel) -> Result<()> {
        let shape = self.shape();
        self.base
            .rebuild_polar_converter(k, &|s, k, p, t| converter_circle(s, shape, k, p, t))
    }

    /// The iso-parametric curve at the NURB parameter `iso_parameter` in `surf_param`'s
    /// direction (`CreateIsoParametricCurve`): the B-spline extraction of the NURB
    /// (trimmed to `domain`) as a circle (`SmCircle`) with that NURB, a meridian from
    /// pole to pole for constant STEP u and a circle about the axis otherwise, over the
    /// STEP interval or, with `domain`, the angles of the curve's ends. A degenerate
    /// extraction is returned as the B-spline.
    ///
    /// # Errors
    ///
    /// Those of the extraction, the end-point evaluations and the circle.
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
        want_uv_iso_curve: bool,
    ) -> Result<RevolutionIsoCurve> {
        iso_curve(
            &self.base,
            self.shape(),
            k,
            surf_param,
            iso_parameter,
            domain,
            want_uv_iso_curve,
        )
    }

    /// [`Sphere::transform`] with the edit notifications of the base surface of revolution's NURB transform sent through
    /// `notify`.
    ///
    /// # Errors
    ///
    /// Those of [`Sphere::transform`] and of `notify`.
    fn transform_notifying(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // check input and get scaling value - only allow uniform scaling
        let mut d_scale = 1.0;
        if let Some(s) = scale {
            if !are_same(s.x, s.y) || !are_same(s.x, s.z) || s.x < EFF_ZERO {
                // Unable to scale analytical surfaces non-uniformly
                return Err(SolidError::surface(
                    OP_TRANSFORM,
                    SurfaceFailure::ScaleNotUniform,
                ));
            }
            d_scale = s.x;
        }

        // update sphere size
        self.radius *= d_scale;

        // finish the call in the parent function (status ignored upstream), whose
        // polar-converter rebuild reaches the sphere's iso circles
        let shape = self.shape();
        ignore_status(self.base.transform_using(
            k,
            rotate_n_move,
            scale,
            &|s, k, p, t| converter_circle(s, shape, k, p, t),
            notify,
        ))?;

        // (not in the fork, #32859) the move set up the generator circle's polar conversion
        // again from its moved NURB, which re-derives the circle's interval; far from the
        // origin the points are rounded at the size of their distance from it, and the
        // interval comes out up to 6e-8 degrees off the sphere's, which stayed as it was.
        // A move changes no angle: keep the STEP domain aligned with the finalized polar
        // and generator curves, as the sphere made from a NURB does.
        self.sync_domain_with_converters();

        // all done
        Ok(())
    }
}

/// The sweep circle the polar converter measures its angles on: the sphere's iso circle
/// ([`iso_curve`]) at `iso_parameter`, the generator's start. Not upstream: where that parallel
/// is too narrow for its angles to hold at the equator ([`parallel_is_lost`]), the one at the
/// middle of the generator. Every parallel of a sphere has the same angles.
pub fn converter_circle(
    rev: &SurfOfRevolution,
    shape: Shape,
    k: &Kernel,
    surf_param: SurfParamType,
    iso_parameter: f64,
) -> Result<Curve> {
    let own = iso_curve(rev, shape, k, surf_param, iso_parameter, None, false)?.curve;
    let CurveKind::Ellipse(near) = own.kind() else {
        return Ok(own);
    };
    let (near, radius) = (near.radius().abs(), shape.radius.abs());
    let size = rev.position.origin().max_dimension() + radius;
    if parallel_is_lost(near, radius, size) {
        let middle = rev.base.natural_uv_domain().evaluate(0.5, 0.5);
        let at = if surf_param == SurfParamType::U {
            middle.x
        } else {
            middle.y
        };
        let wide = iso_curve(rev, shape, k, surf_param, at, None, false)?.curve;
        if matches!(wide.kind(), CurveKind::Ellipse(c) if c.radius().abs() > near) {
            return Ok(wide);
        }
    }
    Ok(own)
}

/// `SmSphere::CreateIsoParametricCurve` of the surface of revolution `rev` of a sphere
/// of `shape` (also called from the base class's rebuilds, where it is virtual).
fn iso_curve(
    rev: &SurfOfRevolution,
    shape: Shape,
    k: &Kernel,
    surf_param: SurfParamType,
    iso_parameter: f64,
    domain: Option<&Extent2d>,
    want_uv_iso_curve: bool,
) -> Result<RevolutionIsoCurve> {
    // get the BSplineCurve (status ignored upstream, which then reads the curve)
    let iso = rev.base.create_iso_parametric_curve(
        k,
        surf_param,
        iso_parameter,
        IsoCurveOptions {
            domain: domain.copied(),
            uv_iso_curve: want_uv_iso_curve,
        },
    )?;

    // low work - when curve is degenerate don't bother making a circle
    if iso.curve.is_degenerate(k, EFF_ZERO, None)? {
        return Ok(RevolutionIsoCurve {
            curve: Curve::from(iso.curve),
            max_gap_3d: iso.max_gap_3d,
            uv_iso_curve: iso.uv_iso_curve,
        });
    }

    // don't use converters to get Step Params because Polar Converters call this
    // function when getting themselves set up to date.

    // locals
    let step_param = if rev.swap_uv {
        if surf_param == SurfParamType::U {
            SurfParamType::V
        } else {
            SurfParamType::U
        }
    } else {
        surf_param
    };
    let sphere_origin = rev.position.origin();
    let sphere_x_axis = rev.position.x_axis();
    let sphere_y_axis = rev.position.y_axis();
    let sphere_z_axis = rev.position.z_axis();

    // Get IsoCurve Nurb endPoints (statuses ignored upstream)
    let nurb_ivl = iso.curve.natural_interval();
    let nurb_min_point = iso.curve.evaluate_point(nurb_ivl.min())?;
    let nurb_max_point = iso.curve.evaluate_point(nurb_ivl.max())?;
    let nurb_min_vec = nurb_min_point - sphere_origin;
    let nurb_max_vec = nurb_max_point - sphere_origin;

    // get iso circle parameters
    let (circle_center, x_axis, y_axis, radius, inside_out, anal_domain) = if step_param
        == SurfParamType::U
    {
        // return Pole_to_Pole isoCurve circle
        let nurb_mid_point = iso.curve.evaluate_point(nurb_ivl.evaluate(0.5))?;
        let nurb_mid_vec = nurb_mid_point - sphere_origin;

        // (the length is only asserted upstream; Unitize's status is ignored)
        let x_axis = sphere_z_axis
            .cross(nurb_mid_vec.cross(sphere_z_axis))
            .unitize_or_z();
        (
            rev.position.origin(),
            x_axis,
            sphere_z_axis,
            shape.radius,
            shape.inside_out,
            rev.anal_uv_domain.v_interval(),
        )
    } else {
        // return sweep isoCurve circle
        let circle_center = rev.position.origin() + nurb_min_vec.dot(sphere_z_axis) * sphere_z_axis;
        (
            circle_center,
            sphere_x_axis,
            sphere_y_axis,
            (nurb_min_point - circle_center).length(),
            false,
            rev.anal_uv_domain.u_interval(),
        )
    };

    // get isoParamCurve domain
    let circle_anal_domain = if domain.is_none() {
        // when using the current domain
        anal_domain
    } else {
        // get angles to min/max points inside periodic interval (statuses ignored
        // upstream; a failed angle is 0)
        let circle_z_axis = x_axis.cross(y_axis);
        let min_ang_rad =
            ignored(circle_z_axis.ccw_angle_between(x_axis, nurb_min_vec))?.unwrap_or(0.0);
        let max_ang_rad =
            ignored(circle_z_axis.ccw_angle_between(x_axis, nurb_max_vec))?.unwrap_or(0.0);
        let min_ang_deg = anal_domain
            .contains_periodic_value(min_ang_rad * 180.0 / PI, 360.0, -1.0)
            .periodic_value;
        let max_ang_deg = anal_domain
            .contains_periodic_value(max_ang_rad * 180.0 / PI, 360.0, -1.0)
            .periodic_value;

        // when both values are on a closed interval seam
        // (Use same tolerance as in ContainsPeriodicValue(), which gets called here.)
        let period = 360.0;
        // Tol: Even 10x still a little too tight: a340retLink_1.
        let tol = EFF_ZERO * 100.0 * (1.0 + period);
        if anal_domain.is_closed(period)
            && anal_domain
                .is_value_on_periodic_boundary(min_ang_deg, period, tol)
                .0
            && anal_domain
                .is_value_on_periodic_boundary(max_ang_deg, period, tol)
                .0
        {
            // set interval to whole domain
            anal_domain
        } else {
            // set isoCurve analytic domain accounting for m_binside reversals
            let mut ivl = Extent1d::new();
            let _ = ivl.set_min_max(
                min2(min_ang_deg, max_ang_deg),
                max2(min_ang_deg, max_ang_deg),
            );
            ivl
        }
    };

    // create the circle using the isoCurve parameterization
    let circle = Ellipse::new_circle(
        k,
        circle_center,
        x_axis,
        y_axis,
        circle_anal_domain,
        radius,
        &EllipseOptions {
            dim: 3,
            nurb: Some(&iso.curve),
            inside_out,
        },
    )?;
    Ok(RevolutionIsoCurve {
        curve: Curve::from(circle),
        max_gap_3d: iso.max_gap_3d,
        uv_iso_curve: iso.uv_iso_curve,
    })
}
