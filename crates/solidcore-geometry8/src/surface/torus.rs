// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::torus` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::torus::*;
pub(crate) use ::solidcore_geometry6::surface::torus::*;
use crate::methods::*;

use crate::math::det;
use core::ops::Div;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{circle_from_3_points, point_project_to_plane};
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::RevolutionIsoCurve;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, SurfaceIntersection, TORUS_TYPE,
};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`Torus`] that need more than its own crate has.
pub trait TorusInGeometry8: Sized {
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

impl TorusInGeometry8 for Torus {
    /// Makes the NURB (`SmSurfOfRevolution::MakeNurb`), the polar converter rebuilt
    /// from the torus's iso circles.
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::make_nurb`].
    fn make_nurb(&mut self, k: &Kernel) -> Result<()> {
        let shape = self.shape();
        self.base
            .make_nurb_with_sweep_params_using(k, None, &|s, k, p, t| {
                Ok(iso_curve(s, shape, k, p, t, None, false)?.curve)
            })
    }

    /// `RebuildPolarConverter` with the torus's iso circles.
    fn rebuild_polar_converter(&mut self, k: &Kernel) -> Result<()> {
        let shape = self.shape();
        self.base.rebuild_polar_converter(k, &|s, k, p, t| {
            Ok(iso_curve(s, shape, k, p, t, None, false)?.curve)
        })
    }

    /// The iso-parametric curve at the NURB parameter `iso_parameter` in `surf_param`'s
    /// direction (`CreateIsoParametricCurve`): the B-spline extraction of the NURB
    /// (trimmed to `domain`) as a circle (`SmCircle`) with that NURB, a minor circle
    /// for constant STEP u and a circle about the axis otherwise, over the STEP
    /// interval or, with `domain`, the angles of the curve's ends. A degenerate
    /// extraction is returned as the B-spline.
    ///
    /// A minor circle whose start lies on the axis takes its direction from its midpoint,
    /// as upstream's fallback intends (WR-504; upstream reuses the start vector).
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

    /// [`Torus::transform`] with the edit notifications of the base surface of revolution's NURB transform sent through
    /// `notify`.
    ///
    /// # Errors
    ///
    /// Those of [`Torus::transform`] and of `notify`.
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
                return Err(SolidError::surface(
                    OP_TRANSFORM,
                    SurfaceFailure::ScaleNotUniform,
                ));
            }
            d_scale = s.x;
        }

        // update cone size
        self.major_radius *= d_scale;
        self.minor_radius *= d_scale;

        // finish the call in the parent function (status ignored upstream), whose
        // polar-converter rebuild reaches the torus's iso circles
        let shape = self.shape();
        ignore_status(self.base.transform_using(
            k,
            rotate_n_move,
            scale,
            &|s, k, p, t| Ok(iso_curve(s, shape, k, p, t, None, false)?.curve),
            notify,
        ))?;

        // all done
        Ok(())
    }
}

pub fn iso_curve(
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
    let torus_origin = rev.position.origin();
    let torus_x_axis = rev.position.x_axis();
    let torus_y_axis = rev.position.y_axis();
    let torus_z_axis = rev.position.z_axis();

    // Get IsoCurve Nurb endPoints (statuses ignored upstream)
    let nurb_ivl = iso.curve.natural_interval();
    let nurb_min_point = iso.curve.evaluate_point(nurb_ivl.min())?;
    let nurb_max_point = iso.curve.evaluate_point(nurb_ivl.max())?;
    let nurb_min_vec = nurb_min_point - torus_origin;

    // get iso circle parameters
    let (circle_center, x_axis, y_axis, radius, inside_out, anal_domain) = if step_param
        == SurfParamType::U
    {
        // return minor isoCurve circle
        let mut x_axis = torus_z_axis.cross(nurb_min_vec.cross(torus_z_axis));
        let mut length = x_axis.length();
        // the tube point that fixes the meridian plane: the start, or the mid point when
        // the start is on the axis
        let mut probe = nurb_min_point;
        if length < EFF_ZERO_SQRT {
            // not upstream (WR-504, #1514): the direction comes from the mid point, as the
            // fallback intends (upstream uses the start vector again, which is zero on the
            // axis); it is read now, so a failed evaluation propagates (the fork's SER,
            // smlib@672a437ee; v1.0.1 ignores it)
            let mid_point = iso.curve.evaluate_point(nurb_ivl.evaluate(0.5))?;
            let mid_vec = mid_point - torus_origin;
            x_axis = torus_z_axis.cross(mid_vec.cross(torus_z_axis));
            length = x_axis.length();
            probe = mid_point;
        }
        // not upstream: the probe point fixes the meridian plane but not the side. On a
        // spindle torus the tube can lie past the axis, where a point's radial direction
        // points away from the minor circle's centre (R 1, r 2: v 120..240 starts on the
        // axis with its mid at -X; v 150..210 starts at -X), while the centre is at +X R.
        // Upstream takes the radial direction as is and centres the circle on the wrong
        // side. Take the side whose centre puts the probe on the minor circle. A
        // three-point circle would fail for a full tube, whose start and end coincide.
        // Off the folded part the probe's own side is the nearer one, as upstream.
        if length >= EFF_ZERO_SQRT {
            let off_circle = |side: f64| {
                let centre = torus_origin + (side * shape.major_radius / length) * x_axis;
                ((probe - centre).length() - shape.minor_radius).abs()
            };
            if off_circle(-1.0) < off_circle(1.0) {
                x_axis = -x_axis;
            }
        }
        x_axis = Div::div(x_axis, length);
        (
            rev.position.origin() + shape.major_radius * x_axis,
            x_axis,
            torus_z_axis,
            shape.minor_radius,
            shape.inside_out,
            rev.anal_uv_domain.v_interval(),
        )
    } else {
        // return sweep isoCurve circle
        let circle_center = rev.position.origin() + nurb_min_vec.dot(torus_z_axis) * torus_z_axis;
        (
            circle_center,
            torus_x_axis,
            torus_y_axis,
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
        let circle_min_vec = nurb_min_point - circle_center;
        let circle_max_vec = nurb_max_point - circle_center;
        let min_ang_rad =
            ignored(circle_z_axis.ccw_angle_between(x_axis, circle_min_vec))?.unwrap_or(0.0);
        let max_ang_rad =
            ignored(circle_z_axis.ccw_angle_between(x_axis, circle_max_vec))?.unwrap_or(0.0);
        let min_ang_deg = anal_domain
            .contains_periodic_value(min_ang_rad * 180.0 / PI, 360.0, -1.0)
            .periodic_value;
        let mut max_ang_deg = anal_domain
            .contains_periodic_value(max_ang_rad * 180.0 / PI, 360.0, -1.0)
            .periodic_value;

        // when both values are on a closed interval seam
        if anal_domain.is_closed(360.0)
            && anal_domain
                .is_value_on_periodic_boundary(min_ang_deg, 360.0, EFF_ZERO)
                .0
            && anal_domain
                .is_value_on_periodic_boundary(max_ang_deg, 360.0, EFF_ZERO)
                .0
        {
            // set interval to whole domain
            anal_domain
        } else {
            // set isoCurve analytic domain accounting for m_binside reversals
            if (max_ang_deg - min_ang_deg).abs() < anal_domain.length() - EFF_ZERO {
                max_ang_deg = min_ang_deg + anal_domain.length();
            }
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
