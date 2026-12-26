// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::cone::p2::*;

use super::Cone;
use crate::curve::curve::Curve;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_plane_intersect, line_point_distance, shell_sort_double_array,
};
use crate::geom::geom_utility::p2::{circle_plane_intersect, CurveIntersection};
use crate::geom::tol::{approx_tol3d, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::implicit;
use crate::surface::surf_of_revolution::p1::circle_direction_is_lost;

impl Cone {

    /// The inherited NURB (`SmBSplineSurface` base object), mutably: an edit of the
    /// NURB (as through upstream's `GetGwNurbPointer`) leaves the analytic data as it
    /// was until [`Self::rebuild_step_from_nurb_parameters`].
    pub fn base_mut(&mut self) -> &mut BSplineSurface {
        &mut self.rev.base
    }

    /// Not upstream (`SmSurface::OffsetCollapses`, WR-464): whether the offset by
    /// `signed_offset_distance` has both radii below the tolerance, i.e. shrinks the cone
    /// (or cylinder) onto its axis, where [`Self::create_offset_surface`] gives no surface.
    #[must_use]
    pub fn offset_collapses(&self, k: &Kernel, signed_offset_distance: f64, tol: f64) -> bool {
        let tol = approx_tol3d(k, tol);
        let sign =
            if self.rev.swap_uv { -1.0 } else { 1.0 } * if self.inside_out { -1.0 } else { 1.0 };
        let d = det::cos(self.semi_angle_deg * PI / 180.0) * sign * signed_offset_distance;
        self.bot_radius() + d < tol && self.top_radius() + d < tol
    }

    // ---- IsNurbSurfaceCone -------------------------------------------------------

    /// The height (the distance between its end circles' centres) below which
    /// [`Self::rebuild_step_from_nurb_parameters`] refuses to rebuild a cone, and
    /// [`Self::is_nurb_surface_cone`] refuses a NURB as a disk, not a cone, when its end
    /// radii also differ by less than this (tangency-labs/solidcraft#18005). Named so that the
    /// rotational sweep, which builds no analytic cone lower than this, and these tests use
    /// the same number (tangency-labs/solidcraft#17085). Above it a form can still be refused
    /// by the other tests.
    pub const MIN_HEIGHT: f64 = EFF_ZERO_SQRT;

    /// Aligns the cone's STEP U domain with the sweep interval finalized by the polar
    /// converter against the retained NURB, so `SmSurfOfRevolution::Test #7` agrees with
    /// the polar curve (as `Sphere::keep_tested_nurb_on` does).
    pub fn sync_sweep_domain_with_polar_curve(&mut self) {
        if !self.rev.have_polar_conversion() {
            return;
        }
        let Some(ivl) = self.rev.polar_curve().map(Ellipse::step_interval) else {
            return;
        };
        if ivl.length() > EFF_ZERO
            && ivl.length() <= 360.0 + EFF_ZERO_DEG
            && ivl.min() >= -360.0 - EFF_ZERO_DEG
            && ivl.max() <= 360.0 + EFF_ZERO_DEG
        {
            let d = self.rev.anal_uv_domain;
            self.rev.anal_uv_domain =
                Extent2d::from_bounds(ivl.min(), d.min().y, ivl.max(), d.max().y);
        }
    }

    // ---- RebuildSTEPFromNURBParameters ---------------------------------------------

    /// Not upstream (WR-385): the NURB's control points moved radially about the axis
    /// through `centre` along the unit `z`, from the radius the frustum between the end
    /// circles has at their height (`radii.0` at height 0, `radii.1` at `height`) to
    /// `radius`, as `(i, j, point, weight)` for [`Self::certified_cylinder_net`].
    /// Heights, weights, knots and parameterisation are kept, so a net of coaxial,
    /// parallel, untwisted end circles becomes the exact rational form of the cylinder
    /// of `radius`; any other net is refused by the certificate. Reads only, so the
    /// rebuild calls it before changing any state.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the frustum's radius at a control point's height is not positive
    /// and finite; those of the control point access.
    fn cylinder_net(
        &self,
        centre: Point3,
        z: Vec3,
        height: f64,
        radii: (f64, f64),
        radius: f64,
    ) -> Result<Vec<(usize, usize, Point3, f64)>> {
        use crate::nurbs::b_spline_curve::ControlPointForm::EuclideanRational;
        let (bot_radius, top_radius) = radii;
        let (nu, nv) = (
            self.rev.base.number_control_points(SurfParamType::U),
            self.rev.base.number_control_points(SurfParamType::V),
        );
        let mut moved = Vec::new();
        for i in 0..nu {
            for j in 0..nv {
                let (p, w) = self.rev.base.control_point(EuclideanRational, i, j)?;
                let d = p - centre;
                let h = d.dot(z);
                let here = bot_radius + (top_radius - bot_radius) * (h / height);
                if !(here > 0.0 && here.is_finite()) {
                    return Err(SolidError::surface(
                        OP_REBUILD,
                        SurfaceFailure::NurbNotAnalytic {
                            check: AnalyticCheck::NetRadiusNotPositive,
                        },
                    ));
                }
                moved.push((i, j, centre + z * h + (d - z * h) * (radius / here), w));
            }
        }
        Ok(moved)
    }

    /// Not upstream (#17228): how far the net is off the frustum between the end circles
    /// about the axis through `centre` along the unit `z` (`radii.0` at height 0,
    /// `radii.1` at `height`), as the largest `|w rho - here|` over the control points:
    /// `rho` a point's distance from the axis, `w` its weight and `here` the frustum's
    /// radius at its height. A rational quadratic arc's control points lie `r / w` from
    /// its centre (`w` the cosine of the half span, `1` at the ends) and a cylinder's
    /// generator direction has weight 1, so the measure is zero, up to rounding, for a
    /// net of end circles coaxial about that axis, and grows with a circle's offset or
    /// tilt from it. The rebuild uses it to choose the axis before building a cylinder.
    ///
    /// # Errors
    ///
    /// Those of the control point access.
    pub fn net_off_frustum(
        &self,
        centre: Point3,
        z: Vec3,
        height: f64,
        radii: (f64, f64),
    ) -> Result<f64> {
        use crate::nurbs::b_spline_curve::ControlPointForm::EuclideanRational;
        let (bot_radius, top_radius) = radii;
        let (nu, nv) = (
            self.rev.base.number_control_points(SurfParamType::U),
            self.rev.base.number_control_points(SurfParamType::V),
        );
        let mut largest: f64 = 0.0;
        for i in 0..nu {
            for j in 0..nv {
                let (p, w) = self.rev.base.control_point(EuclideanRational, i, j)?;
                let d = p - centre;
                let h = d.dot(z);
                let here = bot_radius + (top_radius - bot_radius) * (h / height);
                let off = (w * (d - z * h).length() - here).abs();
                // a NaN measure is never nearer
                largest = if off.is_nan() {
                    f64::INFINITY
                } else {
                    largest.max(off)
                };
                if largest == f64::INFINITY {
                    return Ok(largest);
                }
            }
        }
        Ok(largest)
    }

    /// Not upstream (WR-385, #16982 review): a copy of the NURB with the control points
    /// [`Self::cylinder_net`] computed, kept only when [`implicit::lies_on`] certifies it
    /// on the cylinder of `radius` about the axis through `centre` along `z`, up to the
    /// rounding of storing it. Radial scaling makes coaxial, parallel, untwisted end
    /// rows that exact cylinder; end rows turned against each other about the axis
    /// (which `twisted` allows up to `ang_tol`), or a far circle off the axis, leave
    /// sections inside it (a twist `phi` puts the middle section at `radius cos(phi /
    /// 2)`), and are refused rather than recorded as the cylinder.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the moved net is not certified on the cylinder; those of the
    /// control point access and of the certificate.
    fn certified_cylinder_net(
        &self,
        moved: Vec<(usize, usize, Point3, f64)>,
        centre: Point3,
        z: Vec3,
        radius: f64,
    ) -> Result<BSplineSurface> {
        use crate::nurbs::b_spline_curve::ControlPointForm::EuclideanRational;
        let mut base = self.rev.base.clone();
        for (i, j, p, w) in moved {
            base.set_control_point(EuclideanRational, i, j, p, w)?;
        }
        let cylinder = implicit::Implicit::Cone {
            origin: centre,
            axis: z,
            radius,
            tan_angle: 0.0,
        };
        if !implicit::lies_on(&base, &cylinder)? {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::NetOffCylinder,
                },
            ));
        }
        Ok(base)
    }

    /// Not upstream (WR-385, #17228): the rebuild's net on the cylinder of `radius` about
    /// the axis of `frame` (through its origin along its Z): `None` when `keep_if_on` and
    /// the net is certified on it as it is (kept), else the net moved onto it by
    /// [`Self::cylinder_net`] and certified by [`Self::certified_cylinder_net`].
    ///
    /// # Errors
    ///
    /// Those of [`Self::cylinder_net`], [`Self::certified_cylinder_net`] and the
    /// certificate.
    pub fn net_on_axis(
        &self,
        frame: &Axis2Placement,
        height: f64,
        radii: (f64, f64),
        radius: f64,
        keep_if_on: bool,
    ) -> Result<Option<BSplineSurface>> {
        let (origin, z) = (frame.origin(), frame.z_axis());
        // (#17228) a net the certificate already puts on the cylinder is the upstream
        // result and stays untouched; any other is moved and certified
        if keep_if_on && self.net_on_cylinder(origin, z, radius)? {
            return Ok(None);
        }
        let moved = self.cylinder_net(origin, z, height, radii, radius)?;
        Ok(Some(self.certified_cylinder_net(moved, origin, z, radius)?))
    }

    /// Not upstream (#17228): whether [`implicit::lies_on`] certifies the NURB as it is
    /// on the cylinder of `radius` about the axis through `centre` along `z`.
    ///
    /// # Errors
    ///
    /// Those of the certificate.
    fn net_on_cylinder(&self, centre: Point3, z: Vec3, radius: f64) -> Result<bool> {
        implicit::lies_on(
            &self.rev.base,
            &implicit::Implicit::Cone {
                origin: centre,
                axis: z,
                radius,
                tan_angle: 0.0,
            },
        )
    }
}
