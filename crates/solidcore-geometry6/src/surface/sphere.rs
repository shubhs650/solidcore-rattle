// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::sphere` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::sphere::*;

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

/// The optional constructor arguments of [`Sphere::new`].
#[derive(Debug, Clone, Default)]
pub struct SphereOptions {
    /// `bSwapUV`: the NURB's v is the sweep (longitude) direction.
    pub swap_uv: bool,
    /// `bInsideOut`: the generator runs from the +90 pole to the -90 pole.
    pub inside_out: bool,
    /// `pOptCircleNurb`: the generator (meridian) to use instead of making one; a
    /// curve derived from `SmBSplineCurve`, a circle for the conversions and the
    /// offset.
    pub circle_nurb: Option<Curve>,
}

/// A sphere (`SmSphere`): the surface of revolution of a meridian circle of radius
/// [`Sphere::radius`] about the Z axis of the placement. STEP parameters are the
/// longitude `u` (from the X axis about Z) and the latitude `v` (from the equator
/// towards the Z axis), both in degrees.
#[derive(Debug, Clone)]
pub struct Sphere {
    /// The `SmSurfOfRevolution` base object.
    pub base: SurfOfRevolution,
    /// `m_dRadius`.
    pub radius: f64,
    /// `m_bInsideOut`.
    pub inside_out: bool,
}

/// The generator as the `SmCircle` upstream casts it to.
pub fn gen_circle<'a>(gen: Option<&'a Curve>, op: &'static str) -> Result<&'a Ellipse> {
    match gen.map(Curve::kind) {
        Some(CurveKind::Ellipse(e)) => Ok(e),
        Some(_) => Err(SolidError::invalid_input(op, "generator is not a circle")),
        None => Err(SolidError::surface(
            op,
            SurfaceFailure::SurfaceWithoutGenerator,
        )),
    }
}

impl Sphere {
    /// `SmSphere_TYPE` (`SURF_BASE_TYPE + 14`).
    pub const TYPE: i64 = SPHERE_TYPE;

    // ---- construction ---------------------------------------------------------------

    /// The empty sphere `ReadFromDB` fills (`SmSphere()`): the empty surface of
    /// revolution and an undefined radius.
    #[must_use]
    pub fn empty() -> Self {
        Self {
            base: SurfOfRevolution::empty(),
            radius: UNDEF_DOUBLE,
            inside_out: false,
        }
    }

    pub const fn shape(&self) -> Shape {
        Shape {
            radius: self.radius,
            inside_out: self.inside_out,
        }
    }

    /// A copy (`Copy`: the copy constructor, see `Clone`).
    #[must_use]
    pub fn copy(&self) -> Self {
        self.clone()
    }

    // ---- access ---------------------------------------------------------------------

    /// The `SmSurfOfRevolution` base object.
    #[must_use]
    pub const fn base(&self) -> &SurfOfRevolution {
        &self.base
    }

    /// The `SmSurfOfRevolution` base object, mutable.
    pub fn base_mut(&mut self) -> &mut SurfOfRevolution {
        &mut self.base
    }

    /// The radius (`GetRadius`).
    #[must_use]
    pub const fn radius(&self) -> f64 {
        self.radius
    }

    /// Whether the generator runs from the +90 pole to the -90 pole (`GetInsideOut`).
    #[must_use]
    pub const fn inside_out(&self) -> bool {
        self.inside_out
    }

    /// `[0, 360] x [-90, 90]` (`GetMaxAnalyticDomain`).
    #[must_use]
    pub const fn max_analytic_domain(&self) -> Extent2d {
        Extent2d::from_bounds(0.0, -90.0, 360.0, 90.0)
    }

    /// The STEP domain (`GetSTEPUVDomain`).
    #[must_use]
    pub const fn step_uv_domain(&self) -> Extent2d {
        self.base.anal_uv_domain
    }

    /// `SmSphere_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmSphere"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmSphere"
    }

    /// `"SmSphere"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmSphere"
    }

    /// `SmSphere_TYPE` or a type the surface of revolution is (`IsKindOf`).
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::is_kind_of`].
    pub fn is_kind_of(&self, t: i64) -> Result<bool> {
        if t == Self::TYPE {
            return Ok(true);
        }
        self.base.is_kind_of(t)
    }

    // ---- equality -------------------------------------------------------------------

    /// `operator==`: equal B-spline surfaces (`SmBSplineSurface::operator==`), radii
    /// equal within `SM_EFF_ZERO` and the same inside-out flag.
    #[must_use]
    pub fn approx_eq(&self, other: &Self) -> bool {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return true;
        }

        // first check the base
        if !self.base.base.approx_eq(&other.base.base) {
            return false;
        }

        // check equivalence of these objects
        is_zero(self.radius - other.radius) && self.inside_out == other.inside_out
    }

    // ---- offset ---------------------------------------------------------------------

    /// Not upstream (`SmSurface::OffsetCollapses`, WR-464): whether the offset radius is
    /// below `tol`, where [`Self::create_offset_surface`] gives no surface.
    #[must_use]
    pub fn offset_collapses(&self, signed_offset_distance: f64, tol: f64) -> bool {
        let sign =
            if self.base.swap_uv { -1.0 } else { 1.0 } * if self.inside_out { -1.0 } else { 1.0 };
        self.radius + sign * signed_offset_distance < tol
    }

    // ---- STEP evaluation ------------------------------------------------------------

    /// The point and triangular derivatives at the STEP parameters `uv` (degrees),
    /// clamped to the STEP domain (`EvaluateSTEP`); derivatives are per degree. The
    /// result is laid out `[D, Dv, .., Du, Duv, .., Duu, ..]` (`(hu + 1) * (hv + 1)`
    /// entries, index `i * (hv + 1) + j`); mixed derivatives above the lower order
    /// are `0`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for orders above 3; `InvalidInput` for unequal orders (upstream asserts
    /// and then indexes as if they were equal).
    pub fn evaluate_step(&self, uv: Point2, hu: usize, hv: usize) -> Result<Vec<Vec3>> {
        // (an order above the limit is refused before the array is read)
        let n = if hu <= 5 && hv <= 5 {
            (hu + 1) * (hv + 1)
        } else {
            0
        };
        let mut d = vec![Vec3::ZERO; n];
        self.evaluate_step_into(uv, hu, hv, &mut d)?;
        Ok(d)
    }

    /// [`Self::evaluate_step`] into the caller's array `d` (`(hu + 1) * (hv + 1)` entries):
    /// the entries upstream does not write keep the caller's values, as upstream's
    /// `aDerivatives` does (a fresh `SmVector3d` array holds `SM_UNDEF_DOUBLE`).
    ///
    /// # Errors
    ///
    /// As [`Self::evaluate_step`]; `InvalidInput` when `d` is too short.
    pub fn evaluate_step_into(
        &self,
        uv: Point2,
        hu: usize,
        hv: usize,
        d: &mut [Vec3],
    ) -> Result<()> {
        // check input
        if hu > 3 || hv > 3 {
            return Err(SolidError::surface(
                OP_EVAL_STEP,
                SurfaceFailure::DerivativeOrderTooHigh { max: 3 },
            ));
        }
        if hu != hv {
            return Err(SolidError::invalid_input(
                OP_EVAL_STEP,
                "derivative orders must be equal",
            ));
        }

        // locals
        let mut uv = uv;
        let r_o = self.base.position.origin();
        let r_x = self.base.position.x_axis();
        let r_y = self.base.position.y_axis();
        let s_z = self.base.position.z_axis();
        let d_r = self.radius;
        let min_highest = hu.min(hv);

        // per SMLib practice clamp out of bounds UV points
        if !self.base.is_out_of_bounds_enabled()
            && !self.base.anal_uv_domain.contains_point(uv, 0.0)
        {
            uv = self.base.anal_uv_domain.clamp_point(uv);
        }

        // evaluate expensive trigonometric functions
        let cos_u = det::cos(uv.x * PI / 180.0);
        let sin_u = det::sin(uv.x * PI / 180.0);
        let cos_v = det::cos(uv.y * PI / 180.0);
        let sin_v = det::sin(uv.y * PI / 180.0);

        let n = (hu + 1) * (hv + 1);
        let d = d
            .get_mut(..n)
            .ok_or_else(|| SolidError::invalid_input(OP_EVAL_STEP, "derivative array too short"))?;
        let mut set = |i: usize, v: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = v;
            }
        };

        // evaluate position
        set(
            0,
            r_o + d_r * (cos_v * (cos_u * r_x + sin_u * r_y) + sin_v * s_z),
        );

        // 1st U and V derivatives
        if hu >= 1 {
            set(hv + 1, d_r * cos_v * (-sin_u * r_x + cos_u * r_y));
        }
        if hv >= 1 {
            set(
                1,
                d_r * (-sin_v * (cos_u * r_x + sin_u * r_y) + cos_v * s_z),
            );
        }

        // cross derivative dUV
        if hu >= 1 && hv >= 1 && min_highest >= 2 {
            set(hv + 2, d_r * -sin_v * (-sin_u * r_x + cos_u * r_y));
        }

        //  cross derivative dUVV
        if hu >= 1 && hv >= 2 && min_highest >= 3 {
            set(hv + 3, d_r * -cos_v * (-sin_u * r_x + cos_u * r_y));
        }

        // 2nd U and V derivatives
        if hu >= 2 {
            set(2 * hv + 2, d_r * cos_v * (-cos_u * r_x - sin_u * r_y));
        }
        if hv >= 2 {
            set(
                2,
                d_r * (-cos_v * (cos_u * r_x + sin_u * r_y) - sin_v * s_z),
            );
        }

        // cross derivative dUUV
        if hu >= 2 && hv >= 1 && min_highest >= 3 {
            set(2 * hv + 3, d_r * -sin_v * (-cos_u * r_x - sin_u * r_y));
        }

        // 3rd U and V derivatives
        if hu >= 3 {
            set(3 * hv + 3, d_r * cos_v * (sin_u * r_x - cos_u * r_y));
        }
        if hv >= 3 {
            set(3, d_r * (sin_v * (cos_u * r_x + sin_u * r_y) - cos_v * s_z));
        }

        // The formulas above are per radian; STEP parameters are in degrees.
        scale_step_angular_derivatives(d, hu, hv, true, true)?;
        Ok(())
    }

    /// The point at the STEP parameters `uv` (`EvaluateSTEPPoint`:
    /// [`Self::evaluate_step`] without derivatives).
    ///
    /// # Errors
    ///
    /// Those of [`Self::evaluate_step`].
    pub fn evaluate_step_point(&self, uv: Point2) -> Result<Point3> {
        self.evaluate_step(uv, 0, 0)?
            .first()
            .copied()
            .ok_or(SolidError::invalid_input(OP_EVAL_STEP, "empty evaluation"))
    }

    /// The unit surface normal at the NURB parameters `uv` (`EvaluateNormal`): away
    /// from the origin, reversed when [`SurfOfRevolution::swap_uv`] differs from
    /// [`Self::inside_out`].
    ///
    /// # Errors
    ///
    /// Those of the NURB's point evaluation; `SM_ERR` for a point at the origin.
    pub fn evaluate_normal(&self, uv: Point2) -> Result<Vec3> {
        let surf_pt = self.base.base.evaluate_point(uv)?;
        let normal = surf_pt - self.base.position.origin();

        // Note: could just divide by the radius, but that can lose a bit or two of
        // precision.
        let mut normal = normal.unitize()?;

        if self.base.swap_uv != self.inside_out {
            normal = -normal;
        }
        Ok(normal)
    }

    /// The axes `(x, y)` of the whole circle about `center` with axes `x_axis` and `y_axis`,
    /// turned in its plane to start where it crosses this sphere's seam, when the sphere is
    /// closed about its axis and the circle crosses the seam's half plane (not upstream). A
    /// whole circle is one edge from its start round to it, so a start off the seam left a
    /// vertex of its own on the face's rim, besides the two where the circle crosses the
    /// face's seam edge; the sphere's own iso circles start on the seam. Otherwise the axes
    /// as given.
    pub fn seam_start_axes(&self, center: Point3, x_axis: Vec3, y_axis: Vec3) -> (Vec3, Vec3) {
        let unchanged = (x_axis, y_axis);
        if !self.is_closed_u() {
            return unchanged;
        }
        // the seam's half plane: the sphere's axis and the direction of its least sweep angle
        let origin = self.base.position.origin();
        let z_axis = self.base.position.z_axis();
        let u_rad = deg2rad(self.base.anal_uv_domain.min().x);
        let seam = det::cos(u_rad) * self.base.position.x_axis()
            + det::sin(u_rad) * self.base.position.y_axis();
        let normal = seam.cross(z_axis);
        // the circle's points c + r (cos t x + sin t y) on that plane:
        // a cos t + b sin t = -m / r
        let radius_sq = self.radius * self.radius - (center - origin).length_squared();
        if radius_sq <= 0.0 {
            return unchanged;
        }
        let radius = sqrt(radius_sq);
        let (a, b, m) = (
            normal.dot(x_axis),
            normal.dot(y_axis),
            normal.dot(center - origin),
        );
        let reach = det::hypot(a, b) * radius;
        if reach <= m.abs() {
            return unchanged;
        }
        let phase = det::atan2(b, a);
        let spread = det::acos(-m / reach);
        let crossing = [phase - spread, phase + spread].into_iter().find(|&t| {
            let p = center + radius * (det::cos(t) * x_axis + det::sin(t) * y_axis);
            seam.dot(p - origin) > 0.0
        });
        let Some(t) = crossing else {
            return unchanged;
        };
        let (cos_t, sin_t) = (det::cos(t), det::sin(t));
        (
            cos_t * x_axis + sin_t * y_axis,
            cos_t * y_axis - sin_t * x_axis,
        )
    }

    /// Aligns the sphere's STEP UV domain with the intervals finalized by its polar
    /// converter (U) and generator circle (V) against the retained NURB, so
    /// `SmSurfOfRevolution::Test #2/#7` and `SmSphere::Test #1` agree with them.
    pub fn sync_domain_with_converters(&mut self) {
        let d = self.base.anal_uv_domain;
        let mut u_ivl = d.u_interval();
        let mut v_ivl = d.v_interval();

        if let Some(ivl) = self.base.polar_curve().map(Ellipse::step_interval) {
            if ivl.length() > EFF_ZERO && ivl.length() <= 360.0 + EFF_ZERO_DEG {
                u_ivl = ivl;
            }
        }
        if let Some(CurveKind::Ellipse(circle)) = self.base.gen_curve.as_ref().map(Curve::kind) {
            let ivl = circle.step_interval();
            if circle.polar_converter().is_polar_conversion_possible()
                && ivl.length() > EFF_ZERO
                && ivl.length() <= 180.0 + EFF_ZERO_DEG
                && ivl.min() >= -90.0 - EFF_ZERO_DEG
                && ivl.max() <= 90.0 + EFF_ZERO_DEG
            {
                v_ivl = ivl;
            }
        }

        self.base.anal_uv_domain =
            Extent2d::from_bounds(u_ivl.min(), v_ivl.min(), u_ivl.max(), v_ivl.max());
    }

    // ---- closed directions ----------------------------------------------------------

    /// Whether the surface is closed in the NURB direction `surf_param` over
    /// `uv_domain` and its continuity (`IsClosed`): only around the equator (the
    /// longitude direction, NURB v with [`SurfOfRevolution::swap_uv`], else u), when
    /// the STEP domain covers 360 degrees and `uv_domain` is the NURB's domain there;
    /// the continuity is then [`ContinuityType::C1G2`], else
    /// [`ContinuityType::Discontinuous`]. Never for [`SurfParamType::Both`].
    #[must_use]
    pub fn is_closed(
        &self,
        uv_domain: &Extent2d,
        surf_param: SurfParamType,
    ) -> (bool, ContinuityType) {
        // Init output
        let mut continuity = ContinuityType::Discontinuous;

        // A sphere can't be closed in both U and V:
        if surf_param == SurfParamType::Both {
            return (false, continuity);
        }

        // Also, we're not closed in our north-south direction.
        if !self.base.swap_uv && surf_param == SurfParamType::V {
            return (false, continuity);
        }
        if self.base.swap_uv && surf_param == SurfParamType::U {
            return (false, continuity);
        }

        // Ok, here we're checking around our equator. (Either they're asking for U, or
        // we're swapped.) We can't be closed if our analytic domain does not cover a
        // complete circle. The east-west direction is always U in the analytic
        // representation.
        let arc_length_deg_u = self.base.anal_uv_domain.u_interval().length();
        let tol_deg = closed_tol_deg(self.radius);
        if !are_same_to_tol(arc_length_deg_u, 360.0, tol_deg) {
            return (false, continuity);
        }

        // The only thing left to check is that the passed-in domain matches our Nurbs
        // domain, in the direction of interest.
        let nurb_domain = self.base.base.natural_uv_domain();
        let (nurbs_sweep_ivl, given_sweep_ivl) = if surf_param == SurfParamType::U {
            (nurb_domain.u_interval(), uv_domain.u_interval())
        } else {
            (nurb_domain.v_interval(), uv_domain.v_interval())
        };

        let closed_sweep = nurbs_sweep_ivl.is_contained_by(&given_sweep_ivl, 0.0)
            && given_sweep_ivl.is_contained_by(&nurbs_sweep_ivl, 0.0);

        if closed_sweep {
            continuity = ContinuityType::C1G2;
        }
        (closed_sweep, continuity)
    }

    /// Whether all sweep latitude circles are closed: the STEP u interval is 360
    /// degrees long (`IsClosedU`; not [`Self::is_closed`]: it works in the analytic
    /// definition).
    #[must_use]
    pub fn is_closed_u(&self) -> bool {
        let arc_length_deg_u = self.base.anal_uv_domain.u_interval().length();
        let tol_deg = closed_tol_deg(self.radius);
        are_same_to_tol(arc_length_deg_u, 360.0, tol_deg)
    }

    /// Whether all longitude circles run from pole to pole: the STEP v interval is 180
    /// degrees long (`IsClosedV`).
    #[must_use]
    pub fn is_closed_v(&self) -> bool {
        let arc_length_deg_v = self.base.anal_uv_domain.v_interval().length();
        let tol_deg = closed_tol_deg(self.radius);
        are_same_to_tol(arc_length_deg_v, 180.0, tol_deg)
    }

    // ---- point inversion ------------------------------------------------------------

    /// The location [`Self::step_inversion`] gives `point`, read by an intersection
    /// that ignores the status upstream. An inversion that did not answer
    /// (`!STEPInversionAnswered`) is passed on (`SER`, the SolidCraft fork's
    /// tangency-labs/smlib dfc7cb6, WR-662) instead of reading its exterior location.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for the centre of a sphere no larger than `tol`.
    pub fn inversion_location(
        &self,
        anal_domain: &Extent2d,
        point: Point3,
        tol: f64,
    ) -> Result<LocationType> {
        let inv = self.step_inversion(anal_domain, point, tol, None);
        if !inv.answered {
            return Err(SolidError::surface(
                OP_SPHERE_STEP_INV,
                SurfaceFailure::CentreHasNoParameters,
            ));
        }
        Ok(inv.location)
    }

    /// The STEP parameters of `point_on_surf` (dropped onto the sphere along the ray
    /// from the centre), whether it is inside `anal_domain` and this sphere's domain
    /// and its class (`STEPInversion`): [`LocationType::Pole`] within the angular
    /// tolerance of a pole, [`LocationType::USeam`] on the seam of a closed domain,
    /// else [`LocationType::Interior`]; [`LocationType::Exterior`] outside. The
    /// longitude is moved into `anal_domain` when it is periodic within it, and on a
    /// seam with `uv_guess` the upper end when the guess is above the domain's middle.
    /// `d3_tolerance` is the largest allowed distance of the point from the sphere,
    /// else [`SphereStepInversion::on_surface`] is `false` (`SM_ERR`).
    #[must_use]
    pub fn step_inversion(
        &self,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        d3_tolerance: f64,
        uv_guess: Option<Point2>,
    ) -> SphereStepInversion {
        // Sphere locals
        let origin = self.base.position.origin();
        let x_axis = self.base.position.x_axis();
        let y_axis = self.base.position.y_axis();
        let z_axis = self.base.position.z_axis();
        let tol_2d = d3_tolerance * 180.0 / PI / self.radius;
        let closed = (self.base.anal_uv_domain.x_length() - 360.0).abs() < tol_2d;
        let mut on_surf = true;
        let u_domain = Extent1d::from_min_max(
            self.base.anal_uv_domain.min().x,
            self.base.anal_uv_domain.max().x,
        );
        let scaled_zero = EFF_ZERO * (1.0 + origin.max_dimension());

        // get Point-SphereCenter vector
        let mut vec = point_on_surf - origin;
        let length = vec.length();

        // Origin Points are errors (the fork: the centre is off the sphere by its
        // radius, an answer, unless the sphere is no larger than the tolerance)
        if length < scaled_zero {
            return SphereStepInversion {
                uv: Point2::new(0.0, 0.0),
                location: LocationType::Exterior,
                on_surface: false,
                answered: self.radius > d3_tolerance,
            };
        }

        // drop point to Sphere - Remember when Point was not initially on Surface
        vec *= self.radius / length;
        if (length - self.radius).abs() > d3_tolerance {
            on_surf = false;
        }

        // get Object coordinates for the point
        let d_x = vec.dot(x_axis);
        let d_y = vec.dot(y_axis);
        let d_z = vec.dot(z_axis);

        // Not upstream (solidcraft#32271): the latitude from the height against the distance
        // from the axis, not `asin(d_z / radius)`. Within sqrt(radius ulp(radius)) of a pole
        // (1.35e-4 at radius 1e4) the height rounds to the radius, so `asin` gave the pole
        // itself; off the poles the two agree to a few ulps.
        // Get Spherical Coordinates (degrees)
        let d_u = det::atan2(d_y, d_x) * 180.0 / PI; //  dU range:[-180 to 180]
        let d_v = det::atan2(d_z, det::hypot(d_x, d_y)) * 180.0 / PI; //  dV range:[-90 to 90]

        // set output
        let mut uv = Point2::new(d_u, d_v);

        // classify point
        let on_pole = d_v > 90.0 - tol_2d || d_v < -90.0 + tol_2d;
        let on_seam = closed && u_domain.is_value_on_boundary(d_u, tol_2d).0;

        // return error for points off Sphere or outside of domain
        // side effect: move rdAnalUVParameter into crAnalDomain if appropriate [B606]
        let (in_given, moved) = anal_domain.contains_periodic_point(uv, 360.0, 0.0, tol_2d);
        uv = moved;
        let inside = in_given
            && self
                .base
                .anal_uv_domain
                .contains_periodic_point(uv, 360.0, 0.0, tol_2d)
                .0;

        let location = if inside && on_pole {
            LocationType::Pole
        } else if inside && on_seam {
            LocationType::USeam
        } else if inside {
            LocationType::Interior
        } else {
            LocationType::Exterior
        };

        // If a guess was given and we're on the seam, set u-parameter to what's closer
        // to the guess.
        if on_seam {
            if let Some(guess) = uv_guess {
                if guess.x > u_domain.mid() {
                    uv.x = u_domain.max();
                }
            }
        }

        // all done
        SphereStepInversion {
            uv,
            location,
            on_surface: on_surf,
            answered: true,
        }
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]).
impl crate::geom::content::Content for Sphere {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            base,
            radius,
            inside_out,
        } = self;
        d.tag(0x5F);
        base.content(d)?;
        d.f64(*radius);
        d.bool(*inside_out);
        Some(())
    }
}
