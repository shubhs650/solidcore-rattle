// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Spheres (`SmSphere`): a surface of revolution sweeping a circular generator (a
//! meridian from pole to pole) about the axis of its placement, with the STEP
//! evaluation `S(u, v) = O + r (cos v (cos u X + sin u Y) + sin v Z)` (angles in
//! degrees), the conversions between the STEP and NURB parameters, the circular iso
//! curves, the offset sphere, the intersections with planes, spheres and cones, the
//! recognition of a sphere in a B-spline surface and the rebuild of the analytic data
//! from the NURB.
//!
//! Upstream: `source/SMLib/src/SmSphere.cpp`, `source/SMLib/inc/SmSphere.h`.
//!
//! | Rust                                         | Upstream                                     |
//! |----------------------------------------------|----------------------------------------------|
//! | [`Sphere`], [`Sphere::new`], [`SphereOptions`] | `SmSphere`, `SmSphere(crOrigin, crXAxis, crYAxis, crAnalUVDomain, dRadius, ..)` |
//! | [`Sphere::empty`]                            | `SmSphere()`                                 |
//! | `Clone`, [`Sphere::copy`]                    | `SmSphere(const SmSphere&)`, `Copy`          |
//! | `Drop` (implicit)                            | `~SmSphere`                                  |
//! | [`Sphere::approx_eq`]                        | `operator==`                                 |
//! | [`Sphere::create_canonical`]                 | `CreateCanonical`                            |
//! | [`Sphere::make_nurb`]                        | `SmSurfOfRevolution::MakeNurb` on a sphere (virtual iso curves) |
//! | [`Sphere::reparameterize`]                   | `SmSurfOfRevolution::Reparameterize` on a sphere (virtual iso curves) |
//! | [`Sphere::adjust_step_uv_domain`]            | `SmSurfOfRevolution::AdjustSTEPUVDomain` on a sphere (virtual iso curves) |
//! | [`Sphere::trim_with_domain`]                | `SmSurfOfRevolution::TrimWithDomain` on a sphere (virtual conversion and iso curves) |
//! | [`Sphere::global_surface_intersect_with`]     | `GlobalSurfaceIntersect` with the holding `SmSurface` |
//! | [`Sphere::create_offset_surface`]            | `CreateOffsetSurface`                        |
//! | [`Sphere::create_iso_parametric_curve`]      | `CreateIsoParametricCurve`                   |
//! | [`Sphere::convert_uv_from_step_to_nurbs`]    | `ConvertUVFromSTEPToNURBS`                   |
//! | [`Sphere::convert_uv_from_nurbs_to_step`]    | `ConvertUVFromNURBSToSTEP`                   |
//! | [`Sphere::evaluate_step`], [`Sphere::evaluate_step_point`] | `EvaluateSTEP`, `EvaluateSTEPPoint` |
//! | [`Sphere::evaluate_normal`]                  | `EvaluateNormal`                             |
//! | [`Sphere::step_uv_domain`]                   | `GetSTEPUVDomain`                            |
//! | [`Sphere::global_surface_intersect`]         | `GlobalSurfaceIntersect`                     |
//! | [`Sphere::intersect_with_plane`]             | `IntersectWithPlane`                         |
//! | [`Sphere::intersect_with_sphere`]            | `IntersectWithSphere`                        |
//! | [`Sphere::intersect_with_cone`]              | `IntersectWithCone`                          |
//! | [`Sphere::create_trimmed_circle_segments`]   | `CreateTrimmedCircleSegments`                |
//! | [`Sphere::is_nurb_surface_sphere`]           | `IsNurbSurfaceSphere`                        |
//! | [`Sphere::fitted_nurb_surface_sphere`]       | `IsNurbSurfaceSphere` as upstream returns it (the fitted circles' NURB) |
//! | [`Sphere::rebuild_step_from_nurb_parameters`] | `RebuildSTEPFromNURBParameters`             |
//! | [`Sphere::is_closed`], [`Sphere::is_closed_u`], [`Sphere::is_closed_v`] | `IsClosed`, `IsClosedU`, `IsClosedV` |
//! | [`Sphere::step_inversion`]                   | `STEPInversion`                              |
//! | [`Sphere::transform`]                        | `Transform`                                  |
//! | [`Sphere::read_from_db`]                     | `ReadFromDB`                                 |
//! | [`Sphere::max_analytic_domain`]              | `GetMaxAnalyticDomain`                       |
//! | [`Sphere::is_kind_of`], [`Sphere::TYPE`], [`Sphere::type_code`], [`Sphere::type_string`], [`Sphere::class_string`] | `IsKindOf`, `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`Sphere::radius`], [`Sphere::inside_out`]   | `GetRadius`, `GetInsideOut` (inline)         |
//!
//! Deviations:
//! - **Derived class.** `SmSphere` derives from `SmSurfOfRevolution`; the base object
//!   is the [`Sphere::base`] field ([`SurfOfRevolution`]). A [`Surface`] holds it as
//!   [`SurfaceKind::Sphere`], whose dispatch runs the sphere's overrides and the
//!   inherited `SmSurfOfRevolution` / `SmBSplineSurface` bodies on its base. Upstream's
//!   virtual `CreateIsoParametricCurve`, called by the base class's NURB and
//!   polar-converter rebuilds, reaches the sphere override through
//!   [`Sphere::make_nurb`], [`Sphere::reparameterize`],
//!   [`Sphere::adjust_step_uv_domain`] and the private `rebuild_polar_converter`. The sphere
//!   implements [`Revolved`] so the surface of revolution's `IntersectWithSphere` can
//!   take it as its operand.
//! - **Arguments.** Out-params become return values; `SmContext` arguments, the
//!   arguments upstream marks `NotUsed` (`EvaluateSTEP`'s side flags,
//!   `CreateIsoParametricCurve`'s approximation tolerance, `IsClosed`'s tolerance,
//!   `ReadFromDB`'s type) and the `Notify` call of `IsNurbSurfaceSphere` are dropped.
//!   `CreateIsoParametricCurve`'s optional UV iso line is forwarded to the B-spline
//!   surface. The
//!   intersections return [`SurfaceIntersection`] (the null UV curves upstream appends
//!   are `None`) and whether the general intersector is needed; an intersection with
//!   `pOpt3DCurves == NULL` (`SM_ERR` upstream for the plane and the cone) cannot be
//!   asked for. `EvaluateSTEP` entries it does not write are `0`.
//! - **Copies.** The copy constructor copies the radius and the inside-out flag, so
//!   `Clone` does too.
//! - **Statuses.** Calls whose status upstream ignores keep upstream's values, except
//!   that [`SolidError::Unported`] always propagates and a failure whose output
//!   upstream would read uninitialised (a failed iso-curve extraction or evaluation,
//!   a missing generator, NURB or iso-circle output) is returned. A generator that is
//!   not an ellipse, which upstream casts to `SmCircle`, is `InvalidInput`.
//!   `STEPInversion` returns `SM_ERR` after setting its outputs (a point off the
//!   sphere); that is [`SphereStepInversion::on_surface`] `false`, not an error, so the
//!   outputs stay available to the callers that ignore the status.
//!   As the SolidCraft fork's tangency-labs/smlib dfc7cb6 (WR-662), the intersections pass
//!   on an inversion that did not answer ([`SphereStepInversion::answered`]), and
//!   `Surface::step_inversion` returns a point off the sphere as
//!   `SM_ERR_NOT_WITHIN_TOLERANCE`.
//!   `RebuildSTEPFromNURBParameters` returns `FALSE` (`SM_SUCCESS`) when the
//!   constant-u iso curves are not circles; that is `Ok(())` with nothing changed.
//!   `IsNurbSurfaceSphere` returns the status of a failed `SER` call as a `TRUE`
//!   result without sphere; that is the error. The degenerate-curve branches of
//!   `IntersectWithSphere` and `IntersectWithCone` ignore `EvaluatePoint`'s status as
//!   upstream: a failure leaves the default-constructed `SmPoint3d`
//!   ([`Vec3::UNDEF`], assuming the failing call does not write it).
//! - **`GlobalSurfaceIntersect`.** The special cases switch on the other surface's
//!   kind (plane, cone, sphere, surface of revolution); not upstream, a cylinder takes
//!   the cone's case, as the cylinder's own dispatch does with the sphere second; the
//!   fallback `SmSurface::GlobalSurfaceIntersect` runs on the [`Surface`] holding the sphere
//!   ([`Sphere::global_surface_intersect_with`] takes it from the caller;
//!   [`Sphere::global_surface_intersect`] wraps an unowned copy). `DropPointFast`
//!   through [`SurfaceKind::Sphere`] runs the inherited body with the sphere's
//!   `EvaluateSTEPPoint`; [`Sphere::trim_with_domain`] runs the inherited body with
//!   the sphere's `ConvertUVFromNURBSToSTEP` and iso circles, and returns a failed
//!   corner conversion (upstream ignores it and reads the corner it may not have
//!   written).
//! - **Cone intersection.** The cone's iso circle through a point
//!   (`SmCone::CreateIsoCircleFromPoint`) is [`Cone::create_iso_circle_from_point`];
//!   the cone is taken without owner (its zone tolerance finds no face). Not upstream:
//!   where the cone's straight boundary touches the sphere's great circle (one point of
//!   `smgu_LineCoPlanarCircleIntersect`), its circles are `Tangent`, not `Crossing`, as
//!   the general intersector types that contact. Also not upstream: on a sphere closed about
//!   its axis, a whole circle of the cone starts where it crosses the sphere's seam
//!   (`seam_start_axes`), as the sphere's own iso circles do; upstream starts it
//!   at the cone's x axis, which left a vertex of its own on a face's rim.
//! - **Small circles** (WR-79, #396, #2412): `IntersectWithPlane` and
//!   `IntersectWithSphere` return a touching point only when the intersection circle's
//!   own radius is within the tolerance. Upstream returns one whenever the gap to
//!   tangency is, which collapses circles of radius up to about `sqrt(2 R tol)` to a
//!   point a whole radius from them. A circle whose cap lies within the tolerance is
//!   still a touch for a B-rep at that tolerance: `FaceIntersect` makes it one
//!   (`topology::face::p3`). No input-driven recursion.
//! - **Found spheres keep the tested NURB** (WR-493, the SolidCraft fork's
//!   tangency-labs/smlib@7ea6a96): the sphere `IsNurbSurfaceSphere` finds keeps the
//!   tested NURB (`SetFromGwNurb`), its sweep and generator intervals the polar and
//!   generator curves'.
//!   Upstream keeps the NURB made from the fitted circles. The fork also widens the
//!   half-meridian test to `180 + 360 * SM_EFF_ZERO` degrees; that is not taken, since
//!   the angles' rounding (far spheres, below) already covers it and no more.
//! - **Far spheres** (#3131, by default): `IsNurbSurfaceSphere` and
//!   `RebuildSTEPFromNURBParameters` add to their fixed half-meridian tolerances, and
//!   `IsNurbSurfaceSphere` to its generator's STEP interval test, the angles' rounding at
//!   the points' size ([`meridian_rounding`]): upstream's fixed degrees refused a sphere of
//!   radius 2.5 at 1e5 (180 + 6.7e-10 degrees). Near the origin the default half-meridian
//!   test widens from `1e-12` to about `1e-12 + 8e-12` degrees for radius 2.5.
//! - **A patch starting near a pole** (not upstream): `IsNurbSurfaceSphere`,
//!   `RebuildSTEPFromNURBParameters` and the polar converter take the sphere's axis, longitude
//!   start and sweep angles from the parallel at the middle of the patch where the first one is
//!   too narrow for them to hold at the equator (`parallel_is_lost`). Elsewhere the first one,
//!   as upstream.
//! - **Parent calls.** `Transform` finishes in `SmSurfOfRevolution::Transform` (status
//!   ignored), its polar-converter rebuild given the sphere's iso circles as upstream's
//!   virtual call does; `ReadFromDB` reads the parent record with
//!   [`SurfOfRevolution::read_from_db`] into the sphere's base.
pub(crate) use ::solidcore_geometry4::surface::sphere::*;
pub(crate) use ::solidcore_geometry6::surface::sphere::*;
pub(crate) use ::solidcore_geometry8::surface::sphere::*;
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
use crate::surface::surf_of_revolution::{
    iso_circles_both_ways, test_for_iso_circles, IsoCircles, RevolutionIsoCurve, Revolved,
    SurfOfRevolution,
};
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, Surface, SurfaceIntersection, SurfaceKind, TsectCurveType,
    SPHERE_TYPE,
};
use crate::surface::torus::Torus;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`Sphere`] that need more than its own crate has.
pub trait SphereInGeometry9: Sized {
    fn new(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_uv_domain: Extent2d,
        radius: f64,
        opts: SphereOptions,
    ) -> Result<Self>;
    fn create_canonical(k: &Kernel, origin: &Axis2Placement, radius: f64) -> Result<Self>;
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()>;
    fn adjust_step_uv_domain(
        &mut self,
        k: &Kernel,
        new_step_uv_domain: &Extent2d,
    ) -> Result<()>;
    fn trim_with_domain(&mut self, k: &Kernel, new_nurb_uv_domain: &Extent2d) -> Result<()>;
    fn of_support(
        k: &Kernel,
        placement: Axis2Placement,
        radius: f64,
        form: &BSplineSurface,
    ) -> Result<Option<Self>>;
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<Option<Self>>;
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<(Point2, bool)>;
    fn normal_box(&self, k: &Kernel, uv_domain: &Extent2d) -> Result<Extent3d>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        general: impl FnOnce(&Kernel) -> Result<SurfaceIntersection>,
    ) -> Result<SurfaceIntersection>;
    #[allow(clippy::too_many_arguments)]
    fn global_surface_intersect_with_into(
        &self,
        this: Option<&Surface>,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        _use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        _ang_tol_rad: Option<f64>,
        general: impl FnOnce(&Kernel, &mut SurfaceIntersection) -> Result<()>,
        out: &mut SurfaceIntersection,
    ) -> Result<()>;
    fn associate_outputs(k: &Kernel, out: &mut SurfaceIntersection) -> Result<()>;
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_plane_owned(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_sphere(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_sphere_into(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        out: &mut SurfaceIntersection,
    ) -> Result<bool>;
    fn create_trimmed_circle_segments(
        &self,
        k: &Kernel,
        circle_center: Point3,
        circle_x_axis: Vec3,
        circle_y_axis: Vec3,
        circle_ivl: &Extent1d,
        tol_3d: f64,
    ) -> Result<Vec<Curve>>;
    fn intersect_with_cone(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &Cone,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_cone_into(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &Cone,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        out: &mut SurfaceIntersection,
    ) -> Result<bool>;
    fn is_nurb_surface_sphere(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>>;
    fn is_nurb_surface_sphere_on(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&Surface>,
    ) -> Result<Option<Self>>;
    fn fitted_nurb_surface_sphere(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>>;
    fn fit_on(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&Surface>,
    ) -> Result<Option<Self>>;
    fn keep_tested_nurb_on(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&Surface>,
    ) -> Result<Option<Self>>;
    fn rebuild_step_from_nurb_parameters(&mut self, k: &Kernel) -> Result<()>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl SphereInGeometry9 for Sphere {
    /// The sphere centred at `origin` with longitude start `x_axis` and 90 degree
    /// direction `y_axis` over `anal_uv_domain` (longitude by latitude in degrees),
    /// without NURB (constructor). Without `opts.circle_nurb` the generator is the
    /// meridian circle at `origin` in the plane of `x_axis` and `x_axis x y_axis`
    /// over the domain's V interval, inside out with `opts.inside_out`
    /// (`SmCircle::CreateCanonical`); the generator is then not tested for planarity
    /// (it is marked planar).
    ///
    /// # Errors
    ///
    /// Those of the circle (a radius not above `SM_EFF_ZERO`, where upstream
    /// dereferences the null circle) and of [`SurfOfRevolution::new`] for a given
    /// generator.
    fn new(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_uv_domain: Extent2d,
        radius: f64,
        opts: SphereOptions,
    ) -> Result<Self> {
        let base = if let Some(gen) = opts.circle_nurb {
            SurfOfRevolution::new(k, gen, origin, x_axis, y_axis, anal_uv_domain, opts.swap_uv)?
        } else {
            // (the base constructor without generator)
            let mut base = SurfOfRevolution::empty();
            base.planar_generator = true;
            base.position = Axis2Placement::new(origin, x_axis, y_axis);
            base.anal_uv_domain = anal_uv_domain;
            base.swap_uv = opts.swap_uv;
            base.base.set_b_spline_surface_form(
                crate::nurbs::b_spline_surface::BSplineSurfaceForm::SurfOfRevolution,
            );

            // build and store generator curve when needed
            let v_ivl = anal_uv_domain.v_interval();
            let circle = Ellipse::create_canonical_circle(
                k,
                &Axis2Placement::new(origin, x_axis, x_axis.cross(y_axis)),
                radius,
                Some(&v_ivl),
                Some(opts.inside_out),
            )
            .map_err(|e| {
                if e.is_unported_or_cancelled() {
                    e
                } else {
                    Failure::new(OP_NEW, SurfaceFailure::GeneratorNotMade)
                        .caused_by(e)
                        .into_error()
                }
            })?;
            base.gen_curve = Some(Curve::from(circle));
            base
        };

        // (m_bMakeNurbGenCurve = FALSE: the base's default)
        Ok(Self {
            base,
            radius,
            inside_out: opts.inside_out,
        })
    }

    /// The sphere of `origin` (centre, longitude start and 90 degree directions) and
    /// `radius` over `[0, 360] x [-90, 90]` with its NURB made (`CreateCanonical`). A
    /// negative radius makes the inside-out sphere of its absolute value.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a radius whose absolute value is not above `SM_EFF_ZERO` (or NaN)
    /// and when the NURB could not be made; those of [`Self::new`].
    fn create_canonical(k: &Kernel, origin: &Axis2Placement, radius: f64) -> Result<Self> {
        // negative radius -> inside-out sphere of the absolute radius
        let inside_out = radius < 0.0;
        let abs_radius = radius.abs();
        if abs_radius.is_nan() || abs_radius <= EFF_ZERO {
            return Err(SolidError::surface(
                OP_CANONICAL,
                SurfaceFailure::RadiusNotPositive,
            ));
        }

        // set analytic domain = [0 to 360, -90 to 90]
        let anal_uv_domain = Extent2d::from_bounds(0.0, -90.0, 360.0, 90.0);

        // construct step parameterized sphere
        let mut sphere = Self::new(
            k,
            origin.origin(),
            origin.x_axis(),
            origin.y_axis(),
            anal_uv_domain,
            abs_radius,
            SphereOptions {
                swap_uv: false,
                inside_out,
                circle_nurb: None,
            },
        )?;

        // Build NURB; fail cleanly rather than leak a null-NURB object.
        match sphere.make_nurb(k) {
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => {
                return Err(SolidError::surface_nurb_not_made(
                    OP_CANONICAL,
                    SM_ERR,
                    Err(e),
                ))
            }
            Ok(()) => {}
        }
        if sphere.base.base.gw_nurb().is_none() {
            return Err(SolidError::surface(
                OP_CANONICAL,
                SurfaceFailure::Defect {
                    why: "the sphere's make_nurb returned success yet left no NURB, though on \
                          success it sets the NURB of the revolution it builds",
                },
            ));
        }
        Ok(sphere)
    }

    /// Maps the NURB domain onto `trim_domain` without changing the shape
    /// (`SmSurfOfRevolution::Reparameterize`, the NURB made first when missing with
    /// the sphere's iso circles) and rebuilds the generator and the polar converter.
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::reparameterize`].
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()> {
        // (GetOrCreateGwNurbPointer: the virtual MakeNurb when missing, status ignored)
        if self.base.base.nurb.is_none() {
            ignore_status(self.make_nurb(k))?;
        }
        let shape = self.shape();
        self.base
            .reparameterize_using(k, trim_domain, &|s, k, p, t| {
                converter_circle(s, shape, k, p, t)
            })
    }

    /// Sets the STEP domain and rebuilds the NURB and the polar converter
    /// (`SmSurfOfRevolution::AdjustSTEPUVDomain` on a sphere: its virtual `MakeNurb`
    /// and `Reparameterize` make the sphere's iso circles).
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::adjust_step_uv_domain`].
    fn adjust_step_uv_domain(
        &mut self,
        k: &Kernel,
        new_step_uv_domain: &Extent2d,
    ) -> Result<()> {
        let shape = self.shape();
        self.base
            .adjust_step_uv_domain_using(k, new_step_uv_domain, &|s, k, p, t| {
                converter_circle(s, shape, k, p, t)
            })
    }

    /// Trims to the NURB domain `new_nurb_uv_domain` (`SmSurfOfRevolution::TrimWithDomain`
    /// on a sphere): the inherited body with the sphere's `ConvertUVFromNURBSToSTEP` and iso
    /// circles as its virtual calls.
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::trim_with_domain`] and of
    /// [`Self::convert_uv_from_nurbs_to_step`] (upstream ignores that status and
    /// reads the corner it may not have written).
    fn trim_with_domain(&mut self, k: &Kernel, new_nurb_uv_domain: &Extent2d) -> Result<()> {
        let shape = self.shape();
        self.base.trim_with_domain_using(
            k,
            new_nurb_uv_domain,
            &|s, k, uv| convert_uv_from_nurbs_to_step(s, k, uv),
            &|s, k, p, t| converter_circle(s, shape, k, p, t),
        )
    }

    /// Not upstream: the sphere of a support's own numbers (its placement and radius) on its
    /// NURBS form `form`, parametrised as the form is, with nothing fitted to the form: its
    /// conventions are read about the support's axis as a torus's are ([`Torus::conventions_on`],
    /// a sphere being the torus of major radius 0), and the latitudes of its meridian's ends
    /// about its own centre. The recogniser fits both circles of a patch to three points each,
    /// good only to their rounding over the square of the arc: a patch of 1.1 by 1.6 degrees of a
    /// sphere of radius 35.6 came back 1e-11 to 8e-11 off its centre (#31382).
    ///
    /// The result is not proved here (`AnalyticSupport::build` does), nor the frame turned: the
    /// first meridian is taken to be the one on the placement's x axis. `None` where the form
    /// gives no reading.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`], cancellation and a spent work budget from the reading; those of
    /// the meridian, its circle and the sweep converter.
    fn of_support(
        k: &Kernel,
        placement: Axis2Placement,
        radius: f64,
        form: &BSplineSurface,
    ) -> Result<Option<Self>> {
        let read = match Torus::conventions_on(k, &placement, 0.0, radius, form) {
            Ok(Some(read)) => read,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(None) | Err(_) => return Ok(None),
        };
        let domain = form.natural_uv_domain();
        let (across, at) = if read.swap_uv {
            (SurfParamType::V, domain.v_min())
        } else {
            (SurfParamType::U, domain.u_min())
        };
        let generator = form
            .create_iso_parametric_curve(k, across, at, IsoCurveOptions::default())?
            .curve;
        let (centre, x, z) = (placement.origin(), placement.x_axis(), placement.z_axis());
        // (a pole's rounding can fall past the axis)
        let latitude = |t: f64| -> Result<f64> {
            let out = generator.evaluate_point(t)? - centre;
            Ok((det::atan2(out.dot(z), out.dot(x)) * 180.0 / PI).clamp(-90.0, 90.0))
        };
        let interval = generator.natural_interval();
        let (start, end) = (latitude(interval.min())?, latitude(interval.max())?);
        let circle = Ellipse::new_circle(
            k,
            centre,
            x,
            z,
            Extent1d::from_min_max(min2(start, end), max2(start, end)),
            radius,
            &EllipseOptions {
                dim: 3,
                nurb: Some(&generator),
                inside_out: read.inside_out,
            },
        )?;
        let tube = circle.step_interval();
        let mut base = SurfOfRevolution::empty();
        base.planar_generator = true;
        base.position = placement;
        base.anal_uv_domain =
            Extent2d::from_bounds(read.sweep.min(), tube.min(), read.sweep.max(), tube.max());
        base.swap_uv = read.swap_uv;
        base.gen_curve = Some(Curve::from(circle));
        base.base = form.copy();
        let mut sphere = Self {
            base,
            radius,
            inside_out: read.inside_out,
        };
        sphere.rebuild_polar_converter(k)?;
        sphere.sync_domain_with_converters();
        Ok(Some(sphere))
    }

    /// The sphere offset by `signed_offset_distance` along the NURB normal
    /// (`CreateOffsetSurface`): a copy with the radius changed by the distance
    /// (negated with [`SurfOfRevolution::swap_uv`] and with [`Self::inside_out`]), the
    /// generator scaled about the sphere's origin and every NURB control point
    /// scaled from it. `None` when the new radius is below `approx_tol_3d`.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without NURB; `InvalidInput` for a generator that is not
    /// a circle (upstream casts it); those of the control points.
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
        approx_tol_3d: f64,
    ) -> Result<Option<Self>> {
        // When UVs are swapped - reverse orientation of offset
        // When InsideOut       - reverse orientation of offset
        let offset_sign = 1.0
            * (if self.base.swap_uv { -1.0 } else { 1.0 })
            * (if self.inside_out { -1.0 } else { 1.0 });

        // get new radius
        let old_radius = self.radius;
        let new_radius = self.radius + offset_sign * signed_offset_distance;

        // skip building degenerate or negative radius surfaces
        if new_radius < approx_tol_3d {
            return Ok(None);
        }

        // copy the current sphere
        let mut off = self.clone();

        // change the radius
        off.radius = new_radius;

        // scale the NewSphere->GenCurve about current origin
        let origin = self.base.position.origin();
        if off.base.gen_curve.is_some() {
            let scale = new_radius / old_radius;
            let move_vec = (1.0 - scale) * origin;
            let scale_vec = Vec3::new(scale, scale, scale);
            let mut mv = Axis2Placement::IDENTITY;
            mv.translate(move_vec);
            if let Some(gen) = off.base.gen_curve.as_mut() {
                ignore_status(gen.transform(k, &mv, Some(scale_vec)))?;
            }
        }

        // rebuild the underlying Nurb Surface: just move the Nurb Points
        // (GetOrCreateGwNurbPointer: the virtual MakeNurb when missing)
        let mut made = Ok(());
        if off.base.base.nurb.is_none() {
            made = off.make_nurb(k);
            ignore_status(made.clone())?;
        }
        let off_nurb = off.base.base.nurb.as_mut().ok_or_else(|| match made {
            // the copy had no NURB and its make failed: the make's error is the cause
            Err(e) => SolidError::surface_nurb_not_made(OP_OFFSET, SM_ERR_NULL_POINTER, Err(e)),
            Ok(()) => Failure::new(
                OP_OFFSET,
                SurfaceFailure::Defect {
                    why: "the offset sphere's make_nurb returned success yet left no NURB, \
                          though on success it sets the NURB of the revolution it builds",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error(),
        })?;
        let ix = off_nurb.indices();

        // for every m_pNurb Control Point
        for ii in 0..=ix.n {
            for jj in 0..=ix.m {
                // get Control Point Euclidean position
                let cp = off_nurb.cpt_mut(ii, jj)?;
                let euclid = to_euclid(*cp);

                // move the ControlPoint
                let vec = Vec3::new(
                    euclid.x - origin.x,
                    euclid.y - origin.y,
                    euclid.z - origin.z,
                );
                let scale = old_radius / new_radius;
                cp.x = (origin.x + vec.x / scale) * cp.w;
                cp.y = (origin.y + vec.y / scale) * cp.w;
                cp.z = (origin.z + vec.z / scale) * cp.w;
            }
        }
        Ok(Some(off))
    }

    /// The NURB parameters of the STEP parameters `step_uv` (`ConvertUVFromSTEPToNURBS`):
    /// the longitude through the polar converter, the latitude through the generator
    /// circle's conversion, swapped with [`SurfOfRevolution::swap_uv`].
    ///
    /// # Errors
    ///
    /// `InvalidInput` without converter circle (upstream dereferences it) or for a
    /// generator that is not a circle; those of the conversions.
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2> {
        // convert sweep coordinate
        let polar_curve = self.base.polar_curve().ok_or(SolidError::invalid_input(
            OP_CONVERT,
            "polar converter has no curve",
        ))?;
        let (mut nurbs_x, _exact) =
            self.base
                .polar
                .convert_to_nurbs_parameter(k, polar_curve, step_uv.x, 0.0)?;

        // (Sphere GenCurves are centred on 0: the PolarParam is the StepParam)
        let polar_param = step_uv.y;

        // convert GenCurve PolarParam to NurbsParam
        let circle = gen_circle(self.base.gen_curve.as_ref(), OP_CONVERT)?;
        let mut nurbs_y = circle.convert_t_from_step_to_nurbs(k, polar_param)?;

        // m_bSwapUV - Nurb and STEP parameters are swapped
        if self.base.swap_uv {
            core::mem::swap(&mut nurbs_x, &mut nurbs_y);
        }
        Ok(Point2::new(nurbs_x, nurbs_y))
    }

    /// The STEP parameters of the NURB parameters `nurbs_uv` (`ConvertUVFromNURBSToSTEP`):
    /// the sweep parameter through the polar converter, the generator parameter
    /// through the generator circle's conversion.
    ///
    /// # Errors
    ///
    /// `InvalidInput` without converter circle or for a generator that is not a
    /// circle; those of the conversions.
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2> {
        convert_uv_from_nurbs_to_step(&self.base, k, nurbs_uv)
    }

    /// [`Self::convert_uv_from_nurbs_to_step`] with the polar converters' exactness.
    ///
    /// # Errors
    ///
    /// Those of [`Self::convert_uv_from_nurbs_to_step`].
    fn convert_uv_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<(Point2, bool)> {
        convert_uv_from_nurbs_to_step_exact(&self.base, k, nurbs_uv)
    }

    /// The bounding box of the NURB over `uv_domain` (`CalculateBoundingBox`, the
    /// inherited `SmBSplineSurface` override with its default zone-tolerance
    /// expansion). The NURB has no owner, so the expansion finds no face.
    fn normal_box(&self, k: &Kernel, uv_domain: &Extent2d) -> Result<Extent3d> {
        let req = BoundingBoxRequest {
            normal: true,
            expand_by_zone_tol: true,
            ..BoundingBoxRequest::default()
        };
        self.base
            .base
            .calculate_bounding_box(k, uv_domain, &req)?
            .normal
            .ok_or_else(|| {
                Failure::new(
                    OP_PLANE,
                    SurfaceFailure::Defect {
                        why: "the B-spline bounding box routine, asked for the normal box, \
                              returned without one, though it returns every box it is asked for",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })
    }

    /// [`Self::global_surface_intersect`] with the general intersection
    /// (`SmSurface::GlobalSurfaceIntersect` of the [`Surface`] holding this sphere)
    /// supplied by the caller: `general` is called with the kernel when no special
    /// case settles the intersection.
    ///
    /// # Errors
    ///
    /// Those of the special cases and of `general`.
    #[allow(clippy::too_many_arguments)] // upstream's argument list
    fn global_surface_intersect_with(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        ang_tol_rad: Option<f64>,
        general: impl FnOnce(&Kernel) -> Result<SurfaceIntersection>,
    ) -> Result<SurfaceIntersection> {
        let mut out = SurfaceIntersection::default();
        self.global_surface_intersect_with_into(
            None,
            k,
            uv_domain,
            other,
            other_uv_domain,
            use_surface_edges,
            approx_tol_3d,
            ang_tol_rad,
            |k, out| {
                *out = general(k)?;
                Ok(())
            },
            &mut out,
        )?;
        Ok(out)
    }

    /// [`Self::global_surface_intersect_with`] into `out`, with `general` filling it.
    /// On an error `out` keeps what the failing special case appended before it, as
    /// upstream leaves its output arrays. `this` is the surface that holds this sphere,
    /// when there is one: with `other` it decides the contact tolerance of the coaxial
    /// intersection with a surface of revolution (`revolved_contact_tol`, #15049), as that
    /// surface's own dispatch decides it, so the two orders agree.
    #[allow(clippy::too_many_arguments)] // upstream's argument list
    fn global_surface_intersect_with_into(
        &self,
        this: Option<&Surface>,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        _use_surface_edges: [bool; 2],
        approx_tol_3d: Option<f64>,
        _ang_tol_rad: Option<f64>,
        general: impl FnOnce(&Kernel, &mut SurfaceIntersection) -> Result<()>,
        out: &mut SurfaceIntersection,
    ) -> Result<()> {
        // check for special cases
        let mut need_nurb_intersection = true;
        // (each special case resets the outputs on entry)
        *out = SurfaceIntersection::default();
        match other.kind_with_nurb(k)? {
            SurfaceKind::Plane(p) => {
                let (more, found) =
                    self.intersect_with_plane(k, uv_domain, p, other_uv_domain, approx_tol_3d)?;
                need_nurb_intersection = more;
                *out = found;
            }
            // (not upstream: a cylinder too. An SmCylinder is not SmCone_TYPE there and
            // goes to the general intersection, though the cylinder's own dispatch takes
            // this case, so the order of the two surfaces chose the result.)
            SurfaceKind::Cone(c) => {
                need_nurb_intersection = self.intersect_with_cone_into(
                    k,
                    uv_domain,
                    c,
                    other_uv_domain,
                    approx_tol_3d,
                    out,
                )?;
            }
            SurfaceKind::Sphere(o) => {
                need_nurb_intersection = self.intersect_with_sphere_into(
                    k,
                    uv_domain,
                    o,
                    other_uv_domain,
                    approx_tol_3d,
                    out,
                )?;
            }
            SurfaceKind::SurfOfRevolution(o) => {
                // the surface of revolution's first surface is the other one (its UV
                // curves are swapped, also in a partial output)
                let more = o.intersect_with_sphere_into(
                    k,
                    other_uv_domain,
                    self,
                    uv_domain,
                    approx_tol_3d,
                    crate::surface::surf_of_revolution::p3::revolved_contact_tol(
                        k,
                        [this, Some(other)],
                    ),
                    out,
                );
                core::mem::swap(&mut out.surface1_uv_curves, &mut out.surface2_uv_curves);
                need_nurb_intersection = more?;
            }
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::SrfInVolume(_)
            | SurfaceKind::OffsetSurface(_) => {}
        }

        // arrive here with bNeedNurbIntersection == TRUE, then analytic intersections
        // were not found
        if need_nurb_intersection {
            return general(k, out);
        }
        Ok(())
    }

    /// The associated outputs of every 3D curve of `out`: no UV curves, a touching
    /// type for a degenerate curve and a crossing one otherwise, deviation `0`.
    fn associate_outputs(k: &Kernel, out: &mut SurfaceIntersection) -> Result<()> {
        for curve in &out.curves_3d {
            let degenerate = ignored(curve.is_degenerate(k, EFF_ZERO, None))?.unwrap_or(false);
            out.surface1_uv_curves.push(None);
            out.surface2_uv_curves.push(None);
            out.curve_types.push(if degenerate {
                TsectCurveType::Touching
            } else {
                TsectCurveType::Crossing
            });
            out.deviations.push(0.0);
        }
        Ok(())
    }

    /// The intersection of this sphere over `uv_domain` with `plane` over
    /// `other_uv_domain` (`IntersectWithPlane`), and whether the general intersector
    /// is still needed (never: `rbNeedsMoreIntersections` stays `FALSE`). A plane
    /// beyond the radius (within the tolerance) gives nothing, one touching it a
    /// degenerate curve ([`TsectCurveType::Touching`], deviation the gap to the
    /// radius), else the circle trimmed to the sphere's domain and to the plane's
    /// when that is bounded. The tolerance is `approx_tol_3d`, else `SM_EFF_ZERO_SQRT`.
    ///
    /// # Errors
    ///
    /// Those of the bounding boxes, the degenerate curve, the circle trimming and the
    /// plane trim.
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        self.intersect_with_plane_owned(
            k,
            uv_domain,
            plane,
            PlaneOwner::NoFace,
            other_uv_domain,
            approx_tol_3d,
        )
    }

    /// [`Sphere::intersect_with_plane`] with the plane's owner: its box is expanded by
    /// the tolerance of the plane's face (`GetFace()->GetTolerance()`), else by
    /// `SM_ZONE_TOL_3D`.
    ///
    /// # Errors
    ///
    /// Those of [`Sphere::intersect_with_plane`]; [`SolidError::Unported`]
    /// (`SmFace::GetTolerance`) for a plane with a face whose tolerance is not cached.
    fn intersect_with_plane_owned(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        // init output
        let mut out = SurfaceIntersection::default();

        // locals
        let plane_normal = plane.position().z_axis();
        let plane_origin = plane.position().origin();
        let sph_origin = self.base.position.origin();
        let tol = approx_tol_3d.unwrap_or(EFF_ZERO_SQRT);

        // get distance from sphereOrigin to Plane
        let projected = point_project_to_plane(sph_origin, plane_origin, plane_normal);
        let dist_to_plane = sph_origin.distance(projected);

        // skip planes that don't intersect sphere
        if dist_to_plane > self.radius + tol {
            return Ok((false, out));
        }

        // Do a little bounding box computation to see if things really intersect.
        if plane.is_bounded() {
            // get min distance from sphereOrigin to planeBoundingBox
            let (bbox, _) = plane.bounding_boxes(k, other_uv_domain, plane_owner)?;
            let sph_point = Extent3d::from_points(sph_origin, sph_origin);
            let dist = bbox.min_distance(&sph_point);

            // skip trimPlanes that don't intersect the sphere
            if dist > self.radius + tol {
                return Ok((false, out));
            }

            // get shpere bounding box
            let mut bbox2 = self.normal_box(k, uv_domain)?;
            bbox2.expand_absolute(tol);

            // skip planeBox/SphereBox cases that don't intersect
            if bbox2.are_disjoint(&bbox, 0.0) {
                return Ok((false, out));
            }
        }

        // See if we are intersecting at a singularity point: the circle collapses to a
        // point only when its radius sqrt(R^2 - d^2) is within the tolerance (WR-79;
        // upstream compares the gap R - d with the tolerance, which collapses circles
        // of radius up to sqrt(2 R tol))
        let gap = self.radius - dist_to_plane;
        let touching = gap <= 0.0 || gap * (self.radius + dist_to_plane) <= tol * tol;
        if touching {
            // build degenerate curve
            let bsc = BSplineCurve::create_degenerate_curve(3, projected)?;

            // set outputs
            out.curves_3d.push(Curve::from(bsc));
            out.surface1_uv_curves.push(None);
            out.surface2_uv_curves.push(None);
            out.curve_types.push(TsectCurveType::Touching);
            out.deviations.push((dist_to_plane - self.radius).abs());

            // all done
            return Ok((false, out));
        }

        // arrive here when plane intersects sphere in a circle

        // build circle center coordinate system from plane's coordinate system
        let x_axis = plane.position().x_axis();
        let y_axis = plane.position().y_axis();

        // build circle arcs trimmed to Sphere boundary
        let circle_ivl = Extent1d::from_min_max(0.0, 360.0);
        let sphere_curves =
            self.create_trimmed_circle_segments(k, projected, x_axis, y_axis, &circle_ivl, tol)?;

        // trim intersection curves to plane
        for curve in sphere_curves {
            if plane.is_bounded() {
                // trim curves to plane domain (status ignored)
                let trimmed =
                    ignored(plane.trim_curve_to_plane_domain(k, other_uv_domain, &curve, tol))?
                        .unwrap_or_default();

                // add trim curves to output
                out.curves_3d.extend(trimmed);
            } else {
                // add whole curve to output
                out.curves_3d.push(curve);
            }
        }

        // set associated output for each trimmed intersection curve
        Self::associate_outputs(k, &mut out)?;

        // all done
        Ok((false, out))
    }

    /// The intersection of this sphere over `uv_domain` with `other` over
    /// `other_uv_domain` (`IntersectWithSphere`), and whether the general intersector
    /// is needed (for coincident spheres). Spheres apart, nested, with disjoint
    /// bounding boxes or concentric give nothing; touching ones a degenerate curve
    /// ([`TsectCurveType::Touching`], deviation the gap of the touch points), else
    /// the circle trimmed to this sphere and to `other`. The tolerance is
    /// `approx_tol_3d`, else `SM_EFF_ZERO_SQRT`.
    ///
    /// # Errors
    ///
    /// Those of the bounding boxes, the triangle decomposition, the circle trimming and
    /// the degenerate curve.
    fn intersect_with_sphere(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        let mut out = SurfaceIntersection::default();
        let more = self.intersect_with_sphere_into(
            k,
            uv_domain,
            other,
            other_uv_domain,
            approx_tol_3d,
            &mut out,
        )?;
        Ok((more, out))
    }

    /// [`Self::intersect_with_sphere`] into `out` (reset first). On an error `out` keeps
    /// what was appended before it, as upstream leaves its output arrays.
    fn intersect_with_sphere_into(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Self,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        out: &mut SurfaceIntersection,
    ) -> Result<bool> {
        // init output
        *out = SurfaceIntersection::default();

        // select working tolerance
        let tol = approx_tol_3d.unwrap_or(EFF_ZERO_SQRT);

        // locals
        let center = self.base.position.origin();
        let other_center = other.base.position.origin();
        let radius = self.radius;
        let other_radius = other.radius;

        // get center/center gap
        let mut vec = other_center - center;
        let dist = vec.length();

        // Check for no intersections - outside or inside one another
        if dist - tol > radius + other_radius || dist + tol < (radius - other_radius).abs() {
            return Ok(false);
        }

        // check bounding boxes to eliminate candidate intersections
        let bbox1 = self.normal_box(k, uv_domain)?;
        let mut bbox2 = other.normal_box(k, other_uv_domain)?;
        bbox2.expand_absolute(tol);

        // when bounding boxes don't intersect - no intersection
        if bbox1.are_disjoint(&bbox2, 0.0) {
            return Ok(false);
        }

        // check for coincident CenterPoints
        if dist < max2(tol, EFF_ZERO) {
            if (radius - other_radius).abs() < tol {
                // Coincident sphere case. - need 1 sphere surface for every overlapping
                // bit of domain
                return Ok(true);
            }
            // concentric spheres: no intersection case
            return Ok(false);
        }

        // Take care of touching situations: the circle collapses to a point only when
        // its radius h is within the tolerance (WR-79; upstream compares the gaps to
        // tangency with the tolerance): (2 d h)^2 = (d+r1+r2)(r1+r2-d)(d-r1+r2)(d+r1-r2),
        // each factor formed directly so it stays accurate near tangency
        let out_gap = radius + other_radius - dist;
        let in_gap = dist - (radius - other_radius).abs();
        let height4 = (dist + radius + other_radius)
            * out_gap
            * (dist - radius + other_radius)
            * (dist + radius - other_radius);
        let touching = out_gap <= 0.0 || in_gap <= 0.0 || height4 <= 4.0 * tol * tol * dist * dist;
        let touching_inside = in_gap < out_gap;
        if touching {
            let mut sign = 1.0;
            // when touching inside
            if touching_inside {
                // when OtherSphere is larger than thisSphere
                if radius < other_radius {
                    // let Vec run from OtherCenter to ThisCenter
                    vec = -vec;
                }
            } else {
                sign = -1.0;
            }

            // Touching case - return degenerate curve
            let vec = vec.unitize()?;
            let touch_point = center + radius * vec;
            let other_point = other_center + sign * other_radius * vec;
            let distance = touch_point.distance(other_point);
            let bsc = BSplineCurve::create_degenerate_curve(3, touch_point)?;

            // set output
            out.curves_3d.push(Curve::from(bsc));
            out.surface1_uv_curves.push(None);
            out.surface2_uv_curves.push(None);
            out.curve_types.push(TsectCurveType::Touching);
            out.deviations.push(distance);

            // all done
            return Ok(false);
        }

        // arrive here - there may be a circular intersection
        // build and return circle intersection trimmed to spheres

        // get circle size and position relative to 1st Sphere center and gap vector
        let (dist_along_base, _height) = triangle_decomposition(dist, radius, other_radius)?;
        let vec = vec.unitize()?;
        let circle_cent = center + dist_along_base * vec;

        // get orthogonal vectors:
        // let ZAxis = circle normal vector, the vector between sphere centers.
        //     X and Y Axis = any two vectors orthogonal to Z and each other
        let [_z_axis, x_axis, y_axis] = vec.make_unit_ortho_vectors(None)?;

        // build circle arcs trimmed to this Sphere boundary
        let circle_ivl = Extent1d::from_min_max(0.0, 360.0);
        let sphere_curves =
            self.create_trimmed_circle_segments(k, circle_cent, x_axis, y_axis, &circle_ivl, tol)?;

        // trim intersection curves to Other Sphere
        for curve in sphere_curves {
            match curve.kind() {
                // when curve is a circle (the other possibility is a degenerate curve)
                CurveKind::Ellipse(circle) if circle.is_circle() => {
                    // get Curve's analytic interval
                    let step_ivl = circle.step_interval();

                    // make circle segments trimmed to Other Sphere
                    let trimmed = other.create_trimmed_circle_segments(
                        k,
                        circle.position.origin(),
                        circle.position.x_axis(),
                        circle.position.y_axis(),
                        &step_ivl,
                        tol,
                    )?;

                    // add trim curves to output
                    out.curves_3d.extend(trimmed);
                }
                // curve is degenerate
                _ => {
                    // see if degenerateCurvePoint is inside of other surface
                    // (EvaluatePoint's status is ignored: a failure leaves the
                    // default-constructed point)
                    let test_point =
                        ignored(curve.evaluate_point(k, curve.natural_interval().min()))?
                            .unwrap_or(Vec3::UNDEF);
                    let location = if other.is_closed_u() && other.is_closed_v() {
                        // Every point is interior.
                        LocationType::Interior
                    } else {
                        other.inversion_location(
                            &other.base.anal_uv_domain,
                            test_point,
                            EFF_ZERO,
                        )?
                    };

                    // when degenerateCurvePoint is inside of other surface
                    if location != LocationType::Exterior {
                        out.curves_3d.push(curve);
                    }
                }
            }
        }

        // set output
        Self::associate_outputs(k, out)?;

        // all done
        Ok(false)
    }

    /// The trimmed circular arcs of the circle through `circle_center` with axes
    /// `circle_x_axis` and `circle_y_axis` over `circle_ivl` (degrees) that lie within
    /// this sphere's STEP domain (`CreateTrimmedCircleSegments`); the circle is the
    /// intersection of the sphere with the plane of the axes, so its radius follows
    /// from the centre. A circle shorter than the tolerance gives a degenerate curve at
    /// its centre point, tangent contacts degenerate curves at the contact points, a
    /// whole circle inside the domain the circle itself.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a centre beyond the sphere (radius squared below
    /// `-(SM_EFF_ZERO * (1 + radius))`); those of the circles and degenerate curves.
    fn create_trimmed_circle_segments(
        &self,
        k: &Kernel,
        circle_center: Point3,
        circle_x_axis: Vec3,
        circle_y_axis: Vec3,
        circle_ivl: &Extent1d,
        tol_3d: f64,
    ) -> Result<Vec<Curve>> {
        // init output
        let mut curves: Vec<Curve> = Vec::new();

        // circle locals
        let circle_placement = Axis2Placement::new(circle_center, circle_x_axis, circle_y_axis);
        let circle_norm = circle_x_axis.cross(circle_y_axis);
        let circle_off_vec = circle_center - self.base.position.origin();
        let circle_off_dist2 = circle_off_vec.length_squared();
        let circle_radius2 = self.radius * self.radius - circle_off_dist2;
        let circle_radius = sqrt(circle_radius2);
        let scaled_zero = EFF_ZERO * (1.0 + self.radius);
        let circle_min_deg = circle_ivl.min();
        let circle_max_deg = circle_ivl.max();
        let mut circle_open = false;

        // Sphere locals
        let sphere_origin = self.base.position.origin();
        let sphere_x_axis = self.base.position.x_axis();
        let sphere_y_axis = self.base.position.y_axis();
        let sphere_z_axis = self.base.position.z_axis();
        let sphere_closed_u = self.is_closed_u();
        let sphere_closed_v = self.is_closed_v();
        let anal_domain = self.base.anal_uv_domain;

        // check input
        if circle_radius < -scaled_zero {
            return Err(SolidError::invalid_input(
                OP_TRIM,
                "circle centre is beyond the sphere",
            ));
        }

        // handle degenerate circles
        if circle_radius < scaled_zero {
            // Point is contained when sphere is closed or when Point is contained
            // within the trimmed sphere boundary
            let test_point = circle_center + circle_radius * circle_x_axis;
            let is_contained = if sphere_closed_u && sphere_closed_v {
                true
            } else {
                self.inversion_location(&anal_domain, test_point, EFF_ZERO)?
                    != LocationType::Exterior
            };

            // When TestPoint is in Sphere analUVDomain - the curve is inside
            if is_contained {
                // Add 1 degenerate curve to the output
                let new_curve = BSplineCurve::create_degenerate_curve(3, test_point)?;
                curves.push(Curve::from(new_curve));
            }

            // all done
            return Ok(curves);
        }

        // get UVBoundaries
        let min_u = anal_domain.min().x;
        let max_u = anal_domain.max().x;
        let min_v = anal_domain.min().y;
        let max_v = anal_domain.max().y;

        // local array of circle end and intersection point angles
        let mut ang_degs: Vec<f64> = Vec::new();

        // add endPoint Angles when circle is open
        if (360.0 - circle_ivl.length()) * circle_radius > tol_3d {
            ang_degs.push(circle_min_deg);
            ang_degs.push(circle_max_deg);
            circle_open = true;
        }

        // for every boundary - get angles of all boundary/circle intersections
        for ii in 0..4_usize {
            // skip boundaries in closed sphere directions
            if ((ii == 0 || ii == 1) && sphere_closed_v)
                || ((ii == 2 || ii == 3) && sphere_closed_u)
            {
                continue;
            }

            // get angle (radians) for this boundary
            let ang_deg = match ii {
                0 => max_v,
                1 => min_v,
                2 => max_u,
                _ => min_u,
            };
            let ang_rad = ang_deg * PI / 180.0;

            // get circle boundary arc description
            let (center, x, y) = if ii == 0 || ii == 1 {
                // min/max V boundaries - Varying U isoParam Circles
                (
                    sphere_origin + self.radius * sphere_z_axis * det::sin(ang_rad),
                    sphere_x_axis,
                    sphere_y_axis,
                )
            } else {
                // min/max U boundries - Varying V isoParam Circles
                (
                    sphere_origin,
                    det::cos(ang_rad) * sphere_x_axis + det::sin(ang_rad) * sphere_y_axis,
                    sphere_z_axis,
                )
            };

            // get SphereCircle/SphereCircle intersections (status ignored: no
            // intersections)
            let hit = match sphere_circle_sphere_circle_intersect(
                sphere_origin,
                self.radius,
                circle_center, // circ1 - circle being trimmed
                circle_norm,   // circ1
                center,        // circ2 - sphere trim boundary
                x.cross(y),    // circ2
                tol_3d,
            ) {
                Ok(h) => h,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => CurveIntersection::Points(Vec::new()),
            };

            // No need to add angles for coincident cases - trim limits will be found
            // with other boundary/circle intersections
            let CurveIntersection::Points(points) = hit else {
                continue;
            };

            // add every intersection point angle to ordered list
            for p in points {
                // get new circle angle for circle point
                let cir_vec = p - circle_center;
                let d_x = cir_vec.dot(circle_x_axis);
                let d_y = cir_vec.dot(circle_y_axis);
                let angle_deg = det::atan2(d_y, d_x) * 180.0 / PI;

                // accumulate angles
                ang_degs.push(angle_deg);
            }
        }

        // arrive here when circle must be trimmed into 1 or more circular arcs.
        // CircleAngles for all Circle/SphereBoundary intersections are in the array
        // ang_degs.

        // move all angles into given periodic range
        for a in &mut ang_degs {
            if *a < circle_min_deg {
                *a += 360.0;
            } else if *a > circle_max_deg {
                *a -= 360.0;
            }
        }

        // sort the ang_degs values
        shell_sort_double_array(&mut ang_degs);

        // remove duplicate and out of range values from ang_degs
        let at = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.0);
        let mut tgt = 0_usize;
        for ii in 0..ang_degs.len() {
            let cur = at(&ang_degs, ii);

            // skip out of bound values
            if cur < circle_min_deg || cur > circle_max_deg {
                continue;
            }

            // skip repeat values, if prev was within range [my_offset_demo iter 13]
            if ii > 0 {
                let prev = at(&ang_degs, ii - 1);
                if prev >= circle_min_deg && are_same(cur, prev) {
                    continue;
                }
            }

            // copy current value into compressed array
            if let Some(slot) = ang_degs.get_mut(tgt) {
                *slot = cur;
            }
            tgt += 1;
        }

        // set compressed ang_degs array size
        ang_degs.truncate(tgt);
        let ang_count = ang_degs.len();

        // Now ang_degs is sorted and has no duplicate angles.

        // If there are no SphereBoundary/Circle intersections and circle is closed,
        // then the entire circle is either in or out; no splitting is necessary.
        // Note, that's also the case if there is exacatly one intersection. [B194]
        if ang_count == 0 || ang_count == 1 {
            // circle is contained for closed spheres or when any point on the circle is
            // contained within the trimmed sphere boundary
            let is_contained = if sphere_closed_u && sphere_closed_v {
                true
            } else {
                // If not closed, need to check whether the whole circle is in or out.
                // Test one point on the circle.
                let mut test_point = circle_center + circle_radius * circle_x_axis;

                // If there is one intersection, then one point will be on the boundary
                // whether the whole circle is inside or out.  Make sure that the point
                // we select is not the inetersection point.
                if ang_count == 1 {
                    // ang_degs[0] is the intersection.
                    let mut ang = at(&ang_degs, 0) + 42.0; // random...
                    ang = deg2rad(ang);
                    test_point = circle_center
                        + circle_radius
                            * (det::cos(ang) * circle_x_axis + det::sin(ang) * circle_y_axis);
                }

                // Test the point. Tol loosened [B661]
                self.inversion_location(&anal_domain, test_point, EFF_ZERO_PARAM)?
                    != LocationType::Exterior
            };

            // When TestPoint is in Sphere analUVDomain - the curve is inside
            if is_contained {
                // Add 1 full circle to the output
                let new_circle = Ellipse::create_canonical_circle(
                    k,
                    &circle_placement,
                    circle_radius,
                    None,
                    None,
                )?;
                curves.push(Curve::from(new_circle));
            }

            // all done
            return Ok(curves);
        }

        // for every circle segment - classify in/out and make circular arcs as
        // appropriate
        let mut arc_inside = vec![false; ang_count];
        for ii in 0..ang_count {
            // get arc angle limits
            let end_angle = at(&ang_degs, ii);
            let start_angle = if ii == 0 {
                let last = at(&ang_degs, ang_count - 1);
                if last > end_angle {
                    last - 360.0
                } else {
                    last
                }
            } else {
                at(&ang_degs, ii - 1)
            };

            // when circle is open - the first interval is always False
            if ii == 0 && circle_open {
                continue;
            }

            // arc angle (watch out for arcs that span periodic boundary)
            let arc_angle_deg = if end_angle < start_angle {
                end_angle - start_angle + 360.0
            } else {
                end_angle - start_angle
            };

            // get MidArcPoint
            let mid_angle_rad = (start_angle + arc_angle_deg / 2.0) * PI / 180.0;
            let mid_arc_point = circle_center
                + circle_radius
                    * (det::cos(mid_angle_rad) * circle_x_axis
                        + det::sin(mid_angle_rad) * circle_y_axis);

            // when circle arcLength is shorter than tolerance
            if deg2rad(arc_angle_deg) * circle_radius < tol_3d {
                if let Some(slot) = arc_inside.get_mut(ii) {
                    *slot = true;
                }

                // output a degenerate curve at the arcCenter
                let new_bsp = BSplineCurve::create_degenerate_curve(3, mid_arc_point)?;
                curves.push(Curve::from(new_bsp));
            } else {
                // classify nonDegenerate circular arc branch: check arc midPoint to
                // see if arc is inside or outside
                // project the point into Spherical position Coordinates
                let loc = self.inversion_location(&anal_domain, mid_arc_point, tol_3d)?;

                // when test point is on Surface and within domain boundaries
                if loc != LocationType::Exterior {
                    // remember arc is inside
                    if let Some(slot) = arc_inside.get_mut(ii) {
                        *slot = true;
                    }

                    // Add trimmed circular arc to the output
                    let ivl = Extent1d::from_min_max(start_angle, end_angle);
                    let new_circle = Ellipse::create_canonical_circle(
                        k,
                        &circle_placement,
                        circle_radius,
                        Some(&ivl),
                        None,
                    )?;
                    curves.push(Curve::from(new_circle));
                }
                // else remember arc is outside (the default)
            }
        }

        // arrive here - need to add degenerate curves for all tangent intersections

        // for every intersection arcAngle - see if it represents a tangent intersection
        for ii in 0..ang_count {
            // get upper and lower arc inside/outside classifications
            let lower_arc_inside = arc_inside.get(ii).copied().unwrap_or(false);
            let upper_arc_inside = if ii == ang_count - 1 {
                arc_inside.first().copied().unwrap_or(false)
            } else {
                arc_inside.get(ii + 1).copied().unwrap_or(false)
            };

            // skip points attached to inside intervals
            if lower_arc_inside || upper_arc_inside {
                continue;
            }

            // arrive here for all tangent intersection points and tangent/outside
            // OpenCircle endPoints - these last have to be checked

            // get the ArcPoint for this angle
            let arc_ang_rad = at(&ang_degs, ii) * PI / 180.0;
            let arc_point = circle_center
                + circle_radius
                    * (det::cos(arc_ang_rad) * circle_x_axis
                        + det::sin(arc_ang_rad) * circle_y_axis);

            // Actually, check all circle-circle intersections.  There will be some
            // outside of the surface patch.
            // get spherical coordinates for ArcPoint
            let loc = self.inversion_location(&anal_domain, arc_point, tol_3d)?;

            // skip points not within sphere boundaries
            if loc == LocationType::Exterior {
                continue;
            }

            // mark the tangency with a degenerate curve
            let new_bsp = BSplineCurve::create_degenerate_curve(3, arc_point)?;
            curves.push(Curve::from(new_bsp));
        }

        // all done
        Ok(curves)
    }

    /// The intersection of this sphere over `uv_domain` with `cone` over
    /// `other_uv_domain` (`IntersectWithCone`), and whether the general intersector is
    /// needed (when the sphere centre is not on the cone's axis): the circles of the
    /// cone through the points where the cone's straight boundary meets the sphere's
    /// great circle, trimmed to this sphere, `Tangent` where the boundary touches that
    /// circle and `Crossing` where it crosses it. A cone farther than the sphere's reach
    /// (or enclosing it) gives nothing. The tolerance is `approx_tol_3d`, else
    /// `SM_EFF_ZERO_SQRT`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the middle of the cone's boundary is on its axis; those of the
    /// bounding boxes, the cone's evaluations and iso circles, the circle line
    /// intersection and the circle trimming.
    fn intersect_with_cone(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &Cone,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        let mut out = SurfaceIntersection::default();
        let more = self.intersect_with_cone_into(
            k,
            uv_domain,
            cone,
            other_uv_domain,
            approx_tol_3d,
            &mut out,
        )?;
        Ok((more, out))
    }

    /// [`Self::intersect_with_cone`] into `out` (reset first). On an error `out` keeps
    /// what was appended before it, as upstream leaves its output arrays.
    fn intersect_with_cone_into(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        cone: &Cone,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        out: &mut SurfaceIntersection,
    ) -> Result<bool> {
        // init output
        *out = SurfaceIntersection::default();

        // local tolerance
        let tol = approx_tol_3d.unwrap_or(EFF_ZERO_SQRT);

        // The best way to go about solving this problem is to do everything in a plane
        // and then put it back into 3D.
        let sph_cent = self.base.position.origin();
        let cone_pos = cone.rev.position;
        let cone_orig = cone_pos.origin();
        let cone_axis = cone_pos.z_axis();

        // Find the sphere center line/cone axis distance
        let param = line_closest_point(cone_orig, cone_axis, sph_cent);
        let closest_pt = cone_orig + param * cone_axis;
        let dist = closest_pt.distance(sph_cent);

        // Is Sphere too far away for intersetions
        if dist - tol > self.radius + max2(cone.bot_radius(), cone.top_radius()) {
            // Sphere is too far away from cone
            return Ok(false);
        }

        // Is sphere inside of cone and no intersections
        if dist + tol + self.radius < min2(cone.bot_radius(), cone.top_radius()) {
            return Ok(false);
        }

        // If the sphere center is not on the axis of the cone then just use the
        // traditional intersector.
        if dist > tol {
            return Ok(true);
        }

        // eliminate intersections using bounding boxes.
        let bbox1 = self.normal_box(k, uv_domain)?;
        let req = BoundingBoxRequest {
            normal: true,
            expand_by_zone_tol: true,
            ..BoundingBoxRequest::default()
        };
        let mut bbox2 = cone
            .rev
            .base
            .calculate_bounding_box(k, other_uv_domain, &req)?
            .normal
            .ok_or_else(|| {
                Failure::new(
                    OP_CONE,
                    SurfaceFailure::Defect {
                        why: "the B-spline bounding box routine, asked for the cone's normal box, \
                              returned without one, though it returns every box it is asked for",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })?;
        bbox2.expand_absolute(tol);
        if bbox1.are_disjoint(&bbox2, 0.0) {
            return Ok(false);
        }

        // arrive here the sphere is on the center of the axis of the cylinder.  We can
        // compute analytical intersections.

        // Get the line segment that runs along a straight-line boundary of the cone.
        // (This will be the seam, if it's closed.)
        // We will intersect that with the sphere.
        let mut uv = other_uv_domain.evaluate(0.0, 0.0); // Lower-left corner of domain.
        let line_start = cone.evaluate_point(k, uv)?;
        // Upper-left corner of analytical domain:
        uv = if cone.rev.swap_uv {
            other_uv_domain.evaluate(1.0, 0.0)
        } else {
            other_uv_domain.evaluate(0.0, 1.0)
        };
        let line_end = cone.evaluate_point(k, uv)?;
        let line_vec = line_end - line_start;

        // To intersect the cone's line segment with the sphere, since the sphere
        // center is on the cone's axis, we can just intersect the line segment with the
        // great circle of the sphere that is in the plane of the axis and the cone's
        // line segment. Its normal would be the cross product of that on-cone line and
        // the axis -- if it's not parallel (cylinder).  In that case, we could use the
        // vector from any point on the axis to any point on the line segment. So let's
        // just use the vector from the origin to the midpoint of that line segment,
        // which cannot be on the axis. [cf. B304 B194]
        let mid_pt = (line_start + line_end) / 2.0;
        let vec = mid_pt - cone_orig;
        let mut circle_norm = vec.cross(cone_axis);
        let length = circle_norm.length();
        if length < EFF_ZERO {
            return Err(SolidError::surface(
                OP_CONE,
                SurfaceFailure::ConeBoundaryOnAxis,
            )); // Should never happen.
        }
        circle_norm /= length;

        let line_int = line_coplanar_circle_intersect(
            line_start,
            line_vec,
            sph_cent,
            circle_norm,
            self.radius,
            tol,
        )?;
        let tangent = line_int.len() == 1;

        // for every ConeLine/SphereCircle intersection
        for t in line_int {
            // intersection point
            let pnt = line_start + t * line_vec;

            // skip intersections outside of cone upper/lower limits
            if t > 1.0 {
                let distance = line_end.distance(sph_cent);
                if (distance - self.radius).abs() > tol {
                    continue;
                }
                // (adLineInt[i] = 1.0: truncate to start of cylinder; the point is
                // already built)
            } else if t < 0.0 {
                let distance = line_start.distance(sph_cent);
                if (distance - self.radius).abs() > tol {
                    continue;
                }
                // (adLineInt[i] = 0.0: truncate to start of cylinder)
            }

            // build cone circle for intersection point
            let Some(curve) = cone.create_iso_circle_from_point(k, pnt, tol)? else {
                continue;
            };
            match curve.kind() {
                CurveKind::Ellipse(circle) if circle.is_circle() => {
                    // get Curve's analytic interval
                    let step_ivl = circle.step_interval();
                    let circle_position = circle.position;
                    let (x_axis, y_axis) = if step_ivl.min() == 0.0 && step_ivl.max() == 360.0 {
                        self.seam_start_axes(
                            circle_position.origin(),
                            circle_position.x_axis(),
                            circle_position.y_axis(),
                        )
                    } else {
                        (circle_position.x_axis(), circle_position.y_axis())
                    };

                    // trim circle segment to Sphere
                    let trimmed = self.create_trimmed_circle_segments(
                        k,
                        circle_position.origin(),
                        x_axis,
                        y_axis,
                        &step_ivl,
                        tol,
                    )?;

                    // add trim curves to output
                    out.curves_3d.extend(trimmed);
                }
                // curve is degenerate
                _ => {
                    // (EvaluatePoint's status is ignored: a failure leaves the
                    // default-constructed point)
                    let point = ignored(curve.evaluate_point(k, 0.0))?.unwrap_or(Vec3::UNDEF);
                    let scaled_zero = EFF_ZERO * (1.0 + point.max_dimension());

                    // get UV point for Sphere
                    let location =
                        self.inversion_location(&self.base.anal_uv_domain, point, scaled_zero)?;

                    // add degenerate curve to output
                    if location != LocationType::Exterior {
                        out.curves_3d.push(curve);
                    }
                }
            }
        }

        // set associated output for each trimmed intersection curve
        Self::associate_outputs(k, out)?;

        // (not upstream) the line touches the great circle where it has one point on it
        // (`line_coplanar_circle_intersect` merges the two crossings into one there): the
        // cone touches the sphere along the circle through it, a tangent curve
        if tangent {
            for ty in &mut out.curve_types {
                if *ty == TsectCurveType::Crossing {
                    *ty = TsectCurveType::Tangent;
                }
            }
        }

        // all done
        Ok(false)
    }

    /// The sphere with the parameterisation of `test` when `test` is one
    /// (`IsNurbSurfaceSphere`): a rational surface of degree 2 both ways whose
    /// constant-u and constant-v iso curves are circles ([`test_for_iso_circles`] at
    /// `tolerance_scale * ANALYTIC_TOL_SCALE * SM_EFF_ZERO * (1 + |corner points|)`),
    /// those in one direction on parallel planes (not one plane) and those in the
    /// other with a common centre and at most half a turn; its radius above
    /// `SM_EFF_ZERO` and the generator within the poles. The sphere takes the NURB
    /// domain of `test` (through [`Self::reparameterize`]). `None` when `test` is not
    /// a sphere.
    ///
    /// The half turn is tested within `180 + SM_EFF_ZERO` degrees, as upstream, and the
    /// sphere then keeps a copy of `test`'s NURB, its analytic data rebuilt from it
    /// (`SetFromGwNurb`; WR-493: upstream keeps the NURB made from the fitted circles). Not upstream: the half-meridian test, and
    /// the test of the generator's STEP interval against the sphere's (within `SM_EFF_ZERO`
    /// upstream), also allow the angles' rounding at the points' size,
    /// [`meridian_rounding`] of the corner points' size and the circle's radius: `4
    /// gamma_K (1 + |corners| + 2 r) / r` radians (#3131).
    ///
    /// # Errors
    ///
    /// Upstream's `SER` statuses (returned as a `TRUE` result without sphere): those of
    /// the evaluations, the iso-circle tests, the iso curve and the circle, and of the
    /// constructor; `InvalidInput` when an iso-circle output upstream would read is
    /// missing.
    fn is_nurb_surface_sphere(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>> {
        Self::is_nurb_surface_sphere_on(k, test, tolerance_scale, None)
    }

    /// [`Self::is_nurb_surface_sphere`] of the `SmBSplineSurface` part of `this` (not upstream: the
    /// fork's `SmProceduralBlend`): the corner points come from its virtual
    /// `EvaluatePoint`, so a procedural blend's are its definition's. `None` evaluates
    /// `test` itself.
    ///
    /// # Errors
    ///
    /// As [`Self::is_nurb_surface_sphere`].
    fn is_nurb_surface_sphere_on(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&Surface>,
    ) -> Result<Option<Self>> {
        Self::keep_tested_nurb_on(k, test, tolerance_scale, this)
    }

    /// The sphere `IsNurbSurfaceSphere` fits to `test` as upstream returns it: its NURB
    /// the one made from the fitted circles (reparameterised to `test`'s NURB domain),
    /// ~1e-11 off `test`'s, where [`Self::is_nurb_surface_sphere`] keeps `test`'s own
    /// (WR-493). Public only for the goldens' replays of rows against the fitted NURB
    /// (hidden from the docs); the kernel itself does not call it.
    ///
    /// # Errors
    ///
    /// As [`Self::is_nurb_surface_sphere`].
    #[doc(hidden)]
    fn fitted_nurb_surface_sphere(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>> {
        Self::fit_on(k, test, tolerance_scale, None)
    }

    /// [`Self::fitted_nurb_surface_sphere`] with `this` evaluating the corners (as
    /// [`Self::is_nurb_surface_sphere_on`]).
    fn fit_on(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&Surface>,
    ) -> Result<Option<Self>> {
        let corner = |uv| match this {
            Some(s) => s.evaluate_point(k, uv),
            None => test.evaluate_point(uv),
        };
        // no work - not a degree 2 rational surface in both directions
        if test.degree(SurfParamType::U) != 2
            || test.degree(SurfParamType::V) != 2
            || !test.is_rational()
        {
            return Ok(None);
        }

        // evaluate min/max domain points
        let nurb_uv_domain = test.natural_uv_domain();
        let min_pnt = corner(nurb_uv_domain.min())?;
        let max_pnt = corner(nurb_uv_domain.max())?;

        // scale zero value
        let scaled_zero = tolerance_scale
            * ANALYTIC_TOL_SCALE
            * EFF_ZERO
            * (1.0 + min_pnt.max_dimension() + max_pnt.max_dimension());
        let ang_tol = EFF_ZERO_SQRT * tolerance_scale;

        // test the sequences of V Direction (U Constant) and U Direction (V Constant)
        // isoCurves for circularity and parallelism; quit when not a sphere (not upstream:
        // the direction with fewer knots first, #25640)
        let Some((iso_u, iso_v)) = iso_circles_both_ways(k, test, scaled_zero, ang_tol)? else {
            return Ok(None);
        };

        // see if we have a U or a V oriented sphere
        let angles_u = iso_u.angles.unwrap_or(Extent1d::new());
        let angles_v = iso_v.angles.unwrap_or(Extent1d::new());
        // upstream's half-meridian tolerance. The fork (WR-493, tangency-labs/smlib@7ea6a96)
        // widens it to `360 * SM_EFF_ZERO` degrees; the angles' rounding below already
        // covers what that compensated for, and no more (`far_sphere_recognised`).
        let half_meridian_tol = EFF_ZERO;
        // not upstream: the angles' rounding at the points' size (`meridian_rounding`)
        let corners = min_pnt.max_dimension().max(max_pnt.max_dimension());
        let (p, q) = (test.degree(SurfParamType::U), test.degree(SurfParamType::V));
        let rounding =
            |iso: &IsoCircles| meridian_rounding(p, q, corners, iso.radius, iso.end_conditioning);
        let is_sphere_with_swap_uv = iso_u.parallel_planes
            && !iso_u.same_plane // [ 080625 ]
            && iso_v.coaxial_centers
            && angles_v.length() <= 180.0 + half_meridian_tol + rounding(&iso_v);
        let is_sphere_no_swap_uv = iso_v.parallel_planes
            && !iso_v.same_plane // [ 080625 ]
            && iso_u.coaxial_centers
            && angles_u.length() <= 180.0 + half_meridian_tol + rounding(&iso_u);

        // quit when not a properly oriented sphere
        if !is_sphere_with_swap_uv && !is_sphere_no_swap_uv {
            return Ok(None);
        }

        // locals
        let nurb_min_uv = nurb_uv_domain.evaluate(0.0, 0.0);
        let missing = || SolidError::invalid_input(OP_NURB_SPHERE, "iso circle output not written");

        // Get sphere position and parameters
        let (swap_uv, ref_iso, other_iso) = if is_sphere_no_swap_uv {
            (false, &iso_v, &iso_u)
        } else {
            (true, &iso_u, &iso_v)
        };
        let other_frame = other_iso.reference_frame.ok_or_else(missing)?;
        let rad = other_iso.radius.ok_or_else(missing)?;
        let (ref_frame, sweep_ivl) =
            sweep_frame(k, test, swap_uv, ref_iso, (rad, corners), scaled_zero)?
                .ok_or_else(missing)?;

        // don't make negative radius spheres
        if rad <= EFF_ZERO {
            return Ok(None);
        }

        // get sphere orientation and size
        let sphere_origin = other_frame.origin(); // the frame where all circles have common center
        let sphere_x_axis = ref_frame.x_axis(); // the fame where all circles are parallel
        let sphere_y_axis = ref_frame.y_axis();
        let sphere_z_axis = ref_frame.z_axis();

        // Check GenCurve rotation direction, its 'y' axis is either +/- sweepCircle z
        // bInsideOut: TRUE = GenCurve starts at +90 Pole and ends at -90 Pole
        //             FALSE= GenCurve starts at -90 Pole and ends at +90 Pole
        // assumes: OtherFrame is valid for 1st Nurb isoparameter GenCurve
        let minor_orientation = other_frame.z_axis().cross(sphere_x_axis);
        let inside_out = sphere_z_axis.dot(minor_orientation) < 0.0;

        // measure genCurve angles from sphere -Z axis
        let vec_min = min_pnt - sphere_origin;
        let vec_max = max_pnt - sphere_origin;

        // get GenCurve min and max angles measured from Sphere's bottom pole in degrees
        let neg_z_axis = -sphere_z_axis;
        let mut angle_min = ignored(neg_z_axis.angle_between(vec_min))?.unwrap_or(0.0);
        let mut angle_max = ignored(neg_z_axis.angle_between(vec_max))?.unwrap_or(0.0);
        angle_min = 180.0 * angle_min / PI;
        angle_max = 180.0 * angle_max / PI;

        // adjust param range from [Umin_to_UMax, 0_to_180] to [Umin_to_UMax, -90_to_90]
        //  acounting for InsideOut reversals
        let adjust_angle = -90.0;
        let mut step_min = Point2::new(sweep_ivl.min(), min2(angle_min, angle_max) + adjust_angle);
        let mut step_max = Point2::new(sweep_ivl.max(), max2(angle_min, angle_max) + adjust_angle);

        // snap to ends for small tolerances - quit for genCurves that extend beyond the
        // poles
        if step_min.y < -90.0 {
            if step_min.y < -90.0 - EFF_ZERO_SQRT {
                return Ok(None);
            }
            step_min.y = -90.0;
        }
        if step_max.y > 90.0 {
            if step_max.y > 90.0 + EFF_ZERO_SQRT {
                return Ok(None);
            }
            step_max.y = 90.0;
        }

        // define Sphere domain
        let anal_uv_domain = Extent2d::from_bounds(step_min.x, step_min.y, step_max.x, step_max.y);

        // Get GenCurve Isoparameter Curve
        let gen_curve_iso = test.create_iso_parametric_curve(
            k,
            if swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            },
            if swap_uv {
                nurb_min_uv.y
            } else {
                nurb_min_uv.x
            },
            IsoCurveOptions::default(),
        )?;

        let circle = Ellipse::new_circle(
            k,
            sphere_origin,
            sphere_x_axis,
            sphere_z_axis,
            anal_uv_domain.v_interval(),
            rad,
            &EllipseOptions {
                dim: 3,
                nurb: Some(&gen_curve_iso.curve),
                inside_out,
            },
        )?;

        // If pCircle's STEP interval does not match the v-interval of sAnalUVDomain,
        // then the Sphere constructor will complain and the resulting bad surface can
        // lead to crashes.  [B414]
        // (not upstream: its angles to the same rounding as the half meridian's)
        if !circle
            .step_interval()
            .are_equal(&anal_uv_domain.v_interval(), EFF_ZERO + rounding(other_iso))
        {
            // upstream: WARN("Bad result in IsNurbSurfaceSphere(): GenCurve STEP
            // interval does not match sAnalUVDomain VInterval")
            return Ok(None);
        }

        // build a new sphere with given GenCurve to force parameterization
        // compatibility: constant U Curve orientations, constant V Curve centers and
        // radius, and computed domain
        let mut sphere = Self::new(
            k,
            sphere_origin,
            sphere_x_axis,
            sphere_y_axis,
            anal_uv_domain,
            rad,
            SphereOptions {
                swap_uv,
                inside_out,
                circle_nurb: Some(Curve::from(circle)),
            },
        )?;

        // reparameterize the NURB so that AnalyticSurface->NurbDomain ==
        // InputSurface->NurbDomain
        match sphere.reparameterize(k, &test.natural_uv_domain()) {
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(None), // [B414]
            Ok(()) => {}
        }
        Ok(Some(sphere))
    }

    /// [`Self::fitted_nurb_surface_sphere`] of `test` as `this` evaluates its corners
    /// ([`Self::is_nurb_surface_sphere_on`]), then the sphere keeps a copy of `test`'s NURB.
    fn keep_tested_nurb_on(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&Surface>,
    ) -> Result<Option<Self>> {
        let Some(mut sphere) = Self::fit_on(k, test, tolerance_scale, this)? else {
            return Ok(None);
        };
        // not upstream (WR-493; tangency-labs/smlib@7ea6a96): the sphere keeps the NURB
        // tested (SetFromGwNurb, whose rebuild's status is ignored). (`test` has a NURB:
        // without one its degrees are 0 and the fit returned `None`; the error is kept
        // for a NURB-less surface all the same.)
        let nurb = test.gw_nurb().ok_or_else(|| {
            Failure::new(
                OP_NURB_SPHERE,
                SurfaceFailure::Defect {
                    why: "the tested surface has no NURB after the sphere was fitted to it, \
                              though without one its degrees are 0 and the fit's degree test \
                              returns no sphere",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        sphere.base.base.nurb = Some(copy_nurb_surface(nurb)).into();
        sphere.base.base.nurb_is_borrowed = false;
        ignore_status(sphere.rebuild_step_from_nurb_parameters(k))?;
        // (not in the fork) the rebuild takes the sweep interval from one iso circle and
        // the polar curve from another, and the V interval from 3D pole angles while the
        // generator circle's polar setup reads its endpoints in the meridian plane; they
        // can differ beyond the check's 1e-12 on a small or far sphere. Keep the STEP
        // domain aligned with the finalized polar and generator curves.
        sphere.sync_domain_with_converters();

        // (Notify(SM_NO_COPY) copies the test surface's attributes: not modelled)
        Ok(Some(sphere))
    }

    /// Rebuilds the generator, radius, inside-out flag, placement, swap flag, STEP
    /// domain and polar converter from the NURB (`RebuildSTEPFromNURBParameters`): the
    /// NURB must be rational of degree 2 both ways with circular iso curves, those in
    /// one direction on parallel planes and those in the other with a common centre.
    /// Nothing changes when the constant-u iso curves are not circles or the generator
    /// extends beyond the poles.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for another degree or a non-rational NURB, iso circles without the
    /// sphere orientation or a degenerate generator; `InvalidInput` when an iso-circle
    /// output upstream would read is missing; those of the iso-circle tests, the
    /// evaluations, the generator extraction and the circle.
    fn rebuild_step_from_nurb_parameters(&mut self, k: &Kernel) -> Result<()> {
        let srf = &self.base.base;

        // check m_pNurb - a degree 2 rational surface in at least 1 direction
        if srf.degree(SurfParamType::U) != 2
            || srf.degree(SurfParamType::V) != 2
            || !srf.is_rational()
        {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::DegreeAndRationality,
                },
            ));
        }

        // evaluate min/max domain points
        let nurb_uv_domain = srf.natural_uv_domain();
        let nurb_min_point = srf.evaluate_point(nurb_uv_domain.min())?;
        let nurb_max_point = srf.evaluate_point(nurb_uv_domain.max())?;

        // scaled zero value
        let tolerance_scale = 1000.0; // loose because surf is already labeled analytic
        let scaled_zero = tolerance_scale
            * ANALYTIC_TOL_SCALE
            * EFF_ZERO
            * (1.0 + nurb_min_point.max_dimension() + nurb_max_point.max_dimension());
        let ang_tol = EFF_ZERO_SQRT * tolerance_scale;

        // test sequence of V Direction (U Constant) isoCurves for circularity and
        // parallelism
        let iso_u = test_for_iso_circles(k, srf, SurfParamType::U, scaled_zero, ang_tol)?;

        // quit when not a sphere (upstream returns FALSE, i.e. SM_SUCCESS)
        if !iso_u.found_circles {
            return Ok(());
        }

        // test sequence of U Direction (V Constant) isoCurves for circularity and
        // parallelism
        let iso_v = test_for_iso_circles(k, srf, SurfParamType::V, scaled_zero, ang_tol)?;

        // see if we have a U or a V oriented sphere
        // Tol: compensate for using degrees.  [B279]
        // (not upstream: and the angles' rounding at the points' size, `meridian_rounding`)
        let corners = nurb_min_point
            .max_dimension()
            .max(nurb_max_point.max_dimension());
        let (p, q) = (srf.degree(SurfParamType::U), srf.degree(SurfParamType::V));
        let angles_u = iso_u.angles.unwrap_or(Extent1d::new());
        let angles_v = iso_v.angles.unwrap_or(Extent1d::new());
        let is_sphere_with_swap_uv = iso_u.parallel_planes
            && !iso_v.same_plane // [ 080625 ]
            && iso_v.coaxial_centers
            && angles_v.length()
                <= 180.0
                    + 360.0 * EFF_ZERO
                    + meridian_rounding(p, q, corners, iso_v.radius, iso_v.end_conditioning);
        let is_sphere_no_swap_uv = iso_v.parallel_planes
            && !iso_v.same_plane // [ 080625 ]
            && iso_u.coaxial_centers
            && angles_u.length()
                <= 180.0
                    + 360.0 * EFF_ZERO
                    + meridian_rounding(p, q, corners, iso_u.radius, iso_u.end_conditioning);

        // quit when not a properly oriented sphere
        if !is_sphere_with_swap_uv && !is_sphere_no_swap_uv {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::IsoCirclesNotOfKind,
                },
            ));
        }

        // locals
        let nurb_min_uv = nurb_uv_domain.evaluate(0.0, 0.0);
        let missing = || SolidError::invalid_input(OP_REBUILD, "iso circle output not written");

        // Get sphere position and parameters
        let (swap_uv, ref_iso, other_iso) = if is_sphere_no_swap_uv {
            (false, &iso_v, &iso_u)
        } else {
            (true, &iso_u, &iso_v)
        };
        let other_frame = other_iso.reference_frame.ok_or_else(missing)?;
        let rad = other_iso.radius.ok_or_else(missing)?;
        let (ref_frame, sweep_ivl) =
            sweep_frame(k, srf, swap_uv, ref_iso, (rad, corners), scaled_zero)?
                .ok_or_else(missing)?;

        // get sphere orientation and size
        let sphere_origin = other_frame.origin();
        let sphere_x_axis = ref_frame.x_axis();
        let sphere_y_axis = ref_frame.y_axis();
        let sphere_z_axis = ref_frame.z_axis();

        // Check GenCurve rotation direction, its 'y' axis is either +/- sweepCircle z
        // bInsideOut: TRUE = GenCurve starts at +90 Pole and ends at -90 Pole
        //             FALSE= GenCurve starts at -90 Pole and ends at +90 Pole
        // assumes: OterhFrame is valid for 1st Nurb isoparameter GenCurve
        let minor_orientation = other_frame.z_axis().cross(sphere_x_axis);
        let inside_out = sphere_z_axis.dot(minor_orientation) < 0.0;

        // measure genCurve angles from sphere -Z axis
        let vec_min = nurb_min_point - sphere_origin;
        let vec_max = nurb_max_point - sphere_origin;

        let neg_z_axis = -sphere_z_axis;
        let mut angle_min = ignored(neg_z_axis.angle_between(vec_min))?.unwrap_or(0.0);
        let mut angle_max = ignored(neg_z_axis.angle_between(vec_max))?.unwrap_or(0.0);
        angle_min = 180.0 * angle_min / PI;
        angle_max = 180.0 * angle_max / PI;

        // adjust param range from [Umin_to_UMax, 0_to_180] to [Umin_to_UMax, -90_to_90]
        //  acounting for InsideOut reversals
        let adjust_angle = -90.0;
        let mut step_min = Point2::new(sweep_ivl.min(), min2(angle_min, angle_max) + adjust_angle);
        let mut step_max = Point2::new(sweep_ivl.max(), max2(angle_min, angle_max) + adjust_angle);

        // snap to ends for small tolerances - quit for genCurves that extend beyond the
        // poles (upstream returns FALSE, i.e. SM_SUCCESS)
        if step_min.y < -90.0 {
            if step_min.y < -90.0 - EFF_ZERO_SQRT {
                return Ok(());
            }
            step_min.y = -90.0;
        }
        if step_max.y > 90.0 {
            if step_max.y > 90.0 + EFF_ZERO_SQRT {
                return Ok(());
            }
            step_max.y = 90.0;
        }

        // define Sphere domain
        let anal_uv_domain = Extent2d::from_bounds(step_min.x, step_min.y, step_max.x, step_max.y);

        // Get GenCurve Isoparameter Curve
        let gen_curve_iso = srf.create_iso_parametric_curve(
            k,
            if swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            },
            if swap_uv {
                nurb_min_uv.y
            } else {
                nurb_min_uv.x
            },
            IsoCurveOptions::default(),
        )?;
        let circle = Ellipse::new_circle(
            k,
            sphere_origin,
            sphere_x_axis,
            sphere_z_axis,
            anal_uv_domain.v_interval(),
            rad,
            &EllipseOptions {
                dim: 3,
                nurb: Some(&gen_curve_iso.curve),
                inside_out,
            },
        )?;

        // no work - GenCurve is degenerate
        if circle.is_degenerate(scaled_zero) {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::GeneratorDegenerate,
                },
            ));
        }

        // set m_pGenCurve
        self.base.gen_curve = Some(Curve::from(circle));

        // set Analytic parameters
        self.radius = rad;
        self.inside_out = inside_out;
        self.base.planar_generator = true;
        let _ = self
            .base
            .position
            .set_canonical(sphere_origin, sphere_x_axis, sphere_y_axis);
        self.base.swap_uv = swap_uv;
        self.base.anal_uv_domain = anal_uv_domain;

        // Set PolarConverter from Nurb midPoint rotation isoParamCurve (status ignored)
        ignore_status(self.rebuild_polar_converter(k))?;
        self.sync_domain_with_converters();
        Ok(())
    }

    /// Scales the radius by the optional uniform `scale`, then transforms the surface of
    /// revolution (`Transform`). The identity placement with no or unit scale changes
    /// nothing.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a non-uniform scale or one below `SM_EFF_ZERO`;
    /// [`SolidError::Unported`] from `SmSurfOfRevolution::Transform` (whose other
    /// statuses upstream ignores), after the radius is scaled.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_notifying(k, rotate_n_move, scale, &mut |_| Ok(()))
    }

    /// Reads a sphere record (`ReadFromDB`): the radius and the inside-out flag (one
    /// per line in ASCII files), then the surface of revolution record. Unreadable
    /// ASCII values keep their defaults.
    ///
    /// # Errors
    ///
    /// A failed binary read; those of the surface of revolution record
    /// ([`SurfOfRevolution::read_from_db`]).
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // init output object
        let mut sphere = Self::empty();

        if db.file_type() == FileType::Ascii {
            if let Some(s) = db.in_stream_mut() {
                extract(s, &mut sphere.radius);
            }
            db.go_to_next_line();
            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_int) {
                sphere.inside_out = v != 0;
            }
            db.go_to_next_line();
        } else {
            sphere.radius = db.read_double()?;
            sphere.inside_out = db.read_boolean()? != 0;
        }

        // read the parent object
        sphere.base = SurfOfRevolution::read_from_db(k, db, version)?;

        // all done
        Ok(sphere)
    }
}

/// The sphere is a surface of revolution (the other operand of the intersections).
impl Revolved for Sphere {
    fn as_surf_of_revolution(&self) -> &SurfOfRevolution {
        &self.base
    }

    fn convert_domain_from_nurbs_to_step(
        &self,
        k: &Kernel,
        nurb_domain: &Extent2d,
    ) -> Result<Extent2d> {
        convert_domain_from_nurbs_to_step_with(nurb_domain, |uv| {
            self.convert_uv_from_nurbs_to_step(k, uv)
        })
    }
}

/// The frame and the sweep angles (degrees) a sphere is read with from `srf`: those of `first`,
/// the first parallel that is not degenerate. Not upstream: where that one is too narrow for
/// them ([`parallel_is_lost`]), those of the parallel at the middle of the parameter range,
/// which has at least half the radius of the widest one at the ends and starts on the same
/// meridian. `None` when `first` has no frame. `(radius, corners)` are the sphere's radius and
/// its corners' largest coordinate.
fn sweep_frame(
    k: &Kernel,
    srf: &BSplineSurface,
    swap_uv: bool,
    first: &IsoCircles,
    (radius, corners): (f64, f64),
    tol_3d: f64,
) -> Result<Option<(Axis2Placement, Extent1d)>> {
    let (Some(frame), Some(angles), Some(near)) =
        (first.reference_frame, first.angles, first.radius)
    else {
        return Ok(None);
    };
    if parallel_is_lost(near, radius, corners + radius) {
        let middle = srf.natural_uv_domain().evaluate(0.5, 0.5);
        let (direction, at) = if swap_uv {
            (SurfParamType::U, middle.x)
        } else {
            (SurfParamType::V, middle.y)
        };
        let iso = srf.create_iso_parametric_curve(k, direction, at, IsoCurveOptions::default())?;
        if let Some((wide, r, start, end)) = Curve::from(iso.curve).is_arc(k, 5, tol_3d)? {
            if r > near {
                return Ok(Some((wide, Extent1d::from_min_max(start, end))));
            }
        }
    }
    Ok(Some((frame, angles)))
}

/// The body of `ConvertUVFromNURBSToSTEP` on the surface of revolution `base` of a
/// sphere (the trim's `UpdateAnalyticalDomain` reaches it through its base).
fn convert_uv_from_nurbs_to_step(
    base: &SurfOfRevolution,
    k: &Kernel,
    nurbs_uv: Point2,
) -> Result<Point2> {
    Ok(convert_uv_from_nurbs_to_step_exact(base, k, nurbs_uv)?.0)
}

/// [`convert_uv_from_nurbs_to_step`] with the polar converters' exactness: `false` where
/// the sweep or generator angle is not a closed form's.
fn convert_uv_from_nurbs_to_step_exact(
    base: &SurfOfRevolution,
    k: &Kernel,
    nurbs_uv: Point2,
) -> Result<(Point2, bool)> {
    // m_bSwapUV - Nurb and STEP parameters are swapped
    let nurb_uv = if base.swap_uv {
        Point2::new(nurbs_uv.y, nurbs_uv.x)
    } else {
        nurbs_uv
    };

    // convert sweep coordinate
    let polar_curve = base.polar_curve().ok_or(SolidError::invalid_input(
        OP_CONVERT,
        "polar converter has no curve",
    ))?;
    let (step_x, exact_x) = base
        .polar
        .convert_to_polar_parameter(k, polar_curve, nurb_uv.x)?;

    // convert genCurve NurbParam to PolarParam
    let circle = gen_circle(base.gen_curve.as_ref(), OP_CONVERT)?;
    let (polar_param, exact_y) = circle.convert_t_from_nurbs_to_step_exact(k, nurb_uv.y)?;
    Ok((Point2::new(step_x, polar_param), exact_x && exact_y))
}
