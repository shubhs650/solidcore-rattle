// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmCone` / `SmCylinder`, part 1: the cone object ([`Cone`], a surface of revolution
//! of a line) with its constructors, `CreateCanonical`, equality, the iso-parametric
//! curves (lines and circles), the STEP / NURB parameter conversions, NURB and STEP
//! evaluation, the apex and height queries, STEP inversion, transform and database
//! input, and the curve coincidence test of the cone intersector
//! ([`total_coincidence_checker`]).
//!
//! Upstream: `source/SMLib/src/SmCone.cpp`, `source/SMLib/inc/SmCone.h`,
//! `source/SMLib/src/SmCylinder.cpp`, `source/SMLib/inc/SmCylinder.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`Cone`]                                          | `SmCone`, `SmCylinder` (with [`Cone::is_cylinder_class`]) |
//! | [`Cone::empty`]                                   | `SmCone()`, `SmCylinder()`                       |
//! | [`Cone::new_unbounded`]                           | `SmCone(Origin, XAxis, YAxis, BotRadius, SemiAngleDeg, bSwapUV, bInsideOut)` |
//! | [`Cone::new_bounded`]                             | `SmCone(Origin, XAxis, YAxis, BotRadius, TopRadius, StartAngle, EndAngle, Height, bSwapUV, bInsideOut, bMakeNurbGenCurve)` |
//! | [`Cone::new_cylinder_unbounded`], [`Cone::new_cylinder_bounded`] | the two `SmCylinder` constructors  |
//! | `Clone`                                           | copy constructors, `Copy` (both classes)         |
//! | `Drop` (implicit)                                 | `~SmCone`, `~SmCylinder`                         |
//! | [`Cone::approx_eq`]                               | `operator==` (both classes)                      |
//! | [`Cone::create_canonical_with_semi_angle`], [`Cone::create_canonical`] | `CreateCanonical` (both overloads) |
//! | [`Cone::create_canonical_cylinder`]               | `SmCylinder::CreateCanonical`                    |
//! | [`Cone::make_nurb`]                               | `SmSurfOfRevolution::MakeNurb` (inherited; its polar converter rebuild calls the cone's iso curves) |
//! | [`Cone::adjust_step_uv_domain`]                   | `AdjustSTEPUVDomain`                             |
//! | [`Cone::apex`], [`Apex`]                          | `GetApex`                                        |
//! | [`Cone::canonical`], [`ConeCanonical`]            | `GetCanonical`                                   |
//! | [`Cone::create_iso_parametric_curve`]             | `CreateIsoParametricCurve`                       |
//! | [`Cone::create_iso_circle_from_point`]            | `CreateIsoCircleFromPoint`                       |
//! | [`Cone::convert_uv_from_step_to_nurbs`], [`Cone::convert_uv_from_nurbs_to_step`] | `ConvertUVFromSTEPToNURBS`, `ConvertUVFromNURBSToSTEP` |
//! | [`Cone::evaluate`], [`Cone::evaluate_point`]      | `Evaluate`, `EvaluatePoint`                      |
//! | [`Cone::evaluate_step`], [`Cone::evaluate_step_point`] | `EvaluateSTEP`, `EvaluateSTEPPoint`         |
//! | [`Cone::height`]                                  | `GetHeight`                                      |
//! | [`Cone::step_linear_param_extent`]                | `GetSTEPLinearParamExtent`                       |
//! | [`Cone::max_analytic_domain`]                     | `GetMaxAnalyticDomain` (both classes)            |
//! | [`Cone::step_inversion`], [`ConeStepInversion`]   | `STEPInversion` (with `SmSurfOfRevolution::STEPInversion`, co-ported) |
//! | [`Cone::step_inversion_unbounded`]                | none (#2578: `STEPInversion` without the domain) |
//! | [`Cone::positive_point`], [`PositivePoint`]       | `GetPositivePoint`                               |
//! | [`Cone::transform`]                               | `Transform`                                      |
//! | [`Cone::read_from_db`]                            | `ReadFromDB` (both classes)                      |
//! | [`Cone::is_kind_of`], [`Cone::type_code`], [`Cone::type_string`], [`Cone::class_string`] | `IsKindOf`, `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`, both classes) |
//! | [`Cone::radius`], [`Cone::bot_radius`], [`Cone::top_radius`], [`Cone::bot_height`], [`Cone::top_height`] | `GetRadius`, `GetBotRadius`, `GetTopRadius`, `GetBotHeight`, `GetTopHeight` (inline) |
//! | [`Cone::is_cylinder`], [`Cone::inside_out`], [`Cone::base_radius`], [`Cone::semi_angle_deg`] | `IsCylinder` (both classes), `GetInsideOut` (inline), the members |
//! | [`total_coincidence_checker`], [`Coincidence`]    | `sm_TotalCoincidenceChecker` (static)            |
//!
//! Deviations:
//! - **Derived classes.** `SmCone` derives from `SmSurfOfRevolution`; the base object
//!   is the [`Cone::rev`] field. `SmCylinder` adds no data: it is a [`Cone`] with
//!   [`Cone::is_cylinder_class`] set (its type, `IsCylinder` and
//!   `GetMaxAnalyticDomain` differ). The cone joins
//!   [`crate::surface::surface::SurfaceKind`] with the units porting the remaining
//!   `SmSurfOfRevolution` overrides (`surface.surf_of_revolution_p2`, `_p3`).
//! - **Virtual calls into the cone.** The inherited `MakeNurb` rebuilds the polar
//!   converter through the virtual `CreateIsoParametricCurve`; [`Cone::make_nurb`]
//!   runs it with the cone's override. The unbounded constructor's generator line has
//!   the cone as owner when its interval is adjusted: the line's `MakeNurb` then asks
//!   the cone for its generator-direction NURB interval, which makes the cone's NURB
//!   (`GetOrCreateGwNurbPointer`) and reparameterises the line to it; the constructor
//!   does these steps explicitly.
//! - **Generator.** The cone's generator is always an `SmLine` here (constructors);
//!   `GetApex`, `STEPInversion` and `GetMaxAnalyticDomain` dispatch on the curve kind.
//!   The `SmSurfOfRevolution` constructor runs with a `NULL` generator, so the
//!   generator is never tested for planarity (`m_bPlanarGenerator` stays `TRUE`).
//! - **`SmSurfOfRevolution::STEPInversion`** (unit `surface.surf_of_revolution_p2`) is
//!   co-ported for the planar generator every cone has; its other branch returns
//!   [`SolidError::Unported`].
//! - **Statuses.** Out-params become return values; `SmContext` arguments and the
//!   arguments upstream marks `NotUsed` are dropped. Calls whose status upstream
//!   ignores keep upstream's values, except that [`SolidError::Unported`] always
//!   propagates and a failure whose output upstream would read uninitialised (a failed
//!   point evaluation in `CreateIsoParametricCurve`) is returned. `GetApex` of a cylinder and
//!   `STEPInversion` of a point outside the sweep return `SM_ERR` upstream with their
//!   outputs set (callers use them): here they return the outputs ([`Apex::is_cylinder`],
//!   [`ConeStepInversion::inside`]). `Evaluate` and `EvaluateSTEP` entries upstream
//!   does not write are `0`. `ConvertUVFromSTEPToNURBS` without polar curve (upstream
//!   dereferences `NULL`) is `InvalidInput`. The unbounded constructor propagates an
//!   error from `GetApex` (upstream ignores its status and then reads an
//!   uninitialised `dApexParam`); a cylinder's apex is not an error here.
//!   `GetHeight` ignores point-evaluation errors and retains `Vec3::UNDEF` for an
//!   unwritten point (the initialized default `SmPoint3d`), including zero height
//!   when both conversions fail because the polar curve is missing.
//!   [`Cone::apex`] propagates an error from the generator's STEP inversion of the
//!   apex, whereas `GetPositivePoint` and `STEPInversion` upstream ignore `GetApex`'s
//!   status and still use the apex point it wrote. This differs only for a generator
//!   whose inversion fails (e.g. a `MakeNurb` B-spline generator); no difftest case
//!   reaches it.
//!   `CreateIsoCircleFromPoint` returns the error of `ConvertUVFromSTEPToNURBS`
//!   (upstream ignores it and reads what a failed polar conversion wrote, or an unset
//!   value).
//! - **`CreateIsoCircleFromPoint` (WR-704).** The circle's STEP height is the point's
//!   projection onto the axis clamped to the height interval, with no inversion (the
//!   SolidCraft fork's 1279539). Upstream inverts the point moved onto the cone at that
//!   height, which past an apex end lands on the far nappe and fails.
//! - **Unbounded cones (WR-713).** The unbounded constructor rotates the generator for
//!   every cone that is no cylinder (upstream: for a semi-angle above `SM_EFF_ZERO`
//!   radians only), a cone of negative semi-angle runs from `-SM_INFINITE_PARAMETER` up
//!   to its apex, and an apex beyond `SM_INFINITE_PARAMETER` leaves that end at the
//!   infinite parameter (upstream runs out to it, up to 1e14 radii away). The parameter conversions map an inside-out unbounded cone's height
//!   linearly onto its NURB's reversed interval, as for a bounded cone, where upstream
//!   negates it. Upstream's unbounded cones are then parameterised unlike their NURB.
//!   A semi-angle outside `(-90, 90)` is taken modulo 180 into it (the same tangent and
//!   generator line; upstream kept it, and ran the domain on the nappe without the base
//!   circle); 90 modulo 180 (a plane), non-finite numbers and axes with no frame are
//!   refused.
//! - **`STEPInversion` out of bounds.** Upstream's `const` `STEPInversion` calls
//!   `m_pGenCurve->SetOutOfBoundsEnabled(TRUE)`, changing the generator for good; here
//!   the inversion turns it on in a clone of the generator. Results are the same:
//!   [`Cone::set_out_of_bounds_enabled`] already propagates the flag to the generator.
//! - **ASCII `ReadFromDB`.** A failed numeric extraction leaves the field at its
//!   initial value (`UNDEF_DOUBLE` for the radius and semi-angle); C++11 `>>` stores `0`.
//!   The record then fails anyway: the surface of revolution record that follows
//!   cannot be read from the failed stream.
//! - **`sm_TotalCoincidenceChecker`** returns `FALSE` (`0`, not `SM_SUCCESS`) for two
//!   lines that are not coincident: that is the `SmStatus` 0 error here.
//! - **Unported callees.** `AdjustSTEPUVDomain` past its radius checks calls
//!   `SmSurfOfRevolution::AdjustSTEPUVDomain` (unit `surface.surf_of_revolution_p2`):
//!   [`SolidError::Unported`]. `Transform` finishes in `SmSurfOfRevolution::Transform`
//!   (its polar-converter rebuild given the cone's iso curves, as upstream's virtual
//!   call does) and `ReadFromDB` in [`SurfOfRevolution::read_from_db`].
//! - **NURB.** The queries expect the NURB made ([`Cone::make_nurb`], as the
//!   `CreateCanonical` functions do); upstream's `GetNaturalUVDomain` makes a missing
//!   one through the `const` object. A bare cone's domain is then `[0, 0] x [0, 0]`;
//!   a cone in a [`crate::surface::surface::Surface`] makes it and keeps it there
//!   (`Surface::kind_with_nurb`, `Surface::natural_uv_domain_with_nurb`), as upstream.
//! - **`CreateCanonical` argument handling (`WR-63`).**
//!   [`Cone::create_canonical_with_semi_angle`] with `Some(height)` passes `(inside_out,
//!   false)` for `(inside_out, make_nurb_gen_curve)` to [`Cone::new_bounded`], as the
//!   bounded two-radius overload does; upstream passes `(false, inside_out)`
//!   (`SmCone.cpp:341-348`), dropping an inside-out request. [`Cone::create_canonical`]
//!   with `height <= 0.0` builds the infinite cone of [`Cone::new_unbounded`] with
//!   `top_radius` as the semi-angle in degrees, as upstream (`SmCone.cpp:392-400`, the
//!   header's "0 = make infinite cone").
//! - **Debug code.** The `SM_DEBUG_CODE` checks and drawing are omitted.
pub(crate) use ::solidcore_geometry4::surface::cone::p1::*;
pub(crate) use ::solidcore_geometry6::surface::cone::p1::*;
pub(crate) use ::solidcore_geometry8::surface::cone::p1::*;
use crate::methods::*;

use crate::curve::curve::p2::{CIRCLE_TYPE, LINE_TYPE};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{approx_tol3d, are_same, are_same_to_tol, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::surf_of_revolution::p1::gen_max_analytic_domain;
use crate::surface::surf_of_revolution::{RevolutionIsoCurve, SurfOfRevolution};
use crate::surface::surface::p2::{scale_step_angular_derivatives, CONE_TYPE, CYLINDER_TYPE};
use crate::topology::database_io::{DatabaseReader, FileType};

use crate::error::surface::SurfaceFailure;

/// Methods of [`Cone`] that need more than its own crate has.
pub trait ConeInGeometry9Part2: Sized {
    fn new_unbounded(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        base_radius: f64,
        semi_angle_deg: f64,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self>;
    fn adjust_gen_line_with_owner(&mut self, k: &Kernel, ivl: &Extent1d) -> Result<()>;
    fn new_cylinder_unbounded(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        radius: f64,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self>;
    fn finish_canonical(self, k: &Kernel, operation: &'static str) -> Result<Self>;
    fn create_canonical_with_semi_angle(
        k: &Kernel,
        origin: &Axis2Placement,
        bot_radius: f64,
        semi_angle_deg: f64,
        height: Option<f64>,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self>;
    fn create_canonical(
        k: &Kernel,
        origin: &Axis2Placement,
        bot_radius: f64,
        top_radius: f64,
        height: f64,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self>;
    #[allow(clippy::too_many_arguments)]
    fn create_canonical_over(
        k: &Kernel,
        origin: &Axis2Placement,
        bot_radius: f64,
        top_radius: f64,
        height: f64,
        sweep: (f64, f64),
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self>;
    fn create_canonical_cylinder(
        k: &Kernel,
        origin: &Axis2Placement,
        radius: f64,
    ) -> Result<Self>;
    fn create_canonical_cylinder_from_written_frame(
        k: &Kernel,
        placement: &Axis2Placement,
        radius: f64,
    ) -> Result<Self>;
    fn create_canonical_bounded_cylinder(
        k: &Kernel,
        origin: &Axis2Placement,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        height: f64,
    ) -> Result<Self>;
    fn adjust_step_uv_domain(
        &mut self,
        k: &Kernel,
        new_step_uv_domain: &Extent2d,
    ) -> Result<()>;
    fn height(&self, k: &Kernel) -> Result<f64>;
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d>;
    fn create_iso_circle_from_point(
        &self,
        k: &Kernel,
        reference_point: Point3,
        tol_3d: f64,
    ) -> Result<Option<Curve>>;
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2>;
    fn step_inversion(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<ConeStepInversion>;
    fn step_parameters_built_on(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
    ) -> Result<Option<ConeStepInversion>>;
    fn step_inversion_unbounded(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
    ) -> Result<(Point2, LocationType)>;
    fn step_inversion_unbounded_domain(&self, k: &Kernel) -> Result<Extent2d>;
    fn rev_step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<ConeStepInversion>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        opt_scale: Option<Vec3>,
    ) -> Result<()>;
    fn read_from_db(
        k: &Kernel,
        db: &mut DatabaseReader,
        version: u64,
        cylinder: bool,
    ) -> Result<Self>;
}

impl ConeInGeometry9Part2 for Cone {
    /// The infinitely long cone with radius `base_radius` at `origin` and semi-angle
    /// `semi_angle_deg` (protected constructor `SmCone(Origin, XAxis, YAxis,
    /// BotRadius, SemiAngleDeg, bSwapUV, bInsideOut)`), without NURB: angles `[0,
    /// 360]` by heights `[apex, SM_INFINITE_PARAMETER]` (`[-SM_INFINITE_PARAMETER,
    /// apex]` for a negative semi-angle, `[-SM_INFINITE_PARAMETER,
    /// SM_INFINITE_PARAMETER]` for a cylinder; an apex beyond `SM_INFINITE_PARAMETER`
    /// leaves that end there). With `X`, `Y` the axes of the canonical
    /// placement made from `x_axis`, `y_axis`, the generator line starts at `origin +
    /// base_radius X`, along `X x Y` rotated about `Y` by the semi-angle, with speed
    /// `1 / cos(semi_angle)` so that its parameter is the height. Adjusting a cone's
    /// line to its apex makes the cone's NURB (see the module notes).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for inputs that define no cone: axes with no
    /// canonical frame (a zero or non-finite axis; tiny axes are directions, and a `Y`
    /// parallel to `X` takes a perpendicular, as `SetCanonical` does), a
    /// semi-angle of 90 degrees modulo 180 (a plane) or not finite, a non-finite origin or
    /// radius. A semi-angle outside `(-90, 90)` is taken modulo 180 into it (the same
    /// cone). Those of
    /// the apex (the generator's inversion), and [`SolidError::Unported`] from the NURB
    /// made for the line's owner.
    fn new_unbounded(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        base_radius: f64,
        semi_angle_deg: f64,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self> {
        // (WR-713: inputs that define no cone are refused: axes with no canonical frame
        // (a zero axis has no direction, so there is no axis `Z`), a semi-angle of
        // 90 degrees modulo 180 (below), and non-finite numbers. Upstream built them, with
        // a placement, generator and NURB that disagree.)
        let finite = origin.x.is_finite()
            && origin.y.is_finite()
            && origin.z.is_finite()
            && base_radius.is_finite();
        if !finite {
            return Err(SolidError::invalid_input(
                OP_NEW_UNBOUNDED,
                "the origin or the base radius is not finite",
            ));
        }
        // (WR-713: `Rad(V) = BaseRadius + tan(SemiAngle) V` and the generator line depend
        // on the semi-angle only through its value modulo 180 degrees: `s` and `s - 180`
        // give the same tangent, and generator directions that are each other's negatives,
        // so the same line. A semi-angle outside (-90, 90) is taken to its representative
        // inside, which the class holds (`m_dSemiAngleDeg` is documented between -90 and
        // 90, its sign the side of the apex). Upstream kept it, so a semi-angle of 120 ran
        // its domain from the apex up, on the nappe that does not hold the base circle.
        // `%` is IEEE `fmod`, exact; the `-+ 180` of a remainder past 90 is exact
        // (Sterbenz). A semi-angle of 90 modulo 180 has no tangent: the generator is
        // perpendicular to the axis and sweeps a plane, every point at height 0, which no
        // height parameterises; NaN and infinities have no remainder. Both are refused.)
        let semi_angle_deg = {
            let r = semi_angle_deg % 180.0;
            if r > 90.0 {
                r - 180.0
            } else if r < -90.0 {
                r + 180.0
            } else {
                r
            }
        };
        if semi_angle_deg.is_nan() || semi_angle_deg.abs() >= 90.0 {
            return Err(SolidError::invalid_input(
                OP_NEW_UNBOUNDED,
                "the semi-angle is 90 degrees modulo 180 (the plane) or not a number",
            ));
        }
        let Some(frame) = Self::canonical_frame(origin, x_axis, y_axis) else {
            return Err(SolidError::invalid_input(
                OP_NEW_UNBOUNDED,
                "the axes define no frame (a zero or non-finite axis)",
            ));
        };
        let mut cone = Self {
            rev: Self::rev_base(origin, x_axis, y_axis, Extent2d::new(), swap_uv),
            base_radius,
            semi_angle_deg,
            inside_out,
            cylinder: false,
        };

        // Create generator curve (SmLine)
        // (WR-713: in the canonical placement the STEP form evaluates in; upstream takes
        // the caller's axes as given, so axes that are not orthonormal gave a generator off
        // the cone, skew to its axis for a non-zero semi-angle.)
        let (x_axis, y_axis) = (frame.x_axis(), frame.y_axis());
        let line_pnt = origin + cone.base_radius * x_axis;
        let z_axis = x_axis.cross(y_axis);
        let mut line_vec = z_axis;
        let angle_rad = deg2rad(cone.semi_angle_deg);
        let scale = 1.0 / det::cos(angle_rad);
        // (WR-713: upstream rotates for a semi-angle above `SM_EFF_ZERO` radians only,
        // leaving the generator of a negative one, and of a positive one below that
        // (`5.7e-11` degrees) that is no cylinder (`SM_IS_ZERO` of the degrees), parallel
        // to the axis: off the cone by `v tan(semi)`, up to 1e-6 at the infinite end. The
        // generator follows the cone whenever it is one, the cone's own cylinder test.)
        // (WR-713: the direction rotates as a vector; upstream rotates the point `origin +
        // Z scale` about the axis through `origin` and subtracts `origin` again, which for
        // an origin far from 0 cancels to its rounding: 1e-11 radians at 1e5, 1e-5 off at
        // the infinite end)
        if !is_zero(cone.semi_angle_deg) {
            let mut rf = Axis2Placement::IDENTITY; // m_vPosition leads to bug
            rf.rotate_about_axis(angle_rad, y_axis);
            line_vec = rf.transform_vector(z_axis * scale);
        }
        // unitize LineVec (status ignored)
        let line_vec = line_vec.unitize_or_z();

        // init domain to +/- infinity for cylinders - cones will be adjusted
        let _ = cone.rev.anal_uv_domain.set_min_max_coords(
            0.0,
            -INFINITE_PARAMETER,
            360.0,
            INFINITE_PARAMETER,
        );

        // build generator curve
        let line = Line::bounded(
            line_pnt,
            line_vec,
            &cone.rev.anal_uv_domain.v_interval(),
            &BoundedLineOptions {
                scale,
                dim: 3,
                nurb: None,
                inside_out,
            },
        );
        cone.rev.gen_curve = Some(Curve::from(line));

        // The parameterization of the generator is now the height from the origin.
        // (status ignored)
        let apex = cone.apex(k)?;

        // infinite cylinders run between +/- infinity
        // infinite cones     run between apex and +infinity
        // (WR-713: a negative semi-angle's cone runs from -infinity up to its apex. An
        // apex beyond SM_INFINITE_PARAMETER (a semi-angle below about `r0 / 1234567`
        // radians) leaves that end at the infinite parameter, as a cylinder's: upstream ran such a
        // cone out to its apex, up to 1e14 radii away, and its NURB's linear map then
        // rounded every height near the base circle by up to 1e-3 of a radius.)
        if !apex.is_cylinder {
            let (min, max) = if cone.semi_angle_deg < 0.0 {
                (-INFINITE_PARAMETER, apex.param.min(INFINITE_PARAMETER))
            } else {
                (apex.param.max(-INFINITE_PARAMETER), INFINITE_PARAMETER)
            };
            let _ = cone
                .rev
                .anal_uv_domain
                .set_min_max_coords(0.0, min, 360.0, max);
            // adjust generator curve domain
            cone.adjust_gen_line_with_owner(k, &Extent1d::from_min_max(min, max))?;
        }
        Ok(cone)
    }

    /// `SmLine::AdjustSTEPInterval` of the generator line owned by this cone: when the
    /// interval changes, the line's NURB is rebuilt and, its owner being a surface of
    /// revolution, reparameterised to the cone's generator-direction NURB interval
    /// (whose query makes the cone's NURB when missing).
    fn adjust_gen_line_with_owner(&mut self, k: &Kernel, ivl: &Extent1d) -> Result<()> {
        let Some(CurveKind::Line(line)) = self.rev.gen_curve.as_mut().map(Curve::kind_mut) else {
            return Err(Failure::new(
                OP_GEN,
                SurfaceFailure::Defect {
                    why: "the cone's generator is not a line, though its one caller, the cone's \
                          construction, set it to a line just before",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error());
        };
        let dom = line.step_interval();
        if ivl.is_contained_by(&dom, EFF_ZERO) && dom.is_contained_by(ivl, EFF_ZERO) {
            return Ok(());
        }
        let had_nurb = line.base().gw_nurb().is_some();
        line.adjust_step_interval(ivl)?;
        if !had_nurb {
            return Ok(());
        }

        // (SmLine::MakeNurb, owner SmSurfOfRevolution) GetGenDirParamExtent ->
        // GetNaturalUVDomain -> GetOrCreateGwNurbPointer (status ignored)
        if self.rev.base.gw_nurb().is_none() {
            ignore_status(self.make_nurb(k))?;
        }
        let (nurb_ivl, _) = self.rev.gen_dir_param_extent();
        if let Some(CurveKind::Line(line)) = self.rev.gen_curve.as_mut().map(Curve::kind_mut) {
            // (EditParameterization's status ignored)
            ignore_status(line.edit_parameterization(&nurb_ivl))?;
        }
        Ok(())
    }

    /// The infinite cylinder of radius `radius` about the axis through `origin`
    /// (protected constructor `SmCylinder(Origin, XAxis, YAxis, Radius, bSwapUV,
    /// bInsideOut)`: [`Self::new_unbounded`] with semi-angle `0`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::new_unbounded`].
    fn new_cylinder_unbounded(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        radius: f64,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self> {
        let mut c =
            Self::new_unbounded(k, origin, x_axis, y_axis, radius, 0.0, swap_uv, inside_out)?;
        c.cylinder = true;
        Ok(c)
    }

    /// Builds the NURB of a new cone (the tail of `CreateCanonical`): `SM_ERR` when
    /// `MakeNurb` fails or leaves no NURB.
    fn finish_canonical(mut self, k: &Kernel, operation: &'static str) -> Result<Self> {
        // Build NURB; fail cleanly if degenerate (single zero-radius apex is valid).
        match self.make_nurb(k) {
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => return Err(SolidError::surface_nurb_not_made(operation, SM_ERR, Err(e))),
            Ok(()) => {}
        }
        if self.rev.base.gw_nurb().is_none() {
            return Err(SolidError::surface(
                operation,
                SurfaceFailure::Defect {
                    why: "the cone's make_nurb returned success yet left no NURB, though on \
                          success it sets the NURB of the revolution it builds",
                },
            ));
        }
        Ok(self)
    }

    /// The cone of radius `bot_radius` at the placement's origin and semi-angle
    /// `semi_angle_deg` (`CreateCanonical(Origin, BotRadius, SemiAngleDeg, pOptHeight,
    /// bSwapUV, bInsideOut)`): infinitely long without `height` ([`Self::new_unbounded`]),
    /// else bounded by the top circle at `height` ([`Self::new_bounded`] over `[0,
    /// 360]` with `inside_out` and a line generator, as the two-radius overload; upstream
    /// passes `FALSE` as its `bInsideOut` and `inside_out` as its `bMakeNurbGenCurve`,
    /// dropping the request — `WR-63`), with its NURB.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the NURB cannot be made; those of [`Self::new_unbounded`].
    fn create_canonical_with_semi_angle(
        k: &Kernel,
        origin: &Axis2Placement,
        bot_radius: f64,
        semi_angle_deg: f64,
        height: Option<f64>,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self> {
        // construct parameterized cone
        let cone = match height {
            None => Self::new_unbounded(
                k,
                origin.origin(),
                origin.x_axis(),
                origin.y_axis(),
                bot_radius,
                semi_angle_deg,
                swap_uv,
                inside_out,
            )?,
            Some(h) => {
                let top_radius = bot_radius + det::tan(deg2rad(semi_angle_deg)) * h;
                // Not upstream (WR-63): upstream passes `FALSE` as `bInsideOut` and the
                // caller's `bInsideOut` as `bMakeNurbGenCurve`, dropping the request; the
                // bounded two-radius overload passes `(inside_out, false)`, as here.
                Self::new_bounded(
                    origin.origin(),
                    origin.x_axis(),
                    origin.y_axis(),
                    bot_radius,
                    top_radius,
                    0.0,
                    360.0,
                    h,
                    swap_uv,
                    inside_out,
                    false,
                )
            }
        };
        cone.finish_canonical(k, OP_CANONICAL)
    }

    /// The cone from the bottom circle of radius `bot_radius` at the placement's origin
    /// to the top circle of radius `top_radius` at `height` (`CreateCanonical(Origin,
    /// BotRadius, TopRadius, Height, bSwapUV, bInsideOut)`), over `[0, 360]`, with its
    /// NURB. A `height` not above 0 asks for the infinite cone (upstream's "0 = make
    /// infinite cone", `SmCone.h`): [`Self::new_unbounded`] with `top_radius` as its
    /// semi-angle in degrees, as upstream's call documents it (`SmCone.cpp:392-400`).
    /// Two circles about one axis at one height lie on no single cone of revolution
    /// unless their radii agree, and then on every one, so the radii cannot give the
    /// infinite cone's angle.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the NURB cannot be made; those of [`Self::new_unbounded`].
    fn create_canonical(
        k: &Kernel,
        origin: &Axis2Placement,
        bot_radius: f64,
        top_radius: f64,
        height: f64,
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self> {
        Self::create_canonical_over(
            k,
            origin,
            bot_radius,
            top_radius,
            height,
            (0.0, 360.0),
            swap_uv,
            inside_out,
        )
    }

    /// [`Self::create_canonical`] over the sweep `sweep` (start and end angle, in degrees)
    /// instead of `[0, 360]`; the infinite cone (`height` not above 0) is a full turn.
    ///
    /// # Errors
    ///
    /// Those of [`Self::create_canonical`].
    #[allow(clippy::too_many_arguments)]
    fn create_canonical_over(
        k: &Kernel,
        origin: &Axis2Placement,
        bot_radius: f64,
        top_radius: f64,
        height: f64,
        sweep: (f64, f64),
        swap_uv: bool,
        inside_out: bool,
    ) -> Result<Self> {
        // construct parameterized cone: a height not above 0 asks for the infinite cone,
        // `top_radius` then being its semi-angle in degrees (upstream's documented form)
        let cone = if height <= 0.0 {
            Self::new_unbounded(
                k,
                origin.origin(),
                origin.x_axis(),
                origin.y_axis(),
                bot_radius,
                top_radius,
                swap_uv,
                inside_out,
            )?
        } else {
            Self::new_bounded(
                origin.origin(),
                origin.x_axis(),
                origin.y_axis(),
                bot_radius,
                top_radius,
                sweep.0,
                sweep.1,
                height,
                swap_uv,
                inside_out,
                false,
            )
        };
        cone.finish_canonical(k, OP_CANONICAL)
    }

    /// The infinite cylinder of radius `radius` about the placement's Z axis
    /// (`SmCylinder::CreateCanonical`), with its NURB.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a radius not above `SM_EFF_ZERO` or when the NURB cannot be made;
    /// those of [`Self::new_cylinder_unbounded`].
    fn create_canonical_cylinder(
        k: &Kernel,
        origin: &Axis2Placement,
        radius: f64,
    ) -> Result<Self> {
        // Reject non-positive radius (ctor assert is a no-op in release).
        if radius.partial_cmp(&EFF_ZERO) != Some(core::cmp::Ordering::Greater) {
            return Err(SolidError::surface(
                OP_CYL_CANONICAL,
                SurfaceFailure::RadiusNotPositive,
            ));
        }
        let cylinder = Self::new_cylinder_unbounded(
            k,
            origin.origin(),
            origin.x_axis(),
            origin.y_axis(),
            radius,
            false,
            false,
        )?;
        cylinder.finish_canonical(k, OP_CYL_CANONICAL)
    }

    /// Construct a cylinder from a written analytic placement. For a signed
    /// coordinate axis, the quarter-turn of the reference direction is exact.
    /// Form both radial axes from that direction so the stored frame has one scale.
    ///
    /// # Errors
    /// Those of [`Self::create_canonical_cylinder`].
    fn create_canonical_cylinder_from_written_frame(
        k: &Kernel,
        placement: &Axis2Placement,
        radius: f64,
    ) -> Result<Self> {
        let axis = placement.z_axis();
        let x = placement.x_axis();
        let y = placement.y_axis();
        let placement = if [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z].contains(&axis)
            && axis.dot(x) == 0.0
            && axis.dot(y) == 0.0
        {
            Axis2Placement::from_stored(placement.origin(), x, axis.cross(x))
        } else {
            *placement
        };
        Self::create_canonical_cylinder(k, &placement, radius)
    }

    /// The cylinder of `radius` about the placement's Z axis over the angles
    /// `start_angle..end_angle` (degrees) and the height `[0, height]` along it, with its NURB.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a radius not above `SM_EFF_ZERO` (or NaN) and when the NURB cannot be made;
    /// those of [`Self::new_cylinder_bounded`].
    fn create_canonical_bounded_cylinder(
        k: &Kernel,
        origin: &Axis2Placement,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        height: f64,
    ) -> Result<Self> {
        if radius.partial_cmp(&EFF_ZERO) != Some(core::cmp::Ordering::Greater) {
            return Err(SolidError::surface(
                OP_CYL_BOUNDED_CANONICAL,
                SurfaceFailure::RadiusNotPositive,
            ));
        }
        let cylinder = Self::new_cylinder_bounded(
            origin.origin(),
            origin.x_axis(),
            origin.y_axis(),
            radius,
            start_angle,
            end_angle,
            height,
            false,
            false,
            false,
        );
        cylinder.finish_canonical(k, OP_CYL_BOUNDED_CANONICAL)
    }

    /// Sets the STEP domain (`AdjustSTEPUVDomain`), unless a new height end would lie
    /// past the apex (a radius below `-SM_EFF_ZERO`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` past the apex; otherwise [`SolidError::Unported`]
    /// (`SmSurfOfRevolution::AdjustSTEPUVDomain`, unit `surface.surf_of_revolution_p2`).
    fn adjust_step_uv_domain(
        &mut self,
        k: &Kernel,
        new_step_uv_domain: &Extent2d,
    ) -> Result<()> {
        // Method: just call the parent's version,
        // unless the new domain would result in going past the apex.
        let v_domain = new_step_uv_domain.v_interval();
        if self.radius(v_domain.min()) < -EFF_ZERO || self.radius(v_domain.max()) < -EFF_ZERO {
            return Err(SolidError::surface(
                OP_ADJUST,
                SurfaceFailure::DomainPastApex,
            ));
        }

        // the parent's version, with this cone's iso curves for the polar converter
        let inside_out = self.inside_out;
        self.rev
            .adjust_step_uv_domain_using(k, new_step_uv_domain, &|s, k, p, t| {
                Ok(cone_iso_curve(s, inside_out, k, p, t, None, false)?.curve)
            })
    }

    /// The height (`GetHeight`): the STEP domain's height span without NURB, else the
    /// height difference along the axis of the points at the NURB domain's top and
    /// bottom corners (swapped when inside out).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from evaluation. Other evaluation failures retain
    /// the default [`Vec3::UNDEF`] point, as upstream's ignored statuses do.
    fn height(&self, k: &Kernel) -> Result<f64> {
        if self.rev.base.gw_nurb().is_none() {
            return Ok(self.rev.anal_uv_domain.max().y - self.rev.anal_uv_domain.min().y);
        }
        let nurb_domain = self.rev.base.natural_uv_domain();
        let (top_uv, bot_uv) = if self.inside_out {
            (nurb_domain.min(), nurb_domain.max())
        } else {
            (nurb_domain.max(), nurb_domain.min())
        };
        let top = ignored(self.evaluate_point(k, top_uv))?.unwrap_or(Vec3::UNDEF);
        let bot = ignored(self.evaluate_point(k, bot_uv))?.unwrap_or(Vec3::UNDEF);
        Ok((top - bot).dot(self.rev.position.z_axis()))
    }

    /// The largest analytic domain (`GetMaxAnalyticDomain`): `[0, 360]` by the
    /// generator's maximum domain, limited at the apex when that is not inside the
    /// current height interval (to `SM_EFF_ZERO`); an `SmCylinder` is never limited.
    ///
    /// # Errors
    ///
    /// Those of the generator's domain and of [`Self::apex`].
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d> {
        if self.cylinder {
            // The v-domain is the domain of the generator curve, which is a line.
            let v_dom = gen_max_analytic_domain(k, self.gen()?)?;
            return Ok(Extent2d::from_bounds(0.0, v_dom.min(), 360.0, v_dom.max()));
        }

        // The v-domain is the domain of the generator curve, limited to our apex.
        let (mut v_dom, _) = self.step_linear_param_extent();

        // Get the apex parameter (status ignored).
        let apex = self.apex(k)?;

        let v_dom_big = gen_max_analytic_domain(k, self.gen()?)?;
        if apex.is_cylinder {
            v_dom = v_dom_big;
        } else if apex.param <= v_dom.min() + EFF_ZERO {
            let _ = v_dom.set_min_max(apex.param, v_dom_big.max());
        } else if apex.param >= v_dom.max() - EFF_ZERO {
            let _ = v_dom.set_min_max(v_dom_big.min(), apex.param);
        }

        // u-domain is 0 to 360.
        Ok(Extent2d::from_bounds(0.0, v_dom.min(), 360.0, v_dom.max()))
    }

    /// The sweep iso circle through the height of `reference_point`
    /// (`CreateIsoCircleFromPoint`): `None` when the point's projection onto the axis
    /// is not within `tol_3d` of the height interval; otherwise the iso curve (circle,
    /// or degenerate B-spline at the apex) at that height clamped to the interval.
    ///
    /// The circle's STEP point is the sweep start and the point's projection onto the
    /// axis, clamped to the height interval (the cone's STEP v is its height along the
    /// axis), with no inversion, and a failed NURB conversion is returned (WR-704; the
    /// SolidCraft fork's tangency-labs/smlib 1279539, with the `SER` of 672a437). A point
    /// within `tol_3d` past either end gives that end's circle. Upstream inverts the point
    /// moved onto the cone at that height; past the apex end of a cone with its apex at an
    /// end, that point is on the far nappe, the inversion mirrors it through the apex and
    /// succeeds with a height outside the interval, and the iso curve there fails with
    /// `SM_ERR`.
    ///
    /// # Errors
    ///
    /// Those of [`Self::convert_uv_from_step_to_nurbs`] (status ignored upstream) and
    /// [`Self::create_iso_parametric_curve`].
    fn create_iso_circle_from_point(
        &self,
        k: &Kernel,
        reference_point: Point3,
        tol_3d: f64,
    ) -> Result<Option<Curve>> {
        // project Point to RevolutionAxis
        let origin = self.rev.position.origin();
        let z_axis = self.rev.position.z_axis();
        let height_step_ivl = self.rev.anal_uv_domain.v_interval();
        let param = line_closest_point(origin, z_axis, reference_point);

        // skip points not within the height bounds of the cone
        if !height_step_ivl.contains_value(param, tol_3d) {
            return Ok(None);
        }

        // the circle's StepV is its height (the cone's v is the distance along its axis,
        // see GetRadius): a point within d3DTolerance beyond an end is on that end's
        // circle (WR-704; tangency-labs/smlib 1279539)
        let step_uv = Point2::new(
            self.rev.anal_uv_domain.min().x,
            height_step_ivl.clamp_value(param),
        );

        // map StepUV to NurbUV (upstream ignores the status and reads what a failed polar
        // conversion wrote; the status is passed on, as the fork's SER does,
        // tangency-labs/smlib 672a437)
        let nurb_uv = self.convert_uv_from_step_to_nurbs(k, step_uv)?;
        let (param_type, iso) = if self.rev.swap_uv {
            (SurfParamType::U, nurb_uv.x)
        } else {
            (SurfParamType::V, nurb_uv.y)
        };

        // build and return the isoParametercurve
        Ok(Some(
            self.create_iso_parametric_curve(k, param_type, iso, None, false)?
                .curve,
        ))
    }

    /// The NURB parameters of the STEP parameters `step_uv` (`ConvertUVFromSTEPToNURBS`):
    /// the sweep through the polar converter, the height mapped linearly onto the
    /// NURB's linear interval (reversed when inside out) for a bounded cone and an
    /// inside-out unbounded one (WR-713; negated only where that is the same map, an
    /// interval symmetric about 0), else equal; swapped with `swap_uv`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` without polar curve (upstream dereferences `NULL`); those of the
    /// polar conversion.
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2> {
        // convert sweep coordinate
        let circle = self.rev.polar_curve().ok_or(SolidError::invalid_input(
            OP_TO_NURBS,
            "polar converter has no curve",
        ))?;
        let (x, _exact) = self
            .rev
            .polar
            .convert_to_nurbs_parameter(k, circle, step_uv.x, 0.0)?;
        let mut nurbs_uv = Point2::new(x, 0.0);

        // get current STEP and NURB intervals switching on m_bSwapUV as needed
        let step_ivl = self.rev.anal_uv_domain.v_interval();
        let nurb_domain = self.rev.base.natural_uv_domain();
        let nurb_ivl = if self.rev.swap_uv {
            nurb_domain.u_interval()
        } else {
            nurb_domain.v_interval()
        };

        // convert linear coordinate
        // (WR-713: see `unbounded_maps_linearly`)
        nurbs_uv.y = if self.rev.is_bounded()?
            || unbounded_maps_linearly(self.inside_out, &step_ivl, &nurb_ivl)
        {
            if self.inside_out {
                nurb_ivl.max()
                    + ((step_uv.y - step_ivl.min()) / step_ivl.length() * -nurb_ivl.length())
            } else {
                nurb_ivl.min()
                    + ((step_uv.y - step_ivl.min()) / step_ivl.length() * nurb_ivl.length())
            }
        } else if self.inside_out {
            -step_uv.y
        } else {
            step_uv.y
        };

        // m_bSwapUV - switch Nurb point coordinates when needed
        if self.rev.swap_uv {
            nurbs_uv = Point2::new(nurbs_uv.y, nurbs_uv.x);
        }
        Ok(nurbs_uv)
    }

    /// The STEP parameters and location of `point_on_surf` (`STEPInversion`): the point
    /// is mirrored to the positive side of the apex, inverted on the surface of
    /// revolution (rotated into the start plane for the angle, dropped onto the
    /// generator within `tol_3d` for the height), and the height mirrored back. A
    /// point on the axis is a pole, one on the seam a u seam; on a seam the guess picks
    /// the side.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the point does not drop onto the generator (upstream leaves the
    /// height unset); those of the start-plane transform and the generator solve; for a
    /// non-planar generator, those of the B-spline inversion and the conversions.
    fn step_inversion(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<ConeStepInversion> {
        // mirror points on the negative side of the apex to the positive side
        let pos = self.positive_point(k, point_on_surf)?;

        // do the conversion (over the cone's own STEP domain: the caller's crAnalDomain
        // is ignored upstream)
        let anal_domain = self.rev.anal_uv_domain;
        let mut inv = self.rev_step_inversion(k, &anal_domain, pos.point, tol_3d, uv_guess)?;

        // when point is on far side of apex - flip the Z coordinate about the apex point
        if pos.negated {
            inv.uv.y = 2.0 * pos.apex_param - inv.uv.y;
        }
        Ok(inv)
    }

    /// Not upstream (#27195): [`Self::step_inversion`]'s parameters and location for a
    /// point the caller built on this surface, without the test that it lies on it
    /// ([`SurfOfRevolution::step_parameters_built_on`], the point mirrored through the
    /// apex and back as there); `None` unless the generator is a planar line, and the
    /// caller then uses the tested inversion ([`Self::step_inversion`]).
    ///
    /// # Errors
    ///
    /// Those of the apex and of [`SurfOfRevolution::step_parameters_built_on`].
    fn step_parameters_built_on(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
    ) -> Result<Option<ConeStepInversion>> {
        let pos = self.positive_point(k, point_on_surf)?;
        let Some(r) = self.rev.step_parameters_built_on(k, pos.point, tol_3d)? else {
            return Ok(None);
        };
        let mut inv = ConeStepInversion {
            uv: r.uv,
            location: r.location,
            inside: r.inside,
        };
        if pos.negated {
            inv.uv.y = 2.0 * pos.apex_param - inv.uv.y;
        }
        Ok(Some(inv))
    }

    /// Not upstream (#2578): [`Self::step_inversion`] without the cone's domain
    /// ([`SurfOfRevolution::step_inversion_unbounded`] on the base parts, the point
    /// mirrored through the apex and back as there); a non-planar generator inverts
    /// over the cone's maximum analytic domain.
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::step_inversion_unbounded`], of the apex and, for a
    /// non-planar generator, of [`Self::step_inversion`]'s general branch.
    fn step_inversion_unbounded(
        &self,
        k: &Kernel,
        point_on_surf: Point3,
        tol_3d: f64,
    ) -> Result<(Point2, LocationType)> {
        let pos = self.positive_point(k, point_on_surf)?;
        let (mut uv, location) = if self.rev.planar_generator {
            self.rev.step_inversion_unbounded(k, pos.point, tol_3d)?
        } else {
            let domain = self.step_inversion_unbounded_domain(k)?;
            let r = self.rev_step_inversion(k, &domain, pos.point, tol_3d, None)?;
            (r.uv, r.location)
        };
        if pos.negated {
            uv.y = 2.0 * pos.apex_param - uv.y;
        }
        Ok((uv, location))
    }

    /// The STEP domain [`Self::step_inversion_unbounded`] searches for a non-planar
    /// generator: the cone's own [`Self::max_analytic_domain`], which stops at the apex
    /// (the point is already mirrored onto that nappe), not the base surface of
    /// revolution's, which runs on over the far one.
    fn step_inversion_unbounded_domain(&self, k: &Kernel) -> Result<Extent2d> {
        self.max_analytic_domain(k)
    }

    /// `SmSurfOfRevolution::STEPInversion` on the cone's base parts
    /// ([`SurfOfRevolution::step_inversion_with_outputs`], unit
    /// `surface.surf_of_revolution_p2`), over the cone's STEP domain. A non-planar
    /// generator (a cone record read with that flag) converts through the cone's own
    /// `ConvertUVFromSTEPToNURBS` / `ConvertUVFromNURBSToSTEP`, which upstream calls
    /// virtually.
    fn rev_step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<ConeStepInversion> {
        let rev = &self.rev;
        let r = if rev.planar_generator {
            rev.step_inversion_with_outputs(k, anal_domain, point_on_surf, tol_3d, uv_guess)?
        } else {
            rev.step_inversion_non_planar(
                k,
                anal_domain,
                point_on_surf,
                tol_3d,
                uv_guess,
                None,
                |uv| self.convert_uv_from_step_to_nurbs(k, uv),
                |uv| self.convert_uv_from_nurbs_to_step(k, uv),
            )?
        };
        Ok(ConeStepInversion {
            uv: r.uv,
            location: r.location,
            inside: r.inside,
        })
    }

    /// Moves the cone by `rotate_n_move` after an optional uniform scale about the
    /// origin (`Transform`): nothing for the identity; the base surface of revolution
    /// is transformed, the base radius and height domain scaled, and a generator line
    /// whose STEP span no longer matches the height span gets the semi-angle's speed
    /// and the height domain.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a non-uniform or non-positive scale; [`SolidError::Unported`]
    /// from `SmSurfOfRevolution::Transform` (whose other statuses upstream ignores).
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        opt_scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_notifying(k, rotate_n_move, opt_scale, &mut |_| Ok(()))
    }

    /// Reads a cone (or, with `cylinder`, a cylinder, which has no data of its own)
    /// (`ReadFromDB`): the base radius, semi-angle and inside-out flag, then the
    /// surface of revolution.
    ///
    /// # Errors
    ///
    /// Those of the binary reads and of the surface of revolution record
    /// ([`SurfOfRevolution::read_from_db`]).
    fn read_from_db(
        k: &Kernel,
        db: &mut DatabaseReader,
        version: u64,
        cylinder: bool,
    ) -> Result<Self> {
        // init output object
        let mut cone = Self::empty(cylinder);

        // file type
        if db.file_type() == FileType::Ascii {
            if let Some(v) = db
                .in_stream_mut()
                .and_then(crate::topology::database_io::InputStream::extract_double)
            {
                cone.base_radius = v;
            }
            db.go_to_next_line();
            if let Some(v) = db
                .in_stream_mut()
                .and_then(crate::topology::database_io::InputStream::extract_double)
            {
                cone.semi_angle_deg = v;
            }
            db.go_to_next_line();
            if let Some(v) = db
                .in_stream_mut()
                .and_then(crate::topology::database_io::InputStream::extract_int)
            {
                cone.inside_out = v != 0;
            }
            db.go_to_next_line();
        } else {
            cone.base_radius = db.read_double()?;
            cone.semi_angle_deg = db.read_double()?;
            cone.inside_out = db.read_boolean()? != 0;
        }

        // read the parent object
        cone.rev = SurfOfRevolution::read_from_db(k, db, version)?;

        // all done
        Ok(cone)
    }
}

// ---- sm_TotalCoincidenceChecker ------------------------------------------------------

/// Whether two lines or two circles coincide over the given domains
/// (`sm_TotalCoincidenceChecker`; `tol` is converted as upstream's `SmApproxTol3d`
/// parameter: its magnitude, `SM_USE_DEFAULT` half the zone tolerance): equal curves
/// are coincident and not reversed;
/// curves of different types are not coincident. Lines coincide when their ends match
/// within `tol` in the same or the opposite order. Circles must match at both ends
/// (closed curves: the first derivatives decide the sense) and at the middle (dropped
/// onto the other circle when reversed). `reversed` stays `UNSURE` (`None`) unless
/// coincident.
///
/// # Errors
///
/// Those of the evaluations and of the curve comparison.
pub fn total_coincidence_checker(
    k: &Kernel,
    this: &Curve,
    this_domain: &Extent1d,
    other: &Curve,
    other_domain: &Extent1d,
    tol: f64,
) -> Result<Coincidence> {
    // the `const SmApproxTol3d` parameter (callers pass a double: `fabs`, and
    // `SM_USE_DEFAULT` becomes half the zone tolerance)
    let tol = approx_tol3d(k, tol);

    // Init return flags for no coincidence.
    let none = Coincidence {
        coincident: false,
        reversed: None,
    };

    // First try equality operator.
    if this.approx_eq(k, other)? {
        return Ok(Coincidence {
            coincident: true,
            reversed: Some(false),
        });
    }

    if this.type_code() != other.type_code() {
        return Ok(none);
    }

    // Using end points, set bRev flag, and quit if not coincident (statuses ignored).
    let pt00 = this.evaluate_point(k, this_domain.min())?;
    let mut pt01 = this.evaluate_point(k, this_domain.max())?;
    let pt10 = other.evaluate_point(k, other_domain.min())?;
    let mut pt11 = other.evaluate_point(k, other_domain.max())?;

    let dist_s_s = pt00.distance(pt10);
    let dist_s_e = pt00.distance(pt11);

    if this.is_kind_of(LINE_TYPE) {
        let dist_e_e = pt01.distance(pt11);
        if dist_s_s < tol && dist_e_e < tol {
            return Ok(Coincidence {
                coincident: true,
                reversed: Some(false),
            });
        }
        let dist_e_s = pt01.distance(pt10);
        if dist_s_e < tol && dist_e_s < tol {
            return Ok(Coincidence {
                coincident: true,
                reversed: Some(true),
            });
        }
        return Ok(none);
    }

    // Not a line.  If not a circle, return no coincidence.
    if !this.is_kind_of(CIRCLE_TYPE) {
        return Ok(none);
    }

    let rev = if dist_s_s < tol && dist_s_e < tol {
        // Start pt 1 coinc with both start pt2 and end pt2: crv 2 is closed.
        let dist_e_s = pt01.distance(pt10);
        if dist_e_s > tol {
            return Ok(none);
        }

        // Both curves closed, same endpoints.  Check 1st derivs for orientation.
        let pv1 = this.evaluate(k, this_domain.min(), 1, true, true)?;
        let pv2 = other.evaluate(k, other_domain.min(), 1, true, true)?;
        let d1 = pv1.get(1).copied().unwrap_or(Vec3::ZERO);
        let d2 = pv2.get(1).copied().unwrap_or(Vec3::ZERO);
        let dot = d1.dot(d2);
        dot < -EFF_ZERO
    } else if dist_s_s < tol {
        // Start points coincident, start/end not.  Check end points.
        let dist_e_e = pt01.distance(pt11);
        if dist_e_e > tol {
            return Ok(none);
        }
        false
    } else if dist_s_e < tol {
        // Start pt 1 == end pt 2, start pt 2 distinct.
        let dist_e_s = pt01.distance(pt10);
        if dist_e_s > tol {
            return Ok(none);
        }
        true
    } else {
        // No endpoint coincidence.
        return Ok(none);
    };

    // Check interior.  For circles, one interior point is sufficient.
    pt01 = this.evaluate_point(k, this_domain.evaluate(0.5))?;

    // If reversed, parameterization could vary.
    let t2 = other_domain.evaluate(0.5);
    let dist = if rev {
        // (DropPoint's status ignored: a failure leaves bOk FALSE)
        match ignored(other.drop_point(
            k,
            other_domain,
            pt01,
            None,
            tol,
            Some(t2),
            SolverOperation::Intersect,
        ))? {
            Some(d) if d.success => d.distance,
            _ => BIG_DOUBLE,
        }
    } else {
        pt11 = other.evaluate_point(k, t2)?;
        pt01.distance(pt11)
    };

    if dist > tol {
        return Ok(none);
    }

    // All good: coincident curves.
    Ok(Coincidence {
        coincident: true,
        reversed: Some(rev),
    })
}
