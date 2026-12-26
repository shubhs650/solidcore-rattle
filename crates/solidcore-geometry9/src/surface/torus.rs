// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Tori (`SmTorus`): a surface of revolution sweeping a minor circle about the axis of
//! its placement, with the STEP evaluation `S(u, v) = O + (R + r cos v)(cos u X +
//! sin u Y) + r sin v Z` (angles in degrees), the conversions between the STEP and
//! NURB parameters, the circular iso curves, the offset torus and the rebuild of the
//! analytic data from the NURB.
//!
//! Upstream: `source/SMLib/src/SmTorus.cpp`, `source/SMLib/inc/SmTorus.h`.
//!
//! | Rust                                         | Upstream                                     |
//! |----------------------------------------------|----------------------------------------------|
//! | [`Torus`], [`Torus::new`], [`TorusOptions`]  | `SmTorus`, `SmTorus(crOrigin, crXAxis, crYAxis, crAnalUVDomain, ..)` |
//! | [`Torus::empty`]                             | `SmTorus()`                                  |
//! | `Clone`, [`Torus::copy`]                     | `SmTorus(const SmTorus&)`, `Copy`            |
//! | `Drop` (implicit)                            | `~SmTorus`                                   |
//! | [`Torus::approx_eq`]                         | `operator==`                                 |
//! | [`Torus::create_canonical`]                  | `CreateCanonical`                            |
//! | [`Torus::make_nurb`]                         | `SmSurfOfRevolution::MakeNurb` on a torus (virtual iso curves) |
//! | [`Torus::reparameterize`], [`Torus::adjust_step_uv_domain`] | `SmSurfOfRevolution::Reparameterize`, `AdjustSTEPUVDomain` on a torus (virtual iso curves) |
//! | [`Torus::trim_with_domain`]                 | `SmSurfOfRevolution::TrimWithDomain` on a torus (virtual conversion and iso curves) |
//! | [`Torus::intersect_with_plane`]             | `SmSurfOfRevolution::IntersectWithPlane` on a torus (virtual iso curves) |
//! | [`Torus::create_offset_surface`]             | `CreateOffsetSurface`                        |
//! | [`Torus::convert_uv_from_step_to_nurbs`]     | `ConvertUVFromSTEPToNURBS`                   |
//! | [`Torus::convert_uv_from_nurbs_to_step`]     | `ConvertUVFromNURBSToSTEP`                   |
//! | [`Torus::evaluate_step`], [`Torus::evaluate_step_point`] | `EvaluateSTEP`, `EvaluateSTEPPoint` |
//! | [`Torus::create_iso_parametric_curve`]       | `CreateIsoParametricCurve`                   |
//! | [`Torus::is_nurb_surface_torus`]             | `IsNurbSurfaceTorus`                         |
//! | [`Torus::rebuild_step_from_nurb_parameters`] | `RebuildSTEPFromNURBParameters`              |
//! | [`Torus::transform`]                         | `Transform`                                  |
//! | [`Torus::read_from_db`]                      | `ReadFromDB`                                 |
//! | [`Torus::max_analytic_domain`]               | `GetMaxAnalyticDomain`                       |
//! | [`Torus::is_kind_of`], [`Torus::TYPE`], [`Torus::type_code`], [`Torus::type_string`], [`Torus::class_string`] | `IsKindOf`, `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`Torus::inside_out`], [`Torus::major_radius`], [`Torus::minor_radius`] | `GetInsideOut`, `GetMajorRadius`, `GetMinorRadius` (inline) |
//!
//! Deviations:
//! - **Offset orientation.** UV swapping and an inside-out generator each reverse
//!   the NURB normal. Both reversals apply to the offset radius and its collapse
//!   test; upstream's offset sign omits the inside-out reversal (#17091).
//! - **Horn torus rebuild.** (WR-697, the fork's tangency-labs/smlib af7a4d9)
//!   [`Torus::rebuild_step_from_nurb_parameters`] takes radii
//!   within its scaled zero as one (a horn torus) and the generator angles' start
//!   directions from the generator circles' centres (`smgu_CircleFrom3Points`).
//! - **Derived class.** `SmTorus` derives from `SmSurfOfRevolution`; the base object is
//!   the [`Torus::base`] field ([`SurfOfRevolution`]). A
//!   [`crate::surface::surface::Surface`] holds it as
//!   [`crate::surface::surface::SurfaceKind::Torus`], whose dispatch runs the torus's
//!   overrides and the inherited `SmSurfOfRevolution` / `SmBSplineSurface` bodies on
//!   its base. Upstream's virtual `CreateIsoParametricCurve`, called by the base
//!   class's NURB and polar-converter rebuilds, reaches the torus override through
//!   [`Torus::make_nurb`], [`Torus::reparameterize`], [`Torus::adjust_step_uv_domain`]
//!   and the private `rebuild_polar_converter`. [`Torus::trim_with_domain`] also takes
//!   the torus's `ConvertUVFromNURBSToSTEP`, and returns a failed corner conversion
//!   (upstream ignores it and reads the corner it may not have written).
//!   [`Torus::intersect_with_plane`] runs the inherited `IntersectWithPlane` with the
//!   torus's iso circles. A minor iso circle whose start lies on the axis takes its
//!   direction from its midpoint, not the start point again, and a failed midpoint
//!   evaluation is returned (WR-504, #1514, the fork's tangency-labs/smlib@672a437ee;
//!   upstream reuses the zero start vector and gives the circle no direction).
//! - **Iso endpoint angles.** Correct upstream's explicit-domain endpoint vectors
//!   to be relative to the iso circle's center, not the torus origin (#774).
//!   Extraction, periodic wrapping and interval-length policy remain unchanged.
//! - **Inside out (WR-500, #1490).** The constructor sets [`Torus::inside_out`] from
//!   its generator's bit (`bInsideOut` for the circle it makes, the given curve's own
//!   for `pOptCircleNurb`), and `Clone` (and [`Torus::copy`]) copies it, so the surface and
//!   its generating circle always agree (`SmSurfOfRevolution` Test #11 compares them).
//!   Upstream's constructor only orients the minor circle with `bInsideOut`, leaving
//!   `m_bInsideOut` `FALSE`, and its copy constructor resets it; a torus that forgot it
//!   was written to STEP with the wrong `same_sense`.
//! - **Arguments.** Out-params become return values; `SmContext` arguments and the
//!   arguments upstream marks `NotUsed` (`EvaluateSTEP`'s side flags,
//!   `CreateIsoParametricCurve`'s approximation tolerance, `ReadFromDB`'s type) are
//!   dropped. `CreateIsoParametricCurve`'s optional UV iso line is forwarded to the
//!   B-spline surface. `EvaluateSTEP` entries it does not write are
//!   `0`. `CreateOffsetSurface` returns `None` where upstream succeeds without a surface
//!   (a new minor radius below the approximation tolerance).
//! - **Statuses.** Calls whose status upstream ignores keep upstream's values, except
//!   that [`SolidError::Unported`] always propagates and a failure whose output
//!   upstream would read uninitialised (a failed iso-curve extraction or evaluation, a
//!   missing generator, NURB or iso-circle output) is returned. A generator that is not
//!   an ellipse, which upstream casts to `SmCircle`, is `InvalidInput`.
//!   `RebuildSTEPFromNURBParameters` returns `FALSE` (`SM_SUCCESS`) when the
//!   constant-u iso curves are not circles; that is `Ok(())` with nothing changed.
//! - **Recognition.** [`Torus::is_nurb_surface_torus`] returns `Some` where upstream
//!   returns `TRUE` with a torus and an error where a `SER` call returns its status
//!   (a truthy result without torus). `Notify(SM_NO_COPY)` (attribute copying) has no
//!   equivalent. Always: the torus keeps the tested NURB (WR-493, the fork's
//!   tangency-labs/smlib@7ea6a96; upstream keeps the NURB made from the fitted
//!   circles, ~1e-11 off the tested one).
//!   Always: the generator interval is measured signed in it and in
//!   [`Torus::rebuild_step_from_nurb_parameters`] (WR-408; upstream's unsigned
//!   `AngleBetween` mirrors an interval below the equator; the zero tolerance is
//!   `SM_EFF_ZERO_DEG`, #1471; a failed angle is not a torus in the recogniser and an
//!   error in the rebuild, where upstream reads it as 0); and the major
//!   radius is measured from the torus origin (WR-501; upstream measures it from the
//!   first sweep circle's centre, off the equator when the tube does not start there,
//!   #1470).
//! - **A support on its form.** Not upstream: `Torus::of_support` puts a stored support's
//!   own numbers on its NURBS form with the form's conventions read about the support's
//!   axis (which way the sweep runs, the end meridians' frame, which way round the tube
//!   runs), and fits nothing. A tube that shows a short arc does not fix the circles
//!   [`Torus::is_nurb_surface_torus`] fits, so a support could not stand on what
//!   recognition found there; where recognition finds the torus, the surface is the same
//!   to the last bit.
//! - **Generator interval.** Recognition, rebuilding and support installation use
//!   the finalized generator interval for the surface's analytic V bounds. The
//!   provisional seam-snapped angles only seed generator reconstruction (#19083).
//! - **Parent calls.** `Transform` finishes in `SmSurfOfRevolution::Transform`
//!   (status ignored), its polar-converter rebuild given the torus's iso circles as
//!   upstream's virtual call does; `ReadFromDB` reads the parent record with
//!   [`SurfOfRevolution::read_from_db`] into the torus's base.
pub(crate) use ::solidcore_geometry4::surface::torus::*;
pub(crate) use ::solidcore_geometry6::surface::torus::*;
pub(crate) use ::solidcore_geometry8::surface::torus::*;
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
use crate::surface::surf_of_revolution::{
    iso_circles_both_ways, test_for_iso_circles, RevolutionIsoCurve, Revolved, SurfOfRevolution,
};
use crate::surface::surface::p1::convert_domain_from_nurbs_to_step_with;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, SurfaceIntersection, TORUS_TYPE,
};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`Torus`] that need more than its own crate has.
pub trait TorusInGeometry9: Sized {
    fn new(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_uv_domain: Extent2d,
        major_radius: f64,
        minor_radius: f64,
        opts: TorusOptions,
    ) -> Result<Self>;
    fn create_canonical(
        k: &Kernel,
        origin: &Axis2Placement,
        major_radius: f64,
        minor_radius: f64,
        opts: TorusOptions,
        anal_uv_domain: Option<&Extent2d>,
    ) -> Result<Self>;
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()>;
    fn adjust_step_uv_domain(
        &mut self,
        k: &Kernel,
        new_step_uv_domain: &Extent2d,
    ) -> Result<()>;
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_plane_owned(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)>;
    fn intersect_with_plane_owned_into(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        out: &mut SurfaceIntersection,
    ) -> Result<bool>;
    fn trim_with_domain(&mut self, k: &Kernel, new_nurb_uv_domain: &Extent2d) -> Result<()>;
    fn of_support(
        k: &Kernel,
        placement: Axis2Placement,
        major: f64,
        minor: f64,
        form: &BSplineSurface,
    ) -> Result<Option<Self>>;
    fn on_support(
        &mut self,
        k: &Kernel,
        placement: Axis2Placement,
        major: f64,
        minor: f64,
        form: BSplineSurface,
    ) -> Result<()>;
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
    fn is_nurb_surface_torus(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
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

impl TorusInGeometry9 for Torus {
    /// The torus centred at `origin` with major circle start `x_axis` and 90 degree
    /// direction `y_axis` over `anal_uv_domain` (major by minor angles in degrees),
    /// without NURB (constructor). Without `opts.circle_nurb` the generator is the
    /// minor circle at `origin + major_radius x_axis` in the plane of `x_axis` and
    /// `x_axis x y_axis` over the domain's V interval, inside out with
    /// `opts.inside_out` (`SmCircle::CreateCanonical`); the generator is then not
    /// tested for planarity (it is marked planar). The surface's own inside-out flag is
    /// its generator's (WR-500; upstream leaves it `false`): `opts.inside_out` for the
    /// circle made here, the given curve's own for `opts.circle_nurb`.
    ///
    /// # Errors
    ///
    /// Those of the circle (a minor radius not above `SM_EFF_ZERO`, where upstream
    /// dereferences the null circle) and of [`SurfOfRevolution::new`] for a given
    /// generator.
    fn new(
        k: &Kernel,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_uv_domain: Extent2d,
        major_radius: f64,
        minor_radius: f64,
        opts: TorusOptions,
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
            base.base
                .set_b_spline_surface_form(BSplineSurfaceForm::SurfOfRevolution);

            // Domain limits
            let gen_ivl = anal_uv_domain.v_interval();

            // when not given a GenCurve to use: get minor circle parameters
            let circle_center = origin + major_radius * x_axis;
            let circle = Ellipse::create_canonical_circle(
                k,
                &Axis2Placement::new(circle_center, x_axis, x_axis.cross(y_axis)),
                minor_radius,
                Some(&gen_ivl),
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

        // (the self-intersection test of a major radius below the minor radius only
        // warns upstream); not upstream (WR-500): the surface is inside out with its
        // generator, the circle made inside out with `opts.inside_out` or the one given
        let inside_out = base.gen_curve.as_ref().is_some_and(Curve::inside_out_bit);
        Ok(Self {
            base,
            major_radius,
            minor_radius,
            inside_out,
        })
    }

    /// The torus of `origin` (centre, sweep start and 90 degree directions) and the two
    /// radii over `anal_uv_domain` (default `[0, 360] x [0, 360]`) with its NURB made
    /// (`CreateCanonical`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a radius not above `SM_EFF_ZERO` (or NaN) and when the NURB could
    /// not be made; those of [`Self::new`].
    fn create_canonical(
        k: &Kernel,
        origin: &Axis2Placement,
        major_radius: f64,
        minor_radius: f64,
        opts: TorusOptions,
        anal_uv_domain: Option<&Extent2d>,
    ) -> Result<Self> {
        // non-positive minor or major -> genuinely degenerate (no valid NURB)
        if minor_radius.is_nan()
            || minor_radius <= EFF_ZERO
            || major_radius.is_nan()
            || major_radius <= EFF_ZERO
        {
            return Err(SolidError::surface(
                OP_CANONICAL,
                SurfaceFailure::RadiusNotPositive,
            ));
        }

        // In the future, allow user to specify angles
        let domain = anal_uv_domain
            .copied()
            .unwrap_or(Extent2d::from_bounds(0.0, 0.0, 360.0, 360.0));

        let mut torus = Self::new(
            k,
            origin.origin(),
            origin.x_axis(),
            origin.y_axis(),
            domain,
            major_radius,
            minor_radius,
            opts,
        )?;

        // Build NURB; fail cleanly rather than leak a null-NURB object.
        match torus.make_nurb(k) {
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
        if torus.base.base.gw_nurb().is_none() {
            return Err(SolidError::surface(
                OP_CANONICAL,
                SurfaceFailure::Defect {
                    why: "the torus's make_nurb returned success yet left no NURB, though on \
                          success it sets the NURB of the revolution it builds",
                },
            ));
        }
        Ok(torus)
    }

    /// Maps the NURB domain onto `trim_domain` without changing the shape
    /// (`SmSurfOfRevolution::Reparameterize`, the NURB made first when missing with
    /// the torus's iso circles) and rebuilds the generator and the polar converter.
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::reparameterize`].
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()> {
        // (GetOrCreateGwNurbPointer: the virtual MakeNurb when missing, status ignored)
        if self.base.base.gw_nurb().is_none() {
            ignore_status(self.make_nurb(k))?;
        }
        let shape = self.shape();
        self.base
            .reparameterize_using(k, trim_domain, &|s, k, p, t| {
                Ok(iso_curve(s, shape, k, p, t, None, false)?.curve)
            })
    }

    /// Sets the STEP domain and rebuilds the NURB and the polar converter
    /// (`SmSurfOfRevolution::AdjustSTEPUVDomain` on a torus: its virtual `MakeNurb`
    /// and `Reparameterize` make the torus's iso circles).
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
                Ok(iso_curve(s, shape, k, p, t, None, false)?.curve)
            })
    }

    /// The special-case intersection with `plane` and whether the general intersector
    /// is still needed (`SmSurfOfRevolution::IntersectWithPlane` on a torus): the
    /// inherited body, its sweep iso circles (a plane normal to the axis) made by the
    /// torus's `CreateIsoParametricCurve` override. The plane is taken as without
    /// owner, as for [`SurfOfRevolution::intersect_with_plane`].
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::intersect_with_plane`] and of the torus's iso
    /// circles.
    fn intersect_with_plane(
        &self,
        k: &Kernel,
        plane: &Plane,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        self.intersect_with_plane_owned(
            k,
            plane,
            PlaneOwner::NoFace,
            other_uv_domain,
            approx_tol_3d,
        )
    }

    /// [`Torus::intersect_with_plane`] with the plane's owner: its box is expanded by
    /// the tolerance of the plane's face (`GetFace()->GetTolerance()`).
    ///
    /// # Errors
    ///
    /// Those of [`Torus::intersect_with_plane`]; [`SolidError::Unported`]
    /// (`SmFace::GetTolerance`) for a plane with a face whose tolerance is not cached.
    fn intersect_with_plane_owned(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        let shape = self.shape();
        self.base.intersect_with_plane_owned_using(
            k,
            plane,
            plane_owner,
            other_uv_domain,
            approx_tol_3d,
            &|s, k, p, t| Ok(iso_curve(s, shape, k, p, t, None, false)?.curve),
        )
    }

    /// [`Torus::intersect_with_plane_owned`] into `out` (reset first). On an error `out`
    /// keeps what was appended before it, as upstream leaves its output arrays.
    fn intersect_with_plane_owned_into(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        out: &mut SurfaceIntersection,
    ) -> Result<bool> {
        let shape = self.shape();
        self.base.intersect_with_plane_owned_using_into(
            k,
            plane,
            plane_owner,
            other_uv_domain,
            approx_tol_3d,
            &|s, k, p, t| Ok(iso_curve(s, shape, k, p, t, None, false)?.curve),
            0.0,
            out,
        )
    }

    /// Trims to the NURB domain `new_nurb_uv_domain` (`SmSurfOfRevolution::TrimWithDomain`
    /// on a torus): the inherited body with the torus's `ConvertUVFromNURBSToSTEP` and iso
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
            &|s, k, p, t| Ok(iso_curve(s, shape, k, p, t, None, false)?.curve),
        )
    }

    /// Not upstream: the torus of a support's own numbers (its placement and two radii) on its
    /// NURBS form `form`, parametrised as the form is, with nothing fitted to the form.
    ///
    /// The support says where the axis and the tube are. What is left to read off the form is
    /// its conventions, and the form's control points and its first meridian give them about
    /// that axis ([`Self::conventions_on`]); [`Self::on_support`] then carries the numbers on
    /// them. The recogniser ([`Self::is_nurb_surface_torus`]) is not asked: it finds a torus
    /// only where it can fit one within its tolerance, from circles through three points of
    /// each iso curve, and a tube that shows a short arc does not fix its circle (the centre
    /// is good to about the points' rounding over the square of the arc, so the meridians'
    /// fitted planes no longer meet in one line: a tube of radius 13.7 that shows 0.1 degrees
    /// is found nowhere). Where it does find the torus, its conventions are the ones read
    /// here, so the surface made is the same to the last bit.
    ///
    /// The result is not proved here: the caller proves that the form lies on it and that it
    /// evaluates as the form (`AnalyticSupport::build`). `None` where the form gives no
    /// reading (it is not rational of degree 2 both ways, an end meridian lies on the axis, or
    /// a call the reading makes fails).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`], cancellation and a spent work budget from the reading; those
    /// of [`Self::on_support`].
    fn of_support(
        k: &Kernel,
        placement: Axis2Placement,
        major: f64,
        minor: f64,
        form: &BSplineSurface,
    ) -> Result<Option<Self>> {
        let read = match Self::conventions_on(k, &placement, major, minor, form) {
            Ok(Some(read)) => read,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(None) | Err(_) => return Ok(None),
        };
        // the frame and sweep the form's end meridians have about the support's axis, as a
        // recognised torus carries them: `on_support` reads only their sides from them
        let mut base = SurfOfRevolution::empty();
        base.planar_generator = true;
        base.position = Axis2Placement::new(placement.origin(), read.x, read.y);
        base.anal_uv_domain = Extent2d::from_bounds(read.sweep.min(), 0.0, read.sweep.max(), 360.0);
        base.swap_uv = read.swap_uv;
        let mut torus = Self {
            base,
            major_radius: major,
            minor_radius: minor,
            inside_out: read.inside_out,
        };
        torus.on_support(k, placement, major, minor, form.copy())?;
        Ok(Some(torus))
    }

    /// Carry a stored support on this torus's parametrisation (the one [`Self::of_support`]
    /// read off the form, or a recognised one). Both converters must use the support's
    /// circle, not the independently fitted circle recognition found.
    fn on_support(
        &mut self,
        k: &Kernel,
        placement: Axis2Placement,
        major: f64,
        minor: f64,
        form: BSplineSurface,
    ) -> Result<()> {
        let domain = form.natural_uv_domain();
        let generator = form
            .create_iso_parametric_curve(
                k,
                if self.base.swap_uv {
                    SurfParamType::V
                } else {
                    SurfParamType::U
                },
                if self.base.swap_uv {
                    domain.v_min()
                } else {
                    domain.u_min()
                },
                IsoCurveOptions::default(),
            )?
            .curve;
        let interval = generator.natural_interval();
        let x = placement.x_axis();
        let z = placement.z_axis();
        let centre = placement.origin() + x * major;
        let (v0, v1) = torus_gen_curve_interval(
            [x, generator.evaluate_point(interval.min())? - centre],
            [x, generator.evaluate_point(interval.max())? - centre],
            z,
            self.inside_out,
            EFF_ZERO_DEG,
        )?;
        // The fitted sweep interval carries the fitted axis's error too. Its ends
        // must come from the form's meridians about the installed support's axis.
        let d = self.base.anal_uv_domain;
        let (_, _, sweep) = sweep_frame(
            placement.origin(),
            z,
            fitted_sides(&self.base.position, d.u_interval()),
            meridians(&form, self.base.swap_uv)?,
        )
        .ok_or_else(|| {
            SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::MeridianOnAxis,
                },
            )
        })?;
        let circle = Ellipse::new_circle(
            k,
            centre,
            x,
            z,
            Extent1d::from_min_max(v0, v1),
            minor,
            &EllipseOptions {
                dim: 3,
                nurb: Some(&generator),
                inside_out: self.inside_out,
            },
        )?;
        let tube = circle.step_interval();
        self.base.anal_uv_domain =
            Extent2d::from_bounds(sweep.min(), tube.min(), sweep.max(), tube.max());
        self.base.gen_curve = Some(Curve::from(circle));
        self.base.position = placement;
        self.major_radius = major;
        self.minor_radius = minor;
        self.base.base = form;
        self.rebuild_polar_converter(k)
    }

    /// The torus offset by `signed_offset_distance` along the NURB normal
    /// (`CreateOffsetSurface`): a copy with the minor radius changed by the distance
    /// (negated by each of [`SurfOfRevolution::swap_uv`] and [`Self::inside_out`]),
    /// the generator scaled about its centre and every NURB control point scaled from
    /// the torus origin and moved back towards the axis to keep the major radius.
    /// `None` when the new minor radius is
    /// below `approx_tol_3d`.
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
        // get new radius
        let old_min_radius = self.minor_radius;
        let new_min_radius = self.minor_radius + self.offset_sign() * signed_offset_distance;

        // skip building degenerate or negative radius minor circles
        if new_min_radius < approx_tol_3d {
            return Ok(None);
        }

        // copy the current torus
        let mut off = self.clone();

        // change the minor radius
        off.minor_radius = new_min_radius;

        // scale the NewTorus->GenCurve about circle center
        if off.base.gen_curve.is_some() {
            let circle_origin = gen_circle(off.base.gen_curve.as_ref(), OP_OFFSET)?
                .position
                .origin();
            let scale = new_min_radius / old_min_radius;
            let move_vec = (1.0 - scale) * circle_origin;
            let scale_vec = Vec3::new(scale, scale, scale);
            let mut mv = Axis2Placement::IDENTITY;
            mv.translate(move_vec);
            if let Some(gen) = off.base.gen_curve.as_mut() {
                ignore_status(gen.transform(k, &mv, Some(scale_vec)))?;
            }
        }

        // rebuild the underlying Nurb Surface: just move the Nurb Points
        let origin = self.base.position.origin();
        let z_axis = self.base.position.z_axis();
        let mut first_vec_p_size = 0.0;

        // offset the nurb by combining a scale and a translate
        let scale = new_min_radius / old_min_radius;
        let trans = (1.0 - scale) * self.major_radius;

        let swap_uv = self.base.swap_uv;
        let off_nurb = off
            .base
            .base
            .nurb
            .as_mut()
            .ok_or_else(|| SolidError::surface(OP_OFFSET, SurfaceFailure::NoNurb))?;
        let ix = off_nurb.indices();

        // For every m_pNurb ControlPoint - make inner iteration the Sweep direction
        let (i_cnt, j_cnt) = if swap_uv { (ix.n, ix.m) } else { (ix.m, ix.n) };
        for ii in 0..=i_cnt {
            // move every control point on this sweep curve row
            for jj in 0..=j_cnt {
                // get Control Point Euclidean position
                let (a, b) = if swap_uv { (ii, jj) } else { (jj, ii) };
                let cp = off_nurb.cpt_mut(a, b)?;
                let euclid = to_euclid(*cp);

                // get scale and move directions for this ControlPoint
                let vec = Vec3::new(
                    euclid.x - origin.x,
                    euclid.y - origin.y,
                    euclid.z - origin.z,
                );
                let mut vec_p = vec - vec.dot(z_axis) * z_axis;

                // scale VecP so that the translates are larger in the corners
                if jj == 0 {
                    first_vec_p_size = vec_p.length();
                }
                // (upstream's operator/, not the guarded operator/=)
                vec_p = Div::div(vec_p, first_vec_p_size);

                // move the ControlPoint
                cp.x = (origin.x + vec.x * scale + vec_p.x * trans) * cp.w;
                cp.y = (origin.y + vec.y * scale + vec_p.y * trans) * cp.w;
                cp.z = (origin.z + vec.z * scale + vec_p.z * trans) * cp.w;
            }
        }
        Ok(Some(off))
    }

    /// The NURB parameters of the STEP parameters `step_uv` (`ConvertUVFromSTEPToNURBS`):
    /// the major angle through the polar converter, the minor angle through the
    /// generator circle's conversion, swapped with [`SurfOfRevolution::swap_uv`].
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

        // (Torus GenCurves are centred on 0: the PolarParam is the StepParam)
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

    /// The torus with the parameterisation of `test` when `test` is one
    /// (`IsNurbSurfaceTorus`): a rational surface of degree 2 both ways whose
    /// constant-u and constant-v iso curves are circles ([`test_for_iso_circles`] at
    /// `tolerance_scale * ANALYTIC_TOL_SCALE * SM_EFF_ZERO * (1 + |corner points|)` and
    /// the angle tolerance `SM_EFF_ZERO_SQRT * tolerance_scale`), those in one direction
    /// on parallel planes (not one plane) and those in the other on planes through a
    /// common line (the axis); both radii above `SM_EFF_ZERO`. The torus is built from
    /// the circles found, its generator the minor circle over the NURB's first iso
    /// curve, and takes the NURB domain of `test` (through [`Self::reparameterize`]).
    /// `None` when `test` is not a torus (upstream default scale `1`).
    ///
    /// The torus then keeps a copy of `test`'s NURB and rebuilds its analytic data from
    /// it (`SetFromGwNurb`; WR-493: upstream keeps the NURB made from the fitted
    /// circles), except where that rebuild's horn snap would move its radii off the NURB
    /// by more than the test's tolerance: there it keeps the NURB made from the fitted
    /// circles, as upstream (#18195). The generator's interval is measured signed (WR-408;
    /// a failed angle is not a torus), and the major radius is measured from the torus
    /// origin (WR-501).
    ///
    /// # Errors
    ///
    /// Upstream's `SER` statuses (returned as a `TRUE` result without torus): those of
    /// the evaluations, the iso-circle tests, the iso curve and the circle, and of the
    /// constructor; `InvalidInput` when an iso-circle output upstream would read is
    /// missing.
    fn is_nurb_surface_torus(
        k: &Kernel,
        test: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>> {
        // no work - not a degree 2 rational surface in both directions
        if test.degree(SurfParamType::U) != 2
            || test.degree(SurfParamType::V) != 2
            || !test.is_rational()
        {
            return Ok(None);
        }

        // evaluate Nurb min/max domain points
        let nurb_uv_domain = test.natural_uv_domain();
        let nurb_min_point = test.evaluate_point(nurb_uv_domain.min())?;
        let nurb_max_point = test.evaluate_point(nurb_uv_domain.max())?;

        // scale zero value
        let scaled_zero = tolerance_scale
            * ANALYTIC_TOL_SCALE
            * EFF_ZERO
            * (1.0 + nurb_min_point.max_dimension() + nurb_max_point.max_dimension());
        let ang_tol = EFF_ZERO_SQRT * tolerance_scale;

        // test the sequences of V Direction (U Constant) and U Direction (V Constant)
        // isoCurves for circularity and parallelism; quit when not a torus (not upstream:
        // the direction with fewer knots first, #25640)
        let Some((iso_u, iso_v)) = iso_circles_both_ways(k, test, scaled_zero, ang_tol)? else {
            return Ok(None);
        };

        // see if we have a U or a V oriented torus
        let is_torus_with_swap_uv = iso_u.parallel_planes && !iso_u.same_plane && iso_v.common_axis;
        let is_torus_no_swap_uv = iso_v.parallel_planes && !iso_v.same_plane && iso_u.common_axis;

        // quit when not a properly oriented torus
        if !is_torus_with_swap_uv && !is_torus_no_swap_uv {
            return Ok(None);
        }

        // locals
        let min_uv = nurb_uv_domain.evaluate(0.0, 0.0);
        let missing = || SolidError::invalid_input(OP_NURB_TORUS, "iso circle output not written");

        // Get torus position and parameters: the frame where all circles are parallel,
        // and the one where all circle planes intersect on a common line
        let (swap_uv, ref_iso, other_iso) = if is_torus_no_swap_uv {
            (false, &iso_v, &iso_u)
        } else {
            (true, &iso_u, &iso_v)
        };
        let ref_frame = ref_iso.reference_frame.ok_or_else(missing)?;
        let other_frame = other_iso.reference_frame.ok_or_else(missing)?;
        let min_rad = other_iso.radius.ok_or_else(missing)?;
        let common_point = other_iso.common_line_point.ok_or_else(missing)?;
        let common_vec = other_iso.common_line_vec.ok_or_else(missing)?;

        // get torus origin = MinorCircleCenter projected onto common line
        let torus_origin =
            common_point + common_vec.dot(other_frame.origin() - common_point) * common_vec;

        // not upstream (#3199): the x axis and the sweep interval from the form's own first
        // sweep row's ends about the axis (`sweep_frame`), not from `is_arc`'s fit of it
        let Some((torus_x_axis, torus_y_axis, sweep_ivl)) = sweep_frame(
            torus_origin,
            ref_frame.z_axis(),
            fitted_sides(&ref_frame, ref_iso.angles.ok_or_else(missing)?),
            meridians(test, swap_uv)?,
        ) else {
            return Ok(None);
        };

        // get torus orientation and size
        // not upstream (WR-501, #1470; tangency-labs/smlib@6136a04): the major radius runs
        // from the torus origin, not from the first sweep circle's centre, which lies off
        // the equator when the tube does not start there
        let major_vec = other_frame.origin() - torus_origin;
        let maj_rad = major_vec.length();
        let torus_z_axis = ref_frame.z_axis(); // the frame where all circles are parallel

        // torus must have positive radii
        if min_rad <= EFF_ZERO || maj_rad <= EFF_ZERO {
            return Ok(None);
        }

        // Check GenCurve minor circle rotation direction, its y axis is either +/-
        // sweepCircle z
        let minor_orientation = other_frame.z_axis().cross(major_vec);
        let inside_out = torus_z_axis.dot(minor_orientation) < 0.0;

        // project Nurb Min/Max Point to Torus XY plane to get vec to Center of each
        // GenCurve
        let min_plane_point = point_project_to_plane(nurb_min_point, torus_origin, torus_z_axis);
        let max_plane_point = point_project_to_plane(nurb_max_point, torus_origin, torus_z_axis);
        let start_for_min_angle = (min_plane_point - torus_origin).unitize_or_z();
        let start_for_max_angle = (max_plane_point - torus_origin).unitize_or_z();
        let min_origin = torus_origin + maj_rad * start_for_min_angle;
        let max_origin = torus_origin + maj_rad * start_for_max_angle;

        // Get Vec from Nurb Min/Max points to each genCurve origin
        let vec_min = nurb_min_point - min_origin;
        let vec_max = nurb_max_point - max_origin;

        // get GenCurve min and max angles measured from each GenCurve's origin and start
        // vector
        // not upstream (WR-408, tangency-labs/solidcore#1112): signed angles; a failed
        // angle is not a torus, as the fork. Zero is SM_EFF_ZERO_DEG
        // (tangency-labs/smlib@40344bf, #1471): the ends carry the rounding of their
        // coordinates, so a closed tube's ends differ by ~1e-12 degrees
        let (gen_angle_min, gen_angle_max) = match torus_gen_curve_interval(
            [start_for_min_angle, vec_min],
            [start_for_max_angle, vec_max],
            torus_z_axis,
            inside_out,
            tube_ends_zero_deg(scaled_zero, min_rad),
        ) {
            Ok(ivl) => ivl,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(None),
        };

        // Get GenCurve Isoparameter Curve
        let gen_curve_iso = test.create_iso_parametric_curve(
            k,
            if swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            },
            if swap_uv { min_uv.y } else { min_uv.x },
            IsoCurveOptions::default(),
        )?;
        let circle = Ellipse::new_circle(
            k,
            min_origin,
            start_for_min_angle,
            torus_z_axis,
            Extent1d::from_min_max(gen_angle_min, gen_angle_max),
            min_rad,
            &EllipseOptions {
                dim: 3,
                nurb: Some(&gen_curve_iso.curve),
                inside_out,
            },
        )?;

        // The ellipse finalizes its angles against the retained NURB. The surface
        // must use that same interval, rather than the provisional seam-snapped ends.
        let tube = circle.step_interval();
        let anal_uv_domain =
            Extent2d::from_bounds(sweep_ivl.min(), tube.min(), sweep_ivl.max(), tube.max());

        // build a new torus with given GenCurve to force parameterization compatibility
        //    constant U Curve orientations,
        //    constant V Curve centers and radius,
        //    and computed domain
        let fitted = || -> Result<Self> {
            let mut torus = Self::new(
                k,
                torus_origin,
                torus_x_axis,
                torus_y_axis,
                anal_uv_domain,
                maj_rad,
                min_rad,
                TorusOptions {
                    swap_uv,
                    inside_out,
                    circle_nurb: Some(Curve::from(circle.clone())),
                },
            )?;
            // (error recovery: the constructor always stores the given generator)

            // reparameterize the NURB so that AnalyticSurface->NurbDomain ==
            // InputSurface->NurbDomain (status ignored)
            ignore_status(torus.reparameterize(k, &test.natural_uv_domain()))?;
            Ok(torus)
        };
        let mut torus = fitted()?;

        // not upstream (WR-493; the SolidCraft fork's tangency-labs/smlib@7ea6a96): the
        // torus keeps the NURB tested (SetFromGwNurb, whose rebuild's status is ignored).
        // (`test` has a NURB: without one its degrees are 0 and the degree test above
        // returned `None`; the error is kept for a NURB-less surface all the same.)
        let nurb = test.gw_nurb().ok_or_else(|| {
            Failure::new(
                OP_NURB_TORUS,
                SurfaceFailure::Defect {
                    why: "the tested surface has no NURB after the torus was fitted to it, \
                              though without one its degrees are 0 and the fit's degree test \
                              returns no torus",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        torus.base.base.nurb = Some(copy_nurb_surface(nurb)).into();
        torus.base.base.nurb_is_borrowed = false;
        ignore_status(torus.rebuild_step_from_nurb_parameters(k))?;

        // not upstream (#18195): the rebuild's horn-torus snap (the fork's af7a4d9) merges
        // radii within its own tolerance, a thousand times the one the circles were found
        // at here (2e-2 a hundred thousand units from the origin). A torus whose radii the
        // rebuild moved by more than this test's tolerance no longer lies on the NURB it
        // keeps. It keeps the NURB made from its fitted circles instead, as upstream does:
        // that torus lies on its own NURB, and the circles were found on `test` within this
        // test's tolerance. A ring torus whose tube comes within a rounding of its axis (a
        // fillet whose writer kept the major radius a hair above the minor) stays a torus.
        if (torus.major_radius() - maj_rad).abs() > scaled_zero
            || (torus.minor_radius() - min_rad).abs() > scaled_zero
        {
            torus = fitted()?;
        }

        // (Notify(SM_NO_COPY) copies the test surface's attributes: not modelled)
        Ok(Some(torus))
    }

    /// Rebuilds the generator, radii, inside-out flag, placement, swap flag, STEP
    /// domain and polar converter from the NURB (`RebuildSTEPFromNURBParameters`): the
    /// NURB must be rational of degree 2 both ways with circular iso curves, those in
    /// one direction on parallel planes and those in the other on planes through a
    /// common line (the axis). Nothing changes when the constant-u iso curves are not
    /// circles.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for another degree or a non-rational NURB, iso circles without the
    /// torus orientation or a degenerate generator; `InvalidInput` when an iso-circle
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

        // quit when not a torus (upstream returns FALSE, i.e. SM_SUCCESS)
        if !iso_u.found_circles {
            return Ok(());
        }

        // test sequence of U Direction (V Constant) isoCurves
        let iso_v = test_for_iso_circles(k, srf, SurfParamType::V, scaled_zero, ang_tol)?;

        // see if we have a U or a V oriented torus
        let is_torus_with_swap_uv = iso_u.parallel_planes && iso_v.common_axis;
        let is_torus_no_swap_uv = iso_v.parallel_planes && iso_u.common_axis;

        // quit when not a properly oriented torus
        if !is_torus_with_swap_uv && !is_torus_no_swap_uv {
            return Err(SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::IsoCirclesNotOfKind,
                },
            ));
        }

        // locals
        let min_uv = nurb_uv_domain.evaluate(0.0, 0.0);
        let missing = || SolidError::invalid_input(OP_REBUILD, "iso circle output not written");

        // Get torus position and parameters
        let (swap_uv, ref_iso, other_iso) = if is_torus_no_swap_uv {
            // frame where all circles are parallel / where all circle planes intersect
            // on a common line
            (false, &iso_v, &iso_u)
        } else {
            (true, &iso_u, &iso_v)
        };
        let mut ref_frame = ref_iso.reference_frame.ok_or_else(missing)?;
        let other_frame = other_iso.reference_frame.ok_or_else(missing)?;
        let min_rad = other_iso.radius.ok_or_else(missing)?;
        let common_point = other_iso.common_line_point.ok_or_else(missing)?;
        let common_vec = other_iso.common_line_vec.ok_or_else(missing)?;

        // get torus origin = MinorCircleCenter projected onto common line
        let torus_origin =
            common_point + common_vec.dot(other_frame.origin() - common_point) * common_vec;

        // not upstream (#3199): the x axis and the sweep interval from the form's own first
        // sweep row's ends about the axis (`sweep_frame`), not from `is_arc`'s fit of it
        let (x_axis, y_axis, sweep_ivl) = sweep_frame(
            torus_origin,
            ref_frame.z_axis(),
            fitted_sides(&ref_frame, ref_iso.angles.ok_or_else(missing)?),
            meridians(srf, swap_uv)?,
        )
        .ok_or_else(|| {
            SolidError::surface(
                OP_REBUILD,
                SurfaceFailure::NurbNotAnalytic {
                    check: AnalyticCheck::MeridianOnAxis,
                },
            )
        })?;

        // Install the origin into pRefFrame.  // [B328]
        let _ = ref_frame.set_canonical(torus_origin, x_axis, y_axis);

        // get torus orientation and size
        let major_vec = other_frame.origin() - ref_frame.origin();
        let mut maj_rad = major_vec.length();

        // not upstream (the fork's tangency-labs/smlib af7a4d9, WR-697): a torus whose
        // generator circles reach the axis is a horn torus (major radius = minor radius),
        // as a revolved circle that reaches the axis is. The two radii, fitted to
        // different iso-circles, differ in their last bits, and a spindle torus's tube
        // would cross the axis there.
        if (maj_rad - min_rad).abs() <= scaled_zero {
            maj_rad = min_rad;
        }

        // Check GenCurve minor circle rotation direction, its y axis is either +/-
        // sweepCircle z
        let torus_z_axis = ref_frame.z_axis();
        let minor_orientation = other_frame.z_axis().cross(major_vec);
        let inside_out = torus_z_axis.dot(minor_orientation) < 0.0;

        let (start_for_min_angle, start_for_max_angle) = {
            // not upstream (the fork's af7a4d9, WR-697): the vec to the Center of the
            // GenCurve at the Nurb Min/Max sweep parameter is the vec to that GenCurve's
            // own center, the circle through three of its points. The Nurb Min/Max Point
            // projected to the Torus XY plane is, on a horn torus whose domain ends where
            // its generators touch the axis, the axis itself: no direction.
            let mut starts = [Vec3::default(); 2];
            for (end, start) in [0.0, 1.0].into_iter().zip(starts.iter_mut()) {
                let sweep = if swap_uv {
                    nurb_uv_domain.evaluate(0.0, end).y
                } else {
                    nurb_uv_domain.evaluate(end, 0.0).x
                };
                let mut on_gen = [Point3::default(); 3];
                for (at, on) in [0.0, 1.0, 2.0].into_iter().zip(on_gen.iter_mut()) {
                    let gen = if swap_uv {
                        nurb_uv_domain.evaluate(at / 3.0, 0.0).x
                    } else {
                        nurb_uv_domain.evaluate(0.0, at / 3.0).y
                    };
                    *on = srf.evaluate_point(if swap_uv {
                        Point2::new(gen, sweep)
                    } else {
                        Point2::new(sweep, gen)
                    })?;
                }
                let [p0, p1, p2] = on_gen;
                let circle = circle_from_3_points(p0, p1, p2, 3, false)?;
                let plane_point = point_project_to_plane(circle.center, torus_origin, torus_z_axis);
                // a GenCurve's center is never on the axis
                *start = (plane_point - torus_origin).unitize()?;
            }
            let [min_start, max_start] = starts;
            (min_start, max_start)
        };
        let min_origin = torus_origin + maj_rad * start_for_min_angle;
        let max_origin = torus_origin + maj_rad * start_for_max_angle;

        // Get Vec from Nurb Min/Max points to each genCurve origin
        let vec_min = nurb_min_point - min_origin;
        let vec_max = nurb_max_point - max_origin;

        // not upstream (WR-408, tangency-labs/solidcore#1112): signed angles
        let (gen_angle_min, gen_angle_max) = torus_gen_curve_interval(
            [start_for_min_angle, vec_min],
            [start_for_max_angle, vec_max],
            torus_z_axis,
            inside_out,
            tube_ends_zero_deg(scaled_zero, min_rad),
        )?;

        // Get GenCurve Isoparameter Curve
        let gen_curve_iso = srf.create_iso_parametric_curve(
            k,
            if swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            },
            if swap_uv { min_uv.y } else { min_uv.x },
            IsoCurveOptions::default(),
        )?;
        let circle = Ellipse::new_circle(
            k,
            min_origin,
            start_for_min_angle,
            torus_z_axis,
            Extent1d::from_min_max(gen_angle_min, gen_angle_max),
            min_rad,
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

        // The ellipse finalizes its angles against the retained NURB. The surface
        // must use that same interval, rather than the provisional seam-snapped ends.
        let tube = circle.step_interval();
        let anal_uv_domain =
            Extent2d::from_bounds(sweep_ivl.min(), tube.min(), sweep_ivl.max(), tube.max());

        // set m_pGenCurve
        self.base.gen_curve = Some(Curve::from(circle));

        // set Analytic parameters
        self.major_radius = maj_rad;
        self.minor_radius = min_rad;
        self.inside_out = inside_out;
        self.base.planar_generator = true;
        self.base.position = ref_frame;
        self.base.swap_uv = swap_uv;
        self.base.anal_uv_domain = anal_uv_domain;

        // Set PolarConverter from Nurb midPoint rotation isoParamCurve (status ignored)
        ignore_status(self.rebuild_polar_converter(k))?;
        Ok(())
    }

    /// Scales the radii by the optional uniform `scale`, then transforms the surface of
    /// revolution (`Transform`). The identity placement with no or unit scale changes
    /// nothing.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a non-uniform scale or one below `SM_EFF_ZERO`;
    /// [`SolidError::Unported`] from `SmSurfOfRevolution::Transform` (whose other
    /// statuses upstream ignores), after the radii are scaled.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_notifying(k, rotate_n_move, scale, &mut |_| Ok(()))
    }

    /// Reads a torus record (`ReadFromDB`): the major radius, the minor radius and the
    /// inside-out flag (one per line in ASCII files), then the surface of revolution
    /// record. Unreadable ASCII values keep their defaults.
    ///
    /// # Errors
    ///
    /// A failed binary read; those of the surface of revolution record
    /// ([`SurfOfRevolution::read_from_db`]).
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // init output object
        let mut torus = Self::empty();

        if db.file_type() == FileType::Ascii {
            if let Some(s) = db.in_stream_mut() {
                extract(s, &mut torus.major_radius);
            }
            db.go_to_next_line();
            if let Some(s) = db.in_stream_mut() {
                extract(s, &mut torus.minor_radius);
            }
            db.go_to_next_line();
            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_int) {
                torus.inside_out = v != 0;
            }
            db.go_to_next_line();
        } else {
            torus.major_radius = db.read_double()?;
            torus.minor_radius = db.read_double()?;
            torus.inside_out = db.read_boolean()? != 0;
        }

        // read the parent object
        torus.base = SurfOfRevolution::read_from_db(k, db, version)?;

        // all done
        Ok(torus)
    }
}

/// The torus is a surface of revolution (an operand of the inherited
/// intersections, converting its domains through its own `ConvertUVFromNURBSToSTEP`).
impl Revolved for Torus {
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

/// The body of `ConvertUVFromNURBSToSTEP` on the surface of revolution `base` of a
/// torus (the trim's `UpdateAnalyticalDomain` reaches it through its base).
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
