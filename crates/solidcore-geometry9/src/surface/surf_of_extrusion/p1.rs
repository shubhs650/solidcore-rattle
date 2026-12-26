// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurfOfExtrusion`, part 1: the surface object ([`SurfOfExtrusion`]) with its
//! constructors, equality, STEP domain adjustment and reparameterisation, the
//! STEP / NURB parameter conversions, STEP evaluation and inversion, the NURB build
//! (`MakeNurb`), the transform, directrices, the fast point drop, the small queries,
//! and the generator intersection of two parallel extrusions
//! ([`intersect_generators`]).
//!
//! Upstream: `source/SMLib/src/SmSurfOfExtrusion.cpp`,
//! `source/SMLib/inc/SmSurfOfExtrusion.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`SurfOfExtrusion`], [`CurveOrientType`]          | `SmSurfOfExtrusion`, `SmCurveOrientType`         |
//! | [`SurfOfExtrusion::new`]                          | `SmSurfOfExtrusion(pGenCurve, crOrigin, crExtrusionVec, crAnalUVDomain, bSwapUV)` |
//! | [`SurfOfExtrusion::new_infinite`]                 | `SmSurfOfExtrusion(pGenCurve, crExtrusionVec, bSwapUV)` |
//! | [`SurfOfExtrusion::empty`]                        | `SmSurfOfExtrusion()`                            |
//! | [`SurfOfExtrusion::copy`], `Clone`                | `SmSurfOfExtrusion(const SmSurfOfExtrusion&)`, `Copy` |
//! | `Drop` (implicit)                                 | `~SmSurfOfExtrusion`                             |
//! | [`SurfOfExtrusion::approx_eq`]                    | `operator==`                                     |
//! | [`SurfOfExtrusion::adjust_step_uv_domain`]        | `AdjustSTEPUVDomain`                             |
//! | [`SurfOfExtrusion::update_analytical_domain`]     | `UpdateAnalyticalDomain`                         |
//! | [`SurfOfExtrusion::reparameterize`]               | `Reparameterize`                                 |
//! | [`SurfOfExtrusion::step_inversion`]               | `STEPInversion`                                  |
//! | [`SurfOfExtrusion::convert_uv_from_step_to_nurbs`], [`SurfOfExtrusion::convert_uv_from_nurbs_to_step`] | `ConvertUVFromSTEPToNURBS`, `ConvertUVFromNURBSToSTEP` |
//! | [`SurfOfExtrusion::create_canonical`]             | `CreateCanonical`                                |
//! | [`SurfOfExtrusion::evaluate_step`], [`SurfOfExtrusion::evaluate_step_point`] | `EvaluateSTEP`, `EvaluateSTEPPoint` |
//! | [`SurfOfExtrusion::canonical`]                    | `GetCanonical`                                   |
//! | [`SurfOfExtrusion::step_linear_param_extent`]     | `GetSTEPLinearParamExtent`                       |
//! | [`SurfOfExtrusion::gen_dir_param_extent`]         | `GetGenDirParamExtent`                           |
//! | [`SurfOfExtrusion::max_analytic_domain`]          | `GetMaxAnalyticDomain`                           |
//! | [`SurfOfExtrusion::extrusion_vector`], [`SurfOfExtrusion::origin`] | `GetExtrusionVector`, `GetOrigin`  |
//! | [`SurfOfExtrusion::create_directrix_from_point`]  | `CreateDirectrixFromPoint`                       |
//! | [`SurfOfExtrusion::drop_point_fast`]              | `DropPointFast`                                  |
//! | [`intersect_generators`], [`GeneratorIntersection`] | `sm_IntersectGenerators` (file static)         |
//! | [`SurfOfExtrusion::make_nurb`]                    | `MakeNurb`                                       |
//! | [`SurfOfExtrusion::transform`]                    | `Transform`                                      |
//! | [`SurfOfExtrusion::is_kind_of`], [`SurfOfExtrusion::TYPE`], [`SurfOfExtrusion::type_code`], [`SurfOfExtrusion::type_string`], [`SurfOfExtrusion::class_string`] | `IsKindOf`, `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`SurfOfExtrusion::step_uv_domain`], [`SurfOfExtrusion::gen_curve`], [`SurfOfExtrusion::set_context`], [`SurfOfExtrusion::toggle_swap_uv_bit`] | `GetSTEPUVDomain`, `GetGenCurve`, `SetContext`, `ToggleSwapUVBit` (inline) |
//! | [`SurfOfExtrusion::set_curve_point`], [`SurfOfExtrusion::set_curve_vec`] | `SetCurvePoint`, `SetCurveVec` (inline, protected) |
//!
//! Deviations:
//! - **Derived class.** `SmSurfOfExtrusion` derives from `SmBSplineSurface`; the base
//!   object is the [`SurfOfExtrusion::base`] field. As a
//!   [`crate::surface::surface::SurfaceKind::SurfOfExtrusion`] the `Surface` dispatchers
//!   run its overrides, else the inherited bodies on that base.
//! - **Generator.** `m_pGenCurve` is a [`Curve`] of a kind derived from
//!   `SmBSplineCurve` (B-spline, ellipse, line, hyperbola, parabola); other kinds are
//!   rejected (`InvalidInput`) where upstream casts. It is `None` only for the empty
//!   I/O surface. Its owner is not set (a free surface has no
//!   [`crate::geom::object::ObjectRef`] to give it). The one place where upstream's
//!   owner matters for these methods, an `SmLine`, `SmHyperbola` or `SmParabola`
//!   generator whose `MakeNurb` (run by `AdjustSTEPInterval` when its interval
//!   changes, or by a lazy line's first `GetCanonical`) reparameterises its NURB to the owner's
//!   [`SurfOfExtrusion::gen_dir_param_extent`], is done here by the surface
//!   (see `adjust_generator_interval` and [`SurfOfExtrusion::make_nurb`]), also where `STEPInversion`'s
//!   `GlobalPointSolveSTEP` of a hyperbola or parabola generator first adjusts it to
//!   the solve interval (upstream on the owned generator itself, which `STEPInversion`
//!   leaves adjusted; here on a copy). An ellipse generator's owner step is
//!   overwritten by `AdjustSTEPInterval`'s own reparameterisation upstream, so it is
//!   not repeated (the knots then agree within rounding, not bit for bit).
//! - **Lazy line owner.** A constructor's `IsLinear` can build a lazy line and
//!   its owning surface through virtual `GetEnds`. `classify_generator` performs
//!   that owner build and retains the domain captured before `GetEnds` for the
//!   remaining `IsLinear` samples; the finite constructor may adjust the line's
//!   interval before storing its classification point.
//! - **Lazy NURB.** Upstream's `const` methods make a missing NURB through
//!   `GetOrCreateGwNurbPointer`; the `&self` methods here cannot. The parameter
//!   conversions return `SM_ERR` without a NURB (call
//!   [`SurfOfExtrusion::make_nurb`] first) instead of reading a `(0, 0, 0, 0)` domain;
//!   `DropPointFast` solves on an evaluation copy with the NURB made, as upstream's
//!   lazy `GetNaturalUVDomain` would;
//!   [`SurfOfExtrusion::gen_dir_param_extent`] reads the NURB as it is (an empty
//!   interval without one). `Reparameterize` and a non-identity `Transform` make it.
//!   Inherited `Surface` evaluation and iso-curve queries go through
//!   `base_with_nurb`, which makes a missing NURB once on a bounded exact copy and
//!   keeps it in the surface's NURB slot, as upstream keeps it on the object (later
//!   readers, copies and `operator==` see it). Upstream's in-place `MakeNurb` also
//!   adjusts the generator's STEP interval to the analytic U interval and makes a lazy
//!   line generator's NURB; that generator state stays on the copy and is not kept.
//!   `Clone` copies the NURB the surface has (knots fixed up, as the copy
//!   constructor), but cannot make a missing one first as upstream's copy constructor
//!   does (`MakeNurb` needs the [`Kernel`]). A lazy
//!   B-spline generator (as returned by the extrusion recogniser) uses the analytic
//!   domain, swapped when needed, for `Surface::natural_uv_domain_if_built`; other lazy
//!   generator kinds still require an explicit `MakeNurb` for that domain query.
//! - **Out-of-bounds evaluation.** `SmTemporaryChangeValue` gives the generator the
//!   surface's out-of-bounds flag for the evaluation / drop; only a B-spline generator
//!   reads it, so only that kind is copied with the flag changed. `STEPInversion`
//!   turns the generator's flag on (upstream permanently, through the `const`
//!   method's pointer); here a copy is used for the solve.
//! - **Clamped STEP parameters.** `EvaluateSTEP` and `EvaluateSTEPPoint` clamp a copy
//!   of the STEP parameters and then evaluate the caller's; the port evaluates the
//!   clamped copy in the analytic UV domain (both bodies ignore `SwapUV`), as their
//!   comment says (WR-61; see
//!   `WR-61`).
//!   `EvaluateSTEP`'s temporary generator out-of-bounds copy and `EvaluateSTEPPoint`'s
//!   use of the generator's own flag are unchanged.
//! - **Arguments.** Out-params become return values; `SmContext` arguments and the
//!   arguments upstream does not use (`EvaluateSTEP`'s side flags) are dropped.
//!   `EvaluateSTEP` entries it does not write are `0` (upstream leaves the caller's
//!   values) and orders above 5 in either direction are `SM_ERR` (upstream only
//!   checks u; v sizes the caller's array). `DropPointFast` names the surface in its
//!   solutions with the caller's `this` handle.
//! - **Statuses.** Calls whose status upstream ignores keep upstream's values, except
//!   that [`SolidError::Unported`] always propagates and a failure whose output
//!   upstream would read uninitialised (a failed generator evaluation, plane test or
//!   parameter conversion) is returned. A failed `IntersectWithLine` in
//!   `CreateDirectrixFromPoint` asks for the general intersection (upstream reads an
//!   unset flag).
//! - **Transform nesting.** The generator transform carries the caller's geometry
//!   depth so volume appends remain subject to the whole-geometry
//!   [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) bound.
//! - **Unported callees.** `STEPInversion` of a
//!   generator not perpendicular to the extrusion uses `SmBSplineSurface::STEPInversion`
//!   (whose solves are in `surface.surface_p1` / `surface.surface_p5`). Those return
//!   [`SolidError::Unported`].
//! - **`sm_IntersectGenerators`** reads `pOpt3DCurves->GetSize()` before checking the
//!   pointer and compares offset curves it may not have set; here a missing curve list
//!   has size 0 and unset offsets compare unequal. A certified isolated
//!   tangent endpoint of the projected generators gives a single tangent
//!   ruling over the sweeps’ overlap (#32311).
pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p1::*;
pub(crate) use ::solidcore_geometry8::surface::surf_of_extrusion::p1::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_line_closest_point, line_plane_intersect,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, LocationType, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{TsectCurveType, SURF_OF_EXTRUSION_TYPE};

/// `GetMaxAnalyticDomain` of a generator.
fn gen_max_analytic_domain(k: &Kernel, c: &Curve) -> Result<Extent1d> {
    match c.kind() {
        CurveKind::BSpline(b) => b.max_analytic_domain(k),
        CurveKind::Ellipse(e) => Ok(e.max_analytic_domain()),
        CurveKind::Line(l) => Ok(l.max_analytic_domain()),
        CurveKind::Hyperbola(h) => Ok(h.max_analytic_domain()),
        CurveKind::Parabola(p) => Ok(p.max_analytic_domain()),
        _ => Err(not_b_spline()),
    }
}

/// Methods of [`SurfOfExtrusion`] that need more than its own crate has.
pub trait SurfOfExtrusionInGeometry9: Sized {
    fn new(
        k: &Kernel,
        gen_curve: Curve,
        origin: Point3,
        extrusion_vec: Vec3,
        anal_uv_domain: Extent2d,
        swap_uv: bool,
    ) -> Result<Self>;
    fn new_infinite(
        k: &Kernel,
        gen_curve: Curve,
        extrusion_vec: Vec3,
        swap_uv: bool,
    ) -> Result<Self>;
    fn classify_generator(
        &mut self,
        k: &Kernel,
        gen: Curve,
        tol: f64,
        plane_point: Point3,
    ) -> Result<()>;
    fn classify(
        &mut self,
        k: &Kernel,
        gen: &Curve,
        tol: f64,
        plane_point: Point3,
        linearity: Option<crate::curve::curve::p5::Linearity>,
    ) -> Result<()>;
    fn create_canonical(k: &Kernel, swept_curve: Curve, extrusion_vec: Vec3) -> Result<Self>;
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d>;
    fn adjust_step_uv_domain(&mut self, k: &Kernel, new_domain: &Extent2d) -> Result<()>;
    fn update_analytical_domain(
        &mut self,
        k: &Kernel,
        new_nurbs_domain: &Extent2d,
    ) -> Result<()>;
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()>;
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2>;
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)>;
    fn create_directrix_from_point(
        &self,
        k: &Kernel,
        point_on_surface: Point3,
        tol: f64,
    ) -> Result<BSplineCurve>;
}

impl SurfOfExtrusionInGeometry9 for SurfOfExtrusion {
    /// The finite surface sweeping `gen_curve` along `extrusion_vec` over
    /// `anal_uv_domain` (generator parameters by extrusion parameters) from `origin`
    /// (a point on the generator), normally without NURB (constructor). A lazy
    /// line may build its owner's NURB during the linearity test. The generator's STEP
    /// interval should equal the domain's U interval and it should not be inside out
    /// (upstream only logs otherwise). The orientation is classified with the tolerance
    /// `ANALYTIC_TOL_SCALE * SM_EFF_ZERO * (1 + |origin| + |P|)` for the generator
    /// point `P` at 45.678% of its natural interval.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a generator not derived from `SmBSplineCurve`; those of the
    /// generator's evaluation and tests (see `Self::classify`).
    fn new(
        k: &Kernel,
        gen_curve: Curve,
        origin: Point3,
        extrusion_vec: Vec3,
        anal_uv_domain: Extent2d,
        swap_uv: bool,
    ) -> Result<Self> {
        gen_base(&gen_curve)?;

        // (the inside-out and STEP interval checks only log upstream)

        // select tol based on origin and mid Point evaluation locations
        let pnt = gen_curve.evaluate_point(k, gen_curve.natural_interval().evaluate(0.45678))?;
        let tol =
            ANALYTIC_TOL_SCALE * EFF_ZERO * (1.0 + origin.max_dimension() + pnt.max_dimension());

        let mut surf = Self {
            base: BSplineSurface::new(),
            gen_curve: None,
            origin,
            extrusion_vec,
            anal_uv_domain,
            orientation: CurveOrientType::Undefined,
            swap_uv,
            curve_point: Vec3::UNDEF,
            curve_vec: Vec3::UNDEF,
        };
        surf.classify_generator(k, gen_curve, tol, pnt)?;
        Ok(surf)
    }

    /// The surface sweeping `gen_curve` infinitely along `extrusion_vec`, without
    /// NURB (constructor, except for the lazy-line owner build described in the module
    /// docs): the origin is the generator's STEP point at 45.678% of its
    /// STEP interval, the domain that interval by `[-SM_INFINITE_PARAMETER,
    /// SM_INFINITE_PARAMETER]`. The orientation is classified with the tolerance
    /// `ANALYTIC_TOL_SCALE * SM_EFF_ZERO * (1 + |origin| + |P|)` for the generator's
    /// natural start point `P`, the perpendicular test through the origin.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a generator not derived from `SmBSplineCurve`; those of the
    /// generator's evaluations and tests (see `Self::classify`).
    fn new_infinite(
        k: &Kernel,
        gen_curve: Curve,
        extrusion_vec: Vec3,
        swap_uv: bool,
    ) -> Result<Self> {
        // (the inside-out check only logs upstream)

        // set m_vOrigin
        let crv_ivl = gen_step_interval(&gen_curve)?;
        let origin = first(&gen_evaluate_step(
            k,
            &gen_curve,
            crv_ivl.evaluate(0.45678),
            0,
        )?)?;

        // set m_vAnalUVDomain for an infinitely long extrusion
        let anal_uv_domain = Extent2d::from_points(
            Point2::new(crv_ivl.min(), -INFINITE_PARAMETER),
            Point2::new(crv_ivl.max(), INFINITE_PARAMETER),
        );

        // select tol based on origin and mid Point evaluation locations
        let pnt = gen_curve.evaluate_point(k, gen_curve.natural_interval().evaluate(0.0))?;
        let tol =
            ANALYTIC_TOL_SCALE * EFF_ZERO * (1.0 + origin.max_dimension() + pnt.max_dimension());

        let mut surf = Self {
            base: BSplineSurface::new(),
            gen_curve: None,
            origin,
            extrusion_vec,
            anal_uv_domain,
            orientation: CurveOrientType::Undefined,
            swap_uv,
            curve_point: Vec3::UNDEF,
            curve_vec: Vec3::UNDEF,
        };
        surf.classify_generator(k, gen_curve, tol, origin)?;
        Ok(surf)
    }

    /// `GetEnds` in `IsLinear` materializes a lazy line's NURB. Its owner call
    /// builds this surface, possibly adjusting the line's STEP interval first.
    fn classify_generator(
        &mut self,
        k: &Kernel,
        mut gen: Curve,
        tol: f64,
        plane_point: Point3,
    ) -> Result<()> {
        let lazy_line =
            matches!(gen.kind(), CurveKind::Line(line) if line.base().gw_nurb().is_none());
        let linearity = if lazy_line {
            // IsLinear snapshots the domain before its virtual GetEnds call.
            let domain = gen.natural_interval();
            self.gen_curve = Some(gen);
            ignore_status(self.make_nurb(k))?;
            gen = self.gen_curve.take().ok_or_else(|| {
                Failure::new(
                    OP_GEN,
                    SurfaceFailure::Defect {
                        why: "the generator is gone after make_nurb, though it was put on the \
                              surface just before and make_nurb edits it in place and never \
                              removes it",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })?;
            let (start, end) = ignored(gen.ends(k))?
                .map_or((Vec3::UNDEF, Vec3::UNDEF), |ends| (ends.start, ends.end));
            Some(gen.is_linear_after_ends(k, tol, false, domain, start, end)?)
        } else {
            None
        };
        self.classify(k, &gen, tol, plane_point, linearity)?;
        self.gen_curve = Some(gen);
        Ok(())
    }

    /// The constructors' orientation classification: linear (`IsLinear(tol)`, its
    /// point and direction kept), not planar (`IsPlanar(tol)`, whose plane point and
    /// normal are kept either way), else by the angle between the plane normal and the
    /// extrusion vector: within `SM_EFF_ZERO_RAD` of `0` or `PI` perpendicular when
    /// the generator lies within `tol` of the plane through `plane_point` normal to
    /// the extrusion (else independent), within it of `PI / 2` coplanar, else
    /// independent. A failed angle is `0`; a zero extrusion vector is unitised to
    /// `(0, 0, 1)` (statuses ignored upstream).
    ///
    /// # Errors
    ///
    /// Those of the linearity and planarity tests and of `IsOnPlane` (whose output
    /// upstream reads even on failure).
    fn classify(
        &mut self,
        k: &Kernel,
        gen: &Curve,
        tol: f64,
        plane_point: Point3,
        linearity: Option<crate::curve::curve::p5::Linearity>,
    ) -> Result<()> {
        // if GenCurve is linear
        let lin = match linearity {
            Some(linearity) => linearity,
            None => gen.is_linear(k, tol, false)?,
        };
        if lin.linear {
            self.curve_point = lin.line_point;
            self.curve_vec = lin.line_tangent;
            self.orientation = CurveOrientType::Linear;
            return Ok(());
        }

        // if GenCurve is non planarity
        let planar = gen.is_planar(k, tol)?;
        self.curve_point = planar.point;
        self.curve_vec = planar.normal;
        if !planar.is_planar {
            self.orientation = CurveOrientType::NotPlanar;
            return Ok(());
        }

        // get angle between curve planeNormal and ExtrusionVec (status ignored)
        let angle_rad = self
            .curve_vec
            .angle_between(self.extrusion_vec)
            .unwrap_or(0.0);

        // When close to perpendicular check by testing curve against plane perp to
        // extrusion vector
        if is_zero_to_tol(angle_rad, EFF_ZERO_RAD) || is_zero_to_tol(angle_rad - PI, EFF_ZERO_RAD) {
            // normalize the extrusion vec (status ignored)
            let extrusion_normal = self.extrusion_vec.unitize_or_z();

            // see if the curve lies on the plane perpendicular to the extrusion vec
            let on = gen_base(gen)?.is_on_plane(plane_point, extrusion_normal, tol, None)?;
            self.orientation = if on.on_plane {
                CurveOrientType::Perpendicular
            } else {
                CurveOrientType::Independent
            };
        } else if is_zero_to_tol(angle_rad - PI / 2.0, EFF_ZERO_RAD) {
            // ExtrusionVec is in plane of ExtrusionVec
            self.orientation = CurveOrientType::Coplanar;
        } else {
            // angle is independent but not perpendicular to ExtrusionVec
            self.orientation = CurveOrientType::Independent;
        }
        Ok(())
    }

    /// The infinite extrusion of `swept_curve` along `extrusion_vec`
    /// ([`Self::new_infinite`], not swapped) with its NURB ([`Self::make_nurb`])
    /// (`CreateCanonical`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::new_infinite`] and [`Self::make_nurb`].
    fn create_canonical(k: &Kernel, swept_curve: Curve, extrusion_vec: Vec3) -> Result<Self> {
        // make an infinitly long extrusion of pSweptCurve
        let mut surf = Self::new_infinite(k, swept_curve, extrusion_vec, false)?;

        // Make the associated m_pNurb Surface
        surf.make_nurb(k)?;
        Ok(surf)
    }

    /// The generator's maximum analytic domain by the STEP V interval expanded by 100
    /// times its length (`GetMaxAnalyticDomain`; a reversed result leaves the STEP
    /// domain, as upstream's `SetMinMax`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the generator's domain.
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d> {
        let mut dom = self.anal_uv_domain;

        // Expand u and v separately.
        let u_dom = gen_max_analytic_domain(k, self.gen()?)?;
        let mut v_dom = dom.v_interval();
        v_dom.expand_relative(100.0);

        let _ = dom.set_min_max_coords(u_dom.min(), v_dom.min(), u_dom.max(), v_dom.max());
        Ok(dom)
    }

    /// Trims the surface to the STEP domain `new_domain` and rebuilds the NURB
    /// (`AdjustSTEPUVDomain`): nothing when the domains agree within `SM_EFF_ZERO`;
    /// else the domain is set, the generator's STEP interval adjusted to its U
    /// interval, the NURB reparameterised to it (transposed with
    /// [`Self::swap_uv`]; status ignored) and remade.
    ///
    /// # Errors
    ///
    /// Those of the generator's interval adjustment and [`Self::make_nurb`].
    fn adjust_step_uv_domain(&mut self, k: &Kernel, new_domain: &Extent2d) -> Result<()> {
        // no work - new UVDomain == current UVDomain
        if new_domain.is_contained_by(&self.anal_uv_domain, EFF_ZERO)
            && self.anal_uv_domain.is_contained_by(new_domain, EFF_ZERO)
        {
            return Ok(());
        }

        // set the new domain
        self.anal_uv_domain = *new_domain;

        // set GenCurve analytic domain from U part of new surface domain
        let u_ivl = self.anal_uv_domain.u_interval();
        self.adjust_gen_step_interval(k, &u_ivl)?;

        // build Nurb domain from Analytic domain
        let mut nurb_domain = *new_domain;
        if self.swap_uv {
            nurb_domain.transpose();
        }

        // set Surface and GenCurve nurb domain (status ignored)
        ignore_status(self.reparameterize(k, &nurb_domain))?;

        // rebuild the associated m_pNurb
        self.make_nurb(k)
    }

    /// Sets the STEP domain from the NURB domain `new_nurbs_domain` without
    /// rebuilding the NURB (`UpdateAnalyticalDomain`): the domain spans the STEP
    /// images of its corners, the generator's STEP interval is adjusted to its U
    /// interval, the generator's knots scaled to the NURB generator interval (status
    /// ignored) and the origin moved to the generator's natural start (status
    /// ignored).
    ///
    /// # Errors
    ///
    /// Those of the corner conversions (upstream ignores them and reads the unset
    /// points) and of the generator's interval adjustment.
    fn update_analytical_domain(
        &mut self,
        k: &Kernel,
        new_nurbs_domain: &Extent2d,
    ) -> Result<()> {
        // convert given NurbUVDomain corners into STEPUVPoints
        let min_anal_uv = self.convert_uv_from_nurbs_to_step(k, new_nurbs_domain.min())?;
        let max_anal_uv = self.convert_uv_from_nurbs_to_step(k, new_nurbs_domain.max())?;

        // Build desired new STEP UVDomain
        self.anal_uv_domain.init();
        self.anal_uv_domain.add_point(min_anal_uv);
        self.anal_uv_domain.add_point(max_anal_uv);

        // set GenCurve analytic domain from U part of new surface Anal domain.
        let u_ivl = self.anal_uv_domain.u_interval();
        let owner_ivl = self.owner_ivl();
        let gen = self
            .gen_curve
            .as_mut()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))?;
        adjust_generator_interval(k, gen, &u_ivl, owner_ivl)?;

        // make sure m_pGenCurve Nurb domain matches crNewNurbsDomain (status ignored)
        let gen_ivl = if self.swap_uv {
            new_nurbs_domain.v_interval()
        } else {
            new_nurbs_domain.u_interval()
        };
        ignore_status(gen_base_mut(gen)?.scale_knot_vector(gen_ivl.min(), gen_ivl.max()))?;

        // recompute a m_vOrigin point to ensure that the origin is still on the genCurve
        if let Some(p) = ignored(gen.evaluate_point(k, gen.natural_interval().min()))? {
            self.origin = p;
        }
        Ok(())
    }

    /// Reparameterises the NURB to `trim_domain` without changing its shape
    /// (`Reparameterize`; `N_SrfReparamToInterval`, status ignored), and the
    /// generator's NURB to its generator interval (status ignored). Nothing when the
    /// STEP domain equals `trim_domain` (as upstream compares them, even swapped). A
    /// missing NURB is made first.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when there is no NURB to reparameterise.
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()> {
        if self.anal_uv_domain.is_contained_by(trim_domain, 0.0)
            && trim_domain.is_contained_by(&self.anal_uv_domain, 0.0)
        {
            return Ok(());
        }

        // new NURB locals
        let rect = Rectangle {
            ul: trim_domain.min().x,
            ur: trim_domain.max().x,
            vb: trim_domain.min().y,
            vt: trim_domain.max().y,
        };

        // GetOrCreateGwNurbPointer: the virtual MakeNurb (status unchecked upstream)
        let mut made = Ok(());
        if self.base.nurb.is_none() {
            made = self.make_nurb(k);
            ignore_status(made.clone())?;
        }
        let Some(sur) = self.base.nurb.as_mut() else {
            return Err(match made {
                Err(e) => {
                    SolidError::surface_nurb_not_made(OP_REPARAM, SM_ERR_NULL_POINTER, Err(e))
                }
                Ok(()) => Failure::new(
                    OP_REPARAM,
                    SurfaceFailure::Defect {
                        why: "the NURB is missing after make_nurb returned success, which on \
                              success sets the NURB",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error(),
            });
        };

        // set NURB Surface domain parameterization - no change in shape
        let _ = sur.reparam_to_interval(rect, Direction::UV);

        // Rule 2 (status ignored)
        let gen_ivl = if self.swap_uv {
            trim_domain.v_interval()
        } else {
            trim_domain.u_interval()
        };
        let gen = self
            .gen_curve
            .as_mut()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))?;
        ignore_status(gen.edit_parameterization(k, &gen_ivl))?;
        Ok(())
    }

    /// The NURB parameters of the STEP parameters `step_uv`
    /// (`ConvertUVFromSTEPToNURBS`): the generator's conversion in its direction, the
    /// linear map of the STEP V interval onto the NURB extrusion interval in the
    /// other, swapped with [`Self::swap_uv`].
    ///
    /// # Errors
    ///
    /// `SM_ERR` without NURB (upstream makes it); `SM_ERR_NULL_POINTER` without
    /// generator; those of the generator's conversion.
    fn convert_uv_from_step_to_nurbs(&self, k: &Kernel, step_uv: Point2) -> Result<Point2> {
        // locals
        let natural_uv_domain = self.nurb_uv_domain(OP_CONVERT)?;
        let step_uv_domain = self.anal_uv_domain;

        // Map the STEP u-param to Nurbs u:
        let mut nurbs_uv = Point2::new(0.0, 0.0);
        nurbs_uv.x = self.gen()?.convert_t_from_step_to_nurbs(k, step_uv.x)?;

        // Map the STEP v-param to Nurbs v: a linear mapping
        let fraction = (step_uv.y - step_uv_domain.min().y) / step_uv_domain.y_length();
        let nurbs_extrusion_domain = if self.swap_uv {
            natural_uv_domain.u_interval()
        } else {
            natural_uv_domain.v_interval()
        };
        nurbs_uv.y = nurbs_extrusion_domain.evaluate(fraction);

        // when SwapUV is true, remember to swap the NurbsUV values
        if self.swap_uv {
            core::mem::swap(&mut nurbs_uv.x, &mut nurbs_uv.y);
        }
        Ok(nurbs_uv)
    }

    /// The STEP parameters of the NURB parameters `nurbs_uv`
    /// (`ConvertUVFromNURBSToSTEP`): the inverse of
    /// [`Self::convert_uv_from_step_to_nurbs`].
    ///
    /// # Errors
    ///
    /// `SM_ERR` without NURB (upstream makes it); `SM_ERR_NULL_POINTER` without
    /// generator; those of the generator's conversion.
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2> {
        // locals
        let mut s_nurbs_uv = nurbs_uv;

        // when SwapUV is true, remember to transpose the NurbsUV values
        if self.swap_uv {
            core::mem::swap(&mut s_nurbs_uv.x, &mut s_nurbs_uv.y);
        }

        // STEP u-param == gen curve param, possibly with its own mapping:
        let mut step_uv = Point2::new(0.0, 0.0);
        step_uv.x = self.gen()?.convert_t_from_nurbs_to_step(k, s_nurbs_uv.x)?;

        // STEP v-param: linear mapping:
        let step_uv_domain = self.anal_uv_domain.v_interval();
        let natural_uv_domain = self.nurb_uv_domain(OP_CONVERT)?;
        let nurb_uv_domain = if self.swap_uv {
            natural_uv_domain.u_interval()
        } else {
            natural_uv_domain.v_interval()
        };
        let fraction = (s_nurbs_uv.y - nurb_uv_domain.min()) / nurb_uv_domain.length();
        step_uv.y = step_uv_domain.evaluate(fraction);
        Ok(step_uv)
    }

    /// The STEP parameters of `point_on_surf` (which must lie on the surface within
    /// `tol_3d`) and its location (`STEPInversion`). A generator perpendicular to the
    /// extrusion projects the point onto the extrusion line through the origin (v) and
    /// back onto the generator's plane, then intersects the generator
    /// (`GlobalPointSolveSTEP`, over its maximum analytic domain with out-of-bounds
    /// evaluation): an interior point, or with several solutions on the boundary of a
    /// closed generator a U seam (set to the domain end nearer `uv_guess.x`). Any
    /// other orientation inverts the NURB over the NURB image of `anal_domain`
    /// ([`BSplineSurface::step_inversion`]) and converts back.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the projected point is not on the generator; those of the
    /// generator's solve; [`SolidError::Unported`] from
    /// [`BSplineSurface::step_inversion`].
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)> {
        // When the extrusion was not perpendicular to the genCurve plane
        if self.orientation != CurveOrientType::Perpendicular {
            // convert analytical domain to NURBS domain (statuses ignored upstream)
            let nurbs_uv_min = self.convert_uv_from_step_to_nurbs(k, anal_domain.min())?;
            let nurbs_uv_max = self.convert_uv_from_step_to_nurbs(k, anal_domain.max())?;
            let nurbs_domain = Extent2d::from_points(nurbs_uv_min, nurbs_uv_max);

            // map 3dPoint to NurbUV parameter
            let (nurbs_param, location) =
                self.base
                    .step_inversion(k, &nurbs_domain, point_on_surf, tol_3d, uv_guess)?;

            // convert NurbUV point to StepUV point
            let uv = self.convert_uv_from_nurbs_to_step(k, nurbs_param)?;
            return Ok((uv, location));
        }

        // init output
        let mut location = LocationType::Interior;
        let mut uv = Point2::new(0.0, 0.0);

        // build extrusion line off of m_vOrigin that spans extrusion surface
        let z_axis = self.extrusion_vec;
        let extrusion_length = self.anal_uv_domain.size().y;
        let line_vec = z_axis * extrusion_length;
        let line_origin = self.origin + self.anal_uv_domain.min().y * self.extrusion_vec;

        // find UVAnal.X value by projecting PointOnSurf onto Sweep Line
        let line_param = line_closest_point(line_origin, line_vec, point_on_surf);
        let anal_v_domain = self.anal_uv_domain.v_interval();
        uv.y = anal_v_domain.min() + line_param * anal_v_domain.length();

        // Project PointOnSurf along sweep direction back to plane containing GenCurve
        let point_in_plane_param = line_closest_point(point_on_surf, line_vec, self.origin);
        let point_in_plane = point_on_surf + point_in_plane_param * line_vec;

        // Find where the projected point intersects the GenCurve
        let mut gen = self.gen()?.clone();
        let mut ivl = gen_step_interval(&gen)?;
        if self.is_out_of_bounds_enabled() {
            ivl = gen_max_analytic_domain(k, &gen)?;
            gen_base_mut(&mut gen)?.set_out_of_bounds_enabled(true);
        }

        // SmHyperbola / SmParabola::GlobalPointSolveSTEP first adjusts the (owned)
        // generator to the interval; the MakeNurb that runs then reparameterises the
        // rebuilt NURB to this surface's generator interval (the solve's own adjustment
        // below is then a no-op).
        if matches!(gen.kind(), CurveKind::Hyperbola(_) | CurveKind::Parabola(_)) {
            adjust_generator_interval(k, &mut gen, &ivl, self.owner_ivl())?;
        }
        let (this, analytic) = CurveHandle::gen_pair(&gen);
        let solutions = gen.global_point_solve_step::<CurveHandle>(
            k,
            &ivl,
            SolverOperation::Intersect,
            point_in_plane,
            tol_3d,
            None,
            None,
            SolutionRequested::All,
            Some(this),
            Some(analytic),
        )?;

        // failure - projected point is not on GenCurve
        let Some(sol) = solutions.first() else {
            return Err(SolidError::surface(
                OP_STEP_INV,
                SurfaceFailure::PointNotOnGenerator,
            ));
        };

        // set outputs
        uv.x = sol.start.parameters[0];

        // when point falls on a seam - remember that in the output
        if solutions.len() > 1
            && gen.is_closed(k, &ivl, tol_3d)?
            && ivl.is_value_on_boundary(uv.x, EFF_ZERO).0
        {
            if location == LocationType::Interior {
                location = LocationType::USeam;
            }

            // On a seam.  If a guess was given, set u-parameter to what's closer to the
            // guess.
            if let Some(guess) = uv_guess {
                let anal_u_domain = self.anal_uv_domain.u_interval();
                if guess.x > anal_u_domain.mid() {
                    uv.x = anal_u_domain.max();
                }
            }
        }
        Ok((uv, location))
    }

    /// The directrix through `point_on_surface`: the B-spline line segment along the
    /// extrusion vector spanning the STEP V interval (`CreateDirectrixFromPoint`). The
    /// point's height (extrusion parameter) is found from the orientation: the
    /// closest points of the extrusion and generator lines (linear), the projection
    /// onto the extrusion line (perpendicular), the line/plane intersection
    /// (independent), else the intersection of the generator over its STEP interval
    /// with the line through the point along the extrusion (`IntersectWithLine`, the
    /// general curve intersection when that needs more or finds nothing; line domain
    /// `[-10000, 10000]`). A height within `tol` of an end of the interval is snapped
    /// to it.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the line misses the generator; those of the closest-point and
    /// plane computations and of [`BSplineCurve::create_line_segment`].
    fn create_directrix_from_point(
        &self,
        k: &Kernel,
        point_on_surface: Point3,
        tol: f64,
    ) -> Result<BSplineCurve> {
        let mut current_height = 0.0;

        // switch on GenCurve Orientation
        match self.orientation {
            CurveOrientType::Linear => {
                // get distance along line:[m_vOrigin, ExtrusionVec] to the curve line
                current_height = line_line_closest_point(
                    self.origin,
                    self.extrusion_vec,
                    self.curve_point,
                    self.curve_vec,
                )?
                .0;
            }
            CurveOrientType::Perpendicular => {
                // get closest point on line:[origin, ExtrusionVec] to rPointOnSurface
                current_height =
                    line_closest_point(self.origin, self.extrusion_vec, point_on_surface);
            }
            CurveOrientType::Independent => {
                // Intersect line:[PointOnSurface,ExtrusionVec] with plane containing curve.
                let line_param = line_plane_intersect(
                    point_on_surface,
                    self.extrusion_vec,
                    self.origin,
                    self.curve_vec,
                )?;
                current_height = -line_param;
            }
            CurveOrientType::Coplanar | CurveOrientType::NotPlanar => {
                // line and curve locals
                let line = Line::infinite(point_on_surface, self.extrusion_vec, 3, false);
                let line_domain = Extent1d::from_min_max(-10000.0, 10000.0); // sort of infinite
                let curve_domain = self.anal_uv_domain.u_interval();
                let gen = self.gen()?;

                // Get Curve/Line intersection (status ignored; a caught error is the
                // cause when no solution is found)
                let mut caught = None;
                let (needs_more, mut params) =
                    match gen.intersect_with_line(k, &curve_domain, &line, &line_domain, tol) {
                        Ok(r) => (
                            r.needs_more_intersections,
                            r.solutions
                                .iter()
                                .map(|s| s.start.parameters[1])
                                .collect::<Vec<f64>>(),
                        ),
                        Err(e) => {
                            ignored::<()>(Err(e.clone()))?;
                            caught = Some(e);
                            (true, Vec::new())
                        }
                    };

                if needs_more || params.is_empty() {
                    let line_curve = Curve::from(line);
                    let (gen_handle, gen_analytic) = CurveHandle::gen_pair(gen);
                    let line_ivl = line_curve.natural_interval();
                    let line_handle = CurveHandle {
                        id: 2,
                        ivl: line_ivl,
                    };
                    let line_analytic = CurveHandle {
                        id: 3,
                        ivl: line_ivl,
                    };
                    params = match gen.global_curve_intersect::<CurveHandle>(
                        k,
                        &curve_domain,
                        &line_curve,
                        &line_domain,
                        tol,
                        &CurveIntersectOptions {
                            skip_global_coincidence_check: false,
                            handles: [Some(gen_handle), Some(line_handle)],
                            analytic_handles: [Some(gen_analytic), Some(line_analytic)],
                        },
                    ) {
                        Ok(sols) => sols
                            .as_slice()
                            .iter()
                            .map(|s| s.start.parameters[1])
                            .collect(),
                        Err(e) => {
                            ignored::<()>(Err(e.clone()))?;
                            caught = Some(e);
                            Vec::new()
                        }
                    };
                }

                // CurrentHeight equals negative Line Param solution. Not upstream: of
                // several solutions (a generator that passes the line more than once, as a
                // helix swept along its own axis does once a turn), the first whose height
                // lies on the surface's sweep: the point is on the surface there, and the
                // first solution may be another pass of the generator, a whole sweep away.
                let sweep = self.step_linear_param_extent().0;
                let on_sweep = params
                    .iter()
                    .copied()
                    .find(|&p| sweep.contains_value(-p, tol));
                let Some(p) = on_sweep.or_else(|| params.first().copied()) else {
                    let mut failure = Failure::new(OP_DIRECTRIX, SurfaceFailure::DirectrixNotFound);
                    if let Some(e) = caught {
                        failure = failure.caused_by(e);
                    }
                    return Err(failure.into_error());
                };
                current_height = -p;
            }
            CurveOrientType::Undefined => {}
        }

        // get surface sweep parameter range
        let height_ivl = self.step_linear_param_extent().0;

        // snap projected points close to Domain boundaries
        if height_ivl.is_value_on_boundary(current_height, tol).0 {
            current_height = height_ivl.clamp_value(current_height);
        }

        // create line running through rPointOnSurface from domain start to end
        let bot_pt = point_on_surface - (current_height - height_ivl.min()) * self.extrusion_vec;
        let top_pt = point_on_surface + (height_ivl.max() - current_height) * self.extrusion_vec;

        BSplineCurve::create_line_segment(3, bot_pt, top_pt)
    }
}

/// `SmCurve::GlobalCurveSolve(.., SM_SO_PROJECTED_INTERSECT, .., &unitVec, SM_SR_ALL,
/// ..)` of the two generators.
fn global_curve_solve_projected(
    k: &Kernel,
    gen: &Curve,
    gen_ivl: &Extent1d,
    other: &Curve,
    other_ivl: &Extent1d,
    tol: f64,
    unit_vec: Vec3,
) -> Result<SolutionArray<CurveHandle>> {
    let (gen_handle, _) = CurveHandle::gen_pair(gen);
    let other_handle = CurveHandle {
        id: 4,
        ivl: other.natural_interval(),
    };
    let vecs = [unit_vec];
    gen.global_curve_solve::<CurveHandle>(
        k,
        gen_ivl,
        other,
        other_ivl,
        SolverOperation::ProjectedIntersect,
        tol,
        &CurveSolveOptions {
            target_distance: None,
            opt_vectors: Some(&vecs),
            handles: [Some(gen_handle), Some(other_handle)],
        },
        SolutionRequested::All,
    )
}

/// The intersection curves of `surf` with another surface swept from `other_gen`
/// along `other_vec` over `other_ivl` (`sm_IntersectGenerators`): `needs_more` when
/// the vectors are not parallel (within `SM_EFF_ZERO_RAD`, taken as degrees as
/// upstream; the outputs are then untouched) or a range solution is too complicated.
/// Otherwise the generators' intersections projected along the extrusion each give a
/// line along it over the overlap of the two sweeps (or a degenerate curve where they
/// only touch, nothing where they miss); a range solution bounded by two lines and
/// the same translated generator at both ends adds the two translated, trimmed
/// generators, one touching at both ends the one generator segment.
///
/// # Errors
///
/// Those of the projected curve solve (`SmCurve::GlobalCurveSolve`, [`SolidError::Unported`]
/// included), the evaluations and curve constructions.
#[allow(clippy::too_many_lines)] // one upstream function
pub fn intersect_generators(
    k: &Kernel,
    surf: &SurfOfExtrusion,
    tol: f64,
    other_gen: &Curve,
    other_vec: Vec3,
    other_ivl: &Extent1d,
    mut curves: Option<&mut Vec<Curve>>,
    mut types: Option<&mut Vec<TsectCurveType>>,
) -> Result<GeneratorIntersection> {
    // locals
    let extrusion_ivl = surf.step_uv_domain().v_interval();
    let (gen, extrusion_vec) = surf.canonical();
    let ext_gen = gen.ok_or_else(|| {
        SolidError::surface(OP_GENERATORS, SurfaceFailure::SurfaceWithoutGenerator)
    })?;
    let ext_gen_ivl = ext_gen.natural_interval();
    let extrusion_length = extrusion_vec.length();
    let other_length = other_vec.length();

    // check parallel extrusion vectors
    if !other_vec.is_parallel_to(extrusion_vec, EFF_ZERO_RAD) {
        return Ok(GeneratorIntersection {
            needs_more_intersections: true,
        });
    }

    // locals for range solutions: which generator defines the top and bottom of the
    // overlap at the ends of the range solution ([beg/end][bot/top])
    let mut offset_curve: [[Option<Which>; 2]; 2] = [[None; 2]; 2];
    let mut offset_length: [[Option<f64>; 2]; 2] = [[None; 2]; 2];

    // init output
    if let Some(c) = curves.as_deref_mut() {
        c.clear();
    }
    if let Some(t) = types.as_deref_mut() {
        t.clear();
    }
    let mut result = GeneratorIntersection {
        needs_more_intersections: false,
    };

    // Intersect 2 genCurves along a projection of the of sExtrusionVec (Unitize status
    // ignored)
    let contact = crate::surface::bspline_coincide::extrusion::tangent_end(
        ext_gen,
        extrusion_vec,
        other_gen,
        other_vec,
        tol,
    );
    let solutions = if let Some([a, b]) = contact {
        let mut sol = Solution::new();
        sol.solution_type = SolutionType::SingleValue;
        sol.num_variables = 2;
        *sol.start.param_mut(0)? = a;
        *sol.start.param_mut(1)? = b;
        let mut only = SolutionArray::new();
        only.add(&sol);
        only
    } else {
        global_curve_solve_projected(
            k,
            ext_gen,
            &ext_gen_ivl,
            other_gen,
            &other_gen.natural_interval(),
            tol,
            extrusion_vec.unitize_or_z(),
        )?
    };

    // all done - no solutions
    if solutions.is_empty() {
        return Ok(result);
    }

    // map OtherIvl range onto line=OtherGenCurvePoint + param * ThisExtrusionVec
    let same_extrusion_dir = other_vec.dot(extrusion_vec) > 0.0;
    let other_line_ivl = if same_extrusion_dir {
        Extent1d::from_min_max(
            other_ivl.min() * other_length / extrusion_length,
            other_ivl.max() * other_length / extrusion_length,
        )
    } else {
        Extent1d::from_min_max(
            other_ivl.max() * -other_length / extrusion_length,
            other_ivl.min() * -other_length / extrusion_length,
        )
    };

    // for every curve/curve intersection solution
    for sol in solutions.as_slice() {
        let mut new_curve_count = 0usize;
        let is_range = sol.solution_type == SolutionType::RangeOfValues;

        // once for point solutions and twice for range solutions
        let ends = if is_range { 2 } else { 1 };
        for jj in 0..ends {
            let end = if jj == 0 { &sol.start } else { &sol.end };
            let extrusion_end = end.parameters[0];
            let other_end = end.parameters[1];

            // Get points on each curve that fall on the same sweep vector
            let ep = ext_gen.evaluate_point(k, extrusion_end)?;
            let op = other_gen.evaluate_point(k, other_end)?;

            // the parameter of the sOtherPoint on line = sExtrusionPoint + t * ExtrusionVec
            let line_param = line_closest_point(ep, extrusion_vec, op);

            // map the other line interval onto the extrusion generator's line
            let other_mapped_ivl = Extent1d::from_min_max(
                other_line_ivl.min() + line_param,
                other_line_ivl.max() + line_param,
            );

            // intersect the MappedIvl with the ExtrusionIvl to get overlapIvl
            let xsect_ivl = extrusion_ivl
                .intersect(&other_mapped_ivl)
                .unwrap_or_else(|_| Extent1d::new());

            // no overlap - no output curve
            if xsect_ivl.is_init() {
                continue;
            }

            // when working on a range solution - remember which GenCurve defines the
            // top and bottom of the XSectIvl
            if is_range {
                let pick = |value: f64| -> Option<(Which, f64)> {
                    if value == extrusion_ivl.min() {
                        Some((Which::This, extrusion_ivl.min()))
                    } else if value == extrusion_ivl.max() {
                        Some((Which::This, extrusion_ivl.max()))
                    } else if value == other_mapped_ivl.min() {
                        Some((
                            Which::Other,
                            if same_extrusion_dir {
                                other_ivl.min()
                            } else {
                                other_ivl.max()
                            },
                        ))
                    } else if value == other_mapped_ivl.max() {
                        Some((
                            Which::Other,
                            if same_extrusion_dir {
                                other_ivl.max()
                            } else {
                                other_ivl.min()
                            },
                        ))
                    } else {
                        None
                    }
                };
                for (kk, value) in [xsect_ivl.min(), xsect_ivl.max()].into_iter().enumerate() {
                    if let Some((w, len)) = pick(value) {
                        if let Some(row) = offset_curve.get_mut(jj) {
                            if let Some(slot) = row.get_mut(kk) {
                                *slot = Some(w);
                            }
                        }
                        if let Some(row) = offset_length.get_mut(jj) {
                            if let Some(slot) = row.get_mut(kk) {
                                *slot = Some(len);
                            }
                        }
                    }
                }
            }

            // build an intersection line running parallel to the extrusion vector
            let (line_or_degenerate, tsect_type) = if xsect_ivl.length() * extrusion_length < tol {
                // single point of contact: build degenerate curve
                new_curve_count += 1;
                (
                    BSplineCurve::create_degenerate_curve(3, ep + xsect_ivl.mid() * extrusion_vec)?,
                    TsectCurveType::Touching,
                )
            } else {
                // overlap: build line
                new_curve_count += 1;
                (
                    BSplineCurve::create_line_segment(
                        3,
                        ep + xsect_ivl.min() * extrusion_vec,
                        ep + xsect_ivl.max() * extrusion_vec,
                    )?,
                    if contact.is_some() {
                        TsectCurveType::Tangent
                    } else if sol.solution_type == SolutionType::SingleValue {
                        TsectCurveType::Crossing
                    } else {
                        TsectCurveType::RegionBoundary
                    },
                )
            };

            // set outputs
            if let Some(c) = curves.as_deref_mut() {
                c.push(Curve::from(line_or_degenerate));
            }
            if let Some(t) = types.as_deref_mut() {
                t.push(tsect_type);
            }
        }

        // for range Solutions - need to add in segments of the GenCurves to finish
        // bounding the coincident region
        if is_range {
            let size = curves.as_deref().map_or(0, Vec::len);
            let type_at = |types: &Option<&mut Vec<TsectCurveType>>, back: usize| {
                types
                    .as_deref()
                    .and_then(|t| size.checked_sub(back).and_then(|i| t.get(i).copied()))
            };
            let both = |want: TsectCurveType| {
                type_at(&types, 1) == Some(want) && type_at(&types, 2) == Some(want)
            };
            let same_offset = |kk: usize| {
                let c0 = offset_curve
                    .first()
                    .and_then(|r| r.get(kk))
                    .copied()
                    .flatten();
                let c1 = offset_curve
                    .get(1)
                    .and_then(|r| r.get(kk))
                    .copied()
                    .flatten();
                let l0 = offset_length
                    .first()
                    .and_then(|r| r.get(kk))
                    .copied()
                    .flatten();
                let l1 = offset_length
                    .get(1)
                    .and_then(|r| r.get(kk))
                    .copied()
                    .flatten();
                match (c0, c1, l0, l1) {
                    (Some(a), Some(b), Some(x), Some(y)) => a == b && is_zero(x - y),
                    _ => false,
                }
            };

            // first simple case - coincident region bounded by 4 curves
            if curves.is_some()
                && new_curve_count == 2
                && both(TsectCurveType::RegionBoundary)
                && same_offset(0)
                && same_offset(1)
            {
                // Add translated and trimmed copy of the appropriate GenCurve for the
                // bottom (kk=0) and top (kk==1) boundary
                for kk in 0..2 {
                    let which = offset_curve
                        .first()
                        .and_then(|r| r.get(kk))
                        .copied()
                        .flatten()
                        .unwrap_or(Which::This);
                    let len = offset_length
                        .first()
                        .and_then(|r| r.get(kk))
                        .copied()
                        .flatten()
                        .unwrap_or(0.0);
                    let tgt_index = usize::from(which == Which::Other);
                    let (s, e) = (
                        sol.start.parameters.get(tgt_index).copied().unwrap_or(0.0),
                        sol.end.parameters.get(tgt_index).copied().unwrap_or(0.0),
                    );
                    let mut trim = Extent1d::from_min_max(s.min(e), s.max(e));
                    let copied = translated_trimmed(
                        k,
                        if which == Which::Other {
                            other_gen
                        } else {
                            ext_gen
                        },
                        len * if tgt_index == 0 {
                            extrusion_vec
                        } else {
                            other_vec
                        },
                        &mut trim,
                    )?;
                    if let Some(c) = curves.as_deref_mut() {
                        c.push(copied);
                    }
                    if let Some(t) = types.as_deref_mut() {
                        t.push(TsectCurveType::RegionBoundary);
                    }
                }
            }
            // Second simple case - the projected intersection is a 3d intersection
            else if curves.is_some() && new_curve_count == 2 && both(TsectCurveType::Touching) {
                // remove and delete the last two degenerate curves
                for _ in 0..2 {
                    if let Some(c) = curves.as_deref_mut() {
                        c.pop();
                    }
                    if let Some(t) = types.as_deref_mut() {
                        t.pop();
                    }
                }

                // add in one translated and trimmed copy of the bottom GenCurve
                let which = offset_curve
                    .first()
                    .and_then(|r| r.first())
                    .copied()
                    .flatten()
                    .unwrap_or(Which::This);
                let len = offset_length
                    .first()
                    .and_then(|r| r.first())
                    .copied()
                    .flatten()
                    .unwrap_or(0.0);
                let tgt_index = usize::from(which == Which::Other);
                let mut trim = Extent1d::from_min_max(
                    sol.start.parameters.get(tgt_index).copied().unwrap_or(0.0),
                    sol.end.parameters.get(tgt_index).copied().unwrap_or(0.0),
                );
                let copied = translated_trimmed(
                    k,
                    if which == Which::Other {
                        other_gen
                    } else {
                        ext_gen
                    },
                    len * if tgt_index == 0 {
                        extrusion_vec
                    } else {
                        other_vec
                    },
                    &mut trim,
                )?;
                if let Some(c) = curves.as_deref_mut() {
                    c.push(copied);
                }
                if let Some(t) = types.as_deref_mut() {
                    t.push(TsectCurveType::RegionBoundary);
                }
            }
            // else - the situation is too complicated, free any results and ask for a
            // full surf/surf intersection
            else {
                if let Some(c) = curves.as_deref_mut() {
                    c.clear();
                }
                if let Some(t) = types.as_deref_mut() {
                    t.clear();
                }
                result.needs_more_intersections = true;
                return Ok(result);
            }
        }
    }

    Ok(result)
}

/// A copy of `curve` translated by `shift` and trimmed to `trim` (`Copy`,
/// `Transform`, `Trim`; the last two statuses ignored).
fn translated_trimmed(
    k: &Kernel,
    curve: &Curve,
    shift: Vec3,
    trim: &mut Extent1d,
) -> Result<Curve> {
    let mut shift_rf = Axis2Placement::IDENTITY;
    shift_rf.translate(shift);
    let mut copied = curve.clone();
    ignore_status(copied.transform(k, &shift_rf, None))?;
    ignore_status(copied.trim(k, trim, TrimMode::Notify))?; // may snap the interval
    Ok(copied)
}
