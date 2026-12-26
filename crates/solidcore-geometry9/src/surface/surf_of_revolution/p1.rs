// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurfOfRevolution`, part 1: the surface object ([`SurfOfRevolution`]) with its
//! construction (co-ported `CreateCanonical` and `MakeNurb`), equality, the polar
//! converter rebuild, the iso-parametric curves (circles in the sweep direction),
//! directrices and generators, the NURB to STEP parameter conversion, STEP
//! evaluation, the plane intersection's special cases, the start-plane transform,
//! the small queries, and the iso-circle test of B-spline surfaces
//! ([`test_for_iso_circles`]).
//!
//! Upstream: `source/SMLib/src/SmSurfOfRevolution.cpp`,
//! `source/SMLib/inc/SmSurfOfRevolution.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`SurfOfRevolution`], [`SurfOfRevolution::new`]   | `SmSurfOfRevolution`, `SmSurfOfRevolution(pGenCurve, crOrigin, crXAxis, crYAxis, crAnalUVDomain, bSwapUV)` |
//! | [`SurfOfRevolution::empty`]                       | `SmSurfOfRevolution()`                           |
//! | `Clone`                                           | `SmSurfOfRevolution(const SmSurfOfRevolution&)`  |
//! | `Drop` (implicit)                                 | `~SmSurfOfRevolution`                            |
//! | [`SurfOfRevolution::approx_eq`]                   | `operator==`                                     |
//! | [`SurfOfRevolution::create_canonical`]            | `CreateCanonical` (co-ported from `surface.surf_of_revolution_p2`) |
//! | [`SurfOfRevolution::make_nurb`], [`SurfOfRevolution::make_nurb_with_sweep_params`] | `MakeNurb`, `MakeNurbWithSweepParams` (co-ported from `_p2`, `_p3`) |
//! | `rebuild_polar_converter` (crate)                 | `RebuildPolarConverter`                          |
//! | [`SurfOfRevolution::max_analytic_domain`]         | `GetMaxAnalyticDomain`                           |
//! | [`SurfOfRevolution::gen_dir_param_extent`]        | `GetGenDirParamExtent`                           |
//! | [`SurfOfRevolution::create_iso_parametric_curve`], [`RevolutionIsoCurve`] | `CreateIsoParametricCurve`     |
//! | [`SurfOfRevolution::create_directrix_at_generator_param`], [`DirectrixAtGeneratorParam`] | `CreateDirectrixAtGeneratorParam` |
//! | [`SurfOfRevolution::create_generator_from_angle`] | `CreateGeneratorFromAngle`                       |
//! | [`SurfOfRevolution::convert_uv_from_nurbs_to_step`] | `ConvertUVFromNURBSToSTEP`                     |
//! | [`SurfOfRevolution::evaluate_step`], [`SurfOfRevolution::evaluate_step_point`] | `EvaluateSTEP`, `EvaluateSTEPPoint` |
//! | [`SurfOfRevolution::intersect_with_plane`]        | `IntersectWithPlane`                             |
//! | [`SurfOfRevolution::is_bounded`]                  | `IsBounded`                                      |
//! | [`SurfOfRevolution::transform_point_to_start_plane`] | `TransformPointToStartPlane`                  |
//! | [`SurfOfRevolution::is_kind_of`], [`SurfOfRevolution::TYPE`], [`SurfOfRevolution::type_code`], [`SurfOfRevolution::type_string`], [`SurfOfRevolution::class_string`] | `IsKindOf`, `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`SurfOfRevolution::swap_uv`], [`SurfOfRevolution::step_uv_domain`], [`SurfOfRevolution::start_angle_deg`], [`SurfOfRevolution::end_angle_deg`], [`SurfOfRevolution::gen_curve`], [`SurfOfRevolution::position`], [`SurfOfRevolution::have_polar_conversion`] | `GetSwapUV`, `GetSTEPUVDomain`, `GetStartAngleDeg`, `GetEndAngleDeg`, `GetGenCurve`, `GetPosition`, `HavePolarConversion` (inline) |
//! | [`SurfOfRevolution::set_context`], [`SurfOfRevolution::toggle_swap_uv_bit`], [`SurfOfRevolution::set_out_of_bounds_enabled`] | `SetContext`, `ToggleSwapUVBit`, `SetOutOfBoundsEnabled` (inline) |
//! | [`test_for_iso_circles`], [`IsoCircles`]          | `sm_TestForIsoCircles`                           |
//!
//! Deviations:
//! - **The polar circle spans the sweep interval (#18461, not upstream).**
//!   `RebuildPolarConverter` gives its sweep circle the surface's sweep interval before the
//!   table is set up on it, where the angles `CreateIsoParametricCurve` measured from the
//!   NURB's end points are that interval's to rounding: one point each to the scaled zero
//!   of the circle's coordinates ([`crate::curve::ellipse::p2::same_point_angles`]).
//!   Upstream keeps the measured angles. Such an angle is off by the rounding of the points'
//!   coordinates over the circle's radius: for a small circle far from the origin (radius
//!   0.01 at 130 mm) that is past `SmSurfOfRevolution` Test #7's tolerance, which compares
//!   the two intervals. Measured angles in another turn than the sweep interval, or off it
//!   by more than rounding, are kept as upstream keeps them.
//! - **The sweep's angles are the profile's (not upstream).** The polar converter's circle of
//!   this class measures its angles from the generator's point on it
//!   (`SurfOfRevolution::measured_from_the_profile`), as the evaluation turns the generator by `u`.
//!   Upstream measures them from the placement's X axis, which need not face that point (a
//!   profile that crosses the axis or whose plane misses it), so its conversions between
//!   the NURB's parameters and the STEP ones were off by the angle between the two. A cone,
//!   sphere or torus evaluates from its placement and keeps its own circle.
//! - **A whole turn within rounding (#2928, not upstream).** `MakeNurbWithSweepParams` sweeps
//!   a window past 360° by no more than `SM_EFF_ZERO` of a turn as the whole turn, where
//!   upstream asks `CreateCircleSegment` for the span as is and is refused past 360°.
//! - **Meridians keep their kind (not upstream).** `IntersectWithPlane` through the axis
//!   rotates a circle generator (a torus's) as the circle it is, where upstream rotates its
//!   `SmBSplineCurve` part (WR-721, #2405).
//! - **Meridians tangent to a side stay whole (not upstream, #15049).** Where both surfaces
//!   are faces' (`revolved_contact_tol`), `IntersectWithPlane` trims a meridian to the plane's
//!   domain without breaking it where it stays inside on both sides
//!   (`Plane::trim_curve_to_plane_domain_joined`).
//! - **Derived class.** `SmSurfOfRevolution` derives from `SmBSplineSurface`; the base
//!   object is the [`SurfOfRevolution::base`] field. The surface joins
//!   [`crate::surface::surface::SurfaceKind`] with the units porting its remaining
//!   virtual overrides (`_p2`, `_p3`). The NURB and polar-converter rebuilds reach
//!   `CreateIsoParametricCurve` through a `SweepIsoFn` so that a derived class
//!   (`SmTorus`, [`crate::surface::torus`]; `SmCone`, [`crate::surface::cone`])
//!   supplies its override, as upstream's virtual call does.
//! - **Generator.** `m_pGenCurve` is a [`Curve`] of a kind derived from
//!   `SmBSplineCurve` (B-spline, ellipse, line, hyperbola, parabola); the other kinds
//!   are rejected (`InvalidInput`) where upstream casts. It is only `None` for the
//!   empty I/O surface. Its owner is not set: a free surface has no
//!   [`crate::geom::object::ObjectRef`] to give it. Upstream's owner-driven step in the
//!   generator's `MakeNurb` (reparameterising an analytic generator to
//!   `GetGenDirParamExtent`) is therefore not applied when `MakeNurbWithSweepParams`
//!   adjusts the generator's STEP interval (only when the surface's V domain differs
//!   from it; never through [`SurfOfRevolution::create_canonical`]).
//! - **Polar converter.** Upstream's converter owns the sweep circle it was set up
//!   with (`bIsBorrowed = FALSE`); here that circle is the `polar_curve` field and the
//!   table is set up on it with the converter of the circle's own table left alone,
//!   as upstream. `operator==` compares the tables and, both being present, the
//!   circles.
//! - **Out-of-bounds evaluation.** `SmTemporaryChangeValue` gives the generator the
//!   surface's out-of-bounds flag for the evaluation; only a B-spline generator reads
//!   it (the analytic STEP evaluators ignore it), so only that kind is copied with the
//!   flag changed.
//! - **Arguments.** Out-params become return values; `SmContext` arguments and the
//!   arguments upstream marks `NotUsed` (`CreateIsoParametricCurve`'s approximation
//!   tolerance, `EvaluateSTEP`'s side flags, `IntersectWithPlane`'s UV domain and
//!   angle tolerance) are dropped. `EvaluateSTEP` entries it does not write are `0`
//!   (upstream leaves the caller's values). Unequal STEP derivative orders retain
//!   release C++ behavior despite its equal-order assertion: unevaluated generator
//!   derivatives keep `SmVector3d`'s default `UNDEF` values. Boundary iso curves
//!   require the sweep-only (`hv = 0`) case, whose outputs are fully evaluated.
//! - **Statuses.** Calls whose status upstream ignores keep upstream's values, except
//!   that [`SolidError::Unported`] always propagates and a failure whose output
//!   upstream would read uninitialised (a failed generator or surface evaluation, a
//!   failed iso curve in `RebuildPolarConverter`) is returned.
//! - **`RebuildPolarConverter`** makes a missing NURB first, as its upstream
//!   `GetNaturalUVDomain` does (a lazy surface that is transformed or edited gets its
//!   NURB there); called from `MakeNurbWithSweepParams` it does not, which bounds the
//!   recursion upstream would enter if that NURB were missing.
//! - **Unported callees.** `ConvertUVFromNURBSToSTEP` without exact polar conversion
//!   needs `SmSTEPSurface` (unit `surface.surface_p1`), which returns
//!   [`SolidError::Unported`].
//! - **`IntersectWithPlane`** (its body below the plane box ported by
//!   `surface.plane_p2`) takes a bare [`Plane`], which has no owner: its pseudo box is
//!   expanded by `SM_ZONE_TOL_3D` (upstream: the zone tolerance of the plane's face or
//!   B-rep, `SmSurface::GetFace`, `NULL` for a plane without one). Through
//!   `Surface::global_surface_intersect` the plane's owner is passed
//!   (`intersect_with_plane_owned`): a face-owned plane expands by the face tolerance
//!   its B-rep cached on the surface, and returns [`SolidError::Unported`]
//!   (`SmFace::GetTolerance`) without it. It takes a [`Kernel`] for the curve
//!   operations.
//! - **`sm_TestForIsoCircles`** returns its outputs in [`IsoCircles`]; the ones
//!   upstream leaves unwritten (no non-degenerate iso curve, no second plane) are
//!   `None`. With parallel iso planes `smgu_IntersectTwoPlanes` writes no line, so the
//!   common-axis test keeps comparing the last line found, as upstream.
pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p1::*;
pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::p1::*;
use crate::methods::*;

use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::curve::ellipse::p2::{same_point_angles, set_up_polar_conversion};
use crate::curve::ellipse::{Ellipse, EllipseOptions, PolarConversion};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, transform_point_to_start_plane, StartPlanePoint,
};
use crate::geom::geom_utility::p2::{intersect_two_planes, PlanesIntersection};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{are_same, is_zero, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest as CurveBoxRequest};
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, SurfParamType,
};
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, SurfaceIntersection, TsectCurveType, SURF_OF_REVOLUTION_TYPE,
};

/// `GetMaxAnalyticDomain` of a generator.
pub fn gen_max_analytic_domain(k: &Kernel, c: &Curve) -> Result<Extent1d> {
    match c.kind() {
        CurveKind::BSpline(b) => b.max_analytic_domain(k),
        CurveKind::Ellipse(e) => Ok(e.max_analytic_domain()),
        CurveKind::Line(l) => Ok(l.max_analytic_domain()),
        CurveKind::Hyperbola(h) => Ok(h.max_analytic_domain()),
        CurveKind::Parabola(p) => Ok(p.max_analytic_domain()),
        _ => Err(not_b_spline()),
    }
}

/// Methods of [`SurfOfRevolution`] that need more than its own crate has.
pub trait SurfOfRevolutionInGeometry9: Sized {
    fn new(
        k: &Kernel,
        gen_curve: Curve,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_uv_domain: Extent2d,
        swap_uv: bool,
    ) -> Result<Self>;
    fn create_canonical(
        k: &Kernel,
        swept_curve: Curve,
        axis_point: Point3,
        axis_direction: Vec3,
        swap_uv: bool,
    ) -> Result<Self>;
    fn create_canonical_off_axis(
        k: &Kernel,
        swept_curve: Curve,
        axis_point: Point3,
        axis_direction: Vec3,
        swap_uv: bool,
        on_axis_tol: f64,
    ) -> Result<Self>;
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d>;
    fn create_directrix_at_generator_param(
        &self,
        k: &Kernel,
        gen_param: f64,
    ) -> Result<DirectrixAtGeneratorParam>;
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step_or_written(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step_into(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
        written: &mut Point2,
    ) -> Result<Point2>;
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
    #[allow(clippy::too_many_lines)]
    fn intersect_with_plane_owned_using(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        iso: SweepIsoFn<'_>,
    ) -> Result<(bool, SurfaceIntersection)>;
    #[allow(clippy::too_many_lines)]
    #[allow(clippy::too_many_arguments)]
    fn intersect_with_plane_owned_using_into(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        iso: SweepIsoFn<'_>,
        contact_tol: f64,
        out: &mut SurfaceIntersection,
    ) -> Result<bool>;
}

impl SurfOfRevolutionInGeometry9 for SurfOfRevolution {
    /// The surface sweeping `gen_curve` about the axis through `origin` normal to
    /// `x_axis` and `y_axis` over `anal_uv_domain` (angles in degrees by generator
    /// parameters), without NURB (constructor). The generator's STEP interval should
    /// equal the domain's V interval (upstream only logs otherwise). The generator
    /// is marked planar when it is planar within `ANALYTIC_TOL_SCALE * SM_EFF_ZERO *
    /// (1 + |mid point|)` and on the X/Z plane.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a generator not derived from `SmBSplineCurve`; those of the
    /// generator's mid-point evaluation and plane test (statuses upstream ignores but
    /// whose outputs it then reads).
    fn new(
        k: &Kernel,
        mut gen_curve: Curve,
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        anal_uv_domain: Extent2d,
        swap_uv: bool,
    ) -> Result<Self> {
        // (the generator must be derived from SmBSplineCurve)
        gen_base(&gen_curve)?;
        let mut surf = Self {
            base: BSplineSurface::new(),
            gen_curve: None,
            make_nurb_gen_curve: false,
            planar_generator: true,
            position: Axis2Placement::new(origin, x_axis, y_axis),
            anal_uv_domain,
            swap_uv,
            polar: PolarConversion::new(),
            polar_curve: None,
        };

        // (the STEP interval / VInterval mismatch only logs upstream)

        // set form factor
        surf.base
            .set_b_spline_surface_form(BSplineSurfaceForm::SurfOfRevolution);

        // When given a generator curve - see if its on the X/Z plane
        let pnt = gen_curve.evaluate_point(k, gen_curve.natural_interval().evaluate(0.5))?;
        let tol_3d = ANALYTIC_TOL_SCALE * EFF_ZERO * (1.0 + pnt.max_dimension());

        // when curve is not planar
        // (when curve is not planar, mark that; else see if it is on the X/Z plane)
        if gen_curve.is_planar(k, tol_3d)?.is_planar {
            // `pGenCurve->IsOnPlane(..)` is called on the generator itself, whose
            // `GetOrCreateGwNurbPointer` runs its own `MakeNurb` (a two-point `SmLine` has no
            // NURB yet): the NURB is made on the generator here, as upstream
            gen_ensure_nurb(k, &mut gen_curve)?;
            let on = gen_base(&gen_curve)?.is_on_plane(origin, y_axis, tol_3d, None)?;
            if !on.on_plane {
                surf.planar_generator = false;
            }
        } else {
            surf.planar_generator = false;
        }

        surf.gen_curve = Some(gen_curve);
        Ok(surf)
    }

    /// The surface of one full revolution of `swept_curve` about the axis through
    /// `axis_point` along `axis_direction` (`CreateCanonical`, co-ported from unit
    /// `surface.surf_of_revolution_p2`): the X axis points from the axis point to the
    /// curve's point at parameter 0 when the STEP interval holds it (WR-738; upstream
    /// takes the STEP start point), else to its start; when that point is on the axis,
    /// to its start, and when that is on the axis too, to its point at 45%. A point is
    /// on the axis by its distance from it (upstream: within 1 degree of its
    /// direction): [`Self::create_canonical_off_axis`] with no distance of its own,
    /// only `SM_EFF_ZERO`. The domain is `[0, 360]` by the curve's STEP interval; the
    /// NURB is made by
    /// [`Self::make_nurb`]. A zero axis (squared length below `SM_EFF_ZERO_SQ`) is
    /// taken as `(0, 0, 1)`, as upstream's unchecked `Unitize`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the curve lies on the axis (no Y axis); those of the curve's STEP
    /// evaluation, [`Self::new`] and [`Self::make_nurb`].
    fn create_canonical(
        k: &Kernel,
        swept_curve: Curve,
        axis_point: Point3,
        axis_direction: Vec3,
        swap_uv: bool,
    ) -> Result<Self> {
        Self::create_canonical_off_axis(k, swept_curve, axis_point, axis_direction, swap_uv, 0.0)
    }

    /// [`Self::create_canonical`] with a point on the axis when it lies within
    /// `on_axis_tol` of it (never less than `SM_EFF_ZERO`; not upstream, #17204): a
    /// revolve passes its B-rep's tolerance, within which the profile's vertex is on
    /// the axis for the body (its circle a pole). The frame's X axis is the direction
    /// from the axis to a point of the curve, so it must come from a point off the
    /// axis by more than that: a profile end left a hair past the axis (a sketch
    /// solver's 3e-11 mm) points the other way, the frame then faces away from the
    /// profile, half a turn from the polar converter's sweep circle (which already
    /// takes the pole for degenerate and starts at the 45% point), and the face's
    /// edges lie half a turn off its surface.
    ///
    /// # Errors
    ///
    /// As [`Self::create_canonical`], and `on_axis_tol` not finite or negative.
    fn create_canonical_off_axis(
        k: &Kernel,
        swept_curve: Curve,
        axis_point: Point3,
        axis_direction: Vec3,
        swap_uv: bool,
        on_axis_tol: f64,
    ) -> Result<Self> {
        // a tolerance is a finite distance, never negative (a NaN would fall through to
        // the default and an infinite one would put every point on the axis)
        if !on_axis_tol.is_finite() || on_axis_tol < 0.0 {
            return Err(SolidError::surface(
                OP_CANONICAL,
                SurfaceFailure::ToleranceNotADistance,
            ));
        }

        // unitize the rotation axis (status ignored upstream)
        let z_vec = axis_direction.unitize_or_z();

        // locals
        let crv_ivl = gen_step_interval(&swept_curve)?;

        // the point at the profile's parameter origin when the interval holds it (WR-738;
        // upstream: the SweptCurve start point): the point the profile is defined from,
        // where an unbounded profile's start is SM_INFINITE_PARAMETER away (past the axis
        // for a line crossing it, so the frame would face the other nappe)
        let from_origin = crv_ivl.contains_value(0.0, 0.0);
        let ref_param = if from_origin { 0.0 } else { crv_ivl.min() };
        let mut pnt = first(&gen_evaluate_step(k, &swept_curve, ref_param, 0)?)?;

        // Vector from SweptCurve Start to RotAxis point
        let mut x_vec = pnt - axis_point;
        // on the axis by the point's distance from the axis, `|Z x x_vec|`, under the
        // bound the Y axis below is checked against (upstream: within 1 degree of its
        // direction, which takes a point far along the axis for one on it)
        // (or within `on_axis_tol` of it, #17204)
        let on_axis_sq = if on_axis_tol > EFF_ZERO {
            on_axis_tol * on_axis_tol
        } else {
            crate::math::EFF_ZERO_SQ
        };
        let on_axis = |x_vec: Vec3| z_vec.cross(x_vec).length_squared() < on_axis_sq;

        // a profile origin on the axis gives way to the start first, the point upstream
        // takes (a segment through the axis whose origin and 45% point are both on it,
        // e.g. `s (1, 0, 1)` on [-9, 11])
        if from_origin && on_axis(x_vec) {
            pnt = first(&gen_evaluate_step(k, &swept_curve, crv_ivl.min(), 0)?)?;
            x_vec = pnt - axis_point;
        }

        // when start point is on rot axis
        if on_axis(x_vec) {
            // try SweptCurve nearMidPoint
            pnt = first(&gen_evaluate_step(
                k,
                &swept_curve,
                crv_ivl.evaluate(0.45),
                0,
            )?)?;
            x_vec = pnt - axis_point;
        }

        // Y vec of rotCoordSystem
        let y_vec = z_vec.cross(x_vec);

        // sYVec can be 0,0,0 if revolving a line coincident with the axis
        if y_vec.length_squared() < crate::math::EFF_ZERO_SQ {
            return Err(SolidError::surface(
                OP_CANONICAL,
                SurfaceFailure::GeneratorOnAxis,
            ));
        }
        let y_vec = y_vec.unitize()?;

        // Z vec of rotCoordSystem
        let x_vec = y_vec.cross(z_vec);

        // allocate full rotation SurfOfRevolution object
        let anal_uv_domain = Extent2d::from_bounds(0.0, crv_ivl.min(), 360.0, crv_ivl.max());
        let mut surf = Self::new(
            k,
            swept_curve,
            axis_point,
            x_vec,
            y_vec,
            anal_uv_domain,
            swap_uv,
        )?;

        // Make Nurb
        surf.make_nurb(k)?;
        Ok(surf)
    }

    /// `[0, 360]` by the generator's maximum analytic domain (`GetMaxAnalyticDomain`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the generator's domain.
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d> {
        let v_dom = gen_max_analytic_domain(k, self.gen()?)?;

        // u-domain is 0 to 360.
        Ok(Extent2d::from_bounds(0.0, v_dom.min(), 360.0, v_dom.max()))
    }

    /// The directrix (sweep circle) through the generator point at the generator NURB
    /// parameter `gen_param` (`CreateDirectrixAtGeneratorParam`): the sweep iso curve
    /// at that parameter, plus the radius and axis point of that generator point.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a parameter outside the generator's natural interval; those of the
    /// generator evaluation and [`Self::create_iso_parametric_curve`].
    fn create_directrix_at_generator_param(
        &self,
        k: &Kernel,
        gen_param: f64,
    ) -> Result<DirectrixAtGeneratorParam> {
        let gen = self.gen()?;

        // Get GeneratorPoint for given Param
        let generator_domain = gen.natural_interval();
        if !generator_domain.contains_value(gen_param, 0.0) {
            return Err(SolidError::surface(
                OP_DIRECTRIX,
                SurfaceFailure::ParameterOutsideGenerator,
            ));
        }
        let generator_point = gen.evaluate_point(k, gen_param)?;

        // SurfOfRevolution locals
        let origin = self.position.origin();
        let z_axis = self.position.z_axis();

        // Find the centerpoint of the circle to be created
        let arc_center_parameter = line_closest_point(origin, z_axis, generator_point);
        let axis_point = origin + arc_center_parameter * z_axis;

        // set radius
        let radius = (generator_point - axis_point).length();

        // pass call along
        let param = if self.swap_uv {
            SurfParamType::U
        } else {
            SurfParamType::V
        };
        let directrix = self
            .create_iso_parametric_curve(k, param, gen_param, None)?
            .curve;
        Ok(DirectrixAtGeneratorParam {
            directrix,
            radius,
            axis_point,
        })
    }

    /// The STEP parameters (degrees, generator parameter) of the NURB parameters
    /// `nurbs_uv` (`ConvertUVFromNURBSToSTEP`): the sweep angle from the polar
    /// converter and the generator parameter from the generator's conversion.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the clamped point does not map to the STEP domain; those of the
    /// conversions; [`SolidError::Unported`] from the local solve on the
    /// `SmSTEPSurface` of this surface (without exact polar conversion).
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2> {
        let mut written = Point2::new(0.0, 0.0);
        self.convert_uv_from_nurbs_to_step_into(k, nurbs_uv, &mut written)
    }

    /// [`Self::convert_uv_from_nurbs_to_step`] for a caller that ignores its status:
    /// the STEP parameters, or after a failure the value upstream had written to
    /// `rSTEPUV` by then (it starts as the swapped input).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] only.
    fn convert_uv_from_nurbs_to_step_or_written(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<Point2> {
        let mut written = Point2::new(0.0, 0.0);
        match self.convert_uv_from_nurbs_to_step_into(k, nurbs_uv, &mut written) {
            Ok(p) => Ok(p),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(written),
        }
    }

    /// The body of [`Self::convert_uv_from_nurbs_to_step`]; `written` follows
    /// upstream's writes to the out-parameter `rSTEPUV`.
    fn convert_uv_from_nurbs_to_step_into(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
        written: &mut Point2,
    ) -> Result<Point2> {
        // init output to something in case of failure
        *written = if self.swap_uv {
            Point2::new(nurbs_uv.y, nurbs_uv.x)
        } else {
            nurbs_uv
        };

        // get approximate NURB to Step MAP using a linear approximation
        let nat_domain = self.base.natural_uv_domain();

        // Clamp NURBSUV value, then convert to get the guess.
        let clamped_nurbs_uv = nat_domain.clamp_point(nurbs_uv);
        let mut step_uv =
            nat_domain.point_map_to_domain(clamped_nurbs_uv, &self.anal_uv_domain, self.swap_uv)?;
        *written = step_uv;

        // swap the NURB point coordinates when needed
        let swapped = if self.swap_uv {
            Point2::new(nurbs_uv.y, nurbs_uv.x)
        } else {
            nurbs_uv
        };

        // when polar conversion is possible
        let mut exact_conversion = false;
        if self.have_polar_conversion() {
            let circle = self
                .polar_curve()
                .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::NoPolarConverter))?;
            let (x, exact) = self
                .polar
                .convert_to_polar_parameter(k, circle, swapped.x)?;
            step_uv.x = x;
            written.x = x;
            exact_conversion = exact;
            step_uv.y = self.gen()?.convert_t_from_nurbs_to_step(k, swapped.y)?;
            written.y = step_uv.y;
        }

        // when conversion was not exact - use solution as input to a local solve
        if !exact_conversion {
            // Use numerical techniques to convert to polar coordinates: a local point
            // solve on an SmSTEPSurface of this surface.
            let anal_guess = step_uv;
            let step_surface = crate::surface::surface::Surface::from(
                crate::surface::surface::p1::StepSurface::new(
                    crate::surface::surface::Surface::from(self.clone_exact()),
                    false,
                )?,
            );
            let point_3d = self.base.evaluate_point(nurbs_uv)?;
            let domain = step_surface.natural_uv_domain_with_nurb(k)?;
            // Always set output (the status is ignored): LocalPointSolve leaves a default
            // solution when it fails.
            let (u, v) = match ignored(step_surface.local_point_solve::<()>(
                k,
                &domain,
                crate::geom::global_solver::SolverOperation::Intersect,
                point_3d,
                anal_guess,
            ))? {
                Some(r) => (r.solution.start.param(0)?, r.solution.start.param(1)?),
                None => (0.0, 0.0),
            };
            step_uv = Point2::new(u, v);
            *written = step_uv;
        }
        Ok(step_uv)
    }

    /// The special cases of the intersection with `plane` (`IntersectWithPlane`):
    /// whether the general intersector is needed, and the curves found (no UV curves,
    /// deviations `0`, degenerate curves typed [`TsectCurveType::Touching`]). A
    /// non-planar generator, a plane cutting the axis at an angle or one parallel to the
    /// axis but not through it, and a tangent plane at a flat generator point need the
    /// general intersector. A plane containing the axis gets the generator rotated into
    /// it on either side (inside the sweep); a plane normal to the axis gets the sweep
    /// iso circles at its intersections with the generator (tangent ones typed
    /// [`TsectCurveType::Tangent`]); both are trimmed to `other_uv_domain`
    /// ([`Plane::trim_curve_to_plane_domain`]). The plane is taken as without owner (its
    /// box is expanded by `SM_ZONE_TOL_3D`, see `surface::plane::p2`).
    ///
    /// # Errors
    ///
    /// Those of the angle measures, the generator transform, property analysis and
    /// evaluation and of the iso curves (upstream `SER`); `SM_ERR_NULL_POINTER` without
    /// generator.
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

    /// [`SurfOfRevolution::intersect_with_plane`] with the plane's owner: its box is
    /// expanded by the tolerance of the plane's face (`GetFace()->GetTolerance()`).
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::intersect_with_plane`]; [`SolidError::Unported`]
    /// (`SmFace::GetTolerance`) for a plane with a face whose tolerance is not cached.
    fn intersect_with_plane_owned(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
    ) -> Result<(bool, SurfaceIntersection)> {
        self.intersect_with_plane_owned_using(
            k,
            plane,
            plane_owner,
            other_uv_domain,
            approx_tol_3d,
            &Self::own_sweep_iso,
        )
    }

    /// [`SurfOfRevolution::intersect_with_plane_owned`] with the sweep iso circles of
    /// a plane normal to the axis made by `iso` (upstream's virtual
    /// `CreateIsoParametricCurve`: a derived class such as `SmTorus`, which inherits
    /// `IntersectWithPlane`, passes its override).
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::intersect_with_plane_owned`] and of `iso`.
    #[allow(clippy::too_many_lines)] // one upstream function
    fn intersect_with_plane_owned_using(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        iso: SweepIsoFn<'_>,
    ) -> Result<(bool, SurfaceIntersection)> {
        let mut out = SurfaceIntersection::default();
        let more = self.intersect_with_plane_owned_using_into(
            k,
            plane,
            plane_owner,
            other_uv_domain,
            approx_tol_3d,
            iso,
            0.0,
            &mut out,
        )?;
        Ok((more, out))
    }

    /// [`Self::intersect_with_plane_owned_using`] into `out` (reset first). On an error
    /// `out` keeps what was appended before it, as upstream leaves its output arrays.
    ///
    /// Not upstream (#15049): `contact_tol` (`revolved_contact_tol`, nonzero where both
    /// surfaces are faces') trims a meridian to the plane's domain without breaking it
    /// where it stays inside on both sides (`Plane::trim_curve_to_plane_domain_joined`).
    #[allow(clippy::too_many_lines)] // one upstream function
    #[allow(clippy::too_many_arguments)]
    fn intersect_with_plane_owned_using_into(
        &self,
        k: &Kernel,
        plane: &Plane,
        plane_owner: PlaneOwner,
        other_uv_domain: &Extent2d,
        approx_tol_3d: Option<f64>,
        iso: SweepIsoFn<'_>,
        contact_tol: f64,
        out: &mut SurfaceIntersection,
    ) -> Result<bool> {
        *out = SurfaceIntersection::default();

        // use general intersection for nonPlanar generators
        if !self.planar_generator {
            return Ok(true);
        }

        // plane and RevolutionSurface locals
        let plane_normal = plane.position().z_axis();
        let plane_origin = plane.position().origin();
        let axis = self.position.z_axis();
        let ang_tol_rad = EFF_ZERO_SQRT;
        let tol = approx_tol_3d.unwrap_or(EFF_ZERO_SQRT);

        // the generator's out-of-bounds flag is the surface's during the call
        // (SmTemporaryChangeValue)
        let mut gen = self.gen()?.clone();
        if let Some(b) = gen_base_mut(&mut gen) {
            b.set_out_of_bounds_enabled(self.base.is_out_of_bounds_enabled());
        }

        // get plane bounding box increased by tolerance (status ignored)
        let mut plane_pbox =
            ignored(plane.bounding_boxes(k, &plane.natural_uv_domain(), plane_owner))?
                .map(|(_, p)| p)
                .unwrap_or_default();
        plane_pbox.expand_absolute(tol);

        // The curve pieces of `crv` inside the plane domain when its pseudo box meets
        // the plane's (statuses ignored).
        let trim = |crv: &Curve, plane_pbox: &PseudoBox| -> Result<Vec<Curve>> {
            let req = CurveBoxRequest {
                pseudo: true,
                ..CurveBoxRequest::default()
            };
            let curve_pbox =
                ignored(crv.calculate_bounding_box(k, &crv.natural_interval(), req, true))?
                    .and_then(|b| b.pseudo)
                    .unwrap_or_default();
            if plane_pbox.are_disjoint(&curve_pbox, None) {
                return Ok(Vec::new());
            }
            // (not upstream, #15049) where both surfaces are faces', a meridian a hair
            // outside a side of the plane's domain that it is tangent to stays one curve
            let pieces = if contact_tol > 0.0 {
                plane.trim_curve_to_plane_domain_joined(k, other_uv_domain, crv, tol)
            } else {
                plane.trim_curve_to_plane_domain(k, other_uv_domain, crv, tol)
            };
            Ok(ignored(pieces)?.unwrap_or_default())
        };

        // when RevolutionAxis is perpendicular to the plane normal
        if axis.is_perpendicular_to(plane_normal, rad_to_deg(ang_tol_rad)) {
            // when the plane does not contain the axis
            let vec_between = self.position.origin() - plane_origin;
            let dist_plane_to_center = vec_between.dot(plane_normal);
            if dist_plane_to_center.abs() > tol {
                return Ok(true);
            }

            let start_ang_rad = self.start_angle_deg() * PI / 180.0;
            let end_ang_rad = self.end_angle_deg() * PI / 180.0;

            // the generator rotated into the plane on its positive, then negative side
            let mut target_vec = axis.cross(plane_normal);
            for side in 0..2 {
                if side == 1 {
                    target_vec *= -1.0;
                }
                let mut angle_rad = axis
                    .ccw_angle_between(self.position.x_axis(), target_vec)
                    .map_err(|e| {
                        Failure::new(OP_XPLANE, SurfaceFailure::AngleNotMeasured)
                            .caused_by(e)
                            .into_error()
                    })?;
                if angle_rad < 0.0 {
                    angle_rad += 2.0 * PI;
                }

                if angle_rad > start_ang_rad - ang_tol_rad && angle_rad < end_ang_rad + ang_tol_rad
                {
                    // the generator's SmBSplineCurve part, rotated about the axis
                    let rot_ang_rad = angle_rad; // was dAngleRad-dStartAngRad [B143]
                    let mut trans = Axis2Placement::IDENTITY;
                    trans.translate(-self.position.origin());
                    trans.rotate_about_axis(rot_ang_rad, axis);
                    trans.translate(self.position.origin());
                    // Not upstream (WR-721, #2405): a circle generator (a torus's) rotated
                    // as the circle it is, so the meridian keeps its kind
                    let crv = if let CurveKind::Ellipse(_) = gen.kind() {
                        let mut c = gen.clone();
                        c.transform(k, &trans, None)?;
                        c
                    } else {
                        let mut c = gen_base(&gen)?.copy();
                        c.transform(&trans, None)?;
                        Curve::from(c)
                    };

                    if side == 1 {
                        // (upstream expands the plane box a second time here)
                        plane_pbox.expand_absolute(tol);
                    }
                    for c in trim(&crv, &plane_pbox)? {
                        out.curves_3d.push(c);
                        out.curve_types.push(TsectCurveType::Crossing);
                    }
                }
            }
        }
        // when RevolutionAxis is parallel to the plane normal
        else if axis.is_parallel_to(plane_normal, rad_to_deg(ang_tol_rad)) {
            let surf_param = if self.swap_uv {
                SurfParamType::U
            } else {
                SurfParamType::V
            };

            // the generator's intersections with the plane
            let d = -plane_origin.dot(plane_normal);
            let gen_ivl = gen.natural_interval();
            let normals = [plane_normal];
            let sols = gen
                .global_property_analysis(
                    k,
                    &gen_ivl,
                    CurvePropertyType::PlaneIntersection,
                    ZONE_TOL_3D,
                    &PropertyAnalysisOptions {
                        property_value: Some(d),
                        opt_vectors: &normals,
                        want_comb: false,
                        handle: Some(GenHandle(gen_ivl)),
                    },
                )?
                .solutions;

            let is_closed = gen.is_closed(k, &gen_ivl, 0.0)?;

            for sol in sols.as_slice() {
                let iso_param = sol.start.param(0)?;
                let mut is_tangent = false;
                let pv = gen.evaluate(k, iso_param, 2, true, true)?;
                let d1 = pv.get(1).copied().unwrap_or(Vec3::UNDEF);
                let d2 = pv.get(2).copied().unwrap_or(Vec3::UNDEF);

                if sol.solution_type == SolutionType::RangeOfValues
                    || d1.is_perpendicular_to(plane_normal, rad_to_deg(ang_tol_rad))
                {
                    is_tangent = true;
                    // a flat tangency: the general surf/surf solver is needed (upstream
                    // empties only the 3D curves: the curve types found so far stay)
                    if d2.length() < EFF_ZERO_SQRT {
                        out.curves_3d.clear();
                        return Ok(true);
                    }
                }

                if is_closed && are_same(iso_param, gen_ivl.max()) {
                    continue;
                }

                let crv = iso(self, k, surf_param, iso_param)?;
                for c in trim(&crv, &plane_pbox)? {
                    out.curves_3d.push(c);
                    out.curve_types.push(if is_tangent {
                        TsectCurveType::Tangent
                    } else {
                        TsectCurveType::Crossing
                    });
                }
            }
        }
        // Plane cuts RevolutionSurface at an angle
        else {
            return Ok(true);
        }

        // (the curve types are appended with the curves, as upstream's)
        for (c, t) in out.curves_3d.iter().zip(out.curve_types.iter_mut()) {
            out.surface1_uv_curves.push(None);
            out.surface2_uv_curves.push(None);
            if c.is_degenerate(k, EFF_ZERO, None)? {
                *t = TsectCurveType::Touching;
            }
            out.deviations.push(0.0);
        }
        Ok(false)
    }
}

/// [`test_for_iso_circles`] in both directions, as a sphere's and a torus's fit from their
/// NURB ask for it: `None` when either direction's iso curves are not all circles, else the
/// u and the v results. Each direction tests an iso curve at every knot of its own and two
/// between, and stops at the first that is no circle; both must find circles, and the test
/// changes nothing, so the order does not change the answer. The direction with fewer knots
/// goes first: a tube swept along a helix (a 40-turn coil, #25640) has a circle at each of
/// its hundreds of knots along the helix and no circle the other way, and testing the
/// helix's knots first made about 190 circles for each of the sphere and the torus before
/// the other direction refused at its first curve.
///
/// One difference only in what is raised: where the first direction finds no circles, an
/// error the other one would have raised (an iso curve it cannot make) is no longer reached,
/// as it was not before when the order was the other way.
///
/// # Errors
///
/// Those of [`test_for_iso_circles`] and of the knots.
pub fn iso_circles_both_ways(
    k: &Kernel,
    surface: &BSplineSurface,
    tol_3d: f64,
    ang_tol_rad: f64,
) -> Result<Option<(IsoCircles, IsoCircles)>> {
    let (u_knots, _) = surface.knots(SurfParamType::U, None)?;
    let (v_knots, _) = surface.knots(SurfParamType::V, None)?;
    let v_first = v_knots.len() < u_knots.len();
    let order = if v_first {
        [SurfParamType::V, SurfParamType::U]
    } else {
        [SurfParamType::U, SurfParamType::V]
    };
    let mut found = [None, None];
    for (slot, dir) in found.iter_mut().zip(order) {
        let iso = test_for_iso_circles(k, surface, dir, tol_3d, ang_tol_rad)?;
        if !iso.found_circles {
            return Ok(None);
        }
        *slot = Some(iso);
    }
    let [Some(first), Some(second)] = found else {
        return Ok(None);
    };
    Ok(Some(if v_first {
        (second, first)
    } else {
        (first, second)
    }))
}

/// Tests whether the iso curves of `surface` in `surf_param`'s direction are circular
/// arcs sharing a frame (`sm_TestForIsoCircles`): at every knot and two points in each
/// knot span, the non-degenerate (within `tol_3d`) iso curves must be arcs; the first
/// gives the radius, angles and frame; later ones are compared with it (parallel and
/// common planes, centres on its axis, start and end angles within `ang_tol_rad`, the
/// line common to their planes). Returns early with `found_circles` false at the first
/// iso curve that is not an arc.
///
/// # Errors
///
/// `SM_ERR` when every iso curve is degenerate; those of the knots, the iso curves and
/// the arc test.
pub fn test_for_iso_circles(
    k: &Kernel,
    surface: &BSplineSurface,
    surf_param: SurfParamType,
    tol_3d: f64,
    ang_tol_rad: f64,
) -> Result<IsoCircles> {
    // init outputs
    let mut out = IsoCircles {
        found_circles: true,
        parallel_planes: true,
        same_plane: true,
        coaxial_centers: true,
        planar_gen_curve: true,
        common_axis: true,
        radius: None,
        angles: None,
        reference_frame: None,
        common_line_point: None,
        common_line_vec: None,
        end_conditioning: None,
    };

    // locals
    let num_check = 3usize;
    let mut first_curve = true;
    let mut second = false;
    let mut z_axis = Vec3::ZERO;
    let mut x_axis = Vec3::ZERO;
    let mut ref_origin = Point3::ZERO;
    let mut ref_rad = 0.0;
    let mut this_common_line_point = Vec3::UNDEF;
    let mut this_common_line_vec = Vec3::UNDEF;
    let mut start_ang_deg1 = 0.0;
    let mut end_ang_deg1 = 0.0;

    // get surface knots in test directon
    let (knots, _) = surface.knots(surf_param, None)?;

    // Build testValues: for every knot value + lNumCheck sample points in between
    let mut test_vals: Vec<f64> = Vec::new();
    let Some(&k0) = knots.first() else {
        return Err(SolidError::invalid_input(OP_ISO_CIRCLES, "no knots"));
    };
    test_vals.push(k0);
    for pair in knots.windows(2) {
        let (last_knot, curr_knot) = match pair {
            [a, b] => (*a, *b),
            _ => continue,
        };
        for ll in 0..num_check - 1 {
            let t = (ll as f64 + 1.0) / num_check as f64;
            test_vals.push(last_knot + t * (curr_knot - last_knot));
        }
        test_vals.push(curr_knot);
    }

    // for every test value
    let mut n_degen = 0usize;
    for &val in &test_vals {
        // make isoParameter Curve
        let iso = surface
            .create_iso_parametric_curve(k, surf_param, val, IsoCurveOptions::default())?
            .curve;
        #[cfg(feature = "test-support")]
        ISO_CURVES_TESTED.with(|n| n.set(n.get().saturating_add(1)));

        // skip degenerate curves
        if iso.is_degenerate(k, tol_3d, None)? {
            n_degen += 1;
            continue;
        }

        // when isoParameterCurve is not a circular Arc
        // (not upstream: the first curve's end angle's conditioning is read off it, #15039)
        let samples = first_curve.then(|| iso.clone());
        let Some((this_ref_frame, rad, start_ang_deg, end_ang_deg)) =
            Curve::from(iso).is_arc(k, 5, tol_3d)?
        else {
            out.found_circles = false;
            return Ok(out);
        };

        // The first time through get output reference frame, radius and angle extent
        if first_curve {
            out.end_conditioning =
                samples.and_then(|c| end_angle_conditioning(&c, &this_ref_frame, end_ang_deg));
            first_curve = false;
            second = true;
            out.radius = Some(rad);
            out.angles = Some(Extent1d::from_min_max(start_ang_deg, end_ang_deg));
            out.reference_frame = Some(this_ref_frame);
            z_axis = this_ref_frame.z_axis();
            x_axis = this_ref_frame.x_axis();
            ref_origin = this_ref_frame.origin();
            ref_rad = rad;
            start_ang_deg1 = start_ang_deg;
            end_ang_deg1 = end_ang_deg;
            continue;
        }

        // compare 1st reference frame to current one
        // when Z axes are not parallel - isoParameter curves are not on parallel planes
        if out.parallel_planes && z_axis.dot(this_ref_frame.z_axis()) < 1.0 - EFF_ZERO {
            out.parallel_planes = false;
            out.same_plane = false;
        }

        // (SamePlane is already false if ParallelPlanes is.)
        if out.same_plane {
            let mut diff = this_ref_frame.origin() - ref_origin;
            let len = diff.length();
            if len >= tol_3d {
                diff /= len;
                if diff.dot(z_axis).abs() > tol_3d {
                    out.same_plane = false;
                }
            }
        }

        // Check centers all on same axis
        if out.coaxial_centers {
            let (dist_from_axis, _) =
                line_point_distance(ref_origin, z_axis, this_ref_frame.origin());
            if dist_from_axis > tol_3d {
                out.coaxial_centers = false;
            }
        }

        // when arcs do not start and stop on same plane
        if out.planar_gen_curve {
            // (AngleBetween's status is ignored upstream: a failure gives 0)
            let ang_rad = ignored(x_axis.angle_between(this_ref_frame.x_axis()))?.unwrap_or(0.0);
            // angle test only
            if ang_rad.abs() > ang_tol_rad
                || (start_ang_deg1 - start_ang_deg).abs() > ang_tol_rad
                || (end_ang_deg1 - end_ang_deg).abs() > ang_tol_rad
            {
                out.planar_gen_curve = false;
            }

            // position test
            if (rad * ang_rad).abs() > tol_3d
                || (rad * ((start_ang_deg1 - start_ang_deg) * PI / 180.0)).abs() > tol_3d
                || (rad * ((end_ang_deg1 - end_ang_deg) * PI / 180.0)).abs() > tol_3d
            {
                out.planar_gen_curve = false;
            }
        }

        // find line of intersection between two isoCurve planes
        if out.common_axis {
            // not upstream (WR-743): planes whose normals are within the angle tolerance are
            // parallel, so the line upstream gets from them (off the axis by rounding / angle) is
            // rounding. Within tol_3d of each other over both whole circles (see `circles_in_one_plane`) they are one plane, beyond it two,
            // whatever `intersect_two_planes` judges on its own coordinate-scaled tolerance; a
            // line it still finds is kept. Other planes are intersected as usual.
            let tilt = z_axis.cross(this_ref_frame.z_axis()).length();
            let near_parallel = tilt < ang_tol_rad;
            let planes = if near_parallel
                && circles_in_one_plane(
                    (ref_origin, z_axis, ref_rad),
                    (this_ref_frame.origin(), this_ref_frame.z_axis(), rad),
                    tilt,
                    tol_3d,
                ) {
                Ok(PlanesIntersection::Parallel { coincident: true })
            } else {
                intersect_two_planes(
                    ref_origin,
                    z_axis,
                    this_ref_frame.origin(),
                    this_ref_frame.z_axis(),
                )
                .map(|p| match p {
                    PlanesIntersection::Parallel { .. } if near_parallel => {
                        PlanesIntersection::Parallel { coincident: false }
                    }
                    p => p,
                })
            };
            let (success, coincident) = match planes {
                Ok(PlanesIntersection::Line { point, direction }) => {
                    this_common_line_point = point;
                    this_common_line_vec = direction;
                    (true, false)
                }
                Ok(PlanesIntersection::Parallel { coincident }) => (false, coincident),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => (false, false),
            };

            // when this is the 2nd isoParamCurve
            if second {
                if success {
                    // when planes intersected uniquely - save common line
                    second = false;
                    out.common_line_point = Some(this_common_line_point);
                    out.common_line_vec = Some(this_common_line_vec);
                } else if !coincident {
                    // when planes were parallel but not coincident
                    out.common_axis = false;
                }
            } else {
                // not upstream (WR-743): a plane with no line (parallel, not coincident) has no common
                // line with the others; `this_common_line_*` are then the last `Line` answer's, stale
                if !success && !coincident {
                    out.common_axis = false;
                    continue;
                }
                // compare subsequent common lines against 1st common line
                let line_point = out.common_line_point.unwrap_or(Vec3::UNDEF);
                let line_vec = out.common_line_vec.unwrap_or(Vec3::UNDEF);
                let (dist1, _) = line_point_distance(line_point, line_vec, this_common_line_point);
                let (dist2, _) =
                    line_point_distance(this_common_line_point, this_common_line_vec, line_point);
                if dist1 > tol_3d || dist2 > tol_3d {
                    out.common_axis = false;
                }
            }
        }
    }

    // all done
    if n_degen == test_vals.len() {
        return Err(SolidError::surface(
            OP_ISO_CIRCLES,
            SurfaceFailure::NurbNotAnalytic {
                check: AnalyticCheck::IsoCurvesDegenerate,
            },
        ));
    }
    Ok(out)
}
