// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p1::*;

use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::curve::ellipse::p2::same_point_angles;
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

// ---- the generator (a curve derived from SmBSplineCurve) -------------------------------

/// The `SmBSplineCurve` base object of a generator.
pub fn gen_base(c: &Curve) -> Result<&BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(b) => Ok(b),
        CurveKind::Ellipse(e) => Ok(e.base()),
        CurveKind::Line(l) => Ok(l.base()),
        CurveKind::Hyperbola(h) => Ok(h.base()),
        CurveKind::Parabola(p) => Ok(p.base()),
        _ => Err(not_b_spline()),
    }
}

/// The `SmBSplineCurve` base object of a generator, mutably (`None` for a kind not
/// derived from `SmBSplineCurve`).
pub fn gen_base_mut(c: &mut Curve) -> Option<&mut BSplineCurve> {
    match c.kind_mut() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Ellipse(e) => Some(&mut e.base),
        CurveKind::Line(l) => Some(&mut l.base),
        CurveKind::Hyperbola(h) => Some(&mut h.base),
        CurveKind::Parabola(p) => Some(p.base_mut()),
        _ => None,
    }
}

/// `GetSTEPInterval` of a generator.
pub fn gen_step_interval(c: &Curve) -> Result<Extent1d> {
    match c.kind() {
        CurveKind::BSpline(b) => Ok(b.step_interval()),
        CurveKind::Ellipse(e) => Ok(e.step_interval()),
        CurveKind::Line(l) => Ok(l.step_interval()),
        CurveKind::Hyperbola(h) => Ok(h.step_interval()),
        CurveKind::Parabola(p) => Ok(p.step_interval()),
        _ => Err(not_b_spline()),
    }
}

/// The generator `c` with the out-of-bounds flag `enabled`
/// (`SmTemporaryChangeValue<SmBoolean>(m_pGenCurve->GetOutOfBoundsEnabled(), ..)`):
/// only the B-spline evaluation reads the flag, so only that kind is copied.
pub fn gen_with_out_of_bounds(c: &Curve, enabled: bool) -> Option<Curve> {
    match c.kind() {
        CurveKind::BSpline(b) if b.is_out_of_bounds_enabled() != enabled => {
            let mut b = b.clone();
            b.set_out_of_bounds_enabled(enabled);
            Some(Curve::from(b))
        }
        _ => None,
    }
}

/// The sweep iso-curve maker of the NURB and polar-converter rebuilds: upstream's
/// virtual `CreateIsoParametricCurve(.., eSurfParam, dIsoParameter, ..)` without trim
/// domain, of [`SurfOfRevolution`] or of a derived class (`SmTorus`).
pub type SweepIsoFn<'a> =
    &'a dyn Fn(&SurfOfRevolution, &Kernel, SurfParamType, f64) -> Result<Curve>;

// ---- results ---------------------------------------------------------------------------

/// The result of [`SurfOfRevolution::create_iso_parametric_curve`].
#[derive(Debug, Clone)]
pub struct RevolutionIsoCurve {
    /// The 3D iso-parametric curve (`rpNewIsoCurve`): a circle (an [`Ellipse`] of
    /// class `SmCircle`) in the sweep direction, else the B-spline extraction.
    pub curve: Curve,
    /// The achieved maximum gap (`pOptMaxGap3d`), always `0`.
    pub max_gap_3d: f64,
    /// The 2D UV line when asked for and built (`pOptUVIsoCurve`).
    pub uv_iso_curve: Option<Curve>,
}

/// The result of [`SurfOfRevolution::create_directrix_at_generator_param`].
#[derive(Debug, Clone)]
pub struct DirectrixAtGeneratorParam {
    /// The circular arc through the generator point (`rpDirectrix`).
    pub directrix: Curve,
    /// Its radius (`dRadius`).
    pub radius: f64,
    /// Its centre on the axis (`rAxisLocation`).
    pub axis_point: Point3,
}

// ---- the surface -----------------------------------------------------------------------

/// A surface of revolution (`SmSurfOfRevolution`): `S(u, v) = C(v) + cos(u) A(v) +
/// sin(u) B(v)` for the generator point `P(v)`, its projection `C(v)` onto the axis,
/// `A = P - C` and `B = Z x A`, with `u` the angle in degrees from the X axis about
/// the Z axis of [`SurfOfRevolution::position`] and `v` the generator's STEP
/// parameter, plus its B-spline surface (the sweep direction is NURB `u`, or `v` with
/// `swap_uv`) and the polar conversion table of the sweep direction.
#[derive(Debug, Clone)]
pub struct SurfOfRevolution {
    /// The `SmBSplineSurface` base object.
    pub base: BSplineSurface,
    /// `m_pGenCurve`: the generating curve (`None` only for [`Self::empty`]).
    pub gen_curve: Option<Curve>,
    /// `m_bMakeNurbGenCurve`.
    pub make_nurb_gen_curve: bool,
    /// `m_bPlanarGenerator`: the generator is planar and on the X/Z plane.
    pub planar_generator: bool,
    /// `m_vPosition`: a point on the axis, the 0 degree direction and the axis (Z).
    pub position: Axis2Placement,
    /// `m_vAnalUVDomain`: angles in degrees (x) by generator parameters (y).
    pub anal_uv_domain: Extent2d,
    /// `m_bSwapUV`: the NURB's v is the sweep direction.
    pub swap_uv: bool,
    /// `m_vPolarConverter`: the sweep direction's conversion table.
    pub polar: PolarConversion,
    /// The original sweep curve `m_vPolarConverter` owns (`m_cpCurve`), retaining
    /// its object identity while numerical users borrow the ellipse kind.
    pub polar_curve: Option<Curve>,
}

impl SurfOfRevolution {
    /// An evaluation copy with an exact, owner-preserving generator. `depth` is
    /// the generator's depth in the shared `MAX_GEOMETRY_NESTING` (32) geometry traversal.
    pub fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        let gen_curve = self
            .gen_curve
            .as_ref()
            .map(|c| c.clone_for_evaluation_depth(depth))
            .transpose()?;
        let polar_curve = self.polar_curve.as_ref().map(|curve| {
            let mut copy = curve.clone();
            if let (CurveKind::Ellipse(copy), CurveKind::Ellipse(original)) =
                (copy.kind_mut(), curve.kind())
            {
                *copy.base_mut() = original.base().clone_exact();
            }
            copy
        });
        Ok(Self {
            base: self.base.clone_exact(),
            gen_curve,
            make_nurb_gen_curve: self.make_nurb_gen_curve,
            planar_generator: self.planar_generator,
            position: self.position,
            anal_uv_domain: self.anal_uv_domain,
            swap_uv: self.swap_uv,
            polar: self.polar.clone(),
            polar_curve,
        })
    }

    /// `SmSurfOfRevolution_TYPE` (`SURF_BASE_TYPE + 20`).
    pub const TYPE: i64 = SURF_OF_REVOLUTION_TYPE;

    /// A copy whose B-spline objects (the base surface, the generator and the sweep
    /// circle) are kept exactly ([`BSplineSurface::clone_exact`],
    /// [`BSplineCurve::clone_exact`]): `Clone` goes through the `copy`s, which fix the
    /// knots up, while upstream works on the original objects.
    #[must_use]
    pub fn clone_exact(&self) -> Self {
        Self {
            base: self.base.clone_exact(),
            gen_curve: self.gen_curve.as_ref().map(Curve::clone_exact_bounded),
            make_nurb_gen_curve: self.make_nurb_gen_curve,
            planar_generator: self.planar_generator,
            position: self.position,
            anal_uv_domain: self.anal_uv_domain,
            swap_uv: self.swap_uv,
            polar: self.polar.clone(),
            polar_curve: self.polar_curve.as_ref().map(Curve::clone_exact_bounded),
        }
    }

    // ---- construction ---------------------------------------------------------------

    /// The empty surface `ReadFromDB` fills (`SmSurfOfRevolution()`): no generator, no
    /// NURB, the identity placement and an "inside out" domain.
    #[must_use]
    pub fn empty() -> Self {
        Self {
            base: BSplineSurface::new(),
            gen_curve: None,
            make_nurb_gen_curve: false,
            planar_generator: false,
            position: Axis2Placement::IDENTITY,
            anal_uv_domain: Extent2d::new(),
            swap_uv: false,
            polar: PolarConversion::new(),
            polar_curve: None,
        }
    }

    /// Whether the angles of `sweep_iso`, a sweep circle of this surface, are its sweep
    /// interval, each end one point on the circle ([`same_point_angles`]).
    pub fn measures_the_sweep(&self, sweep_iso: &Curve) -> bool {
        let CurveKind::Ellipse(circle) = sweep_iso.kind() else {
            return false;
        };
        let (measured, sweep) = (circle.step_interval(), self.anal_uv_domain.u_interval());
        let scale = circle.position().origin().max_dimension() + circle.radius().abs();
        same_point_angles(circle, measured.min(), sweep.min(), scale)
            && same_point_angles(circle, measured.max(), sweep.max(), scale)
    }

    /// Not upstream: the largest distance from the axis of the generator's control points,
    /// which bounds the profile's distance from it (a NURB lies in the hull of its control
    /// points where its weights are positive; a zero weight puts its point at infinity).
    ///
    /// # Errors
    ///
    /// Those of the generator's control polygon (`SM_ERR` without a NURB).
    pub fn widest_control_point_radius(&self) -> Result<f64> {
        let (o, z) = (self.position.origin(), self.position.z_axis());
        let (points, _) = gen_base(self.gen()?)?.control_polygon()?;
        Ok(points.iter().fold(0.0_f64, |widest, &p| {
            let d = p - o;
            let r = (d - z * d.dot(z)).length();
            // a point at infinity (a zero weight) bounds nothing: `max` would drop its NaN
            if r.is_finite() {
                widest.max(r)
            } else {
                f64::INFINITY
            }
        }))
    }

    // ---- access ---------------------------------------------------------------------

    /// The `SmBSplineSurface` base object.
    #[must_use]
    pub const fn base(&self) -> &BSplineSurface {
        &self.base
    }

    pub fn gen(&self) -> Result<&Curve> {
        self.gen_curve
            .as_ref()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))
    }

    /// The generating curve (`GetGenCurve`).
    #[must_use]
    pub const fn gen_curve(&self) -> Option<&Curve> {
        self.gen_curve.as_ref()
    }

    /// Whether the NURB's v is the sweep direction (`GetSwapUV`).
    #[must_use]
    pub const fn swap_uv(&self) -> bool {
        self.swap_uv
    }

    /// Flips [`Self::swap_uv`] (`ToggleSwapUVBit`).
    pub fn toggle_swap_uv_bit(&mut self) {
        self.swap_uv = !self.swap_uv;
    }

    /// The STEP domain: angles in degrees by generator parameters (`GetSTEPUVDomain`).
    #[must_use]
    pub const fn step_uv_domain(&self) -> Extent2d {
        self.anal_uv_domain
    }

    /// The start angle in degrees (`GetStartAngleDeg`).
    #[must_use]
    pub const fn start_angle_deg(&self) -> f64 {
        self.anal_uv_domain.min().x
    }

    /// The end angle in degrees (`GetEndAngleDeg`).
    #[must_use]
    pub const fn end_angle_deg(&self) -> f64 {
        self.anal_uv_domain.max().x
    }

    /// The axis placement (`GetPosition`).
    #[must_use]
    pub const fn position(&self) -> &Axis2Placement {
        &self.position
    }

    /// Whether out-of-bounds evaluation is enabled (`IsOutOfBoundsEnabled`).
    #[must_use]
    pub fn is_out_of_bounds_enabled(&self) -> bool {
        self.base.is_out_of_bounds_enabled()
    }

    /// Enables or disables out-of-bounds evaluation of the surface and of its
    /// generator (`SetOutOfBoundsEnabled`, which sets the generator's
    /// `SmBSplineCurve` flag too; the empty I/O surface has no generator to set).
    pub fn set_out_of_bounds_enabled(&mut self, enabled: bool) {
        *self.base.out_of_bounds_enabled_mut() = enabled;
        if let Some(gen) = self.gen_curve.as_mut() {
            if let Some(b) = gen_base_mut(gen) {
                b.set_out_of_bounds_enabled(enabled);
            }
        }
    }

    /// `m_bMakeNurbGenCurve`: whether an equivalent NURB is made for an unbounded
    /// analytic generator.
    #[must_use]
    pub const fn make_nurb_gen_curve(&self) -> bool {
        self.make_nurb_gen_curve
    }

    /// The sweep circle the polar converter was set up with (`m_cpCurve`).
    #[must_use]
    pub const fn polar_curve(&self) -> Option<&Ellipse> {
        match self.polar_curve.as_ref() {
            Some(curve) => match curve.kind() {
                CurveKind::Ellipse(ellipse) => Some(ellipse),
                _ => None,
            },
            None => None,
        }
    }

    /// Whether the generator is planar and on the X/Z plane (`m_bPlanarGenerator`).
    #[must_use]
    pub const fn planar_generator(&self) -> bool {
        self.planar_generator
    }

    /// The polar conversion table of the sweep direction (`m_vPolarConverter`).
    #[must_use]
    pub const fn polar_converter(&self) -> &PolarConversion {
        &self.polar
    }

    /// Whether the sweep direction converts exactly (`HavePolarConversion`).
    #[must_use]
    pub const fn have_polar_conversion(&self) -> bool {
        self.polar.is_polar_conversion_possible()
    }

    /// `SetContext`: contexts are not modelled (no effect).
    pub const fn set_context(&self) {}

    /// `SmSurfOfRevolution_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmSurfOfRevolution"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmSurfOfRevolution"
    }

    /// `"SmSurfOfRevolution"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmSurfOfRevolution"
    }

    /// `SmSurfOfRevolution_TYPE` or a type the B-spline surface is (`IsKindOf`).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::is_kind_of`].
    pub fn is_kind_of(&self, t: i64) -> Result<bool> {
        if t == Self::TYPE {
            return Ok(true);
        }
        self.base.is_kind_of(t)
    }

    /// Whether the generator is bounded (`IsBounded`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator.
    pub fn is_bounded(&self) -> Result<bool> {
        Ok(self.gen()?.is_bounded())
    }

    /// The NURB interval of the generator direction and its NURB parameter: v, or u
    /// with [`Self::swap_uv`] (`GetGenDirParamExtent`).
    #[must_use]
    pub fn gen_dir_param_extent(&self) -> (Extent1d, SurfParamType) {
        // get m_pNurb UVDomain
        let nurb_uv_domain = self.base.natural_uv_domain();
        if self.swap_uv {
            (nurb_uv_domain.u_interval(), SurfParamType::U)
        } else {
            (nurb_uv_domain.v_interval(), SurfParamType::V)
        }
    }

    // ---- equality -------------------------------------------------------------------

    /// `operator==`: equal B-spline surfaces, generators, planarity flags, placements,
    /// STEP domains, swap flags and polar converters (tables, and the converters'
    /// circles).
    ///
    /// # Errors
    ///
    /// Those of the generator comparison.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // first check the base
        if !self.base.approx_eq(&other.base) {
            return Ok(false);
        }

        // check equivalence of these objects
        let gen_eq = match (&self.gen_curve, &other.gen_curve) {
            (None, None) => true,
            (Some(a), Some(b)) => a.approx_eq(k, b)?,
            _ => false,
        };
        Ok(gen_eq
            && self.planar_generator == other.planar_generator
            && self.position.approx_eq(&other.position)
            && self.anal_uv_domain.are_same(&other.anal_uv_domain)
            && self.swap_uv == other.swap_uv
            && self.polar_eq(k, other))
    }

    /// `SmPolarConversion::operator==` of the converters, which own their circles.
    fn polar_eq(&self, k: &Kernel, other: &Self) -> bool {
        let _ = k;
        let (a, b) = (&self.polar, &other.polar);
        let has_curve = self.polar_curve.is_some();
        let curves_eq = !has_curve
            || match (self.polar_curve(), other.polar_curve()) {
                (None, None) => true,
                (Some(c), Some(d)) => c.approx_eq(d),
                _ => false,
            };
        a.approx_eq(b) && curves_eq
    }

    /// Rotates `point` about the axis onto the start (X/Z) half plane and returns the
    /// rotation angle(s) in degrees mapped into the sweep interval
    /// (`TransformPointToStartPlane`: `smgu_TransformPointToStartPlane` with the
    /// placement and the STEP U interval).
    ///
    /// # Errors
    ///
    /// Those of `smgu_TransformPointToStartPlane`.
    pub fn transform_point_to_start_plane(
        &self,
        point: Point3,
        dist_tol_3d: f64,
        snap_to_seams: bool,
    ) -> Result<StartPlanePoint> {
        let sweep_ivl_deg = self.anal_uv_domain.u_interval();
        transform_point_to_start_plane(
            point,
            &self.position,
            &sweep_ivl_deg,
            dist_tol_3d,
            snap_to_seams,
        )
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]). The generator and polar
/// curves are written through their own digests, so a surface of revolution about a curve
/// with none has none.
impl crate::geom::content::Content for SurfOfRevolution {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            base,
            gen_curve,
            make_nurb_gen_curve,
            planar_generator,
            position,
            anal_uv_domain,
            swap_uv,
            polar,
            polar_curve,
        } = self;
        d.tag(0x5E7);
        base.content(d)?;
        gen_curve.content(d)?;
        d.bool(*make_nurb_gen_curve);
        d.bool(*planar_generator);
        position.content(d)?;
        anal_uv_domain.content(d)?;
        d.bool(*swap_uv);
        polar.content(d)?;
        polar_curve.content(d)
    }
}
