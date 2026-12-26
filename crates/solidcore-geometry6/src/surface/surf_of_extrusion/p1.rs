// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p1::*;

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

/// The `SmBSplineCurve` base object of a generator, mutably.
pub fn gen_base_mut(c: &mut Curve) -> Result<&mut BSplineCurve> {
    match c.kind_mut() {
        CurveKind::BSpline(b) => Ok(b),
        CurveKind::Ellipse(e) => Ok(&mut e.base),
        CurveKind::Line(l) => Ok(&mut l.base),
        CurveKind::Hyperbola(h) => Ok(&mut h.base),
        CurveKind::Parabola(p) => Ok(p.base_mut()),
        _ => Err(not_b_spline()),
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

/// A handle naming a curve in the curve solves' solutions (upstream's curve
/// pointer): `id` tells the objects apart (the generator, its cache's analytic
/// replacement, the directrix line), `ivl` answers `GetNaturalInterval`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle {
    pub id: u8,
    pub ivl: Extent1d,
}

impl CurveHandle {
    /// The generator `c` (`id` 0) and its cache's analytic replacement (`id` 1).
    pub fn gen_pair(c: &Curve) -> (Self, Self) {
        let ivl = c.natural_interval();
        (Self { id: 0, ivl }, Self { id: 1, ivl })
    }
}

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.ivl)
    }
}

// ---- the surface -----------------------------------------------------------------------

/// A surface of extrusion (`SmSurfOfExtrusion`): `S(u, v) = C(u) + v E` for the
/// generator `C` (its STEP parameter `u`) and the extrusion vector `E`, over the STEP
/// domain [`SurfOfExtrusion::step_uv_domain`], plus its B-spline surface (the
/// generator direction is NURB `u`, or `v` with `swap_uv`).
#[derive(Debug, Clone)]
pub struct SurfOfExtrusion {
    /// The `SmBSplineSurface` base object.
    pub base: BSplineSurface,
    /// `m_pGenCurve`: the generating curve (`None` only for [`Self::empty`]).
    pub gen_curve: Option<Curve>,
    /// `m_vOrigin`: a point on the generator, origin of the extrusion parameter.
    pub origin: Point3,
    /// `m_vExtrusionVec`: the sweep direction and speed.
    pub extrusion_vec: Vec3,
    /// `m_vAnalUVDomain`: generator parameters (x) by extrusion parameters (y).
    pub anal_uv_domain: Extent2d,
    /// `m_eOrientation`.
    pub orientation: CurveOrientType,
    /// `m_bSwapUV`: the NURB's v is the generator direction.
    pub swap_uv: bool,
    /// `m_vCurvePoint`: a point of the generator's plane or line.
    pub curve_point: Point3,
    /// `m_vCurveVec`: the generator's plane normal or line direction.
    pub curve_vec: Vec3,
}

impl SurfOfExtrusion {
    /// An evaluation copy with an exact, owner-preserving generator. `depth` is
    /// the generator's depth in the shared `MAX_GEOMETRY_NESTING` (32) geometry traversal.
    pub fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Ok(Self {
            base: self.base.clone_exact(),
            gen_curve: self
                .gen_curve
                .as_ref()
                .map(|c| c.clone_for_evaluation_depth(depth))
                .transpose()?,
            origin: self.origin,
            extrusion_vec: self.extrusion_vec,
            anal_uv_domain: self.anal_uv_domain,
            orientation: self.orientation,
            swap_uv: self.swap_uv,
            curve_point: self.curve_point,
            curve_vec: self.curve_vec,
        })
    }

    /// [`SurfOfExtrusion::clone_for_evaluation`] for a copy that stands for this surface
    /// object (upstream's pointer to it): it shares this surface's NURB cell, so a NURB a
    /// read-only query makes through the copy is kept on this surface too.
    pub(crate) fn clone_for_evaluation_shared(&self, depth: usize) -> Result<Self> {
        let mut copy = self.clone_for_evaluation(depth)?;
        copy.base = self.base.clone_exact_shared();
        Ok(copy)
    }

    /// Detaches a NURB cell shared with evaluation copies
    /// ([`SurfOfExtrusion::clone_for_evaluation_shared`]).
    pub(crate) fn detach_nurb(&mut self) {
        self.base.detach_nurb();
    }

    /// `SmSurfOfExtrusion_TYPE` (`SURF_BASE_TYPE + 30`).
    pub const TYPE: i64 = SURF_OF_EXTRUSION_TYPE;

    // ---- construction ---------------------------------------------------------------

    /// The empty surface `ReadFromDB` fills (`SmSurfOfExtrusion()`): no generator, no
    /// NURB, undefined vectors and an "inside out" domain.
    #[must_use]
    pub fn empty() -> Self {
        Self {
            base: BSplineSurface::new(),
            gen_curve: None,
            origin: Vec3::UNDEF,
            extrusion_vec: Vec3::UNDEF,
            anal_uv_domain: Extent2d::new(),
            orientation: CurveOrientType::Undefined,
            swap_uv: false,
            curve_point: Vec3::UNDEF,
            curve_vec: Vec3::UNDEF,
        }
    }

    /// The copy (copy constructor, `Copy`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator (upstream signals an error and then
    /// dereferences the null copy).
    pub fn copy(&self) -> Result<Self> {
        if self.gen_curve.is_none() {
            return Err(SolidError::surface(
                OP_COPY,
                SurfaceFailure::SurfaceWithoutGenerator,
            ));
        }
        Ok(self.clone())
    }

    /// The interval an owned generator's `MakeNurb` reparameterises its NURB to
    /// ([`Self::gen_dir_param_extent`]); `None` while the surface has no NURB.
    pub fn owner_ivl(&self) -> Option<Extent1d> {
        self.base
            .gw_nurb()
            .is_some()
            .then(|| self.gen_dir_param_extent().0)
    }

    // ---- access ---------------------------------------------------------------------

    /// The `SmBSplineSurface` base object.
    #[must_use]
    pub const fn base(&self) -> &BSplineSurface {
        &self.base
    }

    /// The `SmBSplineSurface` base object, mutably.
    pub fn base_mut(&mut self) -> &mut BSplineSurface {
        &mut self.base
    }

    /// The recogniser's lazy B-spline generator has the STEP interval as its NURB
    /// interval. Read that domain without making a NURB or choosing a kernel.
    pub fn natural_uv_domain_for_query(&self) -> Extent2d {
        if self.base.gw_nurb().is_none()
            && matches!(
                self.gen_curve.as_ref().map(Curve::kind),
                Some(CurveKind::BSpline(_))
            )
        {
            let min = self.anal_uv_domain.min();
            let max = self.anal_uv_domain.max();
            return if self.swap_uv {
                Extent2d::from_bounds(min.y, min.x, max.y, max.x)
            } else {
                self.anal_uv_domain
            };
        }
        self.base.natural_uv_domain()
    }

    /// A temporary evaluation copy: the surface's and the generator's NURBS data are
    /// kept exactly (no copy-constructor knot fix-up), as
    /// [`crate::surface::surf_of_revolution::SurfOfRevolution::clone_exact`].
    #[must_use]
    pub fn clone_exact(&self) -> Self {
        let mut copy = Self {
            base: self.base.clone_exact(),
            ..self.clone()
        };
        if let (Some(dst), Some(src)) = (
            copy.gen_curve.as_mut().and_then(|g| gen_base_mut(g).ok()),
            self.gen_curve.as_ref().and_then(|g| gen_base(g).ok()),
        ) {
            *dst = src.clone_exact();
        }
        copy
    }

    /// The generator's control points as its NURB stores them, homogeneous `[w x, w y, w z, w]`
    /// (weight 1 for a polynomial one, `z` 0 for a planar one stored without it): the net
    /// [`Self::make_nurb`] translates by the extrusion vector. `None` for a generator with no
    /// NURB yet (a line before its first [`Self::make_nurb`]) or none at all. Not upstream
    /// (#32916: whether the surface is square to its extrusion, read on the exact generator
    /// rather than on the translated net, whose sums round).
    pub fn generator_net(&self) -> Option<Vec<[f64; 4]>> {
        use crate::nurbs::math::{NOW, NOZ};
        let net = gen_base(self.gen().ok()?).ok()?.gw_nurb()?;
        Some(
            net.cpts()
                .iter()
                .map(|c| {
                    let w = if c.w == NOW { 1.0 } else { c.w };
                    let z = if c.z == NOZ { 0.0 } else { c.z };
                    [c.x, c.y, z, w]
                })
                .collect(),
        )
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

    /// The generator and the extrusion vector (`GetCanonical`).
    #[must_use]
    pub const fn canonical(&self) -> (Option<&Curve>, Vec3) {
        (self.gen_curve.as_ref(), self.extrusion_vec)
    }

    /// The point on the generator the extrusion parameter starts from (`GetOrigin`).
    #[must_use]
    pub const fn origin(&self) -> Point3 {
        self.origin
    }

    /// The extrusion vector (`GetExtrusionVector`).
    #[must_use]
    pub const fn extrusion_vector(&self) -> Vec3 {
        self.extrusion_vec
    }

    /// The STEP domain: generator parameters by extrusion parameters
    /// (`GetSTEPUVDomain`).
    #[must_use]
    pub const fn step_uv_domain(&self) -> Extent2d {
        self.anal_uv_domain
    }

    /// The generator's orientation to the extrusion (`m_eOrientation`).
    #[must_use]
    pub const fn orientation(&self) -> CurveOrientType {
        self.orientation
    }

    /// The generator's plane point or line point (`GetCurvePoint`).
    #[must_use]
    pub const fn curve_point(&self) -> Point3 {
        self.curve_point
    }

    /// The generator's plane normal or line direction (`GetCurveVec`).
    #[must_use]
    pub const fn curve_vec(&self) -> Vec3 {
        self.curve_vec
    }

    /// `SetCurvePoint`.
    pub const fn set_curve_point(&mut self, p: Point3) {
        self.curve_point = p;
    }

    /// `SetCurveVec`.
    pub const fn set_curve_vec(&mut self, v: Vec3) {
        self.curve_vec = v;
    }

    /// Whether the NURB's v is the generator direction (`GetSwapUVBit`).
    #[must_use]
    pub const fn swap_uv(&self) -> bool {
        self.swap_uv
    }

    /// Flips [`Self::swap_uv`] (`ToggleSwapUVBit`).
    pub const fn toggle_swap_uv_bit(&mut self) {
        self.swap_uv = !self.swap_uv;
    }

    /// Whether out-of-bounds evaluation is enabled (`IsOutOfBoundsEnabled`).
    #[must_use]
    pub fn is_out_of_bounds_enabled(&self) -> bool {
        self.base.is_out_of_bounds_enabled()
    }

    /// Enables or disables out-of-bounds evaluation of the surface and of its
    /// generator (`SetOutOfBoundsEnabled`, which sets the generator's
    /// `SmBSplineCurve` flag too).
    pub fn set_out_of_bounds_enabled(&mut self, enabled: bool) {
        *self.base.out_of_bounds_enabled_mut() = enabled;
        if let Some(gen) = self.gen_curve.as_mut() {
            if let Ok(b) = gen_base_mut(gen) {
                b.set_out_of_bounds_enabled(enabled);
            }
        }
    }

    /// `SetContext`: contexts are not modelled (no effect).
    pub const fn set_context(&self) {}

    /// `SmSurfOfExtrusion_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmSurfOfExtrusion"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmSurfOfExtrusion"
    }

    /// `"SmSurfOfExtrusion"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmSurfOfExtrusion"
    }

    /// `SmSurfOfExtrusion_TYPE` or a type the B-spline surface is (`IsKindOf`).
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

    /// The STEP extrusion interval and its STEP parameter, always v
    /// (`GetSTEPLinearParamExtent`).
    #[must_use]
    pub fn step_linear_param_extent(&self) -> (Extent1d, SurfParamType) {
        (self.anal_uv_domain.v_interval(), SurfParamType::V)
    }

    /// The NURB interval of the generator direction and its NURB parameter: u, or v
    /// with [`Self::swap_uv`] (`GetGenDirParamExtent`).
    #[must_use]
    pub fn gen_dir_param_extent(&self) -> (Extent1d, SurfParamType) {
        // get m_pNurb UVDomain
        let nurb_uv_domain = self.base.natural_uv_domain();
        if self.swap_uv {
            (nurb_uv_domain.v_interval(), SurfParamType::V)
        } else {
            (nurb_uv_domain.u_interval(), SurfParamType::U)
        }
    }

    // ---- equality -------------------------------------------------------------------

    /// `operator==`: equal B-spline surfaces, generators, origins, extrusion vectors,
    /// STEP domains, orientations, swap flags and generator plane / line data.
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
            && self.origin.approx_eq(other.origin)
            && self.extrusion_vec.approx_eq(other.extrusion_vec)
            && self.anal_uv_domain.are_same(&other.anal_uv_domain)
            && self.orientation == other.orientation
            && self.swap_uv == other.swap_uv
            && self.curve_point.approx_eq(other.curve_point)
            && self.curve_vec.approx_eq(other.curve_vec))
    }

    // ---- parameter conversions --------------------------------------------------------

    /// The NURB's natural UV domain (`GetNaturalUVDomain`); `SM_ERR` without NURB, where
    /// upstream's `const` method would make it.
    pub fn nurb_uv_domain(&self, op: &'static str) -> Result<Extent2d> {
        if self.base.gw_nurb().is_none() {
            return Err(Failure::new(op, SurfaceFailure::NoNurb)
                .with_status(crate::error::SM_ERR)
                .into_error());
        }
        Ok(self.base.natural_uv_domain())
    }

    // ---- evaluation -----------------------------------------------------------------

    /// The STEP parameters the evaluators use: `uv`, clamped to the analytic UV domain
    /// when out-of-bounds evaluation is off, else `uv` itself (WR-61; the pinned C++
    /// clamps a copy and evaluates `crUV`). The guard is `ContainsPoint2d` with its
    /// default `tol = 0`, so a NaN coordinate (never outside by that comparison) stays
    /// unclamped. Both upstream bodies clamp in `m_vAnalUVDomain` and neither reads
    /// `SwapUV`.
    pub fn step_eval_uv(&self, uv: Point2) -> Point2 {
        if !self.is_out_of_bounds_enabled() && !self.anal_uv_domain.contains_point(uv, 0.0) {
            self.anal_uv_domain.clamp_point(uv)
        } else {
            uv
        }
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]). The generator curve is
/// written through its own digest, so an extrusion of a curve with none has none.
impl crate::geom::content::Content for SurfOfExtrusion {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            base,
            gen_curve,
            origin,
            extrusion_vec,
            anal_uv_domain,
            orientation,
            swap_uv,
            curve_point,
            curve_vec,
        } = self;
        d.tag(0x5E8);
        base.content(d)?;
        gen_curve.content(d)?;
        origin.content(d)?;
        extrusion_vec.content(d)?;
        anal_uv_domain.content(d)?;
        d.u64(*orientation as u64);
        d.bool(*swap_uv);
        curve_point.content(d)?;
        curve_vec.content(d)
    }
}
