// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmPlane`, part 1: the plane object ([`Plane`]: the analytic definition
//! `O + u * su * X + v * sv * Y` over a STEP domain next to its bilinear NURB), its
//! constructors, copies, evaluation, projection, point and line solvers, iso-curves,
//! curve drops, coincidence test, re-parameterisation, u/v swap and the analytic data
//! rebuilt from the NURB.
//!
//! Upstream: `source/SMLib/src/SmPlane.cpp`, `source/SMLib/inc/SmPlane.h`.
//!
//! | Rust                                          | Upstream                                          |
//! |-----------------------------------------------|---------------------------------------------------|
//! | [`Plane`]                                     | `SmPlane`                                         |
//! | [`Plane::new`]                                | `SmPlane(Origin, XAxis, YAxis, UVScale, UVDomain, cpContext)` |
//! | [`Plane::from_normal`]                        | `SmPlane(Origin, PlaneNormal, cpContext)`         |
//! | [`Plane::create_canonical`]                   | `CreateCanonical`                                 |
//! | `Clone`, [`Plane::copy`]                      | copy constructor, `Copy` (both overloads)         |
//! | `Drop` (implicit)                             | `~SmPlane`                                        |
//! | [`Plane::approx_eq`]                          | `operator==`                                      |
//! | [`Plane::adjust_step_uv_domain`]              | `AdjustSTEPUVDomain`                              |
//! | [`Plane::coincidence_check`], [`Coincidence`] | `CoincidenceCheck`                                |
//! | [`Plane::create_iso_parametric_curve`], [`PlaneIsoCurve`] | `CreateIsoParametricCurve`            |
//! | [`Plane::drop_curve`], [`PlaneDropCurve`], `drop_curve_owned_by` (crate) | `DropCurve`                |
//! | [`Plane::drop_point_fast`]                    | `DropPointFast`                                   |
//! | [`Plane::evaluate_point`], [`Plane::evaluate_point_fast`] | `EvaluatePoint`, `EvaluatePointFast`  |
//! | [`Plane::evaluate`], [`Plane::evaluate_simple`] | `Evaluate`, `EvaluateSimple` (inline)           |
//! | [`Plane::evaluate_normal`]                    | `EvaluateNormal`                                  |
//! | [`Plane::global_line_intersect`], [`Plane::global_line_intersect_in`] | `GlobalLineIntersect`                             |
//! | [`Plane::trim_plane_line_to_plane_domain`]    | `TrimPlaneLineToPlaneDomain`                      |
//! | [`is_grazing_intersection`]                   | `sm_IsGrazingIntersection` (static)               |
//! | [`Plane::is_bounded`]                         | `IsBounded`                                       |
//! | [`Plane::is_singularity`], [`Plane::is_singularity_with_poles`] | `IsSingularity` (both overloads) |
//! | [`Plane::is_planar`], [`Plane::is_on_seam`], [`Plane::is_closed`] | `IsPlanar`, `IsOnSeam`, `IsClosed` (inline) |
//! | [`Plane::make_nurb`]                          | `MakeNurb`                                        |
//! | [`Plane::project_point_to_uv_domain`]         | `ProjectPointToUVDomain`                          |
//! | [`Plane::reparameterize`]                     | `Reparameterize`                                  |
//! | [`Plane::toggle_swap_uv_bit`]                 | `ToggleSwapUVBit`                                 |
//! | [`Plane::rebuild_step_from_nurb_parameters`]  | `RebuildSTEPFromNURBParameters`                   |
//! | [`Plane::step_uv_domain`], [`Plane::position`], [`Plane::uv_scale`] | `GetSTEPUVDomain`, `GetPosition`, `GetUVScale` |
//! | [`Plane::is_kind_of`], [`Plane::TYPE`], [`Plane::type_string`], [`Plane::class_string`] | `IsKindOf`, `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`Plane::base`], [`Plane::base_with_nurb`], [`Plane::natural_uv_domain`] | the `SmBSplineSurface` part, `GetOrCreateGwNurbPointer`, `GetNaturalUVDomain` (inherited) |
//! | [`Plane::max_analytic_domain`], [`Plane::is_parallel_to_vector`], [`Plane::reverse`], [`Plane::swap_uv`] | `SmBSplineSurface::GetMaxAnalyticDomain`, `IsParallelToVector`, `Reverse`, `SwapUV` (inherited, re-dispatched) |
//!
//! Deviations:
//! - **`SwapUV` keeps the plane's definition (WR-701).** The swap keeps the axes, domain
//!   and scales [`Plane::toggle_swap_uv_bit`] swapped (`SmPlane::SwapUVDefinition`, the
//!   fork's tangency-labs/smlib@0c00de7); upstream rebuilds them from the net.
//! - **Derived class.** `SmPlane` derives from `SmBSplineSurface`; a [`Plane`] holds
//!   its B-spline part ([`Plane::base`]) next to the analytic data, and is the
//!   [`SurfaceKind::Plane`] kind of [`Surface`]. Inherited methods whose upstream
//!   bodies call `SmPlane` overrides through the virtual table (`MakeNurb`,
//!   `ToggleSwapUVBit`, `RebuildSTEPFromNURBParameters`, `IsPlanar`, `IsSingularity`,
//!   `IsClosed`) are re-dispatched here. A missing NURB is made with [`Plane::make_nurb`] where
//!   upstream calls `GetOrCreateGwNurbPointer`: `&mut self` methods make it in
//!   place; read-only methods (upstream `const` methods that make it through a
//!   `const_cast`, such as `GetNaturalUVDomain`) make it from the analytic data and
//!   keep it on the plane ([`Plane::base_with_nurb`]: the B-spline part's NURB slot is
//!   filled once from `&self`), so later code sees it as upstream does: the
//!   `IntersectWithPlane` "has a NURB" test (`surface::plane::p2`), `ToggleSwapUVBit`
//!   (which leaves the NURB alone), `operator==` (which compares NURBs) and the copy
//!   constructor, which makes the source's missing NURB and keeps it there
//!   ([`Plane::copy`]). Internal stand-in copies (`Surface::from(self.clone())`, for
//!   upstream's inherited methods on `this`) therefore also fill the plane's NURB, as
//!   the inherited bodies upstream make it on `this`.
//! - **Arguments.** Out-params become return values; `SmContext` arguments and the
//!   arguments upstream marks `NotUsed` (`DropPointFast`'s pointing vector and
//!   solution request, `Evaluate`'s sides and zero-tangent flags,
//!   `CreateIsoParametricCurve`'s tolerance, `DropCurve`'s fail record, the
//!   singularity tolerances and pole data) are dropped. Solutions of
//!   [`Plane::drop_point_fast`] name `this` through an optional caller handle.
//!   `CoincidenceCheck`'s containing surface is always `this` and is not returned.
//! - **`Evaluate`** writes beyond its array upstream when `bOnlyUpperHalf` is given
//!   with more `u` than `v` derivatives; the port returns `InvalidInput` there, and
//!   for derivative orders above `MAX_DERIVATIVE` (upstream writes into a caller-sized
//!   array; the port allocates it, as `BSplineSurface::evaluate` bounds it).
//!   Entries upstream leaves untouched are zero: the unwritten lower half is 0 here and
//!   `SM_UNDEF` upstream (a fresh caller's `SmVector3d` array); unreachable today (no
//!   caller reads it).
//! - **`Reparameterize`** computes a new origin only in debug code: the release
//!   build keeps the old origin while changing the scales and the domain, so the
//!   analytic plane slides away from its NURB (WR-41). The port sets the origin to
//!   upstream's `sOriginMax`, the point that keeps the domain's upper corner where it
//!   was, so the analytic plane and its NURB stay the same surface. An identity
//!   reparameterisation (the new domain equal to the old) keeps the origin as it is
//!   rather than recomputing it with rounding. Its `Notify` calls only drop caches and
//!   inform owners and are omitted, as for B-splines.
//! - **`IsParallelToVector`** (inherited from `SmBSplineSurface`) returns the failed
//!   `Unitize` status (`SM_ERR_INVALID_INPUT`, nonzero) as `SmBoolean` for a zero
//!   vector, so upstream callers see `TRUE`; [`Plane::is_parallel_to_vector`] returns
//!   `false`: no plane is parallel to a vector with no direction (WR-39, #2145).
//! - **Co-ported callees.** `SmTol::MapTo2d(SmTol3d, SmVector2d, SmSurface)` (unit
//!   `geom.tol`, waiting on `SmSurface::Evaluate1stDerivatives`) is ported here for a
//!   plane (the only surface it is called with). `Evaluate1stDerivatives` /
//!   `Evaluate2ndDerivatives` of other surfaces go through `surface::surface::p7`.
//! - **Unported callees.** `IsPlanar` of a curve-bounded surface (its base
//!   `CalculateBoundingBox`, `surface.surface_p1`), `DropPoint` (`surface.surface_p5`),
//!   the iso curves of `CreateNaturalUVTrimCurves` for kinds without a ported override
//!   (`surface.surface_p5`) return [`SolidError::Unported`]. The general
//!   `SmSurface::DropCurve` ([`Surface::drop_curve_base`]) runs on a copy of the plane
//!   with the caller's owner. The general `SmSurface::GlobalLineIntersect` is
//!   [`Surface::base_global_line_intersect`]. Statuses upstream ignores are propagated
//!   where upstream would go on with uninitialised values.
pub(crate) use ::solidcore_geometry4::surface::plane::p1::*;

use std::borrow::Cow;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, scaled_zero, tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    INFINITE_PARAMETER,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::nurbs::knots::Side;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::surface::surface::p1::{self as surface_p1, SecondDerivatives};
use crate::surface::surface::p2::PLANE_TYPE;

/// A plane (`SmPlane`): `P(u, v) = O + u * su * X + v * sv * Y` with the origin `O`
/// and unit axes `X`, `Y` of [`Plane::position`] and the scales `(su, sv)` of
/// [`Plane::uv_scale`], evaluated over the STEP domain [`Plane::step_uv_domain`],
/// next to the bilinear B-spline of that domain ([`Plane::base`]).
#[derive(Debug)]
pub struct Plane {
    /// The `SmBSplineSurface` part (the NURB representation).
    pub base: BSplineSurface,
    /// `m_vPosition`: origin, unit X axis and unit Y axis.
    pub position: Axis2Placement,
    /// `m_vAnalUVDomain`: the analytic (STEP) domain.
    pub anal_uv_domain: Extent2d,
    /// `m_vUVScale`: the u and v scales.
    pub uv_scale: Vec2,
}

/// The copy constructor ([`Plane::copy`]).
impl Clone for Plane {
    fn clone(&self) -> Self {
        self.copy()
    }
}

impl Plane {
    /// `SmPlane_TYPE`.
    pub const TYPE: i64 = PLANE_TYPE;

    // ---- construction -----------------------------------------------------------------

    /// The bounded plane `origin + u * uv_scale.x * X + v * uv_scale.y * Y` over
    /// `uv_domain` (`SmPlane(Origin, XAxis, YAxis, UVScale, UVDomain, cpContext)`):
    /// the axes are set with `SmAxis2Placement::SetCanonical` (made unit and
    /// perpendicular; its status is ignored). No NURB is made.
    #[must_use]
    pub fn new(
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        uv_scale: Vec2,
        uv_domain: &Extent2d,
    ) -> Self {
        let mut position = Axis2Placement::IDENTITY;
        // SE: the status is only logged
        let _ = position.set_canonical(origin, x_axis, y_axis);
        Self {
            base: BSplineSurface::new(),
            position,
            anal_uv_domain: *uv_domain,
            uv_scale,
        }
    }

    /// The plane of a placement, scales and domain as stored, on the NURB `form` (not
    /// made from them): a plane read back from data it was written to, its form checked
    /// against it by the caller ([`crate::surface::implicit::AnalyticSupport::build`]).
    #[must_use]
    pub fn from_stored(
        position: Axis2Placement,
        uv_scale: Vec2,
        uv_domain: Extent2d,
        form: BSplineSurface,
    ) -> Self {
        Self {
            base: form,
            position,
            anal_uv_domain: uv_domain,
            uv_scale,
        }
    }

    /// The infinite plane through `origin` with normal `normal` (`SmPlane(Origin,
    /// PlaneNormal, cpContext)`): unit scales, the domain
    /// `[-SM_INFINITE_PARAMETER, SM_INFINITE_PARAMETER]^2` and the axes of
    /// `MakeUnitOrthoVectors` (undefined for a zero normal, as upstream). No NURB is
    /// made.
    #[must_use]
    pub fn from_normal(origin: Point3, normal: Vec3) -> Self {
        let (s_y, s_z) = match normal.make_unit_ortho_vectors(None) {
            Ok([_, y, z]) => (y, z),
            // SE: the outputs keep their default (undefined) values
            Err(_) => (Vec3::UNDEF, Vec3::UNDEF),
        };
        let mut position = Axis2Placement::IDENTITY;
        let _ = position.set_canonical(origin, s_y, s_z);

        // Make the plane m_vAnalUVDomain essentially infinite
        let anal_uv_domain = Extent2d::from_bounds(
            -INFINITE_PARAMETER,
            -INFINITE_PARAMETER,
            INFINITE_PARAMETER,
            INFINITE_PARAMETER,
        );
        Self {
            base: BSplineSurface::new(),
            position,
            anal_uv_domain,
            uv_scale: Vec2::new(1.0, 1.0),
        }
    }

    /// The infinite plane of `origin` (its origin and axes, unit scales, domain
    /// `[-SM_INFINITE_PARAMETER, SM_INFINITE_PARAMETER]^2`) with its NURB
    /// (`CreateCanonical`).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::make_nurb`].
    pub fn create_canonical(origin: &Axis2Placement) -> Result<Self> {
        let uv_scale = Vec2::new(1.0, 1.0);
        let uv_domain = Extent2d::from_bounds(
            -INFINITE_PARAMETER,
            -INFINITE_PARAMETER,
            INFINITE_PARAMETER,
            INFINITE_PARAMETER,
        );
        let mut plane = Self::new(
            origin.origin(),
            origin.x_axis(),
            origin.y_axis(),
            uv_scale,
            &uv_domain,
        );
        plane.make_nurb()?;
        Ok(plane)
    }

    /// An exact copy (`Copy`, the copy constructor): the B-spline part is copied
    /// with the NURB of [`Plane::base_with_nurb`] (the `SmBSplineSurface` copy
    /// constructor makes the source's missing NURB first, through a `const_cast`, and
    /// the source keeps it; a failed make copies none).
    #[must_use]
    pub fn copy(&self) -> Self {
        let _ = self.base_with_nurb();
        self.member_copy()
    }

    /// An evaluation copy that stands for this plane object (upstream's pointer to it):
    /// exact, and sharing this plane's NURB cell, so a NURB a read-only query makes
    /// through the copy is kept on this plane, as upstream keeps it on the object.
    pub fn clone_shared(&self) -> Self {
        Self {
            base: self.base.clone_exact_shared(),
            position: self.position,
            anal_uv_domain: self.anal_uv_domain,
            uv_scale: self.uv_scale,
        }
    }

    /// Detaches a NURB cell shared with evaluation copies ([`Plane::clone_shared`]).
    pub fn detach_nurb(&mut self) {
        self.base.detach_nurb();
    }

    /// The `SmBSplineSurface` part, mutable (CO-PORTED by unit `blend.fillet_removal`,
    /// whose `ExpandBoundarySpan` edits the plane's NURB).
    pub fn base_mut(&mut self) -> &mut BSplineSurface {
        &mut self.base
    }

    /// `UpdateAnalyticalDomain(crNewNurbsDomain)` (`SmPlane.h`, CO-PORTED by unit
    /// `blend.fillet_removal`): the analytic domain becomes `new_nurbs_domain` and the
    /// NURB is dropped (made again from the analytic data when next needed).
    pub fn update_analytical_domain(&mut self, new_nurbs_domain: &Extent2d) {
        self.anal_uv_domain = *new_nurbs_domain;
        self.base.nurb = crate::nurbs::b_spline_surface::p1::NurbSlot::none();
        self.base.nurb_is_borrowed = false;
    }

    /// A copy of every member as is (no NURB is made).
    fn member_copy(&self) -> Self {
        Self {
            base: self.base.copy(),
            position: self.position,
            anal_uv_domain: self.anal_uv_domain,
            uv_scale: self.uv_scale,
        }
    }

    /// Upstream `operator==`: the B-spline parts are equal
    /// ([`BSplineSurface::approx_eq`]) and the positions, domains and scales are
    /// equal within upstream's tolerances.
    #[must_use]
    pub fn approx_eq(&self, other: &Self) -> bool {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return true;
        }

        // first check the base
        if !self.base.approx_eq(&other.base) {
            return false;
        }

        // check equivalence of these objects
        self.position.approx_eq(&other.position)
            && self.anal_uv_domain.are_same(&other.anal_uv_domain)
            && self.uv_scale.approx_eq(other.uv_scale)
    }

    // ---- accessors --------------------------------------------------------------------

    /// The `SmBSplineSurface` part.
    #[must_use]
    pub const fn base(&self) -> &BSplineSurface {
        &self.base
    }

    /// Whether out-of-bounds evaluation is enabled (`GetOutOfBoundsEnabled` of the
    /// `SmBSplineSurface` part).
    #[must_use]
    pub fn is_out_of_bounds_enabled(&self) -> bool {
        self.base.is_out_of_bounds_enabled()
    }

    /// Sets out-of-bounds evaluation (through `GetOutOfBoundsEnabled`'s reference).
    pub fn set_out_of_bounds_enabled(&mut self, enabled: bool) {
        *self.base.out_of_bounds_enabled_mut() = enabled;
    }

    /// The B-spline part with a NURB (`GetOrCreateGwNurbPointer` from a `const`
    /// method): the stored one, or the one [`Plane::make_nurb`] makes when the plane has
    /// none, which the plane then keeps, as upstream keeps it on the object (made on a
    /// copy of the analytic data and stored once).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::make_nurb`] (the plane stays without NURB).
    pub fn base_with_nurb(&self) -> Result<Cow<'_, BSplineSurface>> {
        if self.base.gw_nurb().is_none() {
            let mut tmp = self.member_copy();
            tmp.make_nurb()?;
            if let Some(made) = tmp.base.nurb.take() {
                self.base.nurb.fill(made);
            }
        }
        Ok(Cow::Borrowed(&self.base))
    }

    /// The B-spline part for an inherited query: with a NURB when one can be made,
    /// else the part without NURB (upstream's `NULL` NURB).
    pub fn base_for_query(&self) -> Cow<'_, BSplineSurface> {
        self.base_with_nurb().unwrap_or(Cow::Borrowed(&self.base))
    }

    /// Makes the NURB when missing (`GetOrCreateGwNurbPointer` of a non-`const`
    /// method; a failure leaves the plane without NURB).
    pub fn ensure_nurb(&mut self) {
        if self.base.gw_nurb().is_none() {
            let _ = self.make_nurb();
        }
    }

    /// The position: origin and unit axes (`GetPosition`).
    #[must_use]
    pub const fn position(&self) -> &Axis2Placement {
        &self.position
    }

    /// The u and v scales (`GetUVScale`).
    #[must_use]
    pub const fn uv_scale(&self) -> Vec2 {
        self.uv_scale
    }

    /// The analytic (STEP) domain (`GetSTEPUVDomain`).
    #[must_use]
    pub const fn step_uv_domain(&self) -> Extent2d {
        self.anal_uv_domain
    }

    /// The out-of-bounds evaluation flag of the `SmBSplineSurface` part, mutable
    /// (`SmBSplineSurface::GetOutOfBoundsEnabled`, inherited).
    pub fn out_of_bounds_enabled_mut(&mut self) -> &mut bool {
        self.base.out_of_bounds_enabled_mut()
    }

    /// The natural (NURB) domain (`SmBSplineSurface::GetNaturalUVDomain`, inherited):
    /// the knot range of the NURB, made on a copy when missing; `(0, 0, 0, 0)` when
    /// none can be made.
    #[must_use]
    pub fn natural_uv_domain(&self) -> Extent2d {
        self.base_for_query().natural_uv_domain()
    }

    /// [`Plane::natural_uv_domain`] without keeping a made NURB: a missing one is made on
    /// a copy (for the port's own bookkeeping, where upstream makes none).
    pub fn natural_uv_domain_without_keeping(&self) -> Extent2d {
        if self.base.gw_nurb().is_some() {
            return self.base.natural_uv_domain();
        }
        let mut tmp = self.member_copy();
        match tmp.make_nurb() {
            Ok(()) => tmp.base.natural_uv_domain(),
            Err(_) => self.base.natural_uv_domain(),
        }
    }

    /// `SmPlane_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmPlane_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmPlane_TYPE"
    }

    /// `"SmPlane"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmPlane"
    }

    /// True for `SmPlane_TYPE` and the base types of `SmBSplineSurface` (`IsKindOf`).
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

    // ---- simple queries ---------------------------------------------------------------

    /// Whether the analytic domain is bounded (`IsBounded`).
    #[must_use]
    pub fn is_bounded(&self) -> bool {
        self.anal_uv_domain.is_bounded()
    }

    /// `IsPlanar`: always planar; the plane point (the origin), the normal (the Z
    /// axis) and the deviation `0`.
    #[must_use]
    pub fn is_planar(&self) -> (Point3, Vec3, f64) {
        (self.position.origin(), self.position.z_axis(), 0.0)
    }

    /// `IsOnSeam`: a plane has no seam (`false`, seam direction
    /// [`SurfParamType::Neither`], no cross-seam points).
    #[must_use]
    pub const fn is_on_seam(&self) -> (bool, SurfParamType) {
        (false, SurfParamType::Neither)
    }

    /// `IsClosed`: never closed, continuity [`ContinuityType::Discontinuous`].
    #[must_use]
    pub const fn is_closed(&self) -> (bool, ContinuityType) {
        (false, ContinuityType::Discontinuous)
    }

    /// `IsSingularity` (point test): a plane has none (`false`,
    /// [`SurfParamType::Neither`]).
    #[must_use]
    pub const fn is_singularity(&self) -> (bool, SurfParamType) {
        (false, SurfParamType::Neither)
    }

    /// `IsSingularity` (with known singular sides and pole points): a plane has none
    /// (`false`, [`SurfParamType::Neither`]).
    #[must_use]
    pub const fn is_singularity_with_poles(&self) -> (bool, SurfParamType) {
        (false, SurfParamType::Neither)
    }

    /// `SmBSplineSurface::GetMaxAnalyticDomain` (inherited): planar, so the natural
    /// domain expanded relatively by 100.
    #[must_use]
    pub fn max_analytic_domain(&self) -> Extent2d {
        let mut dom = self.natural_uv_domain();
        dom.expand_relative(100.0);
        dom
    }

    /// `SmBSplineSurface::IsParallelToVector` (inherited), its `SmPlane` branch: the
    /// normal is perpendicular to `vector` within `SM_EFF_ZERO * (1 + |O|max)`;
    /// `false` for a vector that cannot be unitised (upstream returns the failed
    /// `Unitize` status, read as `TRUE`; WR-39).
    #[must_use]
    pub fn is_parallel_to_vector(&self, vector: Vec3) -> bool {
        let Ok(test_vec) = vector.unitize() else {
            return false;
        };
        let z_axis = self.position.z_axis();
        let tol1 = EFF_ZERO * (1.0 + self.position.origin().max_dimension());
        z_axis.dot(test_vec).abs() < tol1
    }

    // ---- evaluation -------------------------------------------------------------------

    /// The point at `uv`, clamped to the analytic domain unless out-of-bounds
    /// evaluation is enabled (`EvaluatePoint`).
    #[must_use]
    pub fn evaluate_point(&self, uv: Point2) -> Point3 {
        let mut s_uv = uv;

        // clamp UVPoint to UVDomain
        if !self.base.is_out_of_bounds_enabled() && !self.anal_uv_domain.contains_point(s_uv, 0.0) {
            s_uv = self.anal_uv_domain.clamp_point(s_uv);
        }

        // evaluate
        self.position.origin()
            + s_uv.x * self.uv_scale.x * self.position.x_axis()
            + s_uv.y * self.uv_scale.y * self.position.y_axis()
    }

    /// The point at `step_uv`, not clamped (`EvaluatePointFast`).
    #[must_use]
    pub fn evaluate_point_fast(&self, step_uv: Point2) -> Point3 {
        self.position.origin()
            + step_uv.x * self.position.x_axis() * self.uv_scale.x
            + step_uv.y * self.position.y_axis() * self.uv_scale.y
    }

    /// Not upstream (#29960): the domain [`Plane::evaluate`] clamps `uv` into, the analytic
    /// domain; `None` where out-of-bounds evaluation is enabled.
    #[must_use]
    pub fn evaluation_domain(&self) -> Option<Extent2d> {
        (!self.base.is_out_of_bounds_enabled()).then_some(self.anal_uv_domain)
    }

    /// The point and partial derivatives at `uv` (`Evaluate`): `D[i][j]` is the
    /// derivative `i` times in `u` and `j` times in `v`; only the point and the first
    /// derivatives are nonzero. `uv` is clamped as in [`Plane::evaluate_point`].
    ///
    /// # Errors
    ///
    /// `InvalidInput` for `only_upper_half` with more `u` than `v` derivatives
    /// (upstream writes outside its array).
    pub fn evaluate(
        &self,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>> {
        if only_upper_half && highest_u_deriv > highest_v_deriv {
            return Err(SolidError::invalid_input(
                OP_EVAL,
                "only upper half with more u than v derivatives",
            ));
        }
        // upstream writes into a caller-sized array; bound the allocation here (as
        // BSplineSurface::evaluate does)
        if highest_u_deriv > MAX_DERIVATIVE || highest_v_deriv > MAX_DERIVATIVE {
            return Err(SolidError::invalid_input(
                OP_EVAL,
                "derivative order too high",
            ));
        }

        let [point, du, dv] = self.first_partials(uv);

        // init output - every entry zero
        let mut d = vec![vec![Vec3::ZERO; highest_v_deriv + 1]; highest_u_deriv + 1];

        // position
        if let Some(p) = d.get_mut(0).and_then(|r| r.get_mut(0)) {
            *p = point;
        }

        // 1st derivs
        if highest_v_deriv > 0 {
            if let Some(p) = d.get_mut(0).and_then(|r| r.get_mut(1)) {
                *p = dv;
            }
        }
        if highest_u_deriv > 0 {
            if let Some(p) = d.get_mut(1).and_then(|r| r.get_mut(0)) {
                *p = du;
            }
        }

        // higher order derivatives already set to zero - no more work to do.
        Ok(d)
    }

    /// Not upstream: the point, `S_u` and `S_v` that [`Plane::evaluate`] writes at `uv`,
    /// without its arrays (the model check evaluates planes millions of times).
    #[must_use]
    pub fn first_partials(&self, uv: Point2) -> [Vec3; 3] {
        // when appropriate - clamp uncontained points
        let s_uv = self
            .evaluation_domain()
            .map_or(uv, |domain| domain.clamp_point(uv));
        [
            self.position.origin()
                + s_uv.x * self.position.x_axis() * self.uv_scale.x
                + s_uv.y * self.position.y_axis() * self.uv_scale.y,
            self.position.x_axis() * self.uv_scale.x,
            self.position.y_axis() * self.uv_scale.y,
        ]
    }

    /// [`Plane::evaluate`] (`EvaluateSimple`).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::evaluate`].
    pub fn evaluate_simple(
        &self,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        only_upper_half: bool,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.evaluate(uv, highest_u_deriv, highest_v_deriv, only_upper_half)
    }

    /// The unit normal, the Z axis (`EvaluateNormal`).
    #[must_use]
    pub fn evaluate_normal(&self) -> Vec3 {
        self.position.z_axis()
    }

    /// `SmSurface::Evaluate1stDerivatives(uv, TRUE, TRUE, ..)` of the plane: the point,
    /// `S_u` and `S_v` of [`Plane::evaluate`] (upper half, non-zero tangents).
    fn evaluate_1st_derivatives(&self, uv: Point2) -> (Point3, Vec3, Vec3) {
        let [point, du, dv] = self.first_partials(uv);
        (point, du, dv)
    }

    /// `SmTol::MapTo2d(SmTol3d(tol_3d), uv, *this)`: the 3D tolerance mapped to the
    /// UV space of the plane in the direction of its larger first derivative.
    fn map_to_2d(&self, tol_3d: f64, uv: Point2) -> f64 {
        // evaluate SurfacePt = rSurface(rUVTrimCurve(dParam))
        let (_, du, dv) = self.evaluate_1st_derivatives(uv);

        // pick the max 1st deriv direction
        let uv_dir = if du.length_squared() > dv.length_squared() {
            Vec2::new(1.0, 0.0)
        } else {
            Vec2::new(0.0, 1.0)
        };

        // pass the call along for Max 1st deriv (yields Min Tol2d value)
        let (_, du, dv) = self.evaluate_1st_derivatives(uv);

        // locals
        let uv_domain = self.natural_uv_domain();
        let scaled_zero = scaled_zero();
        let du_size = du.length();
        let dv_size = dv.length();

        // Scale dTol3d to dTolUV in the U and V directions
        let scaled_u = if du_size < scaled_zero {
            uv_domain.u_interval().length() / 100.0
        } else {
            tol_3d / du_size
        };
        let scaled_v = if dv_size < scaled_zero {
            uv_domain.v_interval().length() / 100.0
        } else {
            tol_3d / dv_size
        };

        // get directional Tol2d value when [dDirU dDirV] is not the zero vector
        let size = sqrt(uv_dir.x * uv_dir.x + uv_dir.y * uv_dir.y);
        if size < scaled_zero {
            min2(scaled_u, scaled_v)
        } else {
            uv_dir.x.abs() / size * scaled_u + uv_dir.y.abs() / size * scaled_v
        }
    }

    /// The UV coordinates of `point` projected onto the infinite plane
    /// (`ProjectPointToUVDomain`).
    #[must_use]
    pub fn project_point_to_uv_domain(&self, point: Point3) -> Point2 {
        let vec = point - self.position.origin();
        let u_projection = self.position.x_axis().dot(vec);
        let v_projection = self.position.y_axis().dot(vec);
        Point2::new(
            u_projection / self.uv_scale.x,
            v_projection / self.uv_scale.y,
        )
    }

    // ---- NURB -------------------------------------------------------------------------

    /// Replaces the NURB by the bilinear B-spline through the four corners of the
    /// analytic domain, knots `[umin, umin, umax, umax] x [vmin, vmin, vmax, vmax]`
    /// (`MakeNurb`).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::create_canonical`] (the NURB is unchanged).
    pub fn make_nurb(&mut self) -> Result<()> {
        // evaluate and save the 4 3d corner positions of the m_vAnalUVDomain
        let d = self.anal_uv_domain;
        let ctrl_pts = [
            self.evaluate_point_fast(d.evaluate(0.0, 0.0)),
            self.evaluate_point_fast(d.evaluate(0.0, 1.0)),
            self.evaluate_point_fast(d.evaluate(1.0, 0.0)),
            self.evaluate_point_fast(d.evaluate(1.0, 1.0)),
        ];

        // set knot vectors to the corners of the m_vAnalUVDomain extent
        let u_knots = [d.min().x, d.max().x];
        let v_knots = [d.min().y, d.max().y];

        // set endPoint knot multiplicities
        let mults = [2usize, 2];

        // create temporary planar Bspline surface
        let tmp = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 1,
            v_degree: 1,
            control_points: &ctrl_pts,
            form: BSplineSurfaceForm::PlaneSurf,
            u_multiplicities: &mults,
            v_multiplicities: &mults,
            u_knots: &u_knots,
            v_knots: &v_knots,
            knot_type: KnotType::Unspecified,
            weights: None,
            uv_domain: None,
        })?;

        // Swap nurbs - old nurb is deleted with the temporary
        self.base.nurb = tmp.nurb;
        Ok(())
    }

    /// Sets the analytic domain to `new_step_uv_domain` and remakes the NURB, unless
    /// the two domains contain each other within `SM_EFF_ZERO` (`AdjustSTEPUVDomain`).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::make_nurb`].
    pub fn adjust_step_uv_domain(&mut self, new_step_uv_domain: &Extent2d) -> Result<()> {
        // no work - new domain is equal to current domain
        if new_step_uv_domain.is_contained_by(&self.anal_uv_domain, EFF_ZERO)
            && self
                .anal_uv_domain
                .is_contained_by(new_step_uv_domain, EFF_ZERO)
        {
            return Ok(());
        }

        // save the new UVDomain
        self.anal_uv_domain = *new_step_uv_domain;

        // replace the m_pNurb pointer with a new Planar Nurb with the new Extent
        self.make_nurb()
    }

    /// Maps the domain onto `trim_domain` (`Reparameterize`) without changing the
    /// plane's shape: the NURB is re-parameterised, the analytic domain becomes
    /// `trim_domain`, the scales `su * |old u| / |new u|`, `sv * |old v| / |new v|`,
    /// and the origin moves so that the old domain's upper corner is the new one's
    /// (upstream's `sOriginMax`, WR-41). An identity reparameterisation keeps the origin.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::reparameterize`] (`SM_ERR_NULL_POINTER` when no
    /// NURB can be made).
    pub fn reparameterize(&mut self, trim_domain: &Extent2d) -> Result<()> {
        // Get new Analytic parameters
        let scale_x = (self.uv_scale.x * self.anal_uv_domain.x_length()) / trim_domain.x_length();
        let scale_y = (self.uv_scale.y * self.anal_uv_domain.y_length()) / trim_domain.y_length();

        // The origin that keeps the upper domain corner in place (upstream computes it
        // but sets it only in debug builds, WR-41). The same domain keeps the origin
        // exactly instead of recomputing it with rounding.
        let origin_max = if *trim_domain == self.anal_uv_domain {
            None
        } else {
            let point_max = self.position.origin()
                + self.position.x_axis() * (self.uv_scale.x * self.anal_uv_domain.u_max())
                + self.position.y_axis() * (self.uv_scale.y * self.anal_uv_domain.v_max());
            Some(
                point_max
                    - self.position.x_axis() * (scale_x * trim_domain.u_max())
                    - self.position.y_axis() * (scale_y * trim_domain.v_max()),
            )
        };

        // set NURB domain parameterization - no change in shape
        self.ensure_nurb();
        self.base.reparameterize(trim_domain)?;

        if let Some(origin) = origin_max {
            self.position.set_origin(origin);
        }

        // Set Analytic domain parameterization - no change in shape
        self.anal_uv_domain = *trim_domain;
        self.uv_scale = Vec2::new(scale_x, scale_y);
        Ok(())
    }

    /// Transposes the STEP definition so that `Plane(u, v) = SwapPlane(v, u)`: swaps
    /// the axes, the domain directions and the scales (`ToggleSwapUVBit`). The NURB
    /// is not changed.
    pub fn toggle_swap_uv_bit(&mut self) {
        // m_vPosition swaps XAxis with YAxis
        let origin = self.position.origin();
        let x_axis = self.position.x_axis();
        let y_axis = self.position.y_axis();
        let _ = self.position.set_canonical(origin, y_axis, x_axis);

        // transpose the m_vAnalUVDomain
        self.anal_uv_domain.transpose();

        // Swap the scale factors
        self.uv_scale = Vec2::new(self.uv_scale.y, self.uv_scale.x);
    }

    /// Rebuilds the analytic data from the NURB (`RebuildSTEPFromNURBParameters`): the
    /// domain becomes the natural domain, the scales and axes come from three
    /// corners of the NURB, and the origin is moved so that the domain minimum
    /// evaluates to the first corner, along the old axes (a rebuild that turns no axis
    /// keeps them; see [`Plane::reverse`] for one that does).
    ///
    /// # Errors
    ///
    /// Those of the B-spline evaluation ([`BSplineSurface::evaluate_point`]).
    pub fn rebuild_step_from_nurb_parameters(&mut self) -> Result<()> {
        // Make our analytic data match the Nurbs shape.
        self.ensure_nurb();
        let nurb_domain = self.base.natural_uv_domain();

        // Get three corner 3d points, to get position and length scales.
        let pt00 = self.base.evaluate_point(nurb_domain.evaluate(0.0, 0.0))?;
        let pt01 = self.base.evaluate_point(nurb_domain.evaluate(0.0, 1.0))?;
        let pt10 = self.base.evaluate_point(nurb_domain.evaluate(1.0, 0.0))?;

        // Set our scale first: 3d length divided by domain length.
        let mut u_vec = pt10 - pt00;
        let len_3d = u_vec.length();
        self.uv_scale.x = len_3d / nurb_domain.x_length();
        u_vec /= len_3d; // Unitize, for later.

        // V-scale:
        let mut v_vec = pt01 - pt00;
        let len_3d = v_vec.length();
        self.uv_scale.y = len_3d / nurb_domain.y_length();
        v_vec /= len_3d; // Unitize, for later.

        // The origin is where (0,0) would evaluate to, along the axes the plane is rebuilt
        // on (the NURB's own, made canonical). Not upstream, which places it along the old
        // axes, so a plane whose NURB was reversed or turned no longer evaluated as it: its
        // origin moved by `(lo + hi) * scale` along a reversed axis.
        self.position.set_canonical(pt00, u_vec, v_vec)?;
        let start_vec = nurb_domain.min().x * self.uv_scale.x * self.position.x_axis()
            + nurb_domain.min().y * self.uv_scale.y * self.position.y_axis();

        // The new origin is the start point minus that vector.
        self.position
            .set_canonical(pt00 - start_vec, u_vec, v_vec)?;

        // Finally update the domain.
        self.anal_uv_domain = nurb_domain;
        Ok(())
    }

    /// `SmBSplineSurface::Reverse` (inherited): reverses the NURB in `param`'s
    /// direction, then rebuilds the analytic data from it.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::reverse`] and
    /// [`Plane::rebuild_step_from_nurb_parameters`].
    pub fn reverse(&mut self, param: SurfParamType) -> Result<()> {
        self.ensure_nurb();
        self.base.reverse(param)?;

        // give analytics a chance to update their nested STEP data, the reversed axis
        // turned about
        self.rebuild_step_from_nurb_parameters()
    }

    /// `SmBSplineSurface::SwapUV` (inherited): records the swap
    /// ([`Plane::toggle_swap_uv_bit`], which swaps the analytic data), then transposes
    /// the NURB; the swapped analytic data is kept (WR-701), not rebuilt from it.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::canonical`] and [`BSplineSurface::set_canonical`] (the
    /// swap bit is then restored).
    pub fn swap_uv(&mut self) -> Result<()> {
        self.swap_uv_notifying(&mut |_| Ok(()))
    }

    /// [`Plane::swap_uv`] with `SetCanonical`'s edit notifications sent through
    /// `notify` ([`BSplineSurface::set_canonical_notifying`]).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::swap_uv`] and of `notify`.
    pub fn swap_uv_notifying(
        &mut self,
        notify: &mut crate::nurbs::b_spline_surface::p2::EditNotify<'_>,
    ) -> Result<()> {
        // get current surface description
        self.ensure_nurb();
        let c = self.base.canonical()?;

        // let analytic surfaces remember that they have been swapped
        self.toggle_swap_uv_bit();

        // Transpose Weights and control points arrays
        let num_v_cpts = self.base.number_control_points(SurfParamType::V);
        let mut cpts = c.control_points;
        let mut weights = c.weights;
        transpose(&mut cpts, num_v_cpts);
        transpose(&mut weights, num_v_cpts);

        // Transpose Surface definition; on failure, restore the bit
        let status = self.base.set_canonical_notifying(
            &CanonicalSurfaceData {
                u_degree: c.v_degree,
                v_degree: c.u_degree,
                control_points: &cpts,
                form: c.form,
                u_multiplicities: &c.v_multiplicities,
                v_multiplicities: &c.u_multiplicities,
                u_knots: &c.v_knots,
                v_knots: &c.u_knots,
                knot_type: c.knot_type,
                weights: Some(&weights),
                uv_domain: None,
            },
            notify,
        );
        if let Err(e) = status {
            self.toggle_swap_uv_bit();
            return Err(e);
        }
        // not upstream (WR-701, the fork's tangency-labs/smlib@0c00de7,
        // `SmPlane::SwapUVDefinition`): the definition the bit has swapped (axes, domain,
        // scales) is kept, not rebuilt from the transposed net
        Ok(())
    }

    // ---- solvers ----------------------------------------------------------------------

    /// The point of the plane closest to `test_point` within `uv_domain`
    /// (`DropPointFast`): the projection clamped to the domain, as a single-value
    /// solution `(u, v)` with the distance as value, naming `this`. No solution when
    /// normalising and the projection is outside the domain (by more than the 3D
    /// tolerance mapped to UV), when intersecting farther than
    /// `distance_tolerance`, or when minimising or normalising farther than
    /// `target_distance`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for another operation.
    pub fn drop_point_fast<O: SolutionObject>(
        &self,
        uv_domain: &Extent2d,
        operation: SolverOperation,
        test_point: Point3,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        this: Option<O>,
    ) -> Result<SolutionArray<O>> {
        // check input
        if operation != SolverOperation::Minimize
            && operation != SolverOperation::Normalize
            && operation != SolverOperation::Intersect
        {
            return Err(SolidError::surface(
                OP_DROP,
                SurfaceFailure::OperationNotTaken,
            ));
        }

        // init output
        let mut solutions = SolutionArray::new();

        // Project targetPoint to plane
        let mut uv_found = self.project_point_to_uv_domain(test_point);

        // when NORMALIZING - only use project solutions within the plane domain
        if operation == SolverOperation::Normalize {
            let tol_uv = self.map_to_2d(tol3d(distance_tolerance), uv_found);
            if !uv_domain.contains_point(uv_found, tol_uv) {
                return Ok(solutions); // No answer found
            }
        }

        // clamp projectPoint to planeDomain
        uv_found = uv_domain.clamp_point(uv_found);

        // get 3dProjectPoint/TargetPoint gap
        let pnt = self.evaluate_point_fast(uv_found);
        let dist = pnt.distance(test_point);

        // when INTERSECTING skip solutions > DistanceTolerance
        if operation == SolverOperation::Intersect && dist > distance_tolerance {
            return Ok(solutions); // No answer found
        }

        // when MINIMIZING or NORMALIZING skip solutions > TargetDistance
        if let Some(target) = target_distance {
            if (operation == SolverOperation::Minimize || operation == SolverOperation::Normalize)
                && dist > target
            {
                return Ok(solutions); // No answer found
            }
        }

        let mut sol = Solution::new();
        sol.solution_type = SolutionType::SingleValue;
        sol.num_objects = 1;
        sol.objects[0] = this;
        sol.nodes[0] = None;
        sol.num_variables = 2;
        sol.start.solution_value = dist;
        sol.start.parameters[0] = uv_found.x;
        sol.start.parameters[1] = uv_found.y;
        solutions.add(&sol);
        Ok(solutions)
    }

    /// The body of [`Plane::global_line_intersect_in`]: `base` is
    /// `SmSurface::GlobalLineIntersect` over the given line interval, which the plane
    /// calls on itself (a caller holding the plane's [`Surface`] runs it there, with
    /// the surface's owner and the caller's cache and face context).
    ///
    /// # Errors
    ///
    /// Those of [`Plane::global_line_intersect`] and of `base`.
    #[allow(clippy::too_many_arguments)]
    pub fn global_line_intersect_with_base<O: SolutionObject>(
        &self,
        uv_domain: &Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<&Extent1d>,
        fire_ray: bool,
        distance_tolerance: f64,
        base: impl FnOnce(&Extent1d) -> Result<SolutionArray<O>>,
    ) -> Result<SolutionArray<O>> {
        // `SER(SM_ERR_INVALID_INPUT)`: the exact status, which callers may ignore
        if line_vector.length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::surface(
                OP_LINE,
                SurfaceFailure::LineDirectionZero,
            ));
        }

        // init output
        let mut solutions = SolutionArray::new();

        // locals
        let plane_normal = self.evaluate_normal();
        let angle_tol = 0.0001; // 1/10000 of a degree

        // check for plane/curve coincidence
        if plane_normal.is_perpendicular_to(line_vector, angle_tol) {
            // Line and plane are nearly parallel - have either coincidence or miss.
            // get interval to trim - given, infinite, or semi-infinite (for ray firing)
            let mut ivl = if let Some(i) = line_interval {
                *i
            } else {
                // Drop plane corners to line, to get param range of possible intersection.
                let mut ivl = Extent1d::new();
                let lo = uv_domain.min();
                let hi = uv_domain.max();
                for uv in [
                    lo,
                    Point2::new(lo.x, hi.y),
                    Point2::new(hi.x, lo.y),
                    Point2::new(hi.x, hi.y),
                ] {
                    let pt = self.evaluate_point_fast(uv);
                    let line_param = line_closest_point(line_point, line_vector, pt);
                    ivl.add_value(line_param);
                }
                ivl.expand_relative(1.2);
                ivl
            };
            if fire_ray {
                let _ = ivl.set_min_max(0.0, max2(ivl.max(), 0.0));
            }

            // get untrimmed interval endPoints
            let mut plane_start_pt = line_point + ivl.min() * line_vector;
            let mut plane_end_pt = line_point + ivl.max() * line_vector;

            // project untrimmed interval endPoints to plane UV params
            let uv_start = self.project_point_to_uv_domain(plane_start_pt);
            let uv_end = self.project_point_to_uv_domain(plane_end_pt);

            // build UVLine vector
            let uv_vec = uv_end - uv_start;

            // find interval for UVLine that maps to plane domain
            let Some(trim_ivl) =
                uv_domain.intersect_with_infinite_line(uv_start, uv_vec, None, None)
            else {
                return Ok(solutions);
            };

            // handle round off - max UVLine interval is 0.0 to 1.0
            let d_min = max2(trim_ivl.min(), 0.0);
            let d_max = min2(trim_ivl.max(), 1.0);

            if d_min > d_max + EFF_ZERO {
                return Ok(solutions); // no trimmed portion in area of interest
            }

            // get UVLine 2D trimmed endPoints
            let trim_start = uv_start + d_min * uv_vec;
            let trim_end = uv_start + d_max * uv_vec;

            // get associated 3D trimmed endPoints on Plane
            plane_start_pt = self.evaluate_point_fast(trim_start);
            plane_end_pt = self.evaluate_point_fast(trim_end);

            // get closest point on Line to trimmed plane start point
            let t_start = line_closest_point(line_point, line_vector, plane_start_pt);
            let test_start = line_point + t_start * line_vector;
            let start_dist = test_start.distance(plane_start_pt);

            // quit when plane points are not close to line points
            if start_dist > distance_tolerance {
                return Ok(solutions);
            }

            // get closest point on Line to trimmed plane end point
            let t_end = line_closest_point(line_point, line_vector, plane_end_pt);
            let test_end = line_point + t_end * line_vector;
            let end_dist = test_end.distance(plane_end_pt);

            // quit when plane points are not close to line points
            if end_dist > distance_tolerance {
                return Ok(solutions);
            }

            // when line parameters are the same
            if are_same(t_start, t_end) {
                // the interval is [tStart - 1, tEnd + 1], or the caller's interval
                let sub_interval = line_interval
                    .copied()
                    .unwrap_or_else(|| Extent1d::from_min_max(t_start - 1.0, t_end + 1.0));
                // try global surface/curve solver (SmSurface::GlobalLineIntersect: the
                // solutions name `surface`)
                return base(&sub_interval);
            }

            // test that 3D Points project to UVDomain
            let uv_start = self.project_point_to_uv_domain(plane_start_pt);
            let uv_end = self.project_point_to_uv_domain(plane_end_pt);

            // build a coincident solution
            let mut sol = Solution::new();
            sol.num_variables = 3;
            sol.num_objects = 0;
            sol.solution_type = SolutionType::RangeOfValues;
            sol.start.solution_value = start_dist;
            sol.start.parameters[0] = ivl.clamp_value(t_start);
            sol.start.parameters[1] = uv_start.x;
            sol.start.parameters[2] = uv_start.y;

            sol.end.solution_value = end_dist;
            sol.end.parameters[0] = ivl.clamp_value(t_end);
            sol.end.parameters[1] = uv_end.x;
            sol.end.parameters[2] = uv_end.y;

            // set the output
            solutions.add(&sol);
        } else {
            // Single intersection
            // Set the curve domain.
            let mut curve_domain = Extent1d::from_min_max(-1.0e10, 1.0e10);
            if let Some(i) = line_interval {
                curve_domain = *i;
            }
            if fire_ray {
                let _ = curve_domain.set_min_max(0.0, BIG_DOUBLE);
            }

            // u*Pu + v*Pv - t*Lt = (L0 - P0), solved by Cramer's rule.
            let pu = self.position.x_axis() * self.uv_scale.x;
            let pv = self.position.y_axis() * self.uv_scale.y;
            let lt = -line_vector;
            let diff = line_point - self.position.origin();

            let det = pu.cross(pv).dot(lt);
            if det.abs() < EFF_ZERO {
                // the angle test above passed, so a direction or a scale too small to solve
                // with makes the determinant this small
                return Err(SolidError::surface(
                    OP_LINE,
                    SurfaceFailure::LineCrossingSingular,
                ));
            }

            // Cramer's rule:
            let numer_t = pu.cross(pv).dot(diff); // triple product
            let t_param = numer_t / det;

            // Check curve param vs. domain.
            if !curve_domain.contains_value(t_param, 0.0) {
                return Ok(solutions); // but no solution.
            }

            let numer_u = diff.cross(pv).dot(lt);
            let numer_v = pu.cross(diff).dot(lt);
            let mut uv = Point2::new(numer_u / det, numer_v / det);

            // Eval curve and plane, and check whether they're within tol.
            let line_pnt = line_point + t_param * line_vector;

            uv = uv_domain.clamp_point(uv);
            let srf_pnt = self.evaluate_point_fast(uv);
            let dist = srf_pnt.distance(line_pnt);
            if dist > distance_tolerance {
                return Ok(solutions); // but no solution.
            }

            // Good to go, set up solution and get out.
            let mut sol = Solution::new();
            sol.num_variables = 3;
            sol.num_objects = 0;
            sol.solution_type = SolutionType::SingleValue;
            sol.start.solution_value = dist;
            sol.start.parameters[0] = t_param;
            sol.start.parameters[1] = uv.x;
            sol.start.parameters[2] = uv.y;
            solutions.add(&sol);
        }

        Ok(solutions)
    }

    /// The part of the segment `start_pt`-`end_pt` (projected onto the plane) over
    /// `uv_domain` enlarged by `tol_3d` (mapped to UV with the larger scale)
    /// (`TrimPlaneLineToPlaneDomain`): its trimmed end points, or `None` when the
    /// segment misses the domain. An end of the segment touching the opposite end of
    /// the domain interval within `SM_EFF_ZERO` gives that single point.
    #[must_use]
    pub fn trim_plane_line_to_plane_domain(
        &self,
        uv_domain: &Extent2d,
        start_pt: Point3,
        end_pt: Point3,
        tol_3d: f64,
    ) -> Option<(Point3, Point3)> {
        let this_ivl = Extent1d::from_min_max(0.0, 1.0);
        let uv_start = self.project_point_to_uv_domain(start_pt);
        let uv_end = self.project_point_to_uv_domain(end_pt);
        let uv_vec = uv_end - uv_start;

        // Find thisPlane and otherPlane line/domain intersection interval
        let tol_uv = tol_3d / self.uv_scale.max_dimension();
        let plane_ivl =
            uv_domain.intersect_with_infinite_line(uv_start, uv_vec, Some(tol_uv), None)?;

        // find the intersection between intersection result and input segment
        let ivl = if (this_ivl.max() - plane_ivl.min()).abs() < EFF_ZERO {
            // 1. degenerate overlap on ThisIvl max end
            Extent1d::from_value(this_ivl.max())
        } else if (this_ivl.min() - plane_ivl.max()).abs() < EFF_ZERO {
            // 2. degenerate overlap on ThisIvl min end
            Extent1d::from_value(this_ivl.min())
        } else {
            // 3. intersection of the two intervals (4. none: no intersection)
            this_ivl.intersect(&plane_ivl).ok()?
        };

        // set outputs
        let start = (1.0 - ivl.min()) * start_pt + ivl.min() * end_pt;
        let end = (1.0 - ivl.max()) * start_pt + ivl.max() * end_pt;
        Some((start, end))
    }

    /// The plane/plane overlap test of [`Plane::coincidence_check`] (two coplanar
    /// rectangles).
    pub fn plane_overlap(
        &self,
        op: &Self,
        domain0: &Extent2d,
        domain1: &Extent2d,
        tol_3d: f64,
        mut res: Coincidence,
    ) -> Coincidence {
        let mut other_uvs = Vec::with_capacity(5);
        let mut other_extent = Extent2d::new();

        for ii in 0..2 {
            for jj in 0..2 {
                // plane1 corners to plane2 distances
                let uv1 = if ii == 0 {
                    domain1.evaluate(f64::from(ii), f64::from(jj))
                } else {
                    domain1.evaluate(f64::from(ii), f64::from(1 - jj)) // To go around in order.
                };
                let pt1 = op.evaluate_point_fast(uv1);
                let uv0 = self.project_point_to_uv_domain(pt1);

                // First check max distance, for the output value.
                let pt0 = self.evaluate_point_fast(uv0);
                let dist = pt1.distance(pt0);

                if dist > res.max_distance {
                    res.max_distance = dist;
                }

                if dist > tol_3d {
                    // (Shouldn't happen.)
                    res.are_coincident = false;
                    return res;
                }

                // Now check whether it's internal (not on boundary: negative tol).
                if domain0.contains_point(uv0, -EFF_ZERO_SQRT) {
                    res.are_coincident = true;
                    return res;
                }

                other_uvs.push(uv0);
                other_extent.add_point(uv0);
            }
        }

        // Now do the bounding box check (negative tol: don't catch just-touching cases).
        if other_extent.are_disjoint(domain0, -EFF_ZERO_SQRT) {
            res.are_coincident = false;
            return res;
        }

        // Intersect the four sides of the other with our domain.
        if let Some(&first) = other_uvs.first() {
            other_uvs.push(first);
        }
        let unit_ivl = Extent1d::from_min_max(0.0, 1.0);
        for pair in other_uvs.windows(2) {
            let (Some(&a), Some(&b)) = (pair.first(), pair.get(1)) else {
                continue;
            };
            let vec = b - a;
            if let Some(int_ivl) = domain0.intersect_with_infinite_line(a, vec, None, None) {
                // Intersect it with the unit interval (the segment between the corners).
                if let Ok(int_ivl) = unit_ivl.intersect(&int_ivl) {
                    if int_ivl.length() >= tol_3d {
                        res.are_coincident = true;
                        return res;
                    }
                }
            }
        }

        // Either they're disjoint, or this plane is totally contained in the other.
        // Test our midpoint.
        let uv0 = domain0.evaluate(0.5, 0.5);
        let pt0 = self.evaluate_point(uv0);
        let uv1 = op.project_point_to_uv_domain(pt0);

        // Also check max distance, for the output value.
        let pt1 = op.evaluate_point_fast(uv1);
        let dist = pt1.distance(pt0);

        if dist > res.max_distance {
            res.max_distance = dist;
        }

        if dist > tol_3d {
            // (Shouldn't happen.)
            res.are_coincident = false;
            return res;
        }

        // Now check internal; if so, we're done.  But not on boundary: negative tol.
        if domain1.contains_point(uv1, -EFF_ZERO_SQRT) {
            res.are_coincident = true;
            return res;
        }

        // Didn't find any overlap.
        res.are_coincident = false;
        res
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]).
impl crate::geom::content::Content for Plane {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            base,
            position,
            anal_uv_domain,
            uv_scale,
        } = self;
        d.tag(0x91A);
        base.content(d)?;
        position.content(d)?;
        anal_uv_domain.content(d)?;
        uv_scale.content(d)
    }
}
