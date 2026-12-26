// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmBSplineSurface`, part 2: analytic copies, iso-parametric curves, spheres and
//! surfaces of revolution, trimmed planes from ruled surfaces, degeneracy and bilinear
//! tests, control point access and editing, the canonical setter, sub-patches,
//! splitting, u/v swapping, the maximum analytic domain and STEP domain adjustment.
//!
//! Upstream: `source/SMLib/src/SmBSplineSurface.cpp`, `source/SMLib/inc/SmBSplineSurface.h`.
//!
//! | Rust                                              | Upstream                         |
//! |---------------------------------------------------|----------------------------------|
//! | [`BSplineSurface::copy_and_add_analytics`]        | `CopyAndAddAnalytics`            |
//! | [`BSplineSurface::create_iso_parametric_curve`], [`IsoCurveOptions`], [`IsoParametricCurve`] | `CreateIsoParametricCurve` |
//! | [`BSplineSurface::create_sphere_from_arcs`], [`SphereFromArcs`] | `CreateSphereFromArcs`   |
//! | [`BSplineSurface::create_surf_of_revolution`], [`BSplineSurface::create_surf_of_revolution_with_line_vector`] | `CreateSurfOfRevolution` |
//! | [`BSplineSurface::create_trimmed_plane_from_ruled`], [`TrimmedPlane`] | `CreateTrimmedPlaneFromRuled` |
//! | [`BSplineSurface::is_degenerate_point`]           | `IsDegeneratePoint`              |
//! | [`BSplineSurface::is_bilinear`]                   | `IsBilinear`                     |
//! | [`BSplineSurface::control_point`]                 | `GetControlPoint`                |
//! | [`BSplineSurface::control_points_expert`], [`ControlPointBlock`] | `GetControlPointsExpert` |
//! | [`BSplineSurface::max_analytic_domain`]           | `GetMaxAnalyticDomain`           |
//! | [`BSplineSurface::set_canonical`]                 | `SetCanonical`                   |
//! | [`BSplineSurface::set_control_point`]             | `SetControlPoint`                |
//! | [`BSplineSurface::copy_sub_patch`]                | `CopySubPatch`                   |
//! | [`BSplineSurface::split_at`]                      | `SplitAt`                        |
//! | [`BSplineSurface::swap_uv`]                       | `SwapUV`                         |
//! | [`BSplineSurface::adjust_step_uv_domain`]         | `AdjustSTEPUVDomain`             |
//! | `transpose` (private)                             | `SmTArray<T>::Transpose`         |
//!
//! WR-450: `CopyAndAddAnalytics` keeps an exact copy where its analytic surface differs from
//! the source at the same parameters (7 x 7 grid), so a face that keeps its UV domain and
//! trims on the copy keeps trims that lie on its edges.
//!
//! WR-103: `CreateSphereFromArcs` refuses an arc whose centre is farther than the 3D tolerance from
//! the first arc's, instead of reproducing upstream's aliased (dead) centre check.
//!
//! Deviations:
//! - **Out-params** become return values (structs where there are several). The
//!   `SmContext` arguments only choose where upstream allocates and are dropped.
//! - **Surface type.** Only the plain B-spline is ported, so `GetType()` is always
//!   `SmBSplineSurface_TYPE` here: `SetControlPoint`'s refusal for analytic surfaces
//!   and `CopyAndAddAnalytics`' "copy an analytic as is" branch are never taken. The
//!   generator of `CreateSurfOfRevolution` is a [`BSplineCurve`]; an `SmLine`
//!   generator (a separate type here, `crate::curve::line`) passes its line vector to
//!   [`BSplineSurface::create_surf_of_revolution_with_line_vector`], which takes
//!   upstream's arc length reparametrisation of the sweep circle for cylinders
//!   (`GetType() == SmLine_TYPE` and the line vector parallel to the axis).
//! - **Missing NURB.** Where upstream dereferences the `NULL` NURB of a surface built
//!   by `SmBSplineSurface()` (`GetControlPointsExpert`, `SetControlPoint`,
//!   `CopySubPatch`, `SplitAt`) the port returns `SM_ERR`
//!   ([`BSplineFailure::NoNurbsForm`]); `CreateIsoParametricCurve` keeps its
//!   `SM_ERR_NULL_POINTER` (`NER`).
//! - **Array bounds.** `GetControlPointsExpert` checks indices also for a single
//!   point (upstream reads outside the net there) and returns the output array
//!   (sized to the last value written, unwritten slots `0`, allocated fallibly:
//!   `InvalidInput` when strides make it too large for memory). `CreateSurfOfRevolution`
//!   returns `InvalidInput` where upstream would index past the sweep circle's
//!   weights or polygon.
//! - **Ignored statuses** stay ignored: `CreateIsoParametricCurve`'s
//!   `N_SrfExtractIsoCrv` failure is reported upstream and the empty allocated curve
//!   used; the port returns `SM_ERR` there instead (only reachable for a knot
//!   multiplicity above the degree). Its `Trim` and `CreateUVIsoLine` statuses are
//!   ignored (the UV curve is then `None`), except [`SolidError::Unported`], which is
//!   propagated, as everywhere.
//! - **Iso curve ends.** `CreateIsoParametricCurve` with a domain gives the trimmed
//!   curve's right end the point [`crv_point_by_insertion`] computes, the arithmetic of
//!   its left end and of the neighbouring iso curve's extraction, so the sides of a
//!   face made from a surface meet exactly where their net coordinates agree (#17896;
//!   `nurbs::srf_tool::p1::extract_iso_crv` keeps the coordinate a row or column of the
//!   net shares, which the neighbouring side's end is computed from).
//! - **`CreateSphereFromArcs`** returns the indices of the input arcs in CCW order
//!   (upstream returns the same curve pointers). The recomputing `IsArc` calls whose
//!   result upstream ignores keep the previous frame and angles when they fail. Its
//!   `rOrigin` is a reference into the frame those calls overwrite, so the centre check
//!   never fires and the sphere centre is the last examined arc's (WR-103): the port
//!   reads the current frame's origin at each use, and refuses an arc whose centre is farther than `tol_3d` from the first
//!   arc's with `SM_ERR`, after the radius test; construction still uses the current
//!   frame's origin. Not upstream (WR-502, SolidCraft oracle case 37; the default since
//!   its flag was retired): four arcs of one centre and radius that close a loop get
//!   their whole sphere, where upstream refuses anything but three ("only works for 3
//!   now").
//! - **Edit notifications.** `SetCanonical`'s `SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT`
//!   (`this`, `SM_NO_GET_OWNER(this)` = null) need the wrapping [`Surface`]'s identity,
//!   so the B-spline sends them through a caller hook
//!   (`BSplineSurface::set_canonical_notifying`, `BSplineSurface::swap_uv_notifying`,
//!   used by `Surface::swap_uv_notifying`); the plain entry points notify nobody.
//! - **`SetCanonical`** passes no domain to `CreateCanonical` (as upstream), so the
//!   [`CanonicalSurfaceData::uv_domain`] of its argument is ignored. As upstream, only
//!   the NURB is replaced: form and knot type stay those of the surface.
//! - **Back-edges.** `CopyAndAddAnalytics` returns recognised planes, cones, surfaces
//!   of revolution and extrusions as a [`Surface`]. A recognised sphere retains a
//!   `surface.surface_p2` dispatch gap;
//!   `GetMaxAnalyticDomain` nothing unported (`SmSurface::Evaluate1stDerivatives` is
//!   `surface::surface::p1`'s, `IsPlanar` and `IsClosed` are those of
//!   `surface::surface::p7`). `IsDegeneratePoint` over another domain runs the
//!   `SmSurface` base body on a copy of the B-spline wrapped as a `Surface` (without
//!   owner).
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::p2::*;
use crate::methods::*;

use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::Curve as SmCurve;
use crate::curve::curve::CurveKind;
use crate::curve::iso_curve::IsoCurve;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignore_status, ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::object::NotifyOperation;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::{Kernel, WorkCounters};
use crate::math::{EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, ControlPointForm, CurveCanonical, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::crv_point_by_insertion;
use crate::nurbs::nurbs_srf::{is_nsrf_degenerate, split_srf};
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::{extract_iso_crv, extract_patch, ISO_MULT_ABOVE_DEGREE};
use crate::surface::plane::Plane;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::Surface;

use super::p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, CanonicalSurfaceData, SurfParamType,
};

// ---- unported callees ---------------------------------------------------------------

/// The analytic recognisers after the plane: `SmCone::IsNurbSurfaceCone`,
/// `SmSphere::IsNurbSurfaceSphere`, `SmSurfOfRevolution::IsNurbSurfaceSurfOfRevolution`
/// and `SmSurfOfExtrusion::IsNurbSurfaceSurfOfExtrusion`, in upstream's order. `None`
/// when none recognises the surface.
pub fn recognise_analytic(k: &Kernel, srf: &BSplineSurface) -> Result<Option<Surface>> {
    if let Some(cone) = crate::surface::cone::Cone::is_nurb_surface_cone(k, srf, 1.0)? {
        return Ok(Some(Surface::from(cone)));
    }
    if let Some(sphere) = crate::surface::sphere::Sphere::is_nurb_surface_sphere(k, srf, 1.0)? {
        return Ok(Some(Surface::from(sphere)));
    }
    let test = Surface::from(srf.copy());
    if let Some(rev) = SurfOfRevolution::is_nurb_surface_surf_of_revolution(k, &test, 1.0)? {
        return Ok(Some(Surface::from(rev)));
    }
    if let Some(extrusion) = SurfOfExtrusion::is_nurb_surface_surf_of_extrusion(k, srf, 1.0)? {
        return Ok(Some(Surface::from(extrusion)));
    }
    Ok(None)
}

/// `pArc->IsArc(lNumberOfSamplePoints, d3DTol, ..)`: the virtual call on an
/// `SmBSplineCurve *` whose real kind may be a circle (`SmCircle::IsArc`, exact) or a
/// line (never an arc); [`SmCurve::is_arc`].
pub fn curve_is_arc(k: &Kernel, c: &SmCurve, num_samples: u64, tol: f64) -> Result<Option<ArcData>> {
    let arc = c.is_arc(k, num_samples, tol)?;
    Ok(arc.map(|(frame, radius, start_deg, end_deg)| ArcData {
        frame,
        radius,
        start_deg,
        end_deg,
    }))
}

/// (not upstream) How far from the pole `pole` (on the sphere about `centre`) the side
/// `far` of a three-arc sphere reaches, in degrees, where that is farther than the
/// generator's other end `other` lies from the pole: `None` where the generator, revolved,
/// reaches every point of `far` already.
///
/// `CreateSphereFromArcs` revolves the generator, a meridian from the pole, so the sphere
/// it makes holds the points no farther from the pole than the generator's length. The
/// side opposite the pole joins the two meridians' far ends, and on a small triangle (a
/// fillet's corner) it lies nearer the pole than those ends. On a triangle whose sides
/// pass a quarter turn it does not: on a regular tetrahedron's corner ball (each side
/// `acos(-1/3)`, 109.47 degrees) its middle lies `acos(-1/sqrt 3)`, 125.26 degrees, from the
/// opposite corner, so a sphere revolved from a 109.47 degree meridian misses it, and the
/// side's trim drops onto the sphere about 0.28 of the radius off (the edge's tolerance
/// grows to cover it).
///
/// On the side's circle (frame `x`, `y` at the centre, angles in degrees) the cosine of
/// the angle from the pole is `a cos t + b sin t`, smallest at `t = atan2(b, a) + 180`
/// where that lies on the side, else at an end.
fn far_side_reach(
    k: &Kernel,
    centre: Point3,
    pole: Point3,
    other: Point3,
    far: &SmCurve,
    tol_3d: f64,
) -> Result<Option<f64>> {
    use crate::geom::vector3d::acos;
    use crate::math::det;
    let Some(side) = curve_is_arc(k, far, 5, tol_3d)? else {
        return Ok(None);
    };
    let to_pole = pole - centre;
    let r2 = to_pole.dot(to_pole);
    if !r2.is_finite() || r2 <= 0.0 {
        return Ok(None);
    }
    let unit = |cosine: f64| cosine / r2;
    let generator = acos(unit(to_pole.dot(other - centre))).to_degrees();
    let r = side.radius;
    let (x, y) = (side.frame.x_axis(), side.frame.y_axis());
    let (a, b) = (r * to_pole.dot(x), r * to_pole.dot(y));
    let at = |t: f64| {
        let t = t.to_radians();
        unit(a * det::cos(t) + b * det::sin(t))
    };
    let mut least = at(side.start_deg).min(at(side.end_deg));
    let lowest = det::atan2(b, a).to_degrees() + 180.0;
    for turn in [-360.0, 0.0, 360.0] {
        let t = lowest + turn;
        if t > side.start_deg && t < side.end_deg {
            least = least.min(at(t));
        }
    }
    let reach = acos(least).to_degrees();
    // (a hair past the generator's own end is the trim's own noise, not a side it misses)
    let slack = (tol_3d / det::sqrt(r2)).to_degrees();
    Ok((reach > generator + slack).then_some(reach))
}

/// `SmSurface::Evaluate1stDerivatives(uv, TRUE, TRUE, ..)`: point, `S_u`, `S_v`.
fn evaluate_1st_derivatives(
    k: &Kernel,
    srf: &BSplineSurface,
    uv: Point2,
) -> Result<(Point3, Vec3, Vec3)> {
    crate::surface::surface::p1::evaluate_1st_derivatives(
        k,
        srf,
        uv,
        crate::nurbs::knots::Side::Left,
        crate::nurbs::knots::Side::Left,
    )
}

/// `SmSurface::CreateNaturalUVTrimCurves(domain, SM_SP_U, FALSE, ..)`: the 3D trimming
/// curves and their orientations.
fn create_natural_uv_trim_curves(
    k: &Kernel,
    srf: &BSplineSurface,
    domain: &Extent2d,
) -> Result<(Vec<SmCurve>, Vec<OrientType>)> {
    let t = Surface::from(srf.copy()).create_natural_uv_trim_curves(
        k,
        domain,
        SurfParamType::U,
        false,
    )?;
    Ok((t.curves_3d, t.orients))
}

/// `SmSurface::IsDegeneratePoint(d3DTol, pUVDomain)` (the base body, on a copy of the
/// B-spline as an [`SmSurface`](crate::surface::surface::Surface)).
fn surface_is_degenerate_point(
    k: &Kernel,
    srf: &BSplineSurface,
    tol_3d: f64,
    uv_domain: Option<&Extent2d>,
) -> Result<bool> {
    let s = Surface::from(srf.clone());
    crate::surface::surface::p1::base_is_degenerate_point(k, &s, tol_3d, uv_domain)
}

/// `SmSurface::IsPlanar()`.
fn surface_is_planar(k: &Kernel, srf: &BSplineSurface) -> Result<bool> {
    // upstream's default tolerance is SM_EFF_ZERO
    Ok(crate::surface::surface::p7::b_spline_is_planar(k, srf, EFF_ZERO)?.is_planar)
}

/// `SmSurface::IsClosed(domain, dir)`.
fn surface_is_closed(
    k: &Kernel,
    srf: &BSplineSurface,
    domain: &Extent2d,
    dir: SurfParamType,
) -> Result<bool> {
    Ok(crate::surface::surface::p7::base_is_closed(k, srf, domain, dir, None, false)?.0)
}

/// Methods of [`BSplineSurface`] that need more than its own crate has.
pub trait BSplineSurfaceInGeometry9Part2: Sized {
    fn copy_and_add_analytics(&self, k: &Kernel) -> Result<Surface>;
    fn copy_and_add_analytics_within(&self, k: &Kernel, tol: f64) -> Result<Surface>;
    fn recognised_analytic(&self, k: &Kernel) -> Result<Option<Surface>>;
    fn same_parameterization(&self, k: &Kernel, analytic: &Surface, within: f64) -> bool;
    fn create_sphere_from_arcs(
        k: &Kernel,
        arcs: &[SmCurve],
        tol_3d: f64,
    ) -> Result<SphereFromArcs>;
    fn sphere_from_four_arcs(k: &Kernel, arcs: &[SmCurve], tol_3d: f64) -> Result<SphereFromArcs>;
    fn create_surf_of_revolution(
        k: &Kernel,
        gen_curve: &BSplineCurve,
        origin: Point3,
        axis_dir: Vec3,
        angle_span_deg: f64,
        swap_uv: bool,
        opt_sweep_curve: Option<&SmCurve>,
    ) -> Result<Self>;
    fn create_trimmed_plane_from_ruled(
        k: &Kernel,
        curve1: &BSplineCurve,
        curve2: &BSplineCurve,
    ) -> Result<TrimmedPlane>;
    fn is_degenerate_point(
        &self,
        k: &Kernel,
        tol_3d: f64,
        uv_domain: Option<&Extent2d>,
    ) -> Result<bool>;
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d>;
}

impl BSplineSurfaceInGeometry9Part2 for BSplineSurface {
    /// A copy of the surface as an analytic surface when its shape is one (plane,
    /// cone, sphere, surface of revolution or extrusion), else as a B-spline
    /// (`CopyAndAddAnalytics`).
    ///
    /// # Errors
    ///
    /// Those of the recognisers ([`Plane::is_nurb_surface_plane`],
    /// [`crate::surface::cone::Cone::is_nurb_surface_cone`], ...);
    /// [`SolidError::Unported`] from the still-unwired recognised sphere conversion.
    fn copy_and_add_analytics(&self, k: &Kernel) -> Result<Surface> {
        self.copy_and_add_analytics_within(k, f64::INFINITY)
    }

    /// [`Self::copy_and_add_analytics`], the analytic taken only where it also gives this
    /// surface's points within `tol`, a hard bound (not upstream, #22584): a face copied
    /// with its edges keeps the edges' tolerance, and a plane that strays from the surface
    /// by more than that leaves the face's vertices off it. `f64::INFINITY` asks for
    /// nothing more than [`Self::copy_and_add_analytics`].
    ///
    /// # Errors
    ///
    /// As [`Self::copy_and_add_analytics`].
    fn copy_and_add_analytics_within(&self, k: &Kernel, tol: f64) -> Result<Surface> {
        // (a surface that is not SmBSplineSurface_TYPE is copied as is: never here)
        let Some(analytic) = self.recognised_analytic(k)? else {
            // arrive here - make sure it's a copy
            return Ok(Surface::from(self.copy()));
        };
        if self.same_parameterization(k, &analytic, tol) {
            Ok(analytic)
        } else {
            Ok(Surface::from(self.copy()))
        }
    }

    /// The analytic surface [`Self::copy_and_add_analytics`] recognises in this surface, a
    /// plane, else a cone, sphere, surface of revolution or extrusion (`None`: none), before
    /// it chooses between that analytic and an exact copy. (Before the WR-450 retirement,
    /// #18923, the copy was this analytic whenever there was one; tests rebuild that.)
    ///
    /// # Errors
    ///
    /// Those of the recognisers, as [`Self::copy_and_add_analytics`].
    fn recognised_analytic(&self, k: &Kernel) -> Result<Option<Surface>> {
        // SmPlane, then SmCone, SmSphere, SmSurfOfRevolution, SmSurfOfExtrusion
        if let Some(plane) = Plane::is_nurb_surface_plane(k, self, 1.0)? {
            Ok(Some(Surface::from(plane)))
        } else {
            recognise_analytic(k, self)
        }
    }

    /// Whether the recognised analytic `analytic` gives this surface's points at the same
    /// parameters (the fork's `sm_SameParameterization`, WR-450, #387): where it does not,
    /// [`Self::copy_and_add_analytics`] keeps an exact copy, so a face split with
    /// `MakeEdgeInFaceWithVU` keeps its UV domain and trims on the copy. A point that
    /// fails to evaluate, or a NaN distance, is a mismatch. The points must agree within
    /// the zone tolerance (at least `1e-9` of the points' box), and always within `within`:
    /// the scale floor never raises a bound the caller asked for.
    fn same_parameterization(&self, k: &Kernel, analytic: &Surface, within: f64) -> bool {
        let domain = self.natural_uv_domain();
        let steps = 6.0;
        let mut pairs = Vec::with_capacity(49);
        let mut bbox = crate::geom::extent3d::Extent3d::default();
        // (the points come from a copy: an analytic makes its NURB on first evaluation,
        // and the analytic returned is the one recognised, untouched by the check)
        let probe = analytic.clone();
        for i in 0..=6u8 {
            for j in 0..=6u8 {
                let uv = domain.evaluate(f64::from(i) / steps, f64::from(j) / steps);
                let (Ok(a), Ok(b)) = (self.evaluate_point(uv), probe.evaluate_point(k, uv)) else {
                    return false;
                };
                bbox.add_point(a);
                pairs.push((a, b));
            }
        }
        let tol = k
            .tolerances
            .zone_tol_3d
            .max(1.0e-9 * bbox.size().length())
            .min(within);
        // (`!(d <= tol)`: a NaN distance is a mismatch)
        pairs.iter().all(|&(a, b)| a.distance(b) <= tol)
    }

    /// The sphere through three arcs of a common center and radius (within `tol_3d`)
    /// (`CreateSphereFromArcs`): the largest arc is revolved about the axis through
    /// the center and the point it does not share with its larger neighbour, by 110%
    /// of the neighbour's span (at most 360 degrees).
    ///
    /// Upstream's centre check compares the current frame's origin with a reference to
    /// itself, so it never fires and the sphere is built about the last examined arc's
    /// centre (WR-103); here an arc whose centre is farther than `tol_3d` from the first arc's is refused with
    /// `SM_ERR` after the radius test.
    ///
    /// # Errors
    ///
    /// `SM_ERR` unless there are exactly three arcs of a common center and radius
    /// meeting at their ends, or four that close a loop (not upstream, WR-502);
    /// [`SolidError::Unported`] (`SmCurve::IsArc`).
    fn create_sphere_from_arcs(
        k: &Kernel,
        arcs: &[SmCurve],
        tol_3d: f64,
    ) -> Result<SphereFromArcs> {
        let total_curves = arcs.len();

        // no work - not given exactly 3 curves (not upstream, WR-502: or 4)
        if total_curves == 4 {
            return Self::sphere_from_four_arcs(k, arcs, tol_3d);
        }
        let [a0, a1, a2] = arcs else {
            return Err(SolidError::b_spline(
                OP_SPHERE,
                BSplineFailure::SphereArcCount {
                    given: total_curves,
                },
            )); // Only works for 3 now
        };
        // the arc of index `i`; every index below is one of the three
        let arc = |i: usize| match i % 3 {
            0 => a0,
            1 => a1,
            _ => a2,
        };

        // no work - first curve is not an arc
        let Some(first) = curve_is_arc(k, arc(0), 5, tol_3d)? else {
            return Err(SolidError::b_spline(OP_SPHERE, BSplineFailure::NotAnArc));
        };
        let rad = first.radius;
        let first_centre = first.frame.origin();
        let mut ref_frame = first.frame;
        let mut gen_curve_index = 0usize;

        // extract Sphere Params from Arc shapes
        let mut angle_span = first.end_deg - first.start_deg;
        // (upstream's `rOrigin` is a reference into `sRefFrame`, which every later `IsArc`
        // overwrites: the centre is read from the current frame at each use, WR-103. The
        // copy above is read by the common-centre check.)

        // for all other input arcs - check for Compatible centers and radii
        for i in 1..total_curves {
            // no work - other Curve is not an arc of the same radius as the 1st Curve
            let Some(a) = curve_is_arc(k, arc(i), 5, tol_3d)? else {
                return Err(SolidError::b_spline(OP_SPHERE, BSplineFailure::NotAnArc));
            };
            if (a.radius - rad).abs() > tol_3d {
                return Err(SolidError::b_spline(
                    OP_SPHERE,
                    BSplineFailure::ArcRadiiDiffer {
                        radius: rad,
                        other: a.radius,
                        tolerance: tol_3d,
                    },
                ));
            }
            // no work - OtherCurve center is not the same as 1st Curve cent: upstream
            // compares `sRefFrame.GetOriginRef()` with `rOrigin`, a reference to that same
            // origin, so the difference is zero and the check never fires (WR-103). Here
            // the check reads the centre copied before the loop.
            let distance = (a.frame.origin() - first_centre).length();
            if distance > tol_3d {
                return Err(SolidError::b_spline(
                    OP_SPHERE,
                    BSplineFailure::ArcCentresApart {
                        distance,
                        tolerance: tol_3d,
                    },
                ));
            }
            ref_frame = a.frame;

            // remember the largest ArcAngle seen
            let angle_span1 = a.end_deg - a.start_deg;
            if angle_span1 > angle_span {
                gen_curve_index = i; // Will choose the largest arc as generator curve
                angle_span = angle_span1;
            }
        }
        let (mut start_ang, mut end_ang) = (0.0, 0.0);

        // Get 1st Neighbor Curve to largest Span
        let mut second_largest = (gen_curve_index + 1) % total_curves;
        if let Some(a) = curve_is_arc(k, arc(second_largest), 5, tol_3d)? {
            ref_frame = a.frame;
            start_ang = a.start_deg;
            end_ang = a.end_deg;
        }
        let mut ref_z_axis = ref_frame.z_axis();
        angle_span = end_ang - start_ang;

        // get other Neighbor Curve to largest Span
        let other = ((gen_curve_index + total_curves) - 1) % total_curves;
        let mut smallest = other;
        let (mut start_ang1, mut end_ang1) = (0.0, 0.0);
        if let Some(a) = curve_is_arc(k, arc(other), 5, tol_3d)? {
            ref_frame = a.frame;
            start_ang1 = a.start_deg;
            end_ang1 = a.end_deg;
        }
        let angle_span1 = end_ang1 - start_ang1;

        // Order the Neighbor Curves based on length
        if angle_span1 > angle_span {
            angle_span = angle_span1;
            smallest = second_largest;
            second_largest = other;
            ref_z_axis = ref_frame.z_axis();
        }

        // Increase angle span by 10% to make sure it's big enough
        angle_span *= 1.1;
        if angle_span > 360.0 {
            angle_span = 360.0;
        }

        // Now find the non common point between the second largest and the gen curve
        let ends = |c: &SmCurve| -> Result<(Point3, Point3)> {
            let ivl = c.natural_interval();
            Ok((
                c.evaluate_point(k, ivl.min())?,
                c.evaluate_point(k, ivl.max())?,
            ))
        };
        let gen_curve = arc(gen_curve_index);
        let (st1, end1) = ends(gen_curve)?;
        let (st2, end2) = ends(arc(second_largest))?;
        let (st3, _end3) = ends(arc(smallest))?;

        // Set 1st Curve of output = GenCurve
        let mut ccw_arcs = vec![gen_curve_index];
        let mut orients = vec![OrientType::Opposite];
        let opposite_if = |b: bool| {
            if b {
                OrientType::Opposite
            } else {
                OrientType::Same
            }
        };
        let same_if = |b: bool| {
            if b {
                OrientType::Same
            } else {
                OrientType::Opposite
            }
        };

        // Set 2nd and 3rd Curves of output based on EndPoint coincidences
        let non_common_pnt;
        if st1.distance(st2) < tol_3d {
            non_common_pnt = end1;
            ccw_arcs.push(second_largest);
            orients.push(OrientType::Same);
            ccw_arcs.push(smallest);
            orients.push(opposite_if(end1.distance(st3) < tol_3d));
        } else if st1.distance(end2) < tol_3d {
            ref_z_axis = -ref_z_axis;
            non_common_pnt = end1;
            ccw_arcs.push(second_largest);
            orients.push(OrientType::Opposite);
            ccw_arcs.push(smallest);
            orients.push(opposite_if(end1.distance(st3) < tol_3d));
        } else if end1.distance(st2) < tol_3d {
            non_common_pnt = st1;
            ccw_arcs.push(smallest);
            orients.push(same_if(st1.distance(st3) < tol_3d));
            ccw_arcs.push(second_largest);
            orients.push(OrientType::Opposite);
        } else if end1.distance(end2) < tol_3d {
            ref_z_axis = -ref_z_axis;
            non_common_pnt = st1;
            ccw_arcs.push(smallest);
            orients.push(same_if(st1.distance(st3) < tol_3d));
            ccw_arcs.push(second_largest);
            orients.push(OrientType::Same);
        } else {
            return Err(SolidError::b_spline(
                OP_SPHERE,
                BSplineFailure::ArcsDoNotMeet,
            ));
        }

        // Define ZAxis in same general direction as sRefZAxis
        let mut z_axis = ref_frame.origin() - non_common_pnt;
        if z_axis.dot(ref_z_axis) < 0.0 {
            z_axis = -z_axis;
        }
        let z_axis = z_axis.unitize_or_z();

        // Make the Sphere as a SurfOfRevolution (of the generator's NURB data: a B-spline
        // or a circle; IsArc takes other kinds too, which have none to revolve)
        let gen_nurb = match gen_curve.kind() {
            CurveKind::BSpline(b) => b,
            CurveKind::Ellipse(e) => e.base(),
            _ => {
                return Err(SolidError::b_spline(
                    OP_SPHERE,
                    BSplineFailure::ArcKindUnsupported,
                ))
            }
        };
        // not upstream: the generator runs on where the side opposite its pole reaches
        // farther from the pole than the generator does ([`far_side_reach`])
        let from_pole = non_common_pnt.distance(st1) < tol_3d;
        let other_end = if from_pole { end1 } else { st1 };
        let reach = far_side_reach(
            k,
            ref_frame.origin(),
            non_common_pnt,
            other_end,
            arc(second_largest),
            tol_3d,
        )?;
        let longer;
        let gen_nurb = match reach {
            Some(reach) => {
                longer = run_on_generator(
                    ref_frame.origin(),
                    rad,
                    non_common_pnt,
                    other_end,
                    from_pole,
                    reach,
                )?;
                &longer
            }
            None => gen_nurb,
        };
        let sphere = Self::create_surf_of_revolution(
            k,
            gen_nurb,
            ref_frame.origin(),
            z_axis,
            angle_span,
            false,
            None,
        )?;
        Ok(SphereFromArcs {
            ccw_arcs,
            orients,
            sphere,
        })
    }

    /// [`Self::create_sphere_from_arcs`] for four arcs of one centre and radius that close a
    /// loop (not upstream, WR-502): the whole
    /// sphere, a half-meridian revolved a turn about an axis square to the way the four arcs
    /// face, its seam on the far side, so the poles and the seam stay clear of the loop.
    /// The arcs come back as one loop ([`Self::four_arc_loop`]), counter-clockwise about the
    /// direction from the centre out to them.
    fn sphere_from_four_arcs(k: &Kernel, arcs: &[SmCurve], tol_3d: f64) -> Result<SphereFromArcs> {
        let mut centre = Point3::ZERO;
        let mut radius = 0.0;
        let mut towards = Vec3::ZERO;
        let mut ends: Vec<(Point3, Point3)> = Vec::new();
        for (i, a) in arcs.iter().enumerate() {
            let arc = curve_is_arc(k, a, 5, tol_3d)?
                .ok_or_else(|| SolidError::b_spline(OP_SPHERE, BSplineFailure::NotAnArc))?;
            let c = arc.frame.origin();
            if i == 0 {
                (centre, radius) = (c, arc.radius);
            } else if c.distance(centre) > tol_3d {
                return Err(SolidError::b_spline(
                    OP_SPHERE,
                    BSplineFailure::ArcCentresApart {
                        distance: c.distance(centre),
                        tolerance: tol_3d,
                    },
                ));
            } else if (arc.radius - radius).abs() > tol_3d {
                return Err(SolidError::b_spline(
                    OP_SPHERE,
                    BSplineFailure::ArcRadiiDiffer {
                        radius,
                        other: arc.radius,
                        tolerance: tol_3d,
                    },
                ));
            }
            let ivl = a.natural_interval();
            let (s, e) = (
                a.evaluate_point(k, ivl.min())?,
                a.evaluate_point(k, ivl.max())?,
            );
            towards = towards + (s - centre) + (e - centre);
            ends.push((s, e));
        }
        // The arcs meet end to end (in some order and direction) and close.
        let mut open = false;
        for (i, (s, e)) in ends.iter().enumerate() {
            for p in [s, e] {
                let others = ends
                    .iter()
                    .enumerate()
                    .filter(|(j, (s2, e2))| {
                        *j != i && (p.distance(*s2) < tol_3d || p.distance(*e2) < tol_3d)
                    })
                    .count();
                if others != 1 {
                    open = true;
                }
            }
        }
        if open {
            return Err(SolidError::b_spline(
                OP_SPHERE,
                BSplineFailure::ArcsDoNotMeet,
            ));
        }
        if radius.partial_cmp(&tol_3d) != Some(core::cmp::Ordering::Greater)
            || towards.length().partial_cmp(&tol_3d) != Some(core::cmp::Ordering::Greater)
        {
            return Err(SolidError::b_spline(
                OP_SPHERE,
                BSplineFailure::ArcLoopDegenerate {
                    radius,
                    facing: towards.length(),
                    tolerance: tol_3d,
                },
            ));
        }
        let m = towards.unitize()?;
        // Any direction square to `m` is the axis; the seam runs the way away from the loop.
        let helper = if m.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        let axis = m.cross(helper).unitize()?;
        let frame = Axis2Placement::new(centre, -m, axis);
        let meridian = BSplineCurve::create_circle_segment(
            3,
            &frame,
            radius,
            -90.0,
            90.0,
            NurbCircleParam::Quadratic,
        )?;
        let sphere =
            Self::create_surf_of_revolution(k, &meridian, centre, axis, 360.0, false, None)?;
        let (ccw_arcs, orients) = Self::four_arc_loop(&ends, centre, m, tol_3d)?;
        Ok(SphereFromArcs {
            ccw_arcs,
            orients,
            sphere,
        })
    }

    /// The surface of revolution of `gen_curve` about the axis through `origin` along
    /// `axis_dir` by `angle_span_deg` (0 to 360) degrees (`CreateSurfOfRevolution`):
    /// each control point sweeps a quadratic circle segment (all equal for points on
    /// the axis). The circular direction is v, or u with `swap_uv`; an optional sweep
    /// circle (`pOptSweepCurve`) sets its parametrisation. The form is
    /// `SM_SF_SURF_OF_REVOLUTION`.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for a zero axis or a sweep circle without Y axis (a
    /// control point whose offset from the axis is parallel to it or overflows);
    /// `InvalidInput` for an angle outside `[-360, 360]`; `SM_ERR` when every control
    /// point is on the axis or a circle or the surface cannot be built; `InvalidInput`
    /// for a sweep curve that is not a circle.
    fn create_surf_of_revolution(
        k: &Kernel,
        gen_curve: &BSplineCurve,
        origin: Point3,
        axis_dir: Vec3,
        angle_span_deg: f64,
        swap_uv: bool,
        opt_sweep_curve: Option<&SmCurve>,
    ) -> Result<Self> {
        Self::create_surf_of_revolution_with_line_vector(
            k,
            gen_curve,
            None,
            origin,
            axis_dir,
            angle_span_deg,
            swap_uv,
            opt_sweep_curve,
        )
    }

    /// The trimmed plane of the planar ruled surface between `curve1` and `curve2`
    /// (`CreateTrimmedPlaneFromRuled`): when both are lines spanning a rectangle, the
    /// untrimmed bilinear surface; else a plane through the ruled surface with its
    /// boundary as trimming curves.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when a curve has no NURB or the surfaces cannot be built or the curves
    /// do not lie on one plane; those of `SmSurface::CreateNaturalUVTrimCurves` (the
    /// kernel builds its iso curves) for the non-rectangular case.
    fn create_trimmed_plane_from_ruled(
        k: &Kernel,
        curve1: &BSplineCurve,
        curve2: &BSplineCurve,
    ) -> Result<TrimmedPlane> {
        let ends = curve1.ends()?;
        let (start, end) = (ends.start, ends.end);
        let tol = EFF_ZERO * 100.0 * (1.0 + start.max_dimension() + end.max_dimension());

        if let (Some(_), Some((line_point2, line_vec2))) =
            (curve1.is_line(5, tol)?, curve2.is_line(5, tol)?)
        {
            let param1 = line_closest_point(line_point2, line_vec2, start);
            let param2 = line_closest_point(line_point2, line_vec2, end);
            if (param1 + param2 - 1.0).abs() < tol
                && ((param1 - 1.0).abs() < tol || (param2 - 1.0).abs() < tol)
            {
                // Square ruled surface - this is easy just create the nurb.
                let plane = Self::create_bilinear_surface(
                    start,
                    end,
                    line_point2 + param1 * line_vec2,
                    line_point2 + param2 * line_vec2,
                )?;
                return Ok(TrimmedPlane {
                    plane,
                    trimming_curves: Vec::new(),
                    trim_orientations: Vec::new(),
                });
            }
        }

        let ruled_surface = Self::create_ruled_surface(curve1, curve2, SurfParamType::V)?;

        let domain = ruled_surface.natural_uv_domain();
        let (pnt, du, dv) = evaluate_1st_derivatives(k, &ruled_surface, domain.evaluate(0.5, 0.5))?;
        let du = du.unitize()?;
        let dv = du.cross(dv).cross(du);
        let dv = dv.unitize()?;

        let bbox = ruled_surface
            .calculate_bounding_box(
                k,
                &domain,
                &BoundingBoxRequest {
                    normal: true,
                    expand_by_zone_tol: true,
                    ..BoundingBoxRequest::default()
                },
            )?
            .normal
            .ok_or_else(|| {
                SolidError::b_spline(
                    OP_PLANE,
                    BSplineFailure::Defect {
                        why: "the ruled surface's bounding box, asked for its normal box, gave \
                              none; the box computation fills that box whenever it is asked for",
                    },
                )
            })?;
        let size = bbox.size();
        let leng = size.length();
        let tmp_domain = Extent2d::from_bounds(-leng, -leng, leng, leng);
        let plane = new_plane(pnt, dv, du, &tmp_domain);

        // Make sure both curves are on the plane before continuing.
        if !curve1.is_on_plane(pnt, plane.normal, tol, None)?.on_plane {
            return Err(SolidError::b_spline(
                OP_PLANE,
                BSplineFailure::CurvesNotCoplanar { tolerance: tol },
            ));
        }
        if !curve2.is_on_plane(pnt, plane.normal, tol, None)?.on_plane {
            return Err(SolidError::b_spline(
                OP_PLANE,
                BSplineFailure::CurvesNotCoplanar { tolerance: tol },
            ));
        }

        let (trimming_curves, trim_orientations) =
            create_natural_uv_trim_curves(k, &ruled_surface, &domain)?;
        let [c0, c1, c2, c3] = plane.corners;
        let plane = Self::create_bilinear_surface(c0, c1, c2, c3)?;
        Ok(TrimmedPlane {
            plane,
            trimming_curves,
            trim_orientations,
        })
    }

    /// Whether the surface is point sized within `tol_3d` (`IsDegeneratePoint`):
    /// over the natural domain through the control net's box
    /// (`sm_IsNSrfDegenerate`), else through `SmSurface::IsDegeneratePoint`.
    ///
    /// # Errors
    ///
    /// Those of `SmSurface::IsDegeneratePoint` for a domain other than the natural
    /// one; `SM_ERR` without NURB.
    fn is_degenerate_point(
        &self,
        k: &Kernel,
        tol_3d: f64,
        uv_domain: Option<&Extent2d>,
    ) -> Result<bool> {
        // low work - for nonNaturalUVInterval intervals pass the call
        //  along to the general SmSurface::IsDegenerate
        if uv_domain.is_some_and(|d| !d.are_equal(&self.natural_uv_domain(), EFF_ZERO))
            || self.is_kind_of(CRV_ON_SURF_TYPE)?
        {
            return surface_is_degenerate_point(k, self, tol_3d, uv_domain);
        }

        // ensure existence of m_pNurb
        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP_DEGEN, BSplineFailure::NoNurbsForm))?;

        // pass the call along
        is_nsrf_degenerate(sur, tol_3d)
    }

    /// The largest reasonable domain for extensions (`GetMaxAnalyticDomain`): the
    /// natural domain expanded relatively by 100 when planar, else per direction by
    /// 100 (degree 1), 1 (degree 2) or 0.5 unless closed in that direction.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: `SmSurface::IsPlanar` and `IsClosed` are not ported.
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d> {
        let mut dom = self.natural_uv_domain();

        if surface_is_planar(k, self)? {
            dom.expand_relative(100.0);
            return Ok(dom);
        }

        // Expand u and v separately.  Depends on degree.
        let mut u_dom = dom.u_interval();

        // Do not extend closed surfaces.
        if !surface_is_closed(k, self, &dom, SurfParamType::U)? {
            expand_by_degree(&mut u_dom, self.degree(SurfParamType::U));
        }

        let mut v_dom = dom.v_interval();
        if !surface_is_closed(k, self, &dom, SurfParamType::V)? {
            expand_by_degree(&mut v_dom, self.degree(SurfParamType::V));
        }

        dom = Extent2d::from_bounds(u_dom.min(), v_dom.min(), u_dom.max(), v_dom.max());
        Ok(dom)
    }
}
