// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurfaceDropLib`, part 1: the drop point record [`DropPt`] with its tests and
//! fix-ups (moving along a boundary, span accuracy, seam jumps, boundary tangents),
//! the span stack and control polygon helpers of `DropCurve`, and
//! [`Surface::drop_iso_curve`] / [`Surface::drop_and_trim_curve`].
//!
//! Upstream: `source/SMLib/src/SmSurfaceDropLib.cpp`.
//!
//! | Rust                                         | Upstream                                         |
//! |----------------------------------------------|--------------------------------------------------|
//! | [`DropPt`]                                   | `SmDropPt` (file-local class)                    |
//! | [`DropPt::new`]                              | `SmDropPt::SmDropPt(dT, bDegenCurve)`            |
//! | `Clone` / [`DropPt::assign`]                 | `SmDropPt::operator=`                            |
//! | [`DropPt::set_uninitialized`]                | `SmDropPt::SetUninitialized`                     |
//! | [`DropPt::is_good_tangent_drop`]             | `SmDropPt::IsGoodTangentDrop`                    |
//! | [`DropPt::is_moving_along_boundary`]         | `SmDropPt::IsMovingAlongBoundary`                |
//! | [`DropPt::test_span_accuracy`], [`SpanAccuracy`] | `SmDropPt::TestSpanAccuracy`                 |
//! | [`DropPt::check_seam_jump`]                  | `SmDropPt::CheckSeamJump`                        |
//! | [`DropPt::fix_boundary_tangents`]            | `SmDropPt::FixBoundaryTangents`                  |
//! | [`push_point`]                               | `sm_PushPoint` (static)                          |
//! | [`pop_stack`]                                | `sm_PopStack` (static)                           |
//! | [`stack_look`]                               | `sm_StackLook` (static)                          |
//! | [`fix_boundary_curves`]                      | `sm_FixBoundaryCurves` (static)                  |
//! | [`remove_duplicate_drop_point_solutions`]    | `sm_RemoveDuplicateDropPointSolutions` (static)  |
//! | [`Surface::drop_and_trim_curve`], [`Surface::drop_and_trim_curve_in`], [`DropAndTrim`], [`DropFailRecord`] | `SmSurface::DropAndTrimCurve` |
//! | [`Surface::drop_iso_curve`], [`IsoDrop`]     | `SmSurface::DropIsoCurve`                        |
//!
//! Deviations:
//! - **Tri-state flags.** `SmBoolean` members that start as `UNSURE` are
//!   `Option<bool>` (`None` = `UNSURE`); `m_eDropDerivRtn` is the raw status code,
//!   [`BIG_ULONG`] when unset. Where upstream passes such a member on as a
//!   boolean (`m_bFromLeftU` to `Evaluate1stDerivatives`), `UNSURE` is true, as
//!   upstream's truth test makes it.
//! - **Outputs.** Out-params become return values: [`SpanAccuracy`], [`IsoDrop`],
//!   [`DropAndTrim`], the `rbFixBTChange` / `rbFixBCChange` flags are returned
//!   (`sm_FixBoundaryCurves` only ever sets its flag, so the caller ORs the result
//!   into its own). On an error the partial outputs upstream may have written
//!   (`rbSuccessfulIsoDrop` before a failed `CreateLineSegment`) are not returned.
//! - **Boundary tangents.** Within the tolerance band, a point whose tangent runs
//!   mostly across the boundary keeps it (`FixBoundaryTangents`,
//!   `sm_FixBoundaryCurves`); flattening it would fold the trace into a cusp.
//!   Shallow in-domain crossings also keep their tangent when flattening
//!   would introduce a cusp. Exact boundary contacts flatten as upstream. A kept
//!   tangent whose handle lies outside the domain is shortened towards its knot point
//!   onto the boundary, keeping its direction (clamping one coordinate made a corner).
//!   Not upstream: on a surface whose traced UV jets are kept (#17016) upstream's
//!   fix-up is not made; [`DropPt::keep_boundary_tangents_inside`] instead zeroes only
//!   the across component of a tangent at an end on the boundary (within the rounding of
//!   the domain's coordinates) that would put the span's inner control point outside the
//!   domain, shortens it at an end within the UV tolerance of the boundary whose control
//!   point is outside by no more than that tolerance, so that the point lies on the
//!   boundary, and puts an end outside it by rounding on it (#22816).
//! - **Seam continuation.** A projected point across the seam keeps the same
//!   seam side when the starting tangent runs along it. A crossing keeps the
//!   existing 3D approximation bound; along the seam the two sides must be the
//!   same 3D point (within `1e-6` of the step), so a wide tolerance cannot move an
//!   end that is not on the seam.
//! - **Statuses.** `CheckSeamJump`'s `SM_ERR_OUTSIDE_OF_DOMAIN` is an
//!   [`IntersectFailure::SeamJumpNotSnapped`] (status [`SM_ERR_OUTSIDE_OF_DOMAIN`]);
//!   `sm_PopStack` / `sm_StackLook` on a short stack are an
//!   [`IntersectFailure::EmptyStack`] (`SM_ERR`).
//! - **Ignored statuses.** `IsMovingAlongBoundary` ignores the statuses of its
//!   surface evaluations and `TestSpanAccuracy` those of the two `EvaluatePoint`s of
//!   its domain clamp check; upstream then goes on with whatever the failed
//!   evaluator left in its outputs (the `SM_UNDEF_DOUBLE` member defaults, or values
//!   it wrote before failing). That failure path is not ported: here a failed
//!   evaluation propagates its error, and the difftest shim rejects those inputs. No
//!   generated or review case (poles, cone apex, collapsed B-spline edge) reaches it.
//!   `AngleBetween`'s status is ignored as upstream (angle `0`).
//! - **`sm_FixBoundaryCurves`.** A polygon of `3k` points (`k >= 2`) makes upstream
//!   read one point past the array (`SM_ASSERT(lNumPts == 1 + 3 * lNumSpans)` is
//!   compiled out); that is [`SolidError::InvalidInput`] here, before any change.
//! - **`DropAndTrimCurve`.** The record's `pUVCurvesArg` (the caller's output array)
//!   has no handle; it stays `None`. The surface and curve handles the record keeps
//!   come with the record ([`DropFailRecord`]).
//! - **`DropAndTrimCurve` UV curves.** `rUVCurves` (`SmBSplineCurve*`) holds each
//!   traced UV curve as the object `DoTrace` made (an `SmLine` stays a line, keeping
//!   its overrides), so [`DropAndTrim::uv_curves`] are [`Curve`]s of the B-spline
//!   kinds; a traced curve of another kind (a null `SM_CAST_PTR(SmBSplineCurve, ...)`
//!   upstream, added to `rUVCurves` as a null pointer) is `SM_ERR_NULL_POINTER`.
//!   The surface cache `DoTrace` checks out is the caller's when it passes one
//!   ([`Surface::drop_and_trim_curve_in`]), else built fresh
//!   ([`tracer_surface_cache`]).
//! - **Exact iso-line ends (#18325).** `DropIsoCurve` extrapolates its end from the
//!   Newton start by the measured speed ratio and builds the segment as
//!   `start + (end - start)`, so an edge cut at a side of the face's domain dropped to
//!   ends a few ulps off it (`0.8999999999999999` for `v = 0.9`). A curve that is, by
//!   construction, the surface's iso curve at a side `f` of the domain (equal to
//!   `CreateIsoParametricCurve`'s, trimmed to the domain, as a face's natural edges are)
//!   is `t -> S(f, t)`, so its exact UV ends are `(f, t0)` and `(f, t1)`; the segment now
//!   ends exactly there (`exact_iso_ends`), and the drop quality (`max_approx_dev`,
//!   `max_drop_to_surf`) is measured at stations on that exact line, `(f, t)`, rather than
//!   on the extrapolated one. Other curves are unchanged.
//! - **Not ported here.** The `SM_DEBUG_CODE` blocks, `Dump`, `Draw`,
//!   `my_AssertAndDrawDropCurve` (graphics) and the `SM_ASSERT`s.
pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p1::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_curve::SurfaceDropCurve;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_tracer::tracer_surface_cache;
use crate::kernel::Kernel;
use crate::math::{
    max2, rad_to_deg, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome, UNSURE,
};
use crate::surface::surface::p4::is_point_on_normal as is_point_on_normal_p4;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::p1::SurfaceCache;

/// `SM_SUCCESS` (`SmMessages.h`).
pub(crate) use crate::error::SM_SUCCESS;

/// `SM_ERR_OUTSIDE_OF_DOMAIN` (`SmMessages.h`): `CheckSeamJump` cannot snap a seam
/// jump within tolerance.
pub(crate) use crate::error::SM_ERR_OUTSIDE_OF_DOMAIN;

/// `smsurf_IsPointOnNormal(surface, &domain, uv, point, &tangent, ...)`.
fn is_point_on_normal(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    uv: Point2,
    point: Point3,
    tangent: Vec3,
    approx_tol_3d: f64,
) -> Result<PointOnNormal> {
    let r = is_point_on_normal_p4(
        k,
        surface,
        Some(domain),
        uv,
        point,
        Some(tangent),
        approx_tol_3d,
    )?;
    Ok(PointOnNormal {
        is_good: r.good_point,
        drop_to_surf: r.drop_to_surf,
        approx_dev: r.approx_dev,
    })
}

/// Methods of [`DropPt`] that need more than its own crate has.
pub trait DropPtInGeometry8: Sized {
    fn is_moving_along_boundary(
        &self,
        k: &Kernel,
        surface: &Surface,
        uv_domain: &Extent2d,
        uv_tol_x: f64,
        uv_tol_y: f64,
        ang_limit_deg: f64,
        test_bdry: SurfParamType,
    ) -> Result<PointContainment>;
    fn test_span_accuracy(
        &self,
        k: &Kernel,
        surface: &Surface,
        uv_domain: &Extent2d,
        curve: &Curve,
        end: &Self,
        approx_tol_3d: f64,
        _uv_tol_x: f64,
        _uv_tol_y: f64,
        _do_refinement: bool,
    ) -> Result<SpanAccuracy>;
    fn check_seam_jump(
        &self,
        k: &Kernel,
        surface: &Surface,
        srf_closure: SurfParamType,
        approx_tol_3d: f64,
        end: &mut Self,
    ) -> Result<()>;
}

impl DropPtInGeometry8 for DropPt {
    /// How the curve tangent `crv_pd[1]` moves at the drop point `uv_pd[0]` when that
    /// is on a boundary of `uv_domain` (`IsMovingAlongBoundary`): into the surface
    /// ([`PointContainment::Inside`]), out of it, along the boundary (within
    /// `ang_limit_deg`, upstream default [`DEFAULT_ALONG_ANGLE_DEG`]), or
    /// [`PointContainment::Unknown`] off the boundary (or, on a u boundary, for a
    /// zero curve or boundary tangent). `test_bdry` selects the u boundaries
    /// ([`SurfParamType::U`]), the v boundaries ([`SurfParamType::V`]) or both (any
    /// other value; upstream default [`SurfParamType::Both`]).
    ///
    /// # Errors
    ///
    /// Those of the surface evaluations (ignored upstream, see the module notes).
    fn is_moving_along_boundary(
        &self,
        k: &Kernel,
        surface: &Surface,
        uv_domain: &Extent2d,
        uv_tol_x: f64,
        uv_tol_y: f64,
        ang_limit_deg: f64,
        test_bdry: SurfParamType,
    ) -> Result<PointContainment> {
        let u_range = uv_domain.u_interval();
        let v_range = uv_domain.v_interval();
        let test = if test_bdry != SurfParamType::U && test_bdry != SurfParamType::V {
            SurfParamType::Both
        } else {
            test_bdry
        };

        // Angle limit for 'along': default:[5 degrees]
        let ang_limit_rad = deg_to_rad(ang_limit_deg);
        let uv0 = self.uv_pd[0];
        let crv_tan = self.crv_pd[1];

        // when UVPt is on UMin/UMax boundary
        if (test == SurfParamType::U || test == SurfParamType::Both)
            && u_range.is_value_on_boundary(uv0.x, uv_tol_x).0
        {
            // which surface bdry, Sv 1stDeriv, and m_SrfNorm
            let low = uv0.x < u_range.mid();
            let (_, _, sv) = surface.evaluate_1st_derivatives(k, uv0, low, false)?;
            let srf_norm = surface.evaluate_normal(k, uv0, side(low), side(false))?;

            // when either Crv or SrfBdry is zero length - then not moving along boundary
            if sv.length_squared() < EFF_ZERO_SQ || crv_tan.length_squared() < EFF_ZERO_SQ {
                return Ok(PointContainment::Unknown);
            }

            // curveTangent to Surface Sv angle - [-Pi to Pi]
            let ang = srf_norm.ccw_angle_between(sv, crv_tan)?;
            let mut poc = sector(ang, ang_limit_rad, low);

            // watch out for raindrops (Sv on both sides of the seam classify the
            // CurveTangent as Inside)
            if poc == PointContainment::Inside {
                let other_uv = Point2::new(if low { u_range.max() } else { u_range.min() }, uv0.y);
                let (_, _, other_sv) =
                    surface.evaluate_1st_derivatives(k, other_uv, !low, false)?;
                let other_norm = surface.evaluate_normal(k, other_uv, side(!low), side(false))?;
                let other_ang = other_norm.ccw_angle_between(other_sv, crv_tan)?;
                if sector(other_ang, ang_limit_rad, !low) == PointContainment::Inside {
                    // upstream ignores AngleBetween's status (angle 0 on failure)
                    let other_normal_to_crv = other_norm.angle_between(crv_tan).unwrap_or(0.0);
                    poc = if (self.normal_to_crv_ang_deg - 90.0).abs()
                        < (rad_to_deg(other_normal_to_crv) - 90.0).abs()
                    {
                        PointContainment::Inside
                    } else {
                        PointContainment::Outside
                    };
                }
            }
            return Ok(poc);
        }

        // when UVPt is on VMin/VMax boundary
        if (test == SurfParamType::V || test == SurfParamType::Both)
            && v_range.is_value_on_boundary(uv0.y, uv_tol_y).0
        {
            // which surface bdry, Su 1stDeriv, and m_SrfNorm
            let low = uv0.y < v_range.mid();
            let (_, su, _) = surface.evaluate_1st_derivatives(k, uv0, false, low)?;
            let srf_norm = surface.evaluate_normal(k, uv0, side(false), side(low))?;

            // curveTangent to Surface Su angle - [-Pi to Pi]
            let ang = srf_norm.ccw_angle_between(su, crv_tan)?;
            let mut poc = sector(ang, ang_limit_rad, !low);

            if poc == PointContainment::Inside {
                // (upstream evaluates the other side with the u flag set to !low)
                let other_uv = Point2::new(uv0.x, if low { v_range.max() } else { v_range.min() });
                let (_, other_su, _) =
                    surface.evaluate_1st_derivatives(k, other_uv, !low, false)?;
                let other_norm = surface.evaluate_normal(k, other_uv, side(!low), side(false))?;
                let other_ang = other_norm.ccw_angle_between(other_su, crv_tan)?;
                if sector(other_ang, ang_limit_rad, low) == PointContainment::Inside {
                    let other_normal_to_crv = other_norm.angle_between(crv_tan).unwrap_or(0.0);
                    poc = if (self.normal_to_crv_ang_deg - 90.0).abs()
                        < (rad_to_deg(other_normal_to_crv) - 90.0).abs()
                    {
                        PointContainment::Inside
                    } else {
                        PointContainment::Outside
                    };
                }
            }
            return Ok(poc);
        }

        // arrive here when UV point is not on a surface domain boundary
        Ok(PointContainment::Unknown)
    }

    /// Tests whether the surface image of the cubic Hermite UV span from this drop
    /// point to `end` stays within `approx_tol_3d` of `curve` (`TestSpanAccuracy`):
    /// three interior samples must lie on surface normal lines through the curve
    /// points; spans shorter than a thousandth of their own parameter interval
    /// always pass. `uv_tol_x`, `uv_tol_y` and `do_refinement` are not used
    /// (upstream default `do_refinement = TRUE`).
    ///
    /// # Errors
    ///
    /// Those of the curve and surface evaluations.
    fn test_span_accuracy(
        &self,
        k: &Kernel,
        surface: &Surface,
        uv_domain: &Extent2d,
        curve: &Curve,
        end: &Self,
        approx_tol_3d: f64,
        _uv_tol_x: f64,
        _uv_tol_y: f64,
        _do_refinement: bool,
    ) -> Result<SpanAccuracy> {
        // init output
        let mut out = SpanAccuracy {
            passes: true,
            max_drop_to_surf: 0.0,
            max_approx_dev: 0.0,
            max_drop_to_surf_param: self.t,
        };

        let start = self;
        let ivl = Extent1d::from_min_max(start.t, end.t);

        // current parameter step size
        let delta_t = end.t - start.t;

        // Don't let the parameter step get too small
        if delta_t < ivl.length() / 1000.0 {
            out.passes = true;
            return Ok(out);
        }

        // Cubic Hermite approximation to UVCurve
        let hermite = HermiteCurve::from_2d(
            start.uv_pd[0],
            start.uv_pd[1] * delta_t,
            end.uv_pd[0],
            end.uv_pd[1] * delta_t,
            2,
        );

        let num_test_points: u32 = 3;
        for ii in 0..num_test_points {
            // Eval HermiteUVSpanCurve to get next sample UV point
            let normalized_t = (f64::from(ii) + 1.0) / (f64::from(num_test_points) + 1.0);
            let herm_pnt = hermite.evaluate_point(normalized_t);
            let mut uv = Point2::new(herm_pnt.x, herm_pnt.y);

            // If the UVPoint is not in the domain - check 3DDist moved when UVPoint is clamped
            if !uv_domain.contains_point(uv, EFF_ZERO) {
                let clamp_uv = uv_domain.clamp_point(uv);
                let pt_from_uv = surface.evaluate_point(k, uv)?;
                let pt_from_clamp_uv = surface.evaluate_point(k, clamp_uv)?;

                if pt_from_uv.distance(pt_from_clamp_uv) > approx_tol_3d {
                    out.passes = false;
                    return Ok(out);
                }

                // else clamp dist is small - use the clamp sUV value
                uv = clamp_uv;
            }

            // get SpanSmp[CrvPt]
            let crv = curve.evaluate(k, start.t + normalized_t * delta_t, 1, true, true)?;
            let (crv_pnt, crv_tan) = match (crv.first(), crv.get(1)) {
                (Some(p), Some(d)) => (*p, *d),
                _ => {
                    return Err(SolidError::intersect(
                        "intersect::surface_drop_lib::DropPt::test_span_accuracy",
                        IntersectFailure::Defect {
                            why: "the curve's evaluation to the first derivative returned fewer \
                                  than two vectors, though it returns the point and each \
                                  derivative asked for",
                        },
                    ))
                }
            };

            // test SpanSmp[CrvPnt/SurfaceNormal dist] against sApproxTol3d
            let (is_good, drop_to_surf, approx_dev) = match is_point_on_normal(
                k,
                surface,
                uv_domain,
                uv,
                crv_pnt,
                crv_tan,
                approx_tol_3d,
            ) {
                Ok(r) => (r.is_good, r.drop_to_surf, r.approx_dev),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // when smsurf_IsPointOnNormal fails - it's not a good point
                Err(_) => (false, 0.0, 0.0),
            };

            // When any point is bad - whole span fails check
            if !is_good {
                out.passes = false;
                break;
            }
            if drop_to_surf > out.max_drop_to_surf {
                out.max_drop_to_surf = drop_to_surf;
                out.max_drop_to_surf_param = start.t + normalized_t * delta_t;
            }
            if approx_dev > out.max_approx_dev {
                out.max_approx_dev = approx_dev;
            }
        }

        Ok(out)
    }

    /// Corrects a seam-side choice of `end.uv_pd[0]` when the step from this drop point
    /// jumps more than half the domain across a seam of a closed surface and the
    /// snapped point stays within `approx_tol_3d` in 3D (`CheckSeamJump`).
    ///
    /// # Errors
    ///
    /// [`IntersectFailure::SeamJumpNotSnapped`] ([`SM_ERR_OUTSIDE_OF_DOMAIN`]) for a seam jump that
    /// cannot be snapped within tolerance (`end` unchanged); those of the surface
    /// evaluations.
    fn check_seam_jump(
        &self,
        k: &Kernel,
        surface: &Surface,
        srf_closure: SurfParamType,
        approx_tol_3d: f64,
        end: &mut Self,
    ) -> Result<()> {
        // no work - not a closed surface
        if srf_closure == SurfParamType::Neither {
            return Ok(());
        }

        let start = self;
        let along_seam = start.on_seam == Some(true)
            && start.entering_domain == Some(false)
            && start.leaving_domain == Some(false);
        // A crossing keeps the approximation bound. Along a seam the two parameter
        // sides must be the same 3D point, not merely a point within the tolerance,
        // else a wide tolerance would move an end that is not on the seam.
        let seam_bound = |crosses: bool, step: f64| {
            if crosses {
                approx_tol_3d
            } else {
                approx_tol_3d.min(EFF_ZERO_SQRT * (1.0 + step))
            }
        };
        let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
        let outside = || SolidError::intersect(OP_SEAM, IntersectFailure::SeamJumpNotSnapped);

        // Check u-direction when srf is closed in U and span length > 1/2 DomainLength
        let u_domain = uv_domain.u_interval();
        if (srf_closure == SurfParamType::U || srf_closure == SurfParamType::Both)
            && (end.uv_pd[0].x - start.uv_pd[0].x).abs() > u_domain.length() / 2.0
        {
            let (start_3d, start_su, start_sv) = surface.evaluate_1st_derivatives(
                k,
                start.uv_pd[0],
                start.from_left_u != Some(false),
                start.from_left_v != Some(false),
            )?;
            let end_3d = surface.evaluate_point(k, end.uv_pd[0])?;
            let step_3d = end_3d - start_3d;

            // Compare the steps perpendicular to the U seam
            let across_step_3d = step_3d.cross(start_sv);
            let delta_u = end.uv_pd[0].x - start.uv_pd[0].x;
            let across_expected_step_3d = delta_u * start_su.cross(start_sv);
            let numer = across_step_3d.dot(across_expected_step_3d);
            let denom = across_step_3d.dot(across_step_3d);

            // Along the seam the perpendicular step vanishes, so the signed
            // motion test cannot distinguish the two representations. Keep the
            // starting side only when the existing 3D bound permits the move.
            let crosses_seam = numer < denom * -2.0;
            if along_seam || crosses_seam {
                let mut snapped_uv = end.uv_pd[0];
                snapped_uv.x = if end.uv_pd[0].x > u_domain.mid() {
                    u_domain.min()
                } else {
                    u_domain.max()
                };
                let snapped_point = surface.evaluate_point(k, snapped_uv)?;
                if snapped_point.distance(end_3d) <= seam_bound(crosses_seam, step_3d.length()) {
                    end.uv_pd[0] = snapped_uv;
                } else if crosses_seam {
                    return Err(outside());
                }
            }
        }

        // Check v-direction when srf is closed in V and span length > 1/2 DomainLength
        let v_domain = uv_domain.v_interval();
        if (srf_closure == SurfParamType::V || srf_closure == SurfParamType::Both)
            && (end.uv_pd[0].y - start.uv_pd[0].y).abs() > v_domain.length() / 2.0
        {
            let (start_3d, start_su, start_sv) = surface.evaluate_1st_derivatives(
                k,
                start.uv_pd[0],
                start.from_left_u != Some(false),
                start.from_left_v != Some(false),
            )?;
            let end_3d = surface.evaluate_point(k, end.uv_pd[0])?;
            let step_3d = end_3d - start_3d;

            // Compare only motion across the V seam, removing the Su direction.
            let across_step_3d = step_3d.cross(start_su);
            let delta_v = end.uv_pd[0].y - start.uv_pd[0].y;
            let across_expected_step_3d = delta_v * start_sv.cross(start_su);
            let numer = across_step_3d.dot(across_expected_step_3d);
            let denom = across_step_3d.dot(across_step_3d);

            let crosses_seam = numer < denom * -2.0;
            if along_seam || crosses_seam {
                let mut snapped_uv = end.uv_pd[0];
                snapped_uv.y = if end.uv_pd[0].y > v_domain.mid() {
                    v_domain.min()
                } else {
                    v_domain.max()
                };
                let snapped_point = surface.evaluate_point(k, snapped_uv)?;
                if snapped_point.distance(end_3d) <= seam_bound(crosses_seam, step_3d.length()) {
                    end.uv_pd[0] = snapped_uv;
                } else if crosses_seam {
                    return Err(outside());
                }
            }
        }

        Ok(())
    }
}

impl SurfaceDropCurve<'_> {
    /// Trace once and keep the UV trims with their two measured errors.
    pub fn trim_trace<C: SolutionObject>(
        &mut self,
        k: &Kernel,
        cache: Option<&mut SurfaceCache<C>>,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        context: Option<DropSolveContext<'_, C>>,
    ) -> Result<DropAndTrim> {
        let tol = (approx_tol_3d != 0.).then_some(approx_tol_3d);
        // get and checkout surface cache (NER)
        let trace = if let Some(cache) = cache {
            self.drop_trace(k, cache, tol, None, context)?
        } else {
            let mut cache = tracer_surface_cache::<TraceCacheObj>(k, &self.base)?;
            self.drop_trace(k, &mut cache, tol, None, None)?
        };
        // init outputs
        let mut out = DropAndTrim {
            max_drop_to_surf: 0.0,
            max_approx_dev: 0.0,
            uv_curves: Vec::new(),
        };
        for ((uv, &max_drop), &dev) in trace
            .uv_curves
            .into_iter()
            .zip(&trace.max_drop_dists)
            .zip(&trace.deviations)
        {
            // skip curves too far from Surface when bKeepAllDropCurves is FALSE
            if !keep_all_drop_curves && max_drop > approx_tol_3d {
                continue;
            }
            // SM_CAST_PTR(SmBSplineCurve, sUVCurves[ii]): a null cast is not usable
            // a curve kind the trim cannot take (rule 8), keeping the null cast's status
            if !is_bspline_kind(&uv) {
                return Err(Failure::new(OP_TRIM, IntersectFailure::CurveNotBSpline)
                    .with_status(SM_ERR_NULL_POINTER)
                    .into_error());
            }
            out.uv_curves.push(uv);
            out.max_drop_to_surf = max2(out.max_drop_to_surf, max_drop);
            out.max_approx_dev = max2(out.max_approx_dev, dev);
        }

        Ok(out)
    }
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8: Sized {
    fn drop_and_trim_curve<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        curve_is_on_surface: bool,
        record: Option<DropFailRecord<'_, O>>,
    ) -> Result<DropAndTrim>;
    #[allow(clippy::too_many_arguments)]
    fn drop_and_trim_curve_in<O: SolutionObject, C: SolutionObject>(
        &self,
        k: &Kernel,
        cache: Option<&mut SurfaceCache<C>>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        curve_is_on_surface: bool,
        record: Option<DropFailRecord<'_, O>>,
    ) -> Result<DropAndTrim>;
    #[allow(clippy::too_many_arguments)]
    fn drop_and_trim_curve_in_context<O: SolutionObject, C: SolutionObject>(
        &self,
        k: &Kernel,
        cache: Option<&mut SurfaceCache<C>>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        curve_is_on_surface: bool,
        record: Option<DropFailRecord<'_, O>>,
        context: Option<DropSolveContext<'_, C>>,
    ) -> Result<DropAndTrim>;
    fn drop_iso_curve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        start_uv: Point2,
        approx_tol_3d: f64,
    ) -> Result<IsoDrop>;
}

impl SurfaceInGeometry8 for Surface {
    /// Drops `curve` over `interval` to UV trim curves, one per piece over the surface
    /// (`DropAndTrimCurve`). With `keep_all_drop_curves` false, pieces farther than
    /// `approx_tol_3d` are dropped (upstream defaults: keep all, curve not on the
    /// surface). On success the optional `record` is set to
    /// [`CreateUvTrimCurvePathType::DropAndTrimCurveOkay`] unless a path was recorded.
    ///
    /// # Errors
    ///
    /// Those of the drop curve trace (`SmSurfaceDropCurve::DoTrace`, which defers
    /// non-plane `SmSurface::DropCurve` to `intersect.surface_drop_lib_p3`).
    /// A failed trace leaves the record unset and returns the cause. The
    /// record describes the whole trim, never a partial trace. To inspect the
    /// pending polygon and knots for one interval, use [`Surface::drop_curve_base`].
    ///
    /// `SM_ERR_NULL_POINTER` for a traced UV curve that is not a B-spline kind.
    fn drop_and_trim_curve<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        curve_is_on_surface: bool,
        record: Option<DropFailRecord<'_, O>>,
    ) -> Result<DropAndTrim> {
        self.drop_and_trim_curve_in::<O, TraceCacheObj>(
            k,
            None,
            uv_domain,
            curve,
            interval,
            approx_tol_3d,
            keep_all_drop_curves,
            curve_is_on_surface,
            record,
        )
    }

    /// [`Surface::drop_and_trim_curve`] with the trace on `cache`, this surface's
    /// cache when the caller holds it (upstream's `smsurf_GetSurfaceCache` inside
    /// `DoTrace` hands every caller the one cache of the surface, with whatever tree
    /// its holder set); `None` builds one.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::drop_and_trim_curve`].
    #[allow(clippy::too_many_arguments)]
    fn drop_and_trim_curve_in<O: SolutionObject, C: SolutionObject>(
        &self,
        k: &Kernel,
        cache: Option<&mut SurfaceCache<C>>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        curve_is_on_surface: bool,
        record: Option<DropFailRecord<'_, O>>,
    ) -> Result<DropAndTrim> {
        self.drop_and_trim_curve_in_context::<O, C>(
            k,
            cache,
            uv_domain,
            curve,
            interval,
            approx_tol_3d,
            keep_all_drop_curves,
            curve_is_on_surface,
            record,
            None,
        )
    }

    /// [`Surface::drop_and_trim_curve_in`] whose trace drops under the caller's face
    /// solve `context` (`smsurf_GetSurfaceCache` inside each `DropCurve` of the trace
    /// hands back the face's cache of a face-owned surface); used with a held `cache`.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::drop_and_trim_curve_in`] and the context.
    #[allow(clippy::too_many_arguments)]
    fn drop_and_trim_curve_in_context<O: SolutionObject, C: SolutionObject>(
        &self,
        k: &Kernel,
        cache: Option<&mut SurfaceCache<C>>,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol_3d: f64,
        keep_all_drop_curves: bool,
        curve_is_on_surface: bool,
        mut record: Option<DropFailRecord<'_, O>>,
        context: Option<DropSolveContext<'_, C>>,
    ) -> Result<DropAndTrim> {
        if let Some(r) = record.as_mut() {
            r.fail.un_init();
        }
        let mut drop = SurfaceDropCurve::new(k, self, uv_domain, curve, interval)?;
        drop.set_curve_is_on_surface(curve_is_on_surface);
        let out = drop.trim_trace(k, cache, approx_tol_3d, keep_all_drop_curves, context)?;

        // capture the output for debug and heal purposes
        if let Some(r) = record {
            let path = r.fail.create_path_type;
            r.fail.set(&DropCurveFailArgs {
                outcome: DropOutcome::Dropped,
                from_call: 2,
                create_path_type: path,
                has_context: true,
                uv_domain: self.natural_uv_domain_with_nurb(k)?,
                surface: r.surface,
                curve: r.curve,
                interval: *interval,
                approx_tol_3d,
                max_drop_to_surf_arg: out.max_drop_to_surf,
                max_approx_dev: out.max_approx_dev,
                uv_curves_arg: None,
                keep_all_drop_curves: i32::from(keep_all_drop_curves),
                degen_curve: UNSURE,
                degen_surf_u: UNSURE,
                degen_surf_v: UNSURE,
                drop_domain_is_contained: UNSURE,
                max_drop_to_surf: out.max_drop_to_surf,
                closed_u: UNSURE,
                closed_v: UNSURE,
                srf_closure: SurfParamType::Unknown,
                ..DropCurveFailArgs::default()
            });
            if r.fail.create_path_type == CreateUvTrimCurvePathType::Unknown {
                r.fail.create_path_type = CreateUvTrimCurvePathType::DropAndTrimCurveOkay;
            }
        }

        Ok(out)
    }

    /// When `curve` over `interval` drops to an iso-parameter line of this surface
    /// starting at `start_uv` with the same parameterisation, the UV line segment
    /// (`DropIsoCurve`): the start tangent must be parallel (within a degree) to a
    /// first derivative, and the curve points at evenly spaced parameters must lie
    /// within `approx_tol_3d` of the surface normal lines along that line. A curve that is
    /// the surface's iso curve at a side of `uv_domain` drops to its exact line, and its
    /// stations are taken on that line (not upstream, #18325: see `exact_iso_ends`).
    ///
    /// # Errors
    ///
    /// Those of the curve and surface evaluations, `AngleBetween` (a curve tangent
    /// normal to the surface) and `CreateLineSegment`.
    fn drop_iso_curve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        start_uv: Point2,
        approx_tol_3d: f64,
    ) -> Result<IsoDrop> {
        let one_deg = 1.0 * PI / 180.0;

        // Check Curve Tangent == one of Surface 1st parametric derivatives
        let left_t = interval.t_left_eval(interval.min());
        let mut pv = curve.evaluate(k, interval.min(), 1, left_t, true)?;
        let tan = |pv: &[Vec3]| pv.get(1).copied().unwrap_or(Vec3::ZERO);

        // when curve StartTangent == 0.0 look for nonDegenerate tangent near StartPoint
        if tan(&pv).length_squared() < EFF_ZERO_SQ {
            pv = curve.evaluate(k, interval.evaluate(EFF_ZERO_SQRT), 1, left_t, true)?;
            if tan(&pv).length_squared() < EFF_ZERO_SQ {
                pv = curve.evaluate(k, interval.evaluate(1.0e-3), 1, left_t, true)?;
                if tan(&pv).length_squared() < EFF_ZERO_SQ {
                    // could not find a nonZero tangent near startPoint - quit
                    return Ok(IsoDrop::none());
                }
            }
        }
        let crv_tan = tan(&pv);

        let mut du = Vec3::ZERO;
        let mut dv = Vec3::ZERO;
        let mut dir_vec = Vec2::new(0.0, 0.0);
        let mut found = false;
        let mut scale = 1.0;

        // for 4 possible surface directions
        for kk in 0..4 {
            let left_u = !(kk == 2 || kk == 3);
            let left_v = !(kk == 1 || kk == 2);

            // evaluate the Surface 1st derivatives
            let (_, su, sv) = self.evaluate_1st_derivatives(k, start_uv, left_u, left_v)?;
            du = su;
            dv = sv;

            // Project crv tan vectors to srf plane before checking angles.
            let mut norm = du.cross(dv);
            let norm_len = norm.length();
            if norm_len > EFF_ZERO {
                norm /= norm_len;
            } else {
                norm = self.evaluate_normal(k, start_uv, side(left_u), side(left_v))?;
            }
            let crv_tan_proj = crv_tan.project_to_plane(norm);

            // get Curve/Surface tangent angles
            let mut ang_u = PI / 2.0;
            let mut ang_v = PI / 2.0;
            if du.length_squared() > EFF_ZERO_SQ {
                ang_u = du.angle_between(crv_tan_proj)?;
            }
            if dv.length_squared() > EFF_ZERO_SQ {
                ang_v = dv.angle_between(crv_tan_proj)?;
            }

            // Note following effectively checks for derivatives being in the same direction.
            if ang_u < one_deg {
                (_, du, dv) = self.evaluate_1st_derivatives(k, start_uv, true, true)?;
                scale = du.length() / crv_tan.length();
                dir_vec = Vec2::new(1.0, 0.0);
                found = true;
                break;
            } else if ang_u > PI - one_deg {
                (_, du, dv) = self.evaluate_1st_derivatives(k, start_uv, false, false)?;
                scale = du.length() / crv_tan.length();
                dir_vec = Vec2::new(-1.0, 0.0);
                found = true;
                break;
            } else if ang_v < one_deg {
                (_, du, dv) = self.evaluate_1st_derivatives(k, start_uv, true, true)?;
                scale = dv.length() / crv_tan.length();
                dir_vec = Vec2::new(0.0, 1.0);
                found = true;
                break;
            } else if ang_v > PI - one_deg {
                (_, du, dv) = self.evaluate_1st_derivatives(k, start_uv, false, false)?;
                scale = dv.length() / crv_tan.length();
                dir_vec = Vec2::new(0.0, -1.0);
                found = true;
                break;
            }
        }

        // when curveTangent is not parallel to a surface 1st Derivative - quit
        if !found {
            return Ok(IsoDrop::none());
        }

        // get Curve knots - trim them to the input interval range
        let (mut knots, _) = curve.knots(k, None)?;
        while knots
            .first()
            .is_some_and(|&k| k < interval.min() - EFF_ZERO_SQRT)
        {
            knots.remove(0);
        }
        while knots
            .last()
            .is_some_and(|&k| k > interval.max() + EFF_ZERO_SQRT)
        {
            knots.pop();
        }

        // make sure to have a knot at the crInterval Min and Max boundaries
        if knots.first().is_none_or(|&k| !are_same(k, interval.min())) {
            knots.insert(0, interval.min());
        }
        if knots.len() == 1 || knots.last().is_some_and(|&k| !are_same(k, interval.max())) {
            knots.push(interval.max());
        }

        // not upstream (#18325): a curve that is this surface's iso curve at a side of the
        // domain drops to its exact parameters. Decided before the stations, so the drop
        // quality below is measured on the line that is returned.
        let exact =
            self.exact_iso_ends(k, uv_domain, curve, interval, dir_vec.x == 0.0, start_uv)?;

        // for every Curve span between knots
        let ivl_size = interval.max() - interval.min();
        let mut max_deviation = 0.0;
        let mut max_drop = 0.0;
        let num_knots = knots.len();
        for i in 1..=num_knots {
            // get Surface UVPoint at even sized param steps along surface isoParameter Curve
            let step = if i < num_knots {
                (i as f64 / num_knots as f64) * ivl_size
            } else {
                ivl_size
            };
            // Clamp dParam to CurveInterval to account for tolerances
            let param = interval.clamp_value(interval.min() + step);

            let uv_test = match exact {
                // not upstream (#18325): the exact line's point at `param` is `(f, param)`
                Some(iso) => iso.at(param),
                None => uv_domain.clamp_point(start_uv + dir_vec * step / scale),
            };

            // get curve/surfaceNormal gap for parameter points
            let c_pnt = curve.evaluate_point(k, param)?;
            let s_pnt = self.evaluate_point(k, uv_test)?;
            let s_nrm = self.evaluate_normal(k, uv_test, Side::Left, Side::Left)?;
            let (drop_line_dist, mut line_param) = line_point_distance(s_pnt, s_nrm, c_pnt);

            // when gap is too large - quit
            if drop_line_dist > approx_tol_3d {
                return Ok(IsoDrop::none());
            }

            // save the largest gap seen
            if line_param < 0.0 {
                line_param = -line_param;
            }
            if max_deviation < drop_line_dist {
                max_deviation = drop_line_dist;
            }
            if max_drop < line_param {
                max_drop = line_param;
            }
        }

        // get the surface parameter start/end points
        let uv_end = uv_domain.clamp_point(start_uv + dir_vec * ivl_size / scale);
        let (uv_start, uv_end) = match exact {
            Some(iso) => (Point3::from(iso.at(iso.t0)), Point3::from(iso.at(iso.t1))),
            None => (Point3::from(start_uv), Point3::from(uv_end)),
        };

        // skip degenerate parameter space curves
        let uv_size = uv_start.distance(uv_end);
        if uv_size < EFF_ZERO_SQRT
            && (du.length_squared() <= EFF_ZERO || dv.length_squared() <= EFF_ZERO)
        {
            return Ok(IsoDrop::none());
        }

        // Passed all tests - make and output a parameter space line.
        let mut line = BSplineCurve::create_line_segment(2, uv_start, uv_end)?;
        if exact.is_some() {
            // not upstream (#18325): the segment's end is `start + (end - start)`, which
            // rounds (`0.2 + 0.7 = 0.8999999999999999`); exact ends are written as they
            // are (`z` stays absent, as `create_line_segment`'s `to_2d`)
            for (i, p) in [(0, uv_start), (1, uv_end)] {
                let p = Point3::new(p.x, p.y, NOZ);
                line.set_control_point(ControlPointForm::NonRational, i, p, 1.0)?;
            }
        }
        line.edit_parameterization(interval)?;
        Ok(IsoDrop {
            successful: true,
            max_drop_to_surf: max_drop,
            iso_uv_curve: Some(line),
            max_approx_dev: max_deviation,
        })
    }
}
