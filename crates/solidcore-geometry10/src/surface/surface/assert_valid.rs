// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The surface validity checks (`AssertValid`): the base class `SmSurface` and its
//! virtual dispatch over the B-spline, plane, cone, cylinder, sphere, torus,
//! surface-of-revolution, surface-of-extrusion and curve-bounded overrides, with the predicates only
//! they use.
//!
//! Upstream: `source/SMLib/src/SmSurface.cpp`, `source/SMLib/src/SmBSplineSurface.cpp`,
//! `source/SMLib/src/SmNurbsSrf.cpp`, `source/SMLib/src/SmPlane.cpp`,
//! `source/SMLib/src/SmCone.cpp`, `source/SMLib/src/SmCylinder.cpp`,
//! `source/SMLib/src/SmSphere.cpp`, `source/SMLib/src/SmTorus.cpp`,
//! `source/SMLib/src/SmSurfOfRevolution.cpp`, `source/SMLib/src/SmSurfOfExtrusion.cpp`,
//! `source/SMLib/src/SmAxis2Placement.cpp`, `source/SMLib/src/SmCurveBoundedSurface.cpp`,
//! `source/SMLib/src/SmPointSet.cpp`, `source/SMLib/inc/SmAssertArray.h`.
//!
//! | Rust                                  | Upstream                                              |
//! |---------------------------------------|-------------------------------------------------------|
//! | [`Surface::assert_valid`]             | `SmSurface::AssertValid` (virtual)                    |
//! | [`Surface::assert_valid_with_face_context`] | `SmSurface::AssertValid` of a face's surface (`GetFace()` reached by its solves) |
//! | `surface_assert_valid` (private)      | `SmSurface::AssertValid`                              |
//! | `assert_test_surface1` .. `6` (private) | `sm_AssertTestSurface1`, `4`, `5`, `6`              |
//! | `b_spline_surface_assert_valid` (private) | `SmBSplineSurface::AssertValid`                   |
//! | `plane_assert_valid` (private)        | `SmPlane::AssertValid`                                |
//! | `cone_assert_valid` (private)         | `SmCone::AssertValid`                                 |
//! | `cylinder_assert_valid` (private)     | `SmCylinder::AssertValid`                             |
//! | `sphere_assert_valid` (private)       | `SmSphere::AssertValid`                               |
//! | `torus_assert_valid` (private)        | `SmTorus::AssertValid`                                |
//! | `surf_of_revolution_assert_valid` (private) | `SmSurfOfRevolution::AssertValid`               |
//! | `surf_of_extrusion_assert_valid` (private) | `SmSurfOfExtrusion::AssertValid`                 |
//! | `curve_bounded_surface_assert_valid` (private) | `SmCurveBoundedSurface::AssertValid`             |
//! | [`axis2_placement_assert_valid`]      | `SmAxis2Placement::AssertValid`                       |
//! | [`has_knot_multiplicity_greater_than_degree`] | `SmBSplineSurface::HasKnotMultiplicityGreaterThanDegree`, `sm_HasKnotMultiplicityGreaterThanDegree` |
//! | [`has_internal_pole`]                 | `SmBSplineSurface::HasInternalPole`                   |
//! | [`has_degenerate_control_point_row`]  | `SmBSplineSurface::HasDegenerateControlPointRow`      |
//! | `has_same_parameterization` (private) | `SmBSplineSurface::HasSameParameterization` (curve)   |
//! | [`grid_has_non_monotonic_points`]     | `SmPointGrid(...)`, `SmPointGrid::SetUpMonotonic`, `HasNonMonotonicPoints` |
//! | [`LEVEL_GIVEN`]                       | `SM_LEVEL_GIVEN`                                      |
//! | `wrapped` (private module)            | `SmOffsetSurface::AssertValid`, `SmSrfInVolume::AssertValid` |
//!
//! Deviations:
//! - **Closed control nets (#2683).** Both monotonicity walks compare their last
//!   direction with their first, completing the cycle upstream leaves open. The
//!   rounding-aware walk also closes across steps that carry no direction (WR-737).
//! - **Levels.** `level` is the `SmAssertTestLevel` value (`SM_LEVEL_0` .. `SM_LEVEL_2`,
//!   [`LEVEL_GIVEN`]). As the release build's report macros do, a test runs when
//!   `level >= ` its test level and `pTestRequests` is ignored; [`LEVEL_GIVEN`] skips
//!   the base-class calls but runs every test.
//! - **Report identities.** Reports name the surface by `key` (reporter and owner);
//!   the reporting type (`GetClassType()`, static) is the class whose method runs the
//!   test and the owner type string (`GetClassString()`, virtual) the surface's own
//!   class. The placement's reports (`m_vPosition.AssertValid`, its own object
//!   upstream) also name `key`: their reporting type differs, so they never collide
//!   with the surface's.
//! - **Context tests** (`SmSurfOfRevolution` 0, 1, `SmSurfOfExtrusion` 27 and
//!   `SmCurveBoundedSurface` 3..5) always
//!   hold: one kernel is the only context.
//! - **Generator owner** (`SmSurfOfRevolution` 14, `SmSurfOfExtrusion` 26): the
//!   generator is held by value, so it is owned by the surface unless its owner handle
//!   names another object. Upstream dereferences a missing generator there (and in
//!   `SmSurfOfExtrusion` 7 and 8); that is [`SolidError::InvalidInput`].
//! - **Angles** (`SmSurfOfExtrusion` 10, 12, 14, 16, 18, 20): a failed `AngleBetween`
//!   (a zero-length vector) is the angle `0` it writes, as upstream, which ignores its
//!   status. The `GlobalPropertyAnalysis` of tests 21 and 23 fails for a zero-length
//!   extrusion vector (its `LocalSolve` `SER`s the same `AngleBetween`); upstream
//!   ignores that status too and reads the solutions it reset on entry, so it is no
//!   solution found (`no_tangent_along`).
//! - **Warnings.** `SmBSplineSurface::AssertValid`'s repeated-end-control-point
//!   check only issues a `WARN`, so `HasRepeatedEndControlPoints` is not run.
//! - **Interior poles (WR-788).** Both knot walks decide from the active control
//!   points. Upstream's U-only Greville check can lie off the knot line and miss
//!   an iso span whose control points coincide exactly.
//! - **Undefined behaviour.** Index arithmetic of `HasInternalPole` that leaves the
//!   control net (unclamped knot vectors), the first/last polar angle of an empty
//!   table, missing iso boundaries and a continuity output `CalculateContinuities`
//!   never wrote are [`SolidError::InvalidInput`]. A failed `CalculateContinuities`
//!   (status ignored) answers the minimum continuity it had reached. In
//!   `SmSurfOfExtrusion::AssertValid` a `plane_point_distance` error is mapped to
//!   [`SolidError::InvalidInput`]: upstream would read `dDist` uninitialised there, which
//!   is unreachable, since `IsPlanar`'s normal is never longer than unit.
//! - **Statuses.** Upstream ignores the statuses of the evaluations and queries in
//!   these tests; the port propagates their errors (as `validation.rs` does; except
//!   the extrusion's `GlobalPropertyAnalysis`, see **Angles**), and a
//!   failed `MakeNurb` is ignored, as upstream.
//! - **Extrusion origin zero (WR-511, #1508).** Test 8 point-solves the origin with
//!   `SM_EFF_ZERO * (1 + origin.max_dimension())`, where upstream uses an unscaled
//!   `SM_EFF_ZERO`; that solve only.
//! - **Extrusion rounding.** Tests 5 and 9 allow the same zero at their own points, where
//!   upstream's limits do not know the coordinates: test 5 as an angle of the generator
//!   (`arc_angle_rounding`), test 9 as the distance it is.
//! - `SmSTEPSurface` has no override and runs the base check.
//! - **Contained checks.** Curve-bounded basis checks carry an explicit nesting
//!   counter bounded by `MAX_GEOMETRY_NESTING` (32; fixtures reach at most 3).
//!   Contained report keys are assigned in traversal order, distinct from the root
//!   even when its key is `u64::MAX`; callers accumulating checks can supply a
//!   contained-key resolver when accumulating independent geometry checks.
//!   Boundary curves are exact evaluation copies
//!   for the existing mutable virtual curve validator; lazily made NURBs on those
//!   copies are not retained by this const surface check.
//! - **Curve-bounded labels.** Upstream declares a six-entry table but omits this
//!   class from `SM_GetAssertLabelList`: failed test 0 uses the one-entry default
//!   table, and a failed test 1..5 with a report list reads past it. The port keeps
//!   that lookup for test 0 and labels tests 1..5 from the class's own table
//!   (`labels::CURVE_BOUNDED_SURFACE`, UB-273). With no report list,
//!   failed boundary checks return false normally, as upstream. At levels 0..2,
//!   the inherited base continuity test reads an unwritten output: this class uses
//!   the generic failing `GetKnots`. Continuities that cannot be computed fail test 4
//!   (WR-663, as the fork); `LEVEL_GIVEN` skips that base call.
//! - **Wrapping surfaces.** `SmOffsetSurface` and `SmSrfInVolume` are in the `wrapped`
//!   submodule (its own deviations); the latter calls `Volume::assert_valid`.
//! - **Face context.** Upstream's solves reach a face-owned surface's face through the
//!   surface (`smsurf_GetSurfaceCache` and `GetFace()`). The port's surfaces cannot,
//!   so a check of a face's surface takes the caller's face-aware cache context
//!   ([`Surface::assert_valid_with_face_context`]) and the solves of this surface
//!   (`SmOffsetSurface` test 2) run through it; contained surfaces (bases, a basis)
//!   are not face-owned and run without it.
//! - **Recursion.** A surface in a volume also recurses (into its base surface), after
//!   checking its owned geometry nests at most `MAX_GEOMETRY_NESTING` (32) deep.
pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry5::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry7::surface::surface::assert_valid::*;
use crate::methods::*;

use crate::math::det;
use std::borrow::Cow;
use std::collections::BTreeSet;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::TANGENT_FIELD_TYPE;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::error::nurbs::NurbsFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::labels::{
    AXIS2_PLACEMENT_TYPE, B_SPLINE_SURFACE_TYPE, CONE_TYPE, CRV_ON_SURF_TYPE, CYLINDER_TYPE,
    FACE_TYPE, OFFSET_SURFACE_TYPE, PLANE_TYPE, SPHERE_TYPE, SRF_IN_VOLUME_TYPE, SURFACE_TYPE,
    SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE, TORUS_TYPE, TORUS_WITH_SPINDLE_APEX,
};
use crate::geom::assert_array::{
    assert_label_list, AssertArray, AssertReport, AssertReportLabel, ObjectKey, ReportSpec,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_point_distance, plane_point_distance};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{OperandObject, SolutionType};
use crate::geom::tol::{
    approx_tol3d, approx_tol_3d, are_same, are_same_to_tol, is_degenerate_curve, is_zero,
    is_zero_to_tol, tol3d, xsect_tol_3d_from_zones, zone_tol_3d, zone_tol_3d_of_curve,
    SmallTopoType, ANG_TOL_DEG, ZONE_TOL_3D,
};
use crate::geom::vector3d::asin as sm_asin;
use crate::kernel::Kernel;
use crate::math::{
    max2, min2, rad_to_deg, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD,
    EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::ControlPointNet;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, UNIT};
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surf_of_extrusion::{CurveOrientType, SurfOfExtrusion};
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::torus::Torus;

use crate::topology::brep_cache::CacheObject;

use super::p1::SurfaceSolveContext;
use super::p2::{CURVE_BOUNDED_SURFACE_TYPE, MAX_GEOMETRY_NESTING};
use super::{Surface, SurfaceKind};

// ---- SmSurface ----------------------------------------------------------------------

/// `SmSurface::AssertValid`.
pub fn surface_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    // check base class validity
    let mut rtn = true;

    // call the base class AssertValid
    rtn &= if r.bases() {
        a_object::assert_valid(false)
    } else {
        true
    };

    /*  0 */
    // check type of SmSurface::m_pOwner
    let owner_ok = s.owner().is_none_or(|o| {
        matches!(
            o.type_code,
            FACE_TYPE
                | OFFSET_SURFACE_TYPE
                | CRV_ON_SURF_TYPE
                | TANGENT_FIELD_TYPE
                | SRF_IN_VOLUME_TYPE
        )
    });
    rtn &= r.report(SURFACE_TYPE, 0, 0, owner_ok, UNDEF, UNDEF)?;

    /*  1 */
    // Surface Su and Sv Tangents in at least one corner are parallel (SM_EFF_ZERO_DEG)
    let (ok1, tol1, val1) = assert_test_surface1(k, s)?;
    rtn &= r.report(SURFACE_TYPE, 1, 0, ok1, tol1, val1)?;

    /*  2 */
    // Point size measures the control net in model units, as in the B-spline check.
    let tol_3d = ZONE_TOL_3D / 10.0;
    let degen_point = s.is_degenerate_point(k, tol_3d, None)?;
    rtn &= r.report(SURFACE_TYPE, 2, 0, !degen_point, tol_3d, UNDEF)?;

    /*  3 */
    // Surface should not degenerate into a curve
    let degen_curve = s.is_degenerate_curve(k, EFF_ZERO_DEG, None, tol_3d)?;
    rtn &= r.report(SURFACE_TYPE, 3, 0, !degen_curve, EFF_ZERO_DEG, UNDEF)?;

    /*  4 */
    // Surface should not contain a G1 or C0 discontinuity (run at every level)
    let ok4 = assert_test_surface4(k, s)?;
    let level = r.level;
    rtn &= r.report(SURFACE_TYPE, 4, level, ok4, UNDEF, UNDEF)?;

    /*  5 */
    // NonSingular Surface approximates a Singular Surface
    let ok5 = assert_test_surface5(k, s)?;
    rtn &= r.report(SURFACE_TYPE, 5, 0, ok5, UNDEF, UNDEF)?;

    /*  6 */
    // Open surface has G0 discontinuities
    let ok6 = assert_test_surface6(k, s)?;
    rtn &= r.report(SURFACE_TYPE, 6, 0, ok6, UNDEF, UNDEF)?;

    // all done
    Ok(rtn)
}

/// `sm_AssertTestSurface1`: no natural corner is a flat corner to `SM_ANG_TOL_DEG`
/// (`!HasFlatCorners`), with the report tolerance and value.
fn assert_test_surface1(k: &Kernel, s: &Surface) -> Result<(bool, f64, f64)> {
    let rtn = s.flat_corners(k, ANG_TOL_DEG, false)?.flags == 0;
    Ok((rtn, ANG_TOL_DEG, UNDEF_DOUBLE))
}

/// `sm_AssertTestSurface4`: at least G1 across every knot in both directions.
fn assert_test_surface4(k: &Kernel, s: &Surface) -> Result<bool> {
    // Surface continuities across U and V knots
    // (continuities that cannot be computed fail the test, as the fork does, WR-663,
    // tangency-labs/smlib 21dcf69: `None`)
    let cont = |dir| -> Result<Option<ContinuityType>> {
        let mut reached = None;
        match s.calculate_continuities_reached(k, dir, &mut reached) {
            Ok((c, _)) => Ok(Some(c)),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(None),
        }
    };
    let Some(cont_u) = cont(SurfParamType::U)? else {
        return Ok(false);
    };
    let Some(cont_v) = cont(SurfParamType::V)? else {
        return Ok(false);
    };

    // Good Surfaces have at least G1 continuity across every knot IsoParam curve
    let g1 = ContinuityType::G1 as i32;
    Ok(cont_u as i32 >= g1 && cont_v as i32 >= g1)
}

/// `sm_AssertTestSurface5`: no side is approximately singular without being singular.
fn assert_test_surface5(k: &Kernel, s: &Surface) -> Result<bool> {
    let sing = s.get_singularities(k, false, false)?;

    // valid when surface has no ApproxSingularities (ULONG subtraction)
    Ok(sing.approx_singular.wrapping_sub(sing.singular) == 0)
}

/// `sm_AssertTestSurface6`: an open surface's opposite natural boundaries are not
/// partially coincident.
fn assert_test_surface6(k: &Kernel, s: &Surface) -> Result<bool> {
    // Locals
    let a_tol = surface_approx_tol(k, s)?;

    // Compare opposite boundaries for overlap
    // U direction 1st pass, V dir second.
    for dir in [SurfParamType::U, SurfParamType::V] {
        // boundaries that cannot be built or compared fail the test
        if opposite_boundaries_coincide(k, s, dir, a_tol)? != Some(false) {
            return Ok(false);
        }
    }

    // Good Surfaces are closed or don't have a non-seam closure
    Ok(true)
}

/// Test #6 ([`Surface::assert_valid`]) in one direction, with `a_tol` the approximation
/// tolerance of `s`'s face (`SmTol::GetApproxTol3d`): whether `s`'s opposite natural
/// boundaries in `dir` coincide over a range (`Some(true)`, a failure of the test), or the
/// surface is closed in `dir`, a boundary degenerate or the two apart (`Some(false)`), or
/// the boundaries could not be built or compared (`None`, which fails the test as well).
///
/// # Errors
///
/// Those of the domain, closure and degeneracy queries; an unported or cancelled boundary
/// build or comparison; `InvalidInput` where no boundaries are given.
pub fn opposite_boundaries_coincide(
    k: &Kernel,
    s: &Surface,
    dir: SurfParamType,
    a_tol: f64,
) -> Result<Option<bool>> {
    // Okay if the surface is closed
    let domain = s.natural_uv_domain_with_nurb(k)?;
    let (closed, _) = s.is_closed(k, &domain, dir, None, false)?;
    if closed {
        return Ok(Some(false));
    }

    // Get iso parameter boundaries
    // (a failed CreateIsoBoundaries leaves the curves uninitialised upstream;
    // boundaries that cannot be built or compared fail the test, as the fork does,
    // WR-663, tangency-labs/smlib 21dcf69)
    let (crv1, crv2) = match s.create_iso_boundaries(k, dir, a_tol) {
        Ok(Some(c)) => c,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
        _ => {
            return Err(invalid(
                "no iso boundaries (upstream reads uninitialised curves)",
            ))
        }
    };

    if crv1.is_degenerate(k, EFF_ZERO, None)? || crv2.is_degenerate(k, EFF_ZERO, None)? {
        return Ok(Some(false));
    }

    // Look for partial coincidence or G0 discontinuous
    let x_tol = xsect_tol_3d_from_zones(
        k,
        zone_tol_3d_of_curve(k, &crv1)?,
        zone_tol_3d_of_curve(k, &crv2)?,
    );
    let ivl1 = crv1.natural_interval();
    let ivl2 = crv2.natural_interval();
    let found = match crv1.global_coincidence_checker(
        k,
        &ivl1,
        &crv2,
        &ivl2,
        x_tol,
        true,
        [
            Some(OperandObject::Curve(0, ivl1)),
            Some(OperandObject::Curve(1, ivl2)),
        ],
    ) {
        Ok(f) => f,
        Err(e) if !e.is_unported_or_cancelled() => return Ok(None),
        Err(e) => return Err(e),
    };

    // Range of Values implies G0 discontinuous non-seam closure of surface
    Ok(Some(found.solutions.iter().any(|sol| {
        sol.solution_type == SolutionType::RangeOfValues
    })))
}

/// `MakeNurb` of a surface without NURB (`SM_CONST_CAST`; status ignored), then the
/// `SmBSplineSurface` part.
pub fn make_nurb<'a>(k: &Kernel, s: &'a Surface) -> Result<Option<Cow<'a, BSplineSurface>>> {
    Ok(match s.kind() {
        SurfaceKind::Plane(p) => Some(p.base_for_query()),
        SurfaceKind::BSpline(b) => Some(Cow::Borrowed(b)),
        _ => {
            if !has_nurb(s) {
                s.kind_with_nurb(k)?;
            }
            b_spline_part(s).map(Cow::Borrowed)
        }
    })
}

/// (not upstream) Whether `s` fails `SmBSplineSurface` test #2 as [`Surface::assert_valid`]
/// runs it: degree + 1 control points of a span of its net coincident within the test's
/// tolerance, `ZONE_TOL_3D / 10` ([`has_internal_pole`]). A surface whose net is one point or
/// one curve (where the test is not run) never fails it.
///
/// # Errors
///
/// Those of the NURB's making, the degeneracy tests and [`has_internal_pole`].
pub fn fails_internal_pole_test(k: &Kernel, s: &Surface) -> Result<bool> {
    let Some(part) = make_nurb(k, s)? else {
        return Ok(false);
    };
    let tol = ZONE_TOL_3D / 10.0;
    if s.is_degenerate_point(k, tol, None)? || s.is_degenerate_curve(k, EFF_ZERO_DEG, None, tol)? {
        return Ok(false);
    }
    has_internal_pole(k, s, &part, tol)
}

/// `SmBSplineSurface::AssertValid`.
pub fn b_spline_surface_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    let mut rtn = true;

    rtn &= if r.bases() {
        surface_assert_valid(k, s, r)?
    } else {
        true
    };

    let part = make_nurb(k, s)?.ok_or_else(|| invalid("not an SmBSplineSurface"))?;
    let has = part.gw_nurb().is_some();

    /*  0 */
    // m_pNurb can't be non-NULL"
    rtn &= r.report(B_SPLINE_SURFACE_TYPE, 0, 0, has, UNDEF, UNDEF)?;

    /*  1 */
    // Knot multiplicity too high
    let high = has_knot_multiplicity_greater_than_degree(&part)?;
    rtn &= r.report(B_SPLINE_SURFACE_TYPE, 1, 0, !high, EFF_ZERO, UNDEF)?;

    let tol = ZONE_TOL_3D / 10.0; // gwc: need a real tolerance here - this one is just made up.

    let degen_point = s.is_degenerate_point(k, ZONE_TOL_3D / 10.0, None)?;
    let mut degen_curve = false;
    let mut internal_pole = false;
    let mut degen_row = false;

    if !degen_point {
        degen_curve = s.is_degenerate_curve(k, EFF_ZERO_DEG, None, ZONE_TOL_3D / 10.0)?;
        if !degen_curve {
            /*  2 */
            // Surfaces may not have internal poles caused by sets of coincident CPts
            internal_pole = has_internal_pole(k, s, &part, tol)?;
            rtn &= r.report(B_SPLINE_SURFACE_TYPE, 2, 0, !internal_pole, tol, UNDEF)?;

            if !internal_pole {
                /*  3 */
                // Surface has an internal degenerate row or column of control points
                degen_row = has_degenerate_control_point_row(&part, tol)?;
                rtn &= r.report(B_SPLINE_SURFACE_TYPE, 3, 0, !degen_row, tol, UNDEF)?;
            }

            /*  4 */
            // (repeated end control point rows only WARN: not run, see the module docs)
        }
    }

    /*  5 */
    // when surface is not degenerate - check for Planar Control Net that doubles back on itself
    if !degen_point && !degen_curve && !internal_pole && !degen_row {
        let non_monotonic = net_doubles_back(k, s, &part, tol)?;
        rtn &= r.report(B_SPLINE_SURFACE_TYPE, 5, 0, !non_monotonic, UNDEF, UNDEF)?;
    }

    Ok(rtn)
}

/// The question of `SmBSplineSurface` test #5, asked of a surface the test runs on (its net
/// neither one point nor one curve, without internal pole or degenerate row): whether its
/// control net `part` doubles back on itself, a row or column turning back by more than 170
/// degrees between neighbouring steps, where knots inserted into an open net do not certify
/// it monotone after all ([`certify_monotone_net`]).
fn net_doubles_back(k: &Kernel, s: &Surface, part: &BSplineSurface, tol: f64) -> Result<bool> {
    let uv_domain = s.natural_uv_domain_with_nurb(k)?;
    let (closed_row, _) = s.is_closed(k, &uv_domain, SurfParamType::U, Some(tol), false)?;
    let (closed_col, _) = s.is_closed(k, &uv_domain, SurfParamType::V, Some(tol), false)?;
    let net = part.control_point_net()?;

    // (bClosedRow is passed as the grid's bClosedCol and bClosedCol as its
    // bClosedRow, as upstream)
    // a step within the rounding of the two control points it is between is no step;
    // upstream's monotonicity pass skips a step only below an absolute SM_EFF_ZERO,
    // which one ulp of a coordinate is above past about 8192 mm from the origin, so
    // it reads a collapsed pole row carrying one ulp of noise as a zigzag that
    // reverses at every point (WR-737, #2560)
    // a net closed within `tol` ends where it starts: the step between the two is the gap the
    // closure allows, not a step of the net
    let non_monotonic = grid_non_monotonic(
        &net.points,
        net.v_count,
        closed_row,
        closed_col,
        Zero::Rounding,
        Poles::of(&net, tol)?,
        tol,
    )?;
    Ok(non_monotonic && (closed_row || closed_col || !certify_monotone_net(part, &net)?))
}

/// (not upstream) Whether `s` fails `SmBSplineSurface` test #5 as [`Surface::assert_valid`]
/// runs it: its control net doubles back on itself ([`net_doubles_back`]), as the net of a
/// wall swept round a bend tighter than its profile does. A surface the test is not run on
/// (its net one point or one curve, with an internal pole or a degenerate row: tests #2 and
/// #3 speak for those) never fails it.
///
/// # Errors
///
/// Those of the NURB's making, the degeneracy tests and [`net_doubles_back`].
pub fn fails_net_fold_test(k: &Kernel, s: &Surface) -> Result<bool> {
    let Some(part) = make_nurb(k, s)? else {
        return Ok(false);
    };
    // A net whose rows and columns, each taken as closed, never turn back passes: closing a
    // line only adds turns to compare (its last step against the closing one, and that against
    // its first), and the test's readings of a seam gap and of a pole only pass more lines, so
    // the test's own scan finds none either. Most nets end here, without the degeneracy and
    // closure evaluations below.
    let net = part.control_point_net()?;
    if !grid_has_non_monotonic_points_to_rounding(&net.points, net.v_count, true, true)? {
        return Ok(false);
    }
    let tol = ZONE_TOL_3D / 10.0;
    if s.is_degenerate_point(k, tol, None)? || s.is_degenerate_curve(k, EFF_ZERO_DEG, None, tol)? {
        return Ok(false);
    }
    if has_internal_pole(k, s, &part, tol)? || has_degenerate_control_point_row(&part, tol)? {
        return Ok(false);
    }
    net_doubles_back(k, s, &part, tol)
}

/// The `SmBSplineCurve` part of a curve derived from it, with its NURB
/// (`GetOrCreateGwNurbPointer`; a failed make is ignored).
fn curve_b_spline<'a>(k: &Kernel, c: &'a Curve) -> Result<Cow<'a, BSplineCurve>> {
    Ok(match c.kind() {
        CurveKind::BSpline(b) => Cow::Borrowed(b),
        CurveKind::Line(l) => l.base_with_nurb()?,
        CurveKind::Ellipse(e) => {
            if e.base().gw_nurb().is_some() {
                Cow::Borrowed(e.base())
            } else {
                let mut e = e.clone();
                ignore_status(e.make_nurb(k))?;
                Cow::Owned(e.base().clone())
            }
        }
        CurveKind::Hyperbola(h) => {
            if h.base().gw_nurb().is_some() {
                Cow::Borrowed(h.base())
            } else {
                let mut h = h.clone();
                ignore_status(h.make_nurb(None))?;
                Cow::Owned(h.base().clone())
            }
        }
        CurveKind::Parabola(p) => {
            if p.base().gw_nurb().is_some() {
                Cow::Borrowed(p.base())
            } else {
                let mut p = p.clone();
                ignore_status(p.make_nurb(None))?;
                Cow::Owned(p.base().clone())
            }
        }
        _ => return Err(invalid("curve is not an SmBSplineCurve")),
    })
}

/// `SmBSplineSurface::HasSameParameterization(eAnalyticDirection, eNurbDirection,
/// cpOtherCurve)` of the curve with STEP interval `curve_anal` and unique knots and
/// multiplicities `curve_knots`.
fn has_same_parameterization(
    k: &Kernel,
    s: &Surface,
    analytic_dir: SurfParamType,
    nurb_dir: SurfParamType,
    curve_anal: Extent1d,
    curve_knots: &(Vec<f64>, Vec<usize>),
) -> Result<bool> {
    // surface and Curve analytic parameterization locals
    let step = s.step_uv_domain();
    let surface_anal = if analytic_dir == SurfParamType::U {
        step.u_interval()
    } else {
        step.v_interval()
    };

    // surface and curve Nurb parameterization locals
    let (surface_knots, surface_mults) = s.knots_with_nurb(k, nurb_dir, None)?;
    let (curve_knots, curve_mults) = curve_knots;

    // The surface and genCurve analytic domains must be compatible
    let tol = EFF_ZERO * (1.0 + max2(surface_anal.max_dimension(), curve_anal.max_dimension()));
    let mut rtn = surface_anal.is_contained_by(&curve_anal, tol)
        && curve_anal.is_contained_by(&surface_anal, tol);

    // The surface and genCurve knot vectors must be the same
    if surface_knots.len() != curve_knots.len() {
        rtn = false;
    }

    // for every knot and multiplicity
    let mut ii = 0;
    while ii < surface_knots.len() && rtn {
        let (Some(&sk), Some(&ck), Some(&sm), Some(&cm)) = (
            surface_knots.get(ii),
            curve_knots.get(ii),
            surface_mults.get(ii),
            curve_mults.get(ii),
        ) else {
            return Err(invalid("knot and multiplicity counts differ"));
        };
        let mut test = are_same(sk, ck);
        rtn &= test;
        test &= sm == cm;
        rtn &= test;
        ii += 1;
    }

    // all done
    Ok(rtn)
}

/// [`has_same_parameterization`] of a curve derived from `SmBSplineCurve`.
fn has_same_parameterization_curve(
    k: &Kernel,
    s: &Surface,
    analytic_dir: SurfParamType,
    nurb_dir: SurfParamType,
    curve: &Curve,
) -> Result<bool> {
    let anal = curve_step_interval(curve)?;
    let knots = curve_b_spline(k, curve)?.knots(None)?;
    has_same_parameterization(k, s, analytic_dir, nurb_dir, anal, &knots)
}

/// `SmPlane::AssertValid`.
pub fn plane_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    let p = plane_of(s)?;
    if k.memoize_curve_caches && r.bases() && clean_plane_with_nurb_valid(k, s, p)? {
        k.check_cancelled("surface::surface::assert_valid")?;
        if let Some(l) = r.list.as_deref_mut() {
            l.set_last_add(false);
        }
        return Ok(true);
    }

    let mut rtn = true;

    rtn &= if r.bases() {
        b_spline_surface_assert_valid(k, s, r)?
    } else {
        true
    };

    rtn &= placement_assert_valid(p.position(), r)?;

    let anal = p.step_uv_domain();
    rtn &= r.report(
        PLANE_TYPE,
        0,
        0,
        anal.x_length() > EFF_ZERO,
        EFF_ZERO,
        anal.x_length(),
    )?;
    rtn &= r.report(
        PLANE_TYPE,
        1,
        0,
        anal.y_length() > EFF_ZERO,
        EFF_ZERO,
        anal.y_length(),
    )?;

    if p.base().gw_nurb().is_some() {
        let natural = s.natural_uv_domain_with_nurb(k)?;

        rtn &= r.report(
            PLANE_TYPE,
            2,
            0,
            natural.are_equal(&anal, EFF_ZERO),
            EFF_ZERO,
            UNDEF,
        )?;

        for uv in [
            Point2::new(natural.u_min(), natural.v_min()),
            Point2::new(natural.u_max(), natural.v_max()),
        ] {
            let anal_pt = s.evaluate_point(k, uv)?;
            let nurb_pt = p.base().evaluate_point(uv)?;
            let scaled_zero = EFF_ZERO * (1.0 + anal_pt.max_dimension());
            rtn &= r.report(
                PLANE_TYPE,
                5,
                0,
                anal_pt.closer_than(scaled_zero, nurb_pt),
                scaled_zero,
                anal_pt.distance(nurb_pt),
            )?;
        }
    }

    let scale = p.uv_scale();
    rtn &= r.report(PLANE_TYPE, 3, 0, scale.x > EFF_ZERO, EFF_ZERO, scale.x)?;
    rtn &= r.report(PLANE_TYPE, 4, 0, scale.y > EFF_ZERO, EFF_ZERO, scale.y)?;

    Ok(rtn)
}

/// `CreateGeneratorFromAngle(crContext, 0.0, pGenCurve)` followed by
/// `HasSameParameterization(SM_SP_V, m_bSwapUV ? SM_SP_U : SM_SP_V, pGenCurve)`.
fn generator_has_same_parameterization(k: &Kernel, s: &Surface) -> Result<bool> {
    let rev = rev_of(s)?;
    let gen = rev.create_generator_from_angle(k, 0.0)?;
    let nurb_dir = if rev.swap_uv() {
        SurfParamType::U
    } else {
        SurfParamType::V
    };
    has_same_parameterization_curve(k, s, SurfParamType::V, nurb_dir, &gen)
}

/// Samples a surface of revolution's generator curve at [`REV_GEN_SAMPLE_COUNT`]
/// evenly spaced parameters, rotated to `anal_min_x` (degrees), together with the
/// spatial scale spanned by those samples: the largest of their coordinate magnitudes,
/// their bounding-box diagonal, and their distance from the revolution axis.
///
/// Using this full generator scale keeps the NURBS compatibility tolerances invariant
/// when one end of a long or wide surface happens to sit near the origin.
fn revolution_generator_samples(
    k: &Kernel,
    rev: &SurfOfRevolution,
    gen: &Curve,
    anal_min_x: f64,
) -> Result<([Point3; REV_GEN_SAMPLE_COUNT], f64)> {
    let ivl = gen.natural_interval();
    let cos = det::cos(anal_min_x * PI / 180.0);
    let sin = det::sin(anal_min_x * PI / 180.0);
    let pos = rev.position();
    let o = pos.origin();
    let x = pos.x_axis();
    let y = pos.y_axis();
    let z = pos.z_axis();
    let gen_b = curve_b_spline(k, gen)?;

    let mut points = [Point3::new(0.0, 0.0, 0.0); REV_GEN_SAMPLE_COUNT];
    let mut min = Point3::new(0.0, 0.0, 0.0);
    let mut max = Point3::new(0.0, 0.0, 0.0);
    let mut coord = 0.0_f64;
    let mut max_radius = 0.0_f64;
    let mut all_finite = true;

    for (ii, slot) in points.iter_mut().enumerate() {
        let param = if ii == 0 {
            0.0
        } else if ii == REV_GEN_SAMPLE_COUNT - 1 {
            1.0
        } else {
            ii as f64 / (REV_GEN_SAMPLE_COUNT - 1) as f64
        };
        let raw = gen_b.evaluate_point(ivl.evaluate(param))?;
        let (d_r, _) = line_point_distance(o, z, raw);
        // the generator turned about the axis from where it lies, as the evaluation turns it
        // (not upstream, which takes it to lie along the placement's X axis)
        let (along_x, along_y) = ((raw - o).dot(x), (raw - o).dot(y));
        let p = raw - (along_x * x + along_y * y)
            + (along_x * (cos * x + sin * y) + along_y * (cos * y - sin * x));
        *slot = p;
        if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() && d_r.is_finite() {
            if ii == 0 {
                min = p;
                max = p;
            } else {
                min.x = min2(min.x, p.x);
                min.y = min2(min.y, p.y);
                min.z = min2(min.z, p.z);
                max.x = max2(max.x, p.x);
                max.y = max2(max.y, p.y);
                max.z = max2(max.z, p.z);
            }
            coord = max2(coord, p.max_dimension());
            max_radius = max2(max_radius, d_r.abs());
        } else {
            all_finite = false;
        }
    }

    let scale = if all_finite {
        max2(max2(coord, (max - min).length()), max_radius)
    } else {
        0.0
    };
    Ok((points, scale))
}

/// `SmSurfOfRevolution::AssertValid`.
#[allow(clippy::too_many_lines)]
pub fn surf_of_revolution_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    const CLASS: i64 = SURF_OF_REVOLUTION_TYPE;
    let mut rtn = true;
    let mut gen_samples: Option<([Point3; REV_GEN_SAMPLE_COUNT], f64)> = None;

    if has_nurb(s) {
        rtn &= if r.bases() {
            b_spline_surface_assert_valid(k, s, r)?
        } else {
            true
        };
    }

    /*  0 */
    // m_pGenCurve shares the same context (one kernel: always)
    rtn &= r.report(CLASS, 0, 0, true, UNDEF, UNDEF)?;

    /*  1 */
    // m_vPolarConverter shares the same context (one kernel: always)
    rtn &= r.report(CLASS, 1, 0, true, UNDEF, UNDEF)?;

    let rev = rev_of(s)?;
    let anal = rev.step_uv_domain();
    if let Some(gen) = rev.gen_curve() {
        /* 11 */
        // GenCurve and Surface InsideOut bit values must match
        rtn &= r.report(
            CLASS,
            11,
            0,
            curve_inside_out(gen) == surface_inside_out(s),
            UNDEF,
            UNDEF,
        )?;

        if has_nurb(s) {
            /*  2 */
            // GenCurve Anal and NURB intervals must match appropriate Surface Domain Intervals
            let nurb_dir = if rev.swap_uv() {
                SurfParamType::U
            } else {
                SurfParamType::V
            };
            let same = has_same_parameterization_curve(k, s, SurfParamType::V, nurb_dir, gen)?;
            rtn &= r.report(CLASS, 2, 0, same, EFF_ZERO, UNDEF)?;

            /*  3 */
            // compare a GenCurve near midPoint evaluation
            if rtn && rev.polar_converter().is_polar_conversion_possible() {
                let gen_scale = if let Some((_, scale)) = gen_samples {
                    scale
                } else {
                    let sampled = revolution_generator_samples(k, rev, gen, anal.min().x)?;
                    let scale = sampled.1;
                    gen_samples = Some(sampled);
                    scale
                };
                let step_uv = anal.evaluate(0.0, 0.4567);
                let nurb_uv = s.convert_uv_from_step_to_nurbs(k, step_uv)?;
                let step_point = s.evaluate_step_point(k, step_uv)?;
                let nurb_point = s.evaluate_point(k, nurb_uv)?;
                let scaled_zero = EFF_ZERO * (1.0 + max2(step_point.max_dimension(), gen_scale));
                rtn &= r.report(
                    CLASS,
                    3,
                    0,
                    step_point.closer_than(scaled_zero, nurb_point),
                    scaled_zero,
                    step_point.distance(nurb_point),
                )?;
            }
        }
    }

    let rev = rev_of(s)?;
    let scaled_ang_zero = EFF_ZERO * 100.0 * 360.0;
    let sweep_ivl_deg = anal.u_interval();
    let sweep_min_deg = sweep_ivl_deg.min();
    let sweep_max_deg = sweep_ivl_deg.max();
    let polar = rev.polar_converter();
    let ang_count = polar.angles.len();

    if rtn && polar.is_polar_conversion_possible() {
        let first_ang_deg = *polar
            .angles
            .first()
            .ok_or_else(|| invalid("empty polar angle table"))?;
        let last_ang_deg = *polar
            .angles
            .last()
            .ok_or_else(|| invalid("empty polar angle table"))?;

        /*  4 */
        // lAngCount must be greater than one
        rtn &= r.report(CLASS, 4, 0, ang_count > 1, UNDEF, UNDEF)?;

        /*  5 */
        // First polar angle is start SweepInterval bounds
        rtn &= r.report(
            CLASS,
            5,
            0,
            are_same_to_tol(first_ang_deg, sweep_min_deg, scaled_ang_zero)
                || are_same_to_tol(first_ang_deg, sweep_max_deg, scaled_ang_zero),
            scaled_ang_zero,
            max2(
                (first_ang_deg - sweep_min_deg).abs(),
                (first_ang_deg - sweep_max_deg).abs(),
            ),
        )?;

        /*  6 */
        // Last polar angle must equal end SweepInterval bounds
        rtn &= r.report(
            CLASS,
            6,
            0,
            are_same_to_tol(last_ang_deg, sweep_min_deg, scaled_ang_zero)
                || are_same_to_tol(last_ang_deg, sweep_max_deg, scaled_ang_zero),
            scaled_ang_zero,
            max2(
                (last_ang_deg - sweep_min_deg).abs(),
                (last_ang_deg - sweep_max_deg).abs(),
            ),
        )?;
    }

    if let Some(polar_curve) = rev.polar_curve() {
        /* 12 */
        // PolarCurve InsideOut bit values must be FALSE
        rtn &= r.report(CLASS, 12, 0, !polar_curve.inside_out(), UNDEF, UNDEF)?;

        if has_nurb(s) {
            /*  7 */
            // PolarCurve Anal and NURB intervals must match appropriate Surface Domain Intervals
            let nurb_dir = if rev.swap_uv() {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            let polar_b = if polar_curve.base().gw_nurb().is_some() {
                Cow::Borrowed(polar_curve.base())
            } else {
                let mut e = polar_curve.clone();
                ignore_status(e.make_nurb(k))?;
                Cow::Owned(e.base().clone())
            };
            let knots = polar_b.knots(None)?;
            let same = has_same_parameterization(
                k,
                s,
                SurfParamType::U,
                nurb_dir,
                polar_curve.step_interval(),
                &knots,
            )?;
            rtn &= r.report(CLASS, 7, 0, same, EFF_ZERO, UNDEF)?;

            /*  8 */
            // compare a Sweep near midPoint evaluation
            if rtn && rev.polar_converter().is_polar_conversion_possible() {
                let gen_scale = if let Some((_, scale)) = gen_samples {
                    scale
                } else if let Some(gen) = rev.gen_curve() {
                    let sampled = revolution_generator_samples(k, rev, gen, anal.min().x)?;
                    let scale = sampled.1;
                    gen_samples = Some(sampled);
                    scale
                } else {
                    0.0
                };
                let step_uv = anal.evaluate(0.4567, 0.7654);
                let nurb_uv = s.convert_uv_from_step_to_nurbs(k, step_uv)?;
                let step_point = s.evaluate_step_point(k, step_uv)?;
                let nurb_point = s.evaluate_point(k, nurb_uv)?;
                let scaled_zero =
                    EFF_ZERO * 10.0 * (1.0 + max2(step_point.max_dimension(), gen_scale));
                let dist = step_point.distance(nurb_point);
                rtn &= r.report(CLASS, 8, 0, dist < scaled_zero, scaled_zero, dist)?;
            }
        }
    }

    // SurfaceNurb/GenCurveNurb compatibility
    let rev = rev_of(s)?;
    if let (true, Some(gen)) = (has_nurb(s), rev.gen_curve()) {
        let part = b_spline_part(s).ok_or_else(|| invalid("not an SmBSplineSurface"))?;
        let uv_domain = s.natural_uv_domain_with_nurb(k)?;
        let swap_uv = rev.swap_uv();
        let (crv_points, gen_scale) = if let Some(sampled) = gen_samples {
            sampled
        } else {
            revolution_generator_samples(k, rev, gen, anal.min().x)?
        };
        let scaled_zero = EFF_ZERO * 100.0 * (1.0 + gen_scale);

        for (ii, &crv_point) in crv_points.iter().enumerate() {
            let param = if ii == 0 {
                0.0
            } else if ii == REV_GEN_SAMPLE_COUNT - 1 {
                1.0
            } else {
                ii as f64 / (REV_GEN_SAMPLE_COUNT - 1) as f64
            };
            let surf_u0 = part.evaluate_point(uv_domain.evaluate(0.0, param))?;
            let surf_v0 = part.evaluate_point(uv_domain.evaluate(param, 0.0))?;
            let dist_u0 = (crv_point - surf_u0).length();
            let dist_v0 = (crv_point - surf_v0).length();

            if swap_uv {
                /*  9 */
                // A GenCurve eval does not map to Surface eval within dScaledZero
                rtn &= r.report(CLASS, 9, 0, dist_v0 < scaled_zero, scaled_zero, dist_v0)?;
            } else {
                /* 10 */
                // A GenCurve eval does not map to Surface eval within dScaledZero
                rtn &= r.report(CLASS, 10, 0, dist_u0 < scaled_zero, scaled_zero, dist_u0)?;
            }
        }
    }

    /* 13 */
    // Analytic U Direction Domain too large (reported as 13, its label; upstream reports
    // it as test 2, WR-538)
    let ivl_u = anal.u_interval();
    rtn &= r.report(
        CLASS,
        13,
        0,
        ivl_u.length() <= 360.0 + EFF_ZERO_DEG,
        EFF_ZERO_DEG,
        ivl_u.length() - 360.0,
    )?;

    /* 14 */
    // Bad GenCurve Owner (upstream dereferences the generator)
    let rev = rev_of(s)?;
    let gen = rev
        .gen_curve()
        .ok_or_else(|| invalid("surface of revolution without generator"))?;
    let owner_ok = gen.owner().is_none_or(|o| o.key.0 == r.key.0);
    rtn &= r.report(CLASS, 14, 0, owner_ok, UNDEF, UNDEF)?;

    /* 15 */
    // Bad GenCurve length degenerates SurfOfRevolution to an approximate circular curve
    let degenerate = is_degenerate_curve(k, Some(gen), &gen.natural_interval(), None)?;
    rtn &= r.report(CLASS, 15, 0, !degenerate, UNDEF, UNDEF)?;

    // SM_ASSERT_REMOVE_CASCADING_REPORT(15, SmSurface, 5, this)
    if let Some(l) = r.list.as_deref_mut() {
        let key = Some(r.key);
        if l.find_report(key, 15, CLASS, key, None).is_some() {
            while let Some(i) = l.find_report(key, 5, SURFACE_TYPE, key, None) {
                l.remove_at(i);
            }
        }
    }

    Ok(rtn)
}

/// `GlobalPropertyAnalysis(SM_CP_PARALLEL_TO_VECTOR)` of the generator over its
/// natural interval with the extrusion vector: whether it found no solution. The
/// status is ignored, as upstream: a failed analysis leaves `sSolutions` empty (it is
/// reset on entry, and the failing check, `AngleBetween` of a zero-length extrusion
/// vector in `SmCurvePropertyGS::LocalSolve`, runs before a solution is kept), so it
/// counts as none found. [`SolidError::Unported`] still propagates.
fn no_tangent_along(k: &Kernel, gen: &Curve, extrusion_vec: Vec3, tol: f64) -> Result<bool> {
    let vectors = [extrusion_vec];
    let opts = PropertyAnalysisOptions::<OperandObject> {
        property_value: Some(0.0),
        opt_vectors: &vectors,
        want_comb: false,
        handle: None,
    };
    match gen.global_property_analysis(
        k,
        &gen.natural_interval(),
        CurvePropertyType::ParallelToVector,
        tol,
        &opts,
    ) {
        Ok(found) => Ok(found.solutions.is_empty()),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(true),
    }
}

/// `SmSurfOfExtrusion::AssertValid`.
#[allow(clippy::too_many_lines)]
pub fn surf_of_extrusion_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    const CLASS: i64 = SURF_OF_EXTRUSION_TYPE;
    let mut rtn = true;

    // call the base class AssertValid
    if has_nurb(s) {
        rtn &= if r.bases() {
            b_spline_surface_assert_valid(k, s, r)?
        } else {
            true
        };
    }

    let ext = extrusion_of(s)?;
    let extrusion_vec = ext.extrusion_vector();
    let anal = ext.step_uv_domain();

    // 0. m_vExtrusionVec is initialized and nonZero length
    rtn &= r.report(CLASS, 0, 0, !extrusion_vec.is_undef(), UNDEF, UNDEF)?;
    let length = extrusion_vec.length();
    rtn &= r.report(CLASS, 1, 0, length > EFF_ZERO, EFF_ZERO, length)?;

    // 1. AnalUVDomain Check - it has a nonZero area
    rtn &= r.report(
        CLASS,
        2,
        0,
        anal.x_length() > EFF_ZERO,
        EFF_ZERO,
        anal.x_length(),
    )?;
    rtn &= r.report(
        CLASS,
        3,
        0,
        anal.y_length() > EFF_ZERO,
        EFF_ZERO,
        anal.y_length(),
    )?;

    // 2. Domain consistency
    if let Some(gen) = ext.gen_curve() {
        /* 24 */
        // GenCurve InsideOut bit (if it has one) must be FALSE
        rtn &= r.report(CLASS, 24, 0, !curve_inside_out(gen), UNDEF, UNDEF)?;

        if has_nurb(s) {
            /* 25 */
            // GenCurve must have same parameterization as Surface in GenCurve direction
            let nurb_dir = if ext.swap_uv() {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            let same = has_same_parameterization_curve(k, s, SurfParamType::U, nurb_dir, gen)?;
            rtn &= r.report(CLASS, 25, 0, same, EFF_ZERO, UNDEF)?;
        }

        /* 26 */
        // GenCurve owner must be this SmSurfOfExtrusion object
        let owner_ok = gen.owner().is_none_or(|o| o.key.0 == r.key.0);
        rtn &= r.report(CLASS, 26, 0, owner_ok, UNDEF, UNDEF)?;

        /* 27 */
        // GenCurve context must be this SmSurfOfExtrusion context (one kernel: always)
        rtn &= r.report(CLASS, 27, 0, true, UNDEF, UNDEF)?;
    }

    // check that STEP and Nurb representations are the same
    let tol_u = EFF_ZERO * (1.0 + anal.u_interval().length());
    let tol_v = EFF_ZERO * (1.0 + anal.v_interval().length());

    if has_nurb(s) {
        const COUNT: usize = 3;
        for ii in 0..=COUNT {
            for jj in 0..=COUNT {
                // check UV conversions
                let step_uv = anal.evaluate(ii as f64 / COUNT as f64, jj as f64 / COUNT as f64);
                let nurb_uv = s.convert_uv_from_step_to_nurbs(k, step_uv)?;
                let test_step_uv = s.convert_uv_from_nurbs_to_step(k, nurb_uv)?;

                let turn_tol = tol_u + arc_angle_rounding(extrusion_of(s)?.gen_curve(), step_uv.x);
                let good_u = is_zero_to_tol(step_uv.x - test_step_uv.x, turn_tol);
                let good_v = is_zero_to_tol(step_uv.y - test_step_uv.y, tol_v);
                if !good_u || !good_v {
                    rtn &= r.report(CLASS, 5, 0, good_u, turn_tol, step_uv.x - test_step_uv.x)?;
                    rtn &= r.report(CLASS, 5, 0, good_v, tol_v, step_uv.y - test_step_uv.y)?;
                }

                // check equivalent evaluations
                let step_point = s.evaluate_step_point(k, step_uv)?;
                let nurb_point = s.evaluate_point(k, nurb_uv)?;
                let dist = step_point.distance(nurb_point);
                rtn &= r.report(
                    CLASS,
                    6,
                    0,
                    is_zero_to_tol(dist, EFF_ZERO_SQRT),
                    EFF_ZERO_SQRT,
                    dist,
                )?;
            }
        }
    }

    // (upstream dereferences the generator from here on)
    let ext = extrusion_of(s)?;
    let gen = ext
        .gen_curve()
        .ok_or_else(|| invalid("surface of extrusion without generator"))?;

    // 3. check that m_vAnalUVDomain->UInterval is defined by the genCurve analytic interval
    let gen_step = curve_step_interval(gen)?;
    rtn &= r.report(
        CLASS,
        7,
        0,
        anal.u_interval().are_equal(&gen_step, tol_u),
        tol_u,
        UNDEF,
    )?;

    // 4. check that m_vOrigin is a point on m_pGenCurve
    let gen_ivl = gen.natural_interval();
    let origin = ext.origin();
    // Not upstream (WR-511, #1508; tangency-labs/smlib#31): a coordinate-aware zero, where
    // upstream's unscaled SM_EFF_ZERO misses an origin on the curve at coordinates of ~10
    let origin_tol = EFF_ZERO * (1.0 + origin.max_dimension());
    let solutions = gen.global_point_solve(
        k,
        &gen_ivl,
        SolverOperation::Intersect,
        origin,
        origin_tol,
        SolutionRequested::All,
        &GlobalPointSolveOptions::<OperandObject>::default(),
    )?;
    rtn &= r.report(CLASS, 8, 0, !solutions.is_empty(), UNDEF, UNDEF)?;

    // 5. Check cached m_vCurvePoint/m_vCurveVec information
    let pnt = gen.evaluate_point(k, gen_ivl.evaluate(0.45678))?;
    let tol =
        ANALYTIC_TOL_SCALE * EFF_ZERO * (1.0 + ext.origin().max_dimension() + pnt.max_dimension());

    let lin = gen.is_linear(k, tol, false)?;
    let planar = gen.is_planar(k, tol)?;
    let curve_point = ext.curve_point();
    let curve_vec = ext.curve_vec();
    if lin.linear {
        // m_vCurvePoint = Point on line, m_vCurveVec = Line Tangent
        let (dist, _) = line_point_distance(lin.line_point, lin.line_tangent, curve_point);
        let (parallel, off) = parallel_angle(angle_or_zero(lin.line_tangent, curve_vec));
        // Not upstream (WR-511, #34632): coordinate-aware zero matching Test #8 above,
        // where upstream's unscaled EFF_ZERO (1e-12) is under 1 ULP at 30 m coordinates.
        let point_tol = EFF_ZERO
            * (1.0
                + curve_point
                    .max_dimension()
                    .max(lin.line_point.max_dimension()));
        rtn &= r.report(
            CLASS,
            11,
            0,
            is_zero_to_tol(dist, point_tol),
            EFF_ZERO,
            dist,
        )?;
        rtn &= r.report(CLASS, 12, 0, parallel, EFF_ZERO_RAD, off)?;
    } else if planar.is_planar {
        // m_vCurvePoint = Point on Plane, m_vCurveVec = Plane Normal
        let dist = plane_point_distance(planar.point, planar.normal, curve_point)
            .map_err(|_| invalid("plane distance not computed (uninitialised upstream)"))?;
        let (parallel, off) = parallel_angle(angle_or_zero(planar.normal, curve_vec));
        // Not upstream: the coordinate-aware zero of test 8. A moved surface's point and the
        // plane found again from its moved generator are each rounded at their coordinates.
        let plane_tol =
            EFF_ZERO * (1.0 + max2(curve_point.max_dimension(), planar.point.max_dimension()));
        rtn &= r.report(
            CLASS,
            9,
            0,
            is_zero_to_tol(dist, plane_tol),
            plane_tol,
            dist,
        )?;
        rtn &= r.report(CLASS, 10, 0, parallel, EFF_ZERO_RAD, off)?;
    }

    // 6. check that every surface point is unique (no generator tangent along the sweep)
    match ext.orientation() {
        CurveOrientType::Linear => {
            let (parallel, off) = parallel_angle(angle_or_zero(lin.line_tangent, extrusion_vec));
            // geometry description check
            rtn &= r.report(
                CLASS,
                13,
                0,
                lin.linear && planar.is_planar,
                EFF_ZERO,
                UNDEF,
            )?;
            // unique sweep check
            rtn &= r.report(CLASS, 14, 0, !parallel, EFF_ZERO_RAD, off)?;
        }
        CurveOrientType::Perpendicular => {
            let (parallel, off) = parallel_angle(angle_or_zero(extrusion_vec, planar.normal));
            rtn &= r.report(
                CLASS,
                15,
                0,
                !lin.linear && planar.is_planar,
                EFF_ZERO,
                UNDEF,
            )?;
            // orthogonal sweep check
            rtn &= r.report(CLASS, 16, 0, parallel, EFF_ZERO_RAD, off)?;
        }
        CurveOrientType::Independent => {
            let off = angle_or_zero(extrusion_vec, planar.normal) - PI / 2.0;
            rtn &= r.report(
                CLASS,
                17,
                0,
                !lin.linear && planar.is_planar,
                EFF_ZERO,
                UNDEF,
            )?;
            // nonPlanar sweep check
            let nonplanar = !is_zero_to_tol(off, EFF_ZERO_RAD);
            rtn &= r.report(CLASS, 18, 0, nonplanar, EFF_ZERO_RAD, off)?;
        }
        CurveOrientType::Coplanar => {
            let off = angle_or_zero(extrusion_vec, planar.normal) - PI / 2.0;
            rtn &= r.report(
                CLASS,
                19,
                0,
                !lin.linear && planar.is_planar,
                EFF_ZERO,
                UNDEF,
            )?;
            // CoPlanar check
            rtn &= r.report(
                CLASS,
                20,
                0,
                is_zero_to_tol(off, EFF_ZERO_RAD),
                EFF_ZERO_RAD,
                off,
            )?;
            // look for points of tangency on GenCurve with the extrusion Vec direction
            let none = no_tangent_along(k, gen, extrusion_vec, tol)?;
            rtn &= r.report(CLASS, 21, 0, none, UNDEF, UNDEF)?;
        }
        CurveOrientType::NotPlanar => {
            rtn &= r.report(
                CLASS,
                22,
                0,
                !lin.linear && !planar.is_planar,
                EFF_ZERO,
                UNDEF,
            )?;
            // look for points of tangency on GenCurve with the extrusion Vec direction
            let none = no_tangent_along(k, gen, extrusion_vec, tol)?;
            rtn &= r.report(CLASS, 23, 0, none, UNDEF, UNDEF)?;
        }
        CurveOrientType::Undefined => {}
    }

    Ok(rtn)
}

/// `SmCone::AssertValid`.
pub fn cone_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    const CLASS: i64 = CONE_TYPE;
    let mut rtn = true;

    rtn &= if r.bases() {
        surf_of_revolution_assert_valid(k, s, r)?
    } else {
        true
    };

    let cone = cone_of(s)?;
    let top_radius = cone.top_radius();
    let bot_radius = cone.bot_radius();
    rtn &= r.report(
        CLASS,
        0,
        0,
        top_radius >= -EFF_ZERO && bot_radius >= -EFF_ZERO,
        EFF_ZERO,
        min2(top_radius, bot_radius),
    )?;

    let pos = cone.rev().position();
    let cone_orig = pos.origin();
    let cone_z = pos.z_axis();

    let same = generator_has_same_parameterization(k, s)?;
    rtn &= r.report(CLASS, 1, 0, same, EFF_ZERO, UNDEF)?;

    let cone = cone_of(s)?;
    let line = match cone.rev().gen_curve().map(Curve::kind) {
        Some(CurveKind::Line(l)) => Some(l),
        _ => None,
    };
    rtn &= r.report(CLASS, 4, 0, line.is_some(), UNDEF, UNDEF)?;
    if let Some(line) = line {
        let line_scale = line.line_scale();
        let half_angle = cone.semi_angle_deg() * (PI / 180.0);
        let cone_scale = 1.0 / det::cos(half_angle);
        let tol = generator_scale_tolerance(line_scale, half_angle);
        // A tolerance at least as large as the scale it checks means the stored angle no
        // longer fixes even the magnitude of `1/cos` (it may have rounded to 90 degrees), so
        // the comparison would accept any line scale: refuse instead.
        rtn &= r.report(
            CLASS,
            5,
            0,
            tol < cone_scale && are_same_to_tol(line_scale, cone_scale, tol),
            tol,
            line_scale - cone_scale,
        )?;
    }

    let anal_ivl_v = cone.rev().step_uv_domain().v_interval();
    let apex = cone.apex(k)?;
    rtn &= r.report(
        CLASS,
        6,
        0,
        apex.is_cylinder
            || !anal_ivl_v.contains_value(apex.param, EFF_ZERO)
            || anal_ivl_v.is_value_on_boundary(apex.param, EFF_ZERO).0,
        EFF_ZERO,
        UNDEF,
    )?;

    let nurb_uv = s.natural_uv_domain_with_nurb(k)?.evaluate(0.45678, 0.45678);
    let flags = EvaluateFlags {
        u_side: Side::Left,
        v_side: Side::Left,
        only_upper_half: true,
        non_zero_tangents: true,
    };
    let d = s.evaluate(k, nurb_uv, 1, 1, flags)?;
    let at = |i: usize, j: usize| -> Result<Vec3> {
        d.first()
            .and_then(|_| d.get(i))
            .and_then(|row| row.get(j))
            .copied()
            .ok_or_else(|| invalid("missing derivative"))
    };
    let d0 = at(0, 0)?;
    let sweep_dir = if cone_of(s)?.rev().swap_uv() {
        at(0, 1)?
    } else {
        at(1, 0)?
    };
    let on_axis = cone_orig + (d0 - cone_orig).dot(cone_z) * cone_z;
    let sweep_z = (d0 - on_axis).cross(sweep_dir);
    rtn &= r.report(
        CLASS,
        3,
        0,
        sweep_z.dot(cone_z) > 0.0,
        0.0,
        sweep_z.dot(cone_z),
    )?;

    Ok(rtn)
}

/// `SmCylinder::AssertValid`.
pub fn cylinder_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    const CLASS: i64 = CYLINDER_TYPE;
    let mut rtn = true;

    rtn &= if r.bases() {
        cone_assert_valid(k, s, r)?
    } else {
        true
    };

    let cone = cone_of(s)?;
    let semi = cone.semi_angle_deg();
    rtn &= r.report(CLASS, 0, 0, is_zero(semi), EFF_ZERO, semi)?;

    let ivl_u = cone.rev().step_uv_domain().u_interval();
    rtn &= r.report(
        CLASS,
        1,
        0,
        ivl_u.length() <= 360.0 + EFF_ZERO_DEG,
        EFF_ZERO_DEG,
        ivl_u.length() - 360.0,
    )?;
    rtn &= r.report(
        CLASS,
        2,
        0,
        ivl_u.max() <= 360.0 + EFF_ZERO_DEG,
        EFF_ZERO_DEG,
        ivl_u.max() - 360.0,
    )?;
    rtn &= r.report(
        CLASS,
        2,
        0,
        ivl_u.min() >= -360.0 - EFF_ZERO_DEG,
        EFF_ZERO_DEG,
        ivl_u.min() + 360.0,
    )?;

    Ok(rtn)
}

/// `SmSphere::AssertValid`.
pub fn sphere_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    const CLASS: i64 = SPHERE_TYPE;
    let mut rtn = true;

    rtn &= if r.bases() {
        surf_of_revolution_assert_valid(k, s, r)?
    } else {
        true
    };

    /*  0 */
    // must have a positive radius
    let radius = sphere_of(s)?.radius();
    rtn &= r.report(CLASS, 0, 0, radius > 0.0, 0.0, radius)?;

    /*  1 */
    // GenCurve AnalInterval must equal Surface->AnalUVDomain->GetVInterval
    let same = generator_has_same_parameterization(k, s)?;
    rtn &= r.report(CLASS, 1, 0, same, EFF_ZERO, UNDEF)?;

    /*  2 */
    // Analytic U Direction Domain too large: spheres can't overlap themselves
    let anal = sphere_of(s)?.base().step_uv_domain();
    let ivl_u = anal.u_interval();
    // (bIvlTooBig == FALSE)
    let fits = ivl_u.length() <= 360.0 + EFF_ZERO_DEG;
    rtn &= r.report(CLASS, 2, 0, fits, EFF_ZERO_DEG, ivl_u.length() - 360.0)?;

    /*  3 */
    // Analytic V Direction Domain too large: limited to IvlLength <= 180 degrees
    let ivl_v = anal.v_interval();
    // (bIvlTooBig == FALSE)
    let fits = ivl_v.length() <= 180.0 + EFF_ZERO_DEG;
    rtn &= r.report(CLASS, 3, 0, fits, EFF_ZERO_DEG, ivl_v.length() - 180.0)?;

    /*  4 */
    // Analytic V Direction Domain places v=-90 pole within domain interior
    let c0 = ivl_v.contains_periodic_value(-90.0, 360.0, EFF_ZERO_DEG);
    rtn &= r.report(
        CLASS,
        4,
        0,
        !c0.contained
            || is_zero_to_tol(c0.dist_to_min, EFF_ZERO_DEG)
            || is_zero_to_tol(c0.dist_to_max, EFF_ZERO_DEG),
        EFF_ZERO_DEG,
        max2(c0.dist_to_min, c0.dist_to_max),
    )?;

    /*  5 */
    // Analytic V Direction Domain places v=+90 pole within domain interior
    let c1 = ivl_v.contains_periodic_value(90.0, 360.0, EFF_ZERO_DEG);
    rtn &= r.report(
        CLASS,
        5,
        0,
        !c1.contained
            || is_zero_to_tol(c1.dist_to_min, EFF_ZERO_DEG)
            || is_zero_to_tol(c1.dist_to_max, EFF_ZERO_DEG),
        EFF_ZERO_DEG,
        max2(c1.dist_to_min, c1.dist_to_max),
    )?;

    Ok(rtn)
}

/// `SmTorus::AssertValid` (the U and V tests read U and V and report as 3 and 4, their
/// labels, where pinned upstream reads the U interval twice and reports them as 2 and 3,
/// WR-538. A spindle torus reports test 5 for an apex inside the V interval, WR-539,
/// where upstream clears the result with no report and tests the U interval against an
/// `acos` range).
pub fn torus_assert_valid(k: &Kernel, s: &Surface, r: &mut Reporter<'_>) -> Result<bool> {
    const CLASS: i64 = TORUS_TYPE;
    let mut rtn = true;

    rtn &= if r.bases() {
        surf_of_revolution_assert_valid(k, s, r)?
    } else {
        true
    };

    let t = torus_of(s)?;
    let major = t.major_radius();
    let minor = t.minor_radius();
    rtn &= r.report(CLASS, 0, 0, major > 0.0, 0.0, major)?;
    rtn &= r.report(CLASS, 1, 0, minor > 0.0, 0.0, minor)?;

    let anal = t.base().step_uv_domain();
    if major < minor {
        /*  5 */
        // Not upstream (WR-539, the fork's tangency-labs/smlib@daba678): a spindle
        // torus's minor circles cross the axis where R + r cos(V) = 0, at the apexes
        // V = +-(90 + asin(R/r)) degrees; like a sphere's poles (its tests 4 and 5),
        // an apex may bound the V domain but not lie inside it.
        let apex_deg = 90.0 + sm_asin(major / minor) * 180.0 / PI;
        let apex_ivl_v = anal.v_interval();
        for apex in [apex_deg, -apex_deg] {
            let c = apex_ivl_v.contains_periodic_value(apex, 360.0, EFF_ZERO_DEG);
            // (test 5 is the fork's: labelled from the extended table, so the
            // class's `SM_GetAssertLabelList` table stays upstream's)
            let class_string = r.class_string;
            rtn &= r.report_from(
                TORUS_WITH_SPINDLE_APEX,
                CLASS,
                CLASS,
                class_string,
                5,
                0,
                !c.contained
                    || is_zero_to_tol(c.dist_to_min, EFF_ZERO_DEG)
                    || is_zero_to_tol(c.dist_to_max, EFF_ZERO_DEG),
                EFF_ZERO_DEG,
                min2(c.dist_to_min, c.dist_to_max),
            )?;
        }
    }

    let same = generator_has_same_parameterization(k, s)?;
    rtn &= r.report(CLASS, 2, 0, same, EFF_ZERO, UNDEF)?;

    // Not upstream (WR-538, the fork's tangency-labs/smlib@0cd9d08, #482): the U and V
    // tests report as 3 and 4 (their labels), and the V test reads the V interval
    // (upstream reads the U interval again)
    let ivl_u = anal.u_interval();
    rtn &= r.report(
        CLASS,
        3,
        0,
        ivl_u.length() <= 360.0 + EFF_ZERO_DEG,
        EFF_ZERO_DEG,
        ivl_u.length() - 360.0,
    )?;

    let ivl_v = anal.v_interval();
    rtn &= r.report(
        CLASS,
        4,
        0,
        ivl_v.length() <= 360.0 + EFF_ZERO_DEG,
        EFF_ZERO_DEG,
        ivl_v.length() - 360.0,
    )?;

    Ok(rtn)
}
