// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmBSplineCurve`, part 3: scale-translate-rotate copies, internal pole and segment
//! line tests, single control point access, plane containment, joining another curve
//! onto this one, subdivision at discontinuities, closing small gaps between curves
//! and the `AssertValid` checks.
//!
//! Upstream: `source/SMLib/src/SmBSplineCurve.cpp`, `source/SMLib/inc/SmBSplineCurve.h`.
//!
//! | Rust                                              | Upstream                               |
//! |---------------------------------------------------|----------------------------------------|
//! | [`BSplineCurve::create_by_scale_trans_rot`]       | `CreateByScaleTransRot`                |
//! | [`BSplineCurve::has_internal_pole`]               | `HasInternalPole`                      |
//! | [`BSplineCurve::is_segment_line`], [`SegmentLine`] | `IsSegmentLine`                       |
//! | [`BSplineCurve::control_point`]                   | `GetControlPoint`                      |
//! | [`BSplineCurve::is_on_plane`], [`OnPlane`]        | `IsOnPlane`                            |
//! | [`BSplineCurve::join_with`]                       | `JoinWith`                             |
//! | [`BSplineCurve::subdivide_at_discontinuity`]      | `SubdivideAtDiscontinuity`             |
//! | [`BSplineCurve::split_sharp_ends`] (not upstream, #22184) | none                     |
//! | [`BSplineCurve::trim_gap`], [`GapFix`]            | `TrimGap`                              |
//! | [`BSplineCurve::trim_gap_intersection`], [`GapIntersection`], [`GapCurves`] | the first half of `TrimGap` |
//! | [`BSplineCurve::assert_valid`]                    | `AssertValid`                          |
//! | [`BSplineCurve::assert_no_periodic_jump`], [`assert_no_periodic_jump_of`] | `AssertNoPeriodicJump` |
//! | `is_zero_speed_tangent_end`, `zero_speed_radius_stretch` (private; fork, WR-668; planar faces not in the fork, #26442) | `sm_IsZeroSpeedTangentEnd`, `sm_ZeroSpeedRadiusStretch` |
//! | `span_bounds`, `SpanBounds` (crate; not upstream, tangency-labs/solidcraft#11574) | none |
//! | `enclosed_bounds` (private; not upstream, #11574 for every degree) | none |
//!
//! The other members of the file belong to `nurbs.b_spline_curve_p1`, `_p2` and
//! `nurbs.b_spline_curve_n_lib`.
//!
//! Deviations:
//! - **Searches a bound settles** (not upstream, tangency-labs/solidcraft#11574).
//!   `AssertValid`'s first-derivative and radius-of-curvature searches (tests 11 to 14)
//!   are not run on a curve of degree 1 or 2 made of Bezier spans whose closed-form lower
//!   bounds (`span_bounds`: the rational Bezier hodograph for the speed, and the conic's
//!   curvature identity for the radius) clear the test's tolerance, nor on any other curve
//!   whose interval enclosures of `C'` and `C' x C''` per knot span (`enclosed_bounds`)
//!   clear it. No solution of the search
//!   could then fail the test, so the verdict is the search's. Every other curve is
//!   searched as upstream does, and every curve is with `Kernel::memoize_curve_caches`
//!   off.
//! - **Out-params, contexts.** Outputs are return values; `SmContext` arguments (and
//!   the local context of `TrimGap`) only choose where upstream allocates and are
//!   dropped. `IsSegmentLine` and `IsOnPlane` leave some outputs unset on some paths;
//!   those are `None` in [`SegmentLine`] / [`OnPlane`]. `IsSegmentLine` returns an
//!   `SmStatus` through its `SmBoolean` when an evaluation fails (`SER`); the port
//!   returns the error. Its sample count is bounded by [`MAX_SEGMENT_SAMPLES`]
//!   (`InvalidInput` above it, checked only where upstream starts sampling): upstream
//!   evaluates any count, so an absurd one spins for hours.
//! - **Join ends** (`ULONG` 0 = start, 1 = end) are `bool`s (`true` = end), the
//!   `TrimGap` mode (`int` 0, 1, 2) is [`GapFix`] (upstream treats any other value as
//!   0) and its `int` result a `bool`.
//! - **Join in place.** `JoinWith` hands `this` and the other curve to
//!   `CreateByJoining`, which may elevate or flatten them in place; the port moves both
//!   into the segment slice and back, so the other curve sees the same edits.
//! - **Ignored statuses (WR-663).** Where upstream ignores a status (the `TrimGap`
//!   evaluations, extensions, trims and control point edits,
//!   `SubdivideAtDiscontinuity`'s trims, `HasInternalPole`'s knots, `AssertValid`'s
//!   evaluations, bounding box and `GlobalPropertyAnalysis`) and reads unset values, the
//!   port answers as the fork (tangency-labs/smlib 8843967): `TrimGap` returns `false`
//!   (gap not fixed) at the first of those that fails, `SubdivideAtDiscontinuity` passes
//!   a failed trim on, `HasInternalPole` returns `false` when its knots cannot be read,
//!   and `AssertValid` fails tests 5/6 when a derivative at an interior knot of
//!   multiplicity `p` cannot be evaluated (`value` `SM_UNDEF_DOUBLE`), fails tests
//!   11/12 or 13/14 (`value` `SM_UNDEF_DOUBLE`) when the bounding box or
//!   `GlobalPropertyAnalysis` fails, and fails tests 11/12 (`value` `SM_UNDEF_DOUBLE`)
//!   when a derivative at a first-derivative solution cannot be evaluated.
//!   [`SolidError::Unported`] is always passed on.
//! - **A UV trim's corner.** Not upstream: `AssertValid` test 7 on a UV trim of a face
//!   (a curve checked on its surface) reads the turn at a knot on the trim's image, each
//!   tangent mapped by the surface's first derivatives on the side its piece lies on
//!   ([`trim_turn_on_surface`]). Where the trim crosses a knot line across which the
//!   surface is only `C0` in its parameters, the trim of a smooth curve turns a corner
//!   and its image does not; anywhere else the image turns as the trim does.
//! - **Crashes.** Where upstream dereferences a `NULL` (a curve without NURB in
//!   `GetControlPoint` / `IsSegmentLine`, an extension `TrimGap` did not make, an
//!   unclamped knot vector indexing before the control points in `HasInternalPole`)
//!   the port returns `SM_ERR` or `InvalidInput`. `GetControlPoint` of a curve of
//!   dimension 1 is `InvalidInput` (see `GetControlPointsExpert` in `p2`).
//! - **`AssertValid`.** The report list is an [`AssertArray`]; `this` is identified by
//!   the caller's [`ObjectKey`]. Only `SM_LEVEL_GIVEN` changes anything without
//!   `SM_DEBUG_CODE` (it skips the base class checks), so the level is the
//!   `level_given` flag; the walk flag and test requests are unused upstream and
//!   dropped. `MakeNurb` cannot make a NURB for a plain B-spline, so the method takes
//!   `&self`. `SM_ASSERT_SET_VALUE` / `SM_ASSERT_SET_OWNER_PARAM` after a report are
//!   applied to the new report before it is added (the same result: they only touch
//!   a report that was added, and report equality ignores those fields). `WARN`
//!   messages are not ported.
//!   Not upstream (WR-668, the fork's tangency-labs/smlib ecf1963, replayed patch for
//!   patch as 6ca3405 in tangency-labs/smlib#76; the default since its flag was
//!   retired): at a zero-speed tangent end of an edge's curve or
//!   trim, test 3 passes over the coincident first control points and tests 13/14
//!   pass over a radius below the tolerance within the end's growth stretch. The fork
//!   reads the curve's edge (`GetEdge`, `GetEdgeuse()->GetEdge()`); a Rust curve has
//!   none, so the edge checks pass an `EdgeEnds` context in
//!   ([`BSplineCurve::assert_valid_on_edge`]). The fork takes the smallest radius
//!   solution (its loop from cc4289d); the port keeps WR-382's first solution and
//!   takes the first one not passed over.
//!   Not upstream (WR-560 extended): test 13 of a UV trim measured on its surface also
//!   passes over a solution below the tolerance where the trim's image on the surface,
//!   `S(c(t))`, is proved by a rounded-interval bound on its composed coefficients to have a radius of at least
//!   the tolerance over the whole trim, its zero-speed end stretches (WR-668) to at least
//!   half the growth line they stand for at each dyadic piece's near edge, out to a sliver
//!   at each end (one polynomial piece, capped at the first knot) whose UV extent is
//!   certified to be at the trim's own rounding (`stretch_clears_on_surface`)
//!   ([`crate::nurbs::b_spline_curve::trim_image`]; at most 4096 pieces, each halved at
//!   most 64 times, per call, no recursion): the constant metric WR-560 maps the trim by is exact only on a
//!   plane, and near a pole the exact trim of a smooth curve turns sharply in (u, v).
//!   Not upstream (WR-560 extended, tangency-labs/solidcraft#23062): test 11 of a UV
//!   trim measured on its surface passes over a solution below the tolerance where the
//!   trim's image `S(c(t))` is proved by the same kind of bound
//!   ([`crate::nurbs::b_spline_curve::trim_image::speed_clears_on_surface`]) to move at
//!   least the tolerance on the surface (the mapped box over the parameter range over
//!   10000) over the whole trim. In raw (u, v) a trim along a parameter whose unit step
//!   is long on the surface reads as nearly stopped. The search, the solutions and what
//!   is reported are upstream's; the fork maps tests 13 and 15 only.
//! - **Back-edges.** `HasInternalPole` calls `IsDegenerate` (`p2`); `IsSegmentLine`,
//!   `IsOnPlane` and `JoinWith` test `IsKindOf(SmLine_TYPE)` (false for a
//!   `BSplineCurve`; a line is a [`crate::curve::line::Line`], whose `JoinWith`
//!   overrides this one) and `JoinWith` measures `SmCurve::ApproximateLength` without
//!   a gap tolerance; `SubdivideAtDiscontinuity` calls `CalculateContinuities`
//!   (`SmCurve::EvaluateContinuity`);
//!   `TrimGap` intersects with `SmCurve::GlobalCurveIntersect` (`curve.curve_p8`,
//!   whose status upstream ignores: a failure finds no intersection here, upstream
//!   keeps the solutions found before it); `AssertValid` calls
//!   `SmCurve::GlobalPropertyAnalysis` (`curve.curve_p7`); its
//!   `SmCurve::AssertValid` is [`crate::curve::curve::p4::assert_valid_base`] for a
//!   curve without owner. Those calls return
//!   [`SolidError::Unported`] until the units are ported. `SmTol::IsDegenerate(this)`
//!   (unit `geom.tol`, which does not port the object dispatch) is computed locally for
//!   a curve without edge: `IsDegenerate` at twice the system zone tolerance, so
//!   `AssertValid` takes the [`Kernel`]; `SmCurve::IsAnalytic` / `IsBounded` are the
//!   base `FALSE` / `TRUE`.
pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p3::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurvePropertyType};
use crate::curve::curve::p7::{PropertyAnalysis, PropertyAnalysisOptions};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::{labels, AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance, point_project_to_plane,
    segment_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject, SolutionType};
use crate::geom::tol::{
    is_zero_to_tol, tol3d, xsect_tol_3d_from_zones, zone_tol_3d, SmallTopoType, ZONE_TOL_3D,
};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, max3, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::analysis::analysis_key;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_curve::p2::{BoundingBoxRequest, ControlPointForm};
use crate::nurbs::b_spline_curve::trim_image::{
    radius_clears_on_surface, sliver_within, speed_clears_on_surface,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::geom::dist_cpt_cpt;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::surface::surface::Surface;

/// `SmCurve::GlobalPropertyAnalysis` of `curve` over `domain` (no extra arguments) with
/// minimum separation `min_sep`: whether the call returned `SM_SUCCESS` and the
/// solutions' start ends (including any partial solutions found before a failure, as
/// upstream's `rSolutionArray`); [`SolidError::Unported`] and
/// [`SolidError::Cancelled`] are passed on.
///
/// Not upstream (#2568): with `Kernel::memoize_curve_caches`, the result is kept in the
/// kernel's [`AnalysisMemo`](crate::nurbs::b_spline_curve::analysis::AnalysisMemo) by the
/// exact content of its inputs (the curve, the interval, the property, the separation,
/// the kernel's tolerances and fixes), and a curve analysed before gets its result again.
pub fn global_property_analysis(
    k: &Kernel,
    curve: &BSplineCurve,
    domain: &Extent1d,
    property: CurveProperty,
    min_sep: f64,
) -> Result<(bool, Vec<SolutionEnd>)> {
    let key = if k.memoize_curve_caches {
        analysis_key(
            curve,
            domain.min(),
            domain.max(),
            property as u64,
            min_sep,
            &analysis_settings(k),
        )
    } else {
        None
    };
    if let Some(key) = &key {
        if let Some(hit) = k
            .caches
            .curve_analysis
            .lock()
            .ok()
            .and_then(|memo| memo.get(key))
        {
            return Ok((*hit).clone());
        }
    }
    let result = global_property_analysis_run(k, curve, domain, property, min_sep)?;
    if let (Some(key), Ok(mut memo)) = (key, k.caches.curve_analysis.lock()) {
        memo.insert(key, result.clone());
    }
    Ok(result)
}

/// [`global_property_analysis`] without the memo.
fn global_property_analysis_run(
    k: &Kernel,
    curve: &BSplineCurve,
    domain: &Extent1d,
    property: CurveProperty,
    min_sep: f64,
) -> Result<(bool, Vec<SolutionEnd>)> {
    crate::profile::profile_scope!(k, "nurbs::b_spline_curve::property_analysis");
    let property = match property {
        CurveProperty::MinimizeFirstDerivative => CurvePropertyType::MinimizeFirstDerivative,
        CurveProperty::MinimizeRadiusOfCurvature => CurvePropertyType::MinimizeRadiusOfCurvature,
    };
    let crv = Curve::from(curve.clone());
    let opts: PropertyAnalysisOptions<'_, SelfCurve> = PropertyAnalysisOptions::default();
    let mut out = PropertyAnalysis {
        solutions: crate::geom::solution_array::SolutionArray::new(),
        comb_points: Vec::new(),
        comb_vecs: Vec::new(),
    };
    let ok =
        ignored(crv.global_property_analysis_into(k, domain, property, min_sep, &opts, &mut out))?
            .is_some();
    let sols = out.solutions.as_slice().iter().map(|s| s.start).collect();
    Ok((ok, sols))
}

/// Not upstream: whether the image on `surface` of the trim `trim` has, over the
/// zero-speed stretch of length `stretch` at its end `end` (0: the start, 1: the end of
/// `domain`), a radius of curvature of at least half the growth line WR-668 reads there,
/// `r >= (radius_tol / stretch) |t - t_end| / 2`, at each piece's near edge (below),
/// except within a sliver at the end whose extent is certified at the trim's rounding.
///
/// **The sliver.** It runs from the end out to `cut`, the largest of
/// - `ulp(t_end)` and `stretch 2^-52`: nearer the end, the pieces would round onto the
///   end itself;
/// - the parameter length over which the trim `c` covers a UV length of `L / 4`,
///   `L = STRETCH_SLIVER_ULPS ε |P|_max`, to second order (`|c'| t + |c''| t² / 2 = L / 4`
///   at the end). The radius enclosure's coefficients carry absolute widths of a few
///   `ε |P|`, so a piece whose image is that short cannot clear (MEASURED: on the cubic of
///   `a_genuine_zero_speed_end_clears_its_stretch`, pieces from about 1e-7 of the end
///   inward do not clear even an eighth of the line);
///
/// capped at the first knot from the end, so that the sliver is one polynomial piece (the
/// cap lets a stretch whose first knot lies inside the uncapped cut be certified at all:
/// `a_zero_speed_end_with_a_knot_inside_its_sliver_clears`). Its extent is then
/// certified: [`sliver_within`] bounds its UV diameter from all of its power coefficients
/// in rounded intervals, at most `L`, at the trim's own coordinate rounding; its 3D
/// diameter is bounded by that times an enclosure of the surface's Jacobian over the
/// sliver's UV box (so at most the image of the trim's coordinate rounding). Otherwise (for instance where `ulp(t_end)` binds and the trim moves farther
/// than `L` within it) the stretch is not certified. Within the sliver the radius vanishes
/// with the speed, and no positive tolerance can clear it; that an image at the image of
/// the trim's own rounding holds no corner the trim could represent is ARGUED.
///
/// **The pieces.** From `cut` out, the stretch is cut into the dyadic pieces at
/// `stretch 2^-(j+1)` to `stretch 2^-j` from the end, the last one's near edge at `cut`
/// (at most [`STRETCH_PIECES`] of them). On each, [`radius_clears_on_surface`] must clear
/// half the growth line's value at the piece's near edge (`radius_tol 2^-(j+2)` on a whole
/// dyadic piece; a quarter of the line's value at its far edge). This is a proposed
/// DEFINITION of the defect inside a zero-speed stretch (the maintainer's decision): a
/// radius below that is reported (`a_radius_below_half_the_growth_line_is_reported`: 0.4
/// times the line). A genuine zero-speed end has its radius on the line to first order, so the full line would leave
/// it no margin at the near edges. It is looser than WR-668's own check, which accepts the
/// radius at the stretch's far end within half the tolerance of the line (at least
/// `radius_tol / 2` there), where the outermost piece asks for `radius_tol / 4`.
///
/// `false` at the first piece that does not clear, for a sliver that is not certified,
/// and for a stretch that is not finite and positive or an end that is not finite.
///
/// # Errors
///
/// Those of [`radius_clears_on_surface`] and [`sliver_within`].
pub fn stretch_clears_on_surface(
    k: &Kernel,
    trim: &BSplineCurve,
    surface: &Surface,
    domain: &Extent1d,
    end: usize,
    stretch: f64,
    radius_tol: f64,
) -> Result<bool> {
    stretch_clears(k, trim, Some(surface), domain, end, stretch, radius_tol)
}

pub fn stretch_clears(
    k: &Kernel,
    trim: &BSplineCurve,
    surface: Option<&Surface>,
    domain: &Extent1d,
    end: usize,
    stretch: f64,
    radius_tol: f64,
) -> Result<bool> {
    let t_end = if end == 0 { domain.min() } else { domain.max() };
    // the spacing of doubles above |t_end| (`next_up` is past the MSRV)
    let mag = t_end.abs();
    let ulp = f64::from_bits(mag.to_bits().saturating_add(1)) - mag;
    let Ok((points, _)) = trim.control_polygon() else {
        return Ok(false);
    };
    let p_max = points.iter().fold(0.0_f64, |m, p| m.max(p.length()));
    let (speed, accel) = match trim.evaluate(t_end, 2, end == 0, false) {
        Ok(d) => (
            d.get(1).map_or(f64::NAN, |a| a.length()),
            d.get(2).map_or(f64::NAN, |a| a.length()),
        ),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(false),
    };
    let Ok((knots, _)) = trim.knots(None) else {
        return Ok(false);
    };
    // the first knot from the end, inside the domain (the domain's other end if none)
    let knot = if end == 0 {
        knots
            .iter()
            .copied()
            .find(|&x| x > t_end && x < domain.max())
            .unwrap_or_else(|| domain.max())
    } else {
        knots
            .iter()
            .rev()
            .copied()
            .find(|&x| x < t_end && x > domain.min())
            .unwrap_or_else(|| domain.min())
    };
    let cap = (knot - t_end).abs();
    // the positive root of `|c''| t² / 2 + |c'| t = L / 4`, in the form that does not cancel
    let length = STRETCH_SLIVER_ULPS * f64::EPSILON * p_max;
    let quarter = 0.25 * length;
    let sliver = 2.0 * quarter / (speed + det::sqrt(speed * speed + 2.0 * accel * quarter));
    let wanted = max3(ulp, stretch * det::powi(2f64, -STRETCH_PIECES), sliver);
    // (written to accept: a NaN or infinite stretch, end, sliver or knot certifies nothing)
    let finite = stretch > 0.0
        && stretch.is_finite()
        && ulp.is_finite()
        && sliver.is_finite()
        && wanted.is_finite()
        && cap > 0.0
        && cap.is_finite();
    if !finite {
        return Ok(false);
    }
    let capped = wanted >= cap;
    let cut = if capped { cap } else { wanted };
    // the sliver's inner edge: the knot itself where the cap binds
    let edge = match (capped, end) {
        (true, _) => knot,
        (false, 0) => t_end + cut,
        (false, _) => t_end - cut,
    };
    let (slo, shi) = if end == 0 {
        (t_end, edge)
    } else {
        (edge, t_end)
    };
    if !match surface {
        Some(surface) => sliver_within(k, trim, surface, slo, shi, length)?,
        None => super::trim_image::sliver_within_space(k, trim, slo, shi, length)?,
    } {
        return Ok(false);
    }
    for j in 0..STRETCH_PIECES {
        let far = stretch * det::powi(2f64, -j);
        if far <= cut {
            break;
        }
        let dyadic = stretch * det::powi(2f64, -(j + 1));
        let last = dyadic <= cut;
        let near = if last { cut } else { dyadic };
        let (near_t, far_t) = match (last, end) {
            (true, 0) => (edge, t_end + far),
            (true, _) => (edge, t_end - far),
            (false, 0) => (t_end + near, t_end + far),
            (false, _) => (t_end - near, t_end - far),
        };
        let (lo, hi) = if end == 0 {
            (near_t, far_t)
        } else {
            (far_t, near_t)
        };
        let tol = radius_tol * (near / stretch) * 0.5;
        if !match surface {
            Some(surface) => radius_clears_on_surface(k, trim, surface, lo, hi, tol)?,
            None => super::trim_image::radius_clears_in_space(k, trim, lo, hi, tol)?,
        } {
            return Ok(false);
        }
        if last {
            break;
        }
    }
    Ok(true)
}

/// The first fundamental form `[E, F, G]` of `surface` at `uv`, its derivatives taken
/// on the given sides (the fork's `sm_FirstFundamentalForm`, as
/// `topology::brep::validation::pointers` has it for WR-406); `None` where the surface
/// cannot be evaluated.
fn first_fundamental_form(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    u_from_left: bool,
    v_from_left: bool,
) -> Result<Option<[f64; 3]>> {
    match surface.evaluate_1st_derivatives(k, uv, u_from_left, v_from_left) {
        Ok((_, du, dv)) => Ok(Some([du.dot(du), du.dot(dv), dv.dot(dv)])),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The map `(u, v) -> (a u + b v, c v)` that measures a UV trim's steps as lengths on
/// its face's surface (the fork's `sm_TrimMetric`, WR-560): `[a, b, c]`, the Cholesky
/// factor `L` of the surface's first fundamental form (`|L d|^2 = d.G.d`) at the
/// trim's middle, or at the centre of the surface's natural domain where the middle is
/// a singular point. `None` for a curve that is no UV trim of a face (`surface` `None`,
/// a dimension other than 2), an unbounded one, or one whose surface has no metric at
/// either point.
pub fn trim_metric(
    k: &Kernel,
    trim: &BSplineCurve,
    bounded: bool,
    surface: Option<&Surface>,
    domain: &Extent1d,
) -> Result<Option<[f64; 3]>> {
    let Some(surface) = surface.filter(|_| trim.dim == 2) else {
        return Ok(None);
    };
    if !bounded {
        return Ok(None);
    }
    let form_at = |uv: Point2| -> Result<Option<[f64; 3]>> {
        Ok(first_fundamental_form(k, surface, uv, true, true)?
            .filter(|efg| is_positive_definite(*efg)))
    };
    let mut form = match trim.evaluate_point(domain.evaluate(0.5)) {
        Ok(mid) => form_at(Point2::new(mid.x, mid.y))?,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => None,
    };
    if form.is_none() {
        let centre = match surface.natural_uv_domain_with_nurb(k) {
            Ok(d) => Some(d.evaluate(0.5, 0.5)),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => None,
        };
        if let Some(centre) = centre {
            form = form_at(centre)?;
        }
    }
    let Some(efg) = form else {
        return Ok(None);
    };
    let a = efg[0].sqrt();
    let b = efg[1] / a;
    let c = (efg[0] * efg[2] - efg[1] * efg[1]).sqrt() / a;
    Ok(Some([a, b, c]))
}

/// Not upstream: the cosine of the angle the image on `surface` of the UV trim `trim`
/// turns through at its parameter `param` ([`turn_on_surface`]). `None` where the trim cannot be
/// evaluated too.
///
/// # Errors
///
/// [`SolidError::Unported`] and cancellation.
fn trim_turn_on_surface(
    k: &Kernel,
    surface: &Surface,
    trim: &BSplineCurve,
    param: f64,
) -> Result<Option<f64>> {
    let side = |leaving: bool| -> Result<Option<[Vec3; 2]>> {
        let eval = ignored(trim.evaluate(param, 1, leaving, false))?;
        Ok(eval.and_then(|e| Some([*e.first()?, *e.get(1)?])))
    };
    let (Some(arriving), Some(leaving)) = (side(false)?, side(true)?) else {
        return Ok(None);
    };
    let uv = |v: Vec3| Vec2::new(v.x, v.y);
    turn_on_surface(
        k,
        surface,
        Point2::new(arriving[0].x, arriving[0].y),
        [uv(arriving[1]), uv(leaving[1])],
    )
}

/// Not upstream: the cosine of the angle between the images on `surface` of the UV tangents
/// `[arriving, leaving]` of a trim at `point`: each mapped by the surface's first derivatives
/// there, taken on the side its piece of the trim lies on (the arriving piece behind its tangent,
/// the leaving piece ahead of it). The sides differ only at a knot of the surface, where its
/// parameterisation may be only `C0`. `None` where the surface cannot be evaluated, an image
/// tangent vanishes or the image is not finite (the caller keeps the trim's own turn).
///
/// # Errors
///
/// [`SolidError::Unported`] and cancellation.
pub fn turn_on_surface(
    k: &Kernel,
    surface: &Surface,
    point: Point2,
    [arriving, leaving]: [Vec2; 2],
) -> Result<Option<f64>> {
    let image = |tangent: Vec2, ahead: bool| -> Result<Option<Vec3>> {
        // the span starting at the knot is ahead of a rising parameter
        let rising = |rate: f64| if ahead { rate >= 0.0 } else { rate < 0.0 };
        let derivatives =
            surface.evaluate_1st_derivatives(k, point, rising(tangent.x), rising(tangent.y));
        Ok(ignored(derivatives)?
            .and_then(|(_, du, dv)| (du * tangent.x + dv * tangent.y).unitize().ok()))
    };
    let (Some(arriving), Some(leaving)) = (image(arriving, false)?, image(leaving, true)?) else {
        return Ok(None);
    };
    // a non-finite image (a surface with a non-finite pole) decides nothing: the caller
    // keeps the turn it read in the parameters
    let turn = arriving.dot(leaving);
    Ok(turn.is_finite().then_some(turn))
}

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry8Part3: Sized {
    fn has_internal_pole(&self, k: &Kernel, tol: f64) -> Result<bool>;
    fn trim_metric_matrix(
        &self,
        k: &Kernel,
        trim_surface: Option<&Surface>,
    ) -> Result<Option<[f64; 3]>>;
    fn trim_has_internal_pole(
        &self,
        k: &Kernel,
        trim_surface: Option<&Surface>,
        tol: f64,
    ) -> Result<bool>;
    fn assert_valid(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
    ) -> Result<bool>;
    fn assert_valid_on(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool>;
    fn assert_valid_on_edge(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
        edge_ends: Option<&EdgeEnds>,
    ) -> Result<bool>;
    fn assert_valid_with(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        ovr: &DerivedOverrides<'_>,
    ) -> Result<bool>;
}

impl BSplineCurveInGeometry8Part3 for BSplineCurve {
    /// Whether some span has `degree + 1` coincident control points (within `tol`,
    /// `SM_ZONE_TOL_3D` when `tol <= 0`), mapping the whole span to one point
    /// (`HasInternalPole`). `false` without a NURB and for a degenerate curve.
    ///
    /// # Errors
    ///
    /// Those of the degeneracy test; `InvalidInput` for an unclamped knot vector
    /// (upstream reads outside the control points).
    fn has_internal_pole(&self, k: &Kernel, tol: f64) -> Result<bool> {
        let mut rtn = false;

        // no work - no BSplineCurve representation
        let Some(cur) = self.nurb.as_ref() else {
            return Ok(false);
        };

        // no work - degenerate curve
        if self.is_degenerate(k, tol, None)? {
            return Ok(false);
        }

        let degree = cur.degree();
        // knots that cannot be read show no pole (the fork, tangency-labs/smlib 8843967)
        let Some((unique_knots, mults)) = ignored(self.knots(None))? else {
            return Ok(false);
        };
        let mut knot_count = 0usize;

        // pick tolerance
        let tolerance = if tol > 0.0 { tol } else { ZONE_TOL_3D };
        let pw = cur.cpts();
        let cpt = |i: usize| {
            pw.get(i)
                .map(|&p| to_euclid(p))
                .ok_or_else(|| invalid(OP_POLE, "control point index out of range"))
        };

        // for every knot span - seek sets of coincident control points
        let mut ii = 0usize;
        while ii + 1 < unique_knots.len() && !rtn {
            knot_count += mults
                .get(ii)
                .copied()
                .ok_or_else(|| invalid(OP_POLE, "missing multiplicity"))?;

            // the 1st control point whose basis function is nonzero on the span
            let cp_index = knot_count
                .checked_sub(1 + degree)
                .ok_or_else(|| invalid(OP_POLE, "knot vector not clamped"))?;
            let pt = cpt(cp_index)?;

            let mut test = true;
            // for the next Degree number of neighbor control points
            let mut jj = 1usize;
            while jj <= degree && test {
                let pt_u = cpt(cp_index + jj)?;
                test &= pt.closer_than(tolerance, pt_u);
                jj += 1;
            }

            // remember when ivl is degenerate
            rtn |= test;
            ii += 1;
        }
        Ok(rtn)
    }

    /// The first-fundamental-form Cholesky factor `[a, b, c]` used to map a 2D UV trim's
    /// control points into lengths on `trim_surface` (`trim_metric`), or `None` when not a
    /// 2D trim on a surface with a valid metric.
    fn trim_metric_matrix(
        &self,
        k: &Kernel,
        trim_surface: Option<&Surface>,
    ) -> Result<Option<[f64; 3]>> {
        let interval = self.natural_interval();
        trim_metric(k, self, true, trim_surface, &interval)
    }

    /// Whether a 2D UV trim has `degree + 1` coincident control points within `tol` when
    /// mapped onto `trim_surface` via its first fundamental form (the same test as
    /// `SmBSplineCurve::Test #15` for trims).
    fn trim_has_internal_pole(
        &self,
        k: &Kernel,
        trim_surface: Option<&Surface>,
        tol: f64,
    ) -> Result<bool> {
        let pole_curve = self
            .trim_metric_matrix(k, trim_surface)?
            .and_then(|l| mapped_trim(self, l));
        pole_curve
            .as_ref()
            .unwrap_or(self)
            .has_internal_pole(k, tol)
    }

    /// The validity checks of the curve (`AssertValid`), reporting failures for `key`
    /// into `list`: the base curve checks (unless `level_given`), a NURB (test 0), end
    /// knot multiplicities `p + 1` (1), interior ones at most `p` (2), consistent knot
    /// and control point counts (16), coincident end control points (3, 4), and for a
    /// curve neither degenerate nor analytic: zero derivatives (5, 6) and kinks (7, 8)
    /// at interior knots of multiplicity `p`, vanishing first derivatives (11, 12),
    /// tiny radii of curvature (13, 14); then coincident interior control points (15).
    /// `true` when every check passes.
    ///
    /// # Errors
    ///
    /// Past the knot checks those of `SmCurve::GlobalPropertyAnalysis`. `k` gives the system zone tolerance of
    /// `SmTol::IsDegenerate(this)`.
    fn assert_valid(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
    ) -> Result<bool> {
        let is_degenerate = |tol: f64| self.is_degenerate(k, tol, None);
        self.assert_valid_with(
            k,
            list,
            level_given,
            key,
            &DerivedOverrides {
                degree: None,
                analytic: curve_is_analytic(self),
                bounded: curve_is_bounded(self),
                is_degenerate: &is_degenerate,
                trim_surface: None,
                edge_ends: None,
            },
        )
    }

    /// [`BSplineCurve::assert_valid`] of a UV trim on `trim_surface`, its face's
    /// surface: the first derivative (11), radius of curvature (13) and coincident
    /// control point (15) tests measure the trim on that surface (WR-560; test 11,
    /// tangency-labs/solidcraft#23062).
    ///
    /// # Errors
    ///
    /// As [`BSplineCurve::assert_valid`], and those of the surface's evaluations
    /// ([`SolidError::Unported`] only; a failed evaluation leaves the trim unmapped).
    fn assert_valid_on(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
    ) -> Result<bool> {
        self.assert_valid_on_edge(k, list, level_given, key, trim_surface, None)
    }

    /// [`BSplineCurve::assert_valid_on`] of the 3D curve or a UV trim of an edge whose
    /// ends are `edge_ends` (read for WR-668's zero-speed tangent ends; `None` for a
    /// curve on no edge).
    ///
    /// # Errors
    ///
    /// As [`BSplineCurve::assert_valid_on`].
    fn assert_valid_on_edge(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        trim_surface: Option<&Surface>,
        edge_ends: Option<&EdgeEnds>,
    ) -> Result<bool> {
        let is_degenerate = |tol: f64| self.is_degenerate(k, tol, None);
        self.assert_valid_with(
            k,
            list,
            level_given,
            key,
            &DerivedOverrides {
                degree: None,
                analytic: curve_is_analytic(self),
                bounded: curve_is_bounded(self),
                is_degenerate: &is_degenerate,
                trim_surface,
                edge_ends,
            },
        )
    }

    /// [`BSplineCurve::assert_valid`] run for a class derived from `SmBSplineCurve`
    /// (an ellipse, ...): the virtual methods `AssertValid` calls come from `ovr`.
    /// The caller makes a missing NURB first (`MakeNurb` is virtual).
    ///
    /// # Errors
    ///
    /// As [`BSplineCurve::assert_valid`].
    fn assert_valid_with(
        &self,
        k: &Kernel,
        list: Option<&mut AssertArray>,
        level_given: bool,
        key: ObjectKey,
        ovr: &DerivedOverrides<'_>,
    ) -> Result<bool> {
        let mut list = list;
        let mut rtn = true;

        // call the base class AssertValid
        rtn &= if level_given {
            true
        } else {
            curve_assert_valid(self, list.as_deref_mut(), key)?
        };

        // (MakeNurb cannot build a missing NURB for a plain B-spline)

        /*  0 */
        // check for nonNULL m_pNurb pointer
        rtn &= bool_report(&mut list, key, 0, self.nurb.is_some())?;
        let Some(cur) = self.nurb.as_ref() else {
            return Ok(rtn);
        };

        // Check knot vector
        let (knots, mults) = self.knots(None)?;
        let num_knots = knots.len();
        let mult = |i: usize| {
            mults
                .get(i)
                .copied()
                .ok_or_else(|| invalid(OP_ASSERT, "missing multiplicity"))
        };

        /*  1 */
        // check end knots for expected multiplicity count == Degree + 1
        let deg = match ovr.degree {
            Some(d) => d,
            None => self.degree()?,
        };
        let ends_ok = mult(0)? == deg + 1 && mult(num_knots.wrapping_sub(1))? == deg + 1;
        rtn &= bool_report(&mut list, key, 1, ends_ok)?;
        if !rtn {
            return Ok(rtn);
        }

        /*  2 */
        // check internal knots for multiplicty count limit <= Degree
        for idx in 1..num_knots.saturating_sub(1) {
            let ok = mult(idx)? <= deg;
            rtn &= bool_report(&mut list, key, 2, ok)?;
        }
        if !rtn {
            return Ok(rtn);
        }

        /* 16 */
        // check number of knots consistent with number of ControlPoints and degree
        let counts_ok = cur.m() + 1 == cur.n() + 1 + cur.degree() + 1;
        rtn &= bool_report(&mut list, key, 16, counts_ok)?;
        if !rtn {
            return Ok(rtn);
        }

        // check for coincident end control points when the curve is not degenerate
        let degenerate = tol_is_degenerate(k, ovr.is_degenerate)?;
        let pw = cur.cpts();
        let cpt = |i: usize| {
            pw.get(i)
                .copied()
                .ok_or_else(|| invalid(OP_ASSERT, "control point index out of range"))
        };
        if !degenerate {
            // for now - allow endPair ControlPoint coincidence, but output a warning

            // check for start ControlPoint coincidence
            let euclid = cpt(0)?.to_euclid();
            let start_scaled_zero = EFF_ZERO * (1.0 + euclid.max_dimension());
            let start_cpt_dist = dist_cpt_cpt(cpt(0)?, cpt(1)?);

            // not upstream (WR-668): not at a zero-speed tangent end, whose first two
            // control points coincide by construction (the fork's ecf1963)
            if is_zero_to_tol(start_cpt_dist, start_scaled_zero)
                && !is_zero_speed_tangent_end(self, 0, start_scaled_zero, ovr.edge_ends)?
            {
                /*  3 */
                let ok = !is_zero_to_tol(start_cpt_dist, start_scaled_zero);
                rtn &= report(
                    &mut list,
                    key,
                    3,
                    ok,
                    start_scaled_zero,
                    start_cpt_dist,
                    |_| {},
                )?;
            }

            // check for end ControlPoint coincidence
            let i_n = cur.n();
            let euclid = cpt(i_n)?.to_euclid();
            let end_scaled_zero = EFF_ZERO * (1.0 + euclid.max_dimension());
            let end_cpt_dist = dist_cpt_cpt(cpt(i_n.wrapping_sub(1))?, cpt(i_n)?);
            // not upstream (SCX catalogue 139): the end pair is tested and reported as the
            // start pair is, with the same zero-speed tangent end exemption. Upstream tested
            // and reported the start pair's values here, so coincident last control points
            // passed whenever the first two did not coincide.
            if is_zero_to_tol(end_cpt_dist, end_scaled_zero)
                && !is_zero_speed_tangent_end(self, 1, end_scaled_zero, ovr.edge_ends)?
            {
                /*  4 */
                let ok = !is_zero_to_tol(end_cpt_dist, end_scaled_zero);
                rtn &= report(&mut list, key, 4, ok, end_scaled_zero, end_cpt_dist, |_| {})?;
            }
        }

        // Check for kinks at internal knot multiplicities; skip kink and zero
        // internal 1st derivative checks for degenerate and analytic curves.
        let analytic = ovr.analytic;

        // for debug - data at failing tests
        let dim = self.dim;
        // closed-form lower bounds of this curve's speed and radius (#11574): a shortcut
        // that never changes a result, taken only with `Kernel::memoize_curve_caches`
        // (off, every search runs in full, to check that)
        let bounds = if k.memoize_curve_caches {
            span_bounds(cur)
        } else {
            None
        };
        // (#11574 for every degree) the enclosed bounds, asked only where the closed form
        // does not cover the curve and a search would otherwise run
        let enclosed = |c: &BSplineCurve, domain: &Extent1d, speed: f64, radius: f64| {
            if k.memoize_curve_caches {
                enclosed_bounds(c, domain, speed, radius)
            } else {
                None
            }
        };
        if !degenerate && !analytic {
            // for non degenerate curves
            let mut idx = 1usize;
            while idx < num_knots.saturating_sub(1) && rtn {
                let i = idx;
                idx += 1;

                // skip knots with low mults that guarantee C1 or better continuity
                if mult(i)? < deg {
                    continue;
                }

                // Lower interval evaluation (status ignored upstream; a failure fails
                // test 5/6, as the fork, tangency-labs/smlib 8843967)
                let param = knots.get(i).copied().unwrap_or(UNDEF_DOUBLE);
                let eval1 = ignored(self.evaluate(param, 1, false, false))?;
                let (v1_len, unit1) = match eval1 {
                    Some(v) => {
                        let dir = v.get(1).copied().unwrap_or(Vec3::UNDEF);
                        (dir.length(), dir.unitize().ok())
                    }
                    None => (UNDEF_DOUBLE, None),
                };
                let Some(u1) = unit1 else {
                    let test = if dim == 2 {
                        Some(5)
                    } else if dim == 3 {
                        Some(6)
                    } else {
                        None
                    };
                    if let Some(t) = test {
                        rtn &= report(&mut list, key, t, false, EFF_ZERO, UNDEF_DOUBLE, |r| {
                            r.set_owner_param(Point2::new(param, 0.0));
                            r.set_value(v1_len);
                        })?;
                    }
                    // skip further checks - only need to report the 1st problem
                    continue;
                };

                // upper interval eval
                let eval2 = ignored(self.evaluate(param, 1, true, false))?;
                let (v2_len, unit2) = match eval2 {
                    Some(v) => {
                        let dir = v.get(1).copied().unwrap_or(Vec3::UNDEF);
                        (dir.length(), dir.unitize().ok())
                    }
                    None => (UNDEF_DOUBLE, None),
                };
                let Some(u2) = unit2 else {
                    let test = if dim == 2 {
                        Some(5)
                    } else if dim == 3 {
                        Some(6)
                    } else {
                        None
                    };
                    if let Some(t) = test {
                        report(&mut list, key, t, false, EFF_ZERO, UNDEF_DOUBLE, |r| {
                            r.set_owner_param(Point2::new(param, 0.0));
                            r.set_value(v2_len);
                        })?;
                    }
                    rtn = false;
                    // skip further checks - only need to report the 1st problem
                    continue;
                };

                // Check the angle between the unitized 1st derivatives
                let mut dot = u1.dot(u2);

                // Not upstream: a UV trim turns a corner where it crosses a knot line
                // across which its face's surface is only C0 in its parameters, and its
                // image on the surface is smooth there. A trim's turn is a kink only
                // where its image turns: each tangent mapped by the surface's first
                // derivatives on the side its piece lies on (off such a line the two
                // sides are one, and the image turns as the trim does).
                if dot < COSINE_TOL && dim == 2 {
                    if let Some(surface) = ovr.trim_surface {
                        if let Some(on_surface) = trim_turn_on_surface(k, surface, self, param)? {
                            dot = on_surface;
                        }
                    }
                }

                // when angle between lower and upper ivl 1st Derivs is too big - not G1
                if dot < COSINE_TOL {
                    let max_sin_ang_rad_param = param;
                    let test = if dim == 2 {
                        Some(7)
                    } else if dim == 3 {
                        Some(8)
                    } else {
                        None
                    };
                    if let Some(t) = test {
                        let ok = dot > COSINE_TOL;
                        report(&mut list, key, t, ok, COSINE_TOL, dot, |r| {
                            r.set_owner_param(Point2::new(max_sin_ang_rad_param, 0.0));
                            r.set_value(dot);
                        })?;
                    }
                    rtn = false;
                    // (upstream continues: only the 1st problem is reported)
                }
            }

            // Check for nonregular curve: vanishing first derivative. Allow zero 1st
            // derivatives at the NaturalParameter ends of the curve.

            // Get a representive size (status ignored upstream; an unsized curve fails
            // test 11/12 and skips the derivative and radius analyses, as the fork,
            // tangency-labs/smlib 8843967)
            let domain = self.natural_interval();
            let bbox_opt = ignored(self.calculate_bounding_box(
                &domain,
                BoundingBoxRequest {
                    normal: true,
                    pseudo: false,
                    polar: false,
                },
            ))?
            .and_then(|b| b.normal);
            let sized = bbox_opt.is_some();
            rtn &= report(
                &mut list,
                key,
                if dim == 2 { 11 } else { 12 },
                sized,
                UNDEF_DOUBLE,
                UNDEF_DOUBLE,
                |_| {},
            )?;
            let size_xyz = bbox_opt.map_or(0.0, |b| b.size().length());
            let size_t = domain.length();

            // finite curves: proportional to the average curve speed; else absolute
            let bounded = ovr.bounded;
            let (tol, min_sep) = if bounded {
                bounded_scale(size_xyz, size_t)
            } else {
                (1e-03, 5.0)
            };

            // Not upstream (fork tangency-labs/smlib b4f8c57, WR-560): a UV trim's lengths
            // are those of its face's surface. The trim is mapped by the surface's first
            // fundamental form at its middle: test 13 runs on the mapped trim, and test 11
            // takes its tolerance on the surface from the mapped box (#23062). A mapped trim
            // that cannot be sized fails test 13 (reported there) and is not analysed.
            let mut has_metric = false;
            let mut mapped: Option<BSplineCurve> = None;
            let mut mapped_size: Option<f64> = None;
            if sized {
                if let Some(l) = trim_metric(k, self, bounded, ovr.trim_surface, &domain)? {
                    has_metric = true;
                    mapped = mapped_trim(self, l);
                    let mapped_box = match mapped.as_ref() {
                        Some(m) => ignored(m.calculate_bounding_box(
                            &domain,
                            BoundingBoxRequest {
                                normal: true,
                                pseudo: false,
                                polar: false,
                            },
                        ))?
                        .and_then(|b| b.normal),
                        None => None,
                    };
                    mapped_size = mapped_box.map(|b| b.size().length());
                }
            }
            // the search reports its own status (as the fork, tangency-labs/smlib
            // 8843967), so it always runs on a sized curve; a regular clamped degree-1
            // non-rational B-spline has constant speed >= tol on every span, so the
            // global search succeeds with no below-tolerance solution.
            let solutions = if sized {
                // Not upstream (#11574): a curve proved to move faster than `tol` everywhere
                // has no solution the test below could fail, so the search is not run
                let (first_derivs_ok, sols) = if bounds.is_some_and(|b| bound_clears(b.speed, tol))
                    || (bounds.is_none()
                        && enclosed(self, &domain, tol, 0.0)
                            .is_some_and(|b| bound_clears(b.speed, tol)))
                    || (k.memoize_curve_caches
                        && linear_bspline_min_speed(self, &domain)
                            .is_some_and(|s| bound_clears(s, tol)))
                {
                    (true, Vec::new())
                } else {
                    global_property_analysis(
                        k,
                        self,
                        &domain,
                        CurveProperty::MinimizeFirstDerivative,
                        min_sep,
                    )?
                };
                rtn &= report(
                    &mut list,
                    key,
                    if dim == 2 { 11 } else { 12 },
                    first_derivs_ok,
                    tol,
                    UNDEF_DOUBLE,
                    |_| {},
                )?;
                sols
            } else {
                Vec::new()
            };

            // Not upstream (#23062): a UV trim measured on its surface moves slowly only
            // where its image on the surface does. On a face whose parameters have very
            // different lengths on the surface, a trim running along the long one reads as
            // nearly stopped in (u, v) and is not. A solution below `tol` is passed over
            // only where the image's speed |d/dt S(c(t))| is proved by a rounded-interval
            // bound on its composed coefficients to be at least the tolerance on the
            // surface (the mapped box's, as test 13's) over the whole trim
            // ([`speed_clears_on_surface`]). The mapping only sizes that tolerance: whether
            // the trim is slow is decided on its image, never by the constant metric (exact
            // on a plane only). Anything the bound does not prove is reported as before.
            let surface_speed_tol = match (ovr.trim_surface, mapped_size) {
                (Some(surface), Some(size)) if dim == 2 => {
                    Some((surface, bounded_scale(size, size_t).0))
                }
                _ => None,
            };
            // the whole trim, certified once
            let mut speed_whole_clears: Option<bool> = None;

            // The solution value is not necessarily the length of the first
            // derivative, so evaluate it at the solution parameter.
            for start in &solutions {
                // solution parameter value
                let param = start.param(0)?;

                // skip solutions on the natural boundary ends - they are not a problem
                if domain
                    .is_value_on_boundary(param, EFF_ZERO * (1.0 + domain.length()))
                    .0
                {
                    continue;
                }

                // 1stDeriv magnitude
                let eval = ignored(self.evaluate(param, 1, false, false))?;
                let (evaluated, deriv_length) = match eval {
                    Some(pt_der) => (true, pt_der.get(1).copied().unwrap_or(Vec3::UNDEF).length()),
                    None => (false, UNDEF_DOUBLE),
                };

                // (above) a UV trim proved to move fast enough on its surface
                if evaluated && deriv_length < tol {
                    if let Some((surface, surface_tol)) = surface_speed_tol {
                        let clears = if let Some(c) = speed_whole_clears {
                            c
                        } else {
                            let c = speed_clears_on_surface(
                                k,
                                self,
                                surface,
                                domain.min(),
                                domain.max(),
                                surface_tol,
                            )?;
                            speed_whole_clears = Some(c);
                            c
                        };
                        if clears {
                            continue;
                        }
                    }
                }

                // check 1stDeriv > tolerance; a derivative that cannot be evaluated fails
                // too (the fork, tangency-labs/smlib 8843967)
                if !evaluated || deriv_length < tol {
                    let min_1st_deriv_param = param;
                    let test = if dim == 2 {
                        Some(11)
                    } else if dim == 3 {
                        Some(12)
                    } else {
                        None
                    };
                    if let Some(t) = test {
                        let ok = evaluated && deriv_length >= tol;
                        rtn &= report(&mut list, key, t, ok, tol, deriv_length, |r| {
                            r.set_owner_param(Point2::new(min_1st_deriv_param, 0.0));
                            r.set_value(deriv_length);
                        })?;
                    }
                    // only need to report one problem
                    break;
                }
            }

            // A radius is a length, so a short parameter span cannot raise its
            // threshold as it raises the speed threshold. For a UV trim, the
            // mapped box gives that length in model units (WR-560).
            let mut radius_tol = if bounded {
                bounded_radius_tol(size_xyz, size_t)
            } else {
                tol
            };
            let (mut radius_sized, mut radius_sep) = (sized, min_sep);
            if has_metric {
                radius_sized = mapped_size.is_some();
                rtn &= bool_report(&mut list, key, 13, radius_sized)?;
                if let Some(size) = mapped_size {
                    radius_tol = bounded_radius_tol(size, size_t);
                    radius_sep = bounded_scale(size, size_t).1;
                }
            }
            let copy_curve = mapped.as_ref().unwrap_or(self);

            // Another type of kink check: vanishing radius of curvature.
            let mut radii = false;
            // (the search reports its own status, as the fork, tangency-labs/smlib 8843967)
            let solutions = if radius_sized {
                // Not upstream (#11574): a curve proved to have no radius of curvature below
                // `radius_tol` has no solution the test below could fail
                let clears = k.memoize_curve_caches
                    && (copy_curve
                        .nurb
                        .as_ref()
                        .and_then(span_bounds)
                        .is_some_and(|b| bound_clears(b.radius, radius_tol))
                        || linear_bspline_min_speed(copy_curve, &domain).is_some()
                        || (copy_curve.nurb.as_ref().and_then(span_bounds).is_none()
                            && enclosed(copy_curve, &domain, 0.0, radius_tol)
                                .is_some_and(|b| bound_clears(b.radius, radius_tol))));
                let (radii_ok, sols) = if clears {
                    (true, Vec::new())
                } else {
                    global_property_analysis(
                        k,
                        copy_curve,
                        &domain,
                        CurveProperty::MinimizeRadiusOfCurvature,
                        radius_sep,
                    )?
                };
                // Not upstream (#29630): the control points' box is at least the curve's, so
                // a radius that clears its tolerance clears the curve's own. One that does
                // not is held to the curve's own size, which is the same however the curve
                // is written ([`curve_box_diagonal`]).
                if bounded && sols.iter().any(|s| s.solution_value < radius_tol) {
                    let control = if has_metric {
                        mapped_size.unwrap_or(size_xyz)
                    } else {
                        size_xyz
                    };
                    let size = curve_box_diagonal(copy_curve, &domain, control);
                    radius_tol = bounded_radius_tol(size, size_t);
                }
                radii = radii_ok;
                rtn &= report(
                    &mut list,
                    key,
                    if dim == 2 { 13 } else { 14 },
                    radii,
                    radius_tol,
                    UNDEF_DOUBLE,
                    |_| {},
                )?;
                if radii {
                    sols
                } else {
                    Vec::new()
                }
            } else {
                Vec::new()
            };

            // (upstream compares before setting the minimum radius, so the test never
            // fires; here it is read first: WR-382, tangency-labs/solidcore#475)
            //
            // Not upstream (fork tangency-labs/smlib ecf1963, WR-668): at a
            // zero-speed tangent end the radius vanishes as |t - t_end|. A solution below
            // the tolerance within the stretch where that growth puts it below is that
            // growth and is passed over; the first other solution is read instead.
            let mut stretch = [-1.0, -1.0];
            if radii {
                for (end, slot) in stretch.iter_mut().enumerate() {
                    let i = if end == 0 { 0 } else { cur.n() };
                    let end_cpt = cpt(i)?.to_euclid();
                    let scaled_zero = EFF_ZERO * (1.0 + end_cpt.max_dimension());
                    if is_zero_speed_tangent_end(self, end, scaled_zero, ovr.edge_ends)? {
                        if let Some(s) = zero_speed_radius_stretch(copy_curve, end, radius_tol)? {
                            // Preserve WR-668 for tangent supports: their endpoint
                            // stretch is the existing contract, including singular UV
                            // trims of tangent end ribs. Only the new planar-outline
                            // exemption needs the additional whole-stretch certificate.
                            let tangent = ovr
                                .edge_ends
                                .and_then(|edge| edge.faces_tangent.get(end))
                                .is_some_and(|t| matches!(t, Ok(true)));
                            let certified = tangent
                                || match ovr.trim_surface {
                                    Some(surface) => stretch_clears_on_surface(
                                        k, self, surface, &domain, end, s, radius_tol,
                                    )?,
                                    None => stretch_clears(
                                        k, copy_curve, None, &domain, end, s, radius_tol,
                                    )?,
                                };
                            if certified {
                                *slot = s;
                            }
                        }
                    }
                }
            }
            // Not upstream: a UV trim measured on its surface (WR-560) has a small
            // radius only where its image on the surface has one. The constant metric
            // of `trim_metric` is exact on a plane only: near a singular point of the
            // surface (a sphere's pole) it overstates the steps along the collapsing
            // direction, and the exact trim of a smooth curve passing near the pole
            // turns there through up to half a period over a few times the pole's
            // distance. A solution below the tolerance is passed over only where the
            // image on the surface is proved to have a radius of at least the tolerance
            // over the whole trim, its zero-speed end stretches to at least half the
            // growth line they stand for ([`radius_clears_on_surface`],
            // [`stretch_clears_on_surface`]). The bound covers the whole trim, not only
            // the solution's neighbourhood: the analysis finds solutions on the mapped
            // trim, and a corner that is sharp on the surface can read above the
            // tolerance mapped (where a step in u is shorter on the surface than at the
            // trim's middle) and be no solution at all.
            let on_surface = match (mapped.as_ref(), ovr.trim_surface) {
                (Some(_), Some(surface)) => Some(surface),
                _ => None,
            };
            let mut first = solutions.first();
            if stretch.iter().any(|&s| s >= 0.0) || on_surface.is_some() {
                first = None;
                let mut params = Vec::new();
                for s in &solutions {
                    params.push(s.param(0)?);
                }
                // the whole trim, certified once
                let mut whole_clears: Option<bool> = None;
                for (s, &p) in solutions.iter().zip(&params) {
                    let growth = (p - domain.min()).abs() <= stretch[0]
                        || (p - domain.max()).abs() <= stretch[1];
                    let smooth_on_surface = match on_surface {
                        Some(surface) if s.solution_value < radius_tol && !growth => {
                            if let Some(c) = whole_clears {
                                c
                            } else {
                                let lo = domain.min() + max2(stretch[0], 0.0);
                                let hi = domain.max() - max2(stretch[1], 0.0);
                                let mut c =
                                    radius_clears_on_surface(k, self, surface, lo, hi, radius_tol)?;
                                // the zero-speed stretches: on the surface, at least half
                                // the growth line they stand for
                                for (end, &len) in stretch.iter().enumerate() {
                                    if c && len >= 0.0 {
                                        c = stretch_clears_on_surface(
                                            k, self, surface, &domain, end, len, radius_tol,
                                        )?;
                                    }
                                }
                                whole_clears = Some(c);
                                c
                            }
                        }
                        _ => false,
                    };
                    if !(s.solution_value < radius_tol && (growth || smooth_on_surface)) {
                        first = Some(s);
                        break;
                    }
                }
            }
            let first_radius = first.map_or(BIG_DOUBLE, |s| s.solution_value);
            let min_radius = first_radius;
            if min_radius < radius_tol {
                let min_radius_param = match first {
                    Some(s) => s.param(0)?,
                    None => 0.0,
                };
                let test = if dim == 2 {
                    Some(13)
                } else if dim == 3 {
                    Some(14)
                } else {
                    None
                };
                if let Some(t) = test {
                    let ok = min_radius >= radius_tol;
                    report(&mut list, key, t, ok, radius_tol, min_radius, |r| {
                        r.set_owner_param(Point2::new(min_radius_param, 0.0));
                    })?;
                }
                rtn = false;
            }
        }

        /* 15 */
        // Are Curve Internal ControlPoints Coincident
        let pole_tol = ZONE_TOL_3D / 10.0;
        // Not upstream (fork tangency-labs/smlib 54ca3e0, WR-560): the tolerance is
        // a length, and a UV trim's control points are measured as lengths on its face's
        // surface, as the radius test above.
        let mut pole_curve: Option<BSplineCurve> = None;
        let interval = self.natural_interval();
        if let Some(l) = trim_metric(k, self, ovr.bounded, ovr.trim_surface, &interval)? {
            pole_curve = mapped_trim(self, l);
        }
        let has_internal_pole = pole_curve
            .as_ref()
            .unwrap_or(self)
            .has_internal_pole(k, pole_tol)?;
        rtn &= report(
            &mut list,
            key,
            15,
            !has_internal_pole,
            pole_tol,
            UNDEF_DOUBLE,
            |_| {},
        )?;

        Ok(rtn)
    }
}
