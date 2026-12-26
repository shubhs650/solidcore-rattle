// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::p2::*;
pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::p2::*;
use crate::methods::*;

use crate::curve::curve::p1::{SpanAccuracy, MAX_APPROX_SPANS};
use crate::curve::curve::p2::Curve as SmCurve;
use crate::curve::curve::p2::{
    add_to_curve, flush_crv, pop_stack, push_point, stack_look, CurveEvaluate, CurveKind,
};
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p4::is_degenerate_base;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::tangent_field::{CurveEnd as TangentFieldEnd, TangentDirType, TangentField};
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::acos;
use crate::geom::vector3d::Point3;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::math::{
    max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, BoundingBoxRequest, CanonicalData, ControlPointForm, KnotType,
};
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::crv_basic::Boundary;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_tool::p2::KnotMap;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::index::at;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, srf_power_basis_eval_derivs, MAX_DERIVATIVE, UNIT};
use crate::nurbs::srf_adv::p1::{create_skin_spine, SkinDerivs, SkinSpineOptions, SpineAlignment};
use crate::nurbs::srf_adv::p5::{
    create_skin_srf_boundary_continuity_mapped, BoundaryContinuity, SkinBoundaryOptions,
};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::extract_patch;
use crate::surface::surface::Surface as SmSurface;

use super::p1::{
    create_nlib_curve, create_nlib_surface, create_non_rational_curve_with_context, make_knots,
    COONS_FACE_BOTTOM, COONS_FACE_LEFT, COONS_FACE_RIGHT, COONS_FACE_TOP,
};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;

/// A tangent field seen as an `SmCurve` (its virtual `Evaluate`, `EvaluatePoint`,
/// `GetNaturalInterval` and `GetDim` as `SmCurve::ApproximateCurve` reaches them).
pub struct FieldCurve<'f, 'a>(&'f TangentField<'a, SmSurface>);

impl CurveEvaluate for FieldCurve<'_, '_> {
    fn dim(&self) -> u64 {
        // SmCrvOnSurf: always 3D
        3
    }

    fn natural_interval(&self) -> Extent1d {
        self.0.natural_interval()
    }

    fn evaluate(
        &self,
        k: &crate::kernel::Kernel,
        t: f64,
        num_derivs: usize,
        _from_left: bool,
        _non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        self.0.evaluate(k, t, num_derivs)
    }

    fn evaluate_point(&self, k: &crate::kernel::Kernel, t: f64) -> Result<Point3> {
        self.0.evaluate_point(k, t)
    }
}

/// `Evaluate(t, pv, 1, bFromLeft, bNonZeroTangents)` into a position/tangent pair.
fn field_eval2(
    k: &crate::kernel::Kernel,
    curve: &FieldCurve<'_, '_>,
    t: f64,
    from_left: bool,
) -> Result<[Vec3; 2]> {
    let v = curve.evaluate(k, t, 1, from_left, true)?;
    let mut out = [Vec3::UNDEF; 2];
    for (d, s) in out.iter_mut().zip(v) {
        *d = s;
    }
    Ok(out)
}

/// `sm_TestSpanAccuracy` on a tangent field (the body of
/// [`crate::curve::curve::p1::test_span_accuracy`], whose curve is the field).
fn field_span_accuracy(
    k: &crate::kernel::Kernel,
    curve: &FieldCurve<'_, '_>,
    last_t: f64,
    last_pv: [Point3; 2],
    curr_t: f64,
    curr_pv: [Point3; 2],
    approx_tol: f64,
    match_parameterization: bool,
) -> Result<SpanAccuracy> {
    // init output
    let mut out = SpanAccuracy {
        passes: false,
        max_dist: 0.0,
    };

    // locals
    let mut force_pass = false;
    let this_span = curr_t - last_t;
    let t_scale = 1.0 + curr_t.abs();
    let ivl = curve.natural_interval();
    let min_step = 1500.0;
    let mut num_test_points: u32 = 3;

    // when span is getting very small - just pass it
    if this_span < EFF_ZERO * t_scale {
        force_pass = true;
    }

    // Don't let the interval get too small
    if this_span < (ivl.length()) / min_step {
        force_pass = true;
    }

    // hermite cuve between interval end points
    let hermite = HermiteCurve::new(
        last_pv[0],
        last_pv[1] * this_span,
        curr_pv[0],
        curr_pv[1] * this_span,
        3,
    );
    let hermite_curve = SmCurve::from(hermite);

    if force_pass {
        // get a better error value if we're going to keep this step.
        num_test_points = 7;
    }

    for ii in 0..num_test_points {
        let normalized_param = (f64::from(ii) + 1.0) / (f64::from(num_test_points) + 1.0);
        let crv_param = last_t + normalized_param * this_span;

        // Evaluate the curve.  Then, if we're matching parameterization,
        // evaluate the Hermite curve at the same (relative) parameter,
        // else find the closest point on the Hermite curve.
        let crv_pnt = curve.evaluate_point(k, crv_param)?;

        let approx_dist = if match_parameterization {
            // Approx dist = DistanceBetween(Curve(param), Hermite(param))
            let herm_pnt = hermite.evaluate_point(normalized_param);
            herm_pnt.distance(crv_pnt)
        } else {
            // Approx dist = DistanceBetween(Curve(param), NearestPointOnHermite)
            let hermite_domain = Extent1d::from_min_max(0.0, 1.0);
            let r = hermite_curve.local_point_solve::<()>(
                k,
                &hermite_domain,
                SolverOperation::Minimize,
                crv_pnt,
                &PointSolveOptions::default(),
                normalized_param,
            );
            // save nearest distance (when drop point failed - load a big distance to
            // quit testing)
            match ignored(r)? {
                Some((true, sol)) => sol.start.solution_value,
                _ => 2.0 * approx_tol,
            }
        };

        // When ApproxDist is too big
        if approx_dist > approx_tol && !force_pass {
            // set output and quit testing
            out.passes = false;
            return Ok(out);
        }
        out.max_dist = max2(out.max_dist, approx_dist);
    }

    // when bForcePass == TRUE
    out.passes = true;
    Ok(out)
}

/// `SmCrvOnSurf::ApproximateCurve(ctx, knots, ang_tol, max_gap, curve, TRUE, FALSE,
/// FALSE)` on a new tangent field (inherited): its `GetOrCreateBSApproxPointer` with
/// the given breaks and `bMatchParam = FALSE` on an empty cache runs
/// `SmCurve::ApproximateCurve(ctx, breaks, tol, gap, approx, TRUE, FALSE, FALSE)` and
/// copies the result. The body is that of
/// [`crate::curve::curve::p1`]'s `Curve::approximate_curve_base` with the field as the
/// virtual curve (a tangent field is no B-spline, so neither the copy shortcut nor
/// the "input curve is better" copy applies).
fn approximate_tangent_field(
    k: &crate::kernel::Kernel,
    field: &TangentField<'_, SmSurface>,
    breaks: &[f64],
    approx_tol_3d: f64,
) -> Result<BSplineCurve> {
    let curve = FieldCurve(field);
    let create_analytics = true;
    let match_parameterization = false;

    // need 2 breakpoints to define the curve interval
    let [first, .., last] = *breaks else {
        return Err(SolidError::b_spline(
            OP_APPROX_FIELD,
            BSplineFailure::TooFewBreakpoints {
                given: breaks.len(),
            },
        ));
    };

    // low work - degenerate curves
    if is_degenerate_base(k, &curve, EFF_ZERO, None)? {
        let pnt = curve.evaluate_point(k, first)?;
        let degenerate = BSplineCurve::create_degenerate_curve(curve.dim(), pnt)?;
        let mut c = SmCurve::from(degenerate);
        let ivl = Extent1d::from_min_max(first, last);
        // (status ignored upstream; passed on as SmCurve::ApproximateCurve in the fork,
        // tangency-labs/smlib 8311f8e)
        c.edit_parameterization(k, &ivl)?;
        let CurveKind::BSpline(bs) = c.into_kind() else {
            return Err(SolidError::invalid_input(
                OP_APPROX_FIELD,
                "the approximation is not an SmBSplineCurve",
            ));
        };
        return Ok(bs.copy());
    }

    // locals
    let mut stack: Vec<f64> = Vec::with_capacity(256 * 4 * 2);
    let mut ctrl_poly: Vec<Point3> = Vec::with_capacity(256);
    let mut knots: Vec<f64> = Vec::with_capacity(256);
    let mut subdivisions = 0;

    // for every interval defined by input BreakParams array
    for w in breaks.windows(2) {
        let (Some(&a), Some(&b)) = (w.first(), w.get(1)) else {
            continue;
        };
        let mut last_t = a;
        let mut curr_t = b;

        // interval start position and tangent (Last)
        let mut last_pv = field_eval2(k, &curve, last_t, true)?; // NonZeroTangent values
        {
            // walk to a nonZero Tangent evaluation
            let mut step = 0.0001;
            while last_pv[1].length_squared() < EFF_ZERO_SQ * 100000.0 {
                let tmp = last_pv[0];
                last_pv = field_eval2(k, &curve, last_t + step * (curr_t - last_t), true)?;
                last_pv[0] = tmp;
                step *= 2.0;
                if step > 0.5 {
                    break;
                }
            }
        }

        // interval end position and tangent (Curr)
        let mut curr_pv = field_eval2(k, &curve, curr_t, false)?; // NonZeroTangent values
        {
            let mut step = 0.0001;
            while curr_pv[1].length_squared() < EFF_ZERO_SQ * 100000.0 {
                let tmp = curr_pv[0];
                curr_pv = field_eval2(k, &curve, curr_t - step * (curr_t - last_t), true)?;
                curr_pv[0] = tmp;
                step *= 2.0;
                if step > 0.5 {
                    break;
                }
            }
        }

        // Place Curr Point [param, posXYZ, tanXYZ] on sStack
        push_point(curr_t, curr_pv, &mut stack);

        // For each span subdivide until our approximating curve is accurate enough.
        while !stack.is_empty() {
            // get last point's param, pos, and tan from stack - leave stack unmodified
            (curr_t, curr_pv) = stack_look(&stack)?;

            // Test if HermiteSpan is within ApproxTol of thisCurve interval
            let acc = field_span_accuracy(
                k,
                &curve,
                last_t,
                last_pv,
                curr_t,
                curr_pv,
                approx_tol_3d,
                match_parameterization,
            )?;

            // When Span passes test (or If step size gets real small just accept it)
            if acc.passes || (last_t - curr_t).abs() < EFF_ZERO {
                // (not upstream) bound the growing curve: see MAX_APPROX_SPANS
                if knots.len() > MAX_APPROX_SPANS {
                    return Err(SolidError::invalid_input(
                        OP_APPROX_FIELD,
                        "approximation needs more than MAX_APPROX_SPANS spans",
                    ));
                }

                // Append Hermite interval to end of growing piecewise cubic bezier
                add_to_curve(last_pv, curr_pv, last_t, curr_t, &mut ctrl_poly, &mut knots)?;

                // for next iteration - move Curr param, pos, and tan to Last
                last_t = curr_t;
                last_pv = curr_pv;

                // for next iteration - pop stack
                pop_stack(&mut stack)?;
            } else {
                if subdivisions >= MAX_APPROXIMATION_SUBDIVISIONS {
                    return Err(SolidError::b_spline(
                        OP_APPROX_FIELD,
                        BSplineFailure::SubdivisionCap {
                            limit: MAX_APPROXIMATION_SUBDIVISIONS,
                        },
                    ));
                }
                subdivisions += 1;

                // get param mid point and associated curve pos and tan
                let mid_t = (last_t + curr_t) / 2.0;
                if !mid_t.is_finite() || mid_t == last_t || mid_t == curr_t {
                    return Err(SolidError::b_spline(
                        OP_APPROX_FIELD,
                        BSplineFailure::IntervalNotSplittable {
                            lo: last_t,
                            hi: curr_t,
                        },
                    ));
                }
                let mid_pv = field_eval2(k, &curve, mid_t, true)?; // NonZeroTangent values
                curr_t = mid_t;
                curr_pv = mid_pv;

                // push midPoint onto stach
                push_point(curr_t, curr_pv, &mut stack);
            }
        }
    }

    // create pBSC curve from control polygon
    let bsc = flush_crv(approx_tol_3d, &mut ctrl_poly, &mut knots, create_analytics)?.ok_or(
        SolidError::invalid_input(OP_APPROX_FIELD, "no approximating curve built"),
    )?;

    // pBSCurve->Copy(crContext, rpNewBSplineCurve)
    Ok(bsc.copy())
}

/// `SmTangentField::Create(ctx, tol, boundary, uv, surface, start, t0, SAME, end, t1,
/// SAME)` followed by its `ApproximateCurve` over the knots of `boundary`: the
/// cross-tangent curve of `boundary` on `surface`.
pub fn tangent_field_curve(
    k: &crate::kernel::Kernel,
    tol: f64,
    boundary: &BSplineCurve,
    uv_curve: &BSplineCurve,
    surface: &SmSurface,
    (start, start_param): (&BSplineCurve, f64),
    (end, end_param): (&BSplineCurve, f64),
    ang_tol: f64,
) -> Result<BSplineCurve> {
    let base_3d = as_sm_curve(boundary);
    let base_uv = as_sm_curve(uv_curve);
    let start_crv = as_sm_curve(start);
    let end_crv = as_sm_curve(end);
    let field = TangentField::create(
        k,
        tol,
        &base_3d,
        &base_uv,
        surface,
        TangentFieldEnd {
            curve: &start_crv,
            param: start_param,
            opposite: false,
        },
        TangentFieldEnd {
            curve: &end_crv,
            param: end_param,
            opposite: false,
        },
    )?;

    // build an approximate piecewise hermite curve to the crossTangent curve
    let knots = unique_knots(boundary);
    approximate_tangent_field(k, &field, &knots, ang_tol)
}

/// `new SmTangentField(uv, surface, SM_INTERPOLATE_DIR, start, end)` followed by its
/// `ApproximateCurve(knots, ang_tol, ..)`.
fn interpolated_tangent_field_curve(
    k: &crate::kernel::Kernel,
    uv_curve: &BSplineCurve,
    surface: &SmSurface,
    start: Vec3,
    end: Vec3,
    knots: &[f64],
    ang_tol: f64,
) -> Result<BSplineCurve> {
    let base_uv = as_sm_curve(uv_curve);
    let field = TangentField::new(
        k,
        &base_uv,
        surface,
        TangentDirType::Interpolate,
        start,
        end,
        None,
    )?;
    approximate_tangent_field(k, &field, knots, ang_tol)
}

/// `SmSurface::EvaluateNormal(uv, TRUE, TRUE, normal)`.
fn evaluate_normal(k: &crate::kernel::Kernel, surface: &SmSurface, uv: Point2) -> Result<Vec3> {
    surface.evaluate_normal(k, uv, Side::Left, Side::Left)
}

/// `SmSurface::EvaluateNormalSection(uv, TRUE, TRUE, direction, ..)`: the cross
/// tangent (the unit projection of `direction` into the tangent plane).
fn evaluate_normal_section(
    k: &crate::kernel::Kernel,
    surface: &SmSurface,
    uv: Point2,
    dir: Vec3,
) -> Result<Vec3> {
    Ok(surface
        .evaluate_normal_section(k, uv, Side::Left, Side::Left, dir)?
        .tangent)
}

/// `SmSurface::Evaluate1stDerivatives(uv, TRUE, TRUE, ..)`: `(Su, Sv)`.
fn evaluate_1st_derivatives(
    k: &crate::kernel::Kernel,
    surface: &SmSurface,
    uv: Point2,
) -> Result<(Vec3, Vec3)> {
    let (_, du, dv) = crate::surface::surface::p1::evaluate_1st_derivatives(
        k,
        surface,
        uv,
        Side::Left,
        Side::Left,
    )?;
    Ok((du, dv))
}

// ---- the fork's Coons patch tangency (tangency-labs/smlib@cae8618) ----------------------

/// The fork's `sm_CoonsSideNormal`: the unit normal of `surface` along a Coons patch's
/// side, at patch parameter `s` along that side (`patch_ivl`: the side's interval in
/// the patch's parameters), found through the side's UV curve.
fn coons_side_normal(
    k: &crate::kernel::Kernel,
    uv_curve: &BSplineCurve,
    surface: &SmSurface,
    patch_ivl: &Extent1d,
    s: f64,
) -> Result<Vec3> {
    let ivl = uv_curve.natural_interval();
    let t = ivl.evaluate((s - patch_ivl.min()) / patch_ivl.length());
    let uv = uv_curve.evaluate_point(t)?;
    evaluate_normal(k, surface, Point2::new(uv.x, uv.y))
}

/// The unit normal of `surface` at its point nearest `point`, a point of a Coons patch's
/// side, searched from the side's UV curve at patch parameter `s` (as
/// [`coons_side_normal`]).
///
/// Not the fork, which takes the normal at the UV curve's point itself. A side's 3D
/// curve and its UV curve's image need not coincide: the loop curves of the generated
/// corner cases leave their neighbours by up to a tenth of the patch's size (analytic064:
/// 428 off a torus of minor radius 1223 at mid-side), so the UV curve's point is another
/// place on the neighbour, and its normal differs from the neighbour's at the side by up
/// to the gap times the neighbour's curvature (0.2 radians there). G1 with the
/// neighbour is the angle at the side's own point, so that is what is measured.
///
/// Gauss-Newton on `|S(uv) - point|^2` from the UV curve's point: each step solves the
/// normal equations of the first derivatives, and the search stops when a step moves the
/// surface point by at most `EFF_ZERO` of the point's size. `None` where the search
/// finds no nearest point: an evaluation fails, the derivatives are (near) parallel, a
/// step is not finite, or 64 steps do not settle; the station is then left out rather
/// than measured against a normal at another point.
fn coons_side_normal_nearest(
    k: &crate::kernel::Kernel,
    uv_curve: &BSplineCurve,
    surface: &SmSurface,
    patch_ivl: &Extent1d,
    s: f64,
    point: Point3,
) -> Result<Option<Vec3>> {
    let ivl = uv_curve.natural_interval();
    let t = ivl.evaluate((s - patch_ivl.min()) / patch_ivl.length());
    let start = uv_curve.evaluate_point(t)?;
    let mut uv = Point2::new(start.x, start.y);
    let size = point.length().max(1.0);
    for _ in 0..64 {
        let Ok((at, su, sv)) = crate::surface::surface::p1::evaluate_1st_derivatives(
            k,
            surface,
            uv,
            Side::Left,
            Side::Left,
        ) else {
            return Ok(None);
        };
        let r = point - at;
        let (a11, a12, a22) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let (b1, b2) = (su.dot(r), sv.dot(r));
        let det = a11 * a22 - a12 * a12;
        if det.is_nan() || det <= EFF_ZERO_SQ * a11 * a22 {
            return Ok(None);
        }
        let du = (a22 * b1 - a12 * b2) / det;
        let dv = (a11 * b2 - a12 * b1) / det;
        let next = Point2::new(uv.x + du, uv.y + dv);
        if !(next.x.is_finite() && next.y.is_finite()) {
            return Ok(None);
        }
        uv = next;
        if (su * du + sv * dv).length() <= EFF_ZERO * size {
            return evaluate_normal(k, surface, uv).map(Some);
        }
    }
    Ok(None)
}

/// The [`CoonsSideFrames`] of the unrefined `patch`: at each common station the patch's
/// side point and the neighbour's normal nearest it ([`coons_side_normal_nearest`], not
/// the fork's normal at the UV curve's point). A station where the neighbour has no
/// nearest point, or its normal fails to evaluate, has no frame and certifies nothing.
/// Corner stations go at the corners the loop fixes ([`coons_fixed_corners`]).
pub fn coons_side_frames(
    k: &crate::kernel::Kernel,
    patch: &BSplineSurface,
    uv_curves: &[Option<BSplineCurve>],
    surfaces: &[Option<&SmSurface>],
) -> Result<CoonsSideFrames> {
    coons_side_frames_at(k, patch, uv_curves, surfaces, |ii| {
        coons_fixed_corners(surfaces, ii)
    })
}

/// [`coons_side_frames`] with corner stations at the ends `corners(side)` (start, end)
/// marks.
pub fn coons_side_frames_at(
    k: &crate::kernel::Kernel,
    patch: &BSplineSurface,
    uv_curves: &[Option<BSplineCurve>],
    surfaces: &[Option<&SmSurface>],
    corners: impl Fn(usize) -> [bool; 2],
) -> Result<CoonsSideFrames> {
    let mut sides: [Option<Vec<CoonsSideFrame>>; 4] = [None, None, None, None];
    let domain = patch.natural_uv_domain();
    let su = Extent1d::from_min_max(domain.min.x, domain.max.x);
    let sv = Extent1d::from_min_max(domain.min.y, domain.max.y);
    for (ii, slot) in sides.iter_mut().enumerate() {
        let Some((uv_curve, surface)) = coons_side(uv_curves, surfaces, ii) else {
            continue;
        };
        let along_u = ii == BOT || ii == TOP;
        let along = if along_u { &su } else { &sv };
        let dir = if along_u {
            SurfParamType::U
        } else {
            SurfParamType::V
        };
        let mut frames = Vec::new();
        for s in coons_common_stations(patch, dir, along, corners(ii)) {
            let uv = coons_station_uv(ii, s, &su, &sv);
            // only the point is used: no tangent repair, which can fail where a
            // derivative of the patch vanishes though the station is valid
            let side_point = patch
                .evaluate(uv, 1, 1, coons_station_flags(uv, &su, &sv))?
                .first()
                .and_then(|row| row.first())
                .copied()
                .ok_or_else(|| {
                    SolidError::b_spline(
                        OP_CORNER,
                        BSplineFailure::Defect {
                            why: SHORT_SURFACE_EVALUATION,
                        },
                    )
                })?;
            let normal = ignored(coons_side_normal_nearest(
                k, uv_curve, surface, along, s, side_point,
            ))?
            .flatten();
            frames.push((s, normal.map(|n| (side_point, n))));
        }
        *slot = Some(frames);
    }
    Ok(CoonsSideFrames { sides })
}

/// The fork's `sm_ProjectCoonsSideRows`: each control point next to a side of a Coons
/// patch moved, by the least distance, into the tangent plane of that side's surface at
/// the point's Greville station along the side; a point next to two sides (at a
/// corner) onto the mean of their planes. Needs at least 5 control points each way, so
/// that no point is next to two opposite sides. Every plane is read from the unmoved
/// net before any point is written.
///
/// Not the fork's (WR-613): `face_sides` marks the sides on a face of the body (bit
/// `i` for side `i`: left, bottom, right, top), as `CreateCornerBlend`'s `lFaceSides`.
/// A point next to exactly one marked side and one unmarked side goes into the marked
/// side's plane alone, as the Coons corner twist there is the unmarked side's: the patch
/// keeps its tangency to the body's face exactly and the blend side takes the miss. On
/// the mean plane the point stood off the face's tangent plane by half the two planes'
/// separation there, so a patch along a plane face crossed it.
pub fn project_coons_side_rows(
    k: &crate::kernel::Kernel,
    patch: &mut BSplineSurface,
    uv_curves: &[Option<BSplineCurve>],
    surfaces: &[Option<&SmSurface>],
    face_sides: u32,
) -> Result<()> {
    const OP: &str = OP_CORNER;
    let nu = patch.number_control_points(SurfParamType::U);
    let nv = patch.number_control_points(SurfParamType::V);
    let pu = patch.degree(SurfParamType::U);
    let pv = patch.degree(SurfParamType::V);
    if nu < 5 || nv < 5 || pu < 1 || pv < 1 {
        return Err(SolidError::b_spline(
            OP,
            BSplineFailure::PatchTooCoarse {
                u_count: nu,
                v_count: nv,
                u_degree: pu,
                v_degree: pv,
            },
        ));
    }
    let nurb = patch
        .gw_nurb()
        .ok_or_else(|| SolidError::b_spline(OP, BSplineFailure::NoNurbsForm))?;
    let (ku, kv) = (nurb.u_knots().to_vec(), nurb.v_knots().to_vec());
    // (counts that agree give each direction at least degree + 6 knots)
    let (true, Some(&ku_first), Some(&ku_last), Some(&kv_first), Some(&kv_last)) = (
        ku.len() == nu + pu + 1 && kv.len() == nv + pv + 1,
        ku.first(),
        ku.last(),
        kv.first(),
        kv.last(),
    ) else {
        return Err(SolidError::b_spline(
            OP,
            BSplineFailure::Defect {
                why: "the corner patch's knot, control point and degree counts do not agree, \
                      and the NURBS form the patch holds is built only with counts that do",
            },
        ));
    };
    let su = Extent1d::from_min_max(ku_first, ku_last);
    let sv = Extent1d::from_min_max(kv_first, kv_last);

    // the Greville station of control point `index` in one direction
    let greville = |knots: &[f64], degree: usize, index: usize| -> Result<f64> {
        let mut sum = 0.0;
        for kk in 1..=degree {
            sum += at(knots, index + kk, OP)?;
        }
        Ok(sum / degree as f64)
    };

    let mut moved: Vec<(usize, usize, Point3)> = Vec::new();
    for i in 1..nu - 1 {
        for j in 1..nv - 1 {
            // the sides this control point is next to: (side, anchor u, anchor v)
            let mut sides: Vec<(usize, usize, usize)> = Vec::with_capacity(2);
            if i == 1 {
                sides.push((LEFT, 0, j));
            }
            if i == nu - 2 {
                sides.push((RIGHT, nu - 1, j));
            }
            if j == 1 {
                sides.push((BOT, i, 0));
            }
            if j == nv - 2 && sides.len() < 2 {
                sides.push((TOP, i, nv - 1));
            }
            if sides.is_empty() {
                continue;
            }

            let (mut pnt, _) = patch.control_point(ControlPointForm::NonRational, i, j)?;

            // each side's plane: unit normal, the signed distance of pnt from it, and
            // whether the side is on a face of the body
            let mut planes: Vec<(Vec3, f64, bool)> = Vec::with_capacity(2);
            for &(side, anchor_u, anchor_v) in &sides {
                let Some((uv_curve, surface)) = coons_side(uv_curves, surfaces, side) else {
                    continue;
                };
                let along_u = side == BOT || side == TOP;
                let s = if along_u {
                    greville(&ku, pu, i)?
                } else {
                    greville(&kv, pv, j)?
                };
                let (anchor, _) =
                    patch.control_point(ControlPointForm::NonRational, anchor_u, anchor_v)?;
                let normal =
                    coons_side_normal(k, uv_curve, surface, if along_u { &su } else { &sv }, s)?;
                let on_face = u32::try_from(side)
                    .ok()
                    .and_then(|side| 1u32.checked_shl(side))
                    .is_some_and(|bit| face_sides & bit != 0);
                planes.push((normal, normal.dot(pnt - anchor), on_face));
            }
            match planes.as_slice() {
                [] => continue,
                // next to one side, or to a face side and a blend side: into the (face)
                // side's plane
                [(normal, dist, _)]
                | [(normal, dist, true), (_, _, false), ..]
                | [(_, _, false), (normal, dist, true), ..] => pnt -= *normal * *dist,
                [(normal0, dist0, _), (normal1, dist1, _), ..] => {
                    // next to two sides at a corner: both planes are near the corner's
                    // tangent plane, their line far off; onto their mean plane, which
                    // leaves each a second-order miss
                    let mean = if normal0.dot(*normal1) < 0.0 {
                        *normal0 - *normal1
                    } else {
                        *normal0 + *normal1
                    };
                    let Ok(mean) = mean.unitize() else {
                        continue;
                    };
                    let anchor0 = pnt - *normal0 * *dist0;
                    let anchor1 = pnt - *normal1 * *dist1;
                    let dist = 0.5 * (mean.dot(pnt - anchor0) + mean.dot(pnt - anchor1));
                    pnt -= mean * dist;
                }
            }
            moved.push((i, j, pnt));
        }
    }

    // write the moved points once every plane was read from the unmoved net
    for (i, j, pnt) in moved {
        patch.set_control_point(ControlPointForm::NonRational, i, j, pnt, 1.0)?;
    }
    Ok(())
}

/// The fork's `sm_MakeCoonsPatchTangentToSides`: a Coons corner patch tangent to the
/// surfaces along its sides, to within `SM_CONTINUITY_ANGLE` (or `tangency_tol_radians`
/// where smaller). A bicubic Coons patch meets its cross-boundary derivative curves
/// only where their twists agree at the corners; where two rounds of different
/// curvature meet, `sm_CreateCoonsSrf` takes the mean twist and the patch leaves both
/// rounds at an angle. A copy of the patch is refined to 8, 16, 32 and 64 spans each
/// way and the control points next to each side moved into the side's tangent planes,
/// until every side reads within tolerance. Returns the last copy taken, `None` when
/// `patch` is rational, within tolerance already, or no copy is taken.
///
/// Not the fork: the fork takes a copy when its largest angle (over all sides, each
/// copy at its own stations) is strictly smaller than the held one's. Refinement leaves
/// the corner normals where they are (they are set by the shared loop curves), so where
/// the largest angle sits at a corner every copy reads the same angle up to rounding,
/// and the fork's choice was decided by about `1e-14` of it (WR-713: analytic028 kept
/// the bare bicubic patch). Here every candidate is measured at the same stations
/// ([`coons_common_stations`]) with a rounding bound at each ([`coons_side_angle`]), and
/// is taken only where it is shown no worse, side by side, than the bare patch and
/// every copy taken before it ([`SideAngle::no_worse_than`]): on each side its largest
/// angle's enclosure must lie below the held copy's lower end plus [`COONS_RESOLUTION`],
/// over the stations the held copy certifies. So
/// - a tie within the resolution goes to the finer copy, the refinement's intent;
/// - a side certainly worse vetoes the copy even where the largest angle over all sides
///   (at the stations the held copy certifies) improves (WR-713: `vase_rev_corner_blend_3`'s bottom side, 1.3896 radians on the
///   bare patch against 1.5708 on every refined copy), save one exchange: a side
///   certainly worse by at most the resolution does not veto a copy whose largest angle
///   at the stations the held copy certifies is certainly lower by more than the
///   resolution (`blend_crossing`'s
///   crease corner: 29 degrees off on the bare patch, 0.4 on its refined copies, which
///   give up 0.4 degrees along a side the bare patch fits exactly);
/// - a comparison the bounds leave undecided, or a station the held copy certifies and
///   the candidate does not, does not take the copy (WR-713: `Endcap_corner_blend_3`,
///   whose sides read to a radian next to its collapsed corners);
/// - comparing with every held copy, not only the last, keeps a chain of ties from
///   drifting: the copy returned is within the resolution of the bare patch on every
///   side.
///
/// G1 is undefined where the normal is, so only certified stations count, and no corner
/// stations are placed next to a collapsed corner ([`coons_corner_stations`]). The choice
/// depends only on the computed values, so it is deterministic.
pub fn make_coons_patch_tangent_to_sides(
    k: &crate::kernel::Kernel,
    patch: &BSplineSurface,
    uv_curves: &[Option<BSplineCurve>],
    surfaces: &[Option<&SmSurface>],
    tangency_tol_radians: f64,
) -> Result<Option<BSplineSurface>> {
    if patch.is_rational() {
        return Ok(None);
    }
    // a seam SMLib calls tangent (SmEdgeuse::IsTangentSector) is within
    // SM_CONTINUITY_ANGLE
    let mut target = ANG_TOL_DEG * (PI / 180.0);
    if tangency_tol_radians < target {
        target = tangency_tol_radians;
    }
    let logging = k
        .coons_tangency_log
        .try_borrow()
        .is_ok_and(|log| log.is_some());
    let mut candidates: Vec<CoonsCandidateLog> = Vec::new();
    let mut chosen = None;
    let record = |spans: usize, attempt: &BSplineSurface, stations| CoonsCandidateLog {
        spans,
        patch: attempt.clone(),
        stations,
    };
    let frames = coons_side_frames(k, patch, uv_curves, surfaces)?;
    let mut stations = Vec::new();
    let bare = coons_side_angle(patch, &frames, logging.then_some(&mut stations))?;
    if logging {
        candidates.push(record(0, patch, std::mem::take(&mut stations)));
    }
    // the bare patch and every copy taken, each a bar the next candidate must clear
    let mut held: Vec<SideAngle> = vec![bare];
    let mut best = None;
    for spans in COONS_REFINEMENTS {
        let above = held
            .last()
            .and_then(SideAngle::sup)
            .is_some_and(|sup| sup > target);
        if !above {
            break;
        }
        let mut attempt = patch.clone();
        refine_to_spans(&mut attempt, SurfParamType::U, spans)?;
        refine_to_spans(&mut attempt, SurfParamType::V, spans)?;
        project_coons_side_rows(k, &mut attempt, uv_curves, surfaces, 0)?;
        let angle = coons_side_angle(&attempt, &frames, logging.then_some(&mut stations))?;
        if logging {
            candidates.push(record(spans, &attempt, std::mem::take(&mut stations)));
        }
        if coons_takes(&held, &angle) {
            held.push(angle);
            best = Some(attempt);
            chosen = logging.then(|| candidates.len().saturating_sub(1));
        }
    }
    if logging {
        if let Ok(mut log) = k.coons_tangency_log.try_borrow_mut() {
            if let Some(log) = log.as_mut() {
                log.push(CoonsTangencyLog {
                    target,
                    resolution: COONS_RESOLUTION,
                    candidates,
                    chosen,
                });
            }
        }
    }
    Ok(best)
}

// ---- CreateCornerBlend: n curves --------------------------------------------------------

/// The n-sided branch of `CreateCornerBlend`.
pub fn corner_blend_n(
    k: &crate::kernel::Kernel,
    mut boundaries: Vec<BSplineCurve>,
    mut uv_crvs: Vec<Option<BSplineCurve>>,
    curve_orients: &[OrientType],
    surfaces: &[Option<&SmSurface>],
    approx_tol: f64,
    tangency_tol_radians: f64,
) -> Result<Vec<BSplineSurface>> {
    const OP: &str = OP_CORNER;
    let missing = || SolidError::invalid_input(OP, "missing UV curve or surface");
    let oob = || SolidError::invalid_input(OP, "curve index out of range");
    let mut negate_curr_normal = false;
    let mut negate_tan_curves: Option<bool> = None; // UNSURE

    // for every boundary - make all curves SM_OT_SAME
    for (ii, &orient) in curve_orients.iter().enumerate() {
        if orient == OrientType::Opposite {
            let b = boundaries.get_mut(ii).ok_or_else(oob)?;
            let ivl1 = b.natural_interval();
            b.reverse_parameterization(&ivl1)?;

            if let Some(uv) = uv_crvs.get_mut(ii).and_then(Option::as_mut) {
                let ivl2 = uv.natural_interval();
                uv.reverse_parameterization(&ivl2)?;
            }
        }
    }

    // Now Create CrossTangent Curves
    let cnt = boundaries.len();
    let mut tan_curves: Vec<BSplineCurve> = Vec::with_capacity(cnt);
    for ii in 0..cnt {
        let prev_i = if ii == 0 { cnt - 1 } else { ii - 1 };
        let next_i = if ii == cnt - 1 { 0 } else { ii + 1 };

        let curr = boundaries.get(ii).ok_or_else(oob)?;
        let prev = boundaries.get(prev_i).ok_or_else(oob)?;
        let next = boundaries.get(next_i).ok_or_else(oob)?;

        let uv_of = |i: usize| uv_crvs.get(i).and_then(Option::as_ref).ok_or_else(missing);
        let srf_of = |i: usize| -> Result<&SmSurface> { at(surfaces, i, OP)?.ok_or_else(missing) };
        let curr_uv = uv_of(ii)?;
        let prev_uv = uv_of(prev_i)?;
        let next_uv = uv_of(next_i)?;
        let curr_srf = srf_of(ii)?;
        let prev_srf = srf_of(prev_i)?;
        let next_srf = srf_of(next_i)?;

        let prev_end_param = prev_uv.natural_interval().max();
        let curr_start_param = curr_uv.natural_interval().min();
        let curr_end_param = curr_uv.natural_interval().max();
        let next_start_param = next_uv.natural_interval().min();

        // 3d Boundary end Curve Points and tangents (statuses ignored upstream)
        let undef = || vec![Vec3::UNDEF; 2];
        let prev_end_pv = prev
            .evaluate(prev_end_param, 1, true, false)
            .unwrap_or_else(|_| undef());
        let curr_start_pv = curr
            .evaluate(curr_start_param, 1, true, false)
            .unwrap_or_else(|_| undef());
        let curr_end_pv = curr
            .evaluate(curr_end_param, 1, true, false)
            .unwrap_or_else(|_| undef());
        let next_start_pv = next
            .evaluate(next_start_param, 1, true, false)
            .unwrap_or_else(|_| undef());

        // 2d Boundary end UV Points
        let uv2 = |c: &BSplineCurve, t: f64| {
            let p = c.evaluate_point(t).unwrap_or(Vec3::UNDEF);
            Point2::new(p.x, p.y)
        };
        let prev_end_uv = uv2(prev_uv, prev_end_param);
        let curr_start_uv = uv2(curr_uv, curr_start_param);
        let curr_end_uv = uv2(curr_uv, curr_end_param);
        let next_start_uv = uv2(next_uv, next_start_param);

        // Surface Normals at boundary endPoints
        let mut prev_end_normal = evaluate_normal(k, prev_srf, prev_end_uv)?;
        let mut curr_start_normal = evaluate_normal(k, curr_srf, curr_start_uv)?;
        let mut curr_end_normal = evaluate_normal(k, curr_srf, curr_end_uv)?;
        let mut next_start_normal = evaluate_normal(k, next_srf, next_start_uv)?;

        // compare the neighbor and current surface normal directions
        let prev_dot_curr_normal = prev_end_normal.dot(curr_start_normal);
        let next_dot_curr_normal = next_start_normal.dot(curr_end_normal);

        // remember the neighbor to curr normal relationships
        let prev_normal_same = prev_dot_curr_normal > 0.0;
        let next_normal_same = next_dot_curr_normal > 0.0;

        // flip surface normals as needed
        if (negate_curr_normal && prev_normal_same) || (!negate_curr_normal && !prev_normal_same) {
            prev_end_normal = -prev_end_normal;
        }
        if negate_curr_normal {
            curr_start_normal = -curr_start_normal;
        }
        if negate_curr_normal {
            curr_end_normal = -curr_end_normal;
        }
        if (negate_curr_normal && next_normal_same) || (!negate_curr_normal && !next_normal_same) {
            next_start_normal = -next_start_normal;
        }

        // get ready for next iteration
        negate_curr_normal =
            (negate_curr_normal && next_normal_same) || (!negate_curr_normal && !next_normal_same);

        let pv1 = |pv: &[Vec3]| pv.get(1).copied().unwrap_or(Vec3::UNDEF);
        let pv0 = |pv: &[Vec3]| pv.first().copied().unwrap_or(Vec3::UNDEF);

        // Let CrossVec be the direction out of the new patch
        let prev_end_cross_vec = prev_end_normal.cross(pv1(&prev_end_pv));
        let curr_start_cross_vec = curr_start_normal.cross(pv1(&curr_start_pv));
        let curr_end_cross_vec = curr_end_normal.cross(pv1(&curr_end_pv));
        let next_start_cross_vec = next_start_normal.cross(pv1(&next_start_pv));

        // see if the first assumption about surface normals can be corrected by a
        // boundary surface case
        if negate_tan_curves.is_none() {
            // classify the ends of the curve against the surface UVDomain
            let curr_uv_domain = curr_srf.natural_uv_domain_with_nurb(k)?;
            let tol_uv = curr_uv_domain.size() / 1000.0;
            let tol = min2(tol_uv.x, tol_uv.y);
            let start_bndries = curr_uv_domain.point_boundaries(curr_start_uv, tol);
            let end_bndries = curr_uv_domain.point_boundaries(curr_end_uv, tol);
            let bndries = start_bndries & end_bndries;

            // when pCurr starts and stop on a common boundary - check orientation
            if bndries != 0 {
                // Surface 1st derivs at CurveStart
                let (srf_du, srf_dv) = evaluate_1st_derivatives(k, curr_srf, curr_start_uv)?;

                // pick the appropriate vector and make it point out of the patch
                let outward = if bndries & SS_UMIN != 0 {
                    srf_du
                } else if bndries & SS_VMIN != 0 {
                    srf_dv
                } else if bndries & SS_UMAX != 0 {
                    -srf_du
                } else {
                    -srf_dv
                };

                let cross_vec_dot_outward = curr_start_cross_vec.dot(outward);
                negate_tan_curves = Some(cross_vec_dot_outward < 0.0);
            }
        }

        // Surface CrossTangents at boundary endPoints
        let prev_end_cross_tang =
            evaluate_normal_section(k, prev_srf, prev_end_uv, prev_end_cross_vec)?;
        let curr_start_cross_tang =
            evaluate_normal_section(k, curr_srf, curr_start_uv, curr_start_cross_vec)?;
        let curr_end_cross_tang =
            evaluate_normal_section(k, curr_srf, curr_end_uv, curr_end_cross_vec)?;
        let next_start_cross_tang =
            evaluate_normal_section(k, next_srf, next_start_uv, next_start_cross_vec)?;

        // check boundary curve gap sizes
        let dist_prev = pv0(&prev_end_pv).distance(pv0(&curr_start_pv));
        let dist_next = pv0(&curr_end_pv).distance(pv0(&next_start_pv));
        if dist_prev > approx_tol || dist_next > approx_tol {
            return Err(SolidError::b_spline(
                OP,
                BSplineFailure::EndsApart {
                    distance: max2(dist_prev, dist_next),
                    tolerance: approx_tol,
                },
            )); // Ends don't match
        }

        // get the desired tangentField endTangent vecs
        let start_tf = (prev_end_cross_tang + curr_start_cross_tang) / 2.0;
        let end_tf = (curr_end_cross_tang + next_start_cross_tang) / 2.0;

        // use pCurr knot vector and build a curve approximation to the tangent field
        let knots = unique_knots(curr);
        let tan_curve = interpolated_tangent_field_curve(
            k,
            curr_uv,
            curr_srf,
            start_tf,
            end_tf,
            &knots,
            tangency_tol_radians,
        )?;
        tan_curves.push(tan_curve);
    }

    // When we've figured out that the crossTangent vectors need to be negated
    if negate_tan_curves == Some(true) {
        for tan in &mut tan_curves {
            let _ = tan.scale(-1.0);
        }
    }

    // pass the call along to create the NSidedPatch
    let mut ders: Vec<Option<BSplineCurve>> = tan_curves.into_iter().map(Some).collect();
    BSplineSurface::create_n_sided_patch(&mut boundaries, &mut ders, tangency_tol_radians, None)
}
