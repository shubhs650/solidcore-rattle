// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry4::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry5::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p5::*;
use crate::methods::*;

use crate::curve::curve::p2::{
    convert_to_parameter_delta, evaluate_geometric, evaluate_step, unitize_tangent, Curve,
    CurveEvaluate, CurveKind, CurvePropertyType, BSPLINE_CURVE_TYPE,
};
use crate::curve::curve::p3::eval_n;
use crate::curve::curve::p4::{
    CcIntersectEnfo, CcTangentIntEnfo, CurvePropertyEfo, FindCcNormalEnfo,
};
use crate::curve::curve_cache::{CurveCache, CurveCacheOptions};
use crate::curve::ellipse::Ellipse;
use crate::error::curve::{CurveFailure, FunctionGap, PropertyOption};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::a_object::{CacheId, ObjectCacheType};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_center_from_3_points, circle_coplanar_circle_intersect, line_coplanar_circle_intersect,
    line_point_distance, plane_drop_point, plane_evaluate_point, plane_point_distance,
    CircleCircle,
};
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d, SolverAlgorithm};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::are_same;
use crate::geom::vector3d::{acos, sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p2::ArcData;
use crate::nurbs::b_spline_curve::speed::SpanSpeed;
use crate::nurbs::b_spline_curve::{BSplineCurve, GapFix};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use std::sync::{Arc, Mutex, OnceLock};

// ---- CrvsCleanup, RemoveDuplicateCurves ------------------------------------------------

/// `SmCurve::CrvsCleanup(sCrvs, dTol, bDelCrv)`: removes the tiny curves (start,
/// mid (`0.4567`) and end points closer than `tol`) from the ordered chain `curves`
/// and closes the gap between the curves around each removed one
/// ([`BSplineCurve::trim_gap`], both ends moved, status ignored). Returns the number
/// of curves removed (dropped, as upstream with `bDelCrv`) and the input index of
/// every remaining curve.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluations and the gap closing;
/// `InvalidInput` when a gap is to be closed between curves that are not
/// [`CurveKind::BSpline`] (upstream casts them to `SmBSplineCurve`).
pub fn crvs_cleanup(k: &Kernel, curves: &mut Vec<Curve>, tol: f64) -> Result<CleanedCurves> {
    // locals
    let mut origin: Vec<usize> = (0..curves.len()).collect();
    let mut ii = 0;
    let mut num_removed: u64 = 0;
    let tol_sq = tol * tol; // for squared test

    // for every curve - only increment ii when Curve is NOT removed
    while ii < curves.len() {
        let mut removed = false;
        let crv1 = curves
            .get(ii)
            .ok_or(SolidError::invalid_input(OP_CLEANUP, "curve index"))?;
        let domain1 = crv1.natural_interval();

        // Curve Start and End Points (statuses ignored upstream; as the fork a curve
        // that cannot be evaluated is not shown tiny, it is kept, tangency-labs/smlib
        // 8311f8e)
        let Some(start_point1) = ignored(crv1.evaluate_point(k, domain1.evaluate(0.0)))? else {
            ii += 1;
            continue;
        };
        let Some(end_point1) = ignored(crv1.evaluate_point(k, domain1.evaluate(1.0)))? else {
            ii += 1;
            continue;
        };

        // If this is a tiny curve, check midpoint
        if (end_point1 - start_point1).length_squared() < tol_sq {
            // Test for closed curve by examining near midpoint
            let Some(mid_point) = ignored(crv1.evaluate_point(k, domain1.evaluate(0.4567)))? else {
                ii += 1;
                continue;
            };

            // skip closed curves by checking mid point spacings
            if (end_point1 - mid_point).length_squared() > tol_sq {
                ii += 1;
                continue;
            }

            // remove small curve from array - compress array afterwards
            curves.remove(ii);
            if ii < origin.len() {
                origin.remove(ii);
            }
            removed = true;
            num_removed += 1;

            // join together adjacent curves across gaps
            if ii > 0 && ii < curves.len() {
                let (head, tail) = curves.split_at_mut(ii);
                let (Some(c0), Some(c1)) = (head.last_mut(), tail.first_mut()) else {
                    return Err(SolidError::invalid_input(OP_CLEANUP, "curve index"));
                };
                let (CurveKind::BSpline(bsp0), CurveKind::BSpline(bsp1)) =
                    (c0.kind_mut(), c1.kind_mut())
                else {
                    return Err(SolidError::invalid_input(
                        OP_CLEANUP,
                        "gap closing needs B-spline curves",
                    ));
                };
                // 0 = change both curve end points to XSect of extended curves
                ignore_status(bsp0.trim_gap(k, bsp1, GapFix::Both, tol))?;
            }
        } // end tiny curve check

        if !removed {
            ii += 1;
        }
    } // end iter every curve - looking short segments

    // all done
    Ok(CleanedCurves {
        removed: num_removed,
        origin,
    })
}

/// `SmCurve::RemoveDuplicateCurves(rInputCurves)`: drops every curve whose points at
/// 8 fixed fractions of its natural interval match (within `SM_EFF_ZERO_SQ`, squared)
/// those of an earlier curve, and the empty (`NULL`) entries; lists of fewer than two
/// entries are left as they are. A point that cannot be evaluated does not show a
/// duplicate, as the fork (tangency-labs/smlib 8311f8e). Returns the input index of
/// every remaining entry (not reported upstream).
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluations.
pub fn remove_duplicate_curves(k: &Kernel, curves: &mut Vec<Option<Curve>>) -> Result<Vec<usize>> {
    let num_curves = curves.len();
    if num_curves < 2 {
        return Ok((0..num_curves).collect());
    }

    let mut keep: Vec<usize> = Vec::new();
    let params = [0.0, 1.0, 0.456, 0.687, 0.231, 0.744, 0.355, 0.899];

    for i in 0..num_curves {
        if curves.get(i).is_none_or(Option::is_none) {
            continue;
        }
        keep.push(i);

        for j in (i + 1)..num_curves {
            let (Some(Some(crv1)), Some(Some(crv2))) = (curves.get(i), curves.get(j)) else {
                continue;
            };

            let ivl1 = crv1.natural_interval();
            let ivl2 = crv2.natural_interval();

            let mut duplicate = true;
            for &t in &params {
                // (as the fork, points that cannot be evaluated do not show a
                // duplicate, tangency-labs/smlib 8311f8e)
                let Some(p1) = ignored(crv1.evaluate_point(k, ivl1.evaluate(t)))? else {
                    duplicate = false;
                    break;
                };
                let Some(p2) = ignored(crv2.evaluate_point(k, ivl2.evaluate(t)))? else {
                    duplicate = false;
                    break;
                };
                if p1.distance_squared(p2) > EFF_ZERO_SQ {
                    duplicate = false;
                    break;
                }
            }
            if duplicate {
                // then they are duplicates
                if let Some(slot) = curves.get_mut(j) {
                    *slot = None;
                }
            }
        }
    }

    let mut kept = Vec::with_capacity(keep.len());
    for &i in &keep {
        if let Some(slot) = curves.get_mut(i) {
            kept.push(slot.take());
        }
    }
    *curves = kept;
    Ok(keep)
}

// ---- EvaluateSTEPPoint, IsDomainBoundary, IsPeriodic -----------------------------------

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part5: Sized {
    fn evaluate_step_point(&self, k: &Kernel, step_param: f64) -> Result<Point3>;
    fn is_domain_boundary(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        tol: f64,
    ) -> Result<SurfParamType>;
    fn is_domain_boundary_base(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        tol: f64,
    ) -> Result<SurfParamType>;
}

impl CurveInGeometry9Part5 for Curve {
    /// `EvaluateSTEPPoint(dSTEPParameter, rPoint)`: the point at a STEP parameter. The
    /// base class evaluates `EvaluateSTEP` without derivatives (the line, hyperbola
    /// and parabola STEP evaluators, else the NURBS evaluation); the ellipse overrides
    /// it.
    ///
    /// # Errors
    ///
    /// Those of the STEP evaluation.
    fn evaluate_step_point(&self, k: &Kernel, step_param: f64) -> Result<Point3> {
        let pts = match self.kind() {
            CurveKind::Ellipse(e) => return e.evaluate_step_point(step_param),
            CurveKind::Line(l) => l.evaluate_step(step_param, 0),
            CurveKind::Hyperbola(h) => h.evaluate_step(step_param, 0)?,
            CurveKind::Parabola(p) => p.evaluate_step(step_param, 0)?,
            _ => evaluate_step(k, self, step_param, 0, true)?,
        };
        Ok(pts.first().copied().unwrap_or(Vec3::UNDEF))
    }

    /// `IsDomainBoundary(rDomain, dTol)`: which side of the 2D `domain` the curve lies
    /// on (`x` / `y` within `tol` of `UMin`, `UMax`, `VMin` or `VMax` at both ends
    /// and at 3 interior samples, whose tangents must also have no component across
    /// that side), else `Neither`. The ellipse and line override it.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluations (their other failures are
    /// ignored, as upstream).
    fn is_domain_boundary(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        tol: f64,
    ) -> Result<SurfParamType> {
        match self.kind() {
            CurveKind::Ellipse(e) => Ok(e.is_domain_boundary()),
            CurveKind::Line(l) => Ok(l.is_domain_boundary(domain, tol)),
            _ => self.is_domain_boundary_base(k, domain, tol),
        }
    }

    /// The base-class `SmCurve::IsDomainBoundary` (see [`Curve::is_domain_boundary`]).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluations.
    fn is_domain_boundary_base(
        &self,
        k: &Kernel,
        domain: &Extent2d,
        tol: f64,
    ) -> Result<SurfParamType> {
        let ret = SurfParamType::Neither;

        // First an easy check (GetEnds has no status upstream)
        let (pt0, pt1) = match ignored(self.ends(k))? {
            Some(e) => (e.start, e.end),
            None => (Vec3::UNDEF, Vec3::UNDEF),
        };
        let vec = pt1 - pt0;
        if vec.x.abs() > tol && vec.y.abs() > tol {
            return Ok(ret);
        }

        let u_min = domain.u_min();
        let u_max = domain.u_max();
        let v_min = domain.v_min();
        let v_max = domain.v_max();

        let u_min0 = not_above((pt0.x - u_min).abs(), tol);
        let u_max0 = not_above((pt0.x - u_max).abs(), tol);
        let v_min0 = not_above((pt0.y - v_min).abs(), tol);
        let v_max0 = not_above((pt0.y - v_max).abs(), tol);

        if !(u_min0 || u_max0 || v_min0 || v_max0) {
            return Ok(ret);
        }

        let u_min1 = not_above((pt1.x - u_min).abs(), tol);
        let u_max1 = not_above((pt1.x - u_max).abs(), tol);
        let v_min1 = not_above((pt1.y - v_min).abs(), tol);
        let v_max1 = not_above((pt1.y - v_max).abs(), tol);

        if !(u_min1 || u_max1 || v_min1 || v_max1) {
            return Ok(ret);
        }

        let (ret, prm, idx) = if u_min0 && u_min1 {
            (SurfParamType::UMin, u_min, 0)
        } else if u_max0 && u_max1 {
            (SurfParamType::UMax, u_max, 0)
        } else if v_min0 && v_min1 {
            (SurfParamType::VMin, v_min, 1)
        } else if v_max0 && v_max1 {
            (SurfParamType::VMax, v_max, 1)
        } else {
            return Ok(ret);
        };

        // Start and end are on the same boundary.
        // Test a couple of interior points, including tangents.
        let params = [0.19, 0.47, 0.78];
        let mut pt_der = [Vec3::UNDEF; 2];
        let dom = self.natural_interval();
        for &frac in &params {
            let t = dom.evaluate(frac);
            // (status ignored upstream; `SmCurve::Evaluate`'s default
            // `bNonZeroTangents = TRUE`; as the fork a curve that cannot be evaluated is
            // not shown on a boundary, tangency-labs/smlib 8311f8e)
            let Some(v) = ignored(self.evaluate(k, t, 1, false, true))? else {
                return Ok(SurfParamType::Neither);
            };
            for (d, s) in pt_der.iter_mut().zip(v) {
                *d = s;
            }

            if (pt_der[0].component(idx) - prm).abs() > tol {
                return Ok(SurfParamType::Neither);
            }
            if pt_der[1].component(idx).abs() > tol {
                return Ok(SurfParamType::Neither);
            }
        }

        Ok(ret)
    }
}

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part6: Sized {
    fn is_arc(&self, k: &Kernel, num_samples: u64, tol: f64) -> Result<Option<ArcData>>;
}

impl CurveInGeometry9Part6 for Curve {
    /// `IsArc(lNumberOfSamplePoints, dTol3d, ..)`: the circular arc the curve is (see
    /// [`is_arc_base`]); never for a line, parabola or hyperbola; a circle is its own
    /// arc ([`crate::curve::ellipse::Ellipse::is_arc`]).
    ///
    /// # Errors
    ///
    /// Those of [`is_arc_base`].
    fn is_arc(&self, k: &Kernel, num_samples: u64, tol: f64) -> Result<Option<ArcData>> {
        match self.kind() {
            CurveKind::Line(_) | CurveKind::Parabola(_) | CurveKind::Hyperbola(_) => Ok(None),
            CurveKind::Ellipse(e) => e.is_arc(k, num_samples, tol),
            CurveKind::BSpline(c) => is_arc_base(
                k,
                c,
                |c, tol| c.is_degenerate(k, tol, None),
                num_samples,
                tol,
            ),
            _ => is_arc_base(
                k,
                self,
                |c, tol| c.is_degenerate(k, tol, None),
                num_samples,
                tol,
            ),
        }
    }
}

// ---- Length -------------------------------------------------------------------------------

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part7: Sized {
    fn length(&self, k: &Kernel, interval: &Extent1d, desired_accuracy: f64) -> Result<f64>;
    fn length_with_zone_tol(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        desired_accuracy: f64,
        owner_zone_tol_3d: Option<f64>,
    ) -> Result<f64>;
    fn length_base(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        desired_accuracy: f64,
    ) -> Result<f64>;
    fn length_base_with_zone_tol(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        desired_accuracy: f64,
        owner_zone_tol_3d: Option<f64>,
    ) -> Result<f64>;
}

impl CurveInGeometry9Part7 for Curve {
    /// `Length(crInterval, dDesiredAccuracy)`: the arc length over `interval` (the
    /// line override, else [`Curve::length_base`]). Not upstream: a circle (an
    /// [`Ellipse`] whose radii agree) is its radius times the angle its B-spline turns
    /// through over `interval`, to a rounding that scales with the radius, not with the
    /// distance from the origin, whatever the accuracy asked (`circle_length`; upstream
    /// integrates it as any B-spline). A circle stored as a plain B-spline still
    /// integrates.
    ///
    /// # Errors
    ///
    /// Those of [`Curve::length_base`], and for a circle those of
    /// [`BSplineCurve::span_speed`].
    fn length(&self, k: &Kernel, interval: &Extent1d, desired_accuracy: f64) -> Result<f64> {
        self.length_with_zone_tol(k, interval, desired_accuracy, self.owner_zone_tol_3d())
    }

    /// Arc length with the owning edge's resolved zone tolerance, independent of
    /// the desired integration accuracy. Retains the virtual line override and the
    /// circle's closed form ([`Curve::length`]).
    fn length_with_zone_tol(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        desired_accuracy: f64,
        owner_zone_tol_3d: Option<f64>,
    ) -> Result<f64> {
        if let CurveKind::Line(l) = self.kind() {
            return Ok(l.length(interval));
        }
        if let CurveKind::Ellipse(e) = self.kind() {
            if let Some(length) = circle_length(e, interval)? {
                return Ok(length);
            }
        }
        self.length_base_with_zone_tol(k, interval, desired_accuracy, owner_zone_tol_3d)
    }

    /// The base-class `SmCurve::Length`: the sum over the spans of a curve cache
    /// (chord height `ApproximateLength(5) / 10`, 90 degrees) of the span chord for a
    /// degree 1 curve, else the Romberg integral of `|C'|`; the end point distance
    /// for an interval shorter than `SM_EFF_ZERO` or a curve that does not
    /// tessellate (kinds not derived from `SmBSplineCurve`). Not upstream: each span's
    /// end is evaluated in its own knot span (upstream: the span above), and the
    /// integral's steps are accepted on the quadrature estimate
    /// ([`crate::mass::integrator::integrate_rounded_with_kernel`]). For the kinds with
    /// control points the speed is evaluated in difference form on the span's knot span
    /// ([`BSplineCurve::span_speed`]), so its rounding scales with the curve's size, not
    /// with its distance from the origin, and a span whose control points are one point
    /// has length 0 exactly.
    ///
    /// The contract: the length is within `desired_accuracy` relative to itself by the
    /// step control's estimates. Not upstream: each step is held to half the accuracy relative
    /// to its share of the curve, its parameter step times the 5-sample length estimate
    /// (a chord polygon: at most the length) per unit of parameter, plus its own
    /// increment ([`crate::mass::integrator::OdeOptions::rate`]). Over the whole curve
    /// those shares add up to at most twice the length, so the steps' errors together
    /// stay within the accuracy asked. Upstream held each span to `desired_accuracy /
    /// spans` relative to the span's integral so far, so each of its `N` steps could err
    /// by nearly that and the steps together by up to `N` times it. The steps accepted
    /// at the rounding of the computed speed are included (their errors, together,
    /// within half the accuracy of the span's share of the curve and its length:
    /// [`crate::mass::integrator::OdeOptions::rounding`]), or the span is
    /// refused (`SM_ERR`, operation `mass::integrator::step_control`): the accuracy asks
    /// for less than the computed speed resolves. The refusal is returned, as every
    /// failed span integration (WR-94; upstream counts a failed span as zero length).
    ///
    /// # Errors
    ///
    /// Those of the length estimate, of the degree query and of the span
    /// integration (WR-94); those of [`BSplineCurve::span_speed`];
    /// [`SolidError::Unported`] from the tessellation or curve evaluator, and for an
    /// edge's curve borrowed from its record (`SmTol::GetZoneTol3d`: the cache's
    /// tolerance is the edge's, which the curve cannot reach; use
    /// [`crate::topology::edge::evaluation_curve`]).
    ///
    /// The cache is built at the tolerance of the curve's edge when one is recorded on
    /// the curve ([`Curve::owner_zone_tol_3d`]), as upstream reads it through the owner.
    fn length_base(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        desired_accuracy: f64,
    ) -> Result<f64> {
        self.length_base_with_zone_tol(k, interval, desired_accuracy, self.owner_zone_tol_3d())
    }

    fn length_base_with_zone_tol(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        desired_accuracy: f64,
        owner_zone_tol_3d: Option<f64>,
    ) -> Result<f64> {
        // Now compute a reasonable a chord height tolerance based on
        // approximate total size of the curve.
        // Sample at 5 points to get an Idea of how big the curve is.
        let length = self.approximate_length(k, interval, 5, false)?.0;

        let chord_height_tol = length / 10.0; // 0.01 of length may be too tight

        // Pick an angular tolerance - need to experiment a little to see
        // which values are optimal for the length function.
        let angular_tol = 90.0; // 90 degrees might be ok

        // Create the cache (over the curve itself upstream: an exact copy that keeps
        // the owner, not the copy constructor's fixed-up knots)
        let mut cache: CurveCache<()> = CurveCache::new(
            self.clone_for_evaluation()?,
            *interval,
            CurveCacheOptions {
                make_full_tree: true,
                chord_height_tolerance: chord_height_tol,
                angle_tol_deg: angular_tol,
                off_axis_tolerance: 0.0,
                min_segments: 0,
                compute_aux_tree_data: false,
                max_3d_distance: 0.0,
                min_parametric_ratio: 0.0001,
            },
        );
        cache.set_owner_zone_tol_3d(owner_zone_tol_3d);
        let degenerate = interval.length() < EFF_ZERO;
        let tessellated = degenerate || ignored(cache.tessellate(k))?.is_some();

        // for degenerate intervals and for all curves that don't tessellate
        //  note: only curves derived from SmBSplineCurve tessellate
        if degenerate || !tessellated {
            // let the length equal the end-point distance (statuses ignored upstream;
            // passed on as the fork, tangency-labs/smlib 8311f8e)
            let p1 = self.evaluate_point(k, interval.min())?;
            let p2 = self.evaluate_point(k, interval.max())?;
            return Ok(p1.distance(p2));
        }

        let mut total_length = 0.0;
        let span_count = cache.span_count();
        // Not upstream (`dDesiredAccuracy / span count` relative to each span's integral
        // so far): every step held to half the accuracy relative to its share of the
        // estimated length, per unit of parameter, plus its own increment.
        let span_accuracy = desired_accuracy / 2.0;
        let rate = length / interval.length();

        let bsp = cache.curve();
        // (a kind with control points; a Hermite curve tessellates without them, and its
        // speed's rounding is not bounded here)
        let nurb = bsp.b_spline_base();
        for i in 0..span_count {
            let bez_elem = cache.span(i)?;
            let (p1, p2, seg_ivl) = bez_elem.aux.ends_on(k, bsp)?;

            // Linear segment
            if bsp.degree()? == 1 {
                // Just need to sum start and end point
                total_length += p1.distance(p2);
                continue;
            }

            // The speed in difference form on the span's knot span, with the bound on its
            // rounding; a span whose control points are one point is that point: length
            // 0, exactly.
            let speed = match nurb.map(|n| n.span_speed(&seg_ivl)).transpose()? {
                Some(None) => continue,
                Some(Some(speed)) => Some(speed),
                None => None,
            };

            // Greater than degree 1 if make it to here
            // Do an integration to get the length of the
            // first derivatives integrated over the entire curve, refused where the
            // accuracy asks for less than the computed speed resolves.
            total_length += crate::mass::integrator::integrate_rounded_with_kernel(
                k,
                seg_ivl.min(),
                seg_ivl.max(),
                span_accuracy,
                speed.as_ref().map(SpanSpeed::rounding_bound),
                Some(rate),
                |t| {
                    if let Some(speed) = &speed {
                        // the span's own piece, its end (a knot) included
                        return speed.speed(t);
                    }
                    // The span's end, `x2` exactly as the integrator's last node, is
                    // evaluated from below (`bFromLeft = FALSE`), every other t as
                    // upstream (`TRUE`).
                    let pv = bsp.evaluate(k, t, 1, t != seg_ivl.max(), false)?;
                    pv.get(1).map(|v| v.length()).ok_or_else(|| {
                        SolidError::curve(
                            "curve::length",
                            CurveFailure::Defect {
                                why: "an evaluation asked for one derivative returns the \
                                      point and that derivative",
                            },
                        )
                    })
                },
            )?;
        }

        Ok(total_length)
    }
}
