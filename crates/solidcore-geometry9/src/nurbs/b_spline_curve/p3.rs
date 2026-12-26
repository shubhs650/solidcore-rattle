// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p3::*;
pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p3::*;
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

// ---- back-edges -------------------------------------------------------------------

/// `SmCurve::ApproximateLength` of `curve` over `interval` with `samples` samples.
fn approximate_length(
    k: &Kernel,
    curve: &BSplineCurve,
    interval: &Extent1d,
    samples: usize,
) -> Result<f64> {
    Ok(crate::curve::curve::p2::approximate_length(k, curve, interval, samples, false)?.0)
}

/// `SmCurve::GlobalCurveIntersect` of `curve0` over `ivl0` with `curve1` over `ivl1`
/// at tolerance `tol`: the solutions' types, start ends and end ends. The status is ignored
/// upstream: a failed intersection gives no solutions here (upstream keeps those found
/// before the failure); [`SolidError::Unported`] is passed on.
fn global_curve_intersect(
    k: &Kernel,
    curve0: &BSplineCurve,
    ivl0: &Extent1d,
    curve1: &BSplineCurve,
    ivl1: &Extent1d,
    tol: f64,
) -> Result<Vec<(SolutionType, SolutionEnd, SolutionEnd)>> {
    let c0 = Curve::from(curve0.clone());
    let c1 = Curve::from(curve1.clone());
    let opts = CurveIntersectOptions {
        skip_global_coincidence_check: false,
        handles: [
            Some(GapCurve(0, c0.natural_interval())),
            Some(GapCurve(1, c1.natural_interval())),
        ],
        analytic_handles: [
            Some(GapCurve(2, c0.natural_interval())),
            Some(GapCurve(3, c1.natural_interval())),
        ],
    };
    let found = ignored(c0.global_curve_intersect(k, ivl0, &c1, ivl1, tol, &opts))?;
    Ok(found.map_or_else(Vec::new, |sols| {
        sols.as_slice()
            .iter()
            .map(|s| (s.solution_type, s.start, s.end))
            .collect()
    }))
}

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry9Part2: Sized {
    fn join_with(
        &mut self,
        k: &Kernel,
        this_at_end: bool,
        other: &mut Self,
        other_at_end: bool,
        gap_tolerance: Option<f64>,
    ) -> Result<()>;
    fn subdivide_at_discontinuity(
        &self,
        k: &Kernel,
        continuity_to_split: ContinuityType,
        continuity_angle_tol: f64,
    ) -> Result<Vec<Self>>;
    fn split_sharp_ends(&self, k: &Kernel) -> Result<Option<Vec<Self>>>;
    fn small_radius(&self, k: &Kernel) -> Result<SmallRadius>;
    fn cut_sharp_end(&self, k: &Kernel, end: usize) -> Result<Option<(Self, Self)>>;
    fn trim_gap_intersection(
        &self,
        k: &Kernel,
        other: &Self,
        d_min: f64,
    ) -> Result<GapIntersection>;
    fn trim_gap(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        fix: GapFix,
        d_min: f64,
    ) -> Result<bool>;
}

impl BSplineCurveInGeometry9Part2 for BSplineCurve {
    /// Joins `other` onto this curve (`JoinWith`): this curve's end (`this_at_end`) to
    /// the other's end (`other_at_end`), which must be within `gap_tolerance` (by
    /// default `1000 * SM_EFF_ZERO_SQRT` times the approximate lengths). Two lines that
    /// continue each other become one line segment; otherwise the curves are joined
    /// with [`BSplineCurve::create_by_joining`] (which may change `other` in place).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for ends too far apart or when the join fails or without a NURB;
    /// [`SolidError::Unported`] from `IsLine`'s back-edges.
    fn join_with(
        &mut self,
        k: &Kernel,
        this_at_end: bool,
        other: &mut Self,
        other_at_end: bool,
        gap_tolerance: Option<f64>,
    ) -> Result<()> {
        let ivl1 = self.natural_interval();
        let ivl2 = other.natural_interval();
        let end_this = f64::from(u8::from(this_at_end));
        let end_other = f64::from(u8::from(other_at_end));

        // Get a tolerance to use.
        let tol = if let Some(t) = gap_tolerance {
            t
        } else {
            let length =
                approximate_length(k, self, &ivl1, 10)? + approximate_length(k, other, &ivl2, 10)?;
            length * EFF_ZERO_SQRT * 1000.0
        };

        // Make sure that the points of join ends are close enough
        let pnt1 = self.evaluate_point(ivl1.evaluate(end_this))?;
        let pnt2 = other.evaluate_point(ivl2.evaluate(end_other))?;
        if pnt1.distance(pnt2) > tol {
            return Err(SolidError::b_spline(
                OP_JOIN,
                BSplineFailure::EndsApart {
                    distance: pnt1.distance(pnt2),
                    tolerance: tol,
                },
            ));
        }

        // First let's handle the simple case of two lines with the same vector.
        if self.is_line(5, tol)?.is_some() && other.is_line(5, tol)?.is_some() {
            // Create a line from the non-joining ends and test the other points.
            let pnt1b = self.evaluate_point(ivl1.evaluate(1.0 - end_this))?;
            let pnt2b = other.evaluate_point(ivl2.evaluate(1.0 - end_other))?;
            let mut can_join_lines = false;
            let (dist, _) = segment_point_distance(pnt2b, pnt1b, pnt1);
            if dist < tol {
                // Only can join continuous lines.
                let (dist, _) = segment_point_distance(pnt2b, pnt1b, pnt2);
                if dist < tol {
                    can_join_lines = true;
                }
            }
            if can_join_lines {
                // (upstream's `SM_CAST_NONNULL_PTR(SmLine, this)` branch extends an
                // `SmLine`'s STEP interval; a `BSplineCurve` is never a line here, lines
                // join through `crate::curve::line::Line::join_with`)
                let new_line = if this_at_end {
                    Self::create_line_segment(self.dim, pnt1b, pnt2b)?
                } else {
                    Self::create_line_segment(self.dim, pnt2b, pnt1b)?
                };
                return self.set_from_gw_nurb(new_line.gw_nurb());
            }
        }

        // Try using nurb-join: the segments in join order and their senses
        let this_curve = std::mem::replace(self, Self::new(self.dim));
        let other_curve = std::mem::replace(other, Self::new(other.dim));
        let (mut curves, orients, this_first) = if this_at_end {
            ([this_curve, other_curve], [true, !other_at_end], true)
        } else {
            ([other_curve, this_curve], [other_at_end, true], false)
        };
        let composite = Self::create_by_joining(&mut curves, Some(&orients));
        let [a, b] = curves;
        let (this_back, other_back) = if this_first { (a, b) } else { (b, a) };
        *self = this_back;
        *other = other_back;
        let composite = match composite {
            Ok(c) => c,
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => return Err(e),
            Err(e) => {
                return Err(crate::error::Failure::new(
                    OP_JOIN,
                    crate::error::nurbs::NurbsFailure::BSpline(BSplineFailure::JoinNotBuilt),
                )
                .caused_by(e)
                .into_error());
            }
        };
        self.set_from_gw_nurb(composite.gw_nurb())
    }

    /// Copies of the curve split at every interior knot whose continuity is at most
    /// `continuity_to_split` (with the angle tolerance `continuity_angle_tol`), each
    /// trimmed to its piece (`SubdivideAtDiscontinuity`); a single copy when nothing
    /// splits it.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB; those of `SmCurve::EvaluateContinuity`.
    fn subdivide_at_discontinuity(
        &self,
        k: &Kernel,
        continuity_to_split: ContinuityType,
        continuity_angle_tol: f64,
    ) -> Result<Vec<Self>> {
        let mut resulting_curves = Vec::new();

        let (knots, _) = self.knots(None)?; // Unique knot vector
        let (_, continuities) = self.calculate_continuities(k, continuity_angle_tol)?;

        // (upstream's check that the two lengths agree is not ported: `calculate_continuities`
        // returns one continuity per unique knot of this same curve)

        // init iter params
        let mut start = *knots
            .first()
            .ok_or_else(|| invalid(OP_SUBDIV, "no knots"))?;

        // for every unique interval (every unique knot but the first)
        for (ii, (&current, &cont)) in knots.iter().zip(&continuities).enumerate().skip(1) {
            // for internal discontinuites or the last segment
            if ii == knots.len() - 1 || (cont as i32) <= (continuity_to_split as i32) {
                // copy the curve
                let mut copy = self.clone();

                // trim it to the interval between discontinuities (may be the whole
                // curve; may snap the interval to existing knots)
                let mut trim = Extent1d::from_min_max(start, current);
                // (status ignored upstream; passed on as the fork, tangency-labs/smlib
                // 8843967)
                copy.trim(k, &mut trim, TrimMode::Notify)?;

                resulting_curves.push(copy);

                // update iter param
                start = current;
            }
        }
        Ok(resulting_curves)
    }

    /// Not upstream (#22184): this 3D curve cut where its radius of curvature falls below
    /// the splitter's threshold at an end, so that every piece clears its own threshold.
    /// Returns `None` when the curve clears the threshold, when the smallest radius is
    /// inside the curve, or when no cuts make every piece pass.
    /// The pieces are copies trimmed to consecutive intervals of the natural one
    /// ([`BSplineCurve::trim`]: knot insertion, the parameters kept), in order.
    ///
    /// The splitter reads the radius against a ten-thousandth of the curve's average speed
    /// ([`bounded_scale`]). A piece cut off at an end keeps the radius there, while its
    /// tolerance tends to a ten-thousandth of the speed at that end as the piece shrinks.
    /// A turn sharp only against the whole curve's speed passes once cut off. The
    /// longest such piece is cut off ([`BSplineCurve::cut_sharp_end`]), and the rest read
    /// again: cut again where it still fails at an end, at most [`SHARP_END_CUTS`] times.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] and [`SolidError::Cancelled`] of the analyses and trims
    /// (any other failure of them leaves the curve as given).
    fn split_sharp_ends(&self, k: &Kernel) -> Result<Option<Vec<Self>>> {
        if self.dim() != 3 {
            return Ok(None);
        }
        let mut rest = self.clone();
        // the pieces cut off the start, and off the end (the last cut the innermost)
        let (mut head, mut tail): (Vec<Self>, Vec<Self>) = (Vec::new(), Vec::new());
        for _ in 0..=SHARP_END_CUTS {
            match rest.small_radius(k)? {
                SmallRadius::Nowhere if head.is_empty() && tail.is_empty() => return Ok(None),
                SmallRadius::Nowhere => {
                    tail.reverse();
                    return Ok(Some(head.into_iter().chain([rest]).chain(tail).collect()));
                }
                SmallRadius::End(end) => {
                    let Some((piece, left)) = rest.cut_sharp_end(k, end)? else {
                        return Ok(None);
                    };
                    if end == 0 {
                        head.push(piece);
                    } else {
                        tail.push(piece);
                    }
                    rest = left;
                }
                SmallRadius::Elsewhere => return Ok(None),
            }
        }
        Ok(None)
    }

    /// Search for the minimum radius over the natural interval with the splitter's
    /// threshold and spacing ([`bounded_scale`]). The derivative check's end criterion
    /// also identifies whether the minimum is at an end (within `EFF_ZERO` scaled
    /// by the interval).
    fn small_radius(&self, k: &Kernel) -> Result<SmallRadius> {
        let domain = self.natural_interval();
        let request = BoundingBoxRequest {
            normal: true,
            pseudo: false,
            polar: false,
        };
        let Some(bbox) =
            ignored(self.calculate_bounding_box(&domain, request))?.and_then(|b| b.normal)
        else {
            return Ok(SmallRadius::Elsewhere);
        };
        let (tol, sep) = bounded_scale(bbox.size().length(), domain.length());
        let (ok, solutions) = global_property_analysis(
            k,
            self,
            &domain,
            CurveProperty::MinimizeRadiusOfCurvature,
            sep,
        )?;
        if !ok {
            return Ok(SmallRadius::Elsewhere);
        }
        let Some(first) = solutions.first() else {
            return Ok(SmallRadius::Nowhere);
        };
        // (a radius that is not a number passes, as in the test)
        if first.solution_value.partial_cmp(&tol) != Some(std::cmp::Ordering::Less) {
            return Ok(SmallRadius::Nowhere);
        }
        let t = first.param(0)?;
        let (on_end, other) = domain.is_value_on_boundary(t, EFF_ZERO * (1.0 + domain.length()));
        Ok(match on_end {
            false => SmallRadius::Elsewhere,
            true if other == domain.max() => SmallRadius::End(0),
            true => SmallRadius::End(1),
        })
    }

    /// This curve cut in two where the longest piece at end `end` (0: the start, 1: the
    /// end) that passes test 14 ends: the cut moved towards `end` by halving that piece's
    /// interval, from half the curve, until the piece passes; `(piece, rest)`, or `None`
    /// once the piece's bounding box is smaller than the zone tolerance (an edge that short
    /// is degenerate) or the interval halves no more.
    fn cut_sharp_end(&self, k: &Kernel, end: usize) -> Result<Option<(Self, Self)>> {
        let domain = self.natural_interval();
        let (lo, hi) = (domain.min(), domain.max());
        let zone = zone_tol_3d(k, SmallTopoType::NormalSize);
        let request = BoundingBoxRequest {
            normal: true,
            pseudo: false,
            polar: false,
        };
        let mut len = domain.length();
        loop {
            len *= 0.5;
            let s = if end == 0 { lo + len } else { hi - len };
            if !(s > lo && s < hi) {
                return Ok(None);
            }
            let cut = if end == 0 { [lo, s] } else { [s, hi] };
            let Some(piece) = self.trimmed(k, cut[0], cut[1])? else {
                return Ok(None);
            };
            let size = ignored(piece.calculate_bounding_box(&piece.natural_interval(), request))?
                .and_then(|b| b.normal)
                .map(|b| b.size().length());
            if !size.is_some_and(|size| size >= zone) {
                return Ok(None);
            }
            if piece.small_radius(k)? != SmallRadius::Nowhere {
                continue;
            }
            let rest_ivl = if end == 0 { [s, hi] } else { [lo, s] };
            let Some(rest) = self.trimmed(k, rest_ivl[0], rest_ivl[1])? else {
                return Ok(None);
            };
            // the trims may snap the cut to a knot or drop a short end span: the pieces
            // must still meet at one parameter and span the curve
            let (p, r) = (piece.natural_interval(), rest.natural_interval());
            let (first, second) = if end == 0 { (p, r) } else { (r, p) };
            if first.min() != lo || first.max() != second.min() || second.max() != hi {
                continue;
            }
            return Ok(Some((piece, rest)));
        }
    }

    /// The intersection step of [`BSplineCurve::trim_gap`], which `trim_gap` runs before
    /// it moves any end: the closest ends of this curve and `other`, both curves extended
    /// (G1, by 3% of their domain) past them, and the extensions intersected at a tolerance of
    /// five times the squared gap (as upstream). Not upstream as a function (the first half of `TrimGap`); made public so
    /// that a check of the contacts `trim_gap` uses runs this very step.
    ///
    /// # Errors
    ///
    /// As [`BSplineCurve::trim_gap`].
    fn trim_gap_intersection(
        &self,
        k: &Kernel,
        other: &Self,
        d_min: f64,
    ) -> Result<GapIntersection> {
        // only close gap if less than dMin
        let d_min_sq = d_min * d_min;

        // each failed step leaves the gap unfixed (returns 0), as the fork has it
        // (tangency-labs/smlib 8843967); upstream goes on with unset values
        macro_rules! or_unfixed {
            ($r:expr) => {
                match ignored($r)? {
                    Some(v) => v,
                    None => return Ok(GapIntersection::Failed),
                }
            };
        }

        // curve 0 start and end points
        let extent0 = self.natural_interval();
        let t0size = extent0.max() - extent0.min();
        let s0 = or_unfixed!(self.evaluate_point(extent0.min()));
        let e0 = or_unfixed!(self.evaluate_point(extent0.max()));

        // curve 1 start and end points
        let extent1 = other.natural_interval();
        let t1size = extent1.max() - extent1.min();
        let s1 = or_unfixed!(other.evaluate_point(extent1.min()));
        let e1 = or_unfixed!(other.evaluate_point(extent1.max()));

        // Extend curves based on closest endpoints by domain * 0.3
        let d_s0s1 = (s0 - s1).length_squared();
        let d_s0e1 = (s0 - e1).length_squared();
        let d_e0s1 = (e0 - s1).length_squared();
        let d_e0e1 = (e0 - e1).length_squared();
        let dmin = min2(min2(d_s0s1, d_s0e1), min2(d_e0s1, d_e0e1));

        // Test if Gap is greater than dMin
        if dmin > d_min_sq {
            return Ok(GapIntersection::TooLarge); // gap is too large to fix
        }
        if dmin < EFF_ZERO {
            return Ok(GapIntersection::NoGap); // curves have no gap
        }

        // figure out which end points to move
        let ext_case = if dmin >= d_s0s1 {
            1
        } else if dmin >= d_s0e1 {
            2
        } else if dmin >= d_e0s1 {
            3
        } else if dmin >= d_e0e1 {
            4
        } else {
            0
        };
        let start0 = ext_case == 1 || ext_case == 2;
        let end0 = ext_case == 3 || ext_case == 4;
        let start1 = ext_case == 1 || ext_case == 3;
        let end1 = ext_case == 2 || ext_case == 4;

        // extend the input curves past the ends with the smallest gaps
        let extend = |c: &Self, t: f64| c.create_extended_curve(t, ContinuityType::G1, true);
        let mut curve0e = None;
        let mut curve1e = None;
        if start0 {
            curve0e = or_unfixed!(extend(self, extent0.min() - 0.03 * t0size));
        }
        if end0 {
            curve0e = or_unfixed!(extend(self, extent0.max() + 0.03 * t0size));
        }
        if start1 {
            curve1e = or_unfixed!(extend(other, extent1.min() - 0.03 * t1size));
        }
        if end1 {
            curve1e = or_unfixed!(extend(other, extent1.max() + 0.03 * t1size));
        }
        let (Some(curve0e), Some(curve1e)) = (curve0e, curve1e) else {
            return Err(invalid(OP_GAP, "curve extension missing"));
        };

        // intersect the extended curves
        let tolerance = dmin * 5.0;
        let solutions = global_curve_intersect(
            k,
            &curve0e,
            &curve0e.natural_interval(),
            &curve1e,
            &curve1e.natural_interval(),
            tolerance,
        )?;
        Ok(GapIntersection::Intersected(Box::new(GapCurves {
            curves: [curve0e, curve1e],
            tolerance,
            solutions,
            ends: [[start0, end0], [start1, end1]],
            end_points: [[s0, e0], [s1, e1]],
        })))
    }

    /// Closes a gap below `d_min` between the closest ends of this curve and `other`
    /// (`TrimGap`): both curves are extended (G1, by 3% of their domain) past those
    /// ends and intersected ([`BSplineCurve::trim_gap_intersection`]), and the end control
    /// points are moved per `fix` (to the intersection, or to one curve's end). `false`
    /// when the gap is too large or the extensions do not intersect; `true` when there
    /// was no gap or it was closed.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] when the intersection of the extended curves reaches
    /// an unported unit; `InvalidInput` when an
    /// end point cannot be compared (NaN) or an extension is missing (upstream crashes).
    fn trim_gap(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        fix: GapFix,
        d_min: f64,
    ) -> Result<bool> {
        // each failed step leaves the gap unfixed (returns 0), as the fork has it
        // (tangency-labs/smlib 8843967); upstream goes on with unset values
        macro_rules! or_unfixed {
            ($r:expr) => {
                match ignored($r)? {
                    Some(v) => v,
                    None => return Ok(false),
                }
            };
        }

        let GapCurves {
            curves: [mut curve0e, mut curve1e],
            solutions,
            ends: [[start0, end0], [start1, end1]],
            end_points: [[s0, e0], [s1, e1]],
            ..
        } = match self.trim_gap_intersection(k, other, d_min)? {
            GapIntersection::TooLarge | GapIntersection::Failed => return Ok(false),
            GapIntersection::NoGap => return Ok(true),
            GapIntersection::Intersected(g) => *g,
        };
        // failure - the extended curves don't intersect
        if solutions.is_empty() {
            return Ok(false);
        }

        // for every intersection
        for (solution_type, start, _) in &solutions {
            if *solution_type == SolutionType::SingleValue {
                let t0 = start.param(0)?; // 1st curve intersection param
                let t1 = start.param(1)?; // 2nd curve intersection param
                let extent0 = curve0e.natural_interval();
                let extent1 = curve1e.natural_interval();

                // Trim the domain of the two curves to the intersection
                let tmin0 = if start0 { t0 } else { extent0.min() };
                let tmax0 = if end0 { t0 } else { extent0.max() };
                let tmin1 = if start1 { t1 } else { extent1.min() };
                let tmax1 = if end1 { t1 } else { extent1.max() };

                let mut ext0 = Extent1d::from_min_max(tmin0, tmax0);
                let mut ext1 = Extent1d::from_min_max(tmin1, tmax1);
                or_unfixed!(curve0e.trim(k, &mut ext0, TrimMode::Notify));
                or_unfixed!(curve1e.trim(k, &mut ext1, TrimMode::Notify));

                // only do this once
                break;
            }
        }

        // Now lets average the two trimmed endpoints
        let extent0 = curve0e.natural_interval(); // after trimming
        let extent1 = curve1e.natural_interval();

        let mut p0 = Vec3::UNDEF;
        let mut p1 = Vec3::UNDEF;
        if start0 {
            p0 = or_unfixed!(curve0e.evaluate_point(extent0.min()));
        }
        if end0 {
            p0 = or_unfixed!(curve0e.evaluate_point(extent0.max()));
        }
        if start1 {
            p1 = or_unfixed!(curve1e.evaluate_point(extent1.min()));
        }
        if end1 {
            p1 = or_unfixed!(curve1e.evaluate_point(extent1.max()));
        }

        // the new common end point
        let mid = match fix {
            GapFix::ToThis => {
                if start0 {
                    s0
                } else {
                    e0
                }
            }
            GapFix::ToOther => {
                if start1 {
                    s1
                } else {
                    e1
                }
            }
            GapFix::Both => 0.5 * (p0 + p1),
        };

        // replace the endpoint of the original curves
        let form = ControlPointForm::NonRational;
        if start0 {
            or_unfixed!(self.set_control_point(form, 0, mid, 1.0));
        }
        if end0 {
            let last = self.number_control_points()?.wrapping_sub(1);
            or_unfixed!(self.set_control_point(form, last, mid, 1.0));
        }
        if start1 {
            or_unfixed!(other.set_control_point(form, 0, mid, 1.0));
        }
        if end1 {
            let last = other.number_control_points()?.wrapping_sub(1);
            or_unfixed!(other.set_control_point(form, last, mid, 1.0));
        }

        Ok(true) // success...we have modified the curves
    }
}
