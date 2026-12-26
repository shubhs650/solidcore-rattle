// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::composite_curve::p1::*;
pub(crate) use ::solidcore_geometry6::curve::composite_curve::p1::*;
use crate::methods::*;

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::{
    at, Curve, CurveEvaluate, CurveKind, COMPOSITE_CURVE_TYPE, CURV_BASE_TYPE,
};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve_cache::CurveCache;
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::ObjectKey;
use crate::geom::attribute;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{self, Bounded};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_line_closest_point, vector_project_to_plane,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BoundingBoxRequest, BoundingBoxes, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};

impl CurveEvaluate for CompositeCurve {
    fn dim(&self) -> u64 {
        self.dim
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        _k: &Kernel,
        _t: f64,
        _num_derivs: usize,
        _from_left: bool,
        _non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        // SmCurve::Evaluate (not overridden)
        Err(SolidError::curve(OP, CurveFailure::NoEvaluationOfItsOwn))
    }

    fn evaluate_point(&self, _k: &Kernel, _t: f64) -> Result<Point3> {
        // SmCurve::EvaluatePoint (not overridden)
        Err(SolidError::curve(OP, CurveFailure::NoEvaluationOfItsOwn))
    }

    fn is_closed_virtual(&self, _k: &Kernel, _interval: &Extent1d, _tol: f64) -> Result<bool> {
        Ok(Self::is_closed(self))
    }
}

/// Methods of [`CompositeCurve`] that need more than its own crate has.
pub trait CompositeCurveInGeometry8: Sized {
    fn copy(&self, k: &Kernel) -> Result<Self>;
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)>;
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        req: BoundingBoxRequest,
        expand: bool,
    ) -> Result<BoundingBoxes>;
    fn approximate_curve(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
    ) -> Result<CompositeApproximation>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
    fn compute_projected_loop_orientation(
        k: &Kernel,
        curves: &[Curve],
        senses: &[bool],
        normal: Vec3,
        bounds: Option<&mut Extent2d>,
    ) -> Result<OrientType>;
}

impl CompositeCurveInGeometry8 for CompositeCurve {
    /// The copy constructor (and `Copy`): every segment curve copied with
    /// [`Curve::copy`].
    ///
    /// # Errors
    ///
    /// Those of [`Curve::copy`] (upstream ignores them and keeps a `NULL` segment).
    fn copy(&self, k: &Kernel) -> Result<Self> {
        let mut segments = Vec::with_capacity(self.segments.len());
        for s in &self.segments {
            segments.push(CompositeCurveSegment {
                transition: s.transition,
                same_sense: s.same_sense,
                curve: s.curve.copy(k)?,
                gap_start: s.gap_start,
                gap_end: s.gap_end,
                owns_curve: false,
            });
        }
        Ok(Self {
            dim: self.dim,
            segments,
            closed: self.closed,
        })
    }

    /// `GetKnots`: the first segment's unique knots and multiplicities; without
    /// segments, none.
    ///
    /// # Errors
    ///
    /// Those of the segments' [`Curve::knots`]; `InvalidInput` for two or more
    /// segments or with `interval` (upstream reads out of bounds, see the module
    /// docs).
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)> {
        // no work - no segments
        let Some((first, rest)) = self.segments.split_first() else {
            return Ok((Vec::new(), Vec::new()));
        };

        let (knots, mults) = first.curve.knots(k, interval)?;

        // for every subsequent interval
        if let Some(this) = rest.first() {
            // next segment knots
            this.curve.knots(k, None)?;

            // knot offset: upstream reads rKnots[GetSize()], one past the end
            return Err(SolidError::invalid_input(
                OP_KNOTS,
                "two or more segments: upstream reads the knot array past its end",
            ));
        }

        // trim output to OptIvl: the unsigned loop `ii >= 0` never ends
        if interval.is_some() {
            return Err(SolidError::invalid_input(
                OP_KNOTS,
                "interval given: upstream's unsigned loop reads past the knot array",
            ));
        }
        Ok((knots, mults))
    }

    /// `CalculateBoundingBox`: the union of the segments' boxes over `interval`.
    ///
    /// Each valid segment's composite span is stacked end to end starting at the first
    /// segment's `natural_interval().min()` (matching [`Self::natural_interval`] and
    /// [`Self::make_composite_nurb`]), intersected with `interval`, and mapped back onto
    /// the segment's own natural interval (reversing within `[min, max]` when
    /// `!same_sense`) before querying the segment's boxes; segment box evaluation and
    /// unioning (including [`PolarBox`] tangent sense on reversed segments) are otherwise
    /// unchanged (`WR-34`, `#2135`; upstream shifts each segment's natural interval by
    /// the summed lengths of the previous segments, starting at `0`, and takes the
    /// segment's boxes over that shifted interval directly).
    ///
    /// The axis aligned box starts uninitialised, the pseudo box initialised and the
    /// polar box reset; the first pseudo union takes the segment box's basis.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when `req.normal` is false (upstream writes `*pBBox`
    /// regardless); those of the polar box union; [`SolidError::Unported`] from the
    /// segments.
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        req: BoundingBoxRequest,
        expand: bool,
    ) -> Result<BoundingBoxes> {
        if !req.normal {
            return Err(SolidError::invalid_input(
                OP_BOX,
                "the axis aligned box is always written upstream",
            ));
        }

        // init output
        let mut bbox = Extent3d::new();
        bbox.init();
        let mut pseudo = PseudoBox::new();
        pseudo.init();
        let mut polar = PolarBox::new();
        polar.reset();

        // locals
        let mut first_union = true;
        let mut this_bbox = Extent3d::new();
        let mut this_pseudo = PseudoBox::new();
        let mut this_polar = PolarBox::new();
        let mut next_comp_start: Option<f64> = None;

        // for every interval
        for s in &self.segments {
            let tgt_ivl = fixed_segment_target_interval(
                s.curve.natural_interval(),
                s.same_sense,
                *interval,
                &mut next_comp_start,
            );

            // when TgtIvl is not negative
            if !tgt_ivl.has_negative_length() {
                // get its bounding boxes (status ignored upstream)
                if let Some(b) = ignored(s.curve.calculate_bounding_box(k, &tgt_ivl, req, expand))?
                {
                    if let Some(n) = b.normal {
                        this_bbox = n;
                    }
                    if let Some(p) = b.pseudo {
                        this_pseudo = p;
                    }
                    if let Some(p) = b.polar {
                        this_polar = p;
                    }
                }

                // union bounding boxes
                bbox = bbox.union(&this_bbox);
                if req.pseudo {
                    let basis = if first_union {
                        *this_pseudo.basis()
                    } else {
                        *pseudo.basis()
                    };
                    let current = pseudo;
                    current.union_into(&this_pseudo, &basis, &mut pseudo);
                }
                if req.polar {
                    polar.union_assign(&this_polar)?;
                }

                // mark state - done with first union
                first_union = false;
            }
        }

        Ok(BoundingBoxes {
            normal: Some(bbox),
            pseudo: req.pseudo.then_some(pseudo),
            polar: req.polar.then_some(polar),
        })
    }

    /// `ApproximateCurve`: every segment approximated by a B-spline
    /// ([`convert_to_bspline_curves`] with `approx_tol_3d`, B-splines copied, not
    /// matching the parameterisation), joined into one curve
    /// ([`BSplineCurve::create_by_joining`]); a joined curve that is not valid
    /// (typically C0 in its interior) is dropped. The maximum gap is the largest of
    /// the interior end gaps and the segment approximation errors.
    ///
    /// # Errors
    ///
    /// Those of the join (upstream then dereferences a `NULL` curve) and of the
    /// joined curve's `AssertValid`; [`SolidError::Unported`] from the segment
    /// approximations.
    fn approximate_curve(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
    ) -> Result<CompositeApproximation> {
        // init output
        let mut max_gap = 0.0;

        // locals
        let n = self.segments.len();
        let mut min_cont_type = ContinuityType::CInfinity;
        let mut orig_segments: Vec<&Curve> = Vec::with_capacity(n);

        // gather the segments
        for (ii, s) in self.segments.iter().enumerate() {
            // build segment array
            orig_segments.push(&s.curve);

            // min continuity
            if ii + 1 < n && (s.transition as i32) < (min_cont_type as i32) {
                min_cont_type = s.transition;
            }

            // max gap
            if ii + 1 < n && s.gap_end > max_gap {
                max_gap = s.gap_end;
            }
        }

        // approximate every segment as a BSpline
        let (mut approx_segments, gaps) =
            convert_to_bspline_curves(k, &orig_segments, approx_tol_3d, false, true)?;

        // max achieved tol (entries past the approximations made read the zeros
        // upstream's array was cleared to)
        for ii in 0..n {
            let g = gaps.get(ii).copied().unwrap_or(0.0);
            if g > max_gap {
                max_gap = g;
            }
        }

        // join the Approximations as a single curve
        let mut bsplines = Vec::with_capacity(approx_segments.len());
        for c in approx_segments.drain(..) {
            bsplines.push(bspline_part(c)?);
        }
        let joined = BSplineCurve::create_by_joining(&mut bsplines, None)?;

        // check for valid curve - many might be C0 in their interiors
        let valid = joined.assert_valid(k, None, false, ObjectKey(0))?;
        Ok(CompositeApproximation {
            curve: valid.then_some(joined),
            max_gap,
        })
    }

    /// `Transform`: every segment curve rotated and moved by `rotate_n_move` after
    /// the optional scale; nothing for the identity.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the segments (their other failures are ignored,
    /// as upstream).
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_at_depth(k, rotate_n_move, scale, 0)
    }

    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        for s in &mut self.segments {
            ignored(
                s.curve
                    .transform_at_depth(k, rotate_n_move, scale, depth + 1),
            )?;
        }
        Ok(())
    }

    /// `ComputeProjectedLoopOrientation`: the orientation of the loop of `curves`
    /// (curve `i` taken reversed when `senses[i]` is false) projected along
    /// `normal`. Each of three passes samples the curves (linear curves by their end
    /// points, others by tessellation to 10, 1 and 0.1 degrees; curves that fail to
    /// tessellate are skipped), sums the signed area of the polygon about its first
    /// point and compares it with a rough area of the polygon's box: a ratio above
    /// `0.01` (`1e-6` in the last pass) is counter-clockwise ([`OrientType::Same`]),
    /// below its negative clockwise ([`OrientType::Opposite`]); a ratio changing sign
    /// between passes, or no decision, is [`OrientType::Unknown`] (zero area). With
    /// `bounds`, every sample's `(x, y)` is added to it.
    ///
    /// # Errors
    ///
    /// Those of the end point evaluations; `InvalidInput` for fewer senses than
    /// curves or an empty polygon (upstream reads past the arrays);
    /// [`SolidError::Unported`] from the linearity test and the tessellation.
    fn compute_projected_loop_orientation(
        k: &Kernel,
        curves: &[Curve],
        senses: &[bool],
        normal: Vec3,
        mut bounds: Option<&mut Extent2d>,
    ) -> Result<OrientType> {
        // locals
        let mut bsc_poly: Vec<Point3> = Vec::new();
        let mut angle_deg = 100.0;

        // (see below)
        let mut prev_ratio = 0.0;

        // Do 3 iterations, getting a more accurate tessellation each time.
        for iter in 0..3u32 {
            // init locals - reduce angle limit
            let mut polygon: Vec<Point3> = Vec::new();
            bsc_poly.clear();
            angle_deg /= 10.0; // For a more accurate tessellation.

            // Tessellate every curve.
            for (this_curve, bsc) in curves.iter().enumerate() {
                // For lines, we need only the two end points.
                if bsc.is_linear(k, EFF_ZERO, false)?.linear {
                    let ivl = bsc.natural_interval();
                    let p0 = bsc.evaluate_point(k, ivl.min())?;
                    bsc_poly.clear();
                    bsc_poly.push(p0);
                    let p1 = bsc.evaluate_point(k, ivl.max())?;
                    bsc_poly.push(p1);
                } else {
                    // tesselate curve to current dAngleDeg - skip failures
                    match bsc.tessellate(k, &bsc.natural_interval(), 0.0, angle_deg, 3) {
                        Ok(t) => bsc_poly = t.points,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => continue,
                    }
                }

                // when asked - build UVBoundingBox of all SamplePoints
                if let Some(b) = bounds.as_deref_mut() {
                    for p in &bsc_poly {
                        b.add_point(Point2::new(p.x, p.y));
                    }
                }

                // add every CurveSamplePoints found to growing polygon
                let sense = *senses.get(this_curve).ok_or_else(|| {
                    SolidError::invalid_input(OP_ORIENT, "fewer senses than curves")
                })?;
                if sense {
                    polygon.extend_from_slice(&bsc_poly);
                } else {
                    // Opposite orientation of curve
                    polygon.extend(bsc_poly.iter().rev());
                }
            }

            // Check polygon has more than 3 points (an assertion upstream)
            let num_points = polygon.len();
            let Some((&first, rest)) = polygon.split_first() else {
                return Err(SolidError::invalid_input(OP_ORIENT, "empty loop polygon"));
            };

            // We're going to calculate a 3d bounding box, to compare against our
            // calculated loop area (to make a relative check instead of absolute).
            let mut bbox = Extent3d::new();

            // We'll also need to know which is the smallest component of the
            // direction vector.
            let mut smallest_component = 0;
            let mut smallest_val = normal.x.abs();
            if normal.y.abs() < smallest_val {
                smallest_component = 1;
                smallest_val = normal.y.abs();
            }
            if normal.z.abs() < smallest_val {
                smallest_component = 2;
            }

            // init polygon walk parameters
            let mut total_area = 0.0;
            let point1 = first;

            // Accumulate bounding box.
            bbox.add_point(point1);

            // use a point near the polygon: the start point
            let base_pt = first;

            let vec1 = point1 - base_pt;
            let mut vec1_proj = vector_project_to_plane(vec1, normal);

            // For every pair of polygon points - total the polygon area.
            for &point2 in rest {
                bbox.add_point(point2);
                let vec2 = point2 - base_pt;
                let vec2_proj = vector_project_to_plane(vec2, normal);

                // twice the signed area of the triangle base point, point1, point2
                let cross = vec1_proj.cross(vec2_proj);
                total_area += cross.dot(normal);

                // continue the walk
                vec1_proj = vec2_proj;
            }

            // the box 'area': extent along the direction most nearly perpendicular
            // to the normal times the diagonal of the other two (as upstream, the
            // third case pairs X with Z)
            let (extent, diagonal) = match smallest_component {
                0 => (bbox.x_length(), Vec2::new(bbox.y_length(), bbox.z_length())),
                1 => (bbox.y_length(), Vec2::new(bbox.z_length(), bbox.x_length())),
                _ => (bbox.z_length(), Vec2::new(bbox.x_length(), bbox.z_length())),
            };

            // If either dimension of the bounding box is 'zero', then the area is zero.
            let tol1 = EFF_ZERO;
            let diag_len = diagonal.length();
            let box_area = if extent > tol1 && diag_len > tol1 {
                extent * diag_len
            } else {
                0.0
            };

            let tol2 = EFF_ZERO_SQ * num_points as f64;
            let ratio = if box_area > total_area.abs() * tol2 {
                total_area / box_area
            } else {
                0.0
            };

            // the sampling is noisy: a big tolerance first, a tight one at the end
            let mut tol3 = 0.01;
            if iter >= 2 {
                tol3 = 0.000_001;
            }

            // a sign change between iterations means zero area
            if iter > 0 && ratio * prev_ratio < 0.0 {
                return Ok(OrientType::Unknown);
            }
            prev_ratio = ratio;

            if ratio > tol3 {
                return Ok(OrientType::Same); // Positive means CCW.
            } else if ratio < -tol3 {
                return Ok(OrientType::Opposite);
            }
        }

        // the loop has zero area
        Ok(OrientType::Unknown)
    }
}

/// `sm_convert_to_BSplineCurves`: each curve approximated by a B-spline over its
/// natural interval (`ApproximateCurve` with the interval ends as breaks,
/// analytics made when possible, `match_pz`, `just_copy_bsplines`), with the
/// largest sampled error of each. Curves whose approximation fails are skipped. A
/// curve that reports no error repeats the previous curve's (`0` for the first).
///
/// # Errors
///
/// [`SolidError::Unported`] from the approximations.
pub fn convert_to_bspline_curves(
    k: &Kernel,
    curves: &[&Curve],
    approx_tol_3d: f64,
    match_pz: bool,
    just_copy_bsplines: bool,
) -> Result<(Vec<Curve>, Vec<f64>)> {
    let (out, gaps, _) =
        convert_to_bspline_curves_indexed(k, curves, approx_tol_3d, match_pz, just_copy_bsplines)?;
    Ok((out, gaps))
}

/// [`convert_to_bspline_curves`], also returning the index in `curves` each
/// approximation was made from (the offsetters move the source curve's offset map
/// attribute to it, as upstream's `RemoveAttribute` / `AddAttribute`).
///
/// # Errors
///
/// [`SolidError::Unported`] from the approximations.
pub fn convert_to_bspline_curves_indexed(
    k: &Kernel,
    curves: &[&Curve],
    approx_tol_3d: f64,
    match_pz: bool,
    just_copy_bsplines: bool,
) -> Result<(Vec<Curve>, Vec<f64>, Vec<usize>)> {
    // init output
    let mut out = Vec::new();
    let mut gaps = Vec::new();
    let mut sources = Vec::with_capacity(curves.len());

    // locals
    let mut max_gap = 0.0;
    let opts = ApproximateCurveOptions {
        create_analytics: true,
        match_parameterization: match_pz,
        just_copy_bsplines,
    };

    // for every curve - approx with BSplineCurve
    for (index, c) in curves.iter().enumerate() {
        let ivl = c.natural_interval();
        let breaks = [ivl.min(), ivl.max()];

        // approximate the curve; delete anything a failure made, but don't quit
        if let Some(a) = ignored(c.approximate_curve(k, &breaks, approx_tol_3d, &opts))? {
            if let Some(g) = a.achieved_tol {
                max_gap = g;
            }
            out.push(a.curve);
            gaps.push(max_gap);
            sources.push(index);
        }
    }
    Ok((out, gaps, sources))
}
