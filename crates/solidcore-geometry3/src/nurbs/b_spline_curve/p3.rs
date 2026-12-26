// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;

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
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::tol3d;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{max2, max3, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::analysis::analysis_key;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_curve::p2::{BoundingBoxRequest, ControlPointForm};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::geom::dist_cpt_cpt;
use crate::nurbs::nurbs_crv::to_euclid;

/// `SmLine_TYPE` (`CURV_BASE_TYPE + 10`).
const LINE_TYPE: i64 = BSplineCurve::TYPE - 33 + 10;

/// Largest sample count [`BSplineCurve::is_segment_line`] accepts (a port bound,
/// far above upstream's callers; upstream evaluates any count).
pub const MAX_SEGMENT_SAMPLES: u64 = 1 << 20;

const OP_SCALE: &str = "nurbs::b_spline_curve::p3::BSplineCurve::create_by_scale_trans_rot";
const OP_SEG: &str = "nurbs::b_spline_curve::p3::BSplineCurve::is_segment_line";
const OP_CP: &str = "nurbs::b_spline_curve::p3::BSplineCurve::control_point";

/// The outputs of [`BSplineCurve::is_segment_line`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SegmentLine {
    /// The `SmBoolean` result: the segment is a line.
    pub is_line: bool,
    /// The curve start point and chord (`rLinePointArg`, `rLineVectorArg`), when
    /// upstream sets them (also for a short chord whose midpoint coincides with the
    /// ends, which is not reported as a line).
    pub line: Option<(Point3, Vec3)>,
}

/// The outputs of [`BSplineCurve::is_on_plane`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OnPlane {
    /// All curve points are within the tolerance of the plane (`rbIsOnPlaneArg`).
    pub on_plane: bool,
    /// The largest distance of the end, middle and control points to the plane
    /// (`rdMaxDistToPlaneArg`); `None` when a sample point is off the plane (upstream
    /// leaves it unset).
    pub max_dist: Option<f64>,
}

// ---- helpers ----------------------------------------------------------------------

pub fn invalid(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::InvalidInput { operation, reason }
}

impl BSplineCurve {
    /// A copy whose control points are moved along a blend of `start_vec` and
    /// `end_vec` (by their projection on the chord: `start_vec` at the start point,
    /// `end_vec` at the end point) and rotated by `rotation_deg` about the moved chord
    /// (`CreateByScaleTransRot`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a closed curve (end points within `SM_EFF_ZERO`) or without a NURB;
    /// `InvalidInput` (`SM_ERR_INVALID_INPUT`) when the moved end points coincide.
    pub fn create_by_scale_trans_rot(
        &self,
        start_vec: Vec3,
        end_vec: Vec3,
        rotation_deg: f64,
    ) -> Result<Self> {
        let ivl = self.natural_interval();
        let start = self.evaluate_point(ivl.min())?;
        let end = self.evaluate_point(ivl.max())?;

        if start.closer_than(EFF_ZERO, end) {
            return Err(SolidError::b_spline(OP_SCALE, BSplineFailure::EndsCoincide));
        }
        let mut res = self.clone();

        let start2 = start + start_vec;
        let end2 = end + end_vec;
        let rot_vec = (end2 - start2).unitize()?;

        let mut rot = Axis2Placement::default();
        rot.rotate_about_axis_at_point(rotation_deg * PI / 180.0, start2, rot_vec);

        let form = if res.is_rational()? {
            ControlPointForm::EuclideanRational
        } else {
            ControlPointForm::NonRational
        };

        // Now Let's go through and project each control point down onto
        // the line and use that to compute a transformation.
        let line_vec = end - start;
        for i in 0..res.number_control_points()? {
            let (pnt, weight) = res.control_point(form, i)?;
            // Parameter contains relative stength of start v.s. end.
            let param = line_closest_point(start, line_vec, pnt);
            // dParam may be outside [0, 1]: the effect of the vectors continues.
            let trans_vec = start_vec + param * (end_vec - start_vec);
            let pnt = pnt + trans_vec; // Move point
            let pnt = rot.transform_point(pnt); // Rotate point

            // Now put point back into curve
            res.set_control_point(form, i, pnt, weight)?;
        }
        Ok(res)
    }

    /// Whether the curve over `interval` is a line, from `sample_count` (at least 3)
    /// samples and the tolerance `tol` (`IsSegmentLine`): every interior sample within
    /// `tol` of the chord, and its derivative's sideways drift over a sample step
    /// within `tol`. A chord shorter than `tol` only checks the middle sample, and is
    /// never a line (the outputs are set when the middle coincides with the ends).
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB or when an evaluation fails; `InvalidInput` for more
    /// than [`MAX_SEGMENT_SAMPLES`] samples.
    pub fn is_segment_line(
        &self,
        interval: &Extent1d,
        sample_count: u64,
        tol: f64,
    ) -> Result<SegmentLine> {
        if self.nurb.is_none() {
            return Err(SolidError::b_spline(OP_SEG, BSplineFailure::NoNurbsForm));
        }
        let mut sample_count = sample_count;

        // curve end points
        let start_pt = self.evaluate_point(interval.min())?;
        let end_pt = self.evaluate_point(interval.max())?;

        // Used only if the chord length is substantial
        let chord = end_pt - start_pt;
        let mut unit_chord = Vec3::default(); // set if chord sane

        // If the chord is short wrt the tolerance, use only 3 points
        let chord_length = (start_pt - end_pt).length();
        let mut chord_short = false;

        // for endpoints close together (short lines and closed curves)
        if chord_length < tol {
            sample_count = 3;
            chord_short = true;
        } else {
            // unitize the chord (the status only feeds an assert)
            unit_chord = chord.unitize_or_z();
        }

        // When this curve is of type SmLine
        if self.is_kind_of(LINE_TYPE)? {
            // (SE(SM_ERR) only reports for a short chord)
            return Ok(SegmentLine {
                is_line: true,
                line: Some((start_pt, chord)),
            });
        }

        // Use no less than 3 points
        if sample_count < 3 {
            sample_count = 3;
        }
        // (port bound: upstream samples any count, spinning for absurd ones)
        if sample_count > MAX_SEGMENT_SAMPLES {
            return Err(SolidError::invalid_input(
                OP_SEG,
                "sample count above MAX_SEGMENT_SAMPLES",
            ));
        }

        // Evaluating the curve and its derivative in all internal points
        let mut i = 1u64;
        while i + 1 < sample_count {
            let param = interval.evaluate(i as f64 / (sample_count as f64 - 1.0));
            let pt_dir = self.evaluate(param, 1, true, false)?;
            let p0 = pt_dir.first().copied().unwrap_or(Vec3::UNDEF);
            let p1 = pt_dir.get(1).copied().unwrap_or(Vec3::UNDEF);

            // If the segment is short, check if the midpoint coincided with
            // the start/end points, and decide upon the result
            if chord_short {
                let di = (p0 - start_pt).length();
                if di > tol {
                    return Ok(SegmentLine {
                        is_line: false,
                        line: None,
                    });
                }
                // DANGER: line, degenerating to a single point (SE(SM_ERR) only
                // reports)
                return Ok(SegmentLine {
                    is_line: false,
                    line: Some((start_pt, chord)),
                });
            }

            // the chord is long now: check the distance between the curve point
            // and the assumed line
            let (dist, _) = line_point_distance(start_pt, chord, p0);
            if dist > tol {
                return Ok(SegmentLine {
                    is_line: false,
                    line: None,
                });
            }

            let deriv_len = p1.length();

            // we have no other clue wrt the world's resolution than the eps given to us
            if deriv_len > tol {
                let sin_angle = p1.cross(unit_chord).length() / deriv_len;
                let discr = sin_angle.abs() * chord_length / sample_count as f64;
                // the derivative should not cause a large departure from the line
                if discr > tol {
                    return Ok(SegmentLine {
                        is_line: false,
                        line: None,
                    });
                }
            }
            i += 1;
        }

        // If we are here, it should be a line
        Ok(SegmentLine {
            is_line: true,
            line: Some((start_pt, chord)),
        })
    }

    /// Control point `index` in `form` and its weight (`GetControlPoint`): through
    /// [`BSplineCurve::control_points_expert`] with a stride of 4 into `[_, _, 1, 1]`;
    /// a 2D curve gets `z = 0` and the weight from the third slot.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an index above `n` or a dimension below 2; `SM_ERR` without
    /// a NURB.
    pub fn control_point(&self, form: ControlPointForm, index: usize) -> Result<(Point3, f64)> {
        // Default for non-rational, 2d or 3d.
        let mut tmp = [0.0, 0.0, 1.0, 1.0];
        let vals = self.control_points_expert(form, index, index, 4)?;
        // the slots GetControlPointsExpert writes (the others keep their defaults)
        let written =
            2 + usize::from(self.dim > 2) + usize::from(form != ControlPointForm::NonRational);
        for (slot, v) in tmp.iter_mut().zip(&vals).take(written) {
            *slot = *v;
        }
        let [x, y, z, w] = tmp;
        let mut control_point = Vec3::new(x, y, z);
        let mut weight = w;
        if self.dim == 2 {
            control_point.z = 0.0;
            weight = z;
        }
        if vals.len() < written {
            return Err(invalid(OP_CP, "control point values missing"));
        }
        Ok((control_point, weight))
    }

    /// Whether the curve over `interval` (the natural interval for `None`) lies within
    /// `tol` of the plane through `plane_point` with normal `plane_normal`
    /// (`IsOnPlane`): its start, middle and end points, then (unless it is a line)
    /// the control points of the spans covering the interval.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB, when an evaluation fails or for a non-unit normal
    /// (`smgu_PlanePointDistance`); `GetPolygon`'s errors.
    pub fn is_on_plane(
        &self,
        plane_point: Point3,
        plane_normal: Vec3,
        tol: f64,
        interval: Option<&Extent1d>,
    ) -> Result<OnPlane> {
        let iv = match interval {
            Some(i) => *i,
            None => self.natural_interval(),
        };

        // get Curve start, mid, end points
        let start_pt = self.evaluate_point(iv.min())?;
        let end_pt = self.evaluate_point(iv.max())?;
        let mid_pt = self.evaluate_point(iv.evaluate(0.5))?;

        // project points to plane
        let proj_start_pt = point_project_to_plane(start_pt, plane_point, plane_normal);
        let proj_end_pt = point_project_to_plane(end_pt, plane_point, plane_normal);
        let proj_mid_pt = point_project_to_plane(mid_pt, plane_point, plane_normal);

        // get start, mid, end point distances to plane
        let st_discr = (start_pt - proj_start_pt).length();
        let end_discr = (end_pt - proj_end_pt).length();
        let mid_discr = (mid_pt - proj_mid_pt).length();

        // low work - points not on plane
        if st_discr > tol || end_discr > tol || mid_discr > tol {
            return Ok(OnPlane {
                on_plane: false,
                max_dist: None,
            });
        }

        // get max of 3 sample point distances - good enough for lines
        let mut max_dist = max3(st_discr, mid_discr, end_discr);

        // for nonLine curves - get max distance to controlPoint
        if !self.is_kind_of(LINE_TYPE)? {
            for pnt in self.polygon(&iv)? {
                let dist = plane_point_distance(plane_point, plane_normal, pnt)?;
                if dist > max_dist {
                    max_dist = dist;
                }
            }
        }

        Ok(OnPlane {
            on_plane: max_dist < tol,
            max_dist: Some(max_dist),
        })
    }

    /// Whether the control polygon of this 2D (UV trim) curve stays clear of a jump
    /// across a periodic boundary of the surface domain `surface_uv_domain`
    /// (`AssertNoPeriodicJump`): `false` when two consecutive control points differ by
    /// at least nine tenths of the domain length in a direction the surface is closed
    /// in (`surface_closed_u` / `surface_closed_v`). A curve that is not 2D, a surface
    /// closed in neither direction and a two-point polygon are `true`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB (upstream makes one or dereferences `NULL`; a plain
    /// B-spline cannot make one); those of [`BSplineCurve::polygon`].
    pub fn assert_no_periodic_jump(
        &self,
        surface_closed_u: bool,
        surface_closed_v: bool,
        surface_uv_domain: &Extent2d,
    ) -> Result<bool> {
        // return value
        let mut rtn = true;

        // no work - not 2d, not periodic
        if self.dim() != 2 || (!surface_closed_u && !surface_closed_v) {
            return Ok(true);
        }

        // get curve control points in 2d euclidean space (the NURB is made by the
        // caller, `assert_no_periodic_jump_of`, for the kinds that can make one)
        let ivl = self.natural_interval();
        let polygon = self.polygon(&ivl)?;

        // no work - single pair control point curves are assumed to not jump boundaries
        if polygon.len() == 2 {
            return Ok(true);
        }

        // get slightly shortened surface periods
        let period_u = 0.9 * surface_uv_domain.x_length();
        let period_v = 0.9 * surface_uv_domain.y_length();

        // for every pair of control Points
        for pair in polygon.windows(2) {
            let (Some(a), Some(b)) = (pair.first(), pair.get(1)) else {
                continue;
            };
            let jump_u = (b.x - a.x).abs();
            let jump_v = (b.y - a.y).abs();

            // look for a potential bad U Jump
            if surface_closed_u && jump_u >= period_u {
                rtn = false;
            }
            if surface_closed_v && jump_v >= period_v {
                rtn = false;
            }
        }

        // all done
        Ok(rtn)
    }
}
