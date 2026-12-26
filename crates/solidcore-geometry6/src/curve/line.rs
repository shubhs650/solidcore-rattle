// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::line` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::curve::line::*;

use crate::curve::curve::Curve;
use crate::curve::curve::CurveKind;
use crate::curve::ellipse::Ellipse;
use crate::error::curve::{CurveFailure, FastDropBlock, JoinCheck};
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::assert_array::labels::{self, SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE};
use crate::geom::assert_array::{AssertArray, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, line_point_distance};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero, tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, INFINITE_PARAMETER, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p3::DerivedOverrides;
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, BoundingBoxRequest, BoundingBoxes, Ends, Tessellation,
};
use crate::nurbs::b_spline_curve_n_lib::{InValueType, TrimMode};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::nurbs_crv::allocate_nurb_curve;
use crate::surface::surface::Surface;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

/// `SmCurve::IsLine` answer of the other curve of [`Line::join_with`].
fn other_is_line(other: &Curve, num_samples: u64, tol: f64) -> Result<bool> {
    match other.kind() {
        CurveKind::Line(_) => Ok(true),
        CurveKind::BSpline(b) => Ok(b.is_line(num_samples, tol)?.is_some()),
        CurveKind::Hyperbola(h) => Ok(h.base().is_line(num_samples, tol)?.is_some()),
        CurveKind::Ellipse(e) => Ok(e.base().is_line(num_samples, tol)?.is_some()),
        CurveKind::Parabola(p) => Ok(p.base().is_line(num_samples, tol)?.is_some()),
        // curves that are not an SmBSplineCurve
        _ => Err(SolidError::invalid_input(
            OP_JOIN,
            "the other curve is not an SmBSplineCurve",
        )),
    }
}

/// `GetEnds` of the other curve of [`Line::join_with`].
fn other_ends(other: &Curve) -> Result<Ends> {
    match other.kind() {
        CurveKind::Line(l) => l.ends_copy(),
        CurveKind::BSpline(b) => b.ends(),
        CurveKind::Hyperbola(h) => h.base().ends(),
        CurveKind::Ellipse(e) => e.base().ends(),
        CurveKind::Parabola(p) => p.base().ends(),
        // curves that are not an SmBSplineCurve
        _ => Err(SolidError::invalid_input(
            OP_JOIN,
            "the other curve is not an SmBSplineCurve",
        )),
    }
}

/// Methods of [`Line`] that need more than its own crate has.
pub trait LineInGeometry6: Sized {
    fn join_with(
        &mut self,
        join_end_this: u64,
        other: &Curve,
        join_end_other: u64,
        gap_tolerance: Option<f64>,
    ) -> Result<()>;
}

impl LineInGeometry6 for Line {
    /// Joins `other` (a B-spline or line, end `join_end_other`: 0 start, 1 end) onto
    /// this line at `join_end_this` by extending the analytic domain
    /// (`JoinWith`). The join points must be within `gap_tolerance` (default
    /// `length * sqrt(SM_EFF_ZERO) * 1000`), `other` must be a line collinear with
    /// this one.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the curves cannot be joined; those of the other curve's queries
    /// ([`SolidError::Unported`] from `SmCurve::IsLine` for some B-splines).
    fn join_with(
        &mut self,
        join_end_this: u64,
        other: &Curve,
        join_end_other: u64,
        gap_tolerance: Option<f64>,
    ) -> Result<()> {
        // We'll need these:
        let ivl1 = self.natural_interval();
        let this_len = self.length(&ivl1);

        // Get a tolerance to use.
        let tol = gap_tolerance.unwrap_or(this_len * EFF_ZERO_SQRT * 1000.0);
        if !tol.is_finite() || tol < 0.0 {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinToleranceInvalid { tolerance: tol },
            ));
        }

        // Grab all end points here.
        self.ensure_nurb(None)?;
        let this_ends = self.base.ends()?;
        let (mut this_common, mut this_end) = (this_ends.start, this_ends.end);
        let other_ends = other_ends(other)?;
        let (mut other_common, mut other_end) = (other_ends.start, other_ends.end);
        if ![this_common, this_end, other_common, other_end]
            .into_iter()
            .all(point_is_finite)
        {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinEndpointNonFinite,
            ));
        }

        // Sort out which are the common point vs. the new end points.
        if join_end_this == 1 {
            core::mem::swap(&mut this_common, &mut this_end);
        }
        if join_end_other == 1 {
            core::mem::swap(&mut other_common, &mut other_end);
        }

        // Check join-point distance.
        let join_gap = rescaled_distance(this_common, other_common);
        if !join_gap.is_finite() || join_gap > tol {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinMismatch {
                    check: JoinCheck::JoinPoint,
                    off: join_gap,
                    tolerance: tol,
                },
            ));
        }

        // Other curve must be linear.
        if !other_is_line(other, 5, tol)? {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinOtherNotStraight { tolerance: tol },
            ));
        }

        // `this_common` must lie within `tol` of the chord between the outer endpoints, and the
        // chord itself must be non-degenerate so the joined line has a well-defined unit
        // direction. `other_common` is not checked: it lies within `join_gap <= tol` of
        // `this_common`, and both common points go away in the join. Validate everything
        // before mutating `self`.
        let whole_line_vec = other_end - this_end;
        let Some((whole_len, whole_unit)) = rescaled_length_and_unit(whole_line_vec) else {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinChordDegenerate {
                    length: rescaled_distance(this_end, other_end),
                },
            ));
        };
        if whole_len <= EFF_ZERO {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinChordDegenerate { length: whole_len },
            ));
        }
        let dist_to_chord = |pt: Point3| -> f64 {
            let rel = pt - this_end;
            let proj = rel.dot(whole_unit);
            rescaled_distance(whole_unit * proj, rel)
        };
        let dist_this = dist_to_chord(this_common);
        if !dist_this.is_finite() || dist_this > tol {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinMismatch {
                    check: JoinCheck::Collinear,
                    off: dist_this,
                    tolerance: tol,
                },
            ));
        }

        // Length of other curve's param range will be ours, scaled by the 3d lengths.
        let other_len = rescaled_distance(other_common, other_end);
        let step_ivl = self.step_interval();
        let step_len = step_ivl.length();
        if !this_len.is_finite()
            || this_len <= EFF_ZERO
            || !other_len.is_finite()
            || !step_len.is_finite()
            || step_len <= EFF_ZERO
        {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinSegmentLengthInvalid {
                    this_len,
                    other_len,
                    step_len,
                },
            ));
        }
        let delta_param = step_len * (other_len / this_len);
        let expected_domain_len = step_len + delta_param;
        if !delta_param.is_finite()
            || !expected_domain_len.is_finite()
            || expected_domain_len <= EFF_ZERO
        {
            return Err(SolidError::curve(
                OP_JOIN,
                CurveFailure::JoinIntervalInvalid {
                    delta_param,
                    domain_len: expected_domain_len,
                },
            ));
        }

        // Join ends refer to NURBS parameters. For an inside-out line, its NURBS
        // start is the analytic end, so extend the opposite end of the STEP interval.
        let extend_step_min = (join_end_this == 0) != self.inside_out;
        let new_param = if extend_step_min {
            step_ivl.min() - delta_param
        } else {
            step_ivl.max() + delta_param
        };
        let mut new_domain = step_ivl;
        new_domain.add_value(new_param);

        // Not upstream: extending `self` along its original ray amplifies the collinearity
        // offset at `this_common` by `(L1 + L2) / L1` at `other_end`, which can place the
        // joined line's far end farther than `tol` from `other_end`. Refitting to the chord
        // between `this_end` and `other_end` keeps both outer endpoints exact (up to
        // coordinate-scale rounding) and bounds both join endpoints' deviations by `tol`.
        // When `anal_domain` sits far from zero, storing `point` at parameter 0 would lose
        // endpoint digits to cancellation; in that case re-anchor the domain at `0`.
        let (start, end) = if join_end_this == 1 {
            (this_end, other_end)
        } else {
            (other_end, this_end)
        };
        let (anchor, other_anchor) = if self.inside_out {
            (end, start)
        } else {
            (start, end)
        };
        let dir = if (join_end_this == 1) == self.inside_out {
            -whole_unit
        } else {
            whole_unit
        };
        let coord_scale = [
            anchor.x.abs(),
            anchor.y.abs(),
            anchor.z.abs(),
            other_anchor.x.abs(),
            other_anchor.y.abs(),
            other_anchor.z.abs(),
            whole_len,
        ]
        .into_iter()
        .fold(1.0_f64, f64::max);
        let endpoint_round = gamma(64) * coord_scale;

        let candidate_len = new_domain.length();
        let candidate_scale = whole_len / candidate_len;
        let candidate_point = anchor - dir * (candidate_scale * new_domain.min());
        let eval_min = candidate_point + new_domain.min() * dir * candidate_scale;
        let eval_max = candidate_point + new_domain.max() * dir * candidate_scale;
        let domain_ok = candidate_len.is_finite()
            && candidate_len > EFF_ZERO
            && candidate_scale.is_finite()
            && (candidate_len - expected_domain_len).abs() <= gamma(16) * expected_domain_len
            && rescaled_distance(eval_min, anchor) <= endpoint_round
            && rescaled_distance(eval_max, other_anchor) <= endpoint_round;

        let (final_domain, final_scale, final_point) = if domain_ok {
            (new_domain, candidate_scale, candidate_point)
        } else {
            let reanchored = Extent1d::from_min_max(0.0, expected_domain_len);
            let scale = whole_len / expected_domain_len;
            if !scale.is_finite() || scale <= 0.0 {
                return Err(SolidError::curve(
                    OP_JOIN,
                    CurveFailure::JoinScaleInvalid { scale },
                ));
            }
            (reanchored, scale, anchor)
        };

        self.anal_domain = final_domain;
        self.vector = dir;
        self.scale = final_scale;
        self.point = final_point;

        // And update the Nurbs.
        ignore_status(self.make_nurb_owned(None))
    }
}
