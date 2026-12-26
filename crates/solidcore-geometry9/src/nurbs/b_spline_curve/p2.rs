// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p2::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p2::*;
pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p2::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::curve::offset_curve::OffsetCurve;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::triangle_area_squared;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::{Planar, PseudoBox};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol, ANG_TOL_DEG, ZONE_TOL_3D};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{
    split_cubic_bezier, split_quadratic_bezier, BSplineCurve, BSplineCurveForm, CanonicalData,
    KnotType, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::geom::dist_cpt_cpt;
use crate::nurbs::knots::{Side, MAX_DEGREE};
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::{allocate_nurb_curve, is_ncrv_degenerate, to_euclid};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

/// `SmCurve::IsClosed(crInterval, dTolerance = 0.0)` of `curve`.
fn curve_is_closed(k: &Kernel, curve: &BSplineCurve, interval: &Extent1d) -> Result<bool> {
    crate::curve::curve::p4::is_closed_base(k, curve, interval, 0.0)
}

/// `SmOffsetCurve(3, curve, ivl, normal, dist)` approximated with
/// `ApproximateCurve(ctx, {ivl.min, ivl.max}, tol, gap, approx, ...)`: the
/// approximation and its maximum gap.
fn offset_curve_approximation(
    k: &Kernel,
    curve: &BSplineCurve,
    interval: &Extent1d,
    normal: Vec3,
    distance: f64,
    approx_tol_3d: f64,
    match_parameterization: bool,
) -> Result<(BSplineCurve, f64)> {
    let off = OffsetCurve::new(
        3,
        Curve::from(curve.clone()),
        *interval,
        normal,
        distance,
        false,
    )?;
    let breaks = [interval.min(), interval.max()];
    approximate_curve(
        k,
        &Curve::from(off),
        &breaks,
        approx_tol_3d,
        match_parameterization,
    )
}

/// `SmCurve::ApproximateCurve(ctx, breaks, tol, gap, approx, ...)` of `curve`: the
/// approximation and its maximum gap, with `bOptCreateAnalytics` `false` and
/// `match_parameterization` in its own slot (not upstream, WR-37: upstream passes the
/// caller's `bOptMatchParameterization` in the `bOptCreateAnalytics` slot and `FALSE`
/// for matching the parameterization).
fn approximate_curve(
    k: &Kernel,
    curve: &Curve,
    breaks: &[f64],
    approx_tol_3d: f64,
    match_parameterization: bool,
) -> Result<(BSplineCurve, f64)> {
    const OP: &str = "nurbs::b_spline_curve::p2::approximate_curve";
    let opts = crate::curve::curve::p1::ApproximateCurveOptions {
        create_analytics: false,
        match_parameterization,
        just_copy_bsplines: false,
    };
    let r = curve.approximate_curve(k, breaks, approx_tol_3d, &opts)?;
    // (a degenerate offset leaves upstream's dMaxGap3d uninitialized)
    let gap = r.achieved_tol.ok_or(SolidError::InvalidInput {
        operation: OP,
        reason: "maximum gap never written (degenerate offset curve)",
    })?;
    match r.curve.into_kind() {
        CurveKind::BSpline(c) => Ok((c, gap)),
        _ => Err(SolidError::InvalidInput {
            operation: OP,
            reason: "approximation is not a B-spline",
        }),
    }
}

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry9: Sized {
    fn create_simple_offset(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        offset_plane_normal: Vec3,
        offset_distance: f64,
        match_parameterization: bool,
    ) -> Result<(Self, f64)>;
    fn create_simple_offset_with(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        offset_plane_normal: Vec3,
        offset_distance: f64,
        match_parameterization: bool,
        is_arc: &IsArcFn<'_>,
    ) -> Result<(Self, f64)>;
    fn has_repeated_end_control_points(&self, k: &Kernel, tol: f64) -> Result<bool>;
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent1d>;
}

impl BSplineCurveInGeometry9 for BSplineCurve {
    /// An approximation of the offset of the curve by `offset_distance` in the plane
    /// with normal `offset_plane_normal` (to the right seen from its positive side),
    /// within `approx_tol_3d`, and the maximum gap of the approximation
    /// (`CreateSimpleOffset`). Arcs in the offset plane are offset exactly (a radius
    /// below the tolerance gives a point curve).
    ///
    /// `match_parameterization` is forwarded to `ApproximateCurve` in its own slot, with
    /// `false` for analytic arc creation (not upstream, WR-37: upstream passes it in the
    /// `bOptCreateAnalytics` slot and `FALSE` for parameterisation matching).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a zero normal or a curve with a knot of continuity C0 or
    /// less; `SM_ERR` without a NURB; [`SolidError::Unported`] for curves with interior
    /// knots (`SmCurve::EvaluateContinuity`), the arc test (`SmCurve::IsArc`) and the
    /// offset approximation (`SmOffsetCurve`).
    fn create_simple_offset(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        offset_plane_normal: Vec3,
        offset_distance: f64,
        match_parameterization: bool,
    ) -> Result<(Self, f64)> {
        self.create_simple_offset_with(
            k,
            approx_tol_3d,
            offset_plane_normal,
            offset_distance,
            match_parameterization,
            &|c, n, tol| curve_is_arc(k, c, n, tol),
        )
    }

    /// [`BSplineCurve::create_simple_offset`] run for a class derived from
    /// `SmBSplineCurve` whose virtual `IsArc(lNumberOfSamplePoints, dTol, ..)` is
    /// `is_arc` (frame, radius, start and end angle in degrees).
    ///
    /// # Errors
    ///
    /// As [`BSplineCurve::create_simple_offset`], and those of `is_arc`.
    fn create_simple_offset_with(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        offset_plane_normal: Vec3,
        offset_distance: f64,
        match_parameterization: bool,
        is_arc: &IsArcFn<'_>,
    ) -> Result<(Self, f64)> {
        // return SM_ERR_INVALID_INPUT when length of crOffsetPlaneNormal is zero
        let normal_len_sq = offset_plane_normal.length_squared();
        if normal_len_sq < EFF_ZERO_SQ || normal_len_sq.is_nan() {
            return Err(invalid(OP_OFFSET, "zero offset plane normal"));
        }

        // return SM_ERR_INVALID_INPUT when curve's internal continuities are less than C0
        let (min_continuity, _) = self.calculate_continuities(k, ANG_TOL_DEG)?;
        if (min_continuity as i32) <= (ContinuityType::C0 as i32) {
            return Err(invalid(OP_OFFSET, "curve continuity C0 or less"));
        }

        // do arc-offset directly
        if let Some((mut frame, mut radius, start_ang, end_ang)) =
            is_arc(self, 11, approx_tol_3d / 100.0)?
        {
            let z = frame.z_axis();
            let angle = z.angle_between(offset_plane_normal)?;
            if angle < EFF_ZERO_SQRT || angle > PI - EFF_ZERO_SQRT {
                if z.dot(offset_plane_normal) > 0.0 {
                    radius += offset_distance;
                } else {
                    radius -= offset_distance;
                }
                if radius < 0.0 {
                    radius *= -1.0;
                    let (origin, x_axis, y_axis) = frame.canonical();
                    // (status ignored upstream; passed on as the fork,
                    // tangency-labs/smlib 8843967)
                    frame.set_canonical(origin, -x_axis, -y_axis)?;
                }
                if radius < approx_tol_3d {
                    // Offset is a degenerate curve.
                    let c = Self::create_degenerate_curve(3, frame.origin())?;
                    return Ok((c, 0.0));
                }
                let mut c = Self::create_circle_segment(
                    3,
                    &frame,
                    radius,
                    start_ang,
                    end_ang,
                    NurbCircleParam::Quadratic,
                )?;
                let orig_ivl = self.natural_interval();
                c.edit_parameterization(&orig_ivl)?;
                return Ok((c, 0.0));
            }
        }

        // Create an implicit offset and approximate it
        let ivl = self.natural_interval();
        offset_curve_approximation(
            k,
            self,
            &ivl,
            offset_plane_normal,
            offset_distance,
            approx_tol_3d,
            match_parameterization,
        )
    }

    /// Whether the curve is not degenerate and has coincident control points (within
    /// `tol`, or `SM_ZONE_TOL_3D` when `tol <= 0`) at either end
    /// (`HasRepeatedEndControlPoints`; upstream default `tol` is `SM_ZONE_TOL_3D`).
    /// False without a NURB.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from [`BSplineCurve::is_degenerate`].
    fn has_repeated_end_control_points(&self, k: &Kernel, tol: f64) -> Result<bool> {
        // no work - no BSplineCurve representation
        let Some(cur) = self.nurb.as_ref() else {
            return Ok(false);
        };

        // no work - degenerate curve
        if self.is_degenerate(k, EFF_ZERO, None)? {
            return Ok(false);
        }

        // no work - less than three control points
        let i_n = cur.n();
        if i_n < 2 {
            return Ok(false);
        }

        // pick tolerance
        let tolerance = if tol > 0.0 { tol } else { ZONE_TOL_3D };

        // spacing between CPts at either end of the curve
        let pw = cur.cpts();
        let at = |i: usize| {
            pw.get(i)
                .copied()
                .ok_or_else(|| invalid(OP_REPEATED, "control point index out of range"))
        };
        let start_cpt_dist = dist_cpt_cpt(at(0)?, at(1)?);
        let end_cpt_dist = dist_cpt_cpt(at(i_n - 1)?, at(i_n)?);

        // CPt pairs at either end of the curve are coincident checks
        let start_repeat = is_zero_to_tol(start_cpt_dist, tolerance);
        let end_repeat = is_zero_to_tol(end_cpt_dist, tolerance);
        Ok(start_repeat || end_repeat)
    }

    /// The largest reasonable domain for extensions (`GetMaxAnalyticDomain`): the
    /// natural interval, expanded relatively by 100 (degree 1), 1 (degree 2) or 0.5
    /// unless the curve is closed.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB.
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent1d> {
        let mut dom = self.natural_interval();

        // Do not extend closed curves.
        if curve_is_closed(k, self, &dom)? {
            return Ok(dom);
        }

        // Expansion depends on degree.
        let deg = self.degree()?;
        if deg == 1 {
            dom.expand_relative(100.0);
        } else if deg == 2 {
            dom.expand_relative(1.0);
        } else {
            dom.expand_relative(0.5);
        }
        Ok(dom)
    }
}
