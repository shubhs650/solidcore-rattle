// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p2::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p2::*;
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

/// `SmCurve::IsDegenerate` of `curve` over `interval`.
fn curve_is_degenerate(
    k: &Kernel,
    curve: &BSplineCurve,
    tol: f64,
    interval: Option<&Extent1d>,
) -> Result<bool> {
    crate::curve::curve::p4::is_degenerate_base(k, curve, tol, interval)
}

/// `SmCurve::IsArc(lNumberOfSamplePoints, dTol, ...)` of `curve` (its virtual
/// `IsDegenerate` is [`BSplineCurve::is_degenerate`]).
pub fn curve_is_arc(
    k: &Kernel,
    curve: &BSplineCurve,
    num_samples: u64,
    tol: f64,
) -> Result<Option<ArcData>> {
    crate::curve::curve::p5::is_arc_base(
        k,
        curve,
        |c, tol| c.is_degenerate(k, tol, None),
        num_samples,
        tol,
    )
}

/// `new SmCircle(origin, x, y, angle_ivl, radius, dim, ctx, curve)`.
fn make_circle(
    k: &Kernel,
    frame: &Axis2Placement,
    angle_ivl: &Extent1d,
    radius: f64,
    dim: u64,
    curve: &BSplineCurve,
) -> Result<AnalyticCurve> {
    crate::curve::curve::p3::charge_query_work(k, Some(512), OP_ANALYTIC)?;
    let c = Ellipse::new_circle(
        k,
        frame.origin(),
        frame.x_axis(),
        frame.y_axis(),
        *angle_ivl,
        radius,
        &EllipseOptions {
            dim,
            nurb: Some(curve),
            inside_out: false,
        },
    )?;
    Ok(AnalyticCurve::Circle(Box::new(c)))
}

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry8Part2: Sized {
    fn create_analytic_curve(
        &self,
        k: &Kernel,
        interval: &Extent1d,
    ) -> Result<Option<AnalyticCurve>>;
    fn is_degenerate(
        &self,
        k: &Kernel,
        tol3d: f64,
        interval: Option<&Extent1d>,
    ) -> Result<bool>;
}

impl BSplineCurveInGeometry8Part2 for BSplineCurve {
    /// An analytic (line or circle) equivalent of the curve over `interval` when the
    /// curve is one to the scaled zero of its point at `0.456789` of the interval
    /// (`CreateAnalyticCurve`; `USE_ANALYTICS` is defined in `SmConfig.h`): a degree 1
    /// curve with two control points that is a line, or a rational quadratic that is a
    /// circular arc (its single interior knots doubled), whose ends over `interval`
    /// match. `None` for other curves.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB; those of the arc test of rational quadratics
    /// (`SmCurve::IsArc`).
    fn create_analytic_curve(
        &self,
        k: &Kernel,
        interval: &Extent1d,
    ) -> Result<Option<AnalyticCurve>> {
        // use midPoint to set dScaledZero
        crate::curve::curve::p3::charge_query_work(k, Some(512), OP_ANALYTIC)?;
        self.charge_query_point(k, OP_ANALYTIC)?;
        let mid_pnt = self.evaluate_point(interval.evaluate(0.456789))?;
        let scaled_zero = EFF_ZERO * (1.0 + mid_pnt.max_dimension());

        let mut analytic: Option<AnalyticCurve> = None;

        // check for a line bspline (degree = 1; controlPointCount == 2)
        if self.degree()? == 1 && self.number_control_points()? == 2 {
            // the IsLine check will always pass because of the previous definition check
            if let Some(work) = k.context.proof_work() {
                // is_line reads two control points directly for a non-rational
                // segment; only a rational segment can take nine native D1 samples.
                let cost = if self.is_rational()? {
                    self.proof_native_work(1, false)
                        .and_then(|n| n.checked_mul(9)?.checked_add(512 + 10))
                } else {
                    Some(512 + 10)
                };
                if !work.charge(cost) {
                    return Err(work.stopped(OP_ANALYTIC));
                }
            }
            if let Some((line_pnt, line_vec)) = self.is_line(10, scaled_zero)? {
                // lineVec = EndPoint - StartPoint and if lineVec=0 IsLine=FALSE
                let line_origin = line_pnt - interval.min() * (line_vec / interval.length());
                let line_vector = line_vec / line_vec.length();
                let scale = line_vec.length() / interval.length();
                analytic = Some(make_line(
                    line_origin,
                    line_vector,
                    interval,
                    scale,
                    self.dim,
                ));
            }
        } else if self.degree()? == 2 && self.is_rational()? {
            // check for circular arcs
            if let Some((frame, radius, mut start_angle, mut end_angle)) =
                curve_is_arc(k, self, 20, scaled_zero)?
            {
                // Not upstream: the arc's end angle is its end point's angle taken modulo
                // a turn, so a curve that goes round more than once (a curve extended to ten
                // times its length is ten turns of a circle) would be given the arc of its
                // last partial turn, and a point on the circle off that arc would have no
                // solution, where the curve passes through it every turn. That curve is no
                // circular arc: it keeps its B-spline form, which solves for every turn.
                if self.turns_more_than_once(k, &frame, interval)? {
                    return Ok(None);
                }

                // whole curve is circular arc
                let nurb_ivl = self.natural_interval();

                // when given interval is less than natural interval
                //      compute analytic interval for given interval
                if !nurb_ivl.is_contained_by(interval, 0.0) {
                    // evaluate endPoints and endVecs (statuses ignored upstream)
                    self.charge_query_point(k, OP_ANALYTIC)?;
                    let start_point = self.evaluate_point(interval.min())?;
                    self.charge_query_point(k, OP_ANALYTIC)?;
                    let end_point = self.evaluate_point(interval.max())?;
                    let start_vec = start_point - frame.origin();
                    let end_vec = end_point - frame.origin();

                    // get angleRad to start and end Vecs
                    let z_axis = frame.z_axis();
                    let start_ang_rad = z_axis.ccw_angle_between(frame.x_axis(), start_vec)?;
                    let end_ang_rad = z_axis.ccw_angle_between(frame.x_axis(), end_vec)?;

                    // get angleDeg in interval [0 360] for start and end vecs
                    let start_ang_deg = if start_ang_rad < 0.0 {
                        start_ang_rad * 180.0 / PI
                    } else {
                        start_ang_rad * 180.0 / PI + 360.0
                    };
                    let mut end_ang_deg = if end_ang_rad < 0.0 {
                        end_ang_rad * 180.0 / PI
                    } else {
                        end_ang_rad * 180.0 / PI + 360.0
                    };
                    if end_ang_deg < start_ang_deg {
                        end_ang_deg += 360.0;
                    }

                    // set the anal interval bounds
                    start_angle = start_ang_deg;
                    end_angle = end_ang_deg;
                }

                // SMLib rule: circles are represented as degree 2 rational BSplines with
                // all internal knots doubled.
                let mut crv: Option<Self> = None;
                if let Some(work) = k.context.proof_work() {
                    let cost = self
                        .gw_nurb()
                        .and_then(|n| u64::try_from(n.knots().len()).ok())
                        .and_then(|n| {
                            n.checked_mul(2)?
                                .checked_add(8)?
                                .checked_mul(48)?
                                .checked_add(48)
                        });
                    if !work.charge(cost) {
                        return Err(work.stopped(OP_ANALYTIC));
                    }
                }
                let (knots, multiplicities) = self.knots(None)?;
                for i in 1..multiplicities.len().saturating_sub(1) {
                    crate::curve::curve::p3::charge_query_work(k, Some(1), OP_ANALYTIC)?;
                    // copy the BSplineCurve and make its knots double
                    if multiplicities.get(i).copied() != Some(2) {
                        if crv.is_none() {
                            if let Some(work) = k.context.proof_work() {
                                if !work.charge(self.proof_base_copy_work()) {
                                    return Err(work.stopped(OP_ANALYTIC));
                                }
                            }
                        }
                        let c = crv.get_or_insert_with(|| self.copy());
                        let knot = knots
                            .get(i)
                            .copied()
                            .ok_or_else(|| invalid(OP_ANALYTIC, "knot index out of range"))?;
                        // (status ignored upstream; passed on as the fork,
                        // tangency-labs/smlib 8843967)
                        if let Some(work) = k.context.proof_work() {
                            let cost = (|| {
                                let nurb = c.gw_nurb()?;
                                let n = u64::try_from(nurb.cpts().len()).ok()?;
                                let raw_k = u64::try_from(nurb.knots().len()).ok()?;
                                let q = u64::try_from(nurb.degree()).ok()?.checked_add(1)?;
                                // Complete r=1 insertion and the actual swap-in
                                // copy/fixup; includes the additional COW Arc.
                                232_u64
                                    .checked_add(n.checked_add(1)?.checked_mul(32)?)?
                                    .checked_add(raw_k.checked_add(1)?.checked_mul(32)?)?
                                    .checked_add(q.checked_mul(32)?)?
                                    .checked_add(
                                        n.checked_add(raw_k)?.checked_add(q)?.checked_mul(4)?,
                                    )?
                                    .checked_add(32)?
                                    .checked_add(raw_k.checked_add(1)?.checked_mul(4)?)?
                                    .checked_add(16)
                            })();
                            if !work.charge(cost) {
                                return Err(work.stopped(OP_ANALYTIC));
                            }
                        }
                        c.insert_one_knot(knot, 1)?;
                    }
                }

                // create SmCircle from this SmBSplineCurve
                let angle_ivl = Extent1d::from_min_max(start_angle, end_angle);
                analytic = Some(make_circle(
                    k,
                    &frame,
                    &angle_ivl,
                    radius,
                    self.dim,
                    crv.as_ref().unwrap_or(self),
                )?);
            }
        }

        // when an analytic derived object was created
        let Some(a) = analytic else {
            return Ok(None);
        };

        // if original and analytic given interval begin endpoints are too far apart
        self.charge_query_point(k, OP_ANALYTIC)?;
        let or_pnt = self.evaluate_point(interval.min())?;
        if let Some(work) = k.context.proof_work() {
            let cost = match &a {
                AnalyticCurve::Line(_) => Some(125),
                AnalyticCurve::Circle(c) => c.base().proof_native_point_work(work),
            };
            if !work.charge(cost) {
                return Err(work.stopped(OP_ANALYTIC));
            }
        }
        let an_pnt = a.evaluate_point(interval.min())?;
        if or_pnt.distance(an_pnt) > scaled_zero {
            // don't return the analytic object
            return Ok(None);
        }

        // if original and analytic end given interval endpoints are too far apart
        self.charge_query_point(k, OP_ANALYTIC)?;
        let or_pnt = self.evaluate_point(interval.max())?;
        if let Some(work) = k.context.proof_work() {
            let cost = match &a {
                AnalyticCurve::Line(_) => Some(125),
                AnalyticCurve::Circle(c) => c.base().proof_native_point_work(work),
            };
            if !work.charge(cost) {
                return Err(work.stopped(OP_ANALYTIC));
            }
        }
        let an_pnt = a.evaluate_point(interval.max())?;
        if or_pnt.distance(an_pnt) > scaled_zero {
            // don't return the analytic object
            return Ok(None);
        }

        // get here when orig endpoints are close to analytic endpoints
        Ok(Some(a))
    }

    /// Whether the curve's largest bounding box side is below `max(tol3d, scaled
    /// zero)` (`IsDegenerate`; upstream defaults `SM_EFF_ZERO` and the natural
    /// interval). Another interval goes to `SmCurve::IsDegenerate`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB (natural interval).
    fn is_degenerate(
        &self,
        k: &Kernel,
        tol3d: f64,
        interval: Option<&Extent1d>,
    ) -> Result<bool> {
        // low work - for nonNaturalInterval intervals pass the call along to the
        // general SmCurve::IsDegenerate
        let other_interval = interval.is_some_and(|i| !i.are_equal(&self.natural_interval(), 0.0));
        if other_interval || self.is_kind_of(CRV_ON_SURF_TYPE)? {
            return curve_is_degenerate(k, self, tol3d, interval);
        }

        // ensure existence of m_pNurb (a plain B-spline cannot make one; a curve without
        // one is not shown degenerate, as the fork, tangency-labs/smlib 8843967)
        let cur = match self.nurb_ref() {
            Err(e) if !e.is_unported_or_cancelled() => return Ok(false),
            r => r?,
        };

        // pass the call along
        if let Some(work) = k.context.proof_work() {
            if !work.charge(self.proof_degenerate_work()) {
                return Err(work.stopped("b_spline_curve::is_degenerate"));
            }
        }
        is_ncrv_degenerate(cur, tol3d)
    }
}
