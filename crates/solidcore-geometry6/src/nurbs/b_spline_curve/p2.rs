// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p2::*;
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

/// An analytic curve [`BSplineCurve::create_analytic_curve`] makes (`SmLine`,
/// `SmCircle`).
#[derive(Debug, Clone)]
pub enum AnalyticCurve {
    /// An `SmLine`.
    Line(Line),
    /// An `SmCircle`.
    Circle(Box<Ellipse>),
}

impl AnalyticCurve {
    /// The point at NURB parameter `t` (`EvaluatePoint` of the analytic curve).
    pub fn evaluate_point(&self, t: f64) -> Result<Point3> {
        match self {
            Self::Line(l) => Ok(l.evaluate_point(t)),
            Self::Circle(c) => c.base().evaluate_point(t),
        }
    }
}

/// `new SmLine(origin, vector, interval, scale, dim)`.
pub fn make_line(
    origin: Point3,
    vector: Vec3,
    interval: &Extent1d,
    scale: f64,
    dim: u64,
) -> AnalyticCurve {
    AnalyticCurve::Line(Line::bounded(
        origin,
        vector,
        interval,
        &BoundedLineOptions {
            scale,
            dim,
            ..BoundedLineOptions::default()
        },
    ))
}

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry6Part2: Sized {
    fn turns_more_than_once(
        &self,
        k: &Kernel,
        frame: &Axis2Placement,
        interval: &Extent1d,
    ) -> Result<bool>;
    fn adjust_step_interval(&mut self, k: &Kernel, new_interval: &Extent1d) -> Result<()>;
}

impl BSplineCurveInGeometry6Part2 for BSplineCurve {
    /// Whether the curve, a circle about `frame`, goes round it by more than one full turn
    /// over `interval`: the turns of its steps between sample points, a quarter of the way
    /// through each knot span (each step is far under half a turn, so none is read as its
    /// supplement), added with their signs.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without a NURB; those of the knot and point queries.
    fn turns_more_than_once(
        &self,
        k: &Kernel,
        frame: &Axis2Placement,
        interval: &Extent1d,
    ) -> Result<bool> {
        let (knots, _) = self.knots(None)?;
        let mut breaks = vec![interval.min()];
        breaks.extend(
            knots
                .iter()
                .copied()
                .filter(|&t| t > interval.min() && t < interval.max()),
        );
        breaks.push(interval.max());
        breaks.sort_by(f64::total_cmp);
        breaks.dedup();

        let z = frame.z_axis();
        let mut previous: Option<Vec3> = None;
        let mut turned = 0.0_f64;
        for (i, w) in breaks.windows(2).enumerate() {
            let &[lo, hi] = w else { continue };
            // (the last span ends at its break, the others at the next span's start)
            for step in 0..4 + usize::from(i + 2 == breaks.len()) {
                crate::curve::curve::p3::charge_query_work(k, Some(64), OP_ANALYTIC)?;
                self.charge_query_point(k, OP_ANALYTIC)?;
                let at = lo + (hi - lo) * (step as f64) / 4.0;
                let v = self.evaluate_point(at)? - frame.origin();
                if let Some(before) = previous {
                    // (a step that cannot be measured turns nothing)
                    turned += z.ccw_angle_between(before, v).unwrap_or(0.0);
                }
                previous = Some(v);
            }
        }
        Ok(turned.abs() > 2.0 * PI + 1e-6)
    }

    /// Adjusts the curve to `new_interval` (`AdjustSTEPInterval`): ends outside the
    /// natural interval (beyond `SM_EFF_ZERO * (1 + max)`) are reached by precise
    /// polynomial extension ([`BSplineCurve::create_extended_curve`], failures ignored),
    /// then the curve is trimmed ([`BSplineCurve::trim`]).
    ///
    /// # Errors
    ///
    /// The errors of [`BSplineCurve::trim`].
    fn adjust_step_interval(&mut self, k: &Kernel, new_interval: &Extent1d) -> Result<()> {
        let ivl = self.natural_interval();

        // See if it needs extension.
        let tol = EFF_ZERO * (1.0 + ivl.max());

        if self.nurb.is_some() && !new_interval.is_contained_by(&ivl, tol) {
            // Start of curve, then end of curve:
            for param in [new_interval.min(), new_interval.max()] {
                if !ivl.contains_value(param, tol) {
                    match self.create_extended_curve(param, ContinuityType::CInfinity, true) {
                        Ok(Some(ext)) if ext.nurb.is_some() => self.nurb = ext.nurb,
                        Err(
                            e @ (SolidError::Unported { .. }
                            | SolidError::Cancelled { .. }
                            | SolidError::OutOfFuel { .. }),
                        ) => return Err(e),
                        _ => {}
                    }
                }
            }
        }

        // Now trim if necessary.
        let mut trim_ivl = *new_interval;
        self.trim(k, &mut trim_ivl, TrimMode::Notify)
    }
}
