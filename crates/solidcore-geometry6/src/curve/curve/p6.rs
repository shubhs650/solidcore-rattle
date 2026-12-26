// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p6::*;

use crate::curve::curve::p1::{ApproximateCurveOptions, GlobalPointSolveOptions};
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve_cache::CurveCache;
use crate::error::curve::CurveFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::{Planar, PseudoBox};
use crate::geom::solution_array::{
    ObjectKind, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{approx_tol_3d, are_same, is_zero, SmallTopoType, ZONE_TOL_3D};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_curve_n_lib::InValueType;

/// The curve caches of [`Curve::drop_point_in`], kept across calls on the same
/// curves (performance only: upstream keeps each cache on its curve; see
/// [`Curve::global_point_solve_cached`]). Slot `i` belongs to the caller's curve `i`,
/// which must not change while the slots are used.
#[derive(Debug, Default)]
pub struct DropPointCaches(pub Vec<Option<CurveCache<CurveHandle>>>);

impl DropPointCaches {
    /// Drops the caches of slots `len..`, for a caller whose curves from `len` on were
    /// removed (a slot must not outlive its curve).
    pub fn truncate(&mut self, len: usize) {
        self.0.truncate(len);
    }
}

impl Curve {

    /// A box that provably holds every point of the curve over `interval`, or `None` when
    /// none is known (not upstream; for clearance proofs, where a sampled box proves
    /// nothing). The B-spline and conic boxes come from the control points of the spans
    /// covered, cut down to the box of the control points of the piece over `interval`
    /// alone where that piece is certain ([`Curve::piece_hull_points`]), so they shrink
    /// with the interval inside a span too; a line's from its ends, a Hermite curve's
    /// from its Bezier polygon (over the whole curve), a composite's from its segments'
    /// certified boxes (none when a segment has none). A curve on a surface or a
    /// tangent-field curve has none: its box is its approximation's, whose gap from the
    /// curve is measured at sample points. Every other kind would fall back to
    /// [`calculate_bounding_box_base`], which samples, so it has none.
    ///
    /// # Errors
    ///
    /// Those of the boxes and of the curve-on-surface approximation.
    pub fn certified_bounding_box(
        &self,
        k: &Kernel,
        interval: &Extent1d,
    ) -> Result<Option<Extent3d>> {
        let req = BoundingBoxRequest {
            normal: true,
            pseudo: false,
            polar: false,
        };
        let spans = match self.kind() {
            CurveKind::BSpline(c) => c.calculate_bounding_box(interval, req)?.normal,
            CurveKind::Hyperbola(c) => c.base().calculate_bounding_box(interval, req)?.normal,
            CurveKind::Ellipse(c) => c.base().calculate_bounding_box(interval, req)?.normal,
            CurveKind::Parabola(c) => c.base().calculate_bounding_box(interval, req)?.normal,
            CurveKind::Line(c) => c.calculate_bounding_box(interval, req).normal,
            CurveKind::Hermite(c) => {
                let mut normal = Extent3d::new();
                c.calculate_bounding_box(Some(&mut normal), None, None)?;
                Some(normal)
            }
            CurveKind::Composite(c) => c.certified_bounding_box(k, interval)?,
            // a curve on a surface and a tangent-field curve: their approximation's gap is
            // measured at sample points; every other kind: the base class's sampled box
            _ => None,
        }
        .filter(Extent3d::is_defined);
        // The spans' box stops shrinking once `interval` lies in one span. The curve over
        // `interval` is in the box of its own piece too, so in what the two share.
        let piece = match self.kind() {
            CurveKind::BSpline(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Parabola(_) => self.piece_hull_points(interval).and_then(|points| {
                let slack = points.iter().fold(0.0_f64, |m, &(_, e)| m.max(e));
                let mut bounds =
                    crate::nurbs::nurbs_crv::points_box(points.iter().map(|&(p, _)| p))?;
                bounds.expand_absolute(slack);
                Some(bounds)
            }),
            _ => None,
        };
        Ok(match (spans, piece) {
            (Some(spans), Some(piece)) => Some(spans.intersect(&piece).unwrap_or(spans)),
            (spans, _) => spans,
        })
    }
}
