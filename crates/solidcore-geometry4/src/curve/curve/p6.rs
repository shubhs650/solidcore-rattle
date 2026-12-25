// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p6` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::{ApproximateCurveOptions, GlobalPointSolveOptions};
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p3::PointSolveOptions;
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
use crate::geom::tol::are_same;
use crate::geom::tol::is_zero;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_curve_n_lib::InValueType;

pub const OP_BOX: &str = "curve::curve::p6::calculate_bounding_box";
pub const OP_DEFORM: &str = "curve::curve::p6::deform_to_end_point_targets";

pub const OP_COINCIDENCE: &str = "curve::curve::p6::global_coincidence_checker";

/// Deepest nesting of the closed / half closed splits of
/// [`Curve::global_coincidence_checker`] (each split shrinks a parameter interval to at
/// most 37.5% and stops below a tenth of the zone tolerance, so upstream inputs need
/// fewer than 40 levels).
pub const MAX_COINCIDENCE_DEPTH: usize = 200;

/// Most calls (the first and every split piece) one
/// [`Curve::global_coincidence_checker`] makes (not upstream; see the module
/// deviations): `2^18`, 17 times the most any upstream fixture or committed difftest
/// case makes (15,139).
pub const MAX_COINCIDENCE_CALLS: usize = 1 << 18;

/// `lNumSpans` of the base `CalculateBoundingBox`.
pub const NUM_SPANS: u64 = 12;

// ---- callees ----------------------------------------------------------------------------

/// The handle of a curve inside this unit's own solves (upstream `this`): a curve with
/// its natural interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(pub Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// The two curves of [`Curve::global_coincidence_checker`] as its merged solutions name
/// them (upstream's `this` and `crOtherCurve`): each handle's natural interval is its
/// curve's (a handle's own answer first).
pub struct CurvePair<O> {
    pub objects: [Option<O>; 2],
    pub intervals: [Extent1d; 2],
}

impl<O: SolutionObject> ParameterDomains<O> for CurvePair<O> {
    fn natural_interval(&self, curve: &O) -> Option<Extent1d> {
        curve.natural_interval().or_else(|| {
            self.objects
                .iter()
                .zip(&self.intervals)
                .find_map(|(h, ivl)| (h.as_ref() == Some(curve)).then_some(*ivl))
        })
    }
}

/// The result of [`Curve::drop_point`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DroppedPoint {
    /// A drop point was found (`rbSuccess`).
    pub success: bool,
    /// Its curve parameter (`rdDroppedParameter`).
    pub parameter: f64,
    /// Its distance (`rdDistanceToCurve`).
    pub distance: f64,
}

/// The result of [`Curve::curve_max_distance_between`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MaxDistance {
    /// The largest gap seen (`rdMaxDistanceFound`).
    pub distance: f64,
    /// This curve's parameter of that gap (`pOptCurveT`).
    pub this_t: f64,
    /// The other curve's parameter of that gap (`pOptOtherT`).
    pub other_t: f64,
    /// Corresponding points were found out of order (`pbOptIncorrectDir`; `None`
    /// on the early returns, which leave it unset).
    pub incorrect_dir: Option<bool>,
}

/// The result of [`Curve::global_coincidence_checker`].
#[derive(Debug, Clone)]
pub struct Coincidence<O> {
    /// More intersections may exist between the curves (`rbAdditionalWorkNeeded`).
    pub additional_work_needed: bool,
    /// The coincident segments (`rSolutions`).
    pub solutions: Vec<Solution<O>>,
}

/// A two-curve solution of `objects` at `start` (and, for a range, `end`): `(t1, t2,
/// value)` each.
pub fn pair_solution<O: Copy>(
    objects: [Option<O>; 2],
    start: (f64, f64, f64),
    end: Option<(f64, f64, f64)>,
) -> Solution<O> {
    let mut s = Solution::new();
    s.num_variables = 2;
    s.num_objects = 2;
    s.start.parameters[0] = start.0;
    s.start.parameters[1] = start.1;
    s.start.solution_value = start.2;
    if let Some((e1, e2, ev)) = end {
        s.end.parameters[0] = e1;
        s.end.parameters[1] = e2;
        s.end.solution_value = ev;
        s.solution_type = SolutionType::RangeOfValues;
    } else {
        s.solution_type = SolutionType::SingleValue;
    }
    s.objects[0] = objects[0];
    s.objects[1] = objects[1];
    s
}

/// Whether two axis-aligned boxes `[a_lo, a_hi]` and `[b_lo, b_hi]` are separated by
/// more than `reach` (plus a conservative evaluation-rounding slack) along at least one
/// coordinate axis. Returns `false` if any input or `reach` is non-finite or negative.
#[must_use]
pub fn boxes_apart(
    a_lo: Point3,
    a_hi: Point3,
    b_lo: Point3,
    b_hi: Point3,
    reach: f64,
) -> bool {
    if !reach.is_finite() || reach < 0.0 {
        return false;
    }
    let apart = |al: f64, ah: f64, bl: f64, bh: f64| {
        let scale = al.abs().max(ah.abs()).max(bl.abs()).max(bh.abs());
        let margin = reach + 1e-6 * (1.0 + (ah - al).max(0.0) + (bh - bl).max(0.0) + scale);
        ah + margin < bl || bh + margin < al
    };
    apart(a_lo.x, a_hi.x, b_lo.x, b_hi.x)
        || apart(a_lo.y, a_hi.y, b_lo.y, b_hi.y)
        || apart(a_lo.z, a_hi.z, b_lo.z, b_hi.z)
}

/// Whether every corner coordinate of `b` is a number within
/// [`crate::limits::MAX_COORDINATE_MAGNITUDE`].
pub fn is_measurable_box(b: &Extent3d) -> bool {
    let (min, max) = (b.min(), b.max());
    [min.x, min.y, min.z, max.x, max.y, max.z]
        .iter()
        .all(|v| v.abs() <= crate::limits::MAX_COORDINATE_MAGNITUDE)
}

/// `interval` split at 37.5% and 62.5% (`sIvl1`, `sIvl2`, `sIvl3`).
pub fn split_in_three(interval: &Extent1d) -> [Extent1d; 3] {
    [
        Extent1d::from_min_max(interval.min(), interval.evaluate(0.375)),
        Extent1d::from_min_max(interval.evaluate(0.375), interval.evaluate(0.625)),
        Extent1d::from_min_max(interval.evaluate(0.625), interval.max()),
    ]
}
