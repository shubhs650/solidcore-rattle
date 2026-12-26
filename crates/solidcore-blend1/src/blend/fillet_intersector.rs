// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_intersector` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod skin_bound;
pub use skin_bound::round_within_radius;

use crate::blend::fillet_custom_solver::offset_evaluate_1st;
use crate::blend::fillet_geom::p1::set_rail_curve;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_solver::p1::compute_uv_vectors;
use crate::blend::fillet_solver::p3::StepSolveOutcome;
use crate::blend::fillet_standard_solver::p1::FilletLaw;
use crate::blend::law_corners::LawCornerPieces;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::blend::{BlendFailure, SolverFailure, TraceFailure};
use crate::error::Failure;
use crate::error::{Result, SolidError};
use crate::geom::certified::above;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::SolutionObject;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::intersect::adv_surface_intersector::AdvSurfaceIntersector;
use crate::intersect::surface_intersector::p1::{
    IntersectionPointType, SpanAccuracy, SrfIndex, SurfaceIntersector, TsectId, TsectPnt,
};
use crate::intersect::surface_intersector::p2::TsectCurves;
use crate::intersect::surface_intersector::p3::NextPoint;
use crate::intersect::surface_intersector::p4::{
    do_law_intersection_with, do_point_intersection_with, IntersectionCurve, IntersectorVirtuals,
    LawIntersectionOptions, PointIntersectionOptions,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, max4, min2, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::math::gamma;
use crate::offset::construction::bernstein::Binomials;
use crate::query::distance_bound::BezierPatches;
use crate::surface::surface::p2::{drop_vectors, TsectCurveType};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, EdgeId};
use skin_bound::{Ball, BallFamily, SpanProofs};

pub const OP_VALUES: &str = "blend::fillet_intersector::FilletIntersector::compute_point_values";
pub const OP_DELTA: &str = "blend::fillet_intersector::FilletIntersector::compute_point_values_delta";
pub const OP_SPAN: &str = "blend::fillet_intersector::FilletIntersector::test_span_accuracy";
pub const OP_NEXT: &str = "blend::fillet_intersector::FilletIntersector::compute_next_point";
pub const OP_FLUSH: &str = "blend::fillet_intersector::FilletIntersector::flush_curve";
/// `SOLV_BASE_TYPE`.
const SOLV_BASE_TYPE: i64 = 19000;

/// `SmFilletIntersector_TYPE` (`SOLV_BASE_TYPE + 52`).
pub const TYPE: i64 = SOLV_BASE_TYPE + 52;

/// `NUM_TEST_POINTS` of the span tests.
const NUM_TEST_POINTS: usize = 5;

/// `dParamsToTest` of the span tests.
pub const PARAMS_TO_TEST: [f64; NUM_TEST_POINTS] = [0.5, 0.17, 0.83, 0.33, 0.67];

/// The two surfaces, in upstream index order.
pub const SRFS: [SrfIndex; 2] = [SrfIndex::First, SrfIndex::Second];

/// The most rounds in which `FlushCurve` adds stations where a skin of balls' touch
/// circles is farther than the tolerance from them (#15256). Between stations the skin
/// is a cubic interpolant, whose distance from the balls falls about sixteenfold each
/// time a span is halved: the farthest measured, 10.2 times the tolerance, needs one
/// round, and six reach a skin `16^6` times the tolerance off. A round after the first
/// whose worst distance is infinite (some span's section not placed on the skin) ends the
/// refinement before that (#27335): the stations added did not place it, and the next
/// rounds only add more of them.
pub const SKIN_ROUNDS: usize = 6;

/// The most stations a curve's skin may take, as a multiple of the stations it starts
/// with (#15256): each round at most doubles them, and the span equalisation after it
/// at most triples them again.
pub const SKIN_STATION_FACTOR: usize = 64;

/// A span the skin check splits (#15256): its index, the parameter of its new station and
/// the solver's section there.
pub type SkinSplit = (usize, f64, TsectPnt);

/// The middle sections the skin check solved on one curve (#15482), by their spans' two
/// stations ([`mid_key`]): a span kept in one round is measured again against the next
/// round's skin, from the same section.
pub type MidSections = std::collections::HashMap<[u64; 8], TsectPnt>;

/// A span's key in [`MidSections`]: its stations' parameters and 3D points, by their bits.
/// Stations are never edited once placed (the rounds and the span equalisation only insert),
/// so the key names the span, and the section the solver found from them.
pub fn mid_key(a: &TsectPnt, b: &TsectPnt) -> [u64; 8] {
    let bits = |x: f64| if x == 0.0 { 0 } else { x.to_bits() };
    let (pa, pb) = (a.crv_pos(), b.crv_pos());
    [
        bits(a.curve_parameter),
        bits(pa.x),
        bits(pa.y),
        bits(pa.z),
        bits(b.curve_parameter),
        bits(pb.x),
        bits(pb.y),
        bits(pb.z),
    ]
}

/// What the skin check finds (#15256): the spans it splits, the largest distance it
/// measured (infinite where a span's section could not be placed on the skin), and where it
/// last computed a value that is not finite (a distance, or the balls' rate or speed).
#[derive(Debug, Default)]
pub struct SkinCheck {
    pub splits: Vec<SkinSplit>,
    pub worst: f64,
    pub not_finite_at: Option<f64>,
}

/// The shares of the skin's section where `FlushCurve` measures it against the balls
/// (#15256): both rails and seven points between.
pub const SKIN_SHARES: [f64; 9] = [0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0];

/// What steps 5b to 10 of `FlushCurve` build from its stations: the fillet geometry
/// they go to, the centre line, the rails and their UV curves, the fillet surface and
/// the pieces a round whose law has corners keeps.
pub struct FlushGeometry<G> {
    pub fillet_geom: G,
    pub center_line: BSplineCurve,
    pub curve1: BSplineCurve,
    pub curve2: BSplineCurve,
    pub uv1: BSplineCurve,
    pub uv2: BSplineCurve,
    pub fillet_surface: Option<Surface>,
    pub kept: Option<LawCornerPieces>,
}

/// The balls' envelope to first order at a section (#15256): the ball (centre `c`,
/// radius `r`) and, where its centre moves, the unit direction `a` of the centre line
/// and the cosine and sine of the angle between `a` and the envelope's normal along the
/// touch circle, `cos = -r' / |c'|`. The envelope of the balls `|x - c - c' t| = r + r' t`
/// is the cone tangent to the true envelope along the whole touch circle.
#[derive(Debug, Clone, Copy)]
pub struct EnvelopeCone {
    pub c: Point3,
    pub r: f64,
    pub axis: Option<(Vec3, f64, f64)>,
}

impl EnvelopeCone {
    /// The cone at the section with centre `cent` moving at `cent_d`, and rail points
    /// `p1`, `p2` moving at `d1`, `d2`, all along the trace: `r` is the mean distance from
    /// the centre to the rail points and `r'` its rate, read off the rails as
    /// `CircularCrossSectionFsg::create_surface_from_curves_of_balls` reads it.
    ///
    /// # Errors
    ///
    /// [`BlendFailure::BallsNest`] where the radius changes at least as fast as the centre
    /// moves (`|r'| >= |c'|`): each ball holds the next, so the balls have no envelope there;
    /// [`BlendFailure::SkinMeasureNotFinite`] where a radius, the rate or the speed is not
    /// finite. `s` is the section's parameter along the trace, for the record.
    pub fn at_section(
        s: f64,
        cent: Point3,
        cent_d: Vec3,
        [(p1, d1), (p2, d2)]: [(Point3, Vec3); 2],
    ) -> Result<Self> {
        let v1 = p1 - cent;
        let v2 = p2 - cent;
        let r1 = v1.length();
        let r2 = v2.length();
        let r = 0.5 * (r1 + r2);
        let speed = cent_d.length();
        // (in the section's own frame: the speed against the radius, each radius against
        // the centre's size)
        let size = 1.0 + cent.x.abs().max(cent.y.abs()).max(cent.z.abs());
        if speed <= EFF_ZERO * (1.0 + r) || r1 <= EFF_ZERO * size || r2 <= EFF_ZERO * size {
            return Ok(Self {
                c: cent,
                r,
                axis: None,
            });
        }
        let rate = 0.5 * (v1.dot(d1 - cent_d) / r1 + v2.dot(d2 - cent_d) / r2);
        if !(r1.is_finite() && r2.is_finite() && speed.is_finite() && rate.is_finite()) {
            return Err(SolidError::blend(
                OP_FLUSH,
                BlendFailure::SkinMeasureNotFinite { s },
            ));
        }
        let cos = -rate / speed;
        let sin_sq = 1.0 - cos * cos;
        // (refused within the rounding of `sin^2`: each of the rate's terms
        // `v.(d - c') / |v|` is at most `|d - c'|` and carries `gamma_16` of it, the speed
        // and the quotient `gamma_8` of `cos`, and `1 - cos^2` `gamma_2`; NaN refuses too)
        let rate_err = gamma(16) * ((d1 - cent_d).length() + (d2 - cent_d).length());
        let cos_err = rate_err / speed + gamma(8) * cos.abs();
        let sin_sq_err = cos_err * (2.0 * cos.abs() + cos_err) + gamma(2);
        if !above(sin_sq, sin_sq_err) {
            return Err(SolidError::blend(
                OP_FLUSH,
                BlendFailure::BallsNest {
                    s,
                    rate: rate.abs(),
                    speed,
                },
            ));
        }
        Ok(Self {
            c: cent,
            r,
            axis: Some((cent_d / speed, cos, sqrt(sin_sq))),
        })
    }

    /// The point of the section's touch circle (centre `c + r cos a`, radius `r sin`,
    /// square to `a`) nearest `x`'s direction about its axis: `x` projected onto the
    /// circle. Without a moving centre, `x` projected onto the ball.
    pub fn touch_circle_point_near(&self, x: Point3) -> Point3 {
        // the circle's centre and radius, and the plane `x` is dropped into
        let (o, radius, axis) = match self.axis {
            Some((a, cos, sin)) => (self.c + a * (self.r * cos), self.r * sin, Some(a)),
            None => (self.c, self.r, None),
        };
        let q = x - o;
        let w = axis.map_or(q, |a| q - a * q.dot(a));
        let len = w.length();
        if len > EFF_ZERO {
            o + w * (radius / len)
        } else {
            x
        }
    }

    /// The signed distance from `x` to the cone (positive outside the balls), in closed
    /// form: `min_t |x - c - c' t| - r - r' t = rho sin + h cos - r`, `h` the height of
    /// `x` along the centre line from `c` and `rho` its distance from the line; without
    /// a moving centre, the distance to the ball. It is the distance to the balls'
    /// envelope on the touch circle, and departs from it only to second order in the
    /// distance from the circle along the trace.
    pub fn distance(&self, x: Point3) -> f64 {
        let p = x - self.c;
        match self.axis {
            Some((a, cos, sin)) => {
                let h = p.dot(a);
                let rho = (p - a * h).length();
                rho * sin + h * cos - self.r
            }
            None => p.length() - self.r,
        }
    }
}

/// A section's ball (#15256): its centre `c`, the mean distance from it to the rails' points
/// (as [`EnvelopeCone::at_section`] reads a section's radius), at the skin's parameter `at`.
pub fn section_ball(c: Point3, [(p1, _), (p2, _)]: [(Point3, Vec3); 2], at: f64) -> Ball {
    Ball {
        c,
        r: 0.5 * ((p1 - c).length() + (p2 - c).length()),
        at,
    }
}

// ---- co-ported enums ------------------------------------------------------------------------

/// The filleting status `SmFilStatus` is unit `blend.fillet_geom_p1`'s
/// [`FilStatus`] (one type per class).
pub(crate) use crate::blend::fillet_geom::p1::FilStatus;

/// What a self-intersection handler does with self-intersecting fillets
/// (`SmHandlingAlgorithmType`, CO-PORTED from unit `blend.fillet_solver_p1`);
/// discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HandlingAlgorithmType {
    /// `SM_HA_UNKNOWN`.
    Unknown = 0,
    /// `SM_HA_SMOOTHING`: smooth out the self intersections.
    Smoothing = 1,
    /// `SM_HA_BLENDING`: insert a blending patch.
    Blending = 2,
}

// ---- the solver interface -------------------------------------------------------------------

/// The flags `SmFilletSolver::StepSolve` returns besides the next point.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StepSolve {
    /// `rbFoundAnswer`: the Newton solve found the next point.
    pub found_answer: bool,
    /// `rbClipped`: the step was shortened to keep the point in both domains.
    pub clipped: bool,
    /// `rbBoundaryHit`: the step leaves a domain.
    pub boundary_hit: bool,
}

// ---- helpers --------------------------------------------------------------------------------

/// A status upstream ignores: `Unported` still propagates.
pub fn keep_unported<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// `SmCrvOnSurf(uv_curve, *surface, domain, 0, NULL)`.
pub fn crv_on_surf(
    k: &Kernel,
    uv_curve: HermiteCurve,
    surface: &Surface,
    domain: &Extent2d,
) -> Result<CrvOnSurf> {
    CrvOnSurf::new(
        k,
        Curve::from(uv_curve),
        surface.clone_for_evaluation()?,
        Some(*domain),
        0,
    )
}

/// `sMap.Evaluate(t, 1, TRUE, aPV)`: the position and first derivative.
pub fn eval1(k: &Kernel, map: &CrvOnSurf, t: f64) -> Result<[Vec3; 2]> {
    let v = map.evaluate(k, t, 1, true, true)?;
    let p = v.first().copied().unwrap_or(Vec3::UNDEF);
    let d = v.get(1).copied().unwrap_or(Vec3::UNDEF);
    Ok([p, d])
}

/// The two Hermite UV span curves `(uv(i), uv'(i) * step) -> (uv(i+1), uv'(i+1) * step)`.
pub fn uv_span_curves(point: &TsectPnt, next: &TsectPnt, step_size: f64) -> [HermiteCurve; 2] {
    SRFS.map(|s| {
        HermiteCurve::from_2d(
            point.uv_pos(s),
            point.uv_deriv(s) * step_size,
            next.uv_pos(s),
            next.uv_deriv(s) * step_size,
            2,
        )
    })
}

/// A rejected span: a singular point becomes a crossing point.
pub fn demote_singularity(p: &mut TsectPnt) {
    if p.point_type == IntersectionPointType::Singularity {
        p.point_type = IntersectionPointType::Crossing;
    }
}

/// `sm_FlushCrv`: the piecewise cubic, C0 B-spline of `cntrl_poly` over the unique
/// `knots` (end multiplicity 4, interior 3), appended to `curves`; nothing when there
/// are no knots.
///
/// # Errors
///
/// Those of `SmBSplineCurve::CreateCanonical` (bad dimension, a control point count
/// that does not match the knots).
pub fn flush_crv(
    dimension: u64,
    cntrl_poly: &[Point3],
    knots: &[f64],
    curves: &mut Vec<BSplineCurve>,
) -> Result<()> {
    // check input
    if knots.is_empty() {
        return Ok(());
    }

    // locals for BSplineCurve
    let degree = 3;
    let mut knot_mult = vec![0usize; knots.len()];
    if let Some(first) = knot_mult.first_mut() {
        *first = 4;
    }
    if let Some(last) = knot_mult.last_mut() {
        *last = 4;
    }
    let n = knot_mult.len();
    for m in knot_mult.iter_mut().take(n.saturating_sub(1)).skip(1) {
        *m = 3;
    }

    // build the BSplineCurve
    let new_bsp = BSplineCurve::create_canonical(&CanonicalData {
        dim: dimension,
        degree,
        control_points: cntrl_poly,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &knot_mult,
        knots,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;

    // set output
    curves.push(new_bsp);
    Ok(())
}

/// A rail ending on an open support boundary must approach it from the
/// retained side if its next station is inside. An outward-facing Hermite
/// handle at that endpoint gives the cubic an excursion through the boundary,
/// regardless of the span length. Suppress its normal component in both UV
/// and the lifted three-dimensional rail. A genuinely extended station, or
/// a seam across a closed parameter direction, may lie on the other side.
pub fn inward_rail_tangent(
    k: &Kernel,
    base: &Surface,
    end: Point2,
    next: Point2,
    tangent: Vec2,
) -> Result<Vec2> {
    use crate::nurbs::b_spline_surface::SurfParamType::{U, V};
    let SurfaceKind::BSpline(net) = base.kind() else {
        return Ok(tangent);
    };
    let dom = net.natural_uv_domain();
    let clamp = |t: f64, x: f64, other: f64, lo: f64, hi: f64, dir| -> Result<f64> {
        let crosses = (x == lo && other >= lo && t < 0.0) || (x == hi && other <= hi && t > 0.0);
        if crosses && !base.is_closed(k, &dom, dir, None, false)?.0 {
            return Ok(0.0);
        }
        Ok(t)
    };
    Ok(Vec2::new(
        clamp(tangent.x, end.x, next.x, dom.min().x, dom.max().x, U)?,
        clamp(tangent.y, end.y, next.y, dom.min().y, dom.max().y, V)?,
    ))
}

/// `sm_FindGuessMidTsectPnt`: prorates `curr` and `next` at fraction `f0` into
/// `mid` (curve point, tangent direction with prorated length, UV points and tangents,
/// curve parameter; the deviation is the larger of the two).
pub fn find_guess_mid_tsect_pnt(curr: &TsectPnt, next: &TsectPnt, f0: f64, mid: &mut TsectPnt) {
    let f1 = 1.0 - f0;

    // position:
    *mid.crv_pos_mut() = f1 * curr.crv_pos() + f0 * next.crv_pos();

    // 1st deriv:
    *mid.crv_deriv_mut() = f1 * curr.crv_deriv() + f0 * next.crv_deriv();
    let len = f1 * curr.crv_deriv().length() + f0 * next.crv_deriv().length();
    // status ignored: a zero vector becomes (0, 0, 1)
    *mid.crv_deriv_mut() = mid.crv_deriv().unitize_or_z();
    *mid.crv_deriv_mut() = mid.crv_deriv() * len;

    // Surface uv points:
    for s in SRFS {
        *mid.uv_pos_mut(s) = f1 * curr.uv_pos(s) + f0 * next.uv_pos(s);
        *mid.uv_deriv_mut(s) = f1 * curr.uv_deriv(s) + f0 * next.uv_deriv(s);
    }

    // curve param:
    mid.curve_parameter = f1 * curr.curve_parameter + f0 * next.curve_parameter;

    // deviation: be pessimistic, better safe than sorry.
    mid.deviation = max2(curr.deviation, next.deviation);
}

/// Not upstream (tangency-labs/solidcraft#16686): what [`FilletIntersector::flush_curve`]s
/// did to their fillet geometry.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FlushOutcome {
    /// A flush could not make its fillet geometry: it failed, possibly part-way through
    /// writing it (the surface not skinned, the self-intersection not smoothed, or any
    /// other error). Upstream notes the first two only in the solver's sticky status.
    pub unmade: bool,
    /// A flush made its fillet geometry (saved its surface, centre line and rails).
    pub made: bool,
}

/// The 3D Hermite rail span of a UV span on its surface: the end points and
/// derivatives of the mapped curve; with `adjust`, the derivatives taken at the
/// interior parameters `0.001` and `0.999` instead.
pub fn rail_hermite(k: &Kernel, map: &CrvOnSurf, adjust: bool) -> Result<HermiteCurve> {
    let ivl = map.natural_interval();
    let [p0, mut d0] = eval1(k, map, ivl.min())?;
    let [p1, mut d1] = eval1(k, map, ivl.max())?;

    // If we had to find the uv curve derivs by divided differences (above),
    // set 3d curve derivs from nearby internal points.
    if adjust {
        let [_, da] = eval1(k, map, ivl.evaluate(0.001))?;
        let [_, db] = eval1(k, map, ivl.evaluate(0.999))?;
        d0 = da;
        d1 = db;
    }

    Ok(HermiteCurve::new(p0, d0, p1, d1, 3))
}

/// The fork's copy of a point's curve and uv tangents (`CrvDeriv()`, `UVDeriv(0)`,
/// `UVDeriv(1)`) from `from` into `to`.
pub fn take_tangents(to: &mut TsectPnt, from: &TsectPnt) {
    *to.crv_deriv_mut() = from.crv_deriv();
    for s in SRFS {
        *to.uv_deriv_mut(s) = from.uv_deriv(s);
    }
}
