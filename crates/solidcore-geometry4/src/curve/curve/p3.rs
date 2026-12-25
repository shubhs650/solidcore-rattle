// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p3` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::proj_signed_angle;
use crate::curve::curve::p2::property_angle;
use crate::curve::curve::p2::unitize_tangent;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::projected_curve::OwnsCurve;
use crate::error::curve::{CurveFailure, PointSolveOption};
use crate::error::{ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d, TerminationReason};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{Solution, SolutionEnd, SolutionObject, SolutionType, SortKey};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::tree::NodeData;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{ControlPointForm, ProjectionType};

pub const OP_NORMAL: &str = "curve::curve::p3::compute_crvs_normal";
pub const OP_GAPS: &str = "curve::curve::p3::crvs_fix_gaps";
pub const OP_ARC: &str = "curve::curve::p3::Curve::find_parameter_at_arc_length";
pub const OP_POINT: &str = "curve::curve::p3::Curve::local_point_solve";
pub const OP_CURVE: &str = "curve::curve::p3::local_curve_solve";
pub const OP_GS: &str = "curve::curve::p3::CurvePropertyGs::local_solve_branch";
pub const OP_PC: &str = "curve::curve::p3::FindPcExtremaEfo::evaluate";
pub const OP_LINE_FIT: &str = "curve::curve::p3::BestLineFitEnfo::evaluate";

/// Most divisions by ten `SmFindPCExtremaEFO::Evaluate` makes to bring `|C'|^2` down
/// to `1e4` (not upstream, which loops forever on an infinite tangent). A finite
/// tangent needs at most 310: its squared length overflows to infinity until each
/// component is below about `1e154`, and then needs at most 152 more divisions.
pub const MAX_PC_SCALE_STEPS: u64 = 400;

/// `v / d` (upstream `operator/`, a plain division: not `operator/=`, which skips
/// tiny divisors).
pub fn div(v: Vec3, d: f64) -> Vec3 {
    v / d
}

/// Sets `ivl` to `[min, max]`; upstream ignores the status of `SetMinMax`, which
/// leaves the interval unchanged for `min > max`. That status is returned, as the fork
/// (`SER`, tangency-labs/smlib 8311f8e).
pub fn set_min_max(ivl: &mut Extent1d, min: f64, max: f64) -> Result<()> {
    ivl.set_min_max(min, max)?;
    Ok(())
}

/// `m_vStart[i] = v` / `m_vEnd[i] = v`.
pub fn set_param(end: &mut SolutionEnd, i: usize, v: f64) -> Result<()> {
    *end.param_mut(i)? = v;
    Ok(())
}

/// `SER(crCrvsNormal.Unitize())`: `normal` unitized, or `(0, 0, 1)` (what `Unitize`
/// writes for a zero vector) and the status, mapped by `status`.
pub fn unitize_written(normal: &mut Vec3, status: impl FnOnce(SolidError) -> SolidError) -> Result<()> {
    match normal.unitize() {
        Ok(u) => {
            *normal = u;
            Ok(())
        }
        Err(e) => {
            *normal = Vec3::Z;
            Err(status(e))
        }
    }
}

/// The unit roundoff of `f64`.
const UNIT_ROUNDOFF: f64 = f64::EPSILON / 2.0;

/// Whether a vector computed within `error` of an exact one certainly has that one's
/// direction to within the kernel's angular zero (`SM_EFF_ZERO_RAD`): the unit vectors of
/// two vectors `error` apart differ by at most `2 error / (|v| - error)`, and `Unitize`
/// rounds by a few `u` more.
pub fn direction_is_certain(length: f64, error: f64) -> bool {
    length > error && 2.0 * error / (length - error) + 8.0 * UNIT_ROUNDOFF <= EFF_ZERO_RAD
}

/// The fan sum `A` of `samples` about the first (the sum of `a x b` over consecutive
/// samples' offsets `a`, `b` from it) and its rounding bound `E` ([`area_normal_into`]).
pub fn fan_area(samples: &[Point3]) -> (Vec3, f64) {
    let mut area = Vec3::ZERO;
    let mut magnitude = 0.0;
    let mut componentwise = Vec3::ZERO;
    let mut terms = 0.0;
    if let Some(&origin) = samples.first() {
        for w in samples.windows(2) {
            let (Some(&previous), Some(&point)) = (w.first(), w.get(1)) else {
                continue;
            };
            let (a, b) = (previous - origin, point - origin);
            area += a.cross(b);
            magnitude += norm(a) * norm(b);
            componentwise += Vec3::new(
                (a.y * b.z).abs() + (a.z * b.y).abs(),
                (a.z * b.x).abs() + (a.x * b.z).abs(),
                (a.x * b.y).abs() + (a.y * b.x).abs(),
            );
            terms += 1.0;
        }
    }
    let error = (terms + 8.0) * UNIT_ROUNDOFF * magnitude.min(norm(componentwise)) * 1.01;
    (area, error)
}

/// `|v|`, without the overflow or underflow of its squares: the plain length where its
/// square is safely in range (the same bits), else the scaled one of
/// [`Vec3::length_and_unit`].
pub fn norm(v: Vec3) -> f64 {
    let length = v.length();
    if length.is_finite() && length > 1e-150 {
        return length;
    }
    v.length_and_unit().map_or(length, |(l, _)| l)
}

/// The normal of the plane an OPEN chain of `samples` spans, for a chain whose area
/// vector (closed by its chord) is zero or of no certain direction: its area can cancel
/// exactly, as `(0,0)-(1,1)-(2,-2)-(2,0)`'s does, though the chain spans a plane. `None`
/// for a closed chain (its last sample `approx_eq` its first, upstream's test for a
/// closed loop: a closed loop enclosing no area has no winding, so no orientation), and
/// for samples that do not certainly span a plane or do not all lie in it (within the
/// kernel's angular zero, `SM_EFF_ZERO_RAD`, of `|p - P0|`).
///
/// The plane is that of the widest triangle `P0 Pf Pg`: `Pf` the sample farthest from
/// the first, `Pg` the one farthest from the line `P0 Pf`, `c = d x e` with
/// `d = Pf - P0`, `e = Pg - P0`. The rounded `c` is within `E = 8 u |d| |e|` of the exact
/// one (each component `d_j e_l - d_l e_j` of rounded differences is within
/// `gamma_4 (|d_j e_l| + |d_l e_j|)` of it, whose norm is at most
/// `sqrt 2 gamma_4 |d| |e| < 6 u |d| |e|`). The plane is answered only when `c` unitizes
/// (`|c| >= SM_EFF_ZERO`, the area's own bound), its direction is certain
/// ([`direction_is_certain`], within `delta = 2 E / (|c| - E) + 8 u <= SM_EFF_ZERO_RAD`)
/// and some sample `P` is off the line `P0 Pf` by more than the kernel's angular zero
/// as seen from the first (`|d x (P - P0)| > SM_EFF_ZERO_RAD |d| |P - P0|`: samples all
/// within that angle of a line are collinear, as the plane test below counts them). For a planar chain every triangle of samples
/// has this plane's normal.
///
/// Its sense is that of the area vector `area` (within `area_error`) when its component
/// along `n` is certainly not zero: `|area . n| > area_error` (`n` a unit vector, its
/// rounding adding a few `u` of `|area|`, inside the factor 1.01 of `area_error`'s
/// derivation). Otherwise it is that of the chain's turns along `n`: the sum of the cross
/// products `p x q` of its consecutive nonzero chords (as upstream's `ComputeCrvsNormal`
/// sums them, without its weights, and here only as a tie-break for a chain whose area
/// does not decide). A turn
/// `n . (p x q)` is within `e_k = (9 u + delta) |p| |q|` of the exact one along the exact
/// normal, and their sum within `(N u + delta + 9 u) T` (`T` the sum of `|p| |q|`, 1.01
/// covering the rest). The chain's own turns are no better than its points: a symmetric S
/// placed far from the origin is no longer exactly symmetric once its points are rounded,
/// so a turn below the kernel's angular zero (`|p x q| <= SM_EFF_ZERO_RAD |p| |q|`)
/// counts as none, and so does a sum below that fraction of `T` (the weighted mean turn:
/// a tolerance on the sum, not an angle). When the sum is none (a symmetric S),
/// the sense is that of the first turn that is not; with none, `None`.
///
/// `samples` are an open chain's (the caller decides that before any scaling), scaled by
/// `scale` (a power of two, 1 unless their sums overflowed): `|c| / scale^2` is the
/// unscaled `|c|`.
pub fn open_chain_plane_normal(
    samples: &[Point3],
    scale: f64,
    area: Vec3,
    area_error: f64,
) -> Option<Vec3> {
    let &first = samples.first()?;
    let mut d = Vec3::ZERO;
    for &p in samples {
        let v = p - first;
        if v.length_squared() > d.length_squared() {
            d = v;
        }
    }
    let (mut c, mut e) = (Vec3::ZERO, Vec3::ZERO);
    let mut off_line = false;
    for &p in samples {
        let v = p - first;
        let w = d.cross(v);
        if w.length_squared() > c.length_squared() {
            (c, e) = (w, v);
        }
        off_line |= norm(w) > EFF_ZERO_RAD * norm(d) * norm(v);
    }
    let error = 8.0 * UNIT_ROUNDOFF * norm(d) * norm(e);
    let length = norm(c);
    if !direction_is_certain(length, error) || !off_line {
        return None;
    }
    let n = if scale == 1.0 && c.length().is_finite() {
        c.unitize().ok()?
    } else if length / scale / scale >= EFF_ZERO {
        c.length_and_unit()?.1
    } else {
        return None;
    };
    let delta = 2.0 * error / (length - error) + 8.0 * UNIT_ROUNDOFF;
    // every sample lies in the plane (to the kernel's angular zero, as seen from the first;
    // `delta`, the plane's own uncertainty, is at most that)
    let off_plane = EFF_ZERO_RAD * 1.01;
    if samples
        .iter()
        .any(|&p| n.dot(p - first).abs() > off_plane * norm(p - first))
    {
        return None;
    }
    let along = area.dot(n);
    if along.abs() > area_error + 4.0 * UNIT_ROUNDOFF * norm(area) {
        return Some(if along > 0.0 { n } else { -n });
    }
    // (a turn within the kernel's angular zero of none is none)
    let per_turn = ((9.0 * UNIT_ROUNDOFF + delta) * 1.01).max(EFF_ZERO_RAD);
    let mut turns = 0.0;
    let mut weight = 0.0;
    let mut count = 0.0;
    let mut first_turn = None;
    let mut previous: Option<Vec3> = None;
    for w in samples.windows(2) {
        let (Some(&a), Some(&b)) = (w.first(), w.get(1)) else {
            continue;
        };
        let chord = b - a;
        if chord == Vec3::ZERO {
            continue;
        }
        if let Some(prev) = previous {
            let turn = n.dot(prev.cross(chord));
            let size = norm(prev) * norm(chord);
            turns += turn;
            weight += size;
            count += 1.0;
            if first_turn.is_none() && turn.abs() > per_turn * size {
                first_turn = Some(turn);
            }
        }
        previous = Some(chord);
    }
    let sum_error = (count * UNIT_ROUNDOFF * 1.01 + per_turn) * weight;
    let sense = if turns.abs() > sum_error {
        turns
    } else {
        first_turn?
    };
    if sense > 0.0 {
        Some(n)
    } else {
        Some(-n)
    }
}

// ---- FindParameterAtArcLength -----------------------------------------------------------

/// Result of [`Curve::find_parameter_at_arc_length`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArcLengthParameter {
    /// `rdEndParam`: the parameter the arc length away from the start.
    pub end_param: f64,
    /// `*pbResultPastEnd`: the length runs past the end of the curve (the end
    /// parameter is then the curve end, or where the iteration left the curve).
    pub past_end: bool,
    /// False when the Newton iteration stopped moving (upstream returns
    /// `SM_ERR_NOT_CONVERGING` with the last parameter).
    pub converged: bool,
}

// ---- LocalPointSolve --------------------------------------------------------------------

/// The optional inputs of [`Curve::local_point_solve`].
#[derive(Debug, Clone, Copy, Default)]
pub struct PointSolveOptions<'a> {
    /// `cpdOptDistanceTolerance`: largest ray / curve gap for
    /// [`SolverOperation::Rayfire`] and [`SolverOperation::Signed3dDirectedMinimize`]
    /// (required there).
    pub distance_tolerance: Option<f64>,
    /// `cpdOptTargetDistance`: the distance of [`SolverOperation::AtDistance`]
    /// (required there).
    pub target_distance: Option<f64>,
    /// `cpOptVectors`: the ray direction (first entry) of
    /// [`SolverOperation::Rayfire`] and [`SolverOperation::Signed3dDirectedMinimize`]
    /// (required there).
    pub vectors: Option<&'a [Vec3]>,
}

/// A ray solve called without a required option (upstream `NER` on it): the caller's
/// error, with the status the C++ reports.
#[track_caller]
pub fn missing_ray_option(option: PointSolveOption) -> SolidError {
    SolidError::curve(OP_POINT, CurveFailure::PointSolveOptionMissing { option })
}

// ---- LocalCurveSolve --------------------------------------------------------------------

/// A necessary first-order condition for a constrained projected minimum.
/// The slope has the caller's distance units, independent of tangent speed.
/// At a boundary only the feasible direction is tested; interior points
/// must be stationary in both directions.
pub fn projected_minimum_slope_ok(
    t: f64,
    interval: &Extent1d,
    gap: Vec3,
    tangent: Vec3,
    tol: f64,
    from_left: bool,
) -> bool {
    if !t.is_finite() || !tol.is_finite() || tol < 0.0 || t < interval.min() || t > interval.max() {
        return false;
    }
    let speed = tangent.length();
    if !speed.is_finite() || speed == 0.0 {
        return false;
    }
    let slope = gap.dot(tangent / speed);
    slope.is_finite()
        && if from_left {
            slope <= tol
        } else {
            slope >= -tol
        }
}

// ---- LocalCurveIntersect ----------------------------------------------------------------

/// An intersection found by [`local_curve_intersect`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveIntersection {
    /// `rdMyParameter`.
    pub my_param: f64,
    /// `rdOtherParameter`.
    pub other_param: f64,
    /// `rdDeviation`: the distance between the two points.
    pub deviation: f64,
}

// ---- SmCurvePropertyGS::LocalSolve ------------------------------------------------------

/// A note [`CurvePropertyGs::local_solve_branch_with_note`] returns with its result. It is
/// not a failure of the local solve: the caller decides whether to stop on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurvePropertyNote {
    /// For an angle property, a corner of the span's pseudo box projects onto the view
    /// origin (within `SM_EFF_ZERO`), where it has no angle: the local solve ends there.
    /// Upstream returns `TRUE` (status `1`) here.
    CornerOnViewAxis,
}

impl CurvePropertyNote {
    /// The error of a caller that stops on this note, as upstream's callers stop on the
    /// status `1` (`SER`): a failure of the local solve whose comparison status
    /// ([`SolidError::sm_status`]) is `1`.
    #[must_use]
    pub fn into_error(self) -> SolidError {
        match self {
            Self::CornerOnViewAxis => Failure::new(OP_GS, CurveFailure::CornerOnViewAxis)
                .with_status(1)
                .into_error(),
        }
    }
}
