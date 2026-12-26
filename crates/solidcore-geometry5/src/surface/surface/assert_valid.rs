// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::*;

use crate::math::det;
use std::borrow::Cow;
use std::collections::BTreeSet;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::TANGENT_FIELD_TYPE;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::CurvePropertyType;
use crate::error::nurbs::NurbsFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::labels::{
    AXIS2_PLACEMENT_TYPE, B_SPLINE_SURFACE_TYPE, CONE_TYPE, CRV_ON_SURF_TYPE, CYLINDER_TYPE,
    FACE_TYPE, OFFSET_SURFACE_TYPE, PLANE_TYPE, SPHERE_TYPE, SRF_IN_VOLUME_TYPE, SURFACE_TYPE,
    SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE, TORUS_TYPE, TORUS_WITH_SPINDLE_APEX,
};
use crate::geom::assert_array::{
    assert_label_list, AssertArray, AssertReport, AssertReportLabel, ObjectKey, ReportSpec,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_point_distance, plane_point_distance};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{OperandObject, SolutionType};
use crate::geom::tol::are_same;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::is_zero;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::tol3d;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector3d::asin as sm_asin;
use crate::math::{
    max2, min2, rad_to_deg, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD,
    EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::ControlPointNet;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, UNIT};
use crate::surface::plane::Plane;
use crate::surface::surf_of_extrusion::CurveOrientType;

use crate::topology::brep_cache::CacheObject;
use super::p2::{CURVE_BOUNDED_SURFACE_TYPE, MAX_GEOMETRY_NESTING};

/// `SM_LEVEL_GIVEN`: run the tests of the called class only (base classes skipped).
pub const LEVEL_GIVEN: u8 = 4;

pub const OP: &str = "surface::surface::assert_valid";

/// `SmBoolean` reports go out with an undefined tolerance and value.
pub const UNDEF: f64 = UNDEF_DOUBLE;

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Per-call identities and depth for checks on owned geometry. No addresses or
/// global state participate in the identities of reports.
pub struct ContainedChecks<'a> {
    pub allocate: &'a mut dyn FnMut(u64) -> Result<ObjectKey>,
    pub root: ObjectKey,
    pub assigned: BTreeSet<ObjectKey>,
    pub ordinal: u64,
    pub depth: usize,
}

impl ContainedChecks<'_> {
    pub fn key(&mut self) -> Result<ObjectKey> {
        self.ordinal = self
            .ordinal
            .checked_add(1)
            .ok_or_else(|| invalid("contained report key space exhausted"))?;
        let key = (self.allocate)(self.ordinal)?;
        if key == self.root || !self.assigned.insert(key) {
            return Err(invalid(
                "contained report key duplicates another geometry key",
            ));
        }
        Ok(key)
    }
}

/// With positive weights a control line whose successive points advance along
/// its chord has a monotone projection. Require a margin for the Euclidean
/// conversion, the two differences and their dot product.
pub fn advancing_control_lines(net: &ControlPointNet, interior: bool) -> Result<bool> {
    let (nu, nv) = (net.u_count, net.v_count);
    if nv == 0 {
        return Err(invalid("control line stride is zero"));
    }
    if nu < 2 || nv < 2 {
        return Ok(false);
    }
    let advances = |start: usize, stride: usize, count: usize| {
        let point = |i: usize| net.points.get(i.checked_mul(stride)?.checked_add(start)?);
        let Some((&a, &b)) = point(0).zip(point(count - 1)) else {
            return false;
        };
        let chord = b - a;
        let length = chord.length();
        let line = || (0..count).map_while(point);
        let mut previous_step = None;
        line().zip(line().skip(1)).all(|(&p, &q)| {
            let step = q - p;
            // Every step that passes the projection bound exceeds its rounding.
            // Keep test #5's turns on the original interior lines.
            if interior
                && previous_step
                    .replace(step)
                    .is_some_and(|last| turns_back(step, last))
            {
                return false;
            }
            step.dot(chord)
                > step_within_rounding(p, q) * length
                    + step.length() * step_within_rounding(a, b)
                    + gamma(5) * step.length() * length
        })
    };
    let skip = usize::from(interior);
    Ok((skip..nu - skip).all(|u| {
        u.checked_mul(nv)
            .is_some_and(|start| advances(start, 1, nv))
    }) && (skip..nv - skip).all(|v| advances(v, nv, nu)))
}

/// Knot insertion preserves the surface and its parameterization. A high-degree
/// control polygon may zigzag although the curve it controls is strictly monotone.
/// Only accept the second representation when every open control line advances
/// strictly along its chord and passes the original turns test.
pub fn certify_monotone_net(part: &BSplineSurface, original: &ControlPointNet) -> Result<bool> {
    const MAX_POINTS: usize = 32_768;
    // Only exterior control lines are boundary curves of a clamped patch.
    // A reversal in an interior control line retains the original rejection.
    if original.points.len() > MAX_POINTS
        || original.weights.iter().any(|w| !w.is_finite() || *w <= 0.0)
        || !advancing_control_lines(original, true)?
    {
        return Ok(false);
    }
    for direction in [SurfParamType::U, SurfParamType::V] {
        let (_, multiplicities) = part.knots(direction, None)?;
        let end = Some(part.degree(direction) + 1);
        if multiplicities.first().copied() != end || multiplicities.last().copied() != end {
            return Ok(false);
        }
    }
    let mut refined = part.clone();
    for (direction, transverse) in [
        (SurfParamType::V, SurfParamType::U),
        (SurfParamType::U, SurfParamType::V),
    ] {
        let degree = refined.degree(direction);
        if degree < 3 {
            continue;
        }
        for _ in 0..3 {
            let (knots, _) = refined.knots(direction, None)?;
            let along = refined.number_control_points(direction);
            let across = refined.number_control_points(transverse);
            let extra = knots.len().saturating_sub(1).saturating_mul(degree);
            if along.saturating_add(extra).saturating_mul(across) > MAX_POINTS {
                break;
            }
            let mut insert = Vec::new();
            for pair in knots.windows(2) {
                let &[lo, hi] = pair else { continue };
                let mid = lo + (hi - lo) * 0.5;
                if lo < mid && mid < hi {
                    insert.extend(std::iter::repeat_n(mid, degree));
                }
            }
            if insert.is_empty() {
                break;
            }
            if !insert_refinement_knots(&mut refined, direction, &insert)? {
                return Ok(false);
            }
            let net = refined.control_point_net()?;
            if net.weights.iter().any(|w| !w.is_finite() || *w <= 0.0) {
                return Ok(false);
            }
            if advancing_control_lines(&net, false)?
                && !grid_has_non_monotonic_points_to_rounding(
                    &net.points,
                    net.v_count,
                    false,
                    false,
                )?
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// A parameter on or outside a knot endpoint refuses this refinement. Other
/// insertion failures retain their operation and cause.
pub fn insert_refinement_knots(
    surface: &mut BSplineSurface,
    direction: SurfParamType,
    knots: &[f64],
) -> Result<bool> {
    match surface.insert_knots(direction, knots) {
        Ok(()) => Ok(true),
        Err(e)
            if matches!(
                e.root_cause().nurbs_failure(),
                Some(NurbsFailure::Parameter)
            ) =>
        {
            Ok(false)
        }
        Err(e) => Err(e),
    }
}

/// `SmBSplineSurface::HasKnotMultiplicityGreaterThanDegree`
/// (`sm_HasKnotMultiplicityGreaterThanDegree`): an end knot of multiplicity above
/// `degree + 1` or an interior knot above `degree`, in u or v. `false` without NURB.
///
/// # Errors
///
/// Those of the knot queries.
pub fn has_knot_multiplicity_greater_than_degree(b: &BSplineSurface) -> Result<bool> {
    // no work - no BSplineSurface representation
    if b.gw_nurb().is_none() {
        return Ok(false);
    }
    for dir in [SurfParamType::U, SurfParamType::V] {
        let deg = b.degree(dir);
        let (_, mults) = b.knots(dir, None)?;
        let last = mults.len().wrapping_sub(1);
        for (ii, &m) in mults.iter().enumerate() {
            if ii == 0 || ii == last {
                if m > deg + 1 {
                    return Ok(true);
                }
            } else if m > deg {
                return Ok(true);
            }
        }
    }

    // all done
    Ok(false)
}

/// The Euclidean control point `Pw[i][j]` of `net` (`v_count` points per row).
pub fn net_point(points: &[Point3], v_count: usize, i: i64, j: i64) -> Result<Point3> {
    points
        .get(net_index(v_count, i, j)?)
        .copied()
        .ok_or_else(|| invalid("control point index past the net"))
}

/// The index of control point `(i, j)` in a net stored row by row, `v_count` per row.
fn net_index(v_count: usize, i: i64, j: i64) -> Result<usize> {
    let (Ok(i), Ok(j)) = (usize::try_from(i), usize::try_from(j)) else {
        return Err(invalid("control point index before the net"));
    };
    if j >= v_count {
        return Err(invalid("control point index past the net"));
    }
    i.checked_mul(v_count)
        .and_then(|x| x.checked_add(j))
        .ok_or_else(|| invalid("control point index past the net"))
}

pub fn count(v: usize) -> Result<i64> {
    i64::try_from(v).map_err(|_| invalid("count out of range"))
}

/// `SmBSplineSurface::HasDegenerateControlPointRow`: some interior row (or column) of
/// control points has a box whose longest side is within `tol` (`<= 0`:
/// `SM_ZONE_TOL_3D`), and the surface has a point iso line there. `false` without NURB.
///
/// The box's size, not [`Extent3d::max_dimension`] (its largest absolute coordinate),
/// so the verdict does not depend on where the row sits (#33735 entry 128).
///
/// Not upstream: a collapsed row is degenerate only when the surface collapses with it,
/// that is when every row of the support of the iso line at some interior knot is
/// collapsed (for a knot of multiplicity `m` the `degree + 1 - m` rows whose basis
/// functions are not zero there; one row at a knot of multiplicity `degree`). A
/// collapsed row elsewhere only steers the surface: the middle row of a quadratic loft
/// through three concentric circles, the larger two at the ends, sits on the axis
/// (`2 C(1/2) - (C(0) + C(1)) / 2`, the waist circle's double less the mean of the end
/// ones) while every section is a circle of radius at least the waist's; a horn
/// torus's tube meets its axis with its tangent row there, as does a pipe whose bend
/// radius equals its profile's, and a Duffy pole chart of a surface with `S_u = S_v`
/// at the pole. Upstream's check, measuring the box's largest coordinate, never saw
/// these rows away from the origin. A run of `degree` collapsed rows across a simple
/// knot collapses the iso line there, and is still degenerate.
///
/// Not upstream: with weights, collapsed support lines alone do not make the iso line a
/// point. At a knot `t*` across the lines, the iso line is the rational B-spline curve
/// with control points `C_k = sum_l N_l w_(k,l) P_(k,l) / sum_l N_l w_(k,l)` and weights
/// `sum_l N_l w_(k,l)`, `l` over the support's lines, `N_l` their basis values at `t*`,
/// `P_(k,l)` and `w_(k,l)` the `k`-th point of line `l` and its weight. With positive
/// weights the curve is a point exactly when its control points coincide, so the
/// support makes the iso line a point when the box of the `C_k` has no side longer
/// than the tolerance. The test is conservative: the box of the control points bounds
/// the curve's coordinate spans, not its arc length, and a point needs the whole box
/// within the tolerance. The combination is taken on the offsets `P_(k,l) - P_ref` from
/// a point of the support (its first line's first point), so that its rounding, and the
/// verdict, do not depend on where the surface sits; and the box must be within the
/// tolerance with a margin for that rounding, `(5 + 8 degree) EPSILON M`, `M` the largest
/// coordinate of the support's points (derived where it is computed), so that a point
/// verdict is certified: where the margin alone reaches the tolerance (`M` past about
/// `1e8` for a cubic at the check's `1e-6`) the surface is not called degenerate. The
/// margin is on this box only: the box test of each collapsed line stays as upstream's.
/// Without weights (all 1) the `C_k` of collapsed lines always
/// coincide; with them, lines collapsed onto different points give a curve between
/// them wherever the weights' ratio changes along it, and the surface is regular there.
///
/// Not upstream: every interior row and every interior column is read. Upstream's loops
/// run `while (... && bDegen)`, the flag carried from one line to the next and from the
/// rows to the columns, so its scan stops at the first line that is not collapsed: it
/// reads row 1 only (column 1 only when there is no interior row), and a pinch further
/// on, or across the columns, is never seen (#34157).
///
/// # Errors
///
/// Those of the control net query.
pub fn has_degenerate_control_point_row(b: &BSplineSurface, tol: f64) -> Result<bool> {
    let Some(nurb) = b.gw_nurb() else {
        return Ok(false);
    };

    let tolerance = if tol > 0.0 { tol } else { ZONE_TOL_3D };

    let net = b.control_point_net()?;
    let pt = |i: i64, j: i64| net_point(&net.points, net.v_count, i, j);
    let i_n = count(net.u_count)? - 1; // max 1st index in PW
    let i_m = count(net.v_count)? - 1; // max 2nd index in PW
    let degree_u = count(b.degree(SurfParamType::U))?;
    let degree_v = count(b.degree(SurfParamType::V))?;

    // whether the control points `(i, j)` for `k` in `0..=last` (`at(k)` gives the
    // index pair) all lie in a box no side of which is longer than the tolerance
    let collapsed = |last: i64, at: &dyn Fn(i64) -> (i64, i64)| -> Result<bool> {
        let (i, j) = at(0);
        let mut row_box = Extent3d::new();
        row_box.add_point(pt(i, j)?);
        for k in 1..=last {
            let (i, j) = at(k);
            row_box.add_point(pt(i, j)?);
            if row_box.size().max_dimension() > tolerance {
                return Ok(false);
            }
        }
        Ok(true)
    };
    let row = |ii: i64| collapsed(i_m, &|jj| (ii, jj));
    let column = |jj: i64| collapsed(i_n, &|ii| (ii, jj));

    // the weight of control point `(i, j)`: 1 in a non-rational net, and for a
    // non-rational point of a rational one (whose weight the net holds as 0)
    let weight = |i: i64, j: i64| -> Result<f64> {
        if net.weights.is_empty() {
            return Ok(1.0);
        }
        let w = *net
            .weights
            .get(net_index(net.v_count, i, j)?)
            .ok_or_else(|| invalid("control point index past the net"))?;
        Ok(if w == 0.0 { 1.0 } else { w })
    };
    // whether the iso line supported by the collapsed lines from `lo` on, with basis
    // values `n` at its knot, is one point: the box of its control points `C_k` (point
    // `k` in `0..=last` of line `l` at `at(l, k)`) has no side longer than the tolerance;
    // weights that are not positive leave the collapsed lines to decide, as without them;
    // the `C_k` are taken as offsets from the first point of line `lo`, so that their
    // rounding does not grow with the distance from the origin
    let one_point = |lo: i64,
                     n: &[f64],
                     degree: i64,
                     last: i64,
                     at: &dyn Fn(i64, i64) -> (i64, i64)|
     -> Result<bool> {
        let (i, j) = at(lo, 0);
        let reference = pt(i, j)?;
        let mut largest = 0.0_f64; // the support's largest coordinate, `M`
        let mut iso = Extent3d::new();
        for k in 0..=last {
            let (mut x, mut y, mut z, mut total) = (0.0, 0.0, 0.0, 0.0);
            for (l, &n_l) in (lo..).zip(n) {
                let (i, j) = at(l, k);
                let p = pt(i, j)?;
                largest = largest.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
                let nw = n_l * weight(i, j)?;
                x += nw * (p.x - reference.x);
                y += nw * (p.y - reference.y);
                z += nw * (p.z - reference.z);
                total += nw;
            }
            if total.is_nan() || total <= 0.0 {
                return Ok(true);
            }
            iso.add_point(Point3::new(x / total, y / total, z / total));
            if iso.size().max_dimension() > tolerance {
                return Ok(false);
            }
        }
        // the rounding of the C_k, in units of u = EPSILON / 2 times M (every
        // coordinate within M, every offset within 2M, and the convex combination
        // C_k too): each Euclidean point carries u (its division by the weight), so an
        // offset 2u, plus u of its own 2M: 4; the products and the sums of the L lines
        // (L <= degree) 2u(L + 1) on the numerator and as much again through the
        // denominator and the division: 4L + 4; the basis values' relative error
        // (degree levels of a product, a quotient and a sum each, 3 degree u) moves a
        // convex combination of offsets at most 4M apart by 12 degree; the box's
        // difference of two values within 2M, 2. Together at most 10 + 16 degree,
        // that is (5 + 8 degree) EPSILON M. A box within the tolerance only after
        // that margin is a certified point; where the margin alone reaches the
        // tolerance no collapse can be certified.
        let factor = u16::try_from(degree).map_or(f64::INFINITY, |d| 5.0 + 8.0 * f64::from(d));
        let margin = factor * f64::EPSILON * largest;
        Ok(iso.size().max_dimension() + margin <= tolerance)
    };
    let rows_point = |lo: i64, n: &[f64]| one_point(lo, n, degree_u, i_m, &|l, k| (l, k));
    let columns_point = |lo: i64, n: &[f64]| one_point(lo, n, degree_v, i_n, &|l, k| (k, l));
    let (_, mults_u) = b.knots(SurfParamType::U, None)?;
    let (_, mults_v) = b.knots(SurfParamType::V, None)?;
    // every interior row, then every interior column (upstream stops at the first line
    // that is not collapsed, so it reads row 1 only)
    for ii in 1..i_n {
        if row(ii)?
            && iso_line_collapses(
                ii,
                i_n,
                degree_u,
                nurb.u_knots(),
                &mults_u,
                &row,
                &rows_point,
            )?
        {
            return Ok(true);
        }
    }
    for jj in 1..i_m {
        if column(jj)?
            && iso_line_collapses(
                jj,
                i_m,
                degree_v,
                nurb.v_knots(),
                &mults_v,
                &column,
                &columns_point,
            )?
        {
            return Ok(true);
        }
    }

    Ok(false)
}

/// Whether the collapsed control line `at` (of `0..=last`, `line(l)` telling whether line
/// `l` is collapsed) makes an iso line of the surface a point: an interior knot of
/// multiplicity `m` whose first index is `k` (of the knot vector `knots`, `mults` the
/// multiplicities of its values, degree `degree`) has the lines `k + m - 1 - degree ..= k - 1`
/// as the support of its iso line (the lines whose basis functions are not zero there; past `m = degree`,
/// line `k - 1` on one side and line `k + m - 1 - degree` on the other), and that iso line
/// is a point when every line of a support holding `at` is collapsed and, for a support of
/// more than one line, `one_point(lo, n)` says the iso line is one point (`n` the basis
/// values of lines `lo..=hi` at the knot).
fn iso_line_collapses(
    at: i64,
    last: i64,
    degree: i64,
    knots: &[f64],
    mults: &[usize],
    line: &dyn Fn(i64) -> Result<bool>,
    one_point: &dyn Fn(i64, &[f64]) -> Result<bool>,
) -> Result<bool> {
    let mut c = 0;
    for (i, &m) in mults.iter().enumerate() {
        let m = count(m)?;
        c += m;
        if i == 0 || i + 1 == mults.len() {
            continue;
        }
        let k = c - m;
        let (lo, hi) = (k + m - 1 - degree, k - 1);
        let supports = if lo <= hi {
            [(lo, hi), (lo, hi)]
        } else {
            [(hi, hi), (lo, lo)]
        };
        for (lo, hi) in supports {
            if lo < 0 || hi > last || at < lo || at > hi {
                continue;
            }
            let mut all = true;
            for l in lo..=hi {
                all &= line(l)?;
            }
            if all && (lo == hi || one_point(lo, &support_basis(knots, degree, k, lo, hi)?)?) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// The basis values of degree `degree` of lines `lo..=hi` at knot index `k` of `knots`
/// (the support of the iso line there, more than one line, so the knot's multiplicity is
/// below the degree and its basis continuous).
fn support_basis(knots: &[f64], degree: i64, k: i64, lo: i64, hi: i64) -> Result<Vec<f64>> {
    let u = *usize::try_from(k)
        .ok()
        .and_then(|k| knots.get(k))
        .ok_or_else(|| invalid("knot index past the knots"))?;
    let p = usize::try_from(degree).map_err(|_| invalid("negative degree"))?;
    let basis = KnotVector::from_slice(knots)?.basis_eval(p, u, Side::Left)?;
    let first = count(basis.span)? - degree;
    Ok((lo..=hi)
        .map(|l| {
            usize::try_from(l - first)
                .ok()
                .and_then(|i| basis.values.get(i))
                .copied()
                .unwrap_or(0.0)
        })
        .collect())
}

/// `SmPointGrid(sPoints, lRowSize, dTol3d, bClosedCol, bClosedRow, ...)` followed by
/// `HasNonMonotonicPoints` (`SetUpMonotonic`): whether a row or column of the grid of
/// `points` (`row_size` per row) turns back by more than 170 degrees between
/// neighbouring differences (coincident pairs skipped). As upstream, a failing column
/// clears the row flag.
///
/// Closed rows and columns compare the final difference with the closing difference
/// as well (#2683); upstream omits that last turn.
///
/// A pair counts as coincident below an absolute `SM_EFF_ZERO`, as upstream. Test #5 of
/// `AssertValid` takes [`grid_has_non_monotonic_points_to_rounding`] instead, which counts
/// a step within the rounding of the two points it is between; this entry point is left
/// for the curved Setback fill's net certificate (#2366), whose own criterion is #2243's
/// question.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a zero row size (upstream divides by zero) or
/// an index past the points (a partial last row).
pub fn grid_has_non_monotonic_points(
    points: &[Point3],
    row_size: usize,
    closed_col: bool,
    closed_row: bool,
) -> Result<bool> {
    grid_non_monotonic(
        points,
        row_size,
        closed_col,
        closed_row,
        Zero::Absolute,
        Poles::default(),
        0.0,
    )
}

/// [`grid_has_non_monotonic_points`] taking a step for no step when it is within the
/// rounding of the two control points it is between ([`step_within_rounding`]), instead
/// of upstream's absolute `SM_EFF_ZERO`, and keeping the last step that had a direction
/// as the one the next is compared against. This is what `AssertValid` test #5 asks, so
/// it is solidcore's result for a B-spline surface; the difference from
/// `SmPointGrid::SetUpMonotonic` is recorded in `WR-737`.
///
/// A direction is what the pass reads off a step, and a step shorter than the rounding of
/// its own endpoints has none: the two points are one point as far as the numbers can
/// say. Upstream tests an absolute `SM_EFF_ZERO` instead, and one ulp of a coordinate is
/// above 1e-12 past about 8192 mm from the origin, so a collapsed or repeated row that
/// carries one-ulp noise there reads as a zigzag reversing at every point, where the whole
/// row is one point to rounding (WR-737, #2560). A width fixed in millimetres is not the
/// criterion either: a net whose steps really are that short would hide a reversal behind
/// it. The bound grows with the coordinates instead, and stays exact at any distance from
/// the origin.
///
/// Upstream replaces the last difference with the skipped one, which costs nothing at an
/// absolute `SM_EFF_ZERO` but here would make the step after a passed-over one be passed
/// over too, so a reversal across a step of rounding would go unseen. A step within
/// rounding carries no direction, so it is passed over instead and the last one that had a
/// direction is kept (#2560).
/// For a closed line this includes the comparison between the last and first steps
/// carrying a direction, across any coincident steps at the seam (#2683).
///
/// # Errors
///
/// Those of [`grid_has_non_monotonic_points`].
pub fn grid_has_non_monotonic_points_to_rounding(
    points: &[Point3],
    row_size: usize,
    closed_col: bool,
    closed_row: bool,
) -> Result<bool> {
    grid_non_monotonic(
        points,
        row_size,
        closed_col,
        closed_row,
        Zero::Rounding,
        Poles::default(),
        0.0,
    )
}

/// A bound on the rounding of the step from `p0` to `p1`, both Euclidean control points of
/// a net: within it the step is no step.
///
/// The bound is the one the pole classifier of the layer split certifies, `eval::collapse`
/// (`crates/solidcore/src/eval/collapse.rs`); both use the shared `u` and `gamma_k` from
/// [`crate::nurbs::math`]:
/// `Hom::euclid` returns each Euclidean point `P = x / w` with a bound
/// `e = (sqrt(3) ex + |P| ew) / (|w| - ew) + 2 u |P|` on its rounding, from the error
/// `(ex, ew)` of the homogeneous point it comes from, and a step is zero when
/// `|P1 - P0| <= e0 + e1 + gamma_3 (|P0| + |P1|)`, the last term covering the subtraction.
/// A net read off a surface (`GetControlPointNet`) divides the stored homogeneous points,
/// which are exact as stored, so `ex = ew = 0` and `e = 2 u |P|` per point: the
/// homogeneous half of `Hom::euclid` has nothing to contribute here. The weight is
/// in the bound through `|P| = |x| / |w|`, which a bound on the coordinates alone misses
/// (a sphere's pole rows carry `w = sqrt(2) / 2`).
fn step_within_rounding(p0: Point3, p1: Point3) -> f64 {
    let (l0, l1) = (p0.length(), p1.length());
    2.0 * UNIT * (l0 + l1) + gamma(3) * (l0 + l1)
}

/// How the monotonicity pass recognises a step too short to carry a direction, and what
/// becomes of it.
#[derive(Clone, Copy)]
pub enum Zero {
    /// Upstream: shorter than an absolute `SM_EFF_ZERO`, and carried forward as the
    /// difference the next step is compared against.
    Absolute,
    /// Within the rounding of the two points it is between
    /// ([`step_within_rounding`]), and passed over, so that the last step that had a
    /// direction stays the one the next is compared against.
    Rounding,
}

impl Zero {
    /// Whether the `step` from `p0` to `p1` is too short to carry a direction.
    fn is_zero(self, step: Vec3, p0: Point3, p1: Point3) -> bool {
        match self {
            Zero::Absolute => step.length_squared() < EFF_ZERO_SQ,
            Zero::Rounding => step.length() <= step_within_rounding(p0, p1),
        }
    }

    /// Whether such a step becomes the difference the next step is compared against.
    fn carries_forward(self) -> bool {
        matches!(self, Zero::Absolute)
    }
}

/// The end rows and columns of a net that are poles: every control point within a tolerance
/// of the others. The surface is one point along such a line, so its steps are the noise of
/// whatever made the net and carry no direction, however they compare with the rounding of
/// their own points ([`Zero::Rounding`]): the corner patch of a shell, 3000 mm from the
/// origin, has a pole whose five points alternate by 7.3e-12, sixteen units in the last
/// place (tangency-labs/solidcraft#32234). An interior line within the tolerance is no
/// pole; tests #2 and #3 speak for it, at the same tolerance and by the same box.
///
/// The surface along the line lies in the hull of its control points only where their weights
/// are positive. With a zero or negative weight a line of close points can carry a long curve,
/// so a line with such a weight, or one that is not finite, is no pole.
#[derive(Clone, Copy, Default)]
pub struct Poles {
    /// The first and the last row.
    pub rows: [bool; 2],
    /// The first and the last column.
    pub cols: [bool; 2],
}

impl Poles {
    /// The poles of `net`: its end lines whose points lie in a box no side of which is
    /// longer than `tol` and whose weights are finite and positive.
    pub fn of(net: &ControlPointNet, tol: f64) -> Result<Self> {
        let (rows, cols) = (net.u_count, net.v_count);
        if rows == 0 || cols == 0 {
            return Ok(Self::default());
        }
        let pole = |start: usize, step: usize, len: usize| -> Result<bool> {
            let mut line = Extent3d::new();
            for l in 0..len {
                let at = start + l * step;
                // (a non-rational net has no weights)
                if net
                    .weights
                    .get(at)
                    .is_some_and(|w| !w.is_finite() || *w <= 0.0)
                {
                    return Ok(false);
                }
                let p = net.points.get(at);
                line.add_point(*p.ok_or_else(|| invalid("point grid index past the points"))?);
            }
            Ok(line.size().max_dimension() <= tol)
        };
        Ok(Self {
            rows: [pole(0, 1, cols)?, pole((rows - 1) * cols, 1, cols)?],
            cols: [pole(0, cols, rows)?, pole(cols - 1, cols, rows)?],
        })
    }

    /// Whether row `i` of `count` is a pole.
    const fn row(self, i: usize, count: usize) -> bool {
        (self.rows[0] && i == 0) || (self.rows[1] && i + 1 == count)
    }

    /// Whether column `j` of `count` is a pole.
    const fn col(self, j: usize, count: usize) -> bool {
        (self.cols[0] && j == 0) || (self.cols[1] && j + 1 == count)
    }
}

/// Test #5's turn between two successive differences that carry a direction.
fn turns_back(v1: Vec3, v0: Vec3) -> bool {
    let ang_rad = v1.angle_between(v0).unwrap_or(0.0); // out: 0 to Pi
    rad_to_deg(ang_rad) > 170.0
}

/// Whether a closed line turns back at its seam, `last` being its last step and `first` its
/// first, over a closing step `gap` that is only the line's closure (`None` where the closing
/// step has no direction or is a step of the line, `first` then being that step). The turn
/// between the two has to be a reversal, and one read through the gap as well: two turns that
/// share a sharp corner at the seam between them pass with the gap as a step, and passing over
/// it must not refuse them.
fn seam_turns_back(first: Vec3, last: Vec3, gap: Option<Vec3>) -> bool {
    turns_back(first, last) && gap.is_none_or(|gap| turns_back(gap, last) || turns_back(first, gap))
}

/// [`grid_has_non_monotonic_points`] over a way of recognising a step that carries no
/// direction (`zero`), passing over such a step instead of making it the last difference
/// where `zero` says so, and over the steps along the net's `poles`.
///
/// The step of a closed line from its last point to its first carries no direction where it
/// is `seam_gap` or shorter: the tolerance the line was found closed within, 0 for none. A
/// section whose end misses its start by a rounding error closes with a step of that error,
/// which points any way, and read as a direction it refuses a sound loft. The turn between the
/// steps on either side of the seam is still compared ([`seam_turns_back`]), so a `seam_gap`
/// only ever passes more lines than 0 does.
pub fn grid_non_monotonic(
    points: &[Point3],
    row_size: usize,
    closed_col: bool,
    closed_row: bool,
    zero: Zero,
    poles: Poles,
    seam_gap: f64,
) -> Result<bool> {
    if row_size == 0 {
        return Err(invalid("point grid row size is zero"));
    }
    let at = |i: usize| -> Result<Point3> {
        points
            .get(i)
            .copied()
            .ok_or_else(|| invalid("point grid index past the points"))
    };
    let size = points.len();
    let col_cnt = row_size;
    let row_cnt = size / row_size;
    let monotonic_col = true;
    let mut monotonic_row = true;

    // First the rows (constant i, varying j)
    let mut idx = 0;
    let mut ii = 0;
    while ii < row_cnt && monotonic_row {
        if poles.row(ii, row_cnt) {
            idx += row_size;
            ii += 1;
            continue;
        }
        // pick iteration bounds for closed and open cases
        let (mut j0, mut j1) = if closed_row {
            (idx + row_size - 1, idx)
        } else {
            (idx, idx + 1)
        };

        // get first point pair difference
        let mut vec0 = at(j1)? - at(j0)?;
        let mut zero0 = zero.is_zero(vec0, at(j0)?, at(j1)?);
        let gap = (closed_row && !zero0 && vec0.length() <= seam_gap).then_some(vec0);
        zero0 |= gap.is_some();
        let mut first_direction = (!zero0).then_some(vec0);

        // next row start
        idx += row_size;

        // for every pair of points in this row
        j1 += 1;
        j0 = j1 - 1;
        while j1 < idx {
            let vec1 = at(j1)? - at(j0)?;
            let zero1 = zero.is_zero(vec1, at(j0)?, at(j1)?);

            // skip coincident control points
            if zero0 || zero1 {
                // A directionless closing step must not prevent the rounding walk
                // from closing against the first real direction it encounters.
                if !zero.carries_forward() && !zero1 && first_direction.is_none() {
                    first_direction = Some(vec1);
                }
                // a step that carries no direction does not become the difference the
                // next step is compared against unless `zero` carries it forward
                // (upstream does, and a reversal across it goes unseen); until a step
                // with a direction has been seen there is nothing to keep
                if zero.carries_forward() || zero0 {
                    vec0 = vec1;
                    zero0 = zero1;
                }
                j1 += 1;
                j0 = j1 - 1;
                continue;
            }

            // look for change in direction
            if turns_back(vec1, vec0) {
                monotonic_row = false;
                break;
            }

            vec0 = vec1;
            zero0 = zero1;
            j1 += 1;
            j0 = j1 - 1;
        }
        if closed_row
            && !zero0
            && first_direction.is_some_and(|first| seam_turns_back(first, vec0, gap))
        {
            monotonic_row = false;
        }
        ii += 1;
    }

    // for every col
    let mut idx = 0;
    let mut jj = 0;
    while jj < col_cnt && monotonic_col {
        if poles.col(jj, col_cnt) {
            idx += 1;
            jj += 1;
            continue;
        }
        // pick iteration bounds for closed and open cases
        let (mut i0, mut i1) = if closed_col {
            ((idx + size).wrapping_sub(row_size), idx)
        } else {
            (idx, idx + row_size)
        };

        // get first point pair difference
        let mut vec0 = at(i1)? - at(i0)?;
        let mut zero0 = zero.is_zero(vec0, at(i0)?, at(i1)?);
        let gap = (closed_col && !zero0 && vec0.length() <= seam_gap).then_some(vec0);
        zero0 |= gap.is_some();
        let mut first_direction = (!zero0).then_some(vec0);

        // next col start
        idx += 1;

        // for every pair of points in this col
        i1 += row_size;
        i0 = i1 - row_size;
        while i1 < size {
            let vec1 = at(i1)? - at(i0)?;
            let zero1 = zero.is_zero(vec1, at(i0)?, at(i1)?);

            // skip coincident control points (as in the row pass above)
            if zero0 || zero1 {
                if !zero.carries_forward() && !zero1 && first_direction.is_none() {
                    first_direction = Some(vec1);
                }
                if zero.carries_forward() || zero0 {
                    vec0 = vec1;
                    zero0 = zero1;
                }
                i1 += row_size;
                i0 = i1 - row_size;
                continue;
            }

            // look for change in direction
            if turns_back(vec1, vec0) {
                // (upstream marks the row flag here)
                monotonic_row = false;
                break;
            }

            vec0 = vec1;
            zero0 = zero1;
            i1 += row_size;
            i0 = i1 - row_size;
        }
        if closed_col
            && !zero0
            && first_direction.is_some_and(|first| seam_turns_back(first, vec0, gap))
        {
            monotonic_row = false;
        }
        jj += 1;
    }

    // HasNonMonotonicPoints
    Ok(!(monotonic_col && monotonic_row))
}

/// The tolerance on a cone generator's line scale against `1/cos(half angle)`, the half
/// angle in radians. The cone keeps its half angle in degrees, so `1/cos` of it carries the
/// angle's own rounding: a few ulps of the angle, times `d(1/cos)/d(angle) = sin/cos^2`.
/// That is far below the relative `EFF_ZERO` until the cone is nearly flat (half angle near
/// 90 degrees, where cos is tiny), and then it is the larger term.
pub fn generator_scale_tolerance(line_scale: f64, half_angle: f64) -> f64 {
    let angle_rounding = 4.0 * f64::EPSILON * half_angle.abs();
    let conditioning = det::sin(half_angle).abs() / (det::cos(half_angle) * det::cos(half_angle));
    (1.0 + line_scale) * EFF_ZERO + conditioning * angle_rounding
}

/// Number of sample points along the generator curve checked against the NURBS form.
pub const REV_GEN_SAMPLE_COUNT: usize = 4;

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// `SmVector3d::AngleBetween` with its status ignored: the angle it writes, `0` when
/// a vector has zero length.
pub fn angle_or_zero(a: Vec3, b: Vec3) -> f64 {
    a.angle_between(b).unwrap_or(0.0)
}

/// Whether `angle_rad` is within `SM_EFF_ZERO_RAD` of `0` or `PI`, and its distance to
/// the nearer one (`smos_Min(smos_Fabs(a), smos_Fabs(a - SM_PI))`).
pub fn parallel_angle(angle_rad: f64) -> (bool, f64) {
    (
        is_zero_to_tol(angle_rad, EFF_ZERO_RAD) || is_zero_to_tol(angle_rad - PI, EFF_ZERO_RAD),
        min2(angle_rad.abs(), (angle_rad - PI).abs()),
    )
}
