// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p8` has in this crate, besides all that the crates below have under this name.


use super::p1::OperandDomain;
use super::p1::SolveOperands;
use super::p2::original_surface;
use super::p2::CrossSectionValues;
use super::p2::TangencyType;
use super::p4::NoObject;
use super::p5::DropPointOptions;
use super::p6::SampleOptions;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::line::Line;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, line_plane_intersect_uv};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::interval_vector::{cross, dot};
use crate::geom::local_solve_nd::TerminationReason;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::solution_array::{
    Contact, OperandObject, SideRecord, Solution, SolutionArray, SolutionObject, SolutionType,
    SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::plane::Coincidence;
use crate::surface::surface_cache::BezierPatch;
use std::borrow::Cow;
use std::sync::OnceLock;

pub const OP_KNOTS: &str = "surface::surface::p8::Surface::find_knots_by_max_continuity";
const OP_BNDRY: &str = "surface::surface::p8::intersect_srf_bndry_crv";
pub const OP_COINC: &str = "surface::surface::p8::Surface::base_coincidence_check";
pub const OP_BLEND: &str = "surface::surface::p8::Surface::create_blend_surface";
pub const OP_CURVE: &str = "surface::surface::p8::Surface::global_curve_intersect";
pub const OP_LINE: &str = "surface::surface::p8::Surface::base_global_line_intersect";
pub const OP_SP: &str = "surface::surface::p8::SpGlobalSolver::local_solve_branch";
pub const OP_INVERT: &str = "surface::surface::p8::Surface::invert_point_near_singularity";
pub const OP_LOCAL_LINE: &str = "surface::surface::p8::Surface::local_line_intersect";

/// The 6 x 6 grid of `CoincidenceCheck` (`lNumSamples`).
pub const NUM_SAMPLES: usize = 6;

// ---- calls into other units (the only unported one is DropCurve, below) ---------------------

/// `smsurf_CheckShapeMatch(sPVV0, sPVV1, tol, angTolRad, bSuccess)`: `bSuccess`. The
/// evaluation matrices are modified in place, as upstream's arrays are (its section
/// evaluations pass on their statuses, as the fork, WR-663).
pub fn check_shape_match(
    pvv0: &mut [[Vec3; 3]; 3],
    pvv1: &mut [[Vec3; 3]; 3],
    tol_3d: f64,
    ang_tol_rad: f64,
) -> Result<bool> {
    super::p3::check_shape_match(pvv0, pvv1, tol_3d, ang_tol_rad)
}

/// Whether a surface sampled into `p` ([`evaluate_3x3_into`]: `p[1][0]` is `S_u`, `p[0][1]`
/// is `S_v`) is regular there: neither first derivative vanishes against the other, to the
/// square root of effective zero.
pub fn regular(p: &[[Vec3; 3]; 3]) -> bool {
    let (su, sv) = (p[1][0].length(), p[0][1].length());
    su.min(sv) > EFF_ZERO_SQRT * su.max(sv)
}

/// The UV point and the inward UV binormal of parameter `t` on boundary `index` of
/// `domain` (0: v min, 1: u max, 2: v max, 3: u min).
pub fn boundary_uv(domain: &Extent2d, index: usize, t: f64) -> (Point2, Vec2) {
    match index {
        0 => (Point2::new(t, domain.min().y), Vec2::new(0.0, 1.0)),
        1 => (Point2::new(domain.max().x, t), Vec2::new(-1.0, 0.0)),
        2 => (Point2::new(t, domain.max().y), Vec2::new(0.0, -1.0)),
        3 => (Point2::new(domain.min().x, t), Vec2::new(1.0, 0.0)),
        // the switch upstream leaves the values unset; there are never more than 4 sides
        _ => (Point2::new(t, domain.min().y), Vec2::new(0.0, 0.0)),
    }
}

/// Not upstream: whether two cones (a cylinder is a cone of semi-angle 0), each as its axis
/// placement, its radius at the placement's origin and its slope (the tangent of its
/// semi-angle, the radius's change per unit of height along the Z axis), are one surface inside
/// `region` by their definitions alone ([`Surface::same_analytic_surface`]). `None` when their
/// axes are not one line within `tol` at the box's diagonal
/// ([`Axis2Placement::are_coaxial`]); otherwise whether their radii differ by at most `tol` at
/// both ends of the box along the first's axis (a radius is linear in the height), in either
/// sense: both nappes are one surface, so the radius and slope may both flip sign.
#[must_use]
pub fn coaxial_cones_agree(
    a: (&Axis2Placement, f64, f64),
    b: (&Axis2Placement, f64, f64),
    tol: f64,
    region: &Extent3d,
) -> Option<bool> {
    let ((pa, r0, s0), (pb, rb, sb)) = (a, b);
    if !pa.are_coaxial(pb, tol, region.size().length()) {
        return None;
    }
    // The second cone on the first's axis: its radius at the first's origin and its slope
    // per unit of the first's height.
    let sense = pa.z_axis().dot(pb.z_axis()).signum();
    let height = (pa.origin() - pb.origin()).dot(pb.z_axis());
    let (radius, slope) = (rb + sb * height, sense * sb);
    // The box's extent along the first's axis; the radii gap is linear in it.
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for corner in 0..8 {
        let at = |i: usize| {
            if (corner >> i) & 1 == 1 {
                region.max_at(i)
            } else {
                region.min_at(i)
            }
        };
        let p = Point3::new(at(0), at(1), at(2));
        let h = (p - pa.origin()).dot(pa.z_axis());
        lo = lo.min(h);
        hi = hi.max(h);
    }
    let close = |r: f64, s: f64| {
        [lo, hi]
            .iter()
            .all(|h| ((r0 + s0 * h) - (r + s * h)).abs() <= tol)
    };
    Some(close(radius, slope) || close(-radius, -slope))
}

/// Not upstream: whether two tori with holes, each as its placement (centre and axis) and its
/// major and minor radii, are one surface by their definitions
/// ([`Surface::same_analytic_surface`]): coaxial within `tol` at `reach`
/// ([`Axis2Placement::are_coaxial`]), centres and both radii within `tol`.
#[must_use]
pub fn tori_agree(
    a: (&Axis2Placement, f64, f64),
    b: (&Axis2Placement, f64, f64),
    tol: f64,
    reach: f64,
) -> bool {
    let ((pa, major_a, minor_a), (pb, major_b, minor_b)) = (a, b);
    pa.are_coaxial(pb, tol, reach)
        && (pa.origin() - pb.origin()).length() <= tol
        && (major_a - major_b).abs() <= tol
        && (minor_a - minor_b).abs() <= tol
}

/// Not upstream: whether two spheres, as (centre, radius), are one surface by their
/// definitions ([`Surface::same_analytic_surface`]): centres and radii within `tol`.
#[must_use]
pub fn balls_agree(a: (Point3, f64), b: (Point3, f64), tol: f64) -> bool {
    (a.0 - b.0).length() <= tol && (a.1 - b.1).abs() <= tol
}

/// Not upstream: the most boxes [`revolved_within`] reads before it gives up.
pub const REVOLVED_MAX_BOXES: usize = 256;

/// `m[i][j]` of an evaluation matrix.
pub fn at3(m: &[[Vec3; 3]; 3], i: usize, j: usize) -> Vec3 {
    m.get(i)
        .and_then(|r| r.get(j))
        .copied()
        .unwrap_or(Vec3::UNDEF)
}

/// A curve split into knot spans in and out of a plane: the range solutions of the
/// spans in it, and the intervals between them.
pub type SpanSplit<O> = (Vec<Solution<O>>, Vec<Extent1d>);

/// The distance of the B-spline control point `q` from the plane through `origin`
/// with normal `normal` (of any length), certified. Its point `p = q / w` rounds once
/// per coordinate (not at all for a non-rational `q`), `p - o` once more and the dot
/// with `n` in three products and two sums, so the height is within
/// `gamma_6 * sum |n_i| (2 |p_i| + |o_i|)` of exact. Dividing by `|n|` (within
/// `gamma_5`) and the quotient's rounding add `gamma_7` of the value, and the bound's
/// own arithmetic is covered by a factor `1 + gamma_8`.
pub fn control_point_distance(
    q: &CPoint,
    rational: bool,
    origin: Point3,
    normal: Vec3,
) -> certified::Bounded {
    let w = if rational { q.w } else { 1.0 };
    let point = Point3::new(q.x / w, q.y / w, q.z / w);
    let height = normal.dot(point - origin).abs();
    let size = normal.x.abs() * (2.0 * point.x.abs() + origin.x.abs())
        + normal.y.abs() * (2.0 * point.y.abs() + origin.y.abs())
        + normal.z.abs() * (2.0 * point.z.abs() + origin.z.abs());
    let length = normal.length();
    let value = height / length;
    certified::Bounded {
        value,
        bound: (gamma(6) * size / length + gamma(7) * value) * (1.0 + gamma(8)),
    }
}

/// The post-solve removal of repeated solutions of [`Surface::global_line_intersect`]:
/// of two solutions of one type whose line and surface parameters (and a range's ends)
/// agree within `param_tol`, the one with the smaller value is kept, in the first's
/// place. (Not upstream) the solution kept carries the [`Contact::merged`] of both (two
/// crossings undecided), and stays a crossing for two crossings only where one lies in the
/// unique box of the other's certified root and neither carries a shared contact id (a seam
/// pair's point merged is not shown that seam point any more: the one kept never keeps an
/// id, [`crate::geom::solution_array::ContactId`]): otherwise they may be two contacts, and one
/// solution standing for both would turn a full line's parity. Two such solutions are
/// still merged, as upstream merges them, so that no result but the contact changes; not
/// merging two crossings in unique boxes apart is the consumers' change. A solution kept
/// that is not a crossing keeps no unique box (it carries no root any more).
pub fn remove_repeated_solutions<O: SolutionObject>(
    sols: &mut SolutionArray<O>,
    param_tol: &[f64; 3],
) -> Result<()> {
    // for every pair of solutions - find and remove repeated solutions
    let mut ii = 0;
    while ii < sols.len() {
        let mut jj = ii + 1;
        while jj < sols.len() {
            let si = sols.get_at(ii)?;
            let sj = sols.get_at(jj)?;
            let mut same = si.solution_type == sj.solution_type;
            for (kk, tol) in param_tol.iter().enumerate() {
                if !same {
                    break;
                }
                // check type and params to see if they are the same
                if (si.start.param(kk)? - sj.start.param(kk)?).abs() > *tol
                    || (si.solution_type == SolutionType::RangeOfValues
                        && (si.end.param(kk)? - sj.end.param(kk)?).abs() > *tol)
                {
                    same = false;
                }
            }
            // (not upstream) two crossings are one contact only where one lies in the unique
            // box of the other's certified root (that box holds one root)
            let one = |a: &Solution<O>, b: &Solution<O>| -> Result<bool> {
                let Some([[u0, u1], [v0, v1]]) = b.unique else {
                    return Ok(false);
                };
                let (u, v) = (a.start.param(1)?, a.start.param(2)?);
                Ok(u0 <= u && u <= u1 && v0 <= v && v <= v1)
            };
            let one_contact = one(&si, &sj)? || one(&sj, &si)?;

            // remove duplicates
            if same {
                // save the best solution
                let mut kept = if si.start.solution_value > sj.start.solution_value {
                    sj
                } else {
                    si
                };
                // (a seam pair's point merged is not shown that seam point any more: its
                // shared contact is cleared, and it stays a crossing only off every pair)
                let paired = si.shared_contact.is_some() || sj.shared_contact.is_some();
                kept.contact = match (si.contact, sj.contact) {
                    (Contact::Crossing, Contact::Crossing) if one_contact && !paired => {
                        Contact::Crossing
                    }
                    (a, b) => a.merged(b),
                };
                kept.limit_root = si.limit_root || sj.limit_root;
                kept.shared_contact = None;
                // (a unique box is a crossing's, by the root it carries: a solution merged
                // into anything else carries none)
                if kept.contact != Contact::Crossing {
                    kept.unique = None;
                }
                sols.set_at(ii, &kept)?;

                // remove the worst duplicate
                sols.remove_at(jj, 1);
            } else {
                jj += 1;
            }
        }
        ii += 1;
    }
    Ok(())
}

/// The post-solve join of [`Surface::global_line_intersect`]: `last_sol` and the next
/// solution `curr_sol` bracket a stretch of the line found coincident with the
/// surface, so `last_sol` becomes the range over both (a range `curr_sol` extends
/// it), unless `curr_sol` is a point too close to `last_sol`'s start for a range,
/// which `last_sol` then absorbs unchanged. (Not upstream) a range made or extended here,
/// or one that absorbs the point, takes the [`Contact::absorbed`] of both (unclassified
/// when both are, undecided otherwise: a stretch is neither of its ends' contacts), and a
/// point that absorbs another takes the [`Contact::merged`] of both. Either way the solution
/// made keeps no shared contact id (nothing shows it is still that one contact).
pub fn join_across_coincidence<O: SolutionObject>(
    mut last_sol: Solution<O>,
    curr_sol: &Solution<O>,
    line_interval: Option<&Extent1d>,
) -> Result<Solution<O>> {
    let last_original_type = last_sol.solution_type;
    let last_original_contact = last_sol.contact;
    let last_end = if last_original_type == SolutionType::RangeOfValues {
        last_sol.end
    } else {
        last_sol.start
    };
    let curr_start = curr_sol.start;

    // Set last solution to range
    last_sol.solution_type = SolutionType::RangeOfValues;
    last_sol.contact = last_original_contact.absorbed(curr_sol.contact);
    // (a range carries no unique box, nor does a point merged with another: it is no
    // crossing any more)
    last_sol.unique = None;
    // (no point merged or absorbed is shown the seam point it was identified as)
    last_sol.shared_contact = None;
    // (a limit root joined in, by a range or a point, leaves its mark on what holds it)
    last_sol.limit_root |= curr_sol.limit_root;

    // if CurrSol is a range
    if curr_sol.solution_type == SolutionType::RangeOfValues {
        // When LastEnd < rCurrStart - set LastEnd = CurrStart
        //  note: need to check because may have opposite sorting due to
        //  tolerances
        if last_end.param(0)? < curr_start.param(0)? {
            last_sol.end = curr_sol.end;
            let (start, end) = (last_sol.start.param(0)?, last_sol.end.param(0)?);
            if start > end {
                return Err(SolidError::surface(
                    OP_LINE,
                    SurfaceFailure::MergedRangeReversed { start, end },
                ));
            }
        }
    } else {
        // if CurrSol is a point

        // shortIvl tolerance: Note, SM_EFF_ZERO is too small to use here.
        let tol = line_interval.map_or(EFF_ZERO * 100.0, |i| EFF_ZERO * 100.0 * i.length());

        // when interval is too short - don't create really short range
        // solution
        if (last_sol.start.param(0)? - curr_sol.start.param(0)?).abs() < tol {
            // restore last interval
            last_sol.solution_type = last_original_type;
            // (not upstream) a range takes the point in; a point stands for both (neither a
            // crossing, so neither keeps a unique box)
            last_sol.contact = if last_original_type == SolutionType::RangeOfValues {
                last_original_contact.absorbed(curr_sol.contact)
            } else {
                last_original_contact.merged(curr_sol.contact)
            };
        } else {
            // set LastSolution end value
            last_sol.end = curr_sol.start;

            // If have opposite sorting because of tolerancing, swap the
            // ends of rLastSol.
            if last_sol.start.param(0)? > last_sol.end.param(0)? {
                std::mem::swap(&mut last_sol.end, &mut last_sol.start);
            }
        }
    }
    Ok(last_sol)
}

/// The range solution of a curve and a surface from the curve parameter and surface
/// point at its two ends, at the distance `dist_to_surface`.
pub fn range_solution<O: SolutionObject>(
    [curve_handle, surface_handle]: [Option<O>; 2],
    ends: [(f64, Point2); 2],
    dist_to_surface: f64,
) -> Result<Solution<O>> {
    let mut sol = Solution::<O>::new();
    sol.num_variables = 3;
    sol.solution_type = SolutionType::RangeOfValues;
    sol.num_objects = 2;
    sol.objects[0] = curve_handle;
    sol.objects[1] = surface_handle;
    let [(t0, uv0), (t1, uv1)] = ends;

    sol.start.solution_value = dist_to_surface;
    *sol.start.param_mut(0)? = t0;
    *sol.start.param_mut(1)? = uv0.x;
    *sol.start.param_mut(2)? = uv0.y;

    sol.end.solution_value = dist_to_surface;
    *sol.end.param_mut(0)? = t1;
    *sol.end.param_mut(1)? = uv1.x;
    *sol.end.param_mut(2)? = uv1.y;
    Ok(sol)
}

// ---- InvertPointNearSingularity ----------------------------------------------------------------------

/// The result of [`Surface::invert_point_near_singularity`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SingularityInversion {
    /// `rUVGuess`: the parameters of the closest point.
    pub uv: Point2,
    /// `reReason`: `FoundAnswerConverged` on success (upstream's only value), or, not
    /// upstream, `UnableToConverge` for a maximize that keeps its guess: nothing shows
    /// the guess is a maximum.
    pub reason: TerminationReason,
}

/// [`point_rounding`] of a B-spline surface's own evaluation.
pub fn net_point_rounding(s: &BSplineSurface, uv: Point2) -> Option<f64> {
    if s.form() == BSplineSurfaceForm::Polynomial {
        return None;
    }
    let nurb = s.gw_nurb()?;
    let (p, q) = (nurb.p(), nurb.q());
    let grow = extrapolation(nurb.u_knots(), p, uv.x)? * extrapolation(nurb.v_knots(), q, uv.y)?;
    let (mut m, mut w_min, mut w_max, mut rational) = (0.0_f64, f64::INFINITY, 0.0_f64, false);
    for row in nurb.rows() {
        for c in row {
            let w = if c.w == NOW {
                1.0
            } else {
                rational = true;
                c.w
            };
            if !(w > 0.0 && w.is_finite()) {
                return None;
            }
            w_min = w_min.min(w);
            w_max = w_max.max(w);
            let z = if c.z == NOZ { 0.0 } else { c.z };
            for x in [c.x, c.y, z] {
                if !x.is_finite() {
                    return None;
                }
                m = m.max(x.abs() / w);
            }
        }
    }
    let g = gamma(8 * (p + q + 2)) * grow;
    let coordinate = if rational {
        // (the weight sum is at least `w_min - g W` only inside the knots, and only
        // where that is positive, here at least half the smallest weight)
        if grow > 1.0 || g * w_max >= 0.5 * w_min || g.is_nan() {
            return None;
        }
        2.0 * g * m * w_max / (w_min - g * w_max) + gamma(2) * m
    } else {
        g * m
    };
    let bound = 2.0 * coordinate * (1.0 + gamma(8));
    bound.is_finite().then_some(bound)
}

/// The growth of `sum |N_i|` of the degree-`p` basis over `knots` at `t`
/// ([`net_point_rounding`]): 1 inside the knots' domain; past it, `(1 + 2 d / (b - a))^p`
/// at the distance `d` past the end span `[a, b]` (each recurrence level's two ratios
/// `(t - u_i) / (u_(i+k) - u_i)` and `(u_(i+k) - t) / (u_(i+k) - u_i)`, over an
/// interval holding the span, sum in absolute value to at most that). `None` for knots
/// too few for the degree, a span of no length or a `t` that is not finite.
fn extrapolation(knots: &[f64], p: usize, t: f64) -> Option<f64> {
    let lo = *knots.get(p)?;
    let hi = *knots.get(knots.len().checked_sub(p + 1)?)?;
    if !t.is_finite() {
        return None;
    }
    if t >= lo && t <= hi {
        return Some(1.0);
    }
    let (d, span) = if t < lo {
        (lo - t, knots.iter().copied().find(|&x| x > lo)? - lo)
    } else {
        (t - hi, hi - knots.iter().rev().copied().find(|&x| x < hi)?)
    };
    if span <= 0.0 || span.is_nan() {
        return None;
    }
    let ratio = (1.0 + 2.0 * d / span) * (1.0 + gamma(4));
    let exponent = i32::try_from(p).ok()?;
    let grow = det::powi(ratio, exponent) * (1.0 + gamma(p.saturating_add(1)));
    grow.is_finite().then_some(grow)
}

// ---- LocalLineIntersect ------------------------------------------------------------------------------

/// The outputs of [`Surface::local_line_intersect`] (`SmSurface::LocalLineIntersect`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LineIntersection {
    /// `rbFound`.
    pub found: bool,
    /// `rUVFound`: the surface parameters of the intersection.
    pub uv: Point2,
    /// `rdTFound`: the line parameter.
    pub t: f64,
    /// `rdDeviation`: the distance between the final line and surface points.
    pub deviation: f64,
    /// `rPoint`: the intersection point.
    pub point: Point3,
    /// `rNormal`: the surface normal there (not unitized).
    pub normal: Vec3,
}

/// The outputs of [`intersect_srf_bndry_crv`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundaryIntersection {
    /// `rbFoundSolution`.
    pub found: bool,
    /// `rUVFound`.
    pub uv: Point2,
    /// `rdTFound`.
    pub t: f64,
    /// `rdDeviation`.
    pub deviation: f64,
    /// `rbTangency`: the iso curve tangent is perpendicular to the surface normal at
    /// the solution (the surfaces may be tangent, or the curve coincident or tangent
    /// to the surface).
    pub tangency: bool,
}

/// The boundary curve's evaluation returned no first derivative, though it returns the
/// derivatives `0..=1` asked of it (`SM_ERR`).
pub fn boundary_tangent_missing() -> SolidError {
    SolidError::surface(
        OP_BNDRY,
        SurfaceFailure::Defect {
            why: "the boundary curve's evaluation returned no first derivative, though it \
                  returns the derivatives 0..=1 asked of it",
        },
    )
}
