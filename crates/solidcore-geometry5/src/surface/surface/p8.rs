// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p8::*;

use super::p1::OperandDomain;
use super::p1::SolveOperands;
use super::p2::original_surface;
use super::p2::CrossSectionValues;
use super::p2::TangencyType;
use super::p4::NoObject;
use super::p5::DropPointOptions;
use super::p6::SampleOptions;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p5::CurveMemoKey;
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

/// Not upstream: a cone (a cylinder is a cone of semi-angle 0) or a sphere as the points
/// at distance `|radius(p)|` from its axis (from its centre for a sphere), the radius
/// affine in the height along the axis.
#[derive(Clone, Copy)]
pub struct Revolved {
    /// A point of the axis, the sphere's centre.
    pub origin: Point3,
    /// The unit axis; `None` for a sphere.
    pub axis: Option<Vec3>,
    /// The radius at `origin`.
    pub radius: f64,
    /// The radius's change per unit of height along `axis` (0 for a sphere).
    pub slope: f64,
}

impl Revolved {

    /// The sphere of centre and radius `ball`.
    pub const fn ball(ball: (Point3, f64)) -> Self {
        Self {
            origin: ball.0,
            axis: None,
            radius: ball.1,
            slope: 0.0,
        }
    }

    /// The part of `v` across the axis (all of it for a sphere).
    fn across(&self, v: Vec3) -> Vec3 {
        self.axis.map_or(v, |a| v - a * v.dot(a))
    }

    /// The radius at the height of `p`.
    fn radius_at(&self, p: Point3) -> f64 {
        self.radius
            + self
                .axis
                .map_or(0.0, |a| self.slope * (p - self.origin).dot(a))
    }
}

/// Not upstream: an upper bound on the distance from any point of either surface inside
/// `region` to the other surface, from the definitions alone (no sampling). NaN or
/// infinite where it cannot bound: an undefined region, a region reaching an axis (or a
/// centre), or a radius changing sign in it (a cone's apex).
///
/// With `d_x(p)` the distance from `p` to the axis of `x` (to its centre) and `r_x(p)` its
/// radius at `p`'s height, a point of `a` has `d_a = |r_a|`, and its distance to `b` is at
/// most `|d_b - |r_b||` (the generator of `b` in the half plane through `p` is part of `b`,
/// and the gap along the radius is at least the gap to that line). On `a` that is
/// `|G + |r_a| - |r_b||` with `G = d_b - d_a`. Over the box with centre `c`:
/// - `|r_a| - |r_b|` is affine where both radii keep their signs, so `|G(c) + |r_a| - |r_b||`
///   is convex and largest at a corner.
/// - `G(p) - G(c)` is at most `L · e_a + sin θ · e` (mean value theorem), with `e` the largest
///   corner distance from `c`, `e_a` the largest across `a`'s axis, `θ` the angle between
///   the axes and `L` a bound on `|u_b - u_a|`, the difference of the unit radial directions
///   (`∇d_x = u_x`): `|u_b - u_a| ≤ 2 |w| / ρ` for the radial vectors' difference `w` (affine
///   in `p`, at most `|w(c)| + sin θ · e`) and `ρ`, the larger lower bound on the two radial
///   distances in the box; both must be positive (`e_b` may stand for `e_a`).
///
/// The bound is symmetric in `a` and `b`. Two cylinders through the same points whose axes
/// part by `δ` stay within `≈ δ · s / R` of each other over a patch of width `s` at radius
/// `R`.
fn revolved_separation_bound(a: Revolved, b: Revolved, region: &Extent3d) -> f64 {
    if !region.is_defined() {
        return f64::NAN;
    }
    let c = region.mid();
    let corners = region.corners();
    let (qa, qb) = (a.across(c - a.origin), b.across(c - b.origin));
    let (mut e, mut e_a, mut e_b) = (0.0_f64, 0.0_f64, 0.0_f64);
    for &p in &corners {
        let v = p - c;
        e = e.max(v.length());
        e_a = e_a.max(a.across(v).length());
        e_b = e_b.max(b.across(v).length());
    }
    let sin_theta = match (a.axis, b.axis) {
        (Some(x), Some(y)) => x.cross(y).length(),
        _ => 0.0,
    };
    // both radial directions are defined over the whole box
    let (rho_a, rho_b) = (qa.length() - e_a, qb.length() - e_b);
    if rho_a.is_nan() || rho_b.is_nan() || rho_a <= 0.0 || rho_b <= 0.0 {
        return f64::NAN;
    }
    let rho = rho_a.max(rho_b);
    let lip = 2.0 * ((qb - qa).length() + sin_theta * e) / rho;
    let g = qb.length() - qa.length();
    // the radii's signs at the centre hold at every corner, or there is no bound
    let (sa, sb) = (a.radius_at(c).signum(), b.radius_at(c).signum());
    let mut at_corners = 0.0_f64;
    for &p in &corners {
        let (ra, rb) = (a.radius_at(p) * sa, b.radius_at(p) * sb);
        if ra.is_nan() || rb.is_nan() || ra <= 0.0 || rb <= 0.0 {
            return f64::NAN;
        }
        at_corners = at_corners.max((g + ra - rb).abs());
    }
    at_corners + lip * e_a.min(e_b) + sin_theta * e
}

/// Not upstream: whether the box surely holds no point within `tol` of the surface: the
/// distances from its points to the axis (the centre) and the radii at their heights do not
/// overlap. A NaN anywhere answers no (the box is kept).
fn revolved_misses(s: Revolved, region: &Extent3d, tol: f64) -> bool {
    let c = region.mid();
    let q = s.across(c - s.origin).length();
    let mut reach = 0.0_f64;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in region.corners() {
        let (across, r) = (s.across(p - c).length(), s.radius_at(p));
        if across.is_nan() || r.is_nan() {
            return false;
        }
        reach = reach.max(across);
        lo = lo.min(r);
        hi = hi.max(r);
    }
    // |r| over the box: the radius is affine, so it runs between its corner values
    let (r_lo, r_hi) = if lo > 0.0 {
        (lo, hi)
    } else if hi < 0.0 {
        (-hi, -lo)
    } else {
        (0.0, hi.max(-lo))
    };
    (q - reach).max(0.0) > r_hi + tol || q + reach < r_lo - tol
}

/// Not upstream: whether the surfaces `a` and `b` stay within `tol` of each other at every
/// point of either inside `region`. The box is halved across the axes (along the side the
/// surfaces vary most over) until [`revolved_separation_bound`] is within `tol` on each part
/// that may hold a point of either surface (not [`revolved_misses`]); at most
/// [`REVOLVED_MAX_BOXES`] boxes are read, and a part still undecided then answers no. A part
/// holding a point of one surface farther than `tol` from the other never passes, as the
/// bound is never below the separation it bounds.
pub fn revolved_within(a: Revolved, b: Revolved, tol: f64, region: &Extent3d) -> bool {
    if !region.is_defined() || region.has_negative_volume() {
        return false;
    }
    let mut todo = vec![*region];
    let mut read = 0_usize;
    while let Some(part) = todo.pop() {
        read += 1;
        if read > REVOLVED_MAX_BOXES {
            return false;
        }
        if revolved_misses(a, &part, tol) && revolved_misses(b, &part, tol) {
            continue;
        }
        // a NaN bound is no bound: the part is halved
        let bound = revolved_separation_bound(a, b, &part);
        let undecided = bound.is_nan() || bound > tol;
        if !undecided {
            continue;
        }
        // halve the side whose length counts most across the axes
        let (min, max) = (part.min(), part.max());
        let mut best = (0_usize, 0.0_f64);
        for i in 0..3 {
            let mut unit = Vec3::new(0.0, 0.0, 0.0);
            if let Ok(x) = unit.component_mut(i) {
                *x = 1.0;
            }
            let weight = (part.max_at(i) - part.min_at(i))
                * a.across(unit).length().max(b.across(unit).length());
            if weight > best.1 {
                best = (i, weight);
            }
        }
        if best.1.is_nan() || best.1 <= tol {
            return false;
        }
        let half = 0.5 * (part.min_at(best.0) + part.max_at(best.0));
        let (mut upper_min, mut lower_max) = (min, max);
        for (point, value) in [(&mut upper_min, half), (&mut lower_max, half)] {
            if let Ok(x) = point.component_mut(best.0) {
                *x = value;
            }
        }
        todo.push(Extent3d::from_points(min, lower_max));
        todo.push(Extent3d::from_points(upper_min, max));
    }
    true
}
