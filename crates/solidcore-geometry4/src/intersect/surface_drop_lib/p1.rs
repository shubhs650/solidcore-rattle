// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p1::*;

use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{
    max2, rad_to_deg, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome, UNSURE,
};

/// `SM_BIG_ULONG` (`SmMath.h`): the unset `m_eDropDerivRtn`.
pub const BIG_ULONG: i32 = 99_999_999;

/// `SM_SUCCESS` (`SmMessages.h`).
pub(crate) use crate::error::SM_SUCCESS;

/// `SM_ERR_OUTSIDE_OF_DOMAIN` (`SmMessages.h`): `CheckSeamJump` cannot snap a seam
/// jump within tolerance.
pub(crate) use crate::error::SM_ERR_OUTSIDE_OF_DOMAIN;

pub const OP_SEAM: &str = "intersect::surface_drop_lib::DropPt::check_seam_jump";
pub const OP_FIX_CURVES: &str = "intersect::surface_drop_lib::fix_boundary_curves";
pub const OP_TRIM: &str = "intersect::surface_drop_lib::drop_and_trim_curve";

/// `SM_DEG2RAD(a)` = `a * (SM_PI / 180.0)`.
pub fn deg_to_rad(a: f64) -> f64 {
    a * (PI / 180.0)
}

/// The upstream `bUFromLeft` / `bVFromLeft` flag as a span side (`TRUE` is
/// [`Side::Left`]).
pub const fn side(from_left: bool) -> Side {
    if from_left {
        Side::Left
    } else {
        Side::Right
    }
}

/// What [`DropPt::test_span_accuracy`] measured (`TestSpanAccuracy`'s outputs).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpanAccuracy {
    /// `rbSpanPassesTest`.
    pub passes: bool,
    /// `rdMaxDropToSurf`: the largest curve to surface distance seen.
    pub max_drop_to_surf: f64,
    /// `rdMaxDropToSurfParam`: the curve parameter of that distance.
    pub max_drop_to_surf_param: f64,
    /// `rdMaxApproxDev`: the largest deviation from a surface normal line seen.
    pub max_approx_dev: f64,
}

/// The `smsurf_IsPointOnNormal` outputs `TestSpanAccuracy` reads.
pub struct PointOnNormal {
    pub is_good: bool,
    pub drop_to_surf: f64,
    pub approx_dev: f64,
}

/// The sector of a counter-clockwise angle from a boundary tangent:
/// `(-PI + lim, -lim)` is `first`, `(lim, PI - lim)` the other side, anything else
/// along the boundary.
pub fn sector(ang: f64, lim: f64, first_inside: bool) -> PointContainment {
    let (first, second) = if first_inside {
        (PointContainment::Inside, PointContainment::Outside)
    } else {
        (PointContainment::Outside, PointContainment::Inside)
    };
    if ang > -PI + lim && ang < 0.0 - lim {
        first
    } else if ang > 0.0 + lim && ang < PI - lim {
        second
    } else {
        PointContainment::OnBoundary
    }
}

/// How many units in the last place of a domain's largest bound (per axis) a span end may lie
/// from a bound and still be on it ([`DropPt::keep_boundary_tangents_inside`]): the rounding of
/// a point solve's last step onto, or clamp to, the bound.
pub const BOUNDARY_ROUNDING_ULPS: f64 = 4.0;

/// One coordinate `c` of a span end, with its tangent's coordinate `dc`, against the bounds
/// `lo..hi` of its axis, where the tangent runs `along` that axis' bounds and the span's inner
/// control point is `c + dc * step / 3`: the end put on a bound it lies outside by rounding;
/// the tangent's coordinate zeroed where the end is on a bound and the control point outside
/// it, and shortened until the control point is on the bound where the end is inside within
/// `tol` of it and the control point outside it by no more than `tol`. Returns the coordinate,
/// the tangent's coordinate and whether either changed.
pub fn settle_on_bound(
    c: f64,
    dc: f64,
    [lo, hi]: [f64; 2],
    step: f64,
    along: bool,
    tol: f64,
) -> (f64, f64, bool) {
    let rounding = BOUNDARY_ROUNDING_ULPS * f64::EPSILON * lo.abs().max(hi.abs());
    let on_lo = (c - lo).abs() <= rounding;
    let on_hi = (c - hi).abs() <= rounding;
    let c2 = if on_lo && c < lo {
        lo
    } else if on_hi && c > hi {
        hi
    } else {
        c
    };
    let inside = |x: f64| lo <= x && x <= hi;
    let out = c2 + dc * step / 3.0;
    let dc2 = if !along || inside(out) {
        dc
    } else if (on_lo && out < lo) || (on_hi && out > hi) {
        0.0
    } else {
        let bound = if out < lo { lo } else { hi };
        if inside(c2) && (c2 - bound).abs() <= tol && (out - bound).abs() <= tol {
            shortened_onto(c2, step, bound, inside).unwrap_or(dc)
        } else {
            dc
        }
    };
    (
        c2,
        dc2,
        c2.to_bits() != c.to_bits() || dc2.to_bits() != dc.to_bits(),
    )
}

/// The tangent coordinate that puts the inner control point `c + d * step / 3` of a span
/// end at `c` on `bound`, as the span's polygon rounds it, stepped towards zero by the units
/// in the last place that rounding needs to keep the point `inside`; `None` if a few steps
/// do not.
fn shortened_onto(c: f64, step: f64, bound: f64, inside: impl Fn(f64) -> bool) -> Option<f64> {
    let mut d = (bound - c) * 3.0 / step;
    for _ in 0..8 {
        if !d.is_finite() {
            return None;
        }
        if inside(c + d * step / 3.0) {
            return Some(d);
        }
        // one unit in the last place towards zero (a smaller magnitude has smaller bits);
        // zero puts the point on `c`, which is inside, so it is never stepped from
        d = f64::from_bits(d.to_bits().checked_sub(1)?);
    }
    None
}

// ---- control polygon --------------------------------------------------------------------

/// How small the across-boundary offset of a tangent or control point must be,
/// against its offset along the boundary, for the curve to count as running along
/// it. At 1 a curve that passes mostly across the boundary is
/// kept. Even a shallow crossing can form a cusp on a short span, so also
/// check the induced radius before moving the handles.
pub const RUNS_ALONG: f64 = 1.0;

/// A steep crossing can have a handle outside while its whole cubic
/// stays inside. Shortening that handle alone is optional. A moved
/// terminal handle or a move at a boundary contact or shallow arrival
/// is required, even when the cusp check rules out a full projection.
#[derive(Clone, Copy, Default)]
pub struct BoundaryEdit {
    pub changed: bool,
    pub required: bool,
}

/// Shared proposal before proof. The bounded caller checks the whole polygon
/// and can retry with a different repair.
/// `None` if a shortened handle lost its direction.
pub fn propose_boundary_curves(
    ctrl_poly: &mut [Point3],
    traced: &[Point3],
    uv_domain: &Extent2d,
    uv_tol_x: f64,
    uv_tol_y: f64,
) -> Result<Option<BoundaryEdit>> {
    use super::boundary_moves::{
        clamp_uv, coord, flattening_would_cusp, handle_into, runs_along, with_coord, Axis,
    };

    let mut edit = BoundaryEdit::default();
    let num_pts = ctrl_poly.len();

    // curve is expected to have at least one piecewise cubic segment
    if num_pts < 4 {
        return Ok(Some(edit));
    }

    // span count
    let num_spans = num_pts / 3;
    if 3 * num_spans >= num_pts {
        return Err(SolidError::invalid_input(
            OP_FIX_CURVES,
            "control polygon of 3k points reads past its end",
        ));
    }

    let u0 = uv_domain.min().x;
    let v0 = uv_domain.min().y;
    let u1 = uv_domain.max().x;
    let v1 = uv_domain.max().y;
    let u_ivl = uv_domain.u_interval();
    let v_ivl = uv_domain.v_interval();

    let bad = || SolidError::invalid_input(OP_FIX_CURVES, "control point index");
    // for every curve knot
    for ii in 0..=num_spans {
        let this_pt = 3 * ii;
        let point = ctrl_poly.get_mut(this_pt).ok_or_else(bad)?;
        if clamp_uv(point, uv_domain) {
            edit.changed = true;
            edit.required = true;
        }
        let knot = *point;

        // when interior KnotPoint is on (or within tolerance of) a boundary and the
        // curve runs along it - move adjacent points to the bdry. A curve that
        // passes mostly across the boundary keeps its tangent there: flattening
        // it would turn the curve back on itself in a cusp.
        if ii > 0 && ii < num_spans {
            let (prev, next) = (this_pt - 1, this_pt + 1);
            let mut preserves = true;
            for (axis, interval, tol) in [(Axis::U, u_ivl, uv_tol_x), (Axis::V, v_ivl, uv_tol_y)] {
                let c = coord(knot, axis);
                if !(c < interval.min() + tol || c > interval.max() - tol) {
                    continue;
                }
                // The first snap can change the slope on the other axis.
                let handles = [
                    *ctrl_poly.get(prev).ok_or_else(bad)?,
                    knot,
                    *ctrl_poly.get(next).ok_or_else(bad)?,
                ];
                let projects =
                    c == interval.min() || c == interval.max() || runs_along(handles, axis);
                let flatten = projects
                    && !flattening_would_cusp(
                        [
                            *ctrl_poly.get(prev - 1).ok_or_else(bad)?,
                            handles[0],
                            knot,
                            handles[2],
                            *ctrl_poly.get(next + 1).ok_or_else(bad)?,
                        ],
                        axis,
                        uv_domain,
                        (uv_tol_x, uv_tol_y),
                    );
                // A V projection replaces the component rounded by a U clip.
                // Only a retained shortening has to preserve that direction.
                if flatten {
                    preserves = true;
                }
                for i in [prev, next] {
                    let p = ctrl_poly.get_mut(i).ok_or_else(bad)?;
                    // A crossing keeps its tangent's direction: a handle outside is
                    // shortened towards the knot onto the boundary.
                    let new = if flatten {
                        with_coord(*p, axis, c)
                    } else {
                        let (clipped, kept) =
                            handle_into(*p, knot, axis, (interval.min(), interval.max()));
                        preserves &= kept;
                        clipped
                    };
                    edit.changed |= flatten || new != *p;
                    edit.required |= projects && new != *p;
                    *p = new;
                }
            }
            if !preserves {
                return Ok(None);
            }
        }

        if ii == 0 {
            // make sure its neighbour is in/on the boundary so the start 1stDeriv
            // does not go out of the domain
            let next = ctrl_poly.get_mut(this_pt + 1).ok_or_else(bad)?;
            let original = *next;
            if knot.x < u0 + uv_tol_x || knot.x > u1 - uv_tol_x {
                next.x = u_ivl.clamp_value(next.x);
                edit.changed = true;
            }
            if knot.y < v0 + uv_tol_y || knot.y > v1 - uv_tol_y {
                next.y = v_ivl.clamp_value(next.y);
                edit.changed = true;
            }
            edit.required |= *next != original;
        } else if ii == num_spans {
            // make sure its neighbour is in/on the boundary so the end -1stDeriv
            // does not go out of the domain
            let prev = ctrl_poly.get_mut(this_pt - 1).ok_or_else(bad)?;
            let original = *prev;
            if knot.x < u0 + uv_tol_x || knot.x > u1 - uv_tol_x {
                prev.x = u_ivl.clamp_value(prev.x);
                edit.changed = true;
            }
            if knot.y < v0 + uv_tol_y || knot.y > v1 - uv_tol_y {
                prev.y = v_ivl.clamp_value(prev.y);
                edit.changed = true;
            }
            edit.required |= *prev != original;
        }
    }

    Ok(
        super::boundary_moves::check_flattenings(
            ctrl_poly,
            traced,
            uv_domain,
            (uv_tol_x, uv_tol_y),
        )
        .then_some(edit),
    )
}

/// Removes the solutions whose start UV (`start.parameters[0..2]`) is within
/// (`<`) `uv_tol_x` / `uv_tol_y` of an earlier one, keeping the earlier
/// (`sm_RemoveDuplicateDropPointSolutions`).
pub fn remove_duplicate_drop_point_solutions<O: SolutionObject>(
    solutions: &mut SolutionArray<O>,
    uv_tol_x: f64,
    uv_tol_y: f64,
) {
    let uv_of = |s: &SolutionArray<O>, i: usize| {
        s.get(i)
            .map(|x| Point2::new(x.start.parameters[0], x.start.parameters[1]))
    };
    if solutions.len() > 1 {
        let mut ii = 1;
        while ii < solutions.len() {
            let Some(uv) = uv_of(solutions, ii) else {
                break;
            };
            let mut removed = false;
            for jj in (0..ii).rev() {
                let Some(uv2) = uv_of(solutions, jj) else {
                    continue;
                };
                if (uv.x - uv2.x).abs() < uv_tol_x && (uv.y - uv2.y).abs() < uv_tol_y {
                    // remove sol last from ordered solution array
                    solutions.remove_at(ii, 1);
                    removed = true;
                    break;
                }
            }
            if !removed {
                ii += 1;
            }
        }
    }
}

// ---- DropAndTrimCurve / DropIsoCurve ------------------------------------------------------

/// The failure record `DropAndTrimCurve` fills (`pOptDropCurveFail`) and the handles
/// it records for the surface and the curve (`this`, `&cr3dCurve`).
#[derive(Debug)]
pub struct DropFailRecord<'a, O> {
    /// The record.
    pub fail: &'a mut DropCurveFail<O>,
    /// The surface's handle.
    pub surface: Option<O>,
    /// The curve's handle.
    pub curve: Option<O>,
}

/// The object handle of the surface cache `DoTrace` runs on (its solves keep no
/// objects).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TraceCacheObj;

impl SolutionObject for TraceCacheObj {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Surface
    }
}

/// The outputs of [`Surface::drop_iso_curve`].
#[derive(Debug)]
pub struct IsoDrop {
    /// `rbSuccessfulIsoDrop`: the curve drops to an iso-parameter line.
    pub successful: bool,
    /// `rdMaxDropToSurf`: the largest sampled drop distance.
    pub max_drop_to_surf: f64,
    /// `rpIsoUVCurve`: the UV line, reparameterised to the curve interval.
    pub iso_uv_curve: Option<BSplineCurve>,
    /// `*pdMaxApproxDev`: the largest sampled deviation from a surface normal line.
    pub max_approx_dev: f64,
}

impl IsoDrop {
    /// A boundary intersection spends one spatial tolerance on both components.
    pub fn fits(&self, combined: bool, tol: f64) -> bool {
        self.successful
            && (!combined
                || super::p3::projection_gap(self.max_drop_to_surf, self.max_approx_dev)
                    .is_some_and(|gap| gap <= tol))
    }

    pub const fn none() -> Self {
        Self {
            successful: false,
            max_drop_to_surf: 0.0,
            iso_uv_curve: None,
            max_approx_dev: 0.0,
        }
    }
}

/// Not upstream (#18325): the exact UV line of an iso-curve drop,
/// `t -> (side, t)` (`iso_u`) or `t -> (t, side)`, over `[t0, t1]`.
#[derive(Debug, Clone, Copy)]
pub struct ExactIsoLine {
    pub iso_u: bool,
    pub side: f64,
    pub t0: f64,
    pub t1: f64,
}

impl ExactIsoLine {
    /// The line's UV point at curve parameter `t`: the surface point there is the curve
    /// point at `t` by construction.
    pub fn at(&self, t: f64) -> Point2 {
        if self.iso_u {
            Point2::new(self.side, t)
        } else {
            Point2::new(t, self.side)
        }
    }
}
