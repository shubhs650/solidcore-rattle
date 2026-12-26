// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_point_solve::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;

use super::cell_index::{self, CellHit, CellIndex, Net};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::{triangle_point_distance, ContinuityType};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::CPoint;
use crate::surface::surface::p7::chained;
pub const OP_TRI: &str =
    "surface::surface_point_solve::p1::SurfPtGlobalSolver::find_polygon_triangle_guess";
pub const OP_LEG: &str =
    "surface::surface_point_solve::p1::SurfPtGlobalSolver::refine_guess_polygon_leg";

/// `SM_CONTINUITY_ANGLE`, the default angle tolerance of `CalculateContinuities`.
pub const CONTINUITY_ANGLE: f64 = ANG_TOL_DEG;

pub fn scan_control_cells(
    net: Net<'_>,
    query: Point3,
    op: SolverOperation,
    direction: Vec3,
    initial: (usize, usize),
) -> Result<CellHit> {
    let maximize = op == SolverOperation::Maximize;
    let mut best = CellHit {
        cell: initial,
        distance: if maximize { -BIG_DOUBLE } else { BIG_DOUBLE },
        local: (-1.0, -1.0),
    };
    for i in 0..net.u {
        for j in 0..net.v {
            let (distance, lu, lv) = if op == SolverOperation::Signed3dDirectedMaximize {
                (
                    control_point(net.points, i, j, net.rational)?.dot(direction),
                    -1.0,
                    -1.0,
                )
            } else if i + 1 < net.u && j + 1 < net.v {
                let (d, lu, lv) = triangles_dist(query, net.points, net.rational, i, j)?;
                (if maximize { -d } else { d }, lu, lv)
            } else {
                continue;
            };
            if distance < best.distance {
                best = CellHit {
                    cell: (i, j),
                    distance,
                    local: (lu, lv),
                };
            }
        }
    }
    Ok(best)
}

/// The most extra starts a minimize takes from the control net (#22991).
pub const MAX_NET_STARTS: usize = 8;

/// The control points a net has from which its starts are pruned by span ([`cells_within`]).
const PRUNED_NET: usize = 256;

/// The knot spans, in each direction, whose control points [`cells_within`] boxes together.
const SPAN_BLOCK: usize = 16;

/// The cells of the control net no farther from `query` than any of their eight neighbours
/// (#22991), in scan order; of neighbouring cells at the same distance, the first only. With
/// `alive`, only those cells are measured ([`cells_within`]).
pub fn local_minimum_cells(
    net: Net<'_>,
    query: Point3,
    alive: Option<&[bool]>,
) -> Result<Vec<CellHit>> {
    let (cells_u, cells_v) = (net.u.saturating_sub(1), net.v.saturating_sub(1));
    let index = |i: usize, j: usize| {
        if i >= cells_u || j >= cells_v {
            return None;
        }
        i.checked_mul(cells_v).and_then(|r| r.checked_add(j))
    };
    let mut dist = Vec::new();
    for i in 0..cells_u {
        for j in 0..cells_v {
            let measured =
                alive.is_none_or(|a| index(i, j).and_then(|x| a.get(x)).copied().unwrap_or(false));
            dist.push(if measured {
                triangles_dist(query, net.points, net.rational, i, j)?
            } else {
                (f64::INFINITY, 0.0, 0.0)
            });
        }
    }
    let at = |i: usize, j: usize| index(i, j).and_then(|x| dist.get(x));
    let mut minima = Vec::new();
    for i in 0..cells_u {
        for j in 0..cells_v {
            let Some(&(distance, lu, lv)) = at(i, j) else {
                continue;
            };
            if !distance.is_finite() {
                continue;
            }
            let nearer = (i.saturating_sub(1)..=i.saturating_add(1)).any(|ni| {
                (j.saturating_sub(1)..=j.saturating_add(1)).any(|nj| {
                    (ni, nj) != (i, j)
                        && at(ni, nj).is_some_and(|n| {
                            n.0 < distance || (n.0 == distance && (ni, nj) < (i, j))
                        })
                })
            });
            if !nearer {
                minima.push(CellHit {
                    cell: (i, j),
                    distance,
                    local: (lu, lv),
                });
            }
        }
    }
    Ok(minima)
}

/// For a net of [`PRUNED_NET`] control points or more, which cells may hold a point of the
/// surface nearer `query` than `within`: the cells of each block of [`SPAN_BLOCK`] by
/// [`SPAN_BLOCK`] knot spans whose control points' box is nearer than that (the spans'
/// patches lie in their hull). `None` for a smaller net
/// or one without knots.
pub fn cells_within(
    bspl: &BSplineSurface,
    net: Net<'_>,
    query: Point3,
    within: f64,
) -> Result<Option<Vec<bool>>> {
    if net.u.saturating_mul(net.v) < PRUNED_NET {
        return Ok(None);
    }
    let Some(nurb) = bspl.gw_nurb() else {
        return Ok(None);
    };
    let (p, q) = nurb.degrees();
    let spans = |knots: &[f64], deg: usize, n: usize| -> Vec<usize> {
        (deg..n)
            .filter(|&s| matches!((knots.get(s), knots.get(s + 1)), (Some(a), Some(b)) if a < b))
            .collect()
    };
    let (cells_u, cells_v) = (net.u.saturating_sub(1), net.v.saturating_sub(1));
    let mut alive = vec![false; cells_u.saturating_mul(cells_v)];
    let blocks = |spans: Vec<usize>| -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        let mut at = 0usize;
        while let Some(&first) = spans.get(at) {
            let last = spans
                .get(at.saturating_add(SPAN_BLOCK - 1))
                .or_else(|| spans.last())
                .copied()
                .unwrap_or(first);
            out.push((first, last));
            at = at.saturating_add(SPAN_BLOCK);
        }
        out
    };
    let v_blocks = blocks(spans(nurb.v_knots(), q, net.v));
    for (u0, u1) in blocks(spans(nurb.u_knots(), p, net.u)) {
        for &(v0, v1) in &v_blocks {
            let mut lo = Point3::new(f64::MAX, f64::MAX, f64::MAX);
            let mut hi = Point3::new(f64::MIN, f64::MIN, f64::MIN);
            for i in u0.saturating_sub(p)..=u1 {
                for j in v0.saturating_sub(q)..=v1 {
                    let c = control_point(net.points, i, j, net.rational)?;
                    lo = Point3::new(lo.x.min(c.x), lo.y.min(c.y), lo.z.min(c.z));
                    hi = Point3::new(hi.x.max(c.x), hi.y.max(c.y), hi.z.max(c.z));
                }
            }
            let gap = Point3::new(
                (lo.x - query.x).max(query.x - hi.x).max(0.0),
                (lo.y - query.y).max(query.y - hi.y).max(0.0),
                (lo.z - query.z).max(query.z - hi.z).max(0.0),
            );
            if gap.length() >= within {
                continue;
            }
            for i in u0.saturating_sub(p)..u1.min(cells_u) {
                for j in v0.saturating_sub(q)..v1.min(cells_v) {
                    if let Some(a) = i
                        .checked_mul(cells_v)
                        .and_then(|r| r.checked_add(j))
                        .and_then(|x| alive.get_mut(x))
                    {
                        *a = true;
                    }
                }
            }
        }
    }
    Ok(Some(alive))
}

/// The UV of the point `local` across control-net square `cell`: the Greville abscissae of
/// its lower corner, moved towards the next ones by `local` (`FindPolygonTriangleGuess`).
pub fn cell_guess(
    bspl: &BSplineSurface,
    cell: (usize, usize),
    local: (f64, f64),
    (num_u, num_v): (usize, usize),
) -> Result<Point2> {
    let (i, j) = cell;
    let mut uv = Point2::new(
        bspl.greville_abscissa(SurfParamType::U, i)?,
        bspl.greville_abscissa(SurfParamType::V, j)?,
    );
    if local.0 > EFF_ZERO_SQRT && i + 1 < num_u {
        let next_greville = bspl.greville_abscissa(SurfParamType::U, i + 1)?;
        uv.x = uv.x + local.0 * (next_greville - uv.x);
    }
    if local.1 > EFF_ZERO_SQRT && j + 1 < num_v {
        let next_greville = bspl.greville_abscissa(SurfParamType::V, j + 1)?;
        uv.y = uv.y + local.1 * (next_greville - uv.y);
    }
    Ok(uv)
}

/// The result of [`SurfPtGlobalSolver::find_polygon_triangle_guess`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PolygonTriangleGuess {
    /// The UV guess (`sUVGuess`).
    pub uv: Point2,
    /// The best control point's u index (`rlBestIdxU`).
    pub best_idx_u: usize,
    /// The best control point's v index (`rlBestIdxV`).
    pub best_idx_v: usize,
    /// The distance to the closest control-net triangle (`rdBestDist`; negated for
    /// maximise, the signed distance along the direction for the directed operation).
    pub best_dist: f64,
    /// The average distance between neighbouring control points (`rdAveCPtDist`).
    pub ave_cpt_dist: f64,
    /// The net may be far from the surface (`rbSuspicious`): rational, or badly
    /// behaved somewhere.
    pub suspicious: bool,
}

/// `sDomainList[jj].SetUInterval` / `SetVInterval`.
pub fn set_interval(d: &mut Extent2d, dir: SurfParamType, ivl: &Extent1d) {
    if dir == SurfParamType::U {
        d.set_u_interval(ivl);
    } else {
        d.set_v_interval(ivl);
    }
}

// ---- SmSurfPtSolveStepper -----------------------------------------------------------------

/// The error norms of a stepper evaluation (`SmSrfPtErrorNormType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ErrorNormType {
    /// `SM_SPN_SUM_ABS`: `|F| + |G|`, the L1 norm (the usual one).
    #[default]
    SumAbs = 0,
    /// `SM_SPN_SUM`: `F + G`.
    Sum = 1,
    /// `SM_SPN_F`.
    F = 2,
    /// `SM_SPN_G`.
    G = 3,
    /// `SM_SPN_F_ABS`.
    FAbs = 4,
    /// `SM_SPN_G_ABS`.
    GAbs = 5,
    /// `SM_SPN_MAX`: `F` when `|F| >= |G|`, else `G`.
    Max = 6,
    /// `SM_SPN_MAX_ABS`: the L-infinity norm.
    MaxAbs = 7,
    /// `SM_SPN_GAP`: the 3D distance.
    Gap = 8,
}

/// The numerical values of a stepper at its UV point, valid once evaluated
/// (`m_sGap` ... `m_dSumCheck`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepperValues {
    /// `m_sGap`: `S(u, v) - TestPt` (along the direction for the directed operation).
    pub gap: Vec3,
    /// `m_sGapU`: `Su` (along the direction for the directed operation).
    pub gap_u: Vec3,
    /// `m_sGapV`: `Sv` (along the direction for the directed operation).
    pub gap_v: Vec3,
    /// `m_dGapLen`.
    pub gap_len: f64,
    /// `m_dFVal`: `Gap . Su`.
    pub f_val: f64,
    /// `m_dGVal`: `Gap . Sv`.
    pub g_val: f64,
    /// `m_dFCheck`: `F / |Su|` (`|Su|` at least `0.0001`).
    pub f_check: f64,
    /// `m_dGCheck`: `G / |Sv|` (`|Sv|` at least `0.0001`).
    pub g_check: f64,
    /// `m_dSumCheck`: `|FCheck| + |GCheck|`.
    pub sum_check: f64,
}

impl StepperValues {
    /// The values of a copy-constructed stepper before evaluation (upstream leaves
    /// them uninitialised).
    pub const UNSET: Self = Self {
        gap: Vec3::UNDEF,
        gap_u: Vec3::UNDEF,
        gap_v: Vec3::UNDEF,
        gap_len: UNDEF_DOUBLE,
        f_val: UNDEF_DOUBLE,
        g_val: UNDEF_DOUBLE,
        f_check: UNDEF_DOUBLE,
        g_check: UNDEF_DOUBLE,
        sum_check: UNDEF_DOUBLE,
    };
}

/// The result of [`SurfPtSolveStepper::check_bounds`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundsCheck {
    /// The next UV is outside the domain (the return value).
    pub out_of_bounds: bool,
    /// `-1` past the low u bound, `+1` past the high one, `0` neither (`riHitsU`).
    pub hits_u: i32,
    /// The same for v (`riHitsV`).
    pub hits_v: i32,
    /// The next UV clamped to the domain boundary (`rClampedUV`; `None` when not
    /// clamped: upstream leaves it unset).
    pub clamped_uv: Option<Point2>,
    /// The point where the step from the current UV leaves the domain
    /// (`rClampedUVScaled`; `None` when not clamped).
    pub clamped_uv_scaled: Option<Point2>,
    /// The ratio of the clamped step to the whole step (`rdStepScale`).
    pub step_scale: f64,
}
