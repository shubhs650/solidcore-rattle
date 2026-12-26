// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::proximity` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::proximity::*;
pub(crate) use ::solidcore_geometry5::curve::proximity::*;
pub(crate) use ::solidcore_geometry6::curve::proximity::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::length_bound::Span;
use crate::error::Result;
use crate::geom::certified::{next_down, next_up};
use crate::geom::context::ProofWork;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::gamma;

/// Proves that every point on `curve` over `[a, b]` (`a < b`) lies strictly farther than
/// `tol` from every point within `q_err` of `q`, using certified tube enclosures
/// ([`Curve::piece_tube`]) and [`point_segment_lower_bound`].
pub fn point_past_curve(
    k: &Kernel,
    q: Vec3,
    q_err: f64,
    curve: &Curve,
    a: f64,
    b: f64,
    tol: f64,
) -> Result<bool> {
    if !(a.is_finite() && b.is_finite() && a < b && q_err.is_finite() && q_err >= 0.0) {
        return Ok(false);
    }
    let Some(breaks) = curve.hull_breaks(a, b)? else {
        return Ok(false);
    };
    let mut work: Vec<(f64, f64, usize)> = Vec::new();
    for i in 0..breaks.len().saturating_sub(1) {
        let (Some(&x), Some(&y)) = (breaks.get(i), breaks.get(i + 1)) else {
            return Ok(false);
        };
        if y > x {
            work.push((x, y, 0));
        }
    }
    if work.is_empty() {
        return Ok(false);
    }
    let mut visits = 0usize;
    while let Some((lo, hi, depth)) = work.pop() {
        k.check_cancelled(OP)?;
        visits += 1;
        if visits > EXIT_MAX_PIECES {
            return Ok(false);
        }
        let Some(([u0, u1], rho)) = curve.piece_tube(lo, hi)? else {
            return Ok(false);
        };
        let lower = point_segment_lower_bound(q, u0, u1);
        let clear = (lower - rho - q_err) * (1.0 - gamma(2));
        if clear > tol {
            continue;
        }
        let near0 = (q - u0).length() + q_err + rho;
        let near1 = (q - u1).length() + q_err + rho;
        if near0 <= tol || near1 <= tol || depth >= EXIT_SUBDIV_DEPTH {
            return Ok(false);
        }
        let mid = 0.5 * (lo + hi);
        if !(lo < mid && mid < hi) {
            return Ok(false);
        }
        work.push((lo, mid, depth + 1));
        work.push((mid, hi, depth + 1));
    }
    Ok(true)
}
