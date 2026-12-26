// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::srf_rebuild` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::nurbs::srf_rebuild::*;

use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Vec3, EFF_ZERO_PARAM};
use crate::nurbs::crv_basic::Boundary;
use crate::nurbs::crv_fit::p1::approx_knots;
use crate::nurbs::knots::{clamped_uniform, KnotVector, Side, MAX_DEGREE};
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_crv::is_clamped as clamped;
use crate::nurbs::srf_basic::{clamped_collapsed_side_cpoint, CollapseBound, Direction, Surface};
use crate::nurbs::srf_deviation::patch_points;
use crate::nurbs::srf_tool::p1::insert_knots;
use crate::nurbs::srf_tool::p2::elevate_degree;

/// `s` refitted to `degree` (u, v) with `spans` (u, v) spans of one length each way over its own
/// domain ([`uniform_on`]): the least-squares fit through its boundary rows of its samples at
/// even steps of each parameter, four per control point each way and one more (module docs).
/// The result is on the very same domain as `s`, its knots' ends the same numbers. The work
/// polls `k`'s cancel token at each column and row it fits.
///
/// # Errors
/// `InvalidInput` for knots not clamped, a degree or span count [`refit_count`] refuses, more
/// samples than `max_samples` (rows times columns); `Cancelled` when `k` is cancelled; those of
/// the evaluation and the fits.
pub fn refit(
    k: &Kernel,
    s: &Surface,
    degree: [usize; 2],
    spans: [usize; 2],
    max_samples: usize,
) -> Result<Surface> {
    if !(clamped(s.u_knots(), s.p()) && clamped(s.v_knots(), s.q())) {
        return Err(SolidError::invalid_input(OP, "knots not clamped"));
    }
    let [du, dv] = degree;
    let [su, sv] = spans;
    let (Some(nu), Some(nv)) = (refit_count(du, su), refit_count(dv, sv)) else {
        return Err(SolidError::invalid_input(
            OP,
            "a degree or span count out of range",
        ));
    };
    let (Some(mu), Some(mv)) = (refit_samples(nu), refit_samples(nv)) else {
        return Err(SolidError::invalid_input(OP, "too many samples"));
    };
    if mu.checked_mul(mv).is_none_or(|n| n > max_samples) {
        return Err(SolidError::invalid_input(OP, "too many samples"));
    }
    let (u_domain, v_domain) = (ends(s.u_knots())?, ends(s.v_knots())?);
    // even steps: the distinct knots of a polyline of that many points
    let steps = |count: usize, domain: [f64; 2]| -> Result<Vec<f64>> {
        let knots = uniform_on(count, 1, domain)?;
        knots
            .get(1..=count)
            .map(<[f64]>::to_vec)
            .ok_or_else(|| SolidError::invalid_input(OP, "a sample count past its knots"))
    };
    let (pu, pv) = (steps(mu, u_domain)?, steps(mv, v_domain)?);
    let [uk, vk] = refit_knots(s, degree, spans)?
        .ok_or_else(|| SolidError::invalid_input(OP, "a degree or span count out of range"))?;
    // the samples, row a at u = pu[a], column b at v = pv[b]
    let mut grid: Vec<Vec<Vec3>> = Vec::new();
    for &a in &pu {
        k.check_cancelled(OP)?;
        grid.push(
            pv.iter()
                .map(|&b| s.eval(a, b, Side::Left, Side::Left))
                .collect::<Result<_>>()?,
        );
    }
    // along u, column by column: along_u[i][b] is the i-th u point of column b
    let knots_u = KnotVector::from_slice(&uk)?;
    let mut along_u: Vec<Vec<Vec3>> = (0..nu).map(|_| Vec::new()).collect();
    for b in 0..mv {
        k.check_cancelled(OP)?;
        let column: Vec<Vec3> = grid.iter().filter_map(|row| row.get(b).copied()).collect();
        let fit = approx_knots(&column, &pu, &knots_u, nu.saturating_sub(1), du)?;
        for (row, p) in along_u.iter_mut().zip(fit.cpts()) {
            row.push(Vec3::new(p.x, p.y, p.z));
        }
    }
    // then along v, row by row
    let knots_v = KnotVector::from_slice(&vk)?;
    let mut net: Vec<Vec<CPoint>> = Vec::new();
    for row in &along_u {
        k.check_cancelled(OP)?;
        let fit = approx_knots(row, &pv, &knots_v, nv.saturating_sub(1), dv)?;
        net.push(fit.cpts().to_vec());
    }
    let mut out = Surface::new(net, du, dv, uk, vk)?;
    // a side the surface closes to one point (a pole: its boundary row the very same numbers, or
    // projectively one point) stays one point: the fit of its constant samples is that point only
    // to rounding
    let [u_min, v_min, u_max, v_max] = exact_poles(s);
    let (n, m) = (out.n(), out.m());
    for (pole, at_u, index) in [
        (u_min, true, 0),
        (u_max, true, n),
        (v_min, false, 0),
        (v_max, false, m),
    ] {
        let Some(p) = pole else {
            continue;
        };
        let along = if at_u { m } else { n };
        for c in 0..=along {
            let (i, j) = if at_u { (index, c) } else { (c, index) };
            *out.cpt_mut(i, j)? = CPoint::from_point(p);
        }
    }
    // a cancel that came during the last fit stops the call, not only the next one
    k.check_cancelled(OP)?;
    Ok(out)
}
