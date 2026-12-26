// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Refine the axial lift of an invariant screw while preserving its rational angular chart.
//!
//! Restricting an arc's Bernstein denominator by its polar form preserves the original
//! angle at every parameter. The symmetric subarc lift approximation uses that same
//! denominator. Its closed-form lift bound survives the increasing reparameterization.
//! Every stored homogeneous coefficient is enclosed, including at the shared endpoints.
//! Allocation is bounded by the ordinary screw builder's station and control-net limits.
pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::refined_net::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::refined_net::*;

use super::{atan_ivl, lift_error_bound, ProceduralSweep, ScrewAxialLift};
use crate::blend::fillet_section::interval::box3::{
    add, boxed, cross, dot, norm, scale, subtract, Box3,
};
use crate::blend::fillet_section::interval::{sin_cos_certified, tan_certified, Ivl};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::CPoint;
use crate::nurbs::srf_basic::Surface as Nurbs;
use std::f64::consts::TAU;

/// Construct the refined net with bounds to the exact offset and the ideal
/// sweep of its fitted profile. The exact evaluator uses the stored axis,
/// while the net uses its exact normalization. Enclose that difference in
/// both bounds.
pub(super) fn build(
    k: &Kernel,
    d: &ProceduralSweep,
    divisions: usize,
    max_spans: usize,
    max_points: usize,
    lift: ScrewAxialLift,
) -> Result<RefinedNet> {
    let cubic = lift == ScrewAxialLift::Cubic;
    let motion = d.screw().ok_or_else(|| bad("expected a screw motion"))?;
    let normal = d
        .normal
        .as_ref()
        .ok_or_else(|| bad("expected a normal-offset screw"))?;
    let profile = d.profile.canonical()?;
    let spans = d
        .taus
        .len()
        .checked_mul(divisions)
        .filter(|&n| n > 0 && n <= max_spans)
        .ok_or_else(|| bad("invalid screw subdivision count"))?;
    let station_count = spans
        .checked_add(1)
        .ok_or_else(|| bad("screw station count overflow"))?;
    let degree: usize = if cubic { 3 } else { 2 };
    let columns = spans
        .checked_mul(degree)
        .and_then(|n| n.checked_add(1))
        .ok_or_else(|| bad("screw control count overflow"))?;
    if profile
        .control_points
        .len()
        .checked_mul(columns)
        .is_none_or(|n| n > max_points)
    {
        return Err(bad("refined screw control net exceeds its size budget"));
    }
    let origin = boxed(motion.origin().to_array());
    let raw_axis = boxed(motion.axis().to_array());
    let axis_sq = dot(raw_axis, raw_axis);
    let length = axis_sq.sqrt();
    if !length.is_finite() || length.lo <= 0.0 {
        return Err(bad("invalid screw axis"));
    }
    let axis = scale(raw_axis, Ivl::from(1.0) / length);
    let lambda = Ivl::from(motion.pitch()) / Ivl::checked(TAU, TAU);
    let mut stations = Vec::new();
    stations
        .try_reserve_exact(station_count)
        .map_err(|_| bad("cannot allocate refined screw stations"))?;
    let mut arcs = Vec::new();
    let mut cubic_arcs = Vec::new();
    if cubic {
        cubic_arcs
            .try_reserve_exact(spans)
            .map_err(|_| bad("cannot allocate cubic screw spans"))?;
    } else {
        arcs.try_reserve_exact(spans)
            .map_err(|_| bad("cannot allocate refined screw spans"))?;
    }
    let mut lift_error = 0.0_f64;
    for (parent, &tau) in d.stations.windows(2).zip(&d.taus) {
        k.check_cancelled(OP)?;
        let [start, end] = *parent else {
            return Err(bad("invalid screw span"));
        };
        let width = Ivl::from(end) - Ivl::from(start);
        let mid = (Ivl::from(end) + Ivl::from(start)) * Ivl::from(0.5);
        let to_unit = |x: f64| {
            let interval = (Ivl::from(x) - Ivl::from(start)) / width;
            Ivl::new(interval.lo.max(0.0), interval.hi.min(1.0))
        };
        let mut left = start;
        if stations.is_empty() {
            stations.push(start);
        }
        for j in 1..=divisions {
            let right = if j == divisions {
                end
            } else {
                start + (end - start) * (j as f64 / divisions as f64)
            };
            if !(left < right && right <= end) {
                return Err(bad("rounded screw subdivision is not ordered"));
            }
            let unit_left = if left == start {
                Ivl::from(0.0)
            } else {
                to_unit(left)
            };
            let unit_right = if right == end {
                Ivl::from(1.0)
            } else {
                to_unit(right)
            };
            if cubic {
                let (arc, bound) =
                    cubic::subarc(unit_left, unit_right, mid, Ivl::from(tau), lambda)?;
                lift_error = lift_error.max(bound);
                cubic_arcs.push(arc);
            } else {
                let actual_width = (Ivl::from(right) - Ivl::from(left)) / width;
                let sub_tau = tan_certified(Ivl::from(tau) * actual_width);
                lift_error = lift_error.max(lift_error_bound(sub_tau.hi));
                arcs.push(subarc(unit_left, unit_right, mid, Ivl::from(tau), lambda)?);
            }
            stations.push(right);
            left = right;
        }
    }
    let mut error = CoefficientError::default();
    let mut reach = 0.0_f64;
    let mut rows = Vec::new();
    rows.try_reserve_exact(profile.control_points.len())
        .map_err(|_| bad("cannot allocate refined screw control rows"))?;
    for p in profile.control_points {
        k.check_cancelled(OP)?;
        let arm = subtract(boxed(p.to_array()), origin);
        let along = scale(axis, dot(axis, arm));
        let radial = subtract(arm, along);
        let tangent = cross(axis, radial);
        reach = reach.max(norm(arm).hi);
        let base = add(origin, along);
        let mut row: Vec<CPoint> = Vec::new();
        row.try_reserve_exact(columns)
            .map_err(|_| bad("cannot allocate a refined screw control row"))?;
        for (span, arc) in cubic_arcs.iter().enumerate() {
            for (j, c) in arc.iter().enumerate() {
                let rotated = add(scale(radial, c.cos), scale(tangent, c.sin));
                let h = add(add(scale(base, c.weight), rotated), scale(axis, c.lift));
                let actual = if j == 0 && span > 0 {
                    *row.last()
                        .ok_or_else(|| bad("missing shared cubic screw control"))?
                } else {
                    let [x, y, z] = h.map(Ivl::mid);
                    let actual = CPoint::new(x, y, z, c.weight.mid());
                    row.push(actual);
                    actual
                };
                error.include(h, c.weight, actual)?;
            }
        }
        for (span, arc) in arcs.iter().enumerate() {
            for (j, c) in arc.iter().enumerate() {
                let turned = add(scale(radial, c.cos), scale(tangent, c.sin));
                let point = add(
                    add(base, scale(turned, c.radial_scale)),
                    scale(axis, c.lift),
                );
                let h = scale(point, c.weight);
                let actual = if j == 0 && span > 0 {
                    *row.last()
                        .ok_or_else(|| bad("missing shared screw control"))?
                } else {
                    let [x, y, z] = h.map(Ivl::mid);
                    let actual = CPoint::new(x, y, z, c.weight.mid());
                    row.push(actual);
                    actual
                };
                error.include(h, c.weight, actual)?;
            }
        }
        rows.push(row);
    }
    let u: Vec<_> = profile
        .knots
        .iter()
        .zip(profile.knot_multiplicities)
        .flat_map(|(&knot, count)| std::iter::repeat_n(knot, count))
        .collect();
    let v: Vec<_> = stations
        .iter()
        .enumerate()
        .flat_map(|(i, &knot)| {
            std::iter::repeat_n(
                knot,
                if i == 0 || i == spans {
                    degree + 1
                } else {
                    degree
                },
            )
        })
        .collect();
    let net = BSplineSurface::from_nurb(Nurbs::new(rows, 1, degree, u.clone(), v.clone())?, false);
    let installed = net
        .gw_nurb()
        .ok_or_else(|| bad("missing refined screw net"))?;
    let same = |a: &[f64], b: &[f64]| {
        a.iter()
            .map(|f| f.to_bits())
            .eq(b.iter().map(|f| f.to_bits()))
    };
    if !same(installed.u_knots(), &u) || !same(installed.v_knots(), &v) {
        return Err(bad("refined screw knots changed after construction"));
    }
    let one = Ivl::from(1.0);
    let angles = d.stations.iter().fold(0.0_f64, |m, a| m.max(a.abs())) + 1.0;
    let profile_error = Ivl::from(normal.profile_bound);
    let axis_error = (Ivl::from((length - one).mag())
        + Ivl::from(2.0) * Ivl::from((axis_sq - one).mag()))
        * (Ivl::from(reach) + profile_error)
        + Ivl::from(lambda.mag()) * Ivl::from((length - one).mag()) * Ivl::from(angles);
    let controls = error.bound();
    let lift = Ivl::from(lambda.mag()) * Ivl::from(lift_error);
    let evaluation = Ivl::from(net_evaluation_rounding(&net)?);
    let floor = Ivl::from(d.floor()?);
    let normal_offset = controls + profile_error + axis_error + lift + evaluation + floor;
    let fitted_profile = controls + axis_error + lift + evaluation + floor;
    if !normal_offset.is_finite() || normal_offset.hi <= 0.0 || !fitted_profile.is_finite() {
        return Err(bad("refined screw bound is not finite"));
    }
    Ok(RefinedNet {
        net,
        normal_offset_error: normal_offset.hi,
        fitted_profile_error: fitted_profile.hi,
    })
}
