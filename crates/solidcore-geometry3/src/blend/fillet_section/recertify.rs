// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::recertify` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use core::cmp::Ordering;

use super::certificate::NurbsCurve;
use super::continuation::{growth, section_degree, section_weight_range};
use super::series::Trunc;
use super::station::GnStation;
use super::station::Nurbs;
use super::station::STATION_ROUNDING_ULPS;
use super::station::STATION_STEP;
use crate::error::blend::{BlendFailure, SectionInput, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::srf_tool::p1::decompose_to_bez;

/// A net's Euclidean control points, their weights, and the centre of their box: the
/// reference point of the round's own frame.
pub fn net_points(net: &BSplineSurface) -> Result<(Vec<Vec3>, Vec<f64>, Vec3)> {
    let (_, _, stored) = net.control_points()?;
    let (mut lo, mut hi) = (
        Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
        Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for c in &stored {
        let w = if c.w == NOW { 1.0 } else { c.w };
        let p = Vec3::new(c.x, c.y, c.z) * (1.0 / w);
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        points.push(p);
        weights.push(w);
    }
    Ok((points, weights, (lo + hi) * 0.5))
}

/// The rounding of a rigid motion with a uniform scale applied to a net: each homogeneous
/// coordinate is a sum of three products and the weighted translation (six operations),
/// on coordinates of at most the moved net's size, divided by the least weight.
///
/// # Errors
///
/// `SM_ERR` without NURB data.
pub fn transform_rounding(net: &BSplineSurface) -> Result<f64> {
    let (points, weights, _) = net_points(net)?;
    let m = points.iter().fold(0.0_f64, |a, p| a.max(p.length()));
    let (w_lo, w_hi) = weights
        .iter()
        .fold((f64::INFINITY, 0.0_f64), |(lo, hi), &w| {
            (lo.min(w), hi.max(w))
        });
    Ok(gamma(6) * (w_hi / w_lo) * m)
}
