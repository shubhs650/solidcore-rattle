// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::gordon` has in this crate, besides all that the crates below have under this name.


use core::cmp::Ordering;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::vector2d::Point2;
use crate::limits::try_reserve_total;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::basis_basic::COMPATIBLE_KNOT_TOL;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_deviation::{certified_distance, interpolation_bound};
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::crv_tool::p2::make_compatible_knot_tol;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, CPoint};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::extract_iso_crv;
use crate::nurbs::srf_tool::p4::make_compatible_uv;

const OP: &str = "nurbs::gordon::gordon";

pub fn bad(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `c`'s NURB, in polynomial form when its weights are all one value: a curve whose weights are
/// equal is the polynomial curve on its points divided by that weight, exactly (a record
/// spline's kernel curve carries a weight of 1 on every point). Only unequal weights make it
/// rational.
pub fn nurb_of(c: &BSplineCurve) -> Result<Curve> {
    let mut nurb = c
        .nurb
        .clone()
        .ok_or_else(|| bad("a curve without its NURB"))?;
    if nurb.is_rational() {
        let first = nurb.cpts().first().map(|p| p.w);
        if nurb.cpts().iter().all(|p| Some(p.w) == first) {
            nurb.make_non_rat();
        }
    }
    Ok(nurb)
}

/// `c` moved by minus `o`, into the network's own frame.
pub fn moved(c: &Curve, o: CPoint) -> Result<Curve> {
    let pw = c
        .cpts()
        .iter()
        .map(|q| CPoint::new(q.x - o.x, q.y - o.y, q.z - o.z, q.w))
        .collect();
    Curve::new(pw, c.degree(), c.knots().to_vec())
}

/// `s` moved by minus `o`, into the network's own frame.
pub fn moved_surface(s: &Surface, o: CPoint) -> Result<Surface> {
    let net = s
        .rows()
        .map(|row| {
            row.iter()
                .map(|q| CPoint::new(q.x - o.x, q.y - o.y, q.z - o.z, q.w))
                .collect()
        })
        .collect();
    let (p, q) = s.degrees();
    Surface::new(net, p, q, s.u_knots().to_vec(), s.v_knots().to_vec())
}

/// The largest coordinate of `points`.
pub fn largest<'a>(points: impl Iterator<Item = &'a CPoint>) -> f64 {
    points
        .map(|c| c.x.abs().max(c.y.abs()).max(c.z.abs()))
        .fold(0.0_f64, f64::max)
}

/// Whether `x` is at most `tol`; a NaN is not.
pub fn within(x: f64, tol: f64) -> bool {
    matches!(x.partial_cmp(&tol), Some(Ordering::Less | Ordering::Equal))
}
