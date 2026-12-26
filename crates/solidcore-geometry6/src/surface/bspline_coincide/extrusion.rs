// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::bspline_coincide::extrusion` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::bspline_coincide::extrusion::*;

use super::ExactRat as R;
use crate::curve::curve::{Curve, CurveKind};
use crate::math::Vec3;
use crate::nurbs::math::{NOW, NOZ};
use crate::nurbs::nurbs_crv::is_clamped;

fn ends(curve: &Curve) -> Option<[End; 2]> {
    let CurveKind::BSpline(b) = curve.kind() else {
        return None;
    };
    let net = b.gw_nurb()?;
    let [a, m, b] = net.cpts() else { return None };
    let (lo, hi) = net.param_bounds();
    if !(net.degree() == 2
        && net.knots().len() == 6
        && is_clamped(net.knots(), 2)
        && lo.is_finite()
        && hi.is_finite()
        && lo < hi
        && (a.w == NOW || a.w == 1.0)
        && [a, m, b].iter().all(|p| p.z != NOZ && p.w == a.w))
    {
        return None;
    }
    let a = vector(a.x, a.y, a.z)?;
    let m = vector(m.x, m.y, m.z)?;
    let b = vector(b.x, b.y, b.z)?;
    let da = sub(&m, &a)?;
    let db = sub(&m, &b)?;
    let q = sub(&sub(&b, &m)?, &da)?;
    Some([
        End {
            param: lo,
            point: a,
            d: da,
            q: q.clone(),
        },
        End {
            param: hi,
            point: b,
            d: db,
            q,
        },
    ])
}

/// Unique projected generator intersection at a common tangent endpoint,
/// provided the walls separate beyond tolerance over the shared range.
pub fn tangent_end(a: &Curve, ea: Vec3, b: &Curve, eb: Vec3, tol: f64) -> Option<[f64; 2]> {
    if !(tol.is_finite() && tol >= 0.) {
        return None;
    }
    let a = ends(a)?;
    let b = ends(b)?;
    let e = vector(ea.x, ea.y, ea.z)?;
    let f = vector(eb.x, eb.y, eb.z)?;
    if e.iter().all(R::is_zero)
        || f.iter().all(R::is_zero)
        || !cross(&e, &f)?.iter().all(R::is_zero)
    {
        return None;
    }
    let tol = R::from_f64(tol)?;
    for p in &a {
        for q in &b {
            if separated(&e, p, q, &tol)? {
                return Some([p.param, q.param]);
            }
        }
    }
    None
}
