// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Boundary-only contact of parallel extrusions of polynomial quadratic Béziers.
//!
//! Not upstream. Work modulo the common extrusion direction E. From a shared
//! endpoint each profile has the form P + 2t D + t² Q, 0 <= t <= 1. If D's
//! are parallel after projection and Q's are parallel after projection, the
//! linear coordinate along E × Q fixes the parameter ratio. At corresponding
//! parameters only the quadratic terms can differ. A nonzero difference at the
//! end of the common range therefore proves there is no other intersection.
//! All equalities and the distance bound use bounded exact rationals.

use super::ExactRat as R;
use crate::math::Vec3;
use crate::nurbs::math::{NOW, NOZ};
use crate::nurbs::nurbs_crv::is_clamped;

pub type V = [R; 3];

pub fn vector(x: f64, y: f64, z: f64) -> Option<V> {
    Some([R::from_f64(x)?, R::from_f64(y)?, R::from_f64(z)?])
}

pub fn sub([a, b, c]: &V, [x, y, z]: &V) -> Option<V> {
    Some([a.sub(x)?, b.sub(y)?, c.sub(z)?])
}

fn scale([a, b, c]: &V, r: &R) -> Option<V> {
    Some([a.mul(r)?, b.mul(r)?, c.mul(r)?])
}

pub fn cross([a, b, c]: &V, [x, y, z]: &V) -> Option<V> {
    Some([
        b.mul(z)?.sub(&c.mul(y)?)?,
        c.mul(x)?.sub(&a.mul(z)?)?,
        a.mul(y)?.sub(&b.mul(x)?)?,
    ])
}

fn dot([a, b, c]: &V, [x, y, z]: &V) -> Option<R> {
    a.mul(x)?.add(&b.mul(y)?)?.add(&c.mul(z)?)
}

pub struct End {
    pub param: f64,
    pub point: V,
    pub d: V,
    pub q: V,
}

// The supporting plane at t has normal E × (D + t Q). Every point at u
// lies on the side (u-t)² N·Q. A point on the opposite side by more than
// tol is farther than tol from the entire surface, even along a different ruling.
fn outside(e: &V, end: &End, t: &R, gap: &V, tol: &R) -> Option<bool> {
    let [x, y, z] = scale(&end.q, t)?;
    let [dx, dy, dz] = &end.d;
    let n = cross(e, &[dx.add(&x)?, dy.add(&y)?, dz.add(&z)?])?;
    let h = dot(&n, gap)?;
    Some(
        h.signum() != dot(&n, &end.q)?.signum()
            && h.mul(&h)?
                .cmp_val(&tol.mul(tol)?.mul(&dot(&n, &n)?)?)?
                .is_gt(),
    )
}

pub fn separated(e: &V, a: &End, b: &End, tol: &R) -> Option<bool> {
    if !cross(e, &sub(&a.point, &b.point)?)?.iter().all(R::is_zero)
        || !dot(&cross(e, &a.d)?, &b.d)?.is_zero()
    {
        return Some(false);
    }
    // E × Q is a common linear coordinate only for parallel projected
    // quadratic terms. Otherwise the curves can cross again.
    let axis = cross(e, &a.q)?;
    if cross(e, &b.q)?.iter().all(R::is_zero) || !dot(&axis, &b.q)?.is_zero() {
        return Some(false);
    }
    let x = dot(&axis, &a.d)?;
    let y = dot(&axis, &b.d)?;
    if x.is_zero() || x.signum() != y.signum() {
        return Some(false);
    }
    // A is the longer graph. B(1) corresponds to A(r).
    let (a, b, r) = if x.abs().cmp_val(&y.abs())?.is_lt() {
        (b, a, x.div(&y)?)
    } else {
        (a, b, y.div(&x)?)
    };
    // Modulo E the linear terms now agree. At every u in [0,1],
    // B(u) - A(ru) = u² (Q_b - r² Q_a).
    let scaled_q = scale(&a.q, &r.mul(&r)?)?;
    Some(
        outside(e, a, &r, &sub(&b.q, &scaled_q)?, tol)?
            || outside(e, b, &R::one(), &sub(&scaled_q, &b.q)?, tol)?,
    )
}
