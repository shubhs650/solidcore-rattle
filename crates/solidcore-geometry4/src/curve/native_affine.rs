// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::native_affine` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::interval::Ivl;
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::tol::is_zero;
use crate::math::Vec3;

/// Enclosed endpoints and the native parameter interval of an affine definition.
#[derive(Clone)]
pub struct LineDefinition {
    pub start: [Ivl; 3],
    pub end: [Ivl; 3],
    pub interval: Extent1d,
}
impl LineDefinition {
    /// Enclose a point and derivative in the native parameter map.
    pub fn jet_over(&self, t: Ivl) -> ([Ivl; 3], [Ivl; 3]) {
        if self.interval.min() == self.interval.max() {
            return (self.start, [Ivl::from(0.0); 3]);
        }
        let span = Ivl::from(self.interval.max()) - Ivl::from(self.interval.min());
        let fraction = (t - Ivl::from(self.interval.min())) / span;
        let derivative = iv_sub(self.end, self.start).map(|x| x / span);
        (iv_lerp(self.start, self.end, fraction), derivative)
    }
    pub fn point(&self, t: f64) -> [Ivl; 3] {
        self.jet_over(Ivl::from(t)).0
    }
}

pub fn iv_point(p: Vec3) -> [Ivl; 3] {
    [p.x, p.y, p.z].map(Ivl::from)
}

pub fn iv_sub(a: [Ivl; 3], b: [Ivl; 3]) -> [Ivl; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax - bx, ay - by, az - bz]
}

pub fn iv_cross(a: [Ivl; 3], b: [Ivl; 3]) -> [Ivl; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

pub fn iv_length(a: [Ivl; 3]) -> Ivl {
    a.into_iter()
        .fold(Ivl::from(0.0), |s, v| {
            s + Ivl::checked(v.mig() * v.mig(), v.mag() * v.mag())
        })
        .sqrt()
}

fn iv_lerp(a: [Ivl; 3], b: [Ivl; 3], t: Ivl) -> [Ivl; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax + (bx - ax) * t, ay + (by - ay) * t, az + (bz - az) * t]
}

/// Whether `sum ±a b` over the four `(a, b, negative)` terms is exactly zero, each
/// product negated when its flag is set. The sum is an error-free expansion
/// ([`expansion`]); a product out of its exact range (a subnormal or non-finite factor,
/// one that overflows or could underflow) is not shown zero: false.
pub fn exact_four_products_zero(terms: [(f64, f64, bool); 4]) -> bool {
    let sum = terms
        .into_iter()
        .try_fold(Vec::new(), |sum, (a, b, negative)| {
            let p = expansion::product(a, b)?;
            Some(if negative {
                expansion::sub(&sum, &p)
            } else {
                expansion::add(&sum, &p)
            })
        });
    sum.is_some_and(|sum| expansion::is_zero(&sum))
}
