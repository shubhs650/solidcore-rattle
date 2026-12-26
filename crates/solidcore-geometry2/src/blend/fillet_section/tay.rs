// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Truncated Taylor series in one variable, and the equal area thumbweight's area
//! integral and its implicit function along the blend: the series a station's thumbweight
//! and its s-derivatives are solved in, and the certificate's interval series of them.
//!
//! Fork: `sm_Tay`, `sm_TayOf`, its `operator+ - * /`, `sm_Wide`, `sm_Acos`, `sm_SinCos`,
//! `sm_TaySqrt`, `sm_TaySinCos`, `sm_PowN`, `sm_GnAreaIntegrand`, `sm_GnAreaSum`,
//! `sm_GnWedgeCos`, `sm_GnHalfAngle`, `sm_GnTarget`, `sm_GnInvert` and `sm_GnAreaCells` in
//! `source/SMLib/src/SmFilletSection.cpp` (tangency-labs/smlib@7102bc5; the cells' sums
//! off the grid and at points kept once each, f9b133a, smlib#109); see [`super`] for the
//! table.
pub(crate) use ::solidcore_geom::blend::fillet_section::tay::*;

use crate::math::det;
use core::ops::{Add, Div, Mul, Sub};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};

use super::interval::Ivl;
use super::series::{GnScalar, VSer};

/// `SM_GN_TAY`: the order the series are truncated at.
pub const TAY: usize = 4;

/// `SM_GN_AREA_N`: the composite Simpson rule's number of intervals.
pub const AREA_N: i32 = 2048;

/// The scalars a series' functions are taken in (`double`, `sm_Ivl`).
pub trait TayScalar: Ring {
    /// `sm_Sqrt`.
    #[must_use]
    fn sqrt_s(self) -> Self;
    /// `sm_Acos`.
    #[must_use]
    fn acos_s(self) -> Self;
    /// `sm_SinCos`: `(sin, cos)`.
    fn sin_cos_s(self) -> (Self, Self);
}

/// `smos_Min(a, b)`: `(a < b) ? a : b`.
#[inline]
fn smin(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Max(a, b)`: `(a > b) ? a : b`.
#[inline]
fn smax(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `sm_Acos(double)`: the arc cosine of x clamped to [-1, 1].
#[must_use]
pub fn acos_clamped(x: f64) -> f64 {
    det::acos(smax(-1.0, smin(1.0, x)))
}

impl TayScalar for f64 {
    fn sqrt_s(self) -> Self {
        crate::geom::vector3d::sqrt(self)
    }
    fn acos_s(self) -> Self {
        acos_clamped(self)
    }
    fn sin_cos_s(self) -> (Self, Self) {
        (det::sin(self), det::cos(self))
    }
}

/// `sm_Wide`: `[a, b]` widened by `1e-15` relative (the C library's `acos`, `sin` and
/// `cos` are within an ulp or two), or the whole line if either is NaN.
#[must_use]
pub fn wide(a: f64, b: f64) -> Ivl {
    if a.is_nan() || b.is_nan() {
        return Ivl::whole();
    }
    Ivl::new(
        a - (a.abs() * 1.0e-15 + 1.0e-300),
        b + (b.abs() * 1.0e-15 + 1.0e-300),
    )
}

impl TayScalar for Ivl {
    fn sqrt_s(self) -> Self {
        self.sqrt()
    }
    fn acos_s(self) -> Self {
        let inside = self.lo >= -1.0 && self.hi <= 1.0;
        if !inside {
            return Ivl::whole();
        }
        wide(det::acos(self.hi), det::acos(self.lo))
    }
    /// On `[0, pi/2]` (the double below pi/2 its top), where sin rises and cos falls; the
    /// whole line elsewhere.
    fn sin_cos_s(self) -> (Self, Self) {
        let inside = self.lo >= 0.0 && self.hi <= core::f64::consts::FRAC_PI_2;
        if !inside {
            return (Ivl::whole(), Ivl::whole());
        }
        (
            wide(det::sin(self.lo), det::sin(self.hi)),
            wide(det::cos(self.hi), det::cos(self.lo)),
        )
    }
}

/// `sm_Tay`: a series holding `N` coefficients, `c[i]` the coefficient of `x^i`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TayN<S, const N: usize> {
    /// The coefficients.
    pub c: [S; N],
}

impl<S: Ring, const N: usize> TayN<S, N> {
    /// `sm_Tay()`: zero.
    #[must_use]
    pub fn zero() -> Self {
        Self {
            c: [S::lift(0.0); N],
        }
    }

    /// `sm_TayOf(x0, x1)`: `x0 + x1 x`.
    #[must_use]
    pub fn of_terms(x0: S, x1: S) -> Self {
        let mut r = Self::zero();
        r.set(0, x0);
        r.set(1, x1);
        r
    }

    /// The coefficient of `x^i` (0 past the truncation).
    #[must_use]
    pub fn at(&self, i: usize) -> S {
        self.c.get(i).copied().unwrap_or_else(|| S::lift(0.0))
    }

    /// Sets the coefficient of `x^i` (none past the truncation).
    pub fn set(&mut self, i: usize, v: S) {
        if let Some(x) = self.c.get_mut(i) {
            *x = v;
        }
    }
}

impl<S: Ring, const N: usize> Ring for TayN<S, N> {
    /// `sm_Tay(double d)`: the constant d.
    fn lift(d: f64) -> Self {
        let mut r = Self::zero();
        r.set(0, S::lift(d));
        r
    }
}

impl<S: Ring, const N: usize> Add for TayN<S, N> {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        let mut r = Self::zero();
        for (ri, (&ai, &bi)) in r.c.iter_mut().zip(self.c.iter().zip(&b.c)) {
            *ri = ai + bi;
        }
        r
    }
}

impl<S: Ring, const N: usize> Sub for TayN<S, N> {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        let mut r = Self::zero();
        for (ri, (&ai, &bi)) in r.c.iter_mut().zip(self.c.iter().zip(&b.c)) {
            *ri = ai - bi;
        }
        r
    }
}

impl<S: Ring, const N: usize> Mul for TayN<S, N> {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        let mut r = Self::zero();
        for i in 0..N {
            let mut sum = S::lift(0.0);
            for k in 0..=i {
                sum = sum + self.at(k) * b.at(i - k);
            }
            r.set(i, sum);
        }
        r
    }
}

impl<S: Ring, const N: usize> Div for TayN<S, N> {
    type Output = Self;
    /// `q_i = (a_i - sum_{k=1..i} b_k q_(i-k)) / b_0` (an interval `b_0` holding 0 gives
    /// the whole line).
    fn div(self, b: Self) -> Self {
        let mut r = Self::zero();
        for i in 0..N {
            let mut sum = self.at(i);
            for k in 1..=i {
                sum = sum - b.at(k) * r.at(i - k);
            }
            r.set(i, sum / b.at(0));
        }
        r
    }
}

/// `sm_TaySqrt`: `r_0 = sqrt(y_0)`, `r_i = (y_i - sum_{k=1..i-1} r_k r_(i-k)) / (2 r_0)`.
#[must_use]
pub fn tay_sqrt<S: TayScalar, const N: usize>(y: &TayN<S, N>) -> TayN<S, N> {
    let mut r = TayN::zero();
    r.set(0, y.at(0).sqrt_s());
    for i in 1..N {
        let mut sum = y.at(i);
        for k in 1..i {
            sum = sum - r.at(k) * r.at(i - k);
        }
        r.set(i, sum / (S::lift(2.0) * r.at(0)));
    }
    r
}

/// A series with the certificate's usual truncation.
pub type Tay<S> = TayN<S, { TAY + 1 }>;

/// `sm_TaySinCos`: `sin u` and `cos u`, coefficient by coefficient from
/// `(sin u)' = cos u u'`, `(cos u)' = -sin u u'`.
#[must_use]
pub fn tay_sin_cos<S: TayScalar>(u: &Tay<S>) -> (Tay<S>, Tay<S>) {
    let mut rs = Tay::zero();
    let mut rc = Tay::zero();
    let (s0, c0) = u.at(0).sin_cos_s();
    rs.set(0, s0);
    rc.set(0, c0);
    for i in 1..=TAY {
        let mut a = S::lift(0.0);
        let mut b = S::lift(0.0);
        for k in 1..=i {
            a = a + S::lift(k as f64) * u.at(k) * rc.at(i - k);
            b = b + S::lift(k as f64) * u.at(k) * rs.at(i - k);
        }
        rs.set(i, a / S::lift(i as f64));
        rc.set(i, (S::lift(0.0) - b) / S::lift(i as f64));
    }
    (rs, rc)
}

/// `sm_PowN`: `a^n`, multiplied up from 1.
#[must_use]
pub fn pow_n<Z: Ring>(a: Z, n: usize) -> Z {
    let mut r = Z::lift(1.0);
    for _ in 0..n {
        r = r * a;
    }
    r
}

/// `sm_GnAreaIntegrand`: `a b' - a' b` of the order-n section between two planes at t,
/// `(1 - w)^2 t^(n+1) (1 - t)^(n+1) ((n + 2) d1 d2 + t (1 - t) w (2 - w)) / (D^2 d1^2 d2^2)`,
/// `D = (1 - t)^(n+1) + t^(n+1)`, `d1 = 1 - w + w t`, `d2 = 1 - w t`.
#[must_use]
pub fn gn_area_integrand<Z: Ring>(n: usize, t: f64, w: Z) -> Z {
    let one = Z::lift(1.0);
    let t = Z::lift(t);
    let u = one - t;
    let tn = pow_n(t, n + 1);
    let un = pow_n(u, n + 1);
    let d = un + tn;
    let d1 = one - w + w * t;
    let d2 = one - w * t;
    let v = one - w;
    let num =
        v * v * tn * un * (Z::lift((n + 2) as f64) * d1 * d2 + t * u * w * (Z::lift(2.0) - w));
    num / (d * d * d1 * d1 * d2 * d2)
}

/// `sm_GnAreaSum`: the area integral `I(w)` of the order-n section (twice the area it
/// takes off between two planes, over `|e1 x e2|`), by composite Simpson on
/// [`AREA_N`] intervals; a series in w gives its w-derivatives.
#[must_use]
pub fn gn_area_sum<Z: Ring>(n: usize, w: Z) -> Z {
    let mut sum = Z::lift(0.0);
    for i in 0..=AREA_N {
        sum = sum + area_term(n, i, w);
    }
    sum / Z::lift(3.0 * f64::from(AREA_N))
}

/// Term `i` of [`gn_area_sum`]: the integrand at node `i` times its Simpson weight.
pub fn area_term<Z: Ring>(n: usize, i: i32, w: Z) -> Z {
    let c = if i == 0 || i == AREA_N {
        1.0
    } else if i % 2 != 0 {
        4.0
    } else {
        2.0
    };
    Z::lift(c) * gn_area_integrand(n, f64::from(i) / f64::from(AREA_N), w)
}

/// Node `i`'s factors of [`gn_area_integrand`] that do not depend on w, each formed as the
/// integrand forms it (`Z::lift(t)`, `u = 1 - t`, `t^(n+1)`, `u^(n+1)`, `t u`, `D^2`), so
/// [`area_term_at`] over them is [`area_term`], bit for bit.
#[derive(Clone, Copy, Debug)]
pub struct AreaNode<Z> {
    /// The Simpson weight, lifted.
    c: Z,
    /// t, lifted.
    t: Z,
    /// `t^(n+1)`.
    tn: Z,
    /// `(1 - t)^(n+1)`.
    un: Z,
    /// `t (1 - t)`.
    tu: Z,
    /// `D^2`, `D = (1 - t)^(n+1) + t^(n+1)`.
    dd: Z,
}

impl<Z: Ring> AreaNode<Z> {
    /// Node `i` of the order-n sum.
    pub fn new(n: usize, i: i32) -> Self {
        let c = if i == 0 || i == AREA_N {
            1.0
        } else if i % 2 != 0 {
            4.0
        } else {
            2.0
        };
        let one = Z::lift(1.0);
        let t = Z::lift(f64::from(i) / f64::from(AREA_N));
        let u = one - t;
        let tn = pow_n(t, n + 1);
        let un = pow_n(u, n + 1);
        let d = un + tn;
        Self {
            c: Z::lift(c),
            t,
            tn,
            un,
            tu: t * u,
            dd: d * d,
        }
    }
}

/// [`area_term`] from the node's factors that do not depend on w: the same operations on
/// the same operands, in the same order ([`gn_area_integrand`]'s `w t` and `1 - w`, each
/// formed twice there, are formed once).
pub fn area_term_at<Z: Ring>(n: usize, node: &AreaNode<Z>, w: Z) -> Z {
    let one = Z::lift(1.0);
    let wt = w * node.t;
    let v = one - w;
    let d1 = v + wt;
    let d2 = one - wt;
    let num = v
        * v
        * node.tn
        * node.un
        * (Z::lift((n + 2) as f64) * d1 * d2 + node.tu * w * (Z::lift(2.0) - w));
    node.c * (num / (node.dd * d1 * d1 * d2 * d2))
}

/// The orders whose nodes [`area_nodes`] keeps for the process.
pub const KEPT_ORDERS: usize = 8;

/// The nodes of the order-n sum of series ([`AreaNode`]), formed once for the process for
/// an order below [`KEPT_ORDERS`] (about 1 MB an order), else for this call.
fn area_nodes(n: usize) -> std::borrow::Cow<'static, [AreaNode<Tay<Ivl>>]> {
    static KEPT: [OnceLock<Vec<AreaNode<Tay<Ivl>>>>; KEPT_ORDERS] =
        [const { OnceLock::new() }; KEPT_ORDERS];
    let form = || {
        (0..=AREA_N)
            .map(|i| AreaNode::new(n, i))
            .collect::<Vec<_>>()
    };
    match KEPT.get(n) {
        Some(kept) => std::borrow::Cow::Borrowed(kept.get_or_init(form).as_slice()),
        None => std::borrow::Cow::Owned(form()),
    }
}

/// The nodes of one item of [`gn_area_sum_shared`].
const AREA_NODES_PER_ITEM: usize = 128;

/// The most threads [`gn_area_sum_shared`] shares one sum over.
const AREA_MOST_THREADS: usize = 8;

/// [`gn_area_sum`] of a series in w, its terms worked out from the nodes' factors that do
/// not depend on w ([`area_nodes`], kept) on threads beside each other
/// ([`solidcore_par::map`], [`AREA_NODES_PER_ITEM`] nodes an item), then added up on the
/// calling thread in node order, as [`gn_area_sum`] adds them: the same sum, bit for bit.
/// Not upstream: a sum of series over a cell of w took about 10 ms on one thread, and a
/// G^n section certificate's root finding waits for them one after another
/// ([`GnAreaCells`]). The threads are started for the call and the caller only waits for
/// them: it may hold a cell's `OnceLock` while it fills it, so it must not take up other
/// work meanwhile.
#[must_use]
pub fn gn_area_sum_shared(n: usize, w: Tay<Ivl>) -> Tay<Ivl> {
    let nodes = area_nodes(n);
    // each item's first node
    let mut items = Vec::new();
    let mut first = 0;
    while first < nodes.len() {
        items.push(first);
        first += AREA_NODES_PER_ITEM;
    }
    let terms = solidcore_par::map("solidcore-area", &items, AREA_MOST_THREADS, |&first| {
        let end = nodes.len().min(first + AREA_NODES_PER_ITEM);
        nodes
            .get(first..end)
            .unwrap_or_default()
            .iter()
            .map(|node| area_term_at(n, node, w))
            .collect::<Vec<_>>()
    });
    if terms.iter().any(Option::is_none) {
        // an item panicked: the sum on this thread, which panics as it did
        return gn_area_sum(n, w);
    }
    let mut sum = Tay::lift(0.0);
    for term in terms.into_iter().flatten().flatten() {
        sum = sum + term;
    }
    sum / Tay::lift(3.0 * f64::from(AREA_N))
}

/// `sm_GnWedgeCos`: the cosine of the angle between the ball's radii to its contacts,
/// `x = (F1 - V).(F2 - V) / (r1 r2)`, as a series in s from the feet's and V's
/// s-coefficients to `order` (their eps order 0).
#[must_use]
pub fn gn_wedge_cos<S: Ring + GnScalar>(
    f: &[VSer<S>; 2],
    v: &VSer<S>,
    rr: f64,
    order: usize,
) -> Tay<S> {
    let mut x = Tay::zero();
    for c in 0..3 {
        let mut a = [Tay::<S>::zero(); 2];
        for (af, ff) in a.iter_mut().zip(f) {
            let (Some(fc), Some(vc)) = (ff.a.get(c), v.a.get(c)) else {
                continue;
            };
            let mut i = 0;
            while i <= order && i <= TAY {
                af.set(i, fc.at(i, 0) - vc.at(i, 0));
                i += 1;
            }
        }
        let [a0, a1] = a;
        x = x + a0 * a1;
    }
    let inv = S::lift(1.0) / S::lift(rr);
    for xi in &mut x.c {
        *xi = *xi * inv;
    }
    x
}

/// `sm_GnHalfAngle`: `u = acos(x) / 2`, `u' = -x' / (2 sqrt(1 - x^2))`.
#[must_use]
pub fn gn_half_angle<S: TayScalar>(x: &Tay<S>) -> Tay<S> {
    let q = tay_sqrt(&(Tay::lift(1.0) - *x * *x));
    let mut dx = Tay::zero();
    for i in 0..TAY {
        dx.set(i, x.at(i + 1) * S::lift((i + 1) as f64));
    }
    let v = dx / q;
    let mut u = Tay::zero();
    u.set(0, x.at(0).acos_s() * S::lift(0.5));
    for i in 1..=TAY {
        u.set(i, (S::lift(0.0) - v.at(i - 1)) / S::lift(2.0 * i as f64));
    }
    u
}

/// `sm_GnTarget`: the area integral the ball's circle takes off for half the angle u
/// between its radii, `(sin u - u cos u) / sin^3 u`.
#[must_use]
pub fn gn_target<S: TayScalar>(u: &Tay<S>) -> Tay<S> {
    let (s, c) = tay_sin_cos(u);
    (s - *u * c) / (s * s * s)
}

/// `sm_GnInvert`: `w(s)` from `I(w(s)) = Tg(s)`, `w(s)` in `w0`: `Tg_i` is the coefficient
/// of `sigma^i` in `sum_m d_m dw^m`, `d_m = I^(m)(w(s)) / m!` (held by `d` over `w0`), in
/// which `w_i` enters only through `d_1 w_i`.
#[must_use]
pub fn gn_invert<S: Ring>(tg: &Tay<S>, d: &Tay<S>, w0: S) -> Tay<S> {
    let mut dw = Tay::zero();
    for i in 1..=TAY {
        let mut p = S::lift(0.0);
        let mut pow = dw;
        for m in 2..=i {
            pow = pow * dw;
            p = p + d.at(m) * pow.at(i);
        }
        dw.set(i, (tg.at(i) - p) / d.at(1));
    }
    dw.set(0, w0);
    dw
}

/// One enclosure of [`GnAreaCells`]: empty until the first copy that asks works it out.
pub type Slot<T> = Arc<OnceLock<T>>;

/// [`GnAreaCells`]' enclosures, each a slot taken out under the store's lock and filled
/// outside it.
#[derive(Debug, Default)]
pub struct AreaMemo {
    /// `sHave`, `sI`: the cells' series.
    pub series: Vec<Slot<Tay<Ivl>>>,
    /// `sOff`: the intervals off the grid, by their ends' bits.
    pub off: BTreeMap<(u64, u64), Slot<Tay<Ivl>>>,
    /// `sAt`: I at points of w, by their bits.
    pub at: BTreeMap<u64, Slot<Ivl>>,
}

/// The enclosures a store holds: the cells' series (each or none) and those off the grid
/// and at points, by their keys.
pub type AreaValues = (
    Vec<Option<Tay<Ivl>>>,
    BTreeMap<(u64, u64), Tay<Ivl>>,
    BTreeMap<u64, Ivl>,
);

impl AreaMemo {
    /// The enclosures worked out so far.
    pub fn values(&self) -> AreaValues {
        (
            self.series.iter().map(|s| s.get().copied()).collect(),
            self.off
                .iter()
                .filter_map(|(key, s)| s.get().map(|v| (*key, *v)))
                .collect(),
            self.at
                .iter()
                .filter_map(|(key, s)| s.get().map(|v| (*key, *v)))
                .collect(),
        )
    }
}

/// The exponent bits of an f64: of a positive normal `d` (sign bit clear), they alone are
/// `2^floor(log2 d)`.
const EXP_MASK: u64 = 0x7ff0_0000_0000_0000;

/// An interval of w widened outward to a power-of-two grid matched to its width, so the
/// near-equal intervals the root's Newton steps and the pieces of one span ask about
/// (#13383: an edge whose thumbweight hardly varies) share one area sum. The step is
/// `2^floor(log2 d) / 4`, `d` the width as rounded (`w.hi - w.lo` in f64): a power of two
/// in `(d / 8, d / 4]`. Each end moves out by less than a step, so the interval grows by
/// less than half its width (at most 1.5 times as wide), and dividing by the step,
/// flooring and multiplying back are exact: the result holds `w`, and a sum over it holds
/// the sums over `w`. The grids of different widths are nested (powers of two), so where
/// both are widened, an interval inside another widens to one inside the other's widened
/// interval. A point, an interval with a NaN or infinite end or width, one too narrow for
/// a normal step, or one whose snapped ends do not hold it is kept as it is.
pub fn snap_out(w: Ivl) -> Ivl {
    let d = w.hi - w.lo;
    if !(d.is_normal() && d > 0.0 && w.lo.is_finite() && w.hi.is_finite()) {
        return w;
    }
    // 2^floor(log2 d), from the exponent bits (d > 0 and normal), over 4
    let step = f64::from_bits(d.to_bits() & EXP_MASK) * 0.25;
    if !step.is_normal() {
        return w;
    }
    let lo = (w.lo / step).floor() * step;
    let hi = (w.hi / step).ceil() * step;
    if lo <= w.lo && hi >= w.hi && lo.is_finite() && hi.is_finite() {
        Ivl::new(lo, hi)
    } else {
        w
    }
}
