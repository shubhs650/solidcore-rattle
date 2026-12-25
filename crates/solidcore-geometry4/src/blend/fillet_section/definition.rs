// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use core::cmp::Ordering;

use super::form::{gn_form, gn_form_t, Bern, GnSectionFormT};
use super::interval::Ivl;
use super::series::{Ser, Trunc, VSer, MAX_E, MAX_K, MAX_S};
use super::shared_profile::StationRule;
use super::station::FootPiece;
use super::station::GnStation;
use super::station::StationOptions;
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, Ring, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionDegeneracy};
use crate::error::{Result, SolidError};
use crate::geom::vector3d::Vec3;
use crate::surface::procedural_blend::DefinitionIdentity;
use std::sync::Arc;

pub const OP: &str = "blend::fillet_section::definition::evaluate_definition";

/// The number type of `sm_T2Of`'s template (c5b6bb7): `double`, or `sm_Ivl` for a
/// definition enclosed over a box.
pub trait T2Scalar: Ring {
    /// `sm_PositiveFinite`: positive and finite (every number in it, for an interval).
    fn positive_finite(self) -> bool;
    /// `sm_PowOf`: `x^p` (`smos_Pow`); for an interval, p one of -1, -1/2 and 1/2 (the
    /// whole line for any other).
    #[must_use]
    fn pow_of(self, p: f64) -> Self;
}

impl T2Scalar for f64 {
    fn positive_finite(self) -> bool {
        self > 0.0 && self.is_finite()
    }
    fn pow_of(self, p: f64) -> Self {
        det::powf(self, p)
    }
}

impl T2Scalar for Ivl {
    fn positive_finite(self) -> bool {
        self.lo > 0.0 && self.hi.is_finite()
    }
    fn pow_of(self, p: f64) -> Self {
        if p == -1.0 {
            return Ivl::from(1.0) / self;
        }
        if p == 0.5 {
            return self.sqrt();
        }
        if p == -0.5 {
            return Ivl::from(1.0) / self.sqrt();
        }
        Ivl::whole()
    }
}

/// `sm_T2Of`: a truncated Taylor series in `(sigma, dt)` of orders `(s, e)`:
/// `c[i (e + 1) + j]` the coefficient of `sigma^i dt^j`, kept to total order `n` (`s + e`
/// unless truncated; the coefficients past it are zero, c5b6bb7).
#[derive(Clone, Debug, PartialEq)]
pub struct T2Of<Z> {
    s: usize,
    e: usize,
    n: usize,
    c: Coefficients<Z>,
}

/// How many coefficients a [`T2Of`] holds without allocating: orders (2, 2), what a
/// surface's partials to second order take.
const INLINE: usize = 9;

/// A [`T2Of`]'s coefficients: in place up to [`INLINE`] of them, else on the heap. Not the
/// fork's: its series are arrays on the stack; here a series of small orders, the ones a
/// point evaluation makes thousands of, allocates nothing. Read as a slice either way.
#[derive(Clone)]
pub enum Coefficients<Z> {
    Inline { len: usize, c: [Z; INLINE] },
    Heap(Vec<Z>),
}

impl<Z: Copy> Coefficients<Z> {
    /// `len` copies of `zero`.
    fn filled(len: usize, zero: Z) -> Self {
        if len <= INLINE {
            Self::Inline {
                len,
                c: [zero; INLINE],
            }
        } else {
            Self::Heap(vec![zero; len])
        }
    }
}

impl<Z> core::ops::Deref for Coefficients<Z> {
    type Target = [Z];
    fn deref(&self) -> &[Z] {
        match self {
            Self::Inline { len, c } => c.get(..*len).unwrap_or(&[]),
            Self::Heap(v) => v,
        }
    }
}

impl<Z> core::ops::DerefMut for Coefficients<Z> {
    fn deref_mut(&mut self) -> &mut [Z] {
        match self {
            Self::Inline { len, c } => c.get_mut(..*len).unwrap_or(&mut []),
            Self::Heap(v) => v,
        }
    }
}

/// Written as the list of coefficients, as the `Vec` it replaced writes them.
impl<Z: core::fmt::Debug> core::fmt::Debug for Coefficients<Z> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(&**self, f)
    }
}

impl<Z: PartialEq> PartialEq for Coefficients<Z> {
    fn eq(&self, other: &Self) -> bool {
        **self == **other
    }
}

/// `sm_T2`: [`T2Of`] in doubles.
pub type T2 = T2Of<f64>;

impl<Z: Ring> T2Of<Z> {
    /// `sm_T2Of(lS, lE, d)`: the constant d, kept to total order `s + e`.
    #[must_use]
    pub fn new(s: usize, e: usize, d: Z) -> Self {
        Self::with_order(s, e, d, s + e)
    }

    /// `sm_T2Of(lS, lE, d, lN)`: the constant d, kept to total order `n`.
    #[must_use]
    pub fn with_order(s: usize, e: usize, d: Z, n: usize) -> Self {
        let mut c = Coefficients::filled((s + 1) * (e + 1), Z::lift(0.0));
        if let Some(c0) = c.first_mut() {
            *c0 = d;
        }
        Self { s, e, n, c }
    }

    /// `at(i, j)`: the coefficient of `sigma^i dt^j` (0 past the orders).
    #[must_use]
    pub fn at(&self, i: usize, j: usize) -> Z {
        if i > self.s || j > self.e {
            return Z::lift(0.0);
        }
        self.c
            .get(i * (self.e + 1) + j)
            .copied()
            .unwrap_or_else(|| Z::lift(0.0))
    }

    /// Sets the coefficient of `sigma^i dt^j` (ignored past the orders).
    pub fn set(&mut self, i: usize, j: usize, v: Z) {
        if i > self.s || j > self.e {
            return;
        }
        if let Some(x) = self.c.get_mut(i * (self.e + 1) + j) {
            *x = v;
        }
    }

    /// The constant term `c[0]`.
    #[must_use]
    pub fn constant(&self) -> Z {
        self.c.first().copied().unwrap_or_else(|| Z::lift(0.0))
    }

    /// `a + b` (a's orders).
    #[must_use]
    pub fn add(&self, b: &Self) -> Self {
        let mut r = Self::with_order(self.s, self.e, Z::lift(0.0), self.n);
        for ((x, &p), &q) in r.c.iter_mut().zip(self.c.iter()).zip(b.c.iter()) {
            *x = p + q;
        }
        r
    }

    /// `a - b` (a's orders).
    #[must_use]
    pub fn sub(&self, b: &Self) -> Self {
        let mut r = Self::with_order(self.s, self.e, Z::lift(0.0), self.n);
        for ((x, &p), &q) in r.c.iter_mut().zip(self.c.iter()).zip(b.c.iter()) {
            *x = p - q;
        }
        r
    }

    /// `sm_T2Scale`: `a * d`.
    #[must_use]
    pub fn scale(&self, d: Z) -> Self {
        let mut r = Self::with_order(self.s, self.e, Z::lift(0.0), self.n);
        for (x, &p) in r.c.iter_mut().zip(self.c.iter()) {
            *x = p * d;
        }
        r
    }

    /// `a * b`, truncated at a's orders and its total order.
    #[must_use]
    pub fn mul(&self, b: &Self) -> Self {
        let mut r = Self::with_order(self.s, self.e, Z::lift(0.0), self.n);
        if b.s >= self.s && b.e >= self.e {
            // b holds every coefficient the product reads: the same sums, term by term in the
            // same order, read straight from the two arrays
            let (wa, wb) = (self.e + 1, b.e + 1);
            let zero = Z::lift(0.0);
            let a_at = |i: usize, j: usize| self.c.get(i * wa + j).copied().unwrap_or(zero);
            let b_at = |i: usize, j: usize| b.c.get(i * wb + j).copied().unwrap_or(zero);
            for i in 0..=self.s {
                let mut j = 0;
                while j <= self.e && i + j <= self.n {
                    let mut d = zero;
                    for i1 in 0..=i {
                        for j1 in 0..=j {
                            d = d + a_at(i1, j1) * b_at(i - i1, j - j1);
                        }
                    }
                    if let Some(x) = r.c.get_mut(i * wa + j) {
                        *x = d;
                    }
                    j += 1;
                }
            }
            return r;
        }
        for i in 0..=self.s {
            let mut j = 0;
            while j <= self.e && i + j <= self.n {
                let mut d = Z::lift(0.0);
                for i1 in 0..=i {
                    for j1 in 0..=j {
                        d = d + self.at(i1, j1) * b.at(i - i1, j - j1);
                    }
                }
                r.set(i, j, d);
                j += 1;
            }
        }
        r
    }
}

/// `sm_T2Pow`: `x^p` for a series whose constant term is positive: `x0^p (1 + z)^p`,
/// `z = x / x0 - 1`, summed as the binomial series in z, which has no constant term (so
/// its total order's terms are all there are).
///
/// # Errors
///
/// `SM_ERR` where the constant term is not positive and finite ("its section
/// degenerates at this point (a weight or a length is zero)").
pub fn t2_pow<Z: T2Scalar>(x: &T2Of<Z>, p: f64) -> Result<T2Of<Z>> {
    let x0 = x.constant();
    if !x0.positive_finite() {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionDegenerate(SectionDegeneracy::WeightOrLengthZero),
        ));
    }
    let mut z = x.scale(Z::lift(1.0) / x0);
    z.set(0, 0, Z::lift(0.0));
    let mut pow = T2Of::with_order(x.s, x.e, Z::lift(1.0), x.n);
    let mut sum = T2Of::with_order(x.s, x.e, Z::lift(1.0), x.n);
    let mut binom = Z::lift(1.0);
    for m in 1..=x.n {
        binom = binom * (Z::lift(p - (m - 1) as f64) / Z::lift(m as f64));
        pow = pow.mul(&z);
        sum = sum.add(&pow.scale(binom));
    }
    Ok(sum.scale(x0.pow_of(p)))
}

/// `sm_TVT`: a vector of three [`T2Of`]s.
#[derive(Clone, Debug, PartialEq)]
pub struct TvOf<Z> {
    /// The x, y and z series.
    pub a: [T2Of<Z>; 3],
}

/// `sm_TV`: [`TvOf`] in doubles.
pub type Tv = TvOf<f64>;

impl<Z: Ring> TvOf<Z> {
    /// `sm_TVZeroOf`: zero, of orders `(s, e)`.
    #[must_use]
    pub fn zero(s: usize, e: usize) -> Self {
        Self::zero_with_order(s, e, s + e)
    }

    /// Zero, of orders `(s, e)` kept to total order `n`.
    #[must_use]
    pub fn zero_with_order(s: usize, e: usize, n: usize) -> Self {
        let z = || T2Of::with_order(s, e, Z::lift(0.0), n);
        Self { a: [z(), z(), z()] }
    }

    /// `p + q`.
    #[must_use]
    pub fn add(&self, q: &Self) -> Self {
        let [a0, a1, a2] = &self.a;
        let [b0, b1, b2] = &q.a;
        Self {
            a: [a0.add(b0), a1.add(b1), a2.add(b2)],
        }
    }

    /// `p - q`.
    #[must_use]
    pub fn sub(&self, q: &Self) -> Self {
        let [a0, a1, a2] = &self.a;
        let [b0, b1, b2] = &q.a;
        Self {
            a: [a0.sub(b0), a1.sub(b1), a2.sub(b2)],
        }
    }

    /// `p * s`, s a series.
    #[must_use]
    pub fn times(&self, s: &T2Of<Z>) -> Self {
        let [a0, a1, a2] = &self.a;
        Self {
            a: [a0.mul(s), a1.mul(s), a2.mul(s)],
        }
    }

    /// `p * d` (`sm_TVScale`).
    #[must_use]
    pub fn scale(&self, d: Z) -> Self {
        let [a0, a1, a2] = &self.a;
        Self {
            a: [a0.scale(d), a1.scale(d), a2.scale(d)],
        }
    }
}

/// `sm_TVDot`: `p.a[0] q.a[0] + p.a[1] q.a[1] + p.a[2] q.a[2]`.
#[must_use]
pub fn tv_dot<Z: Ring>(p: &TvOf<Z>, q: &TvOf<Z>) -> T2Of<Z> {
    let [a0, a1, a2] = &p.a;
    let [b0, b1, b2] = &q.a;
    a0.mul(b0).add(&a1.mul(b1)).add(&a2.mul(b2))
}

/// `sm_TVOf`: a station's series in sigma (its `eps^k` coefficients), up to `s`, as a
/// [`Tv`] of orders `(s, e)`.
#[must_use]
pub fn tv_of(v: &VSer<f64>, k: usize, s: usize, e: usize) -> Tv {
    let mut r = Tv::zero(s, e);
    for (rc, vc) in r.a.iter_mut().zip(&v.a) {
        let mut i = 0;
        while i <= s && i <= MAX_S {
            rc.set(i, 0, vc.at(i, k));
            i += 1;
        }
    }
    r
}

/// `sm_BernTaylor`: `p^(j)(t0) / j!`, `j <= lj`, of the polynomial of Bernstein
/// coefficients `b`.
#[must_use]
pub fn bern_taylor(b: &[f64], t0: f64, lj: usize) -> Vec<f64> {
    let mut out = vec![0.0; lj + 1];
    let mut d: Bern = b.to_vec();
    let mut fact = 1.0_f64;
    let mut j_fact = 1.0_f64;
    let mut j = 0;
    while j <= lj && !d.is_empty() {
        if j > 0 {
            j_fact *= j as f64;
        }
        // de Casteljau at t0
        let mut w = d.clone();
        for r in 1..w.len() {
            for q in 0..(w.len() - r) {
                let (Some(&a), Some(&c)) = (w.get(q), w.get(q + 1)) else {
                    continue;
                };
                if let Some(x) = w.get_mut(q) {
                    *x = (1.0 - t0) * a + t0 * c;
                }
            }
        }
        if let (Some(o), Some(&w0)) = (out.get_mut(j), w.first()) {
            *o = fact * w0 / j_fact;
        }
        // the derivative's coefficients: deg (b_{q+1} - b_q)
        let deg = (d.len() - 1) as f64;
        let next: Bern = d
            .windows(2)
            .map(|p| match p {
                [a, b] => b - a,
                _ => 0.0,
            })
            .collect();
        fact *= deg;
        d = next;
        j += 1;
    }
    out
}

/// `SM_STATION_MEMO`: the stations the memo keeps, 64 where SMLib keeps 4. The points a
/// boolean traces, a quadrature integrates and a box searches along a G2 round come back to a
/// station after more than four others, and a miss costs a solve (about 50 us). A hit is what
/// a fresh solve gives (the key is the definition's identity, s and the truncation), so the
/// size changes no result; a station is kilobytes, and the lookup's scan is small beside a
/// solve.
pub const STATION_MEMO: usize = 64;

/// `sm_StationMemo`: one kept station.
#[derive(Clone, Debug, Default)]
pub struct MemoSlot {
    /// `lSerial`: the definition's identity (held while the station is kept).
    pub identity: Option<Arc<DefinitionIdentity>>,
    /// `dS`.
    pub s: f64,
    /// `ts`, `te`: the truncation it was solved to.
    pub ts: usize,
    pub te: usize,
    /// `bBefore` (c5b6bb7): the station's partials on the side before s.
    pub before: bool,
    /// `bSided`: and they differ from the side after it (s is one of the definition's
    /// stations).
    pub sided: bool,
    /// `sStation`, shared with the evaluations that take it (not copied: a station is
    /// kilobytes).
    pub station: Option<Arc<GnStation>>,
    /// `bW`, `sW`: the station's equal area thumbweight series, once resolved, kept as the
    /// section's form at it (the fork keeps the series and builds the form again at every
    /// point of a row; the form is a pure function of the order and the series, so a kept
    /// form is the form a new build gives).
    pub form: Option<Arc<GnSectionFormT<Tay<f64>>>>,
}

/// The stations the definitions on a kernel solved last (`t_asMemo`, `t_lMemoNext`): an
/// evaluation at the same s (another t) takes its station from here. Keyed by the
/// definition's identity, held while the station is kept, so a station is never another
/// definition's.
#[derive(Clone, Debug, Default)]
pub struct StationMemo {
    /// The slots filled so far, at most [`STATION_MEMO`] (the fork's empty slots never
    /// match: they hold no identity). On the heap: a station is kilobytes.
    pub slots: Vec<MemoSlot>,
    pub next: usize,
}

/// `smos_Max(a, b)`: `(a > b) ? a : b`.
#[inline]
pub fn smax(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}
