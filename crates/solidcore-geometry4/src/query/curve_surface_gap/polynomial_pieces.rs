// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A proved bound on how far the surface's image of a UV curve runs from a curve
//! (`sup_s dist(S(W(s)), C)`), from the exact polynomials of each piece (not upstream).
//!
//! For any map `φ` of the UV curve's parameter to the curve's, `dist(S(W(s)), C) ≤
//! |C(φ(s)) − S(W(s))|`; [`trim_distance_bound`] bounds the right side with `φ` affine on
//! each piece (`C(φ(t))` is then a polynomial in `t` on a piece inside one knot span of
//! `C`, its Taylor coefficients those of `C` scaled by powers of `φ'`), and below `C` stands
//! for `C ∘ φ`.
//!
//! On a piece `[a, b]` inside one knot span of the curve `C` and one of the UV curve `W`, and
//! with `W`'s values over the piece inside one knot cell of the surface's net `S`, all three
//! are polynomials in homogeneous form: `C = Cn / Cw`, `W = (Wu, Wv) / Ww`, and the cell's
//! `S = Sn / Sw`, of degrees `p` in u and `q` in v. With `U = Wu − u0 Ww`, `V = Wv − v0 Ww`
//! (any `(u0, v0)`), the cell's Taylor expansion about `(u0, v0)` is finite, so
//!
//! `S(W) = H / Hw`, `H = Σ_{a ≤ p, b ≤ q} S_ab U^a V^b Ww^(p+q−a−b)`
//!
//! (`S_ab` the cell's homogeneous partials at `(u0, v0)` over `a! b!`), and
//!
//! `C − S(W) = (Cn Hw − H Cw) / (Cw Hw) = N / D`,
//!
//! a quotient of two polynomials in `δ = t − m` (`m` the piece's middle), each a finite sum
//! `Σ c_j δ^j`. Over `|δ| ≤ ρ` (`ρ` at least half the piece), `|N| ≤ Σ |c_j| ρ^j` per
//! coordinate and `D ≥ d_0 − Σ_{j ≥ 1} |d_j| ρ^j`; where that is positive, `|N| / D` bounds
//! the gap over the piece. Every coefficient is enclosed in outward-rounded interval
//! arithmetic from the stored control points, weights and knots, so the bound holds for the
//! exact curves. Because `N` is formed before it is bounded, the near cancellation of `C`
//! and `S(W)` happens in its coefficients: a trim made from its edge is bounded at its true,
//! tiny gap on a piece as long as a knot span, where the second-order enclosure of
//! [`super::certified_gap`] (`h² / 8 sup |g''|`, each of `C''` and `(S∘W)''` hulled apart)
//! shrinks only with the cube of the piece.
//!
//! Where `W`'s values over a piece reach into several cells, the gap at each `t` is that of
//! the cell holding `W(t)`, so the largest of the cells' bounds (each cell's polynomial
//! taken over the whole piece) bounds it. Past the net's end (a box a ulp out on a seam or
//! boundary) the end cell's polynomial is continued, plus the slack `NetSurface::partials`
//! adds there, as [`super::piece_bound`] does. A piece whose values reach into more than
//! [`MAX_CELLS`] cells, run too far past the net, or whose `D` is not proved positive is
//! bisected.
//!
//! | Rust                      | Upstream |
//! |---------------------------|----------|
//! | [`trim_distance_bound`]   | none     |
//!
//! Deviations: none (new code). The bisection is bounded by `MAX_PIECES` and `MAX_DEPTH`
//! of [`super`], and polls cancellation at every piece.

use super::CLOSE_ABSOLUTE;
use super::CLOSE_RELATIVE;
use super::MAX_DEPTH;
use super::MAX_PIECES;
use super::OP;
use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{ders_basis_into, knot, span, Nurbs, MAX_STACK_DEG};
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::Result;

/// The most knot cells of the surface one piece's UV values may reach into before the piece
/// is bisected instead.
pub const MAX_CELLS: usize = 4;

/// Maximum polynomial length kept inline on the stack in [`Poly`] (degree <= 15).
const POLY_INLINE: usize = 16;

/// A polynomial in `δ`, its coefficients enclosed (`c[j]` of `δ^j`), stored inline on the
/// stack up to [`POLY_INLINE`] terms and spilling to a `Vec<Ivl>` only above that.
#[derive(Clone, Debug)]
#[allow(clippy::large_enum_variant)]
pub enum Poly {
    Inline { len: u8, data: [Ivl; POLY_INLINE] },
    Heap(Vec<Ivl>),
}

impl Poly {
    /// An empty (zero) polynomial.
    pub fn new() -> Self {
        Self::Inline {
            len: 0,
            data: [zero(); POLY_INLINE],
        }
    }

    /// A polynomial of `n` zero coefficients.
    pub fn zeros(n: usize) -> Self {
        if n <= POLY_INLINE {
            Self::Inline {
                len: n as u8,
                data: [zero(); POLY_INLINE],
            }
        } else {
            Self::Heap(vec![zero(); n])
        }
    }

    /// Copies `slice` into a [`Poly`].
    pub fn from_slice(slice: &[Ivl]) -> Self {
        if slice.len() <= POLY_INLINE {
            let mut data = [zero(); POLY_INLINE];
            for (dst, &src) in data.iter_mut().zip(slice) {
                *dst = src;
            }
            Self::Inline {
                len: slice.len() as u8,
                data,
            }
        } else {
            Self::Heap(slice.to_vec())
        }
    }

    /// Resizes the polynomial to `new_len`, filling new high-degree terms with `val`.
    pub(super) fn resize(&mut self, new_len: usize, val: Ivl) {
        match self {
            Self::Inline { len, data } if new_len <= POLY_INLINE => {
                let old = usize::from(*len);
                if new_len > old {
                    if let Some(fill) = data.get_mut(old..new_len) {
                        fill.fill(val);
                    }
                }
                *len = new_len as u8;
            }
            Self::Inline { len, data } => {
                let old = usize::from(*len);
                let mut v = data.get(..old).unwrap_or(&[]).to_vec();
                v.resize(new_len, val);
                *self = Self::Heap(v);
            }
            Self::Heap(v) => v.resize(new_len, val),
        }
    }

    /// Resets the polynomial length to 0 while keeping any heap allocation.
    pub fn clear(&mut self) {
        match self {
            Self::Inline { len, .. } => *len = 0,
            Self::Heap(v) => v.clear(),
        }
    }
}

impl Default for Poly {
    fn default() -> Self {
        Self::new()
    }
}

impl core::ops::Deref for Poly {
    type Target = [Ivl];

    fn deref(&self) -> &[Ivl] {
        match self {
            Self::Inline { len, data } => data.get(..usize::from(*len)).unwrap_or(&[]),
            Self::Heap(v) => v.as_slice(),
        }
    }
}

impl core::ops::DerefMut for Poly {
    fn deref_mut(&mut self) -> &mut [Ivl] {
        match self {
            Self::Inline { len, data } => data.get_mut(..usize::from(*len)).unwrap_or(&mut []),
            Self::Heap(v) => v.as_mut_slice(),
        }
    }
}

/// Evaluates `ders_basis_into` into a stack buffer for `p <= MAX_STACK_DEG && d <= MAX_STACK_DEG`
/// (zero heap allocations) and passes `(flat_slice, stride = p + 1)` to `visit`.
pub fn with_ders_basis<T: crate::blend::fillet_section::series::GnScalar, R>(
    u: &[f64],
    k: usize,
    p: usize,
    x: T,
    d: usize,
    visit: impl FnOnce(&[T], usize) -> R,
) -> R {
    let stride = p + 1;
    if p <= 3 && d <= 3 {
        let mut buf = [T::of(0.0); 16];
        ders_basis_into(u, k, p, x, d, &mut buf);
        return visit(&buf, stride);
    }
    if p <= MAX_STACK_DEG && d <= MAX_STACK_DEG {
        const DIM: usize = MAX_STACK_DEG + 1;
        let mut buf = [T::of(0.0); DIM * DIM];
        ders_basis_into(u, k, p, x, d, &mut buf);
        return visit(&buf, stride);
    }
    let mut buf = vec![T::of(0.0); (d + 1) * stride];
    ders_basis_into(u, k, p, x, d, &mut buf);
    visit(&buf, stride)
}

pub fn zero() -> Ivl {
    Ivl::from(0.0)
}

/// `a b`.
pub fn mul(a: &[Ivl], b: &[Ivl]) -> Poly {
    let mut out = Poly::zeros((a.len() + b.len()).saturating_sub(1));
    let z = zero();
    for (i, &x) in a.iter().enumerate() {
        let x_zero = x == z;
        for (j, &y) in b.iter().enumerate() {
            if (x_zero && y.is_finite()) || (y == z && x.is_finite()) {
                continue;
            }
            let prod = x * y;
            if let Some(o) = out.get_mut(i + j) {
                *o = if *o == z && prod.is_finite() {
                    prod
                } else {
                    *o + prod
                };
            }
        }
    }
    out
}

/// `a²`, using symmetry (`n(n+1)/2` products instead of `n²`) and tight diagonal squaring.
pub fn square_poly(a: &[Ivl]) -> Poly {
    let mut out = Poly::zeros(a.len().saturating_mul(2).saturating_sub(1));
    let z = zero();
    for (i, &x) in a.iter().enumerate() {
        let x_zero = x == z;
        if !x_zero {
            let sq = x.square();
            if let Some(o) = out.get_mut(2 * i) {
                *o = if *o == z && sq.is_finite() {
                    sq
                } else {
                    *o + sq
                };
            }
        }
        for (j, &y) in a.iter().enumerate().skip(i + 1) {
            if (x_zero && y.is_finite()) || (y == z && x.is_finite()) {
                continue;
            }
            let p = x * y;
            let two_p = p + p;
            if let Some(o) = out.get_mut(i + j) {
                *o = if *o == z && two_p.is_finite() {
                    two_p
                } else {
                    *o + two_p
                };
            }
        }
    }
    out
}

/// `acc += s a`.
pub fn add_scaled(acc: &mut Poly, a: &[Ivl], s: Ivl) {
    let z = zero();
    if s == z && a.iter().all(|x| x.is_finite()) {
        return;
    }
    if acc.len() < a.len() {
        acc.resize(a.len(), z);
    }
    if s == Ivl::from(1.0) {
        for (o, &x) in acc.iter_mut().zip(a) {
            if x == z && o.is_finite() {
                continue;
            }
            *o = if *o == z && x.is_finite() { x } else { *o + x };
        }
        return;
    }
    if s == Ivl::from(-1.0) {
        for (o, &x) in acc.iter_mut().zip(a) {
            if x == z && o.is_finite() {
                continue;
            }
            let neg = if x.is_finite() {
                Ivl::new(-x.hi, -x.lo)
            } else {
                Ivl::whole()
            };
            *o = if *o == z && neg.is_finite() {
                neg
            } else {
                *o + neg
            };
        }
        return;
    }
    for (o, &x) in acc.iter_mut().zip(a) {
        if x == z && s.is_finite() && o.is_finite() {
            continue;
        }
        let prod = x * s;
        *o = if *o == z && prod.is_finite() {
            prod
        } else {
            *o + prod
        };
    }
}

/// `a − b`.
fn sub(a: &[Ivl], b: &[Ivl]) -> Poly {
    let mut out = Poly::from_slice(a);
    add_scaled(&mut out, b, Ivl::from(-1.0));
    out
}

/// `Σ_{j ≥ from} |c_j| ρ^j`, rounded up (not finite for an unbounded coefficient).
pub fn magnitude(c: &[Ivl], rho: f64, from: usize) -> f64 {
    let r = Ivl::from(rho);
    let mut power = Ivl::from(1.0);
    let mut sum = zero();
    for (j, &x) in c.iter().enumerate() {
        if j >= from {
            sum = sum + Ivl::from(x.mag()) * power;
        }
        power = power * r;
    }
    if sum.is_finite() {
        sum.hi
    } else {
        f64::INFINITY
    }
}

/// `c`'s constant coefficient (its value at `δ = 0`), enclosed.
fn head(c: &[Ivl]) -> Ivl {
    c.first().copied().unwrap_or_else(zero)
}

/// The values of `c` over `|δ| ≤ ρ`, enclosed.
pub fn range(c: &[Ivl], rho: f64) -> Ivl {
    let rest = magnitude(c, rho, 1);
    head(c) + Ivl::new(-rest, rest)
}

/// The values of the quotient `x / w` over `|δ| ≤ ρ`, enclosed; not finite where `w` is not
/// proved positive (or negative) there.
///
/// Two enclosures both hold, and the result is their intersection: the plain quotient
/// `range(x) / range(w)`, and the centred form `x0 + range(x − x0 w) / range(w)` (`x0` any
/// number, here the quotient's value at `δ = 0`). The plain one's width is first order in `ρ`
/// through `w'` even where the quotient itself is stationary (`x / w` constant, or tangent to
/// a knot line or the net's end); the centred one's numerator has the coefficients of
/// `w (x / w − x0)`, so its first-order width is that of the quotient's own derivative. A
/// trim running along a knot line or ending tangent to the net's end (`ss_plane_sph1.smp`'s
/// sphere sheet) then stays on its side of it on all but the pieces next to the tangency,
/// instead of reaching across it (into another cell, or past the end with the
/// continuation's first-order slack) on every piece within `√ρ` of it. The box is never
/// wider than the plain quotient's; its midpoint is also the cells' expansion centre, so a
/// piece's bound can shift by rounding either way.
pub fn quotient_range(x: &[Ivl], w: &[Ivl], rho: f64) -> Ivl {
    let den = range(w, rho);
    let plain = range(x, rho) / den;
    let x0 = (head(x) / head(w)).mid();
    if !x0.is_finite() {
        return plain;
    }
    let centred = Ivl::from(x0) + range(&sub(x, &mul(&[Ivl::from(x0)], w)), rho) / den;
    // (each holds the true values, so they meet; an overflow that inverts them fails
    // `is_finite` downstream)
    Ivl::new(plain.lo.max(centred.lo), plain.hi.min(centred.hi))
}

/// `c(x)`, enclosed (Horner).
pub fn at(c: &[Ivl], x: Ivl) -> Ivl {
    c.iter().rev().fold(zero(), |acc, &cj| acc * x + cj)
}

/// `c(x + s)`'s coefficients, enclosed (repeated synthetic division).
pub fn shifted(c: &[Ivl], s: f64) -> Poly {
    let s = Ivl::from(s);
    let mut c = Poly::from_slice(c);
    let n = c.len();
    for k in 0..n.saturating_sub(1) {
        for j in (k..n - 1).rev() {
            let next = c.get(j + 1).copied().unwrap_or_else(zero);
            if let Some(cj) = c.get_mut(j) {
                *cj = *cj + s * next;
            }
        }
    }
    c
}

/// The `δ` in `[lo, hi]` where `num(δ) / den(δ)`, both of degree at most 1 and `den`
/// positive there, may lie in `[ka, kb]` (`ka` past the net's start and `kb` past its end
/// are `None`, no bound), enclosed: `None` where no `δ` does. A coefficient enclosure that
/// cannot decide a side leaves that side whole.
pub fn linear_preimage(
    num: &[Ivl],
    den: &[Ivl],
    ka: Option<f64>,
    kb: Option<f64>,
    [mut lo, mut hi]: [f64; 2],
) -> Option<[f64; 2]> {
    let coef = |c: &[Ivl], j: usize| c.get(j).copied().unwrap_or_else(zero);
    // `f(δ) = f0 + f1 δ >= 0`, an affine side
    let mut side = |f0: Ivl, f1: Ivl| {
        let root = (Ivl::from(0.0) - f0) / f1;
        if f1.lo > 0.0 && root.is_finite() {
            lo = lo.max(root.lo);
        } else if f1.hi < 0.0 && root.is_finite() {
            hi = hi.min(root.hi);
        } else if f1.lo == 0.0 && f1.hi == 0.0 && f0.hi < 0.0 {
            hi = f64::NEG_INFINITY;
        }
    };
    // u >= ka: num − ka den >= 0; u <= kb: kb den − num >= 0 (den > 0)
    if let Some(k) = ka {
        let k = Ivl::from(k);
        side(
            coef(num, 0) - k * coef(den, 0),
            coef(num, 1) - k * coef(den, 1),
        );
    }
    if let Some(k) = kb {
        let k = Ivl::from(k);
        side(
            k * coef(den, 0) - coef(num, 0),
            k * coef(den, 1) - coef(num, 1),
        );
    }
    (lo <= hi).then_some([lo, hi])
}

/// `1 / j!` enclosed.
pub fn inverse_factorial(j: usize) -> Ivl {
    let mut f = Ivl::from(1.0);
    for i in 2..=j {
        f = f * Ivl::from(i as f64);
    }
    Ivl::from(1.0) / f
}

/// The homogeneous Taylor coefficients `(x w, y w, z w, w)` about `m` of the polynomial of
/// knot span `k` of `cn` (exact: the span's polynomial has degree `cn.p`).
pub fn curve_taylor(cn: &NurbsCurve, k: usize, m: f64) -> [Poly; 4] {
    let p = cn.p;
    with_ders_basis(&cn.u, k, p, Ivl::from(m), p, |ders, stride| {
        curve_taylor_with_ders(cn, k, ders, stride)
    })
}

/// [`curve_taylor`] reusing a precomputed `ders_basis_into` table (`ders`, `stride = p + 1`)
/// for span `k` of `cn`.
pub fn curve_taylor_with_ders(
    cn: &NurbsCurve,
    k: usize,
    ders: &[Ivl],
    stride: usize,
) -> [Poly; 4] {
    let p = cn.p;
    let z = zero();
    let mut out: [Poly; 4] = std::array::from_fn(|_| Poly::zeros(p + 1));
    for j in 0..=p {
        let scale = (j > 1).then(|| inverse_factorial(j));
        let row = j * stride;
        for i in 0..=p {
            let n = ders.get(row + i).copied().unwrap_or(z);
            let base = (k + i).checked_sub(p).map(|c| 4 * c);
            for (comp, o) in out.iter_mut().enumerate() {
                let w = base
                    .and_then(|b| cn.pw.get(b + comp))
                    .copied()
                    .unwrap_or(f64::NAN);
                if w == 0.0 && n.is_finite() {
                    continue;
                }
                let term = match scale {
                    Some(f) => n * Ivl::from(w) * f,
                    None => n * Ivl::from(w),
                };
                if let Some(c) = o.get_mut(j) {
                    *c = if *c == z && term.is_finite() {
                        term
                    } else {
                        *c + term
                    };
                }
            }
        }
    }
    out
}

/// The non-empty knot spans of `knots` (degree `p`, `n` control points) whose closed span
/// meets `[lo, hi]` clamped to the net's domain (a part past an end is on the end span,
/// continued); `None` for an unordered or not finite `[lo, hi]` or past [`MAX_CELLS`] spans.
pub fn spans_over(knots: &[f64], p: usize, n: usize, lo: f64, hi: f64) -> Option<Vec<usize>> {
    let (d0, d1) = (knot(knots, p as isize), knot(knots, n as isize));
    if !(lo <= hi && lo.is_finite() && hi.is_finite() && d0 < d1) {
        return None;
    }
    let (lo, hi) = (lo.max(d0).min(d1), hi.min(d1).max(d0));
    let mut out = Vec::new();
    // (from the span ending on lo as well: on a knot line both cells are taken, so the bound
    // holds whichever cell the surface is evaluated in there)
    let mut k = span(knots, p, n, lo);
    while k > p && knot(knots, k as isize) >= lo {
        k -= 1;
    }
    while k < n {
        let (a, b) = (knot(knots, k as isize), knot(knots, k as isize + 1));
        if a > hi {
            break;
        }
        if a < b && b >= lo {
            out.push(k);
            if out.len() > MAX_CELLS {
                return None;
            }
        }
        k += 1;
    }
    (!out.is_empty()).then_some(out)
}

/// One cell's `N` (three coordinates) and `D`, as polynomials in `δ`.
pub struct CellQuotient {
    n: [Poly; 3],
    d: Poly,
}

impl CellQuotient {
    /// The gap's bound over `|δ| ≤ ρ`; `None` where `D` is not proved positive.
    fn bound(&self, rho: f64) -> Option<f64> {
        let [x, y, z] = &self.n;
        let m = |c: &[Ivl]| Ivl::from(magnitude(c, rho, 0));
        let (mx, my, mz) = (m(x), m(y), m(z));
        let norm = (mx * mx + my * my + mz * mz).sqrt();
        let d0 = self.d.first().copied().unwrap_or_else(zero);
        let lower = (Ivl::from(d0.lo) - Ivl::from(magnitude(&self.d, rho, 1))).lo;
        // (a NaN lower bound is no bound either)
        if lower.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return None;
        }
        let b = (norm / Ivl::from(lower)).hi;
        b.is_finite().then_some(b)
    }

    /// The gap's bound over `δ` in `[lo, hi]` (the polynomials re-centred there); `None`
    /// where `D` is not proved positive.
    pub fn bound_over(&self, [lo, hi]: [f64; 2]) -> Option<f64> {
        let mid = 0.5 * (lo + hi);
        let rho = (Ivl::from(hi) - Ivl::from(mid))
            .hi
            .max((Ivl::from(mid) - Ivl::from(lo)).hi);
        if mid == 0.0 {
            return self.bound(rho);
        }
        let [x, y, z] = &self.n;
        let moved = Self {
            n: [shifted(x, mid), shifted(y, mid), shifted(z, mid)],
            d: shifted(&self.d, mid),
        };
        moved.bound(rho)
    }

    /// The gap at `δ`, an upper bound; `None` where `D(δ)` is not proved positive.
    pub fn at(&self, x: Ivl) -> Option<f64> {
        let [nx, ny, nz] = &self.n;
        let m = |c: &[Ivl]| Ivl::from(at(c, x).mag());
        let (mx, my, mz) = (m(nx), m(ny), m(nz));
        let norm = (mx * mx + my * my + mz * mz).sqrt();
        let d = at(&self.d, x);
        if d.lo.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return None;
        }
        let b = (norm / d).hi;
        b.is_finite().then_some(b)
    }
}

/// `N` and `D` of the cell `(ku, kv)` of `net`, for the curve's homogeneous Taylor
/// polynomials `c` and the UV curve's `w` (`(u w, v w, ·, w)`), about `(u0, v0)`.
pub fn cell_quotient(
    net: &Nurbs,
    (ku, kv): (usize, usize),
    (u0, v0): (f64, f64),
    c: &[Poly; 4],
    w: &[Poly; 4],
) -> CellQuotient {
    let (p, q) = (net.p, net.q);
    with_ders_basis(&net.u, ku, p, Ivl::from(u0), p, |nu, nu_stride| {
        with_ders_basis(&net.v, kv, q, Ivl::from(v0), q, |nv, nv_stride| {
            let [wu, wv, _, ww] = w;
            let uu = sub(wu, &mul(&[Ivl::from(u0)], ww));
            let vv = sub(wv, &mul(&[Ivl::from(v0)], ww));
            let powers = |base: &[Ivl], top: usize| {
                let mut out: Vec<Poly> = vec![Poly::from_slice(&[Ivl::from(1.0)])];
                for i in 1..=top {
                    let next = out
                        .get(i - 1)
                        .map_or_else(Poly::new, |prev| mul(prev, base));
                    out.push(next);
                }
                out
            };
            let (up, vp, wp) = (powers(&uu, p), powers(&vv, q), powers(ww, p + q));
            let mut h: [Poly; 4] = std::array::from_fn(|_| Poly::new());
            for a in 0..=p {
                let nu_row = a * nu_stride;
                for b in 0..=q {
                    let nv_row = b * nv_stride;
                    let f = inverse_factorial(a) * inverse_factorial(b);
                    let mut s = [zero(); 4];
                    for i in 0..=p {
                        let na = nu.get(nu_row + i).copied().unwrap_or_else(zero);
                        for j in 0..=q {
                            let nb = nv.get(nv_row + j).copied().unwrap_or_else(zero);
                            let li = (ku + i)
                                .checked_sub(p)
                                .zip((kv + j).checked_sub(q))
                                .map(|(ci, cj)| 4 * (ci * net.nv + cj));
                            for (comp, sc) in s.iter_mut().enumerate() {
                                let x = li
                                    .and_then(|l| net.pw.get(l + comp))
                                    .copied()
                                    .unwrap_or(f64::NAN);
                                *sc = *sc + na * nb * Ivl::from(x);
                            }
                        }
                    }
                    let (Some(ua), Some(vb), Some(wc)) =
                        (up.get(a), vp.get(b), wp.get(p + q - a - b))
                    else {
                        continue;
                    };
                    let term = mul(&mul(ua, vb), wc);
                    for (hc, sc) in h.iter_mut().zip(s) {
                        add_scaled(hc, &term, sc * f);
                    }
                }
            }
            let [cx, cy, cz, cw] = c;
            let [hx, hy, hz, hw] = &h;
            let n = [
                sub(&mul(cx, hw), &mul(hx, cw)),
                sub(&mul(cy, hw), &mul(hy, cw)),
                sub(&mul(cz, hw), &mul(hz, cw)),
            ];
            CellQuotient { n, d: mul(cw, hw) }
        })
    })
}

/// The NURBS data of `c` exactly as stored: its homogeneous control points `(x w, y w, z w, w)`
/// taken as they are (a non-rational point's weight `1`, a 2D point's `z` `0`), so the curve
/// enclosed is the curve evaluated. (`NurbsCurve::of` rebuilds them from the Euclidean
/// points, which rounds: a stored `x w = 3` with `w = 10` comes back as `3.0000000000000004`.)
/// `None` when the degree, knots and points do not agree or a weight is not positive.
pub fn stored_nurbs(c: &BSplineCurve) -> Option<NurbsCurve> {
    use crate::nurbs::math::{NOW, NOZ};
    let (knots, mult) = c.knots(None).ok()?;
    let p = c.degree().ok()?;
    let cps = c.control_points().ok()?;
    let n = cps.len();
    let mut u = Vec::new();
    for (&x, &m) in knots.iter().zip(&mult) {
        for _ in 0..m {
            u.push(x);
        }
    }
    if p < 1 || u.len() != n + p + 1 {
        return None;
    }
    let mut pw = Vec::new();
    for cp in cps {
        let w = if cp.w == NOW { 1.0 } else { cp.w };
        let z = if cp.z == NOZ { 0.0 } else { cp.z };
        if !(w > 0.0 && w.is_finite()) {
            return None;
        }
        pw.extend_from_slice(&[cp.x, cp.y, z, w]);
    }
    Some(NurbsCurve { p, n, u, pw })
}

/// An affine map `φ(t) = at + slope (t − m)` of a piece's parameter `t` (`m` its middle) to
/// the curve's, whose values over the piece lie in `[lo, hi]` ([`polynomial_piece`]).
#[derive(Clone, Copy, Debug)]
pub struct Reparam {
    /// `φ(m)`.
    pub at: f64,
    /// `φ'`.
    pub slope: f64,
    /// The least value `φ` may take.
    pub lo: f64,
    /// The greatest value `φ` may take.
    pub hi: f64,
}

/// `C(t)` and `C'(t)` of `cn` (plain floating point, not enclosed: a guess only), or `None`
/// where a weight vanishes.
pub fn point_and_tangent(cn: &NurbsCurve, t: f64) -> Option<([f64; 3], [f64; 3])> {
    let k = span(&cn.u, cn.p, cn.n, t);
    let a = with_ders_basis(&cn.u, k, cn.p, t, 1, |ders, stride| {
        let mut a = [[0.0_f64; 4]; 2];
        for (d, row) in a.iter_mut().enumerate() {
            let d_row = d * stride;
            for i in 0..=cn.p {
                let n = ders.get(d_row + i).copied()?;
                let base = 4 * (k + i).checked_sub(cn.p)?;
                for (comp, x) in row.iter_mut().enumerate() {
                    *x += n * cn.pw.get(base + comp).copied()?;
                }
            }
        }
        Some(a)
    })?;
    let [a0, a1] = a;
    if !(a0[3] != 0.0 && a0[3].is_finite()) {
        return None;
    }
    let point = [a0[0] / a0[3], a0[1] / a0[3], a0[2] / a0[3]];
    let tangent = [
        (a1[0] - point[0] * a1[3]) / a0[3],
        (a1[1] - point[1] * a1[3]) / a0[3],
        (a1[2] - point[2] * a1[3]) / a0[3],
    ];
    Some((point, tangent))
}

/// The parameter in `[lo, hi]` of a point of `cn` near `p`: Gauss–Newton steps from
/// `guess`, clamped, each halved until it brings the point nearer (so a step across a
/// corner, where `C'` is short, cannot carry it to another part of the curve). A guess
/// only, which [`trim_distance_bound`] needs no property of.
pub fn nearest_parameter(cn: &NurbsCurve, p: [f64; 3], guess: f64, [lo, hi]: [f64; 2]) -> f64 {
    let squared = |c: [f64; 3]| {
        let r = [c[0] - p[0], c[1] - p[1], c[2] - p[2]];
        r[0] * r[0] + r[1] * r[1] + r[2] * r[2]
    };
    let mut t = guess.max(lo).min(hi);
    let Some((mut c, mut d)) = point_and_tangent(cn, t) else {
        return t;
    };
    let mut now = squared(c);
    for _ in 0..NEWTON_STEPS {
        let dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        if !(dd > 0.0 && dd.is_finite()) {
            break;
        }
        let r = [c[0] - p[0], c[1] - p[1], c[2] - p[2]];
        let mut step = (d[0] * r[0] + d[1] * r[1] + d[2] * r[2]) / dd;
        let mut moved = None;
        for _ in 0..HALVINGS {
            let next = (t - step).max(lo).min(hi);
            if !next.is_finite() || next == t {
                break;
            }
            if let Some((cn_, dn)) = point_and_tangent(cn, next) {
                let there = squared(cn_);
                if there < now {
                    moved = Some((next, cn_, dn, there));
                    break;
                }
            }
            step *= 0.5;
        }
        let Some((next, cn_, dn, there)) = moved else {
            break;
        };
        (t, c, d, now) = (next, cn_, dn, there);
    }
    t
}

/// The Gauss–Newton steps [`nearest_parameter`] takes at most.
const NEWTON_STEPS: usize = 16;

/// The halvings [`nearest_parameter`] tries a step with before it stops.
const HALVINGS: usize = 30;

/// The parameter `s` in `(a, b)` whose nearest point on `C` is at the knot `x`, as near as
/// a few false-position steps find it (`nearest(s, guess)` gives that point's parameter;
/// `ta < x < tb` are those of `a` and `b`, either way round): a guess only, so a piece cut
/// there has its two lines meet at a point of `C` near `S(W(s))` rather than at the
/// straight line's `s`, where the two parameterisations may be far apart. `None` where
/// `nearest` cannot evaluate the trim.
pub fn knot_preimage(
    nearest: &dyn Fn(f64, f64) -> Result<Option<f64>>,
    (a, ta): (f64, f64),
    (b, tb): (f64, f64),
    x: f64,
) -> Result<Option<f64>> {
    let (mut lo, mut flo) = (a, ta - x);
    let (mut hi, mut fhi) = (b, tb - x);
    let mut s = a + (x - ta) / (tb - ta) * (b - a);
    let mut side = 0_i8;
    for _ in 0..PREIMAGE_STEPS {
        if !(lo < s && s < hi) {
            s = 0.5 * (lo + hi);
        }
        let guess = ta + (s - a) / (b - a) * (tb - ta);
        let Some(t) = nearest(s, guess)? else {
            return Ok(None);
        };
        let f = t - x;
        if f == 0.0 {
            break;
        }
        // (Illinois: the end kept twice running has its value halved)
        if (f < 0.0) == (flo < 0.0) {
            (lo, flo) = (s, f);
            if side == -1 {
                fhi *= 0.5;
            }
            side = -1;
        } else {
            (hi, fhi) = (s, f);
            if side == 1 {
                flo *= 0.5;
            }
            side = 1;
        }
        let next = lo - flo * (hi - lo) / (fhi - flo);
        if !next.is_finite() || next == s {
            break;
        }
        s = next;
    }
    Ok(Some(s))
}

/// The false-position steps [`knot_preimage`] takes at most.
const PREIMAGE_STEPS: usize = 24;

/// The ulps (of its middle) [`trim_distance_bound`] pulls each end of a piece's line in by,
/// so the line's values, enclosed with outward rounding, stay inside the knot span (and the
/// edge interval) its two ends bound.
pub const MARGIN_ULPS: f64 = 16.0;
