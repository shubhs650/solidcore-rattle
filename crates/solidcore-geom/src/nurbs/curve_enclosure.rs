// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::curve_enclosure` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::series::{v_hull, GnScalar, V3, VZ};
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit};
use crate::error::{Result, SolidError};
use crate::geom::nurbs_enclosure::{at1, pw_at, IZ};

/// `crU[i]` of a knot vector by a signed index (NaN outside it: never, for the fork's
/// indices, and a NaN shows in the result if it did).
#[inline]
pub fn knot(u: &[f64], i: isize) -> f64 {
    usize::try_from(i)
        .ok()
        .and_then(|i| u.get(i))
        .copied()
        .unwrap_or(f64::NAN)
}

/// `sm_Span`: the span k (`U[k] <= u < U[k+1]`, `p <= k < n`) of a parameter, the end spans
/// continued past the knots' range.
#[must_use]
pub fn span(u: &[f64], p: usize, n: usize, x: f64) -> usize {
    let mut k = p;
    // Rattle port: a loop over the slice, which has no index to check at each step. `knot` gives a NaN past its end, so
    // that ends the search, too.
    for &next in u.get(p + 1..n.min(u.len())).unwrap_or(&[]) {
        if !(x >= next) {
            break;
        }
        k += 1;
    }
    while k > p && knot(u, k as isize) >= knot(u, k as isize + 1) {
        k -= 1;
    }
    k
}

/// Maximum B-spline degree handled with stack buffers in [`ders_basis_into`].
pub const MAX_STACK_DEG: usize = 8;
pub const MAX_STACK_DIM: usize = MAX_STACK_DEG + 1;

/// Shared B-spline basis-derivative recurrence operating on caller-provided scratch slices
/// (`ndu` of length `(p + 1)^2`, `left`/`right` of length `p + 1`, `a` of length `2 * (p + 1)`).
#[inline]
#[allow(clippy::too_many_arguments)]
fn ders_basis_with_scratch<T: GnScalar>(
    u: &[f64],
    k: usize,
    p: usize,
    x: T,
    d: usize,
    ndu: &mut [T],
    left: &mut [T],
    right: &mut [T],
    a: &mut [T],
    out: &mut [T],
) {
    let stride = p + 1;
    let zero = T::of(0.0);
    let ki = k as isize;
    let at = |s: &[T], idx: usize| s.get(idx).copied().unwrap_or(zero);
    let set = |s: &mut [T], idx: usize, v: T| {
        if let Some(slot) = s.get_mut(idx) {
            *slot = v;
        }
    };
    set(ndu, 0, T::of(1.0));
    for j in 1..=p {
        let ji = j as isize;
        set(left, j, x - T::of(knot(u, ki + 1 - ji)));
        set(right, j, T::of(knot(u, ki + ji)) - x);
        let mut saved = zero;
        for r in 0..j {
            let ri = r as isize;
            // the knots are exact: their difference is rounded in T (outward for an
            // interval), never as a double first (#2559)
            let denom = T::of(knot(u, ki + ri + 1)) - T::of(knot(u, ki + 1 - ji + ri));
            set(ndu, j * stride + r, denom);
            let temp = at(ndu, r * stride + (j - 1)) / denom;
            set(ndu, r * stride + j, saved + at(right, r + 1) * temp);
            saved = at(left, j - r) * temp;
        }
        set(ndu, j * stride + j, saved);
    }
    for j in 0..=p {
        set(out, j, at(ndu, j * stride + p));
    }
    let du = d.min(p);
    for r in 0..=p {
        let (mut s1, mut s2) = (0usize, 1usize);
        set(a, 0, T::of(1.0));
        for kk in 1..=du {
            let mut dd = zero;
            let rk = r as isize - kk as isize;
            let pk = p - kk;
            if r >= kk {
                let rku = rk as usize;
                let v = at(a, s1 * stride) / at(ndu, (pk + 1) * stride + rku);
                set(a, s2 * stride, v);
                dd = v * at(ndu, rku * stride + pk);
            }
            let j1 = if rk >= -1 { 1usize } else { (-rk) as usize };
            let j2 = if (r as isize) - 1 <= pk as isize {
                kk - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                let rkj = (rk + j as isize) as usize;
                let v = (at(a, s1 * stride + j) - at(a, s1 * stride + (j - 1)))
                    / at(ndu, (pk + 1) * stride + rkj);
                set(a, s2 * stride + j, v);
                dd = dd + v * at(ndu, rkj * stride + pk);
            }
            if r <= pk {
                let v = (zero - at(a, s1 * stride + (kk - 1))) / at(ndu, (pk + 1) * stride + r);
                set(a, s2 * stride + kk, v);
                dd = dd + v * at(ndu, r * stride + pk);
            }
            set(out, kk * stride + r, dd);
            core::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut f = p as f64;
    for kk in 1..=du {
        let tf = T::of(f);
        let row = kk * stride;
        for j in 0..=p {
            let v = at(out, row + j) * tf;
            set(out, row + j, v);
        }
        f *= (p - kk) as f64;
    }
}

/// Fast path of [`ders_basis_into`] for `p <= 3` (compact 4-element scratch buffers).
fn ders_basis_into_deg3<T: GnScalar>(u: &[f64], k: usize, p: usize, x: T, d: usize, out: &mut [T]) {
    const DIM: usize = 4;
    let zero = T::of(0.0);
    let mut ndu = [zero; DIM * DIM];
    let mut left = [zero; DIM];
    let mut right = [zero; DIM];
    let mut a = [zero; 2 * DIM];
    ders_basis_with_scratch(u, k, p, x, d, &mut ndu, &mut left, &mut right, &mut a, out);
}

/// Heap-backed fallback of [`ders_basis_into`] for `p > MAX_STACK_DEG`.
pub fn ders_basis_into_heap<T: GnScalar>(u: &[f64], k: usize, p: usize, x: T, d: usize, out: &mut [T]) {
    let stride = p + 1;
    let zero = T::of(0.0);
    let mut ndu = vec![zero; stride * stride];
    let mut left = vec![zero; stride];
    let mut right = vec![zero; stride];
    let mut a = vec![zero; 2 * stride];
    ders_basis_with_scratch(u, k, p, x, d, &mut ndu, &mut left, &mut right, &mut a, out);
}

/// Computes `ders[r * (p + 1) + j]` for `0 <= r <= d`, `0 <= j <= p` into `out` (which must
/// have length at least `(d + 1) * (p + 1)`), using stack buffers for `p <= MAX_STACK_DEG`.
pub fn ders_basis_into<T: GnScalar>(
    u: &[f64],
    k: usize,
    p: usize,
    x: T,
    d: usize,
    out: &mut [T],
) {
    let stride = p + 1;
    let total = (d + 1) * stride;
    let zero = T::of(0.0);
    if let Some(slice) = out.get_mut(..total) {
        slice.fill(zero);
    } else {
        out.fill(zero);
    }
    if p <= 3 {
        ders_basis_into_deg3(u, k, p, x, d, out);
        return;
    }
    if p > MAX_STACK_DEG {
        ders_basis_into_heap(u, k, p, x, d, out);
        return;
    }
    let mut ndu = [zero; MAX_STACK_DIM * MAX_STACK_DIM];
    let mut left = [zero; MAX_STACK_DIM];
    let mut right = [zero; MAX_STACK_DIM];
    let mut a = [zero; 2 * MAX_STACK_DIM];
    ders_basis_with_scratch(u, k, p, x, d, &mut ndu, &mut left, &mut right, &mut a, out);
}
