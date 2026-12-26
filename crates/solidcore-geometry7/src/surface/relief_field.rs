// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::relief_field` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::relief_field::*;

use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{det, Vec3};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::offset_field::{Lock, Locks, OffsetField};
use crate::nurbs::srf_basic::Surface;
use crate::nurbs::srf_rebuild::uniform_on;
use crate::surface::cylinder_circle::Cylinder;

/// The field of `height` on `s` with `spans` spans each way ([the module](self)).
fn field(
    k: &Kernel,
    s: &ReliefBase,
    spans: [usize; 2],
    sense: f64,
    height: &dyn Fn(Vec3) -> f64,
) -> Result<OffsetField> {
    let [su, sv] = spans;
    let (fu, fv) = (number(su)?, number(sv)?);
    // the height times the normal at every node of the grid of spans
    let mut at: Vec<Vec<Vec3>> = Vec::new();
    for i in 0..=su {
        k.check_cancelled(OP)?;
        let a = number(i)? / fu;
        at.push(
            (0..=sv)
                .map(|j| {
                    let (p, n) = s.facing(a, number(j)? / fv, sense)?;
                    let h = height(p);
                    if h.is_finite() {
                        Ok(n * h)
                    } else {
                        Err(invalid("a height that is not finite"))
                    }
                })
                .collect::<Result<_>>()?,
        );
    }
    let node = |i: usize, j: usize| {
        at.get(i)
            .and_then(|row| row.get(j))
            .copied()
            .ok_or_else(|| invalid("a node outside the grid"))
    };
    let (rows, cols) = (su + DEGREE, sv + DEGREE);
    let locks = Locks::all(Lock::G2);
    let vectors = (0..rows)
        .map(|i| {
            (0..cols)
                .map(|j| {
                    if locks.holds((i, j), (rows, cols)) {
                        return Ok(Vec3::new(0.0, 0.0, 0.0));
                    }
                    // the point of the net at index i is at node i - 1
                    let across = |j: usize| -> Result<Vec3> {
                        Ok((node(i - 1, j)? * 8.0 - node(i - 2, j)? - node(i, j)?) * (1.0 / 6.0))
                    };
                    Ok((across(j - 1)? * 8.0 - across(j - 2)? - across(j)?) * (1.0 / 6.0))
                })
                .collect::<Result<Vec<_>>>()
        })
        .collect::<Result<Vec<_>>>()?;
    Ok(OffsetField {
        degrees: (DEGREE, DEGREE),
        u_knots: uniform_on(rows, DEGREE, [0.0, 1.0])?,
        v_knots: uniform_on(cols, DEGREE, [0.0, 1.0])?,
        vectors,
    })
}

/// The farthest `f` is from `height` along the normal, at three by three points in each span
/// inside the outer three; stops at the first past `enough`.
fn deviation(
    k: &Kernel,
    s: &ReliefBase,
    f: &OffsetField,
    spans: [usize; 2],
    sense: f64,
    height: &dyn Fn(Vec3) -> f64,
) -> Result<f64> {
    const AT: [f64; 3] = [1.0 / 6.0, 0.5, 5.0 / 6.0];
    let [su, sv] = spans;
    let (fu, fv) = (number(su)?, number(sv)?);
    let mut worst = 0.0_f64;
    for i in DEGREE..su.saturating_sub(DEGREE) {
        k.check_cancelled(OP)?;
        for j in DEGREE..sv.saturating_sub(DEGREE) {
            for ta in AT {
                let wa = weights(ta);
                for tb in AT {
                    let wb = weights(tb);
                    let mut d = Vec3::new(0.0, 0.0, 0.0);
                    for (row, x) in f.vectors.iter().skip(i).zip(wa) {
                        for (v, y) in row.iter().skip(j).zip(wb) {
                            d += *v * (x * y);
                        }
                    }
                    let (p, n) = s.facing((number(i)? + ta) / fu, (number(j)? + tb) / fv, sense)?;
                    let h = height(p);
                    if !h.is_finite() {
                        return Err(invalid("a height that is not finite"));
                    }
                    worst = worst.max((d - n * h).length());
                }
            }
        }
    }
    Ok(worst)
}

/// Whether `raised` turns over anywhere against `s`, looked at the nodes and the middles of its
/// spans.
fn folds(k: &Kernel, s: &ReliefBase, raised: &Surface, spans: [usize; 2]) -> Result<bool> {
    let [su, sv] = [spans[0] * 2, spans[1] * 2];
    let (fu, fv) = (number(su)?, number(sv)?);
    for i in 0..=su {
        k.check_cancelled(OP)?;
        for j in 0..=sv {
            let (a, b) = (number(i)? / fu, number(j)? / fv);
            let (_, n) = s.frame(a, b)?;
            match surface_frame(raised, a, b) {
                Ok((_, m)) if m.dot(n) > 0.0 => {}
                Ok(_) | Err(SolidError::InvalidInput { .. }) => return Ok(true),
                Err(e) => return Err(e),
            }
        }
    }
    Ok(false)
}

/// `s` raised by `height` along its normal, as `fit` asks ([the module](self)). `height` is asked
/// at points of `s` and gives how far each rises, below 0 for one that sinks.
///
/// # Errors
/// `InvalidInput` for a cell or tolerance that is not a positive number, fewer than [`MIN_SPANS`]
/// spans allowed, a height that is not finite, a rational surface or one with no normal at a point (a
/// pole), a cylinder with no polynomial form within `base_tolerance`; `Cancelled` when `k` is cancelled; those of the
/// evaluation.
pub fn relief(
    k: &Kernel,
    s: &ReliefBase,
    fit: &ReliefFit,
    height: &dyn Fn(Vec3) -> f64,
) -> Result<Relief> {
    let positive = |x: f64| x.is_finite() && x > 0.0;
    if !(positive(fit.cell) && positive(fit.tolerance) && positive(fit.base_tolerance)) {
        return Err(invalid(
            "a cell or a tolerance that is not a length above 0",
        ));
    }
    if fit.max_spans < MIN_SPANS {
        return Err(invalid("fewer spans allowed than a relief has"));
    }
    let (_, natural) = s.frame(0.5, 0.5)?;
    let sense = if natural.dot(fit.outward) < 0.0 {
        -1.0
    } else {
        1.0
    };
    let long = s.lengths()?;
    // the spans of this cell each way, none more than allowed, and whether any was cut down
    let of = |cell: f64| {
        let most = number(fit.max_spans)?;
        // a side a whole number of cells long to rounding is that many
        let asked = long.map(|l| (l / cell * (1.0 - 1e-9)).ceil());
        let cut = asked.iter().any(|&n| n > most);
        // at most `max_spans` and at least `MIN_SPANS`: found by counting, not by a cast
        let count = |n: f64| -> Result<usize> {
            let (mut lo, mut hi) = (MIN_SPANS, fit.max_spans);
            while lo < hi {
                let mid = lo + (hi - lo) / 2;
                if number(mid)? >= n {
                    hi = mid;
                } else {
                    lo = mid + 1;
                }
            }
            Ok(lo)
        };
        let [u, v] = asked;
        Ok::<_, SolidError>(([count(u)?, count(v)?], cut))
    };
    let mut cell = fit.cell;
    loop {
        let (spans, cut) = of(cell)?;
        let f = field(k, s, spans, sense, height)?;
        let off = deviation(k, s, &f, spans, sense, height)?;
        if off <= fit.tolerance {
            let base = s.polynomial(spans, fit.base_tolerance)?;
            let raised = f.apply(&base)?;
            if folds(k, s, &raised, spans)? {
                return Ok(Relief::Folds);
            }
            return Ok(Relief::Made {
                base,
                surface: raised,
                spans,
                deviation: off,
            });
        }
        if cut || spans.iter().any(|&n| n >= fit.max_spans) {
            return Ok(Relief::TooFine { deviation: off });
        }
        cell /= 1.5;
    }
}
