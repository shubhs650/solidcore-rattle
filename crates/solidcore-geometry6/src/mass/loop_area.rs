// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::loop_area` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::mass::loop_area::*;

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::knot;
use crate::kernel::Kernel;
use crate::nurbs::curve_enclosure::ders_basis_flat;
use crate::{Result, SolidError};

/// The certified signed area of the closed loop of `curves` (each `(curve, forwards)`) and
/// the straight segments joining each curve's end to the next one's start, and its sign
/// (see the module). A loop the kernel certified before is answered from its memo
/// ([`LoopAreaMemo`]), to the bit as certifying it again.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for no curves or a curve with no knot span;
/// [`SolidError::Cancelled`] when the kernel's cancel token fires.
pub fn loop_area_sign(k: &Kernel, curves: &[(&NurbsCurve, bool)]) -> Result<LoopAreaSign> {
    if !k.memoize_curve_caches || curves.is_empty() {
        return certify(k, curves);
    }
    let key = memo_key(curves);
    if let Some(&hit) = k.loop_area_memo.borrow().lock().signs.get(&key) {
        return Ok(hit);
    }
    let sign = certify(k, curves)?;
    let shared = k.loop_area_memo.borrow();
    let mut memo = shared.lock();
    if memo.words + key.len() > LOOP_AREA_MEMO_WORDS {
        memo.signs.clear();
        memo.words = 0;
    }
    memo.words += key.len();
    memo.signs.insert(key, sign);
    Ok(sign)
}

/// [`loop_area_sign`] computed: the certificate itself.
fn certify(k: &Kernel, curves: &[(&NurbsCurve, bool)]) -> Result<LoopAreaSign> {
    area_sign(k, curves, &[])
}

/// [`lifted_loop_area_sign`]; [`loop_area_sign`] with no shifts.
pub fn area_sign(
    k: &Kernel,
    curves: &[(&NurbsCurve, bool)],
    shifts: &[(Ivl, Ivl)],
) -> Result<LoopAreaSign> {
    let zero = Ivl::from(0.0);
    let shift = |i: usize| shifts.get(i).copied().unwrap_or((zero, zero));
    if curves.is_empty() {
        return Err(SolidError::invalid_input(OP, "a loop with no curves"));
    }
    // each curve's start and end in the loop's direction
    let mut loop_ends = Vec::new();
    for (i, &(cn, forwards)) in curves.iter().enumerate() {
        let (s, e) = ends(cn)?;
        let (s, e) = (shifted(s, shift(i)), shifted(e, shift(i)));
        loop_ends.push(if forwards { (s, e) } else { (e, s) });
    }
    let x0 = Ivl::from(loop_ends.first().map_or(f64::NAN, |(s, _)| s[0].mid()));
    if x0.lo.is_nan() {
        return Ok(LoopAreaSign::Undecided(LoopArea {
            lo: f64::NEG_INFINITY,
            hi: f64::INFINITY,
            cells: 0,
        }));
    }

    // the closing segments, from each curve's end to the next one's start
    let mut fixed = Ivl::from(0.0);
    for ((_, p), (q, _)) in loop_ends.iter().zip(loop_ends.iter().cycle().skip(1)) {
        fixed = fixed + ((p[0] - x0) + (q[0] - x0)) * (q[1] - p[1]) * Ivl::from(0.5);
    }

    // a loop of lines and conic arcs, each in its control triangle, decides at once
    if let Some(quick) = chords_and_bulges(curves, &shift, x0) {
        let t = fixed + quick;
        let area = LoopArea {
            lo: t.lo,
            hi: t.hi,
            cells: 0,
        };
        if t.lo > 0.0 && t.hi.is_finite() {
            return Ok(LoopAreaSign::Positive(area));
        }
        if t.hi < 0.0 && t.lo.is_finite() {
            return Ok(LoopAreaSign::Negative(area));
        }
    }

    let mut cells: Vec<Cell> = Vec::new();
    let mut alive: Vec<bool> = Vec::new();
    let mut heap: BinaryHeap<(u64, Reverse<usize>)> = BinaryHeap::new();
    let push = |cells: &mut Vec<Cell>,
                alive: &mut Vec<bool>,
                heap: &mut BinaryHeap<(u64, Reverse<usize>)>,
                curve: usize,
                span: usize,
                a: f64,
                b: f64,
                depth: u32|
     -> Result<()> {
        let (cn, forwards) = curves
            .get(curve)
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "a cell of no curve"))?;
        // (x + sx) - x0 = x - (x0 - sx)
        let sx = shift(curve).0;
        let x0 = if sx == zero { x0 } else { x0 - sx };
        let mut enc = piece_integral(cn, span, a, b, x0)?;
        if !forwards {
            enc = Ivl::new(-enc.hi, -enc.lo);
        }
        let w = enc.hi - enc.lo;
        // the widest first; an unbounded or undefined one before every bounded one
        let key = if w >= 0.0 { w } else { f64::INFINITY };
        heap.push((key.to_bits(), Reverse(cells.len())));
        cells.push(Cell {
            curve,
            span,
            a,
            b,
            depth,
            enc,
        });
        alive.push(true);
        Ok(())
    };
    for (ci, &(cn, _)) in curves.iter().enumerate() {
        for (span, a, b) in curve_spans(cn) {
            push(&mut cells, &mut alive, &mut heap, ci, span, a, b, 0)?;
        }
    }

    let total = |cells: &[Cell], alive: &[bool]| {
        let mut sum = fixed;
        for (c, &on) in cells.iter().zip(alive) {
            if on {
                sum = sum + c.enc;
            }
        }
        sum
    };
    loop {
        let t = total(&cells, &alive);
        let area = LoopArea {
            lo: t.lo,
            hi: t.hi,
            cells: cells.len(),
        };
        // written so that a NaN end decides nothing
        if t.lo > 0.0 && t.hi.is_finite() {
            return Ok(LoopAreaSign::Positive(area));
        }
        if t.hi < 0.0 && t.lo.is_finite() {
            return Ok(LoopAreaSign::Negative(area));
        }
        if cells.len() >= CELL_BUDGET {
            return Ok(LoopAreaSign::Undecided(area));
        }
        // cut the widest cell that can be cut
        let cut = loop {
            let Some((_, Reverse(i))) = heap.pop() else {
                break None;
            };
            let Some(c) = cells.get(i).copied() else {
                continue;
            };
            let tm = 0.5 * (c.a + c.b);
            if c.depth < MAX_DEPTH && c.a < tm && tm < c.b {
                break Some((i, c, tm));
            }
        };
        let Some((i, c, tm)) = cut else {
            return Ok(LoopAreaSign::Undecided(area));
        };
        if let Some(on) = alive.get_mut(i) {
            *on = false;
        }
        push(
            &mut cells,
            &mut alive,
            &mut heap,
            c.curve,
            c.span,
            c.a,
            tm,
            c.depth + 1,
        )?;
        push(
            &mut cells,
            &mut alive,
            &mut heap,
            c.curve,
            c.span,
            tm,
            c.b,
            c.depth + 1,
        )?;
        if cells.len() % 64 < 2 {
            k.check_cancelled(OP)?;
        }
    }
}
