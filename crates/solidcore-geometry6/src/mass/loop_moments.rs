// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::loop_moments` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::mass::loop_moments::*;

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::blend::fillet_section::certificate::{curve_derivs_over_about, NurbsCurve};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::knot;
use crate::kernel::Kernel;
use crate::Result;

/// The enclosure of the area (and, with `first`, the first moments) of the region `loops`
/// bound, in the coordinates of `plane`, by Taylor models of order `order` (at most
/// [`ORDER`]), refined until `done` holds for it (see the module), by at most
/// `cuts(starting cells)` bisections.
/// `None` when the bisections or [`CELL_BUDGET`] are spent, no cell is left to cut, or the
/// loops are not pieces of their curves (an empty loop, a range out of order, outside its
/// curve's knots or not finite).
///
/// # Errors
///
/// [`crate::SolidError::Cancelled`] when the kernel's cancel token fires; a curve the
/// derivatives refuse.
pub fn enclose_loop_moments(
    k: &Kernel,
    loops: &[Vec<LoopPiece<'_>>],
    plane: CoordinatePlane,
    (first, order): (bool, usize),
    cuts: impl Fn(usize) -> usize,
    done: impl Fn(&LoopMoments) -> bool,
) -> Result<Option<LoopMoments>> {
    let order = if (1..=ORDER).contains(&order) {
        order
    } else {
        ORDER
    };
    let (ix, iy, _) = plane.axes();
    let axes = (ix, iy);
    if loops.is_empty() || loops.iter().any(Vec::is_empty) {
        return Ok(None);
    }
    for piece in loops.iter().flatten() {
        let cn = piece.curve;
        let [lo, hi] = piece.range;
        let (first_knot, last_knot) = (knot(&cn.u, cn.p as isize), knot(&cn.u, cn.n as isize));
        if !(lo.is_finite() && hi.is_finite() && first_knot <= lo && lo < hi && hi <= last_knot) {
            return Ok(None);
        }
    }
    // the point the moments are taken about: the first piece's start
    let Some(start) = loops.first().and_then(|l| l.first()) else {
        return Ok(None);
    };
    let s = if start.forwards {
        start.range[0]
    } else {
        start.range[1]
    };
    let origin = curve_derivs_over_about(start.curve, Ivl::from(s), 0, None, [0.0; 3])?;
    let Some(o) = origin.first() else {
        return Ok(None);
    };
    let about = [o.x.mid(), o.y.mid(), o.z.mid()];
    if !about.iter().all(|v| v.is_finite()) {
        return Ok(None);
    }
    let about_2d = [
        about.get(ix).copied().unwrap_or(f64::NAN),
        about.get(iy).copied().unwrap_or(f64::NAN),
    ];

    // each piece's start and end in the loop's direction, and the closing segments
    let mut fixed = [Ivl::from(0.0); 3];
    let mut size: f64 = 0.0;
    for lp in loops {
        let mut ends = Vec::new();
        for piece in lp {
            let [lo, hi] = piece.range;
            let (Some(a), Some(b)) = (
                point(piece.curve, lo, about, axes)?,
                point(piece.curve, hi, about, axes)?,
            ) else {
                return Ok(None);
            };
            for p in [a, b] {
                size = size.max(p[0].mag()).max(p[1].mag());
            }
            ends.push(if piece.forwards { (a, b) } else { (b, a) });
        }
        for ((_, p), (q, _)) in ends.iter().zip(ends.iter().cycle().skip(1)) {
            for (f, v) in fixed.iter_mut().zip(segment(*p, *q)) {
                *f = *f + v;
            }
        }
    }
    // which cell to cut: the one that most widens what is asked (the moments' widths over
    // the area's, the area's at the loop's size)
    let key = |enc: &[Ivl; 3]| -> f64 {
        let [a, mx, my] = enc;
        if first {
            width(*a) * size + width(*mx) + width(*my)
        } else {
            width(*a)
        }
    };

    let mut cells: Vec<Cell> = Vec::new();
    let mut alive: Vec<bool> = Vec::new();
    let mut heap: BinaryHeap<(u64, Reverse<usize>)> = BinaryHeap::new();
    let push = |cells: &mut Vec<Cell>,
                alive: &mut Vec<bool>,
                heap: &mut BinaryHeap<(u64, Reverse<usize>)>,
                piece: (usize, usize),
                span: usize,
                [a, b]: [f64; 2],
                depth: u32|
     -> Result<bool> {
        let Some(lp) = loops.get(piece.0).and_then(|l| l.get(piece.1)) else {
            return Ok(false);
        };
        let (mut enc, exact) = cell_integrals(lp.curve, span, [a, b], about, axes, (first, order))?;
        if !lp.forwards {
            enc = enc.map(|e| Ivl::new(-e.hi, -e.lo));
        }
        // an exact cell is not a candidate to cut
        if !exact {
            let w = key(&enc);
            heap.push((
                if w >= 0.0 { w } else { f64::INFINITY }.to_bits(),
                Reverse(cells.len()),
            ));
        }
        cells.push(Cell {
            piece,
            span,
            a,
            b,
            depth,
            enc,
        });
        alive.push(true);
        Ok(true)
    };
    for (li, lp) in loops.iter().enumerate() {
        for (pi, piece) in lp.iter().enumerate() {
            let spans = spans_within(piece.curve, piece.range);
            if spans.is_empty() {
                return Ok(None);
            }
            for (span, a, b) in spans {
                push(&mut cells, &mut alive, &mut heap, (li, pi), span, [a, b], 0)?;
            }
        }
    }
    // each bisection adds two cells
    let budget = cells
        .len()
        .saturating_add(cuts(cells.len()).saturating_mul(2))
        .min(CELL_BUDGET);

    loop {
        let mut total = fixed;
        for (c, &on) in cells.iter().zip(&alive) {
            if on {
                for (t, v) in total.iter_mut().zip(c.enc) {
                    *t = *t + v;
                }
            }
        }
        let [area, mx, my] = total;
        let moments = LoopMoments {
            about: about_2d,
            area,
            first: [mx, my],
            cells: cells.len(),
        };
        if total.iter().all(|v| v.is_finite()) && done(&moments) {
            return Ok(Some(moments));
        }
        if cells.len() >= budget {
            return Ok(None);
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
            return Ok(None);
        };
        if let Some(on) = alive.get_mut(i) {
            *on = false;
        }
        for range in [[c.a, tm], [tm, c.b]] {
            push(
                &mut cells,
                &mut alive,
                &mut heap,
                c.piece,
                c.span,
                range,
                c.depth + 1,
            )?;
        }
        if cells.len() % 64 < 2 {
            k.check_cancelled(OP)?;
        }
    }
}

/// The sign of the signed area of the region `loops` bound, in the coordinates of `plane`:
/// `Some(true)` above `floor`, `Some(false)` below `-floor`, once its enclosure lies there
/// (`floor` 0: once it excludes 0); `None` when it does not within `cuts(starting cells)`
/// bisections ([`enclose_loop_moments`]; [`sign_cuts`] for a caller with a quicker way,
/// `|_| CELL_BUDGET` for one without), as for an area within `floor` of 0.
///
/// # Errors
///
/// As [`enclose_loop_moments`].
pub fn projected_area_sign(
    k: &Kernel,
    loops: &[Vec<LoopPiece<'_>>],
    plane: CoordinatePlane,
    floor: f64,
    cuts: impl Fn(usize) -> usize,
) -> Result<Option<bool>> {
    let decided = enclose_loop_moments(k, loops, plane, (false, SIGN_ORDER), cuts, |m| {
        m.area.lo > floor || m.area.hi < -floor
    })?;
    Ok(decided.map(|m| m.area.lo > 0.0))
}
