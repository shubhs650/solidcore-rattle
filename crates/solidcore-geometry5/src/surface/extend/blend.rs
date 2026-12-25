// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend::blend` has in this crate, besides all that the crates below have under this name.


use super::keeps;
use super::op_err;
use super::Continuity;
use super::Local;
use super::H;
use super::OP;
use super::REL;
use crate::blend::fillet_section::continuation::{
    growth, net_weights, section_degree, section_weight_range,
};
use crate::blend::fillet_section::recertify::net_distance;
use crate::blend::fillet_section::recertify::DefinitionSpan;
use crate::blend::fillet_section::section::{param, param_in, GN_THUMBWEIGHT_EQUAL_AREA};
use crate::blend::fillet_section::station::GnStation;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::surface::side::BoxSide;

/// One span of a definition an extension along its spine runs: the span, the part of it
/// it runs (`[x, y]` of its own parameter in `[0, 1]`, in s's direction) and that part's
/// length in the net's parameter.
#[derive(Clone)]
pub struct Piece {
    pub span: DefinitionSpan,
    pub part: [f64; 2],
    pub length: f64,
}

/// The span an ask along the spine runs (`span`, [`span_of_definition`]'s), or `None` for an
/// ask that does not work, as a weight not positive: a station that does not solve, a foot
/// off its support (`feet`, [`feet_on`]), a span not proved, or a span that failed with an
/// invalid input or a routine's failure ([`SolidError::is_failed_routine`]). Work given up (a
/// cancellation, or a certificate that spent its work budget:
/// [`SolidError::is_unported_or_cancelled`]) is passed on, never another ask.
pub fn span_of_ask(
    span: Result<DefinitionSpan>,
    feet: impl FnOnce(&DefinitionSpan) -> Result<bool>,
) -> Result<Option<DefinitionSpan>> {
    Ok(Some(match span {
        Ok(span) if span.certified.is_finite() && feet(&span)? => span,
        Ok(_) | Err(SolidError::InvalidInput { .. }) => return Ok(None),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(e) if e.is_failed_routine() => return Ok(None),
        Err(e) => return Err(e),
    }))
}

/// The knots after the source's joint for `pieces` from `end` by `e` in all: each part's
/// end at multiplicity 3 (the construction's own joints), the last clamped (4), at exactly
/// `end + e`.
pub fn joints(end: f64, e: f64, pieces: &[Piece]) -> Vec<f64> {
    let mut knots = Vec::new();
    let mut at = end;
    let n = pieces.len();
    for (i, p) in pieces.iter().enumerate() {
        if i + 1 == n {
            knots.extend([end + e; 4]);
        } else {
            at += p.length;
            knots.extend([at; 3]);
        }
    }
    knots
}

/// The cubic Bezier `p` over `[t0, t1]` of its parameter: its blossoms `B(t0^(3-i), t1^i)`.
fn sub_bezier(p: [H; 4], t0: f64, t1: f64) -> [H; 4] {
    let blossom = |u: [f64; 3]| -> H {
        let mut q = p;
        for (level, &t) in u.iter().enumerate() {
            for i in 0..3 - level {
                if let (Some(&a), Some(&b)) = (q.get(i), q.get(i + 1)) {
                    if let Some(x) = q.get_mut(i) {
                        *x = super::lin(1.0 - t, a, t, b);
                    }
                }
            }
        }
        q.first().copied().unwrap_or([f64::NAN; 4])
    };
    [
        blossom([t0, t0, t0]),
        blossom([t0, t0, t1]),
        blossom([t0, t1, t1]),
        blossom([t1, t1, t1]),
    ]
}

/// The extension's rows past the source's joint for `pieces` (outward), each part's rows
/// scaled to the weight of the row before it (the source's joint row for the first), and
/// for each piece its rows against its span's ([`piece_distance`]) with its scale.
#[allow(clippy::type_complexity)]
pub fn pieces_rows(
    source: &Local,
    pieces: &[Piece],
    up: bool,
    t_reversed: bool,
) -> Result<(Vec<Vec<H>>, Vec<(Vec<(Vec<H>, Vec<H>)>, f64)>)> {
    let mut ext: Vec<Vec<H>> = vec![Vec::new(); source.rows.len()];
    let mut out = Vec::new();
    // the row before each piece, across: the source's joint row first
    let mut before: Vec<H> = source
        .rows
        .iter()
        .map(|r| r.last().copied().ok_or_else(op_err))
        .collect::<Result<_>>()?;
    for p in pieces {
        let ld = p.span.ld;
        if source.rows.len() != ld {
            return Err(SolidError::port_invariant(
                OP,
                "the net is not the section's width",
            ));
        }
        // the span's part at across index j, outward from the joint
        let part = |j: usize| -> Result<[H; 4]> {
            let span_j = if t_reversed {
                ld.checked_sub(1)
                    .and_then(|last| last.checked_sub(j))
                    .ok_or_else(op_err)?
            } else {
                j
            };
            let mut c = [[0.0; 4]; 4];
            for (i, ci) in c.iter_mut().enumerate() {
                let at = i
                    .checked_mul(ld)
                    .and_then(|x| x.checked_add(span_j))
                    .ok_or_else(op_err)?;
                let (q, w) = (
                    p.span.homog.get(at).ok_or_else(op_err)?,
                    p.span.weights.get(at).ok_or_else(op_err)?,
                );
                *ci = [q.x, q.y, q.z, *w];
            }
            let mut sub = sub_bezier(c, p.part[0], p.part[1]);
            if !up {
                sub.reverse();
            }
            Ok(sub)
        };
        let (Some(b0), Ok(h0)) = (before.first(), part(0)) else {
            return Err(op_err());
        };
        let scale = b0[3] / h0[0][3];
        let mut rows = Vec::new();
        for (j, (e, bj)) in ext.iter_mut().zip(before.iter_mut()).enumerate() {
            let h = part(j)?;
            let (mut hs, mut bs) = (vec![h[0]], vec![*bj]);
            for x in h.iter().skip(1) {
                let y = x.map(|c| scale * c);
                e.push(y);
                hs.push(*x);
                bs.push(y);
            }
            *bj = *bs.last().ok_or_else(op_err)?;
            rows.push((bs, hs));
        }
        out.push((rows, scale));
    }
    Ok((ext, out))
}

/// `|B - H|` over the piece: `piece[j]` the net's rows along s at across index j (the
/// source's joint row, then the scaled span rows) and the span's own rows (scaled by
/// `scale`, the same surface), as [`net_distance`] bounds two nets.
pub fn piece_distance(piece: &[(Vec<H>, Vec<H>)], scale: f64) -> Result<f64> {
    let hpt = |x: &H| (Vec3::new(x[0], x[1], x[2]), x[3]);
    let len = piece.first().map_or(0, |(b, _)| b.len());
    let b: Vec<Vec<(Vec3, f64)>> = (0..len)
        .map(|i| {
            piece
                .iter()
                .filter_map(|(b, _)| b.get(i))
                .map(hpt)
                .collect()
        })
        .collect();
    let h: Vec<Vec<(Vec3, f64)>> = (0..len)
        .map(|i| {
            piece
                .iter()
                .filter_map(|(_, h)| h.get(i))
                .map(|x| hpt(&x.map(|c| scale * c)))
                .collect()
        })
        .collect();
    net_distance(&b, &h)
}

/// A curve of the definition (its leader, law or a seed) continued to `s_new` past its
/// high end (`up`) or its low end: its end span's polynomial continued
/// ([`Local::natural`]), its own points and knots kept. A curve already reaching `s_new`
/// is itself.
pub fn continued_curve(c: &BSplineCurve, s_new: f64, up: bool) -> Result<BSplineCurve> {
    let (knots, mult) = c.knots(None)?;
    let (Some(&lo), Some(&hi)) = (knots.first(), knots.last()) else {
        return Err(op_err());
    };
    if (up && s_new <= hi) || (!up && s_new >= lo) {
        return Ok(c.clone());
    }
    let p = c.degree()?;
    let cps = c.control_points()?;
    let rational = cps.iter().any(|x| x.w != NOW);
    let mut all = Vec::new();
    for (&k, &m) in knots.iter().zip(&mult) {
        all.extend(std::iter::repeat_n(k, m));
    }
    let row: Vec<H> = cps
        .iter()
        .map(|x| {
            if x.w == NOW {
                [x.x, x.y, x.z, 1.0]
            } else {
                [x.x, x.y, x.z, x.w]
            }
        })
        .collect();
    let mut l = Local {
        rows: vec![row],
        knots: all,
        p,
        rational,
        err: 0.0,
        err_w: 0.0,
        q: 0,
        frame: None,
        across: Vec::new(),
    };
    if !up {
        l.reverse();
    }
    let e = if up { s_new - hi } else { lo - s_new };
    let mut grown = l.natural(e)?;
    if !up {
        grown.reverse();
    }
    let row = grown.rows.into_iter().next().ok_or_else(op_err)?;
    let pw: Vec<CPoint> = row
        .iter()
        .map(|x| CPoint::new(x[0], x[1], x[2], if rational { x[3] } else { NOW }))
        .collect();
    let curve = crate::nurbs::crv_basic::Curve::new(pw, p, grown.knots)?;
    let mut out = BSplineCurve::from_gw_nurb(c.dim(), &curve);
    out.set_out_of_bounds_enabled(true);
    Ok(out)
}

/// Maximum number of cubic spans added past a blend's end station in a single spine extension.
pub const MAX_EXT_SPANS: usize = 32;
