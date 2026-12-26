// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box::rows` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::rows::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_section::definition_box::rows::*;

use core::array::from_fn;

use super::super::certificate::{
    arc_rows, centred_tm_n, crosses_a_knot, gn_enclose_over_using, gn_wedge_cos_over,
    partials_hull, touch_offset, ArcRows, Enclosure, NurbsCurve, SpanAt,
};
use super::super::form::{binom, gn_form_t, GnSectionForm};
use super::super::interval::{cmax, cmin, Ivl};
use super::super::series::{GnScalar, VSer, MAX_S, V3};
use super::super::station::{knot, span, Nurbs, Partials};
use super::super::tay::{Tay, TayN, TayScalar, TAY};
use super::super::taylor_model::TmN;
use super::{
    bern_range_over, bern_taylor_ivl_over, bern_taylor_over, box_st, def_piece_at,
    definition_partials_naive, equal_area_w, leader_parts, partials_on, DefPiece, GnDefFace, OP,
};
use crate::error::blend::BlendFailure;
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;

/// A round read by its rows: its definition and, by the net's piece along s, the leaves
/// once built.
#[derive(Clone, Debug)]
pub struct RowFace<'a> {
    /// The definition.
    def: GnDefFace<'a>,
    /// By the net's piece along s, its leaves in ascending s.
    leaves: Vec<Option<Vec<Leaf>>>,
}

impl<'a> RowFace<'a> {
    /// The round `def`, no leaf built yet.
    #[must_use]
    pub fn new(def: GnDefFace<'a>) -> Self {
        Self {
            def,
            leaves: Vec::new(),
        }
    }

    /// Whether the round's s runs along its net's v (its t along u), as [`GnDefFace::swapped`].
    #[must_use]
    pub fn swapped(&self) -> bool {
        self.def.swapped
    }

    pub fn max_partials_order(&self) -> usize {
        self.def.max_partials_order()
    }

    /// The leaves of the net's piece `kk` along s, built on the first read.
    fn leaves_of(&mut self, k: &Kernel, net: &Nurbs, kk: usize) -> Result<&[Leaf]> {
        // a piece the net has (`kk + 1` one of its knots), before anything is sized by it
        let knots = if self.def.swapped { &net.v } else { &net.u };
        if kk >= knots.len().saturating_sub(1) {
            return Ok(&[]);
        }
        if self.leaves.len() <= kk {
            self.leaves.resize(kk + 1, None);
        }
        if self.leaves.get(kk).is_some_and(Option::is_none) {
            let built = build_leaves(k, &mut self.def, net, kk)?;
            if let Some(slot) = self.leaves.get_mut(kk) {
                *slot = Some(built);
            }
        }
        Ok(self
            .leaves
            .get(kk)
            .and_then(Option::as_deref)
            .unwrap_or(&[]))
    }

    /// The leaves of the net's piece `kk` that meet `s` halved while their Taylor forms are
    /// not resolved ([`Proved::resolved`], at most [`MAX_DEPTH`] halvings deep) or they are
    /// wider than [`SHARPEN`] times the size
    /// of the box `s` by a width `dt` of t (its larger extent as a width of s on that leaf;
    /// a point or a box of a few roundings, [`ROUNDED_ULPS`], has no size), both halves
    /// proved, at most [`MAX_SHARPEN`] halvings deep; a leaf whose half is not proved is
    /// kept whole and not halved again.
    fn sharpen(&mut self, k: &Kernel, net: &Nurbs, kk: usize, s: Ivl, dt: f64) -> Result<()> {
        let rounded = ROUNDED_ULPS * f64::EPSILON * cmax(1.0, cmax(s.lo.abs(), s.hi.abs()));
        let ds = s.hi - s.lo;
        let sized = ds > rounded || dt > rounded;
        let mut i = first_meeting(self.leaves_of(k, net, kk)?, s);
        let mut piece = None;
        while let Some(leaf) = self
            .leaves
            .get(kk)
            .and_then(Option::as_ref)
            .and_then(|l| l.get(i))
        {
            if leaf.s.lo > s.hi {
                break;
            }
            if leaf.s.hi < s.lo {
                // the left half of a leaf just halved
                i += 1;
                continue;
            }
            k.check_cancelled(OP)?;
            let (lo, hi, m) = (leaf.s.lo, leaf.s.hi, leaf.s.mid());
            // the box's extent across the arc as a width of s on this leaf
            let across = match &leaf.rows {
                Some(rows) if dt > rounded => dt * rows.across,
                _ => 0.0,
            };
            // (a leaf not resolved is halved as often as one not enclosed)
            let coarse =
                leaf.depth < MAX_DEPTH && leaf.rows.as_ref().is_some_and(|rows| !rows.resolved);
            let long = sized && hi - lo > SHARPEN * cmax(ds, across);
            let halve = leaf.rows.is_some()
                && !leaf.firm
                && leaf.depth < MAX_SHARPEN
                && (coarse || long)
                && lo < m
                && m < hi;
            if !halve {
                i += 1;
                continue;
            }
            let (leader, depth) = (leaf.leader, leaf.depth + 1);
            if piece.is_none() {
                piece = proving(def_piece_at(k, &mut self.def, net, kk))?;
            }
            let halves = match &piece {
                Some(p) => (
                    prove(k, &self.def, net, kk, p, Ivl::new(lo, m), leader)?,
                    prove(k, &self.def, net, kk, p, Ivl::new(m, hi), leader)?,
                ),
                None => (None, None),
            };
            let Some(list) = self.leaves.get_mut(kk).and_then(Option::as_mut) else {
                break;
            };
            let leaf = |lo: f64, hi: f64, rows| Leaf {
                s: Ivl::new(lo, hi),
                leader,
                rows: Some(rows),
                depth,
                firm: false,
            };
            match (halves, list.get_mut(i)) {
                ((Some(a), Some(b)), Some(slot)) => {
                    *slot = leaf(lo, m, a);
                    list.insert(i + 1, leaf(m, hi, b));
                }
                (_, Some(slot)) => {
                    slot.firm = true;
                    i += 1;
                }
                (_, None) => break,
            }
        }
        Ok(())
    }
}

/// The round's partials over the box `u x v` of its `(u, v)` in the net's piece `(ku, kv)`,
/// to total order `lk` (at most `MAX_S`), enclosed: `P[a][b]` holds `d^(a+b) S / du^a dv^b`
/// at every point of the box, from the rows of the leaves the box meets, hulled. Where
/// `smooth`, the definition smooth over the box as well (for a Taylor form): `None` where it
/// crosses a leader's knot or meets a leaf not proved. Else the box's part on a leaf not
/// proved takes the direct enclosure ([`partials_on`]), and a box the leaves do not cover
/// the whole of it ([`definition_partials_naive`]).
///
/// # Errors
///
/// A box whose ends are not finite; those of the leaves' feet that are not a failure to
/// prove (a defect, the kernel's cancel) and of the direct enclosure, as they come.
#[allow(clippy::too_many_arguments)]
pub fn rows_partials(
    k: &Kernel,
    f: &mut RowFace<'_>,
    net: &Nurbs,
    (ku, kv): (usize, usize),
    u: Ivl,
    v: Ivl,
    lk: usize,
    smooth: bool,
) -> Result<Option<Partials<Ivl>>> {
    if lk > f.max_partials_order() {
        return Ok(None);
    }
    let kk = if f.def.swapped { kv } else { ku };
    let (b, swapped) = (f.def.b, f.def.swapped);
    let (s, t) = st_of(&f.def, u.lo, u.hi, v.lo, v.hi)?;
    let point = s.lo == s.hi;
    let (form, n) = (f.def.form.clone(), f.def.n);
    f.sharpen(k, net, kk, s, t.hi - t.lo)?;
    let leaves = f.leaves_of(k, net, kk)?;
    let mut out: Option<Partials<Ivl>> = None;
    // the parts of s on a leaf not proved, with the leader's piece, enclosed directly below
    let mut open = Vec::new();
    let mut leader = None;
    let mut covered = s.lo;
    let mut whole = true;
    for leaf in leaves.iter().skip(first_meeting(leaves, s)) {
        if leaf.s.lo > s.hi {
            break;
        }
        k.check_cancelled(OP)?;
        let (lo, hi) = (cmax(s.lo, leaf.s.lo), cmin(s.hi, leaf.s.hi));
        if !(lo < hi || (point && lo == hi)) {
            continue;
        }
        // a gap between the leaves, or (for a Taylor form) a leader's knot inside the box
        if lo > covered || (smooth && leader.is_some_and(|l| l != leaf.leader)) {
            whole = false;
            break;
        }
        let got = match &leaf.rows {
            Some(r) => r.partials(form.as_deref(), n, Ivl::new(lo, hi), t, lk, b, swapped)?,
            None => None,
        };
        match got {
            Some(p) => {
                out = Some(match out {
                    None => p,
                    Some(h) => partials_hull(h, &p, lk),
                });
            }
            None if smooth => return Ok(None),
            None => open.push((Ivl::new(lo, hi), leaf.leader)),
        }
        covered = hi;
        leader = Some(leaf.leader);
        if point {
            break;
        }
    }
    if whole && covered >= s.hi {
        for (part, leader) in open {
            let (p, _, _) = partials_on(k, &mut f.def, net, kk, part, leader, t, lk, lk)?;
            out = Some(match out {
                None => p,
                Some(h) => partials_hull(h, &p, lk),
            });
        }
        return Ok(out);
    }
    if smooth {
        return Ok(None);
    }
    definition_partials_naive(k, &mut f.def, net, ku, kv, u.lo, u.hi, v.lo, v.hi, lk).map(Some)
}

/// The leaves of the net's piece `kk` along s: its s cut at the leader's knots, each part
/// proved ([`prove`]) or halved, at most [`MAX_DEPTH`] times, in ascending s.
fn build_leaves(k: &Kernel, d: &mut GnDefFace<'_>, net: &Nurbs, kk: usize) -> Result<Vec<Leaf>> {
    let knots = if d.swapped { &net.v } else { &net.u };
    let (Some(&k0), Some(&k1)) = (knots.get(kk), knots.get(kk + 1)) else {
        return Ok(Vec::new());
    };
    // the piece's s as a box's (rounded the same way), so every box in it is in it
    let (s, _) = st_of(d, k0, k1, k0, k1)?;
    let piece = proving(def_piece_at(k, d, net, kk))?;
    let mut out = Vec::new();
    for (part, leader) in leader_parts(d, s)? {
        let mut stack = vec![(part, 0)];
        while let Some((s, depth)) = stack.pop() {
            k.check_cancelled(OP)?;
            let rows = match &piece {
                Some(piece) => prove(k, d, net, kk, piece, s, leader)?,
                None => None,
            };
            let m = s.mid();
            if rows.is_none() && piece.is_some() && depth < MAX_DEPTH && s.lo < m && m < s.hi {
                stack.push((Ivl::new(m, s.hi), depth + 1));
                stack.push((Ivl::new(s.lo, m), depth + 1));
                continue;
            }
            out.push(Leaf {
                s,
                leader,
                rows,
                depth,
                firm: false,
            });
        }
    }
    Ok(out)
}

/// The rows of the leaf `s` (on the leader's piece `leader`, in the net's piece `kk`, whose
/// middle station `piece` seeds the feet): `None` where the feet are not proved over it or
/// at its middle, the definition is not smooth over it, or the arc is not one.
fn prove(
    k: &Kernel,
    d: &GnDefFace<'_>,
    net: &Nurbs,
    kk: usize,
    piece: &DefPiece,
    s: Ivl,
    leader: usize,
) -> Result<Option<Proved>> {
    let mid = s.mid();
    let Some(at_mid) = feet(k, d, net, kk, piece, Ivl::from(mid), leader, AT - 1)? else {
        return Ok(None);
    };
    let Some(over) = feet(k, d, net, kk, piece, s, leader, AT)? else {
        return Ok(None);
    };
    let coeff = |v: &VSer<Ivl>, q: usize, i: usize, kk: usize| {
        v.a.get(q).map_or_else(Ivl::whole, |x| x.at(i, kk))
    };
    let [m0, m1, mc] = series(&at_mid);
    let [w0, w1, wc] = series(&over);
    let order = d.max_partials_order();
    // the equal area thumbweight at the middle and over the leaf, from the cosine of the
    // ball's radii in its Taylor form at the middle (the feet's and the centre's absolute
    // ranges over the leaf would lose the travel they share)
    let thumb = match &d.area {
        Some(cells) => {
            let mut cells = cells.clone();
            let (fm, vm) = (&at_mid.f, &at_mid.v);
            let x_at = gn_wedge_cos_over(fm, vm, fm, vm, d.r, Ivl::from(0.0));
            let x_over = gn_wedge_cos_over(&over.f, &over.v, fm, vm, d.r, s - Ivl::from(mid));
            let (Some(w_at), Some(w_over)) = (
                equal_area_w(k, &mut cells, d.n, &x_at)?,
                equal_area_w(k, &mut cells, d.n, &x_over)?,
            ) else {
                return Ok(None);
            };
            let zero = Ivl::from(0.0);
            Some((
                from_fn(|i| if i < order { w_at.at(i) } else { zero }),
                from_fn(|i| if i <= order { w_over.at(i) } else { zero }),
            ))
        }
        None => None,
    };
    let coeff_at = |v: &VSer<Ivl>, q, i, kk, derivative: bool| {
        if derivative {
            coeff(v, q, i + 1, kk).mul_f64((i + 1) as f64)
        } else {
            coeff(v, q, i, kk)
        }
    };
    let mid_coeffs = |v: &VSer<Ivl>, q, kk, derivative| {
        from_fn(|i| {
            if i < order {
                coeff_at(v, q, i, kk, derivative)
            } else {
                Ivl::from(0.0)
            }
        })
    };
    let at_k = |v: &VSer<Ivl>, kk, derivative| -> [TayN<Ivl, AT>; 3] {
        from_fn(|q| TayN {
            c: mid_coeffs(v, q, kk, derivative),
        })
    };
    let delta = (s - Ivl::from(mid)).mag();
    let tm_k = |vm: &VSer<Ivl>, vo: &VSer<Ivl>, kk, derivative| -> [TayN<TmN<MODEL>, OVER>; 3] {
        from_fn(|q| {
            let c = mid_coeffs(vm, q, kk, derivative);
            centred_tm_n(&c, coeff_at(vo, q, order, kk, derivative), order, delta)
        })
    };
    let (centre_at, centre_tm) = (at_k(mc, 0, false), tm_k(mc, wc, 0, false));
    let (at, over) = if d.form.is_none() && d.area.is_none() {
        let tangent_at = d.law.as_ref().map(|_| at_k(mc, 0, true));
        let tangent_tm = d.law.as_ref().map(|_| tm_k(mc, wc, 0, true));
        let (Some(at), Some(over)) = (
            rows_about(
                &at_k(m0, 0, false),
                &at_k(m1, 0, false),
                &centre_at,
                tangent_at.as_ref(),
            ),
            rows_about(
                &tm_k(m0, w0, 0, false),
                &tm_k(m1, w1, 0, false),
                &centre_tm,
                tangent_tm.as_ref(),
            ),
        ) else {
            return Ok(None);
        };
        (
            Section::Arc(pack(at, |x| x)),
            Section::Arc(pack(over, |x| x.range())),
        )
    } else {
        // the jets c_ik, the feet (k = 0) less the centre, taken on the models where they
        // share its travel
        let mut at = Vec::new();
        let mut over = Vec::new();
        for (vm, vo) in [(m0, w0), (m1, w1)] {
            for kk in 0..=d.n {
                let (mut a, mut o) = (at_k(vm, kk, false), tm_k(vm, vo, kk, false));
                if kk == 0 {
                    for ((aq, oq), (ca, co)) in a
                        .iter_mut()
                        .zip(o.iter_mut())
                        .zip(centre_at.iter().zip(&centre_tm))
                    {
                        *aq = *aq - *ca;
                        *oq = *oq - *co;
                    }
                }
                at.push(a.map(|x| x.c));
                over.push(o.map(|x| x.c.map(|c| c.range())));
            }
        }
        (Section::Form(at), Section::Form(over))
    };
    let centre_at: Centre<AT> = centre_at.map(|x| x.c);
    let centre_over: Centre<OVER> = centre_tm.map(|x| x.c.map(|c| c.range()));
    let finite = centre_at.iter().flatten().all(|x| x.is_finite())
        && centre_over.iter().flatten().all(|x| x.is_finite())
        && at.coefficients().all(|x| x.is_finite())
        && over.coefficients().all(|x| x.is_finite())
        && thumb
            .iter()
            .all(|(a, o)| a.iter().chain(o).all(|x| x.is_finite()));
    // the arc's chord (its end rows' difference) and the centre's speed, at the middle
    let middle = |c: Option<&Ivl>| c.map_or(f64::NAN, |x| x.mid());
    let Some((h0, h2)) = at.rails() else {
        return Ok(None);
    };
    let chord = h0.iter().zip(h2).take(3).fold(0.0_f64, |sum, (a, b)| {
        let d = middle(b.first()) - middle(a.first());
        sum + d * d
    });
    let speed = centre_at.iter().fold(0.0_f64, |sum, c| {
        let d = middle(c.get(1));
        sum + d * d
    });
    // (where both are zero, no width of s: the box's extent across the arc halves no leaf)
    let across = crate::geom::vector3d::sqrt(chord) / crate::geom::vector3d::sqrt(speed);
    let across = if across.is_nan() {
        f64::INFINITY
    } else {
        across
    };
    // the speed the round moves at along s: the centre's or a rail's about it, the largest
    let rail = |h: &[[Ivl; AT]]| {
        h.iter().take(3).fold(0.0_f64, |sum, c| {
            let d = middle(c.get(1));
            sum + d * d
        })
    };
    let moves = crate::geom::vector3d::sqrt(cmax(speed, cmax(rail(h0), rail(h2))));
    // The top term's contribution to the first partial along s at the leaf's ends.
    let top = |c: &[Ivl; OVER]| c.get(order).map_or(f64::NAN, |x| x.mag());
    let largest = centre_over
        .iter()
        .chain(over.points())
        .fold(0.0_f64, |m, c| cmax(m, top(c)));
    let mut term = order as f64 * largest;
    for _ in 1..order {
        term *= delta;
    }
    let resolved = term <= RESOLVED * moves;
    Ok(finite.then_some(Proved {
        mid,
        order,
        centre_at,
        centre_over,
        at,
        over,
        thumb,
        across,
        resolved,
    }))
}

/// The feet's enclosure over `s` (on the leader's piece `leader`) to order `lk` in s, as
/// the definition's partials take it ([`super::partials_on`]), seeded from the net's piece
/// `kk`'s middle station; where it is not proved, or its feet's box crosses a face's knot
/// line (the definition there only as smooth as the face, which Taylor's theorem does not
/// take), on the faces' pieces that station holds, continued ([`held`]). `None` where
/// neither is proved.
#[allow(clippy::too_many_arguments)]
fn feet(
    k: &Kernel,
    d: &GnDefFace<'_>,
    net: &Nurbs,
    kk: usize,
    piece: &DefPiece,
    s: Ivl,
    leader: usize,
    lk: usize,
) -> Result<Option<Enclosure>> {
    // the feet at the ends of s, guessed from the piece's middle
    let [x0, x1, x2] = piece.ax;
    let mut at = SpanAt {
        s,
        xa: [0.0; 4],
        xb: [0.0; 4],
        ku: [0; 2],
        kv: [0; 2],
        leader: Some(leader),
        piecewise: true,
    };
    let (da, db) = (s.lo - piece.s, s.hi - piece.s);
    for (q, (xa, xb)) in at.xa.iter_mut().zip(at.xb.iter_mut()).enumerate() {
        let c = |x: &[f64; 4]| x.get(q).copied().unwrap_or(f64::NAN);
        let (c0, c1, c2) = (c(&x0), c(&x1), c(&x2));
        *xa = c0 + da * (c1 + da * c2);
        *xb = c0 + db * (c1 + db * c2);
    }
    let [n0, n1] = &d.sup_n;
    let got = gn_enclose_over_using(
        k,
        [n0, n1],
        &d.leader,
        &at,
        d.r,
        d.side,
        d.n,
        lk,
        d.enclosure_law(),
        None,
        d.ends,
        lk,
    );
    if let Some(e) = proving(got)?.flatten() {
        let crossed = d
            .sup_n
            .iter()
            .zip(d.ends)
            .enumerate()
            .any(|(f, (n, ends))| {
                let x = |i: usize| e.x.get(i).map_or_else(Ivl::whole, |x| x.at(0, 0));
                crosses(&n.u, n.p, n.nu, x(2 * f), ends.u)
                    || crosses(&n.v, n.q, n.nv, x(2 * f + 1), ends.v)
            });
        if !crossed {
            return Ok(Some(e));
        }
    }
    if d.law.is_some() {
        return Ok(None);
    }
    held(k, d, net, kk, piece, at, lk)
}

/// The feet over `at` on the faces' pieces the net's piece `kk`'s middle station holds,
/// continued, for a part whose piecewise feet's box ([`feet`]) is too wide to stay off a
/// knot line: the definition as [`super::on_the_held_pieces`] reads it (T-4812). Between
/// two of the net's knots the feet stay on those pieces (the station invariant: the net
/// has a station wherever a foot crosses a face's knot line, which a net the kernel builds
/// keeps), so they are roots of the continued system, whose root Krawczyk's operator
/// proves unique in the box. A foot's box is not asked to lie inside its piece: at a
/// station the foot is on the knot, and its box, however narrow, reaches past it. `None`
/// where it is not proved, the part's middle is outside the net's piece, or a foot's box
/// misses its own piece (a root off the piece is not on the face).
#[allow(clippy::too_many_arguments)]
fn held(
    k: &Kernel,
    d: &GnDefFace<'_>,
    net: &Nurbs,
    kk: usize,
    piece: &DefPiece,
    mut at: SpanAt,
    lk: usize,
) -> Result<Option<Enclosure>> {
    let knots = if d.swapped { &net.v } else { &net.u };
    let (Some(&k0), Some(&k1)) = (knots.get(kk), knots.get(kk + 1)) else {
        return Ok(None);
    };
    let (e0, e1) = (d.a[0] + d.b[0] * k0, d.a[0] + d.b[0] * k1);
    let m = at.s.mid();
    if !(m >= cmin(e0, e1) && m <= cmax(e0, e1)) {
        return Ok(None);
    }
    let [x0, _, _] = piece.ax;
    let [u0, v0, u1, v1] = x0;
    let [n0, n1] = &d.sup_n;
    at.piecewise = false;
    at.ku = [span(&n0.u, n0.p, n0.nu, u0), span(&n1.u, n1.p, n1.nu, u1)];
    at.kv = [span(&n0.v, n0.q, n0.nv, v0), span(&n1.v, n1.q, n1.nv, v1)];
    let got = gn_enclose_over_using(
        k,
        [n0, n1],
        &d.leader,
        &at,
        d.r,
        d.side,
        d.n,
        lk,
        d.closes.as_ref(),
        None,
        d.ends,
        lk,
    );
    let Some(e) = proving(got)?.flatten() else {
        return Ok(None);
    };
    let own = d.sup_n.iter().enumerate().all(|(f, n)| {
        let x = |i: usize| e.x.get(i).map_or_else(Ivl::whole, |x| x.at(0, 0));
        let (xu, xv) = (x(2 * f), x(2 * f + 1));
        let ku = at.ku.get(f).copied().unwrap_or(0) as isize;
        let kv = at.kv.get(f).copied().unwrap_or(0) as isize;
        xu.lo <= knot(&n.u, ku + 1)
            && xu.hi >= knot(&n.u, ku)
            && xv.lo <= knot(&n.v, kv + 1)
            && xv.hi >= knot(&n.v, kv)
    });
    Ok(own.then_some(e))
}
