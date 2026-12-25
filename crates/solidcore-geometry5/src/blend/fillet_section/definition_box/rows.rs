// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A round's definition read by its rows, for the mass enclosure (not upstream, #13644).
//!
//! A round of one radius between NURBS faces ([`super::definition_enclosable`]) is, over its
//! `(s, t)`, the ball's centre plus a rational quadratic arc about it, `S = m(s) + A / W`
//! with `A = H0(s) B0(t) + H1(s) B1(t) + H2(s) B2(t)` and `W = B0(t) + w(s) B1(t) + B2(t)`
//! in the quadratic Bernstein basis: the rows `H0 = rho1 - m`, `H1 = w (P1 - m)`,
//! `H2 = rho2 - m` about the centre `m(s)` itself, and `w = cos(theta / 2)` ([`arc_rows`]).
//! About the centre every row is a radius long, whatever the leaf's length: taken about a
//! fixed point, the three rows share the centre's travel `m(s) - o` over a box's s, which the
//! interval quotient does not cancel, and the partials across the arc are then as wide as
//! that travel, not as the radius (a round of radius 0.1 along a long edge had no cell's
//! normal proved off zero until the cell was a fraction of the radius long). The centre and
//! the rows depend on s alone, so they are enclosed once per leaf (a part of s inside one
//! piece of the net and one piece of the leader), and the partials over any box of the leaf
//! follow from them in rounded interval arithmetic, with no further enclosure of the feet:
//!
//! - at the leaf's middle `s_m`, the centre's and the rows' Taylor coefficients to order
//!   `MAX_S - 1`, from the feet's series there;
//! - over the leaf, their coefficients to order `MAX_S`, from Taylor models of the feet's
//!   series centred at `s_m` ([`centred_tm_n`]): their ranges hold each coefficient at every s
//!   of the leaf (the rails less the centre taken on the models, which keeps what they
//!   share);
//! - over a box's s, each coefficient by Taylor's theorem about `s_m`, the top one's term
//!   from its range over the leaf (the Lagrange remainder), met with that range;
//! - over the box's t, the Taylor coefficients of the quotient `A / W` by the recursion of a
//!   rational function's derivatives (Piegl and Tiller, A4.4), in interval arithmetic, and
//!   the centre's added to those of order 0 in t: they hold the partials at every point of
//!   the box.
//!
//! A G^n section ([`super::section_enclosable`]) is read the same way
//! on its feet's jets `c_ik` (jet k of face i, `k <= n`), which one rational form in t takes
//! to the section, `S = m(s) + sum_ik c_ik(s) G_ik(t) / W(t)` with the feet (`k = 0`) about
//! the centre (the form's weights of the feet add up to `W`, so a translation moves the feet
//! alone): a leaf holds the jets' coefficients, and over a box's t the form's `G_ik / W` by
//! the same recursion, in t alone ([`form_quotient`]). At the equal area thumbweight, which
//! the definition resolves at every station, a leaf holds w's coefficients too, from the
//! feet's series ([`super::equal_area_w`]), and over a box the form over w's series varies
//! with s as well: `sum_ik c_ik G_ik` over `W` by the recursion in s and t together
//! ([`varying_quotient`]), to the [`super::super::tay::TAY`] orders w's series hold.
//!
//! Taylor's theorem takes the definition smooth over the leaf: where the feet's box crosses
//! a face's knot line, they are enclosed on the faces' pieces the net's piece holds,
//! continued (`on_the_held_pieces`'s reading, here at every line). A leaf not proved is
//! halved, at most [`MAX_DEPTH`] times; a box's part on a leaf still open takes the direct
//! enclosure ([`partials_on`]) where its range is asked for, and nothing where a Taylor form
//! is. A box much narrower than its leaf halves the leaf first (`RowFace::sharpen`): the
//! order-`MAX_S` term a box takes from its leaf scales with the leaf's width, not the box's.

use core::array::from_fn;

use super::super::certificate::arc_rows;
use super::super::certificate::centred_tm_n;
use super::super::certificate::crosses_a_knot;
use super::super::certificate::gn_wedge_cos_over;
use super::super::certificate::partials_hull;
use super::super::certificate::touch_offset;
use super::super::certificate::ArcRows;
use super::super::certificate::Enclosure;
use super::super::certificate::NurbsCurve;
use super::super::certificate::SpanAt;
use super::super::form::{binom, gn_form_t, GnSectionForm};
use super::super::interval::{cmax, cmin, Ivl};
use super::super::series::{GnScalar, VSer, MAX_S, V3};
use super::super::station::{knot, span, Nurbs, Partials};
use super::super::tay::{Tay, TayN, TayScalar, TAY};
use super::super::taylor_model::TmN;
use super::bern_range_over;
use super::bern_taylor_ivl_over;
use super::bern_taylor_over;
use super::DefPiece;
use super::OP;
use crate::error::blend::BlendFailure;
use crate::error::{Result, SolidError};

/// The rows' Taylor coefficients a leaf holds at its middle: orders `0..AT`.
pub const AT: usize = MAX_S;

/// The rows' coefficients a leaf holds over itself: orders `0..=AT`, so a box's partials to
/// total order `MAX_S`.
pub const OVER: usize = MAX_S + 1;

/// The coefficients of the Taylor models the rows over a leaf are made on (degree 2): the
/// rails and the centre share their travel along the leaf to first order, which these keep;
/// the rest of a coefficient's change over a leaf is in the model's remainder, and a model's
/// product costs with the square of its length.
pub const MODEL: usize = 3;

/// The most halvings of a leaf whose rows are not enclosed (on the round of #13644 every
/// leaf is proved after one).
pub const MAX_DEPTH: u32 = 6;

/// How much longer than a box a leaf it is read on may be before the box halves it
/// ([`RowFace::sharpen`]). A box's partials hold the term of order `MAX_S` from the leaf's
/// range at the box's distance from the leaf's middle, up to the leaf's half width, not the
/// box's: on a leaf at most this many times the box, that term shrinks with the box at
/// order `MAX_S` as the box is cut, which a fixed leaf does not. The box's size is its
/// larger extent on the round, along the spine or across the arc, as a width of s
/// ([`Proved::across`] turns a width of t into one): a box narrow in s alone (a cell along
/// a line of constant s) is cut along t, where a finer leaf does not narrow it, and the
/// widths of s and t as numbers do not compare (a round of radius 0.1 whose leader runs
/// over a few units had its leaves never halved, whatever the cell). On `wr698`'s rooted
/// pipe (radius 2) `enclose_volume(1e-3)` evaluates 3 477 cells on 52 leaves' proofs at 16,
/// 2 743 on 80 at 8 and 2 407 on 124 at 4; the area of the round of radius 0.1 on
/// `Fillet/bottle.smb`'s edge 8 takes 69 408 cells at 16 and 53 342 at 8.
pub const SHARPEN: f64 = 8.0;

/// The most the top term of a leaf's Taylor forms may add to a box's first partial along s
/// (at the leaf's ends, where it is largest), as a part of the speed the round moves at
/// along s, before the leaf is halved whatever the box ([`Proved::resolved`]). Past it the
/// partials over a box at the leaf's end are no narrower for a smaller box, and a cell there
/// is cut along s again and again without its leaf ever being halved for it: one leaf of
/// the round of radius 0.1 on `Fillet/bottle.smb`'s edge 8 holds a coefficient of order 7
/// of 4e13 over 8.6e-3 of s, a top term of 4 200 times the speed at its ends, and 2 702 of
/// the area's cells had no normal proved there (141 with such leaves halved, on 47 600
/// cells for 53 342). On `wr698`'s rooted pipe two leaves of 5 of s read 11 and 334 times
/// the speed. A bound of 1 halves the same leaves on both.
pub const RESOLVED: f64 = 0.25;

/// The most halvings of a leaf, those for its proof and those a box asks for together.
pub const MAX_SHARPEN: u32 = 16;

/// A box no wider than this many ulps of its s, in s and in t, is a point up to the
/// roundings that made it (a curve's point enclosed in intervals, the strips' ends): it
/// halves no leaf, as a point does not.
pub const ROUNDED_ULPS: f64 = 1024.0;

/// A leaf's rows' coefficients: by row (`H0`, `H1`, `H2`), by component (x, y, z, and the
/// weight), by order in s (normalized: the `i`-th derivative over `i!`).
pub type Rows<const N: usize> = [[[Ivl; N]; 4]; 3];

/// The ball's centre's coefficients: by component, by order in s (normalized).
pub type Centre<const N: usize> = [[Ivl; N]; 3];

/// One jet `c_ik` of a G^n section's feet (#13644): by component, by order in s
/// (normalized); the feet themselves (`k = 0`) about the ball's centre.
pub type Jet<const N: usize> = [[Ivl; N]; 3];

/// A rail about the centre: by component, by order in s (normalized).
pub type Rail<'a, const N: usize> = &'a [[Ivl; N]];

/// A leaf's section in s: the arc's rows ([`super::definition_enclosable`]), or a G^n
/// section's jets, `[i (n + 1) + k]` for jet k of face i, which one fixed form over t
/// takes to the section ([`super::section_enclosable`]): `S = m + sum_ik c_ik(s) G_ik(t) /
/// W(t)`, the feet's terms about the centre since the form's weights of the feet add up
/// to `W` (a translation moves only the feet).
#[derive(Clone, Debug)]
pub enum Section<const N: usize> {
    /// The arc's rows, about the centre.
    Arc(Rows<N>),
    /// The jets.
    Form(Vec<Jet<N>>),
}

impl<const N: usize> Section<N> {
    /// Every coefficient.
    pub fn coefficients(&self) -> impl Iterator<Item = &Ivl> {
        let (rows, jets): (&[[[Ivl; N]; 4]], &[Jet<N>]) = match self {
            Self::Arc(r) => (r, &[]),
            Self::Form(j) => (&[], j),
        };
        rows.iter()
            .flatten()
            .flatten()
            .chain(jets.iter().flatten().flatten())
    }

    /// Every point's components (a row's, not its weight; a jet's), by order.
    pub fn points(&self) -> impl Iterator<Item = &[Ivl; N]> {
        let (rows, jets): (&[[[Ivl; N]; 4]], &[Jet<N>]) = match self {
            Self::Arc(r) => (r, &[]),
            Self::Form(j) => (&[], j),
        };
        rows.iter()
            .flat_map(|row| row.iter().take(3))
            .chain(jets.iter().flatten())
    }

    /// The two rails about the centre, by component and order: the arc's end rows, the
    /// form's feet. `None` where there is no foot (no form's jet).
    pub fn rails(&self) -> Option<(Rail<'_, N>, Rail<'_, N>)> {
        match self {
            Self::Arc([h0, _, h2]) => Some((h0.get(..3)?, h2.get(..3)?)),
            Self::Form(j) => {
                let width = j.len() / 2;
                Some((j.first()?, j.get(width)?))
            }
        }
    }
}

/// The centre and the rows of a proved leaf.
#[derive(Clone, Debug)]
pub struct Proved {
    /// The leaf's middle `s_m`.
    pub mid: f64,
    /// The order of the remainder. For a varying radius, the centre's tangent uses
    /// one more order of the feet's series than the rows do.
    pub order: usize,
    /// The centre's coefficients at `s_m`.
    pub centre_at: Centre<AT>,
    /// The centre's coefficients over the leaf.
    pub centre_over: Centre<OVER>,
    /// The section's coefficients at `s_m`.
    pub at: Section<AT>,
    /// The section's coefficients over the leaf.
    pub over: Section<OVER>,
    /// A G^n section at the equal area thumbweight: its w's coefficients at `s_m` and over
    /// the leaf ([`super::equal_area_w`]), which the form's rows follow along s.
    pub thumb: Option<([Ivl; AT], [Ivl; OVER])>,
    /// The width of s the arc's chord is as long as, at `s_m`: the chord over the speed of
    /// the centre along s (infinite where the centre stands still).
    pub across: f64,
    /// Whether the top term of the Taylor forms adds at most [`RESOLVED`] of the round's
    /// speed along s to a first partial along s at the leaf's ends.
    pub resolved: bool,
}

/// A part of s inside one piece of the net and one of the leader.
#[derive(Clone, Debug)]
pub struct Leaf {
    /// Its s.
    pub s: Ivl,
    /// The leader's piece it lies on.
    pub leader: usize,
    /// Its rows, `None` where they are not enclosed.
    pub rows: Option<Proved>,
    /// The halvings from the part of the leader's piece it lies in.
    pub depth: u32,
    /// Not to be halved again: a half's rows were not enclosed.
    pub firm: bool,
}

/// The first of `leaves` (in ascending s, apart) that does not end below `s`.
pub fn first_meeting(leaves: &[Leaf], s: Ivl) -> usize {
    leaves.partition_point(|l| l.s.hi < s.lo)
}

/// `a + b p` where it is a float exactly: the product's rounding error zero (by a fused
/// multiply-add) and the sum's (Knuth's two-sum). The fused residual is the product's error
/// exactly where that error is a float: the exact product is a multiple of `ulp(b) ulp(p)`,
/// at least the smallest subnormal `2^-1074` where `|b p| >= 2^-968` (for normal `b` and
/// `p`, `|b p| < 2^(e_b + e_p + 2)` gives `e_b + e_p >= -969`, so that unit
/// `2^(e_b + e_p - 104)` is at least `2^-1073`; a subnormal factor needs the other past
/// `2^54`, an ulp of at least 4). Below it the residual may round to zero though the product
/// was rounded.
pub fn exact_image(a: f64, b: f64, p: f64) -> Option<f64> {
    let prod = b * p;
    let zero = b == 0.0 || p == 0.0;
    let normal = zero || prod.abs() >= 4.0 * f64::MIN_POSITIVE / f64::EPSILON;
    if !normal || b.mul_add(p, -prod) != 0.0 {
        return None;
    }
    let sum = a + prod;
    let back = sum - a;
    let err = (a - (sum - back)) + (prod - back);
    (err == 0.0 && sum.is_finite()).then_some(sum)
}

impl Proved {
    /// The partials over `s x t` (`s` inside the leaf) to total order `lk` in `(u, v)`
    /// (`s = a + b[0] p`, `t = a + b[1] q`, `(u, v) = (q, p)` where `swapped`); `None` where
    /// the weight is not proved positive over the box or an enclosure is not finite.
    ///
    /// # Errors
    ///
    /// A defect where two enclosures of one coefficient are disjoint ([`taylor_over`]).
    #[allow(clippy::too_many_arguments)]
    pub fn partials(
        &self,
        form: Option<&GnSectionForm>,
        n: usize,
        s: Ivl,
        t: Ivl,
        lk: usize,
        b: [f64; 2],
        swapped: bool,
    ) -> Result<Option<Partials<Ivl>>> {
        let Some((centre, local, thumb)) = self.over_s(s - Ivl::from(self.mid))? else {
            return Ok(None);
        };
        let st = match (&local, form, thumb) {
            (Section::Arc(rows), _, _) => quotient(rows, t, lk),
            (Section::Form(jets), _, Some(w)) => varying_quotient(jets, n, &w, t, lk),
            (Section::Form(jets), Some(form), None) => form_quotient(jets, &centre, form, t, lk),
            (Section::Form(_), None, None) => None,
        };
        Ok(st.and_then(|st| scaled(&centre, &st, lk, b, swapped)))
    }
}

/// [`Proved::partials`] from the centre's coefficients over the box's s and the section's
/// about it over the box (`st[i][j]`, normalized in s and t).
fn scaled(
    centre: &Centre<OVER>,
    st: &[[[Ivl; 3]; OVER]; OVER],
    lk: usize,
    b: [f64; 2],
    swapped: bool,
) -> Option<Partials<Ivl>> {
    // to (u, v): d^i / dp^i = i! b^i times the normalized coefficient
    let fact = |slope: f64| {
        let mut m = [Ivl::from(1.0); OVER];
        let mut x = Ivl::from(1.0);
        for (i, slot) in m.iter_mut().enumerate().skip(1) {
            x = x * Ivl::from(slope) * Ivl::from(i as f64);
            *slot = x;
        }
        m
    };
    let (fs, ft) = (fact(b[0]), fact(b[1]));
    let mut out = Partials::with_order(lk);
    for (i, row) in st.iter().enumerate() {
        for (j, c) in row.iter().enumerate().take((lk + 1).saturating_sub(i)) {
            let scale = *fs.get(i)? * *ft.get(j)?;
            // the centre moves with s alone
            let mut c = *c;
            if j == 0 {
                for (x, m) in c.iter_mut().zip(centre) {
                    *x = *x + *m.get(i)?;
                }
            }
            let [x, y, z] = c.map(|x| x * scale);
            let (a, bb) = if swapped { (j, i) } else { (i, j) };
            out.set(a, bb, V3 { x, y, z });
        }
    }
    let finite = (0..=lk).all(|a| {
        (0..=lk - a).all(|bb| {
            let c = out.at(a, bb);
            c.x.is_finite() && c.y.is_finite() && c.z.is_finite()
        })
    });
    finite.then_some(out)
}

impl Proved {
    /// The centre's and the rows' coefficients at every s of `s_m + ds` ([`taylor_over`]),
    /// and the equal area thumbweight's; `None` where one is not finite.
    #[allow(clippy::type_complexity)]
    fn over_s(
        &self,
        ds: Ivl,
    ) -> Result<Option<(Centre<OVER>, Section<OVER>, Option<[Ivl; OVER]>)>> {
        let mut centre = self.centre_over;
        for (lq, aq) in centre.iter_mut().zip(&self.centre_at) {
            if taylor_over(lq, aq, ds, self.order)?.is_none() {
                return Ok(None);
            }
        }
        let mut local = self.over.clone();
        let finite = match (&mut local, &self.at) {
            (Section::Arc(lo), Section::Arc(at)) => all_over(
                lo.iter_mut()
                    .zip(at)
                    .flat_map(|(lj, aj)| lj.iter_mut().zip(aj)),
                ds,
                self.order,
            )?,
            (Section::Form(lo), Section::Form(at)) => all_over(
                lo.iter_mut()
                    .zip(at)
                    .flat_map(|(lj, aj)| lj.iter_mut().zip(aj)),
                ds,
                self.order,
            )?,
            _ => false,
        };
        let thumb = match &self.thumb {
            Some((at, over)) => {
                let mut w = *over;
                if taylor_over(&mut w, at, ds, self.order)?.is_none() {
                    return Ok(None);
                }
                Some(w)
            }
            None => None,
        };
        Ok(finite.then_some((centre, local, thumb)))
    }
}

/// A function's coefficients at every s of `s_m + ds`, in `over`, from those at `s_m` (`at`)
/// and those over the leaf (`over`, as given): each by Taylor's theorem about `s_m`, the top
/// term from the top coefficient's range over the leaf, met with its own range over the
/// leaf; the top one that range. `None` where one is not finite.
///
/// # Errors
///
/// A defect where the two are disjoint: both hold the coefficient, so one of them is not an
/// enclosure.
fn taylor_over(
    over: &mut [Ivl; OVER],
    at: &[Ivl; AT],
    ds: Ivl,
    order: usize,
) -> Result<Option<()>> {
    let Some(top) = over.get(order).copied() else {
        return Ok(None);
    };
    for (a, x) in over.iter_mut().enumerate().take(order) {
        // sum over i of C(i, a) c_i ds^(i - a), the last from the top's range
        let mut h = top.mul_f64(binom(order, a));
        for (i, c) in at.iter().enumerate().take(order).skip(a).rev() {
            h = h * ds + c.mul_f64(binom(i, a));
        }
        match meet(h, *x) {
            Some(z) => *x = z,
            None if h.lo <= h.hi && x.lo <= x.hi && cmax(h.lo, x.lo) > cmin(h.hi, x.hi) => {
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::Defect {
                        why: "a leaf's Taylor form and its range of one row coefficient are \
                              disjoint: both enclose the coefficient over the box's s, so one \
                              of them is not an enclosure",
                    },
                ));
            }
            None => return Ok(None),
        }
    }
    Ok(Some(()))
}

/// The interval both `x` and `y` hold, `None` where they do not meet.
fn meet(x: Ivl, y: Ivl) -> Option<Ivl> {
    let z = Ivl::new(cmax(x.lo, y.lo), cmin(x.hi, y.hi));
    z.is_finite().then_some(z)
}

/// The square of every number in `x`.
fn square(x: Ivl) -> Ivl {
    let m = Ivl::new(x.mig(), x.mag());
    m * m
}

/// The normalized Taylor coefficients (`d^(i+j) / ds^i dt^j` over `i! j!`) of `A / W` (the
/// arc about the ball's centre) over the s of `rows` and every t of `t`, to total order `lk`,
/// about no point: `A`'s and
/// `W`'s coefficients from the rows and the quadratic Bernstein basis's, then the quotient's
/// by the recursion `W Q = A` (Piegl and Tiller, A4.4), with a point `c` near the box's
/// value taken out and put back so the recursion works on small numbers. `None` where `W` is
/// not proved positive over the box.
fn quotient(rows: &Rows<OVER>, t: Ivl, lk: usize) -> Option<[[[Ivl; 3]; OVER]; OVER]> {
    let (z, one) = (Ivl::from(0.0), Ivl::from(1.0));
    // B1 = 2 t (1 - t) = 1/2 - 2 (t - 1/2)^2, with the square taken as one
    let b1 = Ivl::from(0.5) - square(t - Ivl::from(0.5)).mul_f64(2.0);
    let basis: [[Ivl; 3]; 3] = [
        [square(one - t), b1, square(t)],
        [
            (one - t).mul_f64(-2.0),
            (one - t.mul_f64(2.0)).mul_f64(2.0),
            t.mul_f64(2.0),
        ],
        [one, Ivl::from(-2.0), one],
    ];
    let [h0, h1, h2] = rows;
    let w = h1.get(3)?;
    let w0 = *w.first()?;
    // W = 1 + (w - 1) B1, and over t in [0, 1] (B1 in [0, 1/2]) between 1 and w
    let mut denom = one + (w0 - one) * b1;
    if t.lo >= 0.0 && t.hi <= 1.0 {
        denom = meet(denom, Ivl::new(cmin(1.0, w0.lo), cmax(1.0, w0.hi)))?;
    }
    if !denom.is_positive() {
        return None;
    }
    // A's coefficient of order (i, j) (zero past j = 2), and W's
    let a_of = |i: usize, j: usize| -> Option<[Ivl; 3]> {
        let Some(bj) = basis.get(j) else {
            return Some([z; 3]);
        };
        let [c0, c1, c2] = *bj;
        let mut v = [z; 3];
        for (q, x) in v.iter_mut().enumerate() {
            let g = |h: &[[Ivl; OVER]; 4]| h.get(q).and_then(|r| r.get(i)).copied();
            *x = g(h0)? * c0 + g(h1)? * c1 + g(h2)? * c2;
        }
        Some(v)
    };
    let w_of = |i: usize, j: usize| -> Option<Ivl> {
        let Some(bj) = basis.get(j) else {
            return Some(z);
        };
        Some(match (i, j) {
            (0, 0) => denom,
            (0, _) => (w0 - one) * bj[1],
            _ => *w.get(i)? * bj[1],
        })
    };
    let a00 = a_of(0, 0)?;
    let c = a00.map(|x| {
        let c = x.mid() / denom.mid();
        Ivl::from(if c.is_finite() { c } else { 0.0 })
    });
    let inv = one / denom;
    let mut out = [[[z; 3]; OVER]; OVER];
    for i in 0..=lk.min(AT) {
        for j in 0..=(lk - i) {
            let (aij, wij) = (a_of(i, j)?, w_of(i, j)?);
            let mut v = aij;
            for (x, cq) in v.iter_mut().zip(c) {
                *x = *x - cq * wij;
            }
            for a in 0..=i {
                for bb in 0..=j.min(2) {
                    if a == 0 && bb == 0 {
                        continue;
                    }
                    let wab = w_of(a, bb)?;
                    let prev = *out.get(i - a)?.get(j - bb)?;
                    for (x, y) in v.iter_mut().zip(prev) {
                        *x = *x - y * wab;
                    }
                }
            }
            *out.get_mut(i)?.get_mut(j)? = v.map(|x| x * inv);
        }
    }
    let first = out.first_mut()?.first_mut()?;
    for (x, cq) in first.iter_mut().zip(c) {
        *x = *x + cq;
    }
    Some(out)
}

/// [`taylor_over`] on every pair of coefficients over the leaf and at its middle: whether
/// each is finite.
///
/// # Errors
///
/// As [`taylor_over`].
fn all_over<'a>(
    pairs: impl Iterator<Item = (&'a mut [Ivl; OVER], &'a [Ivl; AT])>,
    ds: Ivl,
    order: usize,
) -> Result<bool> {
    for (lq, aq) in pairs {
        if taylor_over(lq, aq, ds, order)?.is_none() {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The normalized Taylor coefficients of a G^n section about the ball's centre over the s
/// of `jets` and every t of `t`, to total order `lk` (#13644): `sum_ik c_ik(s) phi_ik(t)`
/// with `phi_ik = G_ik / W`, whose coefficients in t over `t` follow from the form's rows'
/// and weights' ([`super::bern_taylor_over`]) by the recursion `W phi = G` (Piegl and
/// Tiller, A4.4), in interval arithmetic. The form is fixed, so `phi` depends on t alone
/// and the product separates. The feet are taken about the centre `m` since their weights
/// add up to `W`; in doubles they do so only to a few roundings, so the rows hold the
/// section as `EvaluateDefinition` makes it plus `m R / W`, `R = W - G_00 - G_10`, which is
/// taken off, `R`'s Bernstein coefficients enclosed as differences of the form's doubles
/// (a quotient of each foot's `phi` would lose what the two share, times the centre's size).
/// `None` where `W` is not proved positive over `t`.
fn form_quotient(
    jets: &[Jet<OVER>],
    centre: &Centre<OVER>,
    form: &GnSectionForm,
    t: Ivl,
    lk: usize,
) -> Option<[[[Ivl; 3]; OVER]; OVER]> {
    let z = Ivl::from(0.0);
    let lt = lk.min(AT);
    let w = bern_taylor_over(&form.w, t, lt);
    let w0 = *w.first()?;
    if !w0.is_positive() {
        return None;
    }
    let rows: Vec<&Vec<f64>> = form.g.iter().flatten().collect();
    if rows.len() != jets.len() {
        return None;
    }
    // the quotient by W of a polynomial's Taylor coefficients over t (W phi = G)
    let over_w = |g: &[Ivl]| -> Option<[Ivl; OVER]> {
        let mut phi = [z; OVER];
        for j in 0..=lt {
            let mut x = *g.get(j)?;
            for a in 1..=j {
                x = x - *w.get(a)? * *phi.get(j - a)?;
            }
            *phi.get_mut(j)? = x / w0;
        }
        Some(phi)
    };
    let mut out = [[[z; 3]; OVER]; OVER];
    for (jet, gk) in jets.iter().zip(rows) {
        let phi = over_w(&bern_taylor_over(gk, t, lt))?;
        for i in 0..=lt {
            for j in 0..=(lk - i).min(AT) {
                let (p, slot) = (*phi.get(j)?, out.get_mut(i)?.get_mut(j)?);
                for (x, c) in slot.iter_mut().zip(jet) {
                    *x = *x + *c.get(i)? * p;
                }
            }
        }
    }
    // R / W, R = W - G_00 - G_10 coefficient by coefficient
    let (g00, g10) = (form.g.first()?.first()?, form.g.get(1)?.first()?);
    let r: Vec<Ivl> = form
        .w
        .iter()
        .zip(g00)
        .zip(g10)
        .map(|((&wq, &a), &b)| Ivl::from(wq) - Ivl::from(a) - Ivl::from(b))
        .collect();
    if r.len() != form.w.len() {
        return None;
    }
    let rho = over_w(&bern_taylor_ivl_over(&r, t, lt))?;
    for i in 0..=lt {
        for j in 0..=(lk - i).min(AT) {
            let (f, slot) = (*rho.get(j)?, out.get_mut(i)?.get_mut(j)?);
            for (x, c) in slot.iter_mut().zip(centre) {
                *x = *x - *c.get(i)? * f;
            }
        }
    }
    Some(out)
}

/// The normalized Taylor coefficients of a G^n section of order `n` at the equal area
/// thumbweight about the ball's centre, over the s of `jets` and of `w` (the thumbweight's
/// coefficients there) and every t of `t`, to total order `lk` (#13644). The form's rows
/// `G_ik` and weights `W` over w's series ([`gn_form_t`]) are series in s of Bernstein
/// coefficients in t, so `N = sum_ik c_ik G_ik` and `W` both vary along s, and the quotient
/// `N / W` follows by the recursion `W Q = N` in s and t together (Piegl and Tiller, A4.4),
/// in interval arithmetic. `G_00 + G_10 = W` as polynomials in w, so with the feet taken
/// about the centre the section is the centre plus `N / W`, with no remainder to take off
/// ([`form_quotient`] takes off the one doubles leave). `None` where `W` is not proved
/// positive over the box.
fn varying_quotient(
    jets: &[Jet<OVER>],
    n: usize,
    w: &[Ivl; OVER],
    t: Ivl,
    lk: usize,
) -> Option<[[[Ivl; 3]; OVER]; OVER]> {
    let z = Ivl::from(0.0);
    let ls = lk.min(TAY);
    let mut series = Tay::<Ivl>::zero();
    for (i, c) in w.iter().enumerate().take(TAY + 1) {
        series.set(i, *c);
    }
    let form = gn_form_t(n, series);
    // a row's coefficients by order in s, each by order in t over `t`
    let over_t = |b: &[Tay<Ivl>]| -> Vec<Vec<Ivl>> {
        (0..=ls)
            .map(|i| {
                let row: Vec<Ivl> = b.iter().map(|c| c.at(i)).collect();
                bern_taylor_ivl_over(&row, t, lk - i)
            })
            .collect()
    };
    let at =
        |m: &[Vec<Ivl>], i: usize, j: usize| m.get(i).and_then(|r| r.get(j)).copied().unwrap_or(z);
    let weights = over_t(&form.w);
    // W over the box, its lower end kept by the hull of its Bernstein coefficients there
    let range: Vec<Ivl> = form.w.iter().map(|c| c.at(0)).collect();
    let w00 = at(&weights, 0, 0);
    let w00 = match bern_range_over(&range, t) {
        Some(r) => meet(w00, r)?,
        None => w00,
    };
    if !w00.is_positive() {
        return None;
    }
    let rows: Vec<&Vec<Tay<Ivl>>> = form.g.iter().flatten().collect();
    if rows.len() != jets.len() {
        return None;
    }
    // N = sum_ik c_ik G_ik
    let mut num = [[[z; 3]; OVER]; OVER];
    for (jet, gk) in jets.iter().zip(rows) {
        let g = over_t(gk);
        for i in 0..=ls {
            for j in 0..=(lk - i) {
                let slot = num.get_mut(i)?.get_mut(j)?;
                for (x, c) in slot.iter_mut().zip(jet) {
                    for l in 0..=i {
                        *x = *x + *c.get(l)? * at(&g, i - l, j);
                    }
                }
            }
        }
    }
    // W Q = N, by ascending order in s, then in t
    let mut out = [[[z; 3]; OVER]; OVER];
    for i in 0..=ls {
        for j in 0..=(lk - i) {
            let mut v = *num.get(i)?.get(j)?;
            for a in 0..=i {
                for bb in 0..=j {
                    if a == 0 && bb == 0 {
                        continue;
                    }
                    let wab = at(&weights, a, bb);
                    let prev = *out.get(i - a)?.get(j - bb)?;
                    for (x, y) in v.iter_mut().zip(prev) {
                        *x = *x - y * wab;
                    }
                }
            }
            *out.get_mut(i)?.get_mut(j)? = v.map(|x| x / w00);
        }
    }
    Some(out)
}

/// `r`'s value, `None` where it failed to prove (a narrower box may); a defect and a
/// caller's stop (cancel or fuel) as they come.
pub fn proving<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(x) => Ok(Some(x)),
        Err(e) if e.is_defect() || e.is_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The arc's rows about the ball's centre `m` ([`arc_rows`] of the rails less the centre,
/// about the origin): the difference is taken in the ring, so on Taylor models it keeps
/// what a rail and the centre share.
pub fn rows_about<S: TayScalar + GnScalar, const N: usize>(
    rho1: &[TayN<S, N>; 3],
    rho2: &[TayN<S, N>; 3],
    m: &[TayN<S, N>; 3],
    tangent: Option<&[TayN<S, N>; 3]>,
) -> Option<ArcRows<S, N>> {
    let less = |rho: &[TayN<S, N>; 3]| -> [TayN<S, N>; 3] {
        let mut out = *rho;
        for (x, c) in out.iter_mut().zip(m) {
            *x = *x - *c;
        }
        out
    };
    let r1 = less(rho1);
    let offset = match tangent {
        Some(tangent) => touch_offset(&r1, tangent)?,
        None => [TayN::zero(); 3],
    };
    arc_rows(&r1, &less(rho2), &offset, [0.0; 3])
}

/// An enclosure's rails' and the ball centre's series.
pub fn series(e: &Enclosure) -> [&VSer<Ivl>; 3] {
    let [f0, f1] = &e.f;
    [f0, f1, &e.v]
}

/// A leaf's arc rows as their coefficients' ranges, by row, component and order.
pub fn pack<S: Copy, const N: usize>((h, w): ArcRows<S, N>, range: impl Fn(S) -> Ivl) -> Rows<N> {
    let mut out = [[[Ivl::whole(); N]; 4]; 3];
    for ((row, hj), wj) in out.iter_mut().zip(&h).zip(&w) {
        for (slot, src) in row.iter_mut().zip(hj.iter().chain(core::iter::once(wj))) {
            for (x, c) in slot.iter_mut().zip(src.c) {
                *x = range(c);
            }
        }
    }
    out
}

/// Whether `x` lies on more than one piece of `knots` ([`crosses_a_knot`]), its part past
/// an end left out in a direction the support's kind `continues` (`EndContinuation`): there
/// the end piece continued is the face, the same polynomial, and the feet were enclosed on
/// it.
pub fn crosses(knots: &[f64], p: usize, n: usize, x: Ivl, continues: bool) -> bool {
    if x.lo.is_nan() || x.hi.is_nan() || x.lo > x.hi {
        return true;
    }
    let (lo, hi) = if continues {
        let (first, last) = (knot(knots, p as isize), knot(knots, n as isize));
        (cmin(cmax(x.lo, first), last), cmax(cmin(x.hi, last), first))
    } else {
        (x.lo, x.hi)
    };
    crosses_a_knot(knots, p, n, lo, hi)
}
