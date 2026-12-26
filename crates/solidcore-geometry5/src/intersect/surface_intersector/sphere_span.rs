// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector::sphere_span` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_intersector::sphere_span::*;

use std::collections::VecDeque;

use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{ders_basis, Nurbs};
use crate::geom::vector3d::Vec3;

/// The deepest bisection of a span's parameter [`sphere_span_image`] makes: at most
/// `2^MAX_DEPTH` pieces.
pub const MAX_DEPTH: u32 = 8;

/// An enclosure of a point or vector of 3-space.
pub type Iv3 = [Ivl; 3];

/// What [`sphere_span_image`] found.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SpanImage {
    /// The surface is not an analytic sphere: no certificate is made.
    NotASphere,
    /// The image is within the returned bound of the 3D span, which is at most the tolerance.
    Certified(f64),
    /// No certificate within the tolerance, for the reason given.
    NotCertified(Refusal),
}

/// `image` as the surface's memo keeps it: a tag and the bound's bits.
pub fn encode(image: SpanImage) -> [u64; 2] {
    match image {
        SpanImage::NotASphere => [0, 0],
        SpanImage::Certified(bound) => [1, bound.to_bits()],
        SpanImage::NotCertified(Refusal::Off) => [2, 0],
        SpanImage::NotCertified(Refusal::Depth) => [3, 0],
        SpanImage::NotCertified(Refusal::Enclosure) => [4, 0],
    }
}

/// The image [`encode`] gave `value`; `None` for a value it never gives.
pub fn decode(value: [u64; 2]) -> Option<SpanImage> {
    match value {
        [0, _] => Some(SpanImage::NotASphere),
        [1, bits] => Some(SpanImage::Certified(f64::from_bits(bits))),
        [2, _] => Some(SpanImage::NotCertified(Refusal::Off)),
        [3, _] => Some(SpanImage::NotCertified(Refusal::Depth)),
        [4, _] => Some(SpanImage::NotCertified(Refusal::Enclosure)),
        _ => None,
    }
}

/// The range `[knots[deg], knots[count]]` of the knot vector `knots` (degree `deg`, `count`
/// control points): the net's natural domain in that direction, which the evaluator clamps
/// to.
pub fn knot_range(knots: &[f64], deg: usize, count: usize) -> Option<(f64, f64)> {
    Some((*knots.get(deg)?, *knots.get(count)?))
}

/// The enclosure `x` clamped to `[lo, hi]` (the clamp is monotone, so its ends are clamped).
fn clamp_ivl(x: Ivl, (lo, hi): (f64, f64)) -> Ivl {
    Ivl::new(x.lo.max(lo).min(hi), x.hi.max(lo).min(hi))
}

/// How far the enclosure `x` reaches past `[lo, hi]`, rounded up (0 within it).
fn overshoot(x: Ivl, (lo, hi): (f64, f64)) -> f64 {
    let below = (Ivl::from(lo) - Ivl::from(x.lo)).hi;
    let above = (Ivl::from(x.hi) - Ivl::from(hi)).hi;
    below.max(above).max(0.0)
}

/// The sphere's net moved by `−c`: its homogeneous control points `(x w − c_x w, …, w)`,
/// enclosed, its knot ranges `du`, `dv` (the natural domain), and its C⁰ joints in u and v.
pub struct Shifted {
    pub nurbs: Nurbs,
    pub pw: Vec<Ivl>,
    pub du: (f64, f64),
    pub dv: (f64, f64),
    pub ju: Vec<Joint>,
    pub jv: Vec<Joint>,
}

/// A knot `at` of full multiplicity, where the net's patches meet C⁰ in the homogeneous
/// net, and a bound `jump` on the jump of the rational first derivative across it.
#[derive(Clone, Copy, Debug)]
pub struct Joint {
    pub at: f64,
    pub jump: f64,
}

/// The joints of the net `nurbs` (homogeneous control points `pw`, enclosed) across u
/// (`across_u`) or v: for each interior knot of multiplicity equal to the degree, with the
/// control point `P_i` on it, the one-sided homogeneous derivatives `p (P_i − P_{i−1}) / h_l`
/// and `p (P_{i+1} − P_i) / h_r` on every row; their difference less `λ P_i` (`λ` from the
/// first row) leaves `r`, and the rational derivative's jump is at most
/// `max_rows (|r_xyz| + |r_w| M) / w_min`. `None` for a knot of higher multiplicity (the net
/// is discontinuous there), a weight's enclosure that is not positive, or a jump over
/// `1e-9 (1 + M)` (the net is not C¹ there).
pub fn joints(nurbs: &Nurbs, pw: &[Ivl], across_u: bool) -> Option<Vec<Joint>> {
    let (knots, deg, count, rows) = if across_u {
        (&nurbs.u, nurbs.p, nurbs.nu, nurbs.nv)
    } else {
        (&nurbs.v, nurbs.q, nurbs.nv, nurbs.nu)
    };
    let point = |along: usize, row: usize| -> Option<[Ivl; 4]> {
        let (i, j) = if across_u { (along, row) } else { (row, along) };
        let l = 4 * (i * nurbs.nv + j);
        Some([
            *pw.get(l)?,
            *pw.get(l + 1)?,
            *pw.get(l + 2)?,
            *pw.get(l + 3)?,
        ])
    };
    // M bounds |S| (the convex hull property, weights positive); w_min bounds the weight
    let mut big = Ivl::from(0.0);
    let mut w_min = f64::INFINITY;
    for c in pw.chunks_exact(4) {
        if let [x, y, z, w] = *c {
            if !w.is_positive() {
                return None;
            }
            w_min = w_min.min(w.lo);
            let r = ((x / w) * (x / w) + (y / w) * (y / w) + (z / w) * (z / w)).sqrt();
            big = big.hull(r);
        }
    }
    let m = big.hi;
    let p = Ivl::from(f64::from(u32::try_from(deg).ok()?));
    let (lo, hi) = (*knots.get(deg)?, *knots.get(count)?);
    let mut out = Vec::new();
    let mut f = deg + 1;
    while f < count {
        let k = *knots.get(f)?;
        let mut mult = 1;
        while knots.get(f + mult) == Some(&k) {
            mult += 1;
        }
        let interior = lo < k && k < hi;
        if interior && mult > deg {
            return None;
        }
        if interior && mult == deg {
            let i = f.checked_sub(1)?;
            let hl = Ivl::from(k) - Ivl::from(*knots.get(i)?);
            let hr = Ivl::from(*knots.get(f + deg)?) - Ivl::from(k);
            let mut lambda = None;
            let mut jump = 0.0_f64;
            for row in 0..rows {
                let (pm, pi, pp) = (
                    point(i.checked_sub(1)?, row)?,
                    point(i, row)?,
                    point(i + 1, row)?,
                );
                let d: Vec<Ivl> = pm
                    .iter()
                    .zip(&pi)
                    .zip(&pp)
                    .map(|((&a, &b), &c)| p * (c - b) / hr - p * (b - a) / hl)
                    .collect();
                let [_, _, _, piw] = pi;
                let l = *lambda.get_or_insert(d.get(3)?.mid() / piw.mid());
                let l = Ivl::from(l);
                let r: Vec<Ivl> = d.iter().zip(&pi).map(|(&a, &b)| a - l * b).collect();
                let (rx, ry, rz, rw) = (*r.first()?, *r.get(1)?, *r.get(2)?, *r.get(3)?);
                let rxyz = (rx * rx + ry * ry + rz * rz).sqrt();
                let bound = (rxyz + Ivl::from(rw.mag()) * Ivl::from(m)) / Ivl::from(w_min);
                jump = jump.max(bound.hi);
            }
            let c1 = jump <= 1e-9 * (1.0 + m);
            if !c1 {
                return None;
            }
            out.push(Joint { at: k, jump });
        }
        f += mult;
    }
    Some(out)
}

/// The kink term of a piece of length `w` whose UV box spans `bu` × `bv`, the UV span's
/// first derivative within `nu`, `nv` over it: `3 J |N'| w / 4` for each joint in the box.
fn kinks(net: &Shifted, bu: Ivl, bv: Ivl, nu: Ivl, nv: Ivl, w: Ivl) -> f64 {
    let three_quarters = Ivl::from(0.75);
    let mut sum = Ivl::from(0.0);
    for (joints, b, d) in [(&net.ju, bu, nu), (&net.jv, bv, nv)] {
        for j in joints {
            if b.lo <= j.at && j.at <= b.hi {
                sum = sum + three_quarters * Ivl::from(j.jump) * Ivl::from(d.mag()) * w;
            }
        }
    }
    sum.hi
}

/// The two spans' Bezier control points and those of the UV span's first and second
/// derivatives and the 3D span's second.
pub struct Curves {
    pub n: Vec<Iv3>,
    pub h: Vec<Iv3>,
    pub dn: Vec<Iv3>,
    pub ddn: Vec<Iv3>,
    pub ddh: Vec<Iv3>,
}

/// Whether the enclosure `d` of a difference lies wholly over `tol` in length.
pub fn off(d: Iv3, tol: f64) -> bool {
    let mut least = Ivl::from(0.0);
    for c in d {
        let low = Ivl::from(c.mig());
        least = least + low * low;
    }
    least.sqrt().lo > tol
}

/// Enclosures of the difference at a parameter: of the clamped image's,
/// `S(c(N(t))) − H(t)`, and of the continued net's, `D(t) = S(N(t)) − H(t)`.
#[derive(Clone, Copy)]
pub struct PointValue {
    pub clamped: Iv3,
    pub continued: Iv3,
}

/// The [`PointValue`] at `t`; the continued value is evaluated apart only where `N(t)`'s
/// enclosure leaves the knots' range.
pub fn point_value(net: &Shifted, c: &Curves, t: f64) -> Option<PointValue> {
    let nt = blossom(&c.n, &[t; 3])?;
    let ht = blossom(&c.h, &[t; 3])?;
    let minus = |s: Iv3| [s[0] - ht[0], s[1] - ht[1], s[2] - ht[2]];
    let (cu, cv) = (clamp_ivl(nt[0], net.du), clamp_ivl(nt[1], net.dv));
    let clamped = minus(net_box(net, cu, cv, 0)?.s);
    let inside = cu == nt[0] && cv == nt[1];
    let continued = if inside {
        clamped
    } else {
        minus(net_box(net, nt[0], nt[1], 0)?.s)
    };
    Some(PointValue { clamped, continued })
}

/// The cubic Bezier control points of the Hermite span `[p0, d0, p1, d1]` (from `p0` with
/// derivative `d0` to `p1` with `d1`, on `[0, 1]`), enclosed.
pub fn bezier([p0, d0, p1, d1]: [Vec3; 4]) -> [Iv3; 4] {
    let iv = |v: Vec3| [Ivl::from(v.x), Ivl::from(v.y), Ivl::from(v.z)];
    let third = |p: Iv3, d: Iv3, sign: f64| {
        let three = Ivl::from(3.0);
        let s = Ivl::from(sign);
        [
            p[0] + s * d[0] / three,
            p[1] + s * d[1] / three,
            p[2] + s * d[2] / three,
        ]
    };
    let (q0, q3) = (iv(p0), iv(p1));
    [q0, third(q0, iv(d0), 1.0), third(q3, iv(d1), -1.0), q3]
}

/// The control points of a Bezier curve's derivative (one degree lower).
pub fn derivative(q: &[Iv3]) -> Vec<Iv3> {
    // (a cubic at most: the degree is exact)
    let degree = Ivl::from(f64::from(
        u8::try_from(q.len().saturating_sub(1)).unwrap_or(0),
    ));
    q.windows(2)
        .filter_map(|w| match w {
            [a, b] => Some([
                degree * (b[0] - a[0]),
                degree * (b[1] - a[1]),
                degree * (b[2] - a[2]),
            ]),
            _ => None,
        })
        .collect()
}

/// The blossom (polar form) of the Bezier curve `q` at the arguments `ts` (as many as its
/// degree), enclosed: de Casteljau's algorithm with argument `ts[l]` at level `l`. With
/// every argument `t` it is the curve's point at `t`.
fn blossom(q: &[Iv3], ts: &[f64]) -> Option<Iv3> {
    let mut work = q.to_vec();
    for level in 1..work.len() {
        let t = Ivl::from(*ts.get(level - 1)?);
        let s = Ivl::from(1.0) - t;
        for i in 0..work.len() - level {
            let (a, b) = (*work.get(i)?, *work.get(i + 1)?);
            let slot = work.get_mut(i)?;
            *slot = [
                s * a[0] + t * b[0],
                s * a[1] + t * b[1],
                s * a[2] + t * b[2],
            ];
        }
    }
    work.first().copied()
}

/// An enclosure of the Bezier curve `q` over `[a, b]`: the hull of the control points of
/// its piece there (the blossoms at `a` and `b` repeated), which hold the piece (the convex
/// hull property). The arguments are exact, so only rounding widens the enclosure, not
/// the size of the coordinates (de Casteljau's algorithm with an interval argument widens
/// it by their size).
fn piece_hull(q: &[Iv3], a: f64, b: f64) -> Option<Iv3> {
    let degree = q.len().checked_sub(1)?;
    let mut out: Option<Iv3> = None;
    for j in 0..=degree {
        let ts: Vec<f64> = (0..degree).map(|i| if i < j { b } else { a }).collect();
        let c = blossom(q, &ts)?;
        out = Some(match out {
            None => c,
            Some(o) => hull3(o, c),
        });
    }
    out
}

/// The bound of `|S(c(N(t))) − H(t)|` over `[a, b]` ([`sphere_span_image`]) from the
/// continued differences `da` and `db` at the ends, rounded up: per component
/// `hull(D(a), D(b)) + D''(B) [−w²/8, 0] + S_u(B) [−o_u, o_u] + S_v(B) [−o_v, o_v]`,
/// `w = b − a`, `B` the hull of the piece's UV box and its clamp, `o_u` and `o_v` how far the
/// box leaves the knots' range, plus the kink term of the joints in the box (`kinks`).
/// `None` where an enclosure failed.
pub fn piece_bound(net: &Shifted, c: &Curves, a: f64, da: Iv3, b: f64, db: Iv3) -> Option<f64> {
    let w = Ivl::from(b) - Ivl::from(a);
    let sag = Ivl::new(-(w * w * Ivl::from(0.125)).hi, 0.0);
    let nbox = piece_hull(&c.n, a, b)?;
    let dnbox = piece_hull(&c.dn, a, b)?;
    let ddnbox = piece_hull(&c.ddn, a, b)?;
    let ddhbox = piece_hull(&c.ddh, a, b)?;
    let (ou, ov) = (overshoot(nbox[0], net.du), overshoot(nbox[1], net.dv));
    let bu = nbox[0].hull(clamp_ivl(nbox[0], net.du));
    let bv = nbox[1].hull(clamp_ivl(nbox[1], net.dv));
    let over = net_box(net, bu, bv, 2)?;
    let two = Ivl::from(2.0);
    let (nu, nv) = (dnbox[0], dnbox[1]);
    let (spread_u, spread_v) = (Ivl::new(-ou, ou), Ivl::new(-ov, ov));
    let kink = kinks(net, bu, bv, nu, nv, w);
    let kink = Ivl::new(-kink, kink);
    let mut sum = Ivl::from(0.0);
    for i in 0..3 {
        let su = *over.su.get(i)?;
        let sv = *over.sv.get(i)?;
        let d2 = *over.suu.get(i)? * nu * nu
            + two * *over.suv.get(i)? * nu * nv
            + *over.svv.get(i)? * nv * nv
            + su * ddnbox[0]
            + sv * ddnbox[1]
            - *ddhbox.get(i)?;
        let clamp = su * spread_u + sv * spread_v;
        let e = Ivl::from((da.get(i)?.hull(*db.get(i)?) + d2 * sag + clamp + kink).mag());
        sum = sum + e * e;
    }
    let bound = sum.sqrt().hi;
    bound.is_finite().then_some(bound)
}

/// The spans `k` of the knot vector `knots` (degree `deg`, `count` control points) whose
/// pieces meet `x`, the end spans continued past the knots' range.
fn spans_meeting(knots: &[f64], deg: usize, count: usize, x: Ivl) -> Vec<usize> {
    let mut out = Vec::new();
    for k in deg..count {
        let (Some(&lo), Some(&hi)) = (knots.get(k), knots.get(k + 1)) else {
            continue;
        };
        let first = k == deg;
        let last = k + 1 == count;
        let meets = hi > lo && (first || x.hi >= lo) && (last || x.lo <= hi);
        if meets {
            out.push(k);
        }
    }
    out
}

/// Enclosures of the sphere net's point and its first and second derivatives.
#[derive(Clone, Copy)]
struct Ders {
    s: Iv3,
    su: Iv3,
    sv: Iv3,
    suu: Iv3,
    suv: Iv3,
    svv: Iv3,
}

impl Ders {
    /// The componentwise hull of two enclosures.
    fn hull(self, o: Self) -> Self {
        Self {
            s: hull3(self.s, o.s),
            su: hull3(self.su, o.su),
            sv: hull3(self.sv, o.sv),
            suu: hull3(self.suu, o.suu),
            suv: hull3(self.suv, o.suv),
            svv: hull3(self.svv, o.svv),
        }
    }
}

/// Enclosures of the sphere net's point and derivatives over the UV box `u` × `v`: the hull
/// over every polynomial patch the box meets, each evaluated over the box's part in it (the
/// end patches continued past the knots' range). `None` where a weight's enclosure is not
/// positive or no patch meets the box. Derivatives past `order` are not computed and must
/// not be read.
fn net_box(net: &Shifted, u: Ivl, v: Ivl, order: usize) -> Option<Ders> {
    let mut out: Option<Ders> = None;
    for ku in spans_meeting(&net.nurbs.u, net.nurbs.p, net.nurbs.nu, u) {
        let uu = clip(&net.nurbs.u, net.nurbs.p, net.nurbs.nu, ku, u)?;
        for kv in spans_meeting(&net.nurbs.v, net.nurbs.q, net.nurbs.nv, v) {
            let vv = clip(&net.nurbs.v, net.nurbs.q, net.nurbs.nv, kv, v)?;
            let patch = patch_box(net, ku, kv, uu, vv, order)?;
            out = Some(match out {
                None => patch,
                Some(o) => o.hull(patch),
            });
        }
    }
    out
}

/// The part of `x` in span `k` (all of it past the knots' range at an end span).
fn clip(knots: &[f64], deg: usize, count: usize, k: usize, x: Ivl) -> Option<Ivl> {
    let lo = if k == deg {
        x.lo
    } else {
        x.lo.max(*knots.get(k)?)
    };
    let hi = if k + 1 == count {
        x.hi
    } else {
        x.hi.min(*knots.get(k + 1)?)
    };
    let ordered = lo <= hi;
    ordered.then(|| Ivl::new(lo, hi))
}

/// The componentwise hull of two enclosures.
fn hull3(a: Iv3, b: Iv3) -> Iv3 {
    [a[0].hull(b[0]), a[1].hull(b[1]), a[2].hull(b[2])]
}

/// The point and derivatives of the net's patch `(ku, kv)` over `u` × `v`, enclosed: the
/// homogeneous sums `A` (weight `w`) and the quotient rule, `S = A / w`,
/// `S_u = (A_u − w_u S) / w`, `S_uu = (A_uu − 2 w_u S_u − w_uu S) / w` and
/// `S_uv = (A_uv − w_u S_v − w_v S_u − w_uv S) / w`; the
/// derivatives past `order` are not computed and must not be read.
fn patch_box(net: &Shifted, ku: usize, kv: usize, u: Ivl, v: Ivl, order: usize) -> Option<Ders> {
    let order = order.min(2);
    let nu = ders_basis(&net.nurbs.u, ku, net.nurbs.p, u, order);
    let nv = ders_basis(&net.nurbs.v, kv, net.nurbs.q, v, order);
    let basis = |m: &Vec<Vec<Ivl>>, a: usize, i: usize| m.get(a).and_then(|r| r.get(i)).copied();
    let mut h = [[[Ivl::from(0.0); 4]; 3]; 3];
    for (a, row) in h.iter_mut().enumerate() {
        for (b, hab) in row.iter_mut().enumerate() {
            if a + b > order {
                continue;
            }
            for i in 0..=net.nurbs.p {
                for j in 0..=net.nurbs.q {
                    let li = 4
                        * ((ku + i).checked_sub(net.nurbs.p)? * net.nurbs.nv
                            + (kv + j).checked_sub(net.nurbs.q)?);
                    let c = basis(&nu, a, i)? * basis(&nv, b, j)?;
                    for (e, he) in hab.iter_mut().enumerate() {
                        *he = *he + c * *net.pw.get(li + e)?;
                    }
                }
            }
        }
    }
    let [[h00, h01, h02], [h10, h11, _], [h20, _, _]] = h;
    let w = h00[3];
    let positive = w.lo > 0.0;
    if !positive {
        return None;
    }
    let two = Ivl::from(2.0);
    let s = [h00[0] / w, h00[1] / w, h00[2] / w];
    let first = |d: [Ivl; 4]| {
        [
            (d[0] - d[3] * s[0]) / w,
            (d[1] - d[3] * s[1]) / w,
            (d[2] - d[3] * s[2]) / w,
        ]
    };
    let (su, sv) = (first(h10), first(h01));
    // (A_ab − w_a S_b − w_b S_a − w_ab S) / w, componentwise
    let second = |d: [Ivl; 4], wa: Ivl, sa: Iv3, wb: Ivl, sb: Iv3| {
        let [d0, d1, d2, dw] = d;
        [
            (d0 - wa * sb[0] - wb * sa[0] - dw * s[0]) / w,
            (d1 - wa * sb[1] - wb * sa[1] - dw * s[1]) / w,
            (d2 - wa * sb[2] - wb * sa[2] - dw * s[2]) / w,
        ]
    };
    // S_uu: w_a = w_b = w_u and S_a = S_b = S_u, the middle terms 2 w_u S_u
    let pure = |d: [Ivl; 4], wa: Ivl, sa: Iv3| {
        let [d0, d1, d2, dw] = d;
        [
            (d0 - two * wa * sa[0] - dw * s[0]) / w,
            (d1 - two * wa * sa[1] - dw * s[1]) / w,
            (d2 - two * wa * sa[2] - dw * s[2]) / w,
        ]
    };
    let suu = pure(h20, h10[3], su);
    let svv = pure(h02, h01[3], sv);
    let suv = second(h11, h10[3], su, h01[3], sv);
    Some(Ders {
        s,
        su,
        sv,
        suu,
        suv,
        svv,
    })
}
