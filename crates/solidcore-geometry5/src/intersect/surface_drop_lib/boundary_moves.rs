// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::boundary_moves` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::boundary_moves::*;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::Point3;
use crate::mass::enclosure::partials_over;
use crate::surface::surface::exact_pieces::exact_nurbs_surface_data;

use super::p1::propose_boundary_curves;
use core::cell::Cell;

/// What [`fix_boundary_curves_bounded`] may move a span by: the surface's net, for its
/// partials, and the 3D distance a span may move in all.
pub struct MoveBound {
    pub net: Nurbs,
    /// `Some((d, domain))` for an offset by `d` of the net, whose bound holds over the
    /// net's own domain only (outside it the offset may evaluate an extension).
    pub offset: Option<(f64, Extent2d)>,
    /// The 3D distance a span may be moved by, all its moves together: the drop's
    /// tolerance less the deviation it measured while tracing.
    pub budget: f64,
    /// The largest bound of a span's total move in the last fix-up.
    pub spent: Cell<f64>,
    /// Whether a fix-up refused its curve.
    pub refused: Cell<bool>,
    /// The pending polygon contains a span proved within tolerance before its fix-up.
    pub proved_span: Cell<bool>,
    /// `Some((L_u, L_v))` for a plane, or an offset of one ([`MoveBound::of_refit`]): its
    /// partials are constant, so these bound them over every box, and `net` (empty) is not
    /// read.
    pub exact: Option<(f64, f64)>,
}

impl MoveBound {

    /// For an offset, the domain of the net its bound reads (its base's, or its extension's):
    /// [`MoveBound::speed_over`] proves nothing over a box past it. `None` for a B-spline
    /// surface, whose bound reads its own net wherever it is asked.
    #[must_use]
    pub fn offset_domain(&self) -> Option<Extent2d> {
        self.offset.as_ref().map(|(_, d)| *d)
    }

    /// Upper bounds of `|S_u|` and `|S_v|` over the box `[u0, u1] x [v0, v1]` (rounding
    /// included), or `None` where they are not proved ([`MoveBound::lipschitz`]'s cases: a box
    /// outside an offset's net, or holding a C0 knot of it, or weights or `|N|` not proved
    /// positive). Read by [`crate::intersect::trace_refit`] to turn a 3D budget into a UV one.
    #[must_use]
    pub fn speed_over(&self, u: [f64; 2], v: [f64; 2]) -> Option<(f64, f64)> {
        self.speed_over_or_why(u, v).ok()
    }

    /// [`MoveBound::speed_over`], saying why a bound is not proved.
    ///
    /// # Errors
    ///
    /// The [`SpeedRefusal`] (an empty box is [`SpeedRefusal::PastNet`]).
    pub fn speed_over_or_why(
        &self,
        [u0, u1]: [f64; 2],
        [v0, v1]: [f64; 2],
    ) -> core::result::Result<(f64, f64), SpeedRefusal> {
        if !(u0 <= u1 && v0 <= v1) {
            return Err(SpeedRefusal::PastNet);
        }
        self.lipschitz_or_why(Ivl::new(u0, u1), Ivl::new(v0, v1))
    }

    /// [`MoveBound::speed_over_or_why`] over a box that may hold knot lines where an offset's
    /// net is only C0 (a knot of multiplicity its degree: the shell's extended base, whose old
    /// end knots are inside its domain now): the box cut at each such line and bounded piece by
    /// piece, the larger bound of each, valid where the net is proved G1 across every line
    /// ([`MoveBound::knot_line_jump`]), with the offset's jump across the lines in the box, summed
    /// (a segment in the box crosses each line once at most): within that, a segment between
    /// two points of the box is as long in the offset as the bound times its length. A box
    /// without such a line: [`MoveBound::speed_over_or_why`] and no jump.
    ///
    /// # Errors
    ///
    /// The [`SpeedRefusal`]: [`SpeedRefusal::C0Knot`] where a line is not proved G1.
    pub fn speed_over_across_knots(
        &self,
        [u0, u1]: [f64; 2],
        [v0, v1]: [f64; 2],
    ) -> core::result::Result<(f64, f64, f64), SpeedRefusal> {
        let Some((d, _)) = self.offset else {
            return self
                .speed_over_or_why([u0, u1], [v0, v1])
                .map(|(a, b)| (a, b, 0.0));
        };
        if !(u0 <= u1 && v0 <= v1) {
            return Err(SpeedRefusal::PastNet);
        }
        let ul = c0_lines_inside(&self.net.u, self.net.p, u0, u1);
        let vl = c0_lines_inside(&self.net.v, self.net.q, v0, v1);
        if ul.is_empty() && vl.is_empty() {
            return self
                .speed_over_or_why([u0, u1], [v0, v1])
                .map(|(a, b)| (a, b, 0.0));
        }
        let mut jump = 0.0_f64;
        for &kn in &ul {
            let j = self.knot_line_jump(0, kn, [u0, u1], [v0, v1], d.abs())?;
            jump = round_up(jump + j);
        }
        for &kn in &vl {
            let j = self.knot_line_jump(1, kn, [u0, u1], [v0, v1], d.abs())?;
            jump = round_up(jump + j);
        }
        let cuts = |lo: f64, hi: f64, lines: &[f64]| -> Vec<[f64; 2]> {
            let mut out = Vec::new();
            let mut a = lo;
            for &l in lines {
                out.push([a, l]);
                a = l;
            }
            out.push([a, hi]);
            out
        };
        let (mut lu, mut lv) = (0.0_f64, 0.0_f64);
        for bu in cuts(u0, u1, &ul) {
            for bv in cuts(v0, v1, &vl) {
                let (su, sv) =
                    self.lipschitz_or_why(Ivl::new(bu[0], bu[1]), Ivl::new(bv[0], bv[1]))?;
                lu = lu.max(su);
                lv = lv.max(sv);
            }
        }
        if jump.is_finite() {
            Ok((lu, lv, jump))
        } else {
            Err(SpeedRefusal::KnotJump)
        }
    }

    /// The knot lines of an offset's net strictly inside the box where the net is only C0 and
    /// not proved G1 to within `cap` ([`MoveBound::knot_line_jump`] refuses, or proves a jump
    /// of `cap` or more: a crease, or a line that parts the net), as `(direction, knot)`, 0 a
    /// line of constant u. Empty for a B-spline surface.
    #[must_use]
    pub fn unproved_knot_lines(
        &self,
        [u0, u1]: [f64; 2],
        [v0, v1]: [f64; 2],
        cap: f64,
    ) -> Vec<(usize, f64)> {
        let Some((d, _)) = self.offset else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for (c, lines) in [
            (0, c0_lines_inside(&self.net.u, self.net.p, u0, u1)),
            (1, c0_lines_inside(&self.net.v, self.net.q, v0, v1)),
        ] {
            for kn in lines {
                if !self
                    .knot_line_jump(c, kn, [u0, u1], [v0, v1], d.abs())
                    .is_ok_and(|j| j < cap)
                {
                    out.push((c, kn));
                }
            }
        }
        out
    }

    /// An upper bound of the jump of the offset by `d_abs` across the net's knot line `kn` of
    /// direction `c` (0 a line of constant u) within the box, where the net is proved G1
    /// across it; the reason where it is not ([`SpeedRefusal`]: a knot line that parts the net,
    /// a weight not positive, legs in no positive ratio, or a normal not proved).
    ///
    /// The knot is of multiplicity the degree `p`, at places `f..f+p` of the knot vector, so
    /// the net runs through row `i = f - 1` there (or of one more, a net joined there, whose
    /// rows `f - 1` and `f` must be one, bit for bit: then the piece before ends on row `i`
    /// and the one after starts on it, and the same holds with row `f + 1` after; more parts
    /// the net), and its partial across
    /// the line is, from before and after, `S_c^- = a sum_j N_j(t) (P_ij - P_(i-1)j)` and
    /// `S_c^+ = b sum_j N_j(t) (P_(i+1)j - P_ij)` along the line (t the other parameter),
    /// `a = p / (kn - u_i) > 0`, `b > 0`, for a polynomial net. For a rational one (positive
    /// weights; a polynomial net stored with weights a rounding off 1 is one), in homogeneous
    /// form `A / w`: `S_c^- = (a / w) sum_j N_j(t) (H_j^- - S d_j^-)`, `H_j^-` the leg of the
    /// homogeneous points `(x w, y w, z w)` and `d_j^-` of the weights, and the same after
    /// with `b`. With `lambda > 0` and `|H_j^- - lambda H_j^+| + max|S| |d_j^- - lambda d_j^+|
    /// <= eps w_min` for every `j` (`w >= w_min`, the row's least weight, and `|S|` on the line
    /// at most its points' largest length, a convex combination of them), `S_c^- = c
    /// S_c^+ + e`, `c = a lambda / b > 0`, `|e| <= a eps` (the `N_j` sum to one); the partial
    /// along the line `S_t` is one on both sides (row i). The
    /// unit normals `n(x) = x / |x|` of `x = S_c^- x S_t` and of `c S_c^+ x S_t` (the same
    /// as of `S_c^+ x S_t`, `c > 0`) differ by at most `2 |x - y| / |x| <= 2 a eps |S_t| /
    /// |x|`, so the offset `S + d n` jumps by at most `d` times that: `|S_t|` bounded above
    /// and `|x|` below over the box's strip before the line (its enclosure takes the span
    /// before the line, whose limit at the line `S_c^-` is). Exactly G1 nets jump by
    /// rounding only. The legs' rounding (a few units in the last place of the points) is
    /// added to `eps`.
    fn knot_line_jump(
        &self,
        c: usize,
        kn: f64,
        [u0, u1]: [f64; 2],
        [v0, v1]: [f64; 2],
        d_abs: f64,
    ) -> core::result::Result<f64, SpeedRefusal> {
        use SpeedRefusal::{KnotParts, KnotTurns, KnotWeights, NormalUnproved};
        let n = &self.net;
        let (kv, p, count, ocount) = if c == 0 {
            (&n.u, n.p, n.nu, n.nv)
        } else {
            (&n.v, n.q, n.nv, n.nu)
        };
        let m = kv.iter().filter(|&&x| x == kn).count();
        if p == 0 || m < p || m > p + 1 {
            return Err(KnotParts);
        }
        let f = kv.iter().position(|&x| x == kn).ok_or(KnotParts)?;
        // the rows the pieces before and after end and start on: one row for a knot of the
        // degree's multiplicity, two for one more (a net joined there), which must be one
        let il = f.checked_sub(1).ok_or(KnotParts)?;
        let ir = if m == p { il } else { f };
        if il == 0 || ir + 1 >= count {
            return Err(KnotParts);
        }
        let before = *kv.get(il).ok_or(KnotParts)?;
        let after = *kv.get(f + m).ok_or(KnotParts)?;
        #[allow(clippy::cast_precision_loss)]
        let pf = p as f64;
        let a = round_up(pf / round_down(kn - before));
        if !(before < kn && kn < after && a.is_finite() && a > 0.0) {
            return Err(KnotParts);
        }
        let at = |row: usize, j: usize| -> Option<[f64; 4]> {
            let idx = if c == 0 {
                row * n.nv + j
            } else {
                j * n.nv + row
            };
            <[f64; 4]>::try_from(n.pw.get(idx * 4..idx * 4 + 4)?).ok()
        };
        // the homogeneous legs (x w, y w, z w) and the weights' steps either side, the row's
        // least weight and its points' largest length (|S| on the line is at most that: S is a
        // convex combination of the row's points)
        let mut legs: Vec<([f64; 3], f64, [f64; 3], f64)> = Vec::new();
        let (mut scale, mut w_min, mut s_max) = (0.0_f64, f64::INFINITY, 0.0_f64);
        for j in 0..ocount {
            let (Some(pm), Some(p0), Some(q0), Some(pp)) =
                (at(il - 1, j), at(il, j), at(ir, j), at(ir + 1, j))
            else {
                return Err(KnotParts);
            };
            if p0 != q0 {
                return Err(KnotParts);
            }
            for q in [pm, p0, pp] {
                if !(q[3] > 0.0 && q[3].is_finite()) {
                    return Err(KnotWeights);
                }
                scale = scale
                    .max(q[0].abs())
                    .max(q[1].abs())
                    .max(q[2].abs())
                    .max(q[3]);
            }
            w_min = w_min.min(p0[3]);
            let e0 = [p0[0] / p0[3], p0[1] / p0[3], p0[2] / p0[3]];
            s_max = s_max.max((e0[0] * e0[0] + e0[1] * e0[1] + e0[2] * e0[2]).sqrt());
            legs.push((
                [p0[0] - pm[0], p0[1] - pm[1], p0[2] - pm[2]],
                p0[3] - pm[3],
                [pp[0] - p0[0], pp[1] - p0[1], pp[2] - p0[2]],
                pp[3] - p0[3],
            ));
        }
        let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
        let (num, den) = legs.iter().fold((0.0, 0.0), |(nu, de), (l, _, r, _)| {
            (nu + dot(*l, *r), de + dot(*r, *r))
        });
        let lambda = num / den;
        if !(lambda > 0.0 && lambda.is_finite()) {
            return Err(KnotTurns);
        }
        let mut eps = 0.0_f64;
        for (l, dl, r, dr) in &legs {
            let x = [
                l[0] - lambda * r[0],
                l[1] - lambda * r[1],
                l[2] - lambda * r[2],
            ];
            eps = eps.max(dot(x, x).sqrt() + s_max * (dl - lambda * dr).abs());
        }
        // (the legs' and this sum's rounding: each coordinate a few units in the last place
        // of the points, times 1 + lambda, and with S's share; then over the least weight)
        let eps = round_up(
            round_up(
                eps * (1.0 + 1.0e-12)
                    + 64.0 * f64::EPSILON * scale * (1.0 + s_max) * (1.0 + lambda),
            ) / round_down(w_min),
        );
        // the strip before the line within the box
        let (su_box, sv_box) = if c == 0 {
            (Ivl::new(u0.max(before), kn), Ivl::new(v0, v1))
        } else {
            (Ivl::new(u0, u1), Ivl::new(v0.max(before), kn))
        };
        let part = partials_over(n, su_box, sv_box, 1)
            .ok()
            .flatten()
            .ok_or(SpeedRefusal::PartialsUnproved)?;
        let (su, sv) = (part.at(1, 0), part.at(0, 1));
        let x_lo = norm_down(cross(su, sv));
        let along = if c == 0 { norm_up(sv) } else { norm_up(su) };
        if x_lo.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
            return Err(NormalUnproved);
        }
        let jump = round_up(d_abs * round_up(round_up(2.0 * round_up(a * eps)) * along) / x_lo);
        if jump.is_finite() {
            Ok(jump)
        } else {
            Err(SpeedRefusal::KnotJump)
        }
    }

    /// Upper bounds of `|S_u|` and `|S_v|` over the box: the net's first partials, and for
    /// an offset `S + d n` also `|d| |N_u| / |N|` and `|d| |N_v| / |N|` (`N = S_u x S_v`,
    /// `n_u` is `N_u` less its part along `n`, over `|N|`), from its second partials;
    /// `None` where they are not proved (a box outside an offset's net, weights or `|N|`
    /// not proved positive, or, for an offset, a box holding a C0 knot of the net inside
    /// it: the normal jumps there, which no bound on its derivatives covers; the net itself
    /// is continuous, so its own bound holds across one).
    pub fn lipschitz(&self, u: Ivl, v: Ivl) -> Option<(f64, f64)> {
        self.lipschitz_or_why(u, v).ok()
    }

    /// [`MoveBound::lipschitz`], saying why a bound is not proved ([`SpeedRefusal`]).
    fn lipschitz_or_why(&self, u: Ivl, v: Ivl) -> core::result::Result<(f64, f64), SpeedRefusal> {
        if let Some(exact) = self.exact {
            return Ok(exact);
        }
        let order = if self.offset.is_some() { 2 } else { 1 };
        if let Some((_, dom)) = &self.offset {
            if u.lo < dom.u_min() || u.hi > dom.u_max() || v.lo < dom.v_min() || v.hi > dom.v_max()
            {
                return Err(SpeedRefusal::PastNet);
            }
            if has_c0_knot_inside(&self.net.u, self.net.p, u)
                || has_c0_knot_inside(&self.net.v, self.net.q, v)
            {
                return Err(SpeedRefusal::C0Knot);
            }
        }
        let p = partials_over(&self.net, u, v, order)
            .ok()
            .flatten()
            .ok_or(SpeedRefusal::PartialsUnproved)?;
        let (su, sv) = (p.at(1, 0), p.at(0, 1));
        let (mut lu, mut lv) = (norm_up(su), norm_up(sv));
        if let Some((d, _)) = self.offset {
            let (suu, suv, svv) = (p.at(2, 0), p.at(1, 1), p.at(0, 2));
            let n_lo = norm_down(cross(su, sv));
            if n_lo <= 0.0 {
                return Err(SpeedRefusal::NormalUnproved);
            }
            let nu = norm_up(plus(cross(suu, sv), cross(su, suv)));
            let nv = norm_up(plus(cross(suv, sv), cross(su, svv)));
            lu = round_up(lu + round_up(round_up(d.abs() * nu) / n_lo));
            lv = round_up(lv + round_up(round_up(d.abs() * nv) / n_lo));
        }
        if lu.is_finite() && lv.is_finite() {
            Ok((lu, lv))
        } else {
            Err(SpeedRefusal::PartialsUnproved)
        }
    }

    /// The largest bound of a span's total move in the last fix-up (0 before one), for the
    /// drop to add to the deviation it measured, and clears it.
    pub fn spent(&self) -> f64 {
        self.spent.replace(0.0)
    }

    /// Whether a fix-up refused its curve since this was made.
    #[must_use]
    pub fn refused(&self) -> bool {
        self.refused.get()
    }

    /// Protect a proved span from moves on a curve whose other spans used up the budget.
    pub fn note_proved_span(&self) {
        self.proved_span.set(true);
    }

    pub fn clear_proved_span(&self) {
        self.proved_span.set(false);
    }

    /// A bound of how far the surface image of a cubic Bezier span moves from the traced
    /// span `old` (points outside `dom` clamped) to `new` (module docs): 0 where nothing
    /// moves, `None` where the partials are not proved over the box or the bound is not
    /// finite.
    pub fn span_bound(&self, old: [Point3; 4], new: [Point3; 4], dom: &Extent2d) -> Option<f64> {
        let interior = interior_basis_max();
        let b_max: [f64; 4] = [1.0, interior, interior, 1.0];
        if old == new {
            return Some(0.0);
        }
        // a coordinate that does not move adds exactly nothing
        let term = |b: f64, d: f64| {
            if d == 0.0 {
                0.0
            } else {
                round_up(b * round_up(d.abs()))
            }
        };
        let (mut su, mut sv) = (0.0_f64, 0.0_f64);
        for ((o, n), b) in old.iter().zip(&new).zip(b_max) {
            su = round_up(su + term(b, n.x - o.x));
            sv = round_up(sv + term(b, n.y - o.y));
        }
        if !(su.is_finite() && sv.is_finite()) {
            return None;
        }
        let (mut lo_u, mut hi_u, mut lo_v, mut hi_v) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for p in old.iter().chain(&new) {
            lo_u = lo_u.min(p.x);
            hi_u = hi_u.max(p.x);
            lo_v = lo_v.min(p.y);
            hi_v = hi_v.max(p.y);
        }
        let (lo_u, hi_u) = (lo_u.max(dom.u_min()), hi_u.min(dom.u_max()));
        let (lo_v, hi_v) = (lo_v.max(dom.v_min()), hi_v.min(dom.v_max()));
        if !(lo_u <= hi_u && lo_v <= hi_v) {
            return None;
        }
        let (lu, lv) = self.lipschitz(Ivl::new(lo_u, hi_u), Ivl::new(lo_v, hi_v))?;
        let bound = round_up(round_up(su * lu) + round_up(sv * lv));
        bound.is_finite().then_some(bound)
    }
}
