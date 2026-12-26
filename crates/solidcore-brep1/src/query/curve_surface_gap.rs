// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry6::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::*;
use crate::methods::*;

use crate::math::det;
use cad_geom::interval::{next_down, next_up};
use core::cell::{Cell, RefCell};
use std::collections::{btree_map::Entry, BTreeMap};

use crate::blend::fillet_section::certificate::{
    below_continuity, curve_derivs_over, curve_derivs_over_about, curve_derivs_over_centred,
    knot_cuts, partials_hull, past_one_low_line, EndContinuation, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::offset_box::{
    offset_and_base_partials_over_piece, offset_and_base_partials_over_piece_shifted,
    pw_is_far_from_origin,
};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{
    as_b_spline, knot, nurbs_partials, span, Nurbs, Partials,
};
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::geom::certificates::{lock as certificates, Certificate, Rigor};
use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_piece, partials_over_piece_memo, MiddleMemo, Shift,
};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::trim_row_gap::{
    bezier_chain, end_row, minus, norm_upper, point_of, psi_shift, row_lipschitz,
    row_piece_trim_gap_bound, swapped_uv,
};
use crate::surface::surface::Surface;
use crate::{Result, SolidError};

pub(crate) mod cone_residual {
    pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::cone_residual::*;
    pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::cone_residual::*;
}
pub(crate) mod polynomial_pieces {
    pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::polynomial_pieces::*;
    pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::polynomial_pieces::*;
}

/// Methods of [`NetSurface`] that need more than its own crate has.
pub trait NetSurfaceInBrep1<'d>: Sized {
    fn low_lines(&self, u: Ivl, v: Ivl) -> (Vec<f64>, Vec<f64>);
    fn collapsed_sides(&self) -> Vec<(bool, bool, V3<Ivl>)>;
}

impl<'d> NetSurfaceInBrep1<'d> for NetSurface<'d> {
    /// The knot lines strictly inside `u x v` across which the surface is not C^1 (a knot of
    /// the net of multiplicity at least the degree; for an offset, which is one order less
    /// continuous than its net, at least the degree less one, and at least one): the `u`
    /// values, then the `v` values, each sorted and once. A box cut at them has each part's
    /// second partials enclosed by [`Self::partials`].
    fn low_lines(&self, u: Ivl, v: Ivl) -> (Vec<f64>, Vec<f64>) {
        let n = &self.net;
        let lowered = self.offset.is_some();
        let lines = |knots: &[f64], p: usize, lo: f64, hi: f64| {
            let p = if lowered {
                p.saturating_sub(1).max(1)
            } else {
                p
            };
            let mut out: Vec<f64> = Vec::new();
            for &x in knots {
                if x > lo && x < hi && out.last() != Some(&x) {
                    let m = knots.iter().filter(|&&y| y == x).count();
                    if m >= p {
                        out.push(x);
                    }
                }
            }
            out.sort_by(f64::total_cmp);
            out.dedup();
            out
        };
        (lines(&n.u, n.p, u.lo, u.hi), lines(&n.v, n.q, v.lo, v.hi))
    }

    /// The net's sides collapsed to a point: those whose clamped row/column of control
    /// points represents one 3D point identically in real arithmetic (coordinate equality on
    /// equal weights, exact projective proportionality `x_i * w_0 == x_0 * w_i` across
    /// varying weights via [`crate::nurbs::srf_basic::clamped_collapsed_side_cpoint`] with
    /// [`crate::nurbs::srf_basic::CollapseBound::ExactReal`]), so `S(s, t_e) == A` and
    /// `S_s(s, t_e) == 0` identically all along the side. Each is `(across_u, at_max,
    /// apex)`: `across_u` for a side at constant u (the first or last column), `at_max`
    /// for the last row or column, and the outward-rounded interval enclosure of `A`. Only
    /// an end whose knots are clamped (the first or last `degree + 1` equal) is a side.
    /// None for an offset: its normal is not defined at its net's collapsed side.
    fn collapsed_sides(&self) -> Vec<(bool, bool, V3<Ivl>)> {
        use crate::nurbs::math::CPoint;
        use crate::nurbs::srf_basic::{clamped_collapsed_side_cpoint, CollapseBound};

        if self.offset.is_some() {
            return Vec::new();
        }
        let n = &self.net;
        let (Some(lu), Some(lv)) = (n.nu.checked_sub(1), n.nv.checked_sub(1)) else {
            return Vec::new();
        };
        let at = |i: usize, j: usize| -> Option<CPoint> {
            let k = (i.checked_mul(n.nv)?.checked_add(j)?).checked_mul(4)?;
            let s = n.pw.get(k..k.checked_add(4)?)?;
            Some(CPoint::new(*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?))
        };
        let mut out = Vec::new();
        let sides: [(bool, bool, &[f64], usize, usize); 4] = [
            (true, false, &n.u, n.p, n.nv),
            (true, true, &n.u, n.p, n.nv),
            (false, false, &n.v, n.q, n.nu),
            (false, true, &n.v, n.q, n.nu),
        ];
        for (across_u, at_max, knots, deg, count) in sides {
            let Some(first) = clamped_collapsed_side_cpoint(
                knots,
                deg,
                at_max,
                None,
                count,
                |idx| match (across_u, at_max) {
                    (true, false) => at(0, idx),
                    (true, true) => at(lu, idx),
                    (false, false) => at(idx, 0),
                    (false, true) => at(idx, lv),
                },
                true,
                CollapseBound::ExactReal,
            ) else {
                continue;
            };
            let w = Ivl::from(first.w);
            let apex = V3 {
                x: Ivl::from(first.x) / w,
                y: Ivl::from(first.y) / w,
                z: Ivl::from(first.z) / w,
            };
            if apex.x.lo.is_finite()
                && apex.x.hi.is_finite()
                && apex.y.lo.is_finite()
                && apex.y.hi.is_finite()
                && apex.z.lo.is_finite()
                && apex.z.hi.is_finite()
            {
                out.push((across_u, at_max, apex));
            }
        }
        out
    }
}

/// The bound of one piece as `(end values, second-order term with the slack)`: the gap over
/// `[a, b]` is at most their sum ([`piece`]).
///
/// # Errors
///
/// Those of [`piece`].
pub fn piece_bound(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    s: &NetSurface,
    a: f64,
    b: f64,
) -> Result<Option<(f64, f64)>> {
    Ok(piece(cn, wn, s, a, b)?.map(|p| (p.ends, p.with_slack)))
}

/// The bound of one piece ([`second_term`]).
pub fn piece(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    s: &NetSurface,
    a: f64,
    b: f64,
) -> Result<Option<PieceBound>> {
    piece_with_ends(cn, wn, s, a, b, &mut std::collections::HashMap::new())
}

/// The distance, rounded up, between the curve's point at `t` and the surface's at the
/// correspondence's: a piece's end value. `None` where either is not enclosed.
fn end_value(cn: &NurbsCurve, wn: &NurbsCurve, s: &NetSurface, t: f64) -> Result<Option<f64>> {
    let at = Ivl::from(t);
    let c = curve_derivs_over(cn, at, 0, None)?;
    let w = curve_derivs_over(wn, at, 0, None)?;
    let (Some(c0), Some(_)) = (c.first().copied(), w.first()) else {
        return Ok(None);
    };
    let surf = s.partials(&w, 0, 0)?.0.at(0, 0);
    Ok(norm_upper(minus(c0, surf)))
}

/// [`piece`], the end values taken from `ends` (the value at a parameter, by its bits) where
/// the piece before or after this one has evaluated it, and kept there: a bisection cuts a
/// piece at its middle, and the two halves, like two pieces side by side, evaluate the same
/// end value at the parameter they share, which is the same number each time.
pub fn piece_with_ends(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    s: &NetSurface,
    a: f64,
    b: f64,
    ends: &mut std::collections::HashMap<u64, Option<f64>>,
) -> Result<Option<PieceBound>> {
    let mut largest = 0.0_f64;
    for t in [a, b] {
        let g = if let Some(g) = ends.get(&t.to_bits()) {
            *g
        } else {
            let g = end_value(cn, wn, s, t)?;
            ends.insert(t.to_bits(), g);
            g
        };
        let Some(g) = g else {
            return Ok(None);
        };
        largest = largest.max(g);
    }
    let span = Ivl::new(a, b);
    let cd = curve_derivs_over(cn, span, 2, None)?;
    let wd = uv_derivs_over(wn, span, 2)?;
    let (Some(c1), Some(c2)) = (cd.get(1), cd.get(2)) else {
        return Ok(None);
    };
    let h = Ivl::from(b) - Ivl::from(a);
    let term = second_term(s, &wd, *c1, *c2, h, false)?;
    Ok(term.and_then(|(term, slack)| PieceBound::with(largest, term, slack)))
}

/// A proved upper bound on the distance from the curve `curve` to the surface `surface`
/// over its parameters `[lo, hi]` (within its domain), where `uv` is a B-spline of parameters `(u, v, 0)` (the correspondence
/// `W`, on the curve's own parameter). A piece closes once its second term is at most a
/// thousandth of its end values or `floor` (the caller's scale: a hundredth of the gap it
/// expects, below which an excess in the bound changes nothing; a nearest point is found only
/// to some 1e-8 of a parameter, which the bound carries as well). A piece that cannot be cut
/// further is bounded as it stands, so the result is a bound however the pieces ended; `None`
/// when some piece has no bound at all.
///
/// The first pieces are also cut at every [`kinks`] of `C` and of `W` inside `[lo, hi]`:
/// the second-order term bounds `|g − ℓ|` (`ℓ` the chord of the end values) by `h² / 8 sup
/// |g''|` only where `g` is C¹, and the spans' second derivatives, hulled over a piece,
/// know nothing of a jump in the first (a corner of `C` between two pieces' ends would be
/// missed). No piece then has a corner of either inside it: it ends on the corner instead.
///
/// # Errors
///
/// Cancellation (polled at every piece), and the unported statuses of the evaluations.
pub fn certified_gap(
    k: &Kernel,
    curve: &BSplineCurve,
    uv: &BSplineCurve,
    surface: &NetSurface,
    range: [f64; 2],
    first_pieces: usize,
    floor: f64,
) -> Result<Option<f64>> {
    certified_gap_within(
        k,
        curve,
        uv,
        surface,
        range,
        first_pieces,
        floor,
        f64::NEG_INFINITY,
        None,
    )
}

/// [`certified_gap`] for a caller that only needs the bound where it is above `enough`: a piece
/// whose bound is at most `enough` closes as it stands ([`bisect`]), so the bound is `None`
/// where [`certified_gap`]'s is (but for the pieces it did not cut), at most `enough` where
/// every piece's is, and otherwise the bound of the pieces as they closed. An `enough` of
/// `f64::NEG_INFINITY` is [`certified_gap`].
///
/// With `unbounded`, the flag is set when some piece the bisection evaluated had no bound (and
/// was cut further): the caller can tell a bound from pieces that all had one.
#[allow(clippy::too_many_arguments)]
pub fn certified_gap_within(
    k: &Kernel,
    curve: &BSplineCurve,
    uv: &BSplineCurve,
    surface: &NetSurface,
    [lo, hi]: [f64; 2],
    first_pieces: usize,
    floor: f64,
    enough: f64,
    unbounded: Option<&Cell<bool>>,
) -> Result<Option<f64>> {
    let (Ok(cn), Ok(wn)) = (NurbsCurve::of(curve), NurbsCurve::of(uv)) else {
        return Ok(None);
    };
    let (Some(&d0), Some(&d1)) = (cn.u.get(cn.p), cn.u.get(cn.n)) else {
        return Ok(None);
    };
    if !(lo.is_finite() && hi.is_finite() && d0 <= lo && lo < hi && hi <= d1) {
        return Ok(None);
    }
    let mut corners = kinks(&cn, lo, hi);
    corners.extend(kinks(&wn, lo, hi));
    corners.sort_by(f64::total_cmp);
    corners.dedup();
    // (the end value at a parameter, which the pieces on either side of it both evaluate)
    let mut ends: std::collections::HashMap<u64, Option<f64>> = std::collections::HashMap::new();
    bisect(
        [lo, hi],
        first_pieces,
        &corners,
        CLOSE_RELATIVE,
        floor,
        [enough, f64::INFINITY],
        None,
        |a, b| {
            k.check_cancelled(OP)?;
            let bound = piece_with_ends(&cn, &wn, surface, a, b, &mut ends);
            if let Some(flag) = unbounded {
                if !matches!(bound, Ok(Some(_))) {
                    flag.set(true);
                }
            }
            bound
        },
    )
}

/// The bisection of `[lo, hi]` that bounds a gap `max |g|` from `piece`'s [`PieceBound`] of
/// each piece (the piece's bound its end values plus its second term with the slack): a piece
/// closes as [`PieceBound::closes`] says (its second term small against its end values or
/// `floor`, and its slack too unless the cut that made it no longer shrank it), and one that
/// cannot be cut further is bounded as it stands. `None` when some piece has no bound at all. Once a closed piece's bound is above
/// `over`, so is the whole bound, and the bisection stops there with an infinite bound (an
/// `over` of `f64::INFINITY` never stops it): the pieces before it are cut exactly as without
/// it, so the comparison of the bound with `over` is the same.
///
/// A piece whose bound is at most `enough` closes as it stands (an `enough` of
/// `f64::NEG_INFINITY` never closes one): for a caller that only asks whether the bound is at
/// most `enough`, the pieces cut further would only tighten what already answers it.
///
/// The first pieces are also cut at every point of `corners` (sorted, distinct) inside
/// `(lo, hi)`, so no first piece has one inside it ([`certified_gap`] passes the curves'
/// [`kinks`]).
///
/// `budget` is the most pieces the bisection may make while it may still show the bound at most
/// `enough`, [`MAX_PIECES`] when `None`. Without one a piece left open when the pieces run out
/// is bounded as it stands, as one cut to the deepest; with one, the gap is then not enclosed
/// (`None`): a caller that only acts on a bound at most a few times its tolerance can afford
/// neither the whole budget nor the looser bound for a gap just within `enough`, which only
/// fine pieces close below it.
///
/// With a budget, the pieces already proved are not cut further. Every end value a piece
/// evaluates is part of the bound of a piece that closes, and no cut lowers it (a cut piece's
/// halves evaluate the same ends), so the bound is at least the largest end value `seen` so far:
/// - a piece whose bound is at most `seen` closes as it stands, since cutting it cannot lower
///   the bound, and closing it keeps the bound's value;
/// - once `seen` is above `over`, so is the bound: it is infinite at once;
/// - once `seen` is above `enough`, the bound is not at most `enough` whatever the cuts, and
///   the pieces still open bound a gap the caller acts on: they get the whole [`MAX_PIECES`],
///   not the budget, which only stops the search for a bound at most `enough`. The pieces the
///   budget stopped before (whatever the order the pieces were reached in) are set aside, and
///   cut on once the other pieces are done if `seen` is then above `enough`; if it is not,
///   the gap is not enclosed.
pub fn bisect(
    range: [f64; 2],
    first_pieces: usize,
    corners: &[f64],
    relative: f64,
    floor: f64,
    limits: [f64; 2],
    budget: Option<usize>,
    piece: impl FnMut(f64, f64) -> Result<Option<PieceBound>>,
) -> Result<Option<f64>> {
    bisect_with_ends(
        range,
        first_pieces,
        corners,
        relative,
        floor,
        limits,
        budget,
        piece,
        None,
    )
}

/// Not upstream (#19889): [`bisect`], with `ends` (where given) the end value at a parameter
/// that `piece` takes as the end value there: `Some(g)` where `piece` evaluates `g` there
/// (its piece's end values are then the largest of its two and `0`), `None` (or an error
/// other than a cancellation) where it bounds no piece ending there.
///
/// With `ends`, a budget, `over` infinite and `enough` at least `0`, the bisection stops at
/// once with no bound (`None`) where [`bisect`] is sure to: once the budget stops a piece
/// while the bound may still be at most `enough`, no piece is cut further until the largest
/// end value `seen` is above `enough` (each piece still on the stack is bounded or set aside
/// as it stands); where no end value of those pieces is above `enough`, `seen` stays at most
/// `enough`, the pieces set aside stay so, and the gap is not enclosed whatever the pieces'
/// bounds (`over` infinite: no bound stops it first). Only the end values are evaluated for
/// that, not the pieces' second terms: a trim the budget stops on pieces cut at every knot of
/// its reparametrisation (thousands of first pieces) evaluates one piece, not all (the
/// `crashes/2992` union bounds 510 such cut passes, 666k pieces, 50 s of its 58 s). Where an
/// end value is above `enough`, the bisection goes on as [`bisect`]'s.
///
/// # Errors
///
/// Those of `piece`, and a cancellation from `ends`.
pub fn bisect_with_ends(
    range: [f64; 2],
    first_pieces: usize,
    corners: &[f64],
    relative: f64,
    floor: f64,
    limits: [f64; 2],
    budget: Option<usize>,
    piece: impl FnMut(f64, f64) -> Result<Option<PieceBound>>,
    ends: Option<&mut dyn FnMut(f64) -> Result<Option<f64>>>,
) -> Result<Option<f64>> {
    let (outcome, _) = bisect_core(
        range,
        first_pieces,
        corners,
        relative,
        floor,
        limits,
        budget,
        false,
        false,
        piece,
        ends,
    )?;
    Ok(match outcome {
        BisectOutcome::Proved(bound) => Some(bound),
        BisectOutcome::ExceedsOver => Some(f64::INFINITY),
        BisectOutcome::BudgetStopped | BisectOutcome::Unproved => None,
    })
}

/// The parameters strictly inside `(lo, hi)` where the curve `cn` may not be C²: its interior
/// knots of multiplicity at least its degree less one (at a knot of multiplicity `m` a curve of
/// degree `p` is C^(p−m), *The NURBS Book* P3.2), [`kinks`] among them, in increasing order.
pub fn bends(cn: &NurbsCurve, lo: f64, hi: f64) -> Vec<f64> {
    repeated_knots(cn, lo, hi, cn.p.saturating_sub(1).max(1))
}

/// A proved upper bound on `sup |C(t) − S(W(t))|` over `t` in `range`, for the 3D curve
/// `curve` (`C`), a B-spline `uv` of parameters `(u, v, 0)` on the same parameter (`W`: a
/// UV curve or trim of `C` on the surface), and `surface` (`S`): how far the curve strays
/// from the surface's image of its UV curve — the bound [`certified_gap`] encloses on the
/// surface's net, plus, for a cone (or cylinder), the distance from the net to the point the
/// formula gives over `W`'s box ([`cone_net_offset`], rounded up), so the bound is on the
/// surface and not only its net (not upstream, tangency-labs/solidcraft#18166, #21600). For
/// a surface kept as the net of a definition (a blend's or a sweep's), `S` is the net: the
/// caller adds the net's own bound. `floor` is the caller's scale, as for
/// [`curve_face_gap_bound`].
///
/// `None` when the gap is not enclosed: an empty, unordered or not finite `range`, a
/// surface that is not a NURBS net or whose net's parameters are not the surface's
/// ([`NetSurface::of`], probed at `W`'s ends and middle), a `W` that cannot be evaluated,
/// or a piece the bisection cannot bound.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn curve_uv_gap_bound(
    k: &Kernel,
    curve: &BSplineCurve,
    uv: &BSplineCurve,
    surface: &Surface,
    range: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    let [lo, hi] = range;
    if !(lo.is_finite() && hi.is_finite() && lo < hi && floor.is_finite() && floor >= 0.0) {
        return Ok(None);
    }
    let mut probe = Vec::new();
    for t in [lo, 0.5 * (lo + hi), hi] {
        let Ok(w) = uv.evaluate_point(t) else {
            return Ok(None);
        };
        probe.push(Point2::new(w.x, w.y));
    }
    let surface = surface.clone_for_evaluation()?;
    let Some(net) = NetSurface::of(k, &surface, &probe)? else {
        return Ok(None);
    };
    // (#21600 review: the bound is on the net's image; a cone's distance off its net added)
    let Some(off) = cone_net_offset(k, &surface, &net, Some(uv))? else {
        return Ok(None);
    };
    let gap = certified_gap(k, curve, uv, &net, range, FIRST_PIECES, floor)?;
    Ok(gap.and_then(|g| plus_net_offset(g, off)))
}

/// A proved lower bound on `|C(t) − S(W(t))|` at the one parameter `t`, for the curves and
/// surface of [`curve_uv_gap_bound`]: the same enclosures of `C(t)`, `W(t)` and the net's
/// point over the box `W(t)` encloses, every rounding included, and the norm's lower end,
/// less, for a cone (or cylinder), the distance from the net to the formula over that box
/// ([`cone_net_offset`], rounded down). It bounds the supremum [`curve_uv_gap_bound`]
/// encloses of the surface from below (not upstream, tangency-labs/solidcraft#18195, #21600,
/// a witness for ranking two gaps).
///
/// `None` when the gap at `t` is not enclosed: `t` outside either curve's domain or not
/// finite, a surface that is not a NURBS net or whose net's parameters are not the
/// surface's (probed at `W(t)`), or a box `W(t)` too far past the net's end. A box past the
/// end by rounding has the continued polynomial's slack taken off.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn curve_uv_gap_lower_bound(
    k: &Kernel,
    curve: &BSplineCurve,
    uv: &BSplineCurve,
    surface: &Surface,
    t: f64,
) -> Result<Option<f64>> {
    // (the homogeneous points as stored, so the curves enclosed are the ones evaluated: a
    // rebuild from the Euclidean points rounds a rational point's `x w`)
    let (Some(cn), Some(wn)) = (
        polynomial_pieces::stored_nurbs(curve),
        polynomial_pieces::stored_nurbs(uv),
    ) else {
        return Ok(None);
    };
    let inside = |n: &NurbsCurve| matches!((n.u.get(n.p), n.u.get(n.n)), (Some(&d0), Some(&d1)) if d0 <= t && t <= d1);
    if !(t.is_finite() && inside(&cn) && inside(&wn)) {
        return Ok(None);
    }
    let Ok(w) = uv.evaluate_point(t) else {
        return Ok(None);
    };
    let surface = surface.clone_for_evaluation()?;
    let Some(net) = NetSurface::of(k, &surface, &[Point2::new(w.x, w.y)])? else {
        return Ok(None);
    };
    let at = Ivl::from(t);
    let c = curve_derivs_over(&cn, at, 0, None)?;
    let w = curve_derivs_over(&wn, at, 0, None)?;
    let Some(c0) = c.first().copied() else {
        return Ok(None);
    };
    // a box past the net's end (rounding of a parameter on the boundary) is the continued
    // polynomial `S~` there: `|C - S(clamp W)| >= |C - S~(W)| - slack`, the slack of
    // [`NetSurface::partials`] bounding `|S~(W) - S(clamp W)|`
    let (surf, slack) = match net.partials(&w, 1, 0) {
        Ok((p, slack)) => (p.at(0, 0), slack),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    // (#21600 review: the bound is on the net's image; a cone's distance off its net taken off)
    let Some(off) = cone_net_offset(k, &surface, &net, Some(uv))? else {
        return Ok(None);
    };
    let lower = norm_lower(minus(c0, surf)).map(|d| (Ivl::from(d) - Ivl::from(slack)).lo.max(0.0));
    Ok(lower.and_then(|d| minus_net_offset(d, off)))
}

/// A proved upper bound on the distance from every point of `curve` over its parameters
/// `range` to the surface of face `face` over that surface's parameter box: no point of the
/// curve there is farther from the surface. `floor` is the caller's scale (a hundredth of the
/// tolerance the bound is held to, below which a tighter bound changes nothing). Where an end
/// of the curve lies on a side of the surface collapsed to a point, the bound is the smaller of
/// those over the correspondence as dropped and with that end slid back ([`slid_ends`]).
///
/// `None` when the gap is not enclosed: a face without a surface or whose surface is not a
/// NURBS net ([`NetSurface::of`]), a curve point the surface cannot be dropped from, an empty
/// or unordered `range` or one past the curve's domain, or a piece of the curve the bisection
/// cannot bound.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling face; the kernel's unported and cancelled statuses.
pub fn curve_face_gap_bound(
    k: &Kernel,
    brep: &crate::topology::Brep,
    face: crate::topology::FaceId,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    curve_face_gap_bound_capped(k, brep, face, curve, range, floor, None)
}

/// [`curve_face_gap_bound`] for a curve on a face that may be closed round, as a tube's rim:
/// the same bound, but with every nearest point read on one side of the seam
/// ([`on_one_side_of_the_seam`]) before the correspondence is drawn through them.
///
/// A piece of such a curve that ends at the seam, or a hair past it, has points whose nearest
/// point is at either end of the closed parameter; a correspondence through a point at each end
/// runs round the whole face between them, and [`curve_face_gap_bound`] then answers the tube's
/// width. Here a piece that runs `h` past the seam is bounded by its distance from the face plus
/// at most `h`.
///
/// On a closed face the curve is also bounded in parts, cut where it may not be C² ([`bends`]),
/// and the largest bound is the answer. The nearest point's parameter runs at the curve's own
/// pace, so it bends where the curve's parameter does (a circle's at each quarter turn, between
/// the arcs its rational form is made of), and one cubic through points either side cuts that
/// corner: about 1e-5 of the radius for a whole circle's 257 points. That is no distance from
/// the face, only a poorer witness along it, but it grows with the ring, and past a radius of
/// 1 m it was more than a tube's sides are allowed (tangency-labs/solidcraft#35147 review).
///
/// On a face that is not closed the answer is [`curve_face_gap_bound`]'s exactly.
///
/// (A curve that runs on across the seam is still a caller's to cut there: its points past the
/// seam are all read at it.)
///
/// # Errors
///
/// As [`curve_face_gap_bound`].
pub fn curve_closed_face_gap_bound(
    k: &Kernel,
    brep: &crate::topology::Brep,
    face: crate::topology::FaceId,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    let [lo, hi] = range;
    if !(lo.is_finite() && hi.is_finite() && lo < hi && floor.is_finite() && floor >= 0.0) {
        return Ok(None);
    }
    let rec = brep.face(face)?;
    let Some(surface) = rec.surface.as_ref() else {
        return Ok(None);
    };
    let surface = surface.clone_for_evaluation()?;
    let domain = &rec.uv_domain;
    let mut cuts = vec![lo];
    if let Ok(cn) = NurbsCurve::of(curve) {
        let bends = bends(&cn, lo, hi);
        if !bends.is_empty() && is_closed_round(k, &surface, domain)? {
            // a part too short for its points to be told apart has no bound, and what a cubic
            // misses beside a bend that near an end is as short
            let whole = match (cn.u.get(cn.p), cn.u.get(cn.n)) {
                (Some(a), Some(b)) => b - a,
                _ => hi - lo,
            };
            let margin = BEND_MARGIN * whole;
            for t in bends {
                if cuts.last().is_some_and(|last| t - last > margin) && hi - t > margin {
                    cuts.push(t);
                }
            }
        }
    }
    cuts.push(hi);
    let mut worst = 0.0_f64;
    for w in cuts.windows(2) {
        let &[a, b] = w else {
            continue;
        };
        let part = [a, b];
        let Some((params, mut uvs)) = correspondence_samples(k, &surface, domain, curve, part)?
        else {
            return Ok(None);
        };
        on_one_side_of_the_seam(k, &surface, domain, &mut uvs)?;
        let gap = gap_over_samples_or_slid(k, &surface, curve, &params, &uvs, part, floor)?;
        let Some(gap) = gap else {
            return Ok(None);
        };
        worst = worst.max(gap);
    }
    Ok(Some(worst))
}

/// How near an end of the range (a fraction of the curve's whole parameter) a bend may be and
/// not cut it in [`curve_closed_face_gap_bound`].
const BEND_MARGIN: f64 = 1.0e-9;

/// Whether `surface` closes on itself over `domain` in either parameter.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
fn is_closed_round(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
) -> Result<bool> {
    use crate::nurbs::b_spline_surface::SurfParamType;
    for param in [SurfParamType::U, SurfParamType::V] {
        if crate::error::ignored(surface.is_closed(k, domain, param, None, false))?
            .is_some_and(|(closed, _)| closed)
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// [`curve_face_gap_bound`] for a caller that takes the bound only through a maximum with `cap`
/// (a width the caller needs for other reasons). `None` is the bound exactly. With a `cap`
/// the answer is `None` where [`curve_face_gap_bound`]'s is and the same bound where that is
/// above `cap`; otherwise it is a bound at most `cap`, not always the smallest one, so the
/// maximum with `cap` is the same either way. It is found in less work, in three steps:
///
/// - A bound at most half of `cap` over the correspondence, the bisection closing each piece
///   as soon as its own bound is at most that ([`certified_gap_within`]), the slid
///   correspondence ([`slid_ends`]) first. It answers only where every piece the bisection
///   evaluated had a bound: a piece with none (cut further, so that [`curve_face_gap_bound`]
///   could end on `None` below it) sends the call on to the exact steps. The halves of a
///   piece that closed are not evaluated, which is the margin: they lie in the box the piece
///   was bounded over, so a failure there would be a failure to evaluate inside a box the
///   piece already enclosed: not proved, and not met by the fixtures or the tests. The bound [`curve_face_gap_bound`] cuts the pieces
///   to is under the gap by no more than the closing rule leaves (a thousandth of the end
///   values and `floor`, a hundredth of the tolerance `cap` is under) and the pieces it
///   closes at are inside the ones this closes, so a bound at most half of `cap` is far from
///   the one that is above it.
/// - Else the bound over the slid correspondence, as [`curve_face_gap_bound`]'s, and where
///   that is at most `cap` it is the answer: the smaller of the two bounds is no larger.
/// - Else both bounds, as [`curve_face_gap_bound`]'s.
///
/// # Errors
///
/// As [`curve_face_gap_bound`].
pub fn curve_face_gap_bound_capped(
    k: &Kernel,
    brep: &crate::topology::Brep,
    face: crate::topology::FaceId,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
    cap: Option<f64>,
) -> Result<Option<f64>> {
    let [lo, hi] = range;
    if !(lo.is_finite() && hi.is_finite() && lo < hi && floor.is_finite() && floor >= 0.0) {
        return Ok(None);
    }
    let rec = brep.face(face)?;
    let Some(surface) = rec.surface.as_ref() else {
        return Ok(None);
    };
    let surface = surface.clone_for_evaluation()?;
    let Some((params, uvs)) = correspondence_samples(k, &surface, &rec.uv_domain, curve, range)?
    else {
        return Ok(None);
    };
    let bound_over =
        |uvs: &[Point2]| gap_over_samples(k, &surface, curve, &params, uvs, range, floor);
    let Some(cap) = cap else {
        return gap_over_samples_or_slid(k, &surface, curve, &params, &uvs, range, floor);
    };
    let slid = slid_ends(k, &surface, &uvs, floor)?;
    let enough = 0.5 * cap;
    if enough.is_finite() && enough > 0.0 {
        for uvs in slid.iter().chain(std::iter::once(&uvs)) {
            let unbounded = Cell::new(false);
            let g = gap_over_samples_within(
                k,
                &surface,
                curve,
                &params,
                uvs,
                range,
                floor,
                enough,
                Some(&unbounded),
            )?;
            // (a piece with no bound, cut further, may be one the bound below it would not
            // enclose either: only a bisection whose pieces all had one answers)
            if let Some(g) = g.filter(|g| *g <= enough && !unbounded.get()) {
                return Ok(Some(g));
            }
        }
    }
    let Some(slid) = slid else {
        return bound_over(&uvs);
    };
    // (on a face with a collapsed side the bound over the ends as dropped is often the looser
    // by orders of magnitude and the costlier: the slid one first)
    let other = bound_over(&slid)?;
    if let Some(g) = other.filter(|g| *g <= cap) {
        return Ok(Some(g));
    }
    let gap = bound_over(&uvs)?;
    Ok(match (gap, other) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    })
}

/// [`curve_face_gap_bound`]'s bound over the correspondence through the samples `uvs` at the
/// curve parameters `params` ([`correspondence`]); `None` where the surface has no net for
/// them, the interpolation fails or the gap is not enclosed.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
fn gap_over_samples(
    k: &Kernel,
    surface: &Surface,
    curve: &BSplineCurve,
    params: &[f64],
    uvs: &[Point2],
    range: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    gap_over_samples_within(
        k,
        surface,
        curve,
        params,
        uvs,
        range,
        floor,
        f64::NEG_INFINITY,
        None,
    )
}

/// [`gap_over_samples`] over the samples as given and, where an end lies on a collapsed side,
/// with that end slid back to its neighbour's parameter: either correspondence is a witness,
/// so the smaller bound holds ([`slid_ends`]).
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
fn gap_over_samples_or_slid(
    k: &Kernel,
    surface: &Surface,
    curve: &BSplineCurve,
    params: &[f64],
    uvs: &[Point2],
    range: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    let gap = gap_over_samples(k, surface, curve, params, uvs, range, floor)?;
    let Some(slid) = slid_ends(k, surface, uvs, floor)? else {
        return Ok(gap);
    };
    let other = gap_over_samples(k, surface, curve, params, &slid, range, floor)?;
    Ok(match (gap, other) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    })
}

/// [`gap_over_samples`] with the bisection closing a piece whose bound is at most `enough`
/// ([`certified_gap_within`], which sets `unbounded` when a piece it evaluated had no bound).
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
#[allow(clippy::too_many_arguments)]
fn gap_over_samples_within(
    k: &Kernel,
    surface: &Surface,
    curve: &BSplineCurve,
    params: &[f64],
    uvs: &[Point2],
    range: [f64; 2],
    floor: f64,
    enough: f64,
    unbounded: Option<&Cell<bool>>,
) -> Result<Option<f64>> {
    let Some(net) = NetSurface::of(k, surface, uvs)? else {
        return Ok(None);
    };
    let Some(correspondence) = interpolated_correspondence(params, uvs) else {
        return Ok(None);
    };
    // (#20643 review: the bound is on the net's image; a cone's distance off its net added)
    let Some(off) = cone_net_offset(k, surface, &net, Some(&correspondence))? else {
        return Ok(None);
    };
    let gap = certified_gap_within(
        k,
        curve,
        &correspondence,
        &net,
        range,
        FIRST_PIECES,
        floor,
        enough,
        unbounded,
    )?;
    Ok(gap.and_then(|g| plus_net_offset(g, off)))
}

/// Outward-rounded upper bound on the distance from `point` to the surface of `face`,
/// witnessed at `uv_hint` clamped into the face's `uv_domain`.
///
/// For any parameter `(u, v)` inside the face's surface domain, `dist(point, S_face) <=
/// |point - S_face(u, v)|`. Here `S_face(u, v)` is enclosed by the surface's NURBS net
/// (`NetSurface::of` or `NetSurface::of_exact`) plus any continuation slack and cone/cylinder
/// net-to-surface residual (`cone_net_residual_within`). Returns `None` when the inputs are
/// non-finite, the face has no surface or defined domain, or the surface cannot be enclosed.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling face; the kernel's unported and cancelled statuses.
pub fn point_face_gap_bound(
    k: &Kernel,
    brep: &crate::topology::Brep,
    face: crate::topology::FaceId,
    point: crate::math::Point3,
    uv_hint: Point2,
) -> Result<Option<f64>> {
    k.check_cancelled(OP)?;
    if !(point.x.is_finite()
        && point.y.is_finite()
        && point.z.is_finite()
        && uv_hint.x.is_finite()
        && uv_hint.y.is_finite())
    {
        return Ok(None);
    }
    let rec = brep.face(face)?;
    let (u_dom, v_dom) = (rec.uv_domain.u_interval(), rec.uv_domain.v_interval());
    let (u0, u1) = (u_dom.min(), u_dom.max());
    let (v0, v1) = (v_dom.min(), v_dom.max());
    if !(u0.is_finite()
        && u1.is_finite()
        && v0.is_finite()
        && v1.is_finite()
        && u0 <= u1
        && v0 <= v1)
    {
        return Ok(None);
    }
    let Some(surface) = rec.surface.as_ref() else {
        return Ok(None);
    };
    let surface = surface.clone_for_evaluation()?;
    let uv_dom = Point2::new(uv_hint.x.max(u0).min(u1), uv_hint.y.max(v0).min(v1));
    let mut net = match NetSurface::of(k, &surface, &[uv_dom])? {
        Some(n) => n,
        None => match NetSurface::of_exact(k, &surface, &[uv_dom])? {
            Some(n) => n,
            None => return Ok(None),
        },
    };
    let (nu, nv) = net.domain();
    let mut uv = uv_dom;
    let in_net = nu.lo <= uv.x && uv.x <= nu.hi && nv.lo <= uv.y && uv.y <= nv.hi;
    if !in_net {
        let (iu0, iu1) = (u0.max(nu.lo), u1.min(nu.hi));
        let (iv0, iv1) = (v0.max(nv.lo), v1.min(nv.hi));
        if iu0 <= iu1 && iv0 <= iv1 {
            uv = Point2::new(uv.x.max(iu0).min(iu1), uv.y.max(iv0).min(iv1));
            let Some(reprobed) = net.probed(k, &surface, &[uv])? else {
                return Ok(None);
            };
            net = reprobed;
        }
    }
    let (nu, nv) = net.domain();
    let outside_net = !(nu.lo <= uv.x && uv.x <= nu.hi && nv.lo <= uv.y && uv.y <= nv.hi);
    let lk = usize::from(outside_net);
    let box_uv = [V3 {
        x: Ivl::from(uv.x),
        y: Ivl::from(uv.y),
        z: Ivl::from(0.0),
    }];
    let (partials, slack) = match net.partials_about(&box_uv, lk, 0, [point.x, point.y, point.z]) {
        Ok(res) => res,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    if !slack.is_finite() {
        return Ok(None);
    }
    let diff = partials.at(0, 0);
    let Some(dist) = norm_upper(diff) else {
        return Ok(None);
    };
    let base = if slack > 0.0 {
        (Ivl::from(dist) + Ivl::from(slack)).hi
    } else {
        dist
    };
    if !base.is_finite() {
        return Ok(None);
    }
    let off = if net.offset.is_none() {
        let box_opt = Some([[uv.x, uv.x], [uv.y, uv.y]]);
        let Some(o) = net_to_surface_bound_within(k, &surface, &net.net, box_opt)? else {
            return Ok(None);
        };
        o
    } else {
        0.0
    };
    Ok(plus_net_offset(base, off))
}

/// Not upstream (#21600): `bound` less `off` ([`cone_net_offset`]) rounded down, at `0` where
/// it would go under (a distance is not negative), and `bound` as it is for an `off` of `0`
/// (an interval difference rounds outward, so taking `0` off would move it an ulp); `None`
/// where it is not finite.
pub(super) fn minus_net_offset(bound: f64, off: f64) -> Option<f64> {
    let b = if off > 0.0 {
        (Ivl::from(bound) - Ivl::from(off)).lo.max(0.0)
    } else {
        bound
    };
    b.is_finite().then_some(b)
}

/// Encloses a retained cubic screw rail's gap to the extended cylinder.
pub fn cubic_rail_cylinder_gap(
    k: &Kernel,
    cone: &crate::surface::cone::Cone,
    curve: &BSplineCurve,
) -> Result<Option<f64>> {
    let interval = curve.natural_interval();
    let Ok(curve) = NurbsCurve::of(curve) else {
        return Ok(None);
    };
    cone_residual::cone_curve_gap_bound(k, cone, &curve, [interval.min(), interval.max()])
}

/// Not upstream (tangency-labs/solidcraft#21215 review): [`curve_face_gap_bound_within`]
/// against a surface held by no face, `surface` with its nearest points dropped in `domain`
/// (a face's surface as extended past its boundary, which no B-rep face carries yet): the
/// same plane bound first, then the same bisection, with the same meaning of `floor`,
/// `enough` and `over`. `None` where the gap is not enclosed, as there, and also where the
/// bisection's depth or piece budget stops a piece open with its loose bound past `over` while
/// no end value is (there [`curve_face_gap_bound_within`] says infinite): infinite only where an
/// end value, or a piece closed tight, is past `over`. With `exact_offset`
/// (tangency-labs/solidcraft#29124), an offset of a surface with an exact net, which
/// [`NetSurface::of`] does not take, is bounded through that net ([`NetSurface::of_exact`]).
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
#[allow(clippy::too_many_arguments)]
pub fn curve_surface_gap_bound_within(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    exact_offset: bool,
) -> Result<Option<f64>> {
    let [lo, hi] = range;
    let valid = lo.is_finite() && hi.is_finite() && lo < hi && floor.is_finite() && floor >= 0.0;
    if !valid {
        return Ok(None);
    }
    k.check_cancelled(OP)?;
    let surface = surface.clone_for_evaluation()?;
    if enough.is_finite() {
        if let Ok(cn) = NurbsCurve::of(curve) {
            let inside = matches!(
                (cn.u.get(cn.p), cn.u.get(cn.n)),
                (Some(&d0), Some(&d1)) if d0 <= lo && hi <= d1
            );
            if inside {
                if let Some(g) = plane_face_gap_bound(k, &surface, &cn, range)? {
                    if g <= enough && g <= over {
                        return Ok(Some(g));
                    }
                }
            }
        }
    }
    let pieces = Cell::new(0_usize);
    bisected_surface_gap_bound(
        k,
        &surface,
        domain,
        curve,
        range,
        floor,
        [enough, over],
        &pieces,
        exact_offset,
        true,
    )
}

/// The correspondence `W` of `curve` over `[lo, hi]` on `surface` (module docs): a cubic
/// B-spline of parameters `(u, v, 0)` on the curve's own parameter, through the nearest points
/// in `domain` of [`CORRESPONDENCE_POINTS`] equally spaced points of the curve
/// ([`correspondence_samples`]), with the surface's net. `None` where a nearest point is not
/// found or the surface has no net whose parameters are the surface's ([`NetSurface::of`]).
///
/// # Errors
///
/// The kernel's unported and cancelled statuses; those of the curve's evaluation.
pub fn correspondence(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    curve: &BSplineCurve,
    range: [f64; 2],
) -> Result<Option<(NetSurface<'static>, BSplineCurve)>> {
    let Some((params, uvs)) = correspondence_samples(k, surface, domain, curve, range)? else {
        return Ok(None);
    };
    let Some(net) = NetSurface::of(k, surface, &uvs)? else {
        return Ok(None);
    };
    Ok(interpolated_correspondence(&params, &uvs).map(|w| (net, w)))
}

/// The cubic B-spline of parameters `(u, v, 0)` through `uvs` at the curve parameters
/// `params` (a correspondence, [`correspondence`]); `None` where the interpolation fails.
fn interpolated_correspondence(params: &[f64], uvs: &[Point2]) -> Option<BSplineCurve> {
    use crate::nurbs::crv_fit::p1::ParamMethod;
    let flat: Vec<crate::math::Vec3> = uvs
        .iter()
        .map(|uv| crate::math::Vec3::new(uv.x, uv.y, 0.0))
        .collect();
    BSplineCurve::interpolate_points(
        &flat,
        Some(params),
        3,
        None,
        None,
        false,
        ParamMethod::ChordLength,
    )
    .ok()
}

/// The [`CORRESPONDENCE_POINTS`] equally spaced parameters of `curve` over `[lo, hi]` and the
/// parameters in `domain` of their nearest points on `surface`; `None` where a nearest point is
/// not found.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses; those of the curve's evaluation.
fn correspondence_samples(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    curve: &BSplineCurve,
    [lo, hi]: [f64; 2],
) -> Result<Option<(Vec<f64>, Vec<Point2>)>> {
    use crate::curve::curve::Curve;
    use crate::error::ignored;
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;

    let evaluated = Curve::from(curve.clone_exact());
    let params: Vec<f64> = (0..CORRESPONDENCE_POINTS)
        .map(|i| {
            if i + 1 == CORRESPONDENCE_POINTS {
                hi
            } else {
                lo + (hi - lo) * (i as f64) / ((CORRESPONDENCE_POINTS - 1) as f64)
            }
        })
        .collect();
    // The nearest points are followed from the middle of the curve out to each end, each drop
    // started from its neighbour's: an end on a side of the net collapsed to one point (the apex
    // of a loft between curves that meet there) has every parameter of that side for its nearest
    // point, and a drop with nothing to start from takes any of them, so `W` would jump there
    // and run past the net. Continued from its neighbour it mostly takes the neighbour's, though
    // not always: the drop at such an end can still leave the neighbour's parameter.
    // [`curve_face_gap_bound`] then also bounds over the end slid back to it ([`slid_ends`]);
    // `seam_bound`, the other user of [`correspondence`], takes the samples as dropped. The
    // bound holds for any `W`, only whether the bisection closes depends on this.
    let n = params.len();
    let mid = n / 2;
    let order: Vec<(usize, Option<usize>)> = (mid..n)
        .map(|i| (i, (i > mid).then(|| i - 1)))
        .chain((0..mid).rev().map(|i| (i, Some(i + 1))))
        .collect();
    let mut found: Vec<Option<Point2>> = vec![None; n];
    for (i, from) in order {
        let Some(&t) = params.get(i) else {
            return Ok(None);
        };
        let guess = from.and_then(|j| found.get(j).copied().flatten());
        let Some(point) =
            ignored(evaluated.evaluate(k, t, 0, true, false))?.and_then(|d| d.into_iter().next())
        else {
            return Ok(None);
        };
        let opts = DropPointOptions {
            guess_uv: guess,
            ..DropPointOptions::default()
        };
        let Some(drop) = ignored(surface.drop_point::<NoObject>(k, point, domain, &opts))? else {
            return Ok(None);
        };
        if !drop.success {
            return Ok(None);
        }
        if let Some(slot) = found.get_mut(i) {
            *slot = Some(drop.result_uv);
        }
    }
    let uvs: Vec<Point2> = found.into_iter().flatten().collect();
    Ok(Some((params, uvs)))
}

/// Puts the correspondence samples `uvs` of a curve piece on one side of the seam of a closed
/// `surface`. The two ends of a closed parameter are one curve of the surface, so the points of
/// a piece that runs a hair past the seam drop at the other end of the parameter from the rest
/// (and one at the seam may drop at either); a cubic through neighbours read at opposite ends
/// runs across the whole parameter between them.
///
/// Followed out both ways from the sample farthest from the seam (the one whose side is surest),
/// a sample more than half the parameter's range from its neighbour is across the seam from it,
/// and is moved to the end of the range its neighbour is nearer: the seam itself, on the
/// neighbour's side. (Neighbouring samples on the same side are never that far apart: a piece
/// round the whole face steps by 1/256 of it.) Any correspondence inside the domain is a
/// witness, so the bound over the moved samples holds whatever was moved.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn on_one_side_of_the_seam(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    uvs: &mut [Point2],
) -> Result<()> {
    use crate::nurbs::b_spline_surface::SurfParamType;
    let (min, max) = (domain.min(), domain.max());
    for (param, lo, hi) in [
        (SurfParamType::U, min.x, max.x),
        (SurfParamType::V, min.y, max.y),
    ] {
        let along = |uv: &Point2| {
            if param == SurfParamType::U {
                uv.x
            } else {
                uv.y
            }
        };
        let half = 0.5 * (hi - lo);
        let jumps = |w: &[Point2]| matches!(w, [a, b] if (along(a) - along(b)).abs() > half);
        if !uvs.windows(2).any(jumps)
            || !crate::error::ignored(surface.is_closed(k, domain, param, None, false))?
                .is_some_and(|(closed, _)| closed)
        {
            continue;
        }
        let from_seam = |uv: &Point2| (along(uv) - lo).min(hi - along(uv));
        let surest = uvs
            .iter()
            .enumerate()
            .max_by(|a, b| from_seam(a.1).total_cmp(&from_seam(b.1)))
            .map_or(0, |(i, _)| i);
        // (the points by their places: Rattle gives both calls' iterators one lifetime)
        let follow = |uvs: &mut [Point2], places: &mut dyn Iterator<Item = usize>| {
            let mut last: Option<f64> = None;
            for place in places {
                let Some(uv) = uvs.get_mut(place) else { continue };
                let mut at = along(uv);
                if let Some(l) = last.filter(|l| (at - l).abs() > half) {
                    at = if l - lo < hi - l { lo } else { hi };
                    if param == SurfParamType::U {
                        uv.x = at;
                    } else {
                        uv.y = at;
                    }
                }
                last = Some(at);
            }
        };
        let len = uvs.len();
        follow(uvs, &mut (surest..len));
        follow(uvs, &mut (0..(surest + 1).min(len)).rev());
    }
    Ok(())
}

/// The correspondence samples `uvs` with each end slid back to its neighbour's parameter where
/// the surface moves by at most `floor` between the end's own parameters and the slid ones;
/// `None` where no end slides. An end on a side of the net collapsed to one point (the apex of
/// a loft between curves that meet there) has every parameter of that side for its nearest
/// point. A drop there can take another one than its neighbour's, and the cubic through the
/// samples then swings across the net between the last two: a line lying on its surface to
/// 1e-12, a side of a Boundary Surface triangle 6000 wide whose other side is collapsed, was
/// bounded at 11.6. The end slid keeps one of its own parameters and takes its neighbour's
/// other one. Any correspondence inside the net's box is a witness, so a bound over the slid
/// samples holds as well, and the caller keeps the smaller of the two; `floor` (the caller's
/// scale) only picks the ends worth that second bound: those where the surface stays put, as
/// on a collapsed side. ([`NetSurface::collapsed_sides`] names only a side whose control
/// points are one point exactly; a fitted net, a Gordon surface's sum of three, need not be.)
/// An end the surface cannot be evaluated at does not slide.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
fn slid_ends(
    k: &Kernel,
    surface: &Surface,
    uvs: &[Point2],
    floor: f64,
) -> Result<Option<Vec<Point2>>> {
    use crate::error::ignored;
    let n = uvs.len();
    if n < 2 {
        return Ok(None);
    }
    let mut slid = uvs.to_vec();
    let mut any = false;
    for (end, next) in [(0, 1), (n - 1, n - 2)] {
        let (Some(&r), Some(&g)) = (uvs.get(end), uvs.get(next)) else {
            return Ok(None);
        };
        let Some(at) = ignored(surface.evaluate_point(k, r))? else {
            continue;
        };
        // along v at the end's own u (a side at constant u), else along u at its own v
        for c in [Point2::new(r.x, g.y), Point2::new(g.x, r.y)] {
            if c == r {
                continue;
            }
            let Some(p) = ignored(surface.evaluate_point(k, c))? else {
                continue;
            };
            if (p - at).length() <= floor {
                if let Some(slot) = slid.get_mut(end) {
                    *slot = c;
                }
                any = true;
                break;
            }
        }
    }
    Ok(any.then_some(slid))
}

// ---- a curve piece against a point, a surface or a curve ------------------------------------

/// What [`curve_piece_gap_bound`] bounds a curve piece's distance to: a point, a surface
/// with the parameters of its points that correspond to the piece's two ends, or a curve
/// with the parameters of those points.
#[derive(Clone, Copy, Debug)]
pub enum PieceTarget<'a> {
    /// A fixed point.
    Point(crate::math::Point3),
    /// A surface and its parameters at the points matching the piece's first and last end.
    Surface(&'a Surface, [Point2; 2]),
    /// A curve and its parameters at the points matching the piece's first and last end.
    Curve(&'a Curve, [f64; 2]),
}

/// The NURBS data a curve evaluates over `[lo, hi]`, with the error bound of its points
/// against the curve's own: the B-spline a B-spline, ellipse, circle, hyperbola or parabola
/// evaluates (no error: it is that B-spline), and for a line the segment between its two
/// computed end points, within the bound of [`Line::segment_gap_over`] of the line at equal
/// parameters. `None` for other kinds, a NURB that is not
/// well formed, and a range outside the curve's domain.
fn piece_nurbs(curve: &Curve, [lo, hi]: [f64; 2]) -> Option<(NurbsCurve, f64)> {
    use crate::curve::curve::p2::CurveKind;
    let (cn, err) = match curve.kind() {
        CurveKind::Line(l) => {
            let ([p0, p1], err) =
                l.segment_gap_over(&crate::geom::extent1d::Extent1d::from_min_max(lo, hi))?;
            (
                NurbsCurve {
                    p: 1,
                    n: 2,
                    u: vec![lo, lo, hi, hi],
                    pw: vec![p0.x, p0.y, p0.z, 1.0, p1.x, p1.y, p1.z, 1.0],
                },
                err,
            )
        }
        CurveKind::BSpline(_)
        | CurveKind::Ellipse(_)
        | CurveKind::Hyperbola(_)
        | CurveKind::Parabola(_) => (NurbsCurve::of(curve.b_spline_base()?).ok()?, 0.0),
        _ => return None,
    };
    let (d0, d1) = (*cn.u.get(cn.p)?, *cn.u.get(cn.n)?);
    (lo.is_finite() && hi.is_finite() && d0 <= lo && lo <= hi && hi <= d1 && err.is_finite())
        .then_some((cn, err))
}

/// The distinct knots of `cn` strictly inside `(lo, hi)`, in order.
fn interior_knots(cn: &NurbsCurve, lo: f64, hi: f64) -> Vec<f64> {
    let mut out: Vec<f64> = cn.u.iter().copied().filter(|&u| lo < u && u < hi).collect();
    out.dedup();
    out
}

/// The target of one piece, prepared: its NURBS data, the parameter map from the piece's
/// curve parameter and the error bound of its points.
pub enum Prepared {
    Point(V3<Ivl>),
    Surface(NetSurface<'static>, [Point2; 2]),
    Curve(NurbsCurve, [f64; 2]),
}

/// The bound of one piece `[a, b]` of the curve against the target (a surface's with its slack
/// past its net, as [`second_term`]), `None` when some enclosure is not finite (module docs; the same chord bound as [`piece`] with the straight map in place of the
/// correspondence `W`). A target curve whose
/// knot lies inside the piece's image, or a surface only C^0 across a knot line the box
/// crosses, is bounded by the Lipschitz form, `h sup |g'|`.
fn target_piece(
    cn: &NurbsCurve,
    range: [f64; 2],
    target: &Prepared,
    a: f64,
    b: f64,
) -> Result<Option<PieceBound>> {
    if let Prepared::Surface(s, w) = target {
        return surface_piece(cn, range, s, *w, a, b, true);
    }
    let mut ends = 0.0_f64;
    for t in [a, b] {
        let at = Ivl::from(t);
        let Some(c0) = curve_derivs_over(cn, at, 0, None)?.first().copied() else {
            return Ok(None);
        };
        let q = match target {
            Prepared::Point(p) => *p,
            // (bounded by `surface_piece` above)
            Prepared::Surface(..) => return Ok(None),
            Prepared::Curve(dn, [s0, s1]) => {
                let s = clamp_ivl(along(at, range, [*s0, *s1]), *s0, *s1);
                let Some(d0) = curve_derivs_over(dn, s, 0, None)?.first().copied() else {
                    return Ok(None);
                };
                d0
            }
        };
        let Some(g) = norm_upper(minus(c0, q)) else {
            return Ok(None);
        };
        ends = ends.max(g);
    }
    let span = Ivl::new(a, b);
    let h = Ivl::from(b) - Ivl::from(a);
    let cd = curve_derivs_over(cn, span, 2, None)?;
    let (Some(c1), Some(c2)) = (cd.get(1).copied(), cd.get(2).copied()) else {
        return Ok(None);
    };
    // (g', g'') of g = c - target(w), the map straight (w'' = 0); `None` for the second
    // where it is not defined over the piece
    let (g1, g2) = match target {
        Prepared::Point(_) => (c1, Some(c2)),
        // (bounded by `surface_piece` above)
        Prepared::Surface(..) => return Ok(None),
        Prepared::Curve(dn, [s0, s1]) => {
            let w1 = slope(range, [*s0, *s1]);
            let s = clamp_ivl(along(span, range, [*s0, *s1]), *s0, *s1);
            let dd = curve_derivs_over(dn, s, 2, None)?;
            let (Some(d1), Some(d2)) = (dd.get(1).copied(), dd.get(2).copied()) else {
                return Ok(None);
            };
            // a knot of the target inside the image: its derivatives are hulled over two
            // pieces, the second-order bound needs one
            let kinked = !interior_knots(dn, s.lo, s.hi).is_empty();
            let g1 = minus(c1, scaled(d1, w1));
            let g2 = (!kinked).then(|| minus(c2, scaled(d2, w1 * w1)));
            (g1, g2)
        }
    };
    let term = if let Some(gpp) = g2 {
        let Some(m) = norm_upper(gpp) else {
            return Ok(None);
        };
        (h * h * Ivl::from(m) * Ivl::from(0.125)).hi
    } else {
        let Some(m) = norm_upper(g1) else {
            return Ok(None);
        };
        (h * Ivl::from(m)).hi
    };
    Ok(term.is_finite().then(|| PieceBound::exact(ends, term)))
}

/// Not upstream (WR-410): a proved upper bound on the distance from every point of `curve`
/// between its parameters `t[0]` and `t[1]` (either order) to `target`: no point of that
/// piece is farther from the target. A surface or curve target is matched to the piece by
/// the straight map from `t` onto its own parameters at the two ends (a witness only:
/// `dist(c(t), S) <= |c(t) - S(w(t))|` for any `w`, so the map decides how tight the bound
/// is, never whether it holds), and the bound is that of [`certified_gap`]'s module docs: the
/// larger end value plus `h^2 / 8 sup |g''|` per piece, the pieces cut at the curve's knots
/// and bisected, every value enclosed in outward-rounded intervals. Bisection stops once the
/// bound passes `limit` (it is then returned) or closes below `floor`. Against a cone (or
/// cylinder) the piece is bounded to the target's net, and the distance from the whole net to
/// the formula ([`cone_net_offset`], rounded up) is added, so the bound is the surface's
/// (#21600).
///
/// `None` when no bound is made: a curve kind without NURBS data ([`piece_nurbs`]), a range
/// or target range outside its curve's domain, a surface without a net matching it at the
/// two parameters (`NetSurface::of`), or a piece the bisection cannot bound.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn curve_piece_gap_bound(
    k: &Kernel,
    curve: &Curve,
    t: [f64; 2],
    target: PieceTarget<'_>,
    floor: f64,
    limit: f64,
) -> Result<Option<f64>> {
    let [t0, t1] = t;
    if !(t0.is_finite() && t1.is_finite() && t0 != t1 && floor >= 0.0) {
        return Ok(None);
    }
    // the piece runs from lo to hi; the target's ends follow it
    let (lo, hi, flip) = if t0 < t1 {
        (t0, t1, false)
    } else {
        (t1, t0, true)
    };
    let Some((cn, err)) = piece_nurbs(curve, [lo, hi]) else {
        return Ok(None);
    };
    let (prepared, target_err, net_off) = match target {
        PieceTarget::Point(p) => {
            let p = V3 {
                x: Ivl::from(p.x),
                y: Ivl::from(p.y),
                z: Ivl::from(p.z),
            };
            (Prepared::Point(p), 0.0, 0.0)
        }
        PieceTarget::Surface(s, [w0, w1]) => {
            let ends = if flip { [w1, w0] } else { [w0, w1] };
            let Some(net) = NetSurface::of(k, s, &ends)? else {
                return Ok(None);
            };
            // (#21600 review: the bound is to the net's image; a cone's distance off its net
            // over the whole net added, the two ends giving no box to hold the trim in)
            let Some(off) = cone_net_offset(k, s, &net, None)? else {
                return Ok(None);
            };
            (Prepared::Surface(net, ends), 0.0, off)
        }
        PieceTarget::Curve(c, [s0, s1]) => {
            let ends = if flip { [s1, s0] } else { [s0, s1] };
            let Some((dn, derr)) = piece_nurbs(c, [ends[0].min(ends[1]), ends[0].max(ends[1])])
            else {
                return Ok(None);
            };
            (Prepared::Curve(dn, ends), derr, 0.0)
        }
    };
    let range = [lo, hi];
    let mut cuts = vec![lo];
    cuts.extend(interior_knots(&cn, lo, hi));
    cuts.push(hi);
    // (each piece with its parent's slack, infinite for a first piece)
    let mut stack: Vec<(f64, f64, u32, f64)> = cuts
        .windows(2)
        .rev()
        .filter_map(|w| match *w {
            [a, b] => Some((a, b, 0, f64::INFINITY)),
            _ => None,
        })
        .collect();
    // (a target's own rounding first, then a cone's residual, each rounded up; a target that
    // adds neither gives the bound it gave before)
    let Some(extra) = plus_net_offset(err + target_err, net_off) else {
        return Ok(None);
    };
    let mut worst = 0.0_f64;
    let mut made = stack.len();
    while let Some((a, b, depth, parent)) = stack.pop() {
        let mid = 0.5 * (a + b);
        let last = depth >= MAX_DEPTH || !(a < mid && mid < b) || made + 2 > MAX_PIECES;
        let mut slack = f64::INFINITY;
        match target_piece(&cn, range, &prepared, a, b) {
            Ok(Some(p)) => {
                let bound = (Ivl::from(p.ends) + Ivl::from(p.with_slack) + Ivl::from(extra)).hi;
                if !bound.is_finite() {
                    return Ok(None);
                }
                // (past the limit at an end: no cut can bring it back)
                if (Ivl::from(p.ends) + Ivl::from(extra)).hi > limit {
                    return Ok(Some(bound));
                }
                if last || p.closes(parent, CLOSE_RELATIVE, floor) {
                    worst = worst.max(bound);
                    continue;
                }
                slack = p.slack;
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(None) | Err(_) => {
                if last {
                    return Ok(None);
                }
            }
        }
        made += 2;
        stack.push((mid, b, depth + 1, slack));
        stack.push((a, mid, depth + 1, slack));
    }
    Ok(worst.is_finite().then_some(worst))
}

/// A bound on `|S(p) - S(q)|` for the surface `s` and UV points `p`, `q` within `d` of each
/// other in each coordinate, both within `d` of the segment between the UV points `ends` (a UV
/// line's NURB, so `d` its [`line_evaluation_slack`]): what a UV line's analytic evaluation
/// adds to the bound [`trim_image_gap_bound`] gives for its NURB. On a plane it is
/// [`plane_uv_lipschitz`] times `d`. On another surface with an exact net
/// ([`NetSurface::of_exact`], probed at `ends`), the net's first partials are enclosed in
/// interval arithmetic over the segment's box widened by `d` ([`NetSurface::partials`]),
/// which holds `p`, `q` and the segment between them: the net is continuous and piecewise
/// polynomial there, so `|S~(p) - S~(q)| <= (sup |S_u| + sup |S_v|) d` along that segment,
/// `S~` the net with its end spans continued past the net. Where the box overshoots the net
/// (a seam on the domain's boundary, its parameters a rounding out), the surface is taken at
/// the clamped point as the gap bound takes it, within the partials' slack of `S~` at each of
/// `p` and `q`: twice the slack is added. `None` for a surface without an exact net, `ends`
/// that are not polynomial points, a box the partials refuse, or numbers not finite.
///
/// Not upstream (#18923): the WR-450 certificate of the UV lines a copied analytic face keeps.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn uv_line_slack_on_surface(
    k: &Kernel,
    s: &Surface,
    ends: &[crate::nurbs::math::CPoint],
    d: f64,
) -> Result<Option<f64>> {
    use crate::nurbs::math::NOW;
    use crate::surface::surface::SurfaceKind;
    if matches!(s.kind(), SurfaceKind::Plane(_)) {
        return Ok(plane_uv_lipschitz(s, ends, d)
            .map(|l| l * d * (1.0 + 4.0 * f64::EPSILON))
            .filter(|x| x.is_finite()));
    }
    if !(d.is_finite() && d >= 0.0) || ends.is_empty() {
        return Ok(None);
    }
    let mut u = Ivl::new(f64::INFINITY, f64::NEG_INFINITY);
    let mut v = u;
    let mut probes = Vec::new();
    for c in ends {
        if !(c.w == NOW || c.w == 1.0) || !(c.x.is_finite() && c.y.is_finite()) {
            return Ok(None);
        }
        let du = Ivl::from(c.x) - Ivl::from(d);
        let dv = Ivl::from(c.y) - Ivl::from(d);
        let eu = Ivl::from(c.x) + Ivl::from(d);
        let ev = Ivl::from(c.y) + Ivl::from(d);
        u = Ivl::new(u.lo.min(du.lo), u.hi.max(eu.hi));
        v = Ivl::new(v.lo.min(dv.lo), v.hi.max(ev.hi));
        probes.push(Point2::new(c.x, c.y));
    }
    let Some(net) = NetSurface::of_exact(k, s, &probes)? else {
        return Ok(None);
    };
    let w = V3 {
        x: u,
        y: v,
        z: Ivl::from(0.0),
    };
    let Ok((p, slack)) = net.partials(&[w], 1, 0) else {
        return Ok(None);
    };
    let (Some(su), Some(sv)) = (norm_upper(p.at(1, 0)), norm_upper(p.at(0, 1))) else {
        return Ok(None);
    };
    let bound =
        ((Ivl::from(su) + Ivl::from(sv)) * Ivl::from(d) + Ivl::from(2.0) * Ivl::from(slack)).hi;
    Ok(bound.is_finite().then_some(bound))
}

/// A proved upper bound on the distance between the curve `curve` (`C`, an edge's curve) over
/// its parameters `range` (`[lo, hi]`) and the image `S(W)` of the UV trim `uv` (`W`, on the
/// same parameters) on `surface` (`S`), in both directions: every point of the image is within
/// the bound of the curve and every point of the curve within it of the image (their Hausdorff
/// distance), so within it of the surface: what an edge's tolerance must cover for that trim.
/// `floor` is the caller's scale (below it a tighter bound changes nothing, as for
/// [`curve_face_gap_bound`]).
///
/// The two curves are compared through a reparametrisation `ψ` of `[lo, hi]` onto itself
/// ([`reparametrisation`]), continuous with `ψ(lo) = lo` and `ψ(hi) = hi`: for each `s`,
/// `dist(S(W(s)), C) <= |C(ψ(s)) - S(W(s))|`, and since `ψ` takes every value of `[lo, hi]`,
/// every `C(t)` is `C(ψ(s))` for some `s`, within the same of the image. The same-parameter
/// gap `|C(t) - S(W(t))|` would bound it too, but it also counts how far the two parameters
/// slip along the curve, which follows the fit's tolerance rather than the geometry.
/// `max |C(ψ) - S(W)|` is enclosed as [`certified_gap`] encloses its gap, with the chain rule
/// for `C o ψ`: the surface's exact NURBS net (an analytic surface's, or the B-spline's own),
/// the curve's, the trim's and `ψ`'s NURBS data, every coefficient in rounded interval
/// arithmetic, plus the rounding of a line's analytic evaluation ([`exact_curve_data`]).
///
/// An offset surface of a surface with an exact net is enclosed as the offset of that net
/// ([`NetSurface::of_exact`]): the trims a thickening or a shell refits while its faces are
/// still offsets are bounded as on any other face (#18219).
///
/// `None` when the bound is not enclosed: a surface without an exact net
/// ([`NetSurface::of_exact`]: a procedural blend or sweep, a step surface, an offset of
/// another kind ...) or whose net is not parameterised as the surface, a curve or trim of another kind than a B-spline,
/// an ellipse or a line, an empty or unordered `range`
/// or one past either curve's domain, a piece of the trim whose box runs past the net, or a
/// piece the bisection cannot bound.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn trim_image_gap_bound(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    trim_image_gap_bound_up_to(k, surface, curve, uv, range, floor, f64::INFINITY)
}

/// [`trim_image_gap_bound`] for a caller that only asks whether the bound is above `over`: the
/// same bound where it is at most `over`, and `Some(f64::INFINITY)` as soon as a piece shows it
/// is above it, without bounding the rest. Every piece before that one is cut exactly as in
/// [`trim_image_gap_bound`], so the answer to that question is the same.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn trim_image_gap_bound_up_to(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    over: f64,
) -> Result<Option<f64>> {
    trim_image_gap_bound_within(
        k,
        surface,
        curve,
        uv,
        range,
        floor,
        [f64::NEG_INFINITY, over],
        None,
    )
}

/// Not upstream (#20373): the bound [`trim_image_gap_bound_within`] takes at once for a trim
/// whose image has the curve's own structure ([`structured_trim_gap_bound`], the curve's slack
/// added), whatever the fit: `None` where the pair has no such structure.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn structured_trim_image_gap_bound(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
) -> Result<Option<f64>> {
    let Some(p) = TrimPair::of(k, surface, curve, uv, range)? else {
        return Ok(None);
    };
    structured_pair_bound(k, &p.cn, p.c_slack, &p.wn, &p.net, range, false, || {
        net_to_surface_bound_within(k, surface, &p.net.net, nurbs_uv_box(&p.wn))
    })
}

/// Not upstream (#22467): the extracted before/after exact data and rounding room of a rigid
/// move's trim pair ([`moved_pair_data`]), so `cover_moved_edge` builds each [`TrimPair`]
/// once and reuses the extracted data for any pre-move or direct post-move bound it runs.
pub struct MovedTrimPair {
    pub room: f64,
    pub range: [f64; 2],
    pub before: TrimPair,
    pub after: TrimPair,
}

impl MovedTrimPair {
    /// The rounding room `δc + δs + slack + residual` of [`moved_pair_data`].
    pub const fn room(&self) -> f64 {
        self.room
    }

    /// Bounds the pair before the move using its already-extracted [`TrimPair`]. With a piece
    /// `budget`, enables endpoint short-circuiting (`collapse_unproved`), returning
    /// [`TrimBoundOutcome::BudgetStopped`] if the cap stops the bisection while all evaluated
    /// endpoints stay within `limits[0]`. `any_within_enough` is true only when the caller
    /// treats every proved bound at most `limits[0]` identically (allowing the same-parameter
    /// structured and identity-correspondence fast paths).
    pub fn bound_before(
        &self,
        k: &Kernel,
        surface: &Surface,
        curve: &Curve,
        uv: &Curve,
        floor: f64,
        limits: [f64; 2],
        budget: Option<usize>,
        any_within_enough: bool,
    ) -> Result<TrimBoundOutcome> {
        if !(floor.is_finite() && floor >= 0.0) {
            return Ok(TrimBoundOutcome::Unproved);
        }
        bound_trim_pair(
            k,
            surface,
            curve,
            uv,
            self.range,
            floor,
            limits,
            budget,
            Correspondence::Fitted,
            budget.is_some(),
            any_within_enough,
            false,
            true,
            true,
            &self.before,
        )
    }

    /// Bounds the pair after the move using its already-extracted [`TrimPair`].
    pub fn bound_after(
        &self,
        k: &Kernel,
        surface: &Surface,
        curve: &Curve,
        uv: &Curve,
        floor: f64,
        limits: [f64; 2],
        budget: Option<usize>,
        any_within_enough: bool,
    ) -> Result<TrimBoundOutcome> {
        if !(floor.is_finite() && floor >= 0.0) {
            return Ok(TrimBoundOutcome::Unproved);
        }
        bound_trim_pair(
            k,
            surface,
            curve,
            uv,
            self.range,
            floor,
            limits,
            budget,
            Correspondence::Fitted,
            budget.is_some(),
            any_within_enough,
            false,
            true,
            false,
            &self.after,
        )
    }
}

/// Extracts the before/after [`TrimPair`]s and rounding room of a move for reuse in
/// `cover_moved_edge` ([`MovedTrimPair`]).
pub fn moved_pair_data(
    k: &Kernel,
    before: (&Surface, &Curve, &Curve),
    after: (&Surface, &Curve, &Curve),
    range: [f64; 2],
    m: [[f64; 4]; 4],
) -> Result<Option<MovedTrimPair>> {
    let (s0, c0, w0) = before;
    let (s1, c1, w1) = after;
    let Some(p0) = TrimPair::of(k, s0, c0, w0, range)? else {
        return Ok(None);
    };
    let Some(p1) = TrimPair::of(k, s1, c1, w1, range)? else {
        return Ok(None);
    };
    if p0.wn != p1.wn || p0.net.offset.is_some() || p1.net.offset.is_some() {
        return Ok(None);
    }
    let (a0, a1) = (&p0.cn, &p1.cn);
    if a0.p != a1.p || a0.n != a1.n || a0.u != a1.u {
        return Ok(None);
    }
    let (n0, n1) = (&p0.net.net, &p1.net.net);
    if n0.p != n1.p || n0.q != n1.q || n0.nu != n1.nu || n0.nv != n1.nv || n0.u != n1.u {
        return Ok(None);
    }
    if n0.v != n1.v || !trim_within_knots(&p1.wn, n1) {
        return Ok(None);
    }
    let Some(count) = n0.nu.checked_mul(n0.nv) else {
        return Ok(None);
    };
    let (Some(dc), Some(ds)) = (
        moved_points_room(&a0.pw, &a1.pw, a0.n, m),
        moved_points_room(&n0.pw, &n1.pw, count, m),
    ) else {
        return Ok(None);
    };
    // (#20643: the cone residual windowed to the trim's UV box, as the trim-image bound takes it)
    let Some(residual) = bisection_residual(k, s1, &p1.net, nurbs_uv_box(&p1.wn))? else {
        return Ok(None);
    };
    let room = Ivl::from(dc) + Ivl::from(ds) + Ivl::from(p1.c_slack) + Ivl::from(residual);
    if !room.hi.is_finite() {
        return Ok(None);
    }
    Ok(Some(MovedTrimPair {
        room: room.hi,
        range,
        before: p0,
        after: p1,
    }))
}

/// Not upstream (#19910): an upper bound on the spectral norm of the upper 3x3 block `L` of
/// `m` ([`moved_pair_data`]): `‖L‖² = λmax(LᵀL) <= 1 + ‖LᵀL - I‖`, and the spectral norm of
/// the symmetric `LᵀL - I` is at most its Frobenius norm, enclosed. `None` unless finite.
pub fn affine_linear_norm_upper(m: [[f64; 4]; 4]) -> Option<f64> {
    let [[a, b, c, _], [d, e, f, _], [g, h, i, _], _] = m;
    let col = |x: f64, y: f64, z: f64| V3 {
        x: Ivl::from(x),
        y: Ivl::from(y),
        z: Ivl::from(z),
    };
    let (x, y, z) = (col(a, d, g), col(b, e, h), col(c, f, i));
    let one = Ivl::from(1.0);
    let sq = |v: Ivl| {
        let m = Ivl::from(v.mag());
        m * m
    };
    let diagonal = sq(dot(x, x) - one) + sq(dot(y, y) - one) + sq(dot(z, z) - one);
    let off = sq(dot(x, y)) + sq(dot(x, z)) + sq(dot(y, z));
    let frobenius = (diagonal + Ivl::from(2.0) * off).sqrt();
    let norm = (one + Ivl::from(frobenius.hi)).sqrt().hi;
    norm.is_finite().then_some(norm)
}

/// Not upstream (WR-450, #18923): a proved upper bound on the same-parameter gap
/// `sup |C(t) - S(W(t))|` over `t` in `range`, for the curve `curve` (`C`), its UV trim `uv`
/// (`W`) and `surface` (`S`): how far the trim's image at each parameter is from the curve's
/// point at that same parameter. It is [`trim_image_gap_bound_within`]'s bisection with `ψ`
/// the identity (degree 1 from `(lo, lo)` to `(hi, hi)`, its evaluation enclosed as any `ψ`'s),
/// so it also counts how far the two parameters slip along the curve: the bound for a trim
/// that is to stand where the edge's parameter pairs it with its other trims (both faces'
/// trims evaluated at one edge parameter, as a volume enclosure's strips and a vertex's
/// sectors take them), which a Hausdorff bound does not give (fillet1019's corner round
/// extended for a defeature: a trim within 4.2e-4 of its edge as a curve, 5.9e-3 from it at
/// equal parameters). The gap it bounds is at least the trim's distance from the curve as a
/// set, which [`trim_image_gap_bound_within`] bounds (the two computed bounds need not be
/// ordered). As there, a trim whose image has the curve's own structure is bounded by the
/// control points at once where that bound is at most `enough` (#22034), here at equal
/// parameters (`structured_trim_gap_bound_as`). `floor`,
/// `enough`, `over` and `budget` mean what they mean there. `None` only where the pair has no
/// exact data (a surface with no exact net at the trim, a curve without exact data, a UV
/// line, whose rounding moves its parameters, a range outside either curve's domain) or the
/// floor is not finite; a pair with exact data whose gap it does not enclose (a net whose
/// own distance from the surface is not enclosed among them, a bisection that does not
/// enclose a piece, or a slack that is not finite) gets `Some(f64::INFINITY)`, since nothing
/// proves that gap.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn trim_same_parameter_gap_bound_within(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
) -> Result<Option<f64>> {
    trim_gap_bound_with(
        k,
        surface,
        curve,
        uv,
        range,
        floor,
        [enough, over],
        budget,
        Correspondence::SameParameter,
        false,
        false,
        false,
    )
}

/// Not upstream (#17740): the most parts [`refined_ratio_bound`] cuts one piece of
/// [`trim_same_parameter_gap_bound_near`]'s composition into.
const NEAR_RATIO_PIECES: usize = 64;

/// Not upstream (#17740): [`trim_same_parameter_gap_bound_within`] for a caller that takes a
/// proved bound within `floor` of the gap as readily as the tightest one: first the composed
/// bound ([`composed_trim_gap_bound`], a curve and a trim that are chains of rational Bézier
/// segments on a net of rational Bézier patches, as an arc and its trim on a turned part's
/// cylinder, cone or plane are), each piece's ratio refined ([`refined_ratio_bound`]) down to
/// `enough` or to within `floor` of the largest gap its parts' ends show, the curve's slack
/// and the net's distance to the surface added as [`structured_pair_bound`] adds them. Where
/// that bound is at most `enough` it is the answer, as [`trim_same_parameter_gap_bound_within`]
/// takes any bound at most `enough`; elsewhere (no such structure, or a bound past `enough`,
/// which need not be within `floor` of the gap) the answer is
/// [`trim_same_parameter_gap_bound_within`]'s, without a piece budget.
/// The composed bound costs a few polynomial products per piece, where the bisection
/// evaluates the pair's derivatives on hundreds of pieces for a gap near `enough`.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn trim_same_parameter_gap_bound_near(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
) -> Result<Option<f64>> {
    if floor.is_finite() && floor >= 0.0 && enough.is_finite() && !over.is_nan() {
        if let Some(pair) = TrimPair::of(k, surface, curve, uv, range)? {
            if pair.net.offset.is_none() {
                if let Some(off) =
                    bisection_residual(k, surface, &pair.net, nurbs_uv_box(&pair.wn))?
                {
                    let mut target = Ivl::from(enough) - Ivl::from(pair.c_slack);
                    if off > 0.0 {
                        target = target - Ivl::from(off);
                    }
                    let refine = Refine {
                        target: target.lo,
                        floor,
                        pieces: NEAR_RATIO_PIECES,
                    };
                    let composed = composed_trim_gap_bound_with(
                        k,
                        &pair.cn,
                        &pair.wn,
                        &pair.net.net,
                        range,
                        Some(refine),
                    )?;
                    if let Some(bound) =
                        composed.and_then(|g| net_bound_on_surface(g, pair.c_slack, off))
                    {
                        if bound <= enough {
                            return Ok(Some(bound));
                        }
                    }
                }
            }
        }
    }
    trim_same_parameter_gap_bound_within(k, surface, curve, uv, range, floor, [enough, over], None)
}

/// [`trim_image_gap_bound_within`] for `cover_moved_edge`'s structure-changed fallback so its
/// bisection pieces are counted in [`crate::kernel::WorkCounters::move_trim_bisection_pieces`].
/// Both fallback call sites treat every proved bound at most `enough` identically (covered /
/// no raise) and lift a piece `budget` to [`MAX_PIECES`] automatically whenever an evaluated
/// endpoint exceeds `enough`.
pub fn trim_image_gap_bound_for_move(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
) -> Result<Option<f64>> {
    if !(floor.is_finite() && floor >= 0.0) {
        return Ok(None);
    }
    if enough.is_finite()
        && enough >= 0.0
        && matches!(uv.kind(), crate::curve::curve::CurveKind::BSpline(_))
    {
        if let Some(bound) =
            plane_affine_trim_gap_bound(surface, curve, uv, range, enough.min(over))
        {
            if bound <= enough && bound <= over {
                k.check_cancelled(OP)?;
                return Ok(Some(bound));
            }
        }
    }
    let Some(pair) = TrimPair::of(k, surface, curve, uv, range)? else {
        return Ok(None);
    };
    let outcome = bound_trim_pair(
        k,
        surface,
        curve,
        uv,
        range,
        floor,
        [enough, over],
        budget,
        Correspondence::Fitted,
        budget.is_some(),
        true,
        false,
        true,
        false,
        &pair,
    )?;
    Ok(match outcome {
        TrimBoundOutcome::Proved(bound) => Some(bound),
        TrimBoundOutcome::ExceedsOver => Some(f64::INFINITY),
        TrimBoundOutcome::BudgetStopped | TrimBoundOutcome::Unproved => None,
    })
}

/// Not upstream (WR-450, #18923): [`trim_image_gap_bound`] for an edge curve that is a curve
/// on a surface, `C(r) = S_c(W_c(r))` (`CrvOnSurf`: its UV curve `W_c` on its own surface
/// `S_c`, as it evaluates), against the trim `uv` (`W`) on `surface` (`S`). The same
/// reparametrised bisection: for each piece `[a, b]` of the trim's parameter `s`, the gap
/// `g = C(ψ(s)) - S(W(s))` is at most its end values plus `h^2 / 8 sup |g''|` (or `h sup |g'|`
/// where either side may not be C^1 inside the piece), with the curve side's derivatives
/// lifted by the chain rule from `W_c`'s NURBS data (enclosed over the range `ψ` sweeps) and
/// `S_c`'s exact net's partials over the box `W_c` sweeps there ([`NetSurface::partials`]):
/// `C' = S_u u' + S_v v'`, `C'' = S_uu u'^2 + 2 S_uv u'v' + S_vv v'^2 + S_u u'' + S_v v''`.
/// Each net's slack past its end is added to the piece (and to its end values), and each
/// net's own distance to its surface ([`bisection_residual`]) to the bound. Every
/// coefficient is in outward-rounded interval arithmetic.
///
/// `None` when it is not enclosed: `curve` not a curve on a surface, either UV curve without
/// exact data (or one evaluated with rounding, a UV line's), a surface without an exact net,
/// a range past either UV curve's domain or not finite, or a piece the bisection cannot
/// bound. The work is [`bisect`]'s, bounded by [`MAX_PIECES`].
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn crv_on_surf_trim_gap_bound(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    use crate::curve::curve::CurveKind;
    use crate::error::ignored;

    let CurveKind::CrvOnSurf(cos) = curve.kind() else {
        return Ok(None);
    };
    let [lo, hi] = range;
    if !(floor.is_finite() && floor >= 0.0 && lo.is_finite() && hi.is_finite() && lo < hi) {
        return Ok(None);
    }
    k.check_cancelled(OP)?;
    let (Some((wc, wc_slack)), Some((wn, w_slack))) = (
        exact_curve_data(cos.uv_curve(), true)?,
        exact_curve_data(uv, true)?,
    ) else {
        return Ok(None);
    };
    // (the trim exact; the curve's UV curve exact, or a UV line enclosed as its NURB with
    // its analytic evaluation's slack, `wc_slack` apart in UV, carried to `S_c`)
    if w_slack != 0.0 {
        return Ok(None);
    }
    let line_slack = if wc_slack == 0.0 {
        0.0
    } else {
        let CurveKind::Line(l) = cos.uv_curve().kind() else {
            return Ok(None);
        };
        let nurb = l.base_with_nurb()?;
        let Ok(ends) = nurb.control_points() else {
            return Ok(None);
        };
        match uv_line_slack_on_surface(k, cos.surface(), ends, wc_slack)? {
            Some(x) => x,
            None => return Ok(None),
        }
    };
    let within = |n: &NurbsCurve| match (n.u.get(n.p), n.u.get(n.n)) {
        (Some(&d0), Some(&d1)) => d0 <= lo && hi <= d1,
        _ => false,
    };
    if !(within(&wc) && within(&wn)) {
        return Ok(None);
    }
    let probes = |c: &Curve| -> Result<Option<Vec<Point2>>> {
        let mut out = Vec::new();
        for i in 0..TRIM_PROBES {
            let t = if i + 1 == TRIM_PROBES {
                hi
            } else {
                lo + (hi - lo) * (i as f64) / ((TRIM_PROBES - 1) as f64)
            };
            let Some(p) = ignored(c.evaluate_point(k, t))? else {
                return Ok(None);
            };
            out.push(Point2::new(p.x, p.y));
        }
        Ok(Some(out))
    };
    let (Some(face_probes), Some(curve_probes)) = (probes(uv)?, probes(cos.uv_curve())?) else {
        return Ok(None);
    };
    let (Some(face_net), Some(curve_net)) = (
        NetSurface::of_exact(k, surface, &face_probes)?,
        NetSurface::of_exact(k, cos.surface(), &curve_probes)?,
    ) else {
        return Ok(None);
    };
    let (Some(r_face), Some(r_curve)) = (
        bisection_residual(k, surface, &face_net, None)?,
        bisection_residual(k, cos.surface(), &curve_net, None)?,
    ) else {
        return Ok(None);
    };
    let residual = (Ivl::from(r_face) + Ivl::from(r_curve)).hi;
    if !residual.is_finite() {
        return Ok(None);
    }
    let knots: Vec<f64> = wc.u.iter().chain(wn.u.iter()).copied().collect();
    let Some(psi) = reparametrisation(k, surface, curve, uv, range, &knots, floor)? else {
        return Ok(None);
    };
    if !kinks(&psi, lo, hi).is_empty() {
        return Ok(None);
    }
    let curve_kinks = kinks(&wc, lo, hi);
    let trim_kinks = kinks(&wn, lo, hi);
    let add = |a: f64, b: f64| (Ivl::from(a) + Ivl::from(b)).hi;
    // (the gap at one trim parameter, both nets' slacks past their ends added)
    let endpoint = |t: f64| -> Result<Option<f64>> {
        let at = Ivl::from(t);
        let Some(r) = psi_over(&psi, at, 0, range)? else {
            return Ok(None);
        };
        let Some(&r0) = r.first() else {
            return Ok(None);
        };
        let wcp = curve_derivs_over(&wc, r0, 0, None)?;
        let w = curve_derivs_over(&wn, at, 0, None)?;
        if wcp.is_empty() || w.is_empty() {
            return Ok(None);
        }
        let (cp, c_slack) = curve_net.partials(&wcp, 0, 0)?;
        let (sp, s_slack) = face_net.partials(&w, 0, 0)?;
        let Some(g) = norm_upper(minus(cp.at(0, 0), sp.at(0, 0))) else {
            return Ok(None);
        };
        let g = add(add(g, c_slack), s_slack);
        Ok(g.is_finite().then_some(g))
    };
    let piece = |a: f64, b: f64| -> Result<Option<PieceBound>> {
        let mut ends = 0.0_f64;
        for t in [a, b] {
            let Some(g) = endpoint(t)? else {
                return Ok(None);
            };
            ends = ends.max(g);
        }
        let span = Ivl::new(a, b);
        let Some(r) = psi_over(&psi, span, 2, range)? else {
            return Ok(None);
        };
        let (Some(&r0), Some(&p1), Some(&p2)) = (r.first(), r.get(1), r.get(2)) else {
            return Ok(None);
        };
        let wcd = uv_derivs_over(&wc, r0, 2)?;
        let wd = uv_derivs_over(&wn, span, 2)?;
        let (Some(c1w), Some(c2w), Some(w1)) = (wcd.get(1), wcd.get(2), wd.get(1)) else {
            return Ok(None);
        };
        let (u1, v1) = (c1w.x, c1w.y);
        let (u2, v2) = (c2w.x, c2w.y);
        // (the curve side's first two derivatives in `r`, where `S_c` is C^1 across every
        // knot line the box crosses; else its first alone, the one-sided partials hulled)
        let lifted = match curve_net.partials(&wcd, 2, 1) {
            Ok((p, slack)) => {
                let c1 = plus(scaled(p.at(1, 0), u1), scaled(p.at(0, 1), v1));
                let mut c2 = scaled(p.at(2, 0), u1 * u1);
                c2 = plus(c2, scaled(p.at(1, 1), Ivl::from(2.0) * u1 * v1));
                c2 = plus(c2, scaled(p.at(0, 2), v1 * v1));
                c2 = plus(c2, scaled(p.at(1, 0), u2));
                c2 = plus(c2, scaled(p.at(0, 1), v2));
                (c1, Some(c2), slack)
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {
                let (p, slack) = curve_net.partials(&wcd, 1, 0)?;
                let c1 = plus(scaled(p.at(1, 0), u1), scaled(p.at(0, 1), v1));
                (c1, None, slack)
            }
        };
        let (c1, c2, c_slack) = lifted;
        let cp = scaled(c1, p1);
        let h = Ivl::from(b) - Ivl::from(a);
        let corner = trim_kinks.iter().any(|&x| a < x && x < b)
            || curve_kinks.iter().any(|&x| r0.lo < x && x < r0.hi);
        match c2 {
            Some(c2) if !corner => {
                let cpp = plus(scaled(c2, p1 * p1), scaled(c1, p2));
                let Some((term, slack)) = second_term(&face_net, &wd, cp, cpp, h, false)? else {
                    return Ok(None);
                };
                Ok(PieceBound::with(ends, term, add(slack, c_slack)))
            }
            _ => {
                let (p, slack) = face_net.partials(&wd, 1, 0)?;
                let sw = plus(scaled(p.at(1, 0), w1.x), scaled(p.at(0, 1), w1.y));
                let Some(m) = norm_upper(minus(cp, sw)) else {
                    return Ok(None);
                };
                Ok(PieceBound::with(
                    ends,
                    h * Ivl::from(m),
                    add(slack, c_slack),
                ))
            }
        }
    };
    let Some(gap) = bisect(
        range,
        FIRST_PIECES,
        &trim_kinks,
        CLOSE_RELATIVE,
        floor,
        [f64::NEG_INFINITY, f64::INFINITY],
        None,
        |a, b| {
            k.check_cancelled(OP)?;
            piece(a, b)
        },
    )?
    else {
        return Ok(None);
    };
    let bound = add(add(gap, residual), line_slack);
    Ok(bound.is_finite().then_some(bound))
}

/// Not upstream (#18923): [`trim_image_gap_bound`] for a B-spline trim whose domain
/// `[d0, d1]` ends inside `range` while the curve's domain holds all of it. Such a trim is
/// evaluated clamped (out-of-bounds evaluation off: `BSplineCurve::evaluate_point`), so on
/// `[lo, d0]` it is `W(d0)` and on `[d1, hi]` it is `W(d1)`, both points of the image over
/// `[d0', d1'] = [max(lo, d0), min(hi, d1)]`. That inner range is bounded by
/// [`trim_image_gap_bound`] at `B`, its reparametrisation fixing its ends, so
/// `|C(d0') - S(W(d0'))| <= B`; a curve point `C(t)` with `t` in a sliver is then within
/// `|C(t) - C(d0')| + B` of the image, and `|C(t) - C(d0')| <= (d0' - lo) max |C'|` over the
/// sliver ([`curve_derivs_over`], the curve's exact data), plus twice the curve's slack
/// (its evaluation's distance from that data at either point). The bound is `B` plus the
/// larger sliver's term, every step rounded up.
///
/// `None` where the trim is not such a B-spline (out-of-bounds evaluation on, or its domain
/// holds `range`), the curve's exact data or domain does not hold `range`, the inner range
/// is empty, or [`trim_image_gap_bound`] encloses nothing on it.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn clamped_trim_gap_bound(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    [lo, hi]: [f64; 2],
    floor: f64,
) -> Result<Option<f64>> {
    use crate::curve::curve::CurveKind;

    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return Ok(None);
    }
    let CurveKind::BSpline(bs) = uv.kind() else {
        return Ok(None);
    };
    if bs.is_out_of_bounds_enabled() {
        return Ok(None);
    }
    let (Some((cn, c_slack)), Some((wn, _))) =
        (exact_curve_data(curve, false)?, exact_curve_data(uv, true)?)
    else {
        return Ok(None);
    };
    let (Some(&c0), Some(&c1), Some(&d0), Some(&d1)) = (
        cn.u.get(cn.p),
        cn.u.get(cn.n),
        wn.u.get(wn.p),
        wn.u.get(wn.n),
    ) else {
        return Ok(None);
    };
    if !(c0 <= lo && hi <= c1) || (d0 <= lo && hi <= d1) {
        return Ok(None);
    }
    let (a, b) = (lo.max(d0), hi.min(d1));
    if a.partial_cmp(&b) != Some(core::cmp::Ordering::Less) {
        return Ok(None);
    }
    let Some(inner) = trim_image_gap_bound(k, surface, curve, uv, [a, b], floor)? else {
        return Ok(None);
    };
    let mut worst = Ivl::from(0.0);
    for (s0, s1) in [(lo, a), (b, hi)] {
        if s0.partial_cmp(&s1) != Some(core::cmp::Ordering::Less) {
            continue;
        }
        let d = curve_derivs_over(&cn, Ivl::new(s0, s1), 1, None)?;
        let Some(m) = d.get(1).copied().and_then(norm_upper) else {
            return Ok(None);
        };
        let term = (Ivl::from(s1) - Ivl::from(s0)) * Ivl::from(m)
            + Ivl::from(c_slack)
            + Ivl::from(c_slack);
        if term.hi > worst.hi {
            worst = term;
        }
    }
    let bound = (Ivl::from(inner) + worst).hi;
    Ok(bound.is_finite().then_some(bound))
}
