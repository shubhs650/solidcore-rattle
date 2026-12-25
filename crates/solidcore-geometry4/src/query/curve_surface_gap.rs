// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap` has in this crate, besides all that the crates below have under this name.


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
use crate::blend::fillet_section::station::knot;
use crate::blend::fillet_section::station::nurbs_partials;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::blend::fillet_section::station::Partials;
use crate::curve::line::Line;
use crate::geom::certificates::Certificate;
use crate::geom::certificates::Rigor;
use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_piece, partials_over_piece_memo, MiddleMemo, Shift,
};
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::trim_row_gap::bezier_chain;
use crate::surface::surface::trim_row_gap::end_row;
use crate::surface::surface::trim_row_gap::minus;
use crate::surface::surface::trim_row_gap::norm_upper;
use crate::surface::surface::trim_row_gap::point_of;
use crate::surface::surface::trim_row_gap::psi_shift;
use crate::surface::surface::trim_row_gap::row_lipschitz;
use crate::{Result, SolidError};
pub mod polynomial_pieces;

/// A direction's knot samples (parameter, spacing, span index) and its slack.
/// A direction's pieces of a box, its overshoot, and the part past a knot line taken as an
/// overshoot with the span the surface truly has there (`NetSurface::partials`).
pub type KnotSamples = (Vec<(f64, f64, usize)>, f64, Option<(f64, f64, usize)>);

pub const OP: &str = "query::curve_surface_gap";

/// The most pieces the bisection may make before the gap is called not enclosed.
pub const MAX_PIECES: usize = 1 << 15;
/// The deepest bisection of one piece.
pub const MAX_DEPTH: u32 = 30;

#[cfg(feature = "test-support")]
std::thread_local! {
    /// A test's lower depth limit for [`bisected_surface_gap_bound`] ([`with_depth_cap`]).
    pub static DEPTH_CAP: Cell<Option<u32>> = const { Cell::new(None) };
}

/// The deepest bisection of one piece in [`bisected_surface_gap_bound`]: [`MAX_DEPTH`], or a
/// test's cap ([`with_depth_cap`]), which stops a bisection open as the budget would.
pub fn surface_bisection_depth() -> u32 {
    #[cfg(feature = "test-support")]
    if let Some(cap) = DEPTH_CAP.with(Cell::get) {
        return cap;
    }
    MAX_DEPTH
}
/// A piece is closed once its second-order term is at most this fraction of its end values.
pub const CLOSE_RELATIVE: f64 = 1.0e-3;
/// ... or at most this absolute amount, whatever the caller's floor: below any tolerance a
/// model carries.
pub const CLOSE_ABSOLUTE: f64 = 1.0e-13;
/// Points of the curve the correspondence `W` passes through (their nearest points on the
/// surface): only how close `W` stays to the nearest point, so how tight the bound is, depends
/// on it, never whether it holds.
pub const CORRESPONDENCE_POINTS: usize = 257;
/// Pieces the bisection starts from.
pub const FIRST_PIECES: usize = 32;
/// The most pieces the identity-correspondence fast path in [`bound_trim_pair`] may spend
/// before falling back to [`reparametrisation`]: two full halvings of [`FIRST_PIECES`]
/// (`32 + 64 + 128 = 224`) fit within `256`.
pub const IDENTITY_FAST_PIECES: usize = 256;
/// Outcome of a certified trim-image gap bound ([`MovedTrimPair::bound_before`],
/// [`MovedTrimPair::bound_after`]): distinguishes a budget-stopped bisection whose evaluated
/// endpoints stayed within `enough` from a gap proved past `over` or structurally unenclosed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrimBoundOutcome {
    /// A proved finite upper bound at most `over`.
    Proved(f64),
    /// Proved to exceed `over`.
    ExceedsOver,
    /// Stopped by the caller's piece `budget` while every evaluated endpoint stayed within
    /// `enough`: the true gap may still lie within `over`.
    BudgetStopped,
    /// Not enclosed (not due to the piece `budget`).
    Unproved,
}

impl TrimBoundOutcome {
    /// The outcome as the kernel's certificates keep it ([`crate::geom::certificates`]): a proved
    /// bound as itself (never negative), the other outcomes as `-1`, `-2` and `-3`.
    pub fn to_certificate(self) -> f64 {
        match self {
            Self::Proved(bound) => bound,
            Self::ExceedsOver => -1.0,
            Self::BudgetStopped => -2.0,
            Self::Unproved => -3.0,
        }
    }

    /// The outcome [`Self::to_certificate`] kept as `value`.
    #[allow(clippy::float_cmp)] // the three codes are exact
    pub fn from_certificate(value: f64) -> Self {
        if value == -1.0 {
            Self::ExceedsOver
        } else if value == -2.0 {
            Self::BudgetStopped
        } else if value == -3.0 {
            Self::Unproved
        } else {
            Self::Proved(value)
        }
    }
}

/// The digest of every word of `net` (its degrees, counts, knots and homogeneous control
/// points, bit for bit) that [`trim_bound_key`] keys a bound by.
pub fn net_digest(net: &Nurbs) -> crate::geom::content::ContentId {
    let mut d = crate::geom::content::Digest::new();
    d.tag(0x7E7D);
    d.usize(net.p);
    d.usize(net.q);
    d.usize(net.nu);
    d.usize(net.nv);
    d.f64s(&net.u);
    d.f64s(&net.v);
    d.f64s(&net.pw);
    d.finish()
}

/// The identity reparametrisation `ψ(s) = s` over `[r0, r1]` (degree 1, two control points,
/// no interior knots).
pub fn identity_psi([r0, r1]: [f64; 2]) -> NurbsCurve {
    NurbsCurve {
        p: 1,
        n: 2,
        u: vec![r0, r0, r1, r1],
        pw: vec![r0, 0.0, 0.0, 1.0, r1, 0.0, 0.0, 1.0],
    }
}

/// Whether `psi` is the identity over its domain `[lo, hi]`: of degree 1 with two control
/// points of weight 1 whose values are `lo` and `hi` ([`identity_psi`]). Then
/// `ψ(s) = ((hi - s) lo + (s - lo) hi) / (hi - lo) = s` exactly, whatever built it.
pub fn is_identity(psi: &NurbsCurve) -> bool {
    let (&[lo, lo_again, hi_again, hi], &[first, _, _, w0, last, _, _, w1]) =
        (psi.u.as_slice(), psi.pw.as_slice())
    else {
        return false;
    };
    psi.p == 1
        && psi.n == 2
        && lo == lo_again
        && hi_again == hi
        && lo < hi
        && first == lo
        && last == hi
        && w0 == 1.0
        && w1 == 1.0
}

pub fn is_far_from_origin(net: &Nurbs) -> bool {
    pw_is_far_from_origin(&net.pw)
}

pub fn curve_is_far_from_origin(cn: &NurbsCurve) -> bool {
    pw_is_far_from_origin(&cn.pw)
}

pub fn curve_derivs_for_gap(cn: &NurbsCurve, s: Ivl, ld: usize) -> Result<Vec<V3<Ivl>>> {
    if curve_is_far_from_origin(cn) {
        curve_derivs_over_centred(cn, s, ld, None)
    } else {
        curve_derivs_over(cn, s, ld, None)
    }
}

/// [`NetCopies`]'s data, with a number no other seed has (a worker's net is kept by it).
pub struct NetSeed {
    pub id: u64,
    pub net: Nurbs,
    pub ends: EndContinuation,
    pub offset: Option<Ivl>,
    pub far_from_origin: bool,
}

/// `sqrt(x^2 + y^2 + z^2)` of an enclosure, a lower bound (each component's least
/// magnitude); `None` unless finite.
pub fn norm_lower(v: V3<Ivl>) -> Option<f64> {
    let sq = |a: Ivl| {
        let m = if a.lo > 0.0 {
            a.lo
        } else if a.hi < 0.0 {
            -a.hi
        } else {
            0.0
        };
        let m = Ivl::from(m);
        m * m
    };
    let s = sq(v.x) + sq(v.y) + sq(v.z);
    let lo = s.sqrt().lo.max(0.0);
    (v.x.is_finite() && v.y.is_finite() && v.z.is_finite() && lo.is_finite()).then_some(lo)
}

pub fn scaled(v: V3<Ivl>, a: Ivl) -> V3<Ivl> {
    V3 {
        x: v.x * a,
        y: v.y * a,
        z: v.z * a,
    }
}

pub fn plus(a: V3<Ivl>, b: V3<Ivl>) -> V3<Ivl> {
    V3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}

/// A cut that keeps at least this share of its piece's slack has stopped shrinking it: the
/// slack is the overshoot of the piece's UV box past its net's end, which a shorter piece
/// halves while the box is wider than the trim's own overshoot, and keeps once it is not
/// ([`PieceBound::closes`]).
const SLACK_KEPT: f64 = 0.75;

/// The bound of one piece of a bisection: its end values, its second-order term, the
/// surface's slack past its net, and the term with the slack added (`h² / 8 sup |g''| +
/// slack`, rounded up), the piece's bound being the end values plus the last.
#[derive(Clone, Copy)]
pub struct PieceBound {
    pub ends: f64,
    pub term: f64,
    pub slack: f64,
    pub with_slack: f64,
}

impl PieceBound {
    /// A piece of no slack (`with_slack` the term itself).
    pub fn exact(ends: f64, term: f64) -> Self {
        Self {
            ends,
            term,
            slack: 0.0,
            with_slack: term,
        }
    }

    /// `term` (an enclosure, rounded up here) with `slack` added.
    pub fn with(ends: f64, term: Ivl, slack: f64) -> Option<Self> {
        let b = Self {
            ends,
            term: term.hi,
            slack,
            with_slack: (term + Ivl::from(slack)).hi,
        };
        (b.term.is_finite() && b.with_slack.is_finite()).then_some(b)
    }

    /// Whether the piece closes: its second term with the slack is at most a `relative` of
    /// its end values or `floor`; or its second term alone is and the cut that made it kept
    /// at least [`SLACK_KEPT`] of its parent's slack `parent` (infinite for a first piece):
    /// cutting it further would leave the slack as it is, so a piece held open by it would be
    /// cut down to [`MAX_DEPTH`] all along its stretch and spend the [`MAX_PIECES`] the other
    /// pieces need (#18166, `single_face_fillet1019_8`: a trim running past its surface's
    /// net, the slack 1.3e-6, held the bound at 0.098 for a gap of 2.2e-4). Closing decides
    /// only how tight the bound is, never whether it holds.
    pub fn closes(&self, parent: f64, relative: f64, floor: f64) -> bool {
        let at_most = (relative * self.ends).max(floor).max(CLOSE_ABSOLUTE);
        self.with_slack <= at_most
            || (self.term <= at_most && self.slack > 0.0 && self.slack >= SLACK_KEPT * parent)
    }
}

/// `ψ`'s value and derivatives up to `ld` over `t`, its value clamped to `range`: `ψ` is a
/// non-rational B-spline whose control values lie in `range` ([`reparametrisation`]), so by the
/// convex hull property its values do as well. `None` when they are not enclosed.
pub fn psi_over(psi: &NurbsCurve, t: Ivl, ld: usize, [lo, hi]: [f64; 2]) -> Result<Option<Vec<Ivl>>> {
    let mut out: Vec<Ivl> = curve_derivs_over(psi, t, ld, None)?
        .iter()
        .map(|d| d.x)
        .collect();
    let Some(r) = out.first_mut() else {
        return Ok(None);
    };
    let (a, b) = (r.lo.max(lo), r.hi.min(hi));
    if !(a <= b && out.iter().all(|d| d.is_finite())) {
        return Ok(None);
    }
    if let Some(r) = out.first_mut() {
        *r = Ivl::new(a, b);
    }
    Ok(Some(out))
}

/// Not upstream (#22037): a UV curve's value and derivatives up to `ld` over `s`, each
/// enclosed both as [`curve_derivs_over`] gives it and about the curve's point at the middle
/// of `s` ([`curve_derivs_over_about`], that point added back to the value), and the two
/// intersected: each holds the curve's, so their intersection does.
///
/// The value is the box the surface's partials are enclosed over, and its overshoot past the
/// net's end is the slack the bisection adds ([`NetSurface::partials`]). Enclosed from the
/// origin, a rational curve's quotient by its weight widens the box by the weights' change
/// times the curve's distance from the origin, to first order in the piece: a circle trim
/// tangent to its patch's side runs past it by about `0.76 h` at `(0, -10)` (`cylinder.smb`'s
/// cap, a piece `h = 1.9e-3` long past by `1.4e-3`), so the slack shrank only as fast as the
/// pieces, and the bisection ran out of pieces about each tangency with the bound at `0.097`.
/// About the middle the quotient carries the curve's distance from that point instead, of the
/// order of the piece: the box is within a second-order term of the curve's range, and its
/// overshoot past a side the curve is tangent to is of the order of `h^2` (#22037).
pub fn uv_derivs_over(wn: &NurbsCurve, s: Ivl, ld: usize) -> Result<Vec<V3<Ivl>>> {
    let plain = curve_derivs_over(wn, s, ld, None)?;
    if s.lo >= s.hi {
        return Ok(plain);
    }
    let middle = curve_derivs_over(wn, Ivl::from(s.mid()), 0, None)?;
    let Some(c) = middle.first().map(|p| [p.x.mid(), p.y.mid(), p.z.mid()]) else {
        return Ok(plain);
    };
    if !c.iter().all(|x| x.is_finite()) {
        return Ok(plain);
    }
    let about = curve_derivs_over_about(wn, s, ld, None, c)?;
    let meet = |a: Ivl, b: Ivl| {
        let m = Ivl::new(a.lo.max(b.lo), a.hi.min(b.hi));
        // (each holds the curve's: they meet, but where either is not finite, or not an
        // interval, the one from the origin stands)
        if a.is_finite() && b.is_finite() && m.lo <= m.hi {
            m
        } else {
            a
        }
    };
    let [cx, cy, cz] = c;
    Ok(plain
        .iter()
        .zip(&about)
        .enumerate()
        .map(|(d, (p, q))| {
            let q = if d == 0 {
                V3 {
                    x: q.x + Ivl::from(cx),
                    y: q.y + Ivl::from(cy),
                    z: q.z + Ivl::from(cz),
                }
            } else {
                *q
            };
            V3 {
                x: meet(p.x, q.x),
                y: meet(p.y, q.y),
                z: meet(p.z, q.z),
            }
        })
        .collect())
}

/// The curve, the trim and the reparametrisation [`trim_image_gap_bound`] compares, with
/// the knots each may have a corner at ([`kinks`]) and those each may jump at ([`jumps`]).
pub struct Sides<'a> {
    pub curve: &'a NurbsCurve,
    pub trim: &'a NurbsCurve,
    pub psi: &'a NurbsCurve,
    pub curve_kinks: Vec<f64>,
    pub trim_kinks: Vec<f64>,
    pub curve_jumps: Vec<f64>,
    pub trim_jumps: Vec<f64>,
    pub range: [f64; 2],
}

/// Not upstream: how many equal pieces of the range [`gap_shown_past`] looks at the ends of:
/// each end of the bisection's first pieces ([`FIRST_PIECES`]) is one.
pub const SHOWN_PAST_PIECES: usize = 4 * FIRST_PIECES;

/// Not upstream: how many equal pieces of each knot span of the trim, and of the curve with its
/// knots taken as trim parameters, inside the range [`gap_shown_past`] looks at the ends of
/// besides: a fitted trim's gap swings once or twice a span. Only where the parameters are
/// looked at changes; each one still gives a proved lower bound.
pub const SHOWN_PAST_SPAN_PIECES: usize = 4;

/// Not upstream: the most parameters [`gap_shown_past`] looks at (the spans' pieces are left
/// out past it).
pub const SHOWN_PAST_MOST: usize = 4096;

/// How far the curve `cn` jumps at its knot `y` ([`jumps`]), rounded up: from its points
/// over the last units in the last place before `y`, which are the span's that ends there
/// and hold that span's limit at `y` (an interval that ends on a knot is the span it lies
/// in, [`curve_derivs_over`]), to its point at `y`, the span's that starts there. `None`
/// when it is not enclosed.
pub fn jump_size(cn: &NurbsCurve, y: f64) -> Result<Option<f64>> {
    step_at_knot(cn, y, 0)
}

/// How far the curve `cn`'s first derivative steps at its knot `y` ([`kinks`]), rounded up:
/// [`jump_size`] of `C'`, the one-sided derivatives taken as that takes the one-sided
/// points. A joint of two spans that is smooth in fact (a curve cut into Bézier pieces)
/// steps by the rounding of its control points only.
pub fn turn_size(cn: &NurbsCurve, y: f64) -> Result<Option<f64>> {
    step_at_knot(cn, y, 1)
}

/// The size, rounded up, of the step of the curve `cn`'s derivative of order `d` at its
/// knot `y`: from its enclosure over the last units in the last place before `y` (the
/// span's that ends there, which holds that span's limit at `y`) to its value at `y` (the
/// span's that starts there). `None` when it is not enclosed.
fn step_at_knot(cn: &NurbsCurve, y: f64, d: usize) -> Result<Option<f64>> {
    let before = y - (y.abs() * f64::EPSILON).max(f64::MIN_POSITIVE);
    if !(before.is_finite() && before < y) {
        return Ok(None);
    }
    let after = curve_derivs_over(cn, Ivl::from(y), d, None)?;
    let limit = curve_derivs_over(cn, Ivl::new(before, y), d, None)?;
    let (Some(&after), Some(&limit)) = (after.get(d), limit.get(d)) else {
        return Ok(None);
    };
    Ok(norm_upper(minus(after, limit)))
}

/// The times `ψ` may cross one parameter of the curve in the piece `[a, b]`, `p1` its
/// derivative there: once where it does not turn there (the identity, or `ψ'` of one
/// sign), else as often as a polynomial of its degree may on each of its spans the piece
/// meets.
pub fn crossings(sides: &Sides<'_>, [a, b]: [f64; 2], p1: Ivl) -> usize {
    if is_identity(sides.psi) || p1.lo >= 0.0 || p1.hi <= 0.0 {
        return 1;
    }
    let knots = sides
        .psi
        .u
        .chunk_by(|x, y| x == y)
        .filter(|run| run.first().is_some_and(|&x| a < x && x < b))
        .count();
    sides.psi.p.max(1).saturating_mul(knots + 1)
}

/// A split adds one new endpoint. The original endpoints are also used by its children, and
/// neighbouring pieces share an endpoint. The rounded enclosure depends only on the parameter
/// bits and the geometry and correspondence fixed for this cache.
pub fn cached_trim_endpoint(
    bounds: &mut BTreeMap<u64, f64>,
    t: f64,
    evaluate: impl FnOnce() -> Result<Option<f64>>,
) -> Result<Option<f64>> {
    match bounds.entry(t.to_bits()) {
        Entry::Occupied(entry) => Ok(Some(*entry.get())),
        Entry::Vacant(entry) => {
            let bound = evaluate()?;
            if let Some(value) = bound {
                entry.insert(value);
            }
            Ok(bound)
        }
    }
}

/// `h² / 8 sup |c2 - (S o W)''|` with the surface's slack, where the surface is C¹ across
/// every knot line the trim's box crosses and `p` are its partials there:
/// `(S o W)'' = S_uu u'^2 + 2 S_uv u'v' + S_vv v'^2 + S_u u'' + S_v v''`. `None` when it is
/// not enclosed.
pub fn second_order_term(
    (p, slack): (Partials<Ivl>, f64),
    wd: &[V3<Ivl>],
    c2: V3<Ivl>,
    h: Ivl,
) -> Option<(Ivl, f64)> {
    let (w1, w2) = (wd.get(1)?, wd.get(2)?);
    let (u1, v1) = (w1.x, w1.y);
    let (u2, v2) = (w2.x, w2.y);
    let mut swpp = scaled(p.at(2, 0), u1 * u1);
    swpp = plus(swpp, scaled(p.at(1, 1), Ivl::from(2.0) * u1 * v1));
    swpp = plus(swpp, scaled(p.at(0, 2), v1 * v1));
    swpp = plus(swpp, scaled(p.at(1, 0), u2));
    swpp = plus(swpp, scaled(p.at(0, 1), v2));
    norm_upper(minus(c2, swpp)).map(|m| (h * h * Ivl::from(m) * Ivl::from(0.125), slack))
}

/// Outcome of [`bisect_core`], distinguishing a budget-stopped run whose evaluated endpoints
/// stayed within `enough` from an unenclosed gap or one proved past `over`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BisectOutcome {
    /// A proved finite bound at most `over`.
    Proved(f64),
    /// Proved to exceed `over`.
    ExceedsOver,
    /// Stopped by the piece `budget` while every evaluated endpoint stayed at most `enough`.
    BudgetStopped,
    /// Not enclosed (not due to the piece `budget`).
    Unproved,
}

/// The fewest pieces [`Ahead`] works out together where the stack holds fewer (halves added):
/// one piece for each of the side-by-side workers, so a batch is one round of them
/// ([`crate::beside::one_round`]), at most [`AHEAD_MOST`].
pub fn ahead_least() -> usize {
    crate::beside::one_round().min(AHEAD_MOST)
}

/// The most pieces [`Ahead`] works out together.
pub const AHEAD_MOST: usize = 64;

/// The pieces a bisection works out one after another before [`Ahead`] works pieces out
/// beside it.
pub const AHEAD_AFTER: usize = 32;

/// A piece of [`StackAhead`]: its ends and their nearest points.
pub type StackPiece = (f64, f64, [Point2; 2]);

#[cfg(feature = "test-support")]
std::thread_local! {
    /// The pieces [`StackAhead`] took worked out ahead, on this thread.
    pub static STACK_AHEAD_TAKEN: Cell<usize> = const { Cell::new(0) };
}

/// The most levels of halves [`bisect_core`] cuts a piece into at once with `leap` (16
/// pieces).
pub const LEAP_LEVELS: u32 = 4;

/// The levels of halves a piece whose second term is `term` needs for each to close under
/// `room` (the cutoff less its end values and its slack, which no cut shrinks), the term taken
/// to fall eight times a level ([`bisect_core`]'s `leap`): at least 1, at most
/// [`LEAP_LEVELS`]; 1 where `room` is not positive (the end values and the slack are at the
/// cutoff: the halves are looked at one level down, as without the leap).
pub fn leap_levels(term: f64, room: f64) -> u32 {
    if !(room > 0.0 && term.is_finite()) {
        return 1;
    }
    let mut levels = 1;
    let mut left = term / 8.0;
    while left > room && levels < LEAP_LEVELS {
        left /= 8.0;
        levels += 1;
    }
    levels
}

/// Outcome of scanning the remaining stack endpoints in [`bisect_core`].
pub enum EndsLook {
    /// No endpoint exceeded `enough`.
    AllWithin,
    /// At least one endpoint exceeded `enough`, none exceeded `over` yet.
    ExceedsEnough,
    /// At least one endpoint exceeded `over`.
    ExceedsOver,
}

/// Not upstream (#19889): scans the end values `end` gives at the ends of the pieces `stack`
/// against `enough` and `over` ([`bisect_core`]).
///
/// # Errors
///
/// A cancellation from `end` (any other error is no end value, as `piece` takes it).
pub fn look_ends<'a>(
    stack: &[(f64, f64, u32, f64)],
    end: &mut (dyn FnMut(f64) -> Result<Option<f64>> + 'a),
    enough: f64,
    over: f64,
) -> Result<EndsLook> {
    for &(a, b, ..) in stack {
        for t in [a, b] {
            match end(t) {
                Ok(Some(g)) if g > over => return Ok(EndsLook::ExceedsOver),
                Ok(Some(g)) if g > enough => return Ok(EndsLook::ExceedsEnough),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Ok(_) | Err(_) => {}
            }
        }
    }
    Ok(EndsLook::AllWithin)
}

/// The parameters strictly inside `(lo, hi)` where the curve `cn` may not be C¹: its
/// interior knots of multiplicity at least its degree (a span's polynomial meets the next
/// only in its value there), in increasing order.
pub fn kinks(cn: &NurbsCurve, lo: f64, hi: f64) -> Vec<f64> {
    repeated_knots(cn, lo, hi, cn.p.max(1))
}

/// The interior knots of `cn` strictly inside `(lo, hi)` of multiplicity `least` or more, in
/// increasing order.
pub fn repeated_knots(cn: &NurbsCurve, lo: f64, hi: f64, least: usize) -> Vec<f64> {
    let Some(knots) = cn.u.get(cn.p..=cn.n) else {
        return Vec::new();
    };
    knots
        .chunk_by(|a, b| a == b)
        .filter(|run| run.len() >= least)
        .filter_map(|run| run.first().copied())
        .filter(|&x| lo < x && x < hi)
        .collect()
}

/// The parameters in `[lo, hi]` where the curve `cn` may jump: the knots of its domain of
/// multiplicity above its degree (the span that ends there and the one that starts there
/// share no control point, so not even the value), in increasing order. An end of the
/// domain, clamped, is one knot of the domain and not among them.
pub fn jumps(cn: &NurbsCurve, lo: f64, hi: f64) -> Vec<f64> {
    let Some(knots) = cn.u.get(cn.p..=cn.n) else {
        return Vec::new();
    };
    knots
        .chunk_by(|a, b| a == b)
        .filter(|run| run.len() > cn.p.max(1))
        .filter_map(|run| run.first().copied())
        .filter(|&x| lo <= x && x <= hi)
        .collect()
}

/// Not upstream (#20643): a box `[[u0, u1], [v0, v1]]` holding every point of the UV curve
/// `uv`: the hull of its control points (each point of a NURB with positive weights is a
/// convex combination of them), each coordinate's quotient by its weight enclosed outward and
/// the box padded by `2^-40` of its largest coordinate (plus `2^-1000`) for the rounding of
/// the curve's evaluation. `None` (no box: the residual is then taken over the whole net)
/// where a control point is not finite or a weight is not positive.
pub fn uv_box(uv: &BSplineCurve) -> Option<[[f64; 2]; 2]> {
    nurbs_uv_box(&polynomial_pieces::stored_nurbs(uv)?)
}

/// [`uv_box`] of a UV curve's homogeneous data `n` (`(x w, y w, z w, w)` per control point).
pub fn nurbs_uv_box(n: &NurbsCurve) -> Option<[[f64; 2]; 2]> {
    let mut b = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    for c in n.pw.chunks_exact(4) {
        let (&x, &y, &w) = (c.first()?, c.get(1)?, c.get(3)?);
        if !(x.is_finite() && y.is_finite() && w.is_finite() && w > 0.0) {
            return None;
        }
        for ([lo, hi], a) in b.iter_mut().zip([x, y]) {
            let q = Ivl::from(a) / Ivl::from(w);
            *lo = lo.min(q.lo);
            *hi = hi.max(q.hi);
        }
    }
    let big = b.iter().flatten().fold(0.0_f64, |m, x| m.max(x.abs()));
    let pad =
        (Ivl::from(big) * Ivl::from(det::powi(2f64, -40)) + Ivl::from(det::powi(2f64, -1000))).hi;
    for [lo, hi] in &mut b {
        *lo = (Ivl::from(*lo) - Ivl::from(pad)).lo;
        *hi = (Ivl::from(*hi) + Ivl::from(pad)).hi;
    }
    b.iter().flatten().all(|x| x.is_finite()).then_some(b)
}

/// Not upstream (#20643): `bound` plus `off` ([`cone_net_offset`]) rounded up, `bound` as it
/// is for an `off` of `0` (an interval sum rounds outward, so adding `0` would move it an
/// ulp); `None` where it is not finite.
pub fn plus_net_offset(bound: f64, off: f64) -> Option<f64> {
    let b = if off > 0.0 {
        (Ivl::from(bound) + Ivl::from(off)).hi
    } else {
        bound
    };
    b.is_finite().then_some(b)
}

/// Not upstream (#20373 review r4): the difference `P - (O + (u s_u) X + (v s_v) Y)` of a net
/// corner `P` of unit weight (`p`, homogeneous) from the plane `position` at the corner's
/// parameters, each coordinate held exactly as an expansion ([`crate::geom::expansion`]: the
/// products `u s_u`, their products with the axes and the sums are error-free) and enclosed by
/// summing its components outward, least significant first, so that the enclosure is within a
/// few ulps of the exact coordinate (an interval evaluation of the formula widens by an ulp of
/// the corner's size at each step: at `|u| = 1.2e6` about `2e-9`, 12 to 21 times the distance).
/// `None` for another weight and where an expansion product is out of range (then the caller
/// encloses the formula in intervals).
pub fn exact_corner_offset(
    p: [f64; 4],
    position: &crate::geom::axis2_placement::Axis2Placement,
    [u, v]: [f64; 2],
    [su, sv]: [f64; 2],
) -> Option<V3<Ivl>> {
    use crate::geom::expansion::{product, scale, sub};
    let [px, py, pz, w] = p;
    if w != 1.0 || !(px.is_finite() && py.is_finite() && pz.is_finite()) {
        return None;
    }
    let (o, x, y) = (position.origin(), position.x_axis(), position.y_axis());
    let (us, vs) = (product(u, su)?, product(v, sv)?);
    let coordinate = |pk: f64, ok: f64, xk: f64, yk: f64| -> Option<Ivl> {
        let d = sub(&sub(&sub(&[pk], &[ok]), &scale(&us, xk)?), &scale(&vs, yk)?);
        let mut parts = d.iter().copied();
        let first = Ivl::from(parts.next().unwrap_or(0.0));
        let sum = parts.fold(first, |acc, c| acc + Ivl::from(c));
        sum.is_finite().then_some(sum)
    };
    Some(V3 {
        x: coordinate(px, o.x, x.x, y.x)?,
        y: coordinate(py, o.y, x.y, y.y)?,
        z: coordinate(pz, o.z, x.z, y.z)?,
    })
}

/// Not upstream (#20373): a proved bound on the distance from every point of the curve `cn`
/// over `range` to the net `net` over its parameter box, for a net of degree 1 by 1 with two by
/// two control points of one positive weight: the bilinear `S(a, b) = P00 + a E1 + b E2 + a b T`
/// over `a, b` in `[0, 1]` (`E1 = P10 - P00`, `E2 = P01 - P00`, `T` the twist `P11 - P10 - P01 +
/// P00`; a plane's net has `T` zero up to the rounding of its corners).
///
/// A rational curve of positive weights is at each parameter a convex combination of the
/// control points whose basis functions do not vanish there: over `range`, of those `P_i`
/// whose knot span `[u_i, u_{i+p+1}]` meets it. The orthogonal projection onto the plane
/// through `P00` spanned by `E1, E2` is affine, so the projection `F(t)` of the curve's point
/// `C(t)` has the same convex combination of the control points' projections' parameters
/// `(a_i, b_i)`, and lies in `[0, 1]^2` when each of those does. `S(a(t), b(t))` is then a
/// point of the net over its box, and
///
/// `dist(C(t), S) <= |C(t) - F(t)| + |a b| |T| <= max_i |N . (P_i - P00)| / |N| + |T|`
///
/// (`N = E1 x E2`; `|N . (C - P00)|` is the convex combination of the control points' values,
/// at most the largest). Every quantity is enclosed in outward-rounded interval arithmetic
/// from the stored homogeneous data (the points `P = (x w, y w, z w) / w`), so the bound counts
/// the rounding; the parameters `(a_i, b_i)` are `((d x E2) . N, (E1 x d) . N) / |N|^2` for
/// `d = P_i - P00`.
///
/// `None` (the caller bisects instead) for any other net, an empty, unordered or not finite
/// `range`, a weight of the curve's that is not positive or not finite, a degenerate net (`|N|^2`
/// not positive), a projected control point not inside the box, or a bound that is not finite.
pub fn plane_gap_bound(cn: &NurbsCurve, net: &Nurbs, [lo, hi]: [f64; 2]) -> Option<f64> {
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return None;
    }
    let ([p00, e1, e2], twist) = bilinear_net(net)?;
    let normal = cross(e1, e2);
    let nn = dot(normal, normal);
    if !nn.is_positive() {
        return None;
    }
    let length = nn.sqrt();
    let inside = |x: Ivl| x.lo >= 0.0 && x.hi <= 1.0;
    let mut worst = 0.0_f64;
    let mut any = false;
    for i in 0..cn.n {
        let (Some(&a), Some(&b)) = (cn.u.get(i), cn.u.get(i + cn.p + 1)) else {
            return None;
        };
        // (only control points whose basis function may not vanish somewhere in `range`)
        if !(a <= hi && b >= lo) {
            continue;
        }
        let s = cn.pw.get(4 * i..4 * i + 4)?;
        let q = point_of([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?])?;
        let d = minus(q, p00);
        let alpha = dot(cross(d, e2), normal) / nn;
        let beta = dot(cross(e1, d), normal) / nn;
        if !(inside(alpha) && inside(beta)) {
            return None;
        }
        let height = Ivl::from(dot(normal, d).mag()) / length;
        if !height.is_finite() {
            return None;
        }
        worst = worst.max(height.hi);
        any = true;
    }
    let bound = (Ivl::from(worst) + Ivl::from(twist)).hi;
    (any && bound.is_finite()).then_some(bound)
}

/// Not upstream (#20373): an enclosure `(lo, hi)` of the exact product `a w`: the rounded
/// product twice where it is exact, the outward-rounded interval product otherwise. The
/// product `r = fl(a w)` is exact where `a` is zero, or where the fused residual
/// `fma(a, w, -r)` (the exact `a w - r` rounded once) is zero and the residual cannot have
/// rounded to zero: with `|r| >= 2^-969` the exact product's lowest bit is at least
/// `2^-1074`, the smallest subnormal, so the residual is representable and the fused one is
/// it. Below that (`|r|` in `[2^-970, 2^-969)` has a lowest bit down to `2^-1075`) a
/// residual of `2^-1075` ties to the even `0` (#20373 review r4: `a = w 2^971 = 2 - 2^-52`,
/// `r = (2 - 2^-51) 2^-970`, `a w - r = 2^-1075`, the fused residual `0`).
pub fn product_enclosure(a: f64, w: f64) -> (f64, f64) {
    let r = a * w;
    let exact = a == 0.0
        || (r.is_finite()
            && r.abs() >= 2.0 * f64::MIN_POSITIVE / f64::EPSILON
            && a.mul_add(w, -r) == 0.0);
    if exact {
        (r, r)
    } else {
        let enclosed = Ivl::from(a) * Ivl::from(w);
        (enclosed.lo, enclosed.hi)
    }
}

/// The first case of [`structured_trim_gap_bound`]: a trim on a bilinear net with the curve's
/// knots and weights. Every trim point `q_i = (x_i, y_i) / w_i` must lie in the net's box
/// `[u_0, u_1] x [v_0, v_1]` (the convex hull, so `|a b T| <= |T|`); that is decided from the
/// stored data, `u_0 w_i <= x_i <= u_1 w_i` (and so in `v`, `w_i > 0`): exactly for `w_i = 1`
/// and for a product that rounds to itself (a zero factor, or a zero fused residual),
/// otherwise with the product enclosed (outward-rounded, so a point is taken as inside only
/// where it is). A point on the box's edge (an extrude's side, whose trims run along its net's
/// edges: #20373) is inside; an enclosure of its fraction `(x_i / w_i - u_0) / (u_1 - u_0)`
/// rounds past `[0, 1]`, so the fractions only enclose `F(q_i)`. `None` where it does not apply.
pub fn bilinear_trim_gap_bound(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    [lo, hi]: [f64; 2],
) -> Option<f64> {
    let point = |pw: &[f64], i: usize| -> Option<(V3<Ivl>, f64)> {
        let s = pw.get(4 * i..4 * i + 4)?;
        let [x, y, z, w] = [*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?];
        Some((point_of([x, y, z, w])?, w))
    };
    {
        let (corners, twist) = bilinear_net(net)?;
        if !(wn.p == cn.p && wn.n == cn.n && wn.u == cn.u) {
            return None;
        }
        let [p00, e1, e2] = corners;
        let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) =
            (net.u.first(), net.u.last(), net.v.first(), net.v.last())
        else {
            return None;
        };
        let (du, dv) = (Ivl::from(u1) - Ivl::from(u0), Ivl::from(v1) - Ivl::from(v0));
        if !(du.is_positive() && dv.is_positive()) {
            return None;
        }
        // (`x / w` in `[a, b]` for `w > 0`, from the stored `x` and `w`: `a w <= x <= b w`,
        // each product compared exactly where it rounds to itself, enclosed otherwise)
        let within = |x: f64, w: f64, a: f64, b: f64| {
            if !(w > 0.0 && w.is_finite()) {
                return false;
            }
            if w == 1.0 {
                return a <= x && x <= b;
            }
            product_enclosure(a, w).1 <= x && x <= product_enclosure(b, w).0
        };
        let mut worst = 0.0_f64;
        let mut any = false;
        for i in 0..cn.n {
            let (Some(&a), Some(&b)) = (cn.u.get(i), cn.u.get(i + cn.p + 1)) else {
                return None;
            };
            let (c, wc) = point(&cn.pw, i)?;
            let (q, wq) = point(&wn.pw, i)?;
            if wc.to_bits() != wq.to_bits() {
                return None;
            }
            // (every point of the trim: the hull's, so the twist term is at most `|T|`)
            let s = wn.pw.get(4 * i..4 * i + 2)?;
            if !(within(*s.first()?, wq, u0, u1) && within(*s.get(1)?, wq, v0, v1)) {
                return None;
            }
            let alpha = (q.x - Ivl::from(u0)) / du;
            let beta = (q.y - Ivl::from(v0)) / dv;
            if !(a <= hi && b >= lo) {
                continue;
            }
            let f = plus(plus(p00, scaled(e1, alpha)), scaled(e2, beta));
            worst = worst.max(norm_upper(minus(c, f))?);
            any = true;
        }
        let bound = (Ivl::from(worst) + Ivl::from(twist)).hi;
        (any && bound.is_finite()).then_some(bound)
    }
}

/// The second case of [`structured_trim_gap_bound`]: a trim of degree 1 along the `u` side of
/// the net `net`, of degree 1 in `v`.
///
/// With `same_parameter` (#22034), a bound at equal parameters instead:
/// `|C(s) - S(W(s))| <= |C(s) - C(ψ(s))| + |C(ψ(s)) - S(W(s))|`, the second term the bound
/// above. `τ(u(s))` (the trim's `u` mapped linearly onto the whole side, as the slip below
/// takes it) is linear in `s`, from one end of the side at `lo` to the other at `hi`, and `ψ`
/// maps each row segment's fraction linearly onto the curve segment's, so `s - ψ(s)` is linear
/// over each segment and largest in size at one of their ends: at the curve's knot `t_j`,
/// `ψ(s_j) = t_j` for the `s_j` at which `τ(u(s))` reaches the row's knot facing it
/// ([`psi_shift`]). With `L` a bound on the curve's speed ([`row_lipschitz`] of the curve's
/// own points), the first term is at most `L max_j |s_j - t_j|`.
pub fn iso_row_gap_bound(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    [lo, hi]: [f64; 2],
    same_parameter: bool,
) -> Option<f64> {
    let point = |pw: &[f64], i: usize| -> Option<(V3<Ivl>, f64)> {
        let s = pw.get(4 * i..4 * i + 4)?;
        let [x, y, z, w] = [*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?];
        Some((point_of([x, y, z, w])?, w))
    };
    if cn.pw.len() != 4 * cn.n || wn.pw.len() != 4 * wn.n {
        return None;
    }
    // (at equal parameters, a trim along the net's first or last row is taken whatever the
    // net's degree in `v` ([`end_row`]); the bound of [`structured_trim_gap_bound`] keeps
    // the nets of degree 1 in `v` it always took, so the bounds it gives are unchanged)
    let two_rows = net.q == 1 && net.nv == 2;
    if !(wn.p == 1 && wn.n == 2 && net.p == cn.p && net.nu == cn.n && (two_rows || same_parameter))
    {
        return None;
    }
    if net.pw.len() != 4 * net.nu * net.nv {
        return None;
    }
    let ends =
        |k: &[f64], p: usize, n: usize| -> Option<[f64; 2]> { Some([*k.get(p)?, *k.get(n)?]) };
    if ends(&wn.u, wn.p, wn.n)? != [lo, hi] {
        return None;
    }
    // (the curve's points and knots over `[lo, hi]`: its own where its domain is `[lo, hi]`,
    // and at equal parameters a line's piece over `[lo, hi]` of a longer domain, [`line_piece`])
    let (curve, knots) = if ends(&cn.u, cn.p, cn.n)? == [lo, hi] {
        let points = (0..cn.n)
            .map(|i| point(&cn.pw, i))
            .collect::<Option<Vec<_>>>()?;
        (points, cn.u.clone())
    } else if same_parameter {
        line_piece(cn, [lo, hi])?
    } else {
        return None;
    };
    let raw = |i: usize| -> Option<[f64; 4]> {
        let s = wn.pw.get(4 * i..4 * i + 4)?;
        Some([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?])
    };
    let ([u_a, v_a, _, w_a], [u_b, v_b, _, w_b]) = (raw(0)?, raw(1)?);
    let (Some(&nu0), Some(&nu1), Some(&nv0), Some(&nv1)) =
        (net.u.first(), net.u.last(), net.v.first(), net.v.last())
    else {
        return None;
    };
    // (a trim running against the side's `u`, from `u_1`'s end to `u_0`'s, runs the row
    // backwards: the curve's `i`-th point then faces the row's `n - 1 - i`-th, the row's
    // segments taken in the reverse order)
    let rev = u_a > u_b;
    let (u_lo, u_hi) = if rev { (u_b, u_a) } else { (u_a, u_b) };
    if !(w_a == 1.0 && w_b == 1.0 && nu0 <= u_lo && u_lo < u_hi && u_hi <= nu1) {
        return None;
    }
    // (at equal parameters, a trim along the row at about the row's own parameter, on a curve
    // with the row's knots: `S(W(s))` is the row at `s` but for how far the trim's parameter
    // and its `v` stand off it, which the row's speed and the net's spread across its rows
    // bound, so no Bézier chain is needed ([`row_parameter_shift`]); taken only where the
    // chains are not, so the bounds the chains give stay as they were)
    let chains = bezier_chain(&knots, cn.p, cn.n) && bezier_chain(&net.u, net.p, net.nu);
    let own_parameter = if chains || !same_parameter {
        None
    } else {
        row_parameter_shift(&knots, &net.u, [lo, hi], [u_a, u_b], rev)
    };
    // (a trim whose `v` drifts along it: only on a net of two rows, whose `v` is linear)
    let drift = v_a != v_b;
    if !((chains && !drift) || own_parameter.is_some_and(|_| !drift || two_rows)) {
        return None;
    }
    let mut worst = 0.0_f64;
    let row = if two_rows {
        let clamped_v = matches!(net.v.as_slice(), [a, b, c, d] if a == b && b < c && c == d);
        if !(clamped_v && nv0 <= v_a && v_a <= nv1 && nv0 <= v_b && v_b <= nv1) {
            return None;
        }
        // (`nv0 <= v_a <= nv1` exactly, so the true `beta` is in `[0, 1]` as well as in the
        // enclosure, whose outward rounding can pass an end by an ulp: the trim at the side's
        // top, `v_a == nv1`, encloses `beta` as `[1 - ulp, 1 + ulp]`)
        let beta = (Ivl::from(v_a) - Ivl::from(nv0)) / (Ivl::from(nv1) - Ivl::from(nv0));
        let beta = Ivl::new(beta.lo.max(0.0), beta.hi.min(1.0));
        if beta.lo.is_nan() || beta.hi.is_nan() || beta.lo > beta.hi {
            return None;
        }
        let one_less = Ivl::from(1.0) - beta;
        let mut row = Vec::new();
        for j in 0..net.nu {
            let (p0, w0) = point(&net.pw, 2 * j)?;
            let (p1, w1) = point(&net.pw, 2 * j + 1)?;
            if w0.to_bits() != w1.to_bits() {
                return None;
            }
            row.push((plus(scaled(p0, one_less), scaled(p1, beta)), w0));
        }
        row
    } else {
        end_row(net, v_a)?
            .into_iter()
            .map(|i| point(&net.pw, i))
            .collect::<Option<Vec<_>>>()?
    };
    for (i, &(c, wc)) in curve.iter().enumerate() {
        let &(d, w) = row.get(if rev { cn.n.checked_sub(1 + i)? } else { i })?;
        if w.to_bits() != wc.to_bits() {
            return None;
        }
        worst = worst.max(norm_upper(minus(c, d))?);
    }
    // (a trim whose ends fall short of the side's, by `slip` in `u` at most, an ulp in the
    // extrudes of #20373: its image is the row over `[u_a, u_b]`, and the row at `u` is
    // within `L |u - τ(u)| <= L slip` of the row at `τ(u)`, `τ` the linear map of
    // `[u_a, u_b]` onto the whole side keeping its direction, which the bound above holds
    // for)
    if let Some(shift) = own_parameter {
        // (about the row's own parameter: the row at the trim's `u(s)` is within the row's
        // speed times `shift` of the row at `s` (or `lo + hi - s`), the point the curve's is
        // compared with above; `ψ` is the identity)
        if shift > 0.0 {
            let speed = spline_speed(&row, &net.u, net.p)?;
            worst = (Ivl::from(worst) + Ivl::from(speed) * Ivl::from(shift)).hi;
        }
        // (a `v` that drifts from `v_a` to `v_b`: on two rows of equal weights the net at `v` is
        // `(1 - β) R_0 + β R_1` at every `u`, so moving `β` moves the point by `|Δβ|` times
        // `|R_1 - R_0| = |Σ R_j (P_j1 - P_j0)| <= max_j |P_j1 - P_j0|`)
        if drift {
            let mut spread = 0.0_f64;
            for j in 0..net.nu {
                let (p0, _) = point(&net.pw, 2 * j)?;
                let (p1, _) = point(&net.pw, 2 * j + 1)?;
                spread = spread.max(norm_upper(minus(p1, p0))?);
            }
            let moved =
                ((Ivl::from(v_b) - Ivl::from(v_a)) / (Ivl::from(nv1) - Ivl::from(nv0))).mag();
            worst = (Ivl::from(worst) + Ivl::from(spread) * Ivl::from(moved)).hi;
        }
        return worst.is_finite().then_some(worst);
    }
    let slip = (Ivl::from(u_lo) - Ivl::from(nu0))
        .hi
        .max((Ivl::from(nu1) - Ivl::from(u_hi)).hi);
    if slip > 0.0 {
        let lip = row_lipschitz(&row, &net.u, net.p)?;
        worst = (Ivl::from(worst) + Ivl::from(lip) * Ivl::from(slip)).hi;
    }
    if same_parameter {
        let shift = psi_shift(&knots, &net.u, [nu0, nu1], [lo, hi], rev)?;
        if shift > 0.0 {
            let lip = row_lipschitz(&curve, &knots, cn.p)?;
            worst = (Ivl::from(worst) + Ivl::from(lip) * Ivl::from(shift)).hi;
        }
    }
    worst.is_finite().then_some(worst)
}

/// An upper bound on the speed `|r'|` of the polynomial B-spline with the control points `row`
/// (every weight 1) of degree `p` over the knots `k`, whatever the knots' multiplicities, for
/// [`iso_row_gap_bound`]: `r'` is the B-spline of degree `p - 1` with the control points
/// `Q_i = p (D_(i+1) - D_i) / (k_(i+p+1) - k_(i+1))` (a span of zero length gives none), so
/// `|r'| <= max_i |Q_i|` (its basis is non-negative and sums to 1). `None` for a weight other
/// than 1, data not of that shape or a bound that is not finite.
fn spline_speed(row: &[(V3<Ivl>, f64)], k: &[f64], p: usize) -> Option<f64> {
    if p == 0 || k.len() != row.len().checked_add(p + 1)? {
        return None;
    }
    if row.iter().any(|&(_, w)| w.to_bits() != 1.0_f64.to_bits()) {
        return None;
    }
    let mut most = 0.0_f64;
    for (i, pair) in row.windows(2).enumerate() {
        let (Some(&(d0, _)), Some(&(d1, _))) = (pair.first(), pair.get(1)) else {
            return None;
        };
        let span = Ivl::from(*k.get(i + p + 1)?) - Ivl::from(*k.get(i + 1)?);
        if span.hi <= 0.0 {
            continue;
        }
        if !span.is_positive() {
            return None;
        }
        let q = Ivl::from(p as f64) * Ivl::from(norm_upper(minus(d1, d0))?) / span;
        most = most.max(q.hi);
    }
    most.is_finite().then_some(most)
}

/// How far the degree-1 trim from `u_a` to `u_b` over `[lo, hi]` (weights 1) stands off a
/// row of knots `row` at the row's own parameter, on a curve of knots `curve`, for
/// [`iso_row_gap_bound`] at equal parameters: a proved bound on `|u(s) - τ(s)|` over `[lo, hi]`,
/// with `τ(s) = s` where the two knot vectors are equal bit for bit, or `τ(s) = lo + hi - s` for
/// a trim running the row backwards (`rev`) where the curve's knots are the row's reflected,
/// `c_j = lo + hi - r_(m - j)`, each computed exactly. `0` where the trim's ends are `τ`'s,
/// bit for bit. `None` for knots that do not match, or a `u` that leaves `[lo, hi]`.
///
/// The trim's `u` is `((hi - s) u_a + (s - lo) u_b) / (hi - lo)` and `τ` is affine, so
/// `u(s) - τ(s)` is affine and largest in size at an end: the bound is the larger of the two
/// ends' offsets. The row at `τ(s)` is a B-spline in `s` on the curve's own knots (the row
/// reflected: its points reversed), of the curve's degree and number of points, so
/// `C(s) - S(u(s), v) = Σ R_i(s) (C_i - D_i) + (R(τ(s)) - R(u(s)))` with the basis `R_i >= 0`
/// summing to 1 where the weights agree (bit for bit, as the caller checks): at most
/// `max_i |C_i - D_i|` plus the row's speed times this bound, whatever the knots'
/// multiplicities. A loft's rails (cubic, C2 through its sections) are rows of their walls'
/// nets on the nets' own knots, no Bézier chain, and the trims a boolean drops onto them stand
/// about 1e-10 off: a joined circular pattern of a lofted pleat bisected every copy of such a
/// trim each union carries down to just under its tolerance (30 to 50 ms each, 4.5e-6 proved of
/// a gap under 1e-13).
fn row_parameter_shift(
    curve: &[f64],
    row: &[f64],
    [lo, hi]: [f64; 2],
    [u_a, u_b]: [f64; 2],
    rev: bool,
) -> Option<f64> {
    if curve.len() != row.len() || lo.partial_cmp(&hi) != Some(std::cmp::Ordering::Less) {
        return None;
    }
    let bits = |a: f64, b: f64| a.to_bits() == b.to_bits();
    let (u_lo, u_hi) = if rev { (u_b, u_a) } else { (u_a, u_b) };
    if !(lo <= u_lo && u_hi <= hi) {
        return None;
    }
    let matched = if rev {
        // `a + b` where it is exact (the rounding error of the sum, Knuth's two-sum, is zero)
        let exact_sum = |a: f64, b: f64| -> Option<f64> {
            let s = a + b;
            let bb = s - a;
            let err = (a - (s - bb)) + (b - bb);
            (s.is_finite() && err == 0.0).then_some(s)
        };
        let ends = exact_sum(lo, hi)?;
        curve
            .iter()
            .zip(row.iter().rev())
            .all(|(&c, &r)| exact_sum(ends, -r).is_some_and(|m| bits(m, c)))
    } else {
        curve.iter().zip(row).all(|(&c, &r)| bits(c, r))
    };
    if !matched {
        return None;
    }
    // (`τ(lo)` and `τ(hi)`: the row's ends, in the trim's direction)
    let (t_a, t_b) = if rev { (hi, lo) } else { (lo, hi) };
    if bits(u_a, t_a) && bits(u_b, t_b) {
        return Some(0.0);
    }
    let off = |a: f64, b: f64| (Ivl::from(a) - Ivl::from(b)).mag();
    let shift = off(u_a, t_a).max(off(u_b, t_b));
    shift.is_finite().then_some(shift)
}

/// An analytic bound for a degree-1 trim along a constant-`u` ruling of a net of degree 1
/// in `v` (`net.q == 1`, `net.nv == 2`, equal weights along `v`) paired with a degree-1 3D
/// curve (e.g. cylinder, cone, or linear extrusion seam/tangency edges). Because the two `v`
/// rows share weights `w(i, 0) == w(i, 1)`, the rational denominator `W(u)` is independent of
/// `v`, so `S(u_a, v)` is affine in `v`; both `C(s)` and `S(W(s))` are affine in `s` on
/// `[lo, hi]`, and by convexity of the Euclidean norm
/// `|C(s) - S(W(s))| <= max(|C(lo) - S(u_a, v(lo))|, |C(hi) - S(u_a, v(hi))|)`.
#[allow(clippy::float_cmp)] // exact bit equality of clamped knots, unit weights, constant u
pub fn iso_ruling_gap_bound(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    [lo, hi]: [f64; 2],
) -> Option<f64> {
    if !(cn.p == 1 && cn.n == 2 && wn.p == 1 && wn.n == 2 && net.q == 1 && net.nv == 2) {
        return None;
    }
    if net.p == 0 || net.nu == 0 || net.u.len() != net.nu + net.p + 1 {
        return None;
    }
    if cn.pw.len() != 8 || wn.pw.len() != 8 || net.pw.len() != 4 * net.nu * 2 {
        return None;
    }
    let clamped_containing = |k: &[f64]| -> Option<[f64; 2]> {
        match k {
            [a, b, c, d] if *a == *b && *c == *d && *a <= lo && hi <= *d && *a < *d => {
                Some([*a, *d])
            }
            _ => None,
        }
    };
    let [c_lo, c_hi] = clamped_containing(&cn.u)?;
    let [w_lo, w_hi] = clamped_containing(&wn.u)?;
    let clamped_v = matches!(net.v.as_slice(), [a, b, c, d] if a == b && b < c && c == d);
    if !clamped_v {
        return None;
    }
    let (&nu0, &nu1, &nv0, &nv1) = (
        net.u.get(net.p)?,
        net.u.get(net.nu)?,
        net.v.first()?,
        net.v.last()?,
    );
    let raw = |pw: &[f64], i: usize| -> Option<[f64; 4]> {
        let s = pw.get(4 * i..4 * i + 4)?;
        Some([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?])
    };
    let (c0_raw, c1_raw) = (raw(&cn.pw, 0)?, raw(&cn.pw, 1)?);
    let ([_, _, _, w_c0], [_, _, _, w_c1]) = (c0_raw, c1_raw);
    let ([u_a, v_a, _, w_a], [u_b, v_b, _, w_b]) = (raw(&wn.pw, 0)?, raw(&wn.pw, 1)?);
    if !(w_c0 == 1.0 && w_c1 == 1.0 && w_a == 1.0 && w_b == 1.0) {
        return None;
    }
    if !(u_a == u_b
        && nu0 <= u_a
        && u_a <= nu1
        && nv0 <= v_a
        && v_a <= nv1
        && nv0 <= v_b
        && v_b <= nv1)
    {
        return None;
    }
    // Equal weights along `v` guarantee `S(u_a, v)` is affine in `v`.
    let mut row0_pw = Vec::new();
    let _ = row0_pw.try_reserve(4 * net.nu);
    let mut row1_pw = Vec::new();
    let _ = row1_pw.try_reserve(4 * net.nu);
    for i in 0..net.nu {
        let p0 = net.pw.get(4 * (2 * i)..4 * (2 * i) + 4)?;
        let p1 = net.pw.get(4 * (2 * i + 1)..4 * (2 * i + 1) + 4)?;
        let (&w0, &w1) = (p0.get(3)?, p1.get(3)?);
        if !(w0.is_finite() && w0 > 0.0 && w0.to_bits() == w1.to_bits()) {
            return None;
        }
        row0_pw.extend_from_slice(p0);
        row1_pw.extend_from_slice(p1);
    }
    let row0 = NurbsCurve {
        p: net.p,
        n: net.nu,
        u: net.u.clone(),
        pw: row0_pw,
    };
    let row1 = NurbsCurve {
        p: net.p,
        n: net.nu,
        u: net.u.clone(),
        pw: row1_pw,
    };
    let at_u = Ivl::from(u_a);
    let s0 = *curve_derivs_over(&row0, at_u, 0, None).ok()?.first()?;
    let s1 = *curve_derivs_over(&row1, at_u, 0, None).ok()?.first()?;
    let dv = Ivl::from(nv1) - Ivl::from(nv0);
    if !dv.is_positive() {
        return None;
    }
    let frac = |s: f64, a: f64, b: f64| -> Option<Ivl> {
        if s == a {
            return Some(Ivl::from(0.0));
        }
        if s == b {
            return Some(Ivl::from(1.0));
        }
        let span = Ivl::from(b) - Ivl::from(a);
        if !span.is_positive() {
            return None;
        }
        let t = (Ivl::from(s) - Ivl::from(a)) / span;
        let t = Ivl::new(t.lo.max(0.0), t.hi.min(1.0));
        (!t.lo.is_nan() && !t.hi.is_nan() && t.lo <= t.hi).then_some(t)
    };
    let lerp_v3 = |p0: V3<Ivl>, p1: V3<Ivl>, t: Ivl| {
        let one_less = Ivl::from(1.0) - t;
        plus(scaled(p0, one_less), scaled(p1, t))
    };
    let lerp_ivl = |a: f64, b: f64, t: Ivl| {
        let one_less = Ivl::from(1.0) - t;
        one_less * Ivl::from(a) + t * Ivl::from(b)
    };
    let blend = |v: Ivl| -> Option<V3<Ivl>> {
        let b = (v - Ivl::from(nv0)) / dv;
        let b = Ivl::new(b.lo.max(0.0), b.hi.min(1.0));
        if b.lo.is_nan() || b.hi.is_nan() || b.lo > b.hi {
            return None;
        }
        Some(lerp_v3(s0, s1, b))
    };
    let (v_lo, v_hi) = if [w_lo, w_hi] == [lo, hi] {
        (Ivl::from(v_a), Ivl::from(v_b))
    } else {
        (
            lerp_ivl(v_a, v_b, frac(lo, w_lo, w_hi)?),
            lerp_ivl(v_a, v_b, frac(hi, w_lo, w_hi)?),
        )
    };
    let sa = blend(v_lo)?;
    let sb = blend(v_hi)?;
    let (c0_pt, c1_pt) = (point_of(c0_raw)?, point_of(c1_raw)?);
    let (ca, cb) = if [c_lo, c_hi] == [lo, hi] {
        (c0_pt, c1_pt)
    } else {
        (
            lerp_v3(c0_pt, c1_pt, frac(lo, c_lo, c_hi)?),
            lerp_v3(c0_pt, c1_pt, frac(hi, c_lo, c_hi)?),
        )
    };
    let d0 = norm_upper(minus(ca, sa))?;
    let d1 = norm_upper(minus(cb, sb))?;
    let worst = d0.max(d1);
    worst.is_finite().then_some(worst)
}

/// A curve's control points (enclosed) with their weights, and its knots.
type WeightedPiece = (Vec<(V3<Ivl>, f64)>, Vec<f64>);

/// Not upstream (#22034): the piece over `[lo, hi]` of the curve `cn` of degree 1 with two
/// control points of one positive weight (a line's data, whose domain may be far longer than
/// the edge's interval), as its two control points, enclosed, with that weight, and its knots
/// `[lo, lo, hi, hi]`. With equal weights the curve is affine in its parameter,
/// `C(t) = P_0 + (t - a) / (b - a) (P_1 - P_0)` over its domain `[a, b]`, so the piece is the
/// curve of degree 1 from `C(lo)` to `C(hi)` over `[lo, hi]`, at the same parameters. `None`
/// for any other curve, or `[lo, hi]` not within its domain.
fn line_piece(cn: &NurbsCurve, [lo, hi]: [f64; 2]) -> Option<WeightedPiece> {
    if !(cn.p == 1 && cn.n == 2 && cn.pw.len() == 8) {
        return None;
    }
    let (Some(&a), Some(&b)) = (cn.u.get(1), cn.u.get(2)) else {
        return None;
    };
    if !(a < b && a <= lo && lo < hi && hi <= b) {
        return None;
    }
    let at = |i: usize| -> Option<(V3<Ivl>, f64)> {
        let s = cn.pw.get(4 * i..4 * i + 4)?;
        let w = *s.get(3)?;
        Some((point_of([*s.first()?, *s.get(1)?, *s.get(2)?, w])?, w))
    };
    let ((p0, w0), (p1, w1)) = (at(0)?, at(1)?);
    if w0.to_bits() != w1.to_bits() {
        return None;
    }
    let span = Ivl::from(b) - Ivl::from(a);
    let on = |t: f64| {
        plus(
            p0,
            scaled(minus(p1, p0), (Ivl::from(t) - Ivl::from(a)) / span),
        )
    };
    Some((vec![(on(lo), w0), (on(hi), w0)], vec![lo, lo, hi, hi]))
}

/// The corner `P00`, the sides `E1 = P10 - P00`, `E2 = P01 - P00` and an upper bound on the
/// twist `|P11 - P10 - P01 + P00|` of a net of degree 1 by 1 with two by two control points of
/// one positive weight over clamped knots, enclosed; `None` for any other net.
pub fn bilinear_net(net: &Nurbs) -> Option<([V3<Ivl>; 3], f64)> {
    if !(net.p == 1 && net.q == 1 && net.nu == 2 && net.nv == 2 && net.pw.len() == 16) {
        return None;
    }
    let clamped = |k: &[f64]| matches!(k, [a, b, c, d] if a == b && b < c && c == d);
    if !(clamped(&net.u) && clamped(&net.v)) {
        return None;
    }
    // (the net's control points: u-major, `P_ij` at `(i nv + j) 4`)
    let corner = |i: usize| -> Option<(V3<Ivl>, f64)> {
        let s = net.pw.get(4 * i..4 * i + 4)?;
        let [x, y, z, w] = [*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?];
        Some((point_of([x, y, z, w])?, w))
    };
    let (p00, w00) = corner(0)?;
    let (p01, w01) = corner(1)?;
    let (p10, w10) = corner(2)?;
    let (p11, w11) = corner(3)?;
    if !(w00 == w01 && w00 == w10 && w00 == w11) {
        return None;
    }
    let twist = plus(minus(minus(p11, p10), p01), p00);
    Some(([p00, minus(p10, p00), minus(p01, p00)], norm_upper(twist)?))
}

/// Not upstream (#22930): the largest degree of the difference [`composed_trim_gap_bound`]
/// composes (its work grows with the square of it).
const COMPOSED_MAX_DEGREE: usize = 32;

/// Not upstream (#17740): how far [`composed_piece_bound`] refines the ratio `G / D` of
/// each piece ([`refined_ratio_bound`]): until the bound is at most `target`, or within `floor`
/// of the largest gap the pieces' ends show, or after `pieces` pieces.
#[derive(Clone, Copy, Debug)]
pub struct Refine {
    /// The bound below which no piece is cut further.
    pub target: f64,
    /// How far above the largest end value a bound may stay.
    pub floor: f64,
    /// The most pieces one piece of the composition is cut into.
    pub pieces: usize,
}

/// Two lists of distinct breakpoints: a curve's and a trim's, or a net's knots in `u` and `v`.
pub type BreakpointPair = [Vec<f64>; 2];

/// The structure [`composed_trim_gap_bound`] asks of its data: the curve's breakpoints and
/// the trim's, sharing endpoints or both covering `[lo, hi]`, and the net's distinct knots in
/// `u` and `v`, or `None` where it does not apply. With `any_spline` (#17740) a curve or a
/// trim that is not a chain of Bézier segments is taken too ([`clamped`], [`bezier_segment`]
/// works out its segments), and both must cover `[lo, hi]`.
pub fn composed_inputs(
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    [lo, hi]: [f64; 2],
    any_spline: bool,
) -> Option<(BreakpointPair, BreakpointPair)> {
    let degree =
        wn.p.checked_mul(net.p.checked_add(net.q)?)?
            .checked_add(cn.p)?;
    if degree > COMPOSED_MAX_DEGREE || !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return None;
    }
    if cn.pw.len() != 4 * cn.n
        || wn.pw.len() != 4 * wn.n
        || net.pw.len() != 4 * net.nu.checked_mul(net.nv)?
    {
        return None;
    }
    let chain =
        |c: &NurbsCurve| bezier_chain(&c.u, c.p, c.n) || (any_spline && clamped(&c.u, c.p, c.n));
    if !(chain(cn)
        && chain(wn)
        && bezier_chain(&net.u, net.p, net.nu)
        && bezier_chain(&net.v, net.q, net.nv))
    {
        return None;
    }
    let (curve, trim) = (distinct_knots(&cn.u), distinct_knots(&wn.u));
    // (#17740: with `any_spline`, each must cover `[lo, hi]`: an edge on part of its arc's
    // NURBS, whose trim runs over the edge's range only; the spans are then cut to the range,
    // [`composed_trim_gap_bound_with`])
    let covers =
        |b: &[f64]| matches!((b.first(), b.last()), (Some(&d0), Some(&d1)) if d0 <= lo && hi <= d1);
    let covered = covers(&curve) && covers(&trim);
    let same_ends = curve.first() == trim.first() && curve.last() == trim.last();
    if !(covered || (same_ends && !any_spline)) {
        return None;
    }
    let positive = |pw: &[f64]| {
        pw.chunks_exact(4)
            .all(|c| c.iter().all(|x| x.is_finite()) && c.get(3).is_some_and(|&w| w > 0.0))
    };
    if !(positive(&cn.pw) && positive(&wn.pw) && positive(&net.pw)) {
        return None;
    }
    Some((
        [curve, trim],
        [distinct_knots(&net.u), distinct_knots(&net.v)],
    ))
}

/// Not upstream (#17740): whether the knots `u` of a curve of degree `p` with `n` points are
/// clamped, finite and non-decreasing, with every interior knot of multiplicity at most `p`:
/// the curve is continuous, and each span with `u_k < u_(k+1)` is one Bézier segment set by
/// the points `k - p ..= k` ([`bezier_segment`]).
pub fn clamped(u: &[f64], p: usize, n: usize) -> bool {
    if p == 0 || n <= p || n.checked_add(p).and_then(|m| m.checked_add(1)) != Some(u.len()) {
        return false;
    }
    let mut runs: Vec<(f64, usize)> = Vec::new();
    for &x in u {
        if !x.is_finite() {
            return false;
        }
        match runs.last_mut() {
            Some((y, m)) if *y == x => *m += 1,
            Some((y, _)) if *y > x => return false,
            _ => runs.push((x, 1)),
        }
    }
    let Some((&(_, first), rest)) = runs.split_first() else {
        return false;
    };
    let Some((&(_, last), interior)) = rest.split_last() else {
        return false;
    };
    first == p + 1 && last == p + 1 && interior.iter().all(|&(_, m)| m <= p)
}

/// Not upstream (#17740): the Bézier segment of a curve over its knot span that starts at the
/// distinct knot `a`, as enclosures of its homogeneous points. The curve is a Bézier chain
/// (`chain`), whose segment is its own points, exactly, or else [`clamped`] (the caller
/// checks it once). The span `[a, b]` is `[u_k, u_(k+1)]` with `k` the last knot at `a`, and
/// its segment's `m`-th point is the curve's blossom at `p - m` copies of `a` and `m` of `b`
/// (Piegl and Tiller, The NURBS Book, 5.2: the points knot insertion gives), worked out from
/// the span's `p + 1` points by de Boor's recursion with the `r`-th argument at its `r`-th
/// level. Each step is `α d_i + (1 - α) d_(i-1)` with `α = (t - u_i) / (u_(i+p+1-r) - u_i)`
/// in `[0, 1]` (`t` in the span), enclosed, cut to `[0, 1]` and the result cut to the hull of
/// its two points, so each point is a convex combination of enclosures and is enclosed, and a
/// coordinate the points share (a weight of 1) stays exact. Taken span by span, no rounding
/// carries from one segment to the next: knot insertion along the curve (A5.6) hands each
/// segment's points on to the next, and on a trim of a thousand segments their enclosures grow
/// past what [`fit_in_span`] keeps clear of a knot; and only the spans the bound visits are
/// worked out, after its cancel check. `None` for data not of that shape, or an enclosure not
/// finite.
pub fn bezier_segment(c: &NurbsCurve, chain: bool, a: f64) -> Option<Vec<[Ivl; 4]>> {
    let (p, n, u) = (c.p, c.n, &c.u);
    let point = |i: usize| -> Option<[Ivl; 4]> {
        let s = c.pw.get(4 * i..4 * i + 4)?;
        Some([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?].map(Ivl::from))
    };
    let knot = |i: usize| u.get(i).copied();
    let k = u.partition_point(|&x| x <= a).checked_sub(1)?;
    let b = knot(k + 1)?;
    if !(p <= k && k < n && knot(k)? == a && a < b) {
        return None;
    }
    let first = k - p;
    if chain {
        return (first..=k).map(point).collect();
    }
    // (`α x + (1 - α) y`, each coordinate cut to the hull of the two)
    let blend = |x: [Ivl; 4], y: [Ivl; 4], t: Ivl| -> [Ivl; 4] {
        let rest = Ivl::from(1.0) - t;
        let mut out = x;
        for ((z, x), y) in out.iter_mut().zip(x).zip(y) {
            let s = t * x + rest * y;
            *z = Ivl {
                lo: s.lo.max(x.lo.min(y.lo)),
                hi: s.hi.min(x.hi.max(y.hi)),
            };
        }
        out
    };
    let mut segment = Vec::new();
    for m in 0..=p {
        let mut d: Vec<[Ivl; 4]> = (first..=k).map(point).collect::<Option<_>>()?;
        for r in 1..=p {
            let t = Ivl::from(if r <= p - m { a } else { b });
            for i in (r..=p).rev() {
                let (lo, hi) = (knot(first + i)?, knot(k + 1 + i - r)?);
                let den = Ivl::from(hi) - Ivl::from(lo);
                if !den.is_positive() {
                    return None;
                }
                let al = (t - Ivl::from(lo)) / den;
                let al = Ivl::new(al.lo.max(0.0), al.hi.min(1.0));
                *d.get_mut(i)? = blend(*d.get(i)?, *d.get(i - 1)?, al);
            }
        }
        segment.push(*d.get(p)?);
    }
    segment
        .iter()
        .all(|x| {
            x.iter()
                .all(|c| c.lo.is_finite() && c.hi.is_finite() && c.lo <= c.hi)
        })
        .then_some(segment)
}

/// The distinct values of the (non-decreasing) knots `k`.
pub fn distinct_knots(k: &[f64]) -> Vec<f64> {
    let mut out: Vec<f64> = Vec::new();
    for &x in k {
        if out.last() != Some(&x) {
            out.push(x);
        }
    }
    out
}

/// Not upstream (#24801): for [`composed_segment_bound`], the part over the parameters
/// `[a, b]` of the Bézier segment `pts` (homogeneous, enclosed) over `[t0, t1]`, as
/// enclosures of the exact points of that part over `[0, 1]`: cut at `b`'s fraction of
/// `[t0, t1]`, then at `a`'s fraction of `[t0, b]` ([`split_bezier`]). The fractions are
/// enclosed, not rounded: one breakpoint has different fractions on the curve's segment and
/// on the trim's, so parts cut at rounded fractions would not run over the same parameters.
/// `None` unless `t0 <= a < b <= t1`.
pub fn bezier_part<const N: usize>(
    pts: &[[Ivl; N]],
    [t0, t1]: [f64; 2],
    [a, b]: [f64; 2],
) -> Option<Vec<[Ivl; N]>> {
    if !(t0 <= a && a < b && b <= t1) {
        return None;
    }
    let fraction =
        |x: f64, end: f64| (Ivl::from(x) - Ivl::from(t0)) / (Ivl::from(end) - Ivl::from(t0));
    let mut part = pts.to_vec();
    if b < t1 {
        part = split_bezier(&part, fraction(b, t1)).0;
    }
    if t0 < a {
        part = split_bezier(&part, fraction(a, b)).1;
    }
    Some(part)
}

/// Not upstream: the most cuts [`composed_segment_bound`] makes in one span.
pub const COMPOSED_MAX_CUTS: usize = 16;

/// Not upstream: how far (a share of the span) a trim piece's hull may pass the span it lies
/// in before [`composed_piece_bound`] cuts it rather than scale it into the span: the hull of
/// a piece cut at a knot passes it by a few roundings. Also how far (a share of the end span)
/// a hull may pass the net's first or last knot before [`fit_in_span`] refuses it: a boolean's
/// trim on its net's end passes it by an ulp (1e-16 to 1e-15 of the net's range on a bore's
/// cylinder). The bound holds at any distance, the run past the end counted by
/// [`past_end_slack`]; the share only keeps a hull that leaves the face refused, as the
/// bisection refuses one past a share of its net.
const COMPOSED_CUT_PAST: f64 = 1.0e-10;

/// Not upstream (#17740): a bound on `max |G(σ)| / D(σ)` over `σ` in `[0, 1]`, for the
/// polynomials `G` (three coordinates) and `D` in Bernstein form (enclosed coefficients, `D`
/// positive), refined where [`composed_piece_bound`]'s bound `max_m |G_m| / min_m D_m` is
/// loose. The bound of a part of `[0, 1]` is that ratio over the part's coefficients (de
/// Casteljau at the part's middle, [`split_bezier`], each coefficient a convex combination of
/// the ones before, enclosed); the part with the largest bound is cut in two until that bound
/// is at most `refine.target`, or, once the largest value at an end of a part is past the
/// target (the end coefficients are the polynomials' values there: `|G_0| / D_0` is the ratio
/// at the part's start, a lower bound on its largest value), within `refine.floor` of that
/// value, or `refine.pieces` parts are made. The answer is the largest bound of the parts, so
/// it holds over `[0, 1]` whichever stop ends it: the Bernstein basis of each part is
/// non-negative with sum 1 over that part, so there `|G| <= max_m |G_m|` and
/// `D >= min_m D_m`. A coefficient's bound closes on the polynomial's range with the square of
/// the part's length, so a few cuts bring the bound to the largest gap where the bound over
/// `[0, 1]` overshoots it many times. A part whose `D` coefficients do not all show positive
/// is cut like any other (its bound is infinite); `None` if one is left at the end or a bound
/// is not finite.
pub fn refined_ratio_bound(g: &[Vec<Ivl>], den: &[Ivl], refine: Refine) -> Option<f64> {
    let (gx, gy, gz) = (g.first()?, g.get(1)?, g.get(2)?);
    if !(gx.len() == den.len() && gy.len() == den.len() && gz.len() == den.len()) {
        return None;
    }
    let first: Vec<[Ivl; 4]> = (0..den.len())
        .map(|m| Some([*gx.get(m)?, *gy.get(m)?, *gz.get(m)?, *den.get(m)?]))
        .collect::<Option<_>>()?;
    // (a part's bound, and the larger of the ratios at its two ends)
    let measure = |c: &[[Ivl; 4]]| -> Option<(f64, f64)> {
        let least = c.iter().map(|x| x[3].lo).fold(f64::INFINITY, f64::min);
        let mut most = 0.0_f64;
        for x in c {
            most = most.max(norm_upper(V3 {
                x: x[0],
                y: x[1],
                z: x[2],
            })?);
        }
        let upper = if least > 0.0 && least.is_finite() {
            (Ivl::from(most) / Ivl::from(least)).hi
        } else {
            f64::INFINITY
        };
        let mut lower = 0.0_f64;
        for x in [c.first()?, c.last()?] {
            let d = x[3].hi;
            if d > 0.0 && d.is_finite() {
                let size = norm_lower(V3 {
                    x: x[0],
                    y: x[1],
                    z: x[2],
                })?;
                lower = lower.max((Ivl::from(size) / Ivl::from(d)).lo);
            }
        }
        Some((upper, lower))
    };
    let (upper, mut lower) = measure(&first)?;
    let mut parts: Vec<(Vec<[Ivl; 4]>, f64)> = vec![(first, upper)];
    loop {
        let (at, worst) = parts
            .iter()
            .enumerate()
            .map(|(i, (_, b))| (i, *b))
            .fold((0, f64::NEG_INFINITY), |a, b| if b.1 > a.1 { b } else { a });
        // (within `floor` of a gap shown past the target: no cut decides more)
        let close = worst.is_finite()
            && lower > refine.target
            && (Ivl::from(worst) - Ivl::from(lower)).hi <= refine.floor;
        if worst <= refine.target || close || parts.len() >= refine.pieces {
            break;
        }
        // (the worst part's left half takes its place, its right half goes last)
        let slot = parts.get_mut(at)?;
        let (left, right) = split_bezier(&slot.0, 0.5);
        let (left_bound, left_lower) = measure(&left)?;
        let (right_bound, right_lower) = measure(&right)?;
        lower = lower.max(left_lower).max(right_lower);
        *slot = (left, left_bound);
        parts.push((right, right_bound));
    }
    let worst = parts.iter().map(|(_, b)| *b).fold(0.0_f64, f64::max);
    worst.is_finite().then_some(worst)
}

/// Not upstream: for [`composed_piece_bound`], the parameter in `(0, 1)` at which to cut a
/// trim piece (homogeneous `(U, V, Ω)` points `tw`) whose hull passes the span of the net's
/// distinct knots `knots` it mostly lies in by more than [`COMPOSED_CUT_PAST`] of that span,
/// in `u` first, then in `v`: where the piece's coordinate meets the knot it passes, found by
/// bisection on the points' midpoints, or the middle where its ends do not straddle the knot.
/// Any cut is sound (each part is bounded as it is); this one leaves the parts on either side
/// of the knot. `None` where the hull passes no knot by that much.
pub fn knot_crossing(tw: &[[Ivl; 3]], knots: &[Vec<f64>; 2]) -> Option<f64> {
    for (c, k) in knots.iter().enumerate() {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for t in tw {
            let x = coordinate(*t.get(c)?, *t.get(2)?);
            lo = lo.min(x.lo);
            hi = hi.max(x.hi);
        }
        if !(lo.is_finite() && hi.is_finite()) {
            return None;
        }
        let spans = k.len().checked_sub(1)?;
        let middle = 0.5 * lo + 0.5 * hi;
        let a = k
            .get(..spans)?
            .partition_point(|&x| x <= middle)
            .saturating_sub(1);
        let (ka, kb) = (*k.get(a)?, *k.get(a + 1)?);
        let slack = COMPOSED_CUT_PAST * (kb - ka);
        let knot = if lo < ka - slack {
            ka
        } else if hi > kb + slack {
            kb
        } else {
            continue;
        };
        // (the coordinate at `s` on the points' midpoints, by de Casteljau)
        let at = |s: f64| -> Option<f64> {
            let mut pts: Vec<[f64; 2]> = tw
                .iter()
                .map(|t| Some([t.get(c)?.mid(), t.get(2)?.mid()]))
                .collect::<Option<_>>()?;
            for level in 1..pts.len() {
                for i in 0..pts.len() - level {
                    let (x0, x1) = (*pts.get(i)?, *pts.get(i + 1)?);
                    *pts.get_mut(i)? = [
                        (1.0 - s).mul_add(x0[0], s * x1[0]),
                        (1.0 - s).mul_add(x0[1], s * x1[1]),
                    ];
                }
            }
            let [x, w] = *pts.first()?;
            Some(x / w - knot)
        };
        let (f0, f1) = (at(0.0)?, at(1.0)?);
        let mut s = 0.5;
        if f0.is_finite() && f1.is_finite() && (f0 < 0.0) != (f1 < 0.0) {
            let (mut a0, mut a1) = (0.0_f64, 1.0_f64);
            for _ in 0..60 {
                let m = 0.5 * (a0 + a1);
                if (at(m)? < 0.0) == (f0 < 0.0) {
                    a0 = m;
                } else {
                    a1 = m;
                }
            }
            s = 0.5 * (a0 + a1);
        }
        return (s > 0.0 && s < 1.0).then_some(s);
    }
    None
}

/// Not upstream: the Bézier points `pts` (homogeneous, enclosed) cut at `s` in `(0, 1)` by de
/// Casteljau, as enclosures of the exact points of the two parts, each over `[0, 1]`: the part
/// over `[0, s]`, then the part over `[s, 1]`. `s` is an enclosure of the exact cut parameter
/// ([`bezier_part`]'s fractions) or that parameter itself. Each new coordinate
/// `x0 + s (x1 - x0)` is a convex combination of the two it comes from, so its enclosure is
/// cut to their hull: a coordinate the points share stays exact (a trim along its net's end
/// row stays on it).
pub fn split_bezier<const N: usize>(
    pts: &[[Ivl; N]],
    s: impl Into<Ivl>,
) -> (Vec<[Ivl; N]>, Vec<[Ivl; N]>) {
    let t = s.into();
    let mut work: Vec<[Ivl; N]> = pts.to_vec();
    let n = work.len();
    let mut left = Vec::new();
    let mut right = Vec::new();
    for level in 0..n {
        left.extend(work.first().copied());
        right.extend(work.get(n - 1 - level).copied());
        for i in 0..n - 1 - level {
            if let (Some(&x0), Some(&x1)) = (work.get(i), work.get(i + 1)) {
                if let Some(slot) = work.get_mut(i) {
                    *slot = core::array::from_fn(|c| {
                        let (a, b) = (x0.get(c).copied(), x1.get(c).copied());
                        let (Some(a), Some(b)) = (a, b) else {
                            return Ivl::from(f64::NAN);
                        };
                        let x = a + t * (b - a);
                        Ivl {
                            lo: x.lo.max(a.lo.min(b.lo)),
                            hi: x.hi.min(a.hi.max(b.hi)),
                        }
                    });
                }
            }
        }
    }
    right.reverse();
    (left, right)
}

/// The share of a span [`fit_in_span`] keeps clear at each end: a few thousand roundings, so
/// the scaled points' enclosures lie inside, and a move of at most this share of the span
/// added to the bound.
const FIT_MARGIN: f64 = 1.0e-12;

/// For [`composed_segment_bound`]: the span of the distinct knots `k` the trim segment's
/// coordinate `c` (0 for `u`, 1 for `v`) lies in, the first and last span its control points
/// reach, and how far at most they were moved into it (0 where they lie in it). Points past it
/// are scaled into it about its middle `m`, `x~ = m + λ (x - m)` in each homogeneous point
/// (`λ` rounded down, the result checked in the span), which moves each point of the segment
/// by `(1 - λ) |x - m|`, at most `(1 - λ) max_i |x_i - m|`, through the spans between the
/// points and the span. A point past the net's end by at most [`COMPOSED_CUT_PAST`] of the end
/// span is scaled the same way; its clamped point is no further from its scaled point than
/// itself, within the end span (the rest of its move, past the end, is
/// [`past_end_slack`]'s). `None` further past the
/// net's ends, where the points reach past the span's neighbours (the move would run through
/// spans whose speed is not taken), or where the scaled points are not shown in the span.
pub fn fit_in_span(tw: &mut [[Ivl; 3]], c: usize, k: &[f64]) -> Option<(usize, [usize; 2], f64)> {
    let (&first, &last) = (k.first()?, k.last()?);
    let spans = k.len().checked_sub(1)?;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for t in tw.iter() {
        let x = coordinate(*t.get(c)?, *t.get(2)?);
        lo = lo.min(x.lo);
        hi = hi.max(x.hi);
    }
    // (#24801: past the net's ends only by a rounding, [`COMPOSED_CUT_PAST`] of the end span;
    // the ends themselves always, where that share is under a rounding of a knot)
    let first_span = Ivl::from(*k.get(1)?) - Ivl::from(first);
    let last_span = Ivl::from(last) - Ivl::from(*k.get(spans.checked_sub(1)?)?);
    let floor = (Ivl::from(first) - Ivl::from(COMPOSED_CUT_PAST) * first_span)
        .hi
        .min(first);
    let ceiling = (Ivl::from(last) + Ivl::from(COMPOSED_CUT_PAST) * last_span)
        .lo
        .max(last);
    if !(floor <= lo && hi <= ceiling) {
        return None;
    }
    let middle = 0.5 * (lo + hi);
    // (the last span that starts at or below the middle: the knots are distinct and ascending;
    // the first span for a hull wholly a rounding below the net's first knot)
    let a = k
        .get(..spans)?
        .partition_point(|&x| x <= middle)
        .saturating_sub(1);
    let (ka, kb) = (*k.get(a)?, *k.get(a + 1)?);
    // (a point past the net's end moves within the end span, from the net's end inwards)
    let reach = [
        if lo < ka && a > 0 { a - 1 } else { a },
        if hi > kb && a + 1 < spans { a + 1 } else { a },
    ];
    // (every point moves between where it is and the span, so the hull must lie in the spans
    // `reach` names, whose speeds bound the move, or past the net's end next to them)
    if lo.max(first) < *k.get(reach[0])? || hi.min(last) > *k.get(reach[1] + 1)? {
        return None;
    }
    if ka <= lo && hi <= kb {
        return Some((a, reach, 0.0));
    }
    let m = Ivl::from(0.5 * ka + 0.5 * kb);
    let mut far = 0.0_f64;
    for t in tw.iter() {
        far = far.max((coordinate(*t.get(c)?, *t.get(2)?) - m).mag());
    }
    // (the scaled points are aimed a little inside the span, [`FIT_MARGIN`] of its size, so
    // that their enclosures, a few roundings wide, are shown in it)
    let half = (m - Ivl::from(ka)).lo.min((Ivl::from(kb) - m).lo);
    let aim = (Ivl::from(half) - Ivl::from(FIT_MARGIN) * Ivl::from(half)).lo;
    let lambda = (Ivl::from(aim) / Ivl::from(far)).lo;
    if !(lambda > 0.0 && lambda < 1.0) {
        return None;
    }
    let lambda = Ivl::from(lambda);
    for t in tw.iter_mut() {
        let w = *t.get(2)?;
        let x = t.get_mut(c)?;
        *x = m * w + lambda * (*x - m * w);
        let at = coordinate(*x, w);
        if !(ka <= at.lo && at.hi <= kb) {
            return None;
        }
    }
    let shift = ((Ivl::from(1.0) - lambda) * Ivl::from(far)).hi;
    shift.is_finite().then_some((a, reach, shift))
}

/// The coordinate `x / w` of a homogeneous point, enclosed: `x` itself for a weight of exactly 1
/// (an interval quotient would widen it by a rounding, and a point on the net's end would seem
/// past it).
pub fn coordinate(x: Ivl, w: Ivl) -> Ivl {
    if w.lo == 1.0 && w.hi == 1.0 {
        x
    } else {
        x / w
    }
}

/// Upper bounds `(L_u, L_v)` on the speed of the net `net` along `u` and along `v` over the
/// patches of the spans `u_reach` by `v_reach` (first and last, of the distinct `knots`). Each
/// iso curve of a rational Bézier patch has points that are its own averaged (weights between
/// the patch's least and largest), so its speed is at most `2 p w_max diam / (h w_min)`, as
/// [`row_lipschitz`] bounds a row's; the net is continuous across its knots, so the largest
/// over the patches bounds it across them.
pub fn patch_speeds(
    net: &Nurbs,
    [ku, kv]: &[Vec<f64>; 2],
    u_reach: [usize; 2],
    v_reach: [usize; 2],
) -> Option<(f64, f64)> {
    let (p, q) = (net.p, net.q);
    let (mut lu, mut lv) = (0.0_f64, 0.0_f64);
    for a in u_reach[0]..=u_reach[1] {
        for b in v_reach[0]..=v_reach[1] {
            let mut points: Vec<V3<Ivl>> = Vec::new();
            let (mut w_max, mut w_min) = (0.0_f64, f64::INFINITY);
            for i in 0..=p {
                for k in 0..=q {
                    let at = 4 * (a * p + i).checked_mul(net.nv)?.checked_add(b * q + k)?;
                    let s = net.pw.get(at..at + 4)?;
                    let w = *s.get(3)?;
                    points.push(point_of([*s.first()?, *s.get(1)?, *s.get(2)?, w])?);
                    w_max = w_max.max(w);
                    w_min = w_min.min(w);
                }
            }
            if w_min.is_nan() || w_min <= 0.0 {
                return None;
            }
            let mut diam = 0.0_f64;
            for x in &points {
                for y in &points {
                    diam = diam.max(norm_upper(minus(*x, *y))?);
                }
            }
            let hu = Ivl::from(*ku.get(a + 1)?) - Ivl::from(*ku.get(a)?);
            let hv = Ivl::from(*kv.get(b + 1)?) - Ivl::from(*kv.get(b)?);
            if !(hu.is_positive() && hv.is_positive()) {
                return None;
            }
            let ratio = Ivl::from(w_max) * Ivl::from(diam) / Ivl::from(w_min);
            lu = lu.max((Ivl::from(2.0 * p as f64) * ratio / hu).hi);
            lv = lv.max((Ivl::from(2.0 * q as f64) * ratio / hv).hi);
        }
    }
    (lu.is_finite() && lv.is_finite()).then_some((lu, lv))
}

/// Pascal's triangle up to [`COMPOSED_MAX_DEGREE`] (0 past each row's end), made once. Each
/// `C(n, k)` is the product `Π_{i=1..k} (n - k + i) / i` in integers: after `i` factors it is
/// `C(n - k + i, i)`, so each division is exact, and the largest value before one,
/// `i C(n - k + i, i)`, is at most `32 C(32, 16)`, far below `2^53` (each is exact as an `f64`).
static BINOMIALS: std::sync::LazyLock<[[f64; COMPOSED_MAX_DEGREE + 1]; COMPOSED_MAX_DEGREE + 1]> =
    std::sync::LazyLock::new(|| {
        core::array::from_fn(|n| {
            core::array::from_fn(|k| {
                if k > n {
                    return 0.0;
                }
                (1..=k).fold(1_u64, |c, i| c * (n - k + i) as u64 / i as u64) as f64
            })
        })
    });

/// `C(n, k)`, exactly; `None` past [`COMPOSED_MAX_DEGREE`] or for `k > n`.
pub fn binomial(n: usize, k: usize) -> Option<f64> {
    if k > n {
        return None;
    }
    BINOMIALS.get(n)?.get(k).copied()
}

/// The Bernstein coefficients over `[0, 1]` of the product of two polynomials given by
/// theirs, enclosed: `c_m = Σ_{i+k=m} C(a, i) C(b, k) / C(a + b, m) x_i y_k`.
pub fn bernstein_product(x: &[Ivl], y: &[Ivl]) -> Option<Vec<Ivl>> {
    let (a, b) = (x.len().checked_sub(1)?, y.len().checked_sub(1)?);
    let degree = a.checked_add(b)?;
    if degree > COMPOSED_MAX_DEGREE {
        return None;
    }
    let mut out = vec![Ivl::from(0.0); degree + 1];
    for (i, &xi) in x.iter().enumerate() {
        let ci = binomial(a, i)?;
        for (k, &yk) in y.iter().enumerate() {
            let denominator = binomial(degree, i + k)?;
            // Each positive integer product is at most its denominator by
            // Vandermonde's identity. All these integers are below 2^53,
            // so the multiplication is exact. Enclose the rounded quotient.
            let numerator = ci * binomial(b, k)?;
            let c = if numerator == denominator {
                Ivl::from(1.0)
            } else {
                let fraction = numerator / denominator;
                Ivl::new(next_down(fraction), next_up(fraction))
            };
            let slot = out.get_mut(i + k)?;
            *slot = *slot + c * xi * yk;
        }
    }
    Some(out)
}

/// The Bernstein coefficients of `x^0, ..., x^n` for the polynomial with coefficients `x`
/// (`x^0` the constant 1, of degree 0).
pub fn bernstein_powers(x: &[Ivl], n: usize) -> Option<Vec<Vec<Ivl>>> {
    let mut out = vec![vec![Ivl::from(1.0)]];
    for _ in 0..n {
        let next = bernstein_product(out.last()?, x)?;
        out.push(next);
    }
    Some(out)
}

pub fn dot(a: V3<Ivl>, b: V3<Ivl>) -> Ivl {
    a.x * b.x + a.y * b.y + a.z * b.z
}

pub fn cross(a: V3<Ivl>, b: V3<Ivl>) -> V3<Ivl> {
    V3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

/// 2D UV axis-aligned window `[[u_min, u_max], [v_min, v_max]]`.
pub type UvBox = [[f64; 2]; 2];

/// UV bounding box of `pts` (`None` if empty or no coordinates are finite).
pub fn uv_window(pts: &[Point2]) -> Option<UvBox> {
    let mut window = None;
    for &pt in pts {
        uv_box_add(&mut window, pt);
    }
    window
}

/// Widens the 2D UV bounding box `window` to include finite `pt`.
pub fn uv_box_add(window: &mut Option<UvBox>, pt: Point2) {
    if !(pt.x.is_finite() && pt.y.is_finite()) {
        return;
    }
    *window = Some(match *window {
        Some([[u0, u1], [v0, v1]]) => [[u0.min(pt.x), u1.max(pt.x)], [v0.min(pt.y), v1.max(pt.y)]],
        None => [[pt.x, pt.x], [pt.y, pt.y]],
    });
}

/// Not upstream (tangency-labs/solidcraft#23213): whether the control points of `cn` whose
/// basis functions may not vanish in `[lo, hi]` have one weight and lie on the line through
/// the first and the last of them, each within `1e-9` of that segment's length (the relative
/// scale [`NetSurface::of`] probes to): the curve is then that line there. A choice of the
/// bisection's first pieces only ([`line_on_ruled_net`]), so a rounding either way costs time,
/// never the bound.
pub fn straight_over(cn: &NurbsCurve, lo: f64, hi: f64) -> bool {
    let mut points: Vec<[f64; 4]> = Vec::new();
    for i in 0..cn.n {
        let (Some(&a), Some(&b)) = (cn.u.get(i), cn.u.get(i + cn.p + 1)) else {
            return false;
        };
        if !(a <= hi && b >= lo) {
            continue;
        }
        let Some(s) = cn.pw.get(4 * i..4 * i + 4) else {
            return false;
        };
        let (Some(&x), Some(&y), Some(&z), Some(&w)) = (s.first(), s.get(1), s.get(2), s.get(3))
        else {
            return false;
        };
        points.push([x, y, z, w]);
    }
    let (Some(&first), Some(&last)) = (points.first(), points.last()) else {
        return false;
    };
    let w = first[3];
    if !(w.is_finite() && w > 0.0) || points.iter().any(|q| q[3] != w) {
        return false;
    }
    let at = |q: [f64; 4]| crate::math::Vec3::new(q[0] / w, q[1] / w, q[2] / w);
    let (a, b) = (at(first), at(last));
    let along = b - a;
    let length = along.length();
    if !(length.is_finite() && length > 0.0) {
        return false;
    }
    points
        .iter()
        .all(|&q| (at(q) - a).cross(along).length() <= 1e-9 * length * length)
}

/// `w(t)` of the straight map from `[lo, hi]` onto `[w0, w1]`, enclosed for every `t` in `t`.
pub fn along(t: Ivl, [lo, hi]: [f64; 2], [w0, w1]: [f64; 2]) -> Ivl {
    let slope = (Ivl::from(w1) - Ivl::from(w0)) / (Ivl::from(hi) - Ivl::from(lo));
    Ivl::from(w0) + (t - Ivl::from(lo)) * slope
}

/// [`along`]'s slope, enclosed.
pub fn slope([lo, hi]: [f64; 2], [w0, w1]: [f64; 2]) -> Ivl {
    (Ivl::from(w1) - Ivl::from(w0)) / (Ivl::from(hi) - Ivl::from(lo))
}

/// `x` cut to `[a, b]` (both ends of `x` past it become its ends): the map's exact values lie
/// between its exact ends, which lie in `[a, b]`, so cutting the enclosure keeps them.
pub fn clamp_ivl(x: Ivl, a: f64, b: f64) -> Ivl {
    let (lo, hi) = (a.min(b), a.max(b));
    Ivl::new(x.lo.max(lo).min(hi), x.hi.min(hi).max(lo))
}

/// Points of a UV trim at which its surface's net is checked to give the surface's point
/// ([`NetSurface::of`]): a sanity probe that the net is parameterised as the surface, never
/// part of the bound.
pub const TRIM_PROBES: usize = 9;

/// Not upstream: [`line_nurb_slack`] of the line `l` and its NURB (made on a copy when it has
/// none), a UV line when `is_2d`: how far its analytic point can be from its NURB's exact point
/// at the same parameter. `None` where that NURB's data is not two control points of weight
/// one, or a number is not finite.
#[must_use]
pub fn line_evaluation_slack(l: &Line, is_2d: bool) -> Option<f64> {
    use crate::surface::surface::exact_pieces::exact_nurbs_curve_data;
    let base = l.base_with_nurb().ok()?;
    let (cn, _, _, _, _) = exact_nurbs_curve_data(&base, is_2d).ok()?;
    line_nurb_slack(l, &cn, is_2d)
}

/// Not upstream: a bound on the distance between a line's analytic point (`P + s scale V`,
/// [`Line::evaluate_point`]) at a NURB parameter `t` of the domain of `cn`, the line's NURB
/// data (two control points `Q_0`, `Q_1` of weight one), and the exact point of that NURB at
/// `t`. With `E(t)` the line's exact point (affine in `t`): the analytic point is within
/// `e(t)` ([`Curve::point_error_bound`]) of `E(t)` in each coordinate, and `e` grows with `|s|`,
/// affine in `t`, so it is at most its larger value at the domain's ends `t_0`, `t_1`. Each
/// `Q_i` is within `|Q_i - A(t_i)| + e(t_i)` of `E(t_i)` in each coordinate (`A` the analytic
/// point, the difference measured and rounded up), so the NURB's point, the blend of the `Q_i`
/// by `1 - λ` and `λ` with `E` affine, is within the larger of those of `E(t)`. The sum of the
/// two, per coordinate, times `√3` for the distance, rounded up. Unlike a bound in the size of
/// the NURB's own points, this holds for a piece of a line far from its point `P`, and for a
/// NURB that is not the line's (the difference is counted). `None` for data of another shape or
/// numbers not finite.
pub fn line_nurb_slack(l: &Line, cn: &NurbsCurve, is_2d: bool) -> Option<f64> {
    if cn.p != 1 || cn.n != 2 {
        return None;
    }
    let (t0, t1) = (*cn.u.get(1)?, *cn.u.get(2)?);
    let up = |x: f64| x * (1.0 + 4.0 * f64::EPSILON);
    let dims = if is_2d { 2 } else { 3 };
    let mut e_max = 0.0_f64;
    let mut q_max = 0.0_f64;
    for (i, t) in [t0, t1].into_iter().enumerate() {
        let q = cn.pw.get(4 * i..4 * i + 4)?;
        if q.get(3) != Some(&1.0) {
            return None;
        }
        let e = l.point_error(t)?;
        let a = l.evaluate_point(t);
        let off = [a.x, a.y, a.z]
            .iter()
            .zip(q)
            .take(dims)
            .fold(0.0_f64, |m, (a, q)| m.max(up((a - q).abs())));
        e_max = e_max.max(e);
        q_max = q_max.max(up(off + e));
    }
    let slack = up(up(e_max + q_max) * up(3.0_f64.sqrt()));
    slack.is_finite().then_some(slack)
}

/// Newton steps toward the nearest curve parameter of each trim image point ([`reparametrisation`]):
/// only how tight the bound is depends on them, never whether it holds.
pub const NEAREST_STEPS: usize = 6;
/// The most points `ψ` passes through, and the deepest it halves a gap between two of them
/// ([`reparametrisation`]).
pub const PSI_MAX_POINTS: usize = 4097;
pub const PSI_MAX_DEPTH: u32 = 16;
/// The narrowest gap between two points of `ψ` that halving makes: a piece of the bisection
/// this many halvings above its deepest ([`MAX_DEPTH`]), so a steep stretch of `ψ` spans
/// pieces the bisection can still split (`ψ` steep over a narrower gap leaves its second-order
/// term large in the deepest piece that holds it).
pub const PSI_MIN_GAP_LEVELS: u32 = 10;
/// The pieces each knot span of the curve and of the trim is cut into for `ψ`'s first points.
pub const PSI_PER_SPAN: usize = 4;

/// The C^1 piecewise cubic through `points` (`(s_i, t_i)`, `s` increasing from `lo` to `hi`)
/// with Fritsch-Butland slopes (no overshoot where the `t_i` are monotone), as a non-rational
/// B-spline with double interior knots: its control values are the inner Bezier points of each
/// piece, clamped into `[lo, hi]`, its first `lo` and its last `hi`. The double knots make the
/// B-spline C^1 whatever its control values are; the values only decide how close it stays to
/// the points. `None` for fewer than two points or `s` not increasing.
pub fn hermite_psi(points: &[(f64, f64)], [lo, hi]: [f64; 2]) -> Option<NurbsCurve> {
    let pieces = points.len().saturating_sub(1);
    if pieces == 0 || points.windows(2).any(|w| !matches!(w, [a, b] if a.0 < b.0)) {
        return None;
    }
    let slope = |i: usize| -> f64 {
        match (points.get(i), points.get(i + 1)) {
            (Some(a), Some(b)) => (b.1 - a.1) / (b.0 - a.0),
            _ => 0.0,
        }
    };
    let width = |i: usize| -> f64 {
        match (points.get(i), points.get(i + 1)) {
            (Some(a), Some(b)) => b.0 - a.0,
            _ => 0.0,
        }
    };
    let tangent = |i: usize| -> f64 {
        if i == 0 {
            return slope(0);
        }
        if i == pieces {
            return slope(pieces - 1);
        }
        let (d0, d1) = (slope(i - 1), slope(i));
        if d0 * d1 <= 0.0 {
            return 0.0;
        }
        let (h0, h1) = (width(i - 1), width(i));
        let (w1, w2) = (2.0 * h1 + h0, h1 + 2.0 * h0);
        (w1 + w2) / (w1 / d0 + w2 / d1)
    };
    let mut u = vec![lo; 4];
    let mut pw = vec![lo, 0.0, 0.0, 1.0];
    for i in 0..pieces {
        let (Some(a), Some(b)) = (points.get(i), points.get(i + 1)) else {
            return None;
        };
        let h = b.0 - a.0;
        let inner = [a.1 + h * tangent(i) / 3.0, b.1 - h * tangent(i + 1) / 3.0];
        for x in inner {
            if !x.is_finite() {
                return None;
            }
            pw.extend([x.max(lo).min(hi), 0.0, 0.0, 1.0]);
        }
        if i + 1 < pieces {
            u.extend([b.0, b.0]);
        }
    }
    pw.extend([hi, 0.0, 0.0, 1.0]);
    u.extend([hi; 4]);
    let n = pw.len() / 4;
    if u.len() != n + 4 {
        return None;
    }
    Some(NurbsCurve { p: 3, n, u, pw })
}

/// `ψ(s)` of a reparametrisation [`hermite_psi`] built, in double arithmetic (de Boor's
/// algorithm on its non-rational control values), clamped to `[lo, hi]`: the steering value of
/// [`reparametrisation`]'s checks, not an enclosure. `None` outside `ψ`'s domain or where the
/// value is not finite.
pub fn psi_at(psi: &NurbsCurve, s: f64, [lo, hi]: [f64; 2]) -> Option<f64> {
    let p = psi.p;
    let (&d0, &d1) = (psi.u.get(p)?, psi.u.get(psi.n)?);
    if !(d0 <= s && s <= d1) {
        return None;
    }
    // the span `[u_k, u_k+1)` holding `s` (the last non-empty one at the domain's end)
    let span = psi.u.get(p..psi.n)?;
    let k = p + span.partition_point(|&x| x <= s).saturating_sub(1);
    let mut d: Vec<f64> = (0..=p)
        .map(|j| psi.pw.get(4 * (k + j - p)).copied())
        .collect::<Option<_>>()?;
    for r in 1..=p {
        for j in (r..=p).rev() {
            let i = k + j - p;
            let (&ui, &uip) = (psi.u.get(i)?, psi.u.get(i + p + 1 - r)?);
            let den = uip - ui;
            let a = if den > 0.0 { (s - ui) / den } else { 0.0 };
            let (&prev, &cur) = (d.get(j - 1)?, d.get(j)?);
            *d.get_mut(j)? = (1.0 - a) * prev + a * cur;
        }
    }
    let at = *d.get(p)?;
    at.is_finite().then(|| at.max(lo).min(hi))
}

/// Not upstream (#29348): the grid step [`TrimPair::on_grid`] rounds a pair onto for a bound
/// asked within `enough`: the largest power of two at most `enough / 2^14`, so the moved
/// pair's slack `2 g` is at most `enough / 8192`; `None` for an `enough` that is not a positive
/// normal float or a step that is not one.
pub fn trim_grid_step(enough: f64) -> Option<f64> {
    let scaled = enough * TRIM_GRID_FRACTION;
    if !(enough.is_normal() && enough > 0.0 && scaled.is_normal()) {
        return None;
    }
    // (the sign and the exponent alone: the largest power of two at most `scaled`)
    Some(f64::from_bits(scaled.to_bits() & 0xFFF0_0000_0000_0000))
}

/// [`trim_grid_step`]'s fraction of `enough`.
const TRIM_GRID_FRACTION: f64 = 1.0 / 16384.0;

/// `g`, a bound on a pair's gap to the image on its net, as a bound on its gap to the image
/// on the surface: the curve's slack `c_slack` and the net's own distance `off` to the
/// surface ([`net_to_surface_bound`], [`bisection_residual`]) added. `None` where the sum is
/// not finite.
pub fn net_bound_on_surface(g: f64, c_slack: f64, off: f64) -> Option<f64> {
    let mut bound = Ivl::from(g) + Ivl::from(c_slack);
    if off > 0.0 {
        bound = bound + Ivl::from(off);
    }
    let bound = bound.hi;
    bound.is_finite().then_some(bound)
}

/// The largest distance from a homogeneous control point of `after` to the affine map of `m`
/// ([`moved_pair_data`]) of the matching one of `before`, enclosed; `None` unless both hold
/// `count` points with equal positive weights and every distance is finite.
pub fn moved_points_room(before: &[f64], after: &[f64], count: usize, m: [[f64; 4]; 4]) -> Option<f64> {
    let [r0, r1, r2, _] = m;
    let row = |r: [f64; 4], p: V3<Ivl>| {
        let [a, b, c, o] = r;
        Ivl::from(a) * p.x + Ivl::from(b) * p.y + Ivl::from(c) * p.z + Ivl::from(o)
    };
    if before.len() != count.checked_mul(4)? || after.len() != before.len() {
        return None;
    }
    let mut worst = 0.0_f64;
    for (q0, q1) in before.chunks_exact(4).zip(after.chunks_exact(4)) {
        let (&[x0, y0, z0, w0], &[x1, y1, z1, w1]) = (q0, q1) else {
            return None;
        };
        // (the same weights give the same rational basis before and after)
        if w0.to_bits() != w1.to_bits() {
            return None;
        }
        let p0 = point_of([x0, y0, z0, w0])?;
        let p1 = point_of([x1, y1, z1, w1])?;
        let moved = V3 {
            x: row(r0, p0),
            y: row(r1, p0),
            z: row(r2, p0),
        };
        worst = worst.max(norm_upper(minus(p1, moved))?);
    }
    Some(worst)
}

/// Whether every control point of the trim data `wn` lies within the knot range of `net` in
/// `u` and `v` (enclosed), so the trim's image is evaluated within the net's knots
/// ([`moved_pair_data`]).
pub fn trim_within_knots(wn: &NurbsCurve, net: &Nurbs) -> bool {
    let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) = (
        net.u.get(net.p),
        net.u.get(net.nu),
        net.v.get(net.q),
        net.v.get(net.nv),
    ) else {
        return false;
    };
    // (`lo <= x / w <= hi` for a positive weight `w` is `lo w <= x <= hi w`, decided exactly: a
    // trim on the net's edge, as a sphere's seam trims are, lies on it, where an enclosed
    // quotient may round past it)
    let within = |x: f64, w: f64, lo: f64, hi: f64| {
        use crate::geom::expansion::{product, sign, sub};
        let (Some(l), Some(h)) = (product(lo, w), product(hi, w)) else {
            return false;
        };
        sign(&sub(&[x], &l)) >= 0 && sign(&sub(&h, &[x])) >= 0
    };
    wn.pw.chunks_exact(4).all(|q| {
        let &[x, y, _, w] = q else {
            return false;
        };
        [x, y, w, u0, u1, v0, v1].iter().all(|c| c.is_finite())
            && w > 0.0
            && within(x, w, u0, u1)
            && within(y, w, v0, v1)
    })
}

/// How [`trim_gap_bound_with`] pairs the curve's parameter with the trim's.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Correspondence {
    /// The fitted reparametrisation [`reparametrisation`] (a Hausdorff bound: the parameters
    /// may slip along the curve), with the structured bound tried as well, and the identity
    /// for a pair of degree 1.
    Fitted,
    /// The identity: the gap at equal parameters.
    SameParameter,
}

/// Endpoint enclosure of an affine curve `E(t)` over `[lo, hi]` together with a
/// per-coordinate upper bound `eval_err` on `|E_comp(t) - E(t)|` valid for all `t` in `[lo, hi]`.
#[derive(Clone, Copy)]
pub struct AffineCurveEndpoints {
    pub exact: [V3<Ivl>; 2],
    pub eval_err: [f64; 3],
}

/// Outward-rounded endpoint enclosure of a bounded analytic [`Line`] over `[lo, hi]`.
///
/// On a bounded line with nonzero NURB length, the exact analytic point `E(t) = P + s_exact(t) *
/// scale * V` is strictly affine in `t`. At each endpoint `t_i`, `point_coordinate_errors(t_i)`
/// bounds `|evaluate_point(t_i)_k - E_k(t_i)|`, and for every `t` in `[lo, hi]` the computed STEP
/// parameter satisfies `|s(t)| <= (m + 2 d_m) / (1 - alpha)` where `m = max(|s(lo)|, |s(hi)|)`,
/// `d_m = max(ds(lo), ds(hi))`, and `alpha = gamma_8 * (1 + gamma_2)`. Hence every coordinate's
/// evaluation error over `[lo, hi]` is bounded by `(1 + 32 * EPSILON) * max(e_lo[k], e_hi[k])`.
pub fn affine_line_endpoints(
    l: &Line,
    [lo, hi]: [f64; 2],
    is_2d: bool,
) -> Option<AffineCurveEndpoints> {
    if !(lo.is_finite() && hi.is_finite() && lo < hi && l.is_bounded()) {
        return None;
    }
    let dom = l.natural_interval();
    let dom_len = dom.length();
    if !(dom.min().is_finite()
        && dom.max().is_finite()
        && dom.min() < dom.max()
        && dom_len.is_finite()
        && !crate::geom::tol::is_zero(dom_len)
        && dom.min() <= lo
        && hi <= dom.max())
    {
        return None;
    }
    let anal = l.canonical_unit().domain;
    if !(anal.min().is_finite()
        && anal.max().is_finite()
        && anal.length().is_finite()
        && anal.length() >= 0.0)
    {
        return None;
    }
    let q0 = l.evaluate_point(lo);
    let q1 = l.evaluate_point(hi);
    let mut e0 = l.point_coordinate_errors(lo)?;
    let mut e1 = l.point_coordinate_errors(hi)?;
    if !(q0.x.is_finite()
        && q0.y.is_finite()
        && q0.z.is_finite()
        && q1.x.is_finite()
        && q1.y.is_finite()
        && q1.z.is_finite()
        && e0.iter().all(|&e| e.is_finite() && e >= 0.0)
        && e1.iter().all(|&e| e.is_finite() && e >= 0.0))
    {
        return None;
    }
    if is_2d {
        e0[2] = 0.0;
        e1[2] = 0.0;
    }
    let z0 = if is_2d { 0.0 } else { q0.z };
    let z1 = if is_2d { 0.0 } else { q1.z };
    let end_box = |p: [f64; 3], e: [f64; 3]| -> Option<V3<Ivl>> {
        let v = V3 {
            x: Ivl::from(p[0]) + Ivl::new(-e[0], e[0]),
            y: Ivl::from(p[1]) + Ivl::new(-e[1], e[1]),
            z: Ivl::from(p[2]) + Ivl::new(-e[2], e[2]),
        };
        (v.x.is_finite() && v.y.is_finite() && v.z.is_finite()).then_some(v)
    };
    let exact = [
        end_box([q0.x, q0.y, z0], e0)?,
        end_box([q1.x, q1.y, z1], e1)?,
    ];
    let grow = Ivl::from(1.0 + 32.0 * f64::EPSILON);
    let bound_err = |a: f64, b: f64| -> Option<f64> {
        let m = a.max(b);
        if m == 0.0 {
            return Some(0.0);
        }
        let hi_err = (Ivl::from(m) * grow).hi;
        (hi_err.is_finite() && hi_err >= 0.0).then_some(hi_err)
    };
    let eval_err = [
        bound_err(e0[0], e1[0])?,
        bound_err(e0[1], e1[1])?,
        bound_err(e0[2], e1[2])?,
    ];
    Some(AffineCurveEndpoints { exact, eval_err })
}

/// Outward-rounded endpoint enclosure of a clamped 2-control-point degree-1 polynomial
/// [`BSplineCurve`] over `[lo, hi]`.
pub fn affine_bspline_endpoints(
    bs: &BSplineCurve,
    [lo, hi]: [f64; 2],
    is_2d: bool,
) -> Option<AffineCurveEndpoints> {
    use crate::nurbs::math::{NOW, NOZ};

    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return None;
    }
    let nurb = bs.gw_nurb()?;
    if nurb.degree() != 1 {
        return None;
    }
    let [c0, c1] = nurb.cpts() else {
        return None;
    };
    let [k0, k0b, k1a, k1] = *nurb.knots() else {
        return None;
    };
    if !(k0.is_finite()
        && k1.is_finite()
        && k0 == k0b
        && k1a == k1
        && k0 < k1
        && k0 <= lo
        && hi <= k1)
    {
        return None;
    }
    // Reject knot spans whose interior basis denominator can fall at or below `EFF_ZERO_SQ`
    // (`basis_eval_into` rejects those spans even when endpoints return control points directly).
    let knot_scale = k0.abs().max(k1.abs());
    let min_den = (Ivl::from(crate::math::EFF_ZERO_SQ)
        + Ivl::from(4.0 * f64::EPSILON) * Ivl::from(knot_scale))
    .hi;
    let den = Ivl::from(k1) - Ivl::from(k0);
    if !(min_den.is_finite() && den.lo > min_den && den.hi.is_finite()) {
        return None;
    }
    let rational = nurb.is_rational();
    let extract = |cp: &crate::nurbs::math::CPoint| -> Option<[f64; 3]> {
        if (cp.w != NOW) != rational || (rational && cp.w != 1.0) {
            return None;
        }
        let z = if is_2d || cp.z == NOZ { 0.0 } else { cp.z };
        (cp.x.is_finite() && cp.y.is_finite() && z.is_finite()).then_some([cp.x, cp.y, z])
    };
    let p0 = extract(c0)?;
    let p1 = extract(c1)?;
    let eval_at = |t: f64| -> Option<V3<Ivl>> {
        if t == k0 {
            return Some(V3 {
                x: Ivl::from(p0[0]),
                y: Ivl::from(p0[1]),
                z: Ivl::from(p0[2]),
            });
        }
        if t == k1 {
            return Some(V3 {
                x: Ivl::from(p1[0]),
                y: Ivl::from(p1[1]),
                z: Ivl::from(p1[2]),
            });
        }
        let w0 = (Ivl::from(k1) - Ivl::from(t)) / den;
        let w1 = (Ivl::from(t) - Ivl::from(k0)) / den;
        let lerp = |a: f64, b: f64| {
            if a == b {
                Ivl::from(a)
            } else {
                w0 * Ivl::from(a) + w1 * Ivl::from(b)
            }
        };
        let v = V3 {
            x: lerp(p0[0], p1[0]),
            y: lerp(p0[1], p1[1]),
            z: lerp(p0[2], p1[2]),
        };
        (v.x.is_finite() && v.y.is_finite() && v.z.is_finite()).then_some(v)
    };
    // Per-coordinate rounding bound for degree-1 `crv_eval` (`basis_eval_into` + linear
    // combination):
    // - non-rational: `n0, n1` have relative error <= gamma(4), weighted sum adds <= gamma(2),
    //   total <= gamma(6) * max(|p0_i|, |p1_i|) < 4 * eps * max(|p0_i|, |p1_i|).
    // - rational (`w == 1`): dividing by `fl(n0 + n1)` adds <= gamma(6), total <= gamma(13) <
    //   8 * eps * max(|p0_i|, |p1_i|).
    // Encloses interior rounding (including large-offset and opposite-sign cancellation) while
    // keeping exact endpoint enclosures separate and far-from-origin bounds tight.
    let err_factor = if rational {
        8.0 * f64::EPSILON
    } else {
        4.0 * f64::EPSILON
    };
    let coord_err = |a: f64, b: f64| -> Option<f64> {
        let m = a.abs().max(b.abs());
        if m == 0.0 {
            return Some(0.0);
        }
        let e = (Ivl::from(err_factor) * Ivl::from(m) + Ivl::from(f64::MIN_POSITIVE)).hi;
        (e.is_finite() && e >= 0.0).then_some(e)
    };
    let eval_err = [
        coord_err(p0[0], p1[0])?,
        coord_err(p0[1], p1[1])?,
        if is_2d { 0.0 } else { coord_err(p0[2], p1[2])? },
    ];
    Some(AffineCurveEndpoints {
        exact: [eval_at(lo)?, eval_at(hi)?],
        eval_err,
    })
}

/// The middle `T` of the box of `cn`'s control points, where some coordinate of it is larger
/// than the box's diagonal (the curve lies farther from the origin than its size, so its
/// coordinates, not its shape, set the enclosures' width: [`recentred_retry`]); `None` near
/// the origin, or for data that are not finite or a weight that is not positive.
pub fn recentre(cn: &NurbsCurve) -> Option<[f64; 3]> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in cn.pw.chunks_exact(4) {
        let [x, y, z, w] = [*p.first()?, *p.get(1)?, *p.get(2)?, *p.get(3)?];
        if !(w.is_finite() && w > 0.0) {
            return None;
        }
        for (i, c) in [x, y, z].into_iter().enumerate() {
            let c = c / w;
            if !c.is_finite() {
                return None;
            }
            let (l, h) = (lo.get_mut(i)?, hi.get_mut(i)?);
            *l = l.min(c);
            *h = h.max(c);
        }
    }
    let [l0, l1, l2] = lo;
    let [h0, h1, h2] = hi;
    let t = [0.5 * (l0 + h0), 0.5 * (l1 + h1), 0.5 * (l2 + h2)];
    let size = (det::powi(h0 - l0, 2) + det::powi(h1 - l1, 2) + det::powi(h2 - l2, 2)).sqrt();
    let far = t.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
    (far.is_finite() && size.is_finite() && far > size).then_some(t)
}

/// The homogeneous control points `pw` (`(x w, y w, z w, w)` each) moved by `-t`, rounded,
/// with a slack no moved point is farther than from the exact moved point `x - t`.
///
/// Each moved coordinate is `X' = fl(X - fl(w t))`, so `|X' - (X - w t)| <= u |w t| +
/// u |X'| / (1 - u)` (`u` the unit roundoff), and the moved point's coordinate `X' / w` is
/// within `u (|t| + |X'| / w / (1 - u))` of `x - t`: bounded by `(|t| + fl(|X'| / w)) * 2u`
/// (twice `u` covers the quotient's rounding and the `1 / (1 - u)`), the three coordinates'
/// norm rounded up. `None` for data that are not finite or a weight that is not positive.
pub fn translated_pw(pw: &[f64], t: [f64; 3]) -> Option<(Vec<f64>, f64)> {
    let mut out = Vec::new();
    let mut slack = 0.0_f64;
    for p in pw.chunks_exact(4) {
        let [x, y, z, w] = [*p.first()?, *p.get(1)?, *p.get(2)?, *p.get(3)?];
        if !(w.is_finite() && w > 0.0) {
            return None;
        }
        let mut sq = Ivl::from(0.0);
        for (c, tc) in [x, y, z].into_iter().zip(t) {
            let moved = c - w * tc;
            if !moved.is_finite() {
                return None;
            }
            out.push(moved);
            let e = (Ivl::from(tc.abs()) + Ivl::from(moved.abs()) / Ivl::from(w))
                * Ivl::from(f64::EPSILON);
            sq = sq + e * e;
        }
        out.push(w);
        slack = slack.max(sq.sqrt().hi);
    }
    (out.len() == pw.len() && slack.is_finite()).then_some((out, slack))
}

/// `cn` moved by `-t` ([`translated_pw`]), with its slack.
pub fn translated_curve(cn: &NurbsCurve, t: [f64; 3]) -> Option<(NurbsCurve, f64)> {
    let (pw, slack) = translated_pw(&cn.pw, t)?;
    Some((
        NurbsCurve {
            p: cn.p,
            n: cn.n,
            u: cn.u.clone(),
            pw,
        },
        slack,
    ))
}
