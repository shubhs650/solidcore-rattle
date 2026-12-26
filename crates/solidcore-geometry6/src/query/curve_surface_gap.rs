// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;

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

/// Returns packed evaluation flags when `(surface, curve, uv)` all evaluate directly from the
/// exact NURBS data carried in [`TrimPair`], so [`bound_trim_pair`] depends on nothing outside
/// [`trim_bound_key`].
pub fn pure_nurbs_flags(surface: &Surface, curve: &Curve, uv: &Curve) -> Option<u64> {
    use crate::curve::curve::CurveKind;
    use crate::nurbs::b_spline_surface::BSplineSurfaceForm;
    use crate::surface::surface::SurfaceKind;

    let s_base = match surface.kind() {
        SurfaceKind::BSpline(s) => s,
        SurfaceKind::BallPatch(s) => s.net(),
        SurfaceKind::Sphere(s) => s.base().base(),
        SurfaceKind::Torus(s) => s.base().base(),
        SurfaceKind::SurfOfRevolution(s) => s.base(),
        SurfaceKind::SurfOfExtrusion(s) => s.base(),
        _ => return None,
    };
    s_base.gw_nurb()?;
    let curve_oob = |c: &Curve| match c.kind() {
        CurveKind::BSpline(b) => Some(b.is_out_of_bounds_enabled()),
        CurveKind::Ellipse(e) => Some(e.base().is_out_of_bounds_enabled()),
        CurveKind::Hyperbola(h) => Some(h.base().is_out_of_bounds_enabled()),
        CurveKind::Parabola(p) => Some(p.base().is_out_of_bounds_enabled()),
        _ => None,
    };
    let c_oob = curve_oob(curve)?;
    let w_oob = curve_oob(uv)?;
    let s_poly = s_base.form() == BSplineSurfaceForm::Polynomial;
    Some(
        u64::from(s_base.is_out_of_bounds_enabled())
            | (u64::from(c_oob) << 1)
            | (u64::from(w_oob) << 2)
            | (u64::from(s_poly) << 3),
    )
}

/// What decides how a [`bound_trim_pair`] call evaluates its surface, curve and trim, besides
/// the [`TrimPair`] data its key holds bit for bit ([`trim_bound_key`]).
#[derive(Clone, Copy)]
pub enum PairEvaluation {
    /// All three evaluate from the pair's own NURBS data, with these flags
    /// ([`pure_nurbs_flags`], below `2^4`).
    Nurbs(u64),
    /// Not upstream (#22596): the content digests ([`crate::geom::content`]) of the surface,
    /// the curve and the trim, for a pair whose surface or curves evaluate from more than
    /// that data (a cone's or a cylinder's analytic definition): the bound evaluates them
    /// when it fits its reparametrisation ([`reparametrisation`]), and two pairs with equal
    /// data and equal digests evaluate alike bit for bit.
    Content([crate::geom::content::ContentId; 3]),
}

impl PairEvaluation {
    /// The pair's evaluation as [`trim_bound_key`] keys it: [`pure_nurbs_flags`] where they
    /// apply, otherwise the three content digests, `None` where one has none (the bound is
    /// then not kept).
    pub fn of(surface: &Surface, curve: &Curve, uv: &Curve) -> Option<Self> {
        if let Some(flags) = pure_nurbs_flags(surface, curve, uv) {
            return Some(Self::Nurbs(flags));
        }
        Some(Self::Content([
            surface.content_id()?,
            curve.content_id()?,
            uv.content_id()?,
        ]))
    }
}

/// Not upstream (#20432): a blend's definition as the base of an offset [`NetSurface`]: the
/// kernel its stations are solved on and the face it is enclosed through
/// ([`crate::blend::fillet_section::definition_box::GnDefFace`], which keeps the stations it
/// solves).
pub struct DefinitionBase<'d> {
    pub k: &'d Kernel,
    pub face: RefCell<crate::blend::fillet_section::definition_box::GnDefFace<'d>>,
}

/// [`bisect_with_ends`], with `collapse_unproved` allowing the endpoint look-ahead
/// ([`look_ends`]) even when `over` is finite: a caller that only needs to distinguish
/// `Proved`, `ExceedsOver`, and `BudgetStopped`/`Unproved` does not need to evaluate second
/// partials on every remaining piece once the budget has parked a piece and no remaining
/// endpoint exceeds `enough`. Returns the outcome together with the number of pieces popped.
///
/// With `leap`, a piece that does not close is cut into as many as [`LEAP_LEVELS`] levels of
/// halves at once, as many as its second term says it needs: the term of a piece whose
/// second derivative is enclosed over the piece falls about with the cube of its length (the
/// square of the length times the enclosure's width, which grows with the length), so the
/// halves `j` levels down have a term about `8^-j` of it, and the levels between are not
/// bounded. Where that guess is short, the halves are cut on as without it. The halves are
/// the ones the bisection would reach, so their end values are the same numbers; the bound,
/// the largest over other pieces, is a bound all the same but not the same number: only for a
/// caller that takes every bound at most `enough` alike.
#[allow(clippy::too_many_arguments)]
pub fn bisect_core(
    range: [f64; 2],
    first_pieces: usize,
    corners: &[f64],
    relative: f64,
    floor: f64,
    limits: [f64; 2],
    budget: Option<usize>,
    collapse_unproved: bool,
    leap: bool,
    piece: impl FnMut(f64, f64) -> Result<Option<PieceBound>>,
    ends: Option<&mut dyn FnMut(f64) -> Result<Option<f64>>>,
) -> Result<(BisectOutcome, u64)> {
    bisect_core_with(
        range,
        first_pieces,
        corners,
        relative,
        floor,
        limits,
        budget,
        collapse_unproved,
        leap,
        piece,
        ends,
        None,
    )
}

/// [`bisect_core`], with `ahead` (where given) working pieces out on worker threads before
/// the bisection reaches them ([`Ahead`]): the bisection takes each piece's bound from there
/// where it was worked out, and is otherwise [`bisect_core`]'s, step for step.
#[allow(clippy::too_many_arguments)]
pub fn bisect_core_with(
    [lo, hi]: [f64; 2],
    first_pieces: usize,
    corners: &[f64],
    relative: f64,
    floor: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
    collapse_unproved: bool,
    leap: bool,
    mut piece: impl FnMut(f64, f64) -> Result<Option<PieceBound>>,
    mut ends: Option<&mut dyn FnMut(f64) -> Result<Option<f64>>>,
    mut ahead: Option<&mut Ahead<'_>>,
) -> Result<(BisectOutcome, u64)> {
    if !(lo.is_finite() && hi.is_finite() && lo < hi) || first_pieces == 0 {
        return Ok((BisectOutcome::Unproved, 0));
    }
    let f = |j: usize| {
        if j == first_pieces {
            hi
        } else {
            lo + (hi - lo) * (j as f64) / (first_pieces as f64)
        }
    };
    // (each piece with its parent's slack, infinite for a first piece)
    let mut stack: Vec<(f64, f64, u32, f64)> = Vec::new();
    for i in 0..first_pieces {
        let (mut a, b) = (f(i), f(i + 1));
        let start = a;
        for &x in corners.iter().filter(|&&x| start < x && x < b) {
            stack.push((a, x, 0, f64::INFINITY));
            a = x;
        }
        stack.push((a, b, 0, f64::INFINITY));
    }
    stack.reverse();
    let mut worst = 0.0_f64;
    let mut made = stack.len();
    let mut evaluated = 0_u64;
    // (the largest end value evaluated, with a budget: the bound is at least it)
    let mut seen = f64::NEG_INFINITY;
    // (the open pieces the budget stopped, in the order they were reached)
    let mut parked: Vec<(f64, f64, u32, f64)> = Vec::new();
    // (whether the end values of the pieces left were looked at, once the budget first stopped
    // a piece: [`bisect_with_ends`])
    let mut ends_looked = ends.is_none()
        || (!collapse_unproved && over != f64::INFINITY)
        || enough.is_nan()
        || enough < 0.0;
    loop {
        while let Some((a, b, depth, parent)) = stack.pop() {
            evaluated = evaluated.saturating_add(1);
            let mid = 0.5 * (a + b);
            let bottom = depth >= MAX_DEPTH || !(a < mid && mid < b);
            // (the budget holds while the bound may still be at most `enough`; a piece that
            // cannot be cut further is bounded as it is: the bound holds whether or not the
            // second term has shrunk, closing only makes it tight)
            let out_of = |seen: f64| {
                let capped = budget.filter(|_| seen <= enough);
                (capped.is_some(), made + 2 > capped.unwrap_or(MAX_PIECES))
            };
            let mut slack = f64::INFINITY;
            let mut levels = 1_u32;
            let got = match ahead.as_deref_mut() {
                Some(ahead) => ahead.take(a, b, depth, &stack, &mut piece),
                None => piece(a, b),
            };
            match got {
                Ok(Some(p)) => {
                    let bound = (Ivl::from(p.ends) + Ivl::from(p.with_slack)).hi;
                    if p.ends > over {
                        return Ok((BisectOutcome::ExceedsOver, evaluated));
                    }
                    if budget.is_some() {
                        seen = seen.max(p.ends);
                    }
                    let (capped, out_of_pieces) = out_of(seen);
                    let proved = budget.is_some() && bound <= seen;
                    let closed = bound <= enough || proved || p.closes(parent, relative, floor);
                    // (an open piece the budget stopped is not bounded as it stands)
                    if !closed && capped && out_of_pieces {
                        parked.push((a, b, depth, parent));
                        if !ends_looked {
                            ends_looked = true;
                            if let Some(end) = ends.as_mut() {
                                match look_ends(&stack, &mut **end, enough, over)? {
                                    EndsLook::AllWithin => {
                                        return Ok((BisectOutcome::BudgetStopped, evaluated));
                                    }
                                    EndsLook::ExceedsOver => {
                                        return Ok((BisectOutcome::ExceedsOver, evaluated));
                                    }
                                    EndsLook::ExceedsEnough => {}
                                }
                            }
                        }
                        continue;
                    }
                    if bottom || out_of_pieces || closed {
                        if bound > over {
                            return Ok((BisectOutcome::ExceedsOver, evaluated));
                        }
                        worst = worst.max(bound);
                        continue;
                    }
                    slack = p.slack;
                    if leap {
                        levels = leap_levels(p.term, enough - p.ends - p.slack);
                    }
                }
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // a box past the net, on a knot line of too low a continuity: a smaller piece
                // may clear it; at the bottom the gap is not enclosed
                Ok(None) | Err(_) => {
                    let (capped, out_of_pieces) = out_of(seen);
                    if capped && out_of_pieces {
                        parked.push((a, b, depth, parent));
                        if !ends_looked {
                            ends_looked = true;
                            if let Some(end) = ends.as_mut() {
                                match look_ends(&stack, &mut **end, enough, over)? {
                                    EndsLook::AllWithin => {
                                        return Ok((BisectOutcome::BudgetStopped, evaluated));
                                    }
                                    EndsLook::ExceedsOver => {
                                        return Ok((BisectOutcome::ExceedsOver, evaluated));
                                    }
                                    EndsLook::ExceedsEnough => {}
                                }
                            }
                        }
                        continue;
                    }
                    if bottom || out_of_pieces {
                        return Ok((BisectOutcome::Unproved, evaluated));
                    }
                }
            }
            // (a leap: halves `levels` down at once, while the depth, the budget and the
            // halving allow; one level as before otherwise)
            if levels > 1 {
                let cap = budget
                    .filter(|_| seen <= enough)
                    .unwrap_or(MAX_PIECES)
                    .min(MAX_PIECES);
                let mut halves = vec![(a, mid), (mid, b)];
                let mut down = 1_u32;
                while down < levels && depth + down < MAX_DEPTH && made + 2 * halves.len() <= cap {
                    let mut next = Vec::new();
                    for &(x, y) in &halves {
                        let m = 0.5 * (x + y);
                        if !(x < m && m < y) {
                            break;
                        }
                        next.push((x, m));
                        next.push((m, y));
                    }
                    if next.len() != 2 * halves.len() {
                        break;
                    }
                    halves = next;
                    down += 1;
                }
                made += halves.len();
                for &(x, y) in halves.iter().rev() {
                    stack.push((x, y, depth + down, slack));
                }
                continue;
            }
            made += 2;
            stack.push((mid, b, depth + 1, slack));
            stack.push((a, mid, depth + 1, slack));
        }
        // (a gap the budget stopped while it may still be at most `enough` is not enclosed;
        // past `enough`, the stopped pieces are cut on without it)
        if parked.is_empty() {
            break;
        }
        if seen <= enough {
            return Ok((BisectOutcome::BudgetStopped, evaluated));
        }
        parked.reverse();
        stack.append(&mut parked);
    }
    let outcome = if worst.is_finite() {
        BisectOutcome::Proved(worst)
    } else {
        BisectOutcome::Unproved
    };
    Ok((outcome, evaluated))
}

/// Not upstream: the pieces [`bisect_core_with`] reaches next, worked out ahead on worker
/// threads beside each other ([`crate::beside::work_beside`]). A piece's bound is a function
/// of its two ends alone (its end values and its second term, from the pair's data), so the
/// bound a worker works out is the one the bisection would work out itself, bit for bit: the
/// bisection takes it in its own order, decides every cut, close, park and stop as before,
/// and counts the piece as before. Pieces worked out ahead that the bisection never reaches
/// (it stops early, or a piece closes whose halves were worked out) are dropped.
///
/// The pieces worked out together are the one the bisection needs now, those next on its
/// stack not yet worked out, and, while that is fewer than [`ahead_least`], the halves of
/// those (the pieces it reaches next where they do not close). Halves are only a guess: they
/// are added while at least a third of those worked out so far were taken, as a bisection
/// that closes most of its pieces would only wait for halves it throws away. The first
/// [`AHEAD_AFTER`] pieces are worked out one after another: most bisections end within them,
/// and there handing pieces to the workers costs more than it saves.
pub struct Ahead<'a> {
    k: &'a Kernel,
    /// A piece's bound on a worker's kernel (the cancel poll included); `None` where the
    /// worker could not work it out (the bisection then works it out itself).
    piece: &'a AheadPiece<'a>,
    /// Made ready before the workers start (their copies of the net).
    prime: &'a dyn Fn(),
    /// Bounds worked out ahead, by the piece's ends' bits, with the work each counted.
    #[allow(clippy::type_complexity)]
    ready: std::collections::HashMap<
        (u64, u64),
        (Option<Result<Option<PieceBound>>>, crate::kernel::Counted),
    >,
    /// Whether pieces are worked out ahead: `None` while the first pieces are worked out
    /// one after another ([`Ahead::serial`] of them so far).
    on: Option<bool>,
    /// The pieces worked out one after another before `on` is decided.
    serial: usize,
    /// The halves worked out ahead (by their ends' bits) that the bisection has not taken
    /// yet, and how many halves were worked out ahead and taken so far.
    guessed: std::collections::HashSet<(u64, u64)>,
    guesses: usize,
    guessed_taken: usize,
}

/// [`Ahead`]'s bound of a piece on a worker's kernel.
pub type AheadPiece<'p> = dyn Fn(&Kernel, f64, f64) -> Option<Result<Option<PieceBound>>> + Sync + 'p;

impl<'a> Ahead<'a> {
    pub fn new(k: &'a Kernel, piece: &'a AheadPiece<'a>, prime: &'a dyn Fn()) -> Self {
        Self {
            k,
            piece,
            prime,
            ready: std::collections::HashMap::new(),
            // (nothing is worked out beside each other here: no net copies, no lists)
            on: crate::beside::declines(k).then_some(false),
            serial: 0,
            guessed: std::collections::HashSet::new(),
            guesses: 0,
            guessed_taken: 0,
        }
    }

    /// The bound of the piece `[a, b]` at `depth`: worked out ahead, or by `piece` itself
    /// (which polls the cancel token, as the kernel's poll here does for a piece worked out
    /// ahead).
    fn take(
        &mut self,
        a: f64,
        b: f64,
        depth: u32,
        stack: &[(f64, f64, u32, f64)],
        piece: &mut impl FnMut(f64, f64) -> Result<Option<PieceBound>>,
    ) -> Result<Option<PieceBound>> {
        if let Some(found) = self.taken(a, b) {
            return found;
        }
        match self.on {
            Some(true) => {}
            Some(false) => return piece(a, b),
            None if self.serial < AHEAD_AFTER => {
                self.serial += 1;
                return piece(a, b);
            }
            None => self.on = Some(true),
        }
        let key = |x: f64, y: f64| (x.to_bits(), y.to_bits());
        let mut batch = vec![(a, b, depth)];
        for &(x, y, d, _) in stack.iter().rev() {
            if batch.len() >= AHEAD_MOST {
                break;
            }
            if !self.ready.contains_key(&key(x, y)) {
                batch.push((x, y, d));
            }
        }
        let needed = batch.len();
        let mut next = 0;
        // (halves only while at least a third of the halves worked out ahead were taken:
        // where the bisection closes most pieces, their halves are work thrown away that it
        // waits for)
        let least = ahead_least();
        let guess = self.guesses < least || 3 * self.guessed_taken >= self.guesses;
        while guess && batch.len() < least {
            let Some(&(x, y, d)) = batch.get(next) else {
                break;
            };
            next += 1;
            let m = 0.5 * (x + y);
            if d < MAX_DEPTH && x < m && m < y {
                batch.push((x, m, d + 1));
                batch.push((m, y, d + 1));
            }
        }
        (self.prime)();
        let piece_on = self.piece;
        let made = crate::beside::work_beside(self.k, batch.len(), |wk, j| {
            let &(x, y, _) = batch.get(j)?;
            piece_on(wk, x, y)
        });
        let Some(made) = made else {
            self.on = Some(false);
            return piece(a, b);
        };
        for (j, (&(x, y, _), answer)) in batch.iter().zip(made).enumerate() {
            if j >= needed {
                self.guesses += 1;
                self.guessed.insert(key(x, y));
            }
            self.ready.insert(key(x, y), answer);
        }
        self.taken(a, b).unwrap_or_else(|| piece(a, b))
    }

    /// The bound of `[a, b]` worked out ahead, its work added to the kernel's counts, after
    /// the kernel's cancel poll.
    fn taken(&mut self, a: f64, b: f64) -> Option<Result<Option<PieceBound>>> {
        let (bound, counted) = self.ready.remove(&(a.to_bits(), b.to_bits()))?;
        if self.guessed.remove(&(a.to_bits(), b.to_bits())) {
            self.guessed_taken += 1;
        }
        let bound = bound?;
        if let Err(e) = self.k.check_cancelled(OP) {
            return Some(Err(e));
        }
        self.k.work_counters.add_counted(&counted);
        Some(bound)
    }
}

/// Not upstream: the pieces on [`bisected_surface_gap_bound`]'s stack worked out ahead on
/// worker threads beside each other ([`crate::beside::work_beside`]), as [`Ahead`] does for
/// [`bisect_core_with`]. A piece's bound ([`surface_piece`]) is a function of its two ends and
/// their nearest points alone, read from the curve and the net (no kernel, no counts), and a
/// worker reads its own copy of the net ([`NetCopies`]), whose memo gives the enclosure worked
/// out afresh: so a bound worked out ahead is the one the bisection would work out itself, bit
/// for bit. The bisection takes them in its own order and decides every cut and close as before.
/// A piece's halves are not guessed: their ends' nearest points are dropped by the bisection
/// when it cuts the piece. The first [`AHEAD_AFTER`] pieces are worked out one after another,
/// as most bisections end within them.
pub struct StackAhead {
    /// Bounds worked out ahead, by the piece's ends and their nearest points' bits.
    pub ready: std::collections::HashMap<[u64; 6], Result<Option<PieceBound>>>,
    /// Whether pieces are worked out ahead (not where [`crate::beside::work_beside`]
    /// declines).
    pub on: bool,
    /// The pieces worked out one after another so far.
    pub serial: usize,
}

impl StackAhead {
    pub fn new(k: &Kernel) -> Self {
        Self {
            ready: std::collections::HashMap::new(),
            on: !crate::beside::declines(k),
            serial: 0,
        }
    }

    pub fn key((a, b, [wa, wb]): StackPiece) -> [u64; 6] {
        [a, b, wa.x, wa.y, wb.x, wb.y].map(f64::to_bits)
    }
}

/// Not upstream (#19889): `end` for the look at the end values of [`bisect_with_ends`],
/// polling the kernel's cancel token before each value, cached or not, as the pieces it
/// stands in for poll before each piece: a cancellation that arrives during the look
/// cancels the bound instead of letting it finish as "not within".
pub fn polled_end<'a>(
    k: &'a Kernel,
    mut end: impl FnMut(f64) -> Result<Option<f64>> + 'a,
) -> impl FnMut(f64) -> Result<Option<f64>> + 'a {
    move |t| {
        k.check_cancelled(OP)?;
        end(t)
    }
}

/// The exact NURBS data of `c` as the kernel evaluates it, with the rounding by which its
/// points can differ from that data's: a B-spline or an ellipse is its NURB (the kernel
/// evaluates it there, so the slack is zero); a line is evaluated analytically, `P + s V`,
/// and its NURB is the segment through its two control points, the slack how far the two can
/// be apart ([`line_nurb_slack`]).
/// `None` for any other kind, or data that is not a valid NURBS net.
pub fn exact_curve_data(c: &Curve, is_2d: bool) -> Result<Option<(NurbsCurve, f64)>> {
    use crate::curve::curve::CurveKind;
    use crate::surface::surface::exact_pieces::exact_nurbs_curve_data;
    let line_base;
    let (bs, line) = match c.kind() {
        CurveKind::BSpline(bs) => (bs, None),
        CurveKind::Ellipse(e) => (e.base(), None),
        CurveKind::Line(l) => {
            line_base = l.base_with_nurb()?;
            (&*line_base, Some(l))
        }
        _ => return Ok(None),
    };
    let Ok((cn, _, _, _, _)) = exact_nurbs_curve_data(bs, is_2d) else {
        return Ok(None);
    };
    let Some(l) = line else {
        return Ok(Some((cn, 0.0)));
    };
    Ok(line_nurb_slack(l, &cn, is_2d).map(|slack| (cn, slack)))
}

/// A bound `L` with `|S(p) - S(q)| <= L d` for the plane `s` and UV points `p`, `q` within `d`
/// of each other in each coordinate, both within `d` of the segment between the UV points
/// `ends` (a UV line's NURB): `None` unless `s` is a plane whose NURB is a polynomial bilinear
/// patch. Over its domain `[u0, u1] x [v0, v1]` with corners `P_ij`, `S_u` at the `v` fraction
/// `β` is `((1 - β)(P_10 - P_00) + β (P_11 - P_01)) / (u1 - u0)`, whose norm is convex in `β`,
/// so over any `β` range it is at most the larger of its values at the range's ends; the range
/// taken is the segment's box widened by `d`, joined with `[0, 1]`. Likewise `S_v`, and
/// `|S(p) - S(q)| <= (max |S_u| + max |S_v|) d`. A difference of two floats rounds by at most
/// `ε` of itself, a quotient, product or square root likewise; each is covered by a factor
/// `1 + 16 ε` (and an absolute `8 ε` of the box's coordinates for its fractions).
///
/// Not upstream (#18166): it carries a UV line's evaluation slack ([`line_evaluation_slack`])
/// to the plane, for a trim that is a line.
#[must_use]
pub fn plane_uv_lipschitz(s: &Surface, ends: &[crate::nurbs::math::CPoint], d: f64) -> Option<f64> {
    use crate::nurbs::math::{CPoint, NOW};
    use crate::surface::surface::SurfaceKind;
    let SurfaceKind::Plane(plane) = s.kind() else {
        return None;
    };
    let base = plane.base_with_nurb().ok()?;
    let net = base.gw_nurb()?;
    let [u0, _, _, u1] = <[f64; 4]>::try_from(net.u_knots()).ok()?;
    let [v0, _, _, v1] = <[f64; 4]>::try_from(net.v_knots()).ok()?;
    let rows = net.cpts();
    if net.degrees() != (1, 1)
        || !(u1 > u0 && v1 > v0)
        || rows.len() != 2
        || rows.iter().any(|r| r.len() != 2)
    {
        return None;
    }
    let polynomial = |c: &CPoint| c.w == NOW || c.w == 1.0;
    let pt = |i: usize, j: usize| -> Option<[f64; 3]> {
        let c = rows.get(i)?.get(j)?;
        polynomial(c).then_some([c.x, c.y, c.z])
    };
    let (p00, p10, p01, p11) = (pt(0, 0)?, pt(1, 0)?, pt(0, 1)?, pt(1, 1)?);
    let grow = 1.0 + 16.0 * f64::EPSILON;
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for c in ends {
        if !polynomial(c) {
            return None;
        }
        for ((l, h), x) in lo.iter_mut().zip(hi.iter_mut()).zip([c.x, c.y]) {
            *l = l.min(x - d);
            *h = h.max(x + d);
        }
    }
    // the fraction of `x` in `[a, b]`, moved out by its rounding (`lower` toward -inf)
    let frac = |x: f64, a: f64, b: f64, lower: bool| {
        let r = (x - a) / (b - a);
        let e = (r.abs() * 16.0 + (x.abs() + a.abs()) / (b - a) * 8.0) * f64::EPSILON;
        if lower {
            (r - e).min(0.0)
        } else {
            (r + e).max(1.0)
        }
    };
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    // `|(1 - t) a + t b|` rounded up: each term within `(|a| + |b|)(1 + |t|) 4 ε` of exact
    let norm_at = |a: [f64; 3], b: [f64; 3], t: f64| {
        let [a0, a1, a2] = a;
        let [b0, b1, b2] = b;
        let v = [
            (1.0 - t) * a0 + t * b0,
            (1.0 - t) * a1 + t * b1,
            (1.0 - t) * a2 + t * b2,
        ];
        let m = a.iter().chain(&b).fold(0.0_f64, |m, x| m.max(x.abs()));
        ((v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
            + m * (1.0 + t.abs()) * 16.0 * f64::EPSILON)
            * grow
    };
    let su = |t: f64| norm_at(sub(p10, p00), sub(p11, p01), t) * grow;
    let sv = |t: f64| norm_at(sub(p01, p00), sub(p11, p10), t) * grow;
    let (b_lo, b_hi) = (frac(lo[1], v0, v1, true), frac(hi[1], v0, v1, false));
    let (a_lo, a_hi) = (frac(lo[0], u0, u1, true), frac(hi[0], u0, u1, false));
    let lu = su(b_lo).max(su(b_hi)) / ((u1 - u0) / grow);
    let lv = sv(a_lo).max(sv(a_hi)) / ((v1 - v0) / grow);
    let l = (lu + lv) * grow;
    l.is_finite().then_some(l)
}

/// Outward-rounded endpoint enclosure of an affine [`Curve`] (bounded [`Line`] or clamped
/// 2-point degree-1 polynomial [`BSplineCurve`]) over `[lo, hi]`.
pub fn affine_curve_endpoints(
    curve: &Curve,
    range: [f64; 2],
    is_2d: bool,
) -> Option<AffineCurveEndpoints> {
    use crate::curve::curve::CurveKind;
    match curve.kind() {
        CurveKind::Line(l) => affine_line_endpoints(l, range, is_2d),
        CurveKind::BSpline(bs) => affine_bspline_endpoints(bs, range, is_2d),
        _ => None,
    }
}

/// Certified same-parameter (and therefore Hausdorff) gap bound `sup_{t in [lo, hi]}
/// |C_comp(t) - S_exact(W_comp(t))|` for a [`SurfaceKind::Plane`] and affine `C`, `W`.
///
/// Because `S(u, v) = O + (u s_u) X + (v s_v) Y` is affine whenever `W_comp(t)` stays inside
/// the plane's analytic domain (or out-of-bounds evaluation is enabled), the difference
/// `C_comp(t) - S(W_comp(t))` is a convex combination of its two endpoint boxes, so its
/// Euclidean norm is bounded by the larger endpoint norm upper bound. Uses a zero-allocation
/// interval pass first and refines with [`exact_corner_offset`] only when the plain bound
/// exceeds `target` (e.g. far from the origin).
pub fn plane_affine_gap_from_endpoints(
    surface: &Surface,
    c: AffineCurveEndpoints,
    w: AffineCurveEndpoints,
    target: f64,
) -> Option<f64> {
    use crate::nurbs::b_spline_surface::BSplineSurfaceForm;
    use crate::surface::surface::SurfaceKind;

    let SurfaceKind::Plane(plane) = surface.kind() else {
        return None;
    };
    if surface.procedural_sweep().is_some() || plane.base().form() == BSplineSurfaceForm::Polynomial
    {
        return None;
    }
    let dom = plane.step_uv_domain();
    let (dom_min, dom_max) = (dom.min(), dom.max());
    if !(dom_min.x.is_finite()
        && dom_max.x.is_finite()
        && dom_min.y.is_finite()
        && dom_max.y.is_finite()
        && dom_min.x < dom_max.x
        && dom_min.y < dom_max.y)
    {
        return None;
    }
    let pos = plane.position();
    let (orig, x_ax, y_ax) = (pos.origin(), pos.x_axis(), pos.y_axis());
    let scale = plane.uv_scale();
    if !([
        orig.x, orig.y, orig.z, x_ax.x, x_ax.y, x_ax.z, y_ax.x, y_ax.y, y_ax.z, scale.x, scale.y,
    ]
    .iter()
    .all(|v| v.is_finite()))
    {
        return None;
    }
    let mut wu_err = Ivl::new(-w.eval_err[0], w.eval_err[0]);
    let mut wv_err = Ivl::new(-w.eval_err[1], w.eval_err[1]);
    let mut u_comp = [w.exact[0].x + wu_err, w.exact[1].x + wu_err];
    let mut v_comp = [w.exact[0].y + wv_err, w.exact[1].y + wv_err];
    if !(u_comp[0].is_finite()
        && u_comp[1].is_finite()
        && v_comp[0].is_finite()
        && v_comp[1].is_finite())
    {
        return None;
    }
    if !plane.is_out_of_bounds_enabled() {
        // Reject trims that genuinely leave the clamping domain while enclosing tiny boundary
        // rounding overshoot (e.g. a side-wall edge lying right on `dom_min`/`dom_max` whose
        // `±w.eval_err` pokes ~1e-15 past `dom`): by convexity of `W_comp(t)`, clamping into
        // `[dom_min, dom_max]` shifts `(u, v)` by at most `(clamp_u, clamp_v)` everywhere on
        // `[lo, hi]`, so widening `wu_err`/`wv_err` by `±clamp_u`/`±clamp_v` rigorously
        // encloses `S_exact(clamp(W_comp(t), dom))`.
        let u_slack = 1.0e-9 * (1.0 + dom_min.x.abs().max(dom_max.x.abs()));
        let v_slack = 1.0e-9 * (1.0 + dom_min.y.abs().max(dom_max.y.abs()));
        for end in &w.exact {
            if end.x.hi < dom_min.x - u_slack
                || end.x.lo > dom_max.x + u_slack
                || end.y.hi < dom_min.y - v_slack
                || end.y.lo > dom_max.y + v_slack
            {
                return None;
            }
        }
        let overshoot = |ivl: Ivl, lo: f64, hi: f64| -> Option<f64> {
            let below = if ivl.lo < lo {
                (Ivl::from(lo) - Ivl::from(ivl.lo)).hi
            } else {
                0.0
            };
            let above = if ivl.hi > hi {
                (Ivl::from(ivl.hi) - Ivl::from(hi)).hi
            } else {
                0.0
            };
            let over = below.max(above);
            (over.is_finite() && over >= 0.0).then_some(over)
        };
        let clamp_u = overshoot(u_comp[0], dom_min.x, dom_max.x)?
            .max(overshoot(u_comp[1], dom_min.x, dom_max.x)?);
        let clamp_v = overshoot(v_comp[0], dom_min.y, dom_max.y)?
            .max(overshoot(v_comp[1], dom_min.y, dom_max.y)?);
        if clamp_u > 0.0 {
            wu_err = wu_err + Ivl::new(-clamp_u, clamp_u);
            u_comp = [w.exact[0].x + wu_err, w.exact[1].x + wu_err];
        }
        if clamp_v > 0.0 {
            wv_err = wv_err + Ivl::new(-clamp_v, clamp_v);
            v_comp = [w.exact[0].y + wv_err, w.exact[1].y + wv_err];
        }
        if !(wu_err.is_finite()
            && wv_err.is_finite()
            && u_comp[0].is_finite()
            && u_comp[1].is_finite()
            && v_comp[0].is_finite()
            && v_comp[1].is_finite())
        {
            return None;
        }
    }
    let ivl3 = |v: crate::math::Vec3| V3 {
        x: Ivl::from(v.x),
        y: Ivl::from(v.y),
        z: Ivl::from(v.z),
    };
    let (o, x, y) = (ivl3(orig), ivl3(x_ax), ivl3(y_ax));
    let (sx, sy) = (Ivl::from(scale.x), Ivl::from(scale.y));
    let c_err_box = V3 {
        x: Ivl::new(-c.eval_err[0], c.eval_err[0]),
        y: Ivl::new(-c.eval_err[1], c.eval_err[1]),
        z: Ivl::new(-c.eval_err[2], c.eval_err[2]),
    };

    // Fast zero-allocation interval pass.
    let fast_end = |c_ex: V3<Ivl>, u: Ivl, v: Ivl| -> Option<f64> {
        let c_comp = plus(c_ex, c_err_box);
        let on_plane = plus(o, plus(scaled(x, u * sx), scaled(y, v * sy)));
        norm_upper(minus(c_comp, on_plane))
    };
    let fast_bound = match (
        fast_end(c.exact[0], u_comp[0], v_comp[0]),
        fast_end(c.exact[1], u_comp[1], v_comp[1]),
    ) {
        (Some(d0), Some(d1)) => {
            let b = d0.max(d1);
            b.is_finite().then_some(b)
        }
        _ => None,
    };
    if let Some(b) = fast_bound {
        if b <= target {
            return Some(b);
        }
    }

    // Centered exact-expansion pass for far-from-origin coordinates where plain intervals widen.
    let mid = |a: Ivl| -> f64 {
        if a.lo == a.hi {
            a.lo
        } else {
            let m = 0.5 * a.lo + 0.5 * a.hi;
            if m.is_finite() {
                m
            } else {
                a.lo
            }
        }
    };
    let exact_end = |c_ex: V3<Ivl>, w_ex: V3<Ivl>| -> Option<f64> {
        let cm = [mid(c_ex.x), mid(c_ex.y), mid(c_ex.z)];
        let wm = [mid(w_ex.x), mid(w_ex.y)];
        let base = exact_corner_offset([cm[0], cm[1], cm[2], 1.0], pos, wm, [scale.x, scale.y])?;
        let dc = plus(
            minus(
                c_ex,
                V3 {
                    x: Ivl::from(cm[0]),
                    y: Ivl::from(cm[1]),
                    z: Ivl::from(cm[2]),
                },
            ),
            c_err_box,
        );
        let du = (w_ex.x - Ivl::from(wm[0])) + wu_err;
        let dv = (w_ex.y - Ivl::from(wm[1])) + wv_err;
        let diff = minus(plus(base, dc), plus(scaled(x, du * sx), scaled(y, dv * sy)));
        norm_upper(diff)
    };
    let exact_bound = match (
        exact_end(c.exact[0], w.exact[0]),
        exact_end(c.exact[1], w.exact[1]),
    ) {
        (Some(d0), Some(d1)) => {
            let b = d0.max(d1);
            b.is_finite().then_some(b)
        }
        _ => None,
    };
    match (fast_bound, exact_bound) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}

/// Certified gap bound `sup_{t in range} |C(t) - S(W(t))|` for a planar `surface` with affine
/// 3D `curve` and affine 2D `uv` trim, without building a [`NetSurface`] or [`TrimPair`].
/// `None` whenever the surface is not a plane, either curve is not affine over `range`, or a
/// clamping plane's analytic domain does not enclose the trim's UV box.
pub fn plane_affine_trim_gap_bound(
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    target: f64,
) -> Option<f64> {
    if !matches!(
        surface.kind(),
        crate::surface::surface::SurfaceKind::Plane(_)
    ) {
        return None;
    }
    let c = affine_curve_endpoints(curve, range, false)?;
    let w = affine_curve_endpoints(uv, range, true)?;
    plane_affine_gap_from_endpoints(surface, c, w, target)
}

/// [`plane_affine_trim_gap_bound`] specialised for a UV [`Line`] trim (`line_trim_bound` /
/// `raised_trim_bound`), avoiding `Line::base_with_nurb`, `plane_uv_lipschitz` and
/// `TrimPair::of`.
pub fn plane_affine_line_trim_gap_bound(
    surface: &Surface,
    curve: &Curve,
    uv: &Line,
    range: [f64; 2],
    target: f64,
) -> Option<f64> {
    if !matches!(
        surface.kind(),
        crate::surface::surface::SurfaceKind::Plane(_)
    ) {
        return None;
    }
    let c = affine_curve_endpoints(curve, range, false)?;
    let w = affine_line_endpoints(uv, range, true)?;
    plane_affine_gap_from_endpoints(surface, c, w, target)
}
