// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! (#28775, #28776) The offset net of a surface of revolution, built as one.
//!
//! The offset of a surface of revolution is the revolution of its profile's offset: a point of
//! the profile `c(v) = (x(v), r(v))` (along the axis, from it) moves by `d` along the profile's
//! normal, and the circle it turns on moves with it. Only that plane curve is approximated (the
//! offset of a polynomial or rational curve is not rational): the net turns a cubic B-spline of
//! it on the base's own circles, the same control directions and weights, so along the circles
//! the net is the offset exactly, and its error is the profile's at every turn. Across a joint of
//! the circles (a knot of full multiplicity, where the parametrisation is only `C0`) its normal
//! turns exactly as the base's does: the net's circle rows are the base's, scaled about the axis.
//! A fit of the offset as a general surface keeps no such structure, and its normal can turn at
//! those knots within its error (#22180).
//!
//! The net is certified as any other ([`super::patch_proof`], with the net's weights joined to
//! the base's, [`super::joint_weight`]): the recognition of the base's structure decides only
//! which net is built, never the bound.
//!
//! A smooth pole of the base (the profile leaves the axis square to it) has its offset on the
//! axis: the net's pole row is one point there ([`super::smooth_pole_boundary`]). A sharp pole
//! (the profile meets the axis at an angle `a`) is a regular point of the profile, only its turn
//! degenerates: the profile's offset leaves the axis by `d cos a`, and the net's pole row is that
//! circle (outward the rim of a hole, inward a circle past the axis, the part of the offset that
//! crosses it and is trimmed by its user). Its certificate is the pole patch's
//! ([`super::ErrorForms`], divided once by the vanishing parameter), regular at a sharp pole.
pub(crate) use ::solidcore_geometry2::offset::construction::sheets::revolution::*;


pub(crate) use joint::MAX_ORDER;

use super::breakpoints;
use super::greville_of;
use super::interpolate_1d_held;
use super::invalid;
use super::joint_meets;
use super::offset_patches;
use super::patch_evals;
use super::patches;
use super::point_and_normal_in;
use super::positive;
use super::sample_tables;
use super::sampled_patch_bound;
use super::span_of;
use super::Binomials;
use super::CertifiedOffset;
use super::PatchEval;
use super::PatchProof;
use super::PoleSide;
use super::ProofJob;
use super::DEGREE;
use super::MAX_REGULARITY_PATCHES;
use super::MAX_ROUNDS;
use super::MAX_SPANS;
use super::OP;
use crate::error::{Result, SolidError};
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, MAX_DERIVATIVE};
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::insert_knots;
use crate::nurbs::srf_tool::p2::elevate_degree;
use crate::surface::offset_definition::offset_partials;

/// `x > bound` (false when either is NaN).
fn exceeds(x: f64, bound: f64) -> bool {
    x > bound
}

/// The relative distance within which a control point of the base must be the turn of its
/// profile point for the base to be taken as a surface of revolution: a recognition only (the
/// net built is certified against the base itself, whatever it is).
const RECOGNITION: f64 = 1.0e3 * EFF_ZERO;

/// A base's structure as a surface of revolution, its circles along the first parameter of
/// the net as held (`swapped` when they run along the base's v).
pub struct Revolution {
    /// A point of the axis, and its unit direction.
    pub origin: Vec3,
    pub axis: Vec3,
    /// The circles' control directions: the unit circle's control points about the axis (the
    /// first one the profile's direction from it), in the plane square to it.
    pub dirs: Vec<Vec3>,
    /// The circles' weights, the first one.
    pub weights: Vec<f64>,
    /// The circles' knots.
    pub knots: Vec<f64>,
    /// Whether the circles run along the base's v.
    pub swapped: bool,
    /// Whether the profile starts (ends) on the axis, a pole.
    pub poles: [bool; 2],
}

/// The base `s` as a surface of revolution, if it is one: rational of degree 2 along one
/// direction whose every control row (column) is one circle chain turned about one axis, the
/// weights the circle's times the profile's, each circle arc's control points
/// `O + x_j Z + r_j E_i`. `None` where it is not.
pub fn recognise(s: &Nurb) -> Option<Revolution> {
    if !s.is_rational() {
        return None;
    }
    let (p, q) = s.degrees();
    for swapped in [false, true] {
        let deg = if swapped { q } else { p };
        if deg != 2 {
            continue;
        }
        let mut t = s.clone();
        if swapped {
            t.swap_uv();
        }
        if let Some(r) = recognise_along_u(&t, swapped) {
            return Some(r);
        }
    }
    None
}

/// [`recognise`] with the circles along `t`'s u.
fn recognise_along_u(t: &Nurb, swapped: bool) -> Option<Revolution> {
    let cpts = t.cpts();
    let n = cpts.len();
    let m = cpts.first()?.len();
    if n < 3 || m < 2 || n % 2 == 0 {
        return None;
    }
    // the circle's knots: clamped, every interior knot double (a chain of arcs)
    let knots = t.u_knots().to_vec();
    if knots.len() != n + 3 {
        return None;
    }
    let interior = knots.get(3..n)?;
    if interior.chunks(2).any(|c| !matches!(c, [a, b] if a == b)) {
        return None;
    }
    let point = |c: &CPoint| -> Option<(Vec3, f64)> {
        (positive(c.w) && c.w.is_finite())
            .then(|| (Vec3::new(c.x / c.w, c.y / c.w, c.z / c.w), c.w))
    };
    let net: Vec<Vec<(Vec3, f64)>> = cpts
        .iter()
        .map(|row| row.iter().map(point).collect::<Option<Vec<_>>>())
        .collect::<Option<_>>()?;
    let size = net
        .iter()
        .flatten()
        .map(|(x, _)| x.x.abs().max(x.y.abs()).max(x.z.abs()))
        .fold(0.0_f64, f64::max);
    let near = RECOGNITION * (1.0 + size);
    // the profile point farthest round its circle: its first arc fixes the axis
    let column = |j: usize| net.iter().map(move |row| row.get(j).copied());
    let spread = |j: usize| -> f64 {
        let first = net.first().and_then(|r| r.get(j)).map(|c| c.0);
        column(j)
            .flatten()
            .map(|(x, _)| first.map_or(0.0, |f| (x - f).length()))
            .fold(0.0, f64::max)
    };
    let widest = (0..m).max_by(|&a, &b| spread(a).total_cmp(&spread(b)))?;
    if !exceeds(spread(widest), near) {
        return None;
    }
    let at = |i: usize, j: usize| net.get(i).and_then(|r| r.get(j)).copied();
    let (a, _) = at(0, widest)?;
    let (mid, _) = at(1, widest)?;
    let (b, _) = at(2, widest)?;
    let axis = (mid - a).cross(b - mid).unitize().ok()?;
    // the centre: on the line from `a` square to its tangent `mid - a`, and square to `b - mid`
    // from `b`
    let inward = axis.cross(mid - a);
    let across = inward.dot(b - mid);
    if !exceeds(across.abs(), near * (b - mid).length()) {
        return None;
    }
    let origin = a + inward * ((b - a).dot(b - mid) / across);
    let radius = (a - origin).length();
    if !exceeds(radius, near) {
        return None;
    }
    // from here on the recognition's tolerance is the shape's own, not the distance of the
    // shape from the world origin's: `near` grows with `size`, so a quarter ellipse far from
    // the origin (axes 10 and 10.01 at 1e8) was within it of a circle, and its turned net could
    // then not converge (the offset refused, the general construction never tried). The first
    // term is the relative tolerance at the scale of the shape's radial extent, its farthest
    // point from the axis: the length along the axis is no part of a circle's shape, and with it
    // the same ellipse extruded from `z = 0` to `1e8` was again within it of a circle (#28777
    // review). The second term is the rounding of coordinates of magnitude `size` (axial ones
    // included) and of their subtraction from the centre, which keeps a genuine circle far from
    // the origin, or long along its axis, recognised
    let extent = net
        .iter()
        .flatten()
        .map(|(x, _)| {
            let from = *x - origin;
            (from - axis * from.dot(axis)).length()
        })
        .fold(0.0_f64, f64::max);
    let near_local = RECOGNITION * (1.0 + extent) + 64.0 * f64::EPSILON * size;
    let w0 = at(0, widest)?.1;
    let mut dirs: Vec<Vec3> = (0..n)
        .map(|i| at(i, widest).map(|(x, _)| (x - origin) / radius))
        .collect::<Option<_>>()?;
    let mut weights: Vec<f64> = (0..n)
        .map(|i| at(i, widest).map(|(_, w)| w / w0))
        .collect::<Option<_>>()?;
    // a full turn ends where it starts: its last control is its first, so the offset's seam
    // is closed bit for bit, as the general net closes a seam whose ends differ by rounding
    // (#29345); every point is still held to the turn below
    let (d0, wf) = (*dirs.first()?, *weights.first()?);
    if let (Some(dl), Some(wl)) = (dirs.last_mut(), weights.last_mut()) {
        if (*dl - d0).length() <= near_local / radius && (*wl - wf).abs() <= RECOGNITION * wf {
            *dl = d0;
            *wl = wf;
        }
    }
    // the widest column's turn a circle, which the columns below are only held to repeat
    if !unit_circle_chain(&dirs, &weights, axis, near_local / radius) {
        return None;
    }
    let e0 = *dirs.first()?;
    // every point the turn of its profile point, every weight the circle's times the profile's
    for j in 0..m {
        let (p0, b0) = at(0, j)?;
        let x = (p0 - origin).dot(axis);
        let r = (p0 - origin).dot(e0);
        for (i, (dir, wi)) in dirs.iter().zip(&weights).enumerate() {
            let (pij, wij) = at(i, j)?;
            let turned = origin + axis * x + *dir * r;
            if (pij - turned).length() > near_local || (wij - wi * b0).abs() > RECOGNITION * wij {
                return None;
            }
        }
    }
    // a profile closed on itself (a torus's) is left to the general net, which closes seams
    if net.iter().all(|row| match (row.first(), row.last()) {
        (Some(f), Some(l)) => (f.0 - l.0).length() <= near_local,
        _ => false,
    }) {
        return None;
    }
    // a pole: the profile's end column one point of the base (its radius, taken through the
    // recognised centre, carries that centre's rounding and is not asked)
    let poles = [spread(0) <= near_local, spread(m - 1) <= near_local];
    Some(Revolution {
        origin,
        axis,
        dirs,
        weights,
        knots,
        swapped,
        poles,
    })
}

/// Whether the controls `dirs` (from the centre, in units of the radius) and `weights` of a
/// chain of rational quadratic arcs are arcs of the unit circle square to `axis`, within `tol`
/// (and [`RECOGNITION`] on the weights): each arc's ends on that circle, its middle control
/// point where their tangents meet, and its middle weight the cosine of its half angle,
/// `w1 |d1| = sqrt(w0 w2)` (The NURBS Book, §7.3). A conic arc that fails any of them is not
/// that circle: an ellipse's quarter puts an end off it, a symmetric elliptic arc its middle
/// weight.
fn unit_circle_chain(dirs: &[Vec3], weights: &[f64], axis: Vec3, tol: f64) -> bool {
    let in_plane = |d: Vec3| d.dot(axis).abs() <= tol;
    let on_circle = |d: Vec3| in_plane(d) && (d.length() - 1.0).abs() <= tol;
    // the leg from an end to the middle square to the end's radius
    let tangent =
        |end: Vec3, mid: Vec3| (mid - end).dot(end).abs() <= tol * (1.0 + (mid - end).length());
    dirs.len() % 2 == 1
        && dirs.len() == weights.len()
        && dirs
            .windows(3)
            .step_by(2)
            .zip(weights.windows(3).step_by(2))
            .all(|arc| match arc {
                ([d0, d1, d2], [w0, w1, w2]) => {
                    let ends = (*w0 * *w2).sqrt();
                    on_circle(*d0)
                        && on_circle(*d2)
                        && in_plane(*d1)
                        && tangent(*d0, *d1)
                        && tangent(*d2, *d1)
                        && (*w1 * d1.length() - ends).abs() <= (tol + RECOGNITION) * ends
                }
                _ => false,
            })
}

/// Why [`turned`] made no net.
#[derive(Debug)]
pub enum Refusal {
    /// (#28777 review) The base, or the spans its joints hold, is over the budget before a net is
    /// built: every net of this construction would be at least as large, so the general net is
    /// tried in its place (main's path, which does not count the base's own spans).
    OverBudget(#[cfg_attr(not(feature = "test-support"), allow(dead_code))] SolidError),
    /// A cancel or an empty fuel tank.
    Stopped(SolidError),
    /// The construction failed otherwise (no certificate within the budget's rounds or spans, a
    /// decomposition or a proof that fails): the general net is tried in its place.
    Failed(#[cfg_attr(not(feature = "test-support"), allow(dead_code))] SolidError),
}

impl From<SolidError> for Refusal {
    fn from(e: SolidError) -> Self {
        if e.is_cancelled() || e.is_out_of_fuel() {
            Self::Stopped(e)
        } else {
            Self::Failed(e)
        }
    }
}

impl Refusal {
    /// The error refused with.
    #[cfg(feature = "test-support")]
    pub fn into_error(self) -> SolidError {
        match self {
            Self::OverBudget(e) | Self::Stopped(e) | Self::Failed(e) => e,
        }
    }
}

/// The rounds and spans [`turned`] may spend before it refuses; the patches
/// of the net are bounded as well, by [`MAX_REGULARITY_PATCHES`].
#[derive(Debug, Clone, Copy)]
pub struct Budget {
    /// The most rounds of sampling, and then of proofs.
    pub rounds: usize,
    /// The most spans along the profile and along the circles.
    pub spans: usize,
}

impl Budget {
    /// [`MAX_ROUNDS`] rounds, [`MAX_SPANS`] spans: the budget of every construction.
    pub const FULL: Self = Self {
        rounds: MAX_ROUNDS,
        spans: MAX_SPANS,
    };
}

/// Whether a net of `u_spans` by `v_spans` spans is over `budget`: either count is past its
/// spans, or their product, the patches the net holds, past [`MAX_REGULARITY_PATCHES`] (as the
/// regularity test's).
pub fn over_budget(u_spans: usize, v_spans: usize, budget: Budget) -> bool {
    u_spans.max(v_spans) > budget.spans || u_spans.saturating_mul(v_spans) > MAX_REGULARITY_PATCHES
}

/// The refusal after `proved_rounds` rounds of proofs.
pub fn not_converged(proved_rounds: usize) -> SolidError {
    SolidError::NotConverged {
        operation: OP,
        iterations: u32::try_from(proved_rounds).unwrap_or(u32::MAX),
    }
}

/// An interior breakpoint of the profile, where the net is only `C0` in the profile's parameter
/// (a knot of its full multiplicity) and holds the exact offset's one-sided derivatives up to the
/// order of continuity the profile carries there, rebuilt on one jet ([`joint::one_jet`]): in
/// the profile's coordinates `(along the axis, from it, 0)`, the point and its derivatives on
/// the span ending at the knot (`sides[0]`) and on the one starting there (`sides[1]`).
#[derive(Debug, Clone)]
pub struct Joint {
    pub at: f64,
    pub order: usize,
    pub sides: [Vec<Vec3>; 2],
}

/// The exact offset `O = S + d n` of the base `s` turned as `rev`, on the generator (the circles'
/// parameter `circle_start`, where the profile runs in the plane of the axis and `e0`), at the
/// profile's parameter `t`: its point and its derivatives along the profile up to `order` on
/// the span ending at `t` and on the one starting there, in the profile's coordinates. They are
/// [`offset_partials`]' (Leibniz's rule on `S_u x S_v`, a rational base's partials by the
/// rational rule), from the base's partials one order higher: the one place the order is bounded
/// by the evaluation's [`MAX_DERIVATIVE`] (a `G4` hold would take the base's fifth derivatives).
///
/// # Errors
///
/// Invalid for an order past what the evaluation gives; those of the evaluations.
pub fn profile_jets(
    s: &Nurb,
    rev: &Revolution,
    e0: Vec3,
    circle_start: f64,
    t: f64,
    d: f64,
    order: usize,
) -> Result<[Vec<Vec3>; 2]> {
    if order + 1 > MAX_DERIVATIVE {
        return Err(invalid(
            "a profile joint's order past the base's derivatives",
        ));
    }
    let to_profile = |v: Vec3| Vec3::new(v.dot(rev.axis), v.dot(e0), 0.0);
    let (pu, pv) = if rev.swapped { (order, 0) } else { (0, order) };
    let mut sides = [Vec::new(), Vec::new()];
    // (a side names the span a knot is read in: `Side::Right` the one ending at it, before the
    // joint, `Side::Left` the one starting at it, after; the circles start the domain, their
    // side the span starting there)
    for (side, slot) in [Side::Right, Side::Left].into_iter().zip(&mut sides) {
        let (u, v, ufl, vfl) = if rev.swapped {
            (t, circle_start, side, Side::Left)
        } else {
            (circle_start, t, Side::Left, side)
        };
        let base = s.derivs(u, v, ufl, vfl, false, pu + 1, pv + 1)?;
        let o = offset_partials(&base, d, (pu, pv))?;
        // flat, `[p][q]` at `p (pv + 1) + q`: along the profile
        *slot = (0..=order)
            .map(|r| {
                let at = if rev.swapped { r * (pv + 1) } else { r };
                o.get(at).map(|&x| {
                    if r == 0 {
                        to_profile(x - rev.origin)
                    } else {
                        to_profile(x)
                    }
                })
            })
            .collect::<Option<_>>()
            .ok_or_else(|| invalid("a profile joint's partials"))?;
    }
    Ok(sides)
}

/// The knots of the net along the profile, of degree `deg`: each of `joints` `deg` times, the
/// inserted `extra` knots once, and in each of the base's spans between two breakpoints
/// (`breaks`) as many evenly spaced simple knots as its two joints' held control points need to
/// leave one free between them: the span's `deg + 1 + e` control points, from one joint's point
/// to the next one's, at least `o_0 + o_1 + 3` (`o` the joints' orders, none at the domain's
/// ends).
///
/// # Errors
///
/// Invalid where there are no breakpoints or a joint is not one of them.
pub fn profile_net_knots(
    breaks: &[f64],
    joints: &[Joint],
    deg: usize,
    extra: &[f64],
) -> Result<Vec<f64>> {
    let (Some(&lo), Some(&hi)) = (breaks.first(), breaks.last()) else {
        return Err(invalid("no breakpoints"));
    };
    let order_at = |x: f64| joints.iter().find(|j| j.at == x).map_or(0, |j| j.order);
    let mut interior: Vec<(f64, usize)> = joints.iter().map(|j| (j.at, deg)).collect();
    for (&a, &b) in breaks.iter().zip(breaks.iter().skip(1)) {
        let room = (order_at(a) + order_at(b) + 3).saturating_sub(deg + 1);
        #[allow(clippy::cast_precision_loss)] // a handful of knots
        let step = (b - a) / (room + 1) as f64;
        #[allow(clippy::cast_precision_loss)]
        interior.extend((1..=room).map(|e| (a + step * e as f64, 1)));
    }
    interior.extend(
        extra
            .iter()
            .filter(|x| !interior.iter().any(|(y, _)| y == *x))
            .map(|&x| (x, 1))
            .collect::<Vec<_>>(),
    );
    interior.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut k = vec![lo; deg + 1];
    for (x, m) in interior {
        k.extend(core::iter::repeat_n(x, m));
    }
    k.extend(core::iter::repeat_n(hi, deg + 1));
    Ok(k)
}

/// The profile's held control points on the knots `kp` of degree `deg`
/// ([`interpolate_1d_held`]): at each of `joints` (its knot `deg` times at `kp[i + 1 ..= i + deg]`)
/// the control points `P_(i - r)` and `P_(i + r)`, `r = 0 ..= order`, that give the net the
/// joint's derivatives on its two sides ([`joint::held_before`], [`joint::held_after`]).
///
/// # Errors
///
/// Invalid where a joint is not a knot of `kp` `deg` times, or two joints' held points meet.
pub fn joint_rows(kp: &[f64], joints: &[Joint], deg: usize) -> Result<Vec<Option<Vec3>>> {
    let n = kp.len().saturating_sub(deg + 1);
    let mut held = vec![None; n];
    for joint in joints {
        let first = kp
            .iter()
            .position(|&x| x == joint.at)
            .ok_or_else(|| invalid("a profile joint is not a knot"))?;
        let i = first
            .checked_sub(1)
            .ok_or_else(|| invalid("a profile joint at the start"))?;
        let [before, after] = &joint.sides;
        let points = joint::held_before(kp, deg, first, before)?
            .into_iter()
            .enumerate()
            .map(|(r, p)| (i.checked_sub(r), p))
            .chain(
                joint::held_after(kp, deg, first, after)?
                    .into_iter()
                    .enumerate()
                    .skip(1)
                    .map(|(r, p)| (Some(i + r), p)),
            );
        for (j, p) in points {
            let slot = j
                .and_then(|j| held.get_mut(j))
                .ok_or_else(|| invalid("a profile joint's control points"))?;
            if slot.is_some() {
                return Err(invalid("two profile joints hold one control point"));
            }
            *slot = Some(p);
        }
    }
    Ok(held)
}

/// The net turning the degree-`deg` `profile` (control points `(x, r, 0)`: along the axis, from
/// it; knots `kp`) on `rev`'s circles: the control point of circle `i` and profile point `j` is
/// `O + x_j Z + r_j E_i`, weighted by the circle's `w_i`; then raised to degree [`DEGREE`] along
/// the circles (exact) and refined there at `extra` (exact), in the base's orientation. A pole
/// of `poles` (the profile's start, end) is its column's one point on every circle.
///
/// # Errors
///
/// Those of the net's construction, its degree elevation and knot insertion.
pub fn turned_net(
    rev: &Revolution,
    profile: &[Vec3],
    deg: usize,
    kp: &[f64],
    extra: &[f64],
    poles: [Option<Vec3>; 2],
) -> Result<Nurb> {
    let rows: Vec<Vec<CPoint>> = rev
        .dirs
        .iter()
        .zip(&rev.weights)
        .map(|(dir, &w)| {
            profile
                .iter()
                .map(|c| {
                    let x = rev.origin + rev.axis * c.x + *dir * c.y;
                    CPoint::new(x.x * w, x.y * w, x.z * w, w)
                })
                .collect()
        })
        .collect();
    let net = Nurb::new(rows, 2, deg, rev.knots.clone(), kp.to_vec())?;
    let mut net = elevate_degree(&net, DEGREE - 2, Direction::U)?;
    if !extra.is_empty() {
        net = insert_knots(&net, extra, Direction::U)?;
    }
    // a pole column is the offset's pole itself on every circle, not its turn about the
    // recognised axis (which carries that axis's rounding): one point, its weight the row's
    if poles.iter().any(Option::is_some) {
        let mut rows = net.cpts();
        for row in &mut rows {
            let last = row.len().saturating_sub(1);
            for (q, j) in poles.iter().zip([0, last]) {
                if let (Some(q), Some(c)) = (q, row.get_mut(j)) {
                    *c = CPoint::new(q.x * c.w, q.y * c.w, q.z * c.w, c.w);
                }
            }
        }
        let (u, v) = (net.u_knots().to_vec(), net.v_knots().to_vec());
        net.set_cpts_and_knots(rows, u, v)?;
    }
    if rev.swapped {
        net.swap_uv();
    }
    Ok(net)
}
