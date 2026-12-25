// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The setback corner: where rounds meet at a vertex and stop short of it, each at its
//! setback, the hole they leave is filled by patches that meet the rounds and the faces to
//! the order asked (tangent, G1, or curvature continuous, G2).
//!
//! Not in the pinned upstream: the SolidCraft fork's `source/SMLib/src/SmBlendSetback.cpp`
//! and `source/SMLib/inc/SmBlendSetback.h` (tangency-labs/smlib PR #79: `870c970` the module,
//! the setback distances and the ease moved out of the executive; `beba428` the fill by the
//! setback split; `3fdb76b` a refusal's reason handed back; `52da453` a setback patch leaves its
//! round at the speed of its whole spoke). tangency-labs/solidcore#2273.
//!
//! The pieces, each usable on its own:
//! - [`distances`]: each round's setback, by the owner's rule (the larger of `1.5 r` and the
//!   least setback, where the rails of the rounds beside it cross on their common face, plus
//!   `0.25 r`);
//! - [`ease_surface`]: a round's sections eased from its own into another section (the
//!   curvature continuous one a G2 fill needs) over a stretch of its rails;
//! - [`fill_hole`]: the hole's patches, by the setback split: one setback patch per round,
//!   between its end section, the two faces and an inner curve, and an n-sided interior region
//!   within the inner curves, split into n quadrilaterals at its centre.
//!
//! The interior region is one polynomial map F of a regular n-gon (the domain) into space,
//! and each of its quadrilaterals F composed with the bilinear map of a quarter of the n-gon
//! onto the unit square: the interior parts meet each other as one surface (no conditions
//! between them, at their centre neither). A setback patch, of degree `2k + 1` across the hole
//! (k the order), takes its first `k + 1` rows from the round's own homogeneous derivatives at
//! its end section and its last `k + 1` from F's derivatives across the n-gon's edge, F
//! composed with the map `(u, v) -> e(v) + (1 - u) d(v)` (e the edge, d a field of directions
//! out of the n-gon along it, the two fields at an n-gon vertex opposite): it meets the round
//! to order k in homogeneous coordinates and the interior parts to order k by that map, both
//! exactly. It meets the faces to order k where its first `k + 1` columns lie on the face's
//! plane: on the round's side the round's do (it meets the face to that order), on the
//! interior's side F is held to it, linear conditions on F's coefficients. F is otherwise the
//! one of least bending energy (the sum over the patches of the integral of
//! `|R_uu|^2 + 2 |R_uv|^2 + |R_vv|^2`), at the least degree whose conditions can be met: the
//! conditions are met exactly, the energy only chooses among the maps that meet them.
//!
//! [`fill_hole_to`] takes the order at the rounds (and between the fill's own parts) and the
//! order at the faces apart ([`FillOrders`]): a circular round meets its faces only to G1, so no
//! regular patch through its end section is G2 to a face where the two meet (Meusnier). A fill
//! of a higher order at the rounds than at the faces takes the rounds' rows from their geometry,
//! the arc about the ball's centre (`geometric_rows`), not their parametrization. A fill G2 to
//! the faces as well takes rounds eased into a curvature-continuous section first
//! ([`ease_surface`]).
//!
//! A round's jets come in the section's standard form across (`round_jets`): a round is one
//! rational span across, so its section is its rows only up to a Moebius map of the parameter
//! across (`w_j -> w_j c^j`) and a reversal; the standard form (the row's end weights equal, at
//! every rail parameter, to the jets' order) removes the map, the cycle the reversal. With the
//! rails' mean arc length along, two parametrizations of one round give the same jets. The
//! planar fills take them as their rounds' rows, except where the fill's order at the rounds is
//! above its faces': there rows 0 to 2 come from `geometric_rows`. The fill beside a curved
//! face takes rows 0 and 1 from its own `geometric_rows` and these jets for the round's
//! curvature. A G2 fill's setback patch measures its spoke on the rows it takes.
//!
//! Faces are planes (a curved face is not filled here yet). Every patch lies in the convex
//! hull of its control points (all weights positive), so [`containment`]'s bound is certified.
//!
//! Nothing in the kernel calls [`distances`], [`fill_hole`] or [`containment`] (neither does
//! anything in the fork's SMLib at `5e8c9c1`: only its capi tests do), so they change no
//! existing result. [`ease_surface`] is the fork's `sm_EaseSurface` moved here unchanged; the
//! executive's ease (`FilletSession::set_corner_ease`) calls it as before.
//!
//! | Rust                         | Fork (`SmBlendSetback`)                    |
//! |------------------------------|--------------------------------------------|
//! | [`EaseRamp`]                 | `SmEaseRamp`                               |
//! | [`ease_surface`]             | `SmBlendSetback::EaseSurface`              |
//! | `split_bezier` (private)     | `sm_SplitBezier`                           |
//! | `restrict_bezier` (private)  | `sm_RestrictBezier`                        |
//! | `ease_law_on_span` (private) | `sm_EaseLawOnSpan`                         |
//! | `binomial` (private)         | `sm_Binomial`                              |
//! | `raise_knot` (private)       | `sm_RaiseKnot`                             |
//! | [`Face`], [`Edge`]           | `SmBlendSetback::Face`, `SmBlendSetback::Edge` |
//! | [`distances`], [`Setbacks`]  | `SmBlendSetback::Distances` (its out-params) |
//! | [`Refusal`]                  | a status with `Fill::m_pReason` / `*ppReason` (`SM_SB_FAIL`) |
//! | [`Round`]                    | `SmBlendSetback::Round`                    |
//! | [`Fill`]                     | `SmBlendSetback::Fill`                     |
//! | [`fill_hole`]                | `SmBlendSetback::FillHole`                 |
//! | [`containment`]              | `SmBlendSetback::Containment`              |
//! | `Hom`, `axpy` (private)      | `sm_SbH`, `sm_SbZero`, `sm_SbAxpy`         |
//! | `bern_mul`, `bern_elevate` (private) | `sm_SbMul`, `sm_SbElevate`         |
//! | `Tensor`, `tensor_mul`, `tensor_elevate` (private) | `sm_SbT`, `sm_SbTMul`, `sm_SbTElevate` |
//! | `basis` (private)            | `sm_SbBasis`                               |
//! | `Net`, `second`, `first` (private) | `sm_SbNet`, `sm_SbSecond`, `sm_SbFirst` |
//! | `round_jets` (private)       | `sm_SbRoundJets`                           |
//! | `monomials`, `along_line`, `over_patch` (private) | `sm_SbMonomials`, `sm_SbAlong`, `sm_SbOver` |
//! | `GX`, `GW` (private)         | `SM_SB_GX`, `SM_SB_GW`                     |
//! | `affine_solutions` (private) | `sm_SbAffineSolutions`                     |
//! | `least_squares` (private)    | `sm_SbLeastSquares`                        |
//!
//! Deviations: out-params are return values; a refusal's status and reason are one
//! [`Refusal`] (the fork's `Fill` is cleared on refusal, so no fill is returned then);
//! `SER`/`NER` of a call is that call's error, with no reason. The context argument of
//! `EaseSurface` is dropped (it uses it only to copy and build surfaces); `FillHole`,
//! `FillHoleProbe` and `CertifiedScale` take the kernel (smlib#104 evaluates the rounds
//! through it). A round's surface is a [`Surface`] that has a B-spline part (the fork's
//! `const SmBSplineSurface *`, of which an exact round's cylinder, cone or torus and a
//! procedural blend are kinds): its evaluations are its own kind's, as the fork's virtual
//! calls are, and its jets come from a copy of its B-spline part. The
//! orientation test of `sm_EaseSurface` evaluates the B-spline (#1376). Where the fork's
//! unsigned arithmetic would wrap into an out-of-bounds read (an index or row below what it
//! subtracts) the port returns `SM_ERR`, and a least-squares system with fewer rows than
//! columns (where the fork would allocate a wrapped size) is not solvable (`FALSE`); the
//! fork's cases never reach these. The moved ease's errors name this module as their
//! operation; their statuses are unchanged. Not the fork's (tangency-labs/solidcore#2697):
//! `round_jets` puts its rows in the section's standard form across and returns no
//! `rdDtDs`; the G2 fill's spokes are measured on the rows the patch takes, not on the round's own
//! evaluation at the middle of its parameter across. Not the fork's (#16408): a G2 fill's
//! interior map is taken at the least degree that meets its conditions and leaves no patch
//! whose control net turns back (`check_brep`'s `SmBSplineSurface` test #5), and is refused
//! with [`SETBACK_G2_NET_TURNS_BACK`] where no degree up to 9 does. No recursion.

#![allow(clippy::neg_cmp_op_on_partial_ord)] // the fork's NaN-safe tests

use crate::error::blend::{BlendFailure, CornerInput, CornerStep, EaseStop};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};

pub mod certify;
pub mod qp;
pub mod scale;

pub const OP: &str = "blend::blend_setback";

std::thread_local! {
    /// The stop flag of the search attempt this thread works on ([`with_attempt_stop`]).
    static ATTEMPT_STOP: core::cell::RefCell<Option<std::sync::Arc<core::sync::atomic::AtomicBool>>> =
        const { core::cell::RefCell::new(None) };
}

/// `f` with `stop` as this thread's attempt stop flag ([`attempt_stopped`]), the one before
/// put back after. [`certified_scale`]'s search runs an attempt it may not need so (a
/// node of its look-ahead whose ancestors' verdicts have turned the path away from it): the
/// attempt's programmes and degrees poll the flag and give up with
/// [`SolidError::Cancelled`], an answer nobody reads.
pub fn with_attempt_stop<R>(
    stop: std::sync::Arc<core::sync::atomic::AtomicBool>,
    f: impl FnOnce() -> R,
) -> R {
    /// Puts the flag before back when dropped: on return and on a panic out of `f` alike, so
    /// a later fill on this thread never reads a stopped attempt's flag.
    struct Restore(Option<std::sync::Arc<core::sync::atomic::AtomicBool>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let before = self.0.take();
            ATTEMPT_STOP.with(|s| *s.borrow_mut() = before);
        }
    }
    let _restore = Restore(ATTEMPT_STOP.with(|s| s.replace(Some(stop))));
    f()
}

/// Whether this thread's attempt has been told to stop ([`with_attempt_stop`]); false where
/// no attempt flag is set (every fill but a look-ahead attempt of the scale search).
pub fn attempt_stopped() -> bool {
    ATTEMPT_STOP.with(|s| {
        s.borrow()
            .as_ref()
            .is_some_and(|f| f.load(core::sync::atomic::Ordering::Relaxed))
    })
}

/// The error of an attempt told to stop ([`attempt_stopped`]).
pub fn attempt_stop_error() -> SolidError {
    SolidError::Cancelled {
        operation: "blend::blend_setback: a search attempt off the search's path",
    }
}

/// An index or size past a table of the setback fill ([`WHY_TABLE`], status `SM_ERR`): one
/// condition at every index helper and size step of the fill and its child modules. Cold
/// and out of line, so that the helpers ([`el`], [`el_ref`], [`el_mut`]) stay small enough to
/// inline into the fill's coefficient loops.
#[cold]
#[inline(never)]
#[track_caller]
pub fn past_table() -> SolidError {
    defect(WHY_TABLE)
}

/// The setback fill's tables (its jets, nets, Bernstein and tensor coefficients, programme
/// rows and the per-round and per-face lists) are built at the sizes its order, degrees
/// and round count give, from the canonical B-spline data of its rounds and patches. The
/// indices a caller passes into a list are checked on entry: an edge's faces
/// ([`distances`], `model_rounds`), a fill's faces ([`containment_kept`]). A caller's fill
/// patch need not hold the points a one-span net of its degrees has (a NURBS net built as
/// given does not bound a knot's multiplicity by the degree): where its points are read into
/// such a net ([`containment`]'s plane bound, the curved containment, `first` and `comps`)
/// a count past it is [`CornerInput::FillNotFromSetbackSplit`] instead.
pub const WHY_TABLE: &str = "an index or size is past a table of the setback fill, though every table is built at the size its order, degrees and round count give, from the canonical B-spline data of its rounds and patches, the indices a caller passes (an edge's faces, a fill's faces) checked on entry and a caller's fill patches' point counts checked where they are read";

/// `round_jets` inserts the round's end parameter to the round's degree (`raise_knot`,
/// which takes a knot within `param_tol` as that knot) once the end is checked inside the
/// rails' interval, so a knot within `param_tol` of it is there, with one before it when
/// the corner lies above the end.
pub const WHY_END_KNOT: &str = "a round's end parameter is a knot of its rails once raise_knot has inserted it to the round's degree, with a knot before it when the corner lies above it, the end checked inside the rails' interval just before";

/// The setback corner's construction has no result at `step` for its geometry
/// ([`BlendFailure::CornerUnbuildable`], status `SM_ERR`), with no reason given.
#[track_caller]
pub fn corner_step(step: CornerStep) -> SolidError {
    SolidError::blend(OP, BlendFailure::CornerUnbuildable(step))
}

/// A defect of the setback corner (`why`: why no caller reaches it), status `SM_ERR`.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    SolidError::blend(OP, BlendFailure::Defect { why })
}

/// [`defect`] with the `SM_ERR_NULL_POINTER` status of the `NER` it replaces.
#[track_caller]
pub fn missing_defect(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// A fill given to [`containment`] or [`containment_kept`] that is not one [`fill_hole`]
/// builds ([`CornerInput::FillNotFromSetbackSplit`], status `SM_ERR`): the functions are
/// public and take the fill as it is.
#[track_caller]
pub fn fill_not_from_split() -> SolidError {
    SolidError::blend(
        OP,
        BlendFailure::CornerInputInvalid {
            input: CornerInput::FillNotFromSetbackSplit,
            entity: None,
        },
    )
}

/// An ease of the setback corner that stops at `stop` ([`BlendFailure::EaseNotBuilt`],
/// status `SM_ERR`).
#[track_caller]
pub fn ease_stop(stop: EaseStop) -> SolidError {
    SolidError::blend(OP, BlendFailure::EaseNotBuilt(stop))
}

/// [`fill_hole_counted`] refuses an order other than 1 or 2, and its rounds' jets are taken
/// to at most 2 and hold a row per order.
pub const WHY_ORDER: &str =
    "the setback fill's order, checked on entry, is 1 or 2, and its jets are taken to it";
/// [`affine_solutions`]'s one caller sizes `b` with a row per row of `A`, and the pivot row
/// is one of them.
const WHY_PIVOT: &str =
    "the setback fill's conditions give b one entry per row of A, and the pivot row is one of those rows";

// ---- the ease of a round into another section before its setback ----------------------

/// `SmEaseRamp`: a stretch of a fillet surface's rail parameter over which its sections ease:
/// `w = 0` at `from` (the round's own section), `w = 1` at `to` (the curvature-continuous
/// one), by the C2 law `w(s) = 10 s^3 - 15 s^4 + 6 s^5` (its Bernstein coefficients
/// `0, 0, 0, 1, 1, 1`), which is flat to second order at both ends; `w` stays 1 beyond `to`.
#[derive(Debug, Clone, Copy)]
pub struct EaseRamp {
    /// Where `w = 0`: the round's own section (`m_dFrom`).
    pub from: f64,
    /// Where `w = 1`: the section eased into (`m_dTo`).
    pub to: f64,
}

fn at(v: &[f64], i: usize) -> Result<f64> {
    v.get(i).copied().ok_or_else(past_table)
}

fn put(v: &mut [f64], i: usize, x: f64) -> Result<()> {
    *v.get_mut(i).ok_or_else(past_table)? = x;
    Ok(())
}

/// `sm_SplitBezier`: the Bezier coefficients `coef` (degree `coef.len() - 1`) split at `t`
/// by de Casteljau: the left part on `[0, t]`, the right on `[t, 1]`.
fn split_bezier(coef: &[f64], t: f64) -> Result<(Vec<f64>, Vec<f64>)> {
    let n = coef.len().checked_sub(1).ok_or_else(past_table)?;
    let mut work = coef.to_vec();
    let mut left = coef.to_vec();
    let mut right = coef.to_vec();
    put(&mut left, 0, at(&work, 0)?)?;
    put(&mut right, n, at(&work, n)?)?;
    for k in 1..=n {
        for j in 0..=(n - k) {
            let x = (1.0 - t) * at(&work, j)? + t * at(&work, j + 1)?;
            put(&mut work, j, x)?;
        }
        put(&mut left, k, at(&work, 0)?)?;
        put(&mut right, n - k, at(&work, n - k)?)?;
    }
    Ok((left, right))
}

/// `sm_RestrictBezier`: the Bernstein coefficients on `[s0, s1]` (`0 <= s0 < s1 <= 1`) of the
/// polynomial whose coefficients on `[0, 1]` are `coef`: its part left of `s1`, then that
/// part's right of `s0 / s1`.
fn restrict_bezier(coef: &mut Vec<f64>, s0: f64, s1: f64) -> Result<()> {
    let (left, _) = split_bezier(coef, s1)?;
    let (_, right2) = split_bezier(&left, if s1 > 0.0 { s0 / s1 } else { 0.0 })?;
    *coef = right2;
    Ok(())
}

/// `sm_EaseLawOnSpan`: the law's Bernstein coefficients (degree 5) on the span `[a, b]` of the
/// rail parameter, given the ramps: on a span inside one ramp its smoothstep restricted
/// there; elsewhere the constant `w` is 1 on the side of a ramp's `to`, 0 on the side of its
/// `from`, the largest over the ramps. A span where two ramps disagree (one easing, another
/// already 1) is refused (`SM_ERR`).
pub fn ease_law_on_span(ramps: &[EaseRamp], a: f64, b: f64) -> Result<Vec<f64>> {
    let mut coef = vec![0.0; 6];
    let mut constant = 0.0;
    let mut easing = false;
    let m = 0.5 * (a + b);
    for ramp in ramps {
        let lo = ramp.from.min(ramp.to);
        let hi = ramp.from.max(ramp.to);
        let rising = ramp.from < ramp.to;
        if m > lo && m < hi {
            if easing {
                return Err(ease_stop(EaseStop::RampsOverlap)); // two ramps over one span
            }
            easing = true;
            let mut ramp_coef: Vec<f64> = (0..6)
                .map(|i| if (i >= 3) == rising { 1.0 } else { 0.0 })
                .collect();
            restrict_bezier(&mut ramp_coef, (a - lo) / (hi - lo), (b - lo) / (hi - lo))?;
            coef = ramp_coef;
        } else {
            let beyond_to = if rising { m >= hi } else { m <= lo };
            if beyond_to {
                constant = 1.0;
            }
        }
    }
    if easing {
        if constant != 0.0 {
            // a ramp easing where another is already through
            return Err(ease_stop(EaseStop::RampsOverlap));
        }
        return Ok(coef);
    }
    coef.fill(constant);
    Ok(coef)
}

/// `sm_Binomial`: `n` choose `k` as a double, by the running product.
pub fn binomial(n: usize, k: usize) -> Result<f64> {
    let mut d = 1.0;
    for i in 1..=k {
        let top = (n + i).checked_sub(k).ok_or_else(past_table)?;
        d = d * top as f64 / i as f64;
    }
    Ok(d)
}

/// `sm_RaiseKnot`: inserts into `surf`, in direction `dir`, the knot `knot` up to
/// multiplicity `mult` (counting knots within `tol` of it as the same).
pub fn raise_knot(
    surf: &mut BSplineSurface,
    dir: SurfParamType,
    knot: f64,
    mult: usize,
    tol: f64,
) -> Result<()> {
    let canonical = surf.canonical()?;
    let (knots, mults) = if dir == SurfParamType::U {
        (&canonical.u_knots, &canonical.u_multiplicities)
    } else {
        (&canonical.v_knots, &canonical.v_multiplicities)
    };
    let mut have = 0;
    let mut knot = knot;
    for (i, &existing) in knots.iter().enumerate() {
        if (existing - knot).abs() <= tol {
            have = mults.get(i).copied().ok_or_else(past_table)?;
            knot = existing;
        }
    }
    if have < mult {
        surf.insert_one_knot(knot, mult - have, dir)?;
    }
    Ok(())
}

/// The interval of `domain` in `dir` (u for [`SurfParamType::U`], else v).
pub fn interval_in(domain: &Extent2d, dir: SurfParamType) -> crate::geom::extent1d::Extent1d {
    if dir == SurfParamType::U {
        domain.u_interval()
    } else {
        domain.v_interval()
    }
}

/// The UV point at `along` in the rails' direction `dir` and `across` in the other.
pub fn uv_at(dir: SurfParamType, along: f64, across: f64) -> Point2 {
    if dir == SurfParamType::U {
        Point2::new(along, across)
    } else {
        Point2::new(across, along)
    }
}

/// The rest of `EaseSurface`, on the two nets.
pub fn ease_nets(
    mut a: BSplineSurface,
    mut b: BSplineSurface,
    along: SurfParamType,
    across: SurfParamType,
    ramps: &[EaseRamp],
) -> Result<BSplineSurface> {
    // (the prologue's, from `a`, which it does not change)
    let along_a = interval_in(&a.natural_uv_domain(), along);
    let param_tol = 1.0e-9 * (1.0 + along_a.length());

    // common degrees, the law's 5 added along
    let along_deg = a.degree(along).max(b.degree(along));
    let across_deg = a.degree(across).max(b.degree(across));
    for s in [&mut a, &mut b] {
        if s.degree(along) < along_deg {
            s.degree_elevate(along, along_deg)?;
        }
        if s.degree(across) < across_deg {
            s.degree_elevate(across, across_deg)?;
        }
    }

    // common knots: each surface gets the other's; along, every knot and the ramps' ends
    // raised to the degree (Bezier form)
    for pass in 0..2 {
        let other = if pass == 0 {
            b.canonical()?
        } else {
            a.canonical()?
        };
        let s = if pass == 0 { &mut a } else { &mut b };
        let inner = |n: usize| 1..n.saturating_sub(1);
        for i in inner(other.u_knots.len()) {
            let knot = at(&other.u_knots, i)?;
            let mult = other
                .u_multiplicities
                .get(i)
                .copied()
                .ok_or_else(past_table)?;
            raise_knot(s, SurfParamType::U, knot, mult, param_tol)?;
        }
        for i in inner(other.v_knots.len()) {
            let knot = at(&other.v_knots, i)?;
            let mult = other
                .v_multiplicities
                .get(i)
                .copied()
                .ok_or_else(past_table)?;
            raise_knot(s, SurfParamType::V, knot, mult, param_tol)?;
        }
    }
    for s in [&mut a, &mut b] {
        for ramp in ramps {
            for d in [ramp.from, ramp.to] {
                // a ramp ends inside the surface or on its end (the setback, where the trace
                // stopped)
                if d < along_a.min() - param_tol || d > along_a.max() + param_tol {
                    return Err(ease_stop(EaseStop::RampPastSurface));
                }
                if d > along_a.min() + param_tol && d < along_a.max() - param_tol {
                    raise_knot(s, along, d, along_deg, param_tol)?;
                }
            }
        }
    }
    for s in [&mut a, &mut b] {
        let canonical = s.canonical()?;
        let knots = if along == SurfParamType::U {
            canonical.u_knots
        } else {
            canonical.v_knots
        };
        for i in 1..knots.len().saturating_sub(1) {
            raise_knot(s, along, at(&knots, i)?, along_deg, param_tol)?;
        }
    }

    // the two nets, which now have the same structure
    let ca = a.canonical()?;
    let cb = b.canonical()?;
    if ca.u_degree != cb.u_degree
        || ca.v_degree != cb.v_degree
        || ca.control_points.len() != cb.control_points.len()
        || ca.u_knots.len() != cb.u_knots.len()
        || ca.v_knots.len() != cb.v_knots.len()
    {
        return Err(ease_stop(EaseStop::NetsNotOneStructure));
    }
    for (i, (&ka, &kb)) in ca.u_knots.iter().zip(&cb.u_knots).enumerate() {
        if ca.u_multiplicities.get(i) != cb.u_multiplicities.get(i) || (ka - kb).abs() > param_tol {
            return Err(ease_stop(EaseStop::NetsNotOneStructure));
        }
    }
    for (i, (&ka, &kb)) in ca.v_knots.iter().zip(&cb.v_knots).enumerate() {
        if ca.v_multiplicities.get(i) != cb.v_multiplicities.get(i) || (ka - kb).abs() > param_tol {
            return Err(ease_stop(EaseStop::NetsNotOneStructure));
        }
    }
    let rational = !ca.weights.is_empty() || !cb.weights.is_empty();
    let (along_knots, along_mult, across_knots, across_mult) = if along == SurfParamType::U {
        (
            &ca.u_knots,
            &ca.u_multiplicities,
            &ca.v_knots,
            &ca.v_multiplicities,
        )
    } else {
        (
            &ca.v_knots,
            &ca.v_multiplicities,
            &ca.u_knots,
            &ca.u_multiplicities,
        )
    };
    let spans = along_knots.len().checked_sub(1).ok_or_else(past_table)?;
    let across_count = across_mult
        .iter()
        .sum::<usize>()
        .checked_sub(across_deg + 1)
        .ok_or_else(past_table)?;
    let along_count = spans * along_deg + 1;
    if along_count * across_count != ca.control_points.len() {
        return Err(ease_stop(EaseStop::NetsNotOneStructure));
    }
    for i in 1..spans {
        if along_mult.get(i).copied() != Some(along_deg) {
            return Err(ease_stop(EaseStop::NetsNotOneStructure));
        }
    }
    // the homogeneous control point [along i][across j] of a net (U-major lists)
    let homog = |pts: &[Point3], w: &[f64], i: usize, j: usize| -> Result<[f64; 4]> {
        let k = if along == SurfParamType::U {
            i * across_count + j
        } else {
            j * along_count + i
        };
        let w = if w.is_empty() { 1.0 } else { at(w, k)? };
        let p = pts.get(k).copied().ok_or_else(past_table)?;
        Ok([p.x * w, p.y * w, p.z * w, w])
    };

    // each span's product with the law
    let p = along_deg;
    let new_deg = p + 5;
    let new_along_count = spans * new_deg + 1;
    let mut net = vec![0.0; new_along_count * across_count * 4];
    for k in 0..spans {
        let w = ease_law_on_span(ramps, at(along_knots, k)?, at(along_knots, k + 1)?)?;
        for j in 0..across_count {
            for m in 0..=new_deg {
                let mut h = [0.0; 4];
                let i_min = m.saturating_sub(5);
                let i_max = p.min(m);
                for i in i_min..=i_max {
                    let l = m - i;
                    let beta = binomial(p, i)? * binomial(5, l)? / binomial(new_deg, m)?;
                    let ha = homog(&ca.control_points, &ca.weights, k * p + i, j)?;
                    let hb = homog(&cb.control_points, &cb.weights, k * p + i, j)?;
                    let wl = at(&w, l)?;
                    for c in 0..4 {
                        let (ha_c, hb_c) = (
                            ha.get(c).copied().ok_or_else(past_table)?,
                            hb.get(c).copied().ok_or_else(past_table)?,
                        );
                        let hc = h.get_mut(c).ok_or_else(past_table)?;
                        *hc += beta * ((1.0 - wl) * ha_c + wl * hb_c);
                    }
                }
                let row = k * new_deg + m;
                for (c, &hc) in h.iter().enumerate() {
                    put(&mut net, (row * across_count + j) * 4 + c, hc)?;
                }
            }
        }
    }

    // the eased surface, back in Euclidean form
    let mut new_pts = vec![Point3::new(0.0, 0.0, 0.0); new_along_count * across_count];
    let mut new_weights = if rational {
        vec![1.0; new_along_count * across_count]
    } else {
        Vec::new()
    };
    for i in 0..new_along_count {
        for j in 0..across_count {
            let base = (i * across_count + j) * 4;
            let h = [
                at(&net, base)?,
                at(&net, base + 1)?,
                at(&net, base + 2)?,
                at(&net, base + 3)?,
            ];
            if !(h[3] > EFF_ZERO) {
                return Err(ease_stop(EaseStop::EasedWeightNotPositive));
            }
            let k = if along == SurfParamType::U {
                i * across_count + j
            } else {
                j * new_along_count + i
            };
            *new_pts.get_mut(k).ok_or_else(past_table)? =
                Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
            if rational {
                put(&mut new_weights, k, h[3])?;
            }
        }
    }
    let new_along_mult: Vec<usize> = (0..=spans)
        .map(|i| {
            if i == 0 || i == spans {
                new_deg + 1
            } else {
                new_deg
            }
        })
        .collect();
    let weights = if rational {
        Some(new_weights.as_slice())
    } else {
        None
    };
    let data = if along == SurfParamType::U {
        CanonicalSurfaceData {
            u_degree: new_deg,
            v_degree: across_deg,
            control_points: &new_pts,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &new_along_mult,
            v_multiplicities: across_mult,
            u_knots: along_knots,
            v_knots: across_knots,
            knot_type: KnotType::Unspecified,
            weights,
            uv_domain: None,
        }
    } else {
        CanonicalSurfaceData {
            u_degree: across_deg,
            v_degree: new_deg,
            control_points: &new_pts,
            form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: across_mult,
            v_multiplicities: &new_along_mult,
            u_knots: across_knots,
            v_knots: along_knots,
            knot_type: KnotType::Unspecified,
            weights,
            uv_domain: None,
        }
    };
    BSplineSurface::create_canonical(&data)
}

// ---- the setback distances ------------------------------------------------------------

/// `smos_Max`: the larger, `b` when they compare false (NaN).
/// `smos_Max` on sizes.
pub fn smax_usize(a: usize, b: usize) -> usize {
    if a > b {
        a
    } else {
        b
    }
}

pub fn smax(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min`: the smaller, `b` when they compare false (NaN).
pub fn smin(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// An element of a slice, [`past_table`] past its end.
#[inline]
pub fn el<T: Copy>(v: &[T], i: usize) -> Result<T> {
    v.get(i).copied().ok_or_else(past_table)
}

/// A reference to an element of a slice, [`past_table`] past its end.
#[inline]
pub fn el_ref<T>(v: &[T], i: usize) -> Result<&T> {
    v.get(i).ok_or_else(past_table)
}

/// A mutable reference to an element of a slice, [`past_table`] past its end.
#[inline]
pub fn el_mut<T>(v: &mut [T], i: usize) -> Result<&mut T> {
    v.get_mut(i).ok_or_else(past_table)
}

/// Why the setback corner refused, or the failure of a call it made (`SM_SB_FAIL`: the
/// status the fork returns and the reason it leaves in `Fill::m_pReason` or `*ppReason`).
#[derive(Debug, Clone, PartialEq)]
pub struct Refusal {
    /// The status: `SM_ERR_INVALID_INPUT` ([`SolidError::InvalidInput`], with the reason) or
    /// `SM_ERR` for a refusal; that of the call for a failure of one (`SER`, `NER`).
    pub error: SolidError,
    /// The refusal's reason; `None` for the failure of a call (the fork leaves it `NULL`).
    pub reason: Option<&'static str>,
}

impl From<SolidError> for Refusal {
    fn from(error: SolidError) -> Self {
        Self {
            error,
            reason: None,
        }
    }
}

impl Refusal {
    /// `SM_SB_FAIL(.., SM_ERR_INVALID_INPUT, reason)`.
    pub fn invalid(reason: &'static str) -> Self {
        Self {
            error: SolidError::invalid_input(OP, reason),
            reason: Some(reason),
        }
    }

    /// `SM_SB_FAIL(.., SM_ERR, reason)` where the corner's construction has no result for
    /// its geometry (`step`, [`BlendFailure::CornerUnbuildable`]); the reason is kept.
    pub fn unbuildable(step: CornerStep, reason: &'static str) -> Self {
        Self {
            error: SolidError::blend(OP, BlendFailure::CornerUnbuildable(step)),
            reason: Some(reason),
        }
    }
}

/// `SmBlendSetback::Kind`: what a face at the corner is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FaceKind {
    /// `SM_SB_PLANE`: a plane through the face's point, its normal the face's.
    #[default]
    Plane,
    /// `SM_SB_CYLINDER`: about the axis through the face's point along its unit axis, of
    /// its radius.
    Cylinder,
    /// `SM_SB_CONE`: about the axis through the face's point along its unit axis, of radius
    /// `radius + slope h` at `h` along the axis.
    Cone,
    /// `SM_SB_SPHERE`: about the face's point, of its radius.
    Sphere,
}

/// `SmBlendSetback::Face`: a face at the corner, a plane through `point`, `normal` its unit
/// normal out of the material; or a natural quadric ([`FaceKind`]): a cylinder or cone about
/// the axis through `point` along the unit `axis`, of `radius` there and `radius + slope h`
/// at `h` along the axis (a cylinder's slope 0), or a sphere about `point` of `radius`;
/// `side` `+1` where the material is inside it, `-1` outside. (`normal` is a curved face's
/// normal out of the material at the corner's vertex.)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Face {
    /// A point of the plane; a quadric's axis point or centre (`m_sPoint`).
    pub point: Point3,
    /// Its unit normal out of the material (`m_sNormal`; a quadric's at the vertex).
    pub normal: Vec3,
    /// What it is (`m_eKind`).
    pub kind: FaceKind,
    /// A cylinder's or cone's unit axis (`m_sAxis`).
    pub axis: Vec3,
    /// A quadric's radius at `point` (`m_dRadius`).
    pub radius: f64,
    /// A cone's change of radius along its axis (`m_dSlope`).
    pub slope: f64,
    /// `+1` where the material is inside the quadric, `-1` outside (`m_dSide`).
    pub side: f64,
}

impl Default for Face {
    /// The fork's member initialisers: a plane, the axis `(0, 0, 1)`, radius and slope 0,
    /// side `+1`.
    fn default() -> Self {
        Self {
            point: Point3::ZERO,
            normal: Vec3::ZERO,
            kind: FaceKind::Plane,
            axis: Vec3::new(0.0, 0.0, 1.0),
            radius: 0.0,
            slope: 0.0,
            side: 1.0,
        }
    }
}

impl Face {
    /// A plane through `point`, `normal` its unit normal out of the material.
    #[must_use]
    pub fn plane(point: Point3, normal: Vec3) -> Self {
        Self {
            point,
            normal,
            ..Self::default()
        }
    }

    /// `SmBlendSetback::Distance`: the face's signed distance at `x` (negative in the
    /// material; a cone's in the plane through its axis) and its unit normal out of the
    /// material there (zero on a quadric's centre or axis).
    #[must_use]
    pub fn distance(&self, x: Point3) -> (f64, Vec3) {
        let u = x - self.point;
        match self.kind {
            FaceKind::Plane => (u.dot(self.normal), self.normal),
            FaceKind::Sphere => {
                let len = u.length();
                let n = if len > 0.0 {
                    u * (self.side / len)
                } else {
                    Vec3::ZERO
                };
                (self.side * (len - self.radius), n)
            }
            FaceKind::Cylinder | FaceKind::Cone => {
                let h = u.dot(self.axis);
                let r = u - self.axis * h;
                let rho = r.length();
                let cos = 1.0 / sqrt(1.0 + self.slope * self.slope);
                let sin = self.slope * cos;
                let n = if rho > 0.0 {
                    (r * (cos / rho) - self.axis * sin) * self.side
                } else {
                    Vec3::ZERO
                };
                (self.side * (rho - (self.radius + self.slope * h)) * cos, n)
            }
        }
    }

    /// Whether the face is a natural quadric, not a plane.
    #[must_use]
    pub fn is_curved(&self) -> bool {
        self.kind != FaceKind::Plane
    }
}

/// `SmBlendSetback::Edge`: a rounded edge at the corner, for the setbacks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Edge {
    /// Its unit direction away from the vertex (`m_sAway`).
    pub away: Vec3,
    /// The round's radius there (`m_dRadius`).
    pub radius: f64,
    /// Its two faces, indices into the faces (`m_alFaces`).
    pub faces: [usize; 2],
}

/// What [`distances`] works out, one per edge in the edges' order.
#[derive(Debug, Clone, PartialEq)]
pub struct Setbacks {
    /// Each edge's setback (`rvSetbacks`).
    pub setbacks: Vec<f64>,
    /// Each edge's least setback (`*pvLeast`).
    pub least: Vec<f64>,
}

/// The setback just past rails that cross `least` along an edge from its corner: a millionth
/// of `least` past it (of a unit, below one). A setback at the crossing leaves the rails
/// crossing at their ends, with no corner region between them, and the corner's graph finds
/// the crossing from the rails as traced, to their accuracy: one a millionth past it is the
/// least to try for a corner refused as short of the crossing.
#[must_use]
pub fn past_crossing(least: f64) -> f64 {
    least + 1.0e-6 * least.abs().max(1.0)
}

/// `SmBlendSetback::Distances`: each edge's setback, the owner's rule: the larger of `1.5 r`
/// and its least setback plus `0.25 r`. Its least setback is the farthest along it, over its
/// two faces, that its rail crosses the rail of the other edge on that face: a round between
/// planes whose normals are `psi` apart has its rails `r tan(psi / 2)` from its edge, and on a
/// face where edges i, j meet at the angle `alpha`, rails `d_i`, `d_j` from them cross
/// `(d_j + d_i cos alpha) / sin alpha` along edge i.
///
/// # Errors
/// [`Refusal`] with `SM_ERR_INVALID_INPUT` and its reason: an edge whose faces are not two of
/// the faces given or whose radius is not positive and finite, a face not shared by exactly
/// two of the edges, two edges along one line on a face.
pub fn distances(faces: &[Face], edges: &[Edge]) -> core::result::Result<Setbacks, Refusal> {
    let lf = faces.len();
    let le = edges.len();
    // each edge's rail distance from it, the same on both its faces (a round between planes)
    let mut rail = vec![0.0; le];
    for (i, e) in edges.iter().enumerate() {
        let [f0, f1] = e.faces;
        if !(e.radius > 0.0) || !e.radius.is_finite() || f0 >= lf || f1 >= lf || f0 == f1 {
            return Err(Refusal::invalid(
                "SmBlendSetback: an edge needs a positive radius and two of the faces given",
            ));
        }
        let cos = smax(
            -1.0,
            smin(
                1.0,
                el_ref(faces, f0)?.normal.dot(el_ref(faces, f1)?.normal),
            ),
        );
        *el_mut(&mut rail, i)? = e.radius * det::tan(0.5 * det::acos(cos));
    }
    let mut least = vec![0.0; le];
    for f in 0..lf {
        let beside: Vec<usize> = edges
            .iter()
            .enumerate()
            .filter(|(_, e)| e.faces[0] == f || e.faces[1] == f)
            .map(|(i, _)| i)
            .collect();
        let (Some(&i), Some(&j), 2) = (beside.first(), beside.get(1), beside.len()) else {
            return Err(Refusal::invalid(
                "SmBlendSetback: a face at the corner must lie between exactly two of its rounded edges",
            ));
        };
        let cos = smax(
            -1.0,
            smin(1.0, el_ref(edges, i)?.away.dot(el_ref(edges, j)?.away)),
        );
        let sin = sqrt(smax(0.0, 1.0 - cos * cos));
        if !(sin > 1.0e-9) {
            return Err(Refusal::invalid(
                "SmBlendSetback: two edges on a face run along one line",
            ));
        }
        let (rail_i, rail_j) = (el(&rail, i)?, el(&rail, j)?);
        let least_i = el_mut(&mut least, i)?;
        *least_i = smax(*least_i, (rail_j + rail_i * cos) / sin);
        let least_j = el_mut(&mut least, j)?;
        *least_j = smax(*least_j, (rail_i + rail_j * cos) / sin);
    }
    let mut setbacks = Vec::with_capacity(le);
    for (e, &l) in edges.iter().zip(&least) {
        let r = e.radius;
        setbacks.push(smax(1.5 * r, l + 0.25 * r));
    }
    Ok(Setbacks { setbacks, least })
}

// ---- the hole's fill ------------------------------------------------------------------

/// `sm_SbH`: a point in homogeneous coordinates `(x w, y w, z w, w)`.
pub type Hom = [f64; 4];

/// `sm_SbZero`.
pub const HOM_ZERO: Hom = [0.0; 4];

/// `sm_SbAxpy`: `y + s x`.
pub fn axpy(y: &Hom, s: f64, x: &Hom) -> Hom {
    let mut h = *y;
    for (hc, xc) in h.iter_mut().zip(x) {
        *hc += s * xc;
    }
    h
}

/// The Euclidean point of a homogeneous one.
pub fn euclid(h: &Hom) -> Point3 {
    Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
}

/// `sm_SbB`: Bernstein coefficients of a polynomial on `[0, 1]` (degree `len - 1`).
pub type Bern = Vec<f64>;

/// `sm_SbMul`: the product of two Bernstein polynomials.
pub fn bern_mul(a: &[f64], b: &[f64]) -> Result<Bern> {
    let p = a.len().checked_sub(1).ok_or_else(past_table)?;
    let q = b.len().checked_sub(1).ok_or_else(past_table)?;
    let mut c = vec![0.0; p + q + 1];
    for (i, &ai) in a.iter().enumerate() {
        for (j, &bj) in b.iter().enumerate() {
            let f = binomial(p, i)? * binomial(q, j)? / binomial(p + q, i + j)?;
            *el_mut(&mut c, i + j)? += f * ai * bj;
        }
    }
    Ok(c)
}

/// `sm_SbElevate`: raised to degree `deg` (at least its own).
pub fn bern_elevate(a: &[f64], deg: usize) -> Result<Bern> {
    let mut a = a.to_vec();
    loop {
        let p = a.len().checked_sub(1).ok_or_else(past_table)?;
        if p >= deg {
            return Ok(a);
        }
        let mut b = vec![0.0; p + 2];
        *el_mut(&mut b, 0)? = el(&a, 0)?;
        *el_mut(&mut b, p + 1)? = el(&a, p)?;
        for i in 1..=p {
            *el_mut(&mut b, i)? = (i as f64 / (p + 1) as f64) * el(&a, i - 1)?
                + (1.0 - i as f64 / (p + 1) as f64) * el(&a, i)?;
        }
        a = b;
    }
}

/// `sm_SbT`: tensor-product Bernstein coefficients, degree `(p, q)`, `c[i (q + 1) + j]`.
#[derive(Debug, Clone, Default)]
pub struct Tensor {
    pub p: usize,
    pub q: usize,
    pub c: Vec<f64>,
}

/// `sm_SbTMul`: the product of two tensor-product Bernstein polynomials.
fn tensor_mul(a: &Tensor, b: &Tensor) -> Result<Tensor> {
    let (cp, cq) = (a.p + b.p, a.q + b.q);
    let mut c = vec![0.0; (cp + 1) * (cq + 1)];
    for i in 0..=a.p {
        for j in 0..=a.q {
            for k in 0..=b.p {
                for l in 0..=b.q {
                    let f = binomial(a.p, i)? * binomial(b.p, k)? / binomial(cp, i + k)?
                        * binomial(a.q, j)?
                        * binomial(b.q, l)?
                        / binomial(cq, j + l)?;
                    let x = f * el(&a.c, i * (a.q + 1) + j)? * el(&b.c, k * (b.q + 1) + l)?;
                    *el_mut(&mut c, (i + k) * (cq + 1) + (j + l))? += x;
                }
            }
        }
    }
    Ok(Tensor { p: cp, q: cq, c })
}

/// `sm_SbTElevate`: raised to degree `(lp, lq)`.
pub fn tensor_elevate(a: &Tensor, lp: usize, lq: usize) -> Result<Tensor> {
    let mut sa = vec![0.0; (lp + 1) * (a.q + 1)];
    for j in 0..=a.q {
        let mut col = vec![0.0; a.p + 1];
        for (i, ci) in col.iter_mut().enumerate() {
            *ci = el(&a.c, i * (a.q + 1) + j)?;
        }
        let col = bern_elevate(&col, lp)?;
        for i in 0..=lp {
            *el_mut(&mut sa, i * (a.q + 1) + j)? = el(&col, i)?;
        }
    }
    let mut c = vec![0.0; (lp + 1) * (lq + 1)];
    for i in 0..=lp {
        let row = sa
            .get(i * (a.q + 1)..(i + 1) * (a.q + 1))
            .ok_or_else(past_table)?;
        let row = bern_elevate(row, lq)?;
        for j in 0..=lq {
            *el_mut(&mut c, i * (lq + 1) + j)? = el(&row, j)?;
        }
    }
    Ok(Tensor { p: lp, q: lq, c })
}

/// `sm_SbBasis`: the Bernstein basis of degree `p` at `t`, and its first and second
/// derivatives.
fn basis(p: usize, t: f64) -> Result<(Vec<f64>, Vec<f64>, Vec<f64>)> {
    // the basis of every degree up to p, by the recurrence
    let mut all: Vec<Vec<f64>> = Vec::with_capacity(p + 1);
    all.push(vec![1.0]);
    for d in 1..=p {
        let prev = el_ref(&all, d - 1)?;
        let mut row = vec![0.0; d + 1];
        for (i, ri) in row.iter_mut().enumerate() {
            let left = if i > 0 { el(prev, i - 1)? } else { 0.0 };
            let here = if i < d { el(prev, i)? } else { 0.0 };
            *ri = t * left + (1.0 - t) * here;
        }
        all.push(row);
    }
    let b0 = el_ref(&all, p)?.clone();
    let mut b1 = vec![0.0; p + 1];
    let mut b2 = vec![0.0; p + 1];
    let dp = p as f64;
    if p >= 1 {
        let prev = el_ref(&all, p - 1)?;
        for (i, b) in b1.iter_mut().enumerate() {
            let left = if i > 0 { el(prev, i - 1)? } else { 0.0 };
            let here = if i < p { el(prev, i)? } else { 0.0 };
            *b = dp * (left - here);
        }
    }
    if p >= 2 {
        let prev = el_ref(&all, p - 2)?;
        for (i, b) in b2.iter_mut().enumerate() {
            let d2 = if i >= 2 { el(prev, i - 2)? } else { 0.0 };
            let d1 = if i >= 1 && i - 1 <= p - 2 {
                el(prev, i - 1)?
            } else {
                0.0
            };
            let d0 = if i <= p - 2 { el(prev, i)? } else { 0.0 };
            *b = dp * (dp - 1.0) * (d2 - 2.0 * d1 + d0);
        }
    }
    Ok((b0, b1, b2))
}

/// `sm_SbNet`: a homogeneous tensor-product Bezier net, `(p + 1) x (q + 1)` points,
/// `pts[i (q + 1) + j]`, i along u.
#[derive(Debug, Clone, Default)]
pub struct Net {
    pub p: usize,
    pub q: usize,
    pub pts: Vec<Hom>,
}

/// The first three components of a homogeneous point, as a vector.
pub fn xyz(h: &Hom) -> Vec3 {
    Vec3::new(h[0], h[1], h[2])
}

/// `sm_SbSecond`: the second derivatives `R_uu`, `R_uv`, `R_vv` (Euclidean) at `(u, v)`.
pub fn second(net: &Net, u: f64, v: f64) -> Result<[Vec3; 3]> {
    second_on(net, &basis(net.p, u)?, &basis(net.q, v)?)
}

/// A degree's [`basis`] (value, first and second derivatives) at one parameter.
pub type Basis = (Vec<f64>, Vec<f64>, Vec<f64>);

/// [`second`] from the bases at `u` and `v` ([`basis`] of the net's degrees), so a caller
/// asking at the same parameters again works them out once: the same values, so the same
/// bits.
pub fn second_on(net: &Net, (u0, u1, u2): &Basis, (v0, v1, v2): &Basis) -> Result<[Vec3; 3]> {
    // homogeneous derivatives: 0 value, 1 u, 2 v, 3 uu, 4 uv, 5 vv
    let mut h = [HOM_ZERO; 6];
    for i in 0..=net.p {
        for j in 0..=net.q {
            let a = el_ref(&net.pts, i * (net.q + 1) + j)?;
            let (ui0, ui1, ui2) = (el(u0, i)?, el(u1, i)?, el(u2, i)?);
            let (vj0, vj1, vj2) = (el(v0, j)?, el(v1, j)?, el(v2, j)?);
            let b = [
                ui0 * vj0,
                ui1 * vj0,
                ui0 * vj1,
                ui2 * vj0,
                ui1 * vj1,
                ui0 * vj2,
            ];
            for (hk, bk) in h.iter_mut().zip(b) {
                for (hkc, ac) in hk.iter_mut().zip(a) {
                    *hkc += bk * ac;
                }
            }
        }
    }
    let [h0, h1, h2, h3, h4, h5] = h;
    let w = h0[3];
    let r = xyz(&h0) / w;
    let ru = (xyz(&h1) - r * h1[3]) / w;
    let rv = (xyz(&h2) - r * h2[3]) / w;
    Ok([
        (xyz(&h3) - ru * 2.0 * h1[3] - r * h3[3]) / w,
        (xyz(&h4) - ru * h2[3] - rv * h1[3] - r * h4[3]) / w,
        (xyz(&h5) - rv * 2.0 * h2[3] - r * h5[3]) / w,
    ])
}

/// `sm_SbFirst`: the point and its first derivatives (Euclidean) at `(u, v)`.
/// [`CornerInput::FillNotFromSetbackSplit`] for a net with fewer points than its degrees
/// give: only a caller's fill patch ([`containment_kept`]) can be one, the kernel's nets
/// being built at their size.
pub fn first(net: &Net, u: f64, v: f64) -> Result<(Vec3, Vec3, Vec3)> {
    let (u0, u1, _) = basis(net.p, u)?;
    let (v0, v1, _) = basis(net.q, v)?;
    let mut h = [HOM_ZERO; 3];
    for i in 0..=net.p {
        for j in 0..=net.q {
            let a = net
                .pts
                .get(i * (net.q + 1) + j)
                .ok_or_else(fill_not_from_split)?;
            let (ui0, ui1, vj0, vj1) = (el(&u0, i)?, el(&u1, i)?, el(&v0, j)?, el(&v1, j)?);
            let [ha, hb, hc] = &mut h;
            for (c, &ac) in a.iter().enumerate() {
                *el_mut(ha, c)? += ui0 * vj0 * ac;
                *el_mut(hb, c)? += ui1 * vj0 * ac;
                *el_mut(hc, c)? += ui0 * vj1 * ac;
            }
        }
    }
    let [h0, h1, h2] = h;
    let w = h0[3];
    let p = xyz(&h0) / w;
    Ok((p, (xyz(&h1) - p * h1[3]) / w, (xyz(&h2) - p * h2[3]) / w))
}

/// A round's homogeneous jets at its end section (`sm_SbRoundJets`'s out-params).
pub struct RoundJets {
    /// `H[j]` (`j = 0 ..= k`): the across Bezier curve of the j-th derivative by s, the mean
    /// arc length of its rails, columns from its across start, in the section's standard
    /// form across ([`standard_form_across`]).
    pub h: Vec<Vec<Hom>>,
    /// Its across degree.
    pub q: usize,
}

/// A round's raw jets at its end (`h[d][j]`: column j's d-th homogeneous derivative along,
/// `d = 0 ..= k`, `k <= 2`) put in the section's standard form across at every rail parameter,
/// to order k: column j times `c^j`, `c = (W_0 / W_q)^(1 / q)` the ratio of the row's end
/// weights, its derivatives along by Leibniz' rule, so that both end weights are `W_0` all
/// along. A one-span rational section of degree q is its rows only up to a Moebius map of its
/// parameter across (the weights `w_j c^j`), so two parametrizations of one round give the
/// same rows. Where the end weights are equal to order k the rows are kept as they are.
///
/// # Errors
/// [`Refusal`] with `SM_ERR_INVALID_INPUT` for an end weight that is not positive;
/// [`CornerInput::RoundOfDegreeZeroAcross`] (`SM_ERR`) for a section of degree 0; a
/// `Defect` (`SM_ERR`) for jets past the second order.
pub fn standard_form_across(
    h: &mut [Vec<Hom>],
    q: usize,
    k: usize,
) -> core::result::Result<(), Refusal> {
    if q == 0 {
        // the caller's round: a B-spline surface made from data keeps the degree it is given
        return Err(SolidError::blend(
            OP,
            BlendFailure::CornerInputInvalid {
                input: CornerInput::RoundOfDegreeZeroAcross,
                entity: None,
            },
        )
        .into());
    }
    if k > 2 || h.len() <= k {
        // its jets are taken to k, one row per order
        return Err(defect(WHY_ORDER).into());
    }
    // the end weights W_0, W_q and their derivatives along (0 past the jets' order)
    let mut w0 = [0.0; 3];
    let mut wq = [0.0; 3];
    for d in 0..=k {
        let row = el_ref(h, d)?;
        *el_mut(&mut w0, d)? = el_ref(row, 0)?[3];
        *el_mut(&mut wq, d)? = el_ref(row, q)?[3];
    }
    if !(w0[0] > 0.0) || !(wq[0] > 0.0) {
        return Err(Refusal::invalid(
            "SmBlendSetback: a round's weights must be positive",
        ));
    }
    // ln c = (ln W_0 - ln W_q) / q, and its first two derivatives along
    let qf = q as f64;
    let l1 = (w0[1] / w0[0] - wq[1] / wq[0]) / qf;
    let l2 = ((w0[2] * w0[0] - w0[1] * w0[1]) / (w0[0] * w0[0])
        - (wq[2] * wq[0] - wq[1] * wq[1]) / (wq[0] * wq[0]))
        / qf;
    let c = det::powf(w0[0] / wq[0], 1.0 / qf);
    let (c1, c2) = (c * l1, c * (l2 + l1 * l1));
    // c^j, c^(j - 1), c^(j - 2) (the last two only where j reaches them: their factors are 0
    // below)
    let (mut cj, mut cj1, mut cj2) = (1.0, 0.0, 0.0);
    for j in 0..=q {
        let jf = j as f64;
        // (c^j)' and (c^j)''
        let d1 = jf * cj1 * c1;
        let d2 = jf * (jf - 1.0) * cj2 * c1 * c1 + jf * cj1 * c2;
        let h0 = el(el_ref(h, 0)?, j)?;
        *el_mut(el_mut(h, 0)?, j)? = axpy(&HOM_ZERO, cj, &h0);
        if k >= 1 {
            let h1 = el(el_ref(h, 1)?, j)?;
            *el_mut(el_mut(h, 1)?, j)? = axpy(&axpy(&HOM_ZERO, cj, &h1), d1, &h0);
            if k >= 2 {
                let h2 = el(el_ref(h, 2)?, j)?;
                let s2 = axpy(&axpy(&HOM_ZERO, cj, &h2), 2.0 * d1, &h1);
                *el_mut(el_mut(h, 2)?, j)? = axpy(&s2, d2, &h0);
            }
        }
        cj2 = cj1;
        cj1 = cj;
        cj *= c;
    }
    Ok(())
}

/// A row's homogeneous point at the middle of its parameter across: its Bernstein mean,
/// `sum_j C(q, j) / 2^q H_j`.
pub fn row_middle(row: &[Hom]) -> Result<Hom> {
    let q = row.len().checked_sub(1).ok_or_else(past_table)?;
    let mut m = HOM_ZERO;
    for (j, h) in row.iter().enumerate() {
        m = axpy(&m, binomial(q, j)? / det::powf(2.0_f64, q as f64), h);
    }
    Ok(m)
}

/// A circular round's end rows to order `k` (at most 2) from its GEOMETRY, not its
/// parametrization (the role of the fork's `sm_SbGeometricRows`, archive/wip/85c-curved-setback,
/// extended to the second row): `jets` (a round's jets at its end, [`round_jets`]'s, of across
/// degree `q`) give way to its end section as the rational quadratic arc about its ball's centre
/// C (raised to the degree of the derivative's), its derivative across the end `T + beta(t)
/// V(t)` (T the unit normal of the section's plane toward the rails' increasing parameter, V
/// the arc's homogeneous tangent, beta linear, set so that it runs along the rails at the ends),
/// and for `k = 2` the second derivative 0: the round is a straight sweep of its end section
/// there, so its normal curvature along `T + beta V` is that of the section at `beta^2`, and
/// beta is 0 (the rails square to the section). Two parametrizations of one round give the same
/// rows. Returns the rows and their across degree.
///
/// # Errors
/// [`Refusal`] with `SM_ERR_INVALID_INPUT` and its reason: an end section that is not a circular
/// arc or spans half its ball or more, a rail that turns back across the end, and for `k = 2` a
/// round that is not a straight sweep of its end section there or whose rails are not square
/// to it.
pub fn geometric_rows(
    jets: &[Vec<Hom>],
    q: usize,
    k: usize,
) -> core::result::Result<(Vec<Vec<Hom>>, usize), Refusal> {
    if k == 0 || k > 2 {
        return Err(defect(WHY_ORDER).into());
    }
    let row0 = el_ref(jets, 0)?;
    let row1 = el_ref(jets, 1)?;
    // a row's homogeneous point at `s` in [0, 1] (Bernstein form)
    let at = |row: &[Hom], s: f64| -> Result<Hom> {
        let mut h = HOM_ZERO;
        for j in 0..=q {
            let mut b = binomial(q, j)?;
            for _ in 0..j {
                b *= s;
            }
            for _ in j..q {
                b *= 1.0 - s;
            }
            h = axpy(&h, b, el_ref(row, j)?);
        }
        Ok(h)
    };
    let mid_of = |row: &[Hom]| at(row, 0.5);
    let a = euclid(el_ref(row0, 0)?);
    let m = euclid(&mid_of(row0)?);
    let b = euclid(el_ref(row0, q)?);
    let (a0, b0) = (a - b, m - b);
    let axb = a0.cross(b0);
    let axb2 = axb.dot(axb);
    if !(axb2 > 0.0) {
        return Err(Refusal::invalid(
            "SmBlendSetback: a round's end section is not a circular arc",
        ));
    }
    let c = b + (b0 * a0.dot(a0) - a0 * b0.dot(b0)).cross(axb) * (0.5 / axb2);
    let r = (a - c).length();
    // C is the circle through the ends and the middle: the section is that circle's arc where
    // its quarter points lie on it too (a section that is not an arc leaves it there)
    for s in [0.25, 0.75] {
        let p = euclid(&at(row0, s)?);
        if !(((p - c).length() - r).abs() <= 1.0e-9 * (1.0 + r))
            || !((p - c).dot(axb).abs() <= 1.0e-9 * (1.0 + r) * axb2.sqrt())
        {
            return Err(Refusal::invalid(
                "SmBlendSetback: a round's end section is not a circular arc",
            ));
        }
    }
    let ua = (a - c).unitize()?;
    let ub = (b - c).unitize()?;
    let cos = ua.dot(ub);
    if !(cos > -1.0 + 1.0e-9) {
        return Err(Refusal::invalid(
            "SmBlendSetback: a round's end section spans half its ball or more",
        ));
    }
    let mut t = ua.cross(ub).unitize()?;
    // T toward the round's rails' increasing parameter (its raw derivative along, at the middle)
    let d = mid_of(row1)?;
    let dx = Vec3::new(d[0] - d[3] * m.x, d[1] - d[3] * m.y, d[2] - d[3] * m.z);
    if dx.dot(t) < 0.0 {
        t = -t;
    }
    let w1 = (0.5 * (1.0 + cos)).sqrt();
    let p1 = c + (ua + ub) * (r / (1.0 + cos));
    // the arc, degree 2, and its homogeneous tangent V = w H' - w' H (spatial, degree 2 after
    // the cancellation, computed as degree 3)
    let arc = [(a, 1.0), (p1, w1), (b, 1.0)];
    let hx: Bern = arc.iter().map(|(p, w)| p.x * w).collect();
    let hy: Bern = arc.iter().map(|(p, w)| p.y * w).collect();
    let hz: Bern = arc.iter().map(|(p, w)| p.z * w).collect();
    let hw: Bern = arc.iter().map(|(_, w)| *w).collect();
    let deriv = |b: &[f64]| -> Bern {
        let n = b.len().saturating_sub(1) as f64;
        b.iter()
            .zip(b.iter().skip(1))
            .map(|(x0, x1)| n * (x1 - x0))
            .collect()
    };
    let tangent = |hc: &[f64]| -> Result<Bern> {
        let t1 = bern_mul(&hw, &deriv(hc))?;
        let t2 = bern_mul(&deriv(&hw), hc)?;
        Ok(t1.iter().zip(&t2).map(|(x, y)| x - y).collect())
    };
    let v = [tangent(&hx)?, tangent(&hy)?, tangent(&hz)?];
    let [vx, vy, vz] = &v;
    let lv = vx.len();
    // the derivative across the end: T + beta(t) V(t), beta linear, its ends set so that it runs
    // along the rails there (the raw derivative's direction at each rail end: the rail's
    // tangent, a direction of the geometry): T + beta V in the round's tangent plane all along
    let mut beta = [0.0; 2];
    for (e, be) in beta.iter_mut().enumerate() {
        let col = if e == 0 { 0 } else { q };
        let (h0, h1) = (el(row0, col)?, el(row1, col)?);
        let p0 = euclid(&h0);
        let d1 = Vec3::new(
            h1[0] - h1[3] * p0.x,
            h1[1] - h1[3] * p0.y,
            h1[2] - h1[3] * p0.z,
        );
        let i = if e == 0 {
            0
        } else {
            lv.checked_sub(1).ok_or_else(past_table)?
        };
        let v0 = Vec3::new(el(vx, i)?, el(vy, i)?, el(vz, i)?);
        let along = d1.dot(t);
        if !(along > 0.0) {
            return Err(Refusal::invalid(
                "SmBlendSetback: a round's rail turns back across its end section",
            ));
        }
        *be = d1.dot(v0) / (v0.dot(v0) * along);
    }
    let deg = lv; // beta V's degree
    let mut out = vec![vec![HOM_ZERO; deg + 1]; k + 1];
    for (cc, hc) in [&hx, &hy, &hz, &hw].into_iter().enumerate() {
        let up = bern_elevate(hc, deg)?;
        for (j, h) in el_mut(&mut out, 0)?.iter_mut().enumerate() {
            *el_mut(h, cc)? = el(&up, j)?;
        }
    }
    for (cc, (tc, vc)) in [t.x, t.y, t.z].into_iter().zip(&v).enumerate() {
        let bv = bern_mul(&beta, vc)?;
        for (j, h) in el_mut(&mut out, 1)?.iter_mut().enumerate() {
            *el_mut(h, cc)? = tc + el(&bv, j)?;
        }
    }
    if k == 2 {
        // the round a straight sweep of its section at its end: its raw first derivative the
        // same translation at every column, its second (by the rails' mean arc length) none,
        // and its rails square to the section (beta 0)
        let row2 = el_ref(jets, 2)?;
        let size = 1.0 + r;
        let mut first: Option<Vec3> = None;
        for col in 0..=q {
            let (h0, h1, h2) = (el(row0, col)?, el(row1, col)?, el(row2, col)?);
            let w0 = h0[3];
            let p0 = euclid(&h0);
            let p1 = (xyz(&h1) - p0 * h1[3]) / w0;
            let p2 = (xyz(&h2) - p1 * (2.0 * h1[3]) - p0 * h2[3]) / w0;
            let f = *first.get_or_insert(p1);
            if !((p1 - f).length() <= 1.0e-9 * f.length()) || !(p2.length() <= 1.0e-9 * size) {
                return Err(Refusal::invalid(
                    "SmBlendSetback: a G2 fill's rows beside a circular round are built where it is a straight sweep of its end section only",
                ));
            }
        }
        let beta_max = beta.iter().fold(0.0f64, |x, y| x.max(y.abs()));
        let v_max = vx
            .iter()
            .chain(vy)
            .chain(vz)
            .fold(0.0f64, |x, y| x.max(y.abs()));
        let beta_v = beta_max * v_max;
        if !(beta_v <= 1.0e-9) {
            return Err(Refusal::invalid(
                "SmBlendSetback: a G2 fill's rows beside a circular round need its rails square to its end section",
            ));
        }
    }
    Ok((out, deg))
}

/// `sm_SbMonomials`: the monomials `x^a y^b`, `a + b <= d`, in a fixed order.
pub fn monomials(d: usize) -> Vec<(usize, usize)> {
    let mut m = Vec::new();
    for t in 0..=d {
        for a in (0..=t).rev() {
            m.push((a, t - a));
        }
    }
    m
}

/// `sm_SbAlong`: `x^a y^b` along the line `(x(v), y(v))` (Bernstein, degree 1 each), raised
/// to degree `deg`.
pub fn along_line(a: usize, b: usize, x: &[f64], y: &[f64], deg: usize) -> Result<Bern> {
    let mut s = vec![1.0];
    for _ in 0..a {
        s = bern_mul(&s, x)?;
    }
    for _ in 0..b {
        s = bern_mul(&s, y)?;
    }
    bern_elevate(&s, deg)
}

/// `sm_SbOver`: `x^a y^b` over the bilinear patch `(x(s, t), y(s, t))`, raised to degree
/// `(deg, deg)`.
pub fn over_patch(a: usize, b: usize, x: &Tensor, y: &Tensor, deg: usize) -> Result<Tensor> {
    let mut s = Tensor {
        p: 0,
        q: 0,
        c: vec![1.0],
    };
    for _ in 0..a {
        s = tensor_mul(&s, x)?;
    }
    for _ in 0..b {
        s = tensor_mul(&s, y)?;
    }
    tensor_elevate(&s, deg, deg)
}

/// `SM_SB_GX`: Gauss-Legendre, 8 points on `[0, 1]`.
pub const GX: [f64; 8] = [
    0.019855071751231856,
    0.10166676129318664,
    0.2372337950418355,
    0.4082826787521751,
    0.5917173212478249,
    0.7627662049581645,
    0.8983332387068134,
    0.9801449282487681,
];

/// `SM_SB_GW`: their weights.
pub const GW: [f64; 8] = [
    0.05061426814518813,
    0.11119051722668724,
    0.15685332293894363,
    0.18134189168918100,
    0.18134189168918100,
    0.15685332293894363,
    0.11119051722668724,
    0.05061426814518813,
];

/// [`basis`] at the quadrature's points [`GX`], per degree, worked out once a degree is
/// asked: the energy rows of every net of a fill read the same bases.
#[derive(Debug, Default)]
pub struct GaussBases {
    by_degree: Vec<Option<Vec<Basis>>>,
}

impl GaussBases {
    /// Works out degree `p`'s bases where not yet.
    pub fn ensure(&mut self, p: usize) -> Result<()> {
        if self.by_degree.len() <= p {
            self.by_degree.resize_with(p + 1, || None);
        }
        let slot = el_mut(&mut self.by_degree, p)?;
        if slot.is_none() {
            *slot = Some(GX.iter().map(|&t| basis(p, t)).collect::<Result<_>>()?);
        }
        Ok(())
    }

    /// Degree `p`'s bases, one per point of [`GX`] ([`Self::ensure`] first).
    pub fn at(&self, p: usize) -> Result<&[Basis]> {
        self.by_degree
            .get(p)
            .and_then(Option::as_deref)
            .ok_or_else(past_table)
    }
}

/// A net's energy rows ([`GX`] squared, as the G2 fill's `energy` lays them out: per point
/// `R_uu`, `sqrt 2 R_uv`, `R_vv` of each coordinate, times the point's weight) as a linear map of
/// its control points' coordinates, its weights held: with the weights fixed, the Euclidean
/// second derivatives are linear in the homogeneous coordinates, so a change of the points
/// changes the rows by this map applied to the change. `coef[g * pts + i]`: control point i's
/// share in point g's three rows.
pub struct EnergyMap {
    weights: Vec<f64>,
    coef: Vec<[f64; 3]>,
}

impl EnergyMap {
    /// The map at `net`'s weights.
    pub fn of(net: &Net, bases: &mut GaussBases) -> Result<Self> {
        bases.ensure(net.p)?;
        bases.ensure(net.q)?;
        let (bu, bv) = (bases.at(net.p)?, bases.at(net.q)?);
        let count = net.pts.len();
        if count != (net.p + 1) * (net.q + 1) {
            return Err(past_table());
        }
        let weights: Vec<f64> = net.pts.iter().map(|h| h[3]).collect();
        let mut coef = Vec::new();
        let mut b = vec![[0.0; 6]; count];
        for ((u0, u1, u2), &gw1) in bu.iter().zip(&GW) {
            for ((v0, v1, v2), &gw2) in bv.iter().zip(&GW) {
                // the weight and its derivatives at the point, and each basis product
                let mut hw = [0.0; 6];
                for i in 0..=net.p {
                    let (ui0, ui1, ui2) = (el(u0, i)?, el(u1, i)?, el(u2, i)?);
                    for j in 0..=net.q {
                        let (vj0, vj1, vj2) = (el(v0, j)?, el(v1, j)?, el(v2, j)?);
                        let at = i * (net.q + 1) + j;
                        let bk = [
                            ui0 * vj0,
                            ui1 * vj0,
                            ui0 * vj1,
                            ui2 * vj0,
                            ui1 * vj1,
                            ui0 * vj2,
                        ];
                        let wt = el(&weights, at)?;
                        for (h, &x) in hw.iter_mut().zip(&bk) {
                            *h += x * wt;
                        }
                        *el_mut(&mut b, at)? = bk;
                    }
                }
                let [w, w1, w2, w3, w4, w5] = hw;
                let g = sqrt(gw1 * gw2);
                for bk in &b {
                    let cr = bk[0] / w;
                    let cu = (bk[1] - w1 * cr) / w;
                    let cv = (bk[2] - w2 * cr) / w;
                    let cuu = (bk[3] - 2.0 * w1 * cu - w3 * cr) / w;
                    let cuv = (bk[4] - w2 * cu - w1 * cv - w4 * cr) / w;
                    let cvv = (bk[5] - 2.0 * w2 * cv - w5 * cr) / w;
                    coef.push([g * cuu, g * sqrt(2.0) * cuv, g * cvv]);
                }
            }
        }
        Ok(Self { weights, coef })
    }

    /// The change of the energy rows from `from` to `to` (the map's net and one whose weights
    /// are its own), into `out` (`GX.len()^2 * 9` rows): `None` where a weight differs.
    pub fn change(&self, from: &Net, to: &Net, out: &mut [f64]) -> Result<Option<()>> {
        let count = self.weights.len();
        if from.pts.len() != count || to.pts.len() != count {
            return Err(past_table());
        }
        let mut moved: Vec<(usize, [f64; 3])> = Vec::new();
        for (i, (a, b)) in from.pts.iter().zip(&to.pts).enumerate() {
            if b[3].to_bits() != el(&self.weights, i)?.to_bits() {
                return Ok(None);
            }
            let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            if d != [0.0; 3] {
                moved.push((i, d));
            }
        }
        self.apply(&moved, out)?;
        Ok(Some(()))
    }

    /// The change of the energy rows where control points `moved` move by their vectors (the
    /// weights held), into `out` (`GX.len()^2 * 9` rows).
    fn apply(&self, moved: &[(usize, [f64; 3])], out: &mut [f64]) -> Result<()> {
        let count = self.weights.len();
        if out.len() != GX.len() * GX.len() * 9 {
            return Err(past_table());
        }
        for g in 0..GX.len() * GX.len() {
            let rows = out.get_mut(9 * g..9 * g + 9).ok_or_else(past_table)?;
            let mut sum = [[0.0; 3]; 3];
            for &(i, d) in moved {
                let k = el(&self.coef, g * count + i)?;
                for (sc, &dc) in sum.iter_mut().zip(&d) {
                    for (s, &kt) in sc.iter_mut().zip(&k) {
                        *s += kt * dc;
                    }
                }
            }
            for (r, &x) in rows.iter_mut().zip(sum.iter().flatten()) {
                *r = x;
            }
        }
        Ok(())
    }
}

/// The solutions of `A x = b` ([`affine_solutions`]): `x = x0 + Z y`, the columns of `Z`
/// (`n - rank` of them).
pub struct Affine {
    pub x0: Vec<f64>,
    pub z: Vec<Vec<f64>>,
}

/// `sm_SbAffineSolutions`: the rows of `A` (`m x n`, row-major) reduced by Gaussian
/// elimination with complete pivoting: the solutions of `A x = b`. `None` (`FALSE`) when the
/// equations are inconsistent beyond `tol` (rows scaled to unit largest entry).
pub fn affine_solutions(
    mut a: Vec<f64>,
    mut b: Vec<f64>,
    m: usize,
    n: usize,
    tol: f64,
) -> Result<Option<Affine>> {
    for i in 0..m {
        let mut max = 0.0;
        for j in 0..n {
            max = smax(max, el(&a, i * n + j)?.abs());
        }
        if max > 0.0 {
            for j in 0..n {
                *el_mut(&mut a, i * n + j)? /= max;
            }
            *el_mut(&mut b, i)? /= max;
        }
    }
    let mut col: Vec<usize> = (0..n).collect();
    let mut r = 0;
    while r < m && r < n {
        let (mut pi, mut pj) = (r, r);
        let mut best = 0.0;
        for i in r..m {
            for j in r..n {
                let x = el(&a, i * n + j)?.abs();
                if x > best {
                    best = x;
                    pi = i;
                    pj = j;
                }
            }
        }
        if !(best > 1.0e-10) {
            break;
        }
        if pi != r {
            for j in 0..n {
                a.swap(pi * n + j, r * n + j);
            }
            if b.get(pi).is_none() || b.get(r).is_none() {
                return Err(defect(WHY_PIVOT));
            }
            b.swap(pi, r);
        }
        if pj != r {
            for i in 0..m {
                a.swap(i * n + pj, i * n + r);
            }
            col.swap(pj, r);
        }
        for i in 0..m {
            if i == r {
                continue;
            }
            let f = el(&a, i * n + r)? / el(&a, r * n + r)?;
            if f == 0.0 {
                continue;
            }
            for j in r..n {
                let arj = el(&a, r * n + j)?;
                *el_mut(&mut a, i * n + j)? -= f * arj;
            }
            let br = el(&b, r)?;
            *el_mut(&mut b, i)? -= f * br;
        }
        r += 1;
    }
    for i in r..m {
        if el(&b, i)?.abs() > tol {
            return Ok(None);
        }
    }
    // pivot rows: A[i][i] x_i + sum_{free j} A[i][j] x_j = b_i
    let mut x0 = vec![0.0; n];
    for i in 0..r {
        *el_mut(&mut x0, el(&col, i)?)? = el(&b, i)? / el(&a, i * n + i)?;
    }
    let mut z = Vec::new();
    for f in r..n {
        let mut zf = vec![0.0; n];
        *el_mut(&mut zf, el(&col, f)?)? = 1.0;
        for i in 0..r {
            *el_mut(&mut zf, el(&col, i)?)? = -el(&a, i * n + f)? / el(&a, i * n + i)?;
        }
        z.push(zf);
    }
    Ok(Some(Affine { x0, z }))
}

/// The energy's rows over `x = xp + Z y` (`ae` is `le x unknowns`, row-major, `le` =
/// `e0.len()`): `mm = ae Z` (`le x free`, row-major, `free` = `z.len()`) and
/// `rr = -(e0 + ae xp)`. Every entry is the same sum, its terms added in the order of `u`
/// from the same start, as a dot product of `ae`'s row with the column would give: the
/// columns of `Z` are laid side by side (`zt`, `unknowns x free`) so that one pass over a
/// row of `ae` adds its terms to every column's sum at once.
pub fn energy_over(
    ae: &[f64],
    e0: &[f64],
    xp: &[f64],
    z: &[Vec<f64>],
    unknowns: usize,
) -> Result<(Vec<f64>, Vec<f64>)> {
    let (le, free) = (e0.len(), z.len());
    let fits = |len: usize, rows: usize, cols: usize| rows.checked_mul(cols) == Some(len);
    if !fits(ae.len(), le, unknowns)
        || xp.len() != unknowns
        || z.iter().any(|zf| zf.len() != unknowns)
    {
        return Err(past_table());
    }
    let mut mm = vec![0.0; le * free];
    let mut rr: Vec<f64> = e0.iter().map(|&e| -e).collect();
    if unknowns == 0 {
        return Ok((mm, rr));
    }
    for (arow, (ri, &e)) in ae.chunks_exact(unknowns).zip(rr.iter_mut().zip(e0)) {
        let mut s = e;
        for (&a, &x) in arow.iter().zip(xp) {
            s += a * x;
        }
        *ri = -s;
    }
    if free == 0 {
        return Ok((mm, rr));
    }
    let mut zt = vec![0.0; unknowns * free];
    for (f, zf) in z.iter().enumerate() {
        for (zrow, &zu) in zt.chunks_exact_mut(free).zip(zf) {
            *el_mut(zrow, f)? = zu;
        }
    }
    for (arow, mrow) in ae.chunks_exact(unknowns).zip(mm.chunks_exact_mut(free)) {
        for (&a, zrow) in arow.iter().zip(zt.chunks_exact(free)) {
            for (t, &zu) in mrow.iter_mut().zip(zrow) {
                *t += a * zu;
            }
        }
    }
    Ok((mm, rr))
}

/// `sm_SbLeastSquares`: the least squares solution of `M y = c` (`rows x cols`, row-major,
/// `rows >= cols`) by Householder QR; `None` (`FALSE`) when `M`'s columns are dependent
/// (relative to `tol`), and for fewer rows than columns.
pub fn least_squares(
    mut mm: Vec<f64>,
    mut c: Vec<f64>,
    rows: usize,
    cols: usize,
    tol: f64,
) -> Result<Option<Vec<f64>>> {
    if rows < cols {
        return Ok(None);
    }
    if rows.checked_mul(cols).is_none_or(|len| mm.len() < len) || c.len() < rows {
        return Err(past_table());
    }
    let mut diag = vec![0.0; cols];
    for k in 0..cols {
        let mut norm = 0.0;
        for i in k..rows {
            let x = el(&mm, i * cols + k)?;
            norm += x * x;
        }
        let norm = sqrt(norm);
        if !(norm > 0.0) {
            return Ok(None);
        }
        let alpha = if el(&mm, k * cols + k)? > 0.0 {
            -norm
        } else {
            norm
        };
        let mut v = vec![0.0; rows - k];
        for i in k..rows {
            *el_mut(&mut v, i - k)? = el(&mm, i * cols + k)?;
        }
        *el_mut(&mut v, 0)? -= alpha;
        let mut dv = 0.0;
        for &vi in &v {
            dv += vi * vi;
        }
        if dv > 0.0 {
            // column j's s_j = 2 (v . M[k.., j]) / dv and M[k.., j] -= s_j v: each column's
            // sum reads only that column, so all of them are summed in one pass down the
            // rows, each term by term in the order of i, then each column updated
            let width = cols - k;
            let mut s = vec![0.0; width];
            for (mrow, &vi) in mm.chunks_exact(cols).skip(k).zip(&v) {
                let tail = mrow.get(k..).ok_or_else(past_table)?;
                for (sj, &x) in s.iter_mut().zip(tail) {
                    *sj += vi * x;
                }
            }
            for sj in &mut s {
                *sj = 2.0 * *sj / dv;
            }
            for (mrow, &vi) in mm.chunks_exact_mut(cols).skip(k).zip(&v) {
                let tail = mrow.get_mut(k..).ok_or_else(past_table)?;
                for (x, &sj) in tail.iter_mut().zip(&s) {
                    *x -= sj * vi;
                }
            }
            let mut s = 0.0;
            for i in k..rows {
                s += el(&v, i - k)? * el(&c, i)?;
            }
            let s = 2.0 * s / dv;
            for i in k..rows {
                let vi = el(&v, i - k)?;
                *el_mut(&mut c, i)? -= s * vi;
            }
        }
        *el_mut(&mut diag, k)? = el(&mm, k * cols + k)?;
    }
    let mut max = 0.0;
    for &d in &diag {
        max = smax(max, d.abs());
    }
    for &d in &diag {
        if !(d.abs() > tol * max) {
            return Ok(None);
        }
    }
    let mut y = vec![0.0; cols];
    for k in (0..cols).rev() {
        let mut s = el(&c, k)?;
        for j in k + 1..cols {
            s -= el(&mm, k * cols + j)? * el(&y, j)?;
        }
        *el_mut(&mut y, k)? = s / el(&mm, k * cols + k)?;
    }
    Ok(Some(y))
}

/// `SmBlendSetback::Fill`: the patches of a filled hole, in the cycle's order: rounds
/// `m = 0 .. n - 1` round the vertex, round m between faces m and `m + 1` (mod n).
///
/// `patches[m]`, `m < n`, round m's setback patch, `(u, v)` in `[0, 1]^2`:
/// - `u = 0`: round m's end section, v running from face m to face `m + 1`
///   (`reversed[m]`: its across parameter runs the other way);
/// - `v = 0`: on face m (a spring curve's half), `v = 1`: on face `m + 1`;
/// - `u = 1`: the inner curve from face m's base point (`v = 0`) to face `m + 1`'s
///   (`v = 1`), its half `v <= 1/2` interior part m's side `s = 1` (`t = 1 - 2 v`), its half
///   `v >= 1/2` interior part `m + 1`'s side `t = 1` (`s = 2 v - 1`).
///
/// `patches[n + q]`, interior part q, `(s, t)` in `[0, 1]^2`: `(0, 0)` the centre, `(1, 1)`
/// face q's base point; `t = 0` the spoke to the middle of inner curve q, which interior part
/// `q + 1` has as its side `s = 0` (its t the same as part q's s).
#[derive(Debug, Clone, Default)]
pub struct Fill {
    /// The setback patches, then the interior parts (`m_vPatches`).
    pub patches: Vec<BSplineSurface>,
    /// The caller's index of the cycle's round m (`m_vRound`).
    pub round: Vec<usize>,
    /// The caller's index of face m (`m_vFace`).
    pub face: Vec<usize>,
    /// Whether round m's across parameter runs from face `m + 1` to face m (`m_vReversed`).
    pub reversed: Vec<bool>,
    /// The interior map's degree (`m_lDegree`).
    pub degree: usize,
}

/// The orders a fill meets its neighbours to: the rounds (and its own parts to each other)
/// and the faces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FillOrders {
    /// The order at the rounds' end sections, the inner curves and the spokes (1: G1, 2: G2).
    pub rounds: usize,
    /// The order at the faces (1: G1, 2: G2), at most `rounds`.
    pub faces: usize,
}

/// `SmBlendSetback::Probe` (the fork's 250cb3f, f1d81f4): [`certified_scale`]'s probe of a
/// G1 fill at degree 9: whether its conditions can be met (`feasible`), and the least
/// uniform violation of its normalized sector conditions over the heights (`margin_value`:
/// `<= 0` where met; `margin` asks it), one quadratic programme each; or (`fill`) the fill as
/// [`fill_hole`]'s, its degrees tried in the same order.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[allow(clippy::struct_excessive_bools)] // the fork's three switches and solidcore's margin
pub struct Probe {
    /// `m_bFill`: the fill itself, its degrees in [`fill_hole`]'s order: between planes 9
    /// first, and where 9 proves the conditions unmet no other (the fork's 3843ddb);
    /// beside a curved face from the least degree up.
    pub fill: bool,
    /// `m_bMargin`.
    pub margin: bool,
    /// `m_bFeasible`.
    pub feasible: bool,
    /// `m_dMargin`.
    pub margin_value: f64,
    /// Beside a curved face (#2343, not the fork): the fill certified only where its
    /// certificate holds by more than its own rounding bound, so that the same corner built
    /// afresh is certified too (the growth names its setback so).
    pub rounding_margin: bool,
    /// With `fill`, between planes: only whether some degree is certified. The search
    /// stops at the first degree that is (9, tried first, where it is) and gives back an
    /// empty fill: the scale search's attempts read nothing else, and the fill at the
    /// least degree is built once, where the setbacks are taken.
    pub certify_only: bool,
    /// With `fill`, between planes: the degrees below 9 are tried on a second thread while
    /// 9 is (never on wasm), and taken in the same order as one at a time; dropped where 9
    /// ends the search. The fill, its refusal and its work are the same; for a caller that
    /// runs one fill at a time (not the scale search's workers).
    pub lower_beside: bool,
}

/// The fork's `Fill::m_lSolves` and `m_bUncertified` (f1d81f4), kept on refusal too, and the
/// work of a fill beside a curved face (the fork's process-wide `CurvedCounts`, 37c9e1d, kept
/// per fill here: counts, never timings).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FillStats {
    /// `m_lSolves`: the quadratic programmes a G1 fill solved (its count, not its time).
    pub solves: usize,
    /// `m_bUncertified`: the G1 fill was refused as no fill up to degree 9 is certified
    /// convex (beside a curved face: no more concave than its faces).
    pub uncertified: bool,
    /// `CurvedCounts[0]`: the fills made beside a curved face (0 or 1).
    pub curved_fills: usize,
    /// `CurvedCounts[1]`: their degrees tried, one quadratic programme each.
    pub curved_degrees: usize,
    /// Exact sector-row construction attempts for curved fills, including skipped rows.
    /// Counts violation scans and selection; a row rebuilt later is counted again,
    /// unlike the former stored-row count. Work is retained on refusal or error.
    pub curved_rows: usize,
    /// Exact row construction attempts in planar, curved and margin-probe solvers.
    /// Includes skipped rows and repeated construction during scans and selection;
    /// cheap-bound rejections do not count. Work is retained on refusal or error.
    pub qp_rows_built: usize,
    /// Maximum number of constraint rows retained in a solver's working set.
    pub qp_peak_rows_held: usize,
    /// Dual active-set iterations across the fill's quadratic programmes.
    pub qp_steps: usize,
}

impl FillStats {
    pub fn record_qp_work(&mut self, work: qp::QpStats) {
        self.qp_rows_built = self.qp_rows_built.saturating_add(work.rows_built);
        self.qp_peak_rows_held = self.qp_peak_rows_held.max(work.peak_rows_held);
        self.qp_steps = self.qp_steps.saturating_add(work.steps);
    }
}

pub fn valid_spring_lifts(faces: &[Face], lifts: &[f64]) -> bool {
    lifts.is_empty()
        || (lifts.len() == faces.len()
            && lifts.iter().zip(faces).all(|(&lift, face)| {
                lift.is_finite() && (lift == 0.0 || face.kind == FaceKind::Cylinder)
            }))
}

/// The refusal of a G2 fill whose every interior map up to degree 9 that meets the setback
/// patches' conditions leaves a patch whose control net turns back (#16408).
pub const SETBACK_G2_NET_TURNS_BACK: &str =
    "SmBlendSetback: every G2 fill up to degree 9 has a patch whose control net turns back";

/// A one-span patch's homogeneous net (a stage failure for more than one span or a weight
/// not positive).
pub fn net_of(patch: &BSplineSurface) -> Result<Net> {
    let canonical = patch.canonical()?;
    if canonical.u_knots.len() != 2 || canonical.v_knots.len() != 2 {
        return Err(fill_not_from_split());
    }
    let rational = canonical.weights.len() == canonical.control_points.len();
    let mut pts = Vec::new();
    for (i, &pt) in canonical.control_points.iter().enumerate() {
        let w = if rational {
            el(&canonical.weights, i)?
        } else {
            1.0
        };
        if !(w > 0.0) {
            return Err(fill_not_from_split());
        }
        pts.push([pt.x * w, pt.y * w, pt.z * w, w]);
    }
    Ok(Net {
        p: canonical.u_degree,
        q: canonical.v_degree,
        pts,
    })
}
