// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::curve_surface_gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry6::query::curve_surface_gap::*;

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

pub mod cone_residual;

/// The key a [`bound_trim_pair`] call over `range` with net-to-surface residual `residual` is
/// kept under in the kernel's certificates ([`crate::geom::certificates::Proof::TrimImageGap`]):
/// the digest of every bit the bound reads (the pair's data, the bound's parameters, how the
/// parameters correspond, and the evaluation's flags or digests; the net by its digest,
/// [`TrimPair::net_digest`]). `end_row` is whether the surface may take the end-row proof
/// ([`trim_on_exact_end_row`]): the net is the one [`Nurbs::of`] gives, with nearby knots
/// grouped, so two surfaces whose stored knots group alike share it, and only the one stored
/// with the net's own knots takes that proof. `None` for a net carrying a cone apex, a failed
/// fallible reservation, or a kernel that keeps no memo.
#[allow(clippy::too_many_arguments, clippy::fn_params_excessive_bools)]
pub fn trim_bound_key(
    k: &Kernel,
    correspondence: Correspondence,
    pair: &TrimPair,
    [r0, r1]: [f64; 2],
    residual: f64,
    floor: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
    collapse_unproved: bool,
    any_within_enough: bool,
    leap: bool,
    verdict: bool,
    end_row: bool,
    evaluation: PairEvaluation,
) -> Option<crate::geom::content::ContentId> {
    if pair.net.ends.apex.is_some() {
        return None;
    }
    let cn = &pair.cn;
    let wn = &pair.wn;
    let floats =
        cn.u.len()
            .checked_add(cn.pw.len())?
            .checked_add(wn.u.len())?
            .checked_add(wn.pw.len())?;
    // (the digests' words, and a flag bit above the NURBS flags' four that tells the two kinds
    // of key apart)
    let (eval_flags, digests) = match evaluation {
        PairEvaluation::Nurbs(flags) => (flags, None),
        PairEvaluation::Content(ids) => (1 << 4, Some(ids)),
    };
    let mut header = if pair.net.offset.is_some() { 21 } else { 19 };
    if digests.is_some() {
        header += 6;
    }
    let cap = floats.checked_add(header)?;
    let mut bits = Vec::new();
    bits.try_reserve_exact(cap).ok()?;
    let flags = u64::from(pair.net.ends.u)
        | (u64::from(pair.net.ends.v) << 1)
        | (u64::from(pair.net.offset.is_some()) << 2)
        | (u64::from(budget.is_some()) << 3)
        | (u64::from(collapse_unproved) << 4)
        | (u64::from(any_within_enough) << 5)
        | (u64::from(correspondence == Correspondence::SameParameter) << 6)
        | (eval_flags << 7)
        | (u64::from(leap) << 12)
        | (u64::from(verdict) << 13)
        | (u64::from(end_row) << 14);
    bits.extend([
        r0.to_bits(),
        r1.to_bits(),
        pair.c_slack.to_bits(),
        residual.to_bits(),
        floor.to_bits(),
        enough.to_bits(),
        over.to_bits(),
        u64::try_from(budget.unwrap_or(0)).ok()?,
        flags,
    ]);
    if let Some(off) = pair.net.offset {
        bits.extend([off.lo.to_bits(), off.hi.to_bits()]);
    }
    if let Some(ids) = digests {
        for id in ids {
            // (a `u128` as its low and high words: the casts keep each half's bits)
            bits.extend([id as u64, (id >> 64) as u64]);
        }
    }
    let push_curve = |bits: &mut Vec<u64>, c: &NurbsCurve| -> Option<()> {
        bits.extend([
            u64::try_from(c.p).ok()?,
            u64::try_from(c.n).ok()?,
            u64::try_from(c.u.len()).ok()?,
            u64::try_from(c.pw.len()).ok()?,
        ]);
        bits.extend(c.u.iter().copied().map(f64::to_bits));
        bits.extend(c.pw.iter().copied().map(f64::to_bits));
        Some(())
    };
    push_curve(&mut bits, cn)?;
    push_curve(&mut bits, wn)?;
    // (the net by its digest, every word of it, made once per surface: a helix trim's flank
    // net holds every turn, and each trim on it wrote all of them)
    let net_id = pair.net_digest?;
    bits.extend([net_id as u64, (net_id >> 64) as u64]);
    crate::geom::certificates::key(
        k,
        crate::geom::certificates::Proof::TrimImageGap,
        false,
        |d| {
            for &word in &bits {
                d.u64(word);
            }
            Some(())
        },
    )
}

/// A surface prepared for enclosure: its net and the directions it continues past the net.
///
/// With `offset` the surface is the offset `Q = S + d (S_u x S_v) / |S_u x S_v|` of the net
/// `S` by `d` ([`NetSurface::of_exact`]): its partials are enclosed from the net's one order
/// higher ([`offset_and_base_partials_over_piece`]).
///
/// `memo` keeps the net's point derivatives at the middles of the boxes enclosed
/// ([`MiddleMemo`]): the seam bound encloses many boxes about one middle (a piece's gap, its
/// foot bound, its cones and its children's ends), and an enclosure through the memo is the
/// one computed afresh, bit for bit.
///
/// With `def` (#20432, [`NetSurface::of_definition_offset`]) the surface is the offset of a
/// blend that evaluates by its definition: the base's partials come from the definition
/// ([`DefinitionBase`]), and `net` is the blend's net, which only names the pieces and seeds
/// the definition's stations.
pub struct NetSurface<'d> {
    pub net: Nurbs,
    pub ends: EndContinuation,
    pub offset: Option<Ivl>,
    pub far_from_origin: bool,
    pub memo: Box<MiddleMemo>,
    pub def: Option<Box<DefinitionBase<'d>>>,
}

/// Not upstream: a [`NetSurface`]'s data for [`Ahead`]'s workers, without its memo (which
/// is the caller's thread's alone). Taken on the caller's thread before the workers start
/// ([`NetCopies::prime`]); each worker builds its own net from it once, its memo empty: an
/// enclosure through a memo is the one worked out afresh, bit for bit ([`NetSurface`]).
pub struct NetCopies {
    seed: std::sync::OnceLock<NetSeed>,
}

#[cfg(not(target_arch = "wasm32"))]
std::thread_local! {
    /// The net a worker built last ([`NetCopies::with`]), by its seed's number.
    /// It is there as its `net`, `ends`, `offset`, `far_from_origin` and `memo` (the port's, not solidcore's). A
    /// worker's net never has a `def`, and nothing proves that dropping one at the thread's end comes to an end.
    #[allow(clippy::type_complexity)]
    static WORKER_NET: Cell<Option<(u64, (Nurbs, EndContinuation, Option<Ivl>, bool, Box<MiddleMemo>))>> =
        const { Cell::new(None) };
}

impl NetCopies {
    pub fn new() -> Self {
        Self {
            seed: std::sync::OnceLock::new(),
        }
    }

    /// Takes `net`'s data for the workers; none for a surface enclosed from a blend's definition
    /// (its stations are solved on the caller's kernel), whose pieces stay on the caller's thread.
    pub fn prime(&self, net: &NetSurface<'_>) {
        use std::sync::atomic::{AtomicU64, Ordering};
        static NEXT: AtomicU64 = AtomicU64::new(0);
        if net.def.is_some() {
            return;
        }
        let _ = self.seed.get_or_init(|| NetSeed {
            id: NEXT.fetch_add(1, Ordering::Relaxed),
            net: net.net.clone(),
            ends: net.ends,
            offset: net.offset,
            far_from_origin: net.far_from_origin,
        });
    }

    /// `f` on this worker's net; `None` before [`NetCopies::prime`] (and in the browser
    /// build, which has no workers).
    pub fn with<T>(&self, f: impl FnOnce(&NetSurface<'_>) -> T) -> Option<T> {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = f;
            None
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let seed = self.seed.get()?;
            let net = match WORKER_NET.with(Cell::take) {
                Some((id, (net, ends, offset, far_from_origin, memo))) if id == seed.id => NetSurface {
                    net,
                    ends,
                    offset,
                    far_from_origin,
                    memo,
                    def: None,
                },
                _ => NetSurface {
                    net: seed.net.clone(),
                    ends: seed.ends,
                    offset: seed.offset,
                    far_from_origin: seed.far_from_origin,
                    memo: Box::default(),
                    def: None,
                },
            };
            let answer = f(&net);
            let NetSurface { net, ends, offset, far_from_origin, memo, .. } = net;
            WORKER_NET.with(|w| w.set(Some((seed.id, (net, ends, offset, far_from_origin, memo)))));
            Some(answer)
        }
    }
}

impl<'d> NetSurface<'d> {

    /// Not upstream (#18166): the net moved by `-t` ([`translated_pw`]), with the slack no
    /// moved control point is farther than from the exact moved one. The continuations are
    /// directions only ([`Self::of`] keeps no apex), so they move unchanged. `None` for an
    /// offset (#18219): the slack bounds how far each moved point of the net is from its exact
    /// place, not how far the moved net's normals turn, which the offset's points move with.
    fn translated(&self, t: [f64; 3]) -> Option<(Self, f64)> {
        if self.offset.is_some() {
            return None;
        }
        let (pw, slack) = translated_pw(&self.net.pw, t)?;
        let net = Nurbs {
            pw,
            ..self.net.clone()
        };
        let far_from_origin = is_far_from_origin(&net);
        Some((
            Self {
                net,
                ends: self.ends,
                offset: None,
                far_from_origin,
                memo: Box::default(),
                def: None,
            },
            slack,
        ))
    }

    /// The net's domain: `([u_lo, u_hi], [v_lo, v_hi])`.
    pub fn domain(&self) -> (Ivl, Ivl) {
        let n = &self.net;
        (
            Ivl::new(knot(&n.u, n.p as isize), knot(&n.u, n.nu as isize)),
            Ivl::new(knot(&n.v, n.q as isize), knot(&n.v, n.nv as isize)),
        )
    }

    /// Refuses an offset's box where the base's first partials `S_u`, `S_v` (in `s`, the base
    /// at `p`) are not proved larger than a thousand times the size below which the offset
    /// surface's evaluation steps off them as a pole, or their cross product than a thousand
    /// times `EFF_ZERO` ([`Self::piece_partials`]).
    pub fn clear_of_poles(s: &Partials<Ivl>, p: V3<Ivl>) -> Result<()> {
        let size = Ivl::from(p.x.mag().max(p.y.mag()).max(p.z.mag()));
        let pole = (Ivl::from(1.0) + size) * Ivl::from(10.0 * crate::math::EFF_ZERO * 1.0e3);
        let clear = |v: V3<Ivl>| norm_lower(v).is_some_and(|l| l > pole.hi);
        // (the evaluation also steps off where `|S_u x S_v| < EFF_ZERO`)
        let (su, sv) = (s.at(1, 0), s.at(0, 1));
        let normal = V3 {
            x: su.y * sv.z - su.z * sv.y,
            y: su.z * sv.x - su.x * sv.z,
            z: su.x * sv.y - su.y * sv.x,
        };
        let flat = Ivl::from(crate::math::EFF_ZERO * 1.0e3);
        let crossing = norm_lower(normal).is_some_and(|l| l > flat.hi);
        if !(clear(su) && clear(sv) && crossing) {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "an offset's box where its base's first partials may be a pole's",
            });
        }
        Ok(())
    }

    pub fn slack(p: &Partials<Ivl>, over_u: f64, over_v: f64) -> Result<f64> {
        let (Some(su), Some(sv)) = (norm_upper(p.at(1, 0)), norm_upper(p.at(0, 1))) else {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "the surface's first partials are not enclosed",
            });
        };
        Ok((Ivl::from(su) * Ivl::from(over_u) + Ivl::from(sv) * Ivl::from(over_v)).hi)
    }
}

/// [`StackAhead`]'s bound of a piece against a net (the caller's, or a worker's copy).
pub type StackPieceOn<'p> =
    dyn Fn(&NetSurface, f64, f64, [Point2; 2]) -> Result<Option<PieceBound>> + Sync + 'p;

/// Methods of [`StackAhead`] that need more than its own crate has.
pub trait StackAheadInGeometry7: Sized {
    fn take(
        &mut self,
        k: &Kernel,
        piece: StackPiece,
        stack: &[(f64, f64, [Point2; 2], u32, f64)],
        net: &NetSurface,
        copies: &NetCopies,
        piece_on: &StackPieceOn<'_>,
    ) -> Result<Option<PieceBound>>;
}

impl StackAheadInGeometry7 for StackAhead {
    /// The bound of `piece` against `net`: worked out ahead, or by `piece_on` itself. With it,
    /// the pieces next on `stack` (top last) not worked out yet, at most [`AHEAD_MOST`].
    fn take(
        &mut self,
        k: &Kernel,
        piece: StackPiece,
        stack: &[(f64, f64, [Point2; 2], u32, f64)],
        net: &NetSurface,
        copies: &NetCopies,
        piece_on: &StackPieceOn<'_>,
    ) -> Result<Option<PieceBound>> {
        let (a, b, ends) = piece;
        if let Some(found) = self.ready.remove(&Self::key(piece)) {
            #[cfg(feature = "test-support")]
            STACK_AHEAD_TAKEN.with(|t| t.set(t.get() + 1));
            return found;
        }
        if !self.on || self.serial < AHEAD_AFTER {
            self.serial += 1;
            return piece_on(net, a, b, ends);
        }
        let mut batch = vec![piece];
        for &(x, y, e, _, _) in stack.iter().rev() {
            if batch.len() >= AHEAD_MOST {
                break;
            }
            if !self.ready.contains_key(&Self::key((x, y, e))) {
                batch.push((x, y, e));
            }
        }
        if batch.len() < 2 {
            return piece_on(net, a, b, ends);
        }
        copies.prime(net);
        // (`surface_piece` reads no kernel: the workers' counts are empty)
        let made = crate::beside::work_beside(k, batch.len(), |_, j| {
            let &(x, y, e) = batch.get(j)?;
            copies.with(|net| piece_on(net, x, y, e))
        });
        let Some(made) = made else {
            self.on = false;
            return piece_on(net, a, b, ends);
        };
        for (&p, (answer, _)) in batch.iter().zip(made) {
            if let Some(answer) = answer {
                self.ready.insert(Self::key(p), answer);
            }
        }
        self.ready
            .remove(&Self::key(piece))
            .unwrap_or_else(|| piece_on(net, a, b, ends))
    }
}

/// Not upstream (#20643, #21600): the distance from the net `net` of a cone (or cylinder)
/// `surface` to the point the cone evaluates ([`net_to_surface_bound`]), for a bound taken on
/// a net [`NetSurface::of`] gives to hold for the surface; `0` for any other surface (whose
/// net is its evaluation, or whose caller adds the net's own bound), and for an offset's net
/// ([`bisection_residual`] bounds those). `uv` is the UV curve whose box the trim's image
/// lies over ([`uv_box`]), so the seam's tear counts only where the trim reaches it; `None`
/// takes the whole net (for a caller holding no UV curve, as [`curve_piece_gap_bound`] has
/// only the two ends). `None` where a cone's is not enclosed.
///
/// # Errors
///
/// The kernel's cancelled status.
pub fn cone_net_offset(
    k: &Kernel,
    surface: &Surface,
    net: &NetSurface,
    uv: Option<&BSplineCurve>,
) -> Result<Option<f64>> {
    use crate::surface::surface::SurfaceKind;
    match surface.kind() {
        SurfaceKind::Cone(c) if net.offset.is_none() => {
            cone_residual::cone_net_residual_within(k, c, &net.net, uv.and_then(uv_box))
        }
        _ => Ok(Some(0.0)),
    }
}

/// Not upstream (#20373): an upper bound on the distance from each point of the net `net`
/// (the net [`NetSurface::of`] takes for `surface`) over its parameter box to `surface` at the
/// same parameters, for a bound taken on the net ([`plane_gap_bound`],
/// [`structured_trim_gap_bound`]) to hold for the surface: `0` for a surface that evaluates by
/// that net (a B-spline, a ball patch, a sphere, a torus, a surface of revolution or of
/// extrusion: [`Surface::evaluate`] and `as_b_spline` take the same net); for a plane, which
/// evaluates by its analytic formula `O + u s_u X + v s_v Y`, the largest distance at the
/// net's four corners, each held exactly and enclosed within a few ulps
/// ([`exact_corner_offset`]; in outward-rounded interval arithmetic where that gives none). The net bilinear
/// (degree 1 by 1, two by two points of one weight, clamped knots: [`bilinear_net`]), the
/// difference of net and plane is bilinear in `(u, v)` over the box, so each of its values is
/// a convex combination of its corner values and its length is at most the largest corner
/// length. A cone (and cylinder) evaluates its point by its STEP formula at the parameters
/// converted from its net's (#20643): the distance from its net to that point over the whole
/// net is enclosed in closed form ([`cone_residual::cone_net_residual`]: the net's distance to
/// the cone's axis and height against the formula's, the polar conversion's angle against the
/// net's, and the rounding of the evaluation). `None` for any other
/// surface, any other net of a plane, and a plane whose box is not inside its analytic domain
/// while it clamps its parameters there (the plane then not affine over the box).
/// `Err` only for a cancelled kernel (the cone's enclosure polls it per piece).
pub fn net_to_surface_bound(k: &Kernel, surface: &Surface, net: &Nurbs) -> Result<Option<f64>> {
    net_to_surface_bound_within(k, surface, net, None)
}

/// [`net_to_surface_bound`] over the net's parameters in `window` (`[[u0, u1], [v0, v1]]`,
/// the whole net where `None`): a cone's residual taken over that box only
/// ([`cone_residual::cone_net_residual_within`]), every other surface's as over the whole net
/// (#20643: a trim's image lies over the box of its UV curve, [`nurbs_uv_box`], so the seam's
/// tear of a full-turn cone counts only for a trim that reaches the seam).
pub fn net_to_surface_bound_within(
    k: &Kernel,
    surface: &Surface,
    net: &Nurbs,
    window: Option<[[f64; 2]; 2]>,
) -> Result<Option<f64>> {
    use crate::surface::surface::SurfaceKind;
    Ok(match surface.kind() {
        SurfaceKind::BSpline(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_) => Some(0.0),
        SurfaceKind::Cone(c) => return cone_residual::cone_net_residual_within(k, c, net, window),
        SurfaceKind::Plane(plane) => plane_net_to_surface_bound(plane, net),
        _ => None,
    })
}

/// Not upstream (#20373 review r4): the net's own distance to the surface the bisections
/// ([`trim_image_gap_bound_within`], [`curve_face_gap_bound_within`]) add to the bound they
/// take on `net`: [`net_to_surface_bound`] of `surface`, and for an offset (whose net is its
/// base's, moved by the offset along the net's normals) `0` where the base evaluates by that
/// net; `None` where it is not enclosed (the bisection then gives no bound): a surface or
/// net [`net_to_surface_bound`] does not bound, and an offset of a base whose net is off it
/// (the offset's normals are then the base's, not the net's, which no residual of points
/// bounds). `window` limits a cone's residual to the net's parameters in that box
/// ([`net_to_surface_bound_within`]: a trim's UV box, [`nurbs_uv_box`]); the whole net where
/// `None`.
pub fn bisection_residual(
    k: &Kernel,
    surface: &Surface,
    net: &NetSurface,
    window: Option<[[f64; 2]; 2]>,
) -> Result<Option<f64>> {
    use crate::surface::surface::SurfaceKind;
    // (#20432: an offset enclosed from its blend's definition, which the offset evaluates by
    // ([`NetSurface::of_definition_offset`]), is enclosed as the surface itself)
    if net.def.is_some() {
        return Ok(Some(0.0));
    }
    Ok(match (net.offset, surface.kind()) {
        (None, _) => return net_to_surface_bound_within(k, surface, &net.net, window),
        (Some(_), SurfaceKind::OffsetSurface(off)) => {
            let base_surface = off.base_surface();
            if matches!(base_surface.kind(), SurfaceKind::Cone(_)) {
                // (#20643 review) An offset of a cone evaluates its point (`point_with`) as the
                // cone's point plus the distance along the normal of the net's first
                // partials, and the cone's point is its formula's (`Cone::evaluate_rows`),
                // the partials its net's: the offset is off the net's offset by exactly the
                // base's distance off its net, at any distance. (The step to the formula's
                // normal where `|S_u × S_v|² < EFF_ZERO_SQ` is never reached on a box
                // [`NetSurface::partials`] bounds: it refuses one whose cross product may be
                // under `1e3 EFF_ZERO`.) Not counted here, as for every offset base: the
                // rounding of that step's normal and of its product with the distance.
                return net_to_surface_bound_within(k, base_surface, &net.net, window);
            }
            match net_to_surface_bound(k, base_surface, &net.net)? {
                Some(base) => (base == 0.0).then_some(0.0),
                None => None,
            }
        }
        (Some(_), _) => None,
    })
}

/// The exact data [`trim_image_gap_bound_within`] bounds a trim pair from: the curve's data
/// and its slack, the trim's (exactly evaluated), and the surface's net at the trim.
pub struct TrimPair {
    pub cn: NurbsCurve,
    pub c_slack: f64,
    pub wn: NurbsCurve,
    pub net: NetSurface<'static>,
    /// The digest of `net`'s net ([`net_digest`]), kept on the surface the net is read from
    /// ([`Surface::exact_net_digest`]); `None` for a kernel that keeps no memo.
    pub net_digest: Option<crate::geom::content::ContentId>,
    /// For a pair moved onto the grid ([`TrimPair::on_grid`]): the net's distance to the
    /// surface of the pair it was moved from ([`bisection_residual`]), which the moved net no
    /// longer lies on. `None` for a pair read from its surface and curves.
    pub grid_residual: Option<f64>,
}

impl TrimPair {

    /// Not upstream (#29348): this pair moved by minus its curve's first control point and
    /// rounded onto a grid of step `g`, a power of two set by `enough`
    /// ([`trim_grid_step`]), as [`bound_trim_pair`] bounds a same-parameter pair before it
    /// bisects it. The moved pair's slack is `2 g`, and its residual is `residual`, the
    /// net's distance to the surface before the move.
    ///
    /// Why a bound of the moved pair bounds this one: the moved data has this data's degrees,
    /// knots and weights, and the trim is this trim, so at each parameter both share one
    /// rational basis, non-negative with sum `1` for positive weights. A point of the moved
    /// data is then within the largest control point distance (`δc` for the curve, `δs` for
    /// the net, enclosed by [`moved_points_room`] against the translation) of this data's point
    /// moved, and the trim lies within the net's knots ([`trim_within_knots`]), so the net is
    /// evaluated by that basis and not continued past its ends. A translation keeps distances,
    /// so at every parameter `|c(t) - n(w(t))| <= |c'(t) - n'(w(t))| + δc + δs`. The curve lies
    /// within its slack of its data and the surface within `residual` of the net, so the moved
    /// pair's bisection, which adds its slack `2 g >= δc + δs + slack` and `residual`, bounds
    /// this pair's gap. This is [`moved_pair_data`]'s argument, with the move a translation.
    /// For a fitted pair the bisection bounds `|c'(t) - n'(w(ψ(t)))|` over a correspondence `ψ`
    /// it fits on the moved data; the inequality holds at `w(ψ(t))` as at `w(t)` (the trim
    /// and its basis are this pair's), and the gap as sets is at most the distance under any
    /// correspondence, so the moved pair's bound bounds this pair's gap as sets too.
    ///
    /// The grid makes the moved pair's data the same, bit for bit, for each translated copy of
    /// one pair: a translation rounds each control point by an ulp, far below `g`, so the
    /// copies' points land on the same grid points (unless one lies within that rounding of a
    /// grid line), and the moved pair's key ([`trim_bound_key`]) finds the bound an earlier
    /// copy proved. The moved pair depends only on this pair's data, so the bound is the same
    /// whether it was kept or not, and the move is made whether or not the kernel keeps a memo:
    /// the memo changes the work, never the bound.
    ///
    /// `None` for a moved pair, an offset's net or a cone apex's, a trim not within the net's
    /// knots, an `enough` that sets no step, and data whose move is not finite or rounds by
    /// more than `2 g` with the slack.
    pub fn on_grid(&self, enough: f64, residual: f64) -> Option<Self> {
        if self.grid_residual.is_some()
            || self.net.offset.is_some()
            || self.net.ends.apex.is_some()
            || !trim_within_knots(&self.wn, &self.net.net)
        {
            return None;
        }
        let g = trim_grid_step(enough)?;
        let &[x, y, z, w] = self.cn.pw.get(..4)? else {
            return None;
        };
        if !(w.is_finite() && w > 0.0) {
            return None;
        }
        let origin = [x / w, y / w, z / w];
        let onto = |pw: &[f64]| -> Option<Vec<f64>> {
            let mut out = Vec::new();
            out.try_reserve_exact(pw.len()).ok()?;
            for q in pw.chunks_exact(4) {
                let &[x, y, z, w] = q else {
                    return None;
                };
                if !(w.is_finite() && w > 0.0) {
                    return None;
                }
                for (c, o) in [x, y, z].into_iter().zip(origin) {
                    // (`g` is a power of two, so dividing and multiplying by it is exact; the
                    // product by a weight other than `1` rounds, and `moved_points_room`
                    // below counts it with the rest)
                    let moved = ((c / w - o) / g).round() * g * w;
                    if !moved.is_finite() {
                        return None;
                    }
                    out.push(moved);
                }
                out.push(w);
            }
            (out.len() == pw.len()).then_some(out)
        };
        let cn = NurbsCurve {
            pw: onto(&self.cn.pw)?,
            ..self.cn.clone()
        };
        let net = Nurbs {
            pw: onto(&self.net.net.pw)?,
            ..self.net.net.clone()
        };
        let [ox, oy, oz] = origin;
        let m = [
            [1.0, 0.0, 0.0, -ox],
            [0.0, 1.0, 0.0, -oy],
            [0.0, 0.0, 1.0, -oz],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let points = net.nu.checked_mul(net.nv)?;
        let dc = moved_points_room(&self.cn.pw, &cn.pw, self.cn.n, m)?;
        let ds = moved_points_room(&self.net.net.pw, &net.pw, points, m)?;
        let slack = 2.0 * g;
        let room = Ivl::from(dc) + Ivl::from(ds) + Ivl::from(self.c_slack);
        // (a NaN room is not within the slack either)
        if room
            .hi
            .partial_cmp(&slack)
            .is_none_or(std::cmp::Ordering::is_gt)
        {
            return None;
        }
        let far_from_origin = is_far_from_origin(&net);
        let net_digest = Some(net_digest(&net));
        Some(Self {
            cn,
            c_slack: slack,
            wn: self.wn.clone(),
            net: NetSurface {
                net,
                ends: self.net.ends,
                offset: None,
                far_from_origin,
                memo: Box::default(),
                def: None,
            },
            net_digest,
            grid_residual: Some(residual),
        })
    }
}

/// The surface and curve of a pair moved onto the grid ([`TrimPair::on_grid`]): its net and
/// its curve data as a B-spline surface and curve, for the correspondence a fitted pair's
/// bisection takes ([`reparametrisation`]); `None` where the data make none.
pub fn grid_geometry(pair: &TrimPair) -> Option<(Surface, Curve)> {
    use crate::nurbs::b_spline_surface::BSplineSurface;
    use crate::nurbs::crv_basic::Curve as NurbCurve;
    use crate::nurbs::math::CPoint;
    use crate::nurbs::srf_basic::Surface as NurbSurface;
    let point = |q: &[f64]| match *q {
        [x, y, z, w] => Some(CPoint::new(x, y, z, w)),
        _ => None,
    };
    let net = &pair.net.net;
    let mut rows = Vec::new();
    for i in 0..net.nu {
        let mut row = Vec::new();
        for j in 0..net.nv {
            let at = i.checked_mul(net.nv)?.checked_add(j)?.checked_mul(4)?;
            row.push(point(net.pw.get(at..at.checked_add(4)?)?)?);
        }
        rows.push(row);
    }
    let surface = NurbSurface::new(rows, net.p, net.q, net.u.clone(), net.v.clone()).ok()?;
    let cn = &pair.cn;
    let points = cn
        .pw
        .chunks_exact(4)
        .map(point)
        .collect::<Option<Vec<_>>>()?;
    let curve = NurbCurve::new(points, cn.p, cn.u.clone()).ok()?;
    Some((
        Surface::from(BSplineSurface::from_nurb(surface, false)),
        Curve::from(BSplineCurve::from_nurb(curve, 3, false)),
    ))
}

/// Not upstream (#22273): [`row_piece_trim_gap_bound`] of a pair at equal parameters, with the
/// curve's slack and the net's distance to the surface added as [`structured_pair_bound`] adds
/// them; `Ok(None)` where it does not apply or is not finite, and for an offset surface's
/// pair.
///
/// # Errors
///
/// The kernel's cancelled status.
pub fn row_piece_pair_bound(
    k: &Kernel,
    to_surface: f64,
    cn: &NurbsCurve,
    c_slack: f64,
    wn: &NurbsCurve,
    net: &NetSurface,
    range: [f64; 2],
) -> Result<Option<f64>> {
    // (an offset's net is its base's, not the surface: no structured bound)
    if net.offset.is_some() {
        return Ok(None);
    }
    let Some(g) = row_piece_trim_gap_bound(k, cn, wn, &net.net, range)? else {
        return Ok(None);
    };
    Ok(net_bound_on_surface(g, c_slack, to_surface))
}

/// Certified gap bound `sup_{t in range} |C(t) - S(W(t))|` for an analytic `surface`
/// ([`SurfaceKind::Plane`] with affine `C`, `W`, or [`SurfaceKind::Cone`] along a constant-sweep
/// end-snap ruling with affine `C`, `W`), without building a [`NetSurface`] or [`TrimPair`].
pub fn analytic_affine_trim_gap_bound(
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    target: f64,
) -> Option<f64> {
    use crate::surface::surface::SurfaceKind;
    match surface.kind() {
        SurfaceKind::Plane(_) => {
            let c = affine_curve_endpoints(curve, range, false)?;
            let w = affine_curve_endpoints(uv, range, true)?;
            plane_affine_gap_from_endpoints(surface, c, w, target)
        }
        SurfaceKind::Cone(_) => {
            let c = affine_curve_endpoints(curve, range, false)?;
            let w = affine_curve_endpoints(uv, range, true)?;
            cone_residual::cone_ruling_affine_gap_from_endpoints(surface, c, w)
        }
        _ => None,
    }
}

/// Not upstream (#18166): the bound `first` of a curve against a surface (`None` where it is
/// not enclosed), tightened where it is above `enough` (or not enclosed) and the curve lies
/// far from the origin for its size ([`recentre`]): `run` bounds the same pair with both moved
/// by `-T`, `T` the middle of the curve's control points, and the smaller bound is kept.
///
/// Far from the origin the interval enclosures widen with the coordinates themselves, not
/// with the geometry: a rational curve's derivative `(A' - w' C) / w` encloses `A'` and
/// `w' C` apart, each as wide as the coordinate `C` is large, so the second-order term of a
/// piece stops shrinking with it, and the bisection runs out of pieces with the bound held
/// there (`primitive.api_primitives` gen0353: an ellipse at `z = 4.5e8`, 1.2e-7 from its
/// faces by samples, bounded at 4.76e4; gen0748: lines at 6e9, 9.5e-7 by samples, bounded
/// at 1.2e-4). A translation keeps every distance, so it only moves the coordinates the
/// enclosures widen with.
///
/// The moved data are rounded ([`translated_pw`]): each control point lands within its
/// slack of the exact moved point, so each moved NURBS (positive weights: its points are
/// convex combinations of the control points) is within its largest slack of the exact
/// moved curve or surface, and the bound of the moved pair plus both slacks bounds the
/// distance of the given pair. `run` is given `enough` less those slacks; a moved bound that
/// is not finite, or past `over`, keeps `first`.
///
/// # Errors
///
/// Those of `run`.
pub fn recentred_retry(
    first: Option<f64>,
    [enough, over]: [f64; 2],
    cn: &NurbsCurve,
    net: &NetSurface,
    run: impl FnOnce(&NurbsCurve, &NetSurface, f64) -> Result<Option<f64>>,
) -> Result<Option<f64>> {
    if first.is_some_and(|g| g <= enough) {
        return Ok(first);
    }
    let Some(t) = recentre(cn) else {
        return Ok(first);
    };
    let (Some((moved_curve, curve_slack)), Some((moved_net, net_slack))) =
        (translated_curve(cn, t), net.translated(t))
    else {
        return Ok(first);
    };
    let slack = (Ivl::from(curve_slack) + Ivl::from(net_slack)).hi;
    let moved_enough = (Ivl::from(enough) - Ivl::from(slack)).lo;
    let Some(moved) = run(&moved_curve, &moved_net, moved_enough)? else {
        return Ok(first);
    };
    let moved = (Ivl::from(moved) + Ivl::from(slack)).hi;
    if !(moved.is_finite() && moved <= over) {
        return Ok(first);
    }
    Ok(Some(first.map_or(moved, |g| g.min(moved))))
}
