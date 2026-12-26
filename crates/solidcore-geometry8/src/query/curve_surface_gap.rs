// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A proved bound on how far a curve lies from a face's surface, over the whole curve (not
//! upstream, tangency-labs/solidcraft#16508): what a construction that fits a surface to its
//! input curves records as its edges' tolerance, so the B-rep states its real construction
//! error (a sampled distance is a lower estimate of the largest one,
//! `docs/validity-and-tolerances.md` section 8).
//!
//! The curve `C(t)` is a B-spline, the surface `S` a NURBS net, and `W(t)` a B-spline of
//! parameters `(u, v, 0)` on that net, a correspondence chosen only to be close to the nearest
//! point (it is built through the nearest points of the curve's own samples). Whatever `W` is,
//! `dist(C(t), S) <= |g(t)|` for `g = C - S(W)`, because `S(W(t))` is a point of `S`. On a
//! piece `[a, b]` of the curve, `g` is within `h^2 / 8 * sup |g''|` of the chord between its two
//! end values (`h = b - a`), so
//!
//! `max over [a, b] of dist(C, S) <= max(|g(a)|, |g(b)|) + h^2 / 8 * sup |g''|`.
//!
//! The end values and `sup |g''|` are enclosed in outward-rounded interval arithmetic: the
//! curve's and `W`'s derivatives over the piece ([`curve_derivs_over`]), the surface's partials
//! over the box `W` sweeps there (`NetSurface::partials`, which cuts the box at the knot lines
//! it crosses, each part on its own polynomial piece, and refuses one crossed where the surface
//! is not continuous enough for the order asked). Because
//! `C` and `S(W)` nearly coincide, `g''` is small and the second term shrinks with the fourth
//! power of the piece, so the pieces are bisected until it no longer matters. A piece whose box
//! crosses a knot line the surface is only C^0 across (a patch corner the curve ends on) has no
//! second derivative to bound; there `g` is Lipschitz, and the piece is bounded by its larger
//! end value plus `h * sup |g'|` over the one-sided partials, bisected the same way.
//!
//! A surface that is not a NURBS net (or an analytic surface's exact net), a net whose
//! parameters are not the surface's, a box past the net's end where the surface does not
//! continue, and a piece the bisection cannot close all give `None`: the gap is then not
//! enclosed.
pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry6::query::curve_surface_gap::*;
pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::*;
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
pub mod polynomial_pieces;

/// Methods of [`NetSurface`] that need more than its own crate has.
pub trait NetSurfaceInGeometry8<'d>: Sized {
    fn of(k: &Kernel, surface: &Surface, probe: &[Point2]) -> Result<Option<Self>>;
    fn of_exact(
        k: &Kernel,
        surface: &Surface,
        probe: &[Point2],
    ) -> Result<Option<Self>>;
    fn of_definition_offset(
        k: &'d Kernel,
        surface: &'d Surface,
        probe: &[Point2],
    ) -> Result<Option<Self>>;
    #[allow(clippy::too_many_arguments)]
    fn definition_offset_partials(
        &self,
        def: &DefinitionBase<'_>,
        ku: usize,
        kv: usize,
        a0: f64,
        a1: f64,
        b0: f64,
        b1: f64,
        lk: usize,
    ) -> Result<(Partials<Ivl>, Partials<Ivl>)>;
    fn probed(self, k: &Kernel, surface: &Surface, probe: &[Point2]) -> Result<Option<Self>>;
    fn point(&self, uv: Point2) -> Option<crate::math::Vec3>;
    #[allow(clippy::too_many_arguments)]
    fn piece_partials(
        &self,
        ku: usize,
        kv: usize,
        a0: f64,
        a1: f64,
        b0: f64,
        b1: f64,
        lk: usize,
        centre: bool,
        about: Option<[f64; 3]>,
    ) -> Result<Partials<Ivl>>;
    fn partials(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
    ) -> Result<(Partials<Ivl>, f64)>;
    fn partials_about(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
        about: [f64; 3],
    ) -> Result<(Partials<Ivl>, f64)>;
    fn partials_with(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
        centre: bool,
    ) -> Result<(Partials<Ivl>, f64)>;
    fn partials_along_line(&self, w: &[V3<Ivl>], centre: bool) -> Result<(Partials<Ivl>, f64)>;
    fn partials_across(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
        centre: bool,
        along: bool,
        about: Option<[f64; 3]>,
    ) -> Result<(Partials<Ivl>, f64)>;
    fn net_jump(
        &self,
        kept: [usize; 2],
        kt: usize,
        across_u: bool,
        a: [f64; 4],
    ) -> Result<Option<f64>>;
    fn continuous_jump(
        &self,
        kept: [usize; 2],
        kt: usize,
        across_u: bool,
        a: [f64; 4],
        centre: bool,
    ) -> Result<Option<f64>>;
}

impl<'d> NetSurfaceInGeometry8<'d> for NetSurface<'d> {
    /// The net of `surface`, or `None` when it has none (an offset, a step surface, a surface
    /// in a volume, a curve-bounded one) or its net's parameters are not the surface's: the
    /// net and the surface must give one point at the parameters `probe`.
    ///
    /// The bounds built on it take the net as the surface. That holds by construction for
    /// the kinds [`as_b_spline`] returns whose evaluation is their own net (a B-spline
    /// surface, and the analytic kinds through their exact base B-spline); the probe checks
    /// the agreement only at `probe` (to `1e-9` relative), so it catches a parameterisation
    /// mismatch but is no proof of agreement between the probes. A procedural blend's net
    /// only approximates its definition, by which it evaluates: not exact by construction
    /// (`query::seam_bound` refuses it). A cone (or cylinder) evaluates by its formula, not
    /// its net: the plane, structured-trim and bisection bounds count the distance between
    /// the two over the net's box ([`net_to_surface_bound`]), so its net is not continued past
    /// its ends, and so do [`curve_face_gap_bound`], the kept-trim cover's
    /// `trim_distance_bound`, [`curve_uv_gap_bound`], [`curve_uv_gap_lower_bound`] and
    /// [`curve_piece_gap_bound`] ([`cone_net_offset`]).
    fn of(k: &Kernel, surface: &Surface, probe: &[Point2]) -> Result<Option<Self>> {
        let Some(bs) = as_b_spline(k, surface)? else {
            return Ok(None);
        };
        let Ok(net) = Nurbs::of(&bs) else {
            return Ok(None);
        };
        // A cone's (or cylinder's) net is bounded against the cone only over its own box
        // (`cone_residual`): a box run past its end is refused, not continued.
        let ends = EndContinuation::of(surface);
        let cone = matches!(
            surface.kind(),
            crate::surface::surface::SurfaceKind::Cone(_)
        );
        let ends = if cone || ends.apex.is_some() {
            EndContinuation::default()
        } else {
            ends
        };
        let far_from_origin = is_far_from_origin(&net);
        Self {
            net,
            ends,
            offset: None,
            far_from_origin,
            memo: Box::default(),
            def: None,
        }
        .probed(k, surface, probe)
    }

    /// Not upstream (#18219): [`Self::of`] for a surface with an exact net
    /// ([`exact_nurbs_surface`]), and for an offset surface of such a surface by a distance
    /// `d`: the net of its base with the offset `Q = S + d (S_u x S_v) / |S_u x S_v|`, as the
    /// offset surface evaluates (`EvaluatePlainOrSimple`), its partials enclosed from the
    /// base's ([`offset_and_base_partials_over_piece`]). `None` for any other surface, and for
    /// an offset that may evaluate otherwise than by that formula: one whose base is an offset
    /// itself or a surface without an exact net, one that extends its base past the base's
    /// domain or holds an extension of it (there the surface is the extension's offset, not
    /// the net's continued), or one whose net and evaluation disagree at `probe`. Where the
    /// base's first partials are too small for the evaluation to take them as they are (a
    /// pole it steps off), [`Self::partials`] refuses the box.
    ///
    /// The offset continues past its net's ends in no direction: a box past them is bounded
    /// with the slack of the offset's first partials ([`Self::partials`]).
    fn of_exact(
        k: &Kernel,
        surface: &Surface,
        probe: &[Point2],
    ) -> Result<Option<Self>> {
        use crate::surface::surface::exact_pieces::exact_nurbs_surface;
        use crate::surface::surface::SurfaceKind;

        let SurfaceKind::OffsetSurface(off) = surface.kind() else {
            if exact_nurbs_surface(k, surface)?.is_none() {
                return Ok(None);
            }
            return Self::of(k, surface, probe);
        };
        let base = off.base_surface();
        if matches!(base.kind(), SurfaceKind::OffsetSurface(_))
            || off.allow_extension()
            || off.with_extended_base_surface(|e| e.is_some())
        {
            return Ok(None);
        }
        let d = off.offset_distance();
        if !d.is_finite() {
            return Ok(None);
        }
        let Some(bs) = exact_nurbs_surface(k, base)? else {
            return Ok(None);
        };
        let Ok(net) = Nurbs::of(&bs) else {
            return Ok(None);
        };
        let far_from_origin = is_far_from_origin(&net);
        Self {
            net,
            ends: EndContinuation::default(),
            offset: Some(Ivl::from(d)),
            far_from_origin,
            memo: Box::default(),
            def: None,
        }
        .probed(k, surface, probe)
    }

    /// Not upstream (#20432): the offset `Q = S + d (S_u x S_v) / |S_u x S_v|` of a blend `S`
    /// that evaluates by its definition, for the bisection of [`curve_surface_gap_bound_within`]:
    /// a chamfer's chord or a ball's circle between NURBS faces
    /// ([`crate::blend::fillet_section::definition_box::definition_enclosable_chord_or_arc`]).
    /// [`Self::of_exact`] refuses such an offset, its base having no exact net: the blend's net
    /// only approximates its definition, by a bound on positions that says nothing of its
    /// normals, which the offset's points move with. Here the base's partials are the
    /// definition's own, enclosed over each box
    /// ([`crate::blend::fillet_section::definition_box::definition_partials_naive`]), so the
    /// enclosure is of the surface the offset evaluates. `None` for any other surface, for an
    /// offset that may evaluate otherwise than by that formula (as [`Self::of_exact`]), for a
    /// blend whose net answers its evaluations on `k` (a [`crate::surface::procedural_blend::NetScope`]
    /// at or past its bound: the surface is then the net's offset, not the definition's), and
    /// where the net and the surface disagree at `probe`.
    ///
    /// The definition is enclosed only inside its blend's net's domain, never continued past it,
    /// and to the first order across the boxes a bound takes ([`Self::partials`]).
    fn of_definition_offset(
        k: &'d Kernel,
        surface: &'d Surface,
        probe: &[Point2],
    ) -> Result<Option<Self>> {
        use crate::blend::fillet_section::definition_box::{
            definition_enclosable_chord_or_arc, gn_chord_or_arc_face_of,
        };
        use crate::surface::surface::SurfaceKind;

        let SurfaceKind::OffsetSurface(off) = surface.kind() else {
            return Ok(None);
        };
        let base = off.base_surface();
        let SurfaceKind::ProceduralBlend(blend) = base.kind() else {
            return Ok(None);
        };
        if off.allow_extension()
            || off.with_extended_base_surface(|e| e.is_some())
            || blend.net_answers(k)
            || !definition_enclosable_chord_or_arc(base)
        {
            return Ok(None);
        }
        let d = off.offset_distance();
        if !d.is_finite() || d == 0.0 {
            return Ok(None);
        }
        let face = match gn_chord_or_arc_face_of(k, base) {
            Ok(face) => face,
            Err(e) if e.is_cancelled() => return Err(e),
            Err(_) => return Ok(None),
        };
        let Ok(net) = Nurbs::of(blend.net()) else {
            return Ok(None);
        };
        let far_from_origin = is_far_from_origin(&net);
        Self {
            net,
            ends: EndContinuation::default(),
            offset: Some(Ivl::from(d)),
            far_from_origin,
            memo: Box::default(),
            def: Some(Box::new(DefinitionBase {
                k,
                face: RefCell::new(face),
            })),
        }
        .probed(k, surface, probe)
    }

    /// The offset's partials up to order `lk` over the box `[a0, a1] x [b0, b1]` from the
    /// definition's up to `lk + 1` ([`offset_of_base`]), with the base's, as
    /// [`offset_and_base_partials_over_piece`] gives a net's; `(ku, kv)` the blend's net's piece
    /// whose middle station seeds the definition's feet. Any failure but a cancellation is a
    /// refusal of the box (`Unsupported`), which a bisection takes as a box to cut, never as a
    /// failure of the bound's caller.
    #[allow(clippy::too_many_arguments)]
    fn definition_offset_partials(
        &self,
        def: &DefinitionBase<'_>,
        ku: usize,
        kv: usize,
        a0: f64,
        a1: f64,
        b0: f64,
        b1: f64,
        lk: usize,
    ) -> Result<(Partials<Ivl>, Partials<Ivl>)> {
        use crate::blend::fillet_section::definition_box::definition_partials_naive;
        use crate::blend::fillet_section::offset_box::offset_of_base;
        let refused = || SolidError::Unsupported {
            operation: OP,
            reason: "an offset's box its blend's definition does not enclose",
        };
        let Some(d) = self.offset else {
            return Err(refused());
        };
        let Ok(mut face) = def.face.try_borrow_mut() else {
            return Err(refused());
        };
        let b = match definition_partials_naive(
            def.k,
            &mut face,
            &self.net,
            ku,
            kv,
            a0,
            a1,
            b0,
            b1,
            lk + 1,
        ) {
            Ok(b) => b,
            Err(e) if e.is_cancelled() => return Err(e),
            Err(_) => return Err(refused()),
        };
        Ok((offset_of_base(&b, d, lk), b))
    }

    /// `self` where its point and `surface`'s agree at every parameter of `probe` (to `1e-9`
    /// relative), else `None` ([`Self::of`]).
    fn probed(self, k: &Kernel, surface: &Surface, probe: &[Point2]) -> Result<Option<Self>> {
        let me = self;
        for &uv in probe {
            let Some(on_net) = me.point(uv) else {
                return Ok(None);
            };
            let flags = crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags {
                u_side: crate::nurbs::knots::Side::Left,
                v_side: crate::nurbs::knots::Side::Left,
                only_upper_half: true,
                non_zero_tangents: true,
            };
            let Some(on_surface) = crate::error::ignored(surface.evaluate(k, uv, 0, 0, flags))?
                .and_then(|d| d.into_iter().next().and_then(|row| row.into_iter().next()))
            else {
                return Ok(None);
            };
            let scale = 1.0 + on_surface.x.abs() + on_surface.y.abs() + on_surface.z.abs();
            if on_net.distance(on_surface) > 1.0e-9 * scale {
                return Ok(None);
            }
        }
        Ok(Some(me))
    }

    /// The net's point at `uv` (double arithmetic, a sanity probe only); an offset's, the
    /// middle of its enclosure there.
    fn point(&self, uv: Point2) -> Option<crate::math::Vec3> {
        let n = &self.net;
        let ku = span(&n.u, n.p, n.nu, uv.x);
        let kv = span(&n.v, n.q, n.nv, uv.y);
        let v = match self.offset {
            None => nurbs_partials(n, ku, kv, uv.x, uv.y, 0).at(0, 0),
            Some(d) => {
                let (q, _) = match &self.def {
                    Some(def) => self
                        .definition_offset_partials(def, ku, kv, uv.x, uv.x, uv.y, uv.y, 0)
                        .ok()?,
                    None => {
                        offset_and_base_partials_over_piece(n, d, ku, kv, uv.x, uv.x, uv.y, uv.y, 0)
                            .ok()?
                    }
                };
                let q = q.at(0, 0);
                V3 {
                    x: 0.5 * (q.x.lo + q.x.hi),
                    y: 0.5 * (q.y.lo + q.y.hi),
                    z: 0.5 * (q.z.lo + q.z.hi),
                }
            }
        };
        let v = crate::math::Vec3::new(v.x, v.y, v.z);
        (v.x.is_finite() && v.y.is_finite() && v.z.is_finite()).then_some(v)
    }

    /// The partials up to order `lk` of the surface on the polynomial piece `(ku, kv)` of the
    /// net over `[a0, a1] x [b0, b1]`: the net's, or an offset's from the net's
    /// ([`offset_and_base_partials_over_piece`]). An offset's box is refused where a first
    /// partial of the net is not proved larger than a thousand times the size below which
    /// the offset surface's evaluation steps off it as a pole (`10 EFF_ZERO (1 + |S|)`,
    /// `EvaluatePlainOrSimple`) and evaluates otherwise than by the offset's formula: the
    /// margin covers that evaluation's own rounding of the partial, which is relative to the
    /// net's size, many orders below it.
    #[allow(clippy::too_many_arguments)]
    fn piece_partials(
        &self,
        ku: usize,
        kv: usize,
        a0: f64,
        a1: f64,
        b0: f64,
        b1: f64,
        lk: usize,
        centre: bool,
        about: Option<[f64; 3]>,
    ) -> Result<Partials<Ivl>> {
        let n = &self.net;
        let shift = if let Some(o) = about {
            Shift::ControlAbout(o)
        } else if centre && !(a0 == a1 && b0 == b1) {
            Shift::Middle
        } else {
            Shift::None
        };
        // (an offset of exactly zero is its base, and evaluates as it, with no step-off)
        let Some(d) = self.offset.filter(|d| !(d.lo == 0.0 && d.hi == 0.0)) else {
            return partials_over_piece_memo(
                n,
                ku,
                kv,
                a0,
                a1,
                b0,
                b1,
                lk,
                None,
                shift,
                Some(&*self.memo),
            );
        };
        if let Some(def) = &self.def {
            // (the definition's partials are of `S` itself, not of `S - about`: the point is
            // moved after, and the pole test reads it as it is)
            let (mut q, s) = self.definition_offset_partials(def, ku, kv, a0, a1, b0, b1, lk)?;
            Self::clear_of_poles(&s, s.at(0, 0))?;
            if let Some(o) = about {
                let p = q.at(0, 0);
                q.set(
                    0,
                    0,
                    V3 {
                        x: p.x - Ivl::from(o[0]),
                        y: p.y - Ivl::from(o[1]),
                        z: p.z - Ivl::from(o[2]),
                    },
                );
            }
            return Ok(q);
        }
        let (q, s) =
            offset_and_base_partials_over_piece_shifted(n, d, ku, kv, a0, a1, b0, b1, lk, shift)?;
        let p = match about {
            Some(o) => {
                let rel = s.at(0, 0);
                V3 {
                    x: rel.x + Ivl::from(o[0]),
                    y: rel.y + Ivl::from(o[1]),
                    z: rel.z + Ivl::from(o[2]),
                }
            }
            None => s.at(0, 0),
        };
        Self::clear_of_poles(&s, p)?;
        Ok(q)
    }

    /// The surface's partials up to order `lk` over the box `w[0]` sweeps, with the slack the
    /// box's overshoot past the net needs (zero for a box inside it).
    ///
    /// The surface in the box is the net's polynomial pieces, the end span's polynomial
    /// continued past an end of the net: a surface that is a line in that direction continues
    /// (a plane, a cylinder's generator), and it is then the surface itself. Elsewhere only
    /// rounding overshoots a net's end (a seam on the face's boundary, its parameters a ulp
    /// out): the continued polynomial `S~` differs from the surface at the clamped point by at
    /// most the first partials' size times the overshoot, which is the slack, added to the
    /// bound: `dist(C, S) <= |C - S~(W)| + |S~(W) - S(clamp W)|`.
    fn partials(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
    ) -> Result<(Partials<Ivl>, f64)> {
        self.partials_with(w, lk, continuity, false)
    }

    /// [`NetSurface::partials`] of `S − about`, shifting the net's control points before
    /// summing the basis products so a point enclosure far from the origin does not incur
    /// `O(|P| * eps)` rounding bloat.
    fn partials_about(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
        about: [f64; 3],
    ) -> Result<(Partials<Ivl>, f64)> {
        self.partials_across(w, lk, continuity, false, false, Some(about))
    }

    fn partials_with(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
        centre: bool,
    ) -> Result<(Partials<Ivl>, f64)> {
        self.partials_across(w, lk, continuity, centre, false, None)
    }

    /// [`NetSurface::partials`] to the second order of a plain net (not an offset) over a
    /// box that crosses one knot line below `C^1` by a sliver: on the other side's
    /// polynomial `S~` continued over the sliver, as an offset's box across such a line is
    /// enclosed ([`past_one_low_line`]), with twice the net's jump `sup |S - S~|` there in
    /// the slack. The net is continuous across the line, so `S - S~` is zero on it and at
    /// most the sliver's width times the two sides' first partials' difference off it
    /// ([`NetSurface::continuous_jump`]): however long the box runs along the line, the
    /// slack is of the size of the sliver.
    ///
    /// A trim along a face's boundary that is a join of its net (the line where a shell
    /// extended a round's net past its end, tangency-labs/solidcraft#25065) crosses the
    /// join by rounding in every piece of its bound's bisection. [`NetSurface::partials`]
    /// refuses such a box at the second order, and the first-order bound its callers then
    /// take (`h sup |g'|`, the two sides' partials hulled) closes a piece only once it is
    /// short enough for the hull's width: 26,430 pieces for one trim 7.6e-7 from its edge
    /// at a tolerance of 4e-5.
    ///
    /// # Errors
    ///
    /// `Unsupported` for an offset (its own boxes take this path already), and those of
    /// [`NetSurface::partials`] for every other box.
    fn partials_along_line(&self, w: &[V3<Ivl>], centre: bool) -> Result<(Partials<Ivl>, f64)> {
        if self.offset.is_some() {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "an offset's box across a knot line is enclosed as it stands",
            });
        }
        self.partials_across(w, 2, 1, centre, true, None)
    }

    /// [`NetSurface::partials`]; with `along`, a plain net's box may cross one knot line
    /// below the continuity asked for by a sliver ([`NetSurface::partials_along_line`]).
    fn partials_across(
        &self,
        w: &[V3<Ivl>],
        lk: usize,
        continuity: usize,
        centre: bool,
        along: bool,
        about: Option<[f64; 3]>,
    ) -> Result<(Partials<Ivl>, f64)> {
        let refused = |reason| SolidError::Unsupported {
            operation: OP,
            reason,
        };
        let Some(w0) = w.first() else {
            return Err(refused("no parameter box"));
        };
        let n = &self.net;
        // (an offset is one order less continuous than its net: its partials up to an order
        // need the net's one higher. Point values (`lk` 0) need none: the hull of each
        // piece's values encloses the surface's however its pieces meet)
        let lift = usize::from(self.offset.is_some() && lk >= 1);
        // (#20432) An offset of a blend's definition is enclosed from the definition over each
        // part: the blend's net's knot lines are not the surface's and cut the box only into
        // parts. The definition is as smooth as its faces and its leader, so a bound that
        // needs the surface C^1 across the box (the second-order term) is refused for it, and
        // the first-order (Lipschitz) form needs the offset continuous, so its base C^1:
        // the faces' knot lines are refused below C^2 by the definition's enclosure itself
        // (`FEET_BOX_CONTINUITY`, for the base's second partials), and the leader's here
        // below C^2, the definition being one order less smooth in `s` than its leader.
        if let Some(def) = &self.def {
            if lk >= 1 && continuity >= 1 {
                return Err(refused(
                    "a definition's box takes only the first-order bound",
                ));
            }
            if lk >= 1 {
                let Ok(face) = def.face.try_borrow() else {
                    return Err(refused("a definition's face in use"));
                };
                let smooth = crate::blend::fillet_section::definition_box::leader_continuous_over(
                    &face,
                    n,
                    [w0.x.lo, w0.x.hi, w0.y.lo, w0.y.hi],
                    2,
                )
                .unwrap_or(false);
                if !smooth {
                    return Err(refused(
                        "a definition's box across its leader's knot below C^2",
                    ));
                }
            }
        }
        let by_definition = self.def.is_some();
        let dir = |knots: &[f64],
                   p: usize,
                   count: usize,
                   lo: f64,
                   hi: f64,
                   continues: bool|
         -> Result<KnotSamples> {
            let (d0, d1) = (knot(knots, p as isize), knot(knots, count as isize));
            if !(lo <= hi && lo.is_finite() && hi.is_finite()) {
                return Err(refused("an unordered parameter box"));
            }
            let slack_range = 0.05 * (d1 - d0).abs();
            let over = (d0 - lo).max(hi - d1).max(0.0);
            let continues = continues && p == 1;
            if over > 0.0 && !continues && over > slack_range {
                return Err(refused("a box past the net's end"));
            }
            let mut out = Vec::new();
            // (a part past an end runs on to the end, so the way back to the clamped point is
            // inside the box the first partials are enclosed over)
            if lo < d0 {
                out.push((lo, d0, span(knots, p, count, d0)));
            }
            let (a, b) = (lo.max(d0), hi.min(d1));
            let mut line_over = 0.0_f64;
            let mut past = None;
            let need = if by_definition { 0 } else { continuity + lift };
            if a <= b {
                match knot_cuts(knots, p, count, a, b, need) {
                    Ok(cuts) => out.extend(cuts),
                    // (an offset's net's joins below the continuity asked for are the
                    // extension's, which a trim along the face's boundary crosses by
                    // rounding; a plain net's box is refused, and its caller takes a lower
                    // order, unless it asks for the box along the line, `along`)
                    Err(e) if lift > 0 || along => {
                        let (cuts, sliver, lower) =
                            past_one_low_line(knots, p, count, a, b, need, slack_range).ok_or(e)?;
                        // (a part past the net's end next to the short part would continue
                        // the short side's polynomial while the short part continues the
                        // kept side's: the continued surface would jump at the end)
                        if (lower && lo < d0) || (!lower && hi > d1) {
                            return Err(refused(
                                "a part past a knot line next to a part past the net's end",
                            ));
                        }
                        // the short part, on the span the surface truly has there
                        let short = if lower { cuts.first() } else { cuts.last() }
                            .map(|c| (c.0, c.1, span(knots, p, count, c.0)));
                        past = Some(short.ok_or_else(|| refused("no part past a knot line"))?);
                        out.extend(cuts);
                        line_over = sliver;
                    }
                    Err(e) => return Err(e),
                }
            }
            // An offset's box ending on an inner knot line (`knot_cuts` cuts only at lines
            // strictly inside it): the surface's value at that end is the next span's (the
            // evaluator takes the span a knot starts), which differs from the last part's
            // where the base is not C^1 there (#20544 review). Point values (`lk` 0) take the
            // end on the next span into the hull. With partials, the box is the last part's
            // polynomial `S~` up to the end, and the end itself a part past the line of width
            // zero: its jump `|S - S~|` there is added to the slack as for one
            // (`past_one_low_line`), where the line is below the continuity asked for.
            // (A box's lower end on a knot line is already the next span's: its part starts
            // there.)
            if self.offset.is_some()
                && !by_definition
                && a < b
                && b == hi
                && hi < d1
                && knots.contains(&hi)
            {
                let next = span(knots, p, count, hi);
                if let Some(&(_, _, last)) = out.last().filter(|c| c.2 != next) {
                    if lift == 0 {
                        out.push((hi, hi, next));
                    } else if below_continuity(knots, p, hi, need) {
                        if past.is_some() {
                            return Err(refused(
                                "a box past a knot line and ending on another below its continuity",
                            ));
                        }
                        out.push((hi, hi, last));
                        past = Some((hi, hi, next));
                    }
                }
            }
            if hi > d1 {
                out.push((d1, hi, span(knots, p, count, d1)));
            }
            Ok((
                out,
                (if continues { 0.0 } else { over }).max(line_over),
                past,
            ))
        };
        let (us, over_u, past_u) = dir(&n.u, n.p, n.nu, w0.x.lo, w0.x.hi, self.ends.u)?;
        let (vs, over_v, past_v) = dir(&n.v, n.q, n.nv, w0.y.lo, w0.y.hi, self.ends.v)?;
        if past_u.is_some() && past_v.is_some() {
            return Err(refused("a box past knot lines in both directions"));
        }
        // (a definition is not continued past its blend's net, and has no parts past a line)
        if by_definition && (over_u > 0.0 || over_v > 0.0 || past_u.is_some() || past_v.is_some()) {
            return Err(refused("a definition's box past its net's end"));
        }
        let mut out: Option<Partials<Ivl>> = None;
        for &(a0, a1, ku) in &us {
            for &(b0, b1, kv) in &vs {
                let p = self.piece_partials(ku, kv, a0, a1, b0, b1, lk, centre, about)?;
                out = Some(match out {
                    None => p,
                    Some(h) => partials_hull(h, &p, lk),
                });
            }
        }
        let Some(out) = out else {
            return Err(refused("no piece encloses the box"));
        };
        // (the point values of an end are of the continued polynomial itself; only a span's
        // bound needs the slack, and it has the first partials)
        let mut slack = 0.0_f64;
        if lk >= 1 && (over_u > 0.0 || over_v > 0.0) {
            slack = Self::slack(&out, over_u, over_v)?;
        }
        // A part past a knot line (`past_one_low_line`) is enclosed on the kept side's
        // polynomial `S~` continued, while point values (`lk` 0, the pieces' ends) are the
        // surface's own `S`. Along a piece, with `J = sup |S - S~|` over that part (for an
        // offset across a join where its base is not C^1, the offset's jump there),
        // `g = C - S(W)` is `g~ - e`, `g~ = C - S~(W)` and `e = S(W) - S~(W)`, `|e| <= J`
        // (0 off the part). The term bounds `g~` against its ends' chord `ℓ~`, and
        // `ℓ~ = ℓ + ℓe` (the chords of `g` and of `e`), so
        // `|g(t)| <= |ℓ(t)| + |g~(t) - ℓ~(t)| + |e(t) - ℓe(t)| <= ends + term + 2 J`,
        // `|ℓ(t)|` at most the ends' gap and `|e - ℓe|` at most `J + J` (the Lipschitz and
        // corner paths alike: `|g(t)| <= |g(a)| + |g~(t) - g~(a)| + |e(t)| + |e(a)|`). That
        // is the gap to the image point `S(W(t))` itself, on the face's own sheet, as
        // `trim_image_gap_bound` promises, so `2 J` is added (#18219 review; one `J` bounds
        // only the distance to the surface's closure, which may be the kept side's sheet).
        if lk >= 1 {
            let mut jump = 0.0_f64;
            // (a mean-value form about the part's middle `m`: `S - S~` over the part lies in
            // `(S - S~)(m) + (S_u - S~_u)(u - m_u) + (S_v - S~_v)(v - m_v)`, each side one
            // polynomial piece over the part, so the jump itself is not widened by the
            // part's width in the other direction)
            let mut gap = |ku: usize, kv: usize, kt: usize, across_u: bool, a: [f64; 4]| {
                // (#23139: from the net's control points where its pieces are polynomials,
                // which does not grow with the part's length along the line)
                if let Some(from_net) = self.net_jump([ku, kv], kt, across_u, a)? {
                    jump = jump.max(from_net);
                    return Ok(());
                }
                // (a plain net that is continuous across the line: from the part's width)
                if let Some(across) = self.continuous_jump([ku, kv], kt, across_u, a, centre)? {
                    jump = jump.max(across);
                    return Ok(());
                }
                let (tu, tv) = if across_u { (kt, kv) } else { (ku, kt) };
                let mid = |lo: f64, hi: f64| (lo + 0.5 * (hi - lo)).max(lo).min(hi);
                let (mu, mv) = (mid(a[0], a[1]), mid(a[2], a[3]));
                let own_m = self
                    .piece_partials(tu, tv, mu, mu, mv, mv, 0, false, about)?
                    .at(0, 0);
                let cont_m = self
                    .piece_partials(ku, kv, mu, mu, mv, mv, 0, false, about)?
                    .at(0, 0);
                let own = self.piece_partials(tu, tv, a[0], a[1], a[2], a[3], 1, centre, about)?;
                let cont = self.piece_partials(ku, kv, a[0], a[1], a[2], a[3], 1, centre, about)?;
                let du = Ivl::new(a[0], a[1]) - Ivl::from(mu);
                let dv = Ivl::new(a[2], a[3]) - Ivl::from(mv);
                let (ou, ov, cu, cv) = (own.at(1, 0), own.at(0, 1), cont.at(1, 0), cont.at(0, 1));
                let d = V3 {
                    x: own_m.x - cont_m.x + (ou.x - cu.x) * du + (ov.x - cv.x) * dv,
                    y: own_m.y - cont_m.y + (ou.y - cu.y) * du + (ov.y - cv.y) * dv,
                    z: own_m.z - cont_m.z + (ou.z - cu.z) * du + (ov.z - cv.z) * dv,
                };
                let Some(g) = norm_upper(d) else {
                    return Err(refused("a part past a knot line is not enclosed"));
                };
                jump = jump.max(g);
                Ok(())
            };
            if let Some((s0, s1, kt)) = past_u {
                for &(a0, a1, ku) in us.iter().filter(|c| c.0 == s0 && c.1 == s1) {
                    for &(b0, b1, kv) in &vs {
                        gap(ku, kv, kt, true, [a0, a1, b0, b1])?;
                    }
                }
            }
            if let Some((s0, s1, kt)) = past_v {
                for &(b0, b1, kv) in vs.iter().filter(|c| c.0 == s0 && c.1 == s1) {
                    for &(a0, a1, ku) in &us {
                        gap(ku, kv, kt, false, [a0, a1, b0, b1])?;
                    }
                }
            }
            // (only with a part past a knot line: the rounded sum would make a slack of
            // exactly 0, which callers take as none, a subnormal)
            if jump > 0.0 {
                slack = (Ivl::from(slack) + Ivl::from(2.0) * Ivl::from(jump)).hi;
            }
        }
        Ok((out, slack))
    }

    /// Not upstream (#23139): `sup |S - S~|` over the part `[a0, a1] x [b0, b1]` past a knot
    /// line, from the net's control points: `S` the surface on the part's own span (`kt`
    /// across the line, the other direction's span as `kept`'s) and `S~` the polynomial of
    /// the spans `kept` continued over it. `None` where this bound does not apply (the
    /// caller then encloses the two sides apart): a weight other than 1 among the control
    /// points of either piece, a line where the net itself is not continuous, a part that
    /// does not touch the line or runs past its span in the other direction, or a normal
    /// not proved away from zero.
    ///
    /// With `t` the parameter across the line `t = x`, `r` the one along it, and `P`, `P~`
    /// the net's two polynomials, `D = P - P~` is zero on the line (a knot of multiplicity at
    /// most the degree: both pieces end on the same row of control points there). Its
    /// derivative across the line there is the jump of the net's own, `E(r) = P_t - P~_t`: a
    /// B-spline in `r` on the net's basis whose control points are
    /// `q (R[j+1] - R[j]) / (x[j+q+1] - x[j+1]) - q (R[j] - R[j-1]) / (x[j+q] - x[j])`, `R[j]`
    /// the row on the line, so `|E| <= e`, the largest of those over the columns of the
    /// part's span (the basis is non-negative and sums to 1 there); `e = 0` below full
    /// multiplicity, where the net is `C^1`. Over a part of width `s`:
    /// `|D_t| <= e + s sup |D_tt|`, `|D_r| <= s sup |D_rt|` and `|D| <= s sup |D_t|`, the
    /// second partials each at most the two pieces' own bounds added. That is the net's jump.
    /// An offset's is `D + d (n - n~)`, and for the normals `N = P_r x P_t`,
    /// `N - N~ = D_r x P_t + P~_r x D_t` and `|n - n~| <= 2 |N - N~| / |N~|`
    /// (`a/|a| - b/|b| = (a - b)/|b| + a (|b| - |a|) / (|a| |b|)`, each term at most
    /// `|a - b| / |b|`).
    ///
    /// A net that is smooth across the line (a loft through sections of Bézier pieces: a
    /// knot of full multiplicity at every joint of a section that is `C^2` there) has an
    /// `e` of the size of its control points' rounding, whatever the part's length along
    /// the line. The two sides enclosed apart differ by their enclosures' widths, which
    /// grow with that length, and held a trim along such a line open at every depth
    /// (#23139: 45,000 pieces a trim, each bisection ending at [`MAX_PIECES`]).
    fn net_jump(
        &self,
        kept: [usize; 2],
        kt: usize,
        across_u: bool,
        a: [f64; 4],
    ) -> Result<Option<f64>> {
        let n = &self.net;
        let [ku, kv] = kept;
        // (`t` across the line, `r` along it)
        let (knots_t, q, count_t, k_kept, knots_r, p, count_r, k_r) = if across_u {
            (&n.u, n.p, n.nu, ku, &n.v, n.q, n.nv, kv)
        } else {
            (&n.v, n.q, n.nv, kv, &n.u, n.p, n.nu, ku)
        };
        let ([r0, r1], [t0, t1]) = if across_u {
            ([a[2], a[3]], [a[0], a[1]])
        } else {
            ([a[0], a[1]], [a[2], a[3]])
        };
        if kt == k_kept || k_r < p || k_r >= count_r || kt < q || kt >= count_t {
            return Ok(None);
        }
        // the line: the own span's end towards the kept one
        let x = if kt > k_kept {
            knot(knots_t, kt as isize)
        } else {
            knot(knots_t, kt as isize + 1)
        };
        if !(t0 <= x && x <= t1 && t0.is_finite() && t1.is_finite()) {
            return Ok(None);
        }
        // (the columns of the part's span carry it only inside that span)
        if !(knot(knots_r, k_r as isize) <= r0 && r1 <= knot(knots_r, k_r as isize + 1)) {
            return Ok(None);
        }
        let Some(first) = knots_t.iter().position(|&y| y == x) else {
            return Ok(None);
        };
        let m = knots_t.iter().filter(|&&y| y == x).count();
        if m > q || first == 0 {
            return Ok(None);
        }
        // the control point of column `i` (along the line) and row `j` (across it)
        let point = |i: usize, j: usize| -> Option<V3<Ivl>> {
            let at = if across_u {
                j.checked_mul(n.nv)?.checked_add(i)?
            } else {
                i.checked_mul(n.nv)?.checked_add(j)?
            };
            let c = n.pw.get(at.checked_mul(4)?..)?;
            let (&x, &y, &z, &w) = (c.first()?, c.get(1)?, c.get(2)?, c.get(3)?);
            (w == 1.0).then_some(V3 {
                x: Ivl::from(x),
                y: Ivl::from(y),
                z: Ivl::from(z),
            })
        };
        // (every control point of either piece is a plain point: the pieces are polynomials)
        let (rows_lo, rows_hi) = (kt.min(k_kept) - q, kt.max(k_kept));
        for i in (k_r - p)..=k_r {
            for j in rows_lo..=rows_hi {
                if point(i, j).is_none() {
                    return Ok(None);
                }
            }
        }
        let mut e = 0.0_f64;
        if m == q {
            // (the row on the line: the knots `first .. first + q` are the line's)
            let j = first - 1;
            if j == 0 || j + 1 >= count_t {
                return Ok(None);
            }
            let above = Ivl::from(knot(knots_t, (j + q + 1) as isize))
                - Ivl::from(knot(knots_t, (j + 1) as isize));
            let below =
                Ivl::from(knot(knots_t, (j + q) as isize)) - Ivl::from(knot(knots_t, j as isize));
            if !(above.lo > 0.0 && below.lo > 0.0) {
                return Ok(None);
            }
            let deg = Ivl::from(q as f64);
            for i in (k_r - p)..=k_r {
                let (Some(lower), Some(on), Some(upper)) =
                    (point(i, j - 1), point(i, j), point(i, j + 1))
                else {
                    return Ok(None);
                };
                let d = minus(
                    scaled(minus(upper, on), deg / above),
                    scaled(minus(on, lower), deg / below),
                );
                let Some(size) = norm_upper(d) else {
                    return Ok(None);
                };
                e = e.max(size);
            }
        }
        let (tu, tv) = if across_u { (kt, kv) } else { (ku, kt) };
        // (an offset's own side is its formula's only away from a pole: refused there as
        // the two sides enclosed apart are)
        self.piece_partials(tu, tv, a[0], a[1], a[2], a[3], 0, false, None)?;
        let own = nurbs_partials_over_piece(n, tu, tv, a[0], a[1], a[2], a[3], 2)?;
        let cont = nurbs_partials_over_piece(n, ku, kv, a[0], a[1], a[2], a[3], 2)?;
        // (a partial of order `i` along the line and `j` across it)
        let at = |part: &Partials<Ivl>, i: usize, j: usize| {
            if across_u {
                part.at(j, i)
            } else {
                part.at(i, j)
            }
        };
        let size = |v: V3<Ivl>| norm_upper(v).map(Ivl::from);
        let (Some(own_tt), Some(cont_tt), Some(own_rt), Some(cont_rt), Some(own_t), Some(cont_r)) = (
            size(at(&own, 0, 2)),
            size(at(&cont, 0, 2)),
            size(at(&own, 1, 1)),
            size(at(&cont, 1, 1)),
            size(at(&own, 0, 1)),
            size(at(&cont, 1, 0)),
        ) else {
            return Ok(None);
        };
        let width = (Ivl::from(t1) - Ivl::from(x))
            .mag()
            .max((Ivl::from(x) - Ivl::from(t0)).mag());
        let s = Ivl::from(width);
        let d_t = Ivl::from(e) + s * (own_tt + cont_tt);
        let d_r = s * (own_rt + cont_rt);
        let mut jump = s * d_t;
        if let Some(d) = self.offset.filter(|d| !(d.lo == 0.0 && d.hi == 0.0)) {
            let Some(normal) = norm_lower(cross(at(&cont, 1, 0), at(&cont, 0, 1))) else {
                return Ok(None);
            };
            // (`norm_lower` gives a finite value)
            if normal <= 0.0 {
                return Ok(None);
            }
            let turned = d_r * own_t + cont_r * d_t;
            jump = jump + Ivl::from(d.mag()) * Ivl::from(2.0) * turned / Ivl::from(normal);
        }
        Ok(jump.hi.is_finite().then_some(jump.hi))
    }

    /// Not upstream (tangency-labs/solidcraft#25065): `sup |S - S~|` over the part
    /// `[a0, a1] x [b0, b1]` past a knot line of a plain net (not an offset) that is
    /// continuous across it, `S` and `S~` as in [`NetSurface::net_jump`]. `None` where it
    /// does not apply (the caller then encloses the two sides apart): an offset, a line
    /// with more knots than the degree (the net itself jumps there), or a part that does
    /// not reach from the line, between the kept span and its own.
    ///
    /// With `t` across the line `t = x` and `r` along it, `D = S - S~` is zero on the line:
    /// at a knot of multiplicity at most the degree the two pieces end on the same row of
    /// control points, weights included, so they are one curve there. For every `r`, by the
    /// mean value theorem in `t` alone, each component of `D(r, t)` is `(t - x)` times that
    /// component of `D_t(r, xi)`, `xi` between `x` and `t`, so in the part; hence
    /// `|D| <= s sup |S_t - S~_t|` over the part, `s` its width across the line. The two
    /// first partials are enclosed apart, so their difference is at most their sizes
    /// added, whatever the net's weights; the bound is of the size of `s` however long the
    /// part runs along the line. The two sides enclosed about the part's middle differ by
    /// their enclosures' widths, which grow with that length (2.3 times its square on a
    /// round's net of degree 6, 8e-5 for a part 6e-3 long and 2e-11 wide).
    fn continuous_jump(
        &self,
        kept: [usize; 2],
        kt: usize,
        across_u: bool,
        a: [f64; 4],
        centre: bool,
    ) -> Result<Option<f64>> {
        if self.offset.is_some() {
            return Ok(None);
        }
        let n = &self.net;
        let [ku, kv] = kept;
        let (knots_t, q, count_t, k_kept) = if across_u {
            (&n.u, n.p, n.nu, ku)
        } else {
            (&n.v, n.q, n.nv, kv)
        };
        let [t0, t1] = if across_u { [a[0], a[1]] } else { [a[2], a[3]] };
        if kt == k_kept || kt < q || kt >= count_t || k_kept < q || k_kept >= count_t {
            return Ok(None);
        }
        // the line: the own span's end towards the kept one, where the kept span ends too
        let (x, kept_end) = if kt > k_kept {
            (
                knot(knots_t, kt as isize),
                knot(knots_t, k_kept as isize + 1),
            )
        } else {
            (
                knot(knots_t, kt as isize + 1),
                knot(knots_t, k_kept as isize),
            )
        };
        if !(x == kept_end && t0 <= x && x <= t1 && t0.is_finite() && t1.is_finite()) {
            return Ok(None);
        }
        if knots_t.iter().filter(|&&y| y == x).count() > q {
            return Ok(None);
        }
        let (tu, tv) = if across_u { (kt, kv) } else { (ku, kt) };
        let own = self.piece_partials(tu, tv, a[0], a[1], a[2], a[3], 1, centre, None)?;
        let cont = self.piece_partials(ku, kv, a[0], a[1], a[2], a[3], 1, centre, None)?;
        let (own_t, cont_t) = if across_u {
            (own.at(1, 0), cont.at(1, 0))
        } else {
            (own.at(0, 1), cont.at(0, 1))
        };
        let Some(d_t) = norm_upper(minus(own_t, cont_t)) else {
            return Ok(None);
        };
        let width = (Ivl::from(t1) - Ivl::from(x))
            .mag()
            .max((Ivl::from(x) - Ivl::from(t0)).mag());
        let jump = (Ivl::from(width) * Ivl::from(d_t)).hi;
        Ok(jump.is_finite().then_some(jump))
    }
}

/// The enclosure of the gap at one trim parameter.
pub fn reparametrised_endpoint(sides: &Sides<'_>, s: &NetSurface, t: f64) -> Result<Option<f64>> {
    let Some(r) = psi_over(sides.psi, Ivl::from(t), 0, sides.range)? else {
        return Ok(None);
    };
    let Some(&r0) = r.first() else {
        return Ok(None);
    };
    gap_at(sides, s, r0, t)
}

/// The enclosure of the gap at the trim parameter `t`, the curve taken over `at`: the
/// enclosure of `ψ(t)` ([`reparametrised_endpoint`]), or one parameter of the curve alone.
fn gap_at(sides: &Sides<'_>, s: &NetSurface, at: Ivl, t: f64) -> Result<Option<f64>> {
    let c = curve_derivs_over(sides.curve, at, 0, None)?;
    let w = curve_derivs_over(sides.trim, Ivl::from(t), 0, None)?;
    let (Some(c0), Some(_)) = (c.first().copied(), w.first()) else {
        return Ok(None);
    };
    let surf = s.partials(&w, 0, 0)?.0.at(0, 0);
    Ok(norm_upper(minus(c0, surf)))
}

/// Not upstream: whether the gap at one of the parameters looked at, rounded down, and `slack`
/// with it, is past `over`: the ends of [`SHOWN_PAST_PIECES`] equal pieces of the range, then
/// of [`SHOWN_PAST_SPAN_PIECES`] equal pieces of each knot span of the trim and of the curve.
/// Every bound of the gap over the range is then past `over` too. A parameter whose gap is not
/// enclosed, or whose evaluation fails, shows nothing. The kernel's cancel token is polled
/// before each parameter.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn gap_shown_past(
    k: &Kernel,
    sides: &Sides<'_>,
    s: &NetSurface,
    slack: f64,
    over: f64,
) -> Result<bool> {
    let [lo, hi] = sides.range;
    let mut ts: Vec<f64> = (0..=SHOWN_PAST_PIECES)
        .map(|j| {
            if j == SHOWN_PAST_PIECES {
                hi
            } else {
                lo + (hi - lo) * (j as f64) / (SHOWN_PAST_PIECES as f64)
            }
        })
        .collect();
    for knots in [&sides.trim.u, &sides.curve.u] {
        let mut breaks = vec![lo];
        breaks.extend(knots.iter().copied().filter(|&x| lo < x && x < hi));
        breaks.push(hi);
        breaks.dedup();
        if ts.len() + breaks.len() * SHOWN_PAST_SPAN_PIECES > SHOWN_PAST_MOST {
            continue;
        }
        for w in breaks.windows(2) {
            let &[a, b] = w else {
                continue;
            };
            ts.extend(
                (1..SHOWN_PAST_SPAN_PIECES)
                    .map(|j| a + (b - a) * (j as f64) / (SHOWN_PAST_SPAN_PIECES as f64)),
            );
        }
    }
    let at_least = |t: f64| -> Result<Option<f64>> {
        let Some(r) = psi_over(sides.psi, Ivl::from(t), 0, sides.range)? else {
            return Ok(None);
        };
        let Some(&at) = r.first() else {
            return Ok(None);
        };
        let c = curve_derivs_over(sides.curve, at, 0, None)?;
        let w = curve_derivs_over(sides.trim, Ivl::from(t), 0, None)?;
        let (Some(c0), Some(_)) = (c.first().copied(), w.first()) else {
            return Ok(None);
        };
        Ok(norm_lower(minus(c0, s.partials(&w, 0, 0)?.0.at(0, 0))))
    };
    for t in ts {
        k.check_cancelled(OP)?;
        let g = match at_least(t) {
            Ok(g) => g,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => None,
        };
        if g.is_some_and(|g| (Ivl::from(g) + Ivl::from(slack)).lo > over) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The end values and the first-order term of a piece `[a, b]` that `g` jumps in
/// ([`piece_reparametrised`], which has the argument): `ends` and `term` are what the
/// piece's two ends and its slope give, `r0` the range `ψ` sweeps over the piece and `p1`
/// its derivative there. They come back as they are where `g` jumps once at most in the
/// piece. For more, the gap at each jump whose parameter is known joins the end values,
/// and the size of each jump of the curve that `ψ` crosses at a parameter nothing gives
/// joins the term, once more than the times `ψ` may cross it. `None` when one of them is
/// not enclosed.
fn across_jumps(
    sides: &Sides<'_>,
    s: &NetSurface,
    [a, b]: [f64; 2],
    [r0, p1]: [Ivl; 2],
    (mut ends, mut term): (f64, Ivl),
    mut endpoint: impl FnMut(f64) -> Result<Option<f64>>,
) -> Result<Option<(f64, Ivl)>> {
    let identity = is_identity(sides.psi);
    let of_trim: Vec<f64> = sides
        .trim_jumps
        .iter()
        .copied()
        .filter(|&x| a <= x && x <= b)
        .collect();
    let of_curve: Vec<f64> = sides
        .curve_jumps
        .iter()
        .copied()
        .filter(|&y| r0.lo <= y && y <= r0.hi)
        .collect();
    let crossings = crossings(sides, [a, b], p1);
    if of_trim.len() + crossings.saturating_mul(of_curve.len()) < 2 {
        return Ok(Some((ends, term)));
    }
    for &x in of_trim.iter().filter(|&&x| a < x && x < b) {
        let Some(g) = endpoint(x)? else {
            return Ok(None);
        };
        ends = ends.max(g);
    }
    for &y in &of_curve {
        if !identity {
            let Some(size) = jump_size(sides.curve, y)? else {
                return Ok(None);
            };
            term = term + Ivl::from(crossings as f64 + 1.0) * Ivl::from(size);
        } else if y < b {
            let Some(g) = gap_at(sides, s, Ivl::from(y), y)? else {
                return Ok(None);
            };
            ends = ends.max(g);
        }
    }
    Ok(Some((ends, term)))
}

/// The bound of one piece `[a, b]` of the trim's parameter `s` of `g = C(ψ(s)) - S(W(s))`:
/// `(end values, second-order term)`, with `(C o ψ)' = C'(ψ) ψ'` and
/// `(C o ψ)'' = C''(ψ) ψ'^2 + C'(ψ) ψ''`, `C`'s derivatives enclosed over the range `ψ` sweeps.
/// Where the trim has a knot inside the piece, or `ψ` sweeps over one of the curve's, that it
/// may not be C^1 across, `g` is only Lipschitz there: the term is `h sup |g'|`, with the
/// one-sided derivatives hulled (as for a C^0 knot line of the surface).
///
/// Where `ψ` is the identity ([`is_identity`]: the gap at equal parameters, and the identity
/// tried before a fitted `ψ`), the range it sweeps over the piece is the piece itself, and
/// its derivatives are 1 and 0. They are taken so, not from `ψ`'s evaluation, whose
/// enclosure of the range is a few units in the last place wider at either end: that
/// enclosure ran past a knot the piece ends on, so a piece that ends on a corner of the
/// curve was bounded as one across it, to the first order, and so were the halves of it
/// that end there, at every depth (tangency-labs/solidcraft#25065: a tenth of the pieces
/// of one shell's trim bounds).
///
/// A piece that ends on a corner the curve is continuous at (a knot of multiplicity its
/// degree) has none inside it, and the second-order term holds for it. The term bounds
/// `|g - ℓ|` (`ℓ` the chord of the end values) by `h² / 8 sup |g''|` where `g` is C^1 on
/// the closed piece and `g''` is bounded on the open parts between its knots, and both are
/// asked of `g` on `[a, b]` alone. There the curve is, up to the corner and at it, the
/// polynomial of the span that ends on it, and its derivatives at the corner are that
/// span's, the one-sided ones. They are the ones enclosed: [`curve_derivs_over`] over an
/// interval that ends on a knot takes the span the interval lies in and not the next one's
/// end point, and over one that starts on a knot the span that starts there. (The trim's
/// side is taken so too, and so are [`certified_gap`]'s pieces, which are cut at the
/// corners.)
///
/// A knot the curve or the trim may jump at (of multiplicity above its degree, [`jumps`])
/// is no such corner. The value at it is the span's that starts there, so a piece that
/// ends on it has there an end value of the far side: the chord of its end values says
/// nothing of the piece, and the second-order term proves nothing. (A trim that covers
/// less of the way than its curve up to such a knot and jumps to its place at it has no
/// gap at the knot and none in its second derivative.) Such a knot counts on a piece's end
/// as it does inside it, for the trim and, under either `ψ`, for the curve, and the piece
/// takes the first-order term, which holds for one such knot: each side of the jump is
/// reached from the piece's end on that side, `|g(s)| <= |g(end)| + h sup |g'|`.
///
/// More than one jump in a piece leaves a stretch between two of them that neither end of
/// the piece reaches: `g` is continuous along a stretch, with the slope enclosed, and not
/// across a jump. (A trim that jumps away from its curve and back inside one piece has no
/// gap at either end of it and no slope.) [`across_jumps`] counts the jumps in the piece,
/// the trim's in it and the curve's in the range `ψ` sweeps, each of the curve's as often
/// as `ψ` may cross it there: once under the identity and where `ψ'` keeps one sign over
/// the piece, and else at most `ψ`'s degree times on each of its spans the piece meets.
/// For two or more:
///
/// - A jump at a known parameter starts a stretch with the value `g` has at it, the far
///   side's, so that value joins the end values and each stretch is reached from its own
///   start, the piece's or such a jump: `|g(s)| <= |g(start)| + h sup |g'|`. The trim's
///   jumps are at their knots, and `endpoint` there takes the trim at the knot itself.
///   Under the identity the curve's are at theirs, and the curve is taken at the knot
///   alone ([`gap_at`]): `endpoint`'s enclosure of `ψ` at it is a few units in the last
///   place wide and may end on the knot, which is the span before the jump. A jump of the
///   curve on the piece's end `b` starts no stretch of this piece but the next one's
///   first (at the range's end the curve is the one before the jump, as `ψ`'s clamped
///   enclosure has it). These are values of `g`, as the two ends' are.
/// - Under a fitted `ψ` nothing gives the parameter where it crosses a jump of the curve.
///   `g` changes there by the curve's jump ([`jump_size`]) and by nothing else, so from
///   the last known start before `s` the bound above holds with the sizes of the curve's
///   jumps crossed between the two added, each as often as `ψ` may cross it; and once
///   more, for a start that `ψ` takes to such a knot exactly, where its enclosure may end
///   on the knot and give the curve's point before the jump. That sum joins the term and
///   not the end values: it is no value of `g`, and it holds the piece open until a cut
///   parts the jumps, where the bound is the one of a single jump again.
///
/// A fitted `ψ` has no such range: its control values are rounded, it takes a corner's
/// parameter at no piece's end, and only its enclosure says what the piece sweeps. A corner
/// inside the enclosure, were it only by the enclosure's rounding, is taken as crossed: the
/// first-order term holds either way.
///
/// The first-order term falls only with the piece's length, so a piece across a corner of
/// the curve is cut until that term closes it, and so is each half that still holds the
/// corner. Where the corner is a joint that is smooth in fact, the second-order term with
/// the joint's own step added ([`across_joints`]) is far smaller. It is tried where the
/// first-order bound is above `enough`, the bound the caller needs, and taken only where it
/// is at most `enough`: a piece then closes where it would have been cut, with a bound the
/// caller accepts as it is, and every other piece is bounded as before.
pub fn piece_reparametrised(
    sides: &Sides<'_>,
    s: &NetSurface,
    a: f64,
    b: f64,
    centre: bool,
    endpoint: impl FnMut(f64) -> Result<Option<f64>>,
) -> Result<Option<PieceBound>> {
    piece_reparametrised_within(sides, s, a, b, centre, f64::NEG_INFINITY, endpoint)
}

/// [`piece_reparametrised`] for a caller that needs a bound of at most `enough`
/// ([`bisect_core`] closes such a piece as it stands).
pub fn piece_reparametrised_within(
    sides: &Sides<'_>,
    s: &NetSurface,
    a: f64,
    b: f64,
    centre: bool,
    enough: f64,
    mut endpoint: impl FnMut(f64) -> Result<Option<f64>>,
) -> Result<Option<PieceBound>> {
    let Sides {
        curve: cn,
        trim: wn,
        psi,
        range,
        ..
    } = *sides;
    let mut ends = 0.0_f64;
    for t in [a, b] {
        let Some(g) = endpoint(t)? else {
            return Ok(None);
        };
        ends = ends.max(g);
    }
    let span = Ivl::new(a, b);
    // (`ψ`'s range and first two derivatives over the piece)
    let (r0, p1, p2) = if is_identity(psi) {
        (span, Ivl::from(1.0), Ivl::from(0.0))
    } else {
        let Some(r) = psi_over(psi, span, 2, range)? else {
            return Ok(None);
        };
        let (Some(&r0), Some(&p1), Some(&p2)) = (r.first(), r.get(1), r.get(2)) else {
            return Ok(None);
        };
        (r0, p1, p2)
    };
    let cd = if centre {
        curve_derivs_for_gap(cn, r0, 2)?
    } else {
        curve_derivs_over(cn, r0, 2, None)?
    };
    let wd = uv_derivs_over(wn, span, 2)?;
    let (Some(c1), Some(c2), Some(w1)) = (cd.get(1), cd.get(2), wd.get(1)) else {
        return Ok(None);
    };
    let cp = scaled(*c1, p1);
    let h = Ivl::from(b) - Ivl::from(a);
    let surf_centre = centre && s.far_from_origin;
    let corner = sides.trim_kinks.iter().any(|&x| a < x && x < b)
        || sides.curve_kinks.iter().any(|&x| r0.lo < x && x < r0.hi)
        || sides.trim_jumps.iter().any(|&x| a <= x && x <= b)
        || sides.curve_jumps.iter().any(|&x| r0.lo <= x && x <= r0.hi);
    if corner {
        let (p, slack) = s.partials_with(&wd, 1, 0, surf_centre)?;
        let sw = plus(scaled(p.at(1, 0), w1.x), scaled(p.at(0, 1), w1.y));
        let Some(m) = norm_upper(minus(cp, sw)) else {
            return Ok(None);
        };
        let first_order = (ends, h * Ivl::from(m));
        let Some((first_ends, term)) =
            across_jumps(sides, s, [a, b], [r0, p1], first_order, endpoint)?
        else {
            return Ok(None);
        };
        let first = PieceBound::with(first_ends, term, slack);
        let within = |p: &PieceBound| (Ivl::from(p.ends) + Ivl::from(p.with_slack)).hi <= enough;
        if ends <= enough && !first.as_ref().is_some_and(within) {
            let cpp = plus(scaled(*c2, p1 * p1), scaled(*c1, p2));
            let second = across_joints(sides, s, [a, b], [r0, p1], &wd, cpp, surf_centre)?;
            let second = second.and_then(|(term, slack)| PieceBound::with(ends, term, slack));
            if second.as_ref().is_some_and(within) {
                return Ok(second);
            }
        }
        return Ok(first);
    }
    let cpp = plus(scaled(*c2, p1 * p1), scaled(*c1, p2));
    let term = second_term(s, &wd, cp, cpp, h, surf_centre)?;
    Ok(term.and_then(|(term, slack)| PieceBound::with(ends, term, slack)))
}

/// The second-order term, with the surface's slack, of a piece `[a, b]` that holds corners
/// of the curve and no other ([`piece_reparametrised`]): `h² / 8 sup |g''| + h / 4 Σ |e_i|`,
/// the `e_i` the steps of `g'` at the corners. `r0` is the range `ψ` sweeps over the piece
/// and `p1` its derivative there, `wd` the trim's derivatives, `cpp` the second of `C o ψ`
/// with `C`'s hulled over the spans `r0` meets. `None` where the piece has a
/// corner of the trim, a jump of either, or a knot line the surface is not C¹ across, or
/// the term is not enclosed.
///
/// `g` is continuous on the piece, and C¹ apart from the parameters `s_i` where `ψ` crosses
/// a corner `y` of the curve: the trim has no corner inside the piece, `ψ` has none at all
/// ([`bound_trim_pair`] refuses one that has), the surface is C¹ over the trim's box, and
/// the curve is continuous at a corner. Between those parameters `g'` is Lipschitz with
/// `g''` in the enclosure `cpp - (S o W)''` where it exists (the spans' second derivatives
/// hulled, as the second-order term has them). With `ℓ` the chord of the end values,
/// `d = g - ℓ` vanishes at both ends, has `d'' = g''`, and `d'` steps by `e_i` at `s_i`, so
///
/// `d(t) = -∫ G(t, s) g''(s) ds - Σ G(t, s_i) e_i`,
///
/// with `G(t, s) = (min(t, s) - a)(b - max(t, s)) / h` the Green's function of `-d''` with
/// zero ends: `0 <= G <= h / 4` and `∫ G(t, s) ds = (t - a)(b - t) / 2 <= h² / 8`. Hence
/// `|g| <= |ℓ| + h² / 8 sup |g''| + h / 4 Σ |e_i|`, and `|ℓ|` is at most the larger end
/// value.
///
/// At `s_i` the step is `e_i = (C'(y+) - C'(y-)) ψ'(s_i)`: `S o W` and `ψ` are C¹ there.
/// Its size is at most the curve's own step ([`turn_size`]) times the largest `|ψ'|` over
/// the piece. Each corner in `r0` is counted as often as `ψ` may cross it
/// ([`crossings`]); where `ψ` only touches it, or stays on it, `ψ' = 0` there and `g'` does
/// not step. A corner that is in `r0` by the enclosure's rounding alone is counted too,
/// which only adds to the bound.
fn across_joints(
    sides: &Sides<'_>,
    s: &NetSurface,
    [a, b]: [f64; 2],
    [r0, p1]: [Ivl; 2],
    wd: &[V3<Ivl>],
    cpp: V3<Ivl>,
    centre: bool,
) -> Result<Option<(Ivl, f64)>> {
    if sides.trim_kinks.iter().any(|&x| a < x && x < b)
        || sides.trim_jumps.iter().any(|&x| a <= x && x <= b)
        || sides.curve_jumps.iter().any(|&y| r0.lo <= y && y <= r0.hi)
    {
        return Ok(None);
    }
    let mut steps = Ivl::from(0.0);
    for &y in sides
        .curve_kinks
        .iter()
        .filter(|&&y| r0.lo < y && y < r0.hi)
    {
        let Some(size) = turn_size(sides.curve, y)? else {
            return Ok(None);
        };
        steps = steps + Ivl::from(size);
    }
    let speed = p1.lo.abs().max(p1.hi.abs());
    let times = crossings(sides, [a, b], p1) as f64;
    let h = Ivl::from(b) - Ivl::from(a);
    let partials = match s.partials_with(wd, 2, 1, centre) {
        Ok(p) => p,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let Some((second, slack)) = second_order_term(partials, wd, cpp, h) else {
        return Ok(None);
    };
    let joints = h * Ivl::from(0.25) * Ivl::from(times) * Ivl::from(speed) * steps;
    Ok(Some((second + joints, slack)))
}

/// The second-order term of a piece of length `h` of `g = C~ - S(W)`, where `wd` are `W`'s
/// derivatives over the piece and `c1`, `c2` the first two derivatives of the curve side `C~`
/// there: `h^2 / 8 * sup |g''|`, or `h * sup |g'|` across a knot line the surface is only C^0
/// across (or, where that is smaller, the second order on one side's polynomial continued
/// over the box's sliver past the line, [`NetSurface::partials_along_line`]), enclosed; and
/// apart from it the surface's slack past its net (the box's overshoot past the net's end
/// times the first partials, [`NetSurface::partials`]). `None` when it is not enclosed.
pub fn second_term(
    s: &NetSurface,
    wd: &[V3<Ivl>],
    c1: V3<Ivl>,
    c2: V3<Ivl>,
    h: Ivl,
    centre: bool,
) -> Result<Option<(Ivl, f64)>> {
    let (Some(w1), Some(_)) = (wd.get(1), wd.get(2)) else {
        return Ok(None);
    };
    let (u1, v1) = (w1.x, w1.y);
    // The second order, where the surface is C^1 across every knot line the box crosses
    let second_order = |p: (Partials<Ivl>, f64)| second_order_term(p, wd, c2, h);
    let term = match s.partials_with(wd, 2, 1, centre) {
        Ok(p) => {
            let Some(term) = second_order(p) else {
                return Ok(None);
            };
            term
        }
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        // a knot line the surface is only C^0 across (a patch corner the curve ends on):
        // g is Lipschitz there, |g(t) - g(a)| <= h sup |g'| with the one-sided partials hulled
        Err(_) => {
            let (p, slack) = s.partials_with(wd, 1, 0, centre)?;
            let sw = plus(scaled(p.at(1, 0), u1), scaled(p.at(0, 1), v1));
            let Some(m) = norm_upper(minus(c1, sw)) else {
                return Ok(None);
            };
            let lipschitz = h * Ivl::from(m);
            // A trim along the line crosses it by a sliver in every piece, and the hull of
            // the two sides' partials is as wide as the piece is long, so that term falls
            // only with the square of the piece's length, at the size of the curve's own
            // second derivative. On the other side's polynomial continued over the sliver
            // the piece is C^2 (`NetSurface::partials_along_line`). Both bounds hold, and
            // the smaller is taken. The slack reported stays the Lipschitz bound's (the
            // box's overshoot past the net's end, which `PieceBound::closes` reads as what
            // a cut may leave as it is); what the bound along the line has above it, the
            // sliver's, is counted in the term. So a piece's term is never larger than
            // before and its slack is the same: a piece closes by the rule it closed by
            // before, or earlier.
            let along = match s.partials_along_line(wd, centre) {
                Ok(p) => second_order(p).map(|(term, along_slack)| {
                    term + Ivl::from((Ivl::from(along_slack) - Ivl::from(slack)).hi.max(0.0))
                }),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => None,
            };
            match along {
                Some(along) if along.hi < lipschitz.hi => (along, slack),
                _ => (lipschitz, slack),
            }
        }
    };
    Ok(Some(term))
}

/// Not upstream (#18166): a proved upper bound on the distance from every point of `curve`
/// over its parameters `range` to the surface of face `face` over that surface's parameter
/// box, as [`curve_face_gap_bound`], but one that tends to the largest distance itself as the
/// pieces shrink. [`curve_face_gap_bound`] matches the curve to the surface by one fixed
/// correspondence through the nearest points of [`CORRESPONDENCE_POINTS`] samples, so its
/// bound stops at that correspondence's own error between the samples (a curve lying in a
/// plane face, 3e-14 from it, was bounded at 4.9e-5: `primitive.api_primitives` gen0083).
/// Here every piece's two ends are matched to their own nearest points on the surface, and
/// the piece to the straight map between them in the surface's parameters ([`surface_piece`]):
/// each end value is then the end's distance to the surface, a cut drops the curve's point at
/// the cut afresh, and the second-order term shrinks with the piece.
///
/// A piece whose bound is at most `enough` closes as it stands, and so does one within the
/// largest end value `seen` so far (the bound is at least that, and no cut lowers it but by
/// rounding: the halves keep their ends' nearest points). While `seen` is at most `enough` a
/// piece above it is cut until it closes below `enough`, at [`CLOSE_ABSOLUTE`] or at the
/// bottom, so a gap just within `enough` is shown within it; once `seen` is above `enough`
/// the pieces close at a thousandth of their end values or `floor`, as
/// [`curve_face_gap_bound`]'s. Once `seen` is above `over`, so is the bound: it is infinite at
/// once. An `enough` of `f64::NEG_INFINITY` and an `over` of `f64::INFINITY` give the bound to
/// the tightness `floor` asks.
///
/// Each nearest point is a witness only (`dist(C(t), S) <= |C(t) - S(w)|` for any `w` in the
/// parameter box): where the surface's point is not dropped at a cut, the straight map's
/// middle stands for it, and the bound holds either way.
///
/// On a face whose surface is a plane (its net bilinear, [`plane_gap_bound`]) the curve's
/// control points bound the gap at once (#20373): where that bound is at most `enough` (and
/// `over`) it is the answer, and no piece is cut. Otherwise the bisection runs as without it.
///
/// `None` when the gap is not enclosed: as [`curve_face_gap_bound`], and where the nearest
/// point of one of the first pieces' ends is not found.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling face; the kernel's unported and cancelled statuses.
pub fn curve_face_gap_bound_within(
    k: &Kernel,
    brep: &crate::topology::Brep,
    face: crate::topology::FaceId,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
    within: [f64; 2],
) -> Result<Option<f64>> {
    Ok(curve_face_gap_bound_within_counted(k, brep, face, curve, range, floor, within)?.0)
}

/// [`curve_face_gap_bound_within`] with the number of pieces its bisection bounded (none
/// where the plane bound answers).
///
/// # Errors
///
/// Those of [`curve_face_gap_bound_within`].
pub fn curve_face_gap_bound_within_counted(
    k: &Kernel,
    brep: &crate::topology::Brep,
    face: crate::topology::FaceId,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
) -> Result<(Option<f64>, usize)> {
    let [lo, hi] = range;
    // (only where the bisection would bound the gap: a valid range and floor, inside the
    // curve's domain)
    let valid = lo.is_finite() && hi.is_finite() && lo < hi && floor.is_finite() && floor >= 0.0;
    if valid && enough.is_finite() {
        // (a cancelled run stops here, as the bisection would: no bound under a cancel)
        k.check_cancelled(OP)?;
        let rec = brep.face(face)?;
        if let (Some(surface), Ok(cn)) = (rec.surface.as_ref(), NurbsCurve::of(curve)) {
            let inside = matches!(
                (cn.u.get(cn.p), cn.u.get(cn.n)),
                (Some(&d0), Some(&d1)) if d0 <= lo && hi <= d1
            );
            if inside {
                let surface = surface.clone_for_evaluation()?;
                if let Some(g) = plane_face_gap_bound(k, &surface, &cn, range)? {
                    if g <= enough && g <= over {
                        return Ok((Some(g), 0));
                    }
                }
            }
        }
    }
    let pieces = Cell::new(0_usize);
    let gap = bisected_face_gap_bound(k, brep, face, curve, range, floor, [enough, over], &pieces)?;
    Ok((gap, pieces.get()))
}

/// Not upstream (#20373): [`plane_gap_bound`] of the curve data `cn` over `range` against the
/// net of `surface`, for a plane or a B-spline surface (whose net is the surface, as
/// [`NetSurface::of`] takes it) whose net agrees with the surface at its four corners. `None`
/// for other kinds, a net that is not bilinear, and where [`plane_gap_bound`] gives none. A cone
/// or cylinder takes [`cone_residual::cone_curve_gap_bound`] instead (its STEP domain for the
/// box).
///
/// It bounds the distance to the surface over its whole parameter box (the net's), not over
/// the face's `uv_domain`. That is sound: it is the quantity [`curve_face_gap_bound_within`]
/// bounds, whose bisection takes each nearest point as a witness anywhere in the box
/// (`dist(C(t), S) <= |C(t) - S(w)|` for any `w` there), so a bound over the box is an upper
/// bound on that same distance; the face's extent within the surface is its trims', which the
/// trim bounds cover ([`trim_image_gap_bound_within`]).
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn plane_face_gap_bound(
    k: &Kernel,
    surface: &Surface,
    cn: &NurbsCurve,
    range: [f64; 2],
) -> Result<Option<f64>> {
    use crate::surface::surface::SurfaceKind;
    // (not upstream, tangency-labs/solidcraft#23213: a cone's or cylinder's in closed form)
    if let SurfaceKind::Cone(cone) = surface.kind() {
        return cone_residual::cone_curve_gap_bound(k, cone, cn, range);
    }
    if !matches!(
        surface.kind(),
        SurfaceKind::Plane(_) | SurfaceKind::BSpline(_)
    ) {
        return Ok(None);
    }
    let Some(net) = NetSurface::of(k, surface, &[])? else {
        return Ok(None);
    };
    let (u, v) = net.domain();
    let corners = [
        Point2::new(u.lo, v.lo),
        Point2::new(u.hi, v.lo),
        Point2::new(u.lo, v.hi),
        Point2::new(u.hi, v.hi),
    ];
    let Some(net) = NetSurface::of(k, surface, &corners)? else {
        return Ok(None);
    };
    // (the bound is on the distance to the net: the net's own distance to the surface added)
    let (Some(g), Some(off)) = (
        plane_gap_bound(cn, &net.net, range),
        net_to_surface_bound(k, surface, &net.net)?,
    ) else {
        return Ok(None);
    };
    let bound = (Ivl::from(g) + Ivl::from(off)).hi;
    Ok(bound.is_finite().then_some(bound))
}

/// [`structured_trim_gap_bound`], or with `same_parameter` (#22034) a bound on the gap at
/// equal parameters, `max |C(s) - S(W(s))|` over `range` (the gap
/// [`trim_same_parameter_gap_bound_within`] bounds): the first case's `ψ` is the identity, so
/// its bound is that gap's already; the second case adds how far its `ψ` moves the curve's
/// parameter ([`iso_row_gap_bound`]).
///
/// # Errors
///
/// The kernel's cancelled status (the third case polls it on each span).
pub fn structured_trim_gap_bound_as(
    k: &Kernel,
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    [lo, hi]: [f64; 2],
    same_parameter: bool,
) -> Result<Option<f64>> {
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return Ok(None);
    }
    if cn.pw.len() != 4 * cn.n || wn.pw.len() != 4 * wn.n {
        return Ok(None);
    }
    // (a plane net: the curve's own structure; where that does not apply, the iso case below
    // may)
    if let Some(bound) = bilinear_trim_gap_bound(cn, wn, net, [lo, hi]) {
        return Ok(Some(bound));
    }
    // (an iso line along the `u` side of a net of degree 1 in `v`, or along a linear
    // ruling of one of degree 1 in `v`, or along the `v` side / ruling of one of degree 1
    // in `u`: the same line on the net with `u` and `v` swapped; at equal parameters also
    // one along the net's first or last row or column, whatever its degree across it,
    // [`end_row`])
    if net.q == 1 || same_parameter {
        if let Some(bound) = iso_row_gap_bound(cn, wn, net, [lo, hi], same_parameter) {
            return Ok(Some(bound));
        }
        if net.q == 1 {
            if let Some(bound) = iso_ruling_gap_bound(cn, wn, net, [lo, hi]) {
                return Ok(Some(bound));
            }
        }
    }
    if net.p == 1 || same_parameter {
        if let Some((swapped, sw)) = swapped_uv(k, net, wn)? {
            if let Some(bound) = iso_row_gap_bound(cn, &sw, &swapped, [lo, hi], same_parameter) {
                return Ok(Some(bound));
            }
            if swapped.q == 1 {
                if let Some(bound) = iso_ruling_gap_bound(cn, &sw, &swapped, [lo, hi]) {
                    return Ok(Some(bound));
                }
            }
        }
    }
    // (#22930: a trim that is its curve taken back through the net, a Bézier chain over the
    // curve's range, at equal parameters, so for either question)
    composed_trim_gap_bound(k, cn, wn, net, [lo, hi])
}

/// A degree-one trim on an end row of a net with its original knots.
/// `Nurbs::of` can group nearby knots. A row proof uses the stored basis, so that grouped
/// net cannot stand in for the surface even if their probe points nearly agree.
fn trim_on_exact_end_row(
    k: &Kernel,
    surface: &Surface,
    wn: &NurbsCurve,
    net: &Nurbs,
) -> Result<bool> {
    let [u0, v0, _, w0, u1, v1, _, w1] = wn.pw.as_slice() else {
        return Ok(false);
    };
    let at_end = |a: &f64, b: &f64, knots: &[f64]| {
        a == b && (knots.first() == Some(a) || knots.last() == Some(a))
    };
    let on_end =
        wn.p == 1 && *w0 == 1.0 && *w1 == 1.0 && (at_end(v0, v1, &net.v) || at_end(u0, u1, &net.u));
    if !on_end {
        return Ok(false);
    }
    // (an error making the stored spline is no reason to fail the bound: the pair goes on to
    // the existing bisection as on main, and only a cancellation passes up)
    let spline = match crate::surface::surface::exact_pieces::exact_nurbs_surface(k, surface) {
        Ok(spline) => spline,
        Err(e) if e.is_cancelled() => return Err(e),
        Err(_) => return Ok(false),
    };
    Ok(spline
        .as_deref()
        .and_then(|surface| surface.gw_nurb())
        .is_some_and(|stored| {
            stored.u_knots() == net.u.as_slice() && stored.v_knots() == net.v.as_slice()
        }))
}

/// Not upstream (#22930): the third case of [`structured_trim_gap_bound_as`], a bound at equal
/// parameters, `max |C(s) - S(W(s))|` over `range` (with `ψ` the identity, also one of the
/// trim image gap), for a curve and a trim that are chains of rational Bézier segments over
/// the same range ([`bezier_chain`]), on a net that is a chain of rational Bézier patches in
/// both directions, every weight positive. A screw sweep's path on its cylinder piece is one:
/// its trim is the path taken back through the cylinder's net exactly, some 1e-13 from it,
/// where the bisection bounds it under 1e-5 only after some 3000 pieces.
///
/// The bound is taken span by span over the union of the curve's and the trim's breakpoints
/// (#24801: a boolean's trim on a bore's cylinder has 110 segments against its edge curve's
/// 39), each span's part of the curve's segment and of the trim's cut out over it
/// ([`bezier_part`]). On the span `[t_j, t_j+1]` (`s` its fraction), let the trim be
/// `W = (U, V) / Ω` and the patch it lies in `[u_a, u_b] x [v_a, v_b]`, of degrees `p` and
/// `q`, with control points `P_ik` and weights `w_ik`. With `A = U - u_a Ω`, `B = u_b Ω - U`,
/// `E = V - v_a Ω` and `F = v_b Ω - V` (polynomials of the trim's degree `r`), the patch's
/// basis at `W` is `b_ik / ((u_b - u_a)^p (v_b - v_a)^q Ω^(p+q))`, `b_ik = C(p, i) A^i B^(p-i)
/// C(q, k) E^k F^(q-k)`. The common factor cancels, so `S(W) = H / H_w`, `H = Σ w_ik P_ik
/// b_ik`, `H_w = Σ w_ik b_ik`: polynomials of degree `r (p + q)`, in Bernstein form from
/// products of Bernstein forms. With the curve's segment `X / X_w` of degree `d`, `C - S(W) =
/// G / D`, `G = X H_w - H X_w` and `D = X_w H_w`, of degree `d + r (p + q)`. The Bernstein
/// basis is non-negative with sum 1, so `|G| <= max_m |G_m|` and `D >= min_m D_m` over their
/// coefficients, and the gap is at most `max_m |G_m| / min_m D_m` where that minimum is
/// positive. Every coefficient is enclosed in outward-rounded interval arithmetic from the
/// stored data, every point first moved by the segment's first point of the curve (which
/// changes no difference, and keeps the sums small far from the origin).
///
/// The trim's control points must lie in one patch, so that its segment does (convex hull).
/// Where they pass the patch's knots by a rounding (the trim's ends sit on the knots), the
/// segment is bounded for the trim scaled into the patch about its middle `m`,
/// `W~ = m + λ (W - m)` with `λ < 1` (the same weights), plus
/// `|S(W) - S(W~)| <= L_u |u - u~| + L_v |v - v~|`, where `|u - u~| <= (1 - λ) max |u_i - m|`:
/// `u~` lies between `u` and `m`, so the move runs through the spans from the trim's hull to
/// the patch's; the net is continuous across its knots, and `L_u`, `L_v` bound its speed over
/// those patches ([`patch_speeds`]). Only a hull within the patch's neighbours is moved, so
/// that the speeds are taken over a few patches. A trim may pass the net's first or last knot
/// by a rounding only ([`COMPOSED_CUT_PAST`] of the end span; a boolean's trim on a bore's
/// cylinder passes it by an ulp). Its clamped point `W^` lies between `W` and `W~` in the end
/// span, so `|S(W^) - S(W~)| <= L_u |u - u~|` with the end patch's speed; past the end the
/// evaluation runs the end span's polynomial on (`S~`), and `sup |S~(W) - S(W^)|` over the
/// trim's hull is added ([`past_end_slack`], the slack the bisection adds for the same box,
/// [`NetSurface::partials`]), so the bound holds for the point run on and for the clamped one.
/// Further past, a trim is not bounded.
///
/// `Ok(None)` (the caller bisects) for any other structure, a degree past
/// [`COMPOSED_MAX_DEGREE`], or a bound not enclosed.
///
/// # Errors
///
/// The kernel's cancelled status, polled on each span.
pub fn composed_trim_gap_bound(
    k: &Kernel,
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    range: [f64; 2],
) -> Result<Option<f64>> {
    composed_trim_gap_bound_with(k, cn, wn, net, range, None)
}

/// [`composed_trim_gap_bound`], with `refine` each piece's ratio cut down
/// ([`refined_ratio_bound`]); `None` is [`composed_trim_gap_bound`] bit for bit.
///
/// # Errors
///
/// The kernel's cancelled status, polled on each span.
pub fn composed_trim_gap_bound_with(
    k: &Kernel,
    cn: &NurbsCurve,
    wn: &NurbsCurve,
    net: &Nurbs,
    range: [f64; 2],
    refine: Option<Refine>,
) -> Result<Option<f64>> {
    let Some((chains, knots)) = composed_inputs(cn, wn, net, range, refine.is_some()) else {
        return Ok(None);
    };
    // (whether each is a Bézier chain, whose segments are its own points, exactly; else
    // [`composed_inputs`] took it clamped, and each span's segment is worked out when the span
    // comes, [`bezier_segment`])
    let curves = [
        (cn, bezier_chain(&cn.u, cn.p, cn.n)),
        (wn, bezier_chain(&wn.u, wn.p, wn.n)),
    ];
    let [curve, trim] = &chains;
    let [lo, hi] = range;
    let same_ends = curve.first() == trim.first() && curve.last() == trim.last();
    let mut breaks: Vec<f64> = curve.iter().chain(trim).copied().collect();
    // (for unequal outer domains, which both cover `range`, and on the near path (#17740),
    // the spans are cut to `[lo, hi]`; for equal ones, the spans meeting `range` are kept)
    if refine.is_some() || !same_ends {
        breaks.retain(|&x| lo < x && x < hi);
        breaks.extend([lo, hi]);
    }
    breaks.sort_by(f64::total_cmp);
    breaks.dedup();
    let mut worst = 0.0_f64;
    let mut any = false;
    for ends in breaks.windows(2) {
        let &[a, b] = ends else {
            return Ok(None);
        };
        // (only the spans that meet `range`: after a cut, every one)
        if !(a < hi && lo < b) {
            continue;
        }
        k.check_cancelled(OP)?;
        let Some(bound) = composed_segment_bound(net, &knots, &chains, curves, [a, b], refine)
        else {
            return Ok(None);
        };
        worst = worst.max(bound);
        any = true;
    }
    Ok((any && worst.is_finite()).then_some(worst))
}

/// [`composed_trim_gap_bound`] on the span `[a, b]` of the union of the curve's and the trim's
/// breakpoints `chains`, `knots` the net's distinct knots in `u` and `v`: the parts of the
/// curve's segment and of the trim's over it ([`bezier_part`]), each segment worked out from
/// its curve and whether that is a Bézier chain ([`bezier_segment`]).
///
/// A trim part that crosses a knot line of the net (a trim running round a cylinder
/// crosses its quarter lines) is first cut where it crosses, and the curve's part at the
/// same parameter ([`split_bezier`]), so that each piece lies in one patch: scaling the whole
/// part into one patch instead adds the net's speed times the scaling's move, which for a
/// part well past the knot is far above any tolerance (about 0.2 for the trims of a ring
/// of bores in a drum, whose gap is 5e-6, so each was bisected instead). At most
/// [`COMPOSED_MAX_CUTS`] cuts per span; a piece left across a knot is scaled into its patch
/// as before.
fn composed_segment_bound(
    net: &Nurbs,
    knots: &[Vec<f64>; 2],
    [curve, trim]: &[Vec<f64>; 2],
    [(cn, c_chain), (wn, w_chain)]: [(&NurbsCurve, bool); 2],
    [a, b]: [f64; 2],
    refine: Option<Refine>,
) -> Option<f64> {
    // (the segment of a chain on the breakpoints `breaks` that holds the span: the last one
    // that starts at or below `a`, the union holding every breakpoint of both)
    let segment = |breaks: &[f64]| -> Option<[f64; 2]> {
        let j = breaks.partition_point(|&x| x <= a).checked_sub(1)?;
        Some([*breaks.get(j)?, *breaks.get(j + 1)?])
    };
    let (c_span, w_span) = (segment(curve)?, segment(trim)?);
    // (the curve's segment, homogeneous, and the trim's, `(U, V, Ω)`)
    let cw = bezier_segment(cn, c_chain, c_span[0])?;
    let tw: Vec<[Ivl; 3]> = bezier_segment(wn, w_chain, w_span[0])?
        .iter()
        .map(|&[x, y, _, w]| [x, y, w])
        .collect();
    // (the reference point: the curve segment's first point, for every piece of it: a chain's
    // own point, else a point of its enclosure; any point will do, the move changes no
    // difference)
    let [rx, ry, rz, rw] = cw.first()?.map(|c| c.lo);
    let reference = [rx / rw, ry / rw, rz / rw].map(Ivl::from);
    let cw = bezier_part(&cw, c_span, [a, b])?;
    let tw = bezier_part(&tw, w_span, [a, b])?;
    let mut cuts = COMPOSED_MAX_CUTS;
    composed_piece_bound(&cw, tw, net, knots, reference, &mut cuts, refine)
}

/// [`composed_segment_bound`] on one piece of a segment: the curve's homogeneous points `cw`
/// and the trim's `tw` (enclosures of the exact points), cut where the trim crosses a knot
/// line of the net while `cuts` lasts, each part bounded and the larger bound kept.
/// With `refine` the ratio `G / D` is cut down ([`refined_ratio_bound`]).
pub fn composed_piece_bound(
    cw: &[[Ivl; 4]],
    mut tw: Vec<[Ivl; 3]>,
    net: &Nurbs,
    knots: &[Vec<f64>; 2],
    reference: [Ivl; 3],
    cuts: &mut usize,
    refine: Option<Refine>,
) -> Option<f64> {
    if *cuts > 0 {
        if let Some(s) = knot_crossing(&tw, knots) {
            *cuts -= 1;
            let (c0, c1) = split_bezier(cw, s);
            let (t0, t1) = split_bezier(&tw, s);
            // (where a part is not bounded, the piece is bounded uncut, as without the cut)
            if let Some(b0) = composed_piece_bound(&c0, t0, net, knots, reference, cuts, refine) {
                if let Some(b1) = composed_piece_bound(&c1, t1, net, knots, reference, cuts, refine)
                {
                    return Some(b0.max(b1));
                }
            }
        }
    }
    let (p, q) = (net.p, net.q);
    let homogeneous = |pw: &[f64], i: usize| -> Option<[f64; 4]> {
        let s = pw.get(4 * i..4 * i + 4)?;
        Some([*s.first()?, *s.get(1)?, *s.get(2)?, *s.get(3)?])
    };
    let r = tw.len().checked_sub(1)?;
    let [ku, kv] = knots;
    // (#24801: taken before the points are scaled, on the hull as it stands)
    let past = past_end_slack(&tw, net, knots)?;
    let (a, u_reach, u_shift) = fit_in_span(&mut tw, 0, ku)?;
    let (b, v_reach, v_shift) = fit_in_span(&mut tw, 1, kv)?;
    let moved = if u_shift > 0.0 || v_shift > 0.0 {
        let (lu, lv) = patch_speeds(net, knots, u_reach, v_reach)?;
        (Ivl::from(lu) * Ivl::from(u_shift) + Ivl::from(lv) * Ivl::from(v_shift)).hi
    } else {
        0.0
    };
    let (ua, ub) = (Ivl::from(*ku.get(a)?), Ivl::from(*ku.get(a + 1)?));
    let (va, vb) = (Ivl::from(*kv.get(b)?), Ivl::from(*kv.get(b + 1)?));
    // (`A`, `B`, `E` and `F` of [`composed_trim_gap_bound`])
    let (mut ea, mut eb, mut ee, mut ef) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for &[u, v, w] in &tw {
        ea.push(u - ua * w);
        eb.push(ub * w - u);
        ee.push(v - va * w);
        ef.push(vb * w - v);
    }
    let (pa, pb) = (bernstein_powers(&ea, p)?, bernstein_powers(&eb, p)?);
    let (pe, pf) = (bernstein_powers(&ee, q)?, bernstein_powers(&ef, q)?);
    let moved_point = |h: [Ivl; 4]| -> [Ivl; 4] {
        let w = h[3];
        [
            h[0] - reference[0] * w,
            h[1] - reference[1] * w,
            h[2] - reference[2] * w,
            w,
        ]
    };
    let composed = r.checked_mul(p + q)?;
    let mut h = vec![vec![Ivl::from(0.0); composed + 1]; 4];
    // The v polynomials depend only on k. Reuse exactly the same interval
    // coefficients for each u basis product on this knot cell.
    let mut v_polynomials = Vec::new();
    v_polynomials.try_reserve_exact(q.checked_add(1)?).ok()?;
    for k in 0..=q {
        v_polynomials.push(bernstein_product(pe.get(k)?, pf.get(q - k)?)?);
    }
    for i in 0..=p {
        let bu = bernstein_product(pa.get(i)?, pb.get(p - i)?)?;
        let cu = Ivl::from(binomial(p, i)?);
        for (k, bv) in v_polynomials.iter().enumerate() {
            let c = cu * Ivl::from(binomial(q, k)?);
            let basis = bernstein_product(&bu, bv)?;
            let at = (a * p + i).checked_mul(net.nv)?.checked_add(b * q + k)?;
            let point = moved_point(homogeneous(&net.pw, at)?.map(Ivl::from));
            for (hd, &coord) in h.iter_mut().zip(point.iter()) {
                let coord = coord * c;
                for (slot, &x) in hd.iter_mut().zip(basis.iter()) {
                    *slot = *slot + coord * x;
                }
            }
        }
    }
    let mut x: Vec<Vec<Ivl>> = (0..4).map(|_| Vec::new()).collect();
    for &h in cw {
        let point = moved_point(h);
        for (xd, &coord) in x.iter_mut().zip(point.iter()) {
            xd.push(coord);
        }
    }
    let (hw, xw) = (h.get(3)?, x.get(3)?);
    let mut g: Vec<Vec<Ivl>> = Vec::with_capacity(3);
    for dim in 0..3 {
        let left = bernstein_product(x.get(dim)?, hw)?;
        let right = bernstein_product(h.get(dim)?, xw)?;
        g.push(
            left.iter()
                .zip(right.iter())
                .map(|(&l, &r)| l - r)
                .collect(),
        );
    }
    let den = bernstein_product(xw, hw)?;
    let ratio = if let Some(refine) = refine {
        // (the moves are added to the ratio's bound: its own target is what they leave)
        let target = (Ivl::from(refine.target) - Ivl::from(moved) - Ivl::from(past)).lo;
        refined_ratio_bound(&g, &den, Refine { target, ..refine })?
    } else {
        let least = den.iter().map(|c| c.lo).fold(f64::INFINITY, f64::min);
        if !(least > 0.0 && least.is_finite()) {
            return None;
        }
        let (gx, gy, gz) = (g.first()?, g.get(1)?, g.get(2)?);
        let mut most = 0.0_f64;
        for ((&x, &y), &z) in gx.iter().zip(gy.iter()).zip(gz.iter()) {
            most = most.max(norm_upper(V3 { x, y, z })?);
        }
        (Ivl::from(most) / Ivl::from(least)).hi
    };
    let bound = (Ivl::from(ratio) + Ivl::from(moved) + Ivl::from(past)).hi;
    bound.is_finite().then_some(bound)
}

/// Not upstream (#24801): for [`composed_piece_bound`], how far the surface at a trim point
/// past the net's end can be from the surface at the clamped point, over the hull of the trim
/// piece's points `tw`: 0 for a hull in the net. Past the end, the evaluation runs the end
/// span's polynomial on (`S~`), while the bisection reads the surface at the clamped point
/// `W^` with a slack ([`NetSurface::partials`]); the composed bound with the move into the
/// span is one on `|C - S(W^)|`, and with this slack, `sup |S~(W) - S(W^)|` from the first
/// partials of `S~` enclosed over the hull, it is one on `|C - S~(W)|` too, whichever reading
/// a caller takes. `None` where the hull is not enclosed (a weight running to zero past the
/// end: no bound).
fn past_end_slack(tw: &[[Ivl; 3]], net: &Nurbs, [ku, kv]: &[Vec<f64>; 2]) -> Option<f64> {
    let hull = |c: usize| -> Option<Ivl> {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for t in tw {
            let x = coordinate(*t.get(c)?, *t.get(2)?);
            lo = lo.min(x.lo);
            hi = hi.max(x.hi);
        }
        (lo.is_finite() && hi.is_finite() && lo <= hi).then(|| Ivl::new(lo, hi))
    };
    let (u, v) = (hull(0)?, hull(1)?);
    let inside =
        |x: Ivl, k: &[f64]| -> Option<bool> { Some(*k.first()? <= x.lo && x.hi <= *k.last()?) };
    if inside(u, ku)? && inside(v, kv)? {
        return Some(0.0);
    }
    let surface = NetSurface {
        net: net.clone(),
        ends: EndContinuation::default(),
        offset: None,
        far_from_origin: is_far_from_origin(net),
        memo: Box::default(),
        def: None,
    };
    let w = V3 {
        x: u,
        y: v,
        z: Ivl::from(0.0),
    };
    let (_, slack) = surface.partials(&[w], 1, 0).ok()?;
    slack.is_finite().then_some(slack)
}

/// The bisection of [`curve_face_gap_bound_within`], counting in `pieces` the pieces it
/// bounds.
///
/// # Errors
///
/// Those of [`curve_face_gap_bound_within`].
pub fn bisected_face_gap_bound(
    k: &Kernel,
    brep: &crate::topology::Brep,
    face: crate::topology::FaceId,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    pieces: &Cell<usize>,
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
    bisected_surface_gap_bound(
        k,
        &surface,
        &rec.uv_domain,
        curve,
        range,
        floor,
        [enough, over],
        pieces,
        false,
        false,
    )
}

/// The bisection of [`bisected_face_gap_bound`] against `surface` (a copy for evaluation)
/// with its nearest points dropped in `domain`; with `exact_offset`, through
/// [`NetSurface::of_exact`] where [`NetSurface::of`] gives no net. With `stopped_unenclosed`, a
/// piece the depth or piece budget stops open with its bound past `over` (no end value past it)
/// gives `None`, not infinite ([`curve_surface_gap_bound_within`]).
///
/// # Errors
///
/// Those of [`curve_face_gap_bound_within`] but for the face lookup.
#[allow(clippy::too_many_arguments)]
pub fn bisected_surface_gap_bound(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    curve: &BSplineCurve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    pieces: &Cell<usize>,
    exact_offset: bool,
    stopped_unenclosed: bool,
) -> Result<Option<f64>> {
    use crate::error::ignored;
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;

    let [lo, hi] = range;
    if !(lo.is_finite() && hi.is_finite() && lo < hi && floor.is_finite() && floor >= 0.0) {
        return Ok(None);
    }
    let Ok(cn) = NurbsCurve::of(curve) else {
        return Ok(None);
    };
    let (Some(&d0), Some(&d1)) = (cn.u.get(cn.p), cn.u.get(cn.n)) else {
        return Ok(None);
    };
    if !(d0 <= lo && hi <= d1) {
        return Ok(None);
    }
    let evaluated = Curve::from(curve.clone_exact());
    // (the nearest point of the curve's point at `t`, from `guess`; `None` where it is not found)
    let drop_at = |t: f64, guess: Option<Point2>| -> Result<Option<Point2>> {
        let Some(point) =
            ignored(evaluated.evaluate(k, t, 0, true, false))?.and_then(|d| d.into_iter().next())
        else {
            return Ok(None);
        };
        let opts = DropPointOptions {
            guess_uv: guess,
            ..DropPointOptions::default()
        };
        let drop = ignored(surface.drop_point::<NoObject>(k, point, domain, &opts))?;
        Ok(drop.filter(|d| d.success).map(|d| d.result_uv))
    };
    // (not upstream, tangency-labs/solidcraft#23213) a straight curve on a ruled net is bounded
    // by one piece between its ends' nearest points first, as the plane bound is taken first
    // ([`ruled_line_gap_bound`]): taken where it is within `enough`, else the bisection below
    // (only where the caller asks whether it is within a finite `enough`, as for the plane bound)
    if enough.is_finite() && line_on_ruled_net(k, surface, &cn, lo, hi)? {
        if let (Some(a), Some(b)) = (drop_at(lo, None)?, drop_at(hi, None)?) {
            if let Some(g) = ruled_line_gap_bound(k, surface, &cn, [lo, hi], [a, b])? {
                if g <= enough && g <= over {
                    pieces.set(pieces.get() + 1);
                    return Ok(Some(g));
                }
            }
        }
    }
    // The first pieces' ends: equally spaced, and every kink of the curve, so no first piece
    // has a corner inside it ([`certified_gap`]); their nearest points are followed from the
    // middle out to each end, each drop started from its neighbour's ([`correspondence`]).
    let mut cuts: Vec<f64> = (0..=FIRST_PIECES)
        .map(|j| {
            if j == FIRST_PIECES {
                hi
            } else {
                lo + (hi - lo) * (j as f64) / (FIRST_PIECES as f64)
            }
        })
        .collect();
    cuts.extend(kinks(&cn, lo, hi));
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let n = cuts.len();
    let mid = n / 2;
    let mut feet: Vec<Option<Point2>> = vec![None; n];
    let order = (mid..n)
        .map(|i| (i, (i > mid).then(|| i - 1)))
        .chain((0..mid).rev().map(|i| (i, Some(i + 1))));
    for (i, from) in order {
        let Some(&t) = cuts.get(i) else {
            return Ok(None);
        };
        let guess = from.and_then(|j| feet.get(j).copied().flatten());
        let Some(uv) = drop_at(t, guess)? else {
            return Ok(None);
        };
        if let Some(slot) = feet.get_mut(i) {
            *slot = Some(uv);
        }
    }
    let feet: Vec<Point2> = feet.into_iter().flatten().collect();
    let feet_box = uv_window(&feet);
    // (tangency-labs/solidcraft#29124) an offset of a surface with an exact net is bounded
    // through that net, as [`point_face_gap_bound`] bounds a point against it
    let net = match NetSurface::of(k, surface, &feet)? {
        Some(net) => Some(net),
        None if exact_offset => match NetSurface::of_exact(k, surface, &feet)? {
            Some(net) => Some(net),
            // (#20432) an offset of a chamfer or a round evaluated by its definition
            None => NetSurface::of_definition_offset(k, surface, &feet)?,
        },
        None => None,
    };
    let Some(net) = net else {
        return Ok(None);
    };
    // (the bound of the curve data `cn` against the net `net`, with the pieces closing at
    // `enough`; infinite past `over_limit`, paired with the UV box of all endpoints visited)
    let run = |cn: &NurbsCurve,
               net: &NetSurface,
               enough: f64,
               over_limit: f64,
               centre: bool|
     -> Result<Option<(f64, Option<UvBox>)>> {
        // (each piece with its ends' nearest points, its depth and its parent's slack, infinite
        // for a first piece)
        let mut stack: Vec<(f64, f64, [Point2; 2], u32, f64)> = Vec::new();
        let mut used_box: Option<UvBox> = feet_box;
        for (ts, ws) in cuts.windows(2).zip(feet.windows(2)) {
            if let ([a, b], [wa, wb]) = (ts, ws) {
                stack.push((*a, *b, [*wa, *wb], 0, f64::INFINITY));
                uv_box_add(&mut used_box, *wa);
                uv_box_add(&mut used_box, *wb);
            }
        }
        stack.reverse();
        let mut worst = 0.0_f64;
        let mut made = stack.len();
        let mut seen = f64::NEG_INFINITY;
        // (the pieces on the stack worked out ahead beside each other, on copies of the net:
        // the same bounds, bit for bit, [`StackAhead`])
        let copies = NetCopies::new();
        let mut ahead = StackAhead::new(k);
        let piece_on = |net: &NetSurface, a: f64, b: f64, ends: [Point2; 2]| {
            surface_piece(cn, [a, b], net, ends, a, b, centre)
        };
        while let Some((a, b, ends, depth, parent)) = stack.pop() {
            k.check_cancelled(OP)?;
            let mid = 0.5 * (a + b);
            let last = depth >= surface_bisection_depth()
                || !(a < mid && mid < b)
                || made + 2 > MAX_PIECES;
            let mut slack = f64::INFINITY;
            pieces.set(pieces.get() + 1);
            match ahead.take(k, (a, b, ends), &stack, net, &copies, &piece_on) {
                Ok(Some(p)) => {
                    let bound = (Ivl::from(p.ends) + Ivl::from(p.with_slack)).hi;
                    seen = seen.max(p.ends);
                    if seen > over_limit {
                        return Ok(Some((f64::INFINITY, used_box)));
                    }
                    // (while the bound may still be at most `enough`, a piece above it is cut on)
                    let (relative, at_least) = if seen <= enough {
                        (0.0, 0.0)
                    } else {
                        (CLOSE_RELATIVE, floor)
                    };
                    let closed =
                        bound <= enough || bound <= seen || p.closes(parent, relative, at_least);
                    if last || closed {
                        if bound > over_limit {
                            // a piece the depth or piece budget stopped open, no end value
                            // past `over_limit`: its bound is loose, not the gap's; with
                            // `stopped_unenclosed` the gap is not enclosed rather than shown
                            // past `over`
                            if stopped_unenclosed && !closed {
                                return Ok(None);
                            }
                            return Ok(Some((f64::INFINITY, used_box)));
                        }
                        worst = worst.max(bound);
                        continue;
                    }
                    slack = p.slack;
                }
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // a box past the net, on a knot line of too low a continuity: a smaller piece may
                // clear it; at the bottom the gap is not enclosed
                Ok(None) | Err(_) => {
                    if last {
                        return Ok(None);
                    }
                }
            }
            let [wa, wb] = ends;
            let straight = Point2::new(0.5 * (wa.x + wb.x), 0.5 * (wa.y + wb.y));
            let wm = drop_at(mid, Some(straight))?.unwrap_or(straight);
            uv_box_add(&mut used_box, wm);
            made += 2;
            stack.push((mid, b, [wm, wb], depth + 1, slack));
            stack.push((a, mid, [wa, wm], depth + 1, slack));
        }
        Ok(worst.is_finite().then_some((worst, used_box)))
    };
    // (#20373 review r4: the pieces bound the net's image; the net's own distance to the
    // surface ([`bisection_residual`]) is taken off `enough` and added to the bound, rounded
    // up, so a bound past the net's is not taken for the surface's. Limit a cone's residual to
    // the UV box the pieces actually visit, recomputed if intermediate drops widen it.)
    let Some(to_surface) = bisection_residual(k, surface, &net, feet_box)? else {
        return Ok(None);
    };
    let with_surface_residual = |b: f64, used_box: Option<UvBox>| -> Result<Option<f64>> {
        if b == f64::INFINITY {
            return Ok(Some(f64::INFINITY));
        }
        let res = if used_box == feet_box {
            to_surface
        } else {
            let Some(r) = bisection_residual(k, surface, &net, used_box)? else {
                return Ok(None);
            };
            r
        };
        if res == 0.0 {
            return Ok(Some(if b > over || !b.is_finite() {
                f64::INFINITY
            } else {
                b
            }));
        }
        let bound = (Ivl::from(b) + Ivl::from(res)).hi;
        Ok(Some(if bound > over || !bound.is_finite() {
            f64::INFINITY
        } else {
            bound
        }))
    };
    let net_enough = if to_surface > 0.0 {
        (Ivl::from(enough) - Ivl::from(to_surface)).lo
    } else {
        enough
    };
    let net_over = if to_surface > 0.0 {
        (Ivl::from(over) - Ivl::from(to_surface)).lo
    } else {
        over
    };
    // (#22467: when the caller only needs to prove the gap is within a finite `enough` and the
    // pair is far from the origin, try a centred pass capped at `target` first so exact
    // far-origin curves close without exhausting `MAX_PIECES` before `recentred_retry`. Any
    // curve whose true gap exceeds `enough` aborts on the endpoint check and falls through to
    // the uncentred pass, keeping exact raised tolerances bit-exact.)
    let target = net_enough.min(net_over);
    if net_enough.is_finite()
        && target > 0.0
        && (net.far_from_origin || curve_is_far_from_origin(&cn))
    {
        if let Some((b, used_box)) = run(&cn, &net, net_enough, target, true)? {
            if b.is_finite() && b <= target {
                if let Some(bound) = with_surface_residual(b, used_box)? {
                    if bound.is_finite() && bound <= enough && bound <= over {
                        return Ok(Some(bound));
                    }
                }
            }
        }
    }
    let first = match run(&cn, &net, net_enough, over, false)? {
        Some((b, used_box)) => with_surface_residual(b, used_box)?,
        None => None,
    };
    if first.is_some_and(|g| g <= enough) {
        return Ok(first);
    }
    recentred_retry(first, [enough, over], &cn, &net, |cn, net, moved_enough| {
        let moved_net_enough = if to_surface > 0.0 {
            (Ivl::from(moved_enough) - Ivl::from(to_surface)).lo
        } else {
            moved_enough
        };
        let Some((b, used_box)) = run(cn, net, moved_net_enough, over, false)? else {
            return Ok(None);
        };
        with_surface_residual(b, used_box)
    })
}

/// Not upstream (tangency-labs/solidcraft#23213): whether `cn` over `[lo, hi]` is one
/// polynomial span (no knot inside the range) and straight there ([`straight_over`]: a line,
/// of whatever degree its B-spline has) and `surface`'s net is of
/// degree 1 in `u` or in `v`: a ruled net, each of whose iso lines in that direction is a
/// straight segment (a plane's, a cylinder's or a cone's rulings, an extrusion's). There
/// [`bisected_surface_gap_bound`] first takes the one piece between the curve's ends
/// ([`ruled_line_gap_bound`]). Only whether that is tried depends on it, never the bound's
/// soundness: `dist(C, S) <= |C - S(W)|` for any `W`.
///
/// For a line lying along a ruling, its ends' nearest points `(u, v0)` and `(u, v1)` are on
/// that ruling and the straight map between them runs along it: `S(W)` is then the ruling
/// itself (the net's points along a degree-1 direction are affine in its parameter where the
/// two rows' weights agree), `g = C - S(W)` is linear where the line's parameter is (its
/// control points evenly spaced, as a line's B-spline has them), its second derivative
/// vanishes up to rounding, and the one piece is bounded by its ends. The bisection's start
/// (thirty-two pieces, each end's nearest point dropped) costs thirty-three drops and as many
/// piece bounds on an edge whose bound already holds from its two ends.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn line_on_ruled_net(
    k: &Kernel,
    surface: &Surface,
    cn: &NurbsCurve,
    lo: f64,
    hi: f64,
) -> Result<bool> {
    // (one polynomial span only: no knot strictly inside the range, of any multiplicity, since
    // across one the curve's derivatives may jump, which the one piece's second-order term does
    // not see; such a curve is bisected as before)
    if cn.u.iter().any(|&x| lo < x && x < hi) || !straight_over(cn, lo, hi) {
        return Ok(false);
    }
    Ok(NetSurface::of(k, surface, &[])?.is_some_and(|s| s.net.p == 1 || s.net.q == 1))
}

/// Not upstream (tangency-labs/solidcraft#23213): the bound of the one piece `range` of the
/// curve data `cn` against `surface`'s net, matched to it by the straight map between the
/// nearest points `feet` of its ends ([`surface_piece`]: the larger end value plus the
/// second-order term), with the net's own distance to the surface added
/// ([`bisection_residual`]), rounded up: the bisection's bound of that piece, so proved as it
/// is. For a straight curve along a ruling of a ruled net ([`line_on_ruled_net`]) the second
/// term vanishes up to rounding and the bound is the ends'. `None` where the net or a piece
/// enclosure is not had.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
fn ruled_line_gap_bound(
    k: &Kernel,
    surface: &Surface,
    cn: &NurbsCurve,
    range: [f64; 2],
    feet: [Point2; 2],
) -> Result<Option<f64>> {
    let [lo, hi] = range;
    let Some(net) = NetSurface::of(k, surface, &feet)? else {
        return Ok(None);
    };
    let piece = match surface_piece(cn, range, &net, feet, lo, hi, true) {
        Ok(Some(p)) => p,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(None) | Err(_) => return Ok(None),
    };
    let Some(to_surface) = bisection_residual(k, surface, &net, uv_window(&feet))? else {
        return Ok(None);
    };
    let bound = (Ivl::from(piece.ends) + Ivl::from(piece.with_slack) + Ivl::from(to_surface)).hi;
    Ok(bound.is_finite().then_some(bound))
}

/// The bound of one piece `[a, b]` of the curve against the surface `s`, matched to it by the
/// straight map from `range` onto `[w0, w1]` ([`target_piece`]'s surface target): the larger
/// end value plus `h^2 / 8 sup |g''|` with the surface's slack past its net, or the Lipschitz
/// form `h sup |g'|` where the box crosses a knot line the surface is only C^0 across. `None`
/// when some enclosure is not finite.
pub fn surface_piece(
    cn: &NurbsCurve,
    range: [f64; 2],
    s: &NetSurface,
    [w0, w1]: [Point2; 2],
    a: f64,
    b: f64,
    centre: bool,
) -> Result<Option<PieceBound>> {
    let mut ends = 0.0_f64;
    for t in [a, b] {
        let at = Ivl::from(t);
        let Some(c0) = curve_derivs_over(cn, at, 0, None)?.first().copied() else {
            return Ok(None);
        };
        let w = V3 {
            x: clamp_ivl(along(at, range, [w0.x, w1.x]), w0.x, w1.x),
            y: clamp_ivl(along(at, range, [w0.y, w1.y]), w0.y, w1.y),
            z: Ivl::from(0.0),
        };
        let q = s.partials(&[w], 0, 0)?.0.at(0, 0);
        let Some(g) = norm_upper(minus(c0, q)) else {
            return Ok(None);
        };
        ends = ends.max(g);
    }
    let span = Ivl::new(a, b);
    let h = Ivl::from(b) - Ivl::from(a);
    let cd = if centre {
        curve_derivs_for_gap(cn, span, 2)?
    } else {
        curve_derivs_over(cn, span, 2, None)?
    };
    let (Some(c1), Some(c2)) = (cd.get(1).copied(), cd.get(2).copied()) else {
        return Ok(None);
    };
    let (u1, v1) = (slope(range, [w0.x, w1.x]), slope(range, [w0.y, w1.y]));
    let w = V3 {
        x: clamp_ivl(along(span, range, [w0.x, w1.x]), w0.x, w1.x),
        y: clamp_ivl(along(span, range, [w0.y, w1.y]), w0.y, w1.y),
        z: Ivl::from(0.0),
    };
    let surf_centre = centre && s.far_from_origin;
    // (S o w)'' = S_uu u'^2 + 2 S_uv u'v' + S_vv v'^2 where the surface is C^1
    // across every knot line the box crosses; else g is Lipschitz, with the
    // one-sided first partials hulled
    let term = match s.partials_with(&[w], 2, 1, surf_centre) {
        Ok((p, slack)) => {
            let mut swpp = scaled(p.at(2, 0), u1 * u1);
            swpp = plus(swpp, scaled(p.at(1, 1), Ivl::from(2.0) * u1 * v1));
            swpp = plus(swpp, scaled(p.at(0, 2), v1 * v1));
            let Some(m) = norm_upper(minus(c2, swpp)) else {
                return Ok(None);
            };
            (h * h * Ivl::from(m) * Ivl::from(0.125), slack)
        }
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => {
            let (p, slack) = s.partials_with(&[w], 1, 0, surf_centre)?;
            let sw = plus(scaled(p.at(1, 0), u1), scaled(p.at(0, 1), v1));
            let Some(m) = norm_upper(minus(c1, sw)) else {
                return Ok(None);
            };
            (h * Ivl::from(m), slack)
        }
    };
    Ok(PieceBound::with(ends, term.0, term.1))
}

/// The curve parameter near `guess` (within `[lo, hi]`) of the curve point nearest `target`,
/// by a few Newton steps, with the curve's speed there; the guess itself where a step fails.
/// The parameter returned is the one of the steps' points (the guess included) nearest
/// `target`: where the curve is slow, a step can overshoot to a far stretch of it, and a
/// point of `ψ` there pulls `C(ψ)` off the image (#18166, `brep_mirror` `mat0094`).
pub fn nearest_param(
    k: &Kernel,
    curve: &Curve,
    target: crate::math::Point3,
    guess: f64,
    [lo, hi]: [f64; 2],
) -> Result<(f64, f64)> {
    use crate::error::ignored;
    let mut t = guess;
    // (parameter, distance, speed) of the nearest point so far
    let mut best = (guess, f64::INFINITY, 0.0);
    for step in 0..=NEAREST_STEPS {
        let Some(d) = ignored(curve.evaluate(k, t, 1, true, false))? else {
            break;
        };
        let (Some(&c0), Some(&c1)) = (d.first(), d.get(1)) else {
            break;
        };
        let den = c1.dot(c1);
        let dist = c0.distance(target);
        if dist < best.1 {
            best = (t, dist, den.sqrt());
        }
        let next = t + (target - c0).dot(c1) / den;
        if step == NEAREST_STEPS || !(den > 0.0 && next.is_finite()) {
            break;
        }
        t = next.max(lo).min(hi);
    }
    Ok((best.0, best.2))
}

/// The reparametrisation `ψ` of the curve onto the trim's parameter `s` over `range`: the C^1
/// cubic [`hermite_psi`] through points `(s_i, t_i)`, `t_i` the parameter of the curve point
/// nearest the trim image at `s_i` (a few Newton steps), `ψ(lo) = lo` and `ψ(hi) = hi`. The
/// points are uniform and cut each span between the `knots` (the curve's and the trim's) into
/// [`PSI_PER_SPAN`], and a gap between
/// two is halved where the nearest parameter at its middle is off their mean by more than
/// `refine` along the curve (a trim image that runs ahead or behind the curve over a short
/// stretch), up to [`PSI_MAX_POINTS`] and [`PSI_MAX_DEPTH`]. The built `ψ` is then checked at
/// each gap's middle and refined where `C(ψ)` there is farther from the image than at both of
/// the gap's ends by more than `refine`, in at most [`PSI_MAX_DEPTH`] rounds. Neither halves a
/// gap below twice the piece of [`PSI_MIN_GAP_LEVELS`]: where the nearest parameter jumps (the
/// trim's image leaves one stretch of the curve for another, #18166 `feature_executive`
/// `single_face_fillet1019_8`), halving would chase the jump down to a gap a few units in the
/// last place wide, and `ψ`'s steep step there would hold the bound at 15. Any `ψ` gives a
/// bound; this one keeps `C(ψ(s))` near the image point at `s`, so the bound measures the
/// distance between the two curves, not how far apart their common parameters slip. `None`
/// when it cannot be built.
pub fn reparametrisation(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    [lo, hi]: [f64; 2],
    knots: &[f64],
    refine: f64,
) -> Result<Option<NurbsCurve>> {
    use crate::error::ignored;

    let image = |si: f64| -> Result<Option<crate::math::Point3>> {
        let Some(w) = ignored(uv.evaluate_point(k, si))? else {
            return Ok(None);
        };
        ignored(surface.evaluate_point(k, Point2::new(w.x, w.y)))
    };
    // the first points: uniform, and each knot span of the trim and of the curve (on the
    // curve's parameter, close to the trim's) cut into a few, where the image can turn
    let uniform = CORRESPONDENCE_POINTS - 1;
    let mut breaks: Vec<f64> = vec![lo];
    breaks.extend(knots.iter().copied().filter(|&x| lo < x && x < hi));
    breaks.push(hi);
    breaks.sort_by(f64::total_cmp);
    breaks.dedup();
    let mut at: Vec<f64> = (0..uniform)
        .map(|i| lo + (hi - lo) * (i as f64) / (uniform as f64))
        .collect();
    if (breaks.len() - 1) * PSI_PER_SPAN + uniform < PSI_MAX_POINTS {
        for w in breaks.windows(2) {
            if let [a, b] = w {
                at.extend(
                    (0..PSI_PER_SPAN).map(|j| a + (b - a) * (j as f64) / (PSI_PER_SPAN as f64)),
                );
            }
        }
    }
    at.push(hi);
    at.retain(|&x| lo <= x && x <= hi);
    at.sort_by(f64::total_cmp);
    // (a knot at a uniform point, rounded apart by a few units in the last place: two points
    // that close, each with its own nearest parameter, would make `ψ` all but vertical there;
    // the ends stay `lo` and `hi`)
    at.dedup_by(|x, prev| *x - *prev <= 4.0 * f64::EPSILON * x.abs().max(prev.abs()));
    if let Some(last) = at.last_mut() {
        *last = hi;
    }
    if at.len() < 2 {
        at = vec![lo, hi];
    }
    let n = at.len();
    // the narrowest gap halving makes: a bisection piece `PSI_MIN_GAP_LEVELS` above its deepest
    let min_gap =
        (hi - lo) / (FIRST_PIECES as f64) / f64::from(1_u32 << (MAX_DEPTH - PSI_MIN_GAP_LEVELS));
    let mut first: Vec<(f64, f64)> = Vec::new();
    for (i, &si) in at.iter().enumerate() {
        k.check_cancelled(OP)?;
        let Some(p) = image(si)? else {
            return Ok(None);
        };
        let t = if i == 0 {
            lo
        } else if i + 1 == n {
            hi
        } else {
            nearest_param(k, curve, p, si, [lo, hi])?.0
        };
        first.push((si, t));
    }
    let mut points: Vec<(f64, f64)> = first.iter().take(1).copied().collect();
    let mut count = n;
    for pair in first.windows(2) {
        let [a, b] = pair else {
            return Ok(None);
        };
        let mut stack = vec![(*a, *b, 0_u32)];
        while let Some((a, b, depth)) = stack.pop() {
            let m = 0.5 * (a.0 + b.0);
            if depth < PSI_MAX_DEPTH
                && count < PSI_MAX_POINTS
                && b.0 - a.0 >= 2.0 * min_gap
                && a.0 < m
                && m < b.0
            {
                k.check_cancelled(OP)?;
                let guess = 0.5 * (a.1 + b.1);
                let Some(p) = image(m)? else {
                    return Ok(None);
                };
                let (tm, speed) = nearest_param(k, curve, p, guess, [lo, hi])?;
                if (tm - guess).abs() * speed > refine {
                    count += 1;
                    stack.push(((m, tm), b, depth + 1));
                    stack.push((a, (m, tm), depth + 1));
                    continue;
                }
            }
            points.push(b);
        }
    }
    // The halving above compares the nearest parameter at a gap's middle with the mean of its
    // ends, but `ψ` is a cubic whose slopes come from the neighbouring points: a gap whose ends
    // are on the correspondence can still bow off it (a slope set to zero where the points turn
    // back over a sub-micron knot span leaves the next gap lagging by 4/27 of its width, #18166).
    // So the built `ψ` is checked at each gap's middle: where `C(ψ)` there is farther from the
    // image than at both of the gap's ends by more than `refine`, it bows the gap's `g` above
    // what its end values show, and the nearest point found from `ψ` is added. The test is on
    // the distance, not the parameter: where the parameter is off but the distance is not (the
    // last gap, where `ψ(hi) = hi` holds `ψ` to the curve's end while the image's nearest point
    // is short of it), a point would only make `ψ` steeper and its second-order term larger.
    // `ψ` is rebuilt until no middle bows, in at most [`PSI_MAX_DEPTH`] rounds.
    let Some(mut psi) = hermite_psi(&points, [lo, hi]) else {
        return Ok(None);
    };
    // |C(ψ(s)) - S(W(s))| in double arithmetic (only steering), with `ψ(s)` and the image point
    // (`ψ(s)` by `psi_at`, not enclosed: a reparametrisation's checks are a thousand of these
    // per trim, and only which points it gets, never whether its bound holds, depends on them)
    let off = |psi: &NurbsCurve, si: f64| -> Result<Option<(f64, f64, crate::math::Point3)>> {
        let Some(at) = psi_at(psi, si, [lo, hi]) else {
            return Ok(None);
        };
        let (Some(p), Some(c)) = (image(si)?, ignored(curve.evaluate_point(k, at))?) else {
            return Ok(None);
        };
        Ok(Some((c.distance(p), at, p)))
    };
    // (each gap's piece of `ψ` depends only on a few points around it, so a round checks only
    // the gaps a point added in the round before can have changed (`dirty`): the others have
    // the same piece, bit for bit, and did not bow; and a point's own distance, which two
    // gaps share, is found once a round (`ends`))
    let mut dirty = vec![true; points.len().saturating_sub(1)];
    for _ in 0..PSI_MAX_DEPTH {
        let mut extra: Vec<(f64, f64)> = Vec::new();
        let mut ends: Vec<Option<f64>> = vec![None; points.len()];
        let mut end_off = |psi: &NurbsCurve, i: usize, s: f64| -> Result<Option<f64>> {
            if let Some(&Some(d)) = ends.get(i) {
                return Ok(Some(d));
            }
            let d = off(psi, s)?.map(|x| x.0);
            if let (Some(slot), Some(d)) = (ends.get_mut(i), d) {
                *slot = Some(d);
            }
            Ok(d)
        };
        for (i, pair) in points.windows(2).enumerate() {
            let [a, b] = pair else {
                return Ok(None);
            };
            let m = 0.5 * (a.0 + b.0);
            if !(b.0 - a.0 >= 2.0 * min_gap && a.0 < m && m < b.0) {
                continue;
            }
            if count >= PSI_MAX_POINTS {
                break;
            }
            if dirty.get(i) != Some(&true) {
                continue;
            }
            k.check_cancelled(OP)?;
            let (Some(da), Some(db), Some((dm, at, p))) = (
                end_off(&psi, i, a.0)?,
                end_off(&psi, i + 1, b.0)?,
                off(&psi, m)?,
            ) else {
                return Ok(None);
            };
            // (refined only where the middle is farther than both ends by `refine`; a NaN
            // anywhere is no reason to)
            if dm.partial_cmp(&(da.max(db) + refine)) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let (tm, _) = nearest_param(k, curve, p, at, [lo, hi])?;
            count += 1;
            extra.push((m, tm));
        }
        if extra.is_empty() {
            break;
        }
        // (points added, flagged, merged in order: each extra point lies inside its own gap)
        let mut merged: Vec<((f64, f64), bool)> = points.iter().map(|&x| (x, false)).collect();
        merged.extend(extra.into_iter().map(|x| (x, true)));
        merged.sort_by(|x, y| x.0 .0.total_cmp(&y.0 .0));
        points = merged.iter().map(|x| x.0).collect();
        // gap `i` (points `i`, `i + 1`) is checked again where a point from `i - 3` to `i + 4`
        // is new: its piece's control values come from the pieces either side of it, whose
        // slopes reach one point further (`i - 2` to `i + 3`), and an end's distance may be
        // taken on the piece before it
        dirty = (0..points.len().saturating_sub(1))
            .map(|i| {
                merged
                    .get(i.saturating_sub(3)..(i + 5).min(merged.len()))
                    .is_some_and(|w| w.iter().any(|x| x.1))
            })
            .collect();
        let Some(rebuilt) = hermite_psi(&points, [lo, hi]) else {
            return Ok(None);
        };
        psi = rebuilt;
    }
    Ok(Some(psi))
}

/// Methods of [`TrimPair`] that need more than its own crate has.
pub trait TrimPairInGeometry8: Sized {
    fn of(
        k: &Kernel,
        surface: &Surface,
        curve: &Curve,
        uv: &Curve,
        given4: [f64; 2],
    ) -> Result<Option<Self>>;
}

impl TrimPairInGeometry8 for TrimPair {
    /// The data of `curve` over `range` against `surface` through the UV trim `uv`; `None`
    /// where `range` is not a finite interval within both curves' domains, the surface has no
    /// exact net ([`NetSurface::of_exact`]: its own, or an offset's base's), a curve no exact
    /// data, or the trim is not evaluated exactly.
    ///
    /// # Errors
    ///
    /// The kernel's unported and cancelled statuses.
    fn of(
        k: &Kernel,
        surface: &Surface,
        curve: &Curve,
        uv: &Curve,
        [lo, hi]: [f64; 2],
    ) -> Result<Option<Self>> {
        use crate::error::ignored;

        if !(lo.is_finite() && hi.is_finite() && lo < hi) {
            return Ok(None);
        }
        k.check_cancelled(OP)?;
        let (Some((cn, c_slack)), Some((wn, w_slack))) =
            (exact_curve_data(curve, false)?, exact_curve_data(uv, true)?)
        else {
            return Ok(None);
        };
        // A trim's own rounding (a line's) moves its parameters, not a point: no bound follows from
        // it, so only an exactly evaluated trim is enclosed.
        if w_slack != 0.0 {
            return Ok(None);
        }
        let within = |n: &NurbsCurve| match (n.u.get(n.p), n.u.get(n.n)) {
            (Some(&d0), Some(&d1)) => d0 <= lo && hi <= d1,
            _ => false,
        };
        if !(within(&cn) && within(&wn)) {
            return Ok(None);
        }
        let mut probes = Vec::new();
        for i in 0..TRIM_PROBES {
            let t = if i + 1 == TRIM_PROBES {
                hi
            } else {
                lo + (hi - lo) * (i as f64) / ((TRIM_PROBES - 1) as f64)
            };
            let Some(p) = ignored(uv.evaluate_point(k, t))? else {
                return Ok(None);
            };
            probes.push(Point2::new(p.x, p.y));
        }
        let Some(net) = NetSurface::of_exact(k, surface, &probes)? else {
            return Ok(None);
        };
        // (the net is the exact net of `surface`, or of an offset's base: the digest is kept
        // on that surface, which reads the same net bits on every call, so the digest of the
        // net read now is the one kept)
        let net_digest = k.memoize_curve_caches.then(|| {
            let owner = match surface.kind() {
                crate::surface::surface::SurfaceKind::OffsetSurface(off) => off.base_surface(),
                _ => surface,
            };
            owner.exact_net_digest(|| net_digest(&net.net))
        });
        Ok(Some(Self {
            cn,
            c_slack,
            wn,
            net,
            net_digest,
            grid_residual: None,
        }))
    }
}

/// Not upstream (#20373): [`structured_trim_gap_bound`] of a pair, the curve's slack added;
/// `None` where it does not apply or is not finite, and for an offset surface's pair (its
/// net is its base's, not the surface's: [`NetSurface::of_exact`]). `off` gives the net's own
/// distance to the surface ([`net_to_surface_bound`]), taken only where the structured bound
/// applies; `same_parameter` bounds the gap at equal parameters
/// ([`structured_trim_gap_bound_as`], #22034).
pub fn structured_pair_bound(
    k: &Kernel,
    cn: &NurbsCurve,
    c_slack: f64,
    wn: &NurbsCurve,
    net: &NetSurface,
    range: [f64; 2],
    same_parameter: bool,
    off: impl FnOnce() -> Result<Option<f64>>,
) -> Result<Option<f64>> {
    // (an offset's net is its base's, not the surface: no structured bound)
    if net.offset.is_some() {
        return Ok(None);
    }
    let Some(g) = structured_trim_gap_bound_as(k, cn, wn, &net.net, range, same_parameter)? else {
        return Ok(None);
    };
    // (the bound is on the net's image: the net's own distance to the surface added)
    let Some(off) = off()? else {
        return Ok(None);
    };
    Ok(net_bound_on_surface(g, c_slack, off))
}

/// [`trim_image_gap_bound_up_to`] for a caller that also takes any bound at most `enough` as
/// it comes: a piece whose bound (with the curve's slack) is at most `enough` is not cut
/// further. The bound is still a proved bound, but where it is at most `enough` it may be any
/// value up to `enough` rather than the tightest the bisection reaches; whether it is at most
/// `enough` is answered as by [`trim_image_gap_bound_up_to`] wherever that one stays within its
/// piece budget (pruned pieces leave the budget to the others, which can only tighten it).
/// An `enough` of `f64::NEG_INFINITY` is [`trim_image_gap_bound_up_to`].
///
/// `budget` caps the bisection's pieces as for [`bisect`]: `None` is the whole budget, with a
/// piece still open at its end bounded as it stands; with a cap, which holds only while the
/// bound may still be at most `enough`, a gap the cap stops is not enclosed, and pieces within
/// the largest end value close as they stand.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn trim_image_gap_bound_within(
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
        Correspondence::Fitted,
        false,
        false,
        false,
    )
}

/// [`trim_image_gap_bound_within`] for internal callers that treat every proved bound at most
/// `enough` identically (such as [`crate::topology::edgeuse::p3::trim_deviation_bound`]): when
/// `enough > 0.0`, enables same-parameter structured proofs (`end_row` / `row_piece_pair_bound`,
/// closing `BallPatch` and iso-curve trims without bisection) and the budgeted identity
/// correspondence before fitting a dense Hermite `ψ`. When `enough <= 0.0`, matches
/// [`trim_image_gap_bound_within`] bit for bit. With `leap`, near the origin too a pass capped
/// at the target runs first and leaps ([`bisect_core`]): its bound is a different number at
/// most `enough`, so only for a caller that never reads such a bound's value (one raising a
/// tolerance only past `enough`), not one that lowers a raise to it.
#[allow(clippy::too_many_arguments)]
pub fn trim_image_gap_bound_within_any(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
    leap: bool,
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
        Correspondence::Fitted,
        enough.is_finite() && enough > 0.0,
        leap,
        false,
    )
}

/// Not upstream: whether the trim's image is proved within `tol` of the curve, for a caller
/// that asks nothing else of the bound. It is `matches!(b, Some(b) if b <= tol)` for the `b` of
/// [`trim_image_gap_bound_within_any`] with `[tol; 2]` and no budget, without bisecting a trim
/// whose image lies past `tol` at a parameter ([`gap_shown_past`]): no bound of it is within
/// `tol`.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn trim_image_gap_within(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    tol: f64,
) -> Result<bool> {
    let bound = trim_gap_bound_with(
        k,
        surface,
        curve,
        uv,
        range,
        floor,
        [tol, tol],
        None,
        Correspondence::Fitted,
        tol.is_finite() && tol > 0.0,
        false,
        true,
    )?;
    Ok(bound.is_some_and(|b| b <= tol))
}

/// The bound of [`trim_image_gap_bound_within`] (`Correspondence::Fitted`) or
/// [`trim_same_parameter_gap_bound_within`] (`Correspondence::SameParameter`).
#[allow(clippy::too_many_arguments)]
pub fn trim_gap_bound_with(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
    correspondence: Correspondence,
    any_within_enough: bool,
    leap: bool,
    verdict: bool,
) -> Result<Option<f64>> {
    let fitted = correspondence == Correspondence::Fitted;
    if !(floor.is_finite() && floor >= 0.0) {
        return Ok(None);
    }
    // Use the cone-ruling affine shortcut only for `SameParameter` checks (boolean carry,
    // cusp healing, seam shift verification), not for `Fitted` checks (`keep_trim_covered`,
    // `cover_moved_edge`). On a tiny-radius cylinder far from the origin (e.g. r = 1e-4 at
    // scale 1000), `cone_net_residual_within` is much looser than the end-snap ruling bound;
    // proving an unedited ruling via the ruling shortcut while a slightly nudged edited trim
    // falls back to `cone_net_residual_within` would cause `keep_trim_covered` to raise the
    // edge tolerance past the cylinder's width. Planes have zero net-to-surface residual
    // everywhere, so `plane_affine_trim_gap_bound` has no such cliff.
    if enough.is_finite()
        && enough >= 0.0
        && matches!(uv.kind(), crate::curve::curve::CurveKind::BSpline(_))
    {
        let target = enough.min(over);
        let fast = if !fitted {
            analytic_affine_trim_gap_bound(surface, curve, uv, range, target)
        } else if any_within_enough {
            plane_affine_trim_gap_bound(surface, curve, uv, range, target)
        } else {
            None
        };
        if let Some(bound) = fast {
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
        correspondence,
        false,
        any_within_enough,
        leap,
        false,
        verdict,
        &pair,
    )?;
    let bound = match outcome {
        TrimBoundOutcome::Proved(bound) => Some(bound),
        TrimBoundOutcome::ExceedsOver => Some(f64::INFINITY),
        TrimBoundOutcome::BudgetStopped | TrimBoundOutcome::Unproved => None,
    };
    // (a same-parameter bound is asked of a pair with exact data: one it does not enclose is
    // not proved within any bound, which `Some(INFINITY)` tells from a pair with none)
    Ok(if fitted {
        bound
    } else {
        Some(bound.unwrap_or(f64::INFINITY))
    })
}

/// [`trim_gap_bound_with`] once the pair's exact data are made: `collapse_unproved` forwards
/// to [`bisect_core`], `any_within_enough` enables fast proofs (`structured_pair_bound` at equal
/// parameters and identity-correspondence bisection) that are only valid when the caller treats
/// every proved bound at most `enough` identically, `leap` lets a pass capped at the target run
/// near the origin too, leaping ([`trim_image_gap_bound_within_any`]), `count_move_pieces`
/// adds evaluated pieces to [`crate::kernel::WorkCounters::move_trim_bisection_pieces`], and
/// `verdict` tells that the caller only asks whether a bound is at most `over`
/// ([`trim_image_gap_within`]): a pair that cannot have one is then `ExceedsOver`, where the
/// bisection may call it not enclosed.
#[allow(clippy::fn_params_excessive_bools)]
pub fn bound_trim_pair(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    uv: &Curve,
    range: [f64; 2],
    floor: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
    correspondence: Correspondence,
    collapse_unproved: bool,
    any_within_enough: bool,
    leap: bool,
    count_move_pieces: bool,
    verdict: bool,
    pair: &TrimPair,
) -> Result<TrimBoundOutcome> {
    let fitted = correspondence == Correspondence::Fitted;
    let cn = &pair.cn;
    let c_slack = pair.c_slack;
    let wn = &pair.wn;
    let net = &pair.net;
    // (#20373: a trim whose image has the curve's own structure is bounded by their control
    // points at once, the curve's slack added ([`structured_pair_bound`]); where that is
    // at most `enough` (and `over`) it is the answer, otherwise the bisection runs as without
    // it. Its second case pairs the parameters by a map of its own, so at equal parameters it
    // also counts how far that map moves them (#22034: a join of many patterned copies
    // bisected each exact copy of a trim a boolean carries, for every union, down to just
    // under its tolerance)
    // (#20373 review r4: the bisection bounds the net's image; the net's own distance to the
    // surface ([`bisection_residual`]) is added to the curve's slack, so a bound past the
    // net's is not taken for the surface's; a net it does not enclose is not bounded. Taken
    // once, before the structured bound, which adds the same distance: #20643)
    // (a pair moved onto the grid carries the residual of the pair it was moved from: its net
    // is not on `surface`)
    let to_surface = if let Some(residual) = pair.grid_residual {
        residual
    } else {
        let Some(r) = bisection_residual(k, surface, net, nurbs_uv_box(wn))? else {
            return Ok(TrimBoundOutcome::Unproved);
        };
        r
    };
    // (#22467: pure exact-input memoisation of `bound_trim_pair` for move pairs. Every input
    // that affects the outcome is encoded in `memo_key`, the pair's data bit for bit and, for
    // a surface or curve evaluated from more than that data, its content digest, so clearing
    // `k.caches` or turning off `k.memoize_curve_caches` never changes any result. #22596:
    // looked up before the structured bounds and keeping their answers too, since a boolean
    // far from the origin moves the whole body there and back, and each move asked again for
    // every trim of every earlier hole: a countersink's cone rims were bisected on both moves
    // of each later boolean, and every other trim's structured bound was worked out again.
    // A bound read back runs no bisection and counts none.)
    // A sweep's boundary row may have the edge's own parameter and simple interior knots.
    // Use the same proof near the origin for the stitch's leaping cover and the capped
    // verdict queries. Keep the existing fitted answer for uncapped callers that compare
    // the sizes of bounds within the cutoff, such as ranking a refitted trim. Whether the
    // surface may take that proof is worked out before the memo is read and is part of its
    // key: a surface whose stored knots [`Nurbs::of`] groups shares its net with the one
    // stored with the grouped knots, and does not read back that surface's end-row proof.
    let far = fitted && any_within_enough && (net.far_from_origin || curve_is_far_from_origin(cn));
    let end_row = enough.is_finite()
        && fitted
        && any_within_enough
        && !far
        && (leap || verdict || enough == over)
        && trim_on_exact_end_row(k, surface, wn, &net.net)?;
    let memo_key = if k.memoize_curve_caches {
        PairEvaluation::of(surface, curve, uv).and_then(|evaluation| {
            trim_bound_key(
                k,
                correspondence,
                pair,
                range,
                to_surface,
                floor,
                [enough, over],
                budget,
                collapse_unproved,
                any_within_enough,
                leap,
                verdict,
                end_row,
                evaluation,
            )
        })
    } else {
        None
    };
    // (the bound proves whatever "Certify geometry" says: kept as proved)
    if let Some(key) = memo_key {
        let cached = certificates(k).get(key, Rigor::Proved);
        if let Some(cached) = cached {
            k.check_cancelled(OP)?;
            return Ok(TrimBoundOutcome::from_certificate(cached));
        }
    }
    let finish = |memo_key: Option<crate::geom::content::ContentId>, outcome: TrimBoundOutcome| {
        if let Some(key) = memo_key {
            certificates(k).keep(
                key,
                Certificate {
                    value: outcome.to_certificate(),
                    rigor: Rigor::Proved,
                },
            );
        }
        Ok(outcome)
    };
    if enough.is_finite() {
        let meets = |bound: f64| bound <= enough && bound <= over;
        let structured = structured_pair_bound(k, cn, c_slack, wn, net, range, !fitted, || {
            Ok(Some(to_surface))
        })?;
        if let Some(bound) = structured {
            if meets(bound) {
                return finish(memo_key, TrimBoundOutcome::Proved(bound));
            }
        }
        // (#22467: a same-parameter structured bound also bounds the Hausdorff distance and
        // covers end rows/columns of higher-degree nets such as ball patches and spheres as
        // well as sub-interval lines; only used when the caller treats all bounds <= `enough`
        // identically so exact bound values for other callers stay bit-for-bit unchanged.)
        // (the end row's proof where `end_row` above allows it)
        let cover_end_row = end_row && structured.is_none();
        if far || cover_end_row {
            if cover_end_row {
                k.check_cancelled(OP)?;
            }
            // (main takes this bound near the origin only for the end row, and an error there
            // goes on to the row piece's bound and the bisection as on main; a cancellation,
            // and every error of the far-from-origin bound main already took, passes up)
            let bound = match structured_pair_bound(k, cn, c_slack, wn, net, range, true, || {
                Ok(Some(to_surface))
            }) {
                Ok(bound) => bound,
                Err(e) if cover_end_row && !e.is_cancelled() => None,
                Err(e) => return Err(e),
            };
            if cover_end_row {
                k.check_cancelled(OP)?;
            }
            if let Some(bound) = bound {
                if meets(bound) {
                    return finish(memo_key, TrimBoundOutcome::Proved(bound));
                }
            }
        }
        // (#22273, #22820: where those cases give no bound or one above the cutoffs, a trim
        // along a piece of a row is bounded on that piece ([`row_piece_pair_bound`], the same
        // slack and residual added): a full row's check of a trim along a piece of it compares
        // the piece's ends with the row's. The smaller of the two certified bounds (`structured`
        // includes #23142's ruling bound) is the answer where it meets the cutoffs. The piece's
        // bound is at equal parameters, and it is a certified bound on the gap as sets too:
        // that gap is taken over the reparametrisations `ψ`, and the identity is one of them
        // where the curve and the trim share `range`, as the piece's bound asks. So it is taken
        // for a fitted trim as for one at equal parameters, whatever `any_within_enough`
        // (#22820 took it for a fitted trim only where that is set, and the stitch cover does
        // not set it, so it bisected every flank trim). For a fitted trim it can be tighter
        // than the bound bisection stops at (`topology.brep_mirror` mat0019, mat0032 and
        // mat0049's edge 42, through the mirror's move cover, which sets `any_within_enough`
        // since #22820). A screw sweep's joined flank holds such a trim, along half a turn of
        // its row, for each cylinder piece beside it, and each was bisected down to just under
        // its tolerance without it: stress corpus S0252, a modelled M100x6 thread, 22 turns)
        if let Some(piece) = row_piece_pair_bound(k, to_surface, cn, c_slack, wn, net, range)? {
            let bound = structured.map_or(piece, |s| s.min(piece));
            if meets(bound) {
                return finish(memo_key, TrimBoundOutcome::Proved(bound));
            }
        }
    }
    // (#29348: a same-parameter pair is bisected moved onto the grid first
    // ([`TrimPair::on_grid`]), so a translated copy of a pair proved before reads the earlier
    // proof back from the moved pair's key. A Join of a moved copy proves each trim the copy
    // carries, and each copy's exact bits are new. The moved pair's bound is taken where it
    // is within `enough` and `over`; elsewhere this pair is bisected as before. Both depend
    // only on this pair's data. A fitted pair is moved the same way: the moved pair's
    // bisection bounds `|c'(t) - n'(w(ψ(t)))|` for the correspondence `ψ` it fits, and any
    // correspondence bounds the gap as sets, so the same `ψ` with [`TrimPair::on_grid`]'s
    // pointwise argument bounds this pair's. A screw sweep's turns are translated copies whose
    // flank trims the stitch fits, and each turn bisected its own: a fine thread's 21 turns.)
    if enough.is_finite() {
        if let Some(moved) = pair.on_grid(enough, to_surface) {
            let outcome = bound_trim_pair(
                k,
                surface,
                curve,
                uv,
                range,
                floor,
                [enough, over],
                budget,
                correspondence,
                collapse_unproved,
                any_within_enough,
                leap,
                count_move_pieces,
                verdict,
                &moved,
            )?;
            if let TrimBoundOutcome::Proved(bound) = outcome {
                if bound <= enough && bound <= over {
                    return finish(memo_key, outcome);
                }
            }
        }
    }
    if fitted {
        k.work_counters.add_fitted_trim_bisection();
    } else {
        k.work_counters.add_same_parameter_bisection();
    }
    // (only a positive residual is added: an interval sum rounds outward, so adding `0`
    // would move the slack an ulp)
    let c_slack = if to_surface > 0.0 {
        (Ivl::from(c_slack) + Ivl::from(to_surface)).hi
    } else {
        c_slack
    };
    if !c_slack.is_finite() {
        return finish(memo_key, TrimBoundOutcome::Unproved);
    }
    let [r0, r1] = range;
    let curve_kinks = kinks(cn, r0, r1);
    let trim_kinks = kinks(wn, r0, r1);
    let curve_jumps = jumps(cn, r0, r1);
    let trim_jumps = jumps(wn, r0, r1);
    // (#22467: for a caller that accepts any proved bound at most `enough`, try the identity
    // correspondence `ψ(s) = s` first within a small piece budget before fitting a dense
    // Hermite `ψ`. Most UV trims are parameterised on their edge's parameter and close in a
    // few dozen pieces without hundreds of Newton projections or knot cuts. Any correspondence
    // gives a proved upper bound; if the identity does not prove `bound <= enough.min(over)`
    // within the budget, fall through to [`reparametrisation`] unchanged.)
    let target = enough.min(over);
    let id_budget = budget.map_or(IDENTITY_FAST_PIECES, |b| b.min(IDENTITY_FAST_PIECES));
    if fitted
        && any_within_enough
        && enough.is_finite()
        && target > c_slack
        && id_budget >= FIRST_PIECES
        && (net.far_from_origin || curve_is_far_from_origin(cn))
    {
        let enough_gap = (Ivl::from(target) - Ivl::from(c_slack)).lo;
        if enough_gap > 0.0 {
            let id = identity_psi(range);
            let sides = Sides {
                curve: cn,
                trim: wn,
                psi: &id,
                curve_kinks: curve_kinks.clone(),
                trim_kinks: trim_kinks.clone(),
                curve_jumps: curve_jumps.clone(),
                trim_jumps: trim_jumps.clone(),
                range,
            };
            let cache = RefCell::new(BTreeMap::new());
            let end = |t: f64| {
                let mut cache = cache.borrow_mut();
                cached_trim_endpoint(&mut cache, t, || reparametrised_endpoint(&sides, net, t))
            };
            let (id_outcome, evaluated) = {
                let mut look = polled_end(k, end);
                bisect_core(
                    range,
                    FIRST_PIECES,
                    &[],
                    CLOSE_RELATIVE,
                    floor,
                    [enough_gap, enough_gap],
                    Some(id_budget),
                    true,
                    false,
                    |a, b| {
                        k.check_cancelled(OP)?;
                        piece_reparametrised_within(&sides, net, a, b, true, enough_gap, end)
                    },
                    Some(&mut look),
                )?
            };
            k.work_counters.add_trim_bisection_pieces(evaluated);
            if count_move_pieces {
                k.work_counters.add_move_trim_bisection_pieces(evaluated);
            }
            match id_outcome {
                BisectOutcome::Proved(gap) => {
                    let bound = (Ivl::from(gap) + Ivl::from(c_slack)).hi;
                    if bound.is_finite() && bound <= enough && bound <= over {
                        return finish(memo_key, TrimBoundOutcome::Proved(bound));
                    }
                }
                // (#22820: when the caller collapses budget-stopped runs whose endpoints all
                // stayed within `enough` (`enough <= over`, so `enough_gap` matches `run`'s),
                // every evaluated endpoint of `|C(t) - S(W(t))|` — an upper bound on the
                // Hausdorff distance at `t` — stayed within `enough`: skip fitting a dense
                // Hermite `ψ` just to hit `BudgetStopped` again on a pole or C^0 knot row.)
                BisectOutcome::BudgetStopped
                    if collapse_unproved && budget.is_some() && enough <= over =>
                {
                    return finish(memo_key, TrimBoundOutcome::BudgetStopped);
                }
                BisectOutcome::ExceedsOver
                | BisectOutcome::BudgetStopped
                | BisectOutcome::Unproved => {}
            }
        }
    }
    let psi = if fitted {
        let knots: Vec<f64> = cn.u.iter().chain(wn.u.iter()).copied().collect();
        // (a pair moved onto the grid fits its correspondence on its own data, so the bound
        // depends on the moved pair alone, as its memo key does: each translated copy then has
        // the bound the first copy proved, kept or not)
        let found = match pair.grid_residual.map(|_| grid_geometry(pair)) {
            Some(Some((moved_surface, moved_curve))) => {
                reparametrisation(k, &moved_surface, &moved_curve, uv, range, &knots, floor)?
            }
            Some(None) => None,
            None => reparametrisation(k, surface, curve, uv, range, &knots, floor)?,
        };
        let Some(psi) = found else {
            return finish(memo_key, TrimBoundOutcome::Unproved);
        };
        psi
    } else {
        identity_psi(range)
    };
    if !kinks(&psi, r0, r1).is_empty() {
        return finish(memo_key, TrimBoundOutcome::Unproved);
    }
    // (every bound below is at least the gap at any one parameter, `ψ` the same: one seen past
    // `over` there has none within it. Two curves of degree 1 have another `ψ` tried below)
    if verdict && !(fitted && cn.p == 1 && wn.p == 1) {
        let sides = Sides {
            curve: cn,
            trim: wn,
            psi: &psi,
            curve_kinks: curve_kinks.clone(),
            trim_kinks: trim_kinks.clone(),
            curve_jumps: curve_jumps.clone(),
            trim_jumps: trim_jumps.clone(),
            range,
        };
        if gap_shown_past(k, &sides, net, c_slack, over)? {
            return finish(memo_key, TrimBoundOutcome::ExceedsOver);
        }
    }
    // (solidcore#3578: every bound below is the bisection's gap, at least 0, plus `c_slack`,
    // rounded up, and the outcome is `ExceedsOver` for one past `over`. Where `c_slack` alone,
    // the curve's slack and the net's own distance to its surface, is past `over`, no gap
    // brings the bound within it, and what is left to tell is whether the gap is enclosed at
    // all (`Unproved` where it is not). The bisection below tells it only after cutting
    // pieces that cannot close at `enough` (its cutoff, `enough` less `c_slack`, is below
    // zero), then again at the knot cuts and recentred: tens of thousands of pieces for each
    // trim of a cylinder read from STEP whose net's seam tears past its edges' tolerance, on
    // every rigid move of every copy. Here the pieces close as soon as they are enclosed,
    // with no cutoff on their bounds, so a gap enclosed on every piece is `ExceedsOver` after
    // the first pieces; one that is not is left to the bisection below, as before.)
    if c_slack > over {
        let sides = Sides {
            curve: cn,
            trim: wn,
            psi: &psi,
            curve_kinks: curve_kinks.clone(),
            trim_kinks: trim_kinks.clone(),
            curve_jumps: curve_jumps.clone(),
            trim_jumps: trim_jumps.clone(),
            range,
        };
        let cache = RefCell::new(BTreeMap::new());
        let end = |t: f64| {
            let mut cache = cache.borrow_mut();
            cached_trim_endpoint(&mut cache, t, || reparametrised_endpoint(&sides, net, t))
        };
        let (enclosed, evaluated) = bisect_core(
            range,
            FIRST_PIECES,
            &[],
            CLOSE_RELATIVE,
            floor,
            [f64::INFINITY, f64::INFINITY],
            None,
            false,
            false,
            |a, b| {
                k.check_cancelled(OP)?;
                piece_reparametrised(&sides, net, a, b, false, end)
            },
            None,
        )?;
        k.work_counters.add_trim_bisection_pieces(evaluated);
        if count_move_pieces {
            k.work_counters.add_move_trim_bisection_pieces(evaluated);
        }
        if matches!(enclosed, BisectOutcome::Proved(_)) {
            return finish(memo_key, TrimBoundOutcome::ExceedsOver);
        }
    }
    let budget_stopped = Cell::new(false);
    // (the bound of the curve data `cn` against the net `net` through the reparametrisation
    // `psi`, the curve's slack added, with the pieces closing at `enough`)
    let run = |psi: &NurbsCurve,
               cn: &NurbsCurve,
               net: &NetSurface,
               enough: f64,
               over_limit: f64,
               cuts: &[f64],
               collapse: bool,
               centre: bool,
               leap: bool,
               endpoints: &mut BTreeMap<u64, f64>|
     -> Result<Option<f64>> {
        let sides = Sides {
            curve: cn,
            trim: wn,
            psi,
            curve_kinks: curve_kinks.clone(),
            trim_kinks: trim_kinks.clone(),
            curve_jumps: curve_jumps.clone(),
            trim_jumps: trim_jumps.clone(),
            range,
        };
        // (the bound adds the curve's slack, at least 0, to the gap: a gap above `over` is
        // enough; a piece across a corner is bounded to first order by
        // `piece_reparametrised`, so the first pieces need no cut there)
        // (a gap at most `enough` less the curve's slack, rounded down, has a bound at most
        // `enough`: the sum's exact value is at most `enough`, so rounding it up stays there)
        let enough_gap = (Ivl::from(enough) - Ivl::from(c_slack)).lo;
        // (the pieces and the look at the end values share the cache: the same values either
        // way, [`bisect_with_ends`])
        let cache = RefCell::new(core::mem::take(endpoints));
        let end = |t: f64| {
            let mut cache = cache.borrow_mut();
            cached_trim_endpoint(&mut cache, t, || reparametrised_endpoint(&sides, net, t))
        };
        // (the workers' pieces read copies of the net, its memo a cache of their own: an
        // enclosure through the memo is the one worked out afresh, [`NetSurface`])
        let copies = NetCopies::new();
        let prime = || copies.prime(net);
        let beside_piece = |wk: &Kernel, a: f64, b: f64| {
            if let Err(e) = wk.check_cancelled(OP) {
                return Some(Err(e));
            }
            copies.with(|net| {
                piece_reparametrised_within(&sides, net, a, b, centre, enough_gap, |t| {
                    reparametrised_endpoint(&sides, net, t)
                })
            })
        };
        let mut ahead = Ahead::new(k, &beside_piece, &prime);
        let bisect_result = {
            let mut look = polled_end(k, end);
            bisect_core_with(
                range,
                FIRST_PIECES,
                cuts,
                CLOSE_RELATIVE,
                floor,
                [enough_gap, over_limit],
                budget,
                collapse,
                leap,
                |a, b| {
                    k.check_cancelled(OP)?;
                    piece_reparametrised_within(&sides, net, a, b, centre, enough_gap, end)
                },
                Some(&mut look),
                Some(&mut ahead),
            )
        };
        *endpoints = cache.into_inner();
        let (outcome, evaluated) = bisect_result?;
        k.work_counters.add_trim_bisection_pieces(evaluated);
        if count_move_pieces {
            k.work_counters.add_move_trim_bisection_pieces(evaluated);
        }
        let gap = match outcome {
            BisectOutcome::Proved(gap) => gap,
            BisectOutcome::ExceedsOver => return Ok(Some(f64::INFINITY)),
            BisectOutcome::BudgetStopped => {
                budget_stopped.set(true);
                return Ok(None);
            }
            BisectOutcome::Unproved => return Ok(None),
        };
        let bound = (Ivl::from(gap) + Ivl::from(c_slack)).hi;
        Ok(bound.is_finite().then_some(bound))
    };
    // Where the bound is above `enough` (or not enclosed), the first pieces are cut again at
    // every interior knot of `ψ` and the smaller bound kept: `ψ` is a C^1 cubic spline whose
    // second derivative jumps at its knots, and where its refinement chased a steep step in the
    // correspondence down to spans far narrower than the bisection's deepest piece, a piece
    // across those spans has a second-order term as large as the steepest span's, which no
    // halving shrinks (#18166: `topology.brep_local_operation` fc0000, bounds 0.43 and 8.7e-3
    // from one piece at depth 30, for trims 1.2e-6 and 1.2e-7 from their edges by dense
    // samples). Pieces within one span of `ψ` each have a cubic's bounded second derivative.
    // (The cuts are `ψ`'s distinct interior knots: one per interpolated point, so at most
    // [`PSI_MAX_POINTS`]. The first pieces are then at most [`FIRST_PIECES`] plus the cuts,
    // and no piece is cut further past [`MAX_PIECES`]: the work stays bounded.)
    let with_psi = |psi: &NurbsCurve| -> Result<Option<f64>> {
        let mut endpoints = BTreeMap::new();
        // (#22467: when the caller treats every proved bound at most `enough` identically, try a
        // pass capped at `target` first, centred where the pair is far from the origin, so
        // exact far-origin trims close without exhausting `MAX_PIECES` before
        // `recentred_retry`. Any trim whose true gap exceeds `enough` aborts immediately on the
        // endpoint check and falls through to the uncentred pass, keeping exact raised
        // tolerances bit-exact. With `leap`, near the origin the pass runs too and leaps
        // ([`bisect_core`]): its bound only has to be at most `enough`, so the levels a piece's
        // term says it will not close at are not bounded. A screw sweep's flank trims over
        // their last half turn, 7e-6 off their edges against `1e-5`, closed three levels under
        // the first pieces everywhere: 532 pieces each before. Only `cover_raised_trims` asks
        // for it, which reads no bound at most `enough`; `trim_raise_distance` lowers a raise
        // to such a bound, so there the near pass does not run (`topology.brep_mirror`'s
        // endcaps kept 7.4537e-3 that way, not the leap's 7.4463e-3). The far pass is as it
        // was.)
        if any_within_enough && enough.is_finite() && target > c_slack {
            let target_gap = (Ivl::from(target) - Ivl::from(c_slack)).lo;
            let far = net.far_from_origin || curve_is_far_from_origin(cn);
            if target_gap > 0.0 && (far || leap) {
                if let Some(g) = run(
                    psi,
                    cn,
                    net,
                    enough,
                    target_gap,
                    &[],
                    false,
                    far,
                    leap && !far,
                    &mut endpoints,
                )? {
                    if g.is_finite() && g <= enough && g <= over {
                        return Ok(Some(g));
                    }
                }
                budget_stopped.set(false);
            }
        }
        let mut first = run(
            psi,
            cn,
            net,
            enough,
            over,
            &[],
            collapse_unproved,
            false,
            false,
            &mut endpoints,
        )?;
        // (#22820: when `collapse_unproved` is enabled and `first` stopped on the piece budget
        // with every evaluated endpoint within `enough`, do not spend thousands of knot cuts or
        // a recentred retry — whose `enough - slack` can also lift the piece cap — on a trim the
        // caller already treats as covered.)
        if collapse_unproved && first.is_none() && budget_stopped.get() {
            return Ok(None);
        }
        let mut cuts: Vec<f64> = Vec::new();
        if !first.is_some_and(|g| g <= enough) {
            cuts = psi
                .u
                .iter()
                .copied()
                .filter(|&x| r0 < x && x < r1)
                .collect();
            cuts.dedup();
            if !cuts.is_empty() {
                if let Some(g) = run(
                    psi,
                    cn,
                    net,
                    enough,
                    over,
                    &cuts,
                    collapse_unproved,
                    false,
                    false,
                    &mut endpoints,
                )? {
                    first = Some(first.map_or(g, |b| b.min(g)));
                }
            }
        }
        drop(endpoints);
        recentred_retry(first, [enough, over], cn, net, |cn, net, enough| {
            // Translation rounds the points in the enclosure, so it gets its own cache.
            run(
                psi,
                cn,
                net,
                enough,
                over,
                &cuts,
                collapse_unproved,
                false,
                false,
                &mut BTreeMap::new(),
            )
        })
    };
    let mut bound = with_psi(&psi)?;
    // Any reparametrisation gives a bound. A line's against a trim of degree 1 corresponds
    // by their common parameter as it stands (on a plane, the image is the line itself), and
    // the fitted `psi` only adds its own steps, each as long as the curve's speed makes it:
    // `primitive.api_primitives` gen1108, a line 5.5e8 long bounded at 1.4e-3 and 1e4 against
    // its trims, 1e-7 by samples. The identity is tried there too, the smaller bound kept.
    if fitted && cn.p == 1 && wn.p == 1 && !bound.is_some_and(|g| g <= enough) {
        if let Some(identity) = hermite_psi(&[(r0, r0), (r1, r1)], range) {
            if let Some(g) = with_psi(&identity)? {
                bound = Some(bound.map_or(g, |b| b.min(g)));
            }
        }
    }
    // (the cutoff applies to the bound returned, the curve's slack included: a gap at most
    // `over` whose slack takes it past `over` is above it too)
    let outcome = match bound {
        Some(b) if b.is_finite() && b <= over => TrimBoundOutcome::Proved(b),
        Some(_) => TrimBoundOutcome::ExceedsOver,
        None if budget_stopped.get() => TrimBoundOutcome::BudgetStopped,
        None => TrimBoundOutcome::Unproved,
    };
    finish(memo_key, outcome)
}
