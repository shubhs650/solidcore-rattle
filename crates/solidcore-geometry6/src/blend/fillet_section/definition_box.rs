// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition_box` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::blend::fillet_section::definition_box::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_section::definition_box::*;

use super::certificate::every_crossing_face_held;
use super::certificate::feet_cross_a_knot;
use super::certificate::gn_w_root;
use super::certificate::is_foot_past_domain_end;
use super::certificate::knot_cuts;
use super::certificate::law_series;
use super::certificate::no_part_of_the_box;
use super::certificate::onto_leader_ends;
use super::certificate::partials_hull;
use super::certificate::Enclosure;
use super::certificate::EndContinuation;
use super::certificate::GnLaw;
use super::certificate::NurbsCurve;
use super::certificate::SpanAt;
use super::definition::{t2_pow, tv_dot, T2Of, TvOf};
use super::feet_tm::Ft;
use super::form::{gn_form, gn_form_t, GnSectionForm};
use super::interval::{cmax, cmin, Ivl};
use super::section::GN_MAX_ORDER;
use super::section::GN_THUMBWEIGHT_EQUAL_AREA;
use super::series::{Trunc, VSer, MAX_S, V3};
use super::station::knot;
use super::station::smax;
use super::station::Nurbs;
use super::station::Partials;
use super::station::StationOptions;
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, GnAreaCells, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::NOW;
use crate::surface::procedural_blend::{ProceduralBlend, PROCEDURAL_BLEND_TYPE};
use crate::surface::surface::{Surface, SurfaceKind};
use std::sync::Arc;

/// `sm_GnDefFace`: a face that is a blend by its definition, for the certificate of a
/// blend on it: its definition's partials over a box of its `(u, v)` enclosed
/// ([`definition_partials_over_box`]), on the faces it rolls on.
#[derive(Clone, Debug)]
pub struct GnDefFace<'a> {
    /// `pDef`.
    pub def: &'a ProceduralBlend,
    /// `apSup`: the faces it rolls on.
    pub sup: [&'a Surface; 2],
    /// `asSup`: their NURBS data.
    pub sup_n: [Nurbs; 2],
    /// `sLeader`.
    pub leader: NurbsCurve,
    /// `adR`, `adSide`.
    pub r: [f64; 2],
    pub side: [f64; 2],
    /// The radius along the leader, for a circular section with one linear law span.
    pub law: Option<GnLaw<'a>>,
    /// Not the fork's: how its stations close on supports of one height profile
    /// ([`super::shared_profile`]); `None` for the offsets of fixed lengths.
    pub closes: Option<GnLaw<'static>>,
    /// `adA`, `adB`, `bSwapped`: its `(s, t) = (A + B p, ...)`
    /// ([`ProceduralBlend::definition_map`]).
    pub a: [f64; 2],
    /// `adB`: the slope of the map from the blend's parameters.
    pub b: [f64; 2],
    /// `bSwapped`: the blend's parameters are the definition's in the other order.
    pub swapped: bool,
    /// `sPieces`: by the net's knot span along s.
    pub pieces: Vec<DefPiece>,
    /// Not upstream's: by the same span, the failure a piece whose station did not solve
    /// (`state` -1) reports on every later read, as built when it failed.
    pub failed: Vec<Option<SolidError>>,
    /// Not the fork's (#14284): which of each support's directions continue past its net's
    /// ends for the feet's box, by the support's kind ([`EndContinuation::of`]).
    pub ends: [EndContinuation; 2],
    /// Not the fork's (#13644): the jets the feet's series hold across, a G^n section's
    /// order n (2 to [`GN_MAX_ORDER`], [`section_enclosable`]); 0 for the ball's circle,
    /// which takes the feet alone.
    pub n: usize,
    /// Not the fork's (#13644): a G^n section's form at its fixed thumbweight
    /// ([`gn_form`]), `None` for the ball's circle and the equal area thumbweight.
    pub form: Option<Arc<GnSectionForm>>,
    /// Not the fork's (#13644): for a G^n section at the equal area thumbweight, the
    /// enclosures of the area integral `I(w)` its w is resolved from ([`equal_area_w`]),
    /// each summed once and shared by the face's copies; `None` otherwise.
    pub area: Option<GnAreaCells>,
    /// Not upstream (#20432): a probe box is cut to the net and the leader's ends before its
    /// partials are enclosed ([`net_box_st`], [`leader_parts`]). Only the gap check of an
    /// offset's loops sets it ([`gn_chord_or_arc_face_of`]); the certificate, the section and
    /// the other queries read every box as `main` does.
    pub ends_cut: bool,
}

/// `sm_GnDefs`: the enclosed definitions among a blend's two faces (`None`: a NURBS
/// face).
#[derive(Clone, Debug, Default)]
pub struct GnDefs<'a> {
    /// `ap`.
    pub faces: [Option<GnDefFace<'a>>; 2],
}

/// `sm_DefinitionEnclosable`: a definition the certificate encloses, the ball's circle of
/// one radius between two NURBS faces (its partials of total order up to `SM_GN_MAXS`: the
/// order its feet's series hold in s).
#[must_use]
pub fn definition_enclosable(surface: &Surface) -> bool {
    enclosable_of_order(surface, |order| order == 1)
}

/// [`definition_enclosable`], or a chamfer's: the chord between the two rails (order 0, #2486)
/// between NURBS faces, which [`gn_chord_or_arc_face_of`] encloses. Only the gap check of an
/// offset's loops takes it (#20432); the certificate, the section and the queries keep
/// [`definition_enclosable`]. Not a chamfer held to one setback in the local wedge at every
/// station: its offsets follow the faces' normals, while the enclosure takes the definition's
/// fixed offsets.
#[must_use]
pub fn definition_enclosable_chord_or_arc(surface: &Surface) -> bool {
    enclosable_of_order(surface, |order| order <= 1) && !follows_the_local_wedge(surface)
}

/// A chamfer whose setback holds in the local wedge at every station
/// (`ChamferDefinition::station_setbacks`): the offsets of its definition change along it.
fn follows_the_local_wedge(surface: &Surface) -> bool {
    matches!(surface.kind(), SurfaceKind::ProceduralBlend(d)
        if d.chamfer().is_some_and(|c| c.station_setbacks().is_some()))
}

/// A blend by its definition of an order `takes` accepts, no law, between two NURBS faces.
fn enclosable_of_order(surface: &Surface, takes: impl Fn(u32) -> bool) -> bool {
    let SurfaceKind::ProceduralBlend(d) = surface.kind() else {
        return false;
    };
    // (the leader and the seeds are always there)
    if !takes(d.order()) || d.law().is_some() {
        return false;
    }
    has_nurbs_supports(d)
}

pub fn has_nurbs_supports(d: &ProceduralBlend) -> bool {
    for i in 0..2 {
        let Some(sup) = d.support(i) else {
            return false;
        };
        let nurbs = sup.is_kind_of(BSplineSurface::TYPE).unwrap_or(false);
        let blend = sup.is_kind_of(PROCEDURAL_BLEND_TYPE).unwrap_or(true);
        if !nurbs || blend {
            return false;
        }
    }
    true
}

impl GnDefFace<'_> {
    /// The touch circle takes one more order of the ball centre for its tangent. The equal
    /// area thumbweight's series hold [`TAY`] orders ([`equal_area_w`]).
    pub fn max_partials_order(&self) -> usize {
        if self.area.is_some() {
            return TAY;
        }
        MAX_S - usize::from(self.law.is_some())
    }

    pub fn law_covers(&self, s: Ivl) -> bool {
        match &self.law {
            None => true,
            Some(GnLaw::Curve { curve, .. }) => {
                let domain = curve.natural_interval();
                curve.is_out_of_bounds_enabled() || (s.lo >= domain.min() && s.hi <= domain.max())
            }
            Some(GnLaw::EqualSetback(_) | GnLaw::SharedProfile(_)) => false,
        }
    }

    /// What the enclosure of the feet reads besides the offsets: the radius law, or how the
    /// stations close on a shared profile. A definition has at most one of them, since a
    /// shared profile is only derived for a ball of one radius.
    pub fn enclosure_law(&self) -> Option<&GnLaw<'_>> {
        self.law.as_ref().or(self.closes.as_ref())
    }
}

#[cfg(any(feature = "test-support", feature = "test-support"))]
impl GnDefFace<'_> {
    /// The face with no support continued past its net's ends, as before #14284: a test's
    /// comparison (which pieces this change newly encloses).
    #[must_use]
    pub fn without_ends(mut self) -> Self {
        self.ends = [EndContinuation::default(); 2];
        self
    }
}

/// Not upstream (#20432): the box `[ua, ub] x [va, vb]` of the net's `(u, v)`, cut to the net
/// ([`onto_net`]), in the definition's `(s, t)`; where the box ends at the net's end along `s`
/// and that end is a station on a leader knot, rounded past it (by 2 ulp on `wr698`'s chamfer,
/// whose net ends at an inner `C^0` knot of its leader), `s` ends on that knot. The face has no
/// point past its end station, so the box keeps every point of the face; a box that ends
/// anywhere else is left as `box_st` gives it, and so is one whose two ends would both be cut
/// onto one knot (a span within rounding of that knot): it keeps the face's whole span, for the
/// knots' check to judge as before.
pub fn net_box_st(
    d: &GnDefFace<'_>,
    net: &Nurbs,
    ua: f64,
    ub: f64,
    va: f64,
    vb: f64,
) -> Result<(Ivl, Ivl)> {
    if !d.ends_cut {
        return box_st(d, ua, ub, va, vb);
    }
    let [ua, ub, va, vb] = onto_net(net, [ua, ub, va, vb]);
    let (mut s, t) = box_st(d, ua, ub, va, vb)?;
    let (lo, hi, knots, p, n) = if d.swapped {
        (va, vb, &net.v, net.q, net.nv)
    } else {
        (ua, ub, &net.u, net.p, net.nu)
    };
    let (first, last) = (knot(knots, p as isize), knot(knots, n as isize));
    // the end of s each net end maps to (the map's slope may reverse s)
    let at_net_end = if d.b[0] < 0.0 {
        (hi == last, lo == first)
    } else {
        (lo == first, hi == last)
    };
    let near = |x: f64, k: f64| (x - k).abs() <= 8.0 * f64::EPSILON * (1.0 + k.abs());
    // both cuts read the box as `box_st` gave it, so one cut never hides the other's knot
    let (mut lo, mut hi) = (s.lo, s.hi);
    for &k in &d.leader.u {
        let inside = s.lo < k && k < s.hi;
        if at_net_end.0 && inside && near(s.lo, k) {
            lo = k;
        }
        if at_net_end.1 && inside && near(s.hi, k) {
            hi = k;
        }
    }
    if lo < hi {
        s = Ivl::new(lo, hi);
    }
    Ok((s, t))
}

/// The box `[ua, ub] x [va, vb]` of the definition's `(u, v)` in its `(s, t)`.
pub fn box_st(d: &GnDefFace<'_>, ua: f64, ub: f64, va: f64, vb: f64) -> Result<(Ivl, Ivl)> {
    let (ps, pt) = if d.swapped {
        (Ivl::new(va, vb), Ivl::new(ua, ub))
    } else {
        (Ivl::new(ua, ub), Ivl::new(va, vb))
    };
    let s = Ivl::from(d.a[0]) + Ivl::from(d.b[0]) * ps;
    let t = Ivl::from(d.a[1]) + Ivl::from(d.b[1]) * pt;
    let finite = s.lo.is_finite() && s.hi.is_finite() && t.lo.is_finite() && t.hi.is_finite();
    if !finite {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionNotProved(SectionProof::BoundFinite),
        ));
    }
    Ok((s, t))
}

/// The parts of `s` between the leader's knots it crosses, each with the leader's piece it
/// lies on (a point on a knot: once with each side's piece), so each part's definition is
/// that of one polynomial piece of the leader, exact (#2570).
pub fn leader_parts(d: &GnDefFace<'_>, s: Ivl) -> Result<Vec<(Ivl, usize)>> {
    // The box proof continues its polynomial. With continuation disabled, the
    // definition clamps the law outside its domain.
    if !d.law_covers(s) {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a box outside the domain of a radius law without continuation",
        });
    }
    let l = &d.leader;
    let s = if d.ends_cut {
        onto_leader_ends(l, s)
    } else {
        s
    };
    Ok(knot_cuts(&l.u, l.p, l.n, s.lo, s.hi, 0)?
        .into_iter()
        .map(|(a, b, k)| (Ivl::new(a, b), k))
        .collect())
}

/// Not upstream (#20432): whether the leader is at least `continuity` times continuously
/// differentiable at every knot strictly inside the `s` the box `[ua, ub] x [va, vb]` of the
/// definition's `(u, v)` sweeps ([`knot_cuts`]); `false` for a box past its knots. The
/// definition's station plane turns with the leader's tangent, so the definition is one order
/// less smooth in `s` than its leader there.
///
/// # Errors
///
/// Those of the box's `(s, t)`.
pub fn leader_continuous_over(
    d: &GnDefFace<'_>,
    net: &Nurbs,
    [ua, ub, va, vb]: [f64; 4],
    continuity: usize,
) -> Result<bool> {
    let (s, _) = net_box_st(d, net, ua, ub, va, vb)?;
    let l = &d.leader;
    let s = onto_leader_ends(l, s);
    Ok(knot_cuts(&l.u, l.p, l.n, s.lo, s.hi, continuity).is_ok())
}

/// The net's piece (by its knot span along s) that holds the part `s` of the definition:
/// `kk` where the part's middle lies in its span (to the stations' placement tolerance, as
/// [`on_the_held_pieces`] reads it), else the span of positive length the middle lies in.
///
/// The caller names the piece its feet's box's middle is in (`span_at`'s reading). A box
/// across a knot of the net, cut at the leader's knots ([`leader_parts`]), puts a part on
/// the next piece, where the feet are on the faces' pieces that piece holds, not `kk`'s.
/// Seeded from `kk`'s middle station, that part's guesses are `kk`'s series carried across
/// the knot, and [`on_the_held_pieces`] declines it (its middle is outside `kk`'s span), so
/// across a face's knot line below `C^2` it was never proved, however far it was halved
/// (#27669: a round of 2 on a closed-form round of 10, whose net's knot sits where the
/// round's wall foot crosses the wall's `C^0` line at u = 1; its parts beside the knot,
/// 5e-9 to 4e-7 wide, were seeded from the piece on the knot's other side, 1.2 to 1.7
/// away). Any piece's middle is a valid seed (Krawczyk's operator proves what it proves);
/// the held pieces need the piece that holds the part.
pub fn holding_piece(d: &GnDefFace<'_>, net: &Nurbs, kk: usize, s: Ivl) -> usize {
    let knots = if d.swapped { &net.v } else { &net.u };
    let at = |i: usize| knots.get(i).map(|&x| d.a[0] + d.b[0] * x);
    let m = s.mid();
    let holds = |i: usize| match (at(i), at(i + 1)) {
        (Some(e0), Some(e1)) if e1 != e0 => {
            let (lo, hi) = (cmin(e0, e1), cmax(e0, e1));
            let pad = 1.0e-12 * (1.0 + cmax(lo.abs(), hi.abs()));
            m >= lo - pad && m <= hi + pad
        }
        _ => false,
    };
    if holds(kk) {
        return kk;
    }
    (0..knots.len().saturating_sub(1))
        .find(|&i| {
            matches!((at(i), at(i + 1)), (Some(e0), Some(e1)) if e1 != e0
                && m >= cmin(e0, e1) && m <= cmax(e0, e1))
        })
        .unwrap_or(kk)
}

/// Whether `s` lies strictly inside the s range of the net's piece `kk`.
pub fn inside_the_nets_piece(d: &GnDefFace<'_>, net: &Nurbs, kk: usize, s: Ivl) -> bool {
    let knots = if d.swapped { &net.v } else { &net.u };
    let (Some(&k0), Some(&k1)) = (knots.get(kk), knots.get(kk + 1)) else {
        return false;
    };
    let (e0, e1) = (d.a[0] + d.b[0] * k0, d.a[0] + d.b[0] * k1);
    let (lo, hi) = (cmin(e0, e1), cmax(e0, e1));
    lo < s.lo && s.hi < hi
}
