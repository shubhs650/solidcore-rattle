// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::blend::fillet_section::section::*;

use super::certificate::arc_rows;
use super::certificate::law_series;
use super::certificate::CertifiedLevel;
use super::certificate::GnLaw;
use super::certificate::GnVarying;
use super::certificate::NurbsCurve;
use super::certificate::SpanReuse;
use super::definition_box::definition_enclosable;
use super::definition_box::GnDefs;
use super::form::{
    c1_at, gn_form, gn_form_normalized, hermite_knots, hermite_knots_held, hermite_points_sided,
    without_double,
};
use super::series::{Trunc, VSer};
use super::shared_profile::SharedProfile;
use super::station::knot_line_turns;
use super::station::may_kink;
use super::station::smax;
use super::station::vec3;
use super::station::GnStation;
use super::station::Nurbs;
use super::station::StationOptions;
use super::tay::{
    acos_clamped, gn_area_sum, gn_half_angle, gn_invert, gn_target, gn_wedge_cos, GnAreaCells,
    Ring, Tay,
};
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionInput, SectionLimit};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::{Counted, Kernel};
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::procedural_blend::chamfer::ChamferDefinition;
use crate::surface::procedural_blend::{
    count_area_root, BlendCounts, BlendDefinitionInput, ProceduralBlend,
};
use crate::surface::surface::{Surface, SurfaceKind};
use core::sync::atomic::{AtomicU32, Ordering};
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::Arc;

/// `SmGnSectionFSG`: a blend's cross-section of contact order n with its faces along the
/// rails, `n = 2..=GN_MAX_ORDER`, with thumbweight w. It needs a ball of one radius
/// (constant offsets).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnSectionFsg {
    /// `m_lOrder`: n.
    pub order: usize,
    /// `m_dThumbweight`: w, `w < 1`, or [`GN_THUMBWEIGHT_EQUAL_AREA`] (resolved per
    /// station, not here).
    pub thumbweight: f64,
    /// `m_dCertifiedBound`: the last surface built: its certified distance from the blend
    /// (-1: none yet).
    pub certified_bound: f64,
    /// `m_lCertifiedSpans`: and its number of spans along the rails.
    pub certified_spans: usize,
    /// The span certifications its certificate made (`sm_GnCertifySpan` calls, the
    /// halves' included). Not upstream.
    pub certifications: usize,
    /// The spans its certificate halved: the work counted against its budget
    /// ([`GN_HALVING_BUDGET`]). Not upstream.
    pub halvings: usize,
    /// The certificate's budget of halvings beyond [`GN_HALVINGS_PER_SPAN`] per first span:
    /// [`GN_HALVING_BUDGET`] (lowered only by this module's tests).
    pub halving_budget: usize,
    /// `m_sArcs` (3aae1c4): order 1, how the ball's circles are built.
    pub arcs: ArcSection,
}

/// The faces' surfaces under a generator's rails and their uv curves.
#[derive(Clone, Copy, Debug)]
pub struct GnFaces<'a> {
    /// The faces' surfaces (`pSurf1`, `pSurf2`).
    pub surfaces: [&'a Surface; 2],
    /// The rails' uv curves on them (`pUV1`, `pUV2`).
    pub uv: [&'a BSplineCurve; 2],
}

/// `SmGnLawRound` (0d43b4c): a round whose ball's radius varies, as the variable radius
/// solver rolls it: the ball's centre in the plane square to `leader` (the edge's curve)
/// at t, at the distance `law(t)` (its x) from both faces; `points` the solver's stations
/// (their t in `user_doubles[0]`, their feet in `curve_parameter` on the uv curves), which
/// seed `Build`'s.
#[derive(Clone, Copy, Debug)]
pub struct GnLawRound<'a> {
    /// `pLeader`.
    pub leader: &'a BSplineCurve,
    /// `pLaw`.
    pub law: &'a BSplineCurve,
    /// `pPoints`.
    pub points: &'a [TsectPnt],
    /// Not the fork's (#430): the t the round runs over, within the points' (`None`: the
    /// points', as the fork's); the points about its ends seed its end stations there.
    pub range: Option<Extent1d>,
}

/// What `Build` makes: the surface, and with a law and `bReplaceRails` the centre line it
/// sets (the balls' centres at the stations, over t; 0d43b4c).
pub type Built = (Surface, Option<BSplineCurve>);

/// Not the fork's: the face a ball rolls on, for a section by its definition (the round's
/// circle, [`crate::blend::fillet_standard_solver::p2`], and a section of any order, the
/// curvature-continuous round's): the surface the trace rolled the ball on. Past its domain
/// the offset of a B-spline, surface of revolution or surface of extrusion is evaluated on
/// its extended base (`m_pExtendedSurface`: the base's tangent extension, or a surface of
/// revolution of a circle's arc carried on as its circle), while the base itself continues
/// otherwise (a B-spline's end spans carried on, a revolved generator's extrapolation). A
/// section whose rails run on past the face (an edge's round run on past the edge's ends,
/// or out to an End round a tube) had no foot on the plain base there: its first station
/// missed the rails (by more than 1 on a twisted wall; by 93 at the open end of a long
/// shoulder between two lofted sheets, where the curvature-continuous round was refused).
/// So where the offset holds an extension (the one it holds now, pending or stored, which
/// contains every point the trace evaluated), the section rolls on it. A plane, cylinder,
/// cone, sphere or torus continues as itself and keeps its analytic kind, and a blend by its
/// definition keeps its definition.
pub fn rolled_on(offset: &OffsetSurface) -> Cow<'_, Surface> {
    let base = offset.base_surface();
    let extends = matches!(
        base.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
    );
    let extended = if extends {
        offset.with_extended_base_surface(|e| e.map(Surface::clone_keeping_owner))
    } else {
        None
    };
    extended.map_or(Cow::Borrowed(base), Cow::Owned)
}

/// The face `s` stands for: under an offset surface, the surface its ball rolls on
/// ([`rolled_on`]); any other surface, itself.
pub fn face_of(s: &Surface) -> Cow<'_, Surface> {
    match s.kind() {
        SurfaceKind::OffsetSurface(o) => rolled_on(o),
        _ => Cow::Borrowed(s),
    }
}

/// `SmGnSectionFSG::OperationScope` (b8ec238, smlib#109): the scope of a blend operation,
/// a fillet session's life. The kernel's memo of equal area thumbweights is emptied as
/// the outermost scope opens, so no operation reads another's; nested scopes keep it. The
/// depth is the kernel's shared counter (the fork's `thread_local` one), so a scope holds
/// no borrow of the kernel.
#[derive(Debug)]
pub struct OperationScope {
    depth: Arc<AtomicU32>,
}

impl OperationScope {
    /// Opens a scope on `k`.
    #[must_use]
    pub fn new(k: &Kernel) -> Self {
        let depth = Arc::clone(&k.blend_operation_scopes);
        if depth.fetch_add(1, Ordering::Relaxed) == 0 {
            *k.blend_w_memo.borrow_mut() = ThumbweightMemo::default();
        }
        Self { depth }
    }
}

impl Drop for OperationScope {
    fn drop(&mut self) {
        self.depth.fetch_sub(1, Ordering::Relaxed);
    }
}

/// `sm_GnEqualAreaW` (b8ec238): [`gn_equal_area_w_solve`], each order and u solved once
/// in an operation, kept in the kernel's [`ThumbweightMemo`]. A solve that fails is not
/// kept. The solve is a pure function of exactly the key (the order and u), so a w kept for
/// one round or definition is the w every other round or definition of the operation would
/// solve for the same order and u: sharing the memo between them cannot change a result.
pub fn gn_equal_area_w(k: &Kernel, order: usize, u: f64) -> Result<f64> {
    let key = (order, u.to_bits());
    if let Some(&w) = k.blend_w_memo.borrow().roots.get(&key) {
        return Ok(w);
    }
    count_area_root(k);
    let w = gn_equal_area_w_solve(order, u)?;
    let mut memo = k.blend_w_memo.borrow_mut();
    if memo.roots.len() >= GN_W_MEMO {
        memo.roots.clear();
    }
    memo.roots.insert(key, w);
    Ok(w)
}

/// `sm_GnAreaSum(n, sm_TayOf(w, 1))`: `I(w + x)`'s Taylor series in x (`d_m = I^(m)(w) / m!`),
/// each order and w summed once in an operation and kept in the kernel's
/// [`ThumbweightMemo`] (the fork sums it again at every station). The sum is a pure
/// function of exactly the key (the order and w's bits), so a kept series is the series a
/// new sum gives: the memo cannot change a result. A station's w is a root the memo keeps
/// ([`gn_equal_area_w`]), so stations on a wedge of one angle (a boss's or a hole's rim)
/// share one sum.
pub fn gn_area_series(k: &Kernel, order: usize, w: f64) -> Tay<f64> {
    let key = (order, w.to_bits());
    if let Some(&d) = k.blend_w_memo.borrow().series.get(&key) {
        return d;
    }
    let d = gn_area_sum(order, Tay::of_terms(w, 1.0));
    let mut memo = k.blend_w_memo.borrow_mut();
    if memo.series.len() >= GN_W_MEMO {
        memo.series.clear();
    }
    memo.series.insert(key, d);
    d
}

/// `sm_GnStationThumbweight`: a station's equal area thumbweight and its s-derivative: x
/// from the station's feet and V to first order in s, w the root at its u,
/// `dw/ds = target' / I'(w)`.
pub fn gn_station_thumbweight(k: &Kernel, n: usize, rr: f64, st: &mut GnStation) -> Result<()> {
    let u = gn_half_angle(&gn_wedge_cos::<f64>(&st.f, &st.v, rr, 1));
    let w = gn_equal_area_w(k, n, u.at(0))?;
    let d = gn_area_series(k, n, w);
    let falls = d.at(1) < 0.0;
    if !falls {
        // "the section's area does not fall with its thumbweight"
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionDegenerate(SectionDegeneracy::AreaDoesNotFall),
        ));
    }
    let sw = gn_invert(&gn_target(&u), &d, w);
    st.w = w;
    st.wds = sw.at(1);
    Ok(())
}

/// The varying thumbweight's certificate data: I's enclosures on a grid over the
/// stations' equal area thumbweights (a little wider: stations put in later lie between
/// these); empty cells without the equal area thumbweight.
pub fn varying(
    n: usize,
    r: [f64; 2],
    stations: &[GnStation],
    equal_area: bool,
) -> GnVarying {
    let mut vary = GnVarying {
        n,
        r,
        cells: GnAreaCells::default(),
        w: [f64::INFINITY, f64::NEG_INFINITY],
    };
    if equal_area {
        let mut w_lo = f64::INFINITY;
        let mut w_hi = f64::NEG_INFINITY;
        for st in stations {
            w_lo = smin(w_lo, st.w);
            w_hi = smax(w_hi, st.w);
        }
        let pad = 0.05 * (w_hi - w_lo) + 1.0e-6 * (1.0 + smax(w_lo.abs(), w_hi.abs()));
        vary.cells
            .init(n, w_lo - pad, smin(w_hi + pad, 0.5 * (1.0 + w_hi)), 64);
    }
    vary
}

impl GnSectionFsg {
    /// `SmGnSectionFSG(lOrder, dThumbweight)`.
    #[must_use]
    pub const fn new(order: usize, thumbweight: f64) -> Self {
        Self {
            order,
            thumbweight,
            certified_bound: -1.0,
            certified_spans: 0,
            certifications: 0,
            halvings: 0,
            halving_budget: GN_HALVING_BUDGET,
            arcs: ArcSection {
                approximate_arcs: true,
                tol_percent_radius: 0.05,
                mirror: false,
                complement: false,
            },
        }
    }

    /// The chord, order 0 (a chamfer; solidcore's, #2486): the straight section between
    /// the feet.
    #[must_use]
    pub const fn chord() -> Self {
        Self {
            order: 0,
            thumbweight: 0.0,
            certified_bound: -1.0,
            certified_spans: 0,
            certifications: 0,
            halvings: 0,
            halving_budget: GN_HALVING_BUDGET,
            arcs: ArcSection {
                approximate_arcs: true,
                tol_percent_radius: 0.05,
                mirror: false,
                complement: false,
            },
        }
    }

    /// `SmGnSectionFSG(const SmArcSection & crArcs)` (3aae1c4): the order-1 section, the
    /// ball's circle, built as `arcs` says (thumbweight 0).
    #[must_use]
    pub const fn circle(arcs: ArcSection) -> Self {
        Self {
            order: 1,
            thumbweight: 0.0,
            certified_bound: -1.0,
            certified_spans: 0,
            certifications: 0,
            halvings: 0,
            halving_budget: GN_HALVING_BUDGET,
            arcs,
        }
    }

    /// `IsValid`: whether an order and a thumbweight make a G^n section:
    /// `2 <= n <= GN_MAX_ORDER`, and `w < 1` (the section's weights `1 - w + w t` and
    /// `1 - w t` stay positive on [0, 1] and its reparametrizations monotone; b9d6a72) or
    /// the equal area default.
    #[must_use]
    pub fn is_valid(order: usize, thumbweight: f64) -> bool {
        (2..=GN_MAX_ORDER).contains(&order)
            && (thumbweight == GN_THUMBWEIGHT_EQUAL_AREA
                || (thumbweight.is_finite() && thumbweight < 1.0))
    }

    /// `EqualAreaThumbweight`: the w at which the order-n section between two planes
    /// meeting at the angle `alpha` (radians, the angle of the wedge the ball sits in,
    /// `0 < alpha < pi`) takes off, on the same rails, the area the ball's circle does:
    /// `r^2 (cot(alpha/2) - (pi - alpha)/2)`.
    ///
    /// With `e1`, `e2` the rails' points from the edge (`|e_i| = d = r cot(alpha/2)`), the
    /// section takes off `(1/2) d^2 sin(alpha) I(w)`, `I` the integral of `a b' - a' b`
    /// (`sm_GnAreaSum`), so `I(w) = (cot(alpha/2) - (pi - alpha)/2) / (cot(alpha/2)
    /// cos^2(alpha/2))`: with `u = (pi - alpha)/2`, half the angle between the ball's radii
    /// to its contacts, `(sin u - u cos u) / sin^3 u`. `I` falls as w rises (to 0 as w
    /// nears 1) and nears the chord's 1 as w falls, so the root is bisected on a bracket
    /// whose lower end steps down from -1 until it holds it (b9d6a72): a sharp wedge's w is
    /// well below that.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for an order past 2..=4, an angle outside (0, pi), or a
    /// target the bracket does not reach by w = -1000 (a wedge so open or so shut that the
    /// circle takes off next to nothing, or all but the chord's area).
    ///
    /// Deviation (b8ec238): the fork's goes through the thread's memo and counts its
    /// solve; this takes no kernel, so it solves afresh and counts nothing (the same w:
    /// the memo keeps what the solve gives). No blend operation calls it.
    pub fn equal_area_thumbweight(order: usize, alpha: f64) -> Result<f64> {
        if !(alpha > 0.0 && alpha < PI) {
            return Err(SolidError::invalid_input(
                "blend::fillet_section::GnSectionFsg::equal_area_thumbweight",
                "wedge angle",
            ));
        }
        gn_equal_area_w_solve(order, 0.5 * (PI - alpha))
    }

    /// `ThumbweightAt`: the thumbweight at a station whose ball's radii to its contacts
    /// meet at the angle whose cosine is `cos_radii`: the one given, or the equal area one
    /// of the wedge `alpha = pi - (that angle)`, kept in `k`'s memo. Exact for two planes;
    /// elsewhere the section of the station's own wedge (7102bc5).
    ///
    /// # Errors
    ///
    /// Those of [`GnSectionFsg::equal_area_thumbweight`].
    pub fn thumbweight_at(&self, k: &Kernel, cos_radii: f64) -> Result<f64> {
        if self.thumbweight != GN_THUMBWEIGHT_EQUAL_AREA {
            return Ok(self.thumbweight);
        }
        gn_equal_area_w(k, self.order, 0.5 * acos_clamped(cos_radii))
    }
}

/// A span's certificate ([`gn_certify_span_reusing`]) worked out ahead of the section
/// build's walk over a round's spans, beside the other spans', from a guess at the start
/// level the walk will give it (the walk's start for a span comes from the span before's
/// first proved level). The walk takes it only where its own call would be the same: the
/// same start, or a start the span does not read ([`SpanReuse::reads_start`]: it inherits
/// a level that covers it). Everything else the call reads is the walk's: the span's
/// stations and inherited level as the round began, and the varying thumbweight's
/// enclosures of I as a copy ([`GnVarying::absorb`] takes back what it computed; each is a
/// function of its cell alone). So the bounds, levels and failures the walk takes are those
/// it would have made itself, one span after another, whatever the threads did.
pub struct SpanAhead {
    /// The start level it was worked out from.
    pub start: u32,
    /// The span's bound, or the certificate's failure.
    pub bound: Result<f64>,
    /// [`SpanReuse::first`].
    pub first: Option<u32>,
    /// [`SpanReuse::kept`].
    pub kept: Option<CertifiedLevel>,
    /// Its copy of the varying thumbweight, where the section's varies.
    pub vary: Option<GnVarying>,
    /// The blend counts its worker's kernel added while working it out ([`BlendCounts`]).
    pub counts: BlendCounts,
}

/// One span to work out ahead: the level it inherits, the start guessed and the
/// thumbweight's enclosures of I to copy.
pub struct AheadItem<'a> {
    pub inherit: Option<&'a CertifiedLevel>,
    pub start: u32,
    pub vary: &'a GnVarying,
}

/// Whether the walk takes `made` for a span it certifies from `start` (`reads`: whether
/// the span reads its start, [`SpanReuse::reads_start`]): worked out from that start, or
/// from any where the span does not read it. Any other is not the walk's call.
fn takes(made: &SpanAhead, start: u32, reads: bool) -> bool {
    !reads || made.start == start
}

/// Span `j`'s certificate worked out ahead that the walk takes from `start` ([`takes`]);
/// the span's others are dropped (the walk passes each span once a round).
pub fn take_ahead(
    ahead: &mut BTreeMap<usize, Vec<(SpanAhead, Counted)>>,
    j: usize,
    start: u32,
    reads: bool,
) -> Option<(SpanAhead, Counted)> {
    ahead
        .remove(&j)?
        .into_iter()
        .find(|(made, _)| takes(made, start, reads))
}

/// Whether span `j` has a certificate worked out ahead that the walk takes from `start`
/// ([`takes`]).
pub fn has_ahead(
    ahead: &BTreeMap<usize, Vec<(SpanAhead, Counted)>>,
    j: usize,
    start: u32,
    reads: bool,
) -> bool {
    ahead
        .get(&j)
        .is_some_and(|m| m.iter().any(|(made, _)| takes(made, start, reads)))
}

/// Works out ahead, beside each other, span `j` from the walk's start `hint` and every
/// later span of the round (`todo`) that has no certificate worked out from its guess: the
/// walk's rule ([`start_after`]) on the span before's latest certificate, or the guess
/// before where it has none. Whether to go on working spans out ahead this round: not
/// where the helper declined ([`crate::beside::work_beside`]), which leaves the spans to
/// the walk. Each span's pieces are shared over the same workers once more, taken by those
/// with no span left ([`crate::beside::work_beside_nesting`]): a round of a few long spans no
/// longer certifies each one on a single thread.
#[allow(clippy::too_many_arguments)]
pub fn work_ahead(
    k: &Kernel,
    ahead: &mut BTreeMap<usize, Vec<(SpanAhead, Counted)>>,
    j: usize,
    hint: u32,
    todo: &[(usize, Option<Arc<CertifiedLevel>>)],
    stations: &[GnStation],
    vary: &GnVarying,
    certify: &(impl Fn(&Kernel, &GnStation, &GnStation, &AheadItem<'_>) -> SpanAhead + Sync),
) -> bool {
    let mut items: Vec<(usize, &GnStation, &GnStation, AheadItem<'_>)> = Vec::new();
    let mut guess = hint;
    for (i, inherit) in todo.iter().filter(|(i, _)| *i >= j) {
        let (Some(a), Some(b)) = (stations.get(*i), stations.get(i + 1)) else {
            continue;
        };
        let inherit = inherit.as_deref();
        let reads = SpanReuse {
            inherit,
            ..SpanReuse::default()
        }
        .reads_start(a.s, b.s);
        let made = ahead.get(i).map_or(&[][..], Vec::as_slice);
        let fits = made.iter().find(|(s, _)| takes(s, guess, reads));
        if fits.is_none() {
            items.push((
                *i,
                a,
                b,
                AheadItem {
                    inherit,
                    start: guess,
                    vary,
                },
            ));
        }
        if let Some((s, _)) = fits.or_else(|| made.last()) {
            guess = start_after(s.first);
        }
    }
    // (one span alone is the walk's own: made there, its pieces beside each other)
    if items.len() < 2 {
        return true;
    }
    let Some(worked) =
        crate::beside::work_beside_nesting(k, items.len(), |wk, x| match items.get(x) {
            Some((_, a, b, item)) => certify(wk, a, b, item),
            None => SpanAhead {
                start: 0,
                bound: Err(SolidError::invalid_input(
                    OP_CERTIFY,
                    "a span worked out ahead past the round's",
                )),
                first: None,
                kept: None,
                vary: None,
                counts: BlendCounts::default(),
            },
        })
    else {
        return false;
    };
    // the blend counts of every span worked out, taken or not: they count the work the
    // operation did (each area sum is worked out once, in the store its copies share, by
    // whichever span asked first), as the walk's own kernel counts the spans it certifies
    for ((i, ..), made) in items.iter().zip(worked) {
        add_counts(k, &made.0.counts);
        ahead.entry(*i).or_default().push(made);
    }
    true
}

/// Adds `more`, a worker's blend counts ([`counts_since`]), to `k`'s.
pub fn add_counts(k: &Kernel, more: &BlendCounts) {
    let mut c = k.blend_counts.get();
    c.evaluations = c.evaluations.wrapping_add(more.evaluations);
    c.solves = c.solves.wrapping_add(more.solves);
    c.newton_steps = c.newton_steps.wrapping_add(more.newton_steps);
    c.most_newton_steps = c.most_newton_steps.max(more.most_newton_steps);
    c.area_sums = c.area_sums.wrapping_add(more.area_sums);
    c.area_roots = c.area_roots.wrapping_add(more.area_roots);
    c.net_evaluations = c.net_evaluations.wrapping_add(more.net_evaluations);
    k.blend_counts.set(c);
}
