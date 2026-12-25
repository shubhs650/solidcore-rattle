// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::section` has in this crate, besides all that the crates below have under this name.


use super::certificate::arc_rows;
use super::certificate::law_series;
use super::certificate::CertifiedLevel;
use super::certificate::GnLaw;
use super::certificate::NurbsCurve;
use super::certificate::SpanReuse;
use super::form::{
    c1_at, gn_form, gn_form_normalized, hermite_knots, hermite_knots_held, hermite_points_sided,
    without_double,
};
use super::series::{Trunc, VSer};
use super::shared_profile::SharedProfile;
use super::station::knot_line_turns;
use super::station::smax;
use super::station::vec3;
use super::station::GnStation;
use super::station::Nurbs;
use super::station::StationOptions;
use super::tay::acos_clamped;
use super::tay::gn_area_sum;
use super::tay::gn_half_angle;
use super::tay::gn_invert;
use super::tay::gn_target;
use super::tay::gn_wedge_cos;
use super::tay::Ring;
use super::tay::Tay;
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionInput, SectionLimit};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::kernel::Counted;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::p1::CanonicalSurfaceData;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::chamfer::ChamferDefinition;
use crate::surface::procedural_blend::BlendCounts;
use core::sync::atomic::{AtomicU32, Ordering};
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::sync::Arc;

/// How many halvings in a row of a span may leave its proved bound no better than half its
/// parent's proved bound before the certificate stops (#16768). Only halvings between two
/// finite bounds count; a span still unproved (its feet's enclosure failing on every piece)
/// is left to the cap of 4096 stations, since how many halvings Krawczyk's proof needs
/// depends on how far its contraction starts from one, which no order bounds. Derived from
/// the order of the bound on a smooth span of length h: it is the Hermite remainder
/// `h^4 / 384` times the jets' fourth s-derivative bounded over the span's pieces
/// (`gn_certify_span`), order 4 in h. A halving divides `h^4` by 2^4 = 16, and the half
/// starts from its parent's pieces, whose bounds hold over it, so its fourth-derivative
/// bound is no larger: a proved smooth span's bound falls about 16-fold with each halving.
/// The test asks only 2-fold (order 1), the slack being the row terms taken again about the
/// half's own first station. Four halvings in a row that each fall short of order 1 have
/// together gained less than 2^4 = 16, what one halving of the order-4 bound gains: the
/// bound is then not following its order, so the section is degenerate there (an offset
/// nearly collapsing to a curve, as where a ball's radius is close to a face's own radius
/// of curvature), and halving further only multiplies the work, the stations doubling
/// each round to the cap.
pub const MAX_STALLED_HALVINGS: u32 = 4;
pub const OP: &str = "blend::fillet_section::GnSectionFsg";
pub const OP_BUILD: &str = "blend::fillet_section::GnSectionFsg::build";
pub const OP_CERTIFY: &str = "blend::fillet_section::GnSectionFsg::certify";

/// The work one G^n section certificate may do past its first spans: at most
/// [`GN_HALVINGS_PER_SPAN`] halvings per first span plus this many (a halving: a span over its
/// target split at its middle, a station solved there and its two halves certified again).
/// The first spans (one per pair of the solver's stations and knot-line crossings) cost one
/// certification each and are never refused, so the budget grows with the rails. A round
/// whose halvings would take the certificate past the budget is refused before it starts, as
/// not certified within its tolerance ([`crate::error::blend::BlendFailure::NotCertified`]);
/// no size is named. Not upstream (the fork stops only past 4096 stations, which stays, typed
/// the same).
///
/// Measured basis (2026-11-13, every solidcore workspace test and kernel rig case: 579
/// certificates, 576 certified; the goldens reach no G^n certificate): halvings at most 152
/// on at most 113 first spans, and at most 20 past three per first span. The tightest
/// certificates against the budget take 98 halvings on 28 first spans (a budget of 212, 2.16
/// times), a hole's top rim 139 on 61 (311, 2.24 times) and the boss-root section 152 on 75
/// (353, 2.32 times). Scaled with the tolerance held, the solver places more first spans,
/// and the last two take 96 to 211 halvings against budgets of 503 to 857 (4.1 to 5.2 times).
/// The round that motivated it, a 2.99 round whose ball's offset tube is 0.01 across (fuzz
/// body `b27`), needed 1,271 halvings without a budget (about 450 s, measured 2026-11-11), and
/// the budget refused it (123 halvings at 165 stations, end to end). That was before the
/// certificate kept the offset's cancellation near a focal distance (#16652): its enclosures
/// are now tight enough that the round certifies within its budget and builds, and no real
/// round is known to be refused. The boss plate's 0.99 round along a 1 mm arc round (a ball
/// just under the round's tube, the case the stall stop above was added for; measured
/// 2026-11-15, release build) is not refused either: its two certificates take 23 halvings
/// of 209 and 19 of 188, and it builds the same body, to every printed digit, with the budget
/// lifted. The longest measured round, a curvature-continuous fillet along a car body's 6.4 m
/// shoulder (`solidcore-ops/tests/fillet_sheets_long_run.rs`, measured 2026-12-09 with the
/// budget lifted), certifies after 928 halvings on 130 first spans, 7.1 per first span, in six
/// rounds, and builds (G2 with both sheets). Under two levels per first span its budget was
/// 518 and it was refused at 301 halvings; four levels give it 2,078 (2.24 times). A budget
/// predicted from each span's own bound (a halving
/// divides a proved span's bound by 16, the Hermite remainder's `h^4`) was tried before #16652
/// and did not refuse that round: once proved, its spans converge at that rate, so the
/// prediction allowed its whole cost. Counted, not timed: the kernel has no clock, and a count
/// is deterministic.
pub const GN_HALVING_BUDGET: usize = 128;

/// The halvings a G^n section certificate may make per first span, beyond
/// [`GN_HALVING_BUDGET`]: fifteen, four full levels of halving (1 + 2 + 4 + 8: a span halved,
/// then its halves, its quarters and its eighths), so a long round that needs four levels on
/// every first span builds on the per-span part alone, however many first spans it has. Four,
/// not two: the 6.4 m shoulder round (see [`GN_HALVING_BUDGET`]) needs 7.1 halvings per first
/// span, more than the 3 of two levels; with three levels (7) it would fit only through the
/// fixed part, by 1.12 times. Each level divides a proved span's bound by 16 or more in the
/// typical case (the Hermite remainder's `h^4`), so four levels cover a first span up to
/// 16^4 = 65,536 times over its target.
pub const GN_HALVINGS_PER_SPAN: usize = 15;

/// The fork's stop: a certificate past this many stations is refused
/// ([`crate::error::blend::BlendFailure::NotCertified`]), whatever its halvings.
pub const GN_MAX_STATIONS: usize = 4096;

/// `SM_GN_MAX_ORDER`: the highest order of a G^n section.
pub const GN_MAX_ORDER: usize = 4;
/// `SM_GN_THUMBWEIGHT_EQUAL_AREA` (the fork's 6148773 = d01d7b0's 1947a45; 2, outside the
/// thumbweights below 1, since b9d6a72): a value outside the thumbweights' range that a
/// generator resolves at every station, from that station's wedge, to the w at which its
/// section, on the same rails, takes off the area the ball's circle does
/// ([`GnSectionFsg::equal_area_thumbweight`]; 7102bc5): w varies along the blend.
pub const GN_THUMBWEIGHT_EQUAL_AREA: f64 = 2.0;
/// `SM_GN_DEFAULT_THUMBWEIGHT`: the equal area one, [`GN_THUMBWEIGHT_EQUAL_AREA`] (0, the
/// section with no thumbweight, before 6148773).
pub const GN_DEFAULT_THUMBWEIGHT: f64 = GN_THUMBWEIGHT_EQUAL_AREA;

/// `SmArcSection` (the fork's 3aae1c4): how the order-1 section, the ball's circle, is
/// built: with circular arcs as far as the rails allow (`approximate_arcs`, within
/// `tol_percent_radius` of the radius) or exactly; mirrored about the rails' chord; or the
/// larger arc (`complement`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArcSection {
    /// `bApproximateArcs`.
    pub approximate_arcs: bool,
    /// `dTolPercentRadius`.
    pub tol_percent_radius: f64,
    /// `bMirror`.
    pub mirror: bool,
    /// `bComplement`.
    pub complement: bool,
}

impl Default for ArcSection {
    /// `SmArcSection()`: `TRUE, 0.05, FALSE, FALSE`.
    fn default() -> Self {
        Self {
            approximate_arcs: true,
            tol_percent_radius: 0.05,
            mirror: false,
            complement: false,
        }
    }
}

impl ArcSection {
    /// The ball's exact circle: not approximated, mirrored or the larger arc, the order-1
    /// section `Build` takes (cc08236).
    #[must_use]
    pub const fn is_exact_circle(&self) -> bool {
        !self.approximate_arcs && !self.mirror && !self.complement
    }
}

/// The radius, or how the station closes, as the point solve and the enclosure of the same
/// station take it.
pub fn section_law(
    curve: Option<&BSplineCurve>,
    chamfer: Option<ChamferDefinition>,
    shared: Option<SharedProfile>,
) -> Result<Option<GnLaw<'_>>> {
    match curve {
        Some(curve) => Ok(Some(GnLaw::of(curve)?)),
        None => Ok(chamfer
            .and_then(ChamferDefinition::station_setbacks)
            .map(GnLaw::EqualSetback)
            .or_else(|| shared.map(GnLaw::SharedProfile))),
    }
}

/// `GetNaturalInterval` as `(min, max)`.
pub fn interval(c: &BSplineCurve) -> (f64, f64) {
    let i = c.natural_interval();
    (i.min(), i.max())
}

/// A station's foot on face f at sigma^i eps^e.
pub fn foot(st: &GnStation, f: usize, i: usize, e: usize) -> Vec3 {
    let [a, b] = &st.f;
    let fs = if f == 0 { a } else { b };
    let [x, y, z] = &fs.a;
    Vec3::new(x.at(i, e), y.at(i, e), z.at(i, e))
}

/// [`foot`] as the span ending at the station takes it (`sm_InF`, 3bc54a4).
pub fn foot_in(st: &GnStation, f: usize, i: usize, e: usize) -> Vec3 {
    st.in_f(f)
        .map_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN), |fs| {
            let [x, y, z] = &fs.a;
            Vec3::new(x.at(i, e), y.at(i, e), z.at(i, e))
        })
}

/// [`param`] as the span ending at the station takes it (`sm_InX`, 3bc54a4).
pub fn param_in(st: &GnStation, q: usize, i: usize, e: usize) -> f64 {
    st.in_x(q).map_or(f64::NAN, |x| x.at(i, e))
}

/// Coordinate q (x, y, z) of a vector.
fn vec3_at(v: Vec3, q: usize) -> f64 {
    match q {
        0 => v.x,
        1 => v.y,
        2 => v.z,
        _ => f64::NAN,
    }
}

/// A station's foot parameter q (u1, v1, u2, v2) at sigma^i eps^e.
pub fn param(st: &GnStation, q: usize, i: usize, e: usize) -> f64 {
    st.x.get(q).map_or(f64::NAN, |x| x.at(i, e))
}

/// `smos_Min(a, b)`: `(a < b) ? a : b`.
#[inline]
pub fn smin(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `SM_GN_W_MEMO`: the most equal area thumbweights [`ThumbweightMemo`] keeps before it
/// starts again. A guard on memory only: no case reaches it (one operation solved 9 at most
/// here, on the boss root; the fork's largest gate, the twisted wedge with its definition's
/// grading, 12150), and clearing it changes no result.
pub const GN_W_MEMO: usize = 65536;

/// `t_sWMemo` (b8ec238, smlib#109): the equal area thumbweights [`gn_equal_area_w`]
/// solved, by order and u's bits (the same u, the same root). Emptied as the outermost
/// [`OperationScope`] opens, and when it grows past [`GN_W_MEMO`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ThumbweightMemo {
    pub roots: BTreeMap<(usize, u64), f64>,
    /// The area integral's series in w at a thumbweight ([`gn_area_series`]), by order and
    /// w's bits: not the fork's, which sums it again at every station.
    pub series: BTreeMap<(usize, u64), Tay<f64>>,
}

impl ThumbweightMemo {
    /// The memo's thumbweights.
    #[must_use]
    pub fn len(&self) -> usize {
        self.roots.len()
    }

    /// Whether it keeps none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.roots.is_empty()
    }
}

/// `sm_GnEqualAreaWSolve`: the thumbweight at which the order-n section takes off what
/// the ball's circle does, for half the angle u between the ball's radii
/// ([`GnSectionFsg::equal_area_thumbweight`]): the root of `I(w) = target(u)`.
pub fn gn_equal_area_w_solve(order: usize, u: f64) -> Result<f64> {
    const OP_EA: &str = "blend::fillet_section::GnSectionFsg::equal_area_thumbweight";
    if !((2..=GN_MAX_ORDER).contains(&order) && u > 0.0 && u < 0.5 * PI) {
        return Err(SolidError::invalid_input(OP_EA, "order or wedge angle"));
    }
    let target = gn_target(&Tay::<f64>::lift(u)).at(0);
    let mut lo = -1.0_f64;
    let mut hi = 1.0 - 1.0e-9;
    let mut held = target >= gn_area_sum::<f64>(order, hi);
    while held && gn_area_sum::<f64>(order, lo) < target {
        hi = lo;
        lo = 2.0 * lo - 1.0;
        held = lo >= -1.0e3;
    }
    if !held {
        return Err(SolidError::invalid_input(
            OP_EA,
            "no thumbweight gives this wedge's section the ball's circle's area",
        ));
    }
    let mut it = 0;
    while it < 200 && hi - lo > 1.0e-15 * (1.0 - lo) {
        let mid = 0.5 * (lo + hi);
        if gn_area_sum::<f64>(order, mid) > target {
            lo = mid;
        } else {
            hi = mid;
        }
        it += 1;
    }
    Ok(0.5 * (lo + hi))
}

/// A face's inner knots in u (`c = 0`) or v, each once.
pub fn inner_knots(nf: &Nurbs, c: usize) -> Vec<f64> {
    let (kv, deg) = if c == 0 { (&nf.u, nf.p) } else { (&nf.v, nf.q) };
    let mut inner: Vec<f64> = Vec::new();
    let mut m = deg + 1;
    while m + deg + 1 < kv.len() {
        let km = kv.get(m).copied().unwrap_or(f64::NAN);
        if inner.last().is_none_or(|&b| km > b) {
            inner.push(km);
        }
        m += 1;
    }
    inner
}

/// Whether a foot's parameter crosses the knot `dk` between two stations, `xa` to `xb`.
pub fn crosses_knot(xa: f64, xb: f64, dk: f64) -> bool {
    let margin = 1.0e-9 * (1.0 + dk.abs());
    (xa < dk - margin && xb > dk + margin) || (xa > dk + margin && xb < dk - margin)
}

/// The factor a span's sampled error is taken at as its bound with "Certify geometry" off
/// ([`sampled_span_error`]). A cubic Hermite span's error is at most `h^4 / 384` times its
/// largest fourth derivative, reached at its middle where that derivative is constant, and the
/// samples include the middle: the factor covers a fourth derivative that varies along the
/// span. Measured on the benchmark designs and the fillet rig, the net's largest distance from
/// its definition on a dense grid was at most 0.50 of the bound so taken.
pub const SAMPLED_SAFETY: f64 = 2.0;

/// The failure of a build that returned no surface where it does not check the solver's
/// feet: only a build with the feet check returns none.
pub fn no_surface_built() -> SolidError {
    SolidError::blend(
        OP,
        BlendFailure::Defect {
            why: "the build returned no surface without its feet check, the only path that \
                  returns none",
        },
    )
}

/// The order-n section's control points across: `3 n + 2`, 3 for the ball's circle, 2 for
/// the chord (#2486).
pub const fn section_width(n: usize) -> usize {
    match n {
        0 => 2,
        1 => 3,
        _ => 3 * n + 2,
    }
}

/// The net of a blend's Hermite spans (`Build`'s): the spans' homogeneous rows joined
/// along s (a span's first row is the one before's last) on the stations `ss`, cubic along
/// s, of `ld` control points across, its control points the rows divided by their weights
/// and its weights scaled by `1 / sqrt(w_min w_max)`.
///
/// # Errors
///
/// `SM_ERR` for spans that are not the stations' (their number or size) or a weight that is
/// not positive; those of the canonical surface.
pub fn net_of_spans(
    ss: &[f64],
    spans: &[(Vec<Vec3>, Vec<f64>)],
    ld: usize,
) -> Result<BSplineSurface> {
    let (u_knots, u_mult) = hermite_knots(ss);
    let lnu = 3 * spans.len() + 1;
    if spans.len() + 1 != ss.len() {
        return Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the section's spans do not number its stations less one: its callers \
                      build one span between each two stations",
            },
        ));
    }
    let mut homog: Vec<Vec3> = Vec::new();
    let mut wv: Vec<f64> = Vec::new();
    for (j, (h, w)) in spans.iter().enumerate() {
        let skip = if j == 0 { 0 } else { ld };
        homog.extend(h.iter().copied().skip(skip));
        wv.extend(w.iter().copied().skip(skip));
    }
    if homog.len() != lnu * ld || wv.len() != lnu * ld {
        return Err(SolidError::blend(
            OP,
            BlendFailure::Defect {
                why: "the section's rows are not the size of its spans: each span is built \
                      four rows of the section's width",
            },
        ));
    }
    let mut w_min = BIG_DOUBLE;
    let mut w_max = 0.0_f64;
    for &w in &wv {
        w_min = if w_min < w { w_min } else { w }; // smos_Min
        w_max = smax(w_max, w);
    }
    let positive = w_min > 0.0;
    if !positive {
        // "a weight of the section's rows is not positive"
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionDegenerate(SectionDegeneracy::WeightOrLengthZero),
        ));
    }
    let w_scale = 1.0 / crate::geom::vector3d::sqrt(w_min * w_max);
    let mut cps: Vec<Point3> = Vec::new();
    let mut wts: Vec<f64> = Vec::new();
    for (&h, &w) in homog.iter().zip(&wv) {
        cps.push(h * (1.0 / w));
        wts.push(w * w_scale);
    }
    BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 3,
        v_degree: ld - 1,
        control_points: &cps,
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &u_mult,
        v_multiplicities: &[ld, ld],
        u_knots: &u_knots,
        v_knots: &[0.0, 1.0],
        knot_type: KnotType::Unspecified,
        weights: Some(&wts),
        uv_domain: None,
    })
}

/// How a blend's net follows its stations: the section's order, its thumbweight (the
/// equal area one resolved per station), and whether the ball's radius follows a law. The
/// net is the Hermite interpolant along s of the section's rows at the stations: the arc's
/// rows (n = 1), each station's own form's rows (the equal area thumbweight), or the jets
/// themselves, which one form's rows are linear in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetForm {
    /// n.
    pub n: usize,
    /// w, or [`GN_THUMBWEIGHT_EQUAL_AREA`].
    pub thumbweight: f64,
    /// The thumbweight is the equal area one, resolved per station.
    pub equal_area: bool,
    /// The ball's radius follows a law (n = 1).
    pub law: bool,
}

/// What a station gives the net's Hermite curves: per curve its value, its s-derivative
/// as the span starting there takes it (`d`) and as the one ending there does (`d_in`).
/// The curves are the rows `W_j P_j` with their weights `W_j` in `w*` (in x), or for one
/// fixed form the jets `c_ik` (index `f (n + 1) + k`, `w*` empty).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StationRows {
    pub v: Vec<Vec3>,
    pub d: Vec<Vec3>,
    pub d_in: Vec<Vec3>,
    pub w: Vec<Vec3>,
    pub wd: Vec<Vec3>,
    pub wd_in: Vec<Vec3>,
}

impl NetForm {
    /// The section's control points across ([`section_width`]).
    pub const fn width(&self) -> usize {
        section_width(self.n)
    }

    /// A station's values and s-derivatives of the curves the net interpolates.
    pub fn station_rows(&self, st: &GnStation) -> Result<StationRows> {
        let n = self.n;
        let ld = self.width();
        let mut out = StationRows::default();
        if n == 1 {
            // the ball's circle: the station's arc rows (sm_ArcRows) and their
            // s-derivatives, as the span starting there and the one ending there take them
            let o = [0.0_f64; 3];
            for l_in in [false, true] {
                let mut rho = [[Tay::<f64>::zero(); 3]; 2];
                let mut mc = [Tay::<f64>::zero(); 3];
                for q in 0..3 {
                    for (f, rf) in rho.iter_mut().enumerate() {
                        let value = foot(st, f, 0, 0);
                        let d = if l_in {
                            foot_in(st, f, 1, 0)
                        } else {
                            foot(st, f, 1, 0)
                        };
                        if let Some(x) = rf.get_mut(q) {
                            *x = Tay::of_terms(vec3_at(value, q), vec3_at(d, q));
                        }
                    }
                    // the centre's s-derivatives, as the span the rows are for takes them
                    let cv = st.v.a.get(q).map_or(f64::NAN, |c| c.at(0, 0));
                    let from = if l_in && st.sided { &st.vl } else { &st.v };
                    let cd = from.a.get(q).map_or(f64::NAN, |c| c.at(1, 0));
                    if let Some(x) = mc.get_mut(q) {
                        *x = Tay::of_terms(cv, cd);
                        if self.law {
                            x.c[2] = from.a.get(q).map_or(f64::NAN, |c| c.at(2, 0));
                        }
                    }
                }
                if self.law {
                    // a varying ball: the circle it touches the envelope along, about
                    // m + k m', k = (rho1 - m) . m' / m' . m' (0d43b4c)
                    let mut dm = [Tay::<f64>::zero(); 3];
                    for (dq, mq) in dm.iter_mut().zip(mc.iter_mut()) {
                        *dq = Tay::of_terms(mq.c[1], 2.0 * mq.c[2]);
                        mq.c[2] = 0.0;
                    }
                    let mut dd = Tay::<f64>::zero();
                    let mut bd = Tay::<f64>::zero();
                    for ((&dq, &mq), &r0q) in dm.iter().zip(&mc).zip(&rho[0]) {
                        dd = dd + dq * dq;
                        bd = bd + (r0q - mq) * dq;
                    }
                    let moving = dd.c[0] > 0.0;
                    if !moving {
                        // "the balls' centres stand still"
                        return Err(SolidError::blend(
                            OP,
                            BlendFailure::SectionDegenerate(SectionDegeneracy::CentresStandStill),
                        ));
                    }
                    let kk = bd / dd;
                    for (mq, &dq) in mc.iter_mut().zip(&dm) {
                        *mq = *mq + kk * dq;
                        for c in mq.c.iter_mut().skip(2) {
                            *c = 0.0;
                        }
                    }
                }
                let [rho0, rho1] = &rho;
                let Some((h, w)) = arc_rows(rho0, rho1, &mc, o) else {
                    // "a section of the ball's circle is a half turn or more"
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::SectionDegenerate(SectionDegeneracy::ArcHalfTurn),
                    ));
                };
                for (hj, wj) in h.iter().zip(&w).take(ld) {
                    let sd = Vec3::new(hj[0].at(1), hj[1].at(1), hj[2].at(1));
                    if l_in {
                        out.d_in.push(sd);
                        out.wd_in.push(Vec3::new(wj.at(1), 0.0, 0.0));
                        continue;
                    }
                    out.v.push(Vec3::new(hj[0].at(0), hj[1].at(0), hj[2].at(0)));
                    out.d.push(sd);
                    out.w.push(Vec3::new(wj.at(0), 0.0, 0.0));
                    out.wd.push(Vec3::new(wj.at(1), 0.0, 0.0));
                }
            }
        } else if self.equal_area {
            // the station's own form (over W_0): every row W_j P_j and weight W_j, their
            // values and s-derivatives there (the form's in w(s) and the jets'), as the span
            // starting here takes them, then as the one ending here (3bc54a4)
            for l_in in [false, true] {
                let wds = if l_in { st.in_wds() } else { st.wds };
                let sf = gn_form_normalized(n, Tay::of_terms(st.w, wds));
                for j in 0..ld {
                    let mut sv = Vec3::new(0.0, 0.0, 0.0);
                    let mut sd = Vec3::new(0.0, 0.0, 0.0);
                    for (f, gf) in sf.g.iter().enumerate() {
                        for (kk, gk) in gf.iter().enumerate().take(n + 1) {
                            let c = foot(st, f, 0, kk);
                            let c1 = if l_in {
                                foot_in(st, f, 1, kk)
                            } else {
                                foot(st, f, 1, kk)
                            };
                            let g = gk.get(j).copied().unwrap_or_else(|| Tay::lift(f64::NAN));
                            sv += c * g.at(0);
                            sd = sd + c * g.at(1) + c1 * g.at(0);
                        }
                    }
                    let wj = sf.w.get(j).copied().unwrap_or_else(|| Tay::lift(f64::NAN));
                    if l_in {
                        out.d_in.push(sd);
                        out.wd_in.push(Vec3::new(wj.at(1), 0.0, 0.0));
                        continue;
                    }
                    out.v.push(sv);
                    out.d.push(sd);
                    out.w.push(Vec3::new(wj.at(0), 0.0, 0.0));
                    out.wd.push(Vec3::new(wj.at(1), 0.0, 0.0));
                }
            }
        } else {
            // one section's form: its rows are linear in the jets, so the jets carry them
            for f in 0..2 {
                for kk in 0..=n {
                    out.v.push(foot(st, f, 0, kk));
                    out.d.push(foot(st, f, 1, kk));
                    out.d_in.push(foot_in(st, f, 1, kk));
                }
            }
        }
        Ok(out)
    }

    /// The net's span between stations `a` and `b` (`ra`, `rb` their
    /// [`NetForm::station_rows`]): its homogeneous control points `W P` and weights `W`,
    /// 4 along s by [`NetForm::width`] across, `[i * width + j]`.
    pub fn span(
        &self,
        a: &GnStation,
        ra: &StationRows,
        b: &GnStation,
        rb: &StationRows,
    ) -> (Vec<Vec3>, Vec<f64>) {
        let ld = self.width();
        let ss = [a.s, b.s];
        let hermite = |va: &[Vec3], da: &[Vec3], vb: &[Vec3], db: &[Vec3], dib: &[Vec3], q: usize| {
            let at = |x: &[Vec3]| {
                x.get(q)
                    .copied()
                    .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN))
            };
            hermite_points_sided(
                &ss,
                &[at(va), at(vb)],
                &[at(da), at(db)],
                &[at(&ra.d_in), at(dib)],
            )
        };
        let mut homog = vec![Vec3::new(0.0, 0.0, 0.0); 4 * ld];
        let mut wv = vec![0.0_f64; 4 * ld];
        if self.n == 1 || self.equal_area {
            for j in 0..ld {
                let hp = hermite(&ra.v, &ra.d, &rb.v, &rb.d, &rb.d_in, j);
                let wp = {
                    let at = |x: &[Vec3]| {
                        x.get(j)
                            .copied()
                            .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN))
                    };
                    hermite_points_sided(
                        &ss,
                        &[at(&ra.w), at(&rb.w)],
                        &[at(&ra.wd), at(&rb.wd)],
                        &[at(&ra.wd_in), at(&rb.wd_in)],
                    )
                };
                for i in 0..4 {
                    if let (Some(h), Some(w), Some(&p), Some(q)) = (
                        homog.get_mut(i * ld + j),
                        wv.get_mut(i * ld + j),
                        hp.get(i),
                        wp.get(i),
                    ) {
                        *h = p;
                        *w = q.x;
                    }
                }
            }
        } else if self.n == 0 {
            // the chord (#2486): its rows are the feet, weights 1
            for j in 0..ld {
                let hp = hermite(&ra.v, &ra.d, &rb.v, &rb.d, &rb.d_in, j);
                for i in 0..4 {
                    if let (Some(h), Some(w), Some(&p)) =
                        (homog.get_mut(i * ld + j), wv.get_mut(i * ld + j), hp.get(i))
                    {
                        *h = p;
                        *w = 1.0;
                    }
                }
            }
        } else {
            // the jets' Hermite curves, then one form's rows of them
            let n = self.n;
            let form = gn_form(n, self.thumbweight);
            let jets: Vec<Vec<Vec3>> = (0..2 * (n + 1))
                .map(|q| hermite(&ra.v, &ra.d, &rb.v, &rb.d, &rb.d_in, q))
                .collect();
            let jet = |f: usize, kk: usize, i: usize| -> Vec3 {
                jets.get(f * (n + 1) + kk)
                    .and_then(|j| j.get(i))
                    .copied()
                    .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN))
            };
            for i in 0..4 {
                for j in 0..ld {
                    let mut p = Vec3::new(0.0, 0.0, 0.0);
                    for (f, gf) in form.g.iter().enumerate() {
                        for (kk, g) in gf.iter().enumerate().take(n + 1) {
                            p += jet(f, kk, i) * g.get(j).copied().unwrap_or(f64::NAN);
                        }
                    }
                    if let (Some(h), Some(w)) = (homog.get_mut(i * ld + j), wv.get_mut(i * ld + j))
                    {
                        *h = p;
                        *w = form.w.get(j).copied().unwrap_or(f64::NAN);
                    }
                }
            }
        }
        (homog, wv)
    }
}

/// The first level a span's certificate tries after a span whose first proved level was
/// `first` (none proved: 0): one coarser, so the span is certified at the same level as the
/// one before or one coarser without the levels below.
pub fn start_after(first: Option<u32>) -> u32 {
    first.map_or(0, |f| f.saturating_sub(1))
}

/// A span's sampled error worked out ahead ([`sampled_errors_ahead`]): what
/// [`sampled_span_error`] gave, the end station it solved for its memo, and the work it
/// counted on its worker's kernel.
pub struct SampledAhead {
    /// The span's sampled error, or the cancel or empty fuel tank that stopped it.
    pub error: Result<f64>,
    /// The memo's entries the span added (its end station's series on the pieces before it).
    pub before: std::collections::HashMap<u64, GnStation>,
    /// The kernel's work counts the span made.
    pub counted: Counted,
    /// The blend counts the span made.
    pub counts: BlendCounts,
}

/// The blend counts a worker's kernel added from `before` (its copy of the caller's, as
/// [`Kernel::metadata_view`] starts it) to `after`; the most Newton steps of one solve is
/// `after`'s.
pub fn counts_since(before: BlendCounts, after: BlendCounts) -> BlendCounts {
    BlendCounts {
        evaluations: after.evaluations.wrapping_sub(before.evaluations),
        solves: after.solves.wrapping_sub(before.solves),
        newton_steps: after.newton_steps.wrapping_sub(before.newton_steps),
        most_newton_steps: after.most_newton_steps,
        area_sums: after.area_sums.wrapping_sub(before.area_sums),
        area_roots: after.area_roots.wrapping_sub(before.area_roots),
        net_evaluations: after.net_evaluations.wrapping_sub(before.net_evaluations),
    }
}
