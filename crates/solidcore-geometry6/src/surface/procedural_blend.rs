// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A blend surface stored as its definition (opt-in, not upstream): the two surfaces the
//! ball rolls on, its radius or radius law, the section's order and thumbweight rule and
//! the leader that fixes its parameter. Its net, a certified B-spline approximation, is
//! what bounds, seeds, the surface cache and tessellation use.
//!
//! Not in the pinned upstream: the SolidCraft fork's `source/SMLib/inc/SmProceduralBlend.h`,
//! `source/SMLib/src/SmProceduralBlend.cpp` and `source/SMLib/inc/SmBlendNetScope.h`
//! (tangency-labs/smlib@014f66f, c6d9b9a and bb9f45e, smlib#79, merged at 5e8c9c1).
//!
//! | Rust                                         | Fork                                         |
//! |----------------------------------------------|----------------------------------------------|
//! | [`ProceduralBlend`]                          | `SmProceduralBlend`                          |
//! | [`BlendDefinition`]                          | its definition members (`m_apSupport` .. `m_bSwapped`) |
//! | [`ProceduralBlend::create`]                  | `SmProceduralBlend::Create`                  |
//! | [`ProceduralBlend::net`]                     | the `SmBSplineSurface` base (its evaluators called explicitly) |
//! | [`ProceduralBlend::depth`]                   | `GetDepth`                                   |
//! | [`ProceduralBlend::definition_parameters`]   | `DefinitionParameters`                       |
//! | `reparametrize_map` (private)                | `ReparametrizeMap`                           |
//! | [`ProceduralBlend::toggle_swap_uv_bit`]      | `ToggleSwapUVBit`                            |
//! | [`ProceduralBlend::same_definition`]         | `operator==` (past the net's)                |
//! | [`ProceduralBlend::read_from_db`], `read_curve` (private) | `ReadFromDB`, `sm_ReadCurve`     |
//! | [`ProceduralBlend::evaluate_definition`]     | `EvaluateDefinition` ([`crate::blend::fillet_section::definition`]) |
//! | [`PROCEDURAL_BLEND_TYPE`], [`BLEND_MAX_DEPTH`] | `SmProceduralBlend_TYPE`, `SM_BLEND_MAX_DEPTH` |
//! | [`NetScope`], [`NetScope::is_active`]        | `SmBlendNetScope`, `IsActive` (#2510: with the caller's tolerance, [`NetScope::within`]) |
//! | [`ProceduralBlend::recertify`], [`recertify_faces`] | not in the fork (#2388; the Ball's `SmBallPatch::IsOnSphere` is its counterpart) |
//! | [`record`], [`convert`]                      | not in the fork (#2388: the definition as plain data) |
//! | [`chamfer`], order 0                         | not in the fork (#2486: a chamfer, the chord, its sizes kept) |
//! | [`BlendCounts`]                              | `SmBlendCounts` (`GetCounts`, `ResetCounts` on [`crate::kernel::Kernel`]) |
//!
//! Deviations:
//! - **Kernel state.** The fork's `thread_local` net-scope depth and its process-wide
//!   evaluation counts are fields of [`crate::kernel::Kernel`] (`blend_net_tolerance`,
//!   `blend_counts`). They are `Cell`s: the evaluators that read the scope and count their
//!   work take `&Kernel` (every surface evaluation does), so they cannot take
//!   `&mut Kernel`. A `Cell` keeps the kernel `Send`, and the values are deterministic
//!   (one kernel, one thread at a time).
//! - **The scope's tolerance (#2510).** The fork's scope is a depth: inside it every blend
//!   is its net. Here a scope carries the tolerance its caller needs, and a blend is its
//!   net where its certified bound is at most that tolerance ([`ProceduralBlend::net_answers`]),
//!   its definition elsewhere; [`NetScope::new`] is the fork's scope (any bound). A
//!   definition's station solve evaluates its supports as their definitions
//!   ([`NetScope::exact`]), so S stays exact to rounding inside any scope.
//! - **Identity.** The fork's serial (`m_lSerial`, from the process-wide `s_lLastSerial`)
//!   is a [`DefinitionIdentity`] the definition holds, compared by identity: unique
//!   among every definition alive in any kernel, so the station memo of one kernel never
//!   takes the station of a definition another kernel (another thread) made (#2388).
//! - **Ownership.** The supports, the leader, the seeds and the law are owned values, not
//!   pointers; a copy is a deep copy, as the fork's `CopyDefinition`.
//! - **Sides at the domain's ends.** The fork takes the partials on the side of s its
//!   caller's flags name everywhere. At an end of the domain the side is the one inside
//!   it here, as a B-spline's end is its end span's: an end station on a support's knot
//!   line (the old boundary of a support's extension, only G1 there) took the support's
//!   partials past it, and the round's tangent along s at its end was the extension's.
//! - **Nesting.** A support may itself be a procedural blend, at most
//!   [`BLEND_MAX_DEPTH`] deep (the fork's cap, checked at [`ProceduralBlend::create`]),
//!   so every walk over the supports is bounded by 3.
pub(crate) use ::solidcore_base::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_blend::*;

pub(crate) mod bead {
    pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
    pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
}
pub mod corner;
pub mod exact;

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;
use crate::blend::fillet_section::shared_profile::SharedProfile;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};

/// `SmBlendNetScope`, with the tolerance its caller asks for (#2510), for every definition
/// with a certified net (a blend's, and a swept wall's through
/// [`crate::surface::procedural_sweep::SweepRef`], #2572): while one lives, a
/// procedural blend's `Evaluate`, `EvaluateSimple` and `EvaluatePoint` on the kernel are
/// its net's wherever the net's certified bound is at most that tolerance
/// ([`ProceduralBlend::net_answers`]), the definition's elsewhere. The net is within its
/// bound of the definition, so it answers a request at or above the bound; a request
/// below it is answered by S, at the points asked for only. [`NetScope::new`] asks for no
/// accuracy (meshing, display, the surface cache and a solver's first guess take the net
/// whatever its bound); [`NetScope::within`] asks for a tolerance; [`NetScope::exact`]
/// asks for S. Scopes nest, the innermost deciding, and a scope's end restores the one
/// around it.
#[derive(Debug)]
pub struct NetScope<'k> {
    tolerance: &'k Cell<f64>,
    outer: f64,
}

impl<'k> NetScope<'k> {
    /// Enters a scope on `k` that takes every blend's net (`SmBlendNetScope()`).
    #[must_use]
    pub fn new(k: &'k Kernel) -> Self {
        Self::within(k, f64::INFINITY)
    }

    /// Enters a scope on `k` whose evaluations are needed to `tolerance` (a length at
    /// part scale): a blend whose net's bound is at most `tolerance` evaluates as its
    /// net. A tolerance that is not a positive number asks for S.
    #[must_use]
    pub fn within(k: &'k Kernel, tolerance: f64) -> Self {
        let cell = &k.blend_net_tolerance;
        let outer = cell.replace(requested(tolerance));
        Self {
            tolerance: cell,
            outer,
        }
    }

    /// Enters a scope on `k` in which every blend evaluates as its definition, S, inside
    /// any scope around it (a definition's own station solve on its supports).
    #[must_use]
    pub fn exact(k: &'k Kernel) -> Self {
        Self::within(k, 0.0)
    }

    /// `f` run inside [`NetScope::new`] on `k`.
    pub fn with_net<R>(k: &Kernel, f: impl FnOnce() -> R) -> R {
        let _scope = NetScope::new(k);
        f()
    }

    /// `f` run inside [`NetScope::within`] `tolerance` on `k`.
    pub fn with_tolerance<R>(k: &Kernel, tolerance: f64, f: impl FnOnce() -> R) -> R {
        let _scope = NetScope::within(k, tolerance);
        f()
    }

    /// `f` run on `k` with the tolerance of [`NetScope::within`], for an operation that
    /// changes the kernel (a scope holds the kernel borrowed). The scope around it is
    /// restored when `f` returns.
    pub fn within_mut<R>(k: &mut Kernel, tolerance: f64, f: impl FnOnce(&mut Kernel) -> R) -> R {
        let outer = k.blend_net_tolerance.replace(requested(tolerance));
        let r = f(k);
        k.blend_net_tolerance.set(outer);
        r
    }

    /// `IsActive`: whether `k` is inside a scope that takes some blend's net.
    #[must_use]
    pub fn is_active(k: &Kernel) -> bool {
        k.blend_net_tolerance.get() > 0.0
    }

    /// The tolerance the innermost scope on `k` asks for: 0 outside every scope (S),
    /// infinite inside [`NetScope::new`].
    #[must_use]
    pub fn tolerance(k: &Kernel) -> f64 {
        k.blend_net_tolerance.get()
    }
}

impl Drop for NetScope<'_> {
    fn drop(&mut self) {
        self.tolerance.set(self.outer);
    }
}

/// A blend's definition (the members of `SmProceduralBlend` past its net). A clone
/// keeps the identity: it is the same definition (the fork's copy constructor renews it,
/// which only matters once one of the two moves, and every move here renews).
#[derive(Clone)]
pub struct BlendDefinition {
    /// `m_apSupport`: the surfaces S1, S2 the ball rolls on (owned copies).
    pub supports: [Box<Surface>; 2],
    /// `m_adSide`: the ball's side of each support, +-1 along its normal.
    pub sides: [f64; 2],
    /// `m_adR`: the ball's offsets from S1 and S2 (its radius, both), when there is no law.
    pub offsets: [f64; 2],
    /// `m_pLaw`: the radius r(s) as the x of a curve over the leader's parameter, or none.
    pub law: Option<BSplineCurve>,
    /// `m_lOrder`: the section's order n, 0 to 4 (0 the chord, a chamfer: not the fork's,
    /// #2486).
    pub order: u32,
    /// `m_dThumbweight`: n >= 2, the G^n section's thumbweight rule (0 for n = 1).
    pub thumbweight: f64,
    /// `m_pLeader`: the leader L(s).
    pub leader: BSplineCurve,
    /// `m_apSeed`: the feet's uv on each support, over s.
    pub seeds: [BSplineCurve; 2],
    /// `m_dBound`: the net's certified distance from the definition, > 0.
    pub bound: f64,
    /// A chamfer's sizes (order 0 only; not the fork's, #2486): what its offsets were
    /// asked as.
    pub chamfer: Option<ChamferDefinition>,
    /// `m_adA`: `(s, t) = (a[0] + b[0] p, a[1] + b[1] q)`.
    pub map_a: [f64; 2],
    /// `m_adB`.
    pub map_b: [f64; 2],
    /// `m_bSwapped`: `(p, q)` is `(v, u)`.
    pub swapped: bool,
    /// `m_lSerial`: the definition's identity for the station memo, new whenever the
    /// definition is made or moved (`Renew`), never reused while it is held.
    pub identity: Arc<DefinitionIdentity>,
    /// Not the fork's: built with "Certify geometry" off ([`Kernel::certify_geometry`]),
    /// `bound` is the construction's sampled estimate, not proved. [`ProceduralBlend::recertify`]
    /// proves it on a certifying kernel and never refuses it (docs/definitions-and-certificates.md
    /// §4.7).
    pub uncertified: bool,
    /// Not the fork's: the height profile both supports share, read from them where the
    /// definition is made and carried with its motions: its stations close on it
    /// ([`crate::blend::fillet_section::shared_profile`]).
    pub shared: Option<SharedProfile>,
}

/// As derived, but `uncertified` is written only when set: a certified definition prints as it
/// did before the mark (its text is what tests and digests of a surface read), and so is
/// `shared`, which only supports of one height profile have.
impl std::fmt::Debug for BlendDefinition {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut d = f.debug_struct("BlendDefinition");
        d.field("supports", &self.supports)
            .field("sides", &self.sides)
            .field("offsets", &self.offsets)
            .field("law", &self.law)
            .field("order", &self.order)
            .field("thumbweight", &self.thumbweight)
            .field("leader", &self.leader)
            .field("seeds", &self.seeds)
            .field("bound", &self.bound)
            .field("chamfer", &self.chamfer)
            .field("map_a", &self.map_a)
            .field("map_b", &self.map_b)
            .field("swapped", &self.swapped)
            .field("identity", &self.identity);
        if self.uncertified {
            d.field("uncertified", &self.uncertified);
        }
        if self.shared.is_some() {
            d.field("shared", &self.shared);
        }
        d.finish()
    }
}

/// The inputs of [`ProceduralBlend::create`] (`SmProceduralBlend::Create`'s arguments).
#[derive(Debug, Clone, Copy)]
pub struct BlendDefinitionInput<'a> {
    /// `apSupport`.
    pub supports: [&'a Surface; 2],
    /// `crSide`.
    pub sides: [f64; 2],
    /// `crOffset`: radius lengths for a round and signed normal offsets for a chamfer.
    pub offsets: [f64; 2],
    /// `cpLaw`.
    pub law: Option<&'a BSplineCurve>,
    /// `lOrder`.
    pub order: u32,
    /// `dThumbweight`.
    pub thumbweight: f64,
    /// `crLeader`.
    pub leader: &'a BSplineCurve,
    /// `apSeed`.
    pub seeds: [&'a BSplineCurve; 2],
    /// `dBound`.
    pub bound: f64,
    /// A chamfer's sizes: present exactly for order 0, its offsets `offsets` (#2486).
    pub chamfer: Option<ChamferDefinition>,
}

/// `SmProceduralBlend`: a blend of order n between two surfaces, by its definition, on
/// its net (the `SmBSplineSurface` it derives from).
#[derive(Debug, Clone)]
pub struct ProceduralBlend {
    /// The net: the certified B-spline approximation (the base class).
    pub net: BSplineSurface,
    /// The definition.
    pub def: BlendDefinition,
}

impl ProceduralBlend {
    /// Not upstream (#20158): writes this blend's net and non-support definition fields into
    /// `d` (its two support surfaces are pushed onto the caller's iterative stack so digesting
    /// nested blends uses no recursion). `identity` is a station-memo key only and is omitted.
    pub(crate) fn eval_content_head(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        use crate::geom::content::Content;
        let Self { net, def } = self;
        let BlendDefinition {
            supports: _,
            sides,
            offsets,
            law,
            order,
            thumbweight,
            leader,
            seeds,
            bound,
            chamfer,
            map_a,
            map_b,
            swapped,
            identity: _,
            uncertified,
            // (the supports and the seeds give it)
            shared: _,
        } = def;
        d.tag(0xB1E4);
        net.content(d)?;
        d.f64(sides[0]);
        d.f64(sides[1]);
        d.f64(offsets[0]);
        d.f64(offsets[1]);
        match law {
            Some(c) => {
                d.bool(true);
                c.content(d)?;
            }
            None => d.bool(false),
        }
        d.u64(u64::from(*order));
        d.f64(*thumbweight);
        leader.content(d)?;
        seeds[0].content(d)?;
        seeds[1].content(d)?;
        d.f64(*bound);
        match chamfer {
            Some(ch) => {
                d.bool(true);
                ch.content(d);
            }
            None => d.bool(false),
        }
        d.f64(map_a[0]);
        d.f64(map_a[1]);
        d.f64(map_b[0]);
        d.f64(map_b[1]);
        d.bool(*swapped);
        // (a certified definition's content is as it was before the mark)
        if *uncertified {
            d.tag(0xB1E5);
        }
        Some(())
    }
}

/// `GetDepth` of a support: 1 more than a procedural support's depth, else 0.
pub fn support_depth(surface: &Surface) -> u32 {
    match surface.kind() {
        SurfaceKind::ProceduralBlend(p) => p.depth(),
        _ => 0,
    }
}

/// `CountEvaluation`: one point evaluated on a definition.
pub fn count_evaluation(k: &Kernel) {
    let mut c = k.blend_counts.get();
    c.evaluations = c.evaluations.wrapping_add(1);
    k.blend_counts.set(c);
    crate::profile::profile_count!(k, Evaluations, 1);
}

/// One evaluation the net answered (#2510).
fn count_net_evaluation(k: &Kernel) {
    let mut c = k.blend_counts.get();
    c.net_evaluations = c.net_evaluations.wrapping_add(1);
    k.blend_counts.set(c);
    crate::profile::profile_count!(k, NetEvaluations, 1);
}

/// `CountSolve`: one station solve of `newton_steps` Newton steps.
pub fn count_solve(k: &Kernel, newton_steps: u32) {
    let mut c = k.blend_counts.get();
    c.solves = c.solves.wrapping_add(1);
    c.newton_steps = c.newton_steps.wrapping_add(u64::from(newton_steps));
    if u64::from(newton_steps) > c.most_newton_steps {
        c.most_newton_steps = u64::from(newton_steps);
    }
    k.blend_counts.set(c);
    crate::profile::profile_count!(k, Solves, 1);
    crate::profile::profile_count!(k, NewtonSteps, u64::from(newton_steps));
}

/// `CountAreaSum`: one area sum a certificate summed outside its cells.
pub fn count_area_sum(k: &Kernel) {
    let mut c = k.blend_counts.get();
    c.area_sums = c.area_sums.wrapping_add(1);
    k.blend_counts.set(c);
}

/// `CountAreaRoot`: one equal area thumbweight solved for.
pub fn count_area_root(k: &Kernel) {
    let mut c = k.blend_counts.get();
    c.area_roots = c.area_roots.wrapping_add(1);
    k.blend_counts.set(c);
}

impl ProceduralBlend {

    /// The net (the `SmBSplineSurface` base, whose evaluators the fork calls explicitly).
    #[must_use]
    pub const fn net(&self) -> &BSplineSurface {
        &self.net
    }

    /// The net, mutably.
    pub fn net_mut(&mut self) -> &mut BSplineSurface {
        &mut self.net
    }

    /// The definition.
    #[must_use]
    pub const fn definition(&self) -> &BlendDefinition {
        &self.def
    }

    /// `GetDepth`: how deep definitions nest here, 1 or one more than the deepest
    /// procedural support (bounded by [`BLEND_MAX_DEPTH`], checked at creation).
    #[must_use]
    pub fn depth(&self) -> u32 {
        let mut depth = 1;
        for support in &self.def.supports {
            let inner = support_depth(support);
            if inner > 0 {
                depth = depth.max(inner + 1);
            }
        }
        depth
    }

    /// `GetBound`: the net's certified distance from the definition.
    #[must_use]
    pub const fn bound(&self) -> f64 {
        self.def.bound
    }

    /// `GetOrder`: the section's order n, 0 (the chord, #2486) to 4.
    #[must_use]
    pub const fn order(&self) -> u32 {
        self.def.order
    }

    /// A chamfer's sizes (order 0, #2486): how its offsets were asked for.
    #[must_use]
    pub const fn chamfer(&self) -> Option<&ChamferDefinition> {
        self.def.chamfer.as_ref()
    }

    /// Not the fork's (#16651): the knots of a chamfer's net (order 0, the chord) across
    /// which the chamfer may crease, as `(u, v)`, the one of them along its rails holding
    /// them. Each station of the chord's net is a full-multiplicity knot whose row is the
    /// chord between the feet there. Where a foot sits on a knot line of a face that is
    /// only G1 (the old boundary of a face's extension) its s-derivative jumps with the
    /// face's curvature, and the chord's normal `C x ((1 - w) A_1 + w A_2)` (`C` along the
    /// chord, `A_i` the feet's tangents, `w` across) turns with it; the ball's circle does
    /// not (its normal is `(P - c) / r`, continuous with the point and the centre).
    ///
    /// At each such knot the two sides' normals, from the net's rows either side of it,
    /// are linear in `w`: their dot and cross products are quadratics bounded by their
    /// Bernstein coefficients, and each normal is at least its segment's distance from the
    /// origin. That bounds the sine of the turn over the whole chord, of the normals of
    /// the net's control points as stored: the rounding of the normals and of the bound
    /// is counted (`normal_turn_sine`, PROVEN). A knot is listed where the bound exceeds
    /// a lower bound on the sine
    /// of [`crate::geom::tol::ANG_TOL_DEG`] (`SM_CONTINUITY_ANGLE`, the G1 angle
    /// `CalculateContinuities` and `check_brep`'s Test #4 judge knots by), or where it is
    /// no bound (a dot coefficient that is not positive, a value that is not finite):
    /// splitting at a knot that is G1 after all only adds an edge between faces that meet
    /// smoothly; so is every full-multiplicity knot of a net that is not clamped (whose
    /// rows are not read). Nothing for a blend of another order, or a net that is not the chord's
    /// (not of degree 1 and two control points across, or rational with unequal weights).
    ///
    /// # Errors
    ///
    /// Those of the net's knots and control points.
    pub fn chord_creases(&self) -> Result<(Vec<f64>, Vec<f64>)> {
        let mut out = (Vec::new(), Vec::new());
        if self.def.order != 0 || self.def.chamfer.is_none() {
            return Ok(out);
        }
        let net = &self.net;
        let cpn = net.control_point_net()?;
        if let Some(&w0) = cpn.weights.first() {
            if cpn.weights.iter().any(|&w| w != w0) {
                return Ok(out);
            }
        }
        // the direction along the rails: the other is the chord's, degree 1, two points
        let (along, rows, across) = if net.degree(SurfParamType::V) == 1 && cpn.v_count == 2 {
            (SurfParamType::U, cpn.u_count, false)
        } else if net.degree(SurfParamType::U) == 1 && cpn.u_count == 2 {
            (SurfParamType::V, cpn.v_count, true)
        } else {
            return Ok(out);
        };
        let at = |i: usize, j: usize| -> Option<Vec3> {
            let index = if across {
                j.checked_mul(cpn.v_count)?.checked_add(i)?
            } else {
                i.checked_mul(cpn.v_count)?.checked_add(j)?
            };
            cpn.points.get(index).copied()
        };
        let p = net.degree(along);
        let (knots, mults) = net.knots(along, None)?;
        let sin_turn = sin_turn_lower();
        let last = knots.len().saturating_sub(1);
        // the rows below are those of a clamped net (its first knot p + 1 times, as the
        // Hermite nets are); another lists every full-multiplicity knot, unbounded
        let clamped = p.checked_add(1).is_some_and(|q| mults.first() == Some(&q));
        let mut first = mults.first().copied().unwrap_or(0);
        for (kk, (&u, &m)) in knots.iter().zip(&mults).enumerate() {
            if kk == 0 || kk >= last {
                continue;
            }
            // the knot's row: its first place in the full knot vector, less one
            let i = first.checked_sub(1);
            first = first.saturating_add(m);
            if m < p {
                continue; // G1 or better by its multiplicity
            }
            let rows_at = i.filter(|_| clamped).and_then(|i| {
                let (b, c, d) = (i.checked_sub(1)?, i, i.checked_add(1)?);
                if d >= rows {
                    return None;
                }
                Some([
                    at(b, 0)?,
                    at(b, 1)?,
                    at(c, 0)?,
                    at(c, 1)?,
                    at(d, 0)?,
                    at(d, 1)?,
                ])
            });
            let creases = match rows_at {
                Some([b0, b1, c0, c1, d0, d1]) => {
                    let chord = c1 - c0;
                    let (before, before_err) = rounded_normals(chord, [c0 - b0, c1 - b1]);
                    let (after, after_err) = rounded_normals(chord, [d0 - c0, d1 - c1]);
                    normal_turn_sine(before, before_err, after, after_err)
                        .is_none_or(|sine| sine > sin_turn)
                }
                None => true,
            };
            if creases {
                if across {
                    out.1.push(u);
                } else {
                    out.0.push(u);
                }
            }
        }
        Ok(out)
    }

    /// Not the fork's: the knots of a round's net (order 1 and up, not a chamfer) at which
    /// one of its rails turns, as `(u, v)`, the one of them along its rails holding them.
    /// A Hermite net's stations are knots of full multiplicity, so the net is only C0
    /// there, and where the round runs over a tangent chain whose edges meet at a small
    /// angle (a lofted face's arc continuing into a line at 1.6 degrees) its spine, and so
    /// each rail, turns at the station of the chain's vertex. The rails are the round's
    /// boundary edges: the check refuses an edge curve that turns at an interior knot
    /// (`SmBSplineCurve` Test #7 and #8, "Kink at interior knot", judged at
    /// [`crate::geom::tol::ANG_TOL_DEG`]), so a face in a body refused for
    /// that alone is split there, each side a face of its own and each rail two edges meeting
    /// at a vertex.
    ///
    /// At a clamped knot of full multiplicity the net's row is on the surface, and a rail's
    /// tangent leaves it backwards along the row before and forwards along the row after it,
    /// whatever the (positive) weights. The sine of the angle between those two differences,
    /// of the control points as stored, is bounded with their rounding counted
    /// ([`normal_turn_sine`] on constant vectors, PROVEN). A knot is listed where the bound
    /// exceeds a lower bound on the sine of `ANG_TOL_DEG`, or where it is no bound (a
    /// difference too short to bound, or a rail turning back): splitting at a knot where the
    /// rails turn less only adds an edge between faces that meet smoothly. Nothing for a
    /// chamfer ([`Self::chord_creases`]) or a net that is not clamped.
    ///
    /// # Errors
    ///
    /// Those of the net's knots and control points.
    pub fn rail_creases(&self) -> Result<(Vec<f64>, Vec<f64>)> {
        let mut out = (Vec::new(), Vec::new());
        if self.def.order == 0 || self.def.chamfer.is_some() {
            return Ok(out);
        }
        let net = &self.net;
        let cpn = net.control_point_net()?;
        // the direction along the rails is the one of more than one span: the section is
        // one span across (a rational quadratic for the circle, degree n + 1 for Gn)
        let (along, rows, across, count) = if net.knots(SurfParamType::V, None)?.0.len() == 2 {
            (SurfParamType::U, cpn.u_count, false, cpn.v_count)
        } else if net.knots(SurfParamType::U, None)?.0.len() == 2 {
            (SurfParamType::V, cpn.v_count, true, cpn.u_count)
        } else {
            return Ok(out);
        };
        let Some(last_across) = count.checked_sub(1) else {
            return Ok(out);
        };
        let at = |i: usize, j: usize| -> Option<Vec3> {
            let index = if across {
                j.checked_mul(cpn.v_count)?.checked_add(i)?
            } else {
                i.checked_mul(cpn.v_count)?.checked_add(j)?
            };
            cpn.points.get(index).copied()
        };
        let p = net.degree(along);
        let (knots, mults) = net.knots(along, None)?;
        let clamped = p.checked_add(1).is_some_and(|q| mults.first() == Some(&q));
        if !clamped {
            return Ok(out);
        }
        let sin_turn = sin_turn_lower();
        let last = knots.len().saturating_sub(1);
        let mut first = mults.first().copied().unwrap_or(0);
        for (kk, (&u, &m)) in knots.iter().zip(&mults).enumerate() {
            if kk == 0 || kk >= last {
                continue;
            }
            // the knot's row: its first place in the full knot vector, less one
            let i = first.checked_sub(1);
            first = first.saturating_add(m);
            if m < p {
                continue; // G1 or better by its multiplicity
            }
            let turns = |j: usize| -> bool {
                let rows_at = i.and_then(|i| {
                    let (b, c, d) = (i.checked_sub(1)?, i, i.checked_add(1)?);
                    if d >= rows {
                        return None;
                    }
                    Some([at(b, j)?, at(c, j)?, at(d, j)?])
                });
                let Some([b, c, d]) = rows_at else {
                    return true;
                };
                let (before, after) = (c - b, d - c);
                // each difference within 1.5 γ_2 of its length of the exact one
                let eb = up(1.5 * up(gamma_up(2) * before.length()));
                let ea = up(1.5 * up(gamma_up(2) * after.length()));
                normal_turn_sine([before, before], eb, [after, after], ea)
                    .is_none_or(|sine| sine > sin_turn)
            };
            if turns(0) || turns(last_across) {
                if across {
                    out.1.push(u);
                } else {
                    out.0.push(u);
                }
            }
        }
        Ok(out)
    }

    /// `GetSupport(i)`: the surface S1 (0) or S2 (1) the ball rolls on.
    #[must_use]
    pub fn support(&self, i: usize) -> Option<&Surface> {
        self.def.supports.get(i).map(AsRef::as_ref)
    }

    /// `GetSeed(i)`: the feet's uv on support `i` over s.
    #[must_use]
    pub fn seed(&self, i: usize) -> Option<&BSplineCurve> {
        self.def.seeds.get(i)
    }

    /// `GetLeader`: the leader L(s).
    #[must_use]
    pub const fn leader(&self) -> &BSplineCurve {
        &self.def.leader
    }

    /// `GetLaw`: the radius law r(s) when prescribed as a curve on the leader.
    #[must_use]
    pub const fn law(&self) -> Option<&BSplineCurve> {
        self.def.law.as_ref()
    }

    /// `GetOffset(i)`: the ball's offset from support `i` at the reference wedge
    /// (0 when the radius is prescribed as a curve on the leader).
    #[must_use]
    pub fn offset(&self, i: usize) -> Option<f64> {
        self.def.offsets.get(i).copied()
    }

    /// `GetSide(i)`: the ball's side of support `i`, +-1 along its normal.
    #[must_use]
    pub fn side(&self, i: usize) -> Option<f64> {
        self.def.sides.get(i).copied()
    }

    /// `DefinitionParameters`: the definition's (s, t) at the surface's (u, v).
    #[must_use]
    pub fn definition_parameters(&self, uv: Point2) -> Point2 {
        let d = &self.def;
        let (p, q) = if d.swapped {
            (uv.y, uv.x)
        } else {
            (uv.x, uv.y)
        };
        Point2::new(d.map_a[0] + d.map_b[0] * p, d.map_a[1] + d.map_b[1] * q)
    }

    /// `ReparametrizeMap`: `u = alpha + beta u'` (`u`) or the same in v, the map's terms
    /// after the net's reparametrization.
    pub(crate) fn reparametrize_map(&mut self, u: bool, alpha: f64, beta: f64) {
        // u drives s unless swapped
        let idx = usize::from(u == self.def.swapped);
        if let (Some(a), Some(b)) = (
            self.def.map_a.get_mut(idx),
            self.def.map_b.get(idx).copied(),
        ) {
            *a += b * alpha;
        }
        if let Some(b) = self.def.map_b.get_mut(idx) {
            *b *= beta;
        }
    }

    /// `ToggleSwapUVBit`: `SwapUV` calls this once per swap of the net's parameters.
    pub fn toggle_swap_uv_bit(&mut self) {
        self.def.swapped = !self.def.swapped;
    }

    /// `operator==` past the net's comparison (`SmBSplineSurface::operator==`, which the
    /// caller makes): the same supports, seeds, leader, law, sides, offsets, map, order,
    /// thumbweight rule and bound (`sm_SameCurve`: both missing or equal curves).
    ///
    /// # Errors
    ///
    /// Those of comparing the supports ([`Surface::approx_eq`]).
    pub fn same_definition(&self, k: &Kernel, other: &Self) -> Result<bool> {
        let (a, b) = (&self.def, &other.def);
        for i in 0..2 {
            let (Some(sa), Some(sb)) = (a.supports.get(i), b.supports.get(i)) else {
                return Ok(false);
            };
            if !sa.approx_eq(k, sb)? {
                return Ok(false);
            }
            let same_seed = match (a.seeds.get(i), b.seeds.get(i)) {
                (Some(x), Some(y)) => x.approx_eq(y),
                _ => false,
            };
            if !same_seed
                || a.sides.get(i) != b.sides.get(i)
                || a.offsets.get(i) != b.offsets.get(i)
                || a.map_a.get(i) != b.map_a.get(i)
                || a.map_b.get(i) != b.map_b.get(i)
            {
                return Ok(false);
            }
        }
        let same_law = match (&a.law, &b.law) {
            (None, None) => true,
            (Some(x), Some(y)) => x.approx_eq(y),
            _ => false,
        };
        Ok(a.leader.approx_eq(&b.leader)
            && same_law
            && a.order == b.order
            && a.thumbweight == b.thumbweight
            && a.bound == b.bound
            && a.chamfer == b.chamfer
            && a.swapped == b.swapped)
    }

    /// `SmProceduralBlend_TYPE`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        PROCEDURAL_BLEND_TYPE
    }

    /// `"SmProceduralBlend_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmProceduralBlend_TYPE"
    }

    /// `"SmProceduralBlend"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmProceduralBlend"
    }

    /// `IsKindOf`: this type, or the net's (`SmBSplineSurface` and its bases).
    ///
    /// # Errors
    ///
    /// Those of the net's `IsKindOf`.
    pub fn is_kind_of(&self, t: i64) -> Result<bool> {
        if t == PROCEDURAL_BLEND_TYPE {
            return Ok(true);
        }
        self.net.is_kind_of(t)
    }

    /// `Renew`: a new identity, so the station memo never takes another definition's.
    pub fn renew(&mut self) {
        self.def.identity = new_identity();
    }

    /// `Copy` (the copy constructor and `CopyDefinition`): a deep copy whose definition
    /// takes a new identity (the kernel, which the surfaces' copies take, is not needed).
    #[must_use]
    pub fn copy(&self, _k: &Kernel) -> Self {
        let mut c = Self {
            net: self.net.copy(),
            def: self.def.clone(),
        };
        c.renew();
        c
    }

    /// An evaluation copy (the supports copied as evaluation copies, one level deeper).
    ///
    /// # Errors
    ///
    /// Those of the supports' evaluation copies (nesting past
    /// [`crate::surface::surface::MAX_GEOMETRY_NESTING`]).
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        let [a, b] = &self.def.supports;
        let supports = [
            Box::new(a.clone_for_evaluation_depth(depth)?),
            Box::new(b.clone_for_evaluation_depth(depth)?),
        ];
        Ok(Self {
            net: self.net.clone_exact(),
            def: self.def.with_supports(supports),
        })
    }

    /// An exact copy after the caller validated the geometry graph.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        let [a, b] = &self.def.supports;
        Self {
            net: self.net.clone_exact(),
            def: self.def.with_supports([
                Box::new(a.clone_exact_bounded()),
                Box::new(b.clone_exact_bounded()),
            ]),
        }
    }

    /// The supports (for walks over the owned geometry).
    pub fn supports(&self) -> [&Surface; 2] {
        let [a, b] = &self.def.supports;
        [a, b]
    }

    /// The supports, mutably.
    pub(crate) fn supports_mut(&mut self) -> Vec<&mut Surface> {
        let [a, b] = &mut self.def.supports;
        vec![a.as_mut(), b.as_mut()]
    }

    /// `GetDefinitionMap` (c5b6bb7): the map's terms, `(s, t) = (a[0] + b[0] p,
    /// a[1] + b[1] q)`, `(p, q)` the surface's `(u, v)`, or `(v, u)` when swapped.
    #[must_use]
    pub const fn definition_map(&self) -> ([f64; 2], [f64; 2], bool) {
        (self.def.map_a, self.def.map_b, self.def.swapped)
    }

    /// Whether the net was built with "Certify geometry" off: its bound is a sampled
    /// estimate, not proved ([`ProceduralBlend::prove`] proves it).
    #[must_use]
    pub const fn is_uncertified(&self) -> bool {
        self.def.uncertified
    }

    /// Marks the net as built with "Certify geometry" off (its bound is the construction's
    /// sampled estimate).
    pub fn mark_uncertified(&mut self) {
        self.def.uncertified = true;
    }

    /// Not the fork's: a bound of how far every point of `curve` over `interval` lies from S,
    /// where the curve runs along one of the net's boundary rows (a round's rail: the build
    /// makes each rail the net's row of its foot, on the net's own parameter). `constant` and
    /// `at` name the row as the iso line of an edge use's trim names it: [`SurfParamType::V`]
    /// for the row at `v = at`, run along u, and `at` must be an end of the net's domain in
    /// that parameter, where the row is the net's own control points.
    ///
    /// The bound is `bound + h`: every point of the curve is within `h` of a point of the row
    /// (their Hausdorff distance over `interval`, [`crv_deviation::certified_hausdorff`],
    /// which pairs equal parameters, so a curve on the row's parameter gives rounding), that
    /// point is the net's `B(uv)`, and `|B(uv) - S(uv)| <= bound`. A row of one weight is
    /// divided by it first (each coordinate rounded once, added). Every rounding is included.
    ///
    /// The bound is the one the kernel holds the net to ([`ProceduralBlend::recertify`]): proved
    /// for a net built certified; for one built with "Certify geometry" off, the bound it states,
    /// which every reader takes for it until something asks for the proof
    /// ([`ProceduralBlend::prove`]).
    ///
    /// `None` where nothing is bounded this way: a row that is not a boundary row, a rational
    /// or 2D curve, a row whose weights differ, an interval outside either curve's domain, or,
    /// for a net whose bound is stated (measured at the quarters of each span, not proved), an
    /// interval of fewer than five whole spans of the net or with part of a span at an end,
    /// where the gap function samples points that bound never measured. The caller measures
    /// those as before.
    ///
    /// # Errors
    ///
    /// A cancel and an empty fuel tank; every other failure is `None`.
    pub fn rail_distance(
        &self,
        curve: &BSplineCurve,
        interval: [f64; 2],
        constant: SurfParamType,
        at: f64,
    ) -> Result<Option<f64>> {
        use crate::nurbs::crv_deviation;
        use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
        use crate::nurbs::srf_basic::Direction;
        let domain = self.net.natural_uv_domain();
        let (lo, hi, dir) = match constant {
            SurfParamType::V => (domain.min().y, domain.max().y, Direction::U),
            SurfParamType::U => (domain.min().x, domain.max().x, Direction::V),
            _ => return Ok(None),
        };
        if at != lo && at != hi {
            return Ok(None);
        }
        let Some(net) = self.net.gw_nurb() else {
            return Ok(None);
        };
        let Ok(c) = curve.nurb_ref() else {
            return Ok(None);
        };
        if c.cpts().iter().any(|p| p.w != NOW || p.z == NOZ) {
            return Ok(None);
        }
        let passes = |e: &SolidError| e.is_unported_or_cancelled() || e.is_out_of_fuel();
        let row = match crate::nurbs::srf_tool::p1::extract_iso_crv(net, at, dir) {
            Ok(row) => row,
            Err(e) if passes(&e) => return Err(e),
            Err(_) => return Ok(None),
        };
        // A stated bound (a net built with "Certify geometry" off) was measured at a quarter, half
        // and three quarters of each of the net's spans. It holds every sample the gap function
        // takes only over whole spans, five or more: over n >= 10 spans that function samples the
        // middle and end of each, over 5 to 9 the quarters, all points the bound measured; over
        // fewer, or with part of a span at an end, it samples points the bound never measured.
        if self.def.uncertified && !whole_spans_at_least(row.knots(), interval, 5) {
            return Ok(None);
        }
        // the row's own points: a rational row of one weight is the plain curve of its points
        // divided by that weight, each coordinate rounded once
        let mut divided = 0.0_f64;
        let row = match row.cpts().first().map(|p| p.w) {
            Some(w) if w != NOW => {
                if w <= 0.0 || !w.is_finite() || row.cpts().iter().any(|p| p.w != w) {
                    return Ok(None);
                }
                let mut pw = Vec::new();
                for p in row.cpts() {
                    let q = CPoint::new(p.x / w, p.y / w, p.z / w, NOW);
                    divided = divided.max(q.x.abs()).max(q.y.abs()).max(q.z.abs());
                    pw.push(q);
                }
                match crate::nurbs::crv_basic::Curve::new(pw, row.degree(), row.knots().to_vec()) {
                    Ok(c) => c,
                    Err(e) if passes(&e) => return Err(e),
                    Err(_) => return Ok(None),
                }
            }
            _ => row,
        };
        // a curve on the row's own knots and weights: the largest distance of their control
        // points ([`shared_knot_distance`]); otherwise their certified Hausdorff distance, whose
        // rounding terms grow with the degree and the knots' size (a quintic rail 45 mm long:
        // 3.5e-11 for points 1.8e-15 apart)
        let h = match shared_knot_distance(c, &row) {
            Some(h) => h,
            None => match crv_deviation::certified_hausdorff(c, interval, &row, interval) {
                Ok(h) => h,
                Err(e) if passes(&e) => return Err(e),
                Err(_) => return Ok(None),
            },
        };
        if !h.is_finite() {
            return Ok(None);
        }
        // a coordinate rounded once moves its point by at most sqrt(3) gamma_1 of the largest
        let rounding = 2.0 * gamma(1) * divided;
        let d = (self.def.bound + h + rounding) * (1.0 + gamma(3));
        Ok(d.is_finite().then_some(d))
    }

    /// Whether the net answers an evaluation on `k` (#2510): the innermost [`NetScope`]
    /// asks for a tolerance at or above the net's certified bound, `|B - S| <= bound`.
    /// Outside every scope, or where the scope asks for less than the bound, S answers.
    #[must_use]
    pub fn net_answers(&self, k: &Kernel) -> bool {
        NetScope::tolerance(k) >= self.def.bound
    }

    /// [`ProceduralBlend::net_answers`] for one evaluation, counted when it does.
    pub fn evaluated_by_net(&self, k: &Kernel) -> bool {
        let answers = self.net_answers(k);
        if answers {
            count_net_evaluation(k);
        }
        answers
    }

    /// The net when it answers the current [`NetScope`] (counted as an evaluation).
    pub fn net_if_answers(&self, k: &Kernel) -> Option<&BSplineSurface> {
        self.evaluated_by_net(k).then_some(&self.net)
    }

    /// Not upstream (#29960): the domain [`ProceduralBlend::evaluate`] clamps `uv` into:
    /// the net's ([`BSplineSurface::evaluation_domain`]) where the net answers the
    /// [`NetScope`], else the definition's ([`ProceduralBlend::definition_evaluation_domain`]).
    #[must_use]
    pub fn evaluation_domain(&self, k: &Kernel) -> Option<Extent2d> {
        if self.net_answers(k) {
            self.net.evaluation_domain()
        } else {
            Some(self.definition_evaluation_domain())
        }
    }

    /// The domain the definition's evaluation clamps `uv` into
    /// ([`ProceduralBlend::evaluate_simple_definition`]): the net's natural domain, whether or
    /// not the net itself evaluates out of bounds.
    pub fn definition_evaluation_domain(&self) -> Extent2d {
        self.net.natural_uv_domain()
    }

    /// `Reparameterize`: the net's, the map following it.
    ///
    /// # Errors
    ///
    /// Those of the net's; `InvalidInput` for a new domain of zero width.
    pub fn reparameterize(&mut self, new_domain: &Extent2d) -> Result<()> {
        let old = self.net.natural_uv_domain();
        self.net.reparameterize(new_domain)?;
        for c in 0..2 {
            let (o0, o1) = if c == 0 {
                (old.min().x, old.max().x)
            } else {
                (old.min().y, old.max().y)
            };
            let (n0, n1) = if c == 0 {
                (new_domain.min().x, new_domain.max().x)
            } else {
                (new_domain.min().y, new_domain.max().y)
            };
            if !(n1 != n0) {
                return Err(SolidError::invalid_input(
                    OP_REPARAM,
                    "a domain of zero width",
                ));
            }
            // old = o0 + (new - n0) (o1 - o0) / (n1 - n0)
            let beta = (o1 - o0) / (n1 - n0);
            self.reparametrize_map(c == 0, o0 - n0 * beta, beta);
        }
        Ok(())
    }

    /// `Reverse`: the net's, the map following it.
    ///
    /// # Errors
    ///
    /// Those of the net's.
    pub fn reverse(&mut self, param: SurfParamType) -> Result<()> {
        let domain = self.net.natural_uv_domain();
        self.net.reverse(param)?;
        // old = min + max - new
        let u = param == SurfParamType::U;
        let sum = if u {
            domain.min().x + domain.max().x
        } else {
            domain.min().y + domain.max().y
        };
        self.reparametrize_map(u, sum, -1.0);
        Ok(())
    }

    /// `SplitAt`: the net's pieces, each with this definition and map (a new identity; the
    /// kernel, which the surfaces' splits take, is not needed).
    ///
    /// # Errors
    ///
    /// Those of the net's.
    pub fn split_at(
        &self,
        _k: &Kernel,
        param: f64,
        surf_param: SurfParamType,
    ) -> Result<(Self, Self)> {
        let (l, r) = self.net.split_at(param, surf_param)?;
        let mut left = Self {
            net: l,
            def: self.def.clone(),
        };
        left.renew();
        let mut right = Self {
            net: r,
            def: self.def.clone(),
        };
        right.renew();
        Ok((left, right))
    }
}

/// A blend face's net (#2485): a certified B-spline approximation of its definition, or
/// its exact surface.
#[derive(Debug, Clone, Copy)]
pub enum BlendNet<'a> {
    /// A procedural blend's net, within its bound of the definition.
    Approx(&'a BSplineSurface),
    /// An exact round's surface, which is its definition (bound 0).
    Exact(&'a Surface),
}

/// A blend face by its definition (#2485), whatever its surface's kind: a procedural blend
/// ([`SurfaceKind::ProceduralBlend`]), or a round of an exact class, which keeps its
/// analytic kind and carries its definition ([`exact::ExactRound`]). Every blend face is
/// reached through [`Surface::procedural_blend`], not by matching its kind.
#[derive(Debug, Clone, Copy)]
pub enum BlendRef<'a> {
    /// A procedural blend.
    Procedural(&'a ProceduralBlend),
    /// An exact round and its surface.
    Exact {
        /// The definition.
        round: &'a exact::ExactRound,
        /// The surface, its net.
        net: &'a Surface,
    },
    /// A blend corner's face (#2488) and its surface.
    Corner {
        /// The definition.
        corner: &'a corner::CornerDefinition,
        /// The surface, its net.
        net: &'a Surface,
    },
    /// A drafted face's surface ([`crate::offset::draft`]) and its definition.
    Draft {
        /// The definition.
        draft: &'a crate::offset::draft::definition::DraftDefinition,
        /// The surface, its net.
        net: &'a Surface,
    },
    /// A multi-section blend's surface ([`crate::sweep::section_blend`], #3140) and its
    /// definition.
    SectionBlend {
        /// The definition.
        blend: &'a crate::sweep::section_blend::SectionBlendDefinition,
        /// The surface, its net.
        net: &'a Surface,
    },
    /// A foot blend's section face ([`crate::blend::foot_blend`], a weld bead's, #15129) and
    /// its definition.
    FootBlend {
        /// The definition.
        blend: &'a crate::blend::foot_blend::FootBlendDefinition,
        /// The surface, its net.
        net: &'a Surface,
    },
}

/// The definition a surface keeps beside its kind ([`Surface::procedural_blend`],
/// [`Surface::procedural_sweep`]): a round of an exact class (#2485), a blend corner's face
/// (#2488), a screw-swept wall (#2572), a drafted face's or a multi-section blend's (#3140).
#[derive(Debug, Clone)]
pub enum KeptDefinition {
    /// An exact round's.
    Round(exact::ExactRound),
    /// A blend corner face's.
    Corner(corner::CornerDefinition),
    /// A swept wall's.
    Sweep(crate::surface::procedural_sweep::ProceduralSweep),
    /// A drafted face's ([`crate::offset::draft`]).
    Draft(crate::offset::draft::definition::DraftDefinition),
    /// A multi-section blend's ([`crate::sweep::section_blend`], #3140).
    SectionBlend(crate::sweep::section_blend::SectionBlendDefinition),
    /// A foot blend's section face's ([`crate::blend::foot_blend`], a weld bead's, #15129).
    FootBlend(Box<crate::blend::foot_blend::FootBlendDefinition>),
    /// A certified offset sheet's definition `S + d n` ([`crate::surface::offset_definition`]).
    Offset(crate::surface::offset_definition::OffsetDefinition),
}

impl KeptDefinition {
    /// Whether the definition follows a motion of its net by `scale`: a sweep's only
    /// under a uniform one ([`crate::surface::procedural_sweep::ProceduralSweep::follows`]);
    /// a round's, a corner's and a drafted face's always (their own transforms refuse what
    /// they cannot follow: a draft, a scale that is not uniform); a section blend's always (it
    /// keeps the motion); a foot blend's only under a rigid one (no scale, or 1 on every
    /// axis within rounding, [`crate::blend::foot_blend::FootBlendDefinition::follows`]): its
    /// legs, sagitta and bound are lengths it does not scale, and a mirror turns
    /// its sides, so a mirrored or scaled bead face is left behind as a sweep's is.
    #[must_use]
    pub fn follows(&self, scale: Option<Vec3>) -> bool {
        match self {
            Self::Sweep(_) => crate::surface::procedural_sweep::ProceduralSweep::follows(scale),
            Self::FootBlend(_) => crate::blend::foot_blend::FootBlendDefinition::follows(scale),
            Self::Offset(_) => crate::surface::offset_definition::OffsetDefinition::follows(scale),
            Self::Round(_) | Self::Corner(_) | Self::Draft(_) | Self::SectionBlend(_) => true,
        }
    }

    /// Whether the definition is read through a map of the net's parameters, which the
    /// net's reversals, reparametrisations and swaps move: an exact round's leader map, a
    /// sweep's map. A corner's definition is a set's, and a drafted face's is in model space
    /// (its net is the drafted plane or cone itself): neither has one. A section blend's is
    /// its net's own parametrisation, compared in any orientation: it has none.
    #[must_use]
    pub const fn has_parameter_map(&self) -> bool {
        matches!(self, Self::Round(_) | Self::Sweep(_) | Self::Offset(_))
    }

    /// The net's parameter in `u` (or v) became `w'` with `w = alpha + beta w'`: the map
    /// follows ([`KeptDefinition::has_parameter_map`]).
    pub fn reparametrize_map(&mut self, u: bool, alpha: f64, beta: f64) {
        match self {
            Self::Round(r) => r.reparametrize_map(u, alpha, beta),
            Self::Sweep(s) => s.reparametrize_map(u, alpha, beta),
            Self::Offset(o) => o.reparametrize_map(u, alpha, beta),
            Self::Corner(_) | Self::Draft(_) | Self::SectionBlend(_) | Self::FootBlend(_) => {}
        }
    }

    /// The net's u and v swapped: the map follows.
    pub fn swap_map(&mut self) {
        match self {
            Self::Round(r) => r.swap_map(),
            Self::Sweep(s) => s.swap_map(),
            Self::Offset(o) => o.swap_map(),
            Self::Corner(_) | Self::Draft(_) | Self::SectionBlend(_) | Self::FootBlend(_) => {}
        }
    }
}

impl<'a> BlendRef<'a> {
    /// The net.
    #[must_use]
    pub fn net(&self) -> BlendNet<'a> {
        match *self {
            Self::Procedural(p) => BlendNet::Approx(&p.net),
            Self::Exact { net, .. } | Self::Draft { net, .. } | Self::SectionBlend { net, .. } => {
                BlendNet::Exact(net)
            }
            Self::Corner { corner, net } => match (corner.is_exact(), net.kind()) {
                (false, SurfaceKind::BSpline(b)) => BlendNet::Approx(b),
                _ => BlendNet::Exact(net),
            },
            Self::FootBlend { net, .. } => match net.kind() {
                SurfaceKind::BSpline(b) => BlendNet::Approx(b),
                _ => BlendNet::Exact(net),
            },
        }
    }

    /// The net's certified distance from the definition (0 for an exact round).
    #[must_use]
    pub fn bound(&self) -> f64 {
        match *self {
            Self::Procedural(p) => p.def.bound,
            Self::Exact { round, .. } => round.bound(),
            Self::Corner { corner, .. } => corner.bound(),
            Self::Draft { draft, .. } => draft.bound(),
            Self::SectionBlend { blend, .. } => blend.bound(),
            Self::FootBlend { blend, .. } => blend.bound(),
        }
    }

    /// The section's order; for a corner's face, the order it meets its neighbours to (1: G1).
    #[must_use]
    pub fn order(&self) -> u32 {
        match *self {
            Self::Procedural(p) => p.def.order,
            Self::Exact { round, .. } => round.order(),
            Self::Corner { corner, .. } => corner.order(),
            // (a drafted face meets its neighbours where they are cut to it; a foot blend's
            // section is the chord or its arc at a sagitta, order 0)
            Self::Draft { .. } | Self::FootBlend { .. } => 0,
            // the least of the orders its two ends hold their frames to
            Self::SectionBlend { blend, .. } => {
                let [a, b] = blend.orders();
                let c = a.conditions().min(b.conditions());
                u32::try_from(c.saturating_sub(1)).unwrap_or(0)
            }
        }
    }

    /// The surface S1 (0) or S2 (1) the ball rolls on.
    #[must_use]
    pub fn support(&self, i: usize) -> Option<&'a Surface> {
        match *self {
            Self::Procedural(p) => p.support(i),
            Self::Exact { round, .. } => round.support(i),
            Self::Corner { corner, .. } => corner.support(i),
            Self::Draft { draft, .. } => (i == 0).then(|| draft.source()),
            // (a section blend runs through its sections; it rolls on no surface. A foot
            // blend's supports stay where the bead was made, before its motions: not the moved
            // face's)
            Self::SectionBlend { .. } | Self::FootBlend { .. } => None,
        }
    }

    /// The exact round's definition, for an exact round.
    #[must_use]
    pub const fn exact(&self) -> Option<&'a exact::ExactRound> {
        match *self {
            Self::Exact { round, .. } => Some(round),
            Self::Procedural(_)
            | Self::Corner { .. }
            | Self::Draft { .. }
            | Self::SectionBlend { .. }
            | Self::FootBlend { .. } => None,
        }
    }

    /// The corner face's definition, for a blend corner's face (#2488).
    #[must_use]
    pub const fn corner(&self) -> Option<&'a corner::CornerDefinition> {
        match *self {
            Self::Corner { corner, .. } => Some(corner),
            Self::Procedural(_)
            | Self::Exact { .. }
            | Self::Draft { .. }
            | Self::SectionBlend { .. }
            | Self::FootBlend { .. } => None,
        }
    }

    /// The drafted face's definition, for a drafted face.
    #[must_use]
    pub const fn draft(&self) -> Option<&'a crate::offset::draft::definition::DraftDefinition> {
        match *self {
            Self::Draft { draft, .. } => Some(draft),
            Self::Procedural(_)
            | Self::Exact { .. }
            | Self::Corner { .. }
            | Self::SectionBlend { .. }
            | Self::FootBlend { .. } => None,
        }
    }

    /// The multi-section blend's definition, for a section blend's face (#3140).
    #[must_use]
    pub const fn section_blend(
        &self,
    ) -> Option<&'a crate::sweep::section_blend::SectionBlendDefinition> {
        match *self {
            Self::SectionBlend { blend, .. } => Some(blend),
            Self::Procedural(_)
            | Self::Exact { .. }
            | Self::Corner { .. }
            | Self::Draft { .. }
            | Self::FootBlend { .. } => None,
        }
    }

    /// The foot blend's definition, for a foot blend's section face (a weld bead's, #15129).
    #[must_use]
    pub const fn foot_blend(&self) -> Option<&'a crate::blend::foot_blend::FootBlendDefinition> {
        match *self {
            Self::FootBlend { blend, .. } => Some(blend),
            Self::Procedural(_)
            | Self::Exact { .. }
            | Self::Corner { .. }
            | Self::Draft { .. }
            | Self::SectionBlend { .. } => None,
        }
    }
}

impl BlendDefinition {

    /// The wire formats keep a chamfer's signed normal offsets to distinguish cuts whose
    /// centres lie on opposite sides of a support but stand equally far from it.
    pub fn stored_offsets(&self) -> Result<[f64; 2]> {
        match self.chamfer {
            Some(c) => c.signed_lengths(self.offsets),
            None => Ok(self.offsets),
        }
    }

    /// This definition on the given supports (copies that copy the supports their own
    /// way), the identity kept.
    fn with_supports(&self, supports: [Box<Surface>; 2]) -> Self {
        Self {
            supports,
            sides: self.sides,
            offsets: self.offsets,
            law: self.law.clone(),
            order: self.order,
            thumbweight: self.thumbweight,
            leader: self.leader.clone(),
            seeds: self.seeds.clone(),
            bound: self.bound,
            chamfer: self.chamfer,
            map_a: self.map_a,
            map_b: self.map_b,
            swapped: self.swapped,
            identity: Arc::clone(&self.identity),
            uncertified: self.uncertified,
            shared: self.shared,
        }
    }
}
