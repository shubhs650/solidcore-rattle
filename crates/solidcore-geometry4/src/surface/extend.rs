// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A surface extended past one side of its parameter box by a distance measured across that
//! side, exactly: [`Surface::extended_by_distance`].
//!
//! Not upstream: upstream's extension (`CreateExtendedSurface` on `N_SrfExtendByDist`) estimates
//! its distance, fits a rational curvature-continuous extension by least squares and ends by
//! removing knots within a tolerance, which can move the source's own part. It is not ported;
//! every surface extension in the kernel is this exact one.
//!
//! **The construction.** The surface's B-spline form (an analytic kind's only once proved on
//! its label, [`AnalyticSupport::check`]) is worked on its homogeneous net `(H, w)`, one row of
//! control points along the extended direction at a time:
//!
//! - **Natural:** the boundary span's polynomial continued (on the homogeneous rows, so a
//!   rational row continues as the same rational curve: a conic stays on its conic). An
//!   ellipse closes, so a side whose edge row is proved one ellipse's arc is held within the
//!   turn that row leaves open, as an analytic's is ([`ExtendRefusal::OverATurn`],
//!   solidcore#3481); a row not proved so goes on as before.
//! - **Tangent:** the boundary piece mirrored: the extension at `b + s` is `L C(b - s)`, `L` the
//!   linear map of `R^4` that fixes the hyperplane through the end point lifted from the
//!   Euclidean mirror plane (normal to the row's last leg) and reverses the row's homogeneous end
//!   derivative. For a polynomial row it is the Euclidean mirror; on every row the homogeneous
//!   surface is C1 across the side, so the surface is (where `w > 0`). A row whose end has no
//!   tangent (its last leg is no longer than its rounding: a pole) is mirrored through its end
//!   point, `2 P_n - C(b - s)`, which is C1 on the homogeneous row too. An extension longer than
//!   the surface's parameter range mirrors in steps, each step the last. The mirror is made in
//!   each row's local frame (translated by its end point), so its rounding bound is that of the
//!   rows' own extent, not of the part's distance from the origin. Straight rows (degree 1,
//!   every leg on one line and pointing one way) would mirror onto their own lines, with
//!   weights that can grow so that the length tends to a limit: they are extended as Ruled
//!   instead, the same lines. This is decided from the rows, so a side extended before as
//!   Ruled, with a leg more on the same line, is straight too. Where several sides are
//!   extended in turn it is decided on the source, since a side extended past the rows'
//!   reach is in Ruled's product form. Degree 1 rows that bend are mirrored.
//! - **Curvature:** the Tangent construction with the extension's second row solved from the C2
//!   condition on the homogeneous rows (linear, in closed form): the homogeneous surface is C2
//!   across the side, so the surface is curvature continuous.
//! - **Ruled:** each row continued past its end by the homogeneous line `H_n + s D`, `D = (p
//!   / h) (rho H_n - H_(n-1))` (`h` the last span's length), with ONE `rho` for every row:
//!   the rows' largest end weight ratio `w_(n-1) / w_n` (1 for polynomial rows). It is
//!   written as one degree-`p` span by degree elevation of the line, joined at multiplicity
//!   `p` (the joint point the source's own). A line in homogeneous space projects to a
//!   straight line, so at a fixed parameter along the side the result is straight in `s`:
//!   ruled. Across the side the homogeneous derivative is `H_u + mu H` with one `mu = (p /
//!   h) (rho - 1)` for the whole side, the same tangent as `H_u` once projected: the surface
//!   is C1 there exactly (`S_s = (D W - H D_w) / W^2 = S_u`), on polynomial and rational
//!   rows alike, its direction the side's end tangent. Every weight is `w_n (1 + (i e / h)
//!   (rho - rho_j)) >= w_n`. Where every row has the same ratio (every polynomial row; a
//!   rational net whose weights are a product along and across the side, as a revolution's
//!   or an extrusion's) the weights stay `w_n`: each row is the 3D segment `P_n + s T`
//!   along its end tangent `T = C'(b)`, equally spaced, reaching any distance. Where the
//!   ratios differ (a variable round's sections) a row with a ratio below the largest has
//!   growing weights and its line ends at a finite point: the length across saturates, a
//!   bounded reach. Past that reach (an ask this form refuses as not exact, #2878) the
//!   extension is the ruled surface `S + s S_u` itself, in the homogeneous form `(H W + s
//!   (H_u W - H W_u), W^2)` (`H`, `W` the side's homogeneous points and weight along it,
//!   `H_u`, `W_u` their derivatives along the rows): its weight does not change along `s`,
//!   so every row is straight and reaches any distance, C1 at the joint. It is of degree
//!   `2q` along the side, so the source is written in that form too, its homogeneous points
//!   times `W`: the same surface and parameters, with [`Extended::source`] the rounding of
//!   that product, not 0. Where that form has no B-spline (not clamped across the side, a
//!   knot across it of full multiplicity, a degree `2q` past [`MAX_DEGREE`]) or does not
//!   reach the ask either, the refusal stands, naming the longest distance found.
//!
//! **Knots.** The source's net and knots are kept bit for bit (but for the Ruled product
//! form past its reach, above): the end knot stays at multiplicity `p` as the joint, and the extension's
//! spans follow it. No knot is removed. A candidate whose ends make the knot fixup merge
//! or spread a span is unproved. The solve can then name a distance from a net that keeps
//! its knots.
//!
//! **Weights.** Every weight control point of the result is positive, which proves `w > 0` on
//! it. An extension whose weights are not is refused ([`SolidError::ExtendRefused`]) naming a
//! distance that works: the length of an ask, backing off from the longest positive one found
//! by bisection, whose length was measured (asking for it succeeds). Positivity need not be
//! monotone in the ask, so it is a long workable distance, not proved the longest.
//!
//! **The distance.** The extension parameter is solved (bracketed, then Illinois false
//! position) so that the length across the side at its middle
//! ([`Surface::length_across_side`]) is the distance: until the length's certified enclosure
//! lies within `max(1e-9 d, its truncation and rounding parts)` of `d`, as the measure reports
//! them (no resolution term: the stop is exact). A stored net that cannot place its length
//! that near `d` (one ulp of its points moves the length by more, [`Across::resolution`], as
//! at a part far from the origin) is refused as not exact, naming the longest length it does
//! reach, which a caller may ask for. The truncation (series cutoff) part is
//! at most `1e-9 d` and the rounding part at
//! most `1e-6 d` (owner); the extension's own rounding bound ([`Extended::extension`]) is a
//! rounding part too, held to `1e-6 d`. An extension whose length at `d` cannot be measured
//! so (a leaf that did not converge, a rounding part past `1e-6 d`, an extension bound past
//! it, as a Curvature mirror's, whose C2 rows carry the rounding of the rows before them) is
//! refused as not exact ([`ExtendRefusal::NotExact`]), naming the longest distance found
//! whose length does meet it (by bisection on the extension parameter: that need not be
//! monotone either, so it is a long workable distance, not proved the longest).
//!
//! **Analytic kinds.** Natural on a plane, cone, sphere or torus is the same analytic widened
//! ([`Surface::continued`]). So is Tangent, Curvature or Ruled across a side whose B-spline form
//! is of degree 1 across it (a plane; a cone or cylinder along its rulings): a straight row's
//! mirror, its C2 condition and its tangent line are its own continuation.
//!
//! **Blends.** A procedural blend is extended by its definition, not its net (`blend`).
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_base::surface::extend::*;
pub(crate) use ::solidcore_geometry3::surface::extend::*;

use crate::math::det;
use std::cell::Cell;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::scaled_zero2;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::math::EFF_ZERO_PARAM;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::bezier::product_matrix;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, RealMatrix, NOW};
use crate::nurbs::srf_basic::{Direction, Surface as Net};
use crate::nurbs::srf_tool::p1::insert_knot;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::surface::side::{Across, BoxSide};

/// The relative accuracy the across length is measured to: each leaf's polygon within this
/// of its chord, so the truncation part is at most this of the length, inside [`STOP`].
pub const REL: f64 = 0.5 * STOP;
/// The stop on the across length, relative to the distance: the truncation part must reach
/// it, and the enclosure lie within it of the distance where it is narrower.
const STOP: f64 = 1e-9;
/// The most the rounding part of the across length may be, relative to the distance.
const ROUNDING: f64 = 1e-6;
/// Asks that scale the extension parameter until it brackets the distance.
pub const BRACKET_TRIES: usize = 60;
/// Illinois steps inside the bracket.
pub const SOLVE_TRIES: usize = 200;
/// Asks backing off from the longest with positive weights, to name the longest distance
/// proved to work.
pub const BACK_OFFS: usize = 30;
/// Halvings that find the longest extension with positive weights.
pub const BISECTIONS: usize = 60;

/// Growth steps of [`Local::least_step`] (each closes the rounding shortfall; two do).
const LEAST_STEP_TRIES: usize = 8;
/// A budget on one Tangent or Curvature extension's mirror steps: a limit on its size, not on
/// any convergence. The step count follows from the ask: about `log2(e / range) + 1` for
/// Tangent (each step mirrors the whole piece, doubling it), `ceil(e / h)` for Curvature (one
/// span of the last span's length `h` a step).
const MAX_STEPS: usize = 4096;
/// A budget on the net points one Tangent or Curvature extension adds to its source (32 MB of
/// them): each Tangent step doubles the net, so [`MAX_STEPS`] does not bound its size. It is
/// checked before a step, so an extension adds at most this many and as many as its source has.
pub const MAX_MIRROR_POINTS: usize = 1 << 20;

/// How a surface continues past its side.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Continuity {
    /// The surface itself, continued: its boundary span's polynomial.
    Natural,
    /// Tangent continuous: the boundary piece mirrored.
    Tangent,
    /// Curvature continuous: the mirror with its second row from the C2 condition.
    Curvature,
    /// Tangent continuous and ruled: each row continued by a homogeneous line along its end
    /// tangent (a straight segment in 3D), a degree-`p` span by degree elevation of the line.
    Ruled,
}

/// Where Natural closes a full turn on a side's edge rows ([`turn_across`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Turn {
    /// The rows close within the side's least step: no extension clears the turn.
    Closed,
    /// The length across the side at the turn: its certified enclosure `(lower, upper)`,
    /// converged, `0 < lower <= upper < inf`.
    Across(f64, f64),
}

/// Whether the across length `b` of an extension whose construction bound is `extension` is
/// measured to the stop at the distance `d`: every leaf converged, its truncation part at most
/// `1e-9 d`, and its rounding part and the extension's rounding bound each at most `1e-6 d`
/// (owner).
pub fn exact(b: &Across, extension: f64, d: f64) -> bool {
    b.converged
        && b.truncation <= STOP * d
        && b.rounding <= ROUNDING * d
        && extension <= ROUNDING * d
}

/// What an ask's across length proves of the distance `d`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Says {
    /// Measured to the stop, its enclosure within `max(1e-9 d, its parts)` of `d`.
    Met,
    /// Proved short of `d` (its enclosure below it), by its middle less `d`.
    Short(f64),
    /// Proved past `d` (its enclosure above it), by its middle less `d`.
    Past(f64),
    /// Its enclosure holds `d` but it is not measured to the stop, or it is no measurement
    /// (no length, a leaf not converged, an extension bound not finite).
    Unproved,
}

/// How near `d` an across length `b` counts as at `d`: the stop, or the enclosure's own
/// truncation and rounding parts where wider. Nothing else widens it: a stored net whose
/// length cannot come within it of `d` (its points' ulp moves the length by more, as at a part
/// far from the origin) does not meet `d`, and the solve refuses naming the length it does
/// reach ([`ExtendRefusal::NotExact`]).
pub fn stop_allowance(b: &Across, d: f64) -> f64 {
    (STOP * d).max(b.truncation + b.rounding)
}

/// What the across length `b` (none: no measurement) of an extension whose bound is
/// `extension` proves of the distance `d`.
pub fn says(b: Option<&Across>, extension: f64, d: f64) -> Says {
    let Some(b) = b else {
        return Says::Unproved;
    };
    if !b.converged || !extension.is_finite() {
        return Says::Unproved;
    }
    let (lower, upper) = (b.enclosure.lower, b.enclosure.upper);
    let tol = stop_allowance(b, d);
    if exact(b, extension, d) && lower >= d - tol && upper <= d + tol {
        Says::Met
    } else if upper < d {
        Says::Short(b.enclosure.mid() - d)
    } else if lower > d {
        Says::Past(b.enclosure.mid() - d)
    } else {
        Says::Unproved
    }
}

/// The distance an ask works for, when its length is measured to the stop at its own lower
/// bound: asking for that distance is met by this very extension.
pub fn workable(b: Option<&Across>, extension: f64) -> Option<f64> {
    let b = b?;
    let l = b.enclosure.lower;
    (l > 0.0 && matches!(says(Some(b), extension, l), Says::Met)).then_some(l)
}

/// The one rule every exact path applies at a side's least step (owner, 2026-11-05): the side
/// extended by [`Local::least_step`], the shortest extension its knot can carry (the kernel's
/// parameter resolution, about `1.2e-8` of the parameter), measures `at_least` across with
/// construction bound `extension`. A distance `d` that extension is proved past is below the
/// resolution: no extension can be built for it, and the honest answer is none, the side left
/// unchanged ([`SideExtension::Unchanged`]). A distance it does not prove past is extended
/// as asked (at that step when it meets it).
///
/// [`SideExtension::Unchanged`]: sides::SideExtension::Unchanged
pub fn below_resolution(at_least: Option<&Across>, extension: f64, d: f64) -> bool {
    matches!(says(at_least, extension, d), Says::Past(_))
}

/// Whether the across length `b` of an extension whose bound is `extension` is measured
/// (every leaf converged, the bound finite) and proved to reach `d`: its enclosure's lower
/// end at `d` within its [`stop_allowance`]. At the side's least step a length
/// that reaches `d` is the shortest the side carries; one whose enclosure merely holds `d`
/// may be short of it, and is not accepted there.
pub fn reaches(b: Option<&Across>, extension: f64, d: f64) -> bool {
    b.is_some_and(|b| {
        b.converged && extension.is_finite() && b.enclosure.lower >= d - stop_allowance(b, d)
    })
}

/// Which end of the Illinois bracket moved last.
#[derive(PartialEq)]
pub enum Moved {
    Neither,
    Lo,
    Hi,
}

/// An ask and its across length's middle less the distance.
pub type Try = Option<(f64, f64)>;

/// A homogeneous point `(w x, w y, w z, w)`.
pub type H = [f64; 4];

pub fn lin(a: f64, x: H, b: f64, y: H) -> H {
    [
        a * x[0] + b * y[0],
        a * x[1] + b * y[1],
        a * x[2] + b * y[2],
        a * x[3] + b * y[3],
    ]
}

fn sub(x: H, y: H) -> H {
    lin(1.0, x, -1.0, y)
}

/// The smallest product magnitude whose fused remainder ([`leg_rounding`]) is a normal
/// number: below it the remainder may underflow to 0 and read as exact when it is not.
const EXACT_PRODUCT_FLOOR: f64 = f64::MIN_POSITIVE / (f64::EPSILON * f64::EPSILON);

/// A bound on how far `l`, [`lin`]`(a, x, -1, y)`'s coordinate `fl(fl(a x) - y)`, is from
/// `a x - y`: the product's rounding `|a x - fl(a x)|`, which its fused remainder gives
/// exactly (the product past [`EXACT_PRODUCT_FLOOR`], or `a` or `x` zero), and the
/// difference's, none where it is exact by Sterbenz's lemma (`y / 2 <= a x <= 2 y`, of one
/// sign) or a zero operand, else one rounding of `l`. `0` for a leg computed exactly: rows
/// straight in that coordinate, or equal end weights (`a` 1, a difference of exactly 0).
/// `None` where the remainder is not exact: a product not finite, or below the floor.
fn leg_rounding(a: f64, x: f64, y: f64, l: f64) -> Option<f64> {
    let ax = a * x;
    let product = if ax == 0.0 {
        if a == 0.0 || x == 0.0 {
            0.0
        } else {
            return None;
        }
    } else if ax.is_finite() && ax.abs() >= EXACT_PRODUCT_FLOOR {
        a.mul_add(x, -ax).abs()
    } else {
        return None;
    };
    let exact_difference = ax == 0.0
        || y == 0.0
        || (ax.is_sign_negative() == y.is_sign_negative()
            && ax.abs() <= 2.0 * y.abs()
            && y.abs() <= 2.0 * ax.abs());
    Some(if exact_difference {
        product
    } else {
        product + gamma(1) * l.abs()
    })
}

fn dot4(x: H, y: H) -> f64 {
    x[0] * y[0] + x[1] * y[1] + x[2] * y[2] + x[3] * y[3]
}

/// A surface's net seen from the side it is extended past: rows of homogeneous points along
/// the extended direction, the side at the rows' high end (a low side reversed: the knots
/// negated, the rows read backwards, both exact).
#[derive(Debug, Clone)]
pub struct Local {
    pub rows: Vec<Vec<H>>,
    pub knots: Vec<f64>,
    pub p: usize,
    pub rational: bool,
    /// A bound on how far each extension point's homogeneous coordinates are from the exact
    /// construction's (0 for the source's own points, which are kept bit for bit).
    pub err: f64,
    /// A bound on how far each extension point's weight is from the exact construction's:
    /// 0 on a polynomial net (its weights are 1 in the construction and stored as none, so
    /// the surface's are exactly 1 whatever the rows' fourth coordinate rounded to); on a
    /// rational one [`Self::err`] where a construction does not bound the weights alone.
    pub err_w: f64,
    /// The degree across the rows (the other direction's): `q + 1` consecutive rows make a
    /// point of the surface.
    pub q: usize,
    /// The 3D bound of a construction made in a local frame ([`Self::natural`]), which
    /// [`Self::bound`] returns in place of the one from [`Self::err`].
    pub frame: Option<f64>,
    /// The knots across the rows (the other direction's), of degree [`Self::q`].
    pub across: Vec<f64>,
}

impl Local {
    /// The rows of `net` at `side`, as the continuation's source.
    pub fn of(net: &Net, side: BoxSide) -> Result<Self> {
        let cpts = net.cpts();
        let rational = net.is_rational();
        let h = |c: &CPoint| -> H {
            if c.w == NOW {
                [c.x, c.y, c.z, 1.0]
            } else {
                [c.x, c.y, c.z, c.w]
            }
        };
        let (q, across) = if side.is_u() {
            (net.q(), net.v_knots())
        } else {
            (net.p(), net.u_knots())
        };
        let (rows, knots, p): (Vec<Vec<H>>, &[f64], usize) = if side.is_u() {
            let cols = cpts.first().map_or(0, Vec::len);
            let rows = (0..cols)
                .map(|j| cpts.iter().filter_map(|r| r.get(j)).map(h).collect())
                .collect();
            (rows, net.u_knots(), net.p())
        } else {
            let rows = cpts.iter().map(|r| r.iter().map(h).collect()).collect();
            (rows, net.v_knots(), net.q())
        };
        let mut l = Self {
            rows,
            knots: knots.to_vec(),
            p,
            rational,
            err: 0.0,
            err_w: 0.0,
            q,
            frame: None,
            across: across.to_vec(),
        };
        if !side.is_high() {
            l.reverse();
        }
        if l.p == 0 || l.rows.iter().any(|r| r.len() <= l.p) {
            return Err(SolidError::invalid_input(
                OP,
                "the net is too small to extend",
            ));
        }
        // clamped at the side: the end knot p + 1 times
        let b = l.end()?;
        let clamped = l.knots.iter().rev().take(l.p + 1).all(|&x| x == b);
        if !clamped {
            return Err(SolidError::invalid_input(
                OP,
                "the surface's form is not clamped at the side",
            ));
        }
        Ok(l)
    }

    pub fn reverse(&mut self) {
        for r in &mut self.rows {
            r.reverse();
        }
        self.knots = self.knots.iter().rev().map(|x| -x).collect();
    }

    pub fn end(&self) -> Result<f64> {
        self.knots.last().copied().ok_or_else(op_err)
    }

    pub fn start(&self) -> Result<f64> {
        self.knots.first().copied().ok_or_else(op_err)
    }

    pub fn range(&self) -> Result<f64> {
        Ok(self.end()? - self.start()?)
    }

    /// The shortest extension the side's end knot `b` can carry (its last span `[c, b]`).
    /// Every continuity's new end knot is `b + e` (the mirror's `2b - (b - e)` too; a mirror
    /// step snapped onto a knot, [`Self::reflection`], ends at `2b - x`, within the merge scale
    /// of that), and it must survive the knot fixup every B-spline surface's knots go through
    /// ([`BSplineSurface::from_gw_nurb`], [`fixup_knot_vector`] at [`EFF_ZERO_PARAM`]): a
    /// knot nearer its neighbour than the ends' scaled zero is merged onto it (the new span
    /// gone, the end knot repeated past `p + 1`), and a span shorter than `EFF_ZERO_PARAM`
    /// is spread, moving the joint knot `b` (the source's net no longer kept). The span as
    /// the fixup computes it, `fl(b + e) - b`, is at least both. `e` is also at least
    /// `(b - c) EPSILON`, so Natural's de Casteljau parameter `1 + e / (b - c)` is past 1.
    /// A solver asks nothing shorter. A target this step is proved past is below the side's
    /// resolution: no extension ([`below_resolution`]).
    ///
    /// [`fixup_knot_vector`]: crate::nurbs::nurbs_crv::fixup_knot_vector
    pub fn least_step(&self) -> Result<f64> {
        let a = self.start()?;
        let b = self.end()?;
        let c = self.before_end(0)?;
        if !(a.is_finite() && b.is_finite() && b > c) {
            return Err(op_err());
        }
        let mut e = EFF_ZERO_PARAM.max((b - c) * f64::EPSILON);
        for _ in 0..LEAST_STEP_TRIES {
            let end = b + e;
            let span = end - b;
            // the fixup's own tests, on the knots as they will be (the ends' scaled zero
            // is even in sign, so a low side's negated knots give the same)
            let need = merge_scale(a, end);
            if span >= need && 1.0 + e / (b - c) > 1.0 {
                return Ok(e);
            }
            // short by rounding (or by the end's own scaled zero): grow by the shortfall,
            // and at least by the rounding of `b + e`
            e += (need - span).max(end.abs() * f64::EPSILON);
        }
        Err(op_err())
    }

    /// The point a mirror step of `e` reflects the end at, and whether it was moved: `b - e`,
    /// not before the start, and moved onto a knot of the piece when it lies within the knot
    /// fixup's merge scale ([`merge_scale`], at the new end `2 b - refl`) of one without being
    /// on it. "On the knot" is exact float equality, by intent: it is the exact reflection, and
    /// any other value is a different point.
    ///
    /// A reflection beside a knot would make a span of that scale between the knot's image and
    /// the new end, which the fixup merges (the end knot repeated past `p + 1` copies, #3093),
    /// so such an ask never built a valid net; on the knot the mirror adds no knot and no such
    /// span. The window is the fixup's own merge scale: a step whose reflection lies beyond it
    /// of every knot is bit for bit what it was, and one within it changes the reflection by
    /// less than it (in parameter), the new end `2 b - x` with it. A length solved on the
    /// parameter then has a plateau at a snapped ask (every ask in the window gives the one
    /// extension): a target length inside it is unreachable, and the solve ends in its own
    /// [`ExtendRefusal::NotExact`] naming a length that works. The extension of `e` stays a
    /// prefix of that of a longer `e'`, and Curvature's last-span step, `b - (b - c)` off `c`
    /// by an ulp, lands on `c`.
    fn reflection(&self, e: f64) -> Result<(f64, bool)> {
        let a = self.start()?;
        let b = self.end()?;
        let refl = (b - e).max(a);
        let need = merge_scale(a, 2.0 * b - refl);
        // the knots are sorted: the nearest below `refl` and the first at or past it
        let at = self.knots.partition_point(|&x| x < refl);
        if self.knots.get(at) == Some(&refl) {
            return Ok((refl, false));
        }
        let below = at.checked_sub(1).and_then(|i| self.knots.get(i)).copied();
        let above = self.knots.get(at).copied().filter(|&x| x < b);
        let near = [below, above]
            .into_iter()
            .flatten()
            .filter(|&x| (x - refl).abs() < need)
            .min_by(|&x, &y| (x - refl).abs().total_cmp(&(y - refl).abs()));
        Ok(near.map_or((refl, false), |x| (x, true)))
    }

    /// The knot `back` places before the end's `p + 1` copies (`u_n` for 0).
    pub fn before_end(&self, back: usize) -> Result<f64> {
        self.knots
            .iter()
            .rev()
            .nth(self.p + 1 + back)
            .copied()
            .ok_or_else(op_err)
    }

    /// As a B-spline net.
    pub fn surface(mut self, side: BoxSide) -> Result<Net> {
        if !side.is_high() {
            self.reverse();
        }
        let c = |x: &H| {
            if self.rational {
                CPoint::new(x[0], x[1], x[2], x[3])
            } else {
                CPoint::new(x[0], x[1], x[2], NOW)
            }
        };
        let across = std::mem::take(&mut self.across);
        if side.is_u() {
            let len = self.rows.first().map_or(0, Vec::len);
            let net: Vec<Vec<CPoint>> = (0..len)
                .map(|i| self.rows.iter().filter_map(|r| r.get(i)).map(c).collect())
                .collect();
            Net::new(net, self.p, self.q, self.knots, across)
        } else {
            let net: Vec<Vec<CPoint>> = self
                .rows
                .iter()
                .map(|r| r.iter().map(c).collect())
                .collect();
            Net::new(net, self.q, self.p, across, self.knots)
        }
    }

    /// As a net extended in its own u, for knot insertion.
    fn as_net(&self) -> Result<Net> {
        let len = self.rows.first().map_or(0, Vec::len);
        let net: Vec<Vec<CPoint>> = (0..len)
            .map(|i| {
                self.rows
                    .iter()
                    .filter_map(|r| r.get(i))
                    .map(|x| CPoint::new(x[0], x[1], x[2], x[3]))
                    .collect()
            })
            .collect();
        let cols = self.rows.len();
        // a linear other direction over [0, 1] when the rows are two or more, else constant
        let (q, v) = if cols >= 2 {
            let mut v = vec![0.0; cols + 2];
            // clamped linear: 0, 0, uniform interior, 1, 1
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i.saturating_sub(1)).min(cols - 1) as f64;
            }
            (1, v)
        } else {
            (0, vec![0.0, 1.0])
        };
        Net::new(net, self.p, q, self.knots.clone(), v)
    }

    /// The rows with `t` inserted until it has multiplicity `p`, from a copy (knot insertion:
    /// exact for the curve, to rounding for its points).
    fn with_knot(&self, t: f64) -> Result<Self> {
        let mult = self.knots.iter().filter(|&&x| x == t).count();
        if mult >= self.p {
            return Ok(self.clone());
        }
        let net = insert_knot(&self.as_net()?, t, self.p - mult, Direction::U)?;
        let cpts = net.cpts();
        let cols = self.rows.len();
        let rows = (0..cols)
            .map(|j| {
                cpts.iter()
                    .filter_map(|r| r.get(j))
                    .map(|c| [c.x, c.y, c.z, c.w])
                    .collect()
            })
            .collect();
        // each inserted point a convex combination of two, `p - mult` times over: the
        // points' rounding, gamma_(3 (p - mult)) of the largest coordinate, on top of theirs
        let err = self.err + gamma(3 * (self.p - mult)) * self.size();
        // the weights the same way, of the largest weight: a weight's combination is made of
        // weights alone
        let err_w = if self.rational {
            self.err_w + gamma(3 * (self.p - mult)) * self.weight_size()
        } else {
            0.0
        };
        Ok(Self {
            rows,
            knots: net.u_knots().to_vec(),
            p: self.p,
            rational: self.rational,
            err,
            err_w,
            q: self.q,
            frame: None,
            across: self.across.clone(),
        })
    }

    /// Whether every coordinate is finite.
    pub fn is_finite(&self) -> bool {
        self.rows.iter().flatten().flatten().all(|x| x.is_finite())
    }

    /// The largest weight (0 on a polynomial net).
    fn weight_size(&self) -> f64 {
        if !self.rational {
            return 0.0;
        }
        self.rows
            .iter()
            .flatten()
            .fold(0.0_f64, |m, x| m.max(x[3].abs()))
    }

    /// The largest homogeneous coordinate.
    pub fn size(&self) -> f64 {
        self.rows
            .iter()
            .flatten()
            .flatten()
            .fold(0.0_f64, |m, x| m.max(x.abs()))
    }

    /// A bound on the 3D distance of the surface of these rows from the exact construction's,
    /// from the homogeneous bounds [`Self::err`] and [`Self::err_w`]: `S = sum N H / sum N
    /// w`, so a change of at most `err` in each point coordinate and `err_w` in each weight
    /// moves it at most `(sqrt 3 err + |S| err_w) / w_min` (a polynomial net's weights are
    /// exactly 1: `sqrt 3 err`, whatever the part's position).
    pub fn bound(&self) -> f64 {
        self.bound_about(Vec3::ZERO)
    }

    /// [`Self::bound`] with the points measured from `origin`: the same homogeneous
    /// rounding, sized on the local coordinates rather than where the part sits.
    fn bound_about(&self, origin: Vec3) -> f64 {
        if let Some(b) = self.frame {
            return b;
        }
        if self.err == 0.0 && self.err_w == 0.0 {
            return 0.0;
        }
        let (mut wmin, mut pmax) = (f64::INFINITY, 0.0_f64);
        for x in self.rows.iter().flatten() {
            let w = if self.rational { x[3] } else { 1.0 };
            wmin = wmin.min(w);
            pmax = pmax.max(
                ((x[0] - origin.x * w).abs()
                    + (x[1] - origin.y * w).abs()
                    + (x[2] - origin.z * w).abs())
                    / w.abs(),
            );
        }
        let err_w = if self.rational { self.err_w } else { 0.0 };
        // the rounding of this bound itself, a few ulps
        (2.0 * self.err + pmax * err_w) / wmin * (1.0 + gamma(8))
    }

    /// The rounding of the Ruled product form ([`Self::ruled_product`]), relative to the
    /// product's size: `2 gamma_(6 i) + gamma_(q + 6)`, from the `i` insertions of the Bezier
    /// cut, a convex combination each (`gamma_6` of the larger, on each factor), then the
    /// Bernstein product's sum of at most `q + 1` terms, its coefficient of exact integers
    /// rounding three times, each term twice more.
    fn product_rounding(&self) -> Result<f64> {
        let inserted: usize = interior_knots(&self.across, self.q)?
            .iter()
            .map(|&(_, mult)| self.q.saturating_sub(mult))
            .sum();
        Ok(2.0 * gamma(6 * inserted) + gamma(self.q + 6))
    }

    /// How many net points the rows hold.
    pub fn points(&self) -> usize {
        self.rows
            .iter()
            .fold(0, |n, r| usize::saturating_add(n, r.len()))
    }

    /// Whether every weight is positive.
    pub fn is_positive(&self) -> bool {
        !self.rational
            || self
                .rows
                .iter()
                .flatten()
                .all(|x| x[3] > 0.0 && x[3].is_finite())
    }

    /// Whether every row is straight: degree 1, and its points on one line, each leg pointing
    /// the way of the whole row. A row of one leg always is, even one shrunk to a point; a row
    /// that an extension already continued as Ruled is too, its new leg on the old one's line
    /// up to rounding, which the tolerance (64 roundings of the row's largest coordinate)
    /// takes. A row that bends, or turns back on its line, is not.
    pub fn is_straight(&self) -> bool {
        let at = |x: &H| {
            let w = if self.rational { x[3] } else { 1.0 };
            Vec3::new(x[0] / w, x[1] / w, x[2] / w)
        };
        self.p == 1
            && self.rows.iter().all(|row| {
                if row.len() == 2 {
                    return true;
                }
                let points: Vec<Vec3> = row.iter().map(at).collect();
                let (Some(&first), Some(&last)) = (points.first(), points.last()) else {
                    return false;
                };
                let whole = last - first;
                let size = points.iter().fold(0.0_f64, |m, x| {
                    m.max(x.x.abs()).max(x.y.abs()).max(x.z.abs())
                });
                let tol = 64.0 * f64::EPSILON * size;
                whole.length() > tol
                    && points
                        .iter()
                        .zip(points.iter().skip(1))
                        .all(|(&from, &to)| {
                            let run = to - from;
                            run.dot(whole) > 0.0
                                && run.cross(whole).length() <= tol * whole.length()
                        })
            })
    }

    /// Whether Ruled has a form past the rows' reach: their end weight ratios differ past
    /// rounding (equal ratios reach any distance) and the product form has a B-spline.
    pub fn has_product_form(&self) -> bool {
        if !self.rational || self.q == 0 || 2 * self.q > MAX_DEGREE {
            return false;
        }
        let ratios = || self.rows.iter().map(|r| end_ratio(r).unwrap_or(f64::NAN));
        let rho = ratios().fold(f64::NEG_INFINITY, f64::max);
        let least = ratios().fold(f64::INFINITY, f64::min);
        rho - least > gamma(4) * rho.abs() && interior_knots(&self.across, self.q).is_ok()
    }

    /// [`Extended::source`] of the Ruled product form, a bound on the 3D distance of the
    /// source written in that form from the source, as [`Self::bound`]: `err (sqrt 3 + |S|) /
    /// w_min`, with the form's weights at least the least weight times the least end weight
    /// (Bezier points are convex combinations of net points, and a product's Bernstein
    /// coefficients convex combinations of its factors' products).
    pub fn product_source_bound(&self) -> Result<f64> {
        let a = self.product_rounding()?;
        // each coordinate of a product is at most `s w`, `s` the largest of `H`, `w` of `W`
        let w = self
            .rows
            .iter()
            .filter_map(|r| r.last())
            .fold(0.0_f64, |m, x| m.max(x[3].abs()));
        let m = self.size() * w;
        let (mut wmin, mut pmax) = (f64::INFINITY, 0.0_f64);
        for x in self.rows.iter().flatten() {
            wmin = wmin.min(x[3]);
            pmax = pmax.max((x[0].abs() + x[1].abs() + x[2].abs()) / x[3].abs());
        }
        let wend = self
            .rows
            .iter()
            .filter_map(|r| r.last())
            .fold(f64::INFINITY, |m, x| m.min(x[3]));
        Ok(a * m * (2.0 + pmax) / (wmin * wend) * (1.0 + gamma(8)))
    }

    /// The extension by the parameter `e`, or `None` when a weight is not positive.
    pub fn extended(&self, how: Continuity, e: f64) -> Result<Option<Self>> {
        if !(e.is_finite() && e > 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "the extension is not positive",
            ));
        }
        // a new end knot the knot fixup merges onto the side's or spreads (a span of no
        // length, or the joint moved), whatever the continuity
        if e < self.least_step()? {
            return Err(SolidError::invalid_input(
                OP,
                "the extension is shorter than the side's knot can carry",
            ));
        }
        let grown = match how {
            Continuity::Natural => self.natural(e)?,
            Continuity::Ruled => self.ruled(e)?,
            Continuity::Tangent | Continuity::Curvature => {
                self.mirrored_by(how == Continuity::Curvature, e)?
            }
        };
        Ok(Some(grown).filter(Self::is_positive))
    }

    /// The source's rows and knots, the end knot down to multiplicity `p` as the joint, then
    /// the extension's points `ext[j]` (after the joint point) and knots `knots` (after the
    /// joint).
    pub fn joined(&self, ext: Vec<Vec<H>>, knots: &[f64]) -> Result<Self> {
        let keep = self.knots.len().checked_sub(1).ok_or_else(op_err)?;
        let mut all: Vec<f64> = self.knots.iter().take(keep).copied().collect();
        all.extend_from_slice(knots);
        let rows = self
            .rows
            .iter()
            .zip(ext)
            .map(|(r, x)| r.iter().copied().chain(x).collect())
            .collect();
        Ok(Self {
            rows,
            knots: all,
            p: self.p,
            rational: self.rational,
            err: self.err,
            err_w: self.err_w,
            q: self.q,
            frame: None,
            across: self.across.clone(),
        })
    }

    /// Each row's origin: its end point (any point would do: it is exact by choice), for a
    /// construction made in a local frame ([`Self::natural`], [`Self::mirrored_by`]).
    fn row_origins(&self) -> Result<Vec<[f64; 3]>> {
        self.rows
            .iter()
            .map(|r| {
                let x = r.last().ok_or_else(op_err)?;
                let w = if self.rational { x[3] } else { 1.0 };
                if !(w.is_finite() && w > 0.0) {
                    return Err(SolidError::invalid_input(
                        OP,
                        "a weight that is not positive",
                    ));
                }
                Ok([x[0] / w, x[1] / w, x[2] / w])
            })
            .collect()
    }

    /// Tangent (`curvature` false) or Curvature past the side by `e`: mirror steps, each
    /// mirroring at most the last piece, made in the rows' local frame, as [`Self::natural`]'s. Each
    /// row is translated by its own origin ([`Self::row_origins`], `H' = H - w O_j`, weights
    /// unchanged), so the mirror's rounding, its gain and the C2 row's are relative to the
    /// rows' local size, not to the part's distance from the origin; the translations round
    /// once each, the way back not amplified. The source's rows are kept as they are, and the
    /// 3D bound ([`Self::bound`]) is that of the local construction ([`Self::frame`]), as
    /// [`Self::natural`]'s.
    fn mirrored_by(&self, curvature: bool, e: f64) -> Result<Self> {
        let origins = self.row_origins()?;
        let mut local = self.clone();
        let mut moved = 0.0_f64;
        for (r, o) in local.rows.iter_mut().zip(&origins) {
            for x in r.iter_mut() {
                let w = x[3];
                for (v, &oc) in x.iter_mut().zip(o) {
                    // the difference rounds by one ulp of its result; the product `w O` too,
                    // unless the weight is exactly 1 (a polynomial net)
                    *v -= w * oc;
                    let product = if self.rational { (w * oc).abs() } else { 0.0 };
                    moved = moved.max(v.abs() + product);
                }
            }
        }
        local.err = self.err + gamma(2) * moved;
        let mut cur = local;
        let mut left = e;
        let mut steps = 0;
        while left > 0.0 {
            steps += 1;
            if steps > MAX_STEPS {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: "the extension needs more mirror steps than its budget",
                });
            }
            // a step can double the net: one that could pass the budget is not made
            if cur.points().saturating_sub(self.points()) > MAX_MIRROR_POINTS / 2 {
                return Err(not_exact(None));
            }
            // Curvature mirrors at most the last Bezier span a step, so its C2 point is
            // that span's end and the extension is continuous in e; Tangent mirrors
            // the whole piece (a prefix family in e either way)
            let most = if curvature {
                cur.end()? - cur.before_end(0)?
            } else {
                cur.range()?
            };
            let least = cur.least_step()?;
            let b = cur.end()?;
            let wanted = left.min(most);
            // a reflection beside a knot is put on it (`reflection`): the step is
            // then the distance to that knot
            let (mut refl, snapped) = cur.reflection(wanted)?;
            let mut step = if snapped { b - refl } else { wanted };
            // what is left of the ask must be nothing or at least a least step: a
            // shorter remainder would be a sliver span the knot fixup merges or
            // spreads (the joint moved, the net not kept). The ask is split in two
            // instead, the remainder two least steps (a snap moves a reflection by
            // less than the merge scale, at most a least step, so it stays one;
            // halves would mirror back onto the joint just left, the same
            // coincidence), or refused naming the length reached so far: never a
            // short surface
            let sliver = |step: f64| left - step > 0.0 && left - step < least;
            if sliver(step) {
                let (r, _) = cur.reflection(left - 2.0 * least)?;
                let first = b - r;
                if left < 3.0 * least || first < least || sliver(first) {
                    return Err(not_exact(Some(e - left + step)));
                }
                (refl, step) = (r, first);
            }
            cur = cur.mirrored(refl, curvature)?;
            left -= step;
        }
        // the extension's points back in the part's frame, after the source's rows as they are
        let (mut wmin, mut pmax, mut back) = (f64::INFINITY, 0.0_f64, 0.0_f64);
        for x in cur.rows.iter().flatten() {
            let w = if self.rational { x[3] } else { 1.0 };
            wmin = wmin.min(w);
            pmax = pmax.max((x[0].abs() + x[1].abs() + x[2].abs()) / w.abs());
        }
        let mut rows = Vec::new();
        for ((src, grown), o) in self.rows.iter().zip(&cur.rows).zip(&origins) {
            let mut row = src.clone();
            for x in grown.get(src.len()..).ok_or_else(op_err)? {
                let mut x = *x;
                let w = x[3];
                for (v, &oc) in x.iter_mut().zip(o) {
                    back = back.max(v.abs() + (w * oc).abs());
                    *v += w * oc;
                }
                row.push(x);
            }
            rows.push(row);
        }
        let diam = origin_diameter(&origins, self.q);
        let mut out = cur;
        out.rows = rows;
        out.frame = Some(frame_bound(out.err, out.err_w, pmax + diam, back, wmin));
        Ok(out)
    }

    /// Natural: the last span's Bezier points (from a copy with its start knot at multiplicity
    /// `p`) continued past `b` by de Casteljau at `t = 1 + e / (b - c)`: the points
    /// `blossom(1^(p-i), t^i)` are the polynomial's Bezier points over `[b, b + e]`.
    ///
    /// In a local frame: each row is translated by its own origin `O_j` (its end point), `H'
    /// = H - w O_j` (the weights unchanged), continued, and its new points translated back,
    /// `H = H' + w O_j`; the source's rows are kept as they are. Translation commutes with the
    /// continuation (both are linear in the homogeneous points and keep the weights), so the
    /// construction is the same; only its rounding changes. The continuation amplifies its
    /// input's and its own rounding by `a^p` (`a = |1 - t| + |t|`), which is now relative to
    /// the rows' local size, not to their absolute coordinates; the translations round once
    /// each, the way back not amplified. The 3D bound ([`Self::bound`]) is then that of the
    /// local construction ([`Self::frame`]).
    pub fn natural(&self, e: f64) -> Result<Self> {
        let b = self.end()?;
        let c = self.before_end(0)?;
        let p = self.p;
        let origins = self.row_origins()?;
        // the rows translated: one product and one difference a coordinate
        let mut local = self.clone();
        let mut moved = 0.0_f64;
        for (r, o) in local.rows.iter_mut().zip(&origins) {
            for x in r.iter_mut() {
                let w = x[3];
                for (v, &oc) in x.iter_mut().zip(o) {
                    moved = moved.max(v.abs() + (w * oc).abs());
                    *v -= w * oc;
                }
            }
        }
        local.err = self.err + gamma(2) * moved;
        let span = if c > local.start()? {
            local.with_knot(c)?
        } else {
            local.clone()
        };
        let t = 1.0 + e / (b - c);
        let ext_local: Vec<Vec<H>> = span
            .rows
            .iter()
            .map(|r| {
                let mut level: Vec<H> = r.iter().rev().take(p + 1).rev().copied().collect();
                let mut out = Vec::new();
                while level.len() > 1 {
                    level = level
                        .iter()
                        .zip(level.iter().skip(1))
                        .map(|(x, y)| lin(1.0 - t, *x, t, *y))
                        .collect();
                    if let Some(&last) = level.last() {
                        out.push(last);
                    }
                }
                out
            })
            .collect();
        // de Casteljau past the span: each level `(1 - t) x + t y` scales the errors and the
        // points by `a = |1 - t| + |t|` and rounds by gamma_3 of that, over p levels (the
        // rounding of t itself only reparametrises the continuation, its points stay on it)
        let a = (1.0 - t).abs() + t.abs();
        #[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
        let amp = det::powi(a, p as i32);
        let err_local = amp * (span.err + gamma(3 * p + 3) * span.size());
        // the weights' own: not translated, combined of weights alone (none on a polynomial
        // net, its weights stored as exactly 1)
        let err_local_w = if self.rational {
            amp * (span.err_w + gamma(3 * p + 3) * span.weight_size())
        } else {
            0.0
        };
        // the local frame's extent: its points' largest l1 size over their weight, the
        // smallest weight (the source's rows and the new ones), and the new rows translated
        // back, each coordinate one product and one sum
        let (mut wmin, mut pmax, mut back) = (f64::INFINITY, 0.0_f64, 0.0_f64);
        for x in local
            .rows
            .iter()
            .flatten()
            .chain(ext_local.iter().flatten())
        {
            let w = if self.rational { x[3] } else { 1.0 };
            wmin = wmin.min(w);
            pmax = pmax.max((x[0].abs() + x[1].abs() + x[2].abs()) / w.abs());
        }
        let ext: Vec<Vec<H>> = ext_local
            .into_iter()
            .zip(&origins)
            .map(|(r, o)| {
                r.into_iter()
                    .map(|mut x| {
                        let w = x[3];
                        for (v, &oc) in x.iter_mut().zip(o) {
                            back = back.max(v.abs() + (w * oc).abs());
                            *v += w * oc;
                        }
                        x
                    })
                    .collect()
            })
            .collect();
        let diam = origin_diameter(&origins, self.q);
        let knots = vec![b + e; p + 1];
        let mut out = self.joined(ext, &knots)?;
        out.err = err_local;
        out.err_w = err_local_w;
        // `S = sum N (H' + w O_j) / sum N w`: an error of at most `err_local` in each local
        // point coordinate and `err_local_w` in each weight moves it at most `sqrt 3
        // err_local + |S - O_j| err_local_w`, with `|S - O_j| <= pmax + diam` for every row j
        // at the point; the way back's rounding `gamma_2 back` in each coordinate moves it at
        // most `sqrt 3` of that over the weight
        out.frame = Some(frame_bound(err_local, err_local_w, pmax + diam, back, wmin));
        Ok(out)
    }

    /// The extension parameter at which [`Self::natural`] closes a full turn on one of the
    /// side's edge rows (the first and the last row, the surface's own edges where its form
    /// is clamped across), the shorter of the two ([`row_turn`]); `None` where neither
    /// reaches one: rows that are not rational quadratics, a form not clamped across.
    pub fn natural_turn(&self) -> Result<Option<f64>> {
        let (Some(&lo), Some(&hi)) = (self.across.first(), self.across.last()) else {
            return Ok(None);
        };
        let copies = |t: f64| self.across.iter().filter(|&&x| x == t).count();
        if !self.rational || self.p != 2 || copies(lo) != self.q + 1 || copies(hi) != self.q + 1 {
            return Ok(None);
        }
        let h = self.end()? - self.before_end(0)?;
        let mut turn: Option<f64> = None;
        for row in [self.rows.first(), self.rows.last()].into_iter().flatten() {
            if let Some(e) = row_turn(&bezier_pieces(row, &self.knots, self.p)?, h) {
                turn = Some(turn.map_or(e, |t| t.min(e)));
            }
        }
        Ok(turn)
    }

    /// Ruled: each row continued by the homogeneous line `H_n + s D`, `D = (p / h) (rho
    /// H_n - H_(n-1))` with one `rho`, the rows' largest `w_(n-1) / w_n` (module docs),
    /// written by degree elevation over `[b, b + e]`: the points `H_n + (i e / h) (rho H_n -
    /// H_(n-1))`, all four coordinates. Its bound: the points' rounding, each coordinate's from
    /// that coordinate's terms (the weight's too, alone), and where a leg coordinate `rho
    /// H_n - H_(n-1)` is computed exactly (rows straight in it, or equal end weights, make it
    /// exactly 0), from that leg as computed: only `t`'s and the point's roundings are left
    /// (#13714); where it is not, from the leg's own rounding ([`leg_rounding`]) carried out
    /// to `t`, where that is smaller than its terms' (#30027).
    pub fn ruled(&self, e: f64) -> Result<Self> {
        let b = self.end()?;
        let h = b - self.before_end(0)?;
        let p = self.p;
        #[allow(clippy::cast_precision_loss)]
        let pf = p as f64;
        let c = e / h;
        let mut ends = Vec::new();
        for row in &self.rows {
            let mut back = row.iter().rev();
            let (Some(&pn), Some(&pn1)) = (back.next(), back.next()) else {
                return Err(op_err());
            };
            ends.push((pn, pn1));
        }
        // one rho for every row (any one keeps the surface C1); the largest keeps every
        // weight at least its row's end weight: w_n (1 + (i e / h) (rho - rho_j))
        let rho = if self.rational {
            ends.iter()
                .fold(f64::NEG_INFINITY, |m, (pn, pn1)| m.max(pn1[3] / pn[3]))
        } else {
            1.0
        };
        // How far that rho is from the rows' largest ratio itself (module docs): one division's
        // rounding, read off the fused remainder `w_(n-1) - rho w_n` (exact, a division's
        // residual) of each row whose ratio rounds to it, the largest ratio among them; 0
        // where those divide exactly (and on polynomial rows). Each leg coordinate is off its
        // construction's by this times `|H_n|` besides its own rounding.
        #[allow(clippy::float_cmp)] // the same division as rho's, not a tolerance
        let rho_off = if self.rational {
            ends.iter()
                .filter(|(pn, pn1)| pn1[3] / pn[3] == rho)
                .map(|(pn, pn1)| {
                    // (the residual is exact only past underflow: below the floor, one
                    // division's relative rounding instead)
                    let off = ((-rho).mul_add(pn[3], pn1[3]) / pn[3]).abs() * (1.0 + gamma(2));
                    let exact =
                        pn[3].abs() >= EXACT_PRODUCT_FLOOR && pn1[3].abs() >= EXACT_PRODUCT_FLOOR;
                    if exact && off.is_finite() {
                        off
                    } else {
                        gamma(1) * rho.abs()
                    }
                })
                .fold(0.0_f64, f64::max)
        } else {
            0.0
        };
        let (mut err, mut err_w, mut ext) = (0.0_f64, 0.0_f64, Vec::new());
        for (pn, pn1) in ends {
            let leg = lin(rho, pn, -1.0, pn1);
            let q: Vec<H> = (1..=p)
                .map(|i| {
                    #[allow(clippy::cast_precision_loss)]
                    let t = c * i as f64;
                    lin(1.0, pn, t, leg)
                })
                .collect();
            // rounding, coordinate by coordinate: the leg (a product and a difference), t (two
            // products) and the point (a product and a sum), gamma_6 of that coordinate's
            // terms. A leg coordinate computed exactly carries no rounding of its own, so its
            // size is the computed one (never more than the sum of its terms'): a coordinate
            // the rows run straight in, or equal end weights, give exactly 0. Taking every
            // coordinate's terms at the largest coordinate's size instead made the bound of a
            // side extended after another the grown net's size times `p e / h`, growing as
            // the distance squared (#13714)
            // A leg coordinate whose product rounds carries that rounding, which its fused
            // remainder gives exactly ([`leg_rounding`]), out to `t` and no more: the bound is
            // that times `p e / h` and the rest as for an exact leg, or the terms' where they
            // are smaller. Taking the leg's rounding at its terms' size instead held a side of
            // a short rational arc far from the origin (a 1e-4 round at 17000, ruled 3000:
            // `p e / h` about 4e7) to `gamma_6` of the part's size times that, a bound of
            // 4.9e-3 against the distance's 3e-3 allowance; its own rounding (and rho's)
            // bounds it by 5.0e-4 (#30027). The rounding of rho itself (`rho_off`) is carried
            // out the same way, on both bounds (the terms' `gamma_6` counts the leg's, `t`'s
            // and the point's roundings, not the division that made rho).
            let coordinate = |((pj, p1j), lj): ((&f64, &f64), &f64)| {
                let terms = gamma(6) * (pj.abs() + c * pf * (rho.abs() * pj.abs() + p1j.abs()))
                    + c * pf * rho_off * pj.abs() * (1.0 + gamma(3));
                leg_rounding(rho, *pj, *p1j, *lj).map_or(terms, |r| {
                    let leg = r + rho_off * pj.abs();
                    terms.min(
                        c * pf * leg * (1.0 + gamma(3)) + gamma(6) * (pj.abs() + c * pf * lj.abs()),
                    )
                })
            };
            let coordinates = || pn.iter().zip(pn1.iter()).zip(leg.iter());
            err = coordinates().fold(err, |m, x| m.max(coordinate(x)));
            // the weight coordinate the same way, of the weights alone
            err_w = coordinates()
                .next_back()
                .map_or(err_w, |x| err_w.max(coordinate(x)));
            ext.push(q);
        }
        let knots = vec![b + e; p + 1];
        let mut out = self.joined(ext, &knots)?;
        out.err = self.err.max(err);
        out.err_w = if self.rational {
            self.err_w.max(err_w)
        } else {
            0.0
        };
        Ok(out)
    }

    /// Ruled past the reach of rows whose end weight ratios differ (#2878): the ruled surface
    /// `S + s S_u` past the joint, in the homogeneous form `(H W + s (H_u W - H W_u), W^2)`
    /// (module docs), and the source written in that form, its homogeneous points times `W`.
    /// The curves across are cut into Bezier pieces and multiplied piece by piece, so the
    /// result is of degree `2 q` across. The weights past the joint are the joint's, bit for
    /// bit. The caller has checked [`Self::has_product_form`].
    ///
    /// Its bound: with `a` of [`Self::product_rounding`] and `m = s w` (`s` the largest
    /// homogeneous coordinate, `w` the largest weight of the last two columns), the joint's
    /// `H W` is within `a m`, and `|H_u|`, `|W_u|` are at most `2 p / h` of `s`, `w`, so `X2 =
    /// H_u W - H W_u` is at most `4 p m / h` within `a + gamma_4` of that (`H_u`'s and `X2`'s
    /// differences); the point `X1 + (i e / p) X2` adds `gamma_4` (`t`, its product and sum).
    pub fn ruled_product(&self, e: f64) -> Result<Self> {
        let b = self.end()?;
        let h = b - self.before_end(0)?;
        let (p, q) = (self.p, self.q);
        #[allow(clippy::cast_precision_loss)]
        let pf = p as f64;
        let n = self.rows.first().map_or(0, Vec::len);
        if n < 2 || q == 0 {
            return Err(op_err());
        }
        let joints = interior_knots(&self.across, q)?;
        let column = |i: usize| -> Result<Vec<H>> {
            self.rows
                .iter()
                .map(|r| r.get(i).copied().ok_or_else(op_err))
                .collect()
        };
        let end = column(n - 1)?;
        let before = column(n - 2)?;
        let derivative: Vec<H> = end
            .iter()
            .zip(&before)
            .map(|(x, y)| lin(pf / h, *x, -pf / h, *y))
            .collect();
        let hu = bezier_pieces(&derivative, &self.across, q)?;
        let end = bezier_pieces(&end, &self.across, q)?;
        let w: Vec<f64> = end.iter().map(|x| x[3]).collect();
        let wu: Vec<f64> = hu.iter().map(|x| x[3]).collect();
        let pm = product_matrix(q, q)?;
        let written = (0..n)
            .map(|i| times(&bezier_pieces(&column(i)?, &self.across, q)?, &w, &pm, q))
            .collect::<Result<Vec<Vec<H>>>>()?;
        // past the joint: X1 + s X2, X1 = H W (the last column), X2 = H_u W - H W_u, whose
        // weight is exactly 0
        let x1 = written.last().ok_or_else(op_err)?;
        let x2 = times(&hu, &w, &pm, q)?
            .iter()
            .zip(&times(&end, &wu, &pm, q)?)
            .map(|(x, y)| {
                let d = sub(*x, *y);
                [d[0], d[1], d[2], 0.0]
            })
            .collect::<Vec<H>>();
        let ext: Vec<Vec<H>> = x1
            .iter()
            .zip(&x2)
            .map(|(x, y)| {
                (1..=p)
                    .map(|i| {
                        #[allow(clippy::cast_precision_loss)]
                        let t = e * i as f64 / pf;
                        lin(1.0, *x, t, *y)
                    })
                    .collect()
            })
            .collect();
        let rows = (0..x1.len())
            .map(|j| {
                written
                    .iter()
                    .map(|c| c.get(j).copied().ok_or_else(op_err))
                    .collect::<Result<Vec<H>>>()
            })
            .collect::<Result<Vec<Vec<H>>>>()?;
        let a = self.product_rounding()? + gamma(8);
        let wmax = self
            .rows
            .iter()
            .flat_map(|r| r.iter().rev().take(2))
            .fold(0.0_f64, |m, x| m.max(x[3].abs()));
        let m = self.size() * wmax;
        let form = Self {
            rows,
            knots: self.knots.clone(),
            p,
            rational: true,
            err: 0.0,
            err_w: 0.0,
            q: 2 * q,
            frame: None,
            across: product_knots(&self.across, &joints, q)?,
        };
        let mut out = form.joined(ext, &vec![b + e; p + 1])?;
        out.err = self.err * wmax + a * m * (1.0 + 4.0 * pf * e / h);
        // the bound holds every homogeneous coordinate, the weights' included
        out.err_w = out.err;
        Ok(out)
    }

    /// One mirror step reflecting the end at `refl` (from [`Self::reflection`], `a <= refl <
    /// b`): the piece over `[refl, b]` (from a copy with `refl` at multiplicity `p`) mapped by
    /// each row's `L` and reversed; for Curvature its second row then from the C2 condition.
    /// The new end knot is `2 b - refl`.
    pub fn mirrored(&self, refl: f64, curvature: bool) -> Result<Self> {
        let b = self.end()?;
        let a = self.start()?;
        let p = self.p;
        let piece_src = if refl > a {
            self.with_knot(refl)?
        } else {
            self.clone()
        };
        let inner: Vec<f64> = self
            .knots
            .iter()
            .copied()
            .filter(|&x| x > refl && x < b)
            .collect();
        let len = inner.len() + p + 1;
        // the extension's knots after the joint: the inner knots mirrored, then the new end
        let mut knots: Vec<f64> = inner.iter().rev().map(|&x| 2.0 * b - x).collect();
        knots.extend(std::iter::repeat_n(2.0 * b - refl, p + 1));
        let mut ext = Vec::new();
        let mut err = 0.0_f64;
        for (row, src) in self.rows.iter().zip(&piece_src.rows) {
            let (Some(&pn), Some(&pn1)) = (row.last(), row.iter().rev().nth(1)) else {
                return Err(op_err());
            };
            let piece: Vec<H> = src.iter().rev().take(len).copied().collect();
            let (map, amp, round) = mirror(pn, pn1);
            // the piece read from b backwards, without the joint point; the first after it
            // on the last leg's line, so its image is exactly `2 pn - x` (L fixes pn and
            // reverses the leg): the tangent across the joint carries no rounding of L
            let mut q = Vec::new();
            for (i, x) in piece.iter().skip(1).enumerate() {
                let m = x.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
                if i == 0 {
                    q.push(lin(2.0, pn, -1.0, *x));
                    let pm = pn.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
                    err = err.max(piece_src.err + gamma(2) * (2.0 * pm + m));
                } else {
                    q.push(map(*x));
                    err = err.max(amp * piece_src.err + round * m);
                }
            }
            ext.push(q);
        }
        if curvature && p >= 2 {
            // the C2 condition across the joint on the homogeneous rows
            let h1 = b - self.before_end(0)?;
            let h2 = b - self.before_end(1)?;
            let (Some(&v1), Some(&v2)) = (knots.first(), knots.get(1)) else {
                return Err(op_err());
            };
            let (g1, g2) = (v1 - b, v2 - b);
            // the mirrored points' bound, every row's: a row's second point carries its own
            // row's errors, not those of the rows solved before it
            let mirrored = err;
            for (row, q) in self.rows.iter().zip(ext.iter_mut()) {
                let mut back = row.iter().rev();
                let (Some(&pn), Some(&pn1), Some(&pn2)) = (back.next(), back.next(), back.next())
                else {
                    return Err(op_err());
                };
                let Some(&q1) = q.first() else {
                    return Err(op_err());
                };
                // Q2 = Q1 + g2 [(g1 / h1) ((Pn - Pn1) / h1 - (Pn1 - Pn2) / h2) + (Q1 - Pn) / g1]
                let second = lin(1.0 / h1, sub(pn, pn1), -1.0 / h2, sub(pn1, pn2));
                let step = lin(g1 / h1, second, 1.0 / g1, sub(q1, pn));
                if let Some(q2) = q.get_mut(1) {
                    *q2 = lin(1.0, q1, g2, step);
                }
                // its rounding: gamma_12 of its terms' magnitudes, and q1's and the rows'
                // errors carried by the formula's coefficients
                let m = [pn, pn1, pn2, q1]
                    .iter()
                    .flatten()
                    .fold(0.0_f64, |m, c| m.max(c.abs()));
                let gain = 1.0 + g2 * (2.0 * g1 / h1 * (1.0 / h1 + 1.0 / h2) + 2.0 / g1);
                err = err.max(gain * (mirrored + self.err) + gamma(12) * gain * m);
            }
        }
        let mut out = self.joined(ext, &knots)?;
        out.err = self.err.max(err);
        // the mirror's map mixes the weight into the points: its weights bounded by `err`
        out.err_w = if self.rational { out.err } else { 0.0 };
        Ok(out)
    }
}

/// Rows of different origins mix at a point: the q + 1 rows of a span across, so the largest l1
/// distance between two origins within q + 1 consecutive rows.
fn origin_diameter(origins: &[[f64; 3]], q: usize) -> f64 {
    let mut diam = 0.0_f64;
    for (i, oi) in origins.iter().enumerate() {
        for oj in origins.iter().skip(i + 1).take(q) {
            let dist = (oi[0] - oj[0]).abs() + (oi[1] - oj[1]).abs() + (oi[2] - oj[2]).abs();
            diam = diam.max(dist);
        }
    }
    diam
}

/// The 3D bound of a construction made in a local frame: `S = sum N (H' + w O_j) / sum N w`, an
/// error of at most `err` in each local point coordinate and `err_w` in each weight moves it at
/// most `sqrt 3 err + |S - O_j| err_w`, with `|S - O_j| <= reach` (the local points' largest l1
/// size over their weight, and the origins' diameter) for every row `j` at the point; the way
/// back's rounding `gamma_2 back` in each coordinate moves it at most `sqrt 3` of that; all over
/// the least weight `wmin`.
fn frame_bound(err: f64, err_w: f64, reach: f64, back: f64, wmin: f64) -> f64 {
    ((2.0 * err + reach * err_w) * (1.0 + gamma(4)) + 2.0 * gamma(2) * back) / wmin
        * (1.0 + gamma(8))
}

/// The map of the mirror at a row's end `pn` with the point `pn1` before it: the linear map of
/// `R^4` fixing the hyperplane `n . x = 0` (`n = (w_n nu, -H_n . nu)`, `nu = w_(n-1) H_n -
/// w_n H_(n-1)`, the last leg scaled by `w_n w_(n-1)`, so the hyperplane holds `pn` and lifts
/// the Euclidean plane through its point normal to the leg) and reversing `D = pn - pn1`:
/// `x - 2 D (n . x) / (n . D)`, with `n . D = nu . nu`. A leg no longer than its rounding
/// leaves no tangent: the point reflection `2 pn - x` there.
fn mirror(pn: H, pn1: H) -> (impl Fn(H) -> H, f64, f64) {
    let (wn, w1) = (pn[3], pn1[3]);
    let nu = [
        w1 * pn[0] - wn * pn1[0],
        w1 * pn[1] - wn * pn1[1],
        w1 * pn[2] - wn * pn1[2],
    ];
    let rounding = |i: usize| {
        let (a, b) = (
            pn.get(i).copied().unwrap_or(0.0),
            pn1.get(i).copied().unwrap_or(0.0),
        );
        gamma(3) * ((w1 * a).abs() + (wn * b).abs())
    };
    let tangent = nu.iter().enumerate().any(|(i, x)| x.abs() > rounding(i));
    let nd = nu[0] * nu[0] + nu[1] * nu[1] + nu[2] * nu[2];
    let n: H = [
        wn * nu[0],
        wn * nu[1],
        wn * nu[2],
        -(pn[0] * nu[0] + pn[1] * nu[1] + pn[2] * nu[2]),
    ];
    let d = sub(pn, pn1);
    let reflect = tangent && nd > 0.0;
    // how much L can grow an error (`1 + 2 |D| |n|_1 / nd` in the largest coordinate), and its
    // rounding per unit of the point's largest coordinate: the map's own (a 4-term dot, a
    // division, a product and a difference) and that of n and nd, gamma_12 of the same gain
    let (amp, round) = if reflect {
        let dm = d.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
        let n1: f64 = n.iter().map(|c| c.abs()).sum();
        let gain = 1.0 + 2.0 * dm * n1 / nd;
        (gain, gamma(12) * gain)
    } else {
        (1.0, gamma(2) * 3.0)
    };
    let map = move |x: H| {
        if reflect {
            lin(1.0, x, -2.0 * dot4(n, x) / nd, d)
        } else {
            lin(2.0, pn, -1.0, x)
        }
    };
    (map, amp, round)
}

/// The scale below which the knot fixup merges two knots of a vector from `a` to `end` (or
/// spreads a span): the ends' scaled zero, at least `EFF_ZERO_PARAM`
/// ([`fixup_knot_vector`](crate::nurbs::nurbs_crv::fixup_knot_vector)).
pub fn merge_scale(a: f64, end: f64) -> f64 {
    EFF_ZERO_PARAM.max(scaled_zero2(&a, &end))
}

/// The surface of `out`, an extension of `net`: `None` where one of its spans is one the knot
/// fixup would merge or spread, unless `net` already carries so short a span of its own. A
/// spline keeps such breaks as it was built with them, and its extension keeps them too, on
/// its own knots (moving a knot without the control points makes another surface).
pub fn extension_surface(net: &Net, out: &Net) -> Option<BSplineSurface> {
    if knot_fixup_preserves(out.u_knots()) && knot_fixup_preserves(out.v_knots()) {
        return Some(BSplineSurface::from_gw_nurb(out));
    }
    (knots_carried(net.u_knots(), out.u_knots()) && knots_carried(net.v_knots(), out.v_knots()))
        .then(|| BSplineSurface::keeping_knots(out))
}

/// Whether the knots `out` of an extension can stand as they are: the fixup leaves them
/// ([`knot_fixup_preserves`]), or `source` has a distinct span shorter than the fixup's scale
/// and none of `out`'s is shorter than the shortest of those (a span of the source, or its
/// mirror image, each within the rounding of its two ends).
fn knots_carried(source: &[f64], out: &[f64]) -> bool {
    if knot_fixup_preserves(out) {
        return true;
    }
    let (Some((&a, &b)), Some((&first, &last))) = (
        source.first().zip(source.last()),
        out.first().zip(out.last()),
    ) else {
        return false;
    };
    let own = source
        .windows(2)
        .filter_map(|pair| match pair {
            [x, y] if y > x => Some(y - x),
            _ => None,
        })
        .fold(f64::INFINITY, f64::min);
    if own >= merge_scale(a, b) {
        return false;
    }
    let floor = own - 4.0 * f64::EPSILON * first.abs().max(last.abs());
    out.iter().all(|knot| knot.is_finite())
        && out.windows(2).all(|pair| match pair {
            [x, y] => x.to_bits() == y.to_bits() || (y > x && y - x >= floor),
            _ => false,
        })
}

/// Every distinct span must survive both knot fixup passes at the scale of the final ends.
/// The two tests use the same floating-point subtraction and scale as the fixup. Check the
/// actual result knots, including any interior spans made by the extension.
pub fn knot_fixup_preserves(knots: &[f64]) -> bool {
    let Some((&first, &last)) = knots.first().zip(knots.last()) else {
        return false;
    };
    let scale = merge_scale(first, last);
    knots.iter().all(|knot| knot.is_finite())
        && knots.windows(2).all(|pair| match pair {
            [a, b] => a.to_bits() == b.to_bits() || b - a >= scale,
            _ => false,
        })
}

/// The row's `w_(n-1) / w_n`.
fn end_ratio(row: &[H]) -> Option<f64> {
    let mut back = row.iter().rev();
    let (pn, pn1) = (back.next()?, back.next()?);
    Some(pn1[3] / pn[3])
}

/// (#2878) The distinct interior knots of `knots` with their multiplicities, for the curves
/// across cut into continuous Bezier pieces of degree `q`: refused unless clamped at both ends
/// with no interior knot past multiplicity `q`, as [`Local::has_product_form`] checks first.
fn interior_knots(knots: &[f64], q: usize) -> Result<Vec<(f64, usize)>> {
    let (Some(&lo), Some(&hi)) = (knots.first(), knots.last()) else {
        return Err(op_err());
    };
    let copies = |t: f64| knots.iter().filter(|&&x| x == t).count();
    if copies(lo) != q + 1 || copies(hi) != q + 1 {
        return Err(SolidError::invalid_input(
            OP,
            "the surface's form is not clamped across the side",
        ));
    }
    let mut out: Vec<(f64, usize)> = Vec::new();
    for &t in knots.iter().filter(|&&x| x > lo && x < hi) {
        match out.last_mut() {
            Some((x, mult)) if *x == t => *mult += 1,
            _ => out.push((t, 1)),
        }
    }
    if out.iter().any(|&(_, mult)| mult > q) {
        return Err(SolidError::invalid_input(
            OP,
            "the surface's form is not continuous across the side",
        ));
    }
    Ok(out)
}

/// (#2878) The curve of degree `q` over the clamped `knots` cut into its Bezier pieces: their
/// points in order, `q + 1` a piece, consecutive pieces sharing their joint point.
fn bezier_pieces(curve: &[H], knots: &[f64], q: usize) -> Result<Vec<H>> {
    let pw = curve
        .iter()
        .map(|x| CPoint::new(x[0], x[1], x[2], x[3]))
        .collect();
    let mut out = Vec::new();
    for (i, piece) in Curve::new(pw, q, knots.to_vec())?
        .decompose_bez()?
        .iter()
        .enumerate()
    {
        let points = piece.cpts().iter().copied().map(CPoint::to_array);
        out.extend(points.skip(usize::from(i > 0)));
    }
    Ok(out)
}

/// The extension parameter, over a last span of knot length `h`, at which the Natural continuation
/// of a rational quadratic row, in Bezier pieces `pts` ([`bezier_pieces`]), has turned with the row
/// a full turn on the last piece's conic: `Some(0)` where the row already has (to the rounding of
/// its turn); `None` where that is not proved: the conic not an ellipse, a piece of the row not one
/// arc of it turning the same way (to the rounding of the map below: a spiral, a row that only
/// meets it, a cusp), or the turn past the continuation's reach.
///
/// The affine map of the conic's plane taking the last piece's points to `(c, -s)`, `(1 / c, 0)`
/// and `(c, s)`, `c = cos a = w1 / sqrt(w0 w2)` its normalised middle weight, takes the conic to
/// the unit circle, where its turn is an angle. A piece is on that circle when its image is a
/// circle's arc: its ends on it, its middle point where their tangents meet and its normalised
/// middle weight the cosine of half the angle between its ends; its weights positive, it turns that
/// angle the short way, and the row's turn is the sum. The map is made on differences of the
/// row's points, so its rounding bound grows with their distance from the origin only linearly.
///
/// On the last piece's own parameter `t`, the normalised piece's ratio is `rho = sqrt(w2 / w0) t /
/// (1 - t)` and its angle from its middle `phi`, `tan(phi / 2) = tan(a / 2) (rho - 1) / (rho + 1)`:
/// `rho = (T cos x + sin x) / (T cos x - sin x)` with `T = tan(a / 2)`, `x = phi / 2`, which runs
/// from minus infinity (at `phi = a`, the piece's end) up to 0 over `phi` in `(a, 2 pi - a)`. The
/// continuation, `t` past 1, takes `rho` from minus infinity up to `-sqrt(w2 / w0)` (at `t`
/// infinite, never past it): it reaches the angle `a + 2 pi - turn` where that `rho` is below it.
fn row_turn(pts: &[H], h: f64) -> Option<f64> {
    let n = pts.len();
    let [a0, a1, a2] = [
        *pts.get(n.checked_sub(3)?)?,
        *pts.get(n.checked_sub(2)?)?,
        *pts.get(n.checked_sub(1)?)?,
    ];
    let euclid = |x: &H| (x[3] > 0.0).then(|| Vec3::new(x[0] / x[3], x[1] / x[3], x[2] / x[3]));
    let c = a1[3] / det::sqrt(a0[3] * a2[3]);
    // an arc of a parabola or a hyperbola, or a weight not positive: the conic never closes
    if !(c > 0.0 && c < 1.0) {
        return None;
    }
    let (half, s) = (det::acos(c), det::sqrt(1.0 - c * c));
    // the frame's own rounding: `c` from three weights, `s` from `1 - c c`
    let dc = gamma(4) * c;
    let ds = (gamma(4) + 2.0 * c * dc) / s;
    let o = euclid(&a0)?;
    let (u, v) = (euclid(&a1)? - o, euclid(&a2)? - o);
    let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
    let gram = uu * vv - uv * uv;
    // each point's coordinates from its homogeneous ones, and each difference: at most
    // `gamma_3` of the row's largest coordinate apart from the exact ones
    let size = pts.iter().filter_map(euclid).fold(0.0_f64, |m, x| {
        m.max(x.x.abs()).max(x.y.abs()).max(x.z.abs())
    });
    let d_in = gamma(3) * size;
    // each point mapped, with a bound on its distance from the exact image: the differences',
    // every dot product's (`e1`), the Cramer numerators' and the Gram determinant's (`eta`),
    // the quotients', and the frame's
    let map = |x: &H| -> Option<([f64; 2], f64)> {
        let d = euclid(x)? - o;
        let l = u.length().max(v.length()).max(d.length());
        let e1 = 4.0 * d_in * l + 3.0 * d_in * d_in + gamma(3) * l * l;
        let eta = 4.0 * l * l * e1 + 2.0 * e1 * e1 + 2.0 * gamma(3) * l * l * l * l;
        (gram > eta).then_some(())?;
        let (du, dv) = (d.dot(u), d.dot(v));
        let (a, b) = ((du * vv - dv * uv) / gram, (dv * uu - du * uv) / gram);
        let ab = eta * (1.0 + a.abs() + b.abs()) / (gram - eta) + gamma(2) * (a.abs() + b.abs());
        // on the conic's plane, to that rounding
        let off = (d - u * a - v * b).length();
        let plane = 2.0 * d_in * (1.0 + a.abs() + b.abs())
            + ab * (u.length() + v.length())
            + gamma(4) * (d.length() + a.abs() * u.length() + b.abs() * v.length());
        if !(ab < 1.0 && off <= plane) {
            return None;
        }
        let q = [c + a * (1.0 / c - c), s * (2.0 * b + a - 1.0)];
        let err = ab * ((1.0 / c - c).abs() + 3.0 * s)
            + dc * (1.0 + a.abs() * (1.0 / (c * c) + 1.0))
            + ds * (2.0 * b + a - 1.0).abs()
            + gamma(4) * (q[0].abs() + q[1].abs() + a.abs() / c);
        Some((q, err))
    };
    // `p . q` (or `p x q`) and how far it may be from the exact images' (their rounding and
    // its own)
    let err = |(p, ep): ([f64; 2], f64), (q, eq): ([f64; 2], f64)| {
        let (np, nq) = (p[0].abs() + p[1].abs(), q[0].abs() + q[1].abs());
        ep * nq + eq * np + ep * eq + gamma(4) * (np * nq + 1.0)
    };
    let dot =
        |x: ([f64; 2], f64), y: ([f64; 2], f64)| (x.0[0] * y.0[0] + x.0[1] * y.0[1], err(x, y));
    let (mut turn, mut turn_err) = (0.0, 0.0);
    for piece in pts.windows(3).step_by(2) {
        let [w0, w1, w2] = [piece.first()?[3], piece.get(1)?[3], piece.get(2)?[3]];
        let [x0, x1, x2] = [
            map(piece.first()?)?,
            map(piece.get(1)?)?,
            map(piece.get(2)?)?,
        ];
        // on the unit circle: its ends on it, its middle point where their tangents meet
        // (`x . q = 1`), its normalised middle weight the cosine of half its angle
        let (k, cos) = (w1 / det::sqrt(w0 * w2), dot(x0, x2));
        let on = [dot(x0, x0), dot(x2, x2), dot(x1, x0), dot(x1, x2)];
        let on_circle = w0 > 0.0
            && w1 > 0.0
            && w2 > 0.0
            && on.iter().all(|&(at, e)| (at - 1.0).abs() <= e)
            && (k * k - 0.5 * (1.0 + cos.0)).abs() <= gamma(16) * k * k + 0.5 * cos.1;
        on_circle.then_some(())?;
        // its weights positive, the arc the short way between its ends, the way the last
        // piece turns (a piece turning back, at a cusp, is no turn)
        let (p, q) = (x0.0, x2.0);
        let sin = (p[0] * q[1] - p[1] * q[0], err(x0, x2));
        (sin.0 > sin.1).then_some(())?;
        turn += det::atan2(sin.0, cos.0);
        turn_err += sin.1 + cos.1 + gamma(4) * std::f64::consts::PI;
    }
    let room = 2.0 * std::f64::consts::PI - turn;
    if room <= turn_err + gamma(pts.len()) * turn {
        return Some(0.0);
    }
    let x = 0.5 * (half + room);
    let (sx, cx) = det::sin_cos(x);
    let t_half = det::tan(0.5 * half);
    let rho = (t_half * cx + sx) / (t_half * cx - sx);
    let r = rho / det::sqrt(a2[3] / a0[3]);
    // at or past `t` infinite (r = -1): beyond the continuation's reach
    (r < -1.0).then_some(())?;
    Some(-h / (1.0 + r))
}

/// (#2878) The product of the curve `a` and the scalar curve `w`, both in Bezier pieces of
/// degree `q` ([`bezier_pieces`]), in Bezier pieces of degree `2 q`; `pm` is the Bernstein
/// [`product_matrix`] of `q` and `q`.
fn times(a: &[H], w: &[f64], pm: &RealMatrix, q: usize) -> Result<Vec<H>> {
    let span = a.len().saturating_sub(1);
    let (Some(0), Some(pieces)) = (span.checked_rem(q), span.checked_div(q)) else {
        return Err(op_err());
    };
    if a.is_empty() || a.len() != w.len() {
        return Err(op_err());
    }
    let mut out = Vec::new();
    for piece in 0..pieces {
        let base = piece * q;
        // a joint is the previous piece's last point
        for k in usize::from(piece > 0)..=2 * q {
            let mut c = [0.0_f64; 4];
            for i in k.saturating_sub(q)..=k.min(q) {
                let (Some(&ai), Some(&wj)) = (a.get(base + i), w.get(base + k - i)) else {
                    return Err(op_err());
                };
                c = lin(1.0, c, pm.get(k, i)? * wj, ai);
            }
            out.push(c);
        }
    }
    Ok(out)
}

/// (#2878) The knots across of [`times`]' result: the ends `2 q + 1` times, each interior
/// knot `joints` gives `2 q` times, from the clamped `knots`.
fn product_knots(knots: &[f64], joints: &[(f64, usize)], q: usize) -> Result<Vec<f64>> {
    let (Some(&lo), Some(&hi)) = (knots.first(), knots.last()) else {
        return Err(op_err());
    };
    let mut out = vec![lo; 2 * q + 1];
    for &(t, _) in joints {
        out.extend(std::iter::repeat_n(t, 2 * q));
    }
    out.extend(std::iter::repeat_n(hi, 2 * q + 1));
    Ok(out)
}

/// Whether `out` holds `net`'s points and knots over its box, bit for bit, on side `side`'s
/// direction, and `net`'s other knots.
pub fn keeps(net: &Net, out: &Net, side: BoxSide) -> Result<bool> {
    let (ka, kb, oa, ob) = if side.is_u() {
        (net.u_knots(), out.u_knots(), net.v_knots(), out.v_knots())
    } else {
        (net.v_knots(), out.v_knots(), net.u_knots(), out.u_knots())
    };
    if oa != ob {
        return Ok(false);
    }
    // the source's knots but its end's last copy, at the kept end of the result's
    let keep = ka.len().checked_sub(1).ok_or_else(op_err)?;
    let shift = kb.len().checked_sub(ka.len()).ok_or_else(op_err)?;
    let knots_kept = if side.is_high() {
        ka.iter().take(keep).eq(kb.iter().take(keep))
    } else {
        ka.iter().skip(1).eq(kb.iter().skip(shift + 1))
    };
    if !knots_kept {
        return Ok(false);
    }
    let (a, b) = (net.cpts(), out.cpts());
    let same = |x: &CPoint, y: &CPoint| x.x == y.x && x.y == y.y && x.z == y.z && x.w == y.w;
    let points_kept = if side.is_u() {
        let shift = b.len().checked_sub(a.len()).ok_or_else(op_err)?;
        let skip = if side.is_high() { 0 } else { shift };
        a.iter()
            .zip(b.iter().skip(skip))
            .all(|(ra, rb)| ra.len() == rb.len() && ra.iter().zip(rb).all(|(x, y)| same(x, y)))
    } else {
        a.iter().zip(&b).all(|(ra, rb)| {
            let shift = rb.len().saturating_sub(ra.len());
            let skip = if side.is_high() { 0 } else { shift };
            ra.iter().zip(rb.iter().skip(skip)).all(|(x, y)| same(x, y))
        })
    };
    Ok(points_kept && a.len() <= b.len())
}
pub mod measure;
