// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;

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
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};

pub const OP_CREATE: &str = "surface::procedural_blend::ProceduralBlend::create";
pub const OP_EVAL: &str = "surface::procedural_blend::ProceduralBlend::evaluate";
pub const OP_EVAL_SIMPLE: &str = "surface::procedural_blend::ProceduralBlend::evaluate_simple";
pub const OP_REPARAM: &str = "surface::procedural_blend::ProceduralBlend::reparameterize";
pub const OP_TRANSFORM: &str = "surface::procedural_blend::ProceduralBlend::transform";
pub const OP_READ: &str = "surface::procedural_blend::ProceduralBlend::read_from_db";
pub const OP_RECERTIFY: &str = "surface::procedural_blend::recertify_faces";

/// `SURF_BASE_TYPE` (`SmTypes.h`).
const SURF_BASE_TYPE: i64 = 15000;

/// `SmProceduralBlend_TYPE` (`SURF_BASE_TYPE + 41`, the fork's `SmSurfTypes.h`).
pub const PROCEDURAL_BLEND_TYPE: i64 = SURF_BASE_TYPE + 41;

/// `SM_BLEND_MAX_DEPTH`: the most definitions a blend's supports may nest (a round on a
/// round on a round).
pub const BLEND_MAX_DEPTH: u32 = 3;

/// `SM_GN_MAX_ORDER`: the highest section order of a definition.
pub const MAX_ORDER: u32 = 4;

/// `SmBlendCounts`: the work the definitions of a kernel's procedural blends did, machine
/// independent (unlike timings). Diagnostics only: no result reads them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BlendCounts {
    /// `lEvaluations`: points evaluated on a definition.
    pub evaluations: u64,
    /// `lSolves`: station solves (the spine point and the feet).
    pub solves: u64,
    /// `lNewtonSteps`: the Newton steps of those solves.
    pub newton_steps: u64,
    /// `lMostNewtonSteps`: the most one solve took.
    pub most_newton_steps: u64,
    /// `lAreaSums`: the equal area thumbweight's area sums I(w) a G^n certificate summed
    /// outside its cells (at a point of w, or over an interval of w off the cells' grid;
    /// b64eb30, smlib#109).
    pub area_sums: u64,
    /// `lAreaRoots`: the equal area thumbweights solved for (each bisects
    /// `I(w) = target(u)` on the kernel's first meeting of that order and u in an
    /// operation; fbba0e2, smlib#109).
    pub area_roots: u64,
    /// Not the fork's (#2510): evaluations a blend's net answered for its definition
    /// ([`ProceduralBlend::net_answers`]), each a B-spline evaluation.
    pub net_evaluations: u64,
}

/// The tolerance a scope asks for: NaN, zero and a negative number ask for S (0).
pub fn requested(tolerance: f64) -> f64 {
    if tolerance > 0.0 {
        tolerance
    } else {
        0.0
    }
}

/// The identity of a definition for the station memo (the fork's `m_lSerial`): a
/// definition made, copied or moved takes a new one, and two are the same only when they
/// are one allocation ([`Arc::ptr_eq`]). The memo holds one while it keeps a station, so
/// an identity is never reused while a station is kept for it.
///
/// Not upstream: it also keeps what a station reads of the definition's leader, law and
/// first seed that is the same at every station, their distinct knots, multiplicities and
/// degree ([`DefinitionIdentity::knots`], [`DefinitionIdentity::seed_knots`]): a definition
/// whose leader or law changes is made anew or renewed, which gives it a new identity, as
/// the memo's stations need. The seeds' knots are the stations' and stay with the
/// identity: moving the seeds rewrites their control points only, a definition carried to
/// other supports keeps its seeds, and a continued definition is renewed.
#[derive(Default)]
pub struct DefinitionIdentity {
    /// The leader's knots, multiplicities and degree, once read.
    leader_knots: std::sync::OnceLock<CurveKnots>,
    /// The law's, once read.
    law_knots: std::sync::OnceLock<CurveKnots>,
    /// The first seed's (the seeds share the stations' knots), once read.
    seeds: std::sync::OnceLock<CurveKnots>,
}

/// A curve's distinct knots, their multiplicities and its degree
/// ([`BSplineCurve::knots`], [`BSplineCurve::degree`]).
pub type CurveKnots = (Vec<f64>, Vec<usize>, usize);

/// Written as the identity alone, as before it kept the knots: what it keeps is read from the
/// definition, not part of it, and a definition's debug text (which tests compare) stays the
/// same whether a station has read the knots yet or not.
impl std::fmt::Debug for DefinitionIdentity {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("DefinitionIdentity")
    }
}

impl DefinitionIdentity {
    /// The knots, multiplicities and degree of the definition's leader (`law` false) or its
    /// law, read from `curve` (that curve) the first time and kept. A read that fails is not
    /// kept: the next asks again.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::knots`] and [`BSplineCurve::degree`].
    pub fn knots(&self, curve: &BSplineCurve, law: bool) -> Result<&CurveKnots> {
        Self::kept(
            curve,
            if law {
                &self.law_knots
            } else {
                &self.leader_knots
            },
        )
    }

    /// [`DefinitionIdentity::knots`] of the definition's first seed, `curve`.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::knots`] and [`BSplineCurve::degree`].
    pub fn seed_knots(&self, curve: &BSplineCurve) -> Result<&CurveKnots> {
        Self::kept(curve, &self.seeds)
    }

    fn kept<'a>(
        curve: &BSplineCurve,
        cell: &'a std::sync::OnceLock<CurveKnots>,
    ) -> Result<&'a CurveKnots> {
        if let Some(kept) = cell.get() {
            return Ok(kept);
        }
        let (knots, mult) = curve.knots(None)?;
        let deg = curve.degree()?;
        Ok(cell.get_or_init(|| (knots, mult, deg)))
    }
}

/// Whether `interval` runs from one breakpoint of `knots` to another with at least `spans`
/// spans of non-zero length between them: no part of a span at either end.
pub fn whole_spans_at_least(knots: &[f64], interval: [f64; 2], spans: usize) -> bool {
    let [t0, t1] = interval;
    let mut breaks: Vec<f64> = Vec::new();
    for &t in knots {
        if breaks.last() != Some(&t) {
            breaks.push(t);
        }
    }
    let (Some(i0), Some(i1)) = (
        breaks.iter().position(|&b| b == t0),
        breaks.iter().position(|&b| b == t1),
    ) else {
        return false;
    };
    i1.checked_sub(i0).is_some_and(|n| n >= spans)
}

/// `sm_CopyCurve`: a copy of a curve that evaluates past its ends on its end spans.
pub fn copy_curve(curve: &BSplineCurve) -> BSplineCurve {
    let mut copy = curve.copy();
    copy.set_out_of_bounds_enabled(true);
    copy
}

/// A chamfer's sizes as the database holds them (#2486): its code, then three numbers.
///
/// | code | kind | numbers |
/// |---|---|---|
/// | 0 | offsets, two distances | `d_1`, `d_2`, the wedge |
/// | 1 | offsets, a distance and an angle | the distance, the angle, the wedge |
/// | 2 | offsets, a chord | the chord, 0, the wedge |
/// | 3 | offsets, an equal setback in the local wedge at every station | `d`, 0, the wedge |
/// | 7 | offsets, two setbacks in the local wedge at every station (T-7073) | `d_1`, `d_2`, the wedge |
/// | 4 | setbacks held at every station, two distances | `d_1`, `d_2`, 0 |
/// | 5 | setbacks, a distance and an angle: reserved, refused (not defined yet) | |
/// | 6 | setbacks, a chord | the chord, 0, 0 |
///
/// Code 3's record is a chamfer of offsets `[d, d]`: that it follows the local wedge is its
/// definition's radius ([`record::RadiusRecord::EqualSetback`]), so [`chamfer_record_to_db`]
/// writes such a record as code 0 and [`chamfer_to_db`] writes the definition as 3. A chamfer
/// of setbacks (codes 4 and 6) has no ball: the row's two offsets are written 0 and it has no
/// law; its leader is the edge, extended past its ends, and its seeds the feet. A reader that
/// knows only codes 0 to 3 refuses 4 to 6. Nothing builds a chamfer of setbacks yet, so
/// reading one is refused ([`convert::chamfer_of`]).
///
/// # Errors
///
/// `InvalidInput` for an unknown code, code 5, or a chamfer of setbacks whose wedge or
/// unused size is not 0.
pub fn chamfer_record_of_db(code: i64, sizes: [f64; 3]) -> Result<ChamferRecord> {
    let [a, b, wedge] = sizes;
    let (size, kind) = match code {
        // 7: two setbacks that differ, held at every station (T-7073); its record is a chamfer
        // of offsets `[d_1, d_2]`, as code 3's
        0 | 7 => (
            ChamferSizeRecord::Distances([a, b]),
            ChamferKindRecord::Offsets,
        ),
        1 => (
            ChamferSizeRecord::DistanceAngle {
                distance: a,
                angle: b,
            },
            ChamferKindRecord::Offsets,
        ),
        2 => (ChamferSizeRecord::Chord(a), ChamferKindRecord::Offsets),
        3 => (
            ChamferSizeRecord::Distances([a; 2]),
            ChamferKindRecord::Offsets,
        ),
        4 => (
            ChamferSizeRecord::Distances([a, b]),
            ChamferKindRecord::Setbacks,
        ),
        6 if b == 0.0 => (ChamferSizeRecord::Chord(a), ChamferKindRecord::Setbacks),
        6 => {
            return Err(SolidError::invalid_input(
                OP_READ,
                "a chamfer of setbacks by a chord has one size",
            ))
        }
        5 => {
            return Err(SolidError::invalid_input(
                OP_READ,
                "a chamfer of setbacks by a distance and an angle is not defined yet",
            ))
        }
        _ => {
            return Err(SolidError::invalid_input(
                OP_READ,
                "a chamfer's sizes are two distances, a distance and an angle, or a chord",
            ))
        }
    };
    let record = ChamferRecord { size, wedge, kind };
    // (a chamfer of offsets is checked by `ChamferDefinition::new`, as before the kind)
    if record.is_setbacks() {
        record
            .validate("chamfer")
            .map_err(|e| SolidError::invalid_input(OP_READ, e.reason))?;
    }
    Ok(record)
}

/// The database's code and numbers of a chamfer's record ([`chamfer_record_of_db`]'s
/// inverse).
#[must_use]
pub fn chamfer_record_to_db(c: &ChamferRecord) -> (i64, [f64; 3]) {
    let shift = if c.is_setbacks() { 4 } else { 0 };
    match c.size {
        ChamferSizeRecord::Distances([a, b]) => (shift, [a, b, c.wedge]),
        ChamferSizeRecord::DistanceAngle { distance, angle } => {
            (1 + shift, [distance, angle, c.wedge])
        }
        ChamferSizeRecord::Chord(l) => (2 + shift, [l, 0.0, c.wedge]),
    }
}

/// The database's numbers of a chamfer's sizes ([`chamfer_of_db`]'s inverse).
#[must_use]
pub fn chamfer_to_db(c: &ChamferDefinition) -> (i64, [f64; 3]) {
    if let Some(d) = c.constant_setback() {
        return (3, [d, 0.0, c.wedge]);
    }
    if let Some([a, b]) = c.station_setbacks() {
        return (7, [a, b, c.wedge]);
    }
    match c.size {
        ChamferSize::Distances([a, b]) => (0, [a, b, c.wedge]),
        ChamferSize::DistanceAngle { distance, angle } => (1, [distance, angle, c.wedge]),
        ChamferSize::Chord(l) => (2, [l, 0.0, c.wedge]),
    }
}

pub fn new_identity() -> Arc<DefinitionIdentity> {
    Arc::new(DefinitionIdentity::default())
}

/// What proving a blend's net gave ([`ProceduralBlend::prove`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Proof {
    /// Proved within its stated bound: the distance proved.
    Proved(f64),
    /// Not within its stated bound, but within [`UNCERTIFIED_CEILING`] times it: the bound
    /// proved.
    Rebounded(f64),
    /// Not proved.
    NotProved,
}

/// How far past its stated bound a net built with "Certify geometry" off is proved before it
/// is called not proved ([`ProceduralBlend::prove`]): the construction aims its bound at a tenth
/// of the blend's tolerance, so ten times it is about the tolerance itself.
pub const UNCERTIFIED_CEILING: f64 = 10.0;

/// `d[i][j]`, zero outside.
pub fn entry(d: &[Vec<Vec3>], i: usize, j: usize) -> Vec3 {
    d.get(i)
        .and_then(|row| row.get(j))
        .copied()
        .unwrap_or(Vec3::ZERO)
}

/// Sets `d[i][j]` when it is inside.
pub fn set_entry(d: &mut [Vec<Vec3>], i: usize, j: usize, v: Vec3) {
    if let Some(slot) = d.get_mut(i).and_then(|row| row.get_mut(j)) {
        *slot = v;
    }
}

/// `smos_Pow(x, (double)n)`.
pub fn pow_index(x: f64, n: usize) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let e = n as f64;
    det::powf(x, e)
}

// Rounding in the chord's crease test (PROVEN). `u` is `UNIT` (2^-53), `γ_n` is
// `gamma(n)`, `L(v)` is `v.length()` as computed and `|v|` the exact length of the vector
// `v` as stored. Every operation of the bound's own arithmetic below is a rounded-to-nearest
// operation on finite values followed by `up` or `down` (one place outward), so its result
// encloses the exact one; `gamma_up(n)` is at least the exact `γ_n`. The error counts are
// those of the standard model, `fl(x op y) = (x op y)(1 + δ)`, `|δ| <= u`:
// - a length: three squares and two sums give the sum of squares within `γ_3`, the square
//   root halves that and adds its own `u`, so `|v| <= (1 + γ_5) L(v)` and
//   `|v| >= (1 - γ_4) L(v)` (`len_up`, `len_down`);
// - a dot product: `|fl(x . y) - x . y| <= γ_3 Σ|x_i y_i| <= γ_3 |x| |y|`;
// - a cross product: each component is two products and a difference, so
//   `|fl(x × y) - x × y| <= γ_2 sqrt(2) |x| |y|` (each component within
//   `γ_2 (|x_j y_k| + |x_k y_j|)`; the squares of those sum to at most `2 |x|^2 |y|^2`).
// Underflow: the lengths of the chord, of the rows' steps and of the normals are refused
// below `TINY` (1e-60, above 2^-200), so the absolute error of an underflowing product
// (at most 2^-1075) is far inside the margin each count keeps (`γ_{n+1}` for `γ_n`, 1.5 or
// 2 for `sqrt(2)`); the two lengths that can underflow, of `q - p` and of a cross product
// of normals, carry an explicit absolute term or margin (`segment_distance_lower`,
// `normal_turn_sine`).

/// The smallest length of a chord, a row's step or a normal the crease test bounds
/// (above 2^-200; see the rounding note above). Below it the test gives no bound and
/// the knot is listed.
const TINY: f64 = 1.0e-60;

/// `x`, moved one place up: at least the exact result of the rounded-to-nearest
/// operation that produced a finite `x`.
pub fn up(x: f64) -> f64 {
    crate::geom::certified::next_up(x)
}

/// `x`, moved one place down: at most the exact result of the rounded-to-nearest
/// operation that produced a finite `x`.
pub fn down(x: f64) -> f64 {
    -crate::geom::certified::next_up(-x)
}

/// At least the exact `γ_n`: `n u` and `1 - n u` are exact, the quotient is rounded once.
pub fn gamma_up(n: usize) -> f64 {
    up(crate::nurbs::math::gamma(n))
}

/// At least `|v|`, from `l = L(v)`: `(1 + γ_5) l`.
fn len_up(l: f64) -> f64 {
    up(l * up(1.0 + gamma_up(5)))
}

/// At most `|v|`, from `l = L(v)`: `(1 - γ_4) l`.
fn len_down(l: f64) -> f64 {
    down(l * down(1.0 - gamma_up(4)))
}

/// A lower bound on the sine of [`crate::geom::tol::ANG_TOL_DEG`]: the angle in radians
/// as computed is within `γ_3` of the exact one (the rounded `π`, the division and the
/// product), and `sin x >= x - x^3 / 6` for `x >= 0`, increasing in `x` below `sqrt(2)`.
/// PROVEN; no library sine (its rounding is not specified).
pub fn sin_turn_lower() -> f64 {
    let x = crate::geom::tol::ANG_TOL_DEG * (std::f64::consts::PI / 180.0);
    let x = down(x * down(1.0 - gamma_up(3)));
    let cube = up(up(x * x) * x);
    down(x - up(cube / 6.0))
}

/// The normals `chord × v_i` of one side of a knot's row, as computed, and a radius
/// `e` with `|n_i - ñ_i| <= e`, `ñ_i = (c_1 - c_0) × v~_i` the exact normal of the stored
/// control points (`chord = fl(c_1 - c_0)`, `v_i` a rounded difference of two of them).
/// Each component of `n_i` is two products of rounded differences and their difference,
/// four roundings on each term, so `|n_i - ñ_i| <= γ_4 sqrt(2) |C~| |V~|`; with
/// `|C~| <= |C| / (1 - u) <= (1 + γ_5) L(C) / (1 - u)` (and so for `V`),
/// `sqrt(2) (1 + γ_5)^2 / (1 - u)^2 < 1.5` gives `e = 1.5 γ_4 L(C) max L(V_i)`. PROVEN.
/// Infinite where a length is not finite or is below `TINY`.
pub fn rounded_normals(chord: Vec3, v: [Vec3; 2]) -> ([Vec3; 2], f64) {
    let [v0, v1] = v;
    let normals = [chord.cross(v0), chord.cross(v1)];
    let lc = chord.length();
    let lv = [v0.length(), v1.length()];
    if !std::iter::once(&lc)
        .chain(&lv)
        .all(|&l| l.is_finite() && l >= TINY)
    {
        return (normals, f64::INFINITY);
    }
    let [lv0, lv1] = lv;
    let e = up(up(up(1.5 * gamma_up(4)) * lc) * lv0.max(lv1));
    (normals, e)
}

/// A bound on the sine of the angle between the exact normals `ñ_a(w) = (1 - w) ã_0 +
/// w ã_1` and `ñ_b(w)` over `w` in `[0, 1]` ([`ProceduralBlend::chord_creases`]), from the
/// computed normals `a`, `b` and radii `ea`, `eb` with `|a_i - ã_i| <= ea`,
/// `|b_i - b~_i| <= eb` ([`rounded_normals`]). PROVEN:
/// - for the computed normals, `n_a(w) . n_b(w)` and `n_a(w) × n_b(w)` are quadratics in
///   `w` whose Bernstein coefficients are the three `dots` and `crosses` below, exactly;
///   each dot coefficient is computed within `γ_5 M` (`M` at least every `|a_i| |b_j|`;
///   the middle one is two dots, a sum and an exact halving), so all three above `γ_5 M`
///   make the angle `θ(w)` between `n_a(w)` and `n_b(w)` less than a quarter turn; each
///   cross coefficient is within `sqrt(2) γ_3 M` of its computed value, which `2 γ_3 M`
///   covers with the underflow of its length; and `|n_a(w)| >= D_a`, a lower bound on the
///   distance from the origin to the segment `a_0 a_1` ([`segment_distance_lower`]), so
///   `sin θ(w) <= s = T / (D_a D_b)`, `T` the largest cross coefficient's length;
/// - `|n_a(w) - ñ_a(w)| <= ea` (a convex combination of the endpoints' errors), so the
///   angle `α` between them has `sin α <= ra = ea / D_a`, and so `β`, `rb` for `b`;
/// - the exact angle is at most `θ + α + β`; with `S = s + ra + rb < 1` each of the three
///   is at most `π/2` times its sine bound (`asin x <= π x / 2` on `[0, 1]`), so their sum
///   is below a quarter turn and `sin(θ + α + β) <= sin θ + sin α + sin β <= S`.
///
/// Returns `S`. `None` where that is no bound: a dot coefficient not above its rounding,
/// a length not finite or below `TINY`, a distance bound not positive, or `S >= 1`.
pub fn normal_turn_sine(a: [Vec3; 2], ea: f64, b: [Vec3; 2], eb: f64) -> Option<f64> {
    let [a0, a1] = a;
    let [b0, b1] = b;
    let la = a0.length().max(a1.length());
    let lb = b0.length().max(b1.length());
    if ![a0, a1, b0, b1]
        .iter()
        .all(|v| v.length().is_finite() && v.length() >= TINY)
    {
        return None;
    }
    let m = up(len_up(la) * len_up(lb));
    let dots = [a0.dot(b0), 0.5 * (a0.dot(b1) + a1.dot(b0)), a1.dot(b1)];
    let dot_slack = up(gamma_up(5) * m);
    if !dots.iter().all(|&x| x > dot_slack) {
        return None;
    }
    let crosses = [
        a0.cross(b0),
        (a0.cross(b1) + a1.cross(b0)) * 0.5,
        a1.cross(b1),
    ];
    let mut top = 0.0_f64;
    for x in crosses {
        let l = x.length();
        if !l.is_finite() {
            return None;
        }
        top = top.max(len_up(l));
    }
    let top = up(top + up(up(2.0 * gamma_up(3)) * m));
    let da = segment_distance_lower(a0, a1);
    let db = segment_distance_lower(b0, b1);
    if da.is_nan() || db.is_nan() || da <= 0.0 || db <= 0.0 {
        return None;
    }
    let s = up(top / down(da * db));
    let total = up(up(s + up(ea / da)) + up(eb / db));
    (total < 1.0).then_some(total)
}

/// A lower bound on the distance from the origin to the segment from `p` to `q` (finite,
/// each at least `TINY` long; checked by [`normal_turn_sine`]). PROVEN: the distance is
/// `|p|` where the foot of the perpendicular falls before `p` (`p . (q - p) > 0`), `|q|`
/// where it falls past `q` (`q . (q - p) < 0`), and at least the line's distance
/// `|p × q| / |q - p|` always; it is also at least `|p| - |q - p|` and `|q| - |q - p|`
/// (the triangle inequality). The two sides' tests are computed as `p.q - p.p` and
/// `q.q - p.q`, each within `γ_4 (|p| |q| + |p|^2)` (so for `q`): two dots within `γ_3`
/// and a difference; a side is taken only beyond that. `|p × q|` is within
/// `sqrt(2) γ_2 |p| |q|` (1.5 covers the underflow of its length), and
/// `|q - p| <= (1 + γ_1) |fl(q - p)|`, plus 1e-150 for the underflow of a short
/// difference's length (above 2^-536, the most it can lose).
pub fn segment_distance_lower(p: Vec3, q: Vec3) -> f64 {
    let (lp, lq) = (len_down(p.length()), len_down(q.length()));
    if p == q {
        return lp;
    }
    let (pu, qu) = (len_up(p.length()), len_up(q.length()));
    let eu = up(up(len_up((q - p).length()) * up(1.0 + gamma_up(1))) + 1.0e-150);
    let pq = up(pu * qu);
    if p.dot(q) - p.dot(p) > up(gamma_up(4) * up(pq + up(pu * pu))) {
        return lp; // the foot falls before p
    }
    if q.dot(q) - p.dot(q) < -up(gamma_up(4) * up(pq + up(qu * qu))) {
        return lq; // the foot falls past q
    }
    let cross = down(len_down(p.cross(q).length()) - up(up(1.5 * gamma_up(2)) * pq));
    down(lp - eu).max(down(lq - eu)).max(down(cross / eu))
}

/// A bound of `|C(t) - R(t)|` at every parameter for two polynomial 3D curves of one degree on
/// one knot vector: the largest distance of their control points, `C - R = sum N_i (P_i - Q_i)`
/// with the basis functions nonnegative and summing to one. Each distance is formed from
/// coordinate differences, squares, a sum and a root, so within `gamma(4)` of itself. `None` for
/// curves of different degrees, knots or numbers of points, a rational or 2D curve (weights
/// other than none: the identity needs both polynomial), or a distance not finite.
pub fn shared_knot_distance(
    c: &crate::nurbs::crv_basic::Curve,
    row: &crate::nurbs::crv_basic::Curve,
) -> Option<f64> {
    use crate::nurbs::math::{gamma, NOW, NOZ};
    let polynomial =
        |x: &crate::nurbs::crv_basic::Curve| x.cpts().iter().all(|p| p.w == NOW && p.z != NOZ);
    if c.degree() != row.degree()
        || c.knots() != row.knots()
        || c.cpts().len() != row.cpts().len()
        || !polynomial(c)
        || !polynomial(row)
    {
        return None;
    }
    let mut most = 0.0_f64;
    for (a, b) in c.cpts().iter().zip(row.cpts()) {
        let (dx, dy, dz) = (a.x - b.x, a.y - b.y, a.z - b.z);
        let d = det::sqrt(dx * dx + dy * dy + dz * dz);
        if !d.is_finite() {
            return None;
        }
        most = most.max(d);
    }
    Some(most * (1.0 + gamma(4)))
}
