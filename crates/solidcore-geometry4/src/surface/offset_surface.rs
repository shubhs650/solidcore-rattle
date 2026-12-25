// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_surface` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use core::f64::consts::PI;
use core::ptr;
use core::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{min3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::srf_adv::p1::{eval_pt_derivs_unbounded, UnboundedExtension};
use crate::nurbs::srf_adv::p3::ExtendContinuity;
use crate::surface::surface::p1::SurfaceBoxes;
use crate::surface::surface::p2::is_kind_of as surface_is_kind_of;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::surface::p2::OFFSET_SURFACE_TYPE;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

pub const OP: &str = "surface::offset_surface::OffsetSurface";
pub const OP_NEW: &str = "surface::offset_surface::OffsetSurface::new";
pub const OP_EVAL: &str = "surface::offset_surface::OffsetSurface::evaluate";
pub const OP_POINT: &str = "surface::offset_surface::OffsetSurface::evaluate_point";
pub const OP_EXTEND: &str = "surface::offset_surface::extend_surface";
pub const OP_STEPOFF: &str = "surface::offset_surface::find_nonsingular_stepoff";
pub const OP_EDIT: &str = "surface::offset_surface::OffsetSurface::edit";
pub const OP_INV: &str = "surface::offset_surface::OffsetSurface::step_inversion";
pub const OP_READ: &str = "surface::offset_surface::OffsetSurface::read_from_db";

/// `SM_SS_UNKNOWN`: the surface's singularities are not yet tested (the constructor
/// then asks the base surface).
pub const SS_UNKNOWN: u32 = 16;

/// `MAX_DERIVS`: the highest total derivative order an offset evaluation computes.
pub const MAX_DERIVS: usize = 3;

/// The largest depth of the pole step-off recursion of `EvaluatePlainOrSimple` (each
/// level evaluates the offset at two step-off points); past it the evaluation fails
/// with [`SolidError::InvalidInput`]. Upstream fixtures reach depth 1.
pub const MAX_STEPOFF_DEPTH: usize = 32;

/// The sides `EvaluatePlainOrSimple` evaluates the base on for an offset distance other
/// than zero, whatever sides it is asked for (upstream's; see the module notes).
pub const DEFAULT_BASE_SIDES: [Side; 2] = [Side::Left, Side::Left];

/// The size of upstream's local derivative matrices (`(2*MAX_DERIVS+1)^2`).
pub const MAT_LEN: usize = (2 * MAX_DERIVS + 1) * (2 * MAX_DERIVS + 1);

/// An `f64` with `Cell`'s `get`/`set` through `&self`, stored as its bits in an
/// [`AtomicU64`] (relaxed) so that the surface stays `Sync`: a B-rep's edge arenas,
/// which hold surfaces through their curves, are shared between a B-rep and its
/// classification snapshot through an `Arc`, and the B-rep must stay `Send`. The bits
/// round-trip exactly.
#[derive(Debug)]
pub struct F64Cell(AtomicU64);

impl F64Cell {
    pub fn new(v: f64) -> Self {
        Self(AtomicU64::new(v.to_bits()))
    }

    pub fn get(&self) -> f64 {
        f64::from_bits(self.0.load(Ordering::Relaxed))
    }

    pub fn set(&self, v: f64) {
        self.0.store(v.to_bits(), Ordering::Relaxed);
    }
}

/// The owner an owning offset gives its base (`m_pSurface->SetOwner(this)`): an
/// `SmOffsetSurface`. Rust objects have no address identity; every owning offset uses
/// this key (only the type and the face reached through it are read upstream).
pub const BASE_OWNER: ObjectRef = ObjectRef {
    type_code: OFFSET_SURFACE_TYPE,
    key: ObjectKey(0),
};

/// `SmBoolean` from `bool`.
pub const fn sm_bool(b: bool) -> i32 {
    if b {
        1
    } else {
        0
    }
}

/// `D[i][j]` of an evaluation matrix.
pub fn at(m: &[Vec<Vec3>], i: usize, j: usize) -> Result<Vec3> {
    m.get(i)
        .and_then(|r| r.get(j))
        .copied()
        .ok_or_else(|| SolidError::invalid_input(OP_EVAL, "evaluation matrix too small"))
}

/// `aDerivatives[idx] = v`; past the end of the caller's array is undefined upstream.
pub fn put(out: &mut [Vec3], idx: usize, v: Vec3) -> Result<()> {
    let slot = out.get_mut(idx).ok_or_else(|| {
        SolidError::invalid_input(
            OP_EVAL,
            "upstream writes past the end of the derivative array (bOnlyUpperHalf with unequal u and v orders)",
        )
    })?;
    *slot = v;
    Ok(())
}

/// `aDerivatives[idx]`.
pub fn get(out: &[Vec3], idx: usize) -> Result<Vec3> {
    out.get(idx).copied().ok_or_else(|| {
        SolidError::invalid_input(
            OP_EVAL,
            "upstream reads past the end of the derivative array",
        )
    })
}

/// `lHighestOffsetDeriv`: the highest total order an evaluation asks for (`None` on
/// overflow, which upstream wraps).
pub fn highest_offset_deriv(hu: usize, hv: usize, only_upper_half: bool) -> Option<usize> {
    if only_upper_half {
        Some(if hu > hv { hu } else { hv })
    } else {
        hu.checked_add(hv)
    }
}

/// Maximum wrapper depth accepted by offset construction and restoration.
///
/// Bounds recursive domain queries, edits, cloning and destruction on wasm32. The
/// crate-wide [`MAX_GEOMETRY_NESTING`], counted across curves, surfaces and volumes;
/// equal to the database reader's bound
/// ([`MAX_READ_NESTING`](crate::topology::database_io::MAX_READ_NESTING)).
pub const MAX_SURFACE_NESTING: usize = MAX_GEOMETRY_NESTING;

/// An ASCII `SmBoolean`: `0` when the extraction fails.
pub fn ascii_bool(db: &mut DatabaseReader) -> i32 {
    let v = db
        .in_stream_mut()
        .and_then(InputStream::extract_int)
        .unwrap_or(0);
    db.go_to_next_line();
    v
}

/// A surface type header (`ReadType`).
pub fn read_surface_type(db: &mut DatabaseReader) -> Result<i64> {
    db.read_type(false)?
        .type_code
        .ok_or_else(|| SolidError::invalid_input(OP_READ, "surface type not read"))
}

/// `smos_Min(a, b)`: `a < b ? a : b`.
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Max(a, b)`: `a > b ? a : b`.
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `a > b` (false for a `NaN` operand), as the fork's `!(a > b)` tests read it.
pub fn gt(a: f64, b: f64) -> bool {
    a.partial_cmp(&b) == Some(core::cmp::Ordering::Greater)
}

/// `a <= b` (false for a `NaN` operand).
pub fn le(a: f64, b: f64) -> bool {
    matches!(
        a.partial_cmp(&b),
        Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
    )
}

/// A control point and its weight (the fork's `sm_CPt`).
#[derive(Debug, Clone, Copy)]
pub struct WeightedPoint {
    pub p: Point3,
    pub w: f64,
}

/// `x` turned by `t` (radians) about the line through `o` along unit `a` (the fork's
/// `sm_TurnAbout`).
pub fn turn_about(x: Point3, o: Point3, a: Vec3, t: f64) -> Point3 {
    let v = x - o;
    o + v * det::cos(t) + a.cross(v) * det::sin(t) + a * (a.dot(v) * (1.0 - det::cos(t)))
}

/// The control points of `n` spans of `angle` (a quarter turn at most) carrying on, about
/// the line through `o` along unit `a`, the circle that ends at `e`: middle, end, middle,
/// end, ... (the fork's `sm_ArcSpans`; the rational quadratic arc, its middle point where
/// the end tangents meet at weight `cos(angle / 2)` times the end's).
pub fn arc_spans(
    e: WeightedPoint,
    o: Point3,
    a: Vec3,
    n: usize,
    angle: f64,
) -> Vec<WeightedPoint> {
    let c = det::cos(0.5 * angle);
    let foot = o + a * a.dot(e.p - o);
    let mut out = Vec::new();
    for k in 1..=n {
        let mid = turn_about(e.p, o, a, (k as f64 - 0.5) * angle);
        out.push(WeightedPoint {
            p: foot + (mid - foot) * (1.0 / c),
            w: e.w * c,
        });
        out.push(WeightedPoint {
            p: turn_about(e.p, o, a, k as f64 * angle),
            w: e.w,
        });
    }
    out
}

/// The radial part of `x` about the line through `o` along unit `z` (the fork's
/// `sm_Radial`).
pub fn radial(x: Point3, o: Point3, z: Vec3) -> Vec3 {
    let v = x - o;
    v - z * z.dot(v)
}

/// How a cylinder's, cone's, sphere's or torus's NURB is carried on round its axis (the
/// fork's `sm_RotTurn`, tangency-labs/smlib@b298cc2).
#[derive(Debug, Clone, Copy, Default)]
pub struct RotTurn {
    /// The NURB direction round the axis: 0 = u, 1 = v.
    pub rot: usize,
    /// Each extension span's angle, radians: a quarter turn at most.
    pub angle: f64,
    /// Each extension span's parameter length (the base domain's per radian).
    pub span: f64,
    /// The spans on either side that close the turn.
    pub close: usize,
    /// The closed turn's parameters: `close` spans past either end of the base.
    pub lo: f64,
    /// See [`RotTurn::lo`].
    pub hi: f64,
    /// The base domain's parameters round the axis, from which the extension's spans count.
    pub min: f64,
    /// See [`RotTurn::min`].
    pub max: f64,
}

impl RotTurn {
    /// Whether the extension that reaches `lo` and `hi` round the axis, in whole spans
    /// ([`as_itself_spans`]) from the base's ends, reaches round the turn: as many spans as
    /// close it on both sides together, an extension as wide as the turn or wider. Counted
    /// on the spans themselves, not on `lo` and `hi`: a partial turn's spans past one end
    /// overshoot it, and spans that together go round the turn would otherwise build an
    /// extension that covers part of it twice (an 80 deg arc asked for 180 deg: 430 deg).
    pub fn closed_by(&self, lo: f64, hi: f64) -> bool {
        let below = spans_past(self.span, self.min, lo, -1.0);
        let above = spans_past(self.span, self.max, hi, 1.0);
        below.saturating_add(above) >= self.close.saturating_mul(2)
    }
}

/// How the generator of a surface [`extend_as_itself`] continues is carried on.
#[derive(Debug, Clone, Copy)]
pub enum Generator {
    /// A cone's or cylinder's: a line.
    Line,
    /// A sphere's: a circle about the axis's origin.
    Sphere,
    /// A torus's: a circle about the tube's centre, `major` from the axis.
    Torus {
        /// The torus's major radius.
        major: f64,
    },
    /// A surface of revolution's whose generator is an arc of one circle
    /// ([`generator_is_circle`], the fork's tangency-labs/smlib@43fd6b6): about `centre`,
    /// the arc `angle` radians.
    Circle {
        /// The circle's centre, in the first column's meridian plane.
        centre: Point3,
        /// The arc's angle, radians.
        angle: f64,
    },
}

/// The defect of [`revolution_of`] on a surface that is not one it reads: every caller asks
/// it only of a surface that continues as itself ([`OffsetSurface::continues_as_itself`]
/// or [`extends_as_itself`]), each of which it reads.
pub const fn not_as_itself() -> SurfaceFailure {
    SurfaceFailure::Defect {
        why: "the surface is not a cylinder, cone, sphere or torus, nor a surface of revolution whose generator is a circle, though every caller checked it continues as itself, which only those do",
    }
}

/// One parameter direction of [`closed_turn`]: its interval, and whether it wraps there.
pub type ClosedDirection = (Extent1d, bool);

/// One NURB direction of [`extend_as_itself`]: its degree, distinct knots and their
/// multiplicities.
pub struct AsItselfDir {
    pub deg: usize,
    pub knots: Vec<f64>,
    pub mults: Vec<usize>,
}

impl AsItselfDir {
    /// The first knot (`NaN` for none; [`extend_as_itself`] checks there are two).
    pub fn front(&self) -> f64 {
        self.knots.first().copied().unwrap_or(f64::NAN)
    }

    /// The last knot (`NaN` for none).
    pub fn back(&self) -> f64 {
        self.knots.last().copied().unwrap_or(f64::NAN)
    }

    /// The knot `i` (`NaN` past the end).
    pub fn at(&self, i: usize) -> f64 {
        self.knots.get(i).copied().unwrap_or(f64::NAN)
    }

    /// The knots appended at one end, outward: the end becomes a knot of the degree's
    /// multiplicity, each new span ends at one, the last at one more (the fork's `Join`).
    pub fn join(&mut self, high: bool, new: &[f64]) {
        if new.is_empty() {
            return;
        }
        let deg = self.deg;
        if high {
            if let Some(m) = self.mults.last_mut() {
                *m = deg;
            }
            for &t in new {
                self.knots.push(t);
                self.mults.push(deg);
            }
            if let Some(m) = self.mults.last_mut() {
                *m = deg + 1;
            }
        } else {
            if let Some(m) = self.mults.first_mut() {
                *m = deg;
            }
            for &t in new {
                self.knots.insert(0, t);
                self.mults.insert(0, deg);
            }
            if let Some(m) = self.mults.first_mut() {
                *m = deg + 1;
            }
        }
    }
}

/// The most spans [`extend_as_itself`] adds at one end of a direction (the fork's bound).
const AS_ITSELF_MAX_SPANS: usize = 4096;

/// The spans of parameter length `span` from parameter `from` to past `goal` (outward,
/// `sign`), their knots appended to `knots`: at least one where the goal lies past `from`
/// (the fork's `Spans`).
pub fn as_itself_spans(span: f64, from: f64, goal: f64, sign: f64, knots: &mut Vec<f64>) -> Result<()> {
    if !gt(span, 0.0) {
        return Err(SolidError::surface(
            OP_EXTEND,
            SurfaceFailure::ExtensionSpanNotPositive,
        ));
    }
    let n = spans_past(span, from, goal, sign);
    if n > AS_ITSELF_MAX_SPANS {
        return Err(SolidError::surface(
            OP_EXTEND,
            SurfaceFailure::ExtensionSpansPastBound,
        ));
    }
    for k in 1..=n {
        knots.push(from + sign * (k as f64 * span));
    }
    Ok(())
}

/// How many spans of parameter length `span` [`as_itself_spans`] takes from `from` to past
/// `goal` (outward, `sign`): `(ULONG)ceil(...)`, saturating (none for a goal that is not
/// past `from`, `usize::MAX` far out, so a reach past the bound fails there).
fn spans_past(span: f64, from: f64, goal: f64, sign: f64) -> usize {
    ((goal - from) * sign / span).ceil() as usize
}

/// The point `i` of row `r` of the net `g` (`SM_ERR` past its end; never reached).
pub fn net_at(g: &[Vec<WeightedPoint>], r: usize, i: usize) -> Result<WeightedPoint> {
    g.get(r).and_then(|row| row.get(i)).copied().ok_or_else(|| {
        SolidError::surface(
            OP_EXTEND,
            SurfaceFailure::Defect {
                why: "a net point past the end of the net was asked for, though every row and column read is below the counts the net was checked or grown to",
            },
        )
    })
}

/// Not the fork's: the angle (radians) from `end` along its generator circle (about
/// `centre`, turning about unit `axis` outward) to where the circle first meets the
/// revolution's axis (through `o` along unit `z`), the meridian half-plane being the one
/// unit `m` (radial, square to `z`) points into: `None` where it never does (a torus's
/// tube clear of the axis), `0` for an end on the axis already. The circle's distance into
/// the half-plane `s(t) = A + B cos t + C sin t` is zero at `t = phi +- acos(-A / R)`.
pub fn angle_to_axis(end: Point3, centre: Point3, axis: Vec3, o: Point3, m: Vec3) -> Option<f64> {
    let e0 = end - centre;
    let a = (centre - o).dot(m);
    let b = e0.dot(m);
    let c = axis.cross(e0).dot(m);
    if !gt(a + b, 0.0) {
        return Some(0.0);
    }
    let r = (b * b + c * c).sqrt();
    // a touch (`-A / R` at -1, a double root) is no crossing: the circle stays on its side
    if !gt(r, 0.0) || -a / r <= -1.0 || -a / r > 1.0 {
        return None;
    }
    let phi = det::atan2(c, b);
    let alpha = det::acos(-a / r);
    let turn = 2.0 * PI;
    let first = (phi + alpha)
        .rem_euclid(turn)
        .min((phi - alpha).rem_euclid(turn));
    Some(first)
}

/// Not the fork's: where the extension of a circular generator stops, `t` (radians,
/// [`angle_to_axis`]) from its end: the quarter-turn spans that end short of the axis,
/// then one span to the axis itself; the spans' count and the stop's angle (`0`, no span,
/// for an axis within a hair of the end).
pub fn axis_stop(t: f64) -> (usize, f64) {
    let n = (t / (0.5 * PI) - 1.0e-9).ceil();
    if n >= 1.0 {
        (n as usize, t)
    } else {
        (0, 0.0)
    }
}

/// The limit of the base's unit normal at a verified order-1 pole ([`order_one_pole_limit`]),
/// with what the offset's derivatives there are made from.
pub struct PoleLimit {
    /// The limit unit normal `s N1 / |N1|`, `N1` the first-order cross limit.
    pub n: Vec3,
    /// `|N1|`.
    pub n1_len: f64,
    /// The inward parameter sign: +1 at the boundary's minimum, -1 at its maximum.
    pub s: f64,
    /// Whether u is the collapsed direction (the pole a boundary of constant v).
    pub u_degen: bool,
    /// The normal's derivative along the collapsed boundary, `s P(N1_t) / |N1|`: zero only where
    /// the normal is constant along it, computed, not assumed.
    pub collapsed_dn: Vec3,
    /// The base's derivatives there, to third order (upper half).
    pub m3: Vec<Vec<Vec3>>,
    /// Whether main's gate took the limit ([`order_one_pole_limit`]: a boundary the net does
    /// not prove one point), so the evaluation uses it only as main did.
    pub main_gate: bool,
}

impl PoleLimit {
    /// The limit direction `s O_uv` of the offset's derivative along the collapsed boundary,
    /// from the base's derivatives `m4` there to fourth order (upper half): the offset's
    /// derivative along the pole is `t O_uv + O(t^2)` at the parameter `t` inward of it (sign
    /// `s`), `O_uv = B_uv + d N_uv`. Where u collapses, the normal near the pole is
    /// `n(u) + t n_v(u) + O(t^2)` ([`Self::regular_dn`]: `n_v = (s / 2) P(N2) / |N1|`, `P` the
    /// part square to `n`, `N1 = B_uv x B_v`, `N2 = B_uvv x B_v + 2 B_uv x B_vv`), so `N_uv =
    /// d n_v / du`: `(s / 2) (P(N2_u) - n' (n . N2) - n (n' . N2)) / |N1| - n_v s (n . N1_u) /
    /// |N1|`, `n'` the normal's derivative along the boundary ([`PoleLimit::collapsed_dn`],
    /// #28777 review), with `N1_u = B_uuv x B_v`
    /// and `N2_u = B_uuvv x B_v + 2 B_uuv x B_vv + B_uv x B_uvv`. Where v collapses, the same with
    /// the roles swapped: `N1 = B_u x B_uv`, `N2 = B_u x B_uuv + 2 B_uu x B_uv`,
    /// `N1_v = B_u x B_uvv`, `N2_v = B_u x B_uuvv + B_uuv x B_uv + 2 B_uu x B_uvv`.
    ///
    /// # Errors
    ///
    /// A derivative missing from `m4` or `self.m3`.
    pub fn collapsed_direction(&self, m4: &[Vec<Vec3>], d: f64) -> Result<Vec3> {
        let buv = at(m4, 1, 1)?;
        let buuvv = at(m4, 2, 2)?;
        let (regular, n1_t, n2_t) = if self.u_degen {
            let bv = at(m4, 0, 1)?;
            let bvv = at(m4, 0, 2)?;
            let buuv = at(m4, 2, 1)?;
            let buvv = at(m4, 1, 2)?;
            (
                bv,
                buuv.cross(bv),
                buuvv.cross(bv) + 2.0 * buuv.cross(bvv) + buv.cross(buvv),
            )
        } else {
            let bu = at(m4, 1, 0)?;
            let buu = at(m4, 2, 0)?;
            let buuv = at(m4, 2, 1)?;
            let buvv = at(m4, 1, 2)?;
            (
                bu,
                bu.cross(buvv),
                bu.cross(buuvv) + buuv.cross(buv) + 2.0 * buu.cross(buvv),
            )
        };
        let dn = self.regular_dn(regular)?;
        let (n, dn_t) = (self.n, self.collapsed_dn);
        let n2 = self.second_cross(regular)?;
        let p_n2_t = n2_t - n.dot(n2_t) * n - dn_t * n.dot(n2) - n * dn_t.dot(n2);
        let n_uv =
            (0.5 * self.s) * p_n2_t / self.n1_len - dn * (self.s * n.dot(n1_t) / self.n1_len);
        Ok(self.s * (buv + d * n_uv))
    }

    /// The limit normal's derivative across the collapsed boundary, the regular direction,
    /// from its tangent `regular` there (`bv` where u collapses, `bu` where v does): the
    /// second-order term of the cross limit, its part square to the normal.
    ///
    /// # Errors
    ///
    /// Those of reading the derivatives.
    pub fn regular_dn(&self, regular: Vec3) -> Result<Vec3> {
        let n2 = self.second_cross(regular)?;
        Ok((0.5 * self.s) * (n2 - self.n.dot(n2) * self.n) / self.n1_len)
    }

    /// The second-order term `N2` of the cross limit, from the tangent `regular` across the
    /// boundary: `B_uvv x B_v + 2 B_uv x B_vv` where u collapses, `B_u x B_uuv + 2 B_uu x
    /// B_uv` where v does.
    ///
    /// # Errors
    ///
    /// Those of reading the derivatives.
    fn second_cross(&self, regular: Vec3) -> Result<Vec3> {
        Ok(if self.u_degen {
            let bvv = at(&self.m3, 0, 2)?;
            let buvv = at(&self.m3, 1, 2)?;
            let buv = at(&self.m3, 1, 1)?;
            buvv.cross(regular) + 2.0 * buv.cross(bvv)
        } else {
            let buu = at(&self.m3, 2, 0)?;
            let buuv = at(&self.m3, 2, 1)?;
            let buv = at(&self.m3, 1, 1)?;
            regular.cross(buuv) + 2.0 * buu.cross(buv)
        })
    }
}

/// Main's test of a plain evaluation at a pole its gate passed ([`PoleLimit::main_gate`]): the
/// offset's tangent across the boundary, `regular + d n_across`, is no shorter than `tol` (where
/// a derivative is asked for), and
/// where the derivative along the boundary is asked for, `B_uv` is not zero and its inward
/// direction with that tangent keeps the limit normal's side; otherwise main stepped off.
pub fn main_gate_plain_ok(
    pole: &PoleLimit,
    [bu, bv]: [Vec3; 2],
    [hu, hv]: [usize; 2],
    d: f64,
    tol: f64,
) -> bool {
    let Ok(buv) = at(&pole.m3, 1, 1) else {
        return false;
    };
    let regular = if pole.u_degen { bv } else { bu };
    let Ok(dn) = pole.regular_dn(regular) else {
        return false;
    };
    let across = regular + d * dn;
    let sbuv = pole.s * buv;
    let (wants_along, side) = if pole.u_degen {
        (hu >= 1, sbuv.cross(across).dot(pole.n))
    } else {
        (hv >= 1, across.cross(sbuv).dot(pole.n))
    };
    (hu + hv == 0 || across.length() >= tol)
        && (!wants_along || (buv.length() > EFF_ZERO && side > 0.0))
}

impl PoleLimit {
    /// The limit at a collapsed boundary whose base derivatives there are `m3` (to third order,
    /// upper half) and `[bu, bv]`, u collapsing where `u_degen`, `s` the inward parameter sign:
    /// `None` where the first-order cross limit `N1` vanishes (a pole of higher order).
    ///
    /// # Errors
    ///
    /// A derivative missing from `m3`.
    pub fn of(m3: Vec<Vec<Vec3>>, [bu, bv]: [Vec3; 2], u_degen: bool, s: f64) -> Result<Option<Self>> {
        let buv = at(&m3, 1, 1)?;
        let n1 = if u_degen {
            buv.cross(bv)
        } else {
            bu.cross(buv)
        };
        let n1_len = n1.length();
        if !(n1_len > 0.0 && n1_len.is_finite()) {
            return Ok(None);
        }
        let n = (s * n1) / n1_len;
        // (#28777 review) the limit normal's derivative along the boundary, exact: `n = s N1 /
        // |N1|` there, so `n_t = s P(N1_t) / |N1|` (`P` the part square to `n`), with `N1_u =
        // B_uuv x B_v` where u collapses (`B_uv x B_uv` vanishes) and `N1_v = B_u x B_uvv` where v
        // does. It vanishes where the normal is constant along the boundary, and is never
        // assumed to
        let n1_t = if u_degen {
            at(&m3, 2, 1)?.cross(bv)
        } else {
            bu.cross(at(&m3, 1, 2)?)
        };
        let collapsed_dn = s * (n1_t - n.dot(n1_t) * n) / n1_len;
        Ok(Some(Self {
            n,
            n1_len,
            s,
            u_degen,
            collapsed_dn,
            m3,
            main_gate: false,
        }))
    }
}
