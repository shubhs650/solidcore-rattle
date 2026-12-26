// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry4::curve::curve::p5::*;
pub(crate) use ::solidcore_geometry5::curve::curve::p5::*;
use crate::methods::*;

use crate::curve::curve::p2::convert_to_parameter_delta;
use crate::curve::curve::p2::unitize_tangent;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve_cache::{CurveCache, CurveCacheOptions};
use crate::curve::ellipse::Ellipse;
use crate::error::curve::{CurveFailure, FunctionGap, PropertyOption};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::a_object::{CacheId, ObjectCacheType};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_center_from_3_points, circle_coplanar_circle_intersect, line_coplanar_circle_intersect,
    line_point_distance, plane_drop_point, plane_evaluate_point, plane_point_distance,
    CircleCircle,
};
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d, SolverAlgorithm};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::are_same;
use crate::geom::vector3d::{acos, sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p2::ArcData;
use crate::nurbs::b_spline_curve::speed::SpanSpeed;
use crate::nurbs::b_spline_curve::{BSplineCurve, GapFix};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use std::sync::{Arc, Mutex, OnceLock};

/// The top box of the tree of the cache [`make_curve_cache_with_zone_tol`] returns for
/// `curve` at `zone_tol_3d`, when the curve's memo holds that build (not upstream,
/// #14453): read in place, with no cache copied. `None` when the memo is off, the curve
/// is not memoised, its memo holds another build or none, or the tree has no top node.
/// A memo hit's copy keeps every box of the tree as it is, and a fresh build of the same
/// key is the same tree (the memo's premise), so this is the box that cache's tree has.
pub fn memoized_cache_top_box(
    k: &Kernel,
    curve: &Curve,
    zone_tol_3d: Option<f64>,
) -> Option<Extent3d> {
    if k.context.proof_work().is_some() {
        return None;
    }
    let key = CurveMemoKey::of(k, curve, zone_tol_3d)?;
    curve.memo().top_box(&key)
}

/// Methods of [`CurveMemoKey`] that need more than its own crate has.
pub trait CurveMemoKeyInGeometry6: Sized {
    fn of(k: &Kernel, curve: &Curve, zone_tol_3d: Option<f64>) -> Option<Self>;
    fn of_kernel(k: &Kernel) -> Option<Self>;
    fn of_kernel_outside_boolean(k: &Kernel) -> Option<Self>;
    fn write_debug(&self, _k: &Kernel, d: &mut crate::geom::content::Digest);
}

impl CurveMemoKeyInGeometry6 for CurveMemoKey {
    /// The key of a build of `curve` under `k` with the owner zone tolerance
    /// `zone_tol_3d`, or `None` when the build must not be memoised: the memo is off,
    /// or the curve is not a pure value ([`memo_pure`]). The owner itself is not an
    /// input: the build works on its own copy of the curve, which has none, and reads
    /// the owner only through `zone_tol_3d`.
    fn of(k: &Kernel, curve: &Curve, zone_tol_3d: Option<f64>) -> Option<Self> {
        if !k.memoize_curve_caches || !memo_pure(curve) {
            return None;
        }
        Self::of_kernel(k).map(|key| Self {
            owner_zone_tol_bits: zone_tol_3d.map(f64::to_bits),
            ..key
        })
    }

    /// The kernel part of a memo key, for any memo of a build that reads `k` only
    /// through its tolerances and context scalars; `None` when the memo is off.
    fn of_kernel(k: &Kernel) -> Option<Self> {
        if !k.memoize_curve_caches {
            return None;
        }
        let c = &k.context;
        Some(Self {
            tolerances: k.tolerances,
            context_bits: [
                c.this_zone_tol_3d().to_bits(),
                c.stored_model_size_estimate().to_bits(),
                c.stored_large_small_size_ratio().to_bits(),
            ],
            context_flags: [c.doing_boolean()],
            fixes: k.fixes,
            owner_zone_tol_bits: None,
        })
    }

    /// [`Self::of_kernel`] without the Boolean flag, for a memo of work that never reads it:
    /// the edge/face gap samples ([`crate::topology::edgeuse::p3::fit_tolerance`],
    /// [`crate::topology::edgeuse::p1::calc_max_edge_face_gap`]) evaluate the edge's curve and
    /// drop its points on the face's surface, and no evaluation or drop reads
    /// `Context::doing_boolean` (only Boolean, split, trim, stitch and primitive-building
    /// steps do). So a Boolean's kernel finds the gaps its operand's check measured.
    fn of_kernel_outside_boolean(k: &Kernel) -> Option<Self> {
        Self::of_kernel(k).map(|key| Self {
            context_flags: [false],
            ..key
        })
    }

    /// Not upstream: writes every field of this key into `d` bit for bit as structured
    /// binary words (destructured exhaustively so adding a field cannot silently drop it
    /// from memo digests). Replaces formatting a multi-kilobyte `Debug` string on every
    /// memo lookup.
    fn write_debug(&self, _k: &Kernel, d: &mut crate::geom::content::Digest) {
        let Self {
            tolerances:
                crate::kernel::Tolerances {
                    zone_tol_3d,
                    xsect_tol_3d,
                    approx_tol_3d,
                    ang_tol_deg,
                    tol_gap_gain,
                    model_size_estimate,
                    large_small_size_ratio,
                },
            context_bits,
            context_flags,
            fixes,
            owner_zone_tol_bits,
        } = *self;
        d.tag(0x434D_4B31);
        d.f64(zone_tol_3d);
        d.f64(xsect_tol_3d);
        d.f64(approx_tol_3d);
        d.f64(ang_tol_deg);
        d.f64(tol_gap_gain);
        d.f64(model_size_estimate);
        d.f64(large_small_size_ratio);
        for bits in context_bits {
            d.u64(bits);
        }
        for flag in context_flags {
            d.bool(flag);
        }
        d.usize(crate::kernel::UpstreamFixes::NAMES.len());
        let flag_count = fixes.for_each_flag_word(|word| d.u64(word));
        d.usize(flag_count);
        d.bool(owner_zone_tol_bits.is_some());
        if let Some(bits) = owner_zone_tol_bits {
            d.u64(bits);
        }
    }
}

/// Whether `curve`'s cache build reads nothing but the curve's own value, so that a memo
/// of it is valid for every clone: B-spline, line, ellipse, hyperbola, parabola, Hermite
/// and conic curves, and offset, projected and composite curves made only of such
/// curves. Curves on surfaces, iso curves and curves in volumes hold a surface or volume
/// with cache state of its own (the shared surface cache slot, lazy break and offset
/// caches), so they are never memoised. The walk uses an explicit stack and gives up
/// (no memo) past [`MAX_GEOMETRY_NESTING`] levels.
fn memo_pure(curve: &Curve) -> bool {
    let mut stack: Vec<(&Curve, usize)> = vec![(curve, 0)];
    while let Some((c, depth)) = stack.pop() {
        if depth > MAX_GEOMETRY_NESTING {
            return false;
        }
        match c.kind() {
            CurveKind::BSpline(_)
            | CurveKind::Line(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Parabola(_)
            | CurveKind::Hermite(_)
            | CurveKind::Conic(_) => {}
            CurveKind::Offset(o) => stack.extend(o.base_curve().map(|b| (b, depth + 1))),
            CurveKind::Projected(p) => stack.push((p.curve(), depth + 1)),
            CurveKind::Composite(cc) => {
                stack.extend(cc.segments().iter().map(|seg| (&seg.curve, depth + 1)));
            }
            CurveKind::Iso(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::CrvInVolume(_) => {
                return false;
            }
        }
    }
    true
}

/// One memoised build: its key and the cache, without a handle.
#[derive(Debug)]
pub struct CurveMemoEntry {
    pub key: CurveMemoKey,
    pub cache: CurveCache<()>,
}

/// The memo's slots: the [`make_curve_cache`] build and, for a UV trim curve, the
/// tessellation a trimmed surface cache's tree build made of it (a different build of
/// the same curve, so it has a slot of its own).
#[derive(Debug, Default)]
pub struct CurveMemoSlots {
    pub build: Option<CurveMemoEntry>,
    pub trim: Option<(TrimTessellationKey, Arc<CurveCache<()>>)>,
}

/// The memo of a curve's [`CurveCache`] (not upstream; upstream keeps the cache in
/// `SmCacheMgr`, keyed by the curve object). It lives in the [`Curve`] value: a clone
/// shares it (same geometry, same cache), an edit through `&mut Curve` replaces it with
/// an empty one, and it is freed with the last curve that shares it. So there is at
/// most one cache per live curve value. A hit gives what a fresh build gives, so no
/// result depends on the memo, its fill order or which clone filled it. It adds no
/// auto-trait bound ([`Curve`] is `Send` and not `Sync`, as without it) and needs no
/// `unsafe`.
#[derive(Default)]
pub struct CurveMemo(pub OnceLock<Arc<Mutex<CurveMemoSlots>>>);

impl core::fmt::Debug for CurveMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the curve's observable state
        f.write_str("CurveMemo")
    }
}

impl CurveMemo {
    /// An empty memo of its own.
    pub const fn new() -> Self {
        Self(OnceLock::new())
    }

    /// A memo shared with this one (for a clone of the curve).
    pub(crate) fn share(&self) -> Self {
        let slot = Arc::clone(self.0.get_or_init(Arc::default));
        let shared = OnceLock::new();
        let _ = shared.set(slot);
        Self(shared)
    }

    /// Whether `other` shares this memo: a clone of the same curve value, with no edit
    /// of either since (an edit replaces the memo, [`Curve::kind_mut`]).
    pub(crate) fn is_shared_with(&self, other: &Self) -> bool {
        match (self.0.get(), other.0.get()) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            _ => false,
        }
    }

    /// The memoised cache for `key`, as a copy naming `handle`.
    pub fn lookup<O: Copy + PartialEq>(
        &self,
        key: &CurveMemoKey,
        handle: Option<O>,
    ) -> Option<CurveCache<O>> {
        let slot = self.0.get()?;
        let entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        entry
            .build
            .as_ref()
            .filter(|e| e.key == *key)
            .and_then(|e| e.cache.retag(handle))
    }

    /// The top box of the memoised cache's tree for `key` (not upstream, #14453), copied
    /// out without copying the cache.
    fn top_box(&self, key: &CurveMemoKey) -> Option<Extent3d> {
        let slot = self.0.get()?;
        let entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let tree = entry
            .build
            .as_ref()
            .filter(|e| e.key == *key)?
            .cache
            .tree()?;
        tree.node(tree.top_node()?).ok().map(|n| n.bbox)
    }

    pub fn store(&self, key: &CurveMemoKey, cache: CurveCache<()>) {
        let slot = self.0.get_or_init(Arc::default);
        let mut entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        entry.build = Some(CurveMemoEntry { key: *key, cache });
    }

    /// The memoised trim curve tessellation for `key`, shared (not copied).
    pub fn trim_tessellation(
        &self,
        key: &TrimTessellationKey,
    ) -> Option<Arc<CurveCache<()>>> {
        let slot = self.0.get()?;
        let entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        entry
            .trim
            .as_ref()
            .filter(|(kept, _)| kept == key)
            .map(|(_, cache)| Arc::clone(cache))
    }

    /// The memoised trim curve tessellation, whatever its key (tests).
    #[cfg(feature = "test-support")]
    pub fn trim_tessellation_for_tests(&self) -> Option<Arc<CurveCache<()>>> {
        let slot = self.0.get()?;
        let entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        entry.trim.as_ref().map(|(_, cache)| Arc::clone(cache))
    }

    /// Memoises the trim curve tessellation `cache` for `key`.
    pub fn store_trim_tessellation(
        &self,
        key: &TrimTessellationKey,
        cache: &Arc<CurveCache<()>>,
    ) {
        let slot = self.0.get_or_init(Arc::default);
        let mut entry = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        entry.trim = Some((*key, Arc::clone(cache)));
    }
}

/// The length of `interval` of the circle `e` (an ellipse whose radii agree, see
/// [`Ellipse::is_circle`]): its radius at the X axis times the angle its NURB turns
/// through. The angle is summed over the pieces of `interval` between the NURB's knots,
/// each `atan2(|a x b|, a . b)` of its end points `a`, `b` about the centre: a span of a
/// rational quadratic NURB with positive weights is an arc of less than 180 degrees, so
/// the angle has no seam or period to resolve. Each end point about the centre is the
/// span's first control point about the centre, once, plus the point about that control
/// point in difference form ([`SpanSpeed::from_first_point`]): the latter rounds to a few
/// ulps of the radius, and the rounding of the former, a few ulps of the distance from
/// the origin, moves both `a` and `b` alike, so the angle only by that times the angle
/// over the radius. `None` (the caller integrates) for an ellipse that is not a circle, a
/// radius not positive, a NURB of another degree, polynomial or with a weight not
/// positive, or an interval past the NURB's ends.
///
/// # Errors
///
/// Those of the NURB's degree, control points and knots, and of
/// [`BSplineCurve::span_speed`].
pub fn circle_length(e: &Ellipse, interval: &Extent1d) -> Result<Option<f64>> {
    let nurb = e.base();
    let radius = e.x_radius();
    let natural = nurb.natural_interval();
    if !e.is_circle()
        || radius.is_nan()
        || radius <= 0.0
        || nurb.degree()? != 2
        || !nurb.is_rational()?
        || nurb
            .control_points()?
            .iter()
            .any(|p| p.w.is_nan() || p.w <= 0.0)
        || !natural.contains_value(interval.min(), 0.0)
        || !natural.contains_value(interval.max(), 0.0)
    {
        return Ok(None);
    }
    let center = e.position().origin();
    let (knots, _) = nurb.knots(Some(interval))?;
    let mut ends = vec![interval.min()];
    ends.extend(
        knots
            .into_iter()
            .filter(|&t| t > interval.min() && t < interval.max()),
    );
    ends.push(interval.max());
    let mut angle = 0.0;
    for (&a, &b) in ends.iter().zip(ends.iter().skip(1)) {
        // (`None`: the span's control points are one point, which turns through nothing)
        let Some(span) = nurb.span_speed(&Extent1d::from_min_max(a, b))? else {
            continue;
        };
        let (Some(from), Some(to)) = (span.from_first_point(a)?, span.from_first_point(b)?) else {
            return Ok(None);
        };
        let [x, y, z] = span.first_point();
        let first = Point3::new(x, y, z) - center;
        let (from, to) = (
            first + Vec3::new(from[0], from[1], from[2]),
            first + Vec3::new(to[0], to[1], to[2]),
        );
        angle += det::atan2(from.cross(to).length(), from.dot(to));
    }
    Ok(Some(radius * angle))
}
