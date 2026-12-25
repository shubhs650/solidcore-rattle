// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p3` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::vec_lin_comb_two_vectors;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::ObjectKind;
use crate::geom::tol::are_same;
use crate::geom::tol::SmallTopoType;
use crate::geom::vector2d::Vec2;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome,
};
use crate::surface::surface::p4::NoObject;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::ObjectHandle;

pub const OP: &str = "topology::edgeuse::p3";

// `UNSURE` of `SmBoolean`.
use crate::error::SM_UNSURE as UNSURE;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// The status of `SmVector3d::AngleBetween` of a zero-length vector, which upstream
/// checks with `SER`: `SM_ERR_INVALID_INPUT` (1007), a failing status, not a null
/// dereference.
pub fn vec_status<T>(r: Result<T>) -> Result<T> {
    r.map_err(|e| match e {
        // the vector operation's own refusal of a zero-length vector is kept as the cause
        e @ SolidError::InvalidInput { .. } => Failure::new(OP, TopologyFailure::ZeroLengthVector)
            .caused_by(e)
            .into_error(),
        // not chained: a port invariant kept as the cause would make this status, which
        // upstream answers with, a port failure (`SolidError::is_port_failure`)
        SolidError::PortInvariant { .. } => {
            SolidError::topology(OP, TopologyFailure::ZeroLengthVector)
        }
        e => e,
    })
}

// ---- unported callees -------------------------------------------------------------------

/// Not upstream (tangency-labs/solidcore#3399): the share of its fit tolerance a trim that
/// would raise its edge's tolerance is fitted again at ([`refit_raising_trim`]).
pub const REFIT_SHARE: f64 = 1e-3;

/// Not upstream (tangency-labs/solidcore#3399): the share of the first trim's raise a refit
/// trim's raise must lie within to replace it ([`refit_raising_trim`]): a trim whose fit error
/// adds less than 1% to the raise keeps its first fit.
pub const REFIT_GAIN: f64 = 0.99;

/// Not upstream: the edge tolerance above which a trim that would raise its edge is fitted
/// again in a boolean, outside a cover test ([`refit_raising_trim`]), ten times the zone
/// tolerance ([`crate::geom::tol::ZONE_TOL_3D`]): an imported part's loose edges, not the
/// kernel's own.
pub const LOOSE_EDGE: f64 = 1e-4;

/// A trim's control point: its parameters and its weight (1 for a non-rational trim).
pub type TrimPoint = ([f64; 2], f64);

/// `trim` with its control points at `moved` (parameters and weight each, in order), for
/// [`straighten_pole_ends`]. A 2D trim comes back 2D: `set_control_point` writes z = 0, so
/// its control points are given no z ([`NOZ`](crate::nurbs::math::NOZ)) again.
///
/// # Errors
///
/// Those of setting a control point or converting the curve to 2D.
pub fn with_control_points(
    trim: &BSplineCurve,
    moved: &[([f64; 2], f64)],
    rational: bool,
) -> Result<BSplineCurve> {
    use crate::nurbs::b_spline_curve::p2::ControlPointForm;
    let mut out = trim.clone();
    for (i, (p, w)) in moved.iter().enumerate() {
        let point = Point3::new(p[0], p[1], 0.0);
        if rational {
            out.set_control_point(ControlPointForm::EuclideanRational, i, point, *w)?;
        } else {
            out.set_control_point(ControlPointForm::NonRational, i, point, 1.0)?;
        }
    }
    if trim.dim() == 2 {
        out.convert_to_2d()?;
    }
    Ok(out)
}

/// The outputs of `SmSurface::DropPoint`.
#[derive(Debug, Clone, Copy)]
pub struct DropPointOut {
    /// `rbFoundAnswer`.
    pub found: bool,
    /// `rUV`.
    pub uv: Point2,
}

/// The status of a callee whose failure upstream tests (`lResult != SM_SUCCESS`):
/// `None` for any failing status, soft [`SolidError::InvalidInput`] and
/// [`SolidError::NotFound`] included (`DropCurve`, `DropAndTrimCurve` and
/// `CreateByJoining` report their bad arguments as statuses);
/// errors with no fallback (including a drop's work limit) propagate.
pub fn status<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// An `SmObject*` handle (never dereferenced) naming a face's surface or an edge's
/// curve in a drop-curve record.
pub fn handle(kind: ObjectKind, index: u32) -> ObjectHandle {
    ObjectHandle {
        kind,
        key: crate::geom::attribute::ObjectKey(u64::from(index) + 1),
    }
}

/// Maximum number of edge/face gap entries kept by [`FitGapMemo`]; oldest evicted first.
pub const FIT_GAP_MEMO_CAPACITY: usize = 8192;

/// Cached outcome of an uncached [`crate::topology::edgeuse::p1::calc_max_edge_face_gap`]
/// call inside [`fit_tolerance`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CachedFitGap {
    /// A finite (or NaN) 3D gap returned by `calc_max_edge_face_gap`.
    Measured(f64),
    /// A soft error ignored by `ignored(calc_max_edge_face_gap(...))`.
    Ignored,
}

impl CachedFitGap {
    pub const fn from_option(gap: Option<f64>) -> Self {
        match gap {
            Some(g) => Self::Measured(g),
            None => Self::Ignored,
        }
    }

    pub const fn into_option(self) -> Option<f64> {
        match self {
            Self::Measured(g) => Some(g),
            Self::Ignored => None,
        }
    }
}

/// Not upstream (#20158): content-keyed memo of [`fit_tolerance`]'s uncached
/// [`crate::topology::edgeuse::p1::calc_max_edge_face_gap`] measurements. Keyed by a
/// 128-bit [`ContentId`] over the kernel's tolerances/context/fixes, `xsect_tol`, the edge's
/// interval and curve, the face's surface evaluation geometry, and the surface's
/// `face_zone_tol_3d`. Bounded by [`FIT_GAP_MEMO_CAPACITY`] with deterministic FIFO eviction.
/// Clearing it changes no result, only speed.
#[derive(Debug, Default)]
pub struct FitGapMemo {
    gaps: std::collections::BTreeMap<ContentId, CachedFitGap>,
    order: std::collections::VecDeque<ContentId>,
    /// The largest-gap samples (edge parameter, face parameters) of
    /// [`crate::topology::edgeuse::p1::calc_max_edge_face_gap`]'s gap functions, keyed by
    /// [`gap_sample_key`]: whichever of the fit and the model check samples an edge on a face
    /// first, the other takes its sample.
    samples: std::collections::BTreeMap<ContentId, (f64, Point2)>,
    sample_order: std::collections::VecDeque<ContentId>,
}

impl FitGapMemo {
    /// Previously computed gap for `key`, if present.
    pub fn get(&self, key: ContentId) -> Option<CachedFitGap> {
        self.gaps.get(&key).copied()
    }

    /// Records `gap` for `key`, evicting the oldest entry past [`FIT_GAP_MEMO_CAPACITY`].
    pub fn insert(&mut self, key: ContentId, gap: CachedFitGap) {
        if let Some(existing) = self.gaps.get_mut(&key) {
            *existing = gap;
            return;
        }
        while self.order.len() >= FIT_GAP_MEMO_CAPACITY {
            match self.order.pop_front() {
                Some(old) => {
                    self.gaps.remove(&old);
                }
                None => break,
            }
        }
        self.order.push_back(key);
        self.gaps.insert(key, gap);
    }

    /// Number of cached gap entries (tests).
    #[cfg(any(feature = "test-support", feature = "test-support"))]
    #[must_use]
    #[allow(clippy::len_without_is_empty, reason = "a count the tests read")]
    pub fn len(&self) -> usize {
        self.gaps.len()
    }

    /// The largest-gap sample remembered for `key`, if any.
    pub fn sample(&self, key: ContentId) -> Option<(f64, Point2)> {
        self.samples.get(&key).copied()
    }

    /// Remembers the largest-gap sample `at` for `key`, evicting the oldest entry past
    /// [`FIT_GAP_MEMO_CAPACITY`].
    pub fn insert_sample(&mut self, key: ContentId, at: (f64, Point2)) {
        if let Some(existing) = self.samples.get_mut(&key) {
            *existing = at;
            return;
        }
        while self.sample_order.len() >= FIT_GAP_MEMO_CAPACITY {
            match self.sample_order.pop_front() {
                Some(old) => {
                    self.samples.remove(&old);
                }
                None => break,
            }
        }
        self.sample_order.push_back(key);
        self.samples.insert(key, at);
    }
}

/// Maximum number of drops kept by [`UvDropMemo`]; oldest evicted first.
pub const UV_DROP_MEMO_CAPACITY: usize = 8192;

/// How many steps [`brute_force`] samples its edge in: it drops `SAMPLES + 1` points.
pub const SAMPLES: u32 = 100;

// ---- GetOrCreateUVTrimCurve -------------------------------------------------------------

/// The outputs of [`get_or_create_uv_trim_curve`].
#[derive(Debug, Clone)]
pub struct UvTrimCurveFetch {
    /// The returned status: `Ok` when the curve is newly built or a well made existing
    /// one; the failing status when `CreateUVTrimCurve` failed (no curve attached) or
    /// the existing curve's record holds one (the curve is attached).
    pub status: std::result::Result<(), SolidError>,
    /// `*pdOptDistToSurf`: the new curve's `MaxDist(DropPt, 3dCurvePt)`; for an old
    /// curve the largest edge/face gap when it is cached, else `-1`.
    pub dist_to_surf: f64,
    /// `*pdOptDeviation`: the new curve's deviation; `-1` for an old curve.
    pub deviation: f64,
}

/// Not upstream (T-5017, T-5010): the share of a trim's domain under which its refit
/// ([`compact_refused_trim`]) keeps no span.
pub const COMPACT_SPAN_SHARE: f64 = 1e-3;

/// How many equal pieces of its edge's interval [`sampled_trim_gap`] samples a trim at, at
/// least.
pub const TRIM_GAP_SAMPLES: u32 = 32;

/// How many equal pieces of each knot span of the trim, and of a B-spline edge curve,
/// [`sampled_trim_gap`] samples besides: a fitted trim's distance from its curve swings once or
/// twice a span, so a few samples in each see its peaks, which even pieces of the whole
/// interval step past on a trim of many spans.
pub const TRIM_GAP_SPAN_SAMPLES: u32 = 4;

/// The most parameters [`sampled_trim_gap`] samples at (spans past it are sampled by the even
/// pieces only).
pub const TRIM_GAP_MAX_SAMPLES: usize = 4096;

/// The most Newton steps [`sampled_trim_gap`] takes toward the edge curve's point nearest each
/// sample.
pub const TRIM_GAP_STEPS: usize = 6;

/// How many pieces [`sampled_face_gap`] cuts the edge's interval into.
pub const COVER_SAMPLES: u32 = 32;

/// The fraction of the fit tolerance below which [`trim_deviation_bound`] stops tightening.
pub const TRIM_BOUND_FLOOR: f64 = 1.0e-3;

/// The position and the first two derivatives of a curve evaluation (zero-filled where
/// the evaluation returned fewer).
pub fn pv3(v: &[Vec3]) -> [Vec3; 3] {
    let at = |i: usize| v.get(i).copied().unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    [at(0), at(1), at(2)]
}

/// The optional outputs of [`evaluate_binormal`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BinormalOptions {
    /// `pOptUVVector`: also compute the surface parameter direction of the binormal
    /// ([`BinormalUv::uv_vector`]).
    pub want_uv_vector: bool,
}

/// [`evaluate_binormal`]'s result with the optional parameter direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BinormalUv {
    /// The binormal point, binormal, tangent, face use normal and surface parameters.
    pub eval: BinormalEval,
    /// `pOptUVVector`: the (not unitised) parameter direction of the binormal
    /// (`ComputeParamDirection`), when asked.
    pub uv_vector: Option<Vec2>,
}

// ---- NormalizedEvaluate -----------------------------------------------------------------

/// The outputs of [`normalized_evaluate`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NormalizedEval {
    /// `rPoint`: the UV point (`z = 0`) or the XYZ point along the edge use.
    pub point: Point3,
    /// `*pOptFirstDeriv`: the first derivative along the edge use (with
    /// `want_first_deriv`).
    pub first_deriv: Option<Vec3>,
}

/// The evaluation on the B-rep's own surfaces ([`own_surface`]), which always answer.
pub fn on_own_surfaces(r: Result<Option<NormalizedEval>>) -> Result<NormalizedEval> {
    r?.ok_or_else(|| SolidError::port_invariant(OP, "NormalizedEvaluate read no face surface"))
}
