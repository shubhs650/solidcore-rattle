// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p6` has in this crate, besides all that the crates below have under this name.


use std::sync::{Arc, Mutex, OnceLock};

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::solution_array::{
    Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use super::p2::TangencyType;
use super::p4::NoObject;
use super::p5::DropPointOptions;

pub const OP_CONT: &str = "surface::surface::p6::Surface::calculate_continuities";
pub const OP_SAMPLE: &str = "surface::surface::p6::DerivSurfDefinition::sample_values";
/// Maximum boundary-derivative sample count (plus one endpoint), bounding the
/// zero-filled partial arrays retained after a sampling failure. Upstream fixtures
/// use at most hundreds of samples; this allows 65,536 intervals.
pub const MAX_BOUNDARY_SAMPLES: u64 = 65_536;

/// The sine of the angle to a surface below which `SimpleCoincidenceChecker` takes a curve for
/// tangent to it at a point (about one degree; upstream's literal): a curve within tolerance
/// and tangent there runs in the surface, one at a steeper angle crosses it.
pub const COINCIDENT_TANGENT_SINE: f64 = 0.017;
pub const OP_SS: &str = "surface::surface::p6::SsGlobalSolver::solutions_identical";
pub const OP_CS_INTERSECT: &str = "surface::surface::p6::cs_intersect_local_solve";
/// The most Newton steps the solve of [`Surface::local_curve_intersect`] takes (upstream's
/// `SetMaximumIterations(20)` in `LocalCurveIntersect`). From a guess near a crossing, Newton
/// reaches its desired accuracy in a few; the rest is room for its step cuts and boundary hits.
/// Named for the callers that report it when the solve finds nothing.
pub const LOCAL_CURVE_INTERSECT_STEPS: u32 = 20;
pub const OP_SC: &str = "surface::surface::p6::sc_local_solve";

/// `SM_CONTINUITY_ANGLE` (`SM_ANG_TOL_DEG`, degrees): the default angle tolerance of
/// `SmCurve::CalculateContinuities`.
pub const CONTINUITY_ANGLE: f64 = 0.5;

/// A surface's continuity at each of its unique knots, in each direction
/// ([`Surface::calculate_continuities`] in U and in V): the arrays a surface cache
/// stores (`GetUContinuitiesArray`, `GetVContinuitiesArray`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SurfaceContinuities {
    /// The continuity across each unique U knot.
    pub u: Vec<ContinuityType>,
    /// The continuity across each unique V knot.
    pub v: Vec<ContinuityType>,
}

/// What [`base_is_closed`](super::p7::base_is_closed) answered.
pub type ClosedAnswer = (bool, Option<ContinuityType>);

/// How many answers one surface's [`ClosedMemo`] keeps (the oldest goes first).
pub const CLOSED_MEMO_ANSWERS: usize = 8;

/// The bits of a sphere span certificate's inputs: the UV span's and the 3D span's
/// Hermite data, then the tolerance (the intersector's `sphere_span_image`).
pub type SphereSpanKey = [u64; 25];

/// A sphere span certificate as its owner encodes it: this layer keeps it without reading
/// it.
pub type SphereSpanValue = [u64; 2];

/// How many certificates one surface's [`SphereSpanMemo`] keeps; past it, none is added.
const SPHERE_SPAN_MEMO_ENTRIES: usize = 4096;

/// Not upstream: the certificates of spans on a sphere (the intersector's
/// `sphere_span_image`), by their inputs' bits, each as an opaque [`SphereSpanValue`] its
/// owner encodes and decodes. A trace certifies a span when it steps (`test_span_accuracy`)
/// and again when it checks the span it kept (`span_keeps_accuracy`), and a bead's cut
/// certified about one span in five twice. The certificate reads the sphere's net and its
/// inputs alone, so it follows the rules of the surface's continuity memo: an exact copy
/// shares it, a [`Clone`] starts an empty one and an edit through `&mut` replaces it with
/// an empty one, and a hit is what certifying again gives.
#[derive(Default)]
pub struct SphereSpanMemo(OnceLock<Arc<Mutex<SphereSpans>>>);

/// The certificates one [`SphereSpanMemo`] keeps.
pub type SphereSpans = std::collections::HashMap<SphereSpanKey, SphereSpanValue>;

impl core::fmt::Debug for SphereSpanMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the surface's observable state
        f.write_str("SphereSpanMemo")
    }
}

impl SphereSpanMemo {
    /// An empty memo of its own.
    pub const fn new() -> Self {
        Self(OnceLock::new())
    }

    /// A memo shared with this one (for an exact copy of the surface).
    pub fn share(&self) -> Self {
        let slot = Arc::clone(self.0.get_or_init(Arc::default));
        let shared = OnceLock::new();
        let _ = shared.set(slot);
        Self(shared)
    }

    /// The certificate kept for `key`.
    pub fn get(&self, key: &SphereSpanKey) -> Option<SphereSpanValue> {
        let slot = self.0.get()?;
        let kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        kept.get(key).copied()
    }

    /// Keeps `image`, the certificate of `key`, while the memo has room.
    pub fn put(&self, key: SphereSpanKey, image: SphereSpanValue) {
        let slot = self.0.get_or_init(Arc::default);
        let mut kept = slot
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if kept.len() < SPHERE_SPAN_MEMO_ENTRIES {
            kept.insert(key, image);
        }
    }

    /// The certificates it keeps.
    #[cfg(feature = "test-support")]
    pub fn len(&self) -> usize {
        self.0.get().map_or(0, |slot| {
            slot.lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .len()
        })
    }
}

/// `SM_DEG2RAD`.
pub fn deg2rad(adeg: f64) -> f64 {
    adeg * (PI / 180.0)
}

/// The continuity code (`SmContinuityType` values are ordered by strength).
pub const fn code(c: ContinuityType) -> i32 {
    c as i32
}

/// The cross-derivative samples along a surface boundary curve
/// ([`DerivSurfDefinition::sample_values`]): one entry per sample.
#[derive(Debug, Clone, Default)]
pub struct DerivSampleValues {
    /// `rParams`: the boundary curve parameters.
    pub params: Vec<f64>,
    /// `rPos`: the boundary curve points.
    pub positions: Vec<Vec3>,
    /// `r1stDerivs`: the first cross derivatives.
    pub first_derivs: Vec<Vec3>,
    /// `pOpt2ndDerivs` (when asked).
    pub second_derivs: Option<Vec<Vec3>>,
    /// `pOpt3rdDerivs` (when asked).
    pub third_derivs: Option<Vec<Vec3>>,
}

/// The flags of [`DerivSurfDefinition::sample_values`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SampleOptions {
    /// `bOffToTheRight`: walking along the curve with the head along the surface
    /// normal, the cross tangents point to the right (else to the left).
    pub off_to_the_right: bool,
    /// `bStartAtBoundary` (`DirToReferenceCurve` only): the directions go from the
    /// boundary curve to the reference curve (else from the reference curve).
    pub start_at_boundary: bool,
    /// `[pOpt2ndDerivs != NULL, pOpt3rdDerivs != NULL]`: also return the second /
    /// third derivatives.
    pub want_higher: [bool; 2],
}

/// A curve/surface intersection found by [`Surface::local_curve_intersect`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveIntersection {
    /// `rUVFound`: the surface parameters.
    pub uv: Point2,
    /// `rdTFound`: the curve parameter.
    pub t: f64,
    /// `rdDeviation`: the distance between the curve and surface points.
    pub deviation: f64,
}

/// The tangent point [`Surface::classify_intersecting_range_solution`] writes to its
/// `rSolPoint` (the better end of the range).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangeTangentPoint {
    /// `m_dSolutionValue`: the deviation at the better end.
    pub solution_value: f64,
    /// `m_adParameters[0..3]`: the curve parameter and the surface `u`, `v` there.
    pub parameters: [f64; 3],
}

// ---- helpers -------------------------------------------------------------------------------

/// `rSubIvl` end for a singular parameter (`LocalCurveIntersect`): the end shared
/// with the whole domain when exactly one is, else the end on the side of `value`.
pub fn singular_end(sub_ivl: &Extent1d, all_ivl: &Extent1d, value: f64) -> f64 {
    let lo_end = are_same(sub_ivl.min(), all_ivl.min());
    let hi_end = are_same(sub_ivl.max(), all_ivl.max());
    if lo_end == hi_end {
        // Either both the same or both different (out in the middle).
        let mid = sub_ivl.mid();
        if value < mid {
            sub_ivl.min()
        } else {
            sub_ivl.max()
        }
    } else if lo_end {
        // One but not both are at the end of the whole domain.  Use that.
        sub_ivl.min()
    } else {
        sub_ivl.max()
    }
}

/// `sKnots[i]`.
pub fn knot(knots: &[f64], i: usize) -> Result<f64> {
    knots
        .get(i)
        .copied()
        .ok_or_else(|| {
            SolidError::surface(
                OP_CONT,
                SurfaceFailure::Defect {
                    why: "a sample knot index is past the knots, but the samples index only their own knots",
                },
            )
        })
}

/// `SmTArray::FindElement`: the first index of an exactly equal value.
pub fn find_element(values: &[f64], target: f64) -> Option<usize> {
    values.iter().position(|&v| v == target)
}

/// `aeConts[j]`.
pub fn cont_at(conts: [ContinuityType; 2], j: usize) -> Result<ContinuityType> {
    conts.get(j).copied().ok_or_else(|| {
        SolidError::surface(
            OP_SC,
            SurfaceFailure::Defect {
                why: "a continuity index is past the two end continuities, but it ranges over the two ends",
            },
        )
    })
}

/// Entry `i` of an evaluation result.
pub fn vec_at(v: &[Vec3], i: usize) -> Result<Vec3> {
    v.get(i).copied().ok_or_else(|| {
        SolidError::invalid_input("surface::surface::p6::evaluate", "evaluation too short")
    })
}

/// `m_adParameters[i]`.
pub fn par(p: &[f64], i: usize) -> Result<f64> {
    p.get(i).copied().ok_or_else(|| {
        SolidError::invalid_input("surface::surface::p6::parameters", "parameter index")
    })
}

/// Sample slot `i` of a three-entry gap-function array.
pub fn slot<T: Copy>(a: &[T; 3], i: usize) -> Result<T> {
    a.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input("surface::surface::p6::classify", "sample index"))
}

pub fn set_slot<T>(a: &mut [T; 3], i: usize, v: T) -> Result<()> {
    let s = a.get_mut(i).ok_or_else(|| {
        SolidError::invalid_input("surface::surface::p6::classify", "sample index")
    })?;
    *s = v;
    Ok(())
}
