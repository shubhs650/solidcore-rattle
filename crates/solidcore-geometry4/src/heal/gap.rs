// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::gap` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::heal::gap::*;

use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p6::DroppedPoint;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{are_same_to_tol, eff_zero_param};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::DropVerdict;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::vertexuse as vu1;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

pub const OP: &str = "heal::gap";
pub const OP_GF: &str = "heal::gap::GapFunction";

use crate::error::heal::HealFailure;

/// `SM_XSECT_TOL_3D` (`2 * SM_ZONE_TOL_3D`): the default gap tolerance.
pub const XSECT_TOL_3D: f64 = 2.0 * 1.0e-5;

/// Largest number of samples a gap function builds (`SampleCntU * SampleCntV` after
/// the B-spline adjustment); more is [`SolidError::InvalidInput`].
pub const MAX_SAMPLES: usize = 1 << 22;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// A point whose evaluation status upstream ignores: `SM_UNDEF_DOUBLE` on failure.
pub fn point_or_undef(r: Result<Point3>) -> Result<Point3> {
    Ok(ignored(r)?.unwrap_or(Vec3::UNDEF))
}

/// The end points `GetGapEndPoints` found: the first two it set (`SM_UNDEF_DOUBLE`
/// where it set none) and how many it found (upstream fails unless two).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GapEndPoints {
    /// `rPoint1`.
    pub point1: Point3,
    /// `rPoint2`.
    pub point2: Point3,
    /// The number of end points found (`lCnt`).
    pub count: usize,
}

// ---- gap samples ----------------------------------------------------------------------

/// The classification of a gap sample's drop (`SmGapDropType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GapDropType {
    /// `SM_GD_UNKNOWN`: uninitialised.
    #[default]
    Unknown,
    /// `SM_GD_NORMAL`: the gap runs along the other geometry's normal.
    Normal,
    /// `SM_GD_BOUNDARY`: the gap runs to the nearest other-geometry boundary point.
    Boundary,
    /// `SM_GD_NO_DROP`: no drop point was found.
    NoDrop,
}

impl GapDropType {
    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::Unknown => 0,
            Self::Normal => 1,
            Self::Boundary => 2,
            Self::NoDrop => 3,
        }
    }
}

/// One sampled gap between two geometries (`SmGapSample`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GapSample {
    /// `m_eGapDropType`.
    pub drop_type: GapDropType,
    /// `m_sThisPos`.
    pub this_pos: Point3,
    /// `m_sOtherPos`.
    pub other_pos: Point3,
    /// `m_sTolPoint`.
    pub tol_point: Point3,
    /// `m_sThisParam`.
    pub this_param: Point2,
    /// `m_sOtherParam`.
    pub other_param: Point2,
    /// `m_sXSectTol3d`.
    pub xsect_tol_3d: f64,
    /// `m_bIsInTol`.
    pub is_in_tol: bool,
}

impl Default for GapSample {
    fn default() -> Self {
        Self::new(XSECT_TOL_3D)
    }
}

impl GapSample {
    /// A sample slot of a freshly sized `SmTArray<SmGapSample>` (memory set to `0`).
    pub const ZERO: Self = Self {
        drop_type: GapDropType::Unknown,
        this_pos: Vec3::new(0.0, 0.0, 0.0),
        other_pos: Vec3::new(0.0, 0.0, 0.0),
        tol_point: Vec3::new(0.0, 0.0, 0.0),
        this_param: Point2::new(0.0, 0.0),
        other_param: Point2::new(0.0, 0.0),
        xsect_tol_3d: 0.0,
        is_in_tol: false,
    };

    /// `SmGapSample(sXSectTol3d)`: uninitialised points, not in tolerance.
    #[must_use]
    pub const fn new(xsect_tol_3d: f64) -> Self {
        Self {
            drop_type: GapDropType::Unknown,
            this_pos: Vec3::UNDEF,
            other_pos: Vec3::UNDEF,
            tol_point: Vec3::UNDEF,
            this_param: Point2::UNDEF,
            other_param: Point2::UNDEF,
            xsect_tol_3d,
            is_in_tol: false,
        }
    }

    /// `GetGapDropType`.
    #[must_use]
    pub const fn drop_type(&self) -> GapDropType {
        self.drop_type
    }

    /// `GetThisPos`.
    #[must_use]
    pub const fn this_pos(&self) -> Point3 {
        self.this_pos
    }

    /// `GetOtherPos`.
    #[must_use]
    pub const fn other_pos(&self) -> Point3 {
        self.other_pos
    }

    /// `GetTolPoint`.
    #[must_use]
    pub const fn tol_point(&self) -> Point3 {
        self.tol_point
    }

    /// `GetThisParam()`.
    #[must_use]
    pub const fn this_param(&self) -> Point2 {
        self.this_param
    }

    /// `GetOtherParam()`.
    #[must_use]
    pub const fn other_param(&self) -> Point2 {
        self.other_param
    }

    /// `GetThisParam(lIndx)`: `x` for index `0`, else `y`.
    #[must_use]
    pub const fn this_param_at(&self, index: usize) -> f64 {
        if index == 0 {
            self.this_param.x
        } else {
            self.this_param.y
        }
    }

    /// `GetOtherParam(lIndx)`: `x` for index `0`, else `y`.
    #[must_use]
    pub const fn other_param_at(&self, index: usize) -> f64 {
        if index == 0 {
            self.other_param.x
        } else {
            self.other_param.y
        }
    }

    /// `GetXSectTol3d`.
    #[must_use]
    pub const fn xsect_tol_3d(&self) -> f64 {
        self.xsect_tol_3d
    }

    /// `IsInTol`.
    #[must_use]
    pub const fn is_in_tol(&self) -> bool {
        self.is_in_tol
    }

    /// `GetLength`: the distance between the end positions.
    #[must_use]
    pub fn length(&self) -> f64 {
        self.this_pos.distance(self.other_pos)
    }

    /// `GetLengthSquared`.
    #[must_use]
    pub fn length_squared(&self) -> f64 {
        self.this_pos.distance_squared(self.other_pos)
    }

    /// `SetCanonical`: sets every value and recomputes the tolerance state.
    #[allow(clippy::too_many_arguments)]
    pub fn set_canonical(
        &mut self,
        this_pos: Point3,
        this_u: f64,
        this_v: f64,
        other_pos: Point3,
        other_u: f64,
        other_v: f64,
        drop_type: GapDropType,
        xsect_tol_3d: f64,
    ) {
        self.drop_type = drop_type;
        self.this_pos = this_pos;
        self.other_pos = other_pos;
        self.this_param = Point2::new(this_u, this_v);
        self.other_param = Point2::new(other_u, other_v);
        self.xsect_tol_3d = xsect_tol_3d;
        self.is_in_tol = false;
        self.set_tol_point();
    }

    /// `SetTolPoint`: when both positions are defined, whether the gap is within the
    /// tolerance and, when not, the point at the tolerance distance from this
    /// position towards the other.
    fn set_tol_point(&mut self) {
        let defined = |p: Point3| {
            p.x != UNDEF_DOUBLE && p.y != UNDEF_DOUBLE && p.z != UNDEF_DOUBLE && p.z != NOZ
        };
        // no work - m_sThisPos or m_sOtherPos still undefined
        if !(defined(self.this_pos) && defined(self.other_pos)) {
            return;
        }

        // locals
        if self.xsect_tol_3d <= 0.0 {
            self.xsect_tol_3d = XSECT_TOL_3D;
        }
        let tol_sq = (self.xsect_tol_3d * self.xsect_tol_3d).abs();
        let gap_sq = self.this_pos.distance_squared(self.other_pos);

        // check for in/out tolerance gaps
        self.is_in_tol = gap_sq <= tol_sq + self.xsect_tol_3d * EFF_ZERO;

        // Point at the tolerance bound
        if self.is_in_tol {
            self.tol_point.set_uninitialized();
        } else {
            let param = (tol_sq / gap_sq).sqrt();
            self.tol_point = (1.0 - param) * self.this_pos + param * self.other_pos;
        }
    }
}

// ---- gap functions --------------------------------------------------------------------

/// What a gap function samples from and to (`SmGapSampleType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GapSampleType {
    /// `SM_GS_CRV_PT`.
    CrvPt,
    /// `SM_GS_CRV_CRV`.
    CrvCrv,
    /// `SM_GS_CRV_SRF`.
    CrvSrf,
    /// `SM_GS_SRF_PT`.
    SrfPt,
    /// `SM_GS_SRF_CRV`.
    SrfCrv,
    /// `SM_GS_SRF_SRF`.
    SrfSrf,
}

impl GapSampleType {
    /// True for the types sampling a curve (`SampleCntV` is always `1`).
    #[must_use]
    pub const fn is_curve(self) -> bool {
        matches!(self, Self::CrvPt | Self::CrvCrv | Self::CrvSrf)
    }
}

/// How far the samples of a gap function are computed (`m_bAreSamplesSet`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SamplesState {
    /// `FALSE`: not computed.
    NotSet,
    /// `TRUE`: all computed.
    Set,
    /// `UNSURE`: computed up to the first gap larger than the tolerance.
    UntilBigGap,
}

/// `sm_AddUniqueGetOrderedIndex`: the index of `value` in the sorted `array`, inserting
/// it in order when no entry is within `SmTol::GetEffZeroParam()` of it.
pub fn add_unique_get_ordered_index(array: &mut Vec<f64>, value: f64) -> usize {
    let tol = eff_zero_param();
    // low work - no elements
    let (Some(&first), Some(&last)) = (array.first(), array.last()) else {
        array.push(value);
        return 0;
    };

    // low Work - element equal to 1st entry
    if are_same_to_tol(value, first, tol) {
        return 0;
    }

    // low Work - element less than 1st entry
    if value < first {
        array.insert(0, value);
        return 0;
    }

    // low Work - element greater than last entry (needed for 1 entry cases)
    if value > last {
        array.push(value);
        return array.len() - 1;
    }

    // low Work - element equal to last entry
    if are_same_to_tol(value, last, tol) {
        return array.len() - 1;
    }

    // 2 or more entries with the new element inside the entry range
    for ii in 1..array.len() {
        let Some(&a) = array.get(ii) else { break };
        // when new element already exists - return its index
        if are_same_to_tol(value, a, tol) {
            return ii;
        }
        // else if new element < rArray[ii] - insert value and return index value
        if value < a {
            array.insert(ii, value);
            return ii;
        }
    }

    // should never arrive here (upstream reports a bug and returns 0)
    0
}

/// The unique knots of a `GetKnots(rUniqueKnots, NULL, NULL)` call whose status is
/// ignored (empty on failure).
pub fn unique_knots(r: Result<(Vec<f64>, Vec<usize>)>) -> Result<Vec<f64>> {
    Ok(ignored(r)?.map(|(k, _)| k).unwrap_or_default())
}

/// Whether a valid sample interval represents one parameter value.
pub fn collapsed_sample_interval(interval: &Extent1d) -> Result<bool> {
    let length = interval.length();
    if !interval.min().is_finite()
        || !interval.max().is_finite()
        || !length.is_finite()
        || length < 0.0
    {
        return Err(SolidError::invalid_input(
            OP_GF,
            "the sample interval must have finite, ordered bounds",
        ));
    }
    Ok(length <= eff_zero_param())
}

/// Knot indices for a direction wider than the parameter tolerance.
pub fn sample_knot_range(knots: &mut Vec<f64>, interval: &Extent1d) -> (usize, usize) {
    let start = add_unique_get_ordered_index(knots, interval.min());
    let end = add_unique_get_ordered_index(knots, interval.max());
    if start == end {
        // Two ends more than one tolerance apart can both be within one tolerance
        // of an interior knot. Keep every interior crease and both actual ends;
        // distinct spline knots can be closer than the parameter tolerance.
        *knots = core::iter::once(interval.min())
            .chain(
                knots
                    .iter()
                    .copied()
                    .filter(|&knot| knot > interval.min() && knot < interval.max()),
            )
            .chain(core::iter::once(interval.max()))
            .collect();
        return (0, knots.len() - 1);
    }
    (start, end)
}

/// The samples per knot interval that give at least `count - 1` samples over
/// `intervals` intervals, an even number of at least 2.
pub fn samples_per_interval(count: usize, intervals: usize) -> Result<usize> {
    let want = count
        .checked_sub(1)
        .ok_or_else(|| SolidError::invalid_input(OP_GF, "zero sample count"))?;
    // integer number of samples per interval
    let mut per = want / intervals;
    // when rounded down (fewer samples than requested)
    if per * intervals < want {
        per += 1;
    }
    // at least 2 - guarantees interior samples of each interval
    if per < 2 {
        per += 1;
    }
    // even: one sample at the interval center and one at its end
    if per % 2 != 0 {
        per += 1;
    }
    Ok(per)
}

/// Samples the selected knot spans in the requested interval's normalized coordinates.
pub fn trimmed_span_values(
    knots: &[f64],
    interval: &Extent1d,
    per: usize,
    values: &mut [f64],
) -> Result<()> {
    let mut index = 1;
    for (i, span) in knots.windows(2).enumerate() {
        // The ordered-index lookup coalesces near-equal knots. Use the caller's
        // actual ends even when that lookup returned a nearby existing knot.
        let start = if i == 0 { interval.min() } else { at(span, 0)? };
        let end = if i + 2 == knots.len() {
            interval.max()
        } else {
            at(span, 1)?
        };
        let inc = (end - start) / per as f64;
        let mut val = start + inc;
        for _ in 0..per {
            set_at(values, index, (val - interval.min()) / interval.length())?;
            index += 1;
            val += inc;
        }
    }
    // Preserve exact ends rather than the last increment's accumulated rounding.
    set_at(values, 0, 0.0)?;
    let last = values
        .last_mut()
        .ok_or_else(|| SolidError::invalid_input(OP_GF, "no span samples"))?;
    *last = 1.0;
    Ok(())
}

pub fn too_many() -> SolidError {
    SolidError::invalid_input(OP_GF, "too many gap samples")
}

pub fn at(v: &[f64], i: usize) -> Result<f64> {
    v.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(OP_GF, "sample index out of range"))
}

pub fn set_at(v: &mut [f64], i: usize, x: f64) -> Result<()> {
    *v.get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(OP_GF, "sample index out of range"))? = x;
    Ok(())
}
