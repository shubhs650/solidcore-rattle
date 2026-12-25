// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p1` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::CURVE_CLASSIFICATION_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::ang_tol_rad;
use crate::geom::tol::eff_zero;
use crate::geom::tol::eff_zero_param;
use crate::geom::tol::ScaledZero;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::UNINIT_TOL;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::math::{max2, Point2, Point3, Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::math::gamma;
use crate::EntityRef;

pub const OP_CC: &str = "intersect::curve_class::p1::CurveClassification";
pub const OP_GAPS: &str = "intersect::curve_class::p1::get_cci_surface_gaps";

/// A defect ([`IntersectFailure::Defect`]) for something the kernel built that is not there,
/// keeping the status `SM_ERR_NULL_POINTER` of the `NER` it replaces (the conversion guide,
/// `docs/failure-codes-and-reproduction.md` §6 rule 2).
#[track_caller]
pub fn missing_defect(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, IntersectFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Why an edge has no vertex.
pub const EDGE_NO_VERTEX: &str = "the edge has no vertex at an end, though every edge \
     of a finished B-rep has a vertex at both ends, and classification reads finished B-reps";
/// Why a point classification of an edge or vertex class has no object.
pub const PC_NO_OBJECT: &str = "the point classification of the interval has a vertex \
     or edge class but no object, though its class is unknown whenever it has none";
/// Why a curve's evaluation to the first derivative gave fewer than two vectors.
pub const EVAL_1ST: &str = "the curve's evaluation to the first derivative returned \
     fewer than two vectors, though it returns the point and each derivative asked for";

/// The most intervals [`CurveClassification::set_size`] stores (far above anything a
/// classification reaches; upstream allocates whatever is asked for).
pub const MAX_INTERVALS: usize = 1 << 20;

/// `SM_MIN_ARRAY_SIZE` / `MIN_ARRAY_SIZE` of `SetSize`.
pub const MIN_ARRAY_SIZE: usize = 16;

// ---- enums ------------------------------------------------------------------------------

/// Where a parameter falls relative to an interval (`SmIntervalPositionType`); the
/// discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum IntervalPosition {
    /// `SM_IP_UNINIT`: not yet classified.
    #[default]
    Uninit = 0,
    /// `SM_IP_START`: on the start point.
    Start = 1,
    /// `SM_IP_INSIDE`: between the start and end points.
    Inside = 2,
    /// `SM_IP_END`: on the end point.
    End = 3,
    /// `SM_IP_OUTSIDE`: outside the interval.
    Outside = 4,
}

impl IntervalPosition {
    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }
}

/// The direction of a surface vector at a surface point relative to a face
/// (`SmCrvDirOnFaceType`); the discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum CrvDirOnFaceType {
    /// `SM_CD_UNINIT`.
    #[default]
    Uninit = 0,
    /// `SM_CD_NONE`.
    None = 1,
    /// `SM_CD_IN`: points into the face.
    In = 2,
    /// `SM_CD_ON`: tangent to a face boundary.
    On = 3,
    /// `SM_CD_OUT`: points out of the face.
    Out = 4,
    /// `SM_CD_LAMINA`: out of the surface over a lamina boundary.
    Lamina = 5,
    /// `SM_CD_SEAM`: leaves a seam side bounded by an edge use.
    Seam = 6,
    /// `SM_CD_POLE`: out of the surface over a pole marked by a vertex.
    Pole = 7,
    /// `SM_CD_POLE_NO_VERTEX`: out of the surface over a pole without a vertex.
    PoleNoVertex = 8,
    /// `SM_CD_SEAM_NO_EDGEUSE`: leaves a seam side without a bounding edge use (a 3D
    /// edge may still exist on the opposite periodic side).
    SeamNoEdgeuse = 9,
}

impl CrvDirOnFaceType {
    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }

    /// The type with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        Some(match code {
            0 => Self::Uninit,
            1 => Self::None,
            2 => Self::In,
            3 => Self::On,
            4 => Self::Out,
            5 => Self::Lamina,
            6 => Self::Seam,
            7 => Self::Pole,
            8 => Self::PoleNoVertex,
            9 => Self::SeamNoEdgeuse,
            _ => return None,
        })
    }
}

// ---- touch data -------------------------------------------------------------------------

/// How the classification curve arrives at or departs from a face boundary at one of
/// its point classifications (`SmTouchData`). Touch lists hold arrive/depart pairs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TouchData<O> {
    /// `m_pConnectedTo`: the topology the point classification connects to.
    pub connected_to: Option<O>,
    /// `m_eLoopDir`.
    pub loop_dir: CrvDirOnFaceType,
    /// `m_lLoopIndx`: the index of the loop of `connected_to`.
    pub loop_index: u64,
    /// `m_dParam`: the classification curve parameter.
    pub param: f64,
    /// `m_lPtClassifyIndx`: the index of the point classification.
    pub pt_classify_index: u64,
    /// `m_pPtClassify`: the point classification (a handle).
    pub pt_classify: Option<O>,
}

use crate::error::intersect::IntersectFailure;

/// Not upstream: how far across itself a classified curve is known (docs/booleans.md,
/// "Seams and poles"). A seam or a pole bounds no material and adds no tolerance of its
/// own: the curve meets it where the curve's own uncertainty region does.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum SourceReach {
    /// A curve as given (an edge's curve): known to its own tolerance.
    #[default]
    Own,
    /// An intersection curve of two surfaces, known to this distance: its tolerance over
    /// the sine of an enclosed lower bound of the angle between the two surfaces along it
    /// (`surface::normal_cone::intersection_reach`).
    Across(f64),
    /// An intersection curve with no proved reach: its surfaces are tangent somewhere
    /// along it, or of a kind without a bound. Across itself it may lie anywhere within
    /// the band a boundary edge would have.
    Unbounded,
    /// The seam curve of the face it is classified on (`HasSeamProblem`'s): checked
    /// against the face's edges within both tolerances, as upstream does, with no region.
    Boundary,
}

impl SourceReach {
    /// The distance across the curve within which it meets a seam or a pole: its own
    /// tolerance `own`, its proved reach where that is larger, and never more than
    /// `summed`, the band of both tolerances a boundary of material has (the seam edge
    /// that then stands for the curve holds it within that).
    #[must_use]
    pub fn contact_tolerance(self, own: f64, summed: f64) -> f64 {
        match self {
            Self::Own => own.min(summed),
            Self::Across(reach) if reach.is_finite() => reach.max(own).min(summed),
            Self::Across(_) | Self::Unbounded | Self::Boundary => summed,
        }
    }

    /// Whether a point contact is held to the curve's region ([`in_reach_region`]): every
    /// curve but the face's own seam curve.
    #[must_use]
    pub fn has_region(self) -> bool {
        self != Self::Boundary
    }
}

pub fn bad_index() -> SolidError {
    SolidError::invalid_input(OP_CC, "interval index out of range")
}

/// The result of [`get_cci_surface_gaps`].
#[derive(Debug, Clone, PartialEq)]
pub struct CciSurfaceGaps {
    /// `SM_SUCCESS` (`true`), or `SM_ERR` when a point does not drop to a surface (the
    /// outputs are then partial).
    pub success: bool,
    /// `dCurveEdgeGap`: the curve point / edge point distance.
    pub curve_edge_gap: f64,
    /// `dCurveSurfaceGap`: the largest curve point / curve surface gap.
    pub curve_surface_gap: f64,
    /// `dEdgeSurfaceGap`: the largest edge point / edge surface gap.
    pub edge_surface_gap: f64,
    /// `rUVPoints`: the UV point of each drop.
    pub uv_points: Vec<Point2>,
}

/// A checked omission must exclude the caller's entire acceptance band, not just
/// the target itself. NaN, infinity and a bound on the boundary prove no omission.
pub fn check_target_omission(lower: f64, target: f64, tolerance: f64) -> Result<()> {
    if lower.is_finite() && lower > target.abs() + tolerance {
        Ok(())
    } else {
        Err(SolidError::intersect(
            OP_GAPS,
            IntersectFailure::Defect {
                why:
                    "a bounded surface solve omitted a candidate without excluding the target band",
            },
        ))
    }
}
