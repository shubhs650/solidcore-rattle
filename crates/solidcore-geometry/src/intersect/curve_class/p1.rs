// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curve classification, part 1: the interval and classification containers, their
//! accessors and storage management, the touch-list helpers, and the static helpers
//! that tighten classification-curve / edge intersections onto surf/surf/surf points.
//!
//! Upstream: `source/SMLib/src/SmCurveClass.cpp`, `source/SMLib/inc/SmCurveClass.h`;
//! the `SmCurveClassification` / `SmCurveInterval` overloads of `SmTol` in
//! `source/SMLib/src/SmTol.cpp`.
//!
//! | Rust                                                   | Upstream                                         |
//! |--------------------------------------------------------|--------------------------------------------------|
//! | [`IntervalPosition`]                                   | `SmIntervalPositionType`                         |
//! | [`CrvDirOnFaceType`]                                   | `SmCrvDirOnFaceType`                             |
//! | [`TouchData`]                                          | `SmTouchData`                                    |
//! | [`get_connected_touches`]                              | `SmTouchData::GetConnectedTouches`               |
//! | [`remove_non_crossings`]                               | `SmTouchData::RemoveNonCrossings`                |
//! | [`get_winding_count`]                                  | `SmTouchData::GetWindingCount`                   |
//! | [`CurveInterval`]                                      | `SmCurveInterval`                                |
//! | [`CurveInterval::new`], [`CurveInterval::with_interval`] | `SmCurveInterval(ctx, owner)`, `SmCurveInterval(ivl, ctx, owner)` |
//! | [`CurveInterval::reset`]                               | `SmCurveInterval::ReSet`                         |
//! | [`CurveInterval::set_interval`]                        | `SmCurveInterval::SetInterval`                   |
//! | `Clone` / `Copy` (derived)                             | `SmCurveInterval::operator=`                     |
//! | [`CurveInterval::set_interval_min`], [`CurveInterval::set_interval_max`] | `SetIntervalMin`, `SetIntervalMax` (private) |
//! | [`CurveInterval::interval`], [`CurveInterval::min`], [`CurveInterval::max`] | `GetInterval`, `GetMin`, `GetMax` |
//! | [`CurveClassification`]                                | `SmCurveClassification`                          |
//! | [`CurveClassification::new`]                           | `SmCurveClassification()`                        |
//! | `Drop` (implicit)                                      | `~SmCurveClassification`                         |
//! | [`CurveClassification::size`]                          | `GetSize`                                        |
//! | [`CurveClassification::face`]                          | `GetFace`                                        |
//! | [`CurveClassification::surface1`], [`CurveClassification::surface2`] | `GetSurface1`, `GetSurface2`        |
//! | [`CurveClassification::curve`]                         | `GetCurve`                                       |
//! | [`CurveClassification::set_interval`]               | `SetInterval` (inline)                           |
//! | [`CurveClassification::interval`]                      | `GetInterval`                                    |
//! | [`CurveClassification::sub_interval`]                  | `GetSubInterval`                                 |
//! | [`CurveClassification::uv_curve1`], [`CurveClassification::uv_curve2`] | `GetUVCurve1`, `GetUVCurve2`      |
//! | [`CurveClassification::any_uv_curve1`], [`CurveClassification::any_uv_curve2`] | `GetAnyUVCurve1`, `GetAnyUVCurve2` |
//! | [`CurveClassification::topology_intersector`]          | `GetTopologyIntersector`                         |
//! | [`CurveClassification::is_curve_current`]              | `GetIsCurveCurrent`                              |
//! | [`CurveClassification::ignore_tangency`]               | `GetIgnoreTangency`                              |
//! | [`CurveClassification::set_doing_cross_hatch`]         | `SetDoingCrossHatch`                             |
//! | [`CurveClassification::doing_cross_hatch`]             | `GetDoingCrossHatch`                             |
//! | [`CurveClassification::doing_fillets`]                 | `GetDoingFillets`                                |
//! | [`CurveClassification::other_classification`]          | `GetOtherClassification`                         |
//! | [`CurveClassification::ok_to_set_tolerance`]           | `GetOKToSetTolerance`                            |
//! | [`CurveClassification::tgt_loops_only`], [`CurveClassification::set_tgt_loops_only`] | `GetTgtLoopsOnly`, `SetTgtLoopsOnly` |
//! | [`CurveClassification::tgt_loops`], [`CurveClassification::add_tgt_loop`] | `GetTgtLoops`, `AddTgtLoop`   |
//! | [`CurveClassification::src_zone_tol_3d`]               | `GetSrcZoneTol3d` (private)                      |
//! | [`CurveClassification::set_src_zone_tol_3d`]           | `SetSrcZoneTol3d` (private; through `SmTol::SetZoneTol3d`) |
//! | [`CurveClassification::at`], [`CurveClassification::at_mut`] | `GetAt`, `operator[]`                      |
//! | [`CurveClassification::set_surface1`], [`CurveClassification::set_surface2`] | `SetSurface1`, `SetSurface2` |
//! | [`CurveClassification::set_face`]                      | `SetFace`                                        |
//! | [`CurveClassification::set_ignore_tangency`]           | `SetIgnoreTangency`                              |
//! | [`CurveClassification::set_is_curve_owned`], [`CurveClassification::is_curve_owned`] | `SetIsCurveOwned`, `m_bIsCurveOwned` |
//! | [`CurveClassification::set_ok_to_set_tolerance`]       | `SetOKToSetTolerance`                            |
//! | [`CurveClassification::set_fillet_data`]               | `SetFilletData`                                  |
//! | [`CurveClassification::set_uv_curve1`], [`CurveClassification::set_uv_curve2`] | `SetUVCurve1`, `SetUVCurve2` (no plan unit: unreachable from the entry points) |
//! | [`CurveClassification::type_code`], [`CURVE_CLASSIFICATION_TYPE_STRING`], [`CurveClassification::is_kind_of`] | `GetType`, `GetTypeString`, `IsKindOf` |
//! | [`CurveClassification::classify_crv_loc`]              | `GetClassifyCrvLoc(const SmPointClassification*, double)` |
//! | [`CurveClassification::set_curve`]                     | `SetCurve`                                       |
//! | [`CurveClassification::set_intersect_data`]            | `SetIntersectData`                               |
//! | [`CurveClassification::set_is_curve_current`]          | `SetIsCurveCurrent`                              |
//! | [`CurveClassification::remove_at`]                     | `RemoveAt`                                       |
//! | [`CurveClassification::set_size`], [`MAX_INTERVALS`]   | `SetSize`                                        |
//! | [`CurveClassification::set_point_class_parameters`], [`CurveClassification::set_point_class_parameters_mut`]| `SetPointClassParameters`                        |
//! | [`CurveClassification::find_best_squeeze_end`]         | `FindBestSqueezeEnd`                             |
//! | [`CurveClassification::is_referenced`]                 | `IsReferenced`                                   |
//! | [`src_zone_tol_3d_of`]                                 | `SmTol::GetSrcZoneTol3d(const SmCurveClassification*)`, `SmTol::GetSrcZoneTol3d(const SmCurveInterval*)` |
//! | [`interval_obj_zone_tol_3d`]                           | `SmTol::GetObjZoneTol3d(const SmCurveInterval*)` |
//! | `ScaledZero for CurveInterval`                         | `SmTol::GetScaledZero(const SmCurveInterval&)`   |
//! | [`set_xsect_curve_through_point`], [`XSectThroughPoint`] | `sm_SetXSectCurveThroughPoint` (static)        |
//! | [`set_xsect_edge_through_point_in`]                    | `sm_SetXSectEdgeThroughPoint` (static)           |
//! | [`get_cci_surface_gaps`], [`CciSurfaceGaps`]           | `sm_GetCCISurfaceGaps` (static)                  |
//! | [`get_cci_geometry_in`], [`CciGeometryRefs`]           | `sm_GetCCIGeometry` (static), through an adapter |
//! | [`apply_point_solution`], [`ApplyPointSolutionInput`], [`ApplyPointSolution`] | `sm_ApplyPointSolution` (static) |
//! | [`apply_point_solution_in`], [`ApplyPointSolutionEdges`] | `sm_ApplyPointSolution` with `pEdge`/`pEMate` |
//! | [`make_consistent_classifications`]                    | `sm_MakeConsistentClassifications` (static)      |
//! | [`get_curve_curve_angle`]                              | `sm_GetCurveCurveAngle` (static)                 |
//! | [`cull_or_refine_cci_in_3d`]                           | `sm_CullOrRefineCCIIn3d` (static)                |
//! | [`compute_face_point_class`], [`compute_face_point_class_in`] | `sm_ComputeFacePointClass` (static)              |
//! | [`xsect_tol_2d_or_3d_for_classify_pair`]               | `sm_GetXSectTol2dOr3d_ForClassifyPair`           |
//! | [`object_dimension`]                                   | `sm_ObjectDimension` (static)                    |
//!
//! Deviations:
//! - **Object handles.** Every `SmObject` pointer the classification stores (curve,
//!   UV curves, surfaces, face, target loops, the other classification, the topology
//!   intersector) is a caller-chosen handle `O` ([`ClassObject`]), as in
//!   [`PointClassification`]; geometry behind a handle is reached through a
//!   [`ClassGeometry`]. `m_cpContext` is not stored (the kernel is passed explicitly).
//! - **No back pointer.** `SmCurveInterval::m_pCurveClassification` and
//!   `GetCurveClassification` are not ported: an interval lives inside its
//!   classification and is reached through it. The constructors take the owner (or
//!   `None`) only for its source zone tolerance (`SmTol::GetSrcZoneTol3d(cpOwner)`).
//! - **Storage.** `m_pData` / `m_lMaxSize` / `m_bIsBorrowed` become a `Vec` plus a flag
//!   recording whether upstream's array is allocated: growing from no array
//!   default-constructs the new intervals (their point classifications take the system
//!   zone tolerance, `SmTol::GetSrcZoneTol3d(NULL)`), growing an allocated array
//!   `ReSet`s them (`SM_UNINIT_TOL`). Borrowed arrays (`pOptBorrowedData`) are a
//!   memory-management feature of `ReSet` (unit `intersect.curve_class_p2`) and are not
//!   modelled. [`CurveClassification::set_size`] refuses more than [`MAX_INTERVALS`]
//!   intervals instead of allocating without bound.
//! - **Construction.** `with_curve_interval` initializes a single interval directly
//!   for boundary APIs; it does not co-port part 2's `ReSet` implementation.
//! - **Ownership of the curve.** `m_bIsCurveOwned` is kept as data; there is nothing to
//!   delete when a handle is replaced.
//! - **Undefined behaviour upstream** is an error here: `GetSubInterval`, `GetAt`,
//!   `operator[]`, `FindBestSqueezeEnd` past the size (upstream reads past `m_lSize`),
//!   `RemoveAt` on an empty classification (`m_lSize` wraps), a `NULL` curve where one is
//!   evaluated, an odd-length touch list in `GetWindingCount`, and missing surfaces or
//!   UV points where the static helpers dereference them. `RemoveAt` past the end of a
//!   non-empty classification drops the last interval, as upstream.
//! - **Out-params.** Status plus out-params become result structs; an out-param upstream
//!   leaves unwritten on some paths is an `Option` (`None` = not written) or is passed
//!   in and returned. `GetConnectedTouches` returns the connected touches (their count
//!   is the length). `sm_ApplyPointSolution` takes the classification as its curve
//!   (mutable: upstream edits it through a `const_cast`) and source zone tolerance.
//! - **`SmTemporaryChangeValue` on `GetOutOfBoundsEnabled`.** The surfaces a static
//!   helper evaluates out of bounds are copies with out-of-bounds evaluation enabled
//!   (B-spline surfaces and planes, the `SmBSplineSurface` kinds); the caller's
//!   surfaces are unchanged, as after upstream's restore.
//! - **Dead code.** `sm_ApplyPointSolution`'s `gwcUpdateCurves` / `gwcUpdateEdges` are
//!   constant `TRUE`, so its `FALSE` branches, and every `SM_DEBUG_CODE` block, are not
//!   ported; `SM_ASSERT*` only report.
//! - **Not ported here (other units).** `ReSet`, `InsertAt`, `operator=` and the other
//!   members of `SmCurveClassification` belong to units `intersect.curve_class_p2` ..
//!   `_p9`; `SmTouchData::operator==` (the derived `PartialEq`), `Homogenize`, `Dump`,
//!   `AssertValid` and `Draw` are not reachable from the in-scope entry points.
//! - **Callees in units not ported yet** return [`SolidError::Unported`]: every
//!   topology member (`SmEdge`, `SmVertex`, `SmFace`, `SmEdgeuse`), the surface point
//!   solves (`surface.surface_p4`, `surface.surface_p5`), and the 3D-curve branch of
//!   `SmTol::MapTo2d(.., SmCurve, SmSurface)` (`SmSurface::DropPoint`,
//!   `surface.surface_p5`; its UV-curve branch is co-ported as
//!   [`map_to_2d_on_curve`]).
//! - **Mutable topology.** `SetPointClassParameters` has a read-only form and one over
//!   topology the point solves may change
//!   ([`CurveClassification::set_point_class_parameters_mut`], through
//!   [`PointClassification::compute_point_parameters_mut`]): a face surface's point
//!   solve makes the face's trimmed surface cache there, as upstream.
//! - **Recursion.** None.

use std::borrow::Cow;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p3::{local_curve_intersect, PointSolveOptions};
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::CURVE_CLASSIFICATION_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{
    ang_tol_rad, eff_zero, eff_zero_param, xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d,
    zone_tol_3d, ScaledZero, SmallTopoType, UNINIT_TOL,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::math::gamma;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p1::{cache_tolerances, make_surface_cache, map_to_2d_on_curve};
use crate::surface::surface::Surface;
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;
use crate::EntityRef;

pub const OP_CC: &str = "intersect::curve_class::p1::CurveClassification";
const OP_GAPS: &str = "intersect::curve_class::p1::get_cci_surface_gaps";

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
const MIN_ARRAY_SIZE: usize = 16;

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

// ---- curve interval ---------------------------------------------------------------------

/// The classification of one homogeneous interval of the classification curve
/// (`SmCurveInterval`): its parameter range and the point classifications of its start,
/// interior and end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveInterval<O> {
    /// `m_vInterval`: the parameter interval (its ends may have been snapped, see the
    /// point classifications' pre-snap parameters).
    pub interval: Extent1d,
    /// `m_vStart`: the classification of the start point.
    pub start: PointClassification<O>,
    /// `m_vMid`: the classification of the interior.
    pub mid: PointClassification<O>,
    /// `m_vEnd`: the classification of the end point.
    pub end: PointClassification<O>,
}

impl<O: ClassObject> CurveInterval<O> {
    /// An interval with the "inside out" extent whose point classifications take the
    /// owner's source zone tolerance (`SmCurveInterval(cpContext, cpOwner)`;
    /// `SmTol::GetSrcZoneTol3d(cpOwner)`, the system zone tolerance without an owner).
    #[must_use]
    pub fn new(k: &Kernel, owner: Option<&CurveClassification<O>>) -> Self {
        Self::with_interval(k, &Extent1d::new(), owner)
    }

    /// An interval over `interval` (`SmCurveInterval(crInterval, cpContext, cpOwner)`).
    #[must_use]
    pub fn with_interval(
        k: &Kernel,
        interval: &Extent1d,
        owner: Option<&CurveClassification<O>>,
    ) -> Self {
        let tol = src_zone_tol_3d_of(k, owner);
        Self {
            interval: *interval,
            start: PointClassification::new(tol),
            mid: PointClassification::new(tol),
            end: PointClassification::new(tol),
        }
    }

    /// Resets the extent and the three point classifications (`ReSet`).
    pub fn reset(&mut self, k: &Kernel) {
        self.interval.init(); // m_cpContext value left alone by design
        self.start.reset(k, None);
        self.mid.reset(k, None);
        self.end.reset(k, None);
    }

    /// Sets the parameter interval (`SetInterval`).
    pub fn set_interval(&mut self, interval: &Extent1d) {
        self.interval = *interval;
    }

    /// Moves the start of the interval (`SetIntervalMin`, private upstream: use the
    /// classification's `EditIntervalMin`).
    ///
    /// # Errors
    ///
    /// Those of [`Extent1d::set_min_max`] (the interval would become negative); the
    /// interval is then unchanged.
    pub fn set_interval_min(&mut self, new_param: f64) -> Result<()> {
        let max = self.interval.max();
        self.interval.set_min_max(new_param, max)
    }

    /// Moves the end of the interval (`SetIntervalMax`, private upstream).
    ///
    /// # Errors
    ///
    /// As [`CurveInterval::set_interval_min`].
    pub fn set_interval_max(&mut self, new_param: f64) -> Result<()> {
        let min = self.interval.min();
        self.interval.set_min_max(min, new_param)
    }

    /// The parameter interval (`GetInterval`).
    #[must_use]
    pub const fn interval(&self) -> &Extent1d {
        &self.interval
    }

    /// The start parameter (`GetMin`).
    #[must_use]
    pub const fn min(&self) -> f64 {
        self.interval.min()
    }

    /// The end parameter (`GetMax`).
    #[must_use]
    pub const fn max(&self) -> f64 {
        self.interval.max()
    }
}

/// `SmTol::GetScaledZero(const SmCurveInterval&)`: the scaled zero of the interval.
impl<O> ScaledZero for CurveInterval<O> {
    fn scaled_zero(&self) -> f64 {
        self.interval.scaled_zero()
    }
}

// ---- curve classification ---------------------------------------------------------------

/// The classification of a curve against another object (`SmCurveClassification`):
/// the curve split into ascending homogeneous [`CurveInterval`]s spanning its interval.
#[derive(Debug, Clone, PartialEq)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members
pub struct CurveClassification<O> {
    /// `m_bIsCurveOwned`.
    pub is_curve_owned: bool,
    /// `m_cpCurve`: the curve being classified.
    pub curve: Option<O>,
    /// `m_sSrcZoneTol3d`: the zone tolerance of the curve's source.
    pub src_zone_tol_3d: f64,
    /// `m_cpUVCurve1`.
    pub uv_curve1: Option<O>,
    /// `m_bIsCurveCurrent`.
    pub is_curve_current: bool,
    /// `m_cpSurface1`.
    pub surface1: Option<O>,
    /// `m_cpSurface2`.
    pub surface2: Option<O>,
    /// `m_bDoingCrossHatch`.
    pub doing_cross_hatch: bool,
    /// `m_bDoingFillets`.
    pub doing_fillets: bool,
    /// `m_bOKToSetTolerance`.
    pub ok_to_set_tolerance: bool,
    /// `m_bTgtLoopsOnly`.
    pub tgt_loops_only: bool,
    /// `m_sTgtLoops`.
    pub tgt_loops: Vec<O>,
    /// `m_cpOtherClassification`.
    pub other_classification: Option<O>,
    /// `m_cpFace`.
    pub face: Option<O>,
    /// `m_cpUVCurve2`.
    pub uv_curve2: Option<O>,
    /// `m_cpTI`.
    pub ti: Option<O>,
    /// `m_vInterval`: the whole interval classified.
    pub interval: Extent1d,
    /// `m_pData[0 .. m_lSize]`.
    pub data: Vec<CurveInterval<O>>,
    /// `m_pData != NULL`: whether upstream's interval array is allocated.
    pub allocated: bool,
    /// `m_bIgnoreTangency`.
    pub ignore_tangency: bool,
    /// Not upstream: how far across itself the classified curve is known, which decides
    /// where it meets a seam or a pole (docs/booleans.md, "Seams and poles"). `None` until
    /// it is set or first read ([`CurveClassification::source_reach_in`]).
    pub source_reach: Option<SourceReach>,
    /// Not upstream (#13645): the tolerance of the edge the classified curve copies, when
    /// it is one (a coincident face pair's edge copy). A curve meets an edge of the face
    /// within the sum of both edges' tolerances.
    pub source_edge_zone: Option<f64>,
    /// Not upstream: whether the face named here has a seam edge (an edge with the face
    /// on both sides, [`crate::topology::edge::face_on_both_sides`]), as found once by
    /// [`crate::query::face::p2::curve_on_classify_mut_with_seams`] for its run. Read only
    /// while it names the classification's face; `None` makes every vertex and edge
    /// test for itself.
    pub seam_hint: Option<(O, bool)>,
    /// Not upstream (WR-647): the other face of a face/face intersection whose curve is
    /// classified here, as a topology handle. It is set only by
    /// [`crate::topology::face::p3::face_intersect_breps_cached`]. It lets the tangency
    /// witness ([`super::witness`]) make a range of the curve on a boundary edge a
    /// single point, where the two faces' surfaces show the contact is one point.
    pub tangency_partner: Option<O>,
    /// Not upstream: the boundary edge of the classifying face whose own curve is
    /// classified here, as a topology handle. It is set only by
    /// [`crate::query::face::p2::curve_on_classify_mut_with_seams_and_own_edge`] for its
    /// run. It lets a run of the curve along another edge of the face, to the vertex the
    /// two edges share, be the contact they have at that vertex
    /// ([`super::shared_vertex_run`]).
    pub own_edge: Option<O>,
    /// Explicit ordinary face classification policy, retained with that face's result.
    pub native_material_face: Option<O>,
    pub native_foreign_support: Option<NativeForeignSupport<O>>,
}

/// A genuine SSI's opposite defining support, tied to the face classified against.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NativeForeignSupport<O> {
    pub classified_face: O,
    pub support: AnalyticSupport,
    pub zone: f64,
}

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

impl<O: ClassObject> CurveClassification<O> {
    /// An empty classification (`SmCurveClassification()`): no curve, no intervals,
    /// interval `[0, 1]`, source zone tolerance `SM_UNINIT_TOL`.
    #[must_use]
    pub fn new(k: &Kernel) -> Self {
        Self {
            is_curve_owned: false,
            curve: None,
            src_zone_tol_3d: zone_tol3d(k, UNINIT_TOL),
            uv_curve1: None,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            doing_cross_hatch: false,
            doing_fillets: false,
            ok_to_set_tolerance: true,
            source_reach: None,
            source_edge_zone: None,
            seam_hint: None,
            tangency_partner: None,
            own_edge: None,
            native_material_face: None,
            native_foreign_support: None,
            tgt_loops_only: false,
            tgt_loops: Vec::new(),
            other_classification: None,
            face: None,
            uv_curve2: None,
            ti: None,
            interval: Extent1d::from_min_max(0.0, 1.0),
            data: Vec::new(),
            allocated: false,
            ignore_tangency: false,
        }
    }

    /// Creates a classification with one unclassified interval for a curve.
    /// This initializes the same interval and source-zone state required by the
    /// boundary intersection APIs without invoking the separately owned `ReSet`.
    #[must_use]
    pub fn with_curve_interval(k: &Kernel, curve: O, interval: Extent1d, source_zone: f64) -> Self {
        let mut result = Self::new(k);
        result.set_curve(Some(curve), false);
        result.set_src_zone_tol_3d(source_zone);
        result.interval = interval;
        result
            .data
            .push(CurveInterval::with_interval(k, &interval, Some(&result)));
        result.allocated = true;
        result
    }

    /// Sets the native cross-hatch tolerance mode (`SetDoingCrossHatch`).
    pub fn set_doing_cross_hatch(&mut self, enabled: bool) {
        self.doing_cross_hatch = enabled;
    }

    // ---- simple data access --------------------------------------------------------

    /// The number of intervals (`GetSize`; the end-point count is one more).
    #[must_use]
    pub fn size(&self) -> usize {
        self.data.len()
    }

    /// The intervals.
    #[must_use]
    pub fn intervals(&self) -> &[CurveInterval<O>] {
        &self.data
    }

    /// Sets the complete classification domain (inline `SetInterval`).
    ///
    /// # Errors
    /// Returns the interval validation error instead of ignoring an invalid domain.
    pub fn set_interval(&mut self, interval: &Extent1d) -> Result<()> {
        self.interval.set_min_max(interval.min(), interval.max())
    }

    /// The face classified against (`GetFace`).
    #[must_use]
    pub const fn face(&self) -> Option<O> {
        self.face
    }

    /// `GetSurface1`.
    #[must_use]
    pub const fn surface1(&self) -> Option<O> {
        self.surface1
    }

    /// `GetSurface2`.
    #[must_use]
    pub const fn surface2(&self) -> Option<O> {
        self.surface2
    }

    /// The curve being classified (`GetCurve`).
    #[must_use]
    pub const fn curve(&self) -> Option<O> {
        self.curve
    }

    /// The whole interval classified (`GetInterval`).
    #[must_use]
    pub const fn interval(&self) -> Extent1d {
        self.interval
    }

    /// The parameter interval of interval `index` (`GetSubInterval`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()` (upstream reads past the
    /// intervals).
    pub fn sub_interval(&self, index: usize) -> Result<Extent1d> {
        Ok(self.at(index)?.interval)
    }

    /// The surface-1 UV curve while the curve is current (`GetUVCurve1`).
    #[must_use]
    pub const fn uv_curve1(&self) -> Option<O> {
        if self.is_curve_current {
            self.uv_curve1
        } else {
            None
        }
    }

    /// The surface-2 UV curve while the curve is current (`GetUVCurve2`).
    #[must_use]
    pub const fn uv_curve2(&self) -> Option<O> {
        if self.is_curve_current {
            self.uv_curve2
        } else {
            None
        }
    }

    /// `GetAnyUVCurve1`.
    #[must_use]
    pub const fn any_uv_curve1(&self) -> Option<O> {
        self.uv_curve1
    }

    /// `GetAnyUVCurve2`.
    #[must_use]
    pub const fn any_uv_curve2(&self) -> Option<O> {
        self.uv_curve2
    }

    /// `GetTopologyIntersector`.
    #[must_use]
    pub const fn topology_intersector(&self) -> Option<O> {
        self.ti
    }

    /// `GetIsCurveCurrent`.
    #[must_use]
    pub const fn is_curve_current(&self) -> bool {
        self.is_curve_current
    }

    /// `GetIgnoreTangency`.
    #[must_use]
    pub const fn ignore_tangency(&self) -> bool {
        self.ignore_tangency
    }

    /// `GetDoingCrossHatch`.
    #[must_use]
    pub const fn doing_cross_hatch(&self) -> bool {
        self.doing_cross_hatch
    }

    /// `GetDoingFillets`.
    #[must_use]
    pub const fn doing_fillets(&self) -> bool {
        self.doing_fillets
    }

    /// `GetOtherClassification`.
    #[must_use]
    pub const fn other_classification(&self) -> Option<O> {
        self.other_classification
    }

    /// `GetOKToSetTolerance`.
    #[must_use]
    pub const fn ok_to_set_tolerance(&self) -> bool {
        self.ok_to_set_tolerance
    }

    /// `m_bIsCurveOwned` (no upstream getter).
    #[must_use]
    pub const fn is_curve_owned(&self) -> bool {
        self.is_curve_owned
    }

    /// `GetTgtLoopsOnly`.
    #[must_use]
    pub const fn tgt_loops_only(&self) -> bool {
        self.tgt_loops_only
    }

    /// `SetTgtLoopsOnly`.
    pub fn set_tgt_loops_only(&mut self, tgt_loops_only: bool) {
        self.tgt_loops_only = tgt_loops_only;
    }

    /// `GetTgtLoops`.
    #[must_use]
    pub fn tgt_loops(&self) -> &[O] {
        &self.tgt_loops
    }

    /// `AddTgtLoop`.
    pub fn add_tgt_loop(&mut self, tgt_loop: O) {
        self.tgt_loops.push(tgt_loop);
    }

    /// The source zone tolerance (`GetSrcZoneTol3d`; its `SM_ASSERT_TOL` only reports).
    #[must_use]
    pub const fn src_zone_tol_3d(&self) -> f64 {
        self.src_zone_tol_3d
    }

    /// Sets the source zone tolerance (`SetSrcZoneTol3d`, reached through
    /// `SmTol::SetZoneTol3d`).
    pub fn set_src_zone_tol_3d(&mut self, zone_tol_3d: f64) {
        self.src_zone_tol_3d = zone_tol_3d;
    }

    // ---- curve interval access -------------------------------------------------------

    /// Interval `index` (`GetAt`, `operator[]`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()`.
    pub fn at(&self, index: usize) -> Result<&CurveInterval<O>> {
        self.data.get(index).ok_or_else(bad_index)
    }

    /// Interval `index`, mutable (`GetAt`, `operator[]`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()`.
    pub fn at_mut(&mut self, index: usize) -> Result<&mut CurveInterval<O>> {
        self.data.get_mut(index).ok_or_else(bad_index)
    }

    // ---- sets ------------------------------------------------------------------------

    /// `SetSurface1`.
    pub fn set_surface1(&mut self, surface1: Option<O>) {
        if self.surface1 != surface1 {
            self.native_foreign_support = None;
        }
        self.surface1 = surface1;
    }

    /// `SetSurface2`.
    pub fn set_surface2(&mut self, surface2: Option<O>) {
        if self.surface2 != surface2 {
            self.native_foreign_support = None;
        }
        self.surface2 = surface2;
    }

    /// `SetFace`.
    pub fn set_face(&mut self, face: Option<O>) {
        if self
            .native_foreign_support
            .is_some_and(|s| face != Some(s.classified_face))
        {
            self.native_foreign_support = None;
        }
        if self.face != face {
            self.native_material_face = None;
        }
        self.face = face;
    }

    /// Marks this face's classification as ordinary, excluding explicit gap repair.
    pub fn set_native_material_contacts(&mut self, ordinary: bool) {
        self.native_material_face = ordinary.then_some(self.face).flatten();
    }

    /// Whether retained face classifications permit native material contact proofs.
    pub fn native_material_contacts(&self) -> bool {
        !self.doing_fillets && self.face.is_some() && self.native_material_face == self.face
    }

    /// Records an opposite native support only for a genuine surface intersection.
    pub fn set_native_foreign_support(
        &mut self,
        face: O,
        support: AnalyticSupport,
        zone: f64,
    ) {
        self.native_foreign_support = Some(NativeForeignSupport {
            classified_face: face,
            support,
            zone,
        });
    }

    /// Independent native support evidence for the current ordinary SSI classification.
    pub fn native_foreign_support(&self) -> Option<(&AnalyticSupport, f64)> {
        self.native_foreign_support
            .as_ref()
            .filter(|s| {
                self.native_material_contacts()
                    && self.face == Some(s.classified_face)
                    && self.is_curve_current
                    && s.zone.is_finite()
                    && s.zone >= 0.0
            })
            .map(|s| (&s.support, s.zone))
    }

    /// `SetIgnoreTangency`.
    pub fn set_ignore_tangency(&mut self, ignore_tangency: bool) {
        self.ignore_tangency = ignore_tangency;
    }

    /// `SetIsCurveOwned`.
    pub fn set_is_curve_owned(&mut self, is_curve_owned: bool) {
        self.is_curve_owned = is_curve_owned;
    }

    /// `SetOKToSetTolerance`.
    pub fn set_ok_to_set_tolerance(&mut self, ok_to_set_tolerance: bool) {
        self.ok_to_set_tolerance = ok_to_set_tolerance;
    }

    /// Not upstream: how far across itself the classified curve is known, once set or
    /// read (see the field).
    #[must_use]
    pub const fn source_reach(&self) -> Option<SourceReach> {
        self.source_reach
    }

    /// Not upstream: the seam hint (see the field).
    #[must_use]
    pub const fn seam_hint(&self) -> Option<(O, bool)> {
        self.seam_hint
    }

    /// Not upstream: sets the seam hint (see the field).
    pub fn set_seam_hint(&mut self, hint: Option<(O, bool)>) {
        self.seam_hint = hint;
    }

    /// Not upstream (WR-647): the other face of the face/face intersection whose curve is
    /// classified here (see the field).
    #[must_use]
    pub const fn tangency_partner(&self) -> Option<O> {
        self.tangency_partner
    }

    /// Not upstream (WR-647): sets the other face of the face/face intersection whose
    /// curve is classified here (see the field).
    pub fn set_tangency_partner(&mut self, partner: Option<O>) {
        self.tangency_partner = partner;
    }

    /// Not upstream: the boundary edge of the classifying face whose own curve is
    /// classified here (see the field).
    #[must_use]
    pub const fn own_edge(&self) -> Option<O> {
        self.own_edge
    }

    /// Not upstream: sets the boundary edge of the classifying face whose own curve is
    /// classified here (see the field).
    pub fn set_own_edge(&mut self, edge: Option<O>) {
        self.own_edge = edge;
    }

    /// Not upstream: whether the classification's face is known to have no seam edge, so
    /// that none of its edges is a seam and none of its vertices a pole (a pole's edges
    /// are all seams of the face).
    #[must_use]
    pub fn face_known_seam_free(&self) -> bool {
        matches!(self.seam_hint, Some((h, false)) if self.face == Some(h))
    }

    /// Not upstream (#13645): sets the tolerance of the edge the classified curve copies.
    pub fn set_source_edge_zone(&mut self, zone: Option<f64>) {
        self.source_edge_zone = zone;
    }

    /// Not upstream: sets how far across itself the classified curve is known.
    pub fn set_source_reach(&mut self, source_reach: SourceReach) {
        self.source_reach = Some(source_reach);
    }

    /// Not upstream: how far across itself the classified curve `working` is known
    /// (docs/booleans.md, "Seams and poles"): what was set; else, for the intersection
    /// curve of the classification's two surfaces (`SetIntersectData`), its tolerance over
    /// the sine of the least angle between them along it, enclosed
    /// ([`intersection_reach`]), unbounded where none is proved; else the curve's own
    /// tolerance.
    ///
    /// # Errors
    ///
    /// The kernel's cancellation.
    pub fn source_reach_in(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        working: &Curve,
    ) -> Result<SourceReach> {
        if let Some(reach) = self.source_reach {
            return Ok(reach);
        }
        let (Some(s1), Some(s2)) = (self.surface1, self.surface2) else {
            return Ok(SourceReach::Own);
        };
        let (Some(s1), Some(s2)) = (geometry.surface(s1), geometry.surface(s2)) else {
            return Ok(SourceReach::Unbounded);
        };
        let tolerance = xsect_tol3d(k, src_zone_tol_3d_of(k, Some(self)));
        let reach = intersection_reach(k, working, &self.interval(), s1, s2, tolerance)?;
        Ok(reach.map_or(SourceReach::Unbounded, SourceReach::Across))
    }

    /// Crossing reach of the curve's two intersecting surfaces localized to the ball about
    /// `point` ([`crate::surface::normal_cone::intersection_reach_at_point`]) when the
    /// whole-curve reach ([`Self::source_reach_in`]) is wider than the local crossing reach
    /// beyond [`crate::surface::normal_cone::FINE`]'s piece-cone slack. Keeping a whole-curve
    /// bound that is already within that discretization slack of the local reach keeps
    /// pole/seam vertex contacts consistent with seam edge intersections (`edge_solutions`);
    /// localizing when the curve bends toward tangency elsewhere (e.g. a Viviani equator)
    /// recovers the tight local reach at the pole.
    ///
    /// # Errors
    ///
    /// Those of [`Self::source_reach_in`].
    pub fn source_reach_at_point(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        working: &Curve,
        point: Point3,
    ) -> Result<SourceReach> {
        let curve_reach = self.source_reach_in(k, geometry, working)?;
        if matches!(curve_reach, SourceReach::Boundary | SourceReach::Own) {
            return Ok(curve_reach);
        }
        let surface_of = |h: O| -> Option<&Surface> {
            geometry.surface(h).or_else(|| {
                let (b, EntityRef::Face(f)) = geometry.topology_entity(h)? else {
                    return None;
                };
                b.face(f).ok()?.surface.as_ref()
            })
        };
        let pair = self
            .surface1
            .zip(self.surface2)
            .or_else(|| self.face.zip(self.tangency_partner));
        if let Some((h1, h2)) = pair {
            if let (Some(s1), Some(s2)) = (surface_of(h1), surface_of(h2)) {
                let tolerance = xsect_tol3d(k, src_zone_tol_3d_of(k, Some(self)));
                if let Some(local) = crate::surface::normal_cone::intersection_reach_at_point(
                    s1, s2, point, tolerance,
                ) {
                    let slack = 1.0 + 2.0 * crate::surface::normal_cone::FINE;
                    if let SourceReach::Across(whole) = curve_reach {
                        if whole <= local * slack {
                            return Ok(curve_reach);
                        }
                    }
                    return Ok(SourceReach::Across(local));
                }
            }
        }
        Ok(curve_reach)
    }

    /// Sets the fillet data (`SetFilletData`; upstream default `bDoingFillets = TRUE`).
    pub fn set_fillet_data(&mut self, other_classification: Option<O>, doing_fillets: bool) {
        self.other_classification = other_classification;
        self.doing_fillets = doing_fillets;
    }

    /// Sets the surface-1 UV curve (`SetUVCurve1`; deleting the old one,
    /// `bDeleteOldUVCurve`, has no counterpart for a handle).
    pub fn set_uv_curve1(&mut self, uv_curve1: Option<O>) {
        self.uv_curve1 = uv_curve1;
    }

    /// Sets the surface-2 UV curve (`SetUVCurve2`).
    pub fn set_uv_curve2(&mut self, uv_curve2: Option<O>) {
        self.uv_curve2 = uv_curve2;
    }

    /// Sets the curve (`SetCurve`; upstream default `bIsCurveOwned = FALSE`); the curve
    /// becomes current.
    pub fn set_curve(&mut self, curve: Option<O>, is_curve_owned: bool) {
        if self.curve != curve {
            self.native_material_face = None;
            self.native_foreign_support = None;
        }
        // when needed - free old curve (nothing to free for a handle)

        // make assignment
        self.curve = curve;
        self.is_curve_owned = is_curve_owned;
        self.is_curve_current = true;
    }

    /// Replaces the curve handle with an identical snapshot copy without invalidating
    /// retained native-material/support metadata (#28719).
    pub fn replace_curve_snapshot(&mut self, curve: O) {
        self.curve = Some(curve);
        self.is_curve_owned = false;
        self.is_curve_current = true;
    }

    /// Sets the surf/surf intersection data (`SetIntersectData`; upstream defaults
    /// `bIsCurveCurrent = TRUE`, `cpTI = NULL`).
    pub fn set_intersect_data(
        &mut self,
        surface1: Option<O>,
        surface2: Option<O>,
        uv_curve2: Option<O>,
        is_curve_current: bool,
        ti: Option<O>,
    ) {
        if self.surface1 != surface1 || self.surface2 != surface2 || !is_curve_current {
            self.native_foreign_support = None;
        }
        self.surface1 = surface1;
        self.surface2 = surface2;
        self.is_curve_current = is_curve_current;
        self.uv_curve2 = uv_curve2;
        self.ti = ti;
    }

    /// Marks the curve current or not (`SetIsCurveCurrent`); a curve that is no longer
    /// current loses its UV curves.
    pub fn set_is_curve_current(&mut self, current: bool) {
        self.is_curve_current = current;
        if !current {
            self.native_foreign_support = None;
            self.uv_curve1 = None;
            self.uv_curve2 = None;
        }
    }

    // ---- type --------------------------------------------------------------------------

    /// `GetType`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        CURVE_CLASSIFICATION_TYPE
    }

    /// `IsKindOf`: its own type, then `SmObject`'s.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == CURVE_CLASSIFICATION_TYPE || object::is_kind_of(t)
    }

    // ---- editing -----------------------------------------------------------------------

    /// Removes interval `index` (`RemoveAt`). An index past the end of a non-empty
    /// classification drops the last interval, as upstream.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an empty classification (upstream's size
    /// wraps).
    pub fn remove_at(&mut self, index: usize) -> Result<()> {
        let size = self.data.len();
        if size == 0 {
            return Err(SolidError::invalid_input(
                OP_CC,
                "remove_at on an empty classification",
            ));
        }
        if index < size {
            self.data.remove(index);
        } else {
            // the shift loop does nothing; m_lSize -= 1
            self.data.truncate(size - 1);
        }
        Ok(())
    }

    /// Sets the number of intervals (`SetSize`). New intervals are default-constructed
    /// when no array is allocated yet, else reset; size 0 frees the array.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for more than [`MAX_INTERVALS`] intervals.
    pub fn set_size(&mut self, k: &Kernel, new_size: usize) -> Result<()> {
        if new_size > MAX_INTERVALS {
            return Err(SolidError::invalid_input(OP_CC, "too many intervals"));
        }

        // switch on NewSize
        if new_size == 0 {
            // shrink to nothing
            self.data.clear();
            self.allocated = false;
        } else if !self.allocated {
            // a new array of default-constructed intervals (no owner)
            let fresh = CurveInterval::new(k, None);
            self.data.clear();
            self.data.resize(new_size, fresh);
            self.allocated = true;
        } else if new_size > self.data.len() {
            // init any newly used SmCurveIntervals (within or beyond the allocation)
            let mut reset = CurveInterval::new(k, None);
            reset.reset(k);
            self.data.resize(new_size, reset);
        } else {
            self.data.truncate(new_size);
        }
        // (MIN_ARRAY_SIZE growth only sizes upstream's allocation)
        let _ = MIN_ARRAY_SIZE;
        Ok(())
    }

    // ---- queries ------------------------------------------------------------------------

    /// The location of a point classification with curve parameter `param`
    /// (`GetClassifyCrvLoc(const SmPointClassification*, double)`): its surf/surf/surf
    /// point when set, else the curve point.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the curve is needed but there is none or
    /// `geometry` cannot resolve it.
    pub fn classify_crv_loc(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        point_class: &PointClassification<O>,
        param: f64,
    ) -> Result<Point3> {
        // When pointClassification has a stored point
        if point_class.sss_point_flag() {
            return Ok(point_class.sss_point());
        }

        // compute curve point at pointClassification parameter (status ignored)
        let curve = self.curve_geometry(geometry)?;
        Ok(ignored(curve.evaluate_point(k, param))?.unwrap_or(Vec3::UNDEF))
    }

    /// Whether `object` is the object of any point classification (`IsReferenced`);
    /// false for `None`.
    #[must_use]
    pub fn is_referenced(&self, object: Option<O>) -> bool {
        // return FALSE for NULL objects
        let Some(o) = object else {
            return false;
        };

        // for every interval
        self.data.iter().any(|ivl| {
            ivl.start.object() == Some(o)
                || ivl.mid.object() == Some(o)
                || ivl.end.object() == Some(o)
        })
    }

    /// Every non-null object referenced by any interval start, mid, or end point
    /// classification, collected once so repeated membership queries avoid scanning `data`.
    #[must_use]
    pub fn referenced_objects(&self) -> std::collections::BTreeSet<O>
    where
        O: Ord,
    {
        let mut out = std::collections::BTreeSet::new();
        for ivl in &self.data {
            for obj in [ivl.start.object(), ivl.mid.object(), ivl.end.object()]
                .into_iter()
                .flatten()
            {
                out.insert(obj);
            }
        }
        out
    }

    /// The curve geometry, or an error for no curve.
    pub fn curve_geometry<'g>(
        &self,
        geometry: &'g impl ClassGeometry<O>,
    ) -> Result<&'g Curve> {
        let c = self
            .curve
            .ok_or(SolidError::invalid_input(OP_CC, "no classification curve"))?;
        geometry
            .curve(c)
            .ok_or(SolidError::invalid_input(OP_CC, "unresolved curve handle"))
    }
}

fn bad_index() -> SolidError {
    SolidError::invalid_input(OP_CC, "interval index out of range")
}

// ---- SmTol overloads ----------------------------------------------------------------------

/// The source zone tolerance of a classification, the system zone tolerance for none
/// (`SmTol::GetSrcZoneTol3d(const SmCurveClassification*)`; also
/// `SmTol::GetSrcZoneTol3d(const SmCurveInterval*)` given the interval's owner).
#[must_use]
pub fn src_zone_tol_3d_of<O: ClassObject>(
    k: &Kernel,
    classification: Option<&CurveClassification<O>>,
) -> f64 {
    match classification {
        Some(c) => c.src_zone_tol_3d(),
        None => zone_tol_3d(k, SmallTopoType::NormalSize),
    }
}

/// `SmCurve::Evaluate(t, 1, TRUE, pv)` (status ignored upstream): the point and
/// tangent, undefined for a failed evaluation.
pub fn curve_evaluate_1(k: &Kernel, curve: &Curve, t: f64) -> Result<[Vec3; 2]> {
    let mut pv = [Vec3::UNDEF; 2];
    if let Some(d) = ignored(curve.evaluate(k, t, 1, true, true))? {
        for (slot, v) in pv.iter_mut().zip(d) {
            *slot = v;
        }
    }
    Ok(pv)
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

/// The gaps between a classification-curve / edge-curve intersection and its surfaces
/// (`sm_GetCCISurfaceGaps`): the first two surfaces are the curve's, the rest the
/// edge's; a surface with a UV trim curve is dropped onto locally from the trim curve
/// point at the solution parameter, the others globally.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for fewer UV curve entries than surfaces;
/// [`SolidError::Unported`] for any surface: the surface point solves (units
/// `surface.surface_p5`, `surface.surface_p4`).
pub fn get_cci_surface_gaps<S: Copy>(
    k: &Kernel,
    class_curve_point: Point3,
    edge_curve_point: Point3,
    solution: &Solution<S>,
    surfaces: &[&Surface],
    uv_curves: &[Option<&Curve>],
    edge_surface_count: usize,
) -> Result<CciSurfaceGaps> {
    // NotUsed
    let _ = edge_surface_count;
    // init output
    let mut out = CciSurfaceGaps {
        success: false,
        curve_edge_gap: class_curve_point.distance(edge_curve_point),
        curve_surface_gap: 0.0,
        edge_surface_gap: 0.0,
        uv_points: Vec::new(),
    };

    // for every surface
    for (ii, surface) in surfaces.iter().enumerate() {
        // get target Point/Surface combination
        let uv_curve = *uv_curves.get(ii).ok_or(SolidError::invalid_input(
            OP_GAPS,
            "fewer UV curves than surfaces",
        ))?;
        let point = if ii < 2 {
            class_curve_point
        } else {
            edge_curve_point
        };

        // When posible use cheap localSolve else use expensive Global Solve
        let sol: Option<(f64, Point2)> = if let Some(uv_curve) = uv_curve {
            // get UVGuessPoint
            let t_param = if ii < 2 {
                solution.start.param(0)?
            } else {
                solution.start.param(1)?
            };
            let guess = ignored(uv_curve.evaluate_point(k, t_param))?.unwrap_or(Vec3::UNDEF);
            surface_local_point_solve(k, surface, point, Point2::new(guess.x, guess.y))?
        } else {
            // get classCurvePoint/surf dist without checking trim boundaries;
            // during a Boolean operation match the deferred tree build instead of
            // building and discarding a subdivision tree before the point solve
            if k.context.doing_boolean() {
                cache_tolerances(k, surface)?;
            } else {
                let _cache = make_surface_cache::<()>(k, surface, None)?;
            }
            let size = surface_approximate_size(k, surface)?;
            match surface_global_point_solve(k, surface, size, point)? {
                Some(s) => Some(s),
                None => return Ok(out),
            }
        };

        // accumulate UVPoints and distances
        let Some((gap, uv)) = sol else {
            // Point failed to drop to connected surface
            return Ok(out);
        };
        out.uv_points.push(uv);

        // save max CurvePoint/Surface and EdgePoint/Surface gaps
        if ii < 2 {
            if gap > out.curve_surface_gap {
                out.curve_surface_gap = gap;
            }
        } else if gap > out.edge_surface_gap {
            out.edge_surface_gap = gap;
        }
    }

    // all done
    out.success = true;
    Ok(out)
}

/// The result of [`get_cci_geometry_in`] (`sm_GetCCIGeometry`), over the geometry the
/// handles resolve to: the classification's
/// surfaces and UV curves through the adapter, the edge's (and its Boolean mate's)
/// faces, edge uses and UV trim curves through [`ClassGeometry::topology_entity`].
/// Surfaces are told apart by identity, as upstream compares `SmSurface*`.
#[derive(Debug, Clone)]
pub struct CciGeometryRefs<'g, O> {
    /// `pEMate`: the edge's Boolean mate.
    pub emate: Option<O>,
    /// `rSurfaces`: curve surfaces, edge surfaces, the common surface again, mate
    /// surfaces.
    pub surfaces: Vec<&'g Surface>,
    /// `rEdgeuses`: the edge use of each surface (`None` for the curve's), in the
    /// B-rep of the edge (or of the mate, for its surfaces).
    pub edgeuses: Vec<Option<crate::topology::EdgeuseId>>,
    /// `rUVCurves`: the UV trim curve of each surface.
    pub uv_curves: Vec<Option<&'g Curve>>,
    /// `lEdgeSurfaceCount`.
    pub edge_surface_count: usize,
}

/// `sm_GetCCIGeometry` with an adapter: the surfaces, edge uses and UV trim curves at a
/// classification-curve / `edge` intersection, in upstream's order (curve surfaces,
/// edge surfaces, the surface the edge shares with the curve once more, the Boolean
/// mate's surfaces).
///
/// # Errors
///
/// [`SolidError::Unported`] when `geometry` cannot resolve the edge (or its mate) to a
/// B-rep, or the classification has a topology intersector whose mate lookup the
/// adapter does not answer ([`ClassGeometry::topology_intersector_mate`]);
/// [`SolidError::InvalidInput`] for a surface or UV curve handle that does not resolve
/// and for a face without a surface (upstream adds the `NULL` surface and dereferences
/// it later).
pub fn get_cci_geometry_in<'g, O: ClassObject, G: ClassGeometry<O>>(
    geometry: &'g G,
    classification: &CurveClassification<O>,
    edge: O,
) -> Result<CciGeometryRefs<'g, O>> {
    const OP: &str = "intersect::curve_class::p1::get_cci_geometry_in";
    let mut out = CciGeometryRefs {
        emate: None,
        surfaces: Vec::new(),
        edgeuses: Vec::new(),
        uv_curves: Vec::new(),
        edge_surface_count: 0,
    };

    // locals
    let resolve_surface = |h: Option<O>| -> Result<Option<&'g Surface>> {
        h.map(|h| {
            geometry
                .surface(h)
                .ok_or(SolidError::invalid_input(OP, "unresolved surface handle"))
        })
        .transpose()
    };
    let resolve_curve = |h: Option<O>| -> Result<Option<&'g Curve>> {
        h.map(|h| {
            geometry
                .curve(h)
                .ok_or(SolidError::invalid_input(OP, "unresolved UV curve handle"))
        })
        .transpose()
    };
    let surface1 = resolve_surface(classification.surface1())?;
    let surface2 = resolve_surface(classification.surface2())?;
    let mut common_surf: Option<usize> = None;

    // Part 1 - gather Surfaces, edgeuses, and UVTrimCurves connected to intersection Point

    // gather the ClassCurve Surfaces and UVTrimCurves
    if let Some(s) = surface1 {
        out.surfaces.push(s);
        out.edgeuses.push(None);
        out.uv_curves
            .push(resolve_curve(classification.uv_curve1())?);
    }
    if let Some(s) = surface2 {
        out.surfaces.push(s);
        out.edgeuses.push(None);
        out.uv_curves
            .push(resolve_curve(classification.uv_curve2())?);
    }

    // get Faces connected to Edge and Edge->BooleanMate
    let (eb, e) = cci_edge_of(geometry, edge)?;
    let mut faces: Vec<(
        &'g crate::topology::Brep,
        crate::topology::EdgeId,
        crate::topology::FaceId,
    )> = crate::topology::edge::faces(eb, e, None)?
        .into_iter()
        .map(|f| (eb, e, f))
        .collect();
    let edge_face_count = faces.len();

    // When curve classification is being done as part of a boolean operation
    if let Some(ti) = classification.topology_intersector() {
        // look for edge->BooleanMate (GetOtherMate, else GetBrepMate)
        out.emate = geometry
            .topology_intersector_mate(ti, edge)
            .ok_or_else(|| {
                // UNPORTED(boolean.topology_intersector_p1): SmTopologyIntersector::GetOtherMate
                // (an adapter that cannot reach the intersector behind its handle)
                // Proof (unreachable): only if topology_intersector() is Some and the adapter
                // returns no mate; the library ClassGeometry impls resolve it; 0 hits in the
                // green difftest sweep.
                SolidError::unported(
                    "SmTopologyIntersector::GetOtherMate",
                    "boolean.topology_intersector_p1",
                )
            })?;

        // when pEdge has a boolean operation temporary mate
        if let Some(emate) = out.emate {
            // add in Faces and Edgeuses connected to Edge->BooleanMate
            let (mb, me) = cci_edge_of(geometry, emate)?;
            faces.extend(
                crate::topology::edge::faces(mb, me, None)?
                    .into_iter()
                    .map(|f| (mb, me, f)),
            );
        }
    }

    // gather unique surfaces and edgeuses connected to this intersection point
    for (ii, &(fb, fe, f)) in faces.iter().enumerate() {
        let surf = crate::topology::face::p2::surface(fb, f)?
            .ok_or(SolidError::invalid_input(OP, "face without a surface"))?;

        // when pSurf is not in sSurfaces list - add it
        if !out.surfaces.iter().any(|s| core::ptr::eq(*s, surf)) {
            // (pEdge->GetEdgeuseOfFace for the edge's faces, pEMate's for the mate's)
            let edgeuse = crate::topology::edge::edgeuse_of_face(fb, fe, Some(f))?;
            if let Some(eu) = edgeuse {
                out.surfaces.push(surf);
                out.edgeuses.push(Some(eu));

                // don't use pEMate UVTrimCurves (they have a different parameterization)
                out.uv_curves.push(if ii < edge_face_count {
                    crate::topology::edgeuse::p1::uv_trim_curve(fb, eu)?.0
                } else {
                    None
                });
            }

            if ii < edge_face_count {
                out.edge_surface_count += 1;
            }
        }

        // remember an edge->Surface which is shared with the curve (nonManifold may have 2)
        if surface1.is_some_and(|s| core::ptr::eq(s, surf))
            || surface2.is_some_and(|s| core::ptr::eq(s, surf))
        {
            common_surf = Some(ii);
        }

        // when we are done with edgeSurfaces
        if edge_face_count.checked_sub(1) == Some(ii) {
            if let Some(common) = common_surf.filter(|&c| c < edge_face_count) {
                // add the commonSurf a 2nd time
                let &(cb, ce, cf) = faces
                    .get(common)
                    .ok_or(SolidError::invalid_input(OP, "common face index"))?;
                let surf = crate::topology::face::p2::surface(cb, cf)?
                    .ok_or(SolidError::invalid_input(OP, "face without a surface"))?;
                if let Some(eu) = crate::topology::edge::edgeuse_of_face(cb, ce, Some(cf))? {
                    out.surfaces.push(surf);
                    out.edgeuses.push(Some(eu));

                    // don't use pEMate UVTrimCurves (they have a different parameterization)
                    out.uv_curves
                        .push(crate::topology::edgeuse::p1::uv_trim_curve(cb, eu)?.0);
                    out.edge_surface_count += 1;
                }
            }
        }
    } // end iter every face attached to this edge

    // all done (upstream only asserts that the edge shares a surface with the curve)
    Ok(out)
}

/// The B-rep edge behind edge handle `edge` ([`ClassGeometry::topology_entity`]); an
/// adapter that cannot resolve it keeps the `SmEdge::GetFaces` deferral.
fn cci_edge_of<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    edge: O,
) -> Result<(&crate::topology::Brep, crate::topology::EdgeId)> {
    match geometry.topology_entity(edge) {
        Some((b, EntityRef::Edge(e))) => Ok((b, e)),
        Some(_) => Err(SolidError::invalid_input(
            "intersect::curve_class::p1::get_cci_geometry_in",
            "handle is not an edge",
        )),
        // UNPORTED(topology.edge): SmEdge::GetFaces (an adapter that cannot resolve the
        // edge handle to its B-rep)
        // Proof (unreachable): the library ClassGeometry impls resolve the edge handle
        // (topology_entity/_mut); 0 hits in the green difftest sweep.
        None => Err(SolidError::unported("SmEdge::GetFaces", "topology.edge")),
    }
}

/// The angle in `[0, PI/2]` between the tangents of two curves at their parameters
/// (`sm_GetCurveCurveAngle`); `0` without either curve or when either tangent is
/// shorter than the scaled zero of the first point. `deviation` is only used by debug
/// code upstream.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluations.
pub fn get_curve_curve_angle(
    k: &Kernel,
    this_curve: Option<&Curve>,
    this_param: f64,
    other_curve: Option<&Curve>,
    other_param: f64,
    deviation: f64,
) -> Result<f64> {
    let _ = deviation;
    // no work - no curves
    let (Some(this_curve), Some(other_curve)) = (this_curve, other_curve) else {
        return Ok(0.0);
    };

    // Evaluate the Curve locations
    let this_pv = curve_evaluate_1(k, this_curve, this_param)?;
    let other_pv = curve_evaluate_1(k, other_curve, other_param)?;

    // check for zero-length tangents.
    let scaled_zero = this_pv[0].scaled_zero();
    if this_pv[1].length() < scaled_zero {
        return Ok(0.0);
    }
    if other_pv[1].length() < scaled_zero {
        return Ok(0.0);
    }

    // get the angle between the tangents
    let mut angle = this_pv[1].angle_between(other_pv[1]).unwrap_or(0.0);

    // return angle from 0 to PI/2
    if angle < 0.0 {
        angle = -angle;
    }
    if angle > PI / 2.0 {
        angle = (PI - angle).abs();
    }

    // all done
    Ok(angle)
}

/// Classifies a 3D point expected on `face` to it (`sm_ComputeFacePointClass`).
///
/// # Errors
///
/// [`SolidError::Unported`]: the face's surface (`SmFace::GetSurface`, unit
/// `topology.face_p2`) comes first.
pub fn compute_face_point_class<O: ClassObject>(
    point: Point3,
    src_zone_tol_3d: f64,
    face: O,
    point_class: &mut PointClassification<O>,
) -> Result<()> {
    let _ = (point, src_zone_tol_3d, face, point_class);
    // UNPORTED(topology.face_p2): SmFace::GetSurface
    // Proof (unreachable): trait default of FaceQueries::compute_face_point_class; the
    // B-rep-backed impl uses compute_face_point_class_in; 0 hits in the green difftest
    // sweep.
    Err(SolidError::unported(
        "SmFace::GetSurface",
        "topology.face_p2",
    ))
}

/// [`compute_face_point_class`] on face `f` of the B-rep `b` (`sm_ComputeFacePointClass`):
/// the point is dropped onto the face's surface over the face's UV domain with the
/// trimmed cache's point testing off (all solutions kept), retrying with ten and then
/// a hundred times the intersection tolerance of `src_zone_tol_3d` and the face's zone
/// tolerance; the closest solution's UV point is classified by `SmFace::PointClassify`
/// (`bDoXSects = TRUE`, `bUseUV = TRUE`, its status ignored as upstream).
///
/// `b` is mutable because `SmFace::PointClassify` builds the face's UV trim curves.
///
/// # Errors
///
/// `SM_ERR` when no drop finds a solution; `SM_ERR_NULL_POINTER` for a face without
/// surface or a surface whose cache cannot be built; those of the point solves;
/// [`SolidError::Unported`] from the classification.
pub fn compute_face_point_class_in(
    k: &Kernel,
    b: &mut crate::topology::Brep,
    f: crate::topology::FaceId,
    point: Point3,
    src_zone_tol_3d: f64,
    point_class: &mut PointClassification<EntityRef>,
) -> Result<()> {
    use crate::query::face::p2::{point_classify, BrepCacheFace, PointClassifyOptions};
    use crate::surface::surface::p1::{make_surface_cache, make_trim_srf_cache_with_face};
    use crate::surface::surface::p4::NoObject;
    use crate::topology::face::p2 as fp2;
    const OP: &str = "intersect::curve_class::p1::compute_face_point_class_in";

    // locals: SmSurface *pSurface = pFace->GetSurface(); NER(pSurface);
    let surface = fp2::surface(b, f)?
        .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::FaceWithoutSurface))?
        .clone_for_evaluation()?;
    let uv_domain = fp2::uv_domain(b, f)?;
    let face_zone_tol_3d = fp2::tolerance(b, f)?;

    // SmSurfaceCache *pSC = smsurf_GetSurfaceCache(pSurface) (the face's trimmed
    // surface cache, else its surface cache; NER when there is none). PointClassify
    // classifies through the trimmed one.
    let mut trim_cache = match make_trim_srf_cache_with_face(
        k,
        &surface,
        None::<EntityRef>,
        &mut BrepCacheFace { b: &mut *b, f },
    ) {
        Ok(c) => Some(c),
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        // no trimmed cache: the plain one is the fallback (the trimmed build's error is control
        // flow when it builds); when it does not, its error is the cause (rule 6), and a
        // cancellation or an unported step passes on as from the trimmed build
        Err(_) => match make_surface_cache(k, &surface, None::<EntityRef>) {
            Ok(_) => None,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => {
                return Err(Failure::new(OP, IntersectFailure::SurfaceCacheNotBuilt)
                    .caused_by(e)
                    .into_error())
            }
        },
    };

    // Project Point to Face->Surface, point testing off (every solution is kept
    // without classifying it against the trim boundaries)
    let xsect_tol_3d = xsect_tol_3d_from_zones(k, src_zone_tol_3d, face_zone_tol_3d);
    let solve = |tol: f64| {
        surface.global_point_solve_point_test_off::<NoObject>(
            k,
            Some(NoObject),
            &uv_domain,
            SolverOperation::Intersect,
            point,
            tol,
            None,
            SolutionRequested::All,
        )
    };
    let mut solutions = solve(src_zone_tol_3d)?;

    // If global point solve fails, try again with a bigger tolerance.
    if solutions.is_empty() {
        // increased tol in hopes of a solution
        solutions = solve(10.0 * xsect_tol_3d)?;

        // If point still fails to project, give it one more try.
        if solutions.is_empty() {
            // additional increased tol in hopes of a solution
            solutions = solve(100.0 * xsect_tol_3d)?;
            // signal error and give up if point still fails to project
            if solutions.is_empty() {
                return Err(SolidError::intersect(OP, IntersectFailure::NoFoot));
            }
        }
    }

    // Find the best solution, and classify it to the face.
    let mut best_dist = crate::math::BIG_DOUBLE;
    let mut uv = Point2::new(0.0, 0.0);
    for sol in solutions.as_slice() {
        if sol.start.solution_value < best_dist {
            best_dist = sol.start.solution_value;
            let missing = || SolidError::invalid_input(OP, "point solve without parameters");
            uv = Point2::new(
                *sol.start.parameters.first().ok_or_else(missing)?,
                *sol.start.parameters.get(1).ok_or_else(missing)?,
            );
        }
    }

    // pFace->PointClassify(sUV, sSrcZoneTol3d, TRUE, TRUE, rPointClass) (status
    // ignored)
    ignored(point_classify(
        k,
        b,
        f,
        uv,
        point_class,
        PointClassifyOptions {
            src_zone_tol_3d,
            do_boundary_intersections: true,
            use_uv_classification: true,
            tgt_loops_only: false,
            tgt_loops: None,
            uv_space_okay: true,
            trim_cache: trim_cache.as_mut(),
        },
    ))?;

    // all done
    Ok(())
}

/// The tolerance within which two points of a classification curve coincide, in the
/// space the classification works in (`sm_GetXSectTol2dOr3d_ForClassifyPair`): for a
/// 3D curve the intersection tolerance of the two zone tolerances; for a UV curve on
/// `surface_1` the two tolerances mapped to UV space; for a UV curve without surface
/// `SM_EFF_ZERO_PARAM`.
///
/// # Errors
///
/// [`SolidError::Unported`] from the surface evaluation of `SmTol::MapTo2d`, and for
/// a curve of dimension other than 2 or 3 on a surface (`SmSurface::DropPoint`, unit
/// `surface.surface_p5`).
pub fn xsect_tol_2d_or_3d_for_classify_pair(
    k: &Kernel,
    src_curve: &Curve,
    surface_1: Option<&Surface>,
    src_curve_or_obj1_param: f64,
    src_curve_or_obj1_zone_tol_3d: f64,
    obj2_src_curve_param: f64,
    obj2_zone_tol_3d: f64,
) -> Result<f64> {
    // tolerance cases:
    if src_curve.dim() == 3 {
        // Curve3d
        Ok(xsect_tol_3d_from_zones(
            k,
            src_curve_or_obj1_zone_tol_3d,
            obj2_zone_tol_3d,
        ))
    } else if let Some(surface_1) = surface_1 {
        // Curve2d with m_cpSurface1
        let obj2_zone_tol_2d = zone_tol3d(
            k,
            map_to_2d_on_curve(
                k,
                obj2_zone_tol_3d,
                obj2_src_curve_param,
                src_curve,
                surface_1,
            )?,
        );
        let obj1_zone_tol_2d = zone_tol3d(
            k,
            map_to_2d_on_curve(
                k,
                src_curve_or_obj1_zone_tol_3d,
                src_curve_or_obj1_param,
                src_curve,
                surface_1,
            )?,
        );
        Ok(xsect_tol_3d_from_zones(
            k,
            obj1_zone_tol_2d,
            obj2_zone_tol_2d,
        ))
    } else {
        // Curve2d No m_cpSurface1
        Ok(xsect_tol3d(k, eff_zero_param()))
    }
}

// ---- callees in units not ported yet ---------------------------------------------------

/// `SmSurface::LocalPointSolve(domain, SM_SO_MINIMIZE, point, guess, found, sol)`:
/// the gap and UV point of the answer, if found.
fn surface_local_point_solve(
    k: &Kernel,
    surface: &Surface,
    point: Point3,
    guess: Point2,
) -> Result<Option<(f64, Point2)>> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    // (the status is ignored upstream, only bFoundAnswer is read)
    let Some(r) = ignored(surface.local_point_solve::<()>(
        k,
        &domain,
        SolverOperation::Minimize,
        point,
        guess,
    ))?
    else {
        return Ok(None);
    };
    if r.found {
        Ok(Some((
            r.solution.start.solution_value,
            Point2::new(r.solution.start.param(0)?, r.solution.start.param(1)?),
        )))
    } else {
        Ok(None)
    }
}

/// `SmSurface::ApproximateSize`: upstream ignores the status, leaving the size zero.
fn surface_approximate_size(k: &Kernel, surface: &Surface) -> Result<Vec2> {
    match surface.approximate_size(k, None) {
        Ok(size) => Ok(size),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        Err(_) => Ok(Vec2::ZERO),
    }
}

/// `SmSurface::GlobalPointSolve(domain, SM_SO_MINIMIZE, point, 0.001 * |size|, &maxDrop,
/// SM_SR_SINGLE, sols)` over the natural domain (`maxDrop` is `1.0`): the gap and UV
/// point of the first solution, if any. The status is ignored (`SmCurveClass.cpp:1045`
/// checks only the solution count), so a failed solve is an empty result. Upstream
/// switches the surface cache's point test off for the solve (`m_bPointTestEnabled`,
/// `:1040`), so its solutions are not classified against a face's trim boundaries
/// ([`Surface::global_point_solve_point_test_off`]).
fn surface_global_point_solve(
    k: &Kernel,
    surface: &Surface,
    size: Vec2,
    point: Point3,
) -> Result<Option<(f64, Point2)>> {
    let tol = 0.001 * size.length();
    let Some(bounded) = ignored(
        surface.global_point_solve_point_test_off_bounded::<crate::surface::surface::p4::NoObject>(
            k,
            Some(crate::surface::surface::p4::NoObject),
            &surface.natural_uv_domain_with_nurb(k)?,
            point,
            tol,
            1.0,
        ),
    )?
    else {
        return Ok(None);
    };
    if let Some(lower) = bounded.dropped_lower_bound {
        check_target_omission(lower, 1.0, tol)?;
    }
    Ok(bounded.solutions.as_slice().first().map(|s| {
        (
            s.start.solution_value,
            Point2::new(
                s.start.parameters.first().copied().unwrap_or(0.0),
                s.start.parameters.get(1).copied().unwrap_or(0.0),
            ),
        )
    }))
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
