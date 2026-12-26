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
pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p1::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p1::*;
use crate::methods::*;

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
const OP_TOUCH: &str = "intersect::curve_class::p1::get_winding_count";
const OP_XSECT: &str = "intersect::curve_class::p1::set_xsect_curve_through_point";
const OP_APPLY: &str = "intersect::curve_class::p1::apply_point_solution";

/// `SmCurveClassification::GetTypeString`.
pub const CURVE_CLASSIFICATION_TYPE_STRING: &str = "SmCurveClassification_TYPE";

/// The touches of `touches` connected to `connected_to`, in order
/// (`SmTouchData::GetConnectedTouches`; upstream's count is the length).
#[must_use]
pub fn get_connected_touches<O: PartialEq + Copy>(
    connected_to: Option<O>,
    touches: &[TouchData<O>],
) -> Vec<TouchData<O>> {
    // for every touch
    touches
        .iter()
        .filter(|t| t.connected_to == connected_to)
        .copied()
        .collect()
}

use crate::error::intersect::IntersectFailure;

/// Filters a consumer's working touch list to transverse crossings
/// (`SmTouchData::RemoveNonCrossings`): the end directions are normalised (a pole or
/// lamina end is [`CrvDirOnFaceType::Out`]; an unused seam image,
/// [`CrvDirOnFaceType::SeamNoEdgeuse`], takes its inward neighbour's direction), each
/// `X/ON ... ON/Y` run is joined into `X/Y`, and every arrive/depart pair with the same
/// direction on both sides (same-side tangencies, struts, cracks, coincident touches)
/// is removed. The original encounter list is the caller's to keep.
///
/// # Errors
///
/// [`IntersectFailure::TouchesUnpaired`] (status `SM_ERR_ASSERT_FAILURE`) for an
/// odd-length list (`AERN`).
pub fn remove_non_crossings<O: Copy>(touches: &mut Vec<TouchData<O>>) -> Result<()> {
    let mut count = touches.len();
    if count == 0 {
        return Ok(());
    }
    if count % 2 != 0 {
        return Err(SolidError::intersect(
            "intersect::curve_class::remove_non_crossings",
            IntersectFailure::TouchesUnpaired { count },
        ));
    }
    let at = |touches: &[TouchData<O>], i: usize| -> Result<TouchData<O>> {
        touches.get(i).copied().ok_or_else(|| {
            SolidError::invalid_input(
                "intersect::curve_class::remove_non_crossings",
                "touch index out of range",
            )
        })
    };

    let put = |touches: &mut Vec<TouchData<O>>, i: usize, t: TouchData<O>| {
        if let Some(slot) = touches.get_mut(i) {
            *slot = t;
        }
    };

    // Normalize endpoint directions: poles/lamina are outside, while an unused
    // seam image matches its inward neighbor and does not create a crossing.
    for end in 0..2 {
        let index = if end == 0 { 0 } else { count - 1 };
        let neighbour = if end == 0 { 1 } else { count - 2 };
        let dir = at(touches, index)?.loop_dir;
        let new_dir = match dir {
            CrvDirOnFaceType::Pole | CrvDirOnFaceType::PoleNoVertex | CrvDirOnFaceType::Lamina => {
                CrvDirOnFaceType::Out
            }
            CrvDirOnFaceType::SeamNoEdgeuse => at(touches, neighbour)?.loop_dir,
            other => other,
        };
        if let Some(t) = touches.get_mut(index) {
            t.loop_dir = new_dir;
        }
    }

    // Join X/ON ... ON/Y into X/Y without counting the coincident interval.
    let mut write = 1;
    let mut read = 1;
    while read + 1 < count {
        let (a, b) = (at(touches, read)?, at(touches, read + 1)?);
        if a.loop_dir != CrvDirOnFaceType::On && b.loop_dir != CrvDirOnFaceType::On {
            put(touches, write, a);
            write += 1;
            put(touches, write, b);
            write += 1;
        }
        read += 2;
    }
    let last = at(touches, count - 1)?;
    put(touches, write, last);
    write += 1;
    count = write;
    write = 0;
    // Keep only arrival/departure changes; discard same-side tangencies,
    // struts, cracks, and entirely coincident touches.
    let mut read = 0;
    while read < count {
        let (a, b) = (at(touches, read)?, at(touches, read + 1)?);
        if a.loop_dir != b.loop_dir {
            put(touches, write, a);
            write += 1;
            put(touches, write, b);
            write += 1;
        }
        read += 2;
    }
    touches.truncate(write);
    Ok(())
}

/// The winding count of a single loop's touch list (`SmTouchData::GetWindingCount`):
/// the number of unmatched in/out and out/in arrive/depart pairs, and
/// [`OrientType::Opposite`] (`SM_OT_LOWERDOMAIN`) for more in/out pairs,
/// [`OrientType::Same`] (`SM_OT_UPPERDOMAIN`) for more out/in pairs, else
/// [`OrientType::Unknown`].
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a list of odd length (upstream reads past its end).
pub fn get_winding_count<O>(touches: &[TouchData<O>]) -> Result<(u64, OrientType)> {
    if touches.len() % 2 != 0 {
        return Err(SolidError::invalid_input(
            OP_TOUCH,
            "touch list of odd length",
        ));
    }

    // init locals and output
    let mut in_out_cnt: u64 = 0;
    let mut out_in_cnt: u64 = 0;

    // for every touch
    for pair in touches.chunks_exact(2) {
        let (Some(a), Some(d)) = (pair.first(), pair.get(1)) else {
            continue;
        };
        if a.loop_dir == CrvDirOnFaceType::In && d.loop_dir == CrvDirOnFaceType::Out {
            in_out_cnt += 1;
        }
        if a.loop_dir == CrvDirOnFaceType::Out && d.loop_dir == CrvDirOnFaceType::In {
            out_in_cnt += 1;
        }
    }

    // all done - return WindingCount = unpaired In/Out to Out/In touches
    let orient = match in_out_cnt.cmp(&out_in_cnt) {
        core::cmp::Ordering::Greater => OrientType::Opposite,
        core::cmp::Ordering::Less => OrientType::Same,
        core::cmp::Ordering::Equal => OrientType::Unknown,
    };

    // smos_Labs(lInOutCnt - lOutInCnt) of the unsigned difference
    Ok((in_out_cnt.abs_diff(out_in_cnt), orient))
}

/// Not upstream: whether `point` lies in the uncertainty region of `curve` about its point
/// at the parameter `at` (docs/booleans.md, "Seams and poles"): the surfaces' angle
/// leaves the curve unsure across itself, not along itself, so the region reaches `across`
/// across the curve's tangent there and `own` along it. A point is outside only where
/// that is proved: each distance is taken less the rounding of the difference it is read
/// from. Where the curve has no tangent the region is the ball of `own`.
///
/// # Errors
///
/// Those of the curve's evaluation.
pub fn in_reach_region(
    k: &Kernel,
    curve: &Curve,
    at: f64,
    point: Vec3,
    own: f64,
    across: f64,
) -> Result<bool> {
    let values = curve.evaluate(k, at, 1, true, false)?;
    let (Some(&on_curve), Some(&tangent)) = (values.first(), values.get(1)) else {
        return Err(missing_defect(OP_CC, EVAL_1ST));
    };
    let w = point - on_curve;
    let rounding = gamma(8) * (point.length() + on_curve.length());
    let distance = w.length();
    let speed = tangent.length();
    if !(speed.is_finite() && speed > 0.0) {
        return Ok(distance - rounding <= own);
    }
    let along = (w.dot(tangent) / speed).abs();
    let off = (distance * distance - along * along).max(0.0).sqrt();
    Ok(along - rounding <= own && off - rounding <= across)
}

/// How `SetPointClassParameters` reaches the classifications' objects: read-only, or
/// with topology the point solves may change.
pub trait PointParams<O> {
    type Geometry: ClassGeometry<O>;
    fn geometry(&self) -> &Self::Geometry;
    /// `pc.ComputePointParameters(point)`.
    fn compute(&mut self, k: &Kernel, pc: &mut PointClassification<O>, point: Point3)
        -> Result<()>;
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep1<O: ClassObject + 'static>: Sized {
    fn map_objects<P: ClassObject + 'static>(
        &self,
        f: &mut dyn FnMut(O) -> Result<P>,
    ) -> Result<CurveClassification<P>>;
    fn set_point_class_parameters_in(
        &mut self,
        k: &Kernel,
        access: &mut impl PointParams<O>,
        set_mids: bool,
    ) -> Result<()>;
    fn find_best_squeeze_end(&mut self, index: usize) -> Result<IntervalPosition>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep1<O> for CurveClassification<O> {
    /// The same classification with every object handle (the curves, surfaces, face,
    /// target loops, other classification and the intervals' point classifications'
    /// objects) replaced by `f` of it: a change of handle type, no new state.
    ///
    /// # Errors
    ///
    /// Those of `f`.
    fn map_objects<P: ClassObject + 'static>(
        &self,
        f: &mut dyn FnMut(O) -> Result<P>,
    ) -> Result<CurveClassification<P>> {
        let mut data = Vec::new();
        for d in &self.data {
            data.push(CurveInterval {
                interval: d.interval,
                start: d.start.map_objects(&mut *f)?,
                mid: d.mid.map_objects(&mut *f)?,
                end: d.end.map_objects(&mut *f)?,
            });
        }
        let mut tgt_loops = Vec::new();
        for l in &self.tgt_loops {
            tgt_loops.push(f(*l)?);
        }
        Ok(CurveClassification {
            is_curve_owned: self.is_curve_owned,
            curve: self.curve.map(&mut *f).transpose()?,
            src_zone_tol_3d: self.src_zone_tol_3d,
            uv_curve1: self.uv_curve1.map(&mut *f).transpose()?,
            is_curve_current: self.is_curve_current,
            surface1: self.surface1.map(&mut *f).transpose()?,
            surface2: self.surface2.map(&mut *f).transpose()?,
            doing_cross_hatch: self.doing_cross_hatch,
            doing_fillets: self.doing_fillets,
            ok_to_set_tolerance: self.ok_to_set_tolerance,
            source_reach: self.source_reach,
            source_edge_zone: self.source_edge_zone,
            native_material_face: self.native_material_face.map(&mut *f).transpose()?,
            native_foreign_support: self
                .native_foreign_support
                .map(|s| {
                    f(s.classified_face).map(|face| NativeForeignSupport {
                        classified_face: face,
                        support: s.support,
                        zone: s.zone,
                    })
                })
                .transpose()?,
            seam_hint: self
                .seam_hint
                .map(|(h, s)| f(h).map(|h| (h, s)))
                .transpose()?,
            tangency_partner: self.tangency_partner.map(&mut *f).transpose()?,
            own_edge: self.own_edge.map(&mut *f).transpose()?,
            tgt_loops_only: self.tgt_loops_only,
            tgt_loops,
            other_classification: self.other_classification.map(&mut *f).transpose()?,
            face: self.face.map(&mut *f).transpose()?,
            uv_curve2: self.uv_curve2.map(&mut *f).transpose()?,
            ti: self.ti.map(&mut *f).transpose()?,
            interval: self.interval,
            data,
            allocated: self.allocated,
            ignore_tangency: self.ignore_tangency,
        })
    }

    fn set_point_class_parameters_in(
        &mut self,
        k: &Kernel,
        access: &mut impl PointParams<O>,
        set_mids: bool,
    ) -> Result<()> {
        let num_cis = self.data.len();
        let mut ret: Result<()> = Ok(());
        let mut pt = Vec3::UNDEF;

        // record a failing status, propagate Unported at once
        let mut record = |r: Result<()>| -> Result<()> {
            match r {
                Ok(()) => Ok(()),
                Err(e) if e.is_unported_or_cancelled() => Err(e),
                Err(e) => {
                    ret = Err(e);
                    Ok(())
                }
            }
        };

        for ii in 0..num_cis {
            // Start:
            let start_set = self.at(ii)?.start.are_parameters_set();
            if !start_set {
                if ii == 0 {
                    let param = self.at(ii)?.interval.min();
                    match self
                        .curve_geometry(access.geometry())?
                        .evaluate_point(k, param)
                    {
                        Ok(p) => pt = p,
                        Err(e) => record(Err(e))?,
                    }
                    let r = access.compute(k, &mut self.at_mut(ii)?.start, pt);
                    record(r)?;
                } else {
                    let prev_end = self.at(ii - 1)?.end;
                    self.at_mut(ii)?.start = prev_end;
                }
            }

            // End:
            if !self.at(ii)?.end.are_parameters_set() {
                let param = self.at(ii)?.interval.max();
                match self
                    .curve_geometry(access.geometry())?
                    .evaluate_point(k, param)
                {
                    Ok(p) => pt = p,
                    Err(e) => record(Err(e))?,
                }
                let r = access.compute(k, &mut self.at_mut(ii)?.end, pt);
                record(r)?;
            }

            // Mid:
            if set_mids && !self.at(ii)?.mid.are_parameters_set() {
                let param = self.at(ii)?.interval.mid();
                match self
                    .curve_geometry(access.geometry())?
                    .evaluate_point(k, param)
                {
                    Ok(p) => pt = p,
                    Err(e) => record(Err(e))?,
                }
                let r = access.compute(k, &mut self.at_mut(ii)?.mid, pt);
                record(r)?;
            }
        } // End for each CurveInterval

        ret
    }

    /// Which end of interval `index` to squeeze out (`FindBestSqueezeEnd`): the end
    /// classified to the more general object kind (the first interval's start, or the
    /// last interval's end, then takes the other end's classification), else the end
    /// with the larger gap.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index >= size()`.
    fn find_best_squeeze_end(&mut self, index: usize) -> Result<IntervalPosition> {
        let last = self.data.len().saturating_sub(1);
        let ivl = self.at_mut(index)?;
        let start_class = ivl.start.point_class().code();
        let end_class = ivl.end.point_class().code();

        // when startPoint is more general than endPoint - squeeze startPoint
        if start_class < end_class {
            // When squeezing the first interval - set startPointClass = endPointClass
            if index == 0 {
                ivl.start = ivl.end;
            }
            return Ok(IntervalPosition::Start);
        }
        // when endPoint is more general than startPoint - squeeze endPoint
        else if start_class > end_class {
            // when squeezing the last interval - set endPointClass = startPointClass
            if index == last {
                ivl.end = ivl.start;
            }
            return Ok(IntervalPosition::End);
        }

        // arrive here when both endPoints classifiy to the same type of topology

        // squeeze the end with the greatest deviation
        Ok(if ivl.start.deviation() > ivl.end.deviation() {
            IntervalPosition::Start
        } else {
            IntervalPosition::End
        })
    }
}

/// The zone tolerance of an interval's interior object, the system zone tolerance for
/// no interval (`SmTol::GetObjZoneTol3d(const SmCurveInterval*)`).
///
/// # Errors
///
/// Those of [`PointClassification::obj_zone_tol_3d`].
pub fn interval_obj_zone_tol_3d<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    interval: Option<&CurveInterval<O>>,
) -> Result<f64> {
    match interval {
        Some(i) => i.mid.obj_zone_tol_3d(k, geometry),
        None => Ok(zone_tol_3d(k, SmallTopoType::NormalSize)),
    }
}

/// `SmTol::GetZoneTol3d(const SmSurface*)`: the tolerance of the surface's face, the
/// system zone tolerance for a surface without one.
fn surface_zone_tol_3d(k: &Kernel, surface: &Surface) -> Result<f64> {
    crate::surface::surface::p1::zone_tol_3d(k, surface)
}

// ---- static helpers -----------------------------------------------------------------------

/// `surface` evaluating out of bounds when it is an `SmBSplineSurface` kind
/// (`SmTemporaryChangeValue<SmBoolean>(GetOutOfBoundsEnabled(), TRUE)`): upstream changes
/// the flag on the surface itself, so this is an evaluation copy with the flag set
/// ([`with_out_of_bounds_enabled`]: knots exactly as they are, owner kept), not the copy
/// constructor, whose knot fix-up can move near-coincident knots; the surface itself
/// when nothing changes.
///
/// # Errors
///
/// Those of [`Surface::clone_for_evaluation`] (a geometry graph nested too deep).
pub fn out_of_bounds(surface: &Surface) -> Result<Cow<'_, Surface>> {
    Ok(match with_out_of_bounds_enabled(surface)? {
        Some(copy) => Cow::Owned(copy),
        None => Cow::Borrowed(surface),
    })
}

/// `SmSurface::Evaluate(uv, 1, 1, TRUE, TRUE, TRUE, vals)` (status ignored upstream):
/// `vals[i][j]`, the upper half; `[1][1]` and the values of a failed evaluation stay
/// undefined.
fn surface_evaluate_11(k: &Kernel, surface: &Surface, uv: Vec2) -> Result<(bool, [[Vec3; 2]; 2])> {
    let mut vals = [[Vec3::UNDEF; 2]; 2];
    let r = surface.evaluate(
        k,
        uv,
        1,
        1,
        EvaluateFlags {
            only_upper_half: true,
            ..EvaluateFlags::default()
        },
    );
    let Some(d) = ignored(r)? else {
        return Ok((false, vals));
    };
    let at = |i: usize, j: usize| d.get(i).and_then(|r| r.get(j)).copied();
    for (i, j) in [(0, 0), (0, 1), (1, 0)] {
        if let (Some(v), Some(slot)) = (at(i, j), vals.get_mut(i).and_then(|r| r.get_mut(j))) {
            *slot = v;
        }
    }
    Ok((true, vals))
}

/// The `SmBSplineCurve` part of a curve (`IsKindOf(SmBSplineCurve_TYPE)` and the cast).
fn bspline_part_mut(curve: &mut Curve) -> Option<&mut BSplineCurve> {
    match curve.kind_mut() {
        CurveKind::BSpline(c) => Some(c),
        CurveKind::Ellipse(c) => Some(c.base_mut()),
        CurveKind::Hyperbola(c) => Some(c.base_mut()),
        CurveKind::Parabola(c) => Some(c.base_mut()),
        CurveKind::Line(c) => Some(c.base_mut()),
        _ => None,
    }
}

/// The result of [`set_xsect_curve_through_point`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct XSectThroughPoint {
    /// `SM_SUCCESS` (`true`) or `SM_ERR` (`false`; "the curve was not set up to be
    /// tweaked", not a failure the caller must stop on).
    pub success: bool,
    /// `bModifiedCurve`: the curves were edited to pass through the point.
    pub modified_curve: bool,
    /// `dParam` out: the curve parameter of the intersection point.
    pub param: f64,
    /// `dDeviation`: the distance from the point to the curve (`None` when upstream
    /// leaves it unwritten).
    pub deviation: Option<f64>,
    /// `bSet3DPoint`: `point_3d` was set from the first surface.
    pub set_3d_point: bool,
    /// `*p3DPoint` out: the intersection point (the caller's value unless set).
    pub point_3d: Point3,
}

/// Makes a surf/surf intersection curve (and its UV trim curves) pass through the
/// surf/surf/surf intersection point given by `uv_points` on `surfaces`
/// (`sm_SetXSectCurveThroughPoint`): the point is the first surface's point there;
/// it is projected onto the curve near `param`, and when that is farther than the
/// intersection tolerance and the surfaces' intersection tangent is defined and nearly
/// parallel to the curve, a B-spline curve gets a through point
/// ([`BSplineCurve::set_intersection_curve_through_point`]). `point_3d` is the caller's
/// value of the output point.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for fewer than two UV points with two surfaces
/// (upstream reads past them); [`SolidError::Unported`] for a surface owned by a face
/// (its zone tolerance).
pub fn set_xsect_curve_through_point(
    k: &Kernel,
    src_curve: &mut Curve,
    curve_zone_tol_3d: f64,
    uv_curves: &mut [BSplineCurve],
    surfaces: &[&Surface],
    uv_points: &[Vec2],
    param: f64,
    point_3d: Point3,
) -> Result<XSectThroughPoint> {
    // init outputs - curve not modified
    let mut out = XSectThroughPoint {
        success: false,
        modified_curve: false,
        param,
        deviation: None,
        set_3d_point: false,
        point_3d,
    };

    // check state
    let ok_inputs = uv_curves.len() <= surfaces.len()
        && surfaces.len() >= 2
        && surfaces.len() == uv_points.len();

    // 1st the surface evaluations and setting p3DPoint
    let (Some(s0), Some(s1)) = (surfaces.first(), surfaces.get(1)) else {
        return Ok(out);
    };
    let (Some(&uv0), Some(&uv1)) = (uv_points.first(), uv_points.get(1)) else {
        return Err(SolidError::invalid_input(
            OP_XSECT,
            "fewer UV points than surfaces",
        ));
    };

    // temporarily allow out of bound evaluations for surface[0], surface[1]
    let (orig0, orig1) = (*s0, *s1);
    let s0 = out_of_bounds(orig0)?;
    let s1 = out_of_bounds(orig1)?;

    // evaluate each surface at the given intersection parameter points
    let (ok0, mut surf_val0) = surface_evaluate_11(k, &s0, uv0)?;
    let (_, mut surf_val1) = surface_evaluate_11(k, &s1, uv1)?;

    // tolerances
    let xsect_obj_zone_tol_3d = max2(
        surface_zone_tol_3d(k, orig0)?,
        surface_zone_tol_3d(k, orig1)?,
    );
    let xsect_tol_3d = xsect_tol_3d_from_zones(k, curve_zone_tol_3d, xsect_obj_zone_tol_3d);
    // (sXSectTol3dSq only feeds a warning)
    let ang_bound_rad = 6.0 * ang_tol_rad();
    let scaled_zero = eff_zero();

    // let surf/surf/surf xsect point = pSurface[0] evaluation
    if ok0 {
        out.set_3d_point = true;
        out.point_3d = surf_val0[0][0];
    }

    // Abort when inputs are confused (after setting output variables).
    if !ok_inputs {
        return Ok(out);
    }

    // project p3DPoint onto pSrcCurve3d to get its param value
    let natural = src_curve.natural_interval();
    out.param = natural.clamp_value(out.param);
    let projection = ignored(src_curve.local_point_solve::<usize>(
        k,
        &natural,
        SolverOperation::Minimize,
        out.point_3d,
        &PointSolveOptions::default(),
        out.param,
    ))?;

    // when the point fails to project to the curve
    let Some((true, projection)) = projection else {
        return Ok(out);
    };

    // grab the projected point's curve param and curve/point deviation values
    out.param = projection.start.param(0)?;
    let deviation = projection.start.solution_value;
    out.deviation = Some(deviation);

    // Note: sXSectTol3d = XSectTol3d(CurveSrcZoneTol3d,Surface)
    if deviation < xsect_tol_3d {
        out.success = true;
        return Ok(out);
    }

    // evaluate the curve at the param value for pos and tangent information
    let src_crv_pt = curve_evaluate_1(k, src_curve, out.param)?;

    surf_val0[1][0] = surf_val0[1][0].unitize_or_z();
    surf_val0[0][1] = surf_val0[0][1].unitize_or_z();
    surf_val1[1][0] = surf_val1[1][0].unitize_or_z();
    surf_val1[0][1] = surf_val1[0][1].unitize_or_z();
    let norm1 = surf_val0[1][0].cross(surf_val0[0][1]);
    let norm2 = surf_val1[1][0].cross(surf_val1[0][1]);
    let mut xsect_tangent = norm1.cross(norm2);

    // skip curve modification when the throughPoint is close enough to a tangent
    // surf/surf intersection point that the tangent vector can't easily be computed
    if xsect_tangent.length_squared() <= 100.0 * scaled_zero {
        out.success = true;
        return Ok(out);
    }

    // ensure Tangent direction is same as curve's direction
    if xsect_tangent.dot(src_crv_pt[1]) < 0.0 {
        xsect_tangent = -xsect_tangent;
    }

    // Surf/Surf XSectLine Tang direction is not nearly parallel to pSrcCurve3d's tangent
    let tang_angle = xsect_tangent.angle_between(src_crv_pt[1]).unwrap_or(0.0);
    if tang_angle > ang_bound_rad {
        out.success = true;
        return Ok(out);
    }

    // unitize the tangent vector
    xsect_tangent = xsect_tangent.unitize_or_z();

    // insert throughPoint=p3DPoint (tangent=sXSectTangent3d) at dParam into pSrcCurve3d
    if let Some(bs) = bspline_part_mut(src_curve) {
        let uv_opts: Vec<Option<Vec2>> = uv_points.iter().copied().map(Some).collect();
        // the surfaces as evaluated here (upstream passes the surfaces themselves, the
        // first two with out-of-bounds evaluation on): evaluation copies, exact knots
        let evaluators: Vec<Surface> = surfaces
            .iter()
            .enumerate()
            .map(|(i, s)| match i {
                0 => s0.as_ref().clone_for_evaluation(),
                1 => s1.as_ref().clone_for_evaluation(),
                _ => s.clone_for_evaluation(),
            })
            .collect::<Result<_>>()?;
        let mut new_param = out.param;
        let r = bs.set_intersection_curve_through_point(
            k,
            &mut new_param,
            out.point_3d,
            Some(xsect_tangent),
            uv_curves,
            &evaluators,
            &uv_opts,
            0.001,
        );
        out.param = new_param;
        // When Successful - reset dDeviation
        match ignored(r)? {
            Some(modified) => {
                out.modified_curve = modified;
                out.deviation = Some(0.0);
            }
            None => out.modified_curve = false,
        }
    }

    // all done - succesfully
    out.success = true;
    Ok(out)
}

/// `sm_SetXSectEdgeThroughPoint`: [`set_xsect_curve_through_point`] for edge `e` of the
/// B-rep `b` and all of its UV trim curves: `through_point` is projected onto the edge curve
/// over the edge interval near `param`; when the two surfaces at `uv_points` meet
/// there within the intersection tolerance and their intersection tangent is defined
/// and within six angular tolerances of the curve tangent, a B-spline edge curve
/// farther than a two-thousandth of the edge tolerance gets a through point
/// ([`BSplineCurve::set_intersection_curve_through_point`], minimum span `1e-6`, no UV
/// curves: upstream resets those arrays before the call). An edge curve and interval
/// that were common get the curve's knots rescaled back to the edge interval, and the
/// edge uses' (now obsolete) UV trim curves are deleted. `surfaces` must not borrow
/// from `b` (copy face surfaces first).
///
/// The result's `success` is `false` for upstream's `SM_ERR` ("not set up to be
/// tweaked"); `point_3d` is `through_point` and `set_3d_point` is `false`.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge without curve (upstream dereferences it);
/// those of the edge reads and [`SolidError::Unported`] from the callees.
pub fn set_xsect_edge_through_point_in(
    k: &Kernel,
    b: &mut crate::topology::Brep,
    e: crate::topology::EdgeId,
    through_point: Point3,
    surfaces: &[&Surface],
    uv_points: &[Vec2],
    param: f64,
) -> Result<XSectThroughPoint> {
    use crate::topology::edge;
    use crate::topology::edgeuse::p1::{set_uv_trim_curve, UvTrimCurveArg};
    const OP: &str = "intersect::curve_class::p1::set_xsect_edge_through_point_in";

    // init outputs - curve not modified
    let mut out = XSectThroughPoint {
        success: false,
        modified_curve: false,
        param,
        deviation: None,
        set_3d_point: false,
        point_3d: through_point,
    };

    // locals
    let curve_zone_tol_3d = edge::tolerance(b, e)?;
    // pEdge->GetFaces(aFace): only feeds the UV curve arrays upstream resets below
    let _faces = edge::faces(b, e, None)?;
    let mut edge_interval = edge::interval(b, e)?;
    let mut curve_interval = edge::curve(b, e)?
        .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?
        .natural_interval();
    let common_curve_edge_interval =
        edge_interval.min() == curve_interval.min() && edge_interval.max() == curve_interval.max();

    // check state - given or found valid pointers to edge, curve, points, and surfaces
    if surfaces.len() < 2 || uv_points.len() != surfaces.len() {
        return Ok(out);
    }
    let (Some(&orig0), Some(&orig1), Some(&uv0), Some(&uv1)) = (
        surfaces.first(),
        surfaces.get(1),
        uv_points.first(),
        uv_points.get(1),
    ) else {
        return Ok(out);
    };

    // project pThroughPoint onto pCurve (status ignored; no answer is SM_ERR)
    let projection = {
        let src_curve = edge::curve(b, e)?
            .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
        ignored(src_curve.local_point_solve::<usize>(
            k,
            &edge_interval,
            SolverOperation::Minimize,
            through_point,
            &PointSolveOptions::default(),
            out.param,
        ))?
    };
    let Some((true, projection)) = projection else {
        return Ok(out);
    };

    // grab the projected point's param and deviaton values
    out.param = projection.start.param(0)?;
    let solution_value = projection.start.solution_value;
    out.deviation = Some(solution_value);

    // evaluate the curve at the param value for pos and tangent information
    let src_crv_pt = {
        let src_curve = edge::curve(b, e)?
            .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
        curve_evaluate_1(k, src_curve, out.param)?
    };

    // temporarily allow out of bound evaluations for surface[0], surface[1]
    let s0 = out_of_bounds(orig0)?;
    let s1 = out_of_bounds(orig1)?;
    let (_, mut surf_val0) = surface_evaluate_11(k, &s0, uv0)?;
    let (_, mut surf_val1) = surface_evaluate_11(k, &s1, uv1)?;

    // tolerances
    let xsect_tol_3d = xsect_tol_3d_from_zones(
        k,
        curve_zone_tol_3d,
        max2(
            surface_zone_tol_3d(k, orig0)?,
            surface_zone_tol_3d(k, orig1)?,
        ),
    );
    let xsect_tol_3d_sq = xsect_tol_3d * xsect_tol_3d;
    let scaled_zero = eff_zero();
    let ang_bound_rad = 6.0 * ang_tol_rad();

    // check state - surface xsect projections are near one another
    if through_point.distance_squared(surf_val0[0][0]) > xsect_tol_3d_sq
        || through_point.distance_squared(surf_val1[0][0]) > xsect_tol_3d_sq
        || surf_val0[0][0].distance_squared(surf_val1[0][0]) > xsect_tol_3d_sq
    {
        return Ok(out);
    }

    // set through point tangent = cross(surf1Normal,surf2Normal)
    surf_val0[1][0] = surf_val0[1][0].unitize_or_z();
    surf_val0[0][1] = surf_val0[0][1].unitize_or_z();
    surf_val1[1][0] = surf_val1[1][0].unitize_or_z();
    surf_val1[0][1] = surf_val1[0][1].unitize_or_z();
    let norm1 = surf_val0[1][0].cross(surf_val0[0][1]);
    let norm2 = surf_val1[1][0].cross(surf_val1[0][1]);
    let mut xsect_tangent = norm1.cross(norm2);

    if xsect_tangent.length_squared() <= scaled_zero {
        // the surfaces are tangent at this point: Let tangent = CurrentCurveTangent
        xsect_tangent = src_crv_pt[1];
    }

    // ensure Tangent direction is same as curve's direction
    if xsect_tangent.dot(src_crv_pt[1]) < 0.0 {
        xsect_tangent = -xsect_tangent;
    }

    // skip curve modification when the throughPoint is close enough to a tangent
    // surf/surf intersection point that the tangent vector can't easily be computed
    let tang_angle = xsect_tangent.angle_between(src_crv_pt[1]).unwrap_or(0.0);
    if xsect_tangent.length_squared() <= scaled_zero || tang_angle > ang_bound_rad {
        out.success = true;
        return Ok(out);
    }

    // unitize the tangent vector
    xsect_tangent = xsect_tangent.unitize_or_z();

    // force the 3DCurve to interpolate the point
    let is_bspline = {
        let src_curve = b
            .edge_mut(e)?
            .curve
            .as_mut()
            .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
        bspline_part_mut(src_curve).is_some()
    };
    if is_bspline && solution_value > curve_zone_tol_3d / 2000.0 {
        // GWC:EXPERIMENT - the UV trim curve, surface and UV point arrays are reset
        // before the call: only the 3D curve is edited
        let minimum_span_percent = 1.0e-6;
        let mut new_param = out.param;
        let r = {
            let src_curve = b
                .edge_mut(e)?
                .curve
                .as_mut()
                .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
            let Some(bs) = bspline_part_mut(src_curve) else {
                return Err(SolidError::invalid_input(
                    OP,
                    "edge curve is not a B-spline",
                ));
            };
            bs.set_intersection_curve_through_point(
                k,
                &mut new_param,
                through_point,
                Some(xsect_tangent),
                &mut [],
                &[] as &[Surface],
                &[],
                minimum_span_percent,
            )
        };
        out.param = new_param;

        // If the curve was not changed, then we're done.
        let modified = match r {
            Ok(m) => m,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            Err(_) => false,
        };
        out.modified_curve = modified;
        if !modified {
            out.success = true;
            return Ok(out);
        }

        // restore common curve/edge interval if its stopped being common by scaling
        // the curve's parameterization
        edge_interval = edge::interval(b, e)?;
        curve_interval = edge::curve(b, e)?
            .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?
            .natural_interval();
        let (e_min, e_max) = (edge_interval.min(), edge_interval.max());
        let (c_min, c_max) = (curve_interval.min(), curve_interval.max());
        if common_curve_edge_interval
            && ((e_min - c_min).abs() > scaled_zero || (e_max - c_max).abs() > scaled_zero)
        {
            // change the parameter values of every pSrcCurve3d knot (the UV trim
            // curve array is empty)
            let src_curve = b
                .edge_mut(e)?
                .curve
                .as_mut()
                .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
            if let Some(bs) = bspline_part_mut(src_curve) {
                bs.scale_knot_vector(e_min, e_max)?;
            }
        }

        // reset the deviation value
        out.deviation = Some(0.0);

        // GWC:CHANGE_SSSUVTRIMCURVE - remove obsolete UVTrimCurves from edge->Edgeuses
        for eu in edge::edgeuses(b, e, None, None)? {
            ignored(set_uv_trim_curve(
                b,
                eu,
                UvTrimCurveArg::Null,
                0.0,
                true,
                None,
            ))?;
        }

        // inform the public that the curves were updated
        out.modified_curve = true;
    }

    // all done - successfully
    out.success = true;
    Ok(out)
}

/// The inputs of [`apply_point_solution`] other than the curves and the solution.
#[derive(Debug, Clone, Copy)]
pub struct ApplyPointSolutionInput<'a, O> {
    /// `SmTol::GetSrcZoneTol3d(pCurveClassification)` (see [`src_zone_tol_3d_of`]).
    pub src_zone_tol_3d: f64,
    /// `pEdge`: the edge, `None` to leave the edge curve alone.
    pub edge: Option<O>,
    /// `pEMate`: the edge's Boolean mate.
    pub emate: Option<O>,
    /// `pClassCurveSurface1`, `pClassCurveUVPoint1`.
    pub class_curve_surface1: Option<(&'a Surface, Point2)>,
    /// `pClassCurveSurface2`, `pClassCurveUVPoint2`.
    pub class_curve_surface2: Option<(&'a Surface, Point2)>,
    /// `pEdgeCurveSurface1`, `pEdgeCurveUVPoint1`.
    pub edge_curve_surface1: Option<(&'a Surface, Point2)>,
    /// `pEdgeCurveSurface2`, `pEdgeCurveUVPoint2`.
    pub edge_curve_surface2: Option<(&'a Surface, Point2)>,
}

/// The result of [`apply_point_solution`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean out-params
pub struct ApplyPointSolution {
    /// `SM_SUCCESS` (`true`) or `SM_ERR` (no surface point could be evaluated).
    pub success: bool,
    /// `rSSSPoint` out: the surf/surf/surf point (the caller's value unless set).
    pub sss_point: Point3,
    /// `bSSSPointFlag`: use the surf/surf/surf point.
    pub sss_point_flag: bool,
    /// `bModifiedCurve`: the classification curve was modified.
    pub modified_curve: bool,
    /// `bModifiedEdgeCurve`.
    pub modified_edge_curve: bool,
    /// `bModifiedMateCurve`.
    pub modified_mate_curve: bool,
    /// `dDeviation`: the largest curve / surf/surf/surf point distance.
    pub deviation: f64,
}

/// Moves a classification-curve / edge intersection onto the surf/surf/surf point of
/// its surfaces (`sm_ApplyPointSolution`): the point is the first available surface
/// point; the classification curve (when given; it needs both its surfaces) is made to
/// pass through it ([`set_xsect_curve_through_point`]) and the solution's first
/// parameter moves to it. `sss_point` is the caller's value of the output point.
///
/// # Errors
///
/// [`SolidError::Unported`] with an edge (`SmEdge::GetCurve`, unit `topology.edge`);
/// [`SolidError::InvalidInput`] for a classification curve without both of its
/// surfaces (upstream dereferences the missing one); those of
/// [`set_xsect_curve_through_point`].
pub fn apply_point_solution<O, S: Copy>(
    k: &Kernel,
    src_curve: Option<&mut Curve>,
    input: &ApplyPointSolutionInput<'_, O>,
    solution: &mut Solution<S>,
    sss_point: Point3,
) -> Result<ApplyPointSolution> {
    if input.edge.is_some() {
        // this entry point has no B-rep for the edge ([`apply_point_solution_in`] has)
        // DISPATCH GAP: SmEdge::GetCurve (topology.edge, green)
        // Proof (unreachable): B-rep-less entry point; library callers use the `_in` twin,
        // only difftest and a unit test call this one; 0 hits in the green difftest sweep.
        return Err(SolidError::unported("SmEdge::GetCurve", "topology.edge"));
    }
    apply_point_solution_impl(
        k,
        src_curve,
        input,
        input.emate.is_some(),
        None,
        solution,
        sss_point,
    )
}

/// The edges [`apply_point_solution_in`] moves through the surf/surf/surf point:
/// `pEdge` in `brep` and its Boolean mate `pEMate`.
#[derive(Debug)]
pub struct ApplyPointSolutionEdges<'b> {
    /// The B-rep of `pEdge`.
    pub brep: &'b mut crate::topology::Brep,
    /// `pEdge`.
    pub edge: crate::topology::EdgeId,
    /// `pEMate` and its B-rep (`None`: the edge's own B-rep), `None` for no mate.
    pub mate: Option<(
        Option<&'b mut crate::topology::Brep>,
        crate::topology::EdgeId,
    )>,
}

/// [`apply_point_solution`] over B-rep edges (`sm_ApplyPointSolution` with `pEdge`):
/// after the classification curve, the edge (and then its mate, `edges.mate`) is
/// made to pass through the surf/surf/surf point with
/// [`set_xsect_edge_through_point_in`] over the edge surfaces given, starting from the
/// solution's second parameter; that parameter moves to the edge's, and the mate's
/// guess is the edge parameter mapped through the edge and mate intervals. The edge
/// handles of `input` are ignored; `edges` names them. `input`'s surfaces must not
/// borrow from the B-reps (copy face surfaces first).
///
/// # Errors
///
/// Those of [`apply_point_solution`] (without its edge deferral) and of
/// [`set_xsect_edge_through_point_in`].
pub fn apply_point_solution_in<O, S: Copy>(
    k: &Kernel,
    src_curve: Option<&mut Curve>,
    input: &ApplyPointSolutionInput<'_, O>,
    edges: Option<ApplyPointSolutionEdges<'_>>,
    solution: &mut Solution<S>,
    sss_point: Point3,
) -> Result<ApplyPointSolution> {
    let has_edge = edges.is_some();
    apply_point_solution_impl(k, src_curve, input, has_edge, edges, solution, sss_point)
}

/// `sm_ApplyPointSolution`; `has_edge` is `pEdge || pEMate`.
fn apply_point_solution_impl<O, S: Copy>(
    k: &Kernel,
    src_curve: Option<&mut Curve>,
    input: &ApplyPointSolutionInput<'_, O>,
    has_edge: bool,
    edges: Option<ApplyPointSolutionEdges<'_>>,
    solution: &mut Solution<S>,
    sss_point: Point3,
) -> Result<ApplyPointSolution> {
    // init output
    let mut out = ApplyPointSolution {
        success: false,
        sss_point,
        sss_point_flag: false,
        modified_curve: false,
        modified_edge_curve: false,
        modified_mate_curve: false,
        deviation: 0.0,
    };

    // locals (pEdge->GetCurve() only feeds upstream's gwcUpdateEdges == FALSE branch)
    let src_zone_tol_3d = input.src_zone_tol_3d;
    let mut t_deviation = 0.0;

    // let rSSSPoint = pClassCurveSurface1 evaluation at the intersection point
    let has_src = src_curve.is_some();
    let eval = if let (true, Some((s, uv))) = (has_src, input.class_curve_surface1) {
        Some(s.evaluate_point(k, uv))
    } else if let (true, Some((s, uv))) = (has_src, input.class_curve_surface2) {
        Some(s.evaluate_point(k, uv))
    } else if let (true, Some((s, uv))) = (has_edge, input.edge_curve_surface1) {
        Some(s.evaluate_point(k, uv))
    } else {
        None
    };
    match eval {
        None => return Ok(out),
        Some(Ok(p)) => out.sss_point = p,
        Some(Err(e)) if e.is_unported_or_cancelled() => return Err(e),
        Some(Err(e)) if e.upstream_status() == Some(SM_ERR) => return Ok(out),
        Some(Err(_)) => {}
    }

    // set closest point on curve to surf/surf/surf intersection point
    if let Some(src_curve) = src_curve {
        // set up sm_SetXSectCurveThroughPoint arguments
        let param = solution.start.param(0)?; // init guess = curve/curve xsect solution
        let (Some((s1, uv1)), Some((s2, uv2))) =
            (input.class_curve_surface1, input.class_curve_surface2)
        else {
            return Err(SolidError::invalid_input(
                OP_APPLY,
                "classification curve without both surfaces",
            ));
        };

        // ensure surf/surf/surf solution is through point on classCurve
        let r = set_xsect_curve_through_point(
            k,
            src_curve,
            src_zone_tol_3d,
            &mut [],
            &[s1, s2],
            &[uv1, uv2],
            param,
            out.sss_point,
        )?;
        out.modified_curve = r.modified_curve;
        out.sss_point = r.point_3d;

        // inform the public - remove obsolete UVTrimCurves
        if out.modified_curve {
            out.sss_point_flag = true;
        }

        // move pSrcCurve3d parameter in rSolution to surf/surf/surf xsect point
        *solution.start.param_mut(0)? = r.param;

        // increase deviation to include distance to this curve from rSSSPoint
        if let Some(d) = r.deviation {
            t_deviation = d;
        }
        out.deviation = max2(out.deviation, t_deviation);
    }

    // set closest point on pEdge to surf/surf/surf intersection point
    if let Some(ApplyPointSolutionEdges { brep, edge, mate }) = edges {
        // set arguments for sm_SetXSectEdgeThroughPoint() call.
        let param = solution.start.param(1)?;
        let mut surfaces: Vec<&Surface> = Vec::new();
        let mut uv_points: Vec<Vec2> = Vec::new();
        if let Some((s, uv)) = input.edge_curve_surface1 {
            surfaces.push(s);
            uv_points.push(uv);
        }
        if let Some((s, uv)) = input.edge_curve_surface2 {
            surfaces.push(s);
            uv_points.push(uv);
        }

        // fix the pEdge and its UVTrimCurves - edge is only modified if it is piecewise C0
        let r = set_xsect_edge_through_point_in(
            k,
            brep,
            edge,
            out.sss_point,
            &surfaces,
            &uv_points,
            param,
        )?;
        out.modified_edge_curve = r.modified_curve;
        if let Some(d) = r.deviation {
            t_deviation = d;
        }

        // move pEdge parameter in rSolution to surf/surf/surf xsect point
        *solution.start.param_mut(1)? = r.param;

        // increase deviation to include distance to this edge from rSSSPoint
        out.deviation = max2(out.deviation, t_deviation);

        // inform the public - remove obsolete UVTrimCurves
        if out.modified_edge_curve {
            out.sss_point_flag = true;
        }

        // when there is an associated pEMate
        if let Some((mate_brep, mate_edge)) = mate {
            // use edge's solution to get a good guess on the mate (Inversion leaves
            // SM_UNDEF_DOUBLE for a degenerate interval)
            let normalized = crate::topology::edge::interval(brep, edge)?
                .inversion(r.param)
                .parameter
                .unwrap_or(crate::math::UNDEF_DOUBLE);
            let mate_brep = match mate_brep {
                Some(mb) => mb,
                None => brep,
            };
            let param1 =
                crate::topology::edge::interval(mate_brep, mate_edge)?.evaluate(normalized);

            // fix the pEMate and its UVTrimCurves
            let r1 = set_xsect_edge_through_point_in(
                k,
                mate_brep,
                mate_edge,
                out.sss_point,
                &surfaces,
                &uv_points,
                param1,
            )?;
            out.modified_mate_curve = r1.modified_curve;
            if let Some(d) = r1.deviation {
                t_deviation = d;
            }

            // increase deviation to include distance to this edge from rSSSPoint
            out.deviation = max2(out.deviation, t_deviation);
        }
    }

    // all done
    out.success = true;
    Ok(out)
}

/// Makes every interval whose interior classifies to an edge and whose start or end
/// classifies to a vertex use a vertex of that edge
/// (`sm_MakeConsistentClassifications`): for a vertex that is not one of the edge's, the
/// first edge of that vertex within the intersection tolerance of the interval midpoint
/// becomes the interior's edge, else the edge vertex nearer the classified vertex becomes
/// the end's vertex. The topology members (`SmEdge::GetVertex`, `SmVertex::GetEdges`,
/// `GetPoint`, `SmEdge::GetCurve`, `GetInterval`) go through
/// [`ClassGeometry::topology_entity`] and [`ClassGeometry::topology_handle`].
///
/// # Errors
///
/// [`SolidError::Unported`] for such an interval over handles the adapter cannot resolve
/// to a B-rep; a null-pointer error for a missing classification curve, edge, vertex or
/// edge curve upstream dereferences; those of the drop point.
pub fn make_consistent_classifications<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &mut CurveClassification<O>,
) -> Result<()> {
    const OP: &str = "sm_MakeConsistentClassifications";
    // locals
    let src_zone_tol_3d = classification.src_zone_tol_3d();

    // for every interval
    for i in 0..classification.size() {
        // If interval classifies to an Edge
        if classification.at(i)?.mid.point_class() != PointClassType::Edge {
            continue;
        }
        // the startPoint, then the endPoint, when it classifies to a Vertex (the endPoint
        // check reads the interior edge the startPoint fix may have substituted)
        for at_start in [true, false] {
            let ivl = *classification.at(i)?;
            let end = if at_start { ivl.start } else { ivl.end };
            if end.point_class() != PointClassType::Vertex {
                continue;
            }
            let classify_edge = ivl
                .mid
                .object()
                .ok_or_else(|| missing_defect(OP, PC_NO_OBJECT))?;
            let classify_vertex = end
                .object()
                .ok_or_else(|| missing_defect(OP, PC_NO_OBJECT))?;
            let (edge_vertex1, edge_vertex2) = super::p3::edge_vertices(geometry, classify_edge)?;

            // check that classified vertex is one of the Edge's vertices
            if classify_vertex == edge_vertex1 || classify_vertex == edge_vertex2 {
                continue;
            }

            // Try 1 - Simple ClassifyEdge substitution: the first edge attached to the
            // ClassifyVertex within XSectTol3d at the interval midpoint
            let mut fixed_problem = false;
            for vertex_edge in vertex_edges(geometry, classify_vertex)? {
                let t_mid = ivl.interval.evaluate(0.5);

                // Ivl MidPoint, XSectTol3d(SrcCrv,VertexEdge)
                let curve = classification
                    .curve()
                    .and_then(|c| geometry.curve(c))
                    .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::NoSourceCurve))?;
                let mid_pnt = curve.evaluate_point(k, t_mid)?;
                let xsect_tol_3d = xsect_tol_3d_from_zones(
                    k,
                    src_zone_tol_3d,
                    object_zone_tol_3d(k, geometry, Some(vertex_edge))?,
                );

                // drop a midInterval Point to this VertexEdge
                let edge_curve = super::p3::edge_curve(geometry, vertex_edge)?
                    .ok_or_else(|| SolidError::intersect(OP, IntersectFailure::EdgeWithoutCurve))?;
                let drop = edge_curve.drop_point(
                    k,
                    &super::p3::edge_interval(geometry, vertex_edge)?,
                    mid_pnt,
                    None,
                    xsect_tol_3d,
                    None,
                    SolverOperation::Minimize,
                )?;

                // if point was close enough to edge - substitute the ClassifyMid Edge target
                if drop.success {
                    classification
                        .at_mut(i)?
                        .mid
                        .set_class_object(PointClassType::Edge, Some(vertex_edge));
                    fixed_problem = true;
                    break;
                }
            }

            // Try 2 - simple ClassifyVertex substitution: the EdgeVertex closest to the
            // ClassifyVertex
            if !fixed_problem {
                let p = super::p3::vertex_point(geometry, classify_vertex)?;
                let nearer = if p.distance(super::p3::vertex_point(geometry, edge_vertex1)?)
                    < p.distance(super::p3::vertex_point(geometry, edge_vertex2)?)
                {
                    edge_vertex1
                } else {
                    edge_vertex2
                };
                let ivl_mut = classification.at_mut(i)?;
                let pc = if at_start {
                    &mut ivl_mut.start
                } else {
                    &mut ivl_mut.end
                };
                pc.set_class_object(PointClassType::Vertex, Some(nearer));
            }
        }
    }

    Ok(())
}

/// `SmVertex::GetEdges`: the handles of the edges attached to vertex handle `vertex`.
fn vertex_edges<O: ClassObject + 'static>(geometry: &impl ClassGeometry<O>, vertex: O) -> Result<Vec<O>> {
    const UPSTREAM: &str = "SmVertex::GetEdges";
    let (b, v) = super::p7::vertex_of(geometry, vertex, UPSTREAM)?;
    crate::topology::vertex::edges(b, v, None)?
        .into_iter()
        .map(|e| {
            geometry
                .topology_handle_in(b, EntityRef::Edge(e))
                .ok_or(SolidError::invalid_input(UPSTREAM, "edge without handle"))
        })
        .collect()
}

/// Tightens or culls the UV curve / trim curve intersections `solutions` with the
/// equivalent 3D intersections (`sm_CullOrRefineCCIIn3d`): a point solution takes the
/// 3D curve/curve intersection of the UV curve on `surface` with `curve_2` when that is
/// tighter, and is removed when there is none within `xsect_tol_3d`; a range solution
/// is removed when the curves are farther apart than `xsect_tol_3d`. As upstream, the
/// solution after a removed one is skipped.
///
/// # Errors
///
/// Those of the 3D intersection and distance computations.
pub fn cull_or_refine_cci_in_3d<S: SolutionObject>(
    k: &Kernel,
    surface: &Surface,
    uv_curve_1: &Curve,
    interval_1: &Extent1d,
    curve_2: &Curve,
    interval_2: &Extent1d,
    xsect_tol_3d: f64,
    solutions: &mut SolutionArray<S>,
) -> Result<()> {
    // project UVCurve into 3d space
    let curve_1 = Curve::from(CrvOnSurf::new(
        k,
        uv_curve_1.clone_for_evaluation()?,
        surface.clone_for_evaluation()?,
        None,
        0,
    )?);

    // for every solution
    let mut i = 0;
    while i < solutions.len() {
        let Some(sol) = solutions.get(i).copied() else {
            break;
        };

        // when the solution is a point (not an interval)
        if sol.solution_type == SolutionType::SingleValue {
            // get the 3dCurve/3Dcurve intersection
            let found = local_curve_intersect(
                k,
                &curve_1,
                interval_1,
                curve_2,
                interval_2,
                xsect_tol_3d,
                sol.start.param(0)?,
                sol.start.param(1)?,
            )?;

            // when 3dCurve/3dCurve intersection is tighter than 2dCurve/2dCurve intersection
            if let Some(x) = found {
                if x.deviation < sol.start.solution_value {
                    if let Some(s) = solutions.get_mut(i) {
                        s.start.solution_value = x.deviation;
                        *s.start.param_mut(0)? = x.my_param;
                        *s.start.param_mut(1)? = x.other_param;
                    }
                }
            }

            // when 3dCurve/3dCurve intersection is not good enough
            if found.is_none_or(|x| x.deviation > xsect_tol_3d) {
                solutions.remove_at(i, 1);
            }
        }
        // when the solution is a coincident curve pair
        else if sol.solution_type == SolutionType::RangeOfValues {
            // get quick max edge/UVTrimCurve 3d distance estimate at 8 sample points
            let sol_interval_1 = Extent1d::from_min_max(sol.start.param(0)?, sol.end.param(0)?);
            let mut max_dist = curve_1
                .curve_max_distance_between(
                    k,
                    &sol_interval_1,
                    curve_2,
                    sol.start.param(1)?,
                    sol.end.param(1)?,
                    8,
                    None,
                )?
                .distance;

            // when the quick estimate is good but not very tight
            if max_dist < xsect_tol_3d && max_dist > xsect_tol_3d / 100.00 {
                // get max dist value possible between curves by setting samplePointCount = 0
                max_dist = curve_1
                    .curve_max_distance_between(
                        k,
                        &sol_interval_1,
                        curve_2,
                        sol.start.param(1)?,
                        sol.end.param(1)?,
                        0,
                        None,
                    )?
                    .distance;
            }

            // when max edge/UVTrimCurve 3d distance is not good enough
            if max_dist > xsect_tol_3d {
                solutions.remove_at(i, 1);
            }
        }
        i += 1;
    }

    // all done
    Ok(())
}

/// The dimension of a topology object (`sm_ObjectDimension`): face 2, edge 1, vertex
/// 0, anything else (or none) 4.
#[must_use]
pub fn object_dimension<O: ClassObject + 'static>(object: Option<O>) -> i32 {
    match object.map(|o| o.class_kind()) {
        Some(ClassObjectKind::Face) => 2,
        Some(ClassObjectKind::Edge) => 1,
        Some(ClassObjectKind::Vertex) => 0,
        _ => 4,
    }
}
