// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Fillet geometry, part 6: the fillet edge calculators of blending rails, edges on a
//! target edge, fillet ends and set-back rails; which face of a split pair a fillet
//! edge lies on; joining two fillet vertices by side curves; copying a fillet
//! geometry; the rail lookups and rail-point setup of a fillet geometry; moving an
//! intersection point in an ordered list; the rail/edge-use intersection on a
//! geometry's surfaces; trimming the original surfaces; and reporting a fillet error.
//!
//! Upstream: `source/SMLib/src/SmFilletGeom.cpp`, `source/SMLib/inc/SmFilletGeom.h`.
//!
//! | Rust                                         | Upstream                                  |
//! |----------------------------------------------|-------------------------------------------|
//! | [`FilletBrep::calc_blending_rail`]           | `SmFilletEdge::CalcBlendingRail`          |
//! | [`FilletBrep::calc_edge_on_edge`]            | `SmFilletEdge::CalcEdgeOnEdge`            |
//! | [`FilletBrep::calc_fillet_end`]              | `SmFilletEdge::CalcFilletEnd`             |
//! | [`FilletBrep::calc_set_back_rail`]           | `SmFilletEdge::CalcSetBackRail`           |
//! | [`FilletBrep::should_swap_faces`]            | `SmFilletEdge::ShouldSwapFaces`           |
//! | [`join_two_fillet_verts_by_curves`]          | `JoinTwoFilletVertsByCurves`              |
//! | [`FilletBrep::copy_geom`]                    | `SmFilletGeom::Copy`                      |
//! | [`FilletBrep::find_edge_tangent_at_point`]   | `SmFilletGeom::FindEdgeTangentAtPoint`    |
//! | [`FilletBrep::rail_index_of_side_eu`]        | `SmFilletGeom::GetRailIndexOfSideEU`      |
//! | [`FilletBrep::rail_index_of_vertexuse`]      | `SmFilletGeom::GetRailIndexOfVertexuse`   |
//! | [`FilletBrep::rail_vertex`]                  | `SmFilletGeom::GetRailVertex`             |
//! | [`FilletBrep::set_up_rail_point`]            | `SmFilletGeom::SetUpRailPoint`            |
//! | [`move_tsp`]                                 | `sm_MoveTSP`                              |
//! | [`FilletBrep::rail_edgeuse_intersect`]       | `SmFilletGeom::RailEdgeuseIntersect`      |
//! | [`FilletBrep::trim_original_surfaces_with_solver`] | `SmFilletGeom::TrimOriginalSurfaces` |
//! | [`FilletBrep::record_fillet_error`], [`FilletBrep::record_fillet_error_in`] | `SmFilletGeom::RecordFilletError` |
//! | [`FilletBrep::new`](super::p1::FilletBrep::new) (in part 1) | `SmFilletBrep::SmFilletBrep` (CO-PORTED in `blend.fillet_geom_p1`) |
//!
//! Deviations:
//! - **Failures (#15034).** A step that fails here through the kernel's fault (an
//!   object or record the kernel built that is not there, a vertex not processed yet, a
//!   chain that does not reach its edge, a drop of a point the kernel placed on what it is
//!   dropped onto that found nothing, a rail that does not follow the fillet surface's
//!   parametrization) is a [`BlendFailure::Defect`]
//!   whose reason (one of the named `const`s at the end of the file) says why, built where
//!   it happens (its origin is that file and line, or the caller's for the helpers that
//!   take the operation) and keeping upstream's status for the goldens:
//!   `SM_ERR_NULL_POINTER` for a `NER`, `SM_ERR` otherwise. A side edge of the body whose
//!   curve has no tangent where a fillet end meets it is a fact of the input
//!   ([`BlendFailure::SideEdgeTangentVanishes`], a refusal at the edge, `SM_ERR`). A search
//!   that can find nothing on valid geometry is a named cause, at the face or edge it
//!   searched: a blending rail's end vertex not on its original face
//!   ([`BlendFailure::BlendingRailEndOffFace`]), its 3D curve not dropping onto a bilinear
//!   face ([`BlendFailure::BlendingRailOffFace`]), a corner's side edge with no use on the
//!   rail end's face ([`BlendFailure::SideEdgeOffRailFace`], `SM_ERR_NULL_POINTER`). A side
//!   edge or chain piece whose curve is not of a B-spline class is an unsupported kind
//!   ([`BlendFailure::SideEdgeCurveNotBSpline`], with the status of its site), and the
//!   constructions not built are named: a fillet end from a vertex not classified to a
//!   side edge use ([`BlendFailure::FilletEndVertexOffSideEdge`]) and a squeeze at an end
//!   that is not a rail/edge-use vertex ([`BlendFailure::SqueezeEndNotRailEdgeuse`]).
//!   A copy between fillet geometries with different solvers, or from one without a
//!   B-spline fillet surface or centre line (`copy_geom`, `copy_geom_with_solver`), is the
//!   caller's set-up: both are public and take the two geometries from the caller, so
//!   [`BlendFailure::FilletSetUpInvalid`] with [`FilletSetUp::CopySourceSolver`] (keeping
//!   upstream's `SM_ERR`: it checks the solvers), [`FilletSetUp::CopySourceSurface`] or
//!   [`FilletSetUp::CopySourceCentreLine`] (keeping the `NER`'s `SM_ERR_NULL_POINTER`).
//! - **Object model.** As in parts 1 and 3, `this` is an id of the pseudo B-rep
//!   [`FilletBrep`] (`self`); the B-rep being filleted is `target` (the fillet edges'
//!   original edges and faces, the vertices' classification objects, the solvers' edge
//!   uses). A geometry's `GetFilletSolver()` is resolved in the caller's `solvers`
//!   table (index [`FilletSolverId`]`.0`), as in part 3. `SmFilletCorner*` arguments
//!   are [`FilletCorner`]s (`m_cpVertex` for `GetFilletedVertex`, `corner_type()`,
//!   `approx_tol_3d` for `GetThisApproxTol3d`); a fillet edge's own corner ([`FilletCornerId`]) is resolved in the caller's `corners`
//!   table the same way. `SmFilletGeom::GetOffsetSurface` falls back to the geometry's
//!   [`FilletSolver`] (`FilletSolver::surface`), as part 3 does.
//! - **Curves.** `SmEdge::SetCurve(pCurve, TRUE)` on a pseudo-B-rep edge is part 1's
//!   notification reset (UV trim curves, drop-curve records and cached gaps of the
//!   edge's uses), then the store; `pNew3DCurve->SetOwner(this)` is not modelled (no
//!   pseudo-B-rep curve owner is ever read). `SM_CAST_PTR(SmBSplineCurve, ...)` and
//!   `SM_CAST_PTR(SmBSplineSurface, ...)` keep what `IsKindOf` the B-spline types
//!   (lines and conics, planes and surfaces of revolution are B-spline subclasses
//!   upstream) and are `NULL` otherwise (here `SM_ERR_NULL_POINTER` at the `NER`).
//!   Copy constructors of
//!   UV trim curves are clones. `JoinTwoFilletVertsByCurves` returns its curve lists
//!   as copies (`Option<Curve>`: a `NULL` curve pointer is `None`).
//! - **Arguments.** Out-params become return values; `SmContext` arguments are the
//!   [`Kernel`]; `iDebugLevel` and debug drawing are dropped. The unused corner of
//!   `CalcEdgeOnEdge` (`SM_REF1`) is dropped. `sm_MoveTSP` reorders any list whose
//!   items carry an intersection point (upstream: pointers to them).
//!   `RailEdgeuseIntersect` takes its geometry's solver (the geometry's
//!   [`FilletGeomId`] is what `SetFilletGeomForSurfaces(this)` stores) and the
//!   intersection point in/out.
//!   `TrimOriginalSurfaces` takes, as [`TrimOriginalSurfacesEnv`], what it reads from
//!   the solver's executive (`GetFilletExecutive()->GetTopologyIntersector()`'s
//!   `GetBrepMate` for the fillet B-rep's edges), the fillet B-rep (`m_pFilletBrep`,
//!   holding the rails' `m_pFilletBrepEdge1`), the marks of the target and fillet
//!   B-reps and the mark-lock index of the target B-rep's context
//!   (`pMatchedOrigFace->GetContext()`); upstream's three possible B-reps reduce to
//!   one target B-rep.
//!   `CalcBlendingRail` takes the target as `&mut Brep`: the original face's surface
//!   is solved and dropped onto as a copy through the B-rep's `BrepFaceServices`
//!   (handle `CacheObject::Surface(face)`), so its surface cache is the face's trimmed
//!   cache, made on the B-rep as upstream's `smsurf_GetSurfaceCache` makes it through
//!   `GetFace()`. Its lift reads the surface's own continuities and makes no cache.
//! - **The piece inside a rail (not upstream, WR-611, the fork's de4dae6; #15129).**
//!   `TrimOriginalSurfaces` deletes the one piece of the original face whose binormal
//!   at the fillet edge's dropped midpoint makes the largest dot with the fillet's side
//!   at the rail, above `SM_EFF_ZERO_SQRT`, not every piece above a fixed 0.2. This is a
//!   choice between the two opposite sides of the rail, not an acceptance test. The
//!   fillet's side is the chord from the rail to the other rail, square to the rail
//!   ([`fillet_side_at_rail`]), not the fillet face's binormal there as upstream: the
//!   face's binormal turns past the face's own plane for a section that leaves its rail
//!   steeper than 90 degrees, and then pointed at the wrong piece. Where the chord gives no
//!   piece (a fillet edge across the fillet, such as a round's end on a corner ball, whose
//!   chord lies in its section's plane) the face's binormal decides as before, and where
//!   neither does no piece is deleted, as upstream. A rail with no candidate piece at all
//!   (its edge uses on none of the faces the main rail names) deletes none, as upstream.
//!   [`chosen_piece`] holds the choice.
//! - **Statuses.** `SER`/`NER` failures are errors (`SM_ERR`, `SM_ERR_NULL_POINTER`);
//!   ignored upstream statuses (curve and surface copies, `SetMinMax`, `Unitize`,
//!   `EvaluatePoint` in `ShouldSwapFaces`) are ignored here too, except that
//!   [`SolidError::Unported`] always propagates. A `NULL` dereference upstream (a
//!   missing primary edge use, mate, vertex, rail, curve, surface, solver, corner
//!   vertex or executive) is `SM_ERR_NULL_POINTER` or [`SolidError::InvalidInput`];
//!   an index past an array (a rail index above 1) or a classification object of the
//!   wrong kind where upstream casts blindly is [`SolidError::InvalidInput`].
//! - **Upstream defect kept.** `CalcBlendingRail`'s Hermite branch asks
//!   `CreateCanonical` for degree 2 with the four Bezier points and end multiplicities
//!   4, as upstream; the quadratic it makes drops the start-tangent point
//!   (WR-190).
//! - **Iteration.** No recursion; `JoinTwoFilletVertsByCurves` removes a side edge use
//!   per step, so it runs at most once per side edge use.
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::SplitHints;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_solver::p1::RolloverGuesses;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::line::Line;
use crate::error::blend::{BlendFailure, FilletSetUp};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::context::{MarkLock, MarkType};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::zone_tol3d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::surface::surface::p1::map_to_2d_dir;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::face::p2 as face2;
use crate::topology::topology_traverser::{collect_faces, Entity, FaceTraversalMarks};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId, VertexuseId};

use super::p1::{
    classify_face_point_in, interpolate_endpts_and_tangents, is_order_correct, set_rail_curve,
    FilStatus, FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletErrorType,
    FilletGeomId, FilletGeomType, FilletSolverId, FilletVertexType,
};

const OP_BLENDING: &str = "blend::fillet_geom::p6::FilletBrep::calc_blending_rail";
const OP_ON_EDGE: &str = "blend::fillet_geom::p6::FilletBrep::calc_edge_on_edge";
pub const OP_END: &str = "blend::fillet_geom::p6::FilletBrep::calc_fillet_end";
pub const OP_SETBACK: &str = "blend::fillet_geom::p6::FilletBrep::calc_set_back_rail";
pub const OP_SWAP: &str = "blend::fillet_geom::p6::FilletBrep::should_swap_faces";
pub const OP_JOIN: &str = "blend::fillet_geom::p6::join_two_fillet_verts_by_curves";
pub const OP_COPY: &str = "blend::fillet_geom::p6::FilletBrep::copy_geom";
const OP_TANGENT: &str = "blend::fillet_geom::p6::FilletBrep::find_edge_tangent_at_point";
pub const OP_SIDE_EU: &str = "blend::fillet_geom::p6::FilletBrep::rail_index_of_side_eu";
const OP_RAIL_VU: &str = "blend::fillet_geom::p6::FilletBrep::rail_index_of_vertexuse";
const OP_RAIL_V: &str = "blend::fillet_geom::p6::FilletBrep::rail_vertex";
const OP_SETUP: &str = "blend::fillet_geom::p6::FilletBrep::set_up_rail_point";
const OP_MOVE: &str = "blend::fillet_geom::p6::move_tsp";
pub const OP_RAIL_EU: &str = "blend::fillet_geom::p6::FilletBrep::rail_edgeuse_intersect";
pub const OP_TRIM: &str = "blend::fillet_geom::p6::FilletBrep::trim_original_surfaces_with_solver";
pub const OP_ERROR: &str = "blend::fillet_geom::p6::FilletBrep::record_fillet_error";

/// Object handle recorded by [`FilletBrep::record_fillet_error_in`] into the
/// executive's [`ErrorInfo`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeomErrorObject {
    /// Target B-rep filleted edge (`pFilletedEdge`).
    FilletedEdge(EdgeId),
    /// Target B-rep side face (`pTargetFace`).
    SideFace(FaceId),
    /// Pseudo-B-rep fillet rail edge (`pRail`).
    FilletEdge(EdgeId),
    /// Fillet surface of geometry `g` (`pFilletSurface`).
    FilletSurface(FilletGeomId),
}

pub fn invalid(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(operation, reason)
}

/// `SM_CAST_PTR(SmBSplineCurve, pCopy)` after a `Copy`: the copy when it is a
/// B-spline curve, else `NULL`. Upstream ignores the `Copy` status; fork 9b7cd48 passes
/// it on (SER) and so does this (WR-661).
pub fn copy_as_b_spline(k: &Kernel, curve: &Curve) -> Result<Option<Curve>> {
    // fork 9b7cd48 passes this on (SER)
    Ok(Some(curve.copy(k)?).filter(|c| c.is_kind_of(BSPLINE_CURVE_TYPE)))
}

/// The `SmBSplineCurve` a curve of a B-spline class is (`SM_CAST_PTR(SmBSplineCurve, ..)`):
/// a B-spline, a line's NURB, or a conic's B-spline; `SM_ERR` for any other kind.
fn b_spline_of_piece(c: &Curve) -> Result<BSplineCurve> {
    use crate::curve::curve::CurveKind;
    Ok(match c.kind() {
        CurveKind::BSpline(b) => b.clone(),
        CurveKind::Line(l) => l.base_with_nurb()?.into_owned(),
        CurveKind::Ellipse(e) => e.base().clone(),
        CurveKind::Hyperbola(h) => h.base().clone(),
        CurveKind::Parabola(p) => p.base().clone(),
        _ => return Err(defect(OP_ON_EDGE, NOT_A_B_SPLINE_KIND)),
    })
}

/// `SmCurve::Evaluate(t, 1, TRUE, aPV)`: the position and first derivative.
#[track_caller]
fn evaluate_tangent(k: &Kernel, curve: &Curve, t: f64, op: &'static str) -> Result<(Point3, Vec3)> {
    let pv = curve.evaluate(k, t, 1, true, true)?;
    match pv.as_slice() {
        [p, d, ..] => Ok((*p, *d)),
        _ => Err(defect(op, NO_FIRST_DERIVATIVE)),
    }
}

/// `DropVectors(uv, TRUE, TRUE, 1, &v, &uvv)`.
#[track_caller]
pub fn drop_vector(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    v: Vec3,
    op: &'static str,
) -> Result<Vec2> {
    match drop_vectors_at(k, surface, uv, Side::Left, Side::Left, &[v])?.first() {
        Some(&uvv) => Ok(uvv),
        None => Err(defect(op, NO_DROPPED_VECTOR)),
    }
}

/// The UV point of the first solution of a surface point solve.
#[track_caller]
pub fn first_uv<O: SolutionObject>(solutions: &SolutionArray<O>, op: &'static str) -> Result<Point2> {
    let Some(s) = solutions.get(0) else {
        return Err(defect(op, NO_FIRST_SOLUTION));
    };
    Ok(Point2::new(s.start.param(0)?, s.start.param(1)?))
}

/// Not the fork's: the segment from `start` to `end` when `curve`
/// (the side edge's) is a line, both points lie on its line within the edge's tolerance,
/// and both lie at or past the same end of the edge, one past it, where their drops would
/// both clamp to that end; `None` otherwise (the points drop onto the edge as upstream does).
fn continued_line_segment(
    k: &Kernel,
    target: &Brep,
    orig_edge: EdgeId,
    curve: &Curve,
    start: Point3,
    end: Point3,
) -> Result<Option<Curve>> {
    // every test below accepts only on a positive, finite result
    if ![start.x, start.y, start.z, end.x, end.y, end.z]
        .iter()
        .all(|v| v.is_finite())
    {
        return Ok(None);
    }
    let Some(orig) = target.edge(orig_edge)?.curve.as_ref() else {
        return Ok(None);
    };
    if !orig.is_kind_of(crate::curve::curve::p2::LINE_TYPE) {
        return Ok(None);
    }
    let tol = edge::tolerance(target, orig_edge)?;
    let ivl = edge::interval(target, orig_edge)?;
    let a = curve.evaluate_point(k, ivl.min())?;
    let b = curve.evaluate_point(k, ivl.max())?;
    let d = b - a;
    let len2 = d.dot(d);
    if len2 <= tol * tol {
        return Ok(None);
    }
    // both points at or past the same end, one of them past it: their drops would both clamp
    // to that end
    let reach = tol / len2.sqrt();
    let mut ts = [0.0f64; 2];
    for (slot, p) in ts.iter_mut().zip([start, end]) {
        let t = (p - a).dot(d) / len2;
        let foot = a + d * t;
        let off = (p - foot).length();
        if !off.is_finite() || !t.is_finite() || off > tol {
            return Ok(None);
        }
        *slot = t;
    }
    let past_high = ts.iter().all(|&t| t >= 1.0 - reach) && ts.iter().any(|&t| t > 1.0 + reach);
    let past_low = ts.iter().all(|&t| t <= reach) && ts.iter().any(|&t| t < -reach);
    let span = (end - start).length();
    if !(past_high || past_low) || !span.is_finite() || span <= tol {
        return Ok(None);
    }
    Ok(Some(Curve::from(Line::from_points(start, end, 3))))
}

/// `SmCurve::DropPoint(ivl, pnt, NULL, dTol, NULL, bSuccess, dParam, dDist)` with the
/// default `SM_SO_MINIMIZE`: the parameter when the call succeeds and finds a point, `None`
/// when it succeeds and finds none. The drop's errors propagate: each caller records one as
/// the cause of its failure ([`defect_after`]).
pub fn drop_param(
    k: &Kernel,
    curve: &Curve,
    ivl: &Extent1d,
    pnt: Point3,
    tol: f64,
) -> Result<Option<f64>> {
    let d = curve.drop_point(k, ivl, pnt, None, tol, None, SolverOperation::Minimize)?;
    Ok(d.success.then_some(d.parameter))
}

/// `SM_CAST_PTR(SmBSplineSurface, pCopy)` after a `Copy`: the copy when it
/// `IsKindOf(SmBSplineSurface_TYPE)`, else `NULL`. Upstream ignores the `Copy` status;
/// fork 9b7cd48 passes it on (SER) and so does this (WR-661).
pub fn copy_as_b_spline_surface(k: &Kernel, surface: &Surface) -> Result<Option<Surface>> {
    // fork 9b7cd48 passes this on (SER)
    let s = surface.copy(k)?;
    Ok(if s.is_kind_of(B_SPLINE_SURFACE_TYPE)? {
        Some(s)
    } else {
        None
    })
}

/// `sm_MoveTSP(rTsectPnts, lFrom, lTo)`: when the points at `from` and `to` are out of
/// order along the curve (`sm_IsOrderCorrect` of the smaller and larger index), moves
/// the item at `from` to `to` (a swap for a list of two). `tsect` reads an item's
/// intersection point.
///
/// # Errors
///
/// `SM_ERR` for an index past the list; those of `tsect`.
pub fn move_tsp<T>(
    tsect_pnts: &mut Vec<T>,
    from: usize,
    to: usize,
    tsect: impl Fn(&T) -> Result<TsectPnt>,
) -> Result<()> {
    let size = tsect_pnts.len();
    if from >= size || to >= size {
        return Err(defect(OP_MOVE, MOVE_PAST_LIST));
    }

    let lo = from.min(to);
    let hi = from.max(to);
    let pair = [
        tsect(
            tsect_pnts
                .get(lo)
                .ok_or_else(|| defect(OP_MOVE, MOVE_CHECKED_INDEX))?,
        )?,
        tsect(
            tsect_pnts
                .get(hi)
                .ok_or_else(|| defect(OP_MOVE, MOVE_CHECKED_INDEX))?,
        )?,
    ];
    if is_order_correct(&pair, 0, 1)? {
        return Ok(());
    }

    // It's just pointers, so just swap them.
    if size == 2 {
        tsect_pnts.swap(from, to);
    } else {
        let tsp_temp = tsect_pnts.remove(from);
        tsect_pnts.insert(to, tsp_temp);
    }
    Ok(())
}

/// The inputs of [`FilletBrep::trim_original_surfaces_with_solver`] that upstream reaches
/// through the solver's executive and the B-reps' contexts.
pub struct TrimOriginalSurfacesEnv<'a> {
    /// `GetFilletExecutive()->GetTopologyIntersector().GetBrepMate(pFBEdge)`: the
    /// target B-rep edge mated to a fillet B-rep edge.
    pub brep_mate: &'a dyn Fn(EdgeId) -> Option<EdgeId>,
    /// The identity each fillet B-rep edge owns its curve under (`GetOwner() ==
    /// pFBEdge`).
    pub fillet_edge_key: &'a dyn Fn(EdgeId) -> ObjectRef,
    /// The index in the mark locks of the target B-rep's context
    /// (`pMatchedOrigFace->GetContext()`, found with `sm_FindMarkForContext2`).
    pub target_context: Option<usize>,
}

impl core::fmt::Debug for TrimOriginalSurfacesEnv<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TrimOriginalSurfacesEnv")
            .field("target_context", &self.target_context)
            .finish_non_exhaustive()
    }
}

/// The B-rep whose topology marks a trim traversal reads or writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrimOriginalBody {
    /// The constructed fillet B-rep.
    Fillet,
    /// The original target B-rep.
    Target,
}

/// Borrowed mark authority for the two B-reps in `TrimOriginalSurfaces`.
/// Implementations retain writes, including those made before an error.
pub trait TrimOriginalSurfacesMarks {
    /// Query one body's entity using the current kernel mark value.
    fn is_marked(&self, k: &Kernel, body: TrimOriginalBody, entity: Entity, mark: MarkType)
        -> bool;
    /// Mark one body's entity using the current kernel mark value.
    fn mark(&mut self, k: &Kernel, body: TrimOriginalBody, entity: Entity, mark: MarkType);
}

pub struct TrimTraversalMarks<'a, M> {
    pub marks: &'a mut M,
    pub body: TrimOriginalBody,
}

impl<M: TrimOriginalSurfacesMarks> FaceTraversalMarks for TrimTraversalMarks<'_, M> {
    fn is_marked(&self, k: &Kernel, entity: Entity, mark: MarkType) -> bool {
        self.marks.is_marked(k, self.body, entity, mark)
    }

    fn mark(&mut self, k: &Kernel, entity: Entity, mark: MarkType) {
        self.marks.mark(k, self.body, entity, mark);
    }
}

/// (Not upstream; #18204) The tolerance in `surface`'s parameters of a gap in the UV
/// direction `dir`: `uv_tol`, the caller's tolerance of a gap along u, times the ratio of
/// what the 3D tolerance `tol_3d` maps to (`SmTol::MapTo2d`, at the middle of the
/// surface's domain) in `dir` and along u. For the `uv_tol` the face maker passes, `tol_3d`
/// mapped along u there, that is `tol_3d` mapped in `dir`. `uv_tol` itself along u, and
/// where `tol_3d` maps to nothing along u.
///
/// # Errors
///
/// Those of [`map_to_2d_dir`] and of the surface's domain.
pub fn uv_tol_towards(
    k: &Kernel,
    surface: &Surface,
    tol_3d: f64,
    uv_tol: f64,
    dir: Vec2,
) -> Result<f64> {
    let mid = surface.natural_uv_domain_with_nurb(k)?.mid();
    let along_u = map_to_2d_dir(k, tol_3d, mid, Vec2::new(1.0, 0.0), surface)?;
    if along_u > 0.0 && along_u.is_finite() {
        let towards = map_to_2d_dir(k, tol_3d, mid, dir, surface)?;
        Ok(uv_tol * (towards / along_u))
    } else {
        Ok(uv_tol)
    }
}

/// Whether `uv_a` and `uv_b` both lie on the same open degenerate boundary iso-curve of `surface`
/// (such as the collapsed pole of a ball triangle patch, where every parameter along that side
/// evaluates to one 3D point, excluding closed/periodic poles whose opposite seam ends must stay
/// distinct).
pub fn same_degenerate_boundary(
    k: &Kernel,
    surface: &Surface,
    uv_a: Point2,
    uv_b: Point2,
) -> Result<bool> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let (lo, hi) = (domain.min(), domain.max());
    let u_tol = EFF_ZERO_SQRT * (1.0 + (hi.x - lo.x).abs());
    let v_tol = EFF_ZERO_SQRT * (1.0 + (hi.y - lo.y).abs());
    let sides = [
        (
            SurfParamType::U,
            SurfParamType::V,
            lo.x,
            (uv_a.x - lo.x).abs() <= u_tol && (uv_b.x - lo.x).abs() <= u_tol,
        ),
        (
            SurfParamType::U,
            SurfParamType::V,
            hi.x,
            (uv_a.x - hi.x).abs() <= u_tol && (uv_b.x - hi.x).abs() <= u_tol,
        ),
        (
            SurfParamType::V,
            SurfParamType::U,
            lo.y,
            (uv_a.y - lo.y).abs() <= v_tol && (uv_b.y - lo.y).abs() <= v_tol,
        ),
        (
            SurfParamType::V,
            SurfParamType::U,
            hi.y,
            (uv_a.y - hi.y).abs() <= v_tol && (uv_b.y - hi.y).abs() <= v_tol,
        ),
    ];
    for (iso, along, value, both_on_side) in sides {
        if !both_on_side {
            continue;
        }
        if surface.is_closed(k, &domain, along, None, false)?.0 {
            continue;
        }
        let curve = surface
            .create_iso_parametric_curve(k, iso, value, 0.0, Some(&domain), false)?
            .curve;
        if curve.is_degenerate(k, EFF_ZERO, None)? {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `pSurf->GlobalPointSolve(sUVDomain, SM_SO_INTERSECT, crPoint, dTol, NULL, sSolutions,
/// SM_SR_SINGLE)` on a face's surface (`handle`) under the face's services, so the
/// solve's surface cache is the face's trimmed one.
fn global_point_solve_on_face(
    k: &Kernel,
    surf: &Surface,
    handle: Option<CacheObject>,
    services: &mut BrepFaceServices<'_>,
    uv_domain: &Extent2d,
    p: Point3,
    tol: f64,
) -> Result<SolutionArray<CacheObject>> {
    let mut solutions = SolutionArray::new();
    surf.global_point_solve_into_with_context(
        k,
        handle,
        None,
        services,
        uv_domain,
        SolverOperation::Intersect,
        p,
        tol,
        None,
        SolutionRequested::Single,
        &mut solutions,
    )?;
    Ok(solutions)
}

impl FilletBrep {
    // ---- SmFilletEdge -------------------------------------------------------------------

    /// The start vertex of fillet edge `e` and its other vertex (`GetVertex()`,
    /// `GetOtherVertex(pStartFV)`).
    #[track_caller]
    pub fn edge_end_vertices(&self, e: EdgeId, op: &'static str) -> Result<(VertexId, VertexId)> {
        let Some(start) = edge::vertex(self.brep(), e)? else {
            return Err(broken_link(op, FE_NO_VERTEX));
        };
        let Some(end) = edge::other_vertex(self.brep(), e, Some(start))? else {
            return Err(broken_link(op, FE_NO_VERTEX));
        };
        Ok((start, end))
    }

    /// `SmFilletEdge::CalcBlendingRail`: the edge between two rail ends on the original
    /// face of edge `e`: a line, circular arc, parabola (or the failing Hermite) between
    /// the end points along the rails' end tangents, in UV space of the face's surface
    /// (lifted to 3D) or, for a bilinear surface, in 3D (dropped to UV). The rails'
    /// UV trim curves give the UV tangents unless an end vertex is not a mate, which is
    /// then dropped onto the surface. `target` holds the original face.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without original face, surface, rails at the ends or
    /// primary edge use / mate / vertices / curves; `SM_ERR` (status
    /// `SM_FE_END_PNT_DROP_FAILURE`) when an end point does not drop onto the
    /// surface, or for an empty drop; those of the evaluations, the curve
    /// construction, `LiftCurve` and the 3D branch's `DropCurve`.
    #[allow(clippy::too_many_lines)]
    pub fn calc_blending_rail(&mut self, k: &Kernel, e: EdgeId, target: &mut Brep) -> Result<()> {
        let face = self
            .fillet_edge(e)?
            .original_face()
            .ok_or_else(|| broken_link(OP_BLENDING, FE_NO_ORIGINAL_FACE))?;
        // the face's own surface (evaluated as a copy: its trimmed surface cache is made
        // on `target` through the face, as `smsurf_GetSurfaceCache` reaches `GetFace()`)
        let surf = &face2::surface(target, face)?
            .ok_or_else(|| broken_link(OP_BLENDING, FACE_NO_SURFACE))?
            .clone_for_evaluation()?;
        let tol = face2::tolerance(target, face)?;
        let uv_domain = surf.natural_uv_domain_with_nurb(k)?;
        let handle = Some(CacheObject::Surface(face));
        let mut services = BrepFaceServices::new(target);
        let (start_fv, end_fv) = self.edge_end_vertices(e, OP_BLENDING)?;

        let prim_eu = primary_edgeuse(self.brep(), e)?
            .ok_or_else(|| broken_link(OP_BLENDING, FE_NO_PRIMARY_EU))?;
        let mate_eu =
            eu1::mate(self.brep(), prim_eu)?.ok_or_else(|| broken_link(OP_BLENDING, EU_NO_MATE))?;

        // Calc tangent from the rail at start vertex
        let rail1 = self
            .first_rail_at(start_fv)?
            .ok_or_else(|| broken_link(OP_BLENDING, NO_RAIL_AT_END))?;

        let mut drop_start_point = false;
        let uv1 = if self.fillet_vertex(start_fv)?.fillet_vertex_type() == FilletVertexType::Mate {
            // In normal cases, pStartFV & pEndFV should all be SM_FV_MATE
            self.fillet_vertex(start_fv)?.original_uv()
        } else {
            // Special cases, such as in 4x2 concave case
            // Drop pStartFV onto pSurf
            let p = self.vertex_point(start_fv)?;
            let mut solutions =
                global_point_solve_on_face(k, surf, handle, &mut services, &uv_domain, p, tol)?;
            if solutions.is_empty() {
                solutions = global_point_solve_on_face(
                    k,
                    surf,
                    handle,
                    &mut services,
                    &uv_domain,
                    p,
                    1.0e2 * EFF_ZERO,
                )?;
            }
            if solutions.is_empty() {
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(rail_end_off_face(
                    face,
                    start_fv,
                    false,
                    tol.max(1.0e2 * EFF_ZERO),
                ));
            }
            drop_start_point = true;
            first_uv(&solutions, OP_BLENDING)?
        };

        let (tangent1, uv_tangent1) =
            self.rail_end_tangents(k, rail1, start_fv, surf, uv1, drop_start_point)?;

        // Calc tangent from the other rail
        let rail2 = self
            .first_rail_at(end_fv)?
            .ok_or_else(|| broken_link(OP_BLENDING, NO_RAIL_AT_END))?;

        let mut drop_end_point = false;
        let uv2 = if self.fillet_vertex(end_fv)?.fillet_vertex_type() == FilletVertexType::Mate {
            self.fillet_vertex(end_fv)?.original_uv()
        } else {
            let p = self.vertex_point(end_fv)?;
            let mut solutions = global_point_solve_on_face(
                k,
                surf,
                handle,
                &mut services,
                &uv_domain,
                p,
                EFF_ZERO,
            )?;
            if solutions.is_empty() {
                solutions = global_point_solve_on_face(
                    k,
                    surf,
                    handle,
                    &mut services,
                    &uv_domain,
                    p,
                    1.0e2 * EFF_ZERO,
                )?;
            }
            if solutions.is_empty() {
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(rail_end_off_face(face, end_fv, true, 1.0e2 * EFF_ZERO));
            }
            drop_end_point = true;
            first_uv(&solutions, OP_BLENDING)?
        };

        let (tangent2, uv_tangent2) =
            self.rail_end_tangents(k, rail2, end_fv, surf, uv2, drop_end_point)?;

        let len1 = tangent1.length();
        let len2 = tangent2.length();
        // SM_ASSERT(dLen1 > dTol && dLen2 > dTol) only reports; SmVector3d's operator/
        // (Vec3's `/=` has a different near-zero guard)
        let tangent1 = tangent1 / len1;
        let uv_tangent1 = uv_tangent1 / len1;
        let tangent2 = tangent2 / len2;
        let uv_tangent2 = uv_tangent2 / len2;

        let (start_pnt, mut start_vec, end_pnt, mut end_vec, curve_dim) =
            if surf.degree_with_nurb(k, SurfParamType::U)? == 1
                && surf.degree_with_nurb(k, SurfParamType::V)? == 1
            {
                (
                    self.vertex_point(start_fv)?,
                    tangent1,
                    self.vertex_point(end_fv)?,
                    tangent2,
                    3u64,
                )
            } else {
                (
                    Point3::new(uv1.x, uv1.y, 0.0),
                    Vec3::new(uv_tangent1.x, uv_tangent1.y, 0.0),
                    Point3::new(uv2.x, uv2.y, 0.0),
                    Vec3::new(uv_tangent2.x, uv_tangent2.y, 0.0),
                    2u64,
                )
            };

        // Will create a conic first
        let curve = if start_vec.is_colinear_with(end_vec, start_pnt, end_pnt) {
            BSplineCurve::create_line_segment(curve_dim, start_pnt, end_pnt)?
        } else {
            let (mut t1, mut t2) = line_line_closest_point(start_pnt, start_vec, end_pnt, end_vec)?;
            let knots = [0.0, 1.0];
            if t1 * t2 < 0.0 {
                // Can not make quadratic UV curve, create Hermite instead
                end_vec = -end_vec;
                // First, Adjust the lengths of direction vectors
                let len = start_pnt.distance(end_pnt);
                t1 = t1.abs();
                t2 = t2.abs();
                let sum = t1 + t2;
                start_vec *= len * t1 / sum;
                end_vec *= len * t2 / sum;
                let herm = HermiteCurve::new(start_pnt, start_vec, end_pnt, end_vec, curve_dim);
                let cntrl_poly = herm.bezier_points();
                let knot_mult = [4usize, 4];
                // degree 2 with four control points, as upstream
                BSplineCurve::create_canonical(&CanonicalData {
                    dim: curve_dim,
                    degree: 2,
                    control_points: &cntrl_poly,
                    form: BSplineCurveForm::Unspecified,
                    knot_multiplicities: &knot_mult,
                    knots: &knots,
                    knot_type: KnotType::Unspecified,
                    weights: None,
                    trim: None,
                })?
            } else {
                let mid_pnt = start_pnt + start_vec * t1;
                let cntrl_poly = [start_pnt, mid_pnt, end_pnt];
                let knot_mult = [3usize, 3];
                let mut weights = [1.0, 1.0, 1.0];
                if (t1 - t2).abs() < EFF_ZERO_SQRT {
                    // Make circular arc
                    let vec = end_pnt - start_pnt;
                    let angle = vec.angle_between(start_vec)?;
                    if let Some(w) = weights.get_mut(1) {
                        *w = det::cos(angle);
                    }
                    BSplineCurve::create_canonical(&CanonicalData {
                        dim: curve_dim,
                        degree: 2,
                        control_points: &cntrl_poly,
                        form: BSplineCurveForm::Unspecified,
                        knot_multiplicities: &knot_mult,
                        knots: &knots,
                        knot_type: KnotType::Unspecified,
                        weights: Some(&weights),
                        trim: None,
                    })?
                } else {
                    // Make parabola
                    BSplineCurve::create_canonical(&CanonicalData {
                        dim: curve_dim,
                        degree: 2,
                        control_points: &cntrl_poly,
                        form: BSplineCurveForm::Unspecified,
                        knot_multiplicities: &knot_mult,
                        knots: &knots,
                        knot_type: KnotType::Unspecified,
                        weights: None,
                        trim: None,
                    })?
                }
            }
        };

        let curve = Curve::from(curve);
        let ivl = curve.natural_interval();
        let (new_3d_curve, uv_curve) = if curve_dim == 2 {
            let lifted = surf.lift_curve(k, &uv_domain, &curve, &ivl, tol, false)?;
            (lifted.curve, curve)
        } else {
            // Project 3D curve onto the plane
            let uv_curves = super::p2::surface_drop_curve_with_context(
                k,
                surf,
                &uv_domain,
                &curve,
                &ivl,
                tol,
                DropSolveContext {
                    solver: &mut services,
                    handle,
                },
            )?;
            let uv_curve = uv_curves.into_iter().next().ok_or_else(|| {
                Failure::new(
                    OP_BLENDING,
                    BlendFailure::BlendingRailOffFace {
                        face,
                        tolerance: tol,
                    },
                )
                .at(EntityRef::Face(face))
                .into_error()
            })?;
            (curve, uv_curve)
        };

        // side effect: delete current this->UVTrimCurves
        set_rail_curve(self.brep_mut(), e, new_3d_curve)?;
        self.set_edgeuse_uv_curve(mate_eu, Some(uv_curve), false, true)?;
        Ok(())
    }

    /// The 3D and UV tangents of `rail` at its end `fv` for `CalcBlendingRail`: the
    /// rail curve's derivative at the end its mate edge use leaves `fv` from, the UV
    /// derivative of that use's UV trim curve (unless `dropped` or without one: the
    /// 3D tangent dropped into the surface at `uv`), both negated at the curve's start.
    fn rail_end_tangents(
        &self,
        k: &Kernel,
        rail: EdgeId,
        fv: VertexId,
        surf: &Surface,
        uv: Point2,
        dropped: bool,
    ) -> Result<(Vec3, Vec2)> {
        let rail_prim = primary_edgeuse(self.brep(), rail)?
            .ok_or_else(|| broken_link(OP_BLENDING, FE_NO_PRIMARY_EU))?;
        let eu = eu1::mate(self.brep(), rail_prim)?
            .ok_or_else(|| broken_link(OP_BLENDING, EU_NO_MATE))?;
        let orient = eu1::orientation(self.brep(), eu)?;
        let curve = self
            .brep()
            .edge(rail)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_BLENDING, RAIL_NO_CURVE))?;
        let ivl = curve.natural_interval();
        let rail_start = edge::vertex(self.brep(), rail)?;
        let mut get_start_tan = false;
        let mut param = ivl.max();
        if (rail_start != Some(fv) && orient == OrientType::Same)
            || (rail_start == Some(fv) && orient == OrientType::Opposite)
        {
            get_start_tan = true;
            param = ivl.min();
        }
        let (_, mut tangent) = evaluate_tangent(k, curve, param, OP_BLENDING)?;
        let uv_curve = eu1::uv_trim_curve(self.brep(), eu)?.0;
        let mut uv_tangent = match uv_curve {
            Some(c) if !dropped => {
                let (_, d) = evaluate_tangent(k, c, param, OP_BLENDING)?;
                Vec2::new(d.x, d.y)
            }
            _ => drop_vector(k, surf, uv, tangent, OP_BLENDING)?,
        };
        if get_start_tan {
            tangent = -tangent;
            uv_tangent = -uv_tangent;
        }
        Ok((tangent, uv_tangent))
    }

    /// `SmFilletEdge::CalcEdgeOnEdge`: edge `e` (of type `SM_FE_ON_EDGE`) gets a copy
    /// of its original (target) edge's B-spline curve, trimmed between its end points
    /// dropped onto it (within the target edge's interval and tolerance) and reversed
    /// when they come in descending order. The edge's uses keep no UV trim curves.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without original edge, its curve, a B-spline copy of it,
    /// or the edge's vertices; `SM_ERR` (status `SM_FE_END_PNT_DROP_FAILURE`) when an
    /// end point does not drop; those of `Trim` and `ReverseParameterization`.
    pub fn calc_edge_on_edge(&mut self, k: &Kernel, e: EdgeId, target: &Brep) -> Result<()> {
        let orig_edge = self
            .fillet_edge(e)?
            .original_edge()
            .ok_or_else(|| broken_link(OP_ON_EDGE, FE_NO_ORIGINAL_EDGE))?;
        // GWC: Stop Fillets from switching SmCurve objects to SmBSplineCurve objs
        let orig_curve = target
            .edge(orig_edge)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_ON_EDGE, SIDE_EDGE_NO_CURVE))?;
        let new_3d_curve = copy_as_b_spline(k, orig_curve)?
            .ok_or_else(|| side_edge_not_b_spline(orig_edge, orig_curve, SM_ERR_NULL_POINTER))?;
        self.finish_edge_on_edge(k, e, target, new_3d_curve, false, false)
    }

    /// [`Self::calc_edge_on_edge`] of an edge of a corner at `corner_vertex` (the fork's
    /// `m_cpCorner`, 63c7962): a rail's end found on the side
    /// edge continued across a seam's vertex (`CalcRailIntEdgeuse`,
    /// [`crate::blend::blend_corner::end::side_edgeuse_across_seam_vertex`]) lies on a
    /// later edge of that chain, so the edge runs from the corner's vertex along the chain
    /// to it, the chain's edges (each trimmed to its interval) joined end to end
    /// (`CreateByJoining`), and is trimmed on the joined curve's natural interval. The walk
    /// takes at most [`crate::blend::blend_corner::end::SIDE_EDGE_CHAIN_STEPS`] edges, as
    /// the fork's.
    ///
    /// # Errors
    /// As [`Self::calc_edge_on_edge`]; `SM_ERR_NULL_POINTER` without the edge's use on the
    /// rail's faceuse; `SM_ERR` for an original edge away from the corner's vertex, a
    /// piece that is not a B-spline, or a chain that does not reach the rail's end's edge;
    /// those of the continuation, `Trim` and `CreateByJoining`.
    pub fn calc_edge_on_edge_at_corner(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &mut Brep,
        corner_vertex: Option<VertexId>,
        tangency_tol_radians: f64,
        roll_over: bool,
    ) -> Result<()> {
        let (start_fv, end_fv) = self.edge_end_vertices(e, OP_ON_EDGE)?;
        let orig_edge = self
            .fillet_edge(e)?
            .original_edge()
            .ok_or_else(|| broken_link(OP_ON_EDGE, FE_NO_ORIGINAL_EDGE))?;
        let orig_curve = target
            .edge(orig_edge)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_ON_EDGE, SIDE_EDGE_NO_CURVE))?;
        let mut new_3d_curve = copy_as_b_spline(k, orig_curve)?
            .ok_or_else(|| side_edge_not_b_spline(orig_edge, orig_curve, SM_ERR_NULL_POINTER))?;
        let mut joined = false;
        let tol_deg = crate::math::rad_to_deg(tangency_tol_radians);
        for fv in [start_fv, end_fv] {
            let Some(corner_vertex) = corner_vertex else {
                break;
            };
            let record = self.fillet_vertex(fv)?;
            let (PointClassType::Edgeuse, Some(EntityRef::Edgeuse(fv_eu))) =
                (record.point_class(), record.point_class_object())
            else {
                continue;
            };
            let fv_edge = eu1::edge(target, fv_eu)?;
            // Not upstream (#10876): in the Roll-over's second pass the rail's end can lie on
            // the edge past the cliff's tangent seam that the corner's own edge was made on,
            // which does not meet the corner's vertex: the chain then starts at the side
            // edge at the vertex that runs on to it across that seam
            let roll_start = if roll_over
                && fv_edge == Some(orig_edge)
                && edge::start_vertex(target, orig_edge)? != Some(corner_vertex)
                && edge::end_vertex(target, orig_edge)? != Some(corner_vertex)
            {
                roll_over_chain_start(
                    k,
                    target,
                    corner_vertex,
                    orig_edge,
                    fv_eu,
                    tangency_tol_radians,
                )?
            } else {
                None
            };
            if roll_start.is_none()
                && (fv_edge == Some(orig_edge) || edge::is_closed(target, orig_edge)?)
            {
                continue;
            }
            let chain_edge = match roll_start {
                Some(eu) => eu1::edge(target, eu)?.ok_or_else(|| {
                    SolidError::invalid_input(OP_ON_EDGE, "a chain edge use has no edge")
                })?,
                None => orig_edge,
            };
            // this edge's edgeuse on the rail's faceuse, and the chain from the corner's vertex
            let fv_faceuse = eu1::faceuse(target, fv_eu)?;
            let mut curr = None;
            for eu in edge::edgeuses(target, orig_edge, None, None)? {
                if curr.is_none() && eu1::faceuse(target, eu)? == fv_faceuse {
                    curr = Some(eu);
                }
            }
            // Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): a rail rolled over a smooth edge
            // ends on a side edge on the face beyond, which the original edge does not bound;
            // the chain is walked on the end face the two side edges share
            if curr.is_none() {
                let shared = match eu1::radial(target, fv_eu)? {
                    Some(r) => eu1::faceuse(target, r)?,
                    None => None,
                };
                for eu in edge::edgeuses(target, orig_edge, None, None)? {
                    if curr.is_none() && shared.is_some() && eu1::faceuse(target, eu)? == shared {
                        curr = Some(eu);
                    }
                }
            }
            if roll_start.is_some() {
                curr = roll_start;
            }
            let mut curr = Some(curr.ok_or_else(|| {
                Failure::new(
                    OP_ON_EDGE,
                    BlendFailure::SideEdgeOffRailFace {
                        edge: orig_edge,
                        edgeuse: fv_eu,
                    },
                )
                .at(EntityRef::Edge(orig_edge))
                .into_error()
            })?);
            if edge::start_vertex(target, chain_edge)? != Some(corner_vertex)
                && edge::end_vertex(target, chain_edge)? != Some(corner_vertex)
            {
                return Err(defect(OP_ON_EDGE, CHAIN_OFF_CORNER));
            }
            let mut pieces: Vec<BSplineCurve> = Vec::new();
            let mut senses: Vec<bool> = Vec::new();
            let mut from = Some(corner_vertex);
            let mut reached = false;
            for _ in 0..crate::blend::blend_corner::end::SIDE_EDGE_CHAIN_STEPS {
                let Some(eu) = curr else {
                    break;
                };
                let piece_edge =
                    eu1::edge(target, eu)?.ok_or_else(|| broken_link(OP_ON_EDGE, EU_NO_EDGE))?;
                let piece_curve = target
                    .edge(piece_edge)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| broken_link(OP_ON_EDGE, CHAIN_EDGE_NO_CURVE))?;
                // SM_CAST_PTR(SmBSplineCurve, copy): a conic or a line is one too; its
                // Trim is its own (virtual), the join reads its B-spline
                let Some(mut piece) = copy_as_b_spline(k, piece_curve)? else {
                    return Err(side_edge_not_b_spline(piece_edge, piece_curve, SM_ERR));
                };
                let mut piece_ivl = edge::interval(target, piece_edge)?;
                piece.trim(k, &mut piece_ivl, TrimMode::Notify)?;
                pieces.push(b_spline_of_piece(&piece)?);
                let start = edge::start_vertex(target, piece_edge)?;
                senses.push(start == from);
                let to = if start == from {
                    edge::end_vertex(target, piece_edge)?
                } else {
                    start
                };
                if Some(piece_edge) == fv_edge {
                    reached = true;
                    break;
                }
                curr = match to {
                    Some(to) => crate::blend::blend_corner::end::side_edgeuse_across_seam_vertex(
                        k, target, eu, to, tol_deg,
                    )?,
                    None => None,
                };
                // Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): a rail rolled over a smooth
                // edge ends on the side edge beyond it, which the chain reaches across that
                // edge's vertex (the walk stops at the rail end's edge)
                if curr.is_none() {
                    curr = match to {
                        Some(to) => {
                            crate::blend::blend_corner::end::side_edgeuse_across_rolled_edge(
                                k,
                                target,
                                eu,
                                to,
                                None,
                                tangency_tol_radians,
                            )?
                        }
                        None => None,
                    };
                }
                from = to;
            }
            if !reached {
                return Err(defect(OP_ON_EDGE, CHAIN_SHORT));
            }
            let joined_curve = BSplineCurve::create_by_joining(&mut pieces, Some(&senses))?;
            new_3d_curve = Curve::from(joined_curve);
            joined = true;
            break;
        }
        self.finish_edge_on_edge(k, e, target, new_3d_curve, joined, !roll_over)
    }

    /// The rest of `CalcEdgeOnEdge` after the curve's copy: the trim between the end
    /// points' drops (on the joined curve's natural interval when `joined`, else on the
    /// original edge's interval), the reversal and the curve's setting. `continue_line`:
    /// at a corner that is not a roll-over, where a straight side edge may be continued past its
    /// end ([`continued_line_segment`]).
    fn finish_edge_on_edge(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        mut new_3d_curve: Curve,
        joined: bool,
        continue_line: bool,
    ) -> Result<()> {
        // get filletEdge vertices
        let (start_fv, end_fv) = self.edge_end_vertices(e, OP_ON_EDGE)?;
        let orig_edge = self
            .fillet_edge(e)?
            .original_edge()
            .ok_or_else(|| broken_link(OP_ON_EDGE, FE_NO_ORIGINAL_EDGE))?;

        // Not the fork's: on a straight side edge
        // continued past its end (a cliff overflow at a concave crease), the segment of its line
        if !joined && continue_line {
            if let Some(line) = continued_line_segment(
                k,
                target,
                orig_edge,
                &new_3d_curve,
                self.vertex_point(start_fv)?,
                self.vertex_point(end_fv)?,
            )? {
                set_rail_curve(self.brep_mut(), e, line)?;
                return Ok(());
            }
        }

        // Trim ThisFilletEdge->OrigCurveCopy by Start and End FilletPoints
        let mut trim_ivl = if joined {
            new_3d_curve.natural_interval() // the chain joined
        } else {
            edge::interval(target, orig_edge)?
        };
        let tol = edge::tolerance(target, orig_edge)?;

        // drop startVertex to thisFilletEdge->OrigCurveCopy
        let start_pnt = self.vertex_point(start_fv)?;
        let param1 = match drop_param(k, &new_3d_curve, &trim_ivl, start_pnt, tol) {
            Ok(Some(t)) => t,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            failed => {
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(defect_after(OP_ON_EDGE, EDGE_END_NO_DROP, failed.err()));
            }
        };

        // drop endVertex to thisFilletEdge->OrigCurveCopy
        let end_pnt = self.vertex_point(end_fv)?;
        let param2 = match drop_param(k, &new_3d_curve, &trim_ivl, end_pnt, tol) {
            Ok(Some(t)) => t,
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            failed => {
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(defect_after(OP_ON_EDGE, EDGE_END_NO_DROP, failed.err()));
            }
        };

        // set 3DCurve->interval = ordered[startDropparameter, endDropParameter]
        if param1 > param2 {
            let _ = trim_ivl.set_min_max(param2, param1);
        } else {
            let _ = trim_ivl.set_min_max(param1, param2);
        }
        new_3d_curve.trim(k, &mut trim_ivl, TrimMode::Notify)?; // may snap sIvl by tol to existing knots

        // reverse curve if needed
        if param1 > param2 {
            new_3d_curve.reverse_parameterization(k, &trim_ivl)?;
        }

        // set Curve (side effect: delete current this->UVTrimCurves)
        set_rail_curve(self.brep_mut(), e, new_3d_curve)?;
        Ok(())
    }

    /// The tangent of the target side edge fillet vertex `fv` is classified to (at its
    /// original parameter), oriented away from the corner's vertex `cp_vertex` at the
    /// start (`is_start`) or towards it at the end, for `CalcFilletEnd`.
    pub fn side_edge_tangent(
        &self,
        k: &Kernel,
        fv: VertexId,
        target: &Brep,
        cp_vertex: Option<VertexId>,
        is_start: bool,
    ) -> Result<Vec3> {
        let record = self.fillet_vertex(fv)?;
        let t = record.original_t_param();
        let eu = match record.point_class_object() {
            Some(EntityRef::Edgeuse(eu)) => eu,
            None => return Err(broken_link(OP_END, CLASS_NO_OBJECT)),
            Some(_) => return Err(invalid(OP_END, "classification object is not an edge use")),
        };
        let e = eu1::edge(target, eu)?.ok_or_else(|| invalid(OP_END, "edge use without edge"))?;
        let curve = target
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_END, SIDE_EDGE_NO_CURVE))?;

        // the derivative of the body's own side-edge curve at the vertex's parameter: zero
        // where that curve's parametrization stops there (repeated control points), a
        // fact of the input, not of the fillet
        let (_, d) = evaluate_tangent(k, curve, t, OP_END)?;
        if d.length_squared() < EFF_ZERO_SQ {
            return Err(
                Failure::new(OP_END, BlendFailure::SideEdgeTangentVanishes { edge: e, t })
                    .at(EntityRef::Edge(e))
                    .into_error(),
            );
        }
        let mut tan = d;

        let e_prim = primary_edgeuse(target, e)?
            .ok_or_else(|| invalid(OP_END, "edge without primary edge use"))?;
        let orient = eu1::orientation(target, e_prim)?;
        let v = edge::vertex(target, e)?;
        let at_corner = v == cp_vertex;
        let flip = if is_start {
            (at_corner && orient == OrientType::Same)
                || (!at_corner && orient == OrientType::Opposite)
        } else {
            (!at_corner && orient == OrientType::Same)
                || (at_corner && orient == OrientType::Opposite)
        };
        if flip {
            tan = -tan;
        }
        Ok(tan)
    }

    /// Whether every point of rail `e`'s curve lies farther from `new_box` (a proved box
    /// holding the split-off face) than the zone tolerance [`classify_face_point`](super::p1::classify_face_point) allows,
    /// so that none of its points can be classified as on `new_face`. `false` when the
    /// curve has no proved box, and then the point is classified as upstream.
    pub fn rail_is_apart_from(
        &self,
        k: &Kernel,
        e: EdgeId,
        target: &Brep,
        orig_face: FaceId,
        new_box: &Extent3d,
    ) -> Result<bool> {
        // `should_swap_faces` evaluates a point of the curve when the edge's interval is a
        // forward interval, or, without one, of its curve classification; without either it
        // takes the fillet corner's vertex, which the rail's box says nothing about.
        let interval = self.brep().edge(e)?.interval;
        let fe = self.fillet_edge(e)?;
        let evaluated = if !(interval.is_init() || interval.has_negative_length()) {
            interval
        } else if let Some(cc) = fe.curve_class() {
            cc.interval()
        } else {
            return Ok(false);
        };
        let Some(curve) = self.brep().edge(e)?.curve.as_ref() else {
            return Ok(false);
        };
        // the box must cover every parameter the classifier evaluates
        let natural = curve.natural_interval();
        if !evaluated.is_contained_by(&natural, 0.0) {
            return Ok(false);
        }
        let rail_box = match curve.certified_bounding_box(k, &natural) {
            Ok(Some(b)) => b,
            Err(error) if error.is_unported_or_cancelled() => return Err(error),
            Ok(None) | Err(_) => return Ok(false),
        };
        let zone = zone_tol3d(k, face2::tolerance(target, orig_face)?);
        Ok(rail_box.min_distance(new_box) > zone)
    }

    /// `SmFilletGeom::FindEdgeTangentAtPoint(lRailIndex, lEndIndex)`: the unit tangent,
    /// at the original parameter, of the target edge the given end of rail
    /// `rail_index` of geometry `g` is classified to (`SM_PC_EDGE`); `None` for other
    /// classifications or a zero tangent (`rbFoundTangent = FALSE`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without the classification edge or its curve;
    /// [`SolidError::InvalidInput`] for a rail index above 1, a missing rail or vertex,
    /// or an edge classification object that is not an edge; those of the evaluation.
    pub fn find_edge_tangent_at_point(
        &self,
        k: &Kernel,
        g: FilletGeomId,
        rail_index: usize,
        end_index: usize,
        target: &Brep,
    ) -> Result<Option<Vec3>> {
        let rail = self
            .geom(g)?
            .rails
            .get(rail_index)
            .copied()
            .ok_or_else(|| invalid(OP_TANGENT, "rail index past 1"))?
            .ok_or_else(|| invalid(OP_TANGENT, "fillet geometry without rail"))?;
        let mut fv = edge::vertex(self.brep(), rail)?;
        if end_index != 0 {
            fv = edge::other_vertex(self.brep(), rail, fv)?;
        }
        let fv = fv.ok_or_else(|| invalid(OP_TANGENT, "rail without vertex"))?;
        let record = self.fillet_vertex(fv)?;

        if record.point_class() == PointClassType::Edge {
            let t = record.original_t_param();
            let e = match record.point_class_object() {
                Some(EntityRef::Edge(e)) => e,
                None => return Err(broken_link(OP_TANGENT, CLASS_NO_OBJECT)),
                Some(_) => return Err(invalid(OP_TANGENT, "classification object is not an edge")),
            };
            let curve = target
                .edge(e)?
                .curve
                .as_ref()
                .ok_or_else(|| broken_link(OP_TANGENT, SIDE_EDGE_NO_CURVE))?;
            let (_, d) = evaluate_tangent(k, curve, t, OP_TANGENT)?;
            if d.length_squared() > EFF_ZERO_SQ {
                return Ok(Some(d.unitize_or_z()));
            }
        }
        // SM_PC_VERTEX: someday we will look at all edges at this vertex
        Ok(None)
    }

    /// `SmFilletGeom::GetRailIndexOfVertexuse(pFVU)`: the rail of geometry `g` that has
    /// `vu` at one of its ends (`GetRailVertexuse`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a `None` vertex use; `SM_ERR` (upstream: `lIdx = 0`)
    /// when `vu` is at neither rail's ends; those of [`FilletBrep::rail_vertexuse`] (a
    /// missing rail).
    pub fn rail_index_of_vertexuse(
        &self,
        g: FilletGeomId,
        vu: Option<VertexuseId>,
    ) -> Result<usize> {
        // NER( pFVU )
        let vu = Some(vu.ok_or_else(|| broken_link(OP_RAIL_VU, NO_VERTEXUSE))?);
        if self.rail_vertexuse(g, 0, 0)? == vu || self.rail_vertexuse(g, 0, 1)? == vu {
            return Ok(0);
        }
        if self.rail_vertexuse(g, 1, 0)? == vu || self.rail_vertexuse(g, 1, 1)? == vu {
            return Ok(1);
        }
        Err(defect(OP_RAIL_VU, VU_OFF_RAILS))
    }

    /// `SmFilletGeom::GetRailVertex(lRailIndex, lEndIndex)`: the fillet vertex of the
    /// rail-end vertex use (`GetRailVertexuse`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without the vertex use or its vertex (upstream
    /// dereferences `NULL`); those of [`FilletBrep::rail_vertexuse`].
    pub fn rail_vertex(
        &self,
        g: FilletGeomId,
        rail_index: usize,
        end_index: usize,
    ) -> Result<VertexId> {
        let vu = self
            .rail_vertexuse(g, rail_index, end_index)?
            .ok_or_else(|| invalid(OP_RAIL_V, "rail end without vertex use"))?;
        self.brep()
            .vertexuse(vu)?
            .vertex
            .ok_or_else(|| invalid(OP_RAIL_V, "vertex use without vertex"))
    }

    /// `SmFilletGeom::SetUpRailPoint(lRailIndex, lEndIndex, dParameter,
    /// pOptPointClass)`: unless processed, the fillet vertex at that rail end takes
    /// the rail curve's point at `parameter`, an unknown type (a rail/edge-use or
    /// rail/vertex type with a copy of `opt_point_class` classified to an edge or a
    /// vertex) and is processed; its vertex use takes the fillet surface parameters
    /// `(parameter, v)` of that corner of the surface's domain.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without fillet surface; [`SolidError::InvalidInput`]
    /// without the vertex use, vertex, rail or rail curve (upstream dereferences
    /// `NULL`); those of [`FilletBrep::rail_vertexuse`] and the evaluation.
    pub fn set_up_rail_point(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        rail_index: usize,
        end_index: usize,
        parameter: f64,
        opt_point_class: Option<&PointClassification<EntityRef>>,
    ) -> Result<()> {
        let vu = self
            .rail_vertexuse(g, rail_index, end_index)?
            .ok_or_else(|| invalid(OP_SETUP, "rail end without vertex use"))?;
        let fillet_vert = self
            .brep()
            .vertexuse(vu)?
            .vertex
            .ok_or_else(|| invalid(OP_SETUP, "vertex use without vertex"))?;

        if self.fillet_vertex(fillet_vert)?.is_processed() {
            return Ok(());
        }

        let rail = self
            .geom(g)?
            .rail(rail_index)
            .ok_or_else(|| invalid(OP_SETUP, "fillet geometry without rail"))?;
        let rail_curve = self
            .brep()
            .edge(rail)?
            .curve
            .as_ref()
            .ok_or_else(|| invalid(OP_SETUP, "rail without curve"))?;
        let s3d_pnt = rail_curve.evaluate_point(k, parameter)?;

        let fv = self.fillet_vertex_mut(fillet_vert)?;
        fv.set_fillet_vertex_type(FilletVertexType::Unknown);
        if let Some(pc) = opt_point_class {
            fv.copy_point_class(pc);

            if pc.point_class() == PointClassType::Edge {
                fv.set_fillet_vertex_type(FilletVertexType::RailXEdgeuse);
            }

            if pc.point_class() == PointClassType::Vertex {
                fv.set_fillet_vertex_type(FilletVertexType::RailXVertex);
            }
        }

        self.set_vertex_point(fillet_vert, s3d_pnt)?; //cbi: untrimmed pt: incorrect.

        // Get UV value (in the fillet surface) for this corner vertexuse
        let surface = self
            .geom(g)?
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_SETUP, GEOM_NO_SURFACE))?;
        let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
        let mut uv = uv_domain.evaluate(end_index as f64, rail_index as f64);
        uv.x = parameter;

        self.fillet_vertexuse_mut(vu)?.set_uv_point(uv);

        self.fillet_vertex_mut(fillet_vert)?
            .set_status(FilStatus::Processed);
        Ok(())
    }

    /// The tangent-rollover guesses of geometry `g`'s rails
    /// (`SmConstantRadiusFS::LoadInitialValues` with `g` as the geometry for the
    /// surfaces): per rail, the other surface's UV position of the first rail edge use
    /// whose vertex is `SM_FV_RAIL_X_EDGEUSE` and whose intersection point is set.
    ///
    /// # Errors
    /// [`SolidError::NotFound`] for dangling ids.
    pub fn rollover_guesses(&self, g: FilletGeomId) -> Result<RolloverGuesses> {
        let geometry = self.geom(g)?;
        let mut out = RolloverGuesses {
            tangent_rollover: geometry.fillet_geom_type() == FilletGeomType::TangentRollover,
            ..RolloverGuesses::default()
        };
        if !out.tangent_rollover {
            return Ok(out);
        }
        for (rail_index, slot) in out.rails.iter_mut().enumerate() {
            let Some(rail) = geometry.rail(rail_index) else {
                continue;
            };
            let mut found = None;
            for eu in edge::edgeuses(self.brep(), rail, None, None)? {
                let Some(vu) = eu1::vertexuse(self.brep(), eu)? else {
                    continue;
                };
                let Ok(fvu) = self.fillet_vertexuse(vu) else {
                    continue;
                };
                let Some(fv) = self.brep().vertexuse(vu)?.vertex else {
                    continue;
                };
                let Ok(fvtx) = self.fillet_vertex(fv) else {
                    continue;
                };
                if fvtx.fillet_vertex_type() != FilletVertexType::RailXEdgeuse {
                    continue;
                }
                // Its uv should be set, and we should use it for srf2 guess.
                let tsect = fvu.tsect_pnt();
                if matches!(
                    tsect.point_type,
                    IntersectionPointType::Undefined | IntersectionPointType::Unknown
                ) {
                    continue;
                }
                found = Some(tsect.uv_pos(if rail_index == 0 {
                    SrfIndex::Second
                } else {
                    SrfIndex::First
                }));
                break;
            }
            *slot = Some(found);
        }
        Ok(out)
    }

    /// The opposite-rail point at the same cross-section station as `at` (`uv` on `fb_face`'s
    /// surface, rail `ii`, rail `tangent`), for [`fillet_side_at_rail`].
    ///
    /// Why at the same station and not by 3D closest point onto the other rail
    /// ([`Self::other_rail_point`]): [`fillet_side_at_rail`]'s proof requires the station chord
    /// `c = rho_j(s) - rho_i(s)`. On a tapering fillet whose two rails converge sharply to a
    /// shared crest vertex (such as a round over an acute-angle mitre seam), an unconstrained 3D
    /// closest-point drop onto the other rail can snap to the shared crest instead of the
    /// opposite rail at the same station; when the rail curves toward the kept body, that
    /// secant chord projects onto the kept side and deletes the rest of the body.
    ///
    /// Reading the opposite boundary at the fixed longitudinal parameter on `fb_face`'s surface
    /// gives the exact same-station point for open strips (`BSplineSurface`, `ProceduralBlend`,
    /// `Sphere` patches) and, via the opposite rail's cross-section parameter, for periodic or
    /// trimmed strips (analytic cylinders including overhanging planar weld beads, and tori).
    /// Returns `None` when `fb_face` has no surface or the rail does not follow a surface
    /// iso-parameter, letting the caller use [`Self::other_rail_point`].
    ///
    /// # Errors
    ///
    /// Those of the face, surface, curve and drop evaluations.
    #[allow(clippy::too_many_arguments)]
    pub fn same_station_other_rail_point(
        &self,
        k: &Kernel,
        fillet_brep: &Brep,
        fb_face: Option<FaceId>,
        geom: &super::p1::FilletGeom,
        ii: usize,
        at: Point3,
        uv: Point2,
        tangent: Vec3,
    ) -> Result<Option<Point3>> {
        use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
        use crate::surface::surface::p5::DropPointOptions;

        let Some(face_id) = fb_face else {
            return Ok(None);
        };
        let Some(surf) = fillet_brep.face(face_id)?.surface.as_ref() else {
            return Ok(None);
        };
        let flags = EvaluateFlags {
            u_side: Side::Left,
            v_side: Side::Left,
            only_upper_half: true,
            non_zero_tangents: false,
        };
        let derivs = surf.evaluate(k, uv, 1, 1, flags)?;
        let Some(&su) = derivs.get(1).and_then(|row| row.first()) else {
            return Ok(None);
        };
        let Some(&sv) = derivs.first().and_then(|row| row.get(1)) else {
            return Ok(None);
        };
        let t_len = tangent.length();
        let (su_len, sv_len) = (su.length(), sv.length());
        if t_len <= EFF_ZERO || (su_len <= EFF_ZERO && sv_len <= EFF_ZERO) {
            return Ok(None);
        }
        let cos_u = if su_len > EFF_ZERO {
            (su.dot(tangent) / (su_len * t_len)).abs()
        } else {
            0.0
        };
        let cos_v = if sv_len > EFF_ZERO {
            (sv.dot(tangent) / (sv_len * t_len)).abs()
        } else {
            0.0
        };
        // Only apply the iso-station correspondence when the rail runs along a surface
        // coordinate direction (within ~25 deg of an iso-curve).
        if cos_u.max(cos_v) < 0.9 {
            return Ok(None);
        }
        let u_along = cos_u >= cos_v;
        let domain = surf.natural_uv_domain_with_nurb(k)?;
        let (w_axis, w_here, w_min, w_max) = if u_along {
            (SurfParamType::V, uv.y, domain.min().y, domain.max().y)
        } else {
            (SurfParamType::U, uv.x, domain.min().x, domain.max().x)
        };
        let w_span = w_max - w_min;
        let w_tol = 1e-4 * w_span.max(1.0);
        let (closed_w, _) = surf.is_closed(k, &domain, w_axis, None, false)?;
        let make_uv = |w: f64| {
            if u_along {
                Point2::new(uv.x, w)
            } else {
                Point2::new(w, uv.y)
            }
        };
        let dist_tol = fillet_brep.tolerance().max(EFF_ZERO_SQRT);
        if !closed_w && w_span > EFF_ZERO {
            let w_other = if (w_here - w_min).abs() <= w_tol {
                Some(w_max)
            } else if (w_here - w_max).abs() <= w_tol {
                Some(w_min)
            } else {
                None
            };
            if let Some(w_other) = w_other {
                let p = surf.evaluate_point(k, make_uv(w_other))?;
                if p.distance(at) > dist_tol {
                    return Ok(Some(p));
                }
            }
        }
        // Periodic or trimmed cross-section (e.g. analytic cylinder or torus): read the opposite
        // rail's cross-section parameter on `surf` and evaluate at this station's longitudinal
        // parameter.
        let other = 1 - ii;
        let mut rails: Vec<EdgeId> = geom.rail(other).into_iter().collect();
        rails.extend_from_slice(if other == 0 {
            &geom.other_rails1
        } else {
            &geom.other_rails2
        });
        let pseudo = self.brep();
        let mut best: Option<Point3> = None;
        for rail in rails {
            let Some(curve) = pseudo.edge(rail)?.curve.as_ref() else {
                continue;
            };
            let ivl = curve.natural_interval();
            let sample = curve.evaluate_point(k, ivl.evaluate(0.5))?;
            let dropped =
                surf.drop_point::<NoObject>(k, sample, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                continue;
            }
            let w_other = if u_along {
                dropped.result_uv.y
            } else {
                dropped.result_uv.x
            };
            let p = surf.evaluate_point(k, make_uv(w_other))?;
            if p.distance(at) <= dist_tol {
                continue;
            }
            if best.is_none_or(|q| p.distance(at) < q.distance(at)) {
                best = Some(p);
            }
        }
        Ok(best)
    }

    /// The point nearest to `at` on the other side's rails of `geom` (the rail `1 - ii` and
    /// that side's other rails, as the pseudo B-rep holds their curves), for
    /// [`fillet_side_at_rail`], each searched over its curve's own range. The pseudo B-rep's
    /// rails run the whole fillet, also where the fillet B-rep has no edge of the other rail
    /// (a fillet ending against an earlier round). `None` where that side has no rail with a
    /// curve, or `at` drops onto none.
    ///
    /// # Errors
    ///
    /// Those of the edge lookups, the drops and the evaluations.
    pub fn other_rail_point(
        &self,
        k: &Kernel,
        geom: &super::p1::FilletGeom,
        ii: usize,
        at: Point3,
    ) -> Result<Option<Point3>> {
        let other = 1 - ii;
        let mut rails: Vec<EdgeId> = geom.rail(other).into_iter().collect();
        rails.extend_from_slice(if other == 0 {
            &geom.other_rails1
        } else {
            &geom.other_rails2
        });
        let pseudo = self.brep();
        let mut nearest: Option<Point3> = None;
        for rail in rails {
            let Some(curve) = pseudo.edge(rail)?.curve.as_ref() else {
                continue;
            };
            // the rail curve's own range: a pseudo B-rep rail edge's interval is not set
            // when the trim runs
            let interval = curve.natural_interval();
            let dropped = curve.drop_point(
                k,
                &interval,
                at,
                None,
                edge::tolerance(pseudo, rail)?,
                None,
                SolverOperation::Minimize,
            )?;
            if !dropped.success {
                continue;
            }
            let (p, _) = evaluate_tangent(k, curve, dropped.parameter, OP_TRIM)?;
            if nearest.is_none_or(|q| p.distance(at) < q.distance(at)) {
                nearest = Some(p);
            }
        }
        Ok(nearest)
    }
}

/// The fillet B-rep face that holds geometry `geom`'s fillet surface (`GetFilletSurface()`
/// once `MakeFaceBrep` transferred it to `fillet_brep`), if any.
pub fn own_fillet_face(geom: &super::p1::FilletGeom, fillet_brep: &Brep) -> Option<FaceId> {
    let Some(super::p1::FilletSurfaceStorage::ManagedFace { body, face }) = geom.fillet_surface
    else {
        return None;
    };
    let serial = fillet_brep.notify_serial()?;
    let identity = crate::topology::brep::p3::topology_ref(
        serial,
        EntityRef::Brep(crate::topology::BrepId::from_index(0)),
    );
    (identity == body).then_some(face)
}

/// `pFace->GetSurface() == GetFilletSurface()`: pointer identity of `face`'s surface and
/// the fillet surface on face `own` (the same face's, or one carrying the same owner, as
/// every record standing for one upstream surface object does). No fillet face: `false`.
pub fn same_surface(brep: &Brep, face: Option<FaceId>, own: Option<FaceId>) -> Result<bool> {
    let (Some(face), Some(own)) = (face, own) else {
        return Ok(false);
    };
    if face == own {
        return Ok(true);
    }
    let (a, b) = (
        brep.face(face)?.surface.as_ref(),
        brep.face(own)?.surface.as_ref(),
    );
    Ok(match (a, b) {
        (Some(x), Some(y)) => x.owner().is_some_and(|o| Some(o) == y.owner()),
        _ => false,
    })
}

/// Not upstream (#10876): the use of the edge at `corner_vertex` that runs on across the cliff's
/// tangent seam at its far end into `far_edge`
/// ([`crate::blend::blend_corner::end::side_edgeuse_across_rolled_edge`]), for the Roll-over's
/// second pass; `None` when no edge there does. The use is the one on the faceuse of the rail
/// end's use `rail_eu` (on `far_edge`), else on the faceuse of its radial (the face beyond the
/// rail end's edge), as the chain on the original edge takes it: never an arbitrary use of the
/// edge, whose continuation would walk the other face.
///
/// # Errors
/// Those of the topology walks and the continuation.
fn roll_over_chain_start(
    k: &Kernel,
    target: &mut Brep,
    corner_vertex: VertexId,
    far_edge: EdgeId,
    rail_eu: EdgeuseId,
    tangency_tol_radians: f64,
) -> Result<Option<EdgeuseId>> {
    let own = eu1::faceuse(target, rail_eu)?;
    let beyond = match eu1::radial(target, rail_eu)? {
        Some(r) => eu1::faceuse(target, r)?,
        None => None,
    };
    for x in crate::topology::vertex::edges(target, corner_vertex, None)? {
        if x == far_edge || edge::is_closed(target, x)? {
            continue;
        }
        let far = if edge::start_vertex(target, x)? == Some(corner_vertex) {
            edge::end_vertex(target, x)?
        } else {
            edge::start_vertex(target, x)?
        };
        let Some(far) = far else {
            continue;
        };
        // the use of `x` on the rail end's faceuse, else on the faceuse beyond its edge
        let uses = edge::edgeuses(target, x, None, None)?;
        let mut on = None;
        for want in [own, beyond] {
            if on.is_some() || want.is_none() {
                continue;
            }
            for &u in &uses {
                if on.is_none() && eu1::faceuse(target, u)? == want {
                    on = Some(u);
                }
            }
        }
        let Some(eu) = on else {
            continue;
        };
        let next = crate::blend::blend_corner::end::side_edgeuse_across_rolled_edge(
            k,
            target,
            eu,
            far,
            None,
            tangency_tol_radians,
        )?;
        if let Some(next) = next {
            if eu1::edge(target, next)? == Some(far_edge) {
                return Ok(Some(eu));
            }
        }
    }
    Ok(None)
}

/// The side of a rail a fillet lies on (#15129): the unit chord from `at` on the rail to
/// `other` on the other rail, less its part along the rail's `tangent`. `None` where the
/// tangent vanishes or the chord runs along the rail.
///
/// Why the chord and not the fillet face's binormal: at a station the rails are
/// `rho_i = m - r_i n_i`, the centre `m` less each offset `r_i` along its face's unit normal
/// `n_i` (towards the fillet). The chord from rail i is `c = rho_j - rho_i = r_i n_i - r_j n_j`,
/// and with `t_i` the unit direction square to the edge in face i at its rail, pointing into
/// face i's piece under the fillet, `n_i . t_i = 0` gives `c . t_i = -r_j (n_j . t_i)`.
/// Between planes meeting at the wedge angle `w` that is `r_j sin(w)`: positive for every
/// positive offset and every wedge between 0 and 180 degrees, so the chord always points
/// into the piece to delete. The fillet face's binormal instead leaves the rail at the
/// section's own angle to the face: 0 for a round (tangent to its face), the toe angle for
/// a chamfer (under 90 degrees), but past 90 degrees for a convex section that leans back
/// over its toe (a weld bead past its overhang bound), and its binormal then points into
/// the other piece, which was deleted with the whole body behind it. Where
/// `c . t_i` is not positive (faces tangent along the edge), or at a fillet edge across
/// the fillet, whose chord lies in its section's plane, the rule has no side, and the
/// face's binormal decides ([`chosen_piece`]).
#[must_use]
pub fn fillet_side_at_rail(at: Point3, tangent: Vec3, other: Point3) -> Option<Vec3> {
    let chord = other - at;
    let t2 = tangent.dot(tangent);
    if t2 <= EFF_ZERO_SQ {
        return None;
    }
    let square = chord - tangent * (chord.dot(tangent) / t2);
    let length = square.dot(square).sqrt();
    (length > EFF_ZERO).then(|| square * (1.0 / length))
}

/// Of the original face's pieces along a rail (each an index and its binormal at the rail,
/// unit and pointing into the piece), the one the fillet lies over: the piece whose binormal
/// makes the largest dot with the fillet's `side` ([`fillet_side_at_rail`]), above
/// `SM_EFF_ZERO_SQRT`. `None` where no piece passes (the chord square to the face: no side).
#[must_use]
pub fn inside_piece(side: Vec3, pieces: &[(usize, Vec3)]) -> Option<usize> {
    let mut inside = None;
    let mut best = EFF_ZERO_SQRT;
    for &(index, binormal) in pieces {
        let dot = side.dot(binormal);
        if dot > best {
            best = dot;
            inside = Some(index);
        }
    }
    inside
}

/// The piece the trim deletes along a rail, of `pieces` ([`inside_piece`]): the one on
/// the chord's side (`side`, [`fillet_side_at_rail`]), asked for only when there is a piece
/// to choose; where the chord gives no piece, the one on the fillet face's `binormal`, the
/// rule before the chord.
///
/// No candidate piece (a rail whose edge uses lie on none of the faces the main rail names,
/// as a rollover's other rail can) chooses none and deletes none; `side` is not asked. The
/// chord gives no piece where no point of the other rail is found or the chord is square
/// to the pieces: at a fillet edge that runs across the fillet rather than along it (the
/// end of a round where it meets the next round's face, at a corner ball), whose other
/// rail lies in the plane of its section. The binormal is right there: it fails only for
/// a section that leaves a rail along the joint steeper than 90 degrees, where the chord
/// has its side. Neither giving a piece chooses none, as before.
pub fn chosen_piece(
    pieces: &[(usize, Vec3)],
    binormal: Vec3,
    side: impl FnOnce() -> Result<Option<Vec3>>,
) -> Result<Option<usize>> {
    if pieces.is_empty() {
        return Ok(None);
    }
    let by_chord = side()?.and_then(|side| inside_piece(side, pieces));
    Ok(by_chord.or_else(|| inside_piece(binormal, pieces)))
}

/// An end vertex of a blending rail (`at_end`: its end, else its start) that is not on its
/// original face `face` within `tolerance`, the largest tolerance its solve tried
/// ([`BlendFailure::BlendingRailEndOffFace`], at the face).
#[track_caller]
fn rail_end_off_face(face: FaceId, vertex: VertexId, at_end: bool, tolerance: f64) -> SolidError {
    Failure::new(
        OP_BLENDING,
        BlendFailure::BlendingRailEndOffFace {
            face,
            vertex,
            at_end,
            tolerance,
        },
    )
    .at(EntityRef::Face(face))
    .into_error()
}

/// The body's edge `edge` along which an edge-on-edge fillet edge runs, whose curve is not
/// of a B-spline class ([`BlendFailure::SideEdgeCurveNotBSpline`], at the edge), with the
/// `status` of the site it replaces.
#[track_caller]
fn side_edge_not_b_spline(edge: EdgeId, curve: &Curve, status: i32) -> SolidError {
    Failure::new(
        OP_ON_EDGE,
        BlendFailure::SideEdgeCurveNotBSpline {
            edge,
            kind: curve.type_string(),
        },
    )
    .with_status(status)
    .at(EntityRef::Edge(edge))
    .into_error()
}

/// The two fillet geometries of a copy have different solvers: the caller's set-up
/// ([`FilletSetUp::CopySourceSolver`]), keeping upstream's `SM_ERR` (it checks the
/// solvers, it does not dereference them).
#[track_caller]
pub fn copy_other_solver() -> SolidError {
    Failure::new(
        OP_COPY,
        BlendFailure::FilletSetUpInvalid(FilletSetUp::CopySourceSolver),
    )
    .with_status(SM_ERR)
    .into_error()
}

/// The fillet geometry a copy is taken from lacks `part` (its B-spline fillet surface or
/// centre line): the caller's set-up, since the geometry is the caller's, keeping the
/// `SM_ERR_NULL_POINTER` of the `NER` it replaces.
#[track_caller]
pub fn copy_source_lacks(part: FilletSetUp) -> SolidError {
    Failure::new(OP_COPY, BlendFailure::FilletSetUpInvalid(part))
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// A defect ([`BlendFailure::Defect`]) with the status `SM_ERR` of the `SER` it replaces.
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// A defect ([`BlendFailure::Defect`]) with the status `SM_ERR` of the `SER` it replaces,
/// keeping `cause`, the error of the step that failed, where there is one (rule 6): its
/// class decides whether the failure reads as a defect or a refusal.
#[track_caller]
pub fn defect_after(op: &'static str, why: &'static str, cause: Option<SolidError>) -> SolidError {
    let failure = Failure::new(op, BlendFailure::Defect { why });
    match cause {
        Some(cause) => failure.caused_by(cause),
        None => failure,
    }
    .into_error()
}

/// A defect ([`BlendFailure::Defect`]) of an object the kernel built and that is not
/// there, with the status `SM_ERR_NULL_POINTER` of the `NER` it replaces.
#[track_caller]
pub fn broken_link(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

// Why each step that fails here is the kernel's fault (`BlendFailure::Defect`).

/// Why a piece's B-spline is not there ([`b_spline_of_piece`]).
const NOT_A_B_SPLINE_KIND: &str = "a side edge's curve copy passed the B-spline class test \
     but is none of the kinds (B-spline, line, conic) that class holds, each of which has its \
     B-spline";
/// Why a curve evaluation has no derivative ([`evaluate_tangent`]).
const NO_FIRST_DERIVATIVE: &str = "the curve's evaluation succeeded but returned no first \
     derivative, which it returns for every order asked";
/// Why a vector dropped into a surface's UV space is not there ([`drop_vector`]).
const NO_DROPPED_VECTOR: &str = "the drop of one vector into the surface's UV space succeeded \
     but returned no vector, though it returns one per vector given";
/// Why a point solve's first solution is not there ([`first_uv`]).
const NO_FIRST_SOLUTION: &str = "a point solve's first solution is not there, though each \
     caller reads it only after the solve was found not to be empty";
/// Why an index to move is past the list ([`move_tsp`]).
pub const MOVE_PAST_LIST: &str = "an intersection point to move is past its list, though the \
     callers move only between positions of the list they hold";
/// Why an item to compare is not in the list ([`move_tsp`]).
const MOVE_CHECKED_INDEX: &str = "an intersection point to compare is not in its list, though \
     both positions were just checked to be inside it";
/// Why the chain does not start at the corner's vertex.
const CHAIN_OFF_CORNER: &str = "the side edge an edge-on-edge fillet edge starts its chain on \
     does not meet the corner's vertex, though a corner builds these edges on the side edges at \
     its vertex";
/// Why the chain does not reach the rail's end.
const CHAIN_SHORT: &str = "the walk from the corner's vertex along the side-edge chain did not \
     reach the edge the rail's end lies on, though that end was found by walking the same chain \
     with the same continuations and step bound";
/// Why an end of an edge-on-edge fillet edge does not drop onto its edge.
const EDGE_END_NO_DROP: &str = "the drop of an end of an edge-on-edge fillet edge onto a copy \
     of the edge it runs on found no point within the edge's tolerance, though the kernel placed \
     that end on that edge";
/// Why a fillet edge's end vertices are not processed.
pub const END_NOT_PROCESSED: &str = "an end vertex of the fillet edge is not processed yet, though \
     the executive calculates a fillet end or a set-back rail only after placing both its \
     vertices";
/// Why an end of a fillet end has no foot on the fillet surface.
pub const END_NO_FOOT_ON_FILLET: &str = "the closest-point solve of a fillet end's vertex on the \
     fillet surface found no point, though a minimum over the surface's closed, bounded natural \
     domain always exists";
/// Why a rail runs along neither iso line.
pub const RAIL_NOT_ISO: &str = "the rail without a UV curve runs along neither v iso line of its \
     fillet surface, though the solver builds the fillet surface with its two rails at the ends \
     of its v domain";
/// Why an end of a set-back rail does not drop onto its rail.
pub const SET_BACK_END_NO_DROP: &str = "the drop of an end of the set-back rail onto the rail it is \
     cut from found no point within ten times the solver's tolerance, though the kernel placed \
     that end on that rail";
/// Why a side edge use lies on neither rail's face.
pub const SIDE_EU_OFF_RAILS: &str = "the side edge use lies on neither rail's original face, nor \
     does its radial use or a rolled rail's face, though side edge uses are taken from the faces \
     the geometry's rails end on";
/// Why a vertex use is at neither rail's ends.
pub const VU_OFF_RAILS: &str = "the vertex use is at neither end of either rail of the geometry, \
     though the callers ask only for a vertex use at an end of that geometry's rails";
/// Why a rail's edge lies between two other fillets' faces.
pub const RAIL_EDGE_NOT_OWN: &str = "a rail's edge of the fillet B-rep lies between two faces, \
     neither of them this fillet's own, though every rail is an edge of its own fillet's face";
/// Why a rail's midpoint does not drop onto its mated edge.
pub const MID_POINT_NO_DROP: &str = "the drop of the midpoint of a rail's edge onto the body's edge \
     it is mated to found no point within their tolerances, though the mate was found where the \
     two edges coincide within those tolerances";
/// Why the last curve of the chain is not there.
pub const LAST_CURVE_NONE: &str = "the last curve of the side-curve chain is not there, though the \
     chain holds the curves of fillet edges whose curves are already calculated";
/// Why a side edge use is past its list.
pub const SIDE_EU_PAST_LIST: &str = "a side edge use's position is past its list, though the loop \
     reads only positions below its length";
/// Why an edge use has no edge.
pub const EU_NO_EDGE: &str = "an edge use has no edge, though the kernel links every edge use to \
     its edge";
/// Why a fillet geometry has no fillet surface.
pub const GEOM_NO_SURFACE: &str = "the fillet geometry has no fillet surface, though the solver \
     gives every geometry its surface before its edges and rail points are calculated";
/// Why a fillet edge has no vertex.
const FE_NO_VERTEX: &str = "a fillet edge has no vertex at an end, though the kernel builds \
     every fillet edge between two fillet vertices";
/// Why a fillet edge has no original face.
pub const FE_NO_ORIGINAL_FACE: &str = "the fillet edge has no original face, though the kernel \
     sets one on every blending and set-back rail it makes";
/// Why the original face has no surface.
const FACE_NO_SURFACE: &str = "the fillet edge's original face has no surface, though the \
     solver traced the rail on that face's surface";
/// Why a fillet edge has no primary edge use.
pub const FE_NO_PRIMARY_EU: &str = "a fillet edge has no primary edge use, though the kernel makes \
     every fillet edge with its edge uses";
/// Why an edge use has no mate.
pub const EU_NO_MATE: &str = "an edge use of a fillet edge has no mate, though the kernel makes the \
     edge uses of a fillet edge in mated pairs";
/// Why no rail ends at a blending rail's end.
const NO_RAIL_AT_END: &str = "no rail ends at an end vertex of the blending rail, though a \
     blending rail is built only between two rails' ends";
/// Why a rail has no curve.
const RAIL_NO_CURVE: &str = "a rail has no curve, though the solver gives every rail its curve \
     before the edges between rails are calculated";
/// Why a fillet edge has no original edge.
const FE_NO_ORIGINAL_EDGE: &str = "the edge-on-edge fillet edge has no original edge, though \
     the kernel sets one on every edge-on-edge fillet edge it makes";
/// Why a side edge of the body has no curve.
const SIDE_EDGE_NO_CURVE: &str = "the body's edge the fillet vertex lies on has no curve, \
     though the vertex was found on that edge's curve, at its parameter there";
/// Why an edge of the side-edge chain has no curve.
const CHAIN_EDGE_NO_CURVE: &str = "an edge of the side-edge chain has no curve, though the \
     chain is continued from edge to edge by testing their curves' tangent continuity";
/// Why the body's edge mated to a rail has no curve.
pub const MATED_EDGE_NO_CURVE: &str = "the body's edge mated to a rail's edge has no curve, though \
     the mate was found by intersecting the rail with that edge's curve";
/// Why a fillet end has no corner.
pub const END_NO_CORNER: &str = "a fillet end was asked for without its corner, though the \
     executive calculates fillet ends only at a corner";
/// Why a fillet edge use has no geometry.
pub const FEU_NO_GEOM: &str = "the fillet edge's primary use has no fillet geometry, though the \
     solver assigns its geometry to every use it builds";
/// Why a classified vertex names no object.
const CLASS_NO_OBJECT: &str = "the fillet vertex is classified to an edge or edge use but names \
     none, though a classification records the entity it found";
/// Why a rail has no B-spline curve.
pub const RAIL_NO_B_SPLINE: &str = "the rail has no B-spline curve, though the solver builds every \
     rail's curve as a B-spline";
/// Why a copy of a B-spline curve is not one.
pub const COPY_NOT_A_B_SPLINE: &str = "the copy of a rail's B-spline curve is not a B-spline, though \
     a copy keeps its curve's kind";
/// Why the set-back rail has no curve.
pub const SET_CURVE_GONE: &str = "the set-back rail has no curve just after its curve was set";
/// Why a fillet edge has no curve to classify.
pub const FE_NO_CURVE: &str = "the fillet edge has no curve, though it has an interval or a curve \
     classification only once its curve is calculated";
/// Why a corner has no vertex.
pub const CORNER_NO_VERTEX: &str = "the fillet edge's corner has no vertex, though every corner is \
     built at a vertex of the body";
/// Why an edge use has no radial use.
pub const EU_NO_RADIAL: &str = "the side edge use has no radial use, though the kernel keeps every \
     edge use in a radial cycle around its edge";
/// Why no vertex use was given.
const NO_VERTEXUSE: &str = "no vertex use was given (none of the geometry's rail ends is at the \
     fillet vertex asked for), though the callers ask only for a vertex at an end of that \
     geometry's rails";
/// Why a fillet geometry has no solver.
pub const GEOM_NO_SOLVER: &str = "the fillet geometry has no solver, though every geometry is made \
     by its solver and keeps it";
