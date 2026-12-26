// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Fillet geometry, part 5: the fillet/fillet intersection vertex
//! (`CalcFilletIntFillet`), the fillet-edge curve calculators (`CalcCrossSection`,
//! `CalcFilletIntSideFace`, `CalcEdgeOnExtendedEdge`), the pseudo-B-rep edge and rail
//! builders (`MakeFilletEdge`, `MakeRailEdge`, `MakeRailEdgeuse`, the copy
//! constructor of `SmFilletGeom`), the end cross-section curve (`CreateEndCurve`),
//! the rail trims (`TrimRailCurves`, `TrimCliffRails`) and the split-face update of a
//! fillet geometry (`UpdateSplitFace`).
//!
//! Upstream: `source/SMLib/src/SmFilletGeom.cpp`, `source/SMLib/inc/SmFilletGeom.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`FilletBrep::calc_fillet_int_fillet`]            | `SmFilletVertex::CalcFilletIntFillet`            |
//! | [`FilletBrep::calc_cross_section`]                | `SmFilletEdge::CalcCrossSection`                 |
//! | [`FilletBrep::calc_fillet_int_side_face`]         | `SmFilletEdge::CalcFilletIntSideFace`            |
//! | [`FilletBrep::calc_edge_on_extended_edge`]        | `SmFilletEdge::CalcEdgeOnExtendedEdge`           |
//! | `calc_edge_on_tangent_seam` (private)             | `SmFilletEdge::CalcEdgeOnTangentSeam` (fork 856b54e) |
//! | `definition_section_in_plane` (private)           | none (#2406: an End's rib on a round by its definition, its section in the End's plane) |
//! | [`FilletBrep::make_fillet_edge`]                  | `SmFilletEdge::MakeFilletEdge`                   |
//! | [`FilletGeom::new`] (in `blend.fillet_geom_p1`)   | `SmFilletGeom(SmFilletSolver*, SmFilletGeomType)` (CO-PORTED there) |
//! | [`FilletBrep::copy_fillet_geom`]                  | `SmFilletGeom(SmFilletGeom*)`                    |
//! | [`FilletBrep::make_rail_edge`]                    | `SmFilletGeom::MakeRailEdge`                     |
//! | [`FilletBrep::make_rail_edgeuse`]                 | `SmFilletGeom::MakeRailEdgeuse`                  |
//! | [`FilletBrep::create_end_curve`], [`FilletBrep::create_end_curve_with_solver`] | `SmFilletGeom::CreateEndCurve`                   |
//! | [`FilletBrep::trim_rail_curves`], [`FilletBrep::trim_rail_curves_with_solver`] | `SmFilletGeom::TrimRailCurves`                   |
//! | [`FilletBrep::trim_cliff_rails`]                  | `SmFilletGeom::TrimCliffRails`                   |
//! | [`FilletBrep::update_geom_split_face`]            | `SmFilletGeom::UpdateSplitFace`                  |
//!
//! Deviations:
//! - **Both ends of a bevel split (not upstream).** When both side-edge rail
//!   crossings separate, the fillet/fillet edge has two unprocessed ends. Each end
//!   is the crossing of its remaining rail with the opposite fillet surface; the
//!   surfaces are then intersected between those ends, without an endpoint dependency.
//! - **Tangent ends (WR-600, the fork's tangency-labs/smlib@856b54e).**
//!   `CalcFilletIntSideFace` builds the end rib of a
//!   fillet with a tangent end vertex from that end outward
//!   ([`super::tangent_end_rib`]) instead of intersecting the surfaces, and
//!   `CalcEdgeOnExtendedEdge` takes the cap edge on a tangent seam as the seam's own curve
//!   (`calc_edge_on_tangent_seam`). Its tangency check (`EvaluateBinormal` may make a
//!   missing UV trim) runs on a copy of the target, which the routine only reads.
//! - **A turned-back cap edge (not upstream).** `CalcEdgeOnExtendedEdge` intersects a
//!   turned-back rail's cap edge (`FilletCorner::turned_back_arcs`) from the foot edge N's
//!   vertex, against N's own tangent there, with `SrfSrfOptions::closed_by_start_direction`
//!   (`turned_back_arc`): a closed foot curve is taken the way round that continues N, of
//!   any length and also across the face's seam.
//! - **Near-knot rail trims (not upstream).** As the fork does (WR-664,
//!   tangency-labs/smlib@7d79866), `TrimRailCurves` trims a rail at its knot next to a
//!   vertex's drop when the rail between the two is no longer than the target B-rep's zone
//!   tolerance (`snap_rail_end_to_knot`), and past every further knot within it of the
//!   drop (not the fork's: the fork's nearest knot can leave the span to the next one as
//!   the rail's end span, shorter than the tolerance). The fork reads that tolerance through the solver's
//!   first edge use; it is read from `target`, where those edge uses live, so a solver
//!   without edge uses trims too. Where the snap moves a rail end, the geometry's end
//!   curves at that vertex follow it (`end_curves_follow_rail_end`); upstream's end curves
//!   stay where the vertex is.
//! - **Exact rail lines (not upstream, solidcraft#10850).** The rail's UV line on the
//!   fillet surface that `TrimRailCurves` and `TrimCliffRails` make ends exactly on its
//!   interval (`iso_v_line`), and after its trim with the rail its ends are put back on the
//!   interval the trim kept (`trim_iso_v_line`). Upstream's `CreateLineSegment` and the
//!   trim's knot insertion leave the ends an ulp or so off that interval.
//! - **Object model.** As in `blend.fillet_geom_p1` / `_p4`, a fillet vertex, edge or
//!   geometry is an id of the [`FilletBrep`] (`self`, upstream's pseudo B-rep
//!   `pPseudoBrep`). `GetFilletSolver()` is an opaque [`FilletSolverId`] resolved in
//!   the caller's `solvers` table (index `id.0`). `trim_rail_curves_with_solver`
//!   uses its caller's single live solver at the actual id; both entries share the
//!   normal and cliff trimming bodies. An id not in the table is
//!   [`SolidError::InvalidInput`], a geometry without a solver `SM_ERR_NULL_POINTER`
//!   (upstream dereferences `NULL`). The target B-rep the original faces, edges and
//!   the solvers' edge uses refer to is `target`. The `SmContext` of a corner or
//!   solver is the [`Kernel`].
//! - **Fillet corners.** A vertex's or edge's `SmFilletCorner*` is a [`FilletCornerId`]
//!   that the caller's [`CornerLookup`] resolves to the [`FilletCorner`] (unit
//!   `blend.fillet_corner_p1`) whose corner type, flags, filleted vertex and tolerance
//!   the calculators read; the lookup also holds the executive's extended surfaces
//!   (`GetExtendedSurface`). The corner's error log (`RecordFilletError`, unit
//!   `blend.fillet_corner_p2`) records into the caller's [`ErrorInfo`] when supplied
//!   (a standalone caller without one notes into a scratch record). A `NULL` corner that upstream
//!   dereferences (`CalcFilletIntSideFace`, `MakeRailEdgeuse`) is
//!   `SM_ERR_NULL_POINTER`.
//! - **Topology links.** `SmOwningTopology::PreInsert` / `PostInsert` of a vertex use
//!   into a vertex and of an edge use into an edge are applied to the arena records
//!   directly (the use's back pointer and the owner's ordered list: `PreInsert`
//!   prepends, `PostInsert` appends), as the pseudo-B-rep model of
//!   `blend.fillet_geom_p1` links them; the generic list of
//!   `topology.proto_topology_p1` works on its own record store, not on [`Brep`]
//!   arenas. The edge uses come from [`FilletBrep::new_fillet_edgeuse`], which needs
//!   the pseudo B-rep's infinite region (created by [`FilletBrep::new`]) and its
//!   first shell (`MakeShellVertexTopology`, `topology.brep_p2`). A missing region
//!   returns `SM_ERR_NULL_POINTER`; an empty region receives a shell vertex through
//!   the real topology builder. Upstream's `SmObjDelete`
//!   clean-ups delete the new objects on a failure; the Rust arenas are append-only,
//!   so the records made before a failure stay, unreferenced by the edge list only
//!   when the edge was not made yet.
//! - **Curves.** Curves are values: upstream's pointer juggling (an edge use's UV curve
//!   released with `SetUVCurve(NULL, FALSE)` and set again later, the rail's original
//!   curve kept while its edge holds `NULL`) holds clones here. `SetCurve` on a fillet
//!   edge applies the `SM_NO_CHANGE_GEOMETRY` resets directly (as `blend.fillet_geom_p1`
//!   does). `SM_CAST_PTR(SmBSplineCurve, ..)` succeeds for the kinds derived from
//!   `SmBSplineCurve`; a curve of another kind is `NULL` there. The curve trims run
//!   without the owner notification (as `blend.fillet_geom_p1`'s `Trim`).
//! - **Statuses.** `SER`/`NER` failures are errors; statuses upstream ignores (`SE`,
//!   the `DropPoint` status in `TrimRailCurves`, `ConvertTo2D`, `SetMinMax`) are
//!   ignored, except that [`SolidError::Unported`] always propagates. A failed
//!   `DropPoint` counts as no drop point.
//! - **Failures (#15034).** A step that fails here through the kernel's fault (an object
//!   or record the kernel built that is not there, an end vertex not processed yet, a drop
//!   or solve of a point the kernel placed that found nothing, a rail out of step with its
//!   surface, an intersection that succeeded without a curve) is a
//!   [`BlendFailure::Defect`] whose reason (one of the named `const`s at the end of the
//!   file) says why, built where it happens (its origin is that file and line) and keeping
//!   upstream's status for the goldens: `SM_ERR_NULL_POINTER` for a `NER`, `SM_ERR`
//!   otherwise. A bevel's split end on a curved support is cut by that face's own
//!   surface; a side edge with one end off that face is a refusal at the face
//!   ([`BlendFailure::SplitEndSupportNotPlanar`],
//!   [`crate::error::ErrorKind::SplitEndNotPlanar`]). A kind of the body's geometry the
//!   routine cannot handle is an unsupported kind at that face or edge
//!   ([`crate::error::ErrorKind::Unsupported`]): an extended edge's face whose surface has no
//!   B-spline form ([`BlendFailure::SurfaceKindNotBuilt`]), a tangent seam whose curve is not
//!   of a B-spline class ([`BlendFailure::CurveKindNotBuilt`]). A
//!   split end's rail that misses the opposite fillet is an empty search
//!   ([`BlendFailure::SplitEndRailMissesFillet`]). The constructions not built are named:
//!   an N x 2 cross section on one geometry ([`BlendFailure::CrossSectionOnOneGeometry`]),
//!   an extended edge without two faces ([`BlendFailure::ExtendedEdgeFaceCount`]), a cliff
//!   rail whose vertices run against its curve ([`BlendFailure::CliffRailEndsReversed`]).
//!   Where the fillet/fillet intersection or the end rib fails with an error, that error
//!   is kept as the cause ([`BlendFailure::FilletsNotIntersected`],
//!   [`BlendFailure::EndRibNotBuilt`], `SM_ERR`) and decides the class.
//! - **Surface/surface intersection.** `sm_SrfSrfIntersection` (`blend.fillet_geom_p2`)
//!   runs through `blend.fillet_geom_p4`'s adapter: the fillet vertices go in as their
//!   points and the curves retain their actual B-spline-derived objects through p4.
//! - **Curve cache.** Upstream keeps one curve cache on the rail across the up to nine
//!   `DropPoint` calls and the `GlobalPointSolve` of `TrimRailCurves`
//!   (SmFilletGeom.cpp:10580-10645); [`Curve::drop_point`] and the solve here each build
//!   their own. The results are bit-identical in every difftest case; a future
//!   cache-dependent disagreement should look here first.
//! - **Unported callees.** `SmFilletExecutive::GetPseudoBrep`
//!   (`blend.fillet_executive_p1`); the corner members above. `FindEdgeTangentAtPoint`
//!   and `SmFilletGeom::Copy` are part 6's (`blend.fillet_geom_p6`). Each stub replaces only
//!   its call.
//! - **User pointers.** `MakeRailEdgeuse` stores the two faces' surface pointers in the
//!   new vertex use's `SmTsectPnt::m_apUserPointer`
//!   ([`TsectPnt::user_pointer`](crate::intersect::surface_intersector::p1::TsectPnt::user_pointer),
//!   a shared copy of each face's surface; a face without surface stores `NULL`); a
//!   missing face is `SM_ERR_NULL_POINTER`.
//! - **Arguments.** Out-params become return values; `iDebugLevel` and debug drawing
//!   are dropped. No recursion.
pub(crate) use ::solidcore_blend2::blend::fillet_geom::p5::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::SplitHints;
use crate::blend::fillet_corner::p3::{ExecutiveErrorObject, FilletCorner};
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps, FilletSurfaceGenerator};
use crate::curve::curve::p1::{ApproximateCurveOptions, GlobalPointSolveOptions};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::{
    edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId, Vertexuse, VertexuseId,
};

use super::p1::{
    clean_up_noise, BoundaryTrimmingType, CornerLookup, CurveObjectHandle, EndRibKnee, FilStatus,
    FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletErrorType, FilletGeom,
    FilletGeomId, FilletGeomType, FilletSolverId, FilletVertex, FilletVertexType, FilletVertexuse,
};
use super::p4::{srf_srf_intersection, srf_srf_intersection_with_context, SrfSrfCurves};
use crate::query::brep::BrepFaceServices;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::topology::brep_cache::CacheObject;

fn continued_curved_seam(
    k: &Kernel,
    b: &Brep,
    corner: &FilletCorner,
    edge: EdgeId,
    points: [Point3; 2],
) -> Result<Option<Curve>> {
    let Some(end_face) = corner.end_face else {
        return Ok(None);
    };
    let Some(end_use) = edge::edgeuse_of_face(b, edge, Some(end_face))? else {
        return Ok(None);
    };
    let Some(rail_use) = eu1::radial(b, end_use)? else {
        return Ok(None);
    };
    let Some(rail_face) = eu1::face(b, rail_use)? else {
        return Ok(None);
    };
    let (Some(rail), Some(uv)) = (
        b.face(rail_face)?.surface.as_ref(),
        eu1::uv_trim_curve(b, rail_use)?.0,
    ) else {
        return Ok(None);
    };
    if uv.is_linear(k, EFF_ZERO, false)?.linear {
        return Ok(None);
    }
    let Some(curve) = crate::blend::tangent_seam::continuation(
        k,
        b,
        rail_use,
        rail,
        corner.tangency_tol_radians,
    )?
    else {
        return Ok(None);
    };
    let old = edge::interval(b, edge)?;
    let tol = smax(edge::tolerance(b, edge)?, corner.this_approx_tol_3d());
    for point in points {
        let foot = curve.drop_point(
            k,
            &curve.natural_interval(),
            point,
            None,
            tol,
            None,
            SolverOperation::Minimize,
        )?;
        if foot.success && foot.distance <= tol && !old.contains_value(foot.parameter, 0.0) {
            return Ok(Some(curve));
        }
    }
    Ok(None)
}

/// The solver of a fillet geometry in the caller's table (index `id.0`).
fn solver_of<'s>(
    solvers: &'s [FilletSolver],
    id: FilletSolverId,
    op: &'static str,
) -> Result<&'s FilletSolver> {
    usize::try_from(id.0)
        .ok()
        .and_then(|i| solvers.get(i))
        .ok_or_else(|| SolidError::invalid_input(op, "fillet solver id not in the solver table"))
}

// ---- unported callees -------------------------------------------------------------

/// `SmFilletCorner::RecordFilletError(SM_FILERR_BAD_INT, pFilletSurface1, pSurface,
/// pStartFV, pEndFV, ..)` (unit `blend.fillet_corner_p2`) into the executive's
/// [`ErrorInfo`].
fn corner_record_fillet_error(
    corner: &FilletCorner,
    error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    surface1: ExecutiveErrorObject,
    surface2: Option<ExecutiveErrorObject>,
    fv1: VertexId,
    fv2: VertexId,
) {
    // m_pExecutive->NoteFilletError: a caller without an executive record (a
    // standalone entry point) notes into a scratch record it does not keep.
    let mut scratch = ErrorInfo::default();
    let error_info = match error_info {
        Some(error_info) => error_info,
        None => &mut scratch,
    };
    corner.record_fillet_error_in(
        error_info,
        FilletErrorType::BadInt,
        corner
            .filleted_vertex()
            .map(ExecutiveErrorObject::TargetVertex),
        [Some(surface1), surface2],
        [
            Some(ExecutiveErrorObject::FilletVertex(fv1)),
            Some(ExecutiveErrorObject::FilletVertex(fv2)),
        ],
        Some(
            "SmFilletEdge::CalcFilletIntSideFace(): failure to calculate intersection of fillet surface with side face",
        ),
    );
}

/// `SmFilletEdge::UpdateSplitFace(pOrigFace, pNewFace)` (unit `blend.fillet_geom_p2`,
/// [`FilletBrep::update_edge_split_face`]); `SmFilletGeom::UpdateSplitFace` ignores
/// its status (SmFilletGeom.cpp:11865, 11877).
fn fillet_edge_update_split_face(
    fb: &mut FilletBrep,
    k: &Kernel,
    e: EdgeId,
    orig_face: Option<FaceId>,
    new_face: Option<FaceId>,
    target: &mut Brep,
    corners: &[FilletCorner],
    split: SplitHints<'_>,
) -> Result<()> {
    // fork 9b7cd48 passes this on (SER)
    fb.update_edge_split_face_apart_from(k, e, orig_face, new_face, target, corners, split)
}

/// Actual solver records and extended surfaces used by a corner edge calculation.
pub trait FilletEdgeContext {
    /// Resolve the retained solver for this geometry's actual ID.
    ///
    /// # Errors
    /// Missing or foreign solver identities.
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver>;

    /// Resolve the executive's actual extended surface for the original face.
    ///
    /// # Errors
    /// Missing executive context or actual surface-resolution errors.
    fn extended_surface(&self, corner: &FilletCorner, face: FaceId) -> Result<Option<&Surface>>;

    /// The concrete solvers `id1` and `id2` for a solve that changes them
    /// (`sm_CreateCubicRailRailInterpolant`'s `RailRailIntersect`), in that order.
    ///
    /// # Errors
    /// Missing or foreign solver identities; [`SolidError::InvalidInput`] when both
    /// name one solver or the context holds its solvers read-only.
    fn solver_pair_ops_mut(
        &mut self,
        id1: FilletSolverId,
        id2: FilletSolverId,
    ) -> Result<(&mut dyn FilletSolverOps, &mut dyn FilletSolverOps)>;
}

/// A caller's indexed solver table as a [`FilletEdgeContext`]; `op` names the
/// calculator in a missing-solver error.
pub struct IndexedEdgeContext<'s, 'c> {
    pub(super) solvers: &'s [FilletSolver],
    pub(super) corners: CornerLookup<'c>,
    pub(super) op: &'static str,
}

impl FilletEdgeContext for IndexedEdgeContext<'_, '_> {
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver> {
        solver_of(self.solvers, id, self.op)
    }

    fn extended_surface(&self, corner: &FilletCorner, face: FaceId) -> Result<Option<&Surface>> {
        self.corners.extended_surface(corner, face)
    }

    fn solver_pair_ops_mut(
        &mut self,
        _id1: FilletSolverId,
        _id2: FilletSolverId,
    ) -> Result<(&mut dyn FilletSolverOps, &mut dyn FilletSolverOps)> {
        Err(SolidError::invalid_input(
            self.op,
            "indexed edge context holds its solvers read-only",
        ))
    }
}

// ---- the routines -----------------------------------------------------------------

/// Methods of [`FilletBrep`] that need more than its own crate has.
pub trait FilletBrepInBlend3Part4: Sized {
    fn geom_solver<'s>(
        &self,
        g: FilletGeomId,
        solvers: &'s [FilletSolver],
        op: &'static str,
    ) -> Result<&'s FilletSolver>;
    fn calc_rail_limited_fillet_pair(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        context: &impl FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_fillet_int_fillet(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_fillet_int_fillet_with_context(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &impl FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_cross_section(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_cross_section_with_lookup<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
        target: &Brep,
    ) -> Result<()>;
    fn calc_cross_section_with_lookup_live<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_cross_section_in<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
        target: CrossSectionTarget<'_>,
    ) -> Result<()>;
    fn rolled_piece_side_curve<'solver>(
        &mut self,
        k: &Kernel,
        mate: EdgeuseId,
        g1: Option<FilletGeomId>,
        start_fv: VertexId,
        end_fv: VertexId,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
    ) -> Result<()>;
    fn calc_fillet_int_side_face(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments)]
    fn calc_fillet_int_side_face_with_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments)]
    fn calc_fillet_int_side_face_with_context_and_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &impl FilletEdgeContext,
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()>;
    fn calc_edge_on_extended_edge(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        target: &Brep,
    ) -> Result<()>;
    fn calc_edge_on_extended_edge_with_context(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &impl FilletEdgeContext,
        target: &Brep,
    ) -> Result<()>;
    fn calc_edge_on_extended_edge_with_surfaces(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        target: &Brep,
        extended_surface: impl Fn(&FilletCorner, FaceId) -> Result<Option<Surface>>,
    ) -> Result<()>;
    fn calc_edge_on_tangent_seam(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: &FilletCorner,
        target: &Brep,
        orig_edge: EdgeId,
    ) -> Result<()>;
    fn copy_fillet_geom(
        &mut self,
        k: &Kernel,
        src: FilletGeomId,
        solvers: &[FilletSolver],
    ) -> Result<FilletGeomId>;
    #[allow(clippy::too_many_arguments)]
    fn make_rail_edgeuse(
        &mut self,
        g: FilletGeomId,
        rail_index: usize,
        fv: Option<VertexId>,
        orient: OrientType,
        belonging_rail: Option<EdgeId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<EdgeuseId>;
    #[allow(clippy::too_many_arguments)]
    fn make_rail_edgeuse_on(
        &mut self,
        g: FilletGeomId,
        rail_index: usize,
        fv: Option<VertexId>,
        orient: OrientType,
        belonging_rail: Option<EdgeId>,
        corners: CornerLookup<'_>,
        solver: &FilletSolver,
        target: &Brep,
    ) -> Result<EdgeuseId>;
    fn create_end_curve(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        end_index: usize,
        trim_type: BoundaryTrimmingType,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<EdgeId>;
    #[allow(clippy::too_many_arguments)]
    fn create_end_curve_with_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        end_index: usize,
        trim_type: BoundaryTrimmingType,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        bases: [&Brep; 2],
    ) -> Result<EdgeId>;
    #[allow(clippy::too_many_lines)]
    fn create_end_curve_resolved<'s>(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        end_index: usize,
        trim_type: BoundaryTrimmingType,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        bases: [&Brep; 2],
    ) -> Result<EdgeId>;
    fn trim_rail_curves(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<()>;
    fn trim_rail_curves_with_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        target: &Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn trim_rail_curves_resolved<'s>(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        target: &Brep,
    ) -> Result<()>;
    fn trim_cliff_rails(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn trim_cliff_rails_resolved<'s>(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        target: &Brep,
    ) -> Result<()>;
    fn update_geom_split_face(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
    ) -> Result<()>;
    fn update_geom_split_face_apart_from(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
        split: SplitHints<'_>,
    ) -> Result<()>;
}

impl FilletBrepInBlend3Part4 for FilletBrep {
    /// The solver of geometry `g` (`GetFilletSolver()`, dereferenced).
    fn geom_solver<'s>(
        &self,
        g: FilletGeomId,
        solvers: &'s [FilletSolver],
        op: &'static str,
    ) -> Result<&'s FilletSolver> {
        let sid = self
            .geom(g)?
            .fillet_solver()
            .ok_or_else(|| broken_link(op, GEOM_NO_SOLVER))?;
        solver_of(solvers, sid, op)
    }

    /// A bevel whose two side-edge rail crossings both split has no known end of its
    /// fillet/fillet edge. Each new end still lies on its own rail: intersect that rail
    /// with the opposite fillet, then intersect the fillets between those two ends.
    /// This is the rail's end event, independent of the other end's processing order.
    ///
    /// Not upstream (#14073): the end is the crossing on its own face (the side face it is
    /// classified to), the one nearest its rail's crossing of the side edge. Across a
    /// tangent seam onto a face curving away (a drafted wall running into its upright
    /// round), the rail run on past the seam meets the opposite fillet a second time,
    /// about as far the other side of the seam, on the continuation of its face's surface
    /// over the wall: no end of this rail.
    fn calc_rail_limited_fillet_pair(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        context: &impl FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()> {
        let (start, end) = self.edge_ends(e, OP_INT_FILLET)?;
        let (prim, mate) = self.p5_prim_mate(e, OP_INT_FILLET)?;
        let g1 = self
            .eu_geom(prim)?
            .ok_or_else(|| broken_link(OP_INT_FILLET, EU_NO_GEOM))?;
        let g2 = self
            .eu_geom(mate)?
            .ok_or_else(|| broken_link(OP_INT_FILLET, EU_NO_GEOM))?;
        let surface = |g| {
            self.geom(g)?
                .fillet_surface(None)?
                .map(exact_surface)
                .transpose()
        };
        let (Some(s1), Some(s2)) = (surface(g1)?, surface(g2)?) else {
            return Ok(());
        };
        let fs1 = context.solver(
            self.geom(g1)?
                .fillet_solver()
                .ok_or_else(|| broken_link(OP_INT_FILLET, GEOM_NO_SOLVER))?,
        )?;
        let fs2 = context.solver(
            self.geom(g2)?
                .fillet_solver()
                .ok_or_else(|| broken_link(OP_INT_FILLET, GEOM_NO_SOLVER))?,
        )?;
        let tol = smin(fs1.approx_tol_3d, fs2.approx_tol_3d);
        let angle_tol = smin(fs1.ang_tol_rad, fs2.ang_tol_rad);
        let pair = RailLimitedPair {
            ends: [start, end],
            geoms: [g1, g2],
            surfaces: [&s1, &s2],
            from: [self.vertex_point(start)?, self.vertex_point(end)?],
            tol,
            angle_tol,
        };
        // Not upstream (#14073): where the pair's route with its ends' crossings on their
        // faces is refused (the split Turn's at a tangent seam, or an end off the seam
        // whose crossing on its face is not the nearest), the pair is built as before it:
        // each end the nearest crossing, the fillets intersected between them, and a side
        // cut's end at a seam no tangent end
        let seam = pair.seam_ends(self, k)?;
        let first = self.rail_limited_section(k, &pair, target, true);
        let curves = or_mains_route(first, || {
            for &far in &seam {
                self.fillet_vertex_mut(far)?.set_tangent_end(false);
            }
            self.rail_limited_section(k, &pair, target, false)
        })?;
        let curve = curves
            .curve_3d
            .ok_or_else(|| broken_link(OP_INT_FILLET, SSI_NO_CURVE))?;
        let interval = curve.natural_interval();
        set_edge_curve(self.brep_mut(), e, Some(curve))?;
        edge::set_interval(self.brep_mut(), e, &interval)?;
        self.set_uv(prim, curves.uv_curve1)?;
        self.set_uv(mate, curves.uv_curve2)?;
        self.fillet_edge_mut(e)?.set_status(FilStatus::Processed);
        for v in [start, end] {
            self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        }
        Ok(())
    }

    /// `SmFilletVertex::CalcFilletIntFillet`: the vertex at the end of the
    /// fillet/fillet intersection curve leaving `v`, whose other end is already
    /// processed. An Nx2 corner that is not a bevel corner goes to
    /// [`FilletBrep::calc_nx2_vert_fillet_x_fillet`]. Without the intersection curve on
    /// the fillet/fillet edge, the two fillet surfaces are intersected first (nothing
    /// happens while either surface is missing); the curve and its UV curves are
    /// reversed when needed so that the edge runs from its start vertex, and the vertex
    /// gets the curve end away from the other vertex. When both bevel ends split,
    /// their rail/fillet crossings place both ends before the surfaces are intersected.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, fillet/fillet edge, edge uses, fillet
    /// geometries or solvers; `SM_ERR` when the other vertex is not processed or the
    /// intersection fails (vertex and edge get `SM_FIL_SURF_INT_FAILURE`); those of the
    /// evaluations and reversals; those of [`CornerLookup::corner`] (`corners` resolves the corner);
    /// [`SolidError::Unported`] for the intersection (`sm_SrfSrfIntersection`).
    fn calc_fillet_int_fillet(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_fillet_int_fillet_with_context(
            k,
            v,
            corners,
            &IndexedEdgeContext {
                solvers,
                corners,
                op: OP_INT_FILLET,
            },
            target,
        )
    }

    /// [`Self::calc_fillet_int_fillet`] resolving the geometries' solvers through
    /// `context` (a live executive's retained solvers).
    ///
    /// # Errors
    /// As [`Self::calc_fillet_int_fillet`], with `context`'s resolution failures.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_fillet_int_fillet_with_context(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &impl FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()> {
        // check state
        let corner = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| broken_link(OP_INT_FILLET, VERTEX_NO_CORNER))?;

        // First, check if we have an adjusted Nx2 Concave corner (not a closed Turn, a blend
        // corner by type whose vertex ends its mitre on its common face, as the closed Nx1
        // corner's did: #2349)
        let the_corner = corners.corner(corner)?;
        if the_corner.corner_type() == FilletCornerType::NByTwo
            && !the_corner.is_bevel_corner()
            && !the_corner.is_closed_turn()
        {
            self.calc_nx2_vert_fillet_x_fillet_with_context(k, v, context)?;
            return Ok(());
        }

        // get CornerFillet->OrigVertex
        let filleted_vertex = the_corner.filleted_vertex();

        // find the filletEdge defined by the filletSurface/filletSurface intersection
        let mut curr_edge = None;
        for e in vertex::edges(self.brep(), v, None)? {
            if self.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::FilletXFillet {
                curr_edge = Some(e);
                break;
            }
        }
        let curr_edge = curr_edge.ok_or_else(|| broken_link(OP_INT_FILLET, NO_FXF_EDGE))?;

        // get filletFVertex->Point at other end of intersection curve
        let other_fv = edge::other_vertex(self.brep(), curr_edge, Some(v))?
            .ok_or_else(|| broken_link(OP_INT_FILLET, FE_NO_VERTEX))?;
        // Both sides of a four-face bevel may have different rail crossings. Its
        // adjustment then leaves two new ends, each constrained by its own rail.
        if the_corner.is_bevel_corner()
            && self.fillet_vertex(other_fv)?.fillet_vertex_type() == FilletVertexType::FilletXFillet
            && !self.fillet_vertex(other_fv)?.is_processed()
        {
            return self.calc_rail_limited_fillet_pair(k, curr_edge, context, target);
        }
        if !self.fillet_vertex(other_fv)?.is_processed() {
            return Err(defect(OP_INT_FILLET, OTHER_END_NOT_PROCESSED));
        }
        let other_pnt = self.vertex_point(other_fv)?;

        // locals from intersection FilletEdge
        let (prim, mate) = self.p5_prim_mate(curr_edge, OP_INT_FILLET)?;
        let has_curve = edge::curve(self.brep(), curr_edge)?.is_some_and(is_b_spline);

        // when intersection FilletEdge->Curve has not yet been computed
        if !has_curve {
            let g1 = self
                .eu_geom(prim)?
                .ok_or_else(|| broken_link(OP_INT_FILLET, EU_NO_GEOM))?;
            let g2 = self
                .eu_geom(mate)?
                .ok_or_else(|| broken_link(OP_INT_FILLET, EU_NO_GEOM))?;
            let sid1 = self.geom(g1)?.fillet_solver();
            let sid2 = self.geom(g2)?.fillet_solver();

            // check state - filletSurface must have been computed by now
            let (Some(surface1), Some(surface2)) = (
                self.geom(g1)?
                    .fillet_surface(None)?
                    .map(exact_surface)
                    .transpose()?,
                self.geom(g2)?
                    .fillet_surface(None)?
                    .map(exact_surface)
                    .transpose()?,
            ) else {
                return Ok(()); // Fillet surfaces have not yet been computed
            };
            let fs1 =
                context.solver(sid1.ok_or_else(|| broken_link(OP_INT_FILLET, GEOM_NO_SOLVER))?)?;
            let fs2 =
                context.solver(sid2.ok_or_else(|| broken_link(OP_INT_FILLET, GEOM_NO_SOLVER))?)?;

            // pick appoxTol and angTol as tightest filletSolver tolerances
            let approx_tol = smin(fs1.approx_tol_3d, fs2.approx_tol_3d);
            let ang_tol = smin(fs1.ang_tol_rad, fs2.ang_tol_rad);

            // set sDir = fillet chord (vector connecting intersection endPoints)
            let fv = filleted_vertex.ok_or_else(|| broken_link(OP_INT_FILLET, CORNER_NO_VERTEX))?;
            let mut dir = target.vertex(fv)?.point - other_pnt;

            // find the surface/surface intersection curve knowing only 1 end-point
            let result = srf_srf_intersection(
                k,
                self,
                Some(other_fv),
                None,
                Some(&mut dir),
                None,
                &surface1,
                &surface2,
                approx_tol,
                ang_tol,
                true,
                None,
            );
            let curves = match result {
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Ok(SrfSrfCurves {
                    curve_3d: Some(c),
                    uv_curve1,
                    uv_curve2,
                }) => (c, uv_curve1, uv_curve2),
                failed => {
                    // error: sm_SrfSrfIntersection() failed or failed to produce a p3DCurve
                    self.fillet_vertex_mut(v)?
                        .set_status(FilStatus::SurfIntFailure);
                    self.fillet_edge_mut(curr_edge)?
                        .set_status(FilStatus::SurfIntFailure);
                    return Err(match failed {
                        // the intersection's error is the cause, and decides the class
                        Err(e) => Failure::new(OP_INT_FILLET, BlendFailure::FilletsNotIntersected)
                            .caused_by(e)
                            .into_error(),
                        Ok(_) => defect(OP_INT_FILLET, SSI_NO_CURVE),
                    });
                }
            };

            // save outputs: Curve, Edgeuses->UVCurves, Status = processed
            let (curve, uv1, uv2) = curves;
            let ivl = curve.natural_interval();
            set_edge_curve(self.brep_mut(), curr_edge, Some(curve))?;
            edge::set_interval(self.brep_mut(), curr_edge, &ivl)?;
            self.set_uv(prim, uv1)?;
            self.set_uv(mate, uv2)?;
            self.fillet_edge_mut(curr_edge)?
                .set_status(FilStatus::Processed);
        }

        // get intersection curve endPoints
        let curve = edge::curve(self.brep(), curr_edge)?
            .ok_or_else(|| broken_link(OP_INT_FILLET, FXF_NO_CURVE))?;
        let ivl = curve.natural_interval();
        let pnt1 = curve.evaluate_point(k, ivl.min())?;
        let pnt2 = curve.evaluate_point(k, ivl.max())?;

        // use xSect point closest to this vertex to set vertex position and 3dCurve
        // direction
        let other_closer_to_pnt1 = other_pnt.distance(pnt1) < other_pnt.distance(pnt2);
        let vert_geom = if other_closer_to_pnt1 { pnt2 } else { pnt1 };
        let edge_start = edge::vertex(self.brep(), curr_edge)?;
        let reverse = (edge_start == Some(v) && other_closer_to_pnt1)
            || (edge_start != Some(v) && !other_closer_to_pnt1);

        // when 3dCurve needs to be reversed
        if reverse {
            // reverse it and its uvTrimCurves
            let k2 = k;
            let brep = self.brep_mut();
            brep.edge_mut(curr_edge)?
                .curve
                .as_mut()
                .ok_or_else(|| broken_link(OP_INT_FILLET, FXF_NO_CURVE))?
                .reverse_parameterization(k2, &ivl)?;
            for eu in [prim, mate] {
                brep.edgeuse_mut(eu)?
                    .uv_trim_curve
                    .as_mut()
                    .ok_or_else(|| broken_link(OP_INT_FILLET, FXF_NO_UV))?
                    .reverse_parameterization(k2, &ivl)?;
            }
        }

        // set this filletVertex point and status values
        set_vertex_point(self.brep_mut(), v, vert_geom)?;
        self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        Ok(())
    }

    /// `SmFilletEdge::CalcCrossSection(crContext, pCorner)`: the cross-section curve of
    /// fillet edge `e` on the fillet surface of its primary edge use's geometry (or on
    /// its original face's surface without one), joined between its two vertices by
    /// [`create_uv_curve`](super::p4::create_uv_curve) and lifted when only a UV curve
    /// results; the side curve on the mate's other fillet geometry is made the same
    /// way. Adjacent fillet geometries of an Nx2 or closed blending corner are first
    /// matched along their common edge (`sm_ExamineNFixFilletGeoms`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for missing uses, surfaces, solvers, original face or
    /// curves; those of the UV curve creation and the lift; those of [`CornerLookup::corner`] (`corners` resolves the corner);
    /// [`SolidError::Unported`] for the callees' gaps.
    fn calc_cross_section(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_cross_section_with_lookup_live(
            k,
            e,
            corner,
            corners,
            &|id| solver_of(solvers, id, OP_CROSS),
            target,
        )
    }

    /// Calculate a cross-section using borrowed records from the actual solver store,
    /// with read-only access to the target: the fast drop's trim test on the original
    /// face (`pFace->PointClassify` in `GlobalPointSolve`) can only reuse a trimmed
    /// cache the face's surface keeps ([`Self::calc_cross_section_with_lookup_live`]
    /// makes one).
    ///
    /// # Errors
    /// As [`Self::calc_cross_section`], including the caller's solver lookup errors.
    fn calc_cross_section_with_lookup<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
        target: &Brep,
    ) -> Result<()> {
        self.calc_cross_section_in(
            k,
            e,
            corner,
            corners,
            resolve,
            CrossSectionTarget::Shared(target),
        )
    }

    /// [`Self::calc_cross_section_with_lookup`] with the target at hand mutably: when the
    /// cross section lies on the original face's surface, its point drops
    /// (`sm_CreateUVCurve`'s `GlobalPointSolve`) classify on that face as upstream's
    /// face-owned surface does, making the face's trimmed surface cache when it has none.
    ///
    /// # Errors
    /// As [`Self::calc_cross_section`], including the caller's solver lookup errors.
    fn calc_cross_section_with_lookup_live<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_cross_section_in(
            k,
            e,
            corner,
            corners,
            resolve,
            CrossSectionTarget::Live(target),
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_cross_section_in<'solver>(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
        mut target: CrossSectionTarget<'_>,
    ) -> Result<()> {
        // the original face whose surface the cross section lies on (`None` on a
        // fillet surface)
        let mut surface1_face: Option<FaceId> = None;
        let (start_fv, end_fv) = self.edge_ends(e, OP_CROSS)?;
        let (prim, mate) = self.p5_prim_mate(e, OP_CROSS)?;
        let g1 = self.eu_geom(prim)?;
        let g2 = self.eu_geom(mate)?;

        let mut surface1: Surface;
        // the other geometry, its solver's tolerance and its fillet surface, together
        let mut second: Option<(FilletGeomId, f64, Surface)> = None;
        // the round the section runs across short of its end (#23151)
        let mut crossed: Option<FilletGeomId> = None;
        let tol: f64;
        if let Some(g1) = g1 {
            let sid1 = self.geom(g1)?.fillet_solver();
            surface1 = self
                .geom(g1)?
                .fillet_surface(None)?
                .map(exact_surface)
                .transpose()?
                .ok_or_else(|| broken_link(OP_CROSS, GEOM_NO_SURFACE))?;

            if let Some(g2) = g2.filter(|&g2| g2 != g1) {
                let fs2 = resolve(
                    self.geom(g2)?
                        .fillet_solver()
                        .ok_or_else(|| broken_link(OP_CROSS, GEOM_NO_SOLVER))?,
                )?;
                let fs2_tol = fs2.approx_tol_3d;
                let surface2 = self
                    .geom(g2)?
                    .fillet_surface(None)?
                    .map(exact_surface)
                    .transpose()?
                    .ok_or_else(|| broken_link(OP_CROSS, GEOM_NO_SURFACE))?;
                second = Some((g2, fs2_tol, surface2));
            }
            let fs1 = resolve(sid1.ok_or_else(|| broken_link(OP_CROSS, GEOM_NO_SOLVER))?)?;
            tol = fs1.approx_tol_3d;

            // Examine the connectivity between two adjacent fillet geoms.
            if let (Some(corner), Some(g2)) = (corner, g2) {
                if self.geom(g1)?.fillet_geom_type() != FilletGeomType::CliffRollover
                    && self.geom(g2)?.fillet_geom_type() != FilletGeomType::CliffRollover
                {
                    let mut at_start_of_geom1 = true;
                    let mut at_start_of_geom2 = false;
                    let mut check_connectivity = false;
                    let the_corner = corners.corner(corner)?;
                    let filleted_vertex = the_corner.filleted_vertex();
                    match the_corner.corner_type() {
                        // the fork's SM_FCR_BLEND (WR-697): a closed Join's one blend
                        // meets itself, its start its end (543d25a)
                        FilletCornerType::NByTwo if the_corner.is_closed_join() => {
                            check_connectivity = true;
                        }
                        FilletCornerType::NByTwo => {
                            at_start_of_geom1 = fs1.vertex(target.brep(), 0)? == filleted_vertex;
                            // pFilSolver2 stays NULL when both uses share the geometry: the
                            // matching of two geometries is not built for one
                            if g2 == g1 {
                                return Err(SolidError::blend(
                                    OP_CROSS,
                                    BlendFailure::CrossSectionOnOneGeometry,
                                ));
                            }
                            let fs2 = resolve(
                                self.geom(g2)?
                                    .fillet_solver()
                                    .ok_or_else(|| broken_link(OP_CROSS, GEOM_NO_SOLVER))?,
                            )?;
                            at_start_of_geom2 = fs2.vertex(target.brep(), 0)? == filleted_vertex;
                            check_connectivity = true;
                        }
                        _ => {}
                    }

                    if check_connectivity {
                        // The status is ignored upstream (no `SER`). Each geometry's
                        // `GetFilletSolver()` is resolved here for the adjusting path.
                        let solver_of = |g: FilletGeomId| -> Result<Option<&FilletSolver>> {
                            self.geom(g)?.fillet_solver().map(resolve).transpose()
                        };
                        let solvers = [solver_of(g1)?, solver_of(g2)?];
                        // fork 9b7cd48 passes this on (SER)
                        crossed = super::p1::examine_n_fix_fillet_geoms_with_solvers(
                            k,
                            self,
                            g1,
                            at_start_of_geom1,
                            g2,
                            at_start_of_geom2,
                            start_fv,
                            end_fv,
                            tol,
                            solvers,
                        )?;

                        // At reversed seams the neighbouring strip owns the
                        // end section. Lift its arc onto the transferred strip.
                        for (geom, solver) in [g1, g2].into_iter().zip(solvers) {
                            if solver.is_some_and(|s| s.crossed_seams.is_some()) {
                                crossed = Some(geom);
                            }
                        }

                        // Upstream's `pSurface1` / `pSurface2` point at the fillet
                        // geometries' own surfaces, which the fix edits in place (a
                        // closed corner's end row becomes its start row); re-read them.
                        surface1 = self
                            .geom(g1)?
                            .fillet_surface(None)?
                            .map(exact_surface)
                            .transpose()?
                            .ok_or_else(|| broken_link(OP_CROSS, GEOM_NO_SURFACE))?;
                        if let Some((g2, _, surface2)) = second.as_mut() {
                            *surface2 = self
                                .geom(*g2)?
                                .fillet_surface(None)?
                                .map(exact_surface)
                                .transpose()?
                                .ok_or_else(|| broken_link(OP_CROSS, GEOM_NO_SURFACE))?;
                        }
                    }
                }
            }
        } else {
            let orig_face = self
                .fillet_edge(e)?
                .original_face()
                .ok_or_else(|| broken_link(OP_CROSS, FE_NO_ORIGINAL_FACE))?;
            let face = target.brep().face(orig_face)?;
            surface1 = face
                .surface
                .as_ref()
                .map(exact_surface)
                .transpose()?
                .ok_or_else(|| broken_link(OP_CROSS, SUPPORT_NO_SURFACE))?;
            surface1_face = Some(orig_face);
            tol = crate::topology::face::p2::tolerance(target.brep(), orig_face)?;
        }

        // Not upstream (#23151): the section is the end row of one round and runs across
        // the other. Its curve is the first one's, so that round is taken first whichever
        // use of the edge is the primary one; the other's trim is the curve lifted onto it.
        let (prim, mate, g1, g2, tol) = match (crossed, g1, second.as_mut()) {
            (Some(across), Some(first), Some((other, other_tol, other_surface)))
                if across == first =>
            {
                std::mem::swap(&mut surface1, other_surface);
                let owner = std::mem::replace(other, first);
                let owner_tol = std::mem::replace(other_tol, tol);
                (mate, prim, Some(owner), Some(first), owner_tol)
            }
            _ => (prim, mate, g1, g2, tol),
        };

        // Drop start & end points onto pFilletSurface1, then join them with a uv-curve
        let mut create_two_boundary_curves = false;
        let closed_blending = match corner {
            Some(c) => {
                let c = corners.corner(c)?;
                // the fork's closed Join (543d25a, smlib#113 2ac7a17; WR-697): a closed edge
                // meeting itself G1, where upstream's closed Nx1 corner blends
                c.is_closed_join() && g1 == g2 && c.is_blending_corner()
            }
            None => false,
        };
        if closed_blending {
            create_two_boundary_curves = true;
        }
        // `pSurface1` of the original face is the face's own surface: its drops classify
        // on the face (with the target at hand)
        let on_face = match (&mut target, surface1_face) {
            (CrossSectionTarget::Live(b), Some(f)) => Some((&mut **b, f)),
            _ => None,
        };
        let uv = super::p4::create_uv_curve_on_face(
            k,
            self,
            start_fv,
            end_fv,
            create_two_boundary_curves,
            &surface1,
            50.0 * tol,
            on_face,
        )?;
        let uv_curve1 = uv.uv_curve1;
        let uv_curve2 = uv.uv_curve2;

        let curve_3d = if let Some(c) = uv.curve_3d {
            c
        } else {
            // Lift uv curve. `sm_CreateUVCurve` can succeed with neither curve, and
            // upstream then dereferences `*pUVCurve1` (UB-213).
            let uv1 = uv_curve1
                .clone()
                .ok_or_else(|| broken_link(OP_CROSS, SECTION_NO_CURVE))?;
            let lifted = surface1.lift_curve(
                k,
                &surface1.natural_uv_domain_with_nurb(k)?,
                &uv1,
                &uv1.natural_interval(),
                tol / 10.0,
                false,
            )?;
            lifted.curve
        };

        set_edge_curve(self.brep_mut(), e, Some(curve_3d))?; // side effect: delete current this->UVTrimCurves
        self.set_uv(prim, uv_curve1)?;

        // Need second UV curve when we had a closed fillet surface
        let closed = match corner {
            Some(c) => {
                let c = corners.corner(c)?;
                // the fork's closed Join (543d25a, smlib#113 2ac7a17; WR-697)
                c.is_closed_join() && g1 == g2
            }
            None => false,
        };
        if closed {
            let uv2 = uv_curve2.ok_or_else(|| broken_link(OP_CROSS, CLOSED_NO_SECOND_UV))?;
            self.set_uv(mate, Some(Curve::from(uv2)))?;
            let g1 = g1.ok_or_else(|| broken_link(OP_CROSS, CLOSED_NO_GEOM))?;
            self.geom_mut(g1)?.add_side_fillet_edgeuse(mate);
        }

        if let Some(g1) = g1 {
            self.geom_mut(g1)?.add_side_fillet_edgeuse(prim);
        }

        // See if we need to add side curve for the other solver
        if let Some((g2, tol, surface2)) = second {
            let trim = if crossed == Some(g2) {
                // Not upstream (#23151): two vertices do not say where the section runs
                // between them on a round it crosses; the edge's own curve does
                let section = self
                    .brep()
                    .edge(e)?
                    .curve
                    .clone()
                    .ok_or_else(|| broken_link(OP_CROSS, SECTION_NO_CURVE))?;
                let lifted = crate::blend::blend_corner::proved_trim::lifted_trim(
                    k, &surface2, &section, tol,
                )?
                .ok_or(SolidError::Unsupported {
                    operation: OP_CROSS,
                    reason: "two rounds that meet at a corner apart by more than the \
                             tolerance: the section they share is not proved to lie on \
                             the round it runs across",
                })?;
                Some(lifted)
            } else {
                let uv = super::p4::create_uv_curve(
                    k,
                    self,
                    start_fv,
                    end_fv,
                    false,
                    &surface2,
                    50.0 * tol,
                )?;
                // the duplicate 3D curve and an unexpected second UV curve are deleted
                match uv.uv_curve1 {
                    Some(line) => {
                        Some(self.section_trim_on_other_round(k, e, &surface2, line, tol)?)
                    }
                    None => None,
                }
            };
            self.set_uv(mate, trim)?;
            self.geom_mut(g2)?.add_side_fillet_edgeuse(mate);
        } else if g2.is_none() {
            self.rolled_piece_side_curve(k, mate, g1, start_fv, end_fv, resolve)?;
        }

        Ok(())
    }

    /// Not upstream (#15767): the side curve on a tangent roll-over's rolled piece of
    /// the cross section that `SmFilletGeom::TopologySplit` put between it and the piece
    /// after it. The split gives the section's mate use no fillet geometry (its
    /// "Do NOT add this line" warning), so the step above never drops the section onto
    /// the rolled piece, and that use reads its primary's UV curve, which lies on the
    /// other piece's surface. The rolled piece is traced again on the faces it rolls
    /// onto, so its surface is parametrised differently: its face then caps the section
    /// with iso lines of its own domain instead of using the shared edge, and that cap
    /// can run along the domain boundary away from the section (#20757). The section is
    /// dropped onto the rolled piece's surface as the step above drops it onto `g2`'s.
    fn rolled_piece_side_curve<'solver>(
        &mut self,
        k: &Kernel,
        mate: EdgeuseId,
        g1: Option<FilletGeomId>,
        start_fv: VertexId,
        end_fv: VertexId,
        resolve: &impl Fn(FilletSolverId) -> Result<&'solver FilletSolver>,
    ) -> Result<()> {
        let rolled = self.geoms().iter().enumerate().find_map(|(i, g)| {
            (g.fillet_geom_type() == FilletGeomType::TangentRollover && g.side_eus.contains(&mate))
                .then(|| u32::try_from(i).ok().map(FilletGeomId))
                .flatten()
        });
        let Some(rolled) = rolled.filter(|&r| Some(r) != g1) else {
            return Ok(());
        };
        let Some(surface) = self
            .geom(rolled)?
            .fillet_surface(None)?
            .map(exact_surface)
            .transpose()?
        else {
            return Ok(());
        };
        // `TopologySplit` gives the rolled piece the split solver; a geometry without one is
        // only a caller's (`add_geom`, `set_fillet_geom_type` are public)
        let solver = self
            .geom(rolled)?
            .fillet_solver()
            .ok_or(SolidError::invalid_input(
                OP_CROSS,
                "a tangent roll-over's rolled piece has no fillet solver",
            ))?;
        let tol = resolve(solver)?.approx_tol_3d;
        let uv =
            super::p4::create_uv_curve(k, self, start_fv, end_fv, false, &surface, 50.0 * tol)?;
        self.set_uv(mate, uv.uv_curve1)
    }

    /// `SmFilletEdge::CalcFilletIntSideFace(crContext, pCorner)`: the side curve of
    /// fillet edge `e` between its two processed vertices, the intersection of the
    /// fillet surface with the end face (the corner's extended side surface, or the
    /// plane through the corner's vertex and the edge's end points) when the edge has
    /// no curve yet; the primary edge use joins the fillet geometry's side uses.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when a vertex is not processed or the intersection fails (the edge gets
    /// `SM_FIL_SURF_INT_FAILURE`); `SM_ERR_NULL_POINTER` without uses, fillet
    /// geometry, solver, surface or corner; those of [`CornerLookup::corner`] (`corners` resolves the corner) and of
    /// [`CornerLookup::extended_surface`]; [`SolidError::Unported`] from the
    /// intersection (`sm_SrfSrfIntersection`).
    fn calc_fillet_int_side_face(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_fillet_int_side_face_with_error_info(k, e, corner, corners, solvers, target, None)
    }

    /// [`Self::calc_fillet_int_side_face`] with an optional [`ErrorInfo`] sink for
    /// `SmFilletCorner::RecordFilletError`.
    ///
    /// # Errors
    /// As [`Self::calc_fillet_int_side_face`].
    #[allow(clippy::too_many_arguments)]
    fn calc_fillet_int_side_face_with_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()> {
        self.calc_fillet_int_side_face_with_context_and_error_info(
            k,
            e,
            corner,
            corners,
            &IndexedEdgeContext {
                solvers,
                corners,
                op: OP_SIDE,
            },
            target,
            error_info,
        )
    }

    /// Calculate a side-face end rib using actual borrowed solver/surface context,
    /// with an optional [`ErrorInfo`] sink for `SmFilletCorner::RecordFilletError`.
    ///
    /// # Errors
    /// As [`Self::calc_fillet_int_side_face`], including actual context failures.
    #[allow(clippy::too_many_arguments)]
    fn calc_fillet_int_side_face_with_context_and_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &impl FilletEdgeContext,
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()> {
        // get filletEdge->vertices
        let (start_fv, end_fv) = self.edge_ends(e, OP_SIDE)?;

        // check state - both vertices must be processed
        if !self.fillet_vertex(start_fv)?.is_processed()
            || !self.fillet_vertex(end_fv)?.is_processed()
        {
            return Err(defect(OP_SIDE, ENDS_NOT_PROCESSED));
        }

        // get vertex endPoints
        let start_pnt = self.vertex_point(start_fv)?;
        let end_pnt = self.vertex_point(end_fv)?;

        // locals: PrimEU connected to FilletSurface, MateEU connected to endFace
        let (prim, mate) = self.p5_prim_mate(e, OP_SIDE)?;
        let g1 = self
            .eu_geom(prim)?
            .ok_or_else(|| broken_link(OP_SIDE, EU_NO_GEOM))?;
        let fs1 = context.solver(
            self.geom(g1)?
                .fillet_solver()
                .ok_or_else(|| broken_link(OP_SIDE, GEOM_NO_SOLVER))?,
        )?;
        let has_curve = edge::curve(self.brep(), e)?.is_some_and(is_b_spline);

        // get tolerance
        let approx_tol = fs1.approx_tol_3d;
        let mut new_curves: Option<SrfSrfCurves> = None;
        // (not upstream) the knee of the end rib built here, if it has one
        let mut rib_knee: Option<EndRibKnee> = None;

        // when filletEdge does not yet have a 3DCurve
        if !has_curve {
            let fillet_surface1 = self
                .geom(g1)?
                .fillet_surface(None)?
                .map(exact_surface)
                .transpose()?
                .ok_or_else(|| broken_link(OP_SIDE, GEOM_NO_SURFACE))?;
            // upstream calls `pCorner->IsExtendedSurfacePatch()` on the missing corner
            // (UB-214: a null dereference, tested only four lines later)
            let corner = corner.ok_or_else(|| broken_link(OP_SIDE, NO_CORNER))?;

            // when endFace->Surface is defined by sideFace->ExtendedSurface; the face's
            // surface may be missing (`pFace->GetSurface()` has no `NER`): upstream hands
            // the `NULL` on to `sm_SrfSrfIntersection`, whose `NER(pSurf2)` takes the
            // failure branch below
            let the_corner = corners.corner(corner)?;
            let (surface, surface2_id): (Option<Surface>, Option<ExecutiveErrorObject>) =
                if let Some(cap) = the_corner.end_cap.as_ref() {
                    // SolidCraft change (the fork's 41a39ec): an End at a smooth vertex is
                    // cut by its plane square to its edge there
                    (
                        Some(exact_surface(cap)?),
                        Some(ExecutiveErrorObject::EndCap(e)),
                    )
                } else if the_corner.is_extended_surface_patch() {
                    let face = self
                        .fillet_edge(e)?
                        .original_face()
                        .ok_or_else(|| broken_link(OP_SIDE, FE_NO_ORIGINAL_FACE))?;
                    if let Some(s) = context.extended_surface(the_corner, face)? {
                        (
                            Some(exact_surface(s)?),
                            Some(ExecutiveErrorObject::TargetFaceSurface {
                                face,
                                extended: true,
                            }),
                        )
                    } else {
                        let orig = target
                            .face(face)?
                            .surface
                            .as_ref()
                            .map(exact_surface)
                            .transpose()?;
                        let id = orig
                            .as_ref()
                            .map(|_| ExecutiveErrorObject::TargetFaceSurface {
                                face,
                                extended: false,
                            });
                        (orig, id)
                    }
                } else if let Some(face) =
                    self.curved_split_end_support(k, target, [start_fv, end_fv], approx_tol)?
                {
                    // Not upstream (#23831): a split end on a curved support face. The
                    // plane through the corner leaves that face between the edge's ends,
                    // so the side curve is the fillet's crossing with the face's own
                    // surface, which both ends lie on
                    let own = target
                        .face(face)?
                        .surface
                        .as_ref()
                        .map(exact_surface)
                        .transpose()?;
                    let id = own
                        .as_ref()
                        .map(|_| ExecutiveErrorObject::TargetFaceSurface {
                            face,
                            extended: false,
                        });
                    (own, id)
                } else {
                    // endFace->Surface = plane through corner->OriginalVertex,
                    // edge->EndPoints
                    let fv = the_corner
                        .filleted_vertex()
                        .ok_or_else(|| broken_link(OP_SIDE, CORNER_NO_VERTEX))?;
                    let origin = target.vertex(fv)?.point;
                    let mut x_vector = self.vertex_point(start_fv)? - origin;
                    let mut y_vector = self.vertex_point(end_fv)? - origin;
                    let x_len = x_vector.length();
                    let y_len = y_vector.length();
                    let uv_scale = Vec2::new(1.0, 1.0);
                    x_vector /= x_len;
                    y_vector /= y_len;
                    y_vector = x_vector.cross(y_vector).cross(x_vector);
                    y_vector = y_vector.unitize_or_z();
                    let uv_domain = Extent2d::from_bounds(-x_len, -y_len, 2.0 * x_len, 2.0 * y_len);
                    let mut plane = Plane::new(origin, x_vector, y_vector, uv_scale, &uv_domain);
                    // fork 9b7cd48 passes this on (SER)
                    plane.make_nurb()?;
                    (
                        Some(Surface::from(plane)),
                        Some(ExecutiveErrorObject::TempEndPlane(e)),
                    )
                };
            // do Surface/surface xSect
            let ang_tol = fs1.ang_tol_rad;
            let mut dir = end_pnt - start_pnt;
            // WR-600 (the fork's tangency-labs/smlib@856b54e, the blend corner's End): at a
            // tangent end
            // (`make_nx1_corner_topology`) the fillet surface and the end face touch where
            // the rail crosses the seam, and the end rib is built from that end outward
            // (`tangent_end_rib`), never intersected into it.
            let start_tangent = self.fillet_vertex(start_fv)?.is_tangent_end();
            let end_tangent = self.fillet_vertex(end_fv)?.is_tangent_end();
            let mut split_turn_rib = false;
            let intersection = if start_tangent || end_tangent {
                if start_tangent && end_tangent {
                    // an end rib between two tangent ends
                    return Err(defect(OP_SIDE, TWO_TANGENT_ENDS));
                }
                // Not upstream (#10876): the rib's piece on the end face of an End across the
                // cliff's tangent seam runs from the tangent end to S, between the rails; the
                // other rail's end (the corner's rail end on the wall's rim) orients it
                let other_fv = if start_tangent { end_fv } else { start_fv };
                // Not upstream (#14073): a bevel's kept end on a tangent seam is a tangent
                // end (`FilletCorner::adjust_topology_nx2_with`); its rib runs from there to
                // the split end on the side face, where the smaller round's rail crosses this
                // round, between this round's rails: that is the stop, and the section's
                // other rail end orients it
                let bevel_split = the_corner.is_bevel_corner()
                    && matches!(
                        self.fillet_vertex(other_fv)?.point_class_object(),
                        Some(EntityRef::Face(_))
                    );
                split_turn_rib = bevel_split;
                let tangent_point = if start_tangent { start_pnt } else { end_pnt };
                // The rib's inputs: the section's contact order, the other end and the stop,
                // the standoff. Where main's tangent end cannot work them out, the corner
                // stops as it did; the split Turn's go to main's side cut below with every
                // error of its rib (#14073 review)
                let rib_inputs = (|| -> Result<_> {
                    let order = match fs1.fillet_surface_generator() {
                        // the fork's G^n section (WR-685): the order found at the rail's station
                        Some(FilletSurfaceGenerator::GnSection(g)) => {
                            let geom = self.geom(g1)?;
                            let center = geom
                                .center_line_curve()
                                .ok_or_else(|| broken_link(OP_SIDE, NO_CENTRE_LINE))?;
                            let face = |r: usize| -> Result<&Surface> {
                                Ok(fs1
                                    .surface(r)?
                                    .ok_or_else(|| broken_link(OP_SIDE, SOLVER_NO_SURFACE))?
                                    .surface
                                    .base_surface())
                            };
                            let rail = |r: usize| -> Result<(&Curve, &Curve)> {
                                let e = geom
                                    .rail(r)
                                    .ok_or_else(|| broken_link(OP_SIDE, GEOM_NO_RAIL))?;
                                let c = edge::curve(self.brep(), e)?
                                    .ok_or_else(|| broken_link(OP_SIDE, RAIL_NO_CURVE))?;
                                let uv = self
                                    .original_uv_curve(e)?
                                    .ok_or_else(|| broken_link(OP_SIDE, RAIL_NO_UV))?;
                                Ok((c, uv))
                            };
                            let (c0, uv0) = rail(0)?;
                            let (c1, uv1) = rail(1)?;
                            super::tangent_end_rib::gn_section_contact_order(
                                k,
                                g,
                                [face(0)?, face(1)?],
                                center,
                                [c0, c1],
                                [uv0, uv1],
                                fs1.approx_tol_3d,
                                if start_tangent { start_pnt } else { end_pnt },
                            )?
                        }
                        _ => super::tangent_end_rib::section_contact_order(fs1)?,
                    };
                    let (other_end, stop) = match the_corner.seam_cap {
                        Some(cap) if cap.split_vertex == other_fv => (
                            self.vertex_point(cap.rail_vertex)?,
                            Some(self.vertex_point(other_fv)?),
                        ),
                        _ if bevel_split => (
                            super::tangent_end_rib::section_other_rail_end(
                                k,
                                &fillet_surface1,
                                if start_tangent { start_pnt } else { end_pnt },
                                approx_tol,
                            )?,
                            Some(self.vertex_point(other_fv)?),
                        ),
                        _ => (if start_tangent { end_pnt } else { start_pnt }, None),
                    };
                    // Not upstream: what the model allows between the tangent end's seam T (the
                    // side edge its rail crosses) and the end face, the gap the edge's check takes
                    // (`SmEdge::AssertValid` test 13, `edge_form`): the standoff the end rib may
                    // be built with where the seam is a touch (`tangent_end_rib::Standoff`).
                    // None where the end surface is not a face's.
                    let (standoff_tol, continued_seam) = match surface2_id {
                        Some(ExecutiveErrorObject::TargetFaceSurface { face, .. }) => {
                            let tangent_fv = if start_tangent { start_fv } else { end_fv };
                            let seam = match self
                                .fillet_vertex(tangent_fv)?
                                .point_classification()
                                .object()
                            {
                                Some(EntityRef::Edgeuse(eu)) => eu1::edge(target, eu)?,
                                _ => None,
                            };
                            match seam {
                                Some(seam) => {
                                    use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol3d};
                                    let tol = xsect_tol_3d_from_zones(
                                        k,
                                        zone_tol3d(k, edge::tolerance(target, seam)?),
                                        zone_tol3d(
                                            k,
                                            crate::topology::face::p2::tolerance(target, face)?,
                                        ),
                                    );
                                    let continued = continued_curved_seam(
                                        k,
                                        target,
                                        the_corner,
                                        seam,
                                        [tangent_point; 2],
                                    )?
                                    .is_some();
                                    (tol, continued)
                                }
                                None => (0.0, false),
                            }
                        }
                        _ => (0.0, false),
                    };
                    Ok((order, other_end, stop, standoff_tol, continued_seam))
                })();
                let rib_inputs = match rib_inputs {
                    Err(err) if !bevel_split => return Err(err),
                    inputs => inputs,
                };
                rib_inputs.and_then(|(order, other_end, stop, standoff_tol, continued_seam)| {
                    match &surface {
                        Some(surface) => super::tangent_end_rib::tangent_end_rib_at_seam(
                            k,
                            &fillet_surface1,
                            surface,
                            order,
                            tangent_point,
                            other_end,
                            stop,
                            !start_tangent,
                            approx_tol,
                            standoff_tol,
                            continued_seam,
                        )
                        .and_then(|rib| {
                            if bevel_split {
                                super::tangent_end_rib::prove_rib_trims(
                                    k,
                                    &rib,
                                    [&fillet_surface1, surface],
                                    [approx_tol; 2],
                                )?;
                            }
                            // Not upstream: a rib that leaves the tangent end through a knee
                            // (`TangentEndRib::knee`) is noted with the point where the knee
                            // ends, for its edge to be cut there once it is in the target
                            // (a knee whose point cannot be evaluated is not noted: the rib
                            // is kept uncut, as it was built before the cut)
                            rib_knee = match rib.knee.map(|t| rib.curve_3d.evaluate_point(t)) {
                                Some(Ok(at)) => Some(EndRibKnee {
                                    tangent_end: tangent_point,
                                    at,
                                }),
                                Some(Err(e)) if e.is_cancelled() => return Err(e),
                                Some(Err(_)) | None => None,
                            };
                            Ok(SrfSrfCurves {
                                curve_3d: Some(Curve::from(rib.curve_3d)),
                                uv_curve1: Some(Curve::from(rib.fillet_uv)),
                                uv_curve2: Some(Curve::from(rib.end_uv)),
                            })
                        }),
                        // NER(pEnd)
                        None => Err(broken_link(OP_SIDE, END_FACE_NO_SURFACE)),
                    }
                })
            } else if let Some(section) = match &surface {
                // Not the fork's (#2406): an End's plane that holds a section of a round
                // by its definition through both rail ends cuts the round in that section
                Some(surface) if the_corner.end_cap.is_some() => definition_section_in_plane(
                    k,
                    &fillet_surface1,
                    surface,
                    [start_pnt, end_pnt],
                    approx_tol,
                )?,
                _ => None,
            } {
                Ok(section)
            } else {
                self.side_face_intersection(
                    k,
                    [start_fv, end_fv],
                    &mut dir,
                    &fillet_surface1,
                    surface.as_ref(),
                    surface2_id,
                    target,
                    [approx_tol, ang_tol],
                )
            };
            // Not upstream (#14073): where the split Turn's rib from a tangent seam is
            // refused, or its inputs, for any reason but a cancel or an unported call, the
            // side cut is the fillet's intersection with the side face, as before the Turn's
            // kept end was made a tangent end
            let intersection = if split_turn_rib {
                or_mains_route(intersection, || {
                    for fv in [start_fv, end_fv] {
                        self.fillet_vertex_mut(fv)?.set_tangent_end(false);
                    }
                    self.side_face_intersection(
                        k,
                        [start_fv, end_fv],
                        &mut dir,
                        &fillet_surface1,
                        surface.as_ref(),
                        surface2_id,
                        target,
                        [approx_tol, ang_tol],
                    )
                })
            } else {
                intersection
            };
            match intersection {
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Ok(c) if c.curve_3d.is_some() => new_curves = Some(c),
                failed => {
                    self.fillet_edge_mut(e)?
                        .set_status(FilStatus::SurfIntFailure);
                    corner_record_fillet_error(
                        the_corner,
                        error_info,
                        ExecutiveErrorObject::FilletGeomSurface(g1),
                        surface2_id,
                        start_fv,
                        end_fv,
                    );
                    return Err(match failed {
                        // the stage's error (the intersection's, the tangent end rib's, or
                        // the end face's missing surface) is the cause, and decides the class
                        Err(err) => Failure::new(OP_SIDE, BlendFailure::EndRibNotBuilt)
                            .caused_by(err)
                            .into_error(),
                        Ok(_) => defect(OP_SIDE, SSI_NO_CURVE),
                    });
                }
            }
        }

        // when a new 3DCurve was constructed by surf/surf intersection
        if let Some(c) = new_curves {
            // save 3DCurve and UVTrimCurves, and set the owner
            set_edge_curve(self.brep_mut(), e, c.curve_3d)?;
            self.set_uv(prim, c.uv_curve1)?;
            self.set_uv(mate, c.uv_curve2)?;
            if let Some(knee) = rib_knee {
                self.note_end_rib_knee(knee);
            }
        }

        // connect the sideFilletEdge to the FilletSurfaceFace
        self.geom_mut(g1)?.add_side_fillet_edgeuse(prim);
        Ok(())
    }

    /// `SmFilletEdge::CalcEdgeOnExtendedEdge(crContext, pOptCorner)`: the curve of
    /// fillet edge `e` along its extended original edge, the intersection of the
    /// (extended) surfaces of the original edge's first two faces between the edge's
    /// processed vertices.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner or original edge, or for a surface that is
    /// not an `SmBSplineSurface`; `SM_ERR` when a vertex is not processed or the
    /// original edge has fewer than two faces; those of [`CornerLookup::corner`] (`corners` resolves the corner) and of
    /// [`CornerLookup::extended_surface`]; [`SolidError::Unported`] for the
    /// intersection (`sm_SrfSrfIntersection`).
    fn calc_edge_on_extended_edge(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        target: &Brep,
    ) -> Result<()> {
        self.calc_edge_on_extended_edge_with_surfaces(k, e, corner, corners, target, |c, f| {
            corners
                .extended_surface(c, f)?
                .map(exact_surface)
                .transpose()
        })
    }

    /// [`Self::calc_edge_on_extended_edge`] resolving the extended surfaces through the
    /// caller's live executive objects.
    ///
    /// # Errors
    /// As [`Self::calc_edge_on_extended_edge`]; those of `context`.
    fn calc_edge_on_extended_edge_with_context(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &impl FilletEdgeContext,
        target: &Brep,
    ) -> Result<()> {
        self.calc_edge_on_extended_edge_with_surfaces(k, e, corner, corners, target, |c, f| {
            context
                .extended_surface(c, f)?
                .map(exact_surface)
                .transpose()
        })
    }

    fn calc_edge_on_extended_edge_with_surfaces(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        target: &Brep,
        extended_surface: impl Fn(&FilletCorner, FaceId) -> Result<Option<Surface>>,
    ) -> Result<()> {
        let corner = corner.ok_or_else(|| broken_link(OP_EXT_EDGE, NO_CORNER))?;
        let (start_fv, end_fv) = self.edge_ends(e, OP_EXT_EDGE)?;
        if !self.fillet_vertex(start_fv)?.is_processed()
            || !self.fillet_vertex(end_fv)?.is_processed()
        {
            return Err(defect(OP_EXT_EDGE, ENDS_NOT_PROCESSED));
        }

        // Edge need to be extended by recomputing the SSI
        let orig_edge = self
            .fillet_edge(e)?
            .original_edge()
            .ok_or_else(|| broken_link(OP_EXT_EDGE, FE_NO_ORIGINAL_EDGE))?;
        let mut faces = edge::faces(target, orig_edge, None)?;
        if faces.len() < 2 {
            // the extension is where the edge's two faces meet: none is built for an edge
            // of one face (a sheet's boundary)
            return Err(Failure::new(
                OP_EXT_EDGE,
                BlendFailure::ExtendedEdgeFaceCount {
                    edge: orig_edge,
                    faces: faces.len(),
                },
            )
            .at(EntityRef::Edge(orig_edge))
            .into_error());
        }
        let the_corner = corners.corner(corner)?;
        // WR-600 (the fork's tangency-labs/smlib@856b54e, the blend corner's End): a
        // tangent seam T, the edge whose faces meet
        // tangentially, where a tangent end's rail crosses it
        // (`make_nx1_corner_topology`). The cap edge from that end to the corner's vertex
        // is a piece of T, on the edge or on its continuation past the vertex: the edge's
        // own curve, continued as itself. Its faces' surfaces touch along T, so it is
        // never their intersection.
        if let (Some(&seam_eu), Some(vertex)) = (
            edge::edgeuses(target, orig_edge, None, None)?.first(),
            the_corner.vertex,
        ) {
            let tol_deg = crate::math::rad_to_deg(the_corner.tangency_tol_radians);
            // `EvaluateBinormal` may build a missing UV trim (a cached member upstream), so
            // the check runs on a scratch copy of the target, which stays as it is. Only
            // where the faces can meet tangentially at the vertex at all: their surfaces'
            // normal lines there within the tolerance and a degree more, the margin for
            // the trim's accuracy the check's normals come from.
            if may_meet_tangentially(k, target, &faces, vertex, tol_deg + 1.0)? {
                let mut scratch = target.clone_standing_for_self()?;
                if crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex(
                    k,
                    &mut scratch,
                    seam_eu,
                    vertex,
                    tol_deg,
                )? {
                    return self.calc_edge_on_tangent_seam(k, e, the_corner, target, orig_edge);
                }
            }
        }
        // Past a tangent side edge (`make_nx1_corner_topology`), the extended edge
        // bounds the end face and a face that is not the side face this edge runs in:
        // its extension is where that side face meets the end face's extension
        // (tangency-labs/smlib@d5ebcb3, WR-457). The end face is the one the corner's topology
        // picked: the fork takes the edge's first face with an extended surface, which is the
        // other face where another corner of the session ends on it (#17605).
        if let Some(side) = self.fillet_edge(e)?.original_face() {
            if !faces.contains(&side) {
                let end_face = the_corner
                    .end_face
                    .ok_or_else(|| broken_link(OP_EXT_EDGE, NO_EXTENDED_END_FACE))?;
                faces = vec![side, end_face];
            }
        }
        let mut tol = edge::tolerance(target, orig_edge)?;
        tol = smax(tol, the_corner.this_approx_tol_3d());
        // The edge runs past the original edge's end: a face the corner did not extend whose
        // surface does not reach an end of the edge (bounded to its face, as a record or STEP
        // body's back face where a round's cliff overflow runs its rail past the rim, the case
        // `fillets/12342-round-wall-edge-r5-past-the-wall-refused`) is continued as itself
        // (its definition, a plane as a plane) past each side of its box by twice the edge's
        // chord, so its surface holds the whole edge.
        let ends = [self.vertex_point(start_fv)?, self.vertex_point(end_fv)?];
        let chord = ends[1].distance(ends[0]);
        let mut surfaces: Vec<(FaceId, Option<Surface>)> = Vec::with_capacity(2);
        for &f in faces.iter().take(2) {
            let surf = match extended_surface(the_corner, f)? {
                Some(s) => Some(s),
                None => match target.face(f)?.surface.as_ref() {
                    Some(own) if !holds(k, own, &ends, tol)? => Some(exact_surface(
                        &own.extended_sides(
                            k,
                            &crate::surface::side::BoxSide::ALL,
                            crate::surface::extend::Continuity::Natural,
                            2.0 * chord,
                        )?
                        .surface,
                    )?),
                    own => own.map(exact_surface).transpose()?,
                },
            };
            surfaces.push((f, surf));
        }

        let mut dir = self.vertex_point(end_fv)? - self.vertex_point(start_fv)?;
        let angle_tol = 2.0 * PI / 180.0;
        // SM_CAST_PTR(SmBSplineSurface, pSurf): a kind without a B-spline form is one the
        // intersection is not built on, a face of the body's (`faces` holds two)
        let b_spline_surface = |i: usize| -> Result<Surface> {
            match surfaces.get(i) {
                Some((_, Some(s))) if is_b_spline_surface(s) => Ok(s.clone()),
                Some((face, Some(s))) => Err(Failure::new(
                    OP_EXT_EDGE,
                    BlendFailure::SurfaceKindNotBuilt {
                        face: *face,
                        kind: s.type_string(),
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .at(EntityRef::Face(*face))
                .into_error()),
                _ => Err(broken_link(OP_EXT_EDGE, EXTENDED_FACE_NO_SURFACE)),
            }
        };
        let surface1 = b_spline_surface(0)?;
        let surface2 = b_spline_surface(1)?;
        // Not upstream (solidcore-native): the cap edge of a rail ending inside the face it
        // rolled onto (`FilletCorner::turned_back_arcs`) runs along the end face's foot edge N
        // on that face, continued back past N's vertex at the rolled-over edge, an end of the
        // cap edge (`SM_FV_ON_VERTEX`): it leaves that vertex against N's own tangent there
        // (`turned_back_arc`).
        let turned_back = the_corner.turned_back_arcs.contains(&Some(e));
        let curve_3d = if turned_back {
            let mut leaving = None;
            for (fv, far_at_start) in [(start_fv, true), (end_fv, false)] {
                let on = self.fillet_vertex(fv)?.point_classification().object();
                if let Some(EntityRef::Vertex(far)) = on {
                    if let Some(along_n) =
                        crate::blend::fillet_corner::topology::nx1_end::tangent_leaving(
                            k, target, orig_edge, far,
                        )?
                    {
                        leaving = Some((far_at_start, along_n));
                        break;
                    }
                }
            }
            // (the cap edge is made with an end on N's vertex: a defect otherwise)
            let (far_at_start, along_n) =
                leaving.ok_or_else(|| defect(OP_EXT_EDGE, TURNED_BACK_OFF_N))?;
            turned_back_arc(
                k,
                [self.vertex_point(start_fv)?, self.vertex_point(end_fv)?],
                far_at_start,
                along_n,
                [&surface1, &surface2],
                tol,
                angle_tol,
            )?
        } else {
            srf_srf_intersection(
                k,
                self,
                Some(start_fv),
                Some(end_fv),
                Some(&mut dir),
                None,
                &surface1,
                &surface2,
                tol,
                angle_tol,
                false,
                None,
            )?
            .curve_3d
        };
        let curve = curve_3d.ok_or_else(|| broken_link(OP_EXT_EDGE, SSI_NO_CURVE))?;
        // both UV curves are deleted
        set_edge_curve(self.brep_mut(), e, Some(curve))?;
        Ok(())
    }

    /// `SmFilletEdge::CalcEdgeOnTangentSeam` (the fork's tangency-labs/smlib@856b54e,
    /// WR-600): the curve of an
    /// `SM_FE_ON_EXTEND_EDGE` fillet edge `e` on a tangent seam T, the cap edge from a
    /// tangent end (where a rail crosses T) to the corner's vertex. It is T's own curve
    /// (`orig_edge`'s) between the edge's two vertices, continued as itself
    /// (`SM_CT_CINFINITY`, by twice the farther vertex's distance from T's nearer end)
    /// where a vertex lies past T's ends.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without vertices or curve, or for a curve that is not an
    /// `SmBSplineCurve`; `SM_ERR` (with the edge's status `SM_FE_END_PNT_DROP_FAILURE`)
    /// when a vertex lies off T by more than the larger of T's tolerance and the
    /// corner's approximation tolerance; those of the trims, extensions and drops.
    fn calc_edge_on_tangent_seam(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: &FilletCorner,
        target: &Brep,
        orig_edge: EdgeId,
    ) -> Result<()> {
        let (start_fv, end_fv) = self.edge_ends(e, OP_SEAM)?;
        let seam_curve =
            edge::curve(target, orig_edge)?.ok_or_else(|| broken_link(OP_SEAM, SEAM_NO_CURVE))?;
        // SM_CAST_PTR(SmBSplineCurve, pCopyCurve): a kind of the body's seam curve the cap
        // edge is not built on
        if !matches!(
            seam_curve.kind(),
            CurveKind::BSpline(_)
                | CurveKind::Line(_)
                | CurveKind::Ellipse(_)
                | CurveKind::Hyperbola(_)
                | CurveKind::Parabola(_)
        ) {
            return Err(Failure::new(
                OP_SEAM,
                BlendFailure::CurveKindNotBuilt {
                    edge: orig_edge,
                    kind: seam_curve.type_string(),
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .at(EntityRef::Edge(orig_edge))
            .into_error());
        }
        let points = [self.vertex_point(start_fv)?, self.vertex_point(end_fv)?];
        let tol = smax(
            edge::tolerance(target, orig_edge)?,
            corner.this_approx_tol_3d(),
        );
        if let Some((_, foot)) = corner
            .continued_foot
            .as_deref()
            .filter(|(id, _)| *id == orig_edge)
        {
            return self.trim_tangent_cap(k, e, foot.clone(), points, tol);
        }
        let mut seam = seam_curve.clone();

        // Continue T at both ends by as far as the farther vertex lies from the edge's ends.
        let ivl = edge::interval(target, orig_edge)?;
        let ends = [
            seam.evaluate_point(k, ivl.min())?,
            seam.evaluate_point(k, ivl.max())?,
        ];
        let mut reach = 0.0;
        for p in points {
            reach = smax(reach, smin(p.distance(ends[0]), p.distance(ends[1])));
        }
        // A curved seam can already run on in the end face's surface. Use the same
        // curve whose projection gave the rail vertex, rather than extrapolating the
        // trimmed 3D edge independently of the two faces.
        let continuation = continued_curved_seam(k, target, corner, orig_edge, points)?;
        let curve = if let Some(continuation) = continuation {
            continuation
        } else if reach > EFF_ZERO {
            let mut trim = ivl;
            seam.trim(k, &mut trim, TrimMode::Notify)?;
            let mut extended = seam;
            for end in [
                crate::nurbs::crv_adv::p1::CurveEnd::Start,
                crate::nurbs::crv_adv::p1::CurveEnd::End,
            ] {
                let base = b_spline_part(&extended)
                    .ok_or_else(|| broken_link(OP_SEAM, EXTENDED_NOT_B_SPLINE))?;
                let longer = base
                    .create_extended_curve_by_distance(
                        2.0 * reach,
                        end,
                        crate::geom::geom_utility::p2::ContinuityType::CInfinity,
                    )?
                    .ok_or_else(|| broken_link(OP_SEAM, NO_EXTENSION))?;
                extended = Curve::from(longer);
            }
            extended
        } else {
            seam
        };

        self.trim_tangent_cap(k, e, curve, points, tol)
    }

    /// `SmFilletGeom(SmFilletGeom* pFilletGeomToCopy)`: a new fillet geometry with the
    /// source's solver and type, two new rails (`MakeRailEdge` in the executive's
    /// pseudo B-rep, statuses ignored) and the source's data (`Copy`, status ignored).
    /// The copy is added to this B-rep's geometries.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a source without solver or a solver without executive
    /// (upstream dereferences them).
    fn copy_fillet_geom(
        &mut self,
        k: &Kernel,
        src: FilletGeomId,
        solvers: &[FilletSolver],
    ) -> Result<FilletGeomId> {
        let solver_id = self.geom(src)?.fillet_solver();
        let solver = solver_of(
            solvers,
            solver_id.ok_or_else(|| broken_link(OP_COPY, GEOM_NO_SOLVER))?,
            OP_COPY,
        )?;
        if solver.executive.is_none() {
            return Err(broken_link(OP_COPY, SOLVER_NO_EXECUTIVE));
        }
        // m_eType is assigned last; the members are as SmFilletGeom(NULL, ..) leaves
        // them, with the source's solver (its offset surfaces are not copied here)
        let mut geom = FilletGeom::new(k, None, FilletGeomType::Default)?;
        geom.solver = solver_id;
        let g = self.add_geom(geom);

        // Create Rails: `m_pExecutive->GetPseudoBrep()` is the executive's pseudo B-rep,
        // the `FilletBrep` the geometries live in (`self`).
        for i in 0..2 {
            ignore_non_unported(self.make_rail_edge(k, g, i))?;
        }
        ignore_non_unported(self.copy_geom(k, g, src, solvers))?;
        let gtype = self.geom(src)?.fillet_geom_type();
        self.geom_mut(g)?.set_fillet_geom_type(gtype);
        Ok(g)
    }

    /// `SmFilletGeom::MakeRailEdgeuse(pPseudoBrep, lRailIndex, pFilletVertex,
    /// rpNewEdgeuse, eOrient, pOptBelongingRail)`: a new edge use of geometry `g` on its
    /// rail `rail_index` (or `belonging_rail`; a new rail edge when it has none) at
    /// fillet vertex `fv`. Its orientation is `orient`, or, for `SM_OT_UNKNOWN`,
    /// `SM_OT_SAME` unless the solver's (non-closed) edge use runs the other way at the
    /// corner's vertex; a `SM_OT_SAME` use goes first in the rail's list.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without solver, vertex, solver edge uses, faces, corner;
    /// those of the edge use constructor; those of [`CornerLookup::corner`] (`corners` resolves the corner) of a
    /// non-closed rail.
    #[allow(clippy::too_many_arguments)]
    fn make_rail_edgeuse(
        &mut self,
        g: FilletGeomId,
        rail_index: usize,
        fv: Option<VertexId>,
        orient: OrientType,
        belonging_rail: Option<EdgeId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<EdgeuseId> {
        // Check input
        let solver = self.geom_solver(g, solvers, OP_RAIL_EU)?;
        self.make_rail_edgeuse_on(
            g,
            rail_index,
            fv,
            orient,
            belonging_rail,
            corners,
            solver,
            target,
        )
    }

    /// [`FilletBrep::make_rail_edgeuse`] with geometry `g`'s solver already resolved
    /// (`GetFilletSolver()`, checked non-`NULL` by the caller).
    ///
    /// # Errors
    ///
    /// Those of [`FilletBrep::make_rail_edgeuse`] after its solver lookup.
    #[allow(clippy::too_many_arguments)]
    fn make_rail_edgeuse_on(
        &mut self,
        g: FilletGeomId,
        rail_index: usize,
        fv: Option<VertexId>,
        orient: OrientType,
        belonging_rail: Option<EdgeId>,
        corners: CornerLookup<'_>,
        solver: &FilletSolver,
        target: &Brep,
    ) -> Result<EdgeuseId> {
        let fv = fv.ok_or_else(|| broken_link(OP_RAIL_EU, NO_RAIL_VERTEX))?;
        self.fillet_vertex(fv)?;
        if rail_index > 1 {
            return Err(SolidError::invalid_input(OP_RAIL_EU, "rail index above 1"));
        }
        let base_eu = solver.edgeuse(rail_index)?;
        let base_eu1 = solver.edgeuse(1 - rail_index)?;

        // 1. allocate new FilletEdgeuse->FilletVertexuse pair
        let new_eu = self.new_fillet_edgeuse()?;
        let new_vu = new_fillet_vertexuse(self)?;
        self.set_vertexuse_property(new_vu, new_eu)?;

        // 2. connect filletVertexuse to filletEdgeuse
        self.set_edgeuse_fillet_vertexuse(new_eu, Some(new_vu))?;
        vertex_post_insert(self.brep_mut(), fv, new_vu)?;
        self.set_edgeuse_fillet_geom(new_eu, Some(g))?;

        // 3. Get or make rail FilletEdge
        let mut rail_e = belonging_rail;
        if rail_e.is_none() {
            rail_e = self.geom(g)?.rail(rail_index);
        }
        let rail_e = if let Some(r) = rail_e {
            r
        } else {
            // Create a new one; SmFilletEdge(pPseudoBrep) has no vertices, the
            // record names the fillet vertex at both ends until uses are added. The
            // placeholder is only the arena record's `vertices` field: every topology
            // accessor (`edge::vertex`, `start_end_vertices`, `vertices`) derives the
            // vertices from the edge uses' vertex uses, as upstream's `GetVertex(es)`
            // do, so it is never returned as the rail's vertex; the difftest export
            // reads that field; its native counterpart preserves creation order
            // rather than using orientation-dependent GetVertices ordering.
            let r = self.new_fillet_edge(fv, fv, None)?;
            self.fillet_edge_mut(r)?
                .set_fillet_edge_type(FilletEdgeType::Rail);
            self.geom_mut(g)?.set_rail(rail_index, Some(r));
            r
        };

        // 4. set topology pointers
        let base_eu = base_eu.ok_or_else(|| broken_link(OP_RAIL_EU, SOLVER_NO_EU))?;
        let base_face = rolled_face(solver, rail_index)?.or(eu1::face(target, base_eu)?);
        self.fillet_edge_mut(rail_e)?.set_original_face(base_face);

        // Set srf ptrs in FilletVertexuse's TsectPnt.
        let face = base_face.ok_or_else(|| broken_link(OP_RAIL_EU, RAIL_EU_NO_FACE))?;
        target.face(face)?;
        if let Some(slot) = self
            .fillet_vertexuse_mut(new_vu)?
            .tsect_pnt_mut()
            .user_pointer
            .get_mut(rail_index)
        {
            *slot = user_surface(target, face)?;
        }
        let base_eu1 = base_eu1.ok_or_else(|| broken_link(OP_RAIL_EU, SOLVER_NO_EU))?;
        let face1 = rolled_face(solver, 1 - rail_index)?
            .or(eu1::face(target, base_eu1)?)
            .ok_or_else(|| broken_link(OP_RAIL_EU, RAIL_EU_NO_FACE))?;
        target.face(face1)?;
        if let Some(slot) = self
            .fillet_vertexuse_mut(new_vu)?
            .tsect_pnt_mut()
            .user_pointer
            .get_mut(1 - rail_index)
        {
            *slot = user_surface(target, face1)?;
        }

        // set new Edgeuse->m_eOrientation
        if orient == OrientType::Unknown {
            set_eu_orientation(self.brep_mut(), new_eu, OrientType::Same)?;
            // when edge is not closed
            let base_v = eu_vertex(target, base_eu, OP_RAIL_EU)?;
            let base_mate = eu1::mate(target, base_eu)?
                .ok_or_else(|| broken_link(OP_RAIL_EU, SOLVER_EU_NO_MATE))?;
            if Some(base_v) != Some(eu_vertex(target, base_mate, OP_RAIL_EU)?) {
                // Non-closed rails: the original vertex of the pFilletVertex
                let corner = self
                    .fillet_vertex(fv)?
                    .fillet_corner()
                    .ok_or_else(|| broken_link(OP_RAIL_EU, VERTEX_NO_CORNER))?;
                let orig_v = corners.corner(corner)?.filleted_vertex();
                let base_orient = target.edgeuse(base_eu)?.orientation;
                if (base_orient == OrientType::Same && orig_v != Some(base_v))
                    || (base_orient == OrientType::Opposite && orig_v == Some(base_v))
                {
                    set_eu_orientation(self.brep_mut(), new_eu, OrientType::Opposite)?;
                }
            }
        } else {
            set_eu_orientation(self.brep_mut(), new_eu, orient)?;
        }

        // 5. Put FEU into rail edge as the mate of the pRailE
        let same = self.brep().edgeuse(new_eu)?.orientation == OrientType::Same;
        edge_insert(self.brep_mut(), rail_e, new_eu, same)?;
        Ok(new_eu)
    }

    /// `SmFilletGeom::CreateEndCurve(lEndIndex, eTrimType, pPseudoBrep)`: the end
    /// cross-section of geometry `g` at end `end_index` between its two rails' end
    /// vertices, a UV line (or, for `SM_BT_BLEND` with an edge tangent at either
    /// end, a UV Hermite curve along the dropped tangents) lifted onto the fillet
    /// surface, as a new `SM_FE_CROSS_SECTION` fillet edge whose primary use joins the
    /// geometry's side uses.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without surface, rails, uses, solver; those of the
    /// curve creations, the lift, [`FilletBrep::make_fillet_edge`] and (for
    /// `SM_BT_BLEND`) `FindEdgeTangentAtPoint`, which reads the rail end vertices'
    /// classification edges in `target`.
    fn create_end_curve(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        end_index: usize,
        trim_type: BoundaryTrimmingType,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<EdgeId> {
        self.create_end_curve_resolved(
            k,
            g,
            end_index,
            trim_type,
            &|id, op| solver_of(solvers, id, op),
            [target, target],
        )
    }

    /// `CreateEndCurve` using the actual live solver of geometry `g` (its
    /// `SplitFilletGeom` caller is that solver).
    ///
    /// # Errors
    /// The errors of [`Self::create_end_curve`]; [`SolidError::InvalidInput`] if the
    /// geometry names a solver other than `solver_id`.
    #[allow(clippy::too_many_arguments)]
    fn create_end_curve_with_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        end_index: usize,
        trim_type: BoundaryTrimmingType,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        bases: [&Brep; 2],
    ) -> Result<EdgeId> {
        self.create_end_curve_resolved(
            k,
            g,
            end_index,
            trim_type,
            &|id, op| {
                if id == solver_id {
                    Ok(solver)
                } else {
                    Err(SolidError::invalid_input(op, "unresolved geometry solver"))
                }
            },
            bases,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn create_end_curve_resolved<'s>(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        end_index: usize,
        trim_type: BoundaryTrimmingType,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        bases: [&Brep; 2],
    ) -> Result<EdgeId> {
        // rail ii's end vertices are classified on base B-rep ii: the target for
        // both rails, or a surface/surface fillet's second base for its second rail
        let [base0, base1] = bases;
        // Create a line between the two UV points and lift the curve.
        let fillet_surface = self
            .geom(g)?
            .fillet_surface(None)?
            .map(exact_surface)
            .transpose()?
            .ok_or_else(|| broken_link(OP_END, GEOM_NO_SURFACE))?;
        // rail i's edge use at the end
        let end_eu = |fb: &Self, i: usize| -> Result<EdgeuseId> {
            let rail = fb
                .geom(g)?
                .rail(i)
                .ok_or_else(|| broken_link(OP_END, GEOM_NO_RAIL))?;
            let prim = primary_edgeuse(fb.brep(), rail)?
                .ok_or_else(|| broken_link(OP_END, FE_NO_PRIMARY_EU))?;
            Ok(if end_index == 0 {
                prim
            } else {
                eu1::mate(fb.brep(), prim)?.ok_or_else(|| broken_link(OP_END, EU_NO_MATE))?
            })
        };
        let eus = [end_eu(self, 0)?, end_eu(self, 1)?];
        let vu_of = |fb: &Self, eu: EdgeuseId| -> Result<VertexuseId> {
            fb.brep()
                .edgeuse(eu)?
                .vertexuse
                .ok_or_else(|| broken_link(OP_END, EU_NO_VERTEXUSE))
        };
        let vu0 = vu_of(self, eus[0])?;
        let vu1 = vu_of(self, eus[1])?;
        let fv_start = self
            .brep()
            .vertexuse(vu0)?
            .vertex
            .ok_or_else(|| broken_link(OP_END, VU_NO_VERTEX))?;
        let fv_end = self
            .brep()
            .vertexuse(vu1)?
            .vertex
            .ok_or_else(|| broken_link(OP_END, VU_NO_VERTEX))?;
        let p_start = self.fillet_vertexuse(vu0)?.uv_point();
        let p_end = self.fillet_vertexuse(vu1)?.uv_point();
        let sid = self
            .geom(g)?
            .fillet_solver()
            .ok_or_else(|| broken_link(OP_END, GEOM_NO_SOLVER))?;
        let solver = resolve(sid, OP_END)?;

        let uv_curve: Curve = if trim_type == BoundaryTrimmingType::Blend {
            let mut uv_tan1 = Vec2::new(0.0, 1.0);
            let mut uv_tan2 = Vec2::new(0.0, 1.0);
            let dist = self
                .vertex_point(fv_start)?
                .distance(self.vertex_point(fv_end)?);

            // Find Edge Tangents
            // (rbFound, rTangent): a tangent not found leaves SmVector3d() undefined
            let found = |t: Option<Vec3>| (t.is_some(), t.unwrap_or(Vec3::UNDEF));
            let (found1, mut tangent1) =
                found(self.find_edge_tangent_at_point(k, g, 0, end_index, base0)?);
            let (found2, mut tangent2) =
                found(self.find_edge_tangent_at_point(k, g, 1, end_index, base1)?);

            // when 1st tangent was found
            if found1 {
                tangent1 = tangent1.unitize_or_z();
                tangent1 *= dist;
                uv_tan1 = drop_vector(k, &fillet_surface, p_start, tangent1)?;
                if uv_tan1.y < 0.0 {
                    uv_tan1 = -uv_tan1;
                }
                if uv_tan1.y < 0.1 {
                    // If angle is too small then difficult to blend just skip it
                    uv_tan1.x = 0.0;
                    uv_tan1.y = 1.0;
                }
            }
            // when second tangent was found
            if found2 {
                tangent2 = tangent2.unitize_or_z();
                tangent2 *= dist;
                uv_tan2 = drop_vector(k, &fillet_surface, p_end, tangent2)?;
                if uv_tan2.y < 0.0 {
                    uv_tan2 = -uv_tan2;
                }
                if uv_tan2.y < 0.1 {
                    uv_tan2.x = 0.0;
                    uv_tan2.y = 1.0;
                }
            }

            if !found1 && !found2 {
                // just make a line segment
                Curve::from(BSplineCurve::create_line_segment(
                    2,
                    p3(p_start),
                    p3(p_end),
                )?)
            } else {
                // some tangent was found - make a hermite curve between the end points
                uv_tan1 = (uv_tan1 * solver.edge_blend_factor) * 1.5;
                uv_tan2 = (uv_tan2 * solver.edge_blend_factor) * 1.5;
                let herm = Curve::from(HermiteCurve::new(
                    p3(p_start),
                    Vec3::new(uv_tan1.x, uv_tan1.y, 0.0),
                    p3(p_end),
                    Vec3::new(uv_tan2.x, uv_tan2.y, 0.0),
                    2,
                ));
                let breaks = [0.0, 1.0];
                let approx = herm.approximate_curve(
                    k,
                    &breaks,
                    solver.approx_tol_3d / 10.0,
                    &ApproximateCurveOptions {
                        create_analytics: true,
                        match_parameterization: false,
                        just_copy_bsplines: false,
                    },
                )?;
                let mut c = approx.curve;
                // fork 9b7cd48 passes this on (SER)
                c.convert_to_2d(k)?;
                c
            }
        } else {
            // just make a line segment
            Curve::from(BSplineCurve::create_line_segment(
                2,
                p3(p_start),
                p3(p_end),
            )?)
        };

        // next - Lift pUVCurve to p3DCurve
        let lifted = fillet_surface.lift_curve(
            k,
            &fillet_surface.natural_uv_domain_with_nurb(k)?,
            &uv_curve,
            &uv_curve.natural_interval(),
            solver.approx_tol_3d / 4.0,
            false,
        )?;
        let curve_3d = lifted.curve;

        // make pFilletEdge in pPseudoBrep
        let fillet_edge = self.make_fillet_edge(Some(fv_start), Some(fv_end), None)?;
        self.fillet_edge_mut(fillet_edge)?
            .set_fillet_edge_type(FilletEdgeType::CrossSection);
        let ivl = curve_3d.natural_interval();
        set_edge_curve(self.brep_mut(), fillet_edge, Some(curve_3d))?;
        edge::set_interval(self.brep_mut(), fillet_edge, &ivl)?;
        let eu = primary_edgeuse(self.brep(), fillet_edge)?
            .ok_or_else(|| broken_link(OP_END, FE_NO_PRIMARY_EU))?;
        self.set_uv(eu, Some(uv_curve))?;

        // save results in SmFilletGeom arrays
        let geom = self.geom_mut(g)?;
        geom.side_eus.push(eu);
        geom.edges.push(fillet_edge);
        Ok(fillet_edge)
    }

    /// `SmFilletGeom::TrimRailCurves`: trims each rail of geometry `g` (and its UV
    /// curves) to its end vertices: the rail's UV curve on the fillet surface becomes
    /// the iso-v line of the matching surface side, the start vertex is dropped onto
    /// the rail and the end vertex solved for; a rail whose end points coincide is
    /// trimmed at its single self-intersection (closed and degenerate rails are left
    /// alone). A cliff-rollover geometry goes to [`FilletBrep::trim_cliff_rails`].
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without fillet surface, rails, uses or rail curve;
    /// `SM_ERR` when the rail does not follow either v side of the surface, the start
    /// vertex does not drop, the start use is not `SM_OT_SAME` or the end vertex has
    /// no solution; those of the evaluations, solves and trims.
    fn trim_rail_curves(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<()> {
        self.trim_rail_curves_resolved(k, g, &|id, op| solver_of(solvers, id, op), target)
    }

    /// `TrimRailCurves` using the actual live solver of geometry `g`, without
    /// copying it or assuming its id is zero. The indexed-table entry is unchanged.
    ///
    /// # Errors
    /// The errors of [`Self::trim_rail_curves`]; [`SolidError::InvalidInput`] if
    /// the geometry names a solver other than `solver_id`.
    fn trim_rail_curves_with_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        target: &Brep,
    ) -> Result<()> {
        self.trim_rail_curves_resolved(
            k,
            g,
            &|id, op| {
                if id == solver_id {
                    Ok(solver)
                } else {
                    Err(SolidError::invalid_input(op, "unresolved geometry solver"))
                }
            },
            target,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn trim_rail_curves_resolved<'s>(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        target: &Brep,
    ) -> Result<()> {
        // handle CliffRollover separately
        if self.geom(g)?.fillet_geom_type() == FilletGeomType::CliffRollover {
            self.trim_cliff_rails_resolved(k, g, resolve, target)?;
            return Ok(());
        }

        // check state
        let fillet_surface = self
            .geom(g)?
            .fillet_surface(None)?
            .map(exact_surface)
            .transpose()?
            .ok_or_else(|| broken_link(OP_TRIM, GEOM_NO_SURFACE))?;

        // locals: FilletSurface Natural domain and current tolerance
        let uv_domain = fillet_surface.natural_uv_domain_with_nurb(k)?;
        let sid = self
            .geom(g)?
            .fillet_solver()
            .ok_or_else(|| broken_link(OP_TRIM, GEOM_NO_SOLVER))?;
        let app_tol = resolve(sid, OP_TRIM)?.approx_tol_3d;
        // WR-664 (the fork's tangency-labs/smlib@7d79866): the target B-rep's zone
        // tolerance. The fork reads it as `SmTol::GetZoneTol3d(GetEdgeuse(0)->GetBrep())`;
        // the solver's edge uses live in `target`, so it is read from `target` directly
        // and a solver without edge uses trims as one with them.
        let zone_tol = crate::geom::tol::brep_zone_tol_3d(
            k,
            target,
            crate::geom::tol::SmallTopoType::NormalSize,
        );

        // for both rail curves
        for ii in 0..2 {
            let rail = self
                .geom(g)?
                .rail(ii)
                .ok_or_else(|| broken_link(OP_TRIM, GEOM_NO_RAIL))?;
            let (prim, mate) = self.p5_prim_mate(rail, OP_TRIM)?;
            let vu0 = self
                .brep()
                .edgeuse(prim)?
                .vertexuse
                .ok_or_else(|| broken_link(OP_TRIM, EU_NO_VERTEXUSE))?;
            let vu1 = self
                .brep()
                .edgeuse(mate)?
                .vertexuse
                .ok_or_else(|| broken_link(OP_TRIM, EU_NO_VERTEXUSE))?;
            let v0 = eu_vertex(self.brep(), prim, OP_TRIM)?;
            let v1 = eu_vertex(self.brep(), mate, OP_TRIM)?;

            // get rail->vertex->points
            let v0_processed = self.fillet_vertex(v0)?.is_processed();
            let v1_processed = self.fillet_vertex(v1)?.is_processed();
            let mut pnt0 = Point3::new(-1000.0, 9999.0, 2000.0);
            if v0_processed {
                pnt0 = self.vertex_point(v0)?;
            }
            let mut pnt1 = Point3::new(3456.0, 8901.0, 4521.0);
            if v1_processed {
                pnt1 = self.vertex_point(v1)?;
            }

            // get rail->Curve
            let rail_curve = match edge::curve(self.brep(), rail)? {
                Some(c) if is_b_spline(c) => c.clone(),
                _ => return Err(broken_link(OP_TRIM, RAIL_NOT_B_SPLINE)),
            };

            // init Trim interval = 3DCurve->NaturalInterval
            let mut trim_ivl = rail_curve.natural_interval();

            // Pick a point out in the middle.
            let param = trim_ivl.evaluate(0.34567);
            let curve_pnt = rail_curve.evaluate_point(k, param)?;
            let mut iso_v = uv_domain.min().y;
            let mut test_uv = Point2::new(param, iso_v);
            let mut surf_pnt = fillet_surface.evaluate_point(k, test_uv)?;
            if curve_pnt.distance(surf_pnt) > app_tol {
                // check the other edge of the fillet surface
                iso_v = uv_domain.max().y;
                test_uv.y = iso_v;
                surf_pnt = fillet_surface.evaluate_point(k, test_uv)?;
                if curve_pnt.distance(surf_pnt) > app_tol {
                    // Rail is not syncronizing with the parametrization of the fillet
                    // surface
                    return Err(defect(OP_TRIM, RAIL_NOT_ISO));
                }
            }

            // clean out existing primaryEdgeuse->UVTrimCurve; create the filletSurface
            // UV-Min/Max Line for this rail->PrimaryEdgeuse->UVTrimCurve, from
            // (trim_ivl.min(), v) to (trim_ivl.max(), v), exact (#10850)
            self.set_edgeuse_uv_curve(prim, None, true, true)?;
            let uv_curve = iso_v_line(&trim_ivl, test_uv.y)?;

            // Save UV curve in rail->PrimaryEdgeuse->UVTrimCurve
            self.set_uv(prim, Some(uv_curve))?;

            // when the two trim points differ by more than tolerance
            let mut param1 = trim_ivl.min();
            let mut param2 = trim_ivl.max();
            if pnt0.distance(pnt1) > app_tol {
                if v0_processed {
                    // drop V0->point to rail->Curve over sequence of ranges until we
                    // get a hit
                    let mut t = 0.0;
                    let mut success = false;
                    // the last attempt's error, if it returned one
                    let mut last_err = None;
                    let mut dropping_tol = app_tol;
                    let mut scale = 10.0;
                    while scale < 100.0 {
                        match rail_curve.drop_point(
                            k,
                            &trim_ivl,
                            pnt0,
                            None,
                            dropping_tol,
                            None,
                            SolverOperation::Minimize,
                        ) {
                            Ok(d) => {
                                success = d.success;
                                last_err = None;
                                if d.success {
                                    t = d.parameter;
                                }
                            }
                            Err(e) if e.is_unported_or_cancelled() => return Err(e),
                            // TrimRailCurve(): Suffered a SmCurve::DropPoint() failure
                            Err(e) => {
                                success = false;
                                last_err = Some(e);
                            }
                        }
                        if success {
                            break;
                        }
                        dropping_tol = app_tol * scale;
                        scale += 10.0;
                    }
                    if !success {
                        return Err(rail_end_not_dropped(OP_TRIM, last_err));
                    }

                    // clean up dT value from 3.000000001 to 3.0
                    t = clean_up_noise(t);

                    // fork 7d79866: no end span shorter than the zone tolerance
                    let rail_tol = held_curve_zone_tol_3d(k, self.brep(), Some(rail))?;
                    let dropped = t;
                    t = snap_rail_end_to_knot(
                        k,
                        &rail_curve,
                        rail_tol,
                        &trim_ivl,
                        zone_tol,
                        true,
                        t,
                    )?;

                    // set Vertexuse0->UVPoint on filletSurface
                    self.fillet_vertexuse_mut(vu0)?
                        .set_uv_point(Point2::new(t, iso_v));
                    if t != dropped {
                        self.end_curves_follow_rail_end(k, g, rail, v0, Point2::new(t, iso_v))?;
                    }

                    // save V0 to d3Curve dropPoint parameter
                    if self.brep().edgeuse(prim)?.orientation == OrientType::Same {
                        param1 = t;
                    } else {
                        return Err(defect(OP_TRIM, START_USE_AGAINST_RAIL));
                    }
                }

                // when V1 vertex is processed
                if v1_processed {
                    // find 3DCurve points close to V1
                    let opts = rail_solve_options(&rail_curve);
                    let sols = rail_curve.global_point_solve(
                        k,
                        &trim_ivl,
                        SolverOperation::Minimize,
                        pnt1,
                        app_tol,
                        SolutionRequested::All,
                        &opts,
                    )?;
                    let n = sols.len();
                    let first = sols
                        .get(0)
                        .ok_or_else(|| defect(OP_TRIM, RAIL_END_NO_SOLUTION))?;
                    param2 = first.start.parameters[0];
                    if n > 1 {
                        let mut best = first.start.solution_value;
                        for s in sols.as_slice().iter().skip(1) {
                            // Check only those beyond dParam1
                            if s.start.parameters[0] > param1 && s.start.solution_value <= best {
                                param2 = s.start.parameters[0];
                                best = s.start.solution_value;
                            }
                        }
                    }

                    // fork 7d79866: no end span shorter than the zone tolerance
                    let mut from_start = Extent1d::default();
                    from_start.set_min_max(param1, trim_ivl.max())?;
                    let rail_tol = held_curve_zone_tol_3d(k, self.brep(), Some(rail))?;
                    let solved = param2;
                    param2 = snap_rail_end_to_knot(
                        k,
                        &rail_curve,
                        rail_tol,
                        &from_start,
                        zone_tol,
                        false,
                        param2,
                    )?;

                    // set Vertexuse1->UVPoint on filletSurface
                    self.fillet_vertexuse_mut(vu1)?
                        .set_uv_point(Point2::new(param2, iso_v));
                    if param2 != solved {
                        self.end_curves_follow_rail_end(
                            k,
                            g,
                            rail,
                            v1,
                            Point2::new(param2, iso_v),
                        )?;
                    }
                }

                // (not upstream, solidcraft#25137) the corners at the rail's two ends cut it
                // back past each other: the end lies before the start along the rail, where
                // upstream's interval would be negative. Named, with how far they pass.
                if v0_processed && v1_processed && param2 < param1 {
                    let mut passed = Extent1d::default();
                    passed.set_min_max(param2, param1)?;
                    let overlap = rail_curve.length(k, &passed, EFF_ZERO)?;
                    return Err(SolidError::blend(
                        OP_TRIM,
                        BlendFailure::RailEndsCross { overlap },
                    ));
                }
                // clip the interval to drop points; fork 9b7cd48 passes this on (SER)
                trim_ivl.set_min_max(param1, param2)?;

                // Trim 3D curve and both UVTrimCurves (each may snap sIvl by tol to
                // existing knots)
                self.trim_rail_and_uv_curves(k, rail, prim, mate, &mut trim_ivl, iso_v)?;
            } else {
                // Rail could be either closed, degenerate or self-intersected
                // No further processing if closed or degenerate
                if rail_curve.is_closed(k, &trim_ivl, app_tol)?
                    || rail_curve.is_degenerate(k, EFF_ZERO, None)?
                {
                    continue;
                }

                // Check if rail self-intersect
                let opts = rail_solve_options(&rail_curve);
                let sols = rail_curve.global_curve_self_intersect(
                    k,
                    &trim_ivl,
                    app_tol * 10.0,
                    opts.handle,
                    opts.analytic_handle,
                )?;

                // when there is just 1 selfIntersection solution
                if sols.len() == 1 {
                    // get nonSelfIntersecting interval
                    let sol = sols
                        .get(0)
                        .ok_or_else(|| broken_link(OP_TRIM, SELF_INTERSECTION_GONE))?;
                    param1 = sol.start.parameters[0];
                    param2 = sol.start.parameters[1];
                    ignore_non_unported(trim_ivl.set_min_max(param1, param1))?;
                    trim_ivl.add_value(param2);

                    // trim curve and UVTrimCurves to interval
                    self.trim_rail_and_uv_curves(k, rail, prim, mate, &mut trim_ivl, iso_v)?;
                }
                // else: more than 1 self intersection found on rail curve - case not
                // handled yet
            }
        }
        Ok(())
    }

    /// `SmFilletGeom::TrimCliffRails`: the rails of a cliff-rollover geometry `g`: for
    /// each rail and its other rails, unprocessed cliff vertices are computed
    /// (`CalcCliffRailIntEdge`), a cliff rail becomes the intersection of the fillet
    /// surface with its side surface, and a plain rail a copy of the original rail
    /// curve (with the iso-v UV line and the base UV curve) trimmed to its vertices.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a geometry of another type, a rail that follows neither v side of
    /// the surface, a vertex that does not drop or solve, or reversed trim parameters;
    /// `SM_ERR_NULL_POINTER` for missing solver, surface, rails, uses, curves, faces;
    /// those of the evaluations, solves, copies and trims; [`SolidError::Unported`] for
    /// the intersection (`sm_SrfSrfIntersection`) and the cliff vertices' callees.
    fn trim_cliff_rails(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<()> {
        self.trim_cliff_rails_resolved(k, g, &|id, op| solver_of(solvers, id, op), target)
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn trim_cliff_rails_resolved<'s>(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        target: &Brep,
    ) -> Result<()> {
        if self.geom(g)?.fillet_geom_type() != FilletGeomType::CliffRollover {
            return Err(defect(OP_CLIFF, NOT_A_CLIFF_ROLLOVER));
        }
        let sid = self
            .geom(g)?
            .fillet_solver()
            .ok_or_else(|| broken_link(OP_CLIFF, GEOM_NO_SOLVER))?;
        let solver = resolve(sid, OP_CLIFF)?;
        let tolerance = solver.approx_tol_3d;
        let angle_tol = solver.ang_tol_rad;
        let fillet_surface = self
            .geom(g)?
            .fillet_surface(None)?
            .map(exact_surface)
            .transpose()?
            .ok_or_else(|| broken_link(OP_CLIFF, GEOM_NO_SURFACE))?;
        let fil_srf_domain = fillet_surface.natural_uv_domain_with_nurb(k)?;

        for rail_idx in 0..2 {
            let main_rail = self
                .geom(g)?
                .rail(rail_idx)
                .ok_or_else(|| broken_link(OP_CLIFF, GEOM_NO_RAIL))?;
            let (rail_eu, rail_mate_eu) = self.p5_prim_mate(main_rail, OP_CLIFF)?;
            let orig_rail_curve = edge::curve(self.brep(), main_rail)?
                .cloned()
                .ok_or_else(|| broken_link(OP_CLIFF, RAIL_NO_CURVE))?;
            let orig_rail_ivl = orig_rail_curve.natural_interval();
            let base_uv_trim_curve = self
                .brep()
                .edgeuse(rail_mate_eu)?
                .uv_trim_curve
                .clone()
                .filter(is_b_spline);

            self.set_edgeuse_uv_curve(rail_eu, None, true, true)?;
            self.set_edgeuse_uv_curve(rail_mate_eu, None, false, false)?;
            set_edge_curve(self.brep_mut(), main_rail, None)?;

            // build pFilletUVCurve = IsoLineTrimCurve for pRailEU
            let (fillet_uv_curve, iso_v) = {
                let t = orig_rail_ivl.evaluate(0.34567);
                let mut iso_v = fil_srf_domain.min().y;
                let mut test_uv = Point2::new(t, iso_v);
                let curve_pnt = orig_rail_curve.evaluate_point(k, t)?;
                let mut surf_pnt = fillet_surface.evaluate_point(k, test_uv)?;
                if curve_pnt.distance(surf_pnt) > tolerance {
                    iso_v = fil_srf_domain.max().y;
                    test_uv.y = iso_v;
                    surf_pnt = fillet_surface.evaluate_point(k, test_uv)?;
                    if curve_pnt.distance(surf_pnt) > tolerance {
                        return Err(defect(OP_CLIFF, RAIL_NOT_ISO));
                    }
                }
                // from (min, v) to (max, v) of the rail's interval, exact (#10850)
                (iso_v_line(&orig_rail_ivl, iso_v)?, iso_v)
            };

            let mut all_curves_this_rail = vec![main_rail];
            if rail_idx == 0 {
                all_curves_this_rail.extend_from_slice(&self.geom(g)?.other_rails1);
            } else {
                all_curves_this_rail.extend_from_slice(&self.geom(g)?.other_rails2);
            }

            for rail in all_curves_this_rail {
                let rail_type = self.fillet_edge(rail)?.fillet_edge_type();
                let prim = primary_edgeuse(self.brep(), rail)?
                    .ok_or_else(|| broken_link(OP_CLIFF, FE_NO_PRIMARY_EU))?;
                let (start_v, end_v) = self.edge_ends(rail, OP_CLIFF)?;
                let mate = eu1::mate(self.brep(), prim)?
                    .ok_or_else(|| broken_link(OP_CLIFF, EU_NO_MATE))?;

                for v in [start_v, end_v] {
                    let fv = self.fillet_vertex(v)?;
                    if !fv.is_processed()
                        && fv.fillet_vertex_type() == FilletVertexType::CliffRailXEdge
                    {
                        self.calc_cliff_rail_int_edge(k, v, target, &fillet_surface, tolerance)?;
                    }
                }

                let start_pnt = self.vertex_point(start_v)?;
                let end_pnt = self.vertex_point(end_v)?;

                if rail_type == FilletEdgeType::CliffRail {
                    let side_fg = if Some(start_v) == Some(eu_vertex(self.brep(), prim, OP_CLIFF)?)
                    {
                        self.eu_geom(prim)?
                    } else {
                        self.eu_geom(mate)?
                    };
                    let side_surface = if let Some(sg) = side_fg.filter(|&s| s != g) {
                        self.geom(sg)?
                            .fillet_surface(None)?
                            .map(exact_surface)
                            .transpose()?
                    } else {
                        let face = self
                            .fillet_edge(rail)?
                            .original_face()
                            .ok_or_else(|| broken_link(OP_CLIFF, FE_NO_ORIGINAL_FACE))?;
                        target
                            .face(face)?
                            .surface
                            .as_ref()
                            .map(exact_surface)
                            .transpose()?
                    }
                    .ok_or_else(|| broken_link(OP_CLIFF, CLIFF_SIDE_NO_SURFACE))?;

                    let mut dir = end_pnt - start_pnt;
                    let curves = srf_srf_intersection(
                        k,
                        self,
                        Some(start_v),
                        Some(end_v),
                        Some(&mut dir),
                        None,
                        &fillet_surface,
                        &side_surface,
                        tolerance,
                        angle_tol,
                        false,
                        None,
                    )?;
                    let curve = curves
                        .curve_3d
                        .ok_or_else(|| broken_link(OP_CLIFF, SSI_NO_CURVE))?;
                    let ivl = curve.natural_interval();
                    set_edge_curve(self.brep_mut(), rail, Some(curve))?;
                    edge::set_interval(self.brep_mut(), rail, &ivl)?;
                    self.set_uv(prim, curves.uv_curve1)?;
                    self.set_uv(mate, None)?;
                } else if rail_type == FilletEdgeType::Rail {
                    if start_v == end_v {
                        set_edge_curve(self.brep_mut(), rail, Some(orig_rail_curve.clone()))?;
                        self.set_uv(prim, Some(fillet_uv_curve.clone()))?;
                        self.set_uv(mate, base_uv_trim_curve.clone())?;
                        continue;
                    }

                    let mut trim_ivl = orig_rail_ivl;
                    let mut param1 = trim_ivl.min();
                    let mut param2 = trim_ivl.max();
                    let tol = solver.approx_tol_3d;

                    if self.fillet_vertex(start_v)?.is_processed() {
                        // the parameter, or the drop's error (`None`: it found no point)
                        let drop = |dist_tol: f64| -> Result<core::result::Result<f64, Option<SolidError>>> {
                            match orig_rail_curve.drop_point(
                                k,
                                &trim_ivl,
                                start_pnt,
                                None,
                                dist_tol,
                                None,
                                SolverOperation::Minimize,
                            ) {
                                Ok(d) if d.success => Ok(Ok(d.parameter)),
                                Ok(_) => Ok(Err(None)),
                                Err(e) if e.is_unported_or_cancelled() => Err(e),
                                Err(e) => Ok(Err(Some(e))),
                            }
                        };
                        param1 = match drop(tol)? {
                            Ok(t) => t,
                            Err(_) => drop(10.0 * tol)?
                                .map_err(|last_err| rail_end_not_dropped(OP_CLIFF, last_err))?,
                        };
                    }

                    if self.fillet_vertex(end_v)?.is_processed() {
                        let opts = rail_solve_options(&orig_rail_curve);
                        let sols = orig_rail_curve.global_point_solve(
                            k,
                            &trim_ivl,
                            SolverOperation::Minimize,
                            end_pnt,
                            tol,
                            SolutionRequested::All,
                            &opts,
                        )?;
                        let first = sols
                            .get(0)
                            .ok_or_else(|| defect(OP_CLIFF, RAIL_END_NO_SOLUTION))?;
                        param2 = first.start.parameters[0];
                        let mut best = first.start.solution_value;
                        for s in sols.as_slice().iter().skip(1) {
                            if s.start.parameters[0] > param1
                                && s.start.solution_value < best + EFF_ZERO
                            {
                                param2 = s.start.parameters[0];
                                best = s.start.solution_value;
                            }
                        }
                    }

                    if param1 > param2 {
                        // the rail's vertices run against its curve: no reversed trim
                        return Err(SolidError::blend(
                            OP_CLIFF,
                            BlendFailure::CliffRailEndsReversed {
                                start: param1,
                                end: param2,
                            },
                        ));
                    }
                    // fork 9b7cd48 passes this on (SER)
                    trim_ivl.set_min_max(param1, param2)?;
                    let mut copy_curve = orig_rail_curve.copy(k)?;
                    copy_curve.trim(k, &mut trim_ivl, TrimMode::Notify)?;
                    set_edge_curve(self.brep_mut(), rail, Some(copy_curve))?;
                    edge::set_interval(self.brep_mut(), rail, &trim_ivl)?;

                    let mut copy_fillet_uv = fillet_uv_curve.copy(k)?;
                    let zone_tol = crate::geom::tol::zone_tol_3d(
                        k,
                        crate::geom::tol::SmallTopoType::NormalSize,
                    );
                    trim_iso_v_line(k, &mut copy_fillet_uv, &mut trim_ivl, zone_tol, iso_v)?;
                    self.set_uv(prim, Some(copy_fillet_uv))?;
                    if let Some(base) = &base_uv_trim_curve {
                        let mut copy_base = base.copy(k)?;
                        copy_base.trim(k, &mut trim_ivl, TrimMode::Notify)?;
                        self.set_uv(mate, Some(copy_base))?;
                    }
                }
            }
        }
        Ok(())
    }

    /// `SmFilletGeom::UpdateSplitFace(pOrigFace, pNewFace)`: updates the split faces
    /// of every rail, other rail and side edge of geometry `g`
    /// (`SmFilletEdge::UpdateSplitFace`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a missing rail (upstream calls through `NULL`); those of
    /// `SmFilletEdge::UpdateSplitFace` (`blend.fillet_geom_p2`, wired; its status is
    /// ignored upstream, so only [`SolidError::Unported`] propagates). `target` and
    /// `corners` are those of [`FilletBrep::update_edge_split_face`].
    fn update_geom_split_face(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
    ) -> Result<()> {
        self.update_geom_split_face_apart_from(
            k,
            g,
            orig_face,
            new_face,
            target,
            corners,
            SplitHints::default(),
        )
    }

    /// [`Self::update_geom_split_face`] with a proved box holding the split-off face: a
    /// rail apart from it stays on its original face without classifying a point (a
    /// saving only, #2811; [`FilletBrep::should_swap_faces`]).
    fn update_geom_split_face_apart_from(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
        split: SplitHints<'_>,
    ) -> Result<()> {
        // For both rails:
        for ii in 0..2 {
            // Collect all extra rails for this rail.
            let geom = self.geom(g)?;
            let mut all_rails = vec![geom
                .rail(ii)
                .ok_or_else(|| broken_link(OP_SPLIT, GEOM_NO_RAIL))?];
            all_rails.extend_from_slice(if ii == 0 {
                &geom.other_rails1
            } else {
                &geom.other_rails2
            });
            for rail in all_rails {
                fillet_edge_update_split_face(
                    self, k, rail, orig_face, new_face, target, corners, split,
                )?;
            }
        }

        // Also SideEUs.
        for feu in self.geom(g)?.side_eus.clone() {
            if let Some(fe) = self.brep().edgeuse(feu)?.edge {
                if self.fillet_edge(fe).is_ok() {
                    fillet_edge_update_split_face(
                        self, k, fe, orig_face, new_face, target, corners, split,
                    )?;
                }
            }
        }
        Ok(())
    }
}

/// Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): the face a solver's rail `rail` rolls on when
/// its offset surface is owned by another face than its edge use's (a whole rail rolled over a
/// smooth far edge before the trace, [`crate::blend::fillet_tangent_rollover`]), else `None`.
/// Only that construction gives an offset surface another face before the rails are made: the
/// rollover recovery re-homes a rail itself, and a rim support keeps its face.
fn rolled_face(solver: &FilletSolver, rail: usize) -> Result<Option<FaceId>> {
    let Some(slot) = solver.surface(rail)? else {
        return Ok(None);
    };
    let crate::blend::fillet_custom_solver::SurfaceId::Face(face) = slot.surface.base_id else {
        return Ok(None);
    };
    Ok(solver
        .rolled_faces
        .get(rail)
        .copied()
        .flatten()
        .filter(|f| *f == face))
}
