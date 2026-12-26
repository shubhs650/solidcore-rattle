// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Fillet geometry, part 3: the corner dispatchers of the fillet vertex and fillet edge
//! (`CalcCornerVertGeom`, `CalcCornerEdgeGeom`), the mate vertex and the
//! fillet/fillet intersection edge, recomputing a fillet geometry's surface through all
//! of its rail ends (`ReCalcFilletGeom`) and splitting a fillet geometry in two
//! topologically (`TopologySplit`).
//!
//! Upstream: `source/SMLib/src/SmFilletGeom.cpp`, `source/SMLib/inc/SmFilletGeom.h`.
//!
//! | Rust                                     | Upstream                              |
//! |------------------------------------------|---------------------------------------|
//! | [`FilletBrep::calc_corner_vert_geom`]    | `SmFilletVertex::CalcCornerVertGeom`  |
//! | [`FilletBrep::calc_mate_geom`], [`FilletBrep::calc_mate_geom_with`] | `SmFilletVertex::CalcMateGeom` |
//! | [`FilletBrep::calc_corner_edge_geom`]    | `SmFilletEdge::CalcCornerEdgeGeom`    |
//! | [`FilletBrep::calc_edge_fillet_int_fillet`] | `SmFilletEdge::CalcFilletIntFillet` |
//! | [`FilletBrep::re_calc_fillet_geom`]      | `SmFilletGeom::ReCalcFilletGeom`      |
//! | [`FilletBrep::re_calc_fillet_geom_through`] | none (#2406: `ReCalcFilletGeom` through an End's sections) |
//! | [`FilletBrep::calc_cross_sections`]      | the tail of `SmFilletGeom::ReCalcFilletGeom` |
//! | [`FilletBrep::topology_split`]           | `SmFilletGeom::TopologySplit`         |
//! | [`new_solver_fillet_geom`]               | `SmFilletGeom(pFilletSolver, eType)` with a base `SmFilletSolver` (CO-PORTED from `blend.fillet_geom_p5`) |
//!
//! Deviations:
//! - **Failures (#15034).** A step that fails here through the kernel's fault (an
//!   object or record the kernel built that is not there, a vertex without a fillet
//!   geometry, a rail without two edge uses, a closest-point solve over a bounded interval
//!   that did not return one point) is a [`BlendFailure::Defect`] whose reason (one of the
//!   named `const`s at the end of the file) says why, built where it happens (its origin is
//!   that file and line) and keeping upstream's status for the goldens:
//!   `SM_ERR_NULL_POINTER` for a `NER`, `SM_ERR` otherwise. A fillet-by-fillet edge neither
//!   of whose vertices is placed carries the vertices' statuses, which decide its class
//!   ([`BlendFailure::FilletXFilletEndsUnplaced`]). The fillet surfaces' intersection and
//!   the end drops onto its curve keep the error of the call that failed as their cause; a
//!   search that can find nothing on valid geometry is a named cause: an intersection with
//!   no curve ([`BlendFailure::FilletsMeetInNoCurve`]), an end vertex the drop finds no
//!   point for ([`BlendFailure::FilletEndOffIntersectionCurve`]), a trace that misses a
//!   rail end ([`BlendFailure::TraceMissesRailEnd`]). Where a failed drop matters to the
//!   caller, the edge's status says so (`EndPntDropFailure`), not the error.
//! - **Object model.** As in `blend.fillet_geom_p1`, `this` is a pseudo-B-rep id of the
//!   [`FilletBrep`] (`self`); the target B-rep the vertex classifications and the
//!   solvers' edge uses refer to is `target`. `GetFilletSolver()` of a geometry is an
//!   opaque [`FilletSolverId`]: the dispatchers resolve it in the caller's `solvers`
//!   table (index `id.0`); `ReCalcFilletGeom` and `TopologySplit` take their geometry's
//!   solver directly (`&mut dyn FilletSolverOps` for the virtual `SetupOffsetValues`);
//!   the solver's geometries (`GetFirstFilletGeom`, `GetLastFilletGeom`) are this
//!   pseudo B-rep's [`FilletGeomId`]s.
//!   `GetFilletExecutive()->GetPseudoBrep()` (unit `blend.fillet_executive_p1`) is
//!   `self`; a solver without an executive is [`SolidError::InvalidInput`] (upstream
//!   dereferences `NULL`). The `SmContext` of the corner or solver is the [`Kernel`].
//! - **Recursion.** `CalcMateGeom` computes its main vertex first through
//!   `CalcCornerVertGeom`, which recurses into `CalcMateGeom` when the main vertex is a
//!   mate too. Upstream does not bound this (a cycle of mates overflows the stack);
//!   here the nesting is bounded by [`MAX_MATE_DEPTH`] (upstream's corners nest it at
//!   most once) and deeper nesting is [`SolidError::InvalidInput`], which propagates
//!   through the ignored status of the inner call.
//! - **Statuses.** `SER`/`NER` failures are errors (`SM_ERR`, `SM_ERR_NULL_POINTER`);
//!   ignored upstream statuses (the main vertex's `CalcCornerVertGeom`,
//!   `SmExtent1d::SetMinMax` of the trim interval) are ignored here too, except that
//!   [`SolidError::Unported`] always propagates. A `NULL` dereference upstream (a
//!   missing primary edge use, mate, vertex, vertex use or solver) is
//!   `SM_ERR_NULL_POINTER`; a classification object of the wrong kind where upstream
//!   casts blindly is [`SolidError::InvalidInput`].
//! - **Offset surfaces.** `ReCalcFilletGeom` evaluates the solver's own first offset
//!   surface after `SetupOffsetValues` (so an offset the solver changes is seen) and
//!   tests the closure, seams and extension of copies of the solver's offsets wrapped
//!   as a [`Surface`] (their evaluations dispatch to the offset, as upstream's virtual
//!   calls do).
//! - **Fillet intersector.** `ReCalcFilletGeom` builds the
//!   [`fillet_intersector::FilletIntersector`] over copies of the solver's offset
//!   surfaces (as the offset tests above). Its `DoPointIntersection` runs
//!   the base driver with the fillet overrides ([`fillet_intersector::FilletIntersector::do_point_intersection`]),
//!   stepping through the solver as `IntersectorSolver` (`blend.fillet_solver_p4`).
//! - **Analytic fillets.** `CalcConeFilletGeom` / `CalcTorusFilletGeom`
//!   (`blend.fillet_solver_p2`) read copies of the sorted vertex uses' points
//!   (`SmTArray<SmTsectPnt*>` upstream; the builders only read them).
//!   With `fixes.fillet_exact_round_classes` (WR-669, the SolidCraft fork's
//!   tangency-labs/smlib@b5f2867 and 7ac037e) they are `ClassifyExactBlend` and
//!   `CalcExactFilletGeom(.., TRUE)` instead (`blend::fillet_exact`), with errors passed on,
//!   and only when there are points.
//! - **Unported callees.** `SmFilletEdge::CalcCrossSection` (`blend.fillet_geom_p5`)
//!   after the intersection reads only the recalculated geometry's own solver; a
//!   neighbour's is a port invariant (`SolidError::PortInvariant`; finding `blend.fillet_geom_p3--calc-cross-section-neighbour-unreachable`). After a failed
//!   intersection in the edge's `CalcFilletIntFillet`,
//!   `SmFilletCorner::RecordFilletError` (`blend.fillet_corner_p2`) records into the
//!   caller's [`ErrorInfo`] (a scratch record when the caller has none; the
//!   dispatchers' vertex and edge calculators of parts 2, 4, 5 and 6 are called); in
//!   `TopologySplit` the executive's `GetFilletCornerOfVertex` and corner table are the
//!   caller's [`SplitCorners`] ([`NoCorners`] for a caller without an executive: a
//!   `NULL` corner is `SM_ERR_NULL_POINTER`, where upstream dereferences it).
//! - **Topology edits.** `TopologySplit`'s `pThisRail->Remove(pEndEU)`
//!   (`SmOwningTopology::Remove`) unlinks the edge use from the rail's list and clears
//!   its edge, as `blend.fillet_geom_p1`'s destructors unlink uses; `PostInsert`
//!   appends it to the new rail's list. The new fillet vertex (`new (pPseudoBrep)
//!   SmFilletVertex()`, CO-PORTED in `blend.fillet_geom_p1`) is a pseudo-B-rep vertex
//!   at the origin with an unknown type and no corner.
//! - **Tests.** The standalone runner cannot call `TopologySplit`: C++ needs a real
//!   `SmFilletExecutive` (it calls `GetFilletCornerOfVertex`). The executive part 3
//!   teardrop checkpoints exercise the split through that real executive; this
//!   file's unit tests also check its early error paths and vertex allocation.
pub(crate) use ::solidcore_blend2::blend::fillet_geom::p3::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_corner::p3::{ExecutiveErrorObject, FilletCorner};
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_intersector;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps, FilletSurfaceGenerator};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::intersect::surface_intersector::p4::PointIntersectionOptions;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::{Brep, EdgeId, EdgeuseId, Vertex, VertexId, VertexuseId};

use super::p1::{
    check_seam_on, check_seam_out, evaluate_mate, set_surface_closure, CornerLookup, FilStatus,
    FilletBrep, FilletCornerId, FilletCornerType, FilletEdgeType, FilletErrorType, FilletGeom,
    FilletGeomId, FilletGeomType, FilletSolverId, FilletVertex, FilletVertexType,
};
use super::p2::{srf_srf_intersection, SrfSrfCurves, SrfSrfOptions};
use super::p4::set_edge_curve;
use super::p6::move_tsp;

/// The solver `id` of the caller's table.
fn solver_of<'s>(
    solvers: &'s [FilletSolver],
    id: FilletSolverId,
    op: &'static str,
) -> Result<&'s FilletSolver> {
    usize::try_from(id.0)
        .ok()
        .and_then(|i| solvers.get(i))
        .ok_or_else(|| invalid(op, "fillet solver id not in the solver table"))
}

/// `SmFilletGeom(pFilletSolver, eType)` for a base [`FilletSolver`] (CO-PORTED from
/// `blend.fillet_geom_p5`, as [`FilletGeom::new`] for a constant-radius-assisted
/// solver): no rails, curves or surface, unprocessed, with copies of the solver's
/// offset surfaces (a failed copy leaves `None`, as upstream ignores its status).
///
/// # Errors
///
/// [`SolidError::Unported`] from [`FilletSolver::surface`] (a geometry set for the
/// surfaces) or from a copy.
pub fn new_solver_fillet_geom(
    k: &Kernel,
    id: FilletSolverId,
    solver: &FilletSolver,
    geom_type: FilletGeomType,
) -> Result<FilletGeom> {
    let mut geom = FilletGeom::new(k, None, geom_type)?;
    geom.solver = Some(id);
    for (slot, i) in geom.off_surfs.iter_mut().zip(0..2usize) {
        *slot = match solver.surface(i)?.map(|s| &s.surface) {
            // SmOffsetSurface::Copy(); a failed copy leaves NULL
            Some(off) => ignored(off.surface.copy(k))?.map(|surface| OffsetSurface {
                surface,
                base_id: off.base_id,
            }),
            None => None,
        };
    }
    Ok(geom)
}

/// Methods of [`FilletBrep`] that need more than its own crate has.
pub trait FilletBrepInBlend3Part2: Sized {
    fn calc_corner_vert_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
    ) -> Result<()>;
    fn corner_vert_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
        depth: usize,
    ) -> Result<()>;
    fn calc_mate_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
    ) -> Result<()>;
    fn mate_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
        depth: usize,
    ) -> Result<()>;
    fn calc_corner_edge_geom(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_corner_edge_geom_with_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()>;
    fn calc_corner_edge_geom_with_context(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        context: &mut impl super::p5::FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_corner_edge_geom_with_context_and_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        context: &mut impl super::p5::FilletEdgeContext,
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()>;
    fn calc_edge_fillet_int_fillet(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments)]
    fn calc_edge_fillet_int_fillet_with_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn calc_edge_fillet_int_fillet_with_context_and_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &impl super::p5::FilletEdgeContext,
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()>;
    fn calc_cross_sections(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &FilletSolver,
        target: &Brep,
    ) -> Result<()>;
    fn topology_split(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        new_geom_type: FilletGeomType,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        target: &Brep,
        corners: &mut dyn SplitCorners,
    ) -> Result<FilletGeomId>;
}

impl FilletBrepInBlend3Part2 for FilletBrep {
    /// `SmFilletVertex::CalcCornerVertGeom`: computes vertex `v` by its type (nothing
    /// for a processed vertex, an `SM_FV_FILLET_X_EDGEUSE` or an unhandled type).
    /// `target` is the B-rep being filleted (the vertices' classification objects and
    /// the solvers' edge uses); `solvers` resolves the geometries' solvers.
    ///
    /// # Errors
    ///
    /// Those of the type's calculator (`corners` resolves the vertex's corner for the
    /// calculators of `blend.fillet_geom_p2`, `p4` and `p5`).
    fn calc_corner_vert_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
    ) -> Result<()> {
        self.corner_vert_geom(k, v, corners, target, solvers, 0)
    }

    fn corner_vert_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
        depth: usize,
    ) -> Result<()> {
        let fv = self.fillet_vertex(v)?;
        if fv.is_processed() {
            return Ok(());
        }

        // switch on FilletVertex->m_eType
        match fv.fillet_vertex_type() {
            FilletVertexType::RailXRail => self.calc_rail_int_rail(k, v, corners, solvers, target),
            FilletVertexType::RailXEdgeuse => {
                self.calc_rail_int_edgeuse(k, v, None, corners, solvers, target)
            }
            FilletVertexType::OnVertex => self.calc_vert_on_vert(v, target),
            FilletVertexType::FilletXFillet => {
                self.calc_fillet_int_fillet(k, v, corners, solvers, target)
            }
            FilletVertexType::RailXExtendedEdgeuse => {
                self.calc_rail_int_extended_edgeuse(k, v, corners, solvers, target)
            }
            FilletVertexType::FilletX2Fillets => {
                self.calc_fillet_int_2_fillets(k, v, corners, solvers, target)
            }
            FilletVertexType::OnCrossSection => {
                self.calc_vert_on_cross_section(k, v, None, corners, solvers, target)
            }
            FilletVertexType::Setback => self.calc_set_back_vert(k, v, corners, solvers, target),
            // the fork's SM_FV_JOIN_SECTION (543d25a; WR-697)
            FilletVertexType::JoinSection => self.calc_join_section(k, v, corners, solvers, target),
            FilletVertexType::Mate => self.mate_geom(k, v, corners, target, solvers, depth),
            // SM_FV_FILLET_X_EDGEUSE and default
            _ => Ok(()),
        }
    }

    /// `SmFilletVertex::CalcMateGeom`: places mate vertex `v` on the rail opposite its
    /// main vertex (`GetMate(0)`, computed first) at the main vertex's solver point,
    /// evaluated on the target face `v` is classified to (`sm_EvaluateMate`), and
    /// marks it processed. When the main vertex cannot be computed, or has no
    /// classification object, or `v` has no rail-end vertex use on the geometry, `v`
    /// stays unprocessed (success).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without a main vertex (the caller's set-up,
    /// [`FilletSetUp::MateMainVertex`]), solver or face; `SM_ERR` when `v` is on no rail of a fillet geometry; [`SolidError::InvalidInput`] for a
    /// classification object of the wrong kind, a main vertex without a rail-end
    /// vertex use (upstream dereferences `NULL`), a solver missing from `solvers` or
    /// mates nested deeper than [`MAX_MATE_DEPTH`]; those of
    /// `FindIndexOfRailXSideEdgeuse` and [`evaluate_mate`]; [`SolidError::Unported`]
    /// from the main vertex's calculation.
    fn calc_mate_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
    ) -> Result<()> {
        self.mate_geom(k, v, corners, target, solvers, 0)
    }

    fn mate_geom(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        target: &mut Brep,
        solvers: &mut [FilletSolver],
        depth: usize,
    ) -> Result<()> {
        self.calc_mate_geom_with(
            k,
            v,
            target,
            solvers,
            depth,
            |fb, target, solvers, main| {
                fb.corner_vert_geom(k, main, corners, target, solvers, depth + 1)
            },
            |solvers, target, solver_id, side| {
                solver_of(solvers, solver_id, OP_MATE)?
                    .find_index_of_rail_x_side_edgeuse(target, side)
            },
        )
    }

    /// `SmFilletEdge::CalcCornerEdgeGeom`: computes edge `e` (made by a fillet corner)
    /// by its type (nothing for rails, precomputed, blending, cliff, split-face and
    /// unknown edges). `target` is the B-rep being filleted; `corners` resolves the
    /// edge's corner for the calculators that read it (a corner computing its own edges
    /// passes [`CornerLookup::of_corner`]: upstream asserts the edge is the corner's
    /// own, in debug builds only).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for an edge without a fillet corner; those of
    /// [`CornerLookup::corner`] and of the type's calculator.
    fn calc_corner_edge_geom(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_corner_edge_geom_with_error_info(k, e, corners, solvers, target, None)
    }

    /// [`Self::calc_corner_edge_geom`] with an optional [`ErrorInfo`] sink for
    /// `SmFilletCorner::RecordFilletError`.
    ///
    /// # Errors
    /// As [`Self::calc_corner_edge_geom`].
    fn calc_corner_edge_geom_with_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()> {
        // check state - filletEdge must have been generated by a filletCorner
        let fe = self.fillet_edge(e)?;
        let corner = fe
            .fillet_corner()
            .ok_or_else(|| broken_link(OP_CORNER_EDGE, FE_NO_CORNER))?;

        // switch on FilletEdge->m_eType to pass the call along
        match fe.fillet_edge_type() {
            FilletEdgeType::CrossSection => {
                self.calc_cross_section(k, e, Some(corner), corners, solvers, target)
            }
            FilletEdgeType::FilletXFillet => self.calc_edge_fillet_int_fillet_with_error_info(
                k,
                e,
                Some(corner),
                corners,
                solvers,
                target,
                error_info,
            ),
            FilletEdgeType::FilletXSideFace => self.calc_fillet_int_side_face_with_error_info(
                k,
                e,
                Some(corner),
                corners,
                solvers,
                target,
                error_info,
            ),
            FilletEdgeType::RailRailInterpolation => {
                self.calc_rail_rail_interpolation(k, e, Some(corner), corners, solvers, target)
            }
            FilletEdgeType::OnEdge => {
                // the fork's 63c7962: the edge along a side edge continued across seams'
                // vertices
                let c = corners.corner(corner)?;
                let (vertex, tol, roll_over) =
                    (c.filleted_vertex(), c.tangency_tol_radians, c.roll_over);
                self.calc_edge_on_edge_at_corner(k, e, target, vertex, tol, roll_over)
            }
            FilletEdgeType::OnExtendEdge => {
                self.calc_edge_on_extended_edge(k, e, Some(corner), corners, target)
            }
            FilletEdgeType::FilletEnd => {
                let c = corners.corner(corner)?;
                self.calc_fillet_end(k, e, target, Some(c), solvers)
            }
            FilletEdgeType::SetbackRail | FilletEdgeType::RailExtension => {
                let c = corners.corner(corner)?;
                self.calc_set_back_rail(k, e, target, Some(c), solvers)
            }
            // SM_FE_RAIL, SM_FE_PRECOMPUTED, SM_FE_BLENDING_RAIL, SM_FE_CLIFF_RAIL,
            // SM_FE_SPLIT_FACE, SM_FE_UNKNOWN
            _ => Ok(()),
        }
    }

    /// Dispatch an actual corner edge using retained solver/surface context.
    /// Concrete operations not yet connected to this context remain explicit.
    ///
    /// # Errors
    /// Actual corner/context resolution or selected calculator failures.
    fn calc_corner_edge_geom_with_context(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        context: &mut impl super::p5::FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_corner_edge_geom_with_context_and_error_info(k, e, corners, context, target, None)
    }

    /// [`Self::calc_corner_edge_geom_with_context`] with an optional [`ErrorInfo`] sink
    /// for `SmFilletCorner::RecordFilletError` (the live executive's error record).
    ///
    /// # Errors
    /// As [`Self::calc_corner_edge_geom_with_context`].
    fn calc_corner_edge_geom_with_context_and_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corners: CornerLookup<'_>,
        context: &mut impl super::p5::FilletEdgeContext,
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()> {
        let edge = self.fillet_edge(e)?;
        let corner = edge
            .fillet_corner()
            .ok_or_else(|| broken_link(OP_CORNER_EDGE, FE_NO_CORNER))?;
        match edge.fillet_edge_type() {
            FilletEdgeType::CrossSection => self.calc_cross_section_with_lookup_live(
                k,
                e,
                Some(corner),
                corners,
                &|id| context.solver(id),
                target,
            ),
            FilletEdgeType::FilletXSideFace => self
                .calc_fillet_int_side_face_with_context_and_error_info(
                    k,
                    e,
                    Some(corner),
                    corners,
                    context,
                    target,
                    error_info,
                ),
            FilletEdgeType::FilletXFillet => self
                .calc_edge_fillet_int_fillet_with_context_and_error_info(
                    k,
                    e,
                    Some(corner),
                    corners,
                    context,
                    target,
                    error_info,
                ),
            FilletEdgeType::OnEdge => {
                // the fork's 63c7962: the edge along a side edge continued across seams'
                // vertices
                let c = corners.corner(corner)?;
                let (vertex, tol, roll_over) =
                    (c.filleted_vertex(), c.tangency_tol_radians, c.roll_over);
                self.calc_edge_on_edge_at_corner(k, e, target, vertex, tol, roll_over)
            }
            FilletEdgeType::RailRailInterpolation => self
                .calc_rail_rail_interpolation_with_context(
                    k,
                    e,
                    Some(corner),
                    corners,
                    &mut *context,
                    target,
                ),
            FilletEdgeType::OnExtendEdge => self.calc_edge_on_extended_edge_with_context(
                k,
                e,
                Some(corner),
                corners,
                context,
                target,
            ),
            FilletEdgeType::FilletEnd => {
                let c = corners.corner(corner)?;
                self.calc_fillet_end_with_lookup(k, e, target, Some(c), &|id| context.solver(id))
            }
            FilletEdgeType::SetbackRail | FilletEdgeType::RailExtension => {
                let c = corners.corner(corner)?;
                self.calc_set_back_rail_with_lookup(k, e, target, Some(c), &|id| context.solver(id))
            }
            _ => Ok(()),
        }
    }

    /// `SmFilletEdge::CalcFilletIntFillet(crContext, pCorner)`: the edge where two
    /// fillet surfaces meet. Adds the edge's uses to their geometries' side edge uses;
    /// with both end vertices processed, trims the edge's 3D curve and both UV trim
    /// curves to the parameters of the end points dropped onto the 3D curve; when the
    /// curve is not computed yet, the surface/surface intersection of the two fillet
    /// surfaces through the end points makes it and its UV curves instead (`SetCurve`,
    /// `SetUVCurve`). `corner` is the fillet corner that made the edge (upstream asserts
    /// it is the edge's own, in debug builds only).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a use without fillet geometry, a geometry without
    /// fillet surface, a missing primary edge use, mate, vertex or solver, or (without a
    /// 3D curve) an edge without fillet corner (upstream reads its context); `SM_ERR`
    /// when neither end vertex is processed, or (status
    /// `SM_FE_END_PNT_DROP_FAILURE`) when an end point does not drop onto the curve;
    /// [`SolidError::InvalidInput`] for a solver missing from `solvers`; those of
    /// `DropPoint` and `Trim` (a missing UV trim curve is `SM_ERR_NULL_POINTER`) and of
    /// the intersection; [`SolidError::Unported`] for an unprocessed end vertex or from
    /// the intersection.
    fn calc_edge_fillet_int_fillet(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_edge_fillet_int_fillet_with_error_info(
            k, e, corner, corners, solvers, target, None,
        )
    }

    /// [`Self::calc_edge_fillet_int_fillet`] with an optional [`ErrorInfo`] sink for
    /// `SmFilletCorner::RecordFilletError`.
    ///
    /// # Errors
    /// As [`Self::calc_edge_fillet_int_fillet`].
    #[allow(clippy::too_many_arguments)]
    fn calc_edge_fillet_int_fillet_with_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()> {
        self.calc_edge_fillet_int_fillet_with_context_and_error_info(
            k,
            e,
            corner,
            corners,
            &super::p5::IndexedEdgeContext {
                solvers,
                corners,
                op: OP_FIF,
            },
            target,
            error_info,
        )
    }

    /// [`Self::calc_edge_fillet_int_fillet_with_error_info`] resolving the
    /// geometries' solvers through `context` (a live executive's retained solvers).
    ///
    /// # Errors
    /// As [`Self::calc_edge_fillet_int_fillet`], with `context`'s resolution failures.
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream routine
    fn calc_edge_fillet_int_fillet_with_context_and_error_info(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &impl super::p5::FilletEdgeContext,
        target: &mut Brep,
        error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    ) -> Result<()> {
        // locals: get filletSurface FilletGeoms
        let prim_eu = primary_edgeuse(self.brep(), e)?
            .ok_or_else(|| broken_link(OP_FIF, FE_NO_PRIMARY_EU))?;
        let mate_eu =
            eu1::mate(self.brep(), prim_eu)?.ok_or_else(|| broken_link(OP_FIF, EU_NO_MATE))?;
        let fillet_geom1 = self.fillet_edgeuse(prim_eu)?.fillet_geom();
        let fillet_geom2 = self.fillet_edgeuse(mate_eu)?.fillet_geom();
        let fillet_geom1 = fillet_geom1.ok_or_else(|| broken_link(OP_FIF, EU_NO_GEOM))?;
        let fillet_geom2 = fillet_geom2.ok_or_else(|| broken_link(OP_FIF, EU_NO_GEOM))?;

        // add this FilletEdge->Edgeuses to FilletGeoms Side Edgeuse lists
        self.geom_mut(fillet_geom1)?
            .add_side_fillet_edgeuse(prim_eu);
        self.geom_mut(fillet_geom2)?
            .add_side_fillet_edgeuse(mate_eu);

        // get FilletEdge->Vertices
        let start_fv =
            edge::vertex(self.brep(), e)?.ok_or_else(|| broken_link(OP_FIF, FE_NO_VERTEX))?;
        let end_fv = edge::other_vertex(self.brep(), e, Some(start_fv))?
            .ok_or_else(|| broken_link(OP_FIF, FE_NO_VERTEX))?;
        let start_processed = self.fillet_vertex(start_fv)?.is_processed();
        let end_processed = self.fillet_vertex(end_fv)?.is_processed();

        // check state - at least one FilletEdge->Vertex is processed
        if !start_processed && !end_processed {
            return Err(SolidError::blend(
                OP_FIF,
                BlendFailure::FilletXFilletEndsUnplaced {
                    start: self.fillet_vertex(start_fv)?.status(),
                    end: self.fillet_vertex(end_fv)?.status(),
                },
            ));
        }

        // when either vertex is not processed pass the call to
        // SmFilletVertex::CalcFilletIntFillet
        if !start_processed {
            return self.calc_fillet_int_fillet_with_context(k, start_fv, corners, context, target);
        }
        if !end_processed {
            return self.calc_fillet_int_fillet_with_context(k, end_fv, corners, context, target);
        }

        // get intersecting filletSurfaces and FilletSolvers
        let g1 = self.geom(fillet_geom1)?;
        let g2 = self.geom(fillet_geom2)?;
        let fil_solver1 = context.solver(
            g1.fillet_solver()
                .ok_or_else(|| broken_link(OP_FIF, GEOM_NO_SOLVER))?,
        )?;
        let fil_solver2 = context.solver(
            g2.fillet_solver()
                .ok_or_else(|| broken_link(OP_FIF, GEOM_NO_SOLVER))?,
        )?;
        let fillet_surface1 = g1
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_FIF, GEOM_NO_SURFACE))?;
        let fillet_surface2 = g2
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_FIF, GEOM_NO_SURFACE))?;

        // pick appoxTol and angTol as tightest filletSolver tolerances
        let approx_tol = smos_min(fil_solver1.approx_tol_3d, fil_solver2.approx_tol_3d);
        let ang_tol = smos_min(fil_solver1.ang_tol_rad, fil_solver2.ang_tol_rad);

        // SM_CAST_PTR(SmBSplineCurve, GetCurve()): NULL for a kind not derived from it
        let has_3d_curve = self
            .brep()
            .edge(e)?
            .curve
            .as_ref()
            .is_some_and(is_b_spline_kind);

        // when 3D curve has not yet been calculated
        if !has_3d_curve {
            // Use 2-pts intersector - which can try the global surf/surf intersector as a
            // last resort
            let start_pnt = self.vertex_point(start_fv)?;
            let end_pnt = self.vertex_point(end_fv)?;
            let mut dir = end_pnt - start_pnt;
            // m_cpCorner->GetContext(): the edge's own corner is dereferenced
            self.fillet_edge(e)?
                .fillet_corner()
                .ok_or_else(|| broken_link(OP_FIF, FE_NO_CORNER))?;
            // &sDir is both the start and the end direction: the two-point intersection
            // unitises it in place before it reads the end direction
            let end_dir = dir.unitize_or_z();
            let xsect = srf_srf_intersection(
                k,
                Some(start_pnt),
                Some(end_pnt),
                Some(&mut dir),
                Some(end_dir),
                fillet_surface1,
                fillet_surface2,
                approx_tol,
                ang_tol,
                SrfSrfOptions {
                    skip_two_pnts_intersection: false,
                    ref_point: None,
                    closed_by_start_direction: false,
                    heading_side_only: false,
                },
            );
            let xsect = match xsect {
                Err(err)
                    if matches!(
                        err.blend_failure(),
                        Some(BlendFailure::SrfSrfNoCurveThroughEnds { .. })
                    ) =>
                {
                    let surfaces = [fillet_surface1, fillet_surface2];
                    self.line_on_both_fillets(k, [start_fv, end_fv], surfaces, approx_tol)?
                        .ok_or(err)
                }
                traced => traced,
            };
            let (curve_3d, uv_curve1, uv_curve2) = match xsect {
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Ok(SrfSrfCurves {
                    curve_3d: Some(c),
                    uv_curve1,
                    uv_curve2,
                }) => (c, uv_curve1, uv_curve2),
                other => {
                    // error: sm_SrfSrfIntersection() failed or failed to produce a p3DCurve
                    self.fillet_edge_mut(e)?
                        .set_status(FilStatus::SurfIntFailure);
                    let c = corners
                        .corner(corner.ok_or_else(|| broken_link(OP_FIF, CORNER_NOT_PASSED))?)?;
                    let location = c
                        .filleted_vertex()
                        .and_then(|v| target.vertex(v).ok().map(|rec| rec.point))
                        .or_else(|| Some(start_pnt + (end_pnt - start_pnt) * 0.5));
                    record_fillet_error(
                        c,
                        error_info,
                        fillet_geom1,
                        fillet_geom2,
                        start_fv,
                        end_fv,
                        location,
                    );
                    // the intersection's error is kept as the cause; an intersection that
                    // found no curve is the empty search
                    return Err(match other {
                        Err(cause) => Failure::new(
                            OP_FIF,
                            BlendFailure::Defect {
                                why: FILLETS_INTERSECTION_FAILED,
                            },
                        )
                        .caused_by(cause)
                        .into_error(),
                        Ok(_) => SolidError::blend(
                            OP_FIF,
                            BlendFailure::FilletsMeetInNoCurve {
                                tolerance: approx_tol,
                            },
                        ),
                    });
                }
            };

            // set SmFilletEdge Curve and UVTrimCurves (SetCurve deletes the current UV
            // trim curves; SetOwner has no Rust counterpart)
            set_edge_curve(self.brep_mut(), e, Some(curve_3d))?;
            self.set_edgeuse_uv_curve(prim_eu, uv_curve1, true, true)?;
            self.set_edgeuse_uv_curve(mate_eu, uv_curve2, true, true)?;
            return Ok(());
        }

        // Trim the intersection curve by Start and End FilletPoint
        let start_pnt = self.vertex_point(start_fv)?;
        let end_pnt = self.vertex_point(end_fv)?;
        let curve_3d = self
            .brep()
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_FIF, FE_CURVE_GONE))?;
        let mut trim_ivl = curve_3d.natural_interval();

        // drop StartFV->Point to 3DCurve
        let drop1 = curve_3d.drop_point(
            k,
            &trim_ivl,
            start_pnt,
            None,
            approx_tol * 10.0,
            None,
            SolverOperation::Minimize,
        );
        let param1 = match drop1 {
            Ok(d) if d.success => d.parameter,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            other => {
                // error: DropPoint to Curve from StartFV failed
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(end_drop_failed(other, false, approx_tol * 10.0));
            }
        };

        // drop EndFV->Point to 3DCurve
        let drop2 = self
            .brep()
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| broken_link(OP_FIF, FE_CURVE_GONE))?
            .drop_point(
                k,
                &trim_ivl,
                end_pnt,
                None,
                approx_tol * 10.0,
                None,
                SolverOperation::Minimize,
            );
        let param2 = match drop2 {
            Ok(d) if d.success => d.parameter,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            other => {
                // error: DropPoint to Curve from EndFV failed
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(end_drop_failed(other, true, approx_tol * 10.0));
            }
        };

        // trim 3DCurve and UVTrimCurves to dropPoint parameter values
        // (SetMinMax's status is ignored: an inverted pair leaves the interval); fork
        // 9b7cd48 passes this on (SER)
        trim_ivl.set_min_max(param1, param2)?;
        // each Trim reads SmTol::GetZoneTol3d of the curve's holding edge (the 3D curve's
        // owner is this edge, set by every producer with SetOwner; a UV trim curve's is
        // its edge use, whose owner is the edge)
        let edge_tol = super::p5::held_curve_zone_tol_3d(k, self.brep(), Some(e))?;
        let prim_edge = self.brep().edgeuse(prim_eu)?.edge;
        let prim_tol = super::p5::held_curve_zone_tol_3d(k, self.brep(), prim_edge)?;
        let mate_edge = self.brep().edgeuse(mate_eu)?.edge;
        let mate_tol = super::p5::held_curve_zone_tol_3d(k, self.brep(), mate_edge)?;
        let brep = self.brep_mut();
        brep.edge_mut(e)?
            .curve
            .as_mut()
            .ok_or_else(|| broken_link(OP_FIF, FE_CURVE_GONE))?
            .trim_with_zone_tol(k, &mut trim_ivl, TrimMode::Notify, edge_tol)?;
        brep.edgeuse_mut(prim_eu)?
            .uv_trim_curve
            .as_mut()
            .ok_or_else(|| broken_link(OP_FIF, EU_NO_UV_CURVE))?
            .trim_with_zone_tol(k, &mut trim_ivl, TrimMode::Notify, prim_tol)?;
        brep.edgeuse_mut(mate_eu)?
            .uv_trim_curve
            .as_mut()
            .ok_or_else(|| broken_link(OP_FIF, EU_NO_UV_CURVE))?
            .trim_with_zone_tol(k, &mut trim_ivl, TrimMode::Notify, mate_tol)?;
        Ok(())
    }

    /// The tail of `SmFilletGeom::ReCalcFilletGeom`: each cross-section edge of geometry
    /// `g` (`CalcCrossSection(crContext)`, no corner) on its surface, `solver` its
    /// geometry's solver. Also run (#2406) for a piece of a rollover that keeps its round
    /// and is not traced again.
    ///
    /// # Errors
    ///
    /// Those of [`FilletBrep::calc_cross_section_with_lookup`]; `SM_ERR_NULL_POINTER` for
    /// a geometry without solver.
    fn calc_cross_sections(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solver: &FilletSolver,
        target: &Brep,
    ) -> Result<()> {
        let mut edges = Vec::new();
        self.geom(g)?.fillet_edges(&mut edges);
        for e in edges {
            if self.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::CrossSection {
                // CalcCrossSection(crContext): no corner. It reads the solvers of the
                // edge's geometries: this geometry's is `solver`.
                let own = self
                    .geom(g)?
                    .fillet_solver()
                    .ok_or_else(|| broken_link(OP_RECALC, GEOM_NO_SOLVER))?;
                let own_solver: &FilletSolver = solver;
                let resolve = |id: FilletSolverId| -> Result<&FilletSolver> {
                    if id == own {
                        return Ok(own_solver);
                    }
                    // A port invariant, not a missing port: no geometry's m_vEdges holds a
                    // cross-section edge whose mate use has another solver's geometry
                    // (CreateEndCurve gives the primary use none; TopologySplit leaves the
                    // mate without one), so upstream's CalcCrossSection never reads a
                    // neighbouring geometry's solver here; see
                    // finding `blend.fillet_geom_p3--calc-cross-section-neighbour-unreachable`
                    Err(SolidError::port_invariant(
                        OP_RECALC,
                        "a cross-section edge never needs another geometry's solver here",
                    ))
                };
                self.calc_cross_section_with_lookup(
                    k,
                    e,
                    None,
                    CornerLookup::default(),
                    &resolve,
                    target,
                )?;
            }
        }
        Ok(())
    }

    /// `SmFilletGeom::TopologySplit(rpNewFilletGeom, eNewGeomType)`: splits geometry
    /// `g` in two. Both rails (their last pieces after a roll-over) get a new vertex
    /// before their end: the end edge use moves to a new rail of a new geometry of
    /// type `new_geom_type`, the two new vertices (rail end and mate) are joined by a
    /// cross-section edge between the geometries and given to the fillet corner at the
    /// split's end, and the side edge uses of that corner move to the new geometry.
    /// `solver` is `g`'s solver (`solver_id` its id); `target` holds its edge. Returns
    /// the new geometry (`rpNewFilletGeom`), added to this pseudo B-rep.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when a rail has no rail-end vertex use at its end or the
    /// solver's edge has no vertex; [`SolidError::InvalidInput`] where upstream
    /// dereferences `NULL` (no solver executive, rail or vertex); those of the
    /// topology queries, of [`FilletBrep::make_rail_edgeuse_on`] (its corner,
    /// [`SolidError::Unported`] at `blend.fillet_corner_p1`) and
    /// [`FilletBrep::make_fillet_edge`]; [`SolidError::Unported`] for the corner calls
    /// after them.
    fn topology_split(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        new_geom_type: FilletGeomType,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        target: &Brep,
        corners: &mut dyn SplitCorners,
    ) -> Result<FilletGeomId> {
        // 1. initialize output value - a new SmFilletGeom (the 2nd child geom)
        // GetFilletExecutive()->GetPseudoBrep() is this pseudo B-rep (checked first, so
        // the error path leaves no orphan geometry; upstream dereferences NULL here)
        if solver.executive.is_none() {
            return Err(invalid(OP_SPLIT, "solver without fillet executive"));
        }
        let new_fillet_geom =
            self.add_geom(new_solver_fillet_geom(k, solver_id, solver, new_geom_type)?);

        let geom_type = self.geom(g)?.fillet_geom_type();
        let mut new_vert = [None; 2];

        // 2. for both rail Edges - split the railEdge topology
        for this_rail_idx in 0..2usize {
            let geom = self.geom(g)?;
            let mut this_rail = geom.rail(this_rail_idx);
            // when a railcurve has been split into pieces due to rollover get the last piece
            if this_rail_idx == 0 && !geom.other_rails1.is_empty() {
                this_rail = geom.other_rails1.last().copied();
            } else if this_rail_idx == 1 && !geom.other_rails2.is_empty() {
                this_rail = geom.other_rails2.last().copied();
            }
            let this_rail =
                this_rail.ok_or_else(|| invalid(OP_SPLIT, "fillet geometry without rail"))?;

            // get pThisRail's vertices
            let start_vert = edge::vertex(self.brep(), this_rail)?;
            let end_vert = edge::other_vertex(self.brep(), this_rail, start_vert)?
                .ok_or_else(|| invalid(OP_SPLIT, "rail without end vertex"))?;

            // the SmFilletVertexuse and FilletEdgeuse attached to the end of this rail
            let mut end_vu = self
                .vu_at_rail_end(end_vert, Some(g), None, Some(this_rail))?
                .ok_or_else(|| broken_link(OP_SPLIT, RAIL_END_NO_VU))?;
            let mut end_eu = eu1::vertexuse_edgeuse(self.brep(), end_vu)?
                .ok_or_else(|| invalid(OP_SPLIT, "vertex use without edge use"))?;
            // Its orientation will normally be OPPOSITE.
            if eu1::orientation(self.brep(), end_eu)? != OrientType::Opposite {
                // Typically, this might happen for closed rails.
                end_vu = self
                    .vu_at_rail_end(end_vert, Some(g), Some(end_vu), None)?
                    .ok_or_else(|| broken_link(OP_SPLIT, RAIL_END_NO_OTHER_VU))?;
                end_eu = eu1::vertexuse_edgeuse(self.brep(), end_vu)?
                    .ok_or_else(|| invalid(OP_SPLIT, "vertex use without edge use"))?;
            }

            // 2b. create a new SmFilletVertex
            // Placement new supplies the context, not B-rep list ownership.
            // SmFilletVertex() calls SmVertex(), whose tolerance starts at zero.
            let v = self
                .brep_mut()
                .add_unlinked_vertex_record(Vertex::default())?;
            self.insert_fillet_vertex(v, FilletVertex::new(k, None));
            if let Some(slot) = new_vert.get_mut(this_rail_idx) {
                *slot = Some(v);
            }

            // 2c. remove the end EU from the rail edge (SmOwningTopology::Remove)
            self.brep_mut()
                .edge_mut(this_rail)?
                .edgeuses
                .retain(|&x| x != end_eu);
            self.brep_mut().edgeuse_mut(end_eu)?.edge = None;

            // hold the old Edgeuse's UVTrimCurve
            let uv_curve = self.brep_mut().edgeuse_mut(end_eu)?.uv_trim_curve.take();

            // connect pNewVert to pThisRail with new topology
            let new_edgeuse = self.make_rail_edgeuse_on(
                g,
                this_rail_idx,
                Some(v),
                OrientType::Opposite,
                Some(this_rail),
                corners.lookup(),
                solver,
                target,
            )?;

            // move the old edgeuse's UVTrimcurve onto the new UVTrimcurve
            self.set_edgeuse_uv_curve(new_edgeuse, uv_curve, true, true)?;

            // Create new edgeuse and new edge in rpNewFilletGeom.
            let new_edgeuse = self.make_rail_edgeuse_on(
                new_fillet_geom,
                this_rail_idx,
                Some(v),
                OrientType::Same,
                None,
                corners.lookup(),
                solver,
                target,
            )?;

            // Grab the newly created other Rail
            let new_rail = eu1::edge(self.brep(), new_edgeuse)?
                .ok_or_else(|| invalid(OP_SPLIT, "new rail edge use without edge"))?;

            // Insert pThisRail's removed edgeuse to new rail (SmOwningTopology::PostInsert)
            self.brep_mut().edge_mut(new_rail)?.edgeuses.push(end_eu);
            self.brep_mut().edgeuse_mut(end_eu)?.edge = Some(new_rail);
            self.set_edgeuse_fillet_geom(end_eu, Some(new_fillet_geom))?;
            self.geom_mut(g)?.ref_eus.retain(|&x| x != end_eu);

            let orig_face = self.fillet_edge(this_rail)?.original_face();
            let fe = self.fillet_edge_mut(new_rail)?;
            fe.set_fillet_edge_type(FilletEdgeType::Rail);
            fe.set_original_face(orig_face);
            self.geom_mut(new_fillet_geom)?
                .set_rail(this_rail_idx, Some(new_rail));
        } // end iter both rail edges

        let [Some(new_vert0), Some(new_vert1)] = new_vert else {
            return Err(invalid(OP, "rail split without new vertex"));
        };

        // 3. connect the rail splitting vertices with a new FilletEdge and as Mates
        self.fillet_vertex_mut(new_vert0)?
            .set_fillet_vertex_type(FilletVertexType::RailEnd);
        self.fillet_vertex_mut(new_vert1)?
            .set_fillet_vertex_type(FilletVertexType::Mate);

        // build a FilletEdge between pNewVert[0] and pNewVert[1]
        // cpCorner defaults to NULL
        let divide_edge = self.make_fillet_edge(Some(new_vert0), Some(new_vert1), None)?;
        self.fillet_edge_mut(divide_edge)?
            .set_fillet_edge_type(FilletEdgeType::CrossSection);
        let prim_eu = primary_edgeuse(self.brep(), divide_edge)?
            .ok_or_else(|| invalid(OP_SPLIT, "edge without primary edge use"))?;
        let mate_eu = eu1::mate(self.brep(), prim_eu)?
            .ok_or_else(|| invalid(OP_SPLIT, "edge use without mate"))?;

        let mut owning_fg = g;
        let mut fg2 = new_fillet_geom;
        if geom_type == FilletGeomType::Blends || geom_type == FilletGeomType::TangentRollover {
            owning_fg = new_fillet_geom;
            fg2 = g;
        }
        self.set_edgeuse_fillet_geom(prim_eu, Some(owning_fg))?;
        // Primary edgeuse will be attached to the previous geom
        self.geom_mut(owning_fg)?.edges.push(divide_edge);
        // Mate edgeuse will always be attached to the new geom
        self.geom_mut(fg2)?.add_side_fillet_edgeuse(mate_eu);

        // Attach new FV's to the FilletCorner at the start or end
        let mut which_end = 1;
        if geom_type == FilletGeomType::Blends || geom_type == FilletGeomType::TangentRollover {
            which_end = 0;
        }
        let end_vtx = solver
            .vertex(target, which_end)?
            .ok_or_else(|| broken_link(OP_SPLIT, SOLVER_EDGE_NO_VERTEX))?;
        let mut fillet_corner = corners.corner_of_vertex(end_vtx);

        // Stick them into that corner (upstream dereferences a NULL corner).
        let corner = fillet_corner.ok_or_else(|| broken_link(OP_SPLIT, VERTEX_NO_CORNER))?;
        corners.corner_mut(corner)?.add_fillet_vertex(new_vert0);
        corners.corner_mut(corner)?.add_fillet_vertex(new_vert1);
        self.fillet_vertex_mut(new_vert0)?
            .set_fillet_corner(fillet_corner);
        self.fillet_vertex_mut(new_vert1)?
            .set_fillet_corner(fillet_corner);

        // the corner at the end vertex of the solver's edge
        if which_end != 1 {
            let end_vtx = solver
                .vertex(target, 1)?
                .ok_or_else(|| broken_link(OP_SPLIT, SOLVER_EDGE_NO_VERTEX))?;
            fillet_corner = corners.corner_of_vertex(end_vtx);
        }
        // pFilletCorner->GetCornerType() (upstream dereferences a NULL corner)
        let corner_type = corners
            .corner_type(fillet_corner.ok_or_else(|| broken_link(OP_SPLIT, VERTEX_NO_CORNER))?)?;
        let meets_itself = corner_type == FilletCornerType::NByTwo
            && corners.meets_itself(
                fillet_corner.ok_or_else(|| broken_link(OP_SPLIT, VERTEX_NO_CORNER))?,
            )?;

        // move the side edgeuses associated to the original geom to the new geom
        let ref_eus = self.geom(g)?.ref_eus.clone();
        for (j, &eu) in ref_eus.iter().enumerate().rev() {
            if self.fillet_edgeuse(eu)?.fillet_geom().is_none() {
                return Err(broken_link(OP_SPLIT, REF_EU_NO_GEOM));
            }
            // no work - no Edge or Edge not connected to filletCorner
            let Some(e) = eu1::edge(self.brep(), eu)? else {
                continue;
            };
            if self.fillet_edge(e)?.fillet_corner() != fillet_corner {
                continue;
            }
            // `SM_FCR_N_x_1_CLOSED`: one closed blend meeting itself, now the blend corner's
            // closed Join (the fork's `IsClosedJoin()`, 543d25a; WR-697) or closed Turn (#2349)
            if meets_itself && Some(eu) == primary_edgeuse(self.brep(), e)? {
                continue;
            }

            // set this Edgeuse's FilletGeom pointer
            self.set_edgeuse_fillet_geom(eu, Some(new_fillet_geom))?;
            // delete the Edgeuse's UVTrimCurve
            self.set_edgeuse_uv_curve(eu, None, true, true)?;
            // delete the Edgeuse->Mate's UVTrimCurve
            let mate = eu1::mate(self.brep(), eu)?
                .ok_or_else(|| invalid(OP_SPLIT, "edge use without mate"))?;
            self.brep_mut().edgeuse_mut(mate)?.uv_trim_curve = None;
            // remove the Edgeuse from the FilletGeom Edgeuse lists
            let geom = self.geom_mut(g)?;
            if j < geom.ref_eus.len() {
                geom.ref_eus.remove(j);
            }
            if let Some(i) = geom.side_eus.iter().position(|&x| x == eu) {
                geom.side_eus.remove(i);
            }
        }
        Ok(new_fillet_geom)
    }
}

/// The executive's corner members `SmFilletGeom::TopologySplit` reaches (through its
/// fillet solver's executive): `GetFilletCornerOfVertex`, the corner table
/// (`m_vFilletCorners`) and the corners it changes (`AddFilletVertex`).
pub trait SplitCorners {
    /// `GetFilletCornerOfVertex(vertex)`: the corner of a target vertex (`None`:
    /// `NULL`).
    fn corner_of_vertex(&self, vertex: VertexId) -> Option<FilletCornerId>;
    /// The corner table as the pseudo-B-rep calculators read it.
    fn lookup(&self) -> CornerLookup<'_>;
    /// Corner `id`, to change.
    ///
    /// # Errors
    /// [`CornerLookup::corner`]'s for an id not in the table.
    fn corner_mut(&mut self, id: FilletCornerId) -> Result<&mut FilletCorner>;
    /// `pCorner->GetCornerType()`.
    ///
    /// # Errors
    /// [`CornerLookup::corner`]'s for an id not in the table.
    fn corner_type(&self, id: FilletCornerId) -> Result<FilletCornerType> {
        Ok(self.lookup().corner(id)?.corner_type())
    }
    /// Whether the corner is one closed blend meeting itself
    /// ([`FilletCorner::meets_itself`]: the fork's `IsClosedJoin()`, 543d25a, WR-697; or a
    /// closed Turn, #2349).
    ///
    /// # Errors
    /// [`CornerLookup::corner`]'s for an id not in the table.
    fn meets_itself(&self, id: FilletCornerId) -> Result<bool> {
        Ok(self.lookup().corner(id)?.meets_itself())
    }
}

/// A caller without an executive (a standalone entry point): no vertex has a corner
/// and the corner table is empty.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoCorners;

impl SplitCorners for NoCorners {
    fn corner_of_vertex(&self, _vertex: VertexId) -> Option<FilletCornerId> {
        None
    }
    fn lookup(&self) -> CornerLookup<'_> {
        CornerLookup::default()
    }
    fn corner_mut(&mut self, _id: FilletCornerId) -> Result<&mut FilletCorner> {
        Err(broken_link(OP_SPLIT, NO_CORNER_TABLE))
    }
}

/// `pCorner->RecordFilletError(SM_FILERR_BAD_INT, pFilletSurface1, pFilletSurface2,
/// pStartFV, pEndFV, ..)` (unit `blend.fillet_corner_p2`) into the executive's
/// [`ErrorInfo`].
pub fn record_fillet_error(
    corner: &FilletCorner,
    error_info: Option<&mut ErrorInfo<ExecutiveErrorObject>>,
    fillet_geom1: FilletGeomId,
    fillet_geom2: FilletGeomId,
    start_fv: VertexId,
    end_fv: VertexId,
    location: Option<Point3>,
) {
    // m_pExecutive->NoteFilletError: a caller without an executive record (a
    // standalone entry point) notes into a scratch record it does not keep.
    let mut scratch = ErrorInfo::default();
    let error_info = match error_info {
        Some(error_info) => error_info,
        None => &mut scratch,
    };
    let finite = location.filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
    let comment = match finite {
        Some(p) => format!(
            "SmFilletEdge::CalcFilletIntFillet(): failure to calculate intersection of two fillet surfaces at ({:.3}, {:.3}, {:.3})",
            p.x, p.y, p.z
        ),
        None => "SmFilletEdge::CalcFilletIntFillet(): failure to calculate intersection of two fillet surfaces".to_owned(),
    };
    corner.record_fillet_error_in(
        error_info,
        FilletErrorType::BadInt,
        corner
            .filleted_vertex()
            .map(ExecutiveErrorObject::TargetVertex),
        [
            Some(ExecutiveErrorObject::FilletGeomSurface(fillet_geom1)),
            Some(ExecutiveErrorObject::FilletGeomSurface(fillet_geom2)),
        ],
        [
            Some(ExecutiveErrorObject::FilletVertex(start_fv)),
            Some(ExecutiveErrorObject::FilletVertex(end_fv)),
        ],
        Some(&comment),
    );
    if finite.is_some() {
        error_info.location = finite;
    }
}
