// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Fillet geometry, part 4: the UV trim curve of a fillet edge between two fillet
//! vertices on a surface (`sm_CreateUVCurve`), the fillet-surface intersection vertex
//! calculators (`sm_CalcNx2VertFilletXFillet`, `CalcFilletInt2Fillets`,
//! `CalcRailIntExtendedEdgeuse`), the rail index of a fillet vertex, the face of a
//! fillet geometry in the fillet B-rep (`MakeFaceBrep`), the insertion of the rails and
//! side curves into the target B-rep (`InsertIntersectionTopology`) and the blending
//! geometry (`CalcBlendingGeom`).
//!
//! Upstream: `source/SMLib/src/SmFilletGeom.cpp`, `source/SMLib/inc/SmFilletGeom.h`.
//!
//! | Rust                                              | Upstream                                     |
//! |---------------------------------------------------|----------------------------------------------|
//! | [`create_uv_curve`], [`UvCurves`]                 | `sm_CreateUVCurve`                           |
//! | [`FilletBrep::calc_nx2_vert_fillet_x_fillet`]     | `sm_CalcNx2VertFilletXFillet`                |
//! | [`FilletBrep::calc_fillet_int_2_fillets`], [`FilletBrep::calc_fillet_int_2_fillets_with_context`] | `SmFilletVertex::CalcFilletInt2Fillets` |
//! | [`FilletBrep::calc_rail_int_extended_edgeuse`]    | `SmFilletVertex::CalcRailIntExtendedEdgeuse` |
//! | [`FilletBrep::make_face_brep`]                    | `SmFilletGeom::MakeFaceBrep`                 |
//! | [`FilletBrep::rail_index_of_vertex`]              | `SmFilletGeom::GetRailIndexOfVertex`         |
//! | [`FilletBrep::insert_intersection_topology_with_context`] | `SmFilletGeom::InsertIntersectionTopology` |
//! | [`FilletBrep::calc_blending_geom`]                | `SmFilletGeom::CalcBlendingGeom`             |
//! | `degenerate_side_at` (private)                    | none (solidcore #2403)                       |
//!
//! Deviations:
//! - **Degenerate sides (solidcore #2403, #3637).** An end on a surface's collapsed
//!   side (`degenerate_side_at`) takes the other end's free parameter. The global
//!   solve can report one or two arbitrary names on that side. The trim follows
//!   the iso-curve through the other end in either case, as for more than two hits.
//! - **Object model.** As in `blend.fillet_geom_p1`, a fillet vertex, edge or geometry
//!   is an id of the [`FilletBrep`] (`self`). `GetFilletSolver()` is an opaque
//!   [`FilletSolverId`] resolved in the caller's `solvers` table (index `id.0`); an id
//!   not in the table is [`SolidError::InvalidInput`], a geometry without a solver
//!   `SM_ERR_NULL_POINTER` (upstream dereferences `NULL`). The target B-rep the
//!   classifications, original faces and solver edge uses refer to is `target`; the
//!   fillet B-rep `MakeFaceBrep` builds into (`SmFilletExecutive::m_pFilletBrep`) is
//!   `brep`. The `SmContext` of a corner or solver is the [`Kernel`]; a corner that
//!   upstream dereferences only for its context must still be present (`NULL` is
//!   `SM_ERR_NULL_POINTER`).
//! - **Fillet corners.** A vertex's `SmFilletCorner*` is a
//!   [`FilletCornerId`](super::p1::FilletCornerId) that the caller's [`CornerLookup`]
//!   resolves to the [`FilletCorner`](crate::blend::fillet_corner::p3::FilletCorner) (unit
//!   `blend.fillet_corner_p1`) whose corner type and filleted vertex the calculators
//!   read; the lookup also holds the executive's extended surfaces
//!   (`GetExtendedSurface`).
//! - **Cones.** `sm_CreateUVCurve`'s `IsKindOf(SmCone_TYPE)` test is a match on
//!   [`SurfaceKind::Cone`] (which also holds `SmCylinder`s).
//! - **Curves.** Upstream's curve arrays hold pointers into the edges and copies are
//!   made at the end of `MakeFaceBrep`; here the arrays hold clones, and the final
//!   copies are made the same way (`Copy` for the 3D curves, the copy constructor for
//!   the UV curves). The retained session transfers the original fillet surface to
//!   its managed face, recording early destruction and partial installation on
//!   failure. The legacy indexed API retains its copied-surface contract.
//!   `SetCurve` on a fillet edge applies the
//!   `SM_NO_CHANGE_GEOMETRY` resets directly (as `blend.fillet_geom_p1` does: the
//!   pseudo B-rep has no notification environment) and `SetOwner` of the new curve is
//!   implied by the edge holding it.
//! - **Statuses.** `SER`/`NER` failures are errors (`SM_ERR`, `SM_ERR_NULL_POINTER`);
//!   the failure statuses `sm_CreateUVCurve` swallows (its surface/plane intersections)
//!   are swallowed here too, except that [`SolidError::Unported`] always propagates.
//!   The double tolerances passed to `GlobalPointSolve` convert to `SmZoneTol3d`
//!   (`USE_DEFAULT` becomes the zone tolerance, then `fabs`).
//! - **Failures (#15034).** Each `SER`/`NER` keeps upstream's status for the goldens
//!   (`SM_ERR_NULL_POINTER` for a `NER`, `SM_ERR` otherwise) and has its own cause.
//!   These routines are public and take a fillet B-rep the caller may set up by hand, so
//!   a link the fillet executive would have made (a vertex's corner or cross-section
//!   edge, a geometry's solver, rail or traced surface, an edge's primary use or curve,
//!   a corner's filleted vertex, ...) that is not there is the caller's set-up:
//!   [`BlendFailure::FilletSetUpInvalid`] naming the link (at the topology entity, where
//!   there is one), [`BlendFailure::FilletVertexWithoutCorner`], a solver-state cause
//!   raised through [`BlendFailure::Solver`]
//!   ([`crate::error::blend::SolverFailure::FilletGeomWithoutRail`],
//!   [`crate::error::blend::SolverFailure::FilletGeomWithoutSolver`],
//!   [`crate::error::blend::SolverFailure::FilletGeomWithoutSurface`],
//!   [`crate::error::blend::SolverFailure::SolverEdgeUseMissing`],
//!   [`crate::error::blend::SolverFailure::EdgeUseWithoutFace`]), a shared body cause
//!   ([`BlendFailure::EdgeWithoutCurve`], [`BlendFailure::EdgeUseWithoutEdge`]), or a
//!   cause of its own ([`BlendFailure::NeighbourVertexNotProcessed`],
//!   [`BlendFailure::RailNotBlending`], [`BlendFailure::SeamSurfaceNotClosed`], ...), class
//!   [`crate::error::ErrorKind::InvalidInput`]. Only a state the routine itself just
//!   built or checked (a surface traced above, a curve stored above, a result a kernel
//!   routine always returns) that is not there is a [`BlendFailure::Defect`] naming the
//!   step and why it is the kernel's fault (the `const`s at the end of this file). An
//!   intersection or drop that found nothing or too much is a named cause carrying its
//!   numbers ([`BlendFailure::UvCurveEndOffSurface`],
//!   [`BlendFailure::CornerCurvesMeetMoreThanOnce`], ...); an intersection's own error is
//!   chained under [`BlendFailure::CornerSurfacesNotIntersected`]; a surface or curve of a
//!   kind upstream casts to a B-spline is [`BlendFailure::UvCurveSurfaceNotBSpline`],
//!   [`BlendFailure::MateFaceSurfaceNotBSpline`] or [`BlendFailure::CurveWithoutNet`]; the
//!   caller's own input (no vertex given, a body face without a surface,
//!   [`BlendFailure::FaceHasNoSurface`] with status `SM_ERR_NULL_POINTER`) is an
//!   invalid-input cause. Where a missed intersection
//!   matters to the caller, the vertex's status says so, as `SurfIntFailure` does for a
//!   rail that misses the end face; no caller decides by the error.
//! - **Surface/surface intersections.** `sm_SrfSrfIntersection` is
//!   `blend.fillet_geom_p2`'s, called with the fillet vertices' points; its curves are
//!   retained as their actual B-spline-derived objects for virtual operations, and
//!   [`UvCurves`] returns them as such (an `SmEllipse` stays an ellipse).
//! - **Part 6.** `GetRailIndexOfVertexuse`, `JoinTwoFilletVertsByCurves`,
//!   `SmFilletEdge::CalcBlendingRail` and `RecordFilletError` are `blend.fillet_geom_p6`'s;
//!   `MakeFaceBrep`'s 3D curve list holds `Option<Curve>` as the join appends them.
//! - **Executive state.** `InsertIntersectionTopology` runs against the executive's
//!   topology intersector, attribute users, marker attributes (777/778) and topology
//!   bookkeeping through the caller's [`IntersectionTopologyContext`] (the live
//!   executive session).
//! - **B-spline casts.** `SM_CAST_PTR(SmBSplineCurve, ..)` succeeds for every kind
//!   derived from `SmBSplineCurve` upstream (`SmLine`, `SmEllipse`/`SmCircle`,
//!   `SmHyperbola`, `SmParabola`): `as_b_spline` returns their B-spline base.
//! - **Corner blend curves.** `CalcBlendingGeom` passes `pFE->GetCurve()` (an
//!   `SmCurve*`, uncast and unchecked) to `CreateCornerBlend`; the Rust
//!   `BSplineSurface::create_corner_blend` takes B-spline curves, so a fillet edge
//!   without a curve, or with a curve of a kind not derived from `SmBSplineCurve`, is
//!   `SM_ERR_NULL_POINTER` here.
//!   Its base surfaces are likewise `Option<&BSplineSurface>`: a base face or fillet
//!   surface whose kind has no B-spline net (offset, curve-bounded, STEP surfaces) is
//!   passed as `None`, where upstream passes the real `SmSurface*`.
//! - **Deleted edges.** `InsertIntersectionTopology` keeps one `aDeletedEdges` list for
//!   the whole routine, as upstream: each `MergeCurveOnSurfaces` appends to it and
//!   every `ClearFilletBrepEdges` clears against all edges deleted so far.
//! - **Missing mates and UV curves.** Upstream fetches `pPrimEU->GetMate()` and the
//!   UV curves of `sm_SrfSrfIntersection` early but dereferences them only where they
//!   are used; here they stay `Option`s until then, and a `NULL` one is
//!   `SM_ERR_NULL_POINTER` only at that use (upstream dereferences `NULL`).
//! - **Arguments.** Out-params become return values; `iDebugLevel` and debug drawing
//!   are dropped.
pub use ::solidcore_blend2::blend::fillet_geom::p4::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_solver::p1::{FilletSolver, FilletSurfaceGeneratorType};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::zone_tol3d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::plane::Plane;
use crate::surface::surface::p1::map_to_2d_dir;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p7::{
    make_face_with_curves, make_face_with_curves_transfer, FaceCurvesInput, NewFace,
};
use crate::topology::edge;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::trimming_tools::{trim_surface_with_model_space_curves, TrimInput};
use crate::topology::vertex;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

use super::p1::{
    cleanup_noise, join_verts_by_capping, CornerLookup, CurveObjectHandle, FilStatus, FilletBrep,
    FilletCornerType, FilletEdgeType, FilletGeomId, FilletGeomType, FilletSolverId,
};
use super::p6::join_two_fillet_verts_by_curves_resolved;

/// The solver of a fillet geometry in the caller's table (index `id.0`).
pub fn solver_of<'s>(
    solvers: &'s [FilletSolver],
    id: FilletSolverId,
    op: &'static str,
) -> Result<&'s FilletSolver> {
    usize::try_from(id.0)
        .ok()
        .and_then(|i| solvers.get(i))
        .ok_or_else(|| SolidError::invalid_input(op, "fillet solver id not in the solver table"))
}

/// Methods of [`FilletBrep`] that need more than its own crate has.
pub trait FilletBrepInBlend3Part3: Sized {
    #[track_caller]
    fn eu_geom_solver_with<'s>(
        &self,
        eu: EdgeuseId,
        context: &'s impl super::p5::FilletEdgeContext,
        op: &'static str,
        missing: FilletSetUp,
    ) -> Result<(FilletGeomId, &'s FilletSolver)>;
    fn calc_nx2_vert_fillet_x_fillet(
        &mut self,
        k: &Kernel,
        fv: VertexId,
        solvers: &[FilletSolver],
    ) -> Result<()>;
    fn calc_nx2_vert_fillet_x_fillet_with_context(
        &mut self,
        k: &Kernel,
        fv: VertexId,
        context: &impl super::p5::FilletEdgeContext,
    ) -> Result<()>;
    fn calc_fillet_int_2_fillets(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_fillet_int_2_fillets_with_context(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &impl super::p5::FilletEdgeContext,
        target: &Brep,
    ) -> Result<()>;
    fn calc_rail_int_extended_edgeuse(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_rail_int_extended_edgeuse_with_context(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &impl super::p5::FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_rail_int_end_surface(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &(impl super::p5::FilletEdgeContext + ?Sized),
        target: &Brep,
    ) -> Result<()>;
    fn make_face_brep(
        &mut self,
        k: &mut Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        brep: &mut Brep,
        env: &mut edge::NotifyEnv<'_>,
    ) -> Result<()>;
    fn make_face_brep_with_solver(
        &mut self,
        k: &mut Kernel,
        g: FilletGeomId,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        brep: &mut Brep,
        env: &mut edge::NotifyEnv<'_>,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn make_face_brep_resolved<'s>(
        &mut self,
        k: &mut Kernel,
        g: FilletGeomId,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        brep: &mut Brep,
        env: &mut edge::NotifyEnv<'_>,
        surface_backend: FaceSurfaceBackend,
    ) -> Result<()>;
    fn calc_blending_geom(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_blending_geom_of_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        fil_solver: &FilletSolver,
        target: &mut Brep,
    ) -> Result<()>;
}

impl FilletBrepInBlend3Part3 for FilletBrep {
    /// The fillet surface and solver tolerances of the fillet geometry of edge use
    /// `eu` (`missing` names the link when `eu` spans no fillet geometry: a
    /// cross-section's or another fillet edge's).
    #[track_caller]
    fn eu_geom_solver_with<'s>(
        &self,
        eu: EdgeuseId,
        context: &'s impl super::p5::FilletEdgeContext,
        op: &'static str,
        missing: FilletSetUp,
    ) -> Result<(FilletGeomId, &'s FilletSolver)> {
        let Some(g) = self.fillet_edgeuse(eu)?.fillet_geom() else {
            return Err(set_up(op, missing, Some(EntityRef::Edgeuse(eu))));
        };
        let Some(sid) = self.geom(g)?.fillet_solver() else {
            return Err(no_solver(op, g));
        };
        Ok((g, context.solver(sid)?))
    }

    /// `sm_CalcNx2VertFilletXFillet`: the vertex at the end of the intersection curve
    /// of the two fillets of an Nx2 concave corner whose cross-section edges meet at
    /// `fv`, the end nearer the processed vertex across the fillet/side-face edge.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when that other vertex is not processed, or when the intersection
    /// fails (also for a missing fillet surface, which `sm_SrfSrfIntersection` rejects;
    /// the vertex is then `SM_FIL_SURF_INT_FAILURE`); `SM_ERR_NULL_POINTER` for a
    /// cross-section edge without fillet geometry or solver, or a vertex without
    /// corner; [`SolidError::Unported`] from the intersection (`sm_SrfSrfIntersection`).
    fn calc_nx2_vert_fillet_x_fillet(
        &mut self,
        k: &Kernel,
        fv: VertexId,
        solvers: &[FilletSolver],
    ) -> Result<()> {
        self.calc_nx2_vert_fillet_x_fillet_with_context(
            k,
            fv,
            &super::p5::IndexedEdgeContext {
                solvers,
                corners: CornerLookup::default(),
                op: OP_NX2,
            },
        )
    }

    /// [`Self::calc_nx2_vert_fillet_x_fillet`] resolving the solvers through `context`.
    ///
    /// # Errors
    /// As [`Self::calc_nx2_vert_fillet_x_fillet`], with `context`'s resolution failures.
    fn calc_nx2_vert_fillet_x_fillet_with_context(
        &mut self,
        k: &Kernel,
        fv: VertexId,
        context: &impl super::p5::FilletEdgeContext,
    ) -> Result<()> {
        let mut ref_pnt = Point3::UNDEF;
        let mut approx_tol = BIG_DOUBLE;
        let mut ang_tol = BIG_DOUBLE;
        let mut fillet_surface1: Option<FilletGeomId> = None;
        let mut fillet_surface2: Option<FilletGeomId> = None;

        for e in vertex::edges(self.brep(), fv, None)? {
            match self.fillet_edge(e)?.fillet_edge_type() {
                FilletEdgeType::CrossSection => {
                    let prim = primary_edgeuse(self.brep(), e)?.ok_or_else(|| {
                        set_up(
                            OP_NX2,
                            FilletSetUp::PrimaryEdgeUse,
                            Some(EntityRef::Edge(e)),
                        )
                    })?;
                    let (g, fs) = self.eu_geom_solver_with(
                        prim,
                        context,
                        OP_NX2,
                        FilletSetUp::CrossSectionGeom,
                    )?;
                    approx_tol = smin(approx_tol, fs.approx_tol_3d);
                    ang_tol = smin(ang_tol, fs.ang_tol_rad);
                    if fillet_surface1.is_none() {
                        fillet_surface1 = Some(g);
                    } else {
                        fillet_surface2 = Some(g);
                    }
                }
                FilletEdgeType::FilletXSideFace => {
                    let other_fv =
                        edge::other_vertex(self.brep(), e, Some(fv))?.ok_or_else(|| {
                            set_up(OP_NX2, FilletSetUp::EdgeVertices, Some(EntityRef::Edge(e)))
                        })?;
                    if !self.fillet_vertex(other_fv)?.is_processed() {
                        return Err(not_processed(OP_NX2, other_fv));
                    }
                    ref_pnt = self.vertex_point(other_fv)?;
                }
                _ => {}
            }
        }

        // Do surface/surface intersection
        let ref_point = self.vertex_point(fv)?;
        // pFV->GetFilletCorner()->GetContext(): the kernel; the corner is dereferenced
        if self.fillet_vertex(fv)?.fillet_corner().is_none() {
            return Err(without_corner(OP_NX2, fv));
        }
        // GetFilletSurface() of each geometry; NULL when no cross-section edge was
        // seen or the geometry has no fillet surface yet
        let surface_of = |g: Option<FilletGeomId>| -> Result<Option<&Surface>> {
            Ok(match g {
                Some(g) => self.geom(g)?.fillet_surface(None)?,
                None => None,
            })
        };
        // (`None` when a surface is not there)
        let result = match (surface_of(fillet_surface1)?, surface_of(fillet_surface2)?) {
            (Some(s1), Some(s2)) => Some(srf_srf_intersection(
                k,
                self,
                None,
                None,
                None,
                None,
                s1,
                s2,
                approx_tol,
                ang_tol,
                false,
                Some(ref_point),
            )),
            _ => None,
        };
        let curve_3d = match result {
            Some(Ok(SrfSrfCurves {
                curve_3d: Some(c), ..
            })) => c,
            Some(Err(e)) if e.is_unported_or_cancelled() => return Err(e),
            failed => {
                self.fillet_vertex_mut(fv)?
                    .set_status(FilStatus::SurfIntFailure);
                return Err(match failed {
                    // sm_SrfSrfIntersection starts with NER(pSurf1); NER(pSurf2): a
                    // failed intersection for the caller (SM_ERR). Fewer than two
                    // cross-section edges, or a geometry not traced yet: the
                    // executive calls this only past both, so it is the caller's
                    // set-up
                    None => match (fillet_surface1, fillet_surface2) {
                        (Some(g1), Some(g2)) => {
                            let untraced = if self.geom(g1)?.fillet_surface(None)?.is_none() {
                                g1
                            } else {
                                g2
                            };
                            Failure::new(OP_NX2, BlendFailure::Solver(no_surface(untraced)))
                                .with_status(SM_ERR)
                                .into_error()
                        }
                        _ => set_up_failure(
                            OP_NX2,
                            FilletSetUp::VertexCrossSection,
                            Some(EntityRef::Vertex(fv)),
                        )
                        .with_status(SM_ERR)
                        .into_error(),
                    },
                    Some(failed) => corner_intersection_failed(OP_NX2, failed.err()),
                });
            }
        };

        let (_, pnt1, pnt2) = curve_ends(k, &curve_3d)?;
        let mut vert_geom = pnt1;
        if ref_pnt.distance(pnt1) > ref_pnt.distance(pnt2) {
            vert_geom = pnt2;
        }

        set_vertex_point(self.brep_mut(), fv, vert_geom)?;
        self.fillet_vertex_mut(fv)?.set_status(FilStatus::Processed);
        Ok(())
    }

    /// `SmFilletVertex::CalcFilletInt2Fillets`: the vertex where three fillets meet at
    /// a corner, as the common point of the intersection curves of the fillet pairs
    /// across its fillet/fillet edges (which get those curves).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, fillet geometry or solver; `SM_ERR` when
    /// a neighbour vertex is not processed or the curves do not meet once;
    /// those of [`CornerLookup::corner`] (`corners` resolves the vertex's corner);
    /// [`SolidError::Unported`] from the intersection (`sm_SrfSrfIntersection`).
    fn calc_fillet_int_2_fillets(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &Brep,
    ) -> Result<()> {
        self.calc_fillet_int_2_fillets_with_context(
            k,
            v,
            corners,
            &super::p5::IndexedEdgeContext {
                solvers,
                corners: CornerLookup::default(),
                op: OP_INT2,
            },
            target,
        )
    }

    /// [`Self::calc_fillet_int_2_fillets`] resolving the geometries' solvers through
    /// `context` (a live executive's retained solvers).
    ///
    /// # Errors
    /// As [`Self::calc_fillet_int_2_fillets`], with `context`'s resolution failures.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_fillet_int_2_fillets_with_context(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &impl super::p5::FilletEdgeContext,
        target: &Brep,
    ) -> Result<()> {
        let corner = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| without_corner(OP_INT2, v))?;
        let filleted_vertex = corners.corner(corner)?.filleted_vertex();

        // Intersection curves of fillet #1 & #2 and of #2 & #3 (their edges)
        let mut curve1: Option<EdgeId> = None;
        let mut curve2: Option<EdgeId> = None;
        let mut min_tol = BIG_DOUBLE;

        for curr_edge in vertex::edges(self.brep(), v, None)? {
            if self.fillet_edge(curr_edge)?.fillet_edge_type() != FilletEdgeType::FilletXFillet {
                continue;
            }

            let other_fv =
                edge::other_vertex(self.brep(), curr_edge, Some(v))?.ok_or_else(|| {
                    set_up(
                        OP_INT2,
                        FilletSetUp::EdgeVertices,
                        Some(EntityRef::Edge(curr_edge)),
                    )
                })?;
            if !self.fillet_vertex(other_fv)?.is_processed() {
                return Err(not_processed(OP_INT2, other_fv));
            }
            let other_pnt = self.vertex_point(other_fv)?;

            // Do surface/surface intersection
            let (prim, mate) = self.prim_and_mate(curr_edge, OP_INT2)?;
            let g1 = self.fillet_edgeuse(prim)?.fillet_geom().ok_or_else(|| {
                set_up(
                    OP_INT2,
                    FilletSetUp::EdgeUseGeom,
                    Some(EntityRef::Edgeuse(prim)),
                )
            })?;
            let g2 = self.fillet_edgeuse(mate)?.fillet_geom().ok_or_else(|| {
                set_up(
                    OP_INT2,
                    FilletSetUp::EdgeUseGeom,
                    Some(EntityRef::Edgeuse(mate)),
                )
            })?;
            let (Some(fillet_surface1), Some(fillet_surface2)) = (
                self.geom(g1)?.fillet_surface(None)?,
                self.geom(g2)?.fillet_surface(None)?,
            ) else {
                return Ok(()); // Fillet surfaces have not yet been computed
            };
            // The solvers are dereferenced only past the surface test (upstream
            // fetches the pointers before it but does not use them)
            let (_, fs1) =
                self.eu_geom_solver_with(prim, context, OP_INT2, FilletSetUp::EdgeUseGeom)?;
            let (_, fs2) =
                self.eu_geom_solver_with(mate, context, OP_INT2, FilletSetUp::EdgeUseGeom)?;

            let approx_tol = smin(fs1.approx_tol_3d, fs2.approx_tol_3d);
            let ang_tol = smin(fs1.ang_tol_rad, fs2.ang_tol_rad);
            if approx_tol < min_tol {
                min_tol = approx_tol;
            }
            let filleted_pnt = target
                .vertex(
                    filleted_vertex
                        .ok_or_else(|| set_up(OP_INT2, FilletSetUp::CornerVertex, None))?,
                )?
                .point;
            let mut dir = filleted_pnt - other_pnt;
            let skip_two_pnts_intersection = true;

            let result = srf_srf_intersection(
                k,
                self,
                Some(other_fv),
                None,
                Some(&mut dir),
                None,
                fillet_surface1,
                fillet_surface2,
                approx_tol,
                ang_tol,
                skip_two_pnts_intersection,
                None,
            );
            let (mut new_3d_curve, uv_curve1, uv_curve2) = match result {
                Ok(SrfSrfCurves {
                    curve_3d: Some(c),
                    uv_curve1,
                    uv_curve2,
                }) => (c, uv_curve1, uv_curve2),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                failed => {
                    self.fillet_vertex_mut(v)?
                        .set_status(FilStatus::SurfIntFailure);
                    self.fillet_edge_mut(curr_edge)?
                        .set_status(FilStatus::SurfIntFailure);
                    return Err(corner_intersection_failed(OP_INT2, failed.err()));
                }
            };
            let (mut uv_curve1, mut uv_curve2) = (uv_curve1, uv_curve2);

            // Determine whether the curves need to be reversed (before they are stored:
            // upstream reverses the stored objects in place)
            let crv_ivl = new_3d_curve.natural_interval();
            let (mut ivl, pnt1, pnt2) = curve_ends(k, &new_3d_curve)?;
            let near_start = other_pnt.distance(pnt1) < other_pnt.distance(pnt2);
            let reverse_curves = if edge::vertex(self.brep(), curr_edge)? == Some(v) {
                near_start
            } else {
                !near_start
            };
            if reverse_curves {
                // the UV curves are dereferenced only here upstream
                ivl = new_3d_curve.reverse_parameterization(k, &ivl)?;
                ivl = uv_curve1
                    .as_mut()
                    .ok_or_else(|| broken_link(OP_INT2, SSI_NO_UV_CURVE))?
                    .reverse_parameterization(k, &ivl)?;
                let _ = uv_curve2
                    .as_mut()
                    .ok_or_else(|| broken_link(OP_INT2, SSI_NO_UV_CURVE))?
                    .reverse_parameterization(k, &ivl)?;
            }
            self.set_edge_curves(
                curr_edge,
                prim,
                mate,
                new_3d_curve,
                &crv_ivl,
                uv_curve1,
                uv_curve2,
            )?;

            if curve1.is_none() {
                curve1 = Some(curr_edge);
            } else if curve2.is_none() {
                curve2 = Some(curr_edge);
            }
        }

        // Now find the common intersection of all the curves.
        let curve_of = |e: Option<EdgeId>| -> Result<&Curve> {
            // fewer than two fillet/fillet edges at the vertex: the executive calls this
            // only at a corner of three fillets, which has two
            let e = e.ok_or_else(|| {
                set_up(
                    OP_INT2,
                    FilletSetUp::VertexFilletFilletEdges,
                    Some(EntityRef::Vertex(v)),
                )
            })?;
            self.brep()
                .edge(e)?
                .curve
                .as_ref()
                .ok_or_else(|| broken_link(OP_INT2, INT2_CURVE_UNSET))
        };
        let c1 = curve_of(curve1)?;
        let c2 = curve_of(curve2)?;
        // the solutions name the two curves (`this` and `rCurve2`) and their analytic
        // replacements, as upstream's do: `IdenticalSolutions` merges near-duplicates
        // within `1e-4` of the curve's interval before the `!= 1` count below
        let (ivl1, ivl2) = (c1.natural_interval(), c2.natural_interval());
        let handle = |id: u8, ivl| Some(CurveObjectHandle { id, ivl });
        let solutions = c1.global_curve_intersect(
            k,
            &ivl1,
            c2,
            &ivl2,
            min_tol,
            &crate::curve::curve::p8::CurveIntersectOptions {
                skip_global_coincidence_check: false,
                handles: [handle(0, ivl1), handle(1, ivl2)],
                analytic_handles: [handle(2, ivl1), handle(3, ivl2)],
            },
        )?;
        // (one crossing exactly: `get(0)` is `None` only for none)
        let sol = match solutions.get(0) {
            Some(sol) if solutions.len() == 1 => sol,
            Some(_) => {
                return Err(SolidError::blend(
                    OP_INT2,
                    BlendFailure::CornerCurvesMeetMoreThanOnce {
                        crossings: solutions.len(),
                    },
                ))
            }
            None => {
                return Err(SolidError::blend(
                    OP_INT2,
                    BlendFailure::CornerCurvesDoNotMeet,
                ))
            }
        };
        let vert_geom = c1.evaluate_point(k, sol.start.parameters[0])?;
        set_vertex_point(self.brep_mut(), v, vert_geom)?;
        self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        Ok(())
    }

    /// `SmFilletVertex::CalcRailIntExtendedEdgeuse`: the vertex of a 3x2 mixed corner,
    /// at the end of the intersection of its cross section's fillet surface with the
    /// side face's extended surface that lies on the face the vertex is on. Every other
    /// vertex (one with no corner, or with a corner of another type) is the rail's
    /// crossing with the end face's surface: it returns
    /// [`Self::calc_rail_int_end_surface`] (the fork's, WR-697). A cross section whose
    /// fillet surface is not traced yet is left for later (`Ok`, unchanged).
    ///
    /// # Errors
    ///
    /// Those of [`Self::calc_rail_int_end_surface`] for a vertex that is not a 3x2 mixed
    /// corner's. For a 3x2 mixed corner (status `SM_ERR_NULL_POINTER` for each missing
    /// link, class [`crate::error::ErrorKind::InvalidInput`]): a
    /// [`BlendFailure::FilletSetUpInvalid`] for a missing cross-section edge, fillet
    /// geometry, classification or extended surface (and a missing primary edge use),
    /// [`crate::error::blend::SolverFailure::FilletGeomWithoutSolver`] for a geometry
    /// without its solver, [`BlendFailure::FilletSetUpInvalid`] or
    /// [`crate::error::blend::SolverFailure::EdgeUseWithoutFace`] for the body's side edge
    /// use without a radial use or a face, and
    /// [`crate::error::blend::SolverFailure::SolverEdgeUseMissing`] for a solver without
    /// its edge uses;
    /// [`SolidError::InvalidInput`] when the vertex is classified to an entity
    /// that is not an edge use; [`BlendFailure::MateFaceSurfaceNotBSpline`] when the
    /// extended surface is not of a B-spline class;
    /// [`BlendFailure::CornerSurfacesNotIntersected`] with the
    /// intersection's error as its cause when the intersection fails (the vertex and
    /// edge are marked `SurfIntFailure`); [`BlendFailure::FaceHasNoSurface`] when
    /// the face the vertex is on has no surface; [`BlendFailure::IntersectionEndsOffFace`]
    /// when neither end of the curve lies on that face; those of
    /// [`CornerLookup::corner`] and [`CornerLookup::extended_surface`] (`corners`
    /// resolves the vertex's corner and holds the executive's extended surfaces);
    /// [`SolidError::Unported`] or a cancellation from the intersection
    /// (`sm_SrfSrfIntersection`), passed on; and those of the curve's evaluations and of
    /// the on-face's fast-drop trim test (`SmFace::PointClassify` on `target`, which may
    /// make the face's trimmed surface cache).
    fn calc_rail_int_extended_edgeuse(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        let context = super::p5::IndexedEdgeContext {
            solvers,
            corners,
            op: OP_EXT,
        };
        self.calc_rail_int_extended_edgeuse_with_context(k, v, corners, &context, target)
    }

    /// [`Self::calc_rail_int_extended_edgeuse`] resolving the geometry's solver and
    /// the side face's extended surface through the caller's live objects.
    ///
    /// # Errors
    /// As [`Self::calc_rail_int_extended_edgeuse`]; those of `context`.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_rail_int_extended_edgeuse_with_context(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &impl super::p5::FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()> {
        // The fork's (WR-697, 3e26f76): at an End's end rib the rail's end is its crossing
        // with the end face's surface (CalcRailIntEndSurface); the end rib is then the
        // intersection between the two rail ends (CalcFilletIntSideFace). Only a 3x2 mixed
        // corner (`b3x2MixedCornerCase`), which has its corner, goes on.
        let corner = match self.fillet_vertex(v)?.fillet_corner() {
            Some(c) if corners.corner(c)?.corner_type() == FilletCornerType::ThreeByTwoMixed => c,
            _ => return self.calc_rail_int_end_surface(k, v, corners, context, target),
        };

        // Find adjacent fillet edge which was classified (only the 3x2 mixed corner
        // reaches here: its cross section)
        let mut curr_edge = None;
        for e in vertex::edges(self.brep(), v, None)? {
            if self.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::CrossSection {
                curr_edge = Some(e);
                break;
            }
        }
        let curr_edge = curr_edge.ok_or_else(|| {
            set_up(
                OP_EXT,
                FilletSetUp::VertexCrossSection,
                Some(EntityRef::Vertex(v)),
            )
        })?;

        // get FilletSurface stored in filletEdge->PrimaryEU->FilletGeom->FilletSurface
        // (pMateEU is dereferenced only by the SM_FE_FILLET_X_SIDE_FACE tail, which the
        // mixed corner never reaches)
        let (prim, _) = self.prim_and_opt_mate(curr_edge, OP_EXT)?;
        let fillet_geom = self.fillet_edgeuse(prim)?.fillet_geom().ok_or_else(|| {
            set_up(
                OP_EXT,
                FilletSetUp::CrossSectionGeom,
                Some(EntityRef::Edgeuse(prim)),
            )
        })?;
        if !self.geom(fillet_geom)?.has_fillet_surface() {
            // Need fillet surface, will process it later
            return Ok(());
        }
        // pFilletGeom->GetFilletSolver(), dereferenced where upstream does
        let sid = self.geom(fillet_geom)?.fillet_solver();
        let fil_solver = || -> Result<&FilletSolver> {
            context.solver(sid.ok_or_else(|| no_solver(OP_EXT, fillet_geom))?)
        };

        // get OtherFaceSurface: will intersect fillet with a side-face of the original
        // brep
        let side_eu = match self.fillet_vertex(v)?.point_class_object() {
            Some(EntityRef::Edgeuse(eu)) => eu,
            None => {
                return Err(set_up(
                    OP_EXT,
                    FilletSetUp::PointClassEdgeUse,
                    Some(EntityRef::Vertex(v)),
                ))
            }
            Some(_) => {
                return Err(SolidError::invalid_input(
                    OP_EXT,
                    "classification object is not an edge use",
                ))
            }
        };
        let mut sf = eu1::face(target, side_eu)?;
        let mut sf_src = side_eu;
        let radial = eu1::radial(target, side_eu)?.ok_or_else(|| {
            set_up(
                OP_EXT,
                FilletSetUp::RadialEdgeUse,
                Some(EntityRef::Edgeuse(side_eu)),
            )
        })?;
        let mut of = eu1::face(target, radial)?;
        let mut of_src = radial;
        for kk in 0..2 {
            let eu = fil_solver()?.edgeuse(kk)?.ok_or_else(|| {
                SolidError::blend_solver(OP_EXT, SolverFailure::SolverEdgeUseMissing { index: kk })
            })?;
            if eu1::face(target, eu)? == sf {
                core::mem::swap(&mut sf, &mut of);
                core::mem::swap(&mut sf_src, &mut of_src);
                break;
            }
        }
        let on_face = of;
        // The error names the edge use whose face is absent (after the swap, the radial).
        let side_face = sf.ok_or_else(|| eu_without_face(OP_EXT, sf_src))?;

        // get face->extendedSurface
        let surface2 = context
            .extended_surface(corners.corner(corner)?, side_face)?
            .ok_or_else(|| set_up(OP_EXT, FilletSetUp::CornerExtendedSurface, None))?;
        if b_spline_net(surface2).is_none() {
            return Err(Failure::new(
                OP_EXT,
                BlendFailure::MateFaceSurfaceNotBSpline {
                    face: side_face,
                    kind: surface2.type_string(),
                },
            )
            .at(EntityRef::Face(side_face))
            .into_error());
        }

        // locals surface/surface intersection
        let approx_tol = fil_solver()?.approx_tol_3d;
        let ang_tol = fil_solver()?.ang_tol_rad;
        let fillet_surface = self
            .geom(fillet_geom)?
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_EXT, GEOM_SURFACE_GONE))?;

        // Use the corner's filleted vertex as a reference when the fillet surface meets the
        // extended side face in multiple curves or in a curve whose two ends both lie on
        // `on_face` (e.g. symmetric 3x2 mixed corners across a curved handle): each corner must
        // take the curve and on-face end nearest its own vertex rather than the first end.
        let ref_point = match corners.corner(corner)?.filleted_vertex() {
            Some(cv) => Some(vertex::point(target, cv)?),
            None => None,
        };
        let result = srf_srf_intersection(
            k,
            self,
            None,
            None,
            None,
            None,
            fillet_surface,
            surface2,
            approx_tol,
            ang_tol,
            false,
            ref_point,
        );
        let new_3d_curve = match result {
            Ok(SrfSrfCurves {
                curve_3d: Some(c), ..
            }) => c,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            failed => {
                self.fillet_vertex_mut(v)?
                    .set_status(FilStatus::SurfIntFailure);
                self.fillet_edge_mut(curr_edge)?
                    .set_status(FilStatus::SurfIntFailure);
                return Err(corner_intersection_failed(OP_EXT, failed.err()));
            }
        };

        // get surface/surface xSectCurve->endPoints
        let (_, pnt1, pnt2) = curve_ends(k, &new_3d_curve)?;

        // Find which end point lies on the pOnFace (the curves are dropped)
        let on_face = on_face.ok_or_else(|| eu_without_face(OP_EXT, radial))?;
        // pOnFace->GetSurface(): the face owns it, so the fast drop's trim test
        // classifies on the face (`pFace->PointClassify`); the solve reads a copy
        // sharing the surface's cache slot
        let surf1 = target
            .face(on_face)?
            .surface
            .as_ref()
            .ok_or_else(|| face_without_surface(OP_EXT, on_face))?
            .clone_for_evaluation()?;
        let tol = fil_solver()?.approx_tol_3d;
        let domain = surf1.natural_uv_domain_with_nurb(k)?;
        let mut best: Option<(f64, Point3)> = None;
        for pnt in [pnt1, pnt2] {
            let solutions = crate::intersect::point_class::live_owned_surface_global_point_solve(
                k,
                &surf1,
                target,
                on_face,
                &domain,
                SolverOperation::Intersect,
                pnt,
                zone_tol3d(k, 10.0 * tol),
                SolutionRequested::All,
            )?;
            if !solutions.is_empty() {
                let dist = ref_point.map_or(0.0, |rp| pnt.distance(rp));
                if best.is_none_or(|(best_dist, _)| dist < best_dist) {
                    best = Some((dist, pnt));
                }
                if ref_point.is_none() {
                    break;
                }
            }
        }
        if let Some((_, pnt)) = best {
            set_vertex_point(self.brep_mut(), v, pnt)?;
            self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
            return Ok(());
        }
        Err(SolidError::blend(
            OP_EXT,
            BlendFailure::IntersectionEndsOffFace { face: on_face },
        ))
    }

    /// The fork's `SmFilletVertex::CalcRailIntEndSurface` (`SmBlendCornerEnd.cpp`,
    /// 3e26f76; WR-697): the rail's end at a mixed-convexity End
    /// (`SM_FV_RAIL_X_EXTENDED_EDGEUSE` of an end rib, `SM_FE_FILLET_X_SIDE_FACE`), the rail
    /// curve's crossing with the end face's surface continued (the corner's extended
    /// surface of the end face, else the face's own), the crossing nearest the corner's
    /// vertex. Before the blend is traced (no fillet surface or rail curve yet) the vertex
    /// is left unprocessed.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, end rib, rail, primary edge use, fillet
    /// geometry, end face, its surface, solver or filleted vertex; `SM_ERR` after setting
    /// `SM_FIL_SURF_INT_FAILURE` when the rail does not meet the surface; those of the
    /// intersection and evaluations.
    fn calc_rail_int_end_surface(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        context: &(impl super::p5::FilletEdgeContext + ?Sized),
        target: &Brep,
    ) -> Result<()> {
        const OP: &str = OP_RAIL_END;
        let corner_id = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| without_corner(OP, v))?;
        let corner = corners.corner(corner_id)?;

        let Some((rib, fillet_geom, rail_curve)) = self.rail_to_end_rib(v)? else {
            // not traced yet: the corner's second pass finds it
            return Ok(());
        };

        // an End at a smooth vertex: its plane (the fork's 41a39ec); else the end face
        // continued, or as it is
        let end_surface = if let Some(cap) = corner.end_cap.as_ref() {
            cap.clone()
        } else {
            let end_face = self
                .fillet_edge(rib)?
                .original_face()
                .ok_or_else(|| set_up(OP, FilletSetUp::OriginalFace, Some(EntityRef::Edge(rib))))?;
            match context.extended_surface(corner, end_face)? {
                Some(s) => s.clone(),
                None => target
                    .face(end_face)?
                    .surface
                    .as_ref()
                    .ok_or_else(|| face_without_surface(OP, end_face))?
                    .clone_for_evaluation()?,
            }
        };

        let sid = self
            .geom(fillet_geom)?
            .fillet_solver()
            .ok_or_else(|| no_solver(OP, fillet_geom))?;
        let tol = context.solver(sid)?.this_approx_tol_3d();

        let vert_pnt = vertex::point(
            target,
            corner
                .filleted_vertex()
                .ok_or_else(|| set_up(OP, FilletSetUp::CornerVertex, None))?,
        )?;
        let best = rail_crossing_nearest(k, &rail_curve, &end_surface, vert_pnt, tol)?;
        let Some((_, best)) = best else {
            self.fillet_vertex_mut(v)?
                .set_status(FilStatus::SurfIntFailure);
            // SER_MSG: the rail does not meet the end face's surface
            return Err(SolidError::blend(
                OP,
                BlendFailure::RailMissesEndSurface { tolerance: tol },
            ));
        };

        set_vertex_point(self.brep_mut(), v, best)?;
        self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        Ok(())
    }

    /// `SmFilletGeom::MakeFaceBrep`: makes the face of geometry `g` in `brep` (the
    /// fillet B-rep) on its fillet surface, bounded by the min-v rail(s), the side
    /// curves to the max-v rail(s), those reversed and the side curves back (gaps
    /// capped when the side curves do not connect); with UV curves
    /// (`MakeFaceWithCurves`) unless the geometry is a cliff side patch
    /// (`TrimSurfaceWithModelSpaceCurves`). Sets the geometry's capped flags. `env`
    /// carries the notifications the face makers send to `brep`'s entities. This
    /// indexed value API retains its historical surface-copy backend; shared surface
    /// binding requires [`Self::make_face_brep_with_solver`].
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without fillet surface, solver, rails, edge uses or UV
    /// curves; those of the evaluations, `JoinTwoFilletVertsByCurves`, the capping and
    /// the face makers.
    fn make_face_brep(
        &mut self,
        k: &mut Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        brep: &mut Brep,
        env: &mut edge::NotifyEnv<'_>,
    ) -> Result<()> {
        self.make_face_brep_resolved(
            k,
            g,
            &|id, op| solver_of(solvers, id, op),
            brep,
            env,
            FaceSurfaceBackend::IndexedValue,
        )
    }

    /// Build a face using the actual retained solver without a copied base table.
    ///
    /// # Errors
    /// As [`Self::make_face_brep`], or a geometry naming a different solver.
    fn make_face_brep_with_solver(
        &mut self,
        k: &mut Kernel,
        g: FilletGeomId,
        solver_id: FilletSolverId,
        solver: &FilletSolver,
        brep: &mut Brep,
        env: &mut edge::NotifyEnv<'_>,
    ) -> Result<()> {
        self.make_face_brep_resolved(
            k,
            g,
            &|id, op| {
                if id == solver_id {
                    Ok(solver)
                } else {
                    Err(SolidError::invalid_input(op, "unresolved geometry solver"))
                }
            },
            brep,
            env,
            FaceSurfaceBackend::RetainedTransfer,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn make_face_brep_resolved<'s>(
        &mut self,
        k: &mut Kernel,
        g: FilletGeomId,
        resolve: &impl Fn(FilletSolverId, &'static str) -> Result<&'s FilletSolver>,
        brep: &mut Brep,
        env: &mut edge::NotifyEnv<'_>,
        surface_backend: FaceSurfaceBackend,
    ) -> Result<()> {
        // check state - must have a FilletSurface
        // A trace between crossed seams can continue around the other side
        // of the supports. Cap at the trimmed rail ends, never at
        // the far end of that continuation.
        if let Some(id) = self.geom(g)?.fillet_solver() {
            if resolve(id, OP_FACE)?.crossed_seams.is_some() {
                self.trim_crossed_surface(k, g)?;
            }
        }
        let uv_domain = self
            .geom(g)?
            .fillet_surface(None)?
            .ok_or_else(|| SolidError::blend_solver(OP_FACE, no_surface(g)))?
            .natural_uv_domain_with_nurb(k)?;
        let (geom_type, solver_id, rails, other_rails1, other_rails2, side_eus) = {
            let geom = self.geom(g)?;
            (
                geom.fillet_geom_type(),
                geom.fillet_solver(),
                geom.rails,
                geom.other_rails1.clone(),
                geom.other_rails2.clone(),
                geom.side_eus.clone(),
            )
        };

        // make 1st loop edge the MinV rail curve
        let mut start_rail_indx = 0usize;
        let mut use_uv_curves = false;

        if geom_type != FilletGeomType::CliffSidePatch {
            // UVTrimCurves are available - work in cheaper UVSpace
            use_uv_curves = true;

            // See which rail is at low-v.  Check the midpoint of each.
            let mut test_uv = [Point3::UNDEF; 2];
            for (ii, slot) in test_uv.iter_mut().enumerate() {
                let this_rail = rails
                    .get(ii)
                    .copied()
                    .flatten()
                    .ok_or_else(|| no_rail(OP_FACE, g, ii))?;
                let prim = self.primary_of(this_rail, OP_FACE)?;
                let uv_curve = eu1::uv_trim_curve(self.brep(), prim)?.0.ok_or_else(|| {
                    set_up(
                        OP_FACE,
                        FilletSetUp::UvTrimCurve,
                        Some(EntityRef::Edgeuse(prim)),
                    )
                })?;
                let t = self.brep().edge(this_rail)?.interval.evaluate(0.5);
                *slot = uv_curve.evaluate_point(k, t)?;
            }
            // (sTestUV[0].y < sTestUV[1].y) ? 0 : 1
            start_rail_indx = usize::from(test_uv[0].y >= test_uv[1].y);
        }

        // pick 2d or 3d tolerance depending on bUseUVCurve
        let sid = solver_id.ok_or_else(|| no_solver(OP_FACE, g))?;
        // SmApproxTol3d sApproxTol3d = GetThisApproxTol3d(): USE_DEFAULT, then fabs
        let approx_tol_3d = crate::geom::tol::approx_tol3d(k, resolve(sid, OP_FACE)?.approx_tol_3d);
        let d3d_tol = approx_tol_3d;
        let mut uv_tol = d3d_tol;
        if use_uv_curves {
            let uv = uv_domain.mid();
            let uv_dir = Vec2::new(1.0, 0.0);
            uv_tol = map_to_2d_dir(
                k,
                approx_tol_3d,
                uv,
                uv_dir,
                self.geom(g)?
                    .fillet_surface(None)?
                    .ok_or_else(|| broken_link(OP_FACE, GEOM_SURFACE_GONE))?,
            )?;
        }

        let rail_curve = |fb: &Self, e: EdgeId| -> Result<Curve> {
            fb.brep()
                .edge(e)?
                .curve
                .clone()
                .ok_or_else(|| edge_without_curve(OP_FACE, e))
        };
        let eu_uv_curve = |fb: &Self, eu: EdgeuseId| -> Result<Option<Curve>> {
            Ok(eu1::uv_trim_curve(fb.brep(), eu)?.0.cloned())
        };

        let mut lists1 = CurveLists::default();
        let mut lists2 = CurveLists::default();

        // First the start rail:
        let rail0 = rails
            .get(start_rail_indx)
            .copied()
            .flatten()
            .ok_or_else(|| no_rail(OP_FACE, g, start_rail_indx))?;
        let mut prim = self.primary_of(rail0, OP_FACE)?;
        let uv_curve0 = if use_uv_curves {
            eu_uv_curve(self, prim)?
        } else {
            None
        };
        let other_rails = if start_rail_indx == 1 {
            &other_rails2
        } else {
            &other_rails1
        };

        lists1.curves_3d.push(Some(rail_curve(self, rail0)?));
        lists1.uv_curves.push(uv_curve0);
        lists1.orients.push(OrientType::Same);

        // Get current start & end verts (in the correct order).
        let (start_fv0, mut end_fv0);
        if self.brep().edgeuse(prim)?.orientation == OrientType::Opposite {
            end_fv0 = edge::vertex(self.brep(), rail0)?;
            // (upstream passes the still-NULL start vertex)
            start_fv0 = edge::other_vertex(self.brep(), rail0, None)?;
        } else {
            start_fv0 = edge::vertex(self.brep(), rail0)?;
            end_fv0 = edge::other_vertex(self.brep(), rail0, start_fv0)?;
        }

        // Next Add MinV OtherRails
        let total = other_rails.len();
        for (ii, &other_rail) in other_rails.iter().enumerate() {
            prim = self.primary_of(other_rail, OP_FACE)?;
            lists1.curves_3d.push(Some(rail_curve(self, other_rail)?));
            lists1.uv_curves.push(eu_uv_curve(self, prim)?);
            lists1.orients.push(OrientType::Same);

            // for the last MinV Rail edge - update the pEndFV0 value
            if ii + 1 == total {
                let first = edge::vertex(self.brep(), other_rail)?;
                end_fv0 = edge::other_vertex(self.brep(), other_rail, first)?;
            }
        }

        // Load MaxV rail(s) into OrderedEdges List2
        let rail1 = rails
            .get(1 - start_rail_indx)
            .copied()
            .flatten()
            .ok_or_else(|| no_rail(OP_FACE, g, 1 - start_rail_indx))?;
        let mut start_fv1 = edge::vertex(self.brep(), rail1)?;
        let mut end_fv1 = edge::other_vertex(self.brep(), rail1, start_fv1)?;
        let other_rails1 = if start_rail_indx == 1 {
            &other_rails1
        } else {
            &other_rails2
        };

        // For this side go backwards
        for (ii, &other_rail) in other_rails1.iter().enumerate().rev() {
            prim = self.primary_of(other_rail, OP_FACE)?;
            lists2.curves_3d.push(Some(rail_curve(self, other_rail)?));
            lists2.uv_curves.push(eu_uv_curve(self, prim)?);
            lists2.orients.push(OrientType::Opposite);

            // for the first edge - update the EndVertex value
            if ii == 0 {
                let first = edge::vertex(self.brep(), other_rail)?;
                end_fv1 = edge::other_vertex(self.brep(), other_rail, first)?;
            }
        }

        // Finally load the MaxV rail into OrderedEdge List2.
        prim = self.primary_of(rail1, OP_FACE)?;
        lists2.curves_3d.push(Some(rail_curve(self, rail1)?));
        lists2.uv_curves.push(eu_uv_curve(self, prim)?);
        lists2.orients.push(OrientType::Opposite);

        // order the MaxV Rail vertices
        if self.brep().edgeuse(prim)?.orientation == OrientType::Opposite {
            core::mem::swap(&mut start_fv1, &mut end_fv1);
        }

        // Add a sequence of m_vSideEUs->Curves to traverse from pEndFV0 to pEndFV1
        let made_connection = join_two_fillet_verts_by_curves_resolved(
            k,
            self,
            g,
            end_fv0,
            end_fv1,
            &side_eus,
            uv_tol,
            &mut lists1.curves_3d,
            &mut lists1.uv_curves,
            &mut lists1.orients,
            resolve,
        )?;

        // when railCurveEnd/FilletEdgeStart has too big a gap: cap it
        self.geom_mut(g)?.capped[1] = false;
        if use_uv_curves && !made_connection {
            self.geom_mut(g)?.capped[1] = true;
            let last = lists1.uv_curves.last().cloned();
            let first = lists2.uv_curves.first().cloned();
            let mut caps = CurveLists::default();
            Self::cap_gap(
                k,
                approx_tol_3d,
                self.geom(g)?
                    .fillet_surface(None)?
                    .ok_or_else(|| broken_link(OP_FACE, GEOM_SURFACE_GONE))?,
                [
                    (last.as_ref(), OrientType::Same),
                    (first.as_ref(), OrientType::Same),
                ],
                &mut caps,
            )?;
            lists1.curves_3d.append(&mut caps.curves_3d);
            lists1.uv_curves.append(&mut caps.uv_curves);
            lists1.orients.append(&mut caps.orients);
        }

        // Add MaxV rail sequence
        lists1.curves_3d.append(&mut lists2.curves_3d);
        lists1.uv_curves.append(&mut lists2.uv_curves);
        lists1.orients.append(&mut lists2.orients);

        // Add in m_vSideEUs Edge sequence to traverse from pStartFV1 to pStartFV0
        let made_connection = join_two_fillet_verts_by_curves_resolved(
            k,
            self,
            g,
            start_fv1,
            start_fv0,
            &side_eus,
            uv_tol,
            &mut lists1.curves_3d,
            &mut lists1.uv_curves,
            &mut lists1.orients,
            resolve,
        )?;

        self.geom_mut(g)?.capped[0] = false;
        if use_uv_curves && !made_connection {
            self.geom_mut(g)?.capped[0] = true;
            let last = lists1.uv_curves.last().cloned();
            let first = lists1.uv_curves.first().cloned();
            let mut caps = CurveLists::default();
            Self::cap_gap(
                k,
                approx_tol_3d,
                self.geom(g)?
                    .fillet_surface(None)?
                    .ok_or_else(|| broken_link(OP_FACE, GEOM_SURFACE_GONE))?,
                [
                    (last.as_ref(), OrientType::Opposite),
                    (first.as_ref(), OrientType::Opposite),
                ],
                &mut caps,
            )?;
            lists1.curves_3d.append(&mut caps.curves_3d);
            lists1.uv_curves.append(&mut caps.uv_curves);
            lists1.orients.append(&mut caps.orients);
        }

        // remove any degenerate curves added to the curve sequence. The rails' curves are
        // checked as they are pushed, but the side-edge join (p6) pushes a side edge's curve
        // unchecked, so an edge of the caller's fillet B-rep without a curve arrives here as
        // `None` (upstream dereferences it): the caller's set-up, not a defect. The list
        // keeps no edge ids, so the failure has no entity.
        for m in (0..lists1.curves_3d.len()).rev() {
            let degenerate = lists1
                .curves_3d
                .get(m)
                .and_then(Option::as_ref)
                .ok_or_else(|| SolidError::blend(OP_FACE, BlendFailure::EdgeWithoutCurve))?
                .is_degenerate(k, EFF_ZERO, None)?;
            if degenerate {
                lists1.curves_3d.remove(m);
                lists1.uv_curves.remove(m);
                lists1.orients.remove(m);
            }
        }

        // every curve left is there: the loop above errors on a missing one and only removes
        // entries, so the checked curves are carried on as they are
        let loop_curves: Vec<Curve> = core::mem::take(&mut lists1.curves_3d)
            .into_iter()
            .flatten()
            .collect();

        // set the number of curves forming this filletSurfaces boundary loop
        let curve_loops = vec![loop_curves.len()];

        // turn off UseUVCurves if any UVCurve array member is set to NULL
        if lists1.uv_curves.iter().any(Option::is_none) {
            use_uv_curves = false;
        }

        // Make a copy of each 3D & UV curve
        let mut curves_3d = Vec::new();
        let mut uv_curves = Vec::with_capacity(lists1.uv_curves.len());
        for (c, uv) in loop_curves.iter().zip(&lists1.uv_curves) {
            as_b_spline(c).ok_or_else(|| curve_without_net(OP_FACE, None, c))?;
            // (`Copy` keeps each kind `as_b_spline` accepts, so the copy is a B-spline
            // curve too)
            curves_3d.push(c.copy(k)?);

            // skip copying uvTrimCurves when not using them (each is there when they are
            // used: a missing one turned them off above)
            if use_uv_curves {
                uv_curves.extend(uv.clone());
            }
        }

        // Make Face: transfer the original surface only at the native call boundary.
        let region = brep.infinite_region();
        // The fork's (WR-697, 32fd80a): the face's edge uses keep these trim curves, the
        // fillet's own (each its edge's curve on this surface, made with it: a corner's
        // exact ones exactly), where upstream's MakeFaceWithCurves drops them and makes each
        // again later by projecting its edge's curve onto the surface.
        let keep_uv_curves = Some(true);
        if matches!(surface_backend, FaceSurfaceBackend::IndexedValue) {
            // Preserve the existing indexed value contract, including its cliff path.
            // This API does not provide shared source-surface/managed-face binding.
            let surface = self
                .geom(g)?
                .fillet_surface(None)?
                .ok_or_else(|| broken_link(OP_FACE, GEOM_SURFACE_GONE))?
                .clone();
            if use_uv_curves {
                let input = FaceCurvesInput {
                    loops: curve_loops,
                    curves_3d: Some(curves_3d.into_iter().map(Some).collect()),
                    uv_curves: Some(uv_curves),
                    orientations: lists1.orients,
                    loop_points: Vec::new(),
                };
                let key_of = env.key_of;
                make_face_with_curves(
                    k,
                    brep,
                    region,
                    input,
                    surface,
                    &uv_domain,
                    OrientType::Same,
                    keep_uv_curves,
                    &|face| key_of(EntityRef::Face(face)),
                    env,
                )?;
            } else {
                let input = TrimInput {
                    loop_counts: curve_loops,
                    curves: curves_3d,
                    orientations: lists1.orients,
                    loop_points: Vec::new(),
                    surface,
                    uv_domain,
                    surface_orientation: OrientType::Same,
                };
                trim_surface_with_model_space_curves(
                    k, brep, region, d3d_tol, input, true, false, false, env,
                )?;
            }
            return Ok(());
        }
        if use_uv_curves {
            let input = FaceCurvesInput {
                loops: curve_loops,
                curves_3d: Some(curves_3d.into_iter().map(Some).collect()),
                uv_curves: Some(uv_curves),
                orientations: lists1.orients,
                loop_points: Vec::new(),
            };
            let key_of = env.key_of;
            let face_ref = |f: FaceId| key_of(EntityRef::Face(f));
            let owned = self
                .geom_mut(g)?
                .fillet_surface
                .take()
                .ok_or_else(|| broken_link(OP_FACE, GEOM_SURFACE_GONE))?;
            let super::p1::FilletSurfaceStorage::Owned(surface) = owned else {
                // Earlier checked reads already reject a transferred surface.
                self.geom_mut(g)?.fillet_surface = Some(owned);
                return Err(SolidError::invalid_input(
                    OP_FACE,
                    "surface already transferred",
                ));
            };
            let mut transfer = crate::topology::brep::p6::FaceSurfaceTransfer::new(*surface);
            let status = make_face_with_curves_transfer(
                k,
                brep,
                region,
                input,
                &mut transfer,
                &uv_domain,
                OrientType::Same,
                keep_uv_curves,
                &face_ref,
                env,
                &mut NewFace::default(),
            );
            let installed = transfer.installed_face();
            let location = match transfer.into_location()? {
                crate::topology::brep::p6::FaceSurfaceLocation::Owned(surface) => {
                    super::p1::FilletSurfaceStorage::Owned(surface)
                }
                crate::topology::brep::p6::FaceSurfaceLocation::Installed(face) => {
                    debug_assert_eq!(installed, Some(face));
                    super::p1::FilletSurfaceStorage::ManagedFace {
                        body: key_of(EntityRef::Brep(crate::topology::BrepId::from_index(0))),
                        face,
                    }
                }
            };
            // Preserve the actual storage location even when construction failed.
            self.geom_mut(g)?.fillet_surface = Some(location);
            status?;
        } else {
            use crate::topology::trimming_tools::{
                trim_surface_with_model_space_curves_transfer, TrimCurvesInput,
                TrimSurfaceLocation, TrimSurfaceTransfer,
            };

            let input = TrimCurvesInput {
                loop_counts: curve_loops,
                curves: curves_3d,
                orientations: lists1.orients,
                loop_points: Vec::new(),
                uv_domain,
                surface_orientation: OrientType::Same,
            };
            let owned = self
                .geom_mut(g)?
                .fillet_surface
                .take()
                .ok_or_else(|| broken_link(OP_FACE, GEOM_SURFACE_GONE))?;
            let super::p1::FilletSurfaceStorage::Owned(surface) = owned else {
                self.geom_mut(g)?.fillet_surface = Some(owned);
                return Err(SolidError::invalid_input(
                    OP_FACE,
                    "surface already transferred",
                ));
            };
            let mut transfer = TrimSurfaceTransfer::new(*surface);
            let status = trim_surface_with_model_space_curves_transfer(
                k,
                brep,
                region,
                d3d_tol,
                input,
                &mut transfer,
                env,
            );
            self.geom_mut(g)?.fillet_surface = match transfer.into_location()? {
                TrimSurfaceLocation::Owned(surface) => {
                    Some(super::p1::FilletSurfaceStorage::Owned(surface))
                }
                TrimSurfaceLocation::Installed(face) => {
                    Some(super::p1::FilletSurfaceStorage::ManagedFace {
                        body: (env.key_of)(EntityRef::Brep(crate::topology::BrepId::from_index(0))),
                        face,
                    })
                }
                TrimSurfaceLocation::Destroyed => None,
            };
            status?;
        }

        Ok(())
    }

    /// `SmFilletGeom::CalcBlendingGeom`: the surface of a blending geometry: both
    /// blending rails are recomputed, resampled at ten arc-length steps in their UV
    /// curves and lifted again; then a ruled surface between the rails for a linear
    /// cross-section, else a 4-sided corner blend over the start cross-section, rail
    /// 0, the end cross-section and rail 1.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a rail that is not a blending rail; `SM_ERR_NULL_POINTER` for a
    /// missing solver, rail, curve, UV curve, face, surface or cross-section edge;
    /// those of the length, arc-length, interpolation, lift and surface creations and
    /// of `SmFilletEdge::CalcBlendingRail`.
    fn calc_blending_geom(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        solvers: &[FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        let sid = self
            .geom(g)?
            .fillet_solver()
            .ok_or_else(|| no_solver(OP_BLEND, g))?;
        let fil_solver = solver_of(solvers, sid, OP_BLEND)?;
        self.calc_blending_geom_of_solver(k, g, fil_solver, target)
    }

    /// [`FilletBrep::calc_blending_geom`] with the geometry's solver
    /// (`GetFilletSolver()`) given directly: for a caller that is that solver (the
    /// fillet solver's `CalcFilletGeom`, unit `blend.fillet_solver_p4`, whose
    /// geometries all name it). A geometry without a solver is still
    /// `SM_ERR_NULL_POINTER`.
    ///
    /// # Errors
    ///
    /// As [`FilletBrep::calc_blending_geom`].
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_blending_geom_of_solver(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        fil_solver: &FilletSolver,
        target: &mut Brep,
    ) -> Result<()> {
        if self.geom(g)?.fillet_solver().is_none() {
            return Err(no_solver(OP_BLEND, g));
        }
        let approx_tol_3d = fil_solver.approx_tol_3d;
        let tangency_tol_radians = fil_solver.tangency_tolerance;

        // Recreate each rail curve by sampling points evenly spaced in arc length
        // (m_vRails[i] is read as the loop reaches it: a failure on rail 0 comes first)
        let rail1 = self.resample_blending_rail(k, g, 0, approx_tol_3d, target)?;
        let rail2 = self.resample_blending_rail(k, g, 1, approx_tol_3d, target)?;

        // Create ruled surface if we have linear cross sections
        let fsg = fil_solver
            .fsg
            .ok_or_else(|| set_up(OP_BLEND, FilletSetUp::SurfaceGenerator, None))?;
        if fsg.fillet_surface_generator_type() == FilletSurfaceGeneratorType::Linear {
            let c1 = self
                .brep()
                .edge(rail1)?
                .curve
                .as_ref()
                .ok_or_else(|| broken_link(OP_BLEND, BLEND_RAIL_NO_CURVE))?;
            let c2 = self
                .brep()
                .edge(rail2)?
                .curve
                .as_ref()
                .ok_or_else(|| broken_link(OP_BLEND, BLEND_RAIL_NO_CURVE))?;
            let ruled = BSplineSurface::create_ruled_surface(
                as_b_spline(c1).ok_or_else(|| curve_without_net(OP_BLEND, Some(rail1), c1))?,
                as_b_spline(c2).ok_or_else(|| curve_without_net(OP_BLEND, Some(rail2), c2))?,
                SurfParamType::V,
            )?;
            self.geom_mut(g)?
                .set_fillet_surface(Some(Surface::from(ruled)));
            return Ok(());
        }

        // Find 2 side edges (with type SM_FE_CROSS_SECTION)
        let cross_section_at =
            |fb: &Self, v: Option<VertexId>| -> Result<(VertexId, Option<EdgeId>)> {
                let v = v.ok_or_else(|| {
                    set_up(
                        OP_BLEND,
                        FilletSetUp::EdgeVertices,
                        Some(EntityRef::Edge(rail1)),
                    )
                })?;
                for e in vertex::edges(fb.brep(), v, None)? {
                    if fb.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::CrossSection {
                        return Ok((v, Some(e)));
                    }
                }
                Ok((v, None))
            };
        let start_vert = edge::vertex(self.brep(), rail1)?;
        let (start_v, start_edge) = cross_section_at(self, start_vert)?;
        let end_vert = edge::other_vertex(self.brep(), rail1, start_vert)?;
        let (end_v, end_edge) = cross_section_at(self, end_vert)?;
        let start_edge = start_edge.ok_or_else(|| {
            set_up(
                OP_BLEND,
                FilletSetUp::VertexCrossSection,
                Some(EntityRef::Vertex(start_v)),
            )
        })?;
        let end_edge = end_edge.ok_or_else(|| {
            set_up(
                OP_BLEND,
                FilletSetUp::VertexCrossSection,
                Some(EntityRef::Vertex(end_v)),
            )
        })?;

        let fil_edges = [start_edge, rail1, end_edge, rail2];
        let orients = [
            OrientType::Opposite,
            OrientType::Same,
            OrientType::Same,
            OrientType::Opposite,
        ];
        let mut ordered_uv: Vec<Option<BSplineCurve>> = Vec::new();
        let mut ordered_3d: Vec<BSplineCurve> = Vec::new();
        let mut ordered_surfs: Vec<Option<&Surface>> = Vec::new();
        for &fe in &fil_edges {
            // pMateEU is dereferenced only for the rails
            let (prim, mate) = self.prim_and_opt_mate(fe, OP_BLEND)?;
            let (ps_curve, base_surface) = match self.fillet_edge(fe)?.fillet_edge_type() {
                FilletEdgeType::BlendingRail
                | FilletEdgeType::RailRailInterpolation
                | FilletEdgeType::SetbackRail => {
                    let mate = mate.ok_or_else(|| {
                        set_up(
                            OP_BLEND,
                            FilletSetUp::PrimaryEdgeUseMate,
                            Some(EntityRef::Edge(fe)),
                        )
                    })?;
                    let face = self.fillet_edge(fe)?.original_face().ok_or_else(|| {
                        set_up(
                            OP_BLEND,
                            FilletSetUp::OriginalFace,
                            Some(EntityRef::Edge(fe)),
                        )
                    })?;
                    (
                        eu1::uv_trim_curve(self.brep(), mate)?.0,
                        target.face(face)?.surface.as_ref(),
                    )
                }
                // Only the two cross-sections reach this arm: `cross_section_at` picks
                // `start_edge`/`end_edge` by `FilletEdgeType::CrossSection`, and
                // `resample_blending_rail` refuses a rail that is not a `BlendingRail`
                // (`RailNotBlending`), so `rail1`/`rail2` always take the arm above.
                // The missing link here is therefore always a cross-section's geometry.
                // (A rail's 3D curve cannot be missing below either: the resampling has
                // just stored the lifted curve on it.)
                _ => {
                    let fg = self.fillet_edgeuse(prim)?.fillet_geom().ok_or_else(|| {
                        set_up(
                            OP_BLEND,
                            FilletSetUp::CrossSectionGeom,
                            Some(EntityRef::Edgeuse(prim)),
                        )
                    })?;
                    (
                        eu1::uv_trim_curve(self.brep(), prim)?.0,
                        self.geom(fg)?.fillet_surface(None)?,
                    )
                }
            };
            ordered_uv.push(ps_curve.and_then(as_b_spline).cloned());
            let c = self
                .brep()
                .edge(fe)?
                .curve
                .as_ref()
                .ok_or_else(|| edge_without_curve(OP_BLEND, fe))?;
            ordered_3d.push(
                as_b_spline(c)
                    .ok_or_else(|| curve_without_net(OP_BLEND, Some(fe), c))?
                    .clone(),
            );
            ordered_surfs.push(base_surface);
        }
        let nets: Vec<Option<BlendNeighbour<'_>>> = ordered_surfs
            .iter()
            .map(|s| s.map(|surface| BlendNeighbour { surface }))
            .collect();
        let surfaces = BSplineSurface::create_corner_blend(
            k,
            &ordered_3d,
            &orients,
            &ordered_uv,
            &nets,
            approx_tol_3d,
            tangency_tol_radians,
            false,
        )?;
        let first = surfaces
            .into_iter()
            .next()
            .ok_or_else(|| broken_link(OP_BLEND, CORNER_BLEND_EMPTY))?;
        self.geom_mut(g)?
            .set_fillet_surface(Some(Surface::from(first)));
        Ok(())
    }
}
