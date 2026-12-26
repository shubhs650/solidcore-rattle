// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::p3::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::p3::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use crate::blend::fillet_corner::p1::keeping_cause;
use crate::blend::fillet_executive::p1::ExecutiveObjects;
use crate::blend::fillet_executive::session::ball_regular::{BallCheck, BallStation};
use crate::blend::fillet_geom::p1::{FilStatus, FilletCornerType, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p5::RailsFit;
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::error::blend::{BlendFailure, SolverFailure};
pub(crate) use crate::error::blend::{FitKind, FitSize, NoRoomReason};
use crate::error::{Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::c_general;
use crate::geom::object::NotifyOperation;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{Point3, BIG_DOUBLE};
use crate::topology::proto_topology::p1::CopyBrepMap;

/// Actual face-selection capabilities, sharing the executive's ordered loop.
pub trait OriginalSurfaceTrimAccess<O: Copy + Ord, F> {
    /// Retained geometries of the actual solver, in order.
    fn original_trim_geometries(&self, solver: O) -> Result<Vec<O>>;
    /// Execute one geometry's selection with the caller's existing marks and outputs.
    fn original_trim_geometry(
        &mut self,
        k: &mut Kernel,
        geom: O,
        kept: &mut Vec<F>,
        deleted: &mut Vec<F>,
        executive: &mut FilletExecutive<O>,
    ) -> Result<()>;
}

/// Executive member state consumed by p3, co-ported from p1. This is not the
/// constructor: p1 must supply its constructor/setup defaults and intersector.
#[derive(Debug, Clone)]
#[allow(clippy::struct_excessive_bools)] // the executive's boolean members, as upstream's
pub struct FilletExecutive<O> {
    /// `m_vFilletedVertices`, in first-insertion order (a null vertex is retained).
    pub filleted_vertices: Vec<Option<O>>,
    /// `m_pTargetBrep`.
    pub target: Option<O>,
    /// `m_pFilletBrep`.
    pub fillet: Option<O>,
    /// `m_vFilletCorners` in upstream order.
    pub corners: Vec<O>,
    /// `m_vFilletSolvers` in upstream order.
    pub solvers: Vec<O>,
    /// `m_vTopoEdges` (fillet edges until replaced by actual B-rep edges).
    pub topo_edges: Vec<Option<O>>,
    /// `m_pAttributeE`.
    pub edge_attribute: Option<O>,
    /// `m_bIsInitialized`.
    pub initialized: bool,
    /// The five operation switches.
    pub options: ExecutionOptions,
    /// `m_sErrorInfo`.
    pub error: ErrorInfo<O>,
    /// The inherited `m_vTI`; this is the existing intersector type.
    pub intersector: TopologyIntersector<O>,
    /// Inherited `m_sIntersectionEdges` (null casts retained).
    pub intersection_edges: Vec<Option<O>>,
    /// Inherited `m_sIntersectionVertices` (null casts retained).
    pub intersection_vertices: Vec<Option<O>>,
    /// `m_sLawSequenceEdgeList`: the edge sequences `CreateSequenceOfLaws` set up, each
    /// in order (added by `blend.fillet_executive_p2`).
    pub law_sequence_edges: Vec<Vec<O>>,
    /// `m_pPseudoBrep`: the fillet B-rep of fillet edges and vertices (added by
    /// `blend.fillet_executive_p1`).
    pub pseudo_brep: Option<O>,
    /// `m_vFSGs`: the fillet surface generators the executive owns (added by
    /// `blend.fillet_executive_p1`).
    pub surface_generators: Vec<O>,
    /// `m_vVertexCornerMap`: one pending-list or completed-corner slot per vertex.
    /// A null vertex is retained as `None`, matching native loader ordering.
    pub vertex_corner_map: BTreeMap<Option<O>, VertexEntry<O>>,
    /// `m_vEdgeuseSolverMap`: the fillet solver of each filleted edge use (added by
    /// `blend.fillet_executive_p1`; `blend::fillet_corner::p3::FilletExecutiveData`
    /// holds the same map over typed ids).
    pub edgeuse_solver_map: BTreeMap<O, O>,
    /// `m_pSelfIntersectionHandler` (added by `blend.fillet_executive_p1`).
    pub self_intersection_handler: Option<O>,
    /// `m_bMarkCornerPatches` (the fork's, tangency-labs/smlib `60af574`; `FALSE` from
    /// the constructor): `DoFilleting` tags each face of a set-back corner's patch with
    /// an `SM_AI_FILLET_CORNER_FACE` mark naming the corner before the merge.
    pub mark_corner_patches: bool,
    /// `m_bCliffOverflow` (the fork's, WR-631, tangency-labs/smlib@8ba4667; `FALSE` from
    /// the constructor and `SetFilletParameters`): a convex blend's rail leaves its face
    /// across a cliff; the blend is built on its faces' continuations and the material it
    /// removes is subtracted from the target.
    pub cliff_overflow: bool,
    /// Not the fork's (SolidCraft #27668; empty from the constructor): the solvers whose
    /// blend has a rail that runs off its face past the far end of the face's side at an
    /// Nx1 end of mixed convexity ([`SolverGeometryAccess::geometry_mixed_end_run`]), each
    /// with that run. Noted by `choose_cliff_overflow`, on the rails as traced, for the
    /// refusals of a blend that then does not build or trim.
    pub end_runs: Vec<(O, EndRun<O>)>,
    /// Rail crossings on continued walls, retained with the solver that supplied them.
    pub continued_cliffs:
        BTreeMap<O, Vec<(crate::topology::EdgeId, crate::topology::FaceId)>>,
    /// `m_vOpenEnds` (the fork's, WR-631): the fillet's ends the Nx1 corner there left
    /// uncut, in a cliff overflow.
    pub open_ends: Vec<OpenEnd<O>>,
    /// `m_bOverflowFirst` (the fork's, WR-634, tangency-labs/smlib@241f7ba; `FALSE` from
    /// the constructor, kept by `SetFilletParameters`): when blends of several edges
    /// overflow across cliffs (and none of the cliff overflow's refusals applies),
    /// `CreateFilletBrep` stops after classifying the rails, building nothing, with
    /// `FilletErrorType::OverflowFirst` and [`Self::overflow_edges`]: the caller blends
    /// the edges that overflow on their own first, then what is left of the others.
    pub overflow_first: bool,
    /// `m_bClassifyOnly` (the fork's, WR-634; `FALSE` from the constructor, kept by
    /// `SetFilletParameters`): `CreateFilletBrep` always stops after classifying the
    /// rails, building nothing, with `FilletErrorType::OverflowFirst` and
    /// [`Self::overflow_edges`] the edges whose blends overflow (possibly none). Acts only
    /// with the flags of [`Self::overflow_first`].
    pub classify_only: bool,
    /// Not upstream (#10876; `false` from the constructor): the session is the blend
    /// corner's Roll-over's second pass, the concave chain
    /// ([`crate::blend::blend_corner::rollover`]): its concave overflow across the cliff is
    /// accepted (`choose_cliff_overflow`) and built as a cliff overflow.
    pub roll_over_pass: bool,
    /// Not upstream (`false` from the constructor): the session builds the pieces of edges
    /// split where their ball's contact crosses a tangent seam
    /// ([`crate::blend::contact_crossings`]; `FilletSession::set_seam_split`): its solvers are
    /// marked so ([`crate::blend::fillet_solver::p1::FilletSolver::seam_split`]).
    pub seam_split: bool,
    /// Not upstream (owner 2026-12-06; `true` from the constructor): a concave blend whose
    /// rail runs off its face across convex rims is trimmed by the planar walls beyond them
    /// (`FilletSession::set_concave_overflow_trim`).
    pub concave_overflow_trim: bool,
    /// A lone round bigger than a face beside its edge keeps that face's far edge, ending on
    /// it, where it rolled past it on the face continued and swallowed it (#30466); off (the
    /// default, so a session nobody asks rolls past, as designs saved before the option do):
    /// rolls past (`FilletSession::set_keep_edges`).
    pub keep_edges: bool,
    /// Not upstream (tangency-labs/solidcraft#34108): an Nx1 End whose two side edges lie on
    /// two faces meeting at the vertex along a straight notch edge is built split along the
    /// notch's line, each part of its cap on its own face
    /// (`FilletSession::set_split_ends_at_notches`).
    pub split_ends_at_notches: bool,
    /// Not upstream (tangency-labs/solidcraft#36577): the solvers' approximation tolerance
    /// times this, 1 from the constructor (`FilletSession::set_tolerance_factor`).
    pub tolerance_factor: f64,
    /// Not upstream (`false` from the constructor): set by `choose_cliff_overflow`
    /// when a blend's rails took the trim of [`Self::concave_overflow_trim`]
    /// (`FilletSession::took_concave_overflow_trim`).
    pub took_concave_overflow_trim: bool,
    /// `m_vOverflowEdges` (the fork's, WR-634; cleared by `SetFilletParameters`): the
    /// edges of the blends that overflow, in solver order, when stopped so.
    pub overflow_edges: Vec<O>,
    /// `m_vMitredEdges` (the fork's, WR-634, tangency-labs/smlib@9ba2b12; cleared by
    /// `SetFilletParameters`): when stopped for overflow first, the edges of each two
    /// blends mitred at a face's concave corner (an Nx2 corner whose
    /// [`crate::blend::fillet_corner::p3::FilletCorner::mitre`] is set), two by two, in
    /// corner order.
    pub mitred_edges: Vec<O>,
    /// Edges whose ends must stay in the same overflow pass. One section runs
    /// past the other's corner and would change its end boundary if built first.
    pub overflow_end_pairs: Vec<[O; 2]>,
    /// `m_vFanSplitPoints` (the fork's, WR-665, tangency-labs/smlib@e418750; cleared by
    /// `JoinBlendedVertexFans` and when `SetFilletParameters` changes the target, kept
    /// across another preparation of the same target, which the fork clears): where a blended edge's vertex the body touches itself at
    /// was split into one vertex per fan (`SplitBlendedVertexFans`), for
    /// `JoinBlendedVertexFans`.
    pub fan_split_points: Vec<Point3>,
    /// `m_vEarlierPassFaces` (the fork's, tangency-labs/smlib@9822462, smlib#130; empty
    /// from the constructor, kept by `SetFilletParameters`): the faces an earlier pass of
    /// the same blend made (the rounds that overflow go first), added by
    /// `AddEarlierPassFace`. An edge of theirs that a later round runs on into is no
    /// partial tangent chain's end (`EndAtSmoothVertex`).
    pub earlier_pass_faces: Vec<O>,
    /// `m_dFitRadius` (the fork's, tangency-labs/smlib a3d6d81; `-1` from the
    /// constructor): with a refusal as too large ([`FilletErrorType::NoRoom`]), the largest
    /// size that builds, of kind [`Self::fit_kind`]: `> 0`, `0` when none does, `< 0` when
    /// not known (a radius law, a cause with no size). Read it with [`Self::fit_size`].
    pub fit_radius: f64,
    /// `m_pFitEdge`: the blended edge [`Self::fit_radius`] is for.
    pub fit_edge: Option<O>,
    /// `m_lFitKind`: what [`Self::fit_radius`] sizes.
    pub fit_kind: FitKind,
    /// Not the fork's (SolidCraft #27832): the open bound [`Self::fit_radius`] was taken from
    /// (`NoteOpenFit`'s `dLimit`, in the fit's own units), before the fit margin came off it;
    /// `< 0` where the fit is no open bound less its margin. Read it with
    /// [`Self::fit_open_limit`].
    pub fit_open_limit: f64,
    /// `m_dFitSetBack` (the fork's, smlib#104 f1d81f4; `-1` from the constructor): with a
    /// setback corner refused as too short for a convex fill ([`FilletErrorType::NoRoom`]),
    /// the least setback that builds one: `> 0`, `0` when none does, `< 0` when not that
    /// cause (`NoteFitSetBack`).
    pub fit_setback: f64,
    /// Not upstream (#15906): set while the rails' classification recomputes the edges of
    /// the corners it adjusted (`classify_solver_rails_with_adjusted`), the pass an End at a
    /// smooth vertex that waited for the rails' rollover is built in. An End that would wait
    /// again then has no later pass to build its edges, so it fails instead.
    pub rollover_adjusting: bool,
    /// Not the fork's (#29989): a refusal of a rail below the solvers' resolution
    /// ([`NoRoomReason::RailBelowResolution`]) held back while the blend is built fitted at
    /// the part's own tolerance, with the refusal's record as it stood. The filleting puts
    /// it back if that build fails or its result fails the level-2 check.
    pub rail_retry: Option<RailRetry<O>>,
    /// Not the fork's: set where [`Self::refuse_polygons_taken_whole`] refused blends that
    /// take a polygon face whole at its limit, every such face's blends within the edge's
    /// tolerance of the size that leaves a point or a segment of it (not past it). There the
    /// face's limiting topology is what the blends build: each blend alone, the bodies
    /// intersected (the caller's to build: the session reads it with
    /// [`super::session::FilletSession::polygons_taken_at_their_limit`]).
    pub polygons_at_their_limit: bool,
    /// Not the fork's: set where the blends take some polygon face nearly whole, within the
    /// fit margin of its limit but past the tolerance under it, and none past it: the face is
    /// kept, a strip narrower than the margin, which the traced build may fail to make. The
    /// caller then builds each blend alone and intersects the bodies, keeping that strip
    /// ([`super::session::FilletSession::polygons_near_their_limit`]).
    pub polygons_near_their_limit: bool,
}

impl<O: Copy> FilletExecutive<O> {
    /// `NoteFitRadius(dRadius, pEdge, lKind)` (the fork's): a refusal's largest size that
    /// builds, for the blend of `edge`.
    pub fn note_fit_radius(&mut self, radius: f64, edge: Option<O>, kind: FitKind) {
        self.fit_radius = radius;
        self.fit_edge = edge;
        self.fit_kind = kind;
        self.fit_open_limit = -1.0;
    }

    /// Not the fork's (SolidCraft #27832): the open bound the noted fit is a margin under
    /// ([`Self::note_open_fit`]): no size at or past it builds, and the sizes between the fit
    /// and it may. A zero margin keeps the bound equal to the estimate.
    /// `None` where no geometric bound was noted.
    #[must_use]
    pub fn fit_open_limit(&self) -> Option<f64> {
        (self.fit_radius >= 0.0
            && self.fit_open_limit > 0.0
            && self.fit_open_limit >= self.fit_radius)
            .then_some(self.fit_open_limit)
    }

    /// The largest size that builds the refused blend, when the refusal's cause has one
    /// (`m_dFitRadius >= 0`, as the fork's capi `smlib_blend_fit_size` reads it).
    #[must_use]
    pub fn fit_size(&self) -> Option<FitSize<O>> {
        (self.fit_radius >= 0.0).then_some(FitSize {
            size: self.fit_radius,
            edge: self.fit_edge,
            kind: self.fit_kind,
        })
    }
}

impl<O: ClassObject + SolutionObject + Ord + 'static> FilletExecutive<O> {

    /// Notes a corner's failure (`SM_FILERR_VERTEX_PROBLEM`) and returns the executive's
    /// failure, keeping `cause`, the error of the corner's stage that failed.
    pub fn record_corner_failure(
        &mut self,
        view: CornerView<O>,
        comment: &str,
        cause: SolidError,
    ) -> Result<()> {
        self.note_corner_failure(view, comment);
        Err(failure_after(cause))
    }

    /// Notes a corner's failure (`SM_FILERR_VERTEX_PROBLEM`) in the error info: the corner,
    /// its vertex and `comment`.
    pub fn note_corner_failure(&mut self, view: CornerView<O>, comment: &str) {
        self.error.code = 3; // SM_FILERR_VERTEX_PROBLEM
        self.error.status = 2; // SM_FIL_FAILURE
        self.error.corner_type = view.corner_type;
        self.error.vertex = view.vertex;
        if !self.error.surfaces.contains(&None) {
            self.error.surfaces.push(None);
        }
        self.error.fillet_vertices = [None, None];
        self.error.comment = comment.into();
        self.error.entity_name = view.name;
    }

    /// Notes a solver's failure (`SM_FILERR_EDGE_PROBLEM`) and returns the executive's
    /// failure, keeping `cause`, the error of the solver's stage that failed.
    pub fn record_solver_failure(
        &mut self,
        edge: O,
        status: i32,
        comment: &str,
        cause: SolidError,
    ) -> Result<()> {
        self.error.edge = Some(edge);
        self.error.code = 4; // SM_FILERR_EDGE_PROBLEM
        self.error.status = status;
        self.error.comment = comment.into();
        Err(failure_after(cause))
    }

    /// `NoteError(NoRoom, comment)` (`NoRoom` is not an upstream code), then `SM_ERR`; the
    /// error info also names the refusal (`reason`, not upstream).
    pub fn record_no_room(&mut self, reason: NoRoomReason, comment: &str) -> Result<()> {
        // The generic NoteError overload changes exactly these two members.
        self.error.code = FilletErrorType::NoRoom as i32;
        self.error.comment = comment.into();
        self.error.no_room = Some(reason);
        self.error.no_room_without_site = true;
        Err(failure())
    }

    /// Not the fork's (#29989): puts back the refusal [`Self::rail_retry`] held, with the
    /// error record as it found it, as [`Self::refuse_rails_below_resolution`] would have
    /// made it then.
    ///
    /// # Errors
    /// The refusal.
    pub fn refuse_held_rail(&mut self, held: RailRetry<O>) -> Result<()> {
        self.error = held.error;
        self.fit_setback = held.fit_setback;
        self.refuse_rail_below_resolution(held.rail, held.edge)
    }

    /// The refusal of `rail`, of the solver blending `edge`: past its arc's axis
    /// ([`NoRoomReason::RailPastAxis`]) or below the part's resolution
    /// ([`NoRoomReason::RailBelowResolution`]), noting its fit.
    ///
    /// # Errors
    /// The refusal.
    pub fn refuse_rail_below_resolution(
        &mut self,
        rail: crate::blend::fillet_exact::RailBelowResolution,
        edge: Option<O>,
    ) -> Result<()> {
        let g = |x: f64| c_general(x, 0, 7);
        self.note_fit_radius(rail.fit, edge, FitKind::Radius);
        if rail.past_axis {
            return self.record_no_room(
                NoRoomReason::RailPastAxis,
                &format!(
                    "Fillet Error: a rail of the blend would lie on the far side of its arc's axis, its section through the axis: the blend is wider than the face it rolls on allows. A size of at most {} keeps the rail on the edge's side, closing it to a point at that size",
                    g(rail.point_size)
                ),
            );
        }
        self.record_no_room(
            NoRoomReason::RailBelowResolution,
            &format!(
                "Fillet Error: a rail of the blend would be an arc whose ends are {} apart, within the part's resolution {}: they would be one vertex. The part resolves the rail below {}, and at exactly {} it closes to a point",
                g(rail.chord),
                g(rail.resolution),
                g(rail.fit),
                g(rail.point_size)
            ),
        )
    }

    /// Select faces in native solver and geometry order under the caller's live mark scope.
    ///
    /// # Errors
    /// The first geometry failure; previously accumulated faces and marks remain.
    pub fn select_original_surfaces<F>(
        &mut self,
        k: &mut Kernel,
        access: &mut impl OriginalSurfaceTrimAccess<O, F>,
        kept: &mut Vec<F>,
        deleted: &mut Vec<F>,
    ) -> Result<()> {
        let mut index = 0;
        while let Some(solver) = self.solvers.get(index).copied() {
            for geom in access.original_trim_geometries(solver)? {
                access.original_trim_geometry(k, geom, kept, deleted, self)?;
            }
            index += 1;
        }
        Ok(())
    }
}
