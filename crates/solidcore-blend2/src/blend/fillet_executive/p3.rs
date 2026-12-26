// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::p3::*;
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

pub const OP: &str = "blend::fillet_executive::p3";

/// `smos_Max` of two doubles.
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `FILEXEC_ERR` (`SM_ERR`): a step of the executive failed; the executive's error info
/// says which.
pub fn failure() -> SolidError {
    SolidError::blend(OP, BlendFailure::ExecutiveStepFailed)
}

/// `SM_ERR_NULL_POINTER` (upstream's `NER`): the executive is run with no target body.
pub fn no_target() -> SolidError {
    Failure::new(OP, BlendFailure::TargetNotGiven)
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}

/// Whether `e` is the closed-solid orientation's "face uses gathered from both sides"
/// failure ([`crate::error::topology::TopologyFailure::GatheredBothSides`]).
pub fn gathered_both_sides(e: &SolidError) -> bool {
    matches!(
        e.topology_failure(),
        Some(crate::error::topology::TopologyFailure::GatheredBothSides)
    )
}

pub fn ignore<T>(result: Result<T>) -> Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(error) if error.is_unported_or_cancelled() => Err(error),
        Err(_) => Ok(None),
    }
}

/// [`ignore`] of a stage whose failure the executive reports with a failure of its own,
/// keeping the stage's error for that failure's cause ([`failure_after`], #13790): an
/// unported call, a cancellation, unavailable face trims or a certificate past its budget
/// ([`SolidError::is_unported_or_cancelled`], of the stage's error itself, never of its
/// causes) is passed on; any other error is the inner `Err` where [`ignore`] gives `None`.
pub fn caught<T>(result: Result<T>) -> Result<Result<T>> {
    match result {
        Ok(value) => Ok(Ok(value)),
        Err(error) if error.is_unported_or_cancelled() => Err(error),
        Err(error) => Ok(Err(error)),
    }
}

/// [`caught`] of a corner's vertex geometry, except that a refusal the corner made, with
/// its typed cause ([`crate::error::blend::BlendFailure::NoRoom`], its error info and fit
/// noted by the corner), is passed on as it is, as a corner refused at its topology keeps
/// its reason (not the fork's, #17224). Only the stage's error itself is matched: a refusal
/// among its causes is kept as the cause of the corner's failure, not passed on.
pub fn caught_but_refusal(result: Result<()>) -> Result<Result<()>> {
    match result {
        Err(error) if matches!(error.blend_failure(), Some(BlendFailure::NoRoom(_))) => Err(error),
        result => caught(result),
    }
}

/// [`failure`] keeping `cause`, the error of the stage that failed (guide rule 6, #13790):
/// the same operation, phrase and status.
/// (not the fork's, solidcraft#25137) Whether `e`, or an error it was caused by, is a rail's
/// trim whose ends passed each other ([`BlendFailure::RailEndsCross`]).
pub fn rail_ends_crossed(e: &SolidError) -> bool {
    let mut at = Some(e);
    while let Some(e) = at {
        if matches!(e.blend_failure(), Some(BlendFailure::RailEndsCross { .. })) {
            return true;
        }
        at = e.cause();
    }
    false
}

pub fn failure_after(cause: SolidError) -> SolidError {
    keeping_cause(failure(), cause)
}

/// The initialized error-info members p3 reads or writes. Corner kinds use the
/// shared upstream enum; the other numeric enum values are `SmFilletErrorType`,
/// `SmFilStatus` and `SmFilletEdgeType`.
#[derive(Debug, Clone, PartialEq)]
pub struct ErrorInfo<O> {
    /// `m_eErrorCode`.
    pub code: i32,
    /// `m_eFilletStatus`.
    pub status: i32,
    /// `m_eCornerType`.
    pub corner_type: FilletCornerType,
    /// `m_eEdgeType`.
    pub edge_type: i32,
    /// `m_pFilExec` (identity supplied by the executive owner).
    pub executive: Option<O>,
    /// `m_pFilletedVertex`.
    pub vertex: Option<O>,
    /// `m_pFilletedEdge`.
    pub edge: Option<O>,
    /// `m_pSideFace` (not copied by operator=).
    pub side_face: Option<O>,
    /// `m_pEndFace`.
    pub end_face: Option<O>,
    /// `m_pFilletVertex1/2` (not copied by operator=).
    pub fillet_vertices: [Option<O>; 2],
    /// `m_pFilletSurfaces`, including null entries.
    pub surfaces: Vec<Option<O>>,
    /// `m_pFilletEdges`, including null entries.
    pub edges: Vec<Option<O>>,
    /// `m_pFilletCurves` (not copied by operator=).
    pub curves: Vec<Option<O>>,
    /// `m_vLocation` (not copied by operator=).
    pub location: Option<Point3>,
    /// `m_cComment` (not copied by operator=).
    pub comment: String,
    /// `m_cEntityName` (not copied by operator=).
    pub entity_name: String,
    /// Not upstream: the refusal that noted [`FilletErrorType::NoRoom`], set with that code
    /// (read it with [`ErrorInfo::no_room_reason`], which ignores it under any other code).
    pub no_room: Option<NoRoomReason>,
    /// Not upstream: the [`FilletErrorType::NoRoom`] code was noted by the generic
    /// `NoteError(code, comment)` overload, which names no site, so the vertex, edge,
    /// faces and location left in the record are an earlier failure's (e.g. a corner noted
    /// unsupported before). A note that names a site clears it. Read only under that code
    /// (`FilletSession::error_site`).
    pub no_room_without_site: bool,
    /// Not upstream: the error of the classification that failed at the vertex noted with
    /// [`FilletErrorType::CornerUnsupported`], which is why no corner was made there (read
    /// it with [`ErrorInfo::unsupported_corner_cause`], which ignores it under any other
    /// code). Every note clears it, so a later note under the same code (a corner's own
    /// refusal, a setback not built) never reads as caused by an earlier classification;
    /// only the executive's note of the unsupported corner sets it, after its note.
    pub corner_cause: Option<SolidError>,
}

impl<O> Default for ErrorInfo<O> {
    fn default() -> Self {
        Self {
            code: 0,
            status: 0,
            corner_type: FilletCornerType::Unknown,
            edge_type: FilletEdgeType::Unknown as i32,
            executive: None,
            vertex: None,
            edge: None,
            side_face: None,
            end_face: None,
            fillet_vertices: [None, None],
            surfaces: Vec::new(),
            edges: Vec::new(),
            curves: Vec::new(),
            location: None,
            comment: "<no comment>\n".into(),
            entity_name: "\n".into(),
            no_room: None,
            no_room_without_site: false,
            corner_cause: None,
        }
    }
}

impl<O: Copy> ErrorInfo<O> {
    pub fn assign(&mut self, source: &Self) {
        self.code = source.code;
        self.status = source.status;
        self.corner_type = source.corner_type;
        self.edge_type = source.edge_type;
        self.executive = source.executive;
        self.end_face = source.end_face;
        self.edge = source.edge;
        self.vertex = source.vertex;
        self.surfaces.clone_from(&source.surfaces);
        self.edges.clone_from(&source.edges);
        // (not upstream: the refusal goes with the code it explains)
        self.no_room = source.no_room;
        self.no_room_without_site = source.no_room_without_site;
        self.corner_cause.clone_from(&source.corner_cause);
    }
}

impl<O> ErrorInfo<O> {
    /// The refusal behind a [`FilletErrorType::NoRoom`] code (not upstream, #960); `None`
    /// under any other code.
    #[must_use]
    pub fn no_room_reason(&self) -> Option<NoRoomReason> {
        if self.code == FilletErrorType::NoRoom as i32 {
            self.no_room
        } else {
            None
        }
    }

    /// The error that left the noted vertex without a corner, where its classification
    /// failed (not upstream); `None` under any code but
    /// [`FilletErrorType::CornerUnsupported`].
    #[must_use]
    pub fn unsupported_corner_cause(&self) -> Option<&SolidError> {
        if self.code == FilletErrorType::CornerUnsupported as i32 {
            self.corner_cause.as_ref()
        } else {
            None
        }
    }
}

/// The executive's independent control switches; p1 setup determines their values.
#[derive(Debug, Clone, Copy)]
#[allow(clippy::struct_excessive_bools)] // independent controls, five of them upstream's
pub struct ExecutionOptions {
    /// `m_bDoPiecewiseMerge`.
    pub piecewise_merge: bool,
    /// `m_bDoTopologyInsertion`.
    pub topology_insertion: bool,
    /// `m_bDoGlobalMerge`.
    pub global_merge: bool,
    /// `m_bDoTrimming`.
    pub trimming: bool,
    /// `m_bDoClassification`.
    pub classification: bool,
    /// Not upstream (solidcraft#36960): keep the pins and holes standing in
    /// the band of a concave round too
    /// ([`FilletSession::set_keep_features_in_fills`](super::session::FilletSession::set_keep_features_in_fills)).
    pub keep_in_fills: bool,
}

impl Default for ExecutionOptions {
    /// The five switch defaults of the upstream executive constructor.
    fn default() -> Self {
        Self {
            piecewise_merge: false,
            topology_insertion: true,
            global_merge: false,
            trimming: true,
            classification: true,
            keep_in_fills: false,
        }
    }
}

/// The native vertex map's pending solver edge uses or completed corner.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VertexEntry<O> {
    /// Edge uses collected by `LoadFilletSolver`, in native insertion order.
    SolverEdgeuses(Vec<O>),
    /// The corner that replaced the pending list.
    Corner(O),
}

/// Not the fork's (#29989): a held-back refusal of a rail below the solvers' resolution
/// ([`FilletExecutive::rail_retry`]).
#[derive(Debug, Clone)]
pub struct RailRetry<O> {
    /// The least fit of the refused rails, judged at the solvers' own resolution.
    pub rail: crate::blend::fillet_exact::RailBelowResolution,
    /// The blended edge of that rail's solver.
    pub edge: Option<O>,
    /// The error record as the refusal found it.
    pub error: ErrorInfo<O>,
    /// [`FilletExecutive::fit_setback`] as the refusal found it.
    pub fit_setback: f64,
}

/// `SmFilletExecutive::SmFilletOpenEnd` (the fork's, WR-631): an end of a fillet the Nx1
/// corner there left uncut, its rails missing its side edges, in a cliff overflow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OpenEnd<O> {
    /// `m_pSolver`: the solver of the filleted edge.
    pub solver: O,
    /// `m_pVertex`: the edge's vertex at that end.
    pub vertex: O,
    /// `m_pEndFace`: the face whose surface's continuation cuts the fillet off there.
    pub end_face: O,
    /// Not the fork's (WR-674): the
    /// fillet is cut off by its section through the vertex, the plane normal to the
    /// filleted edge there, not by `end_face` (then one of the filleted edge's faces).
    pub section: bool,
}

/// Error-only corner metadata, requested only after a corner operation fails.
#[derive(Debug, Clone)]
pub struct CornerView<O> {
    /// `GetFilletedVertex()`; failure reporting accepts null.
    pub vertex: Option<O>,
    /// `GetCornerType()`.
    pub corner_type: FilletCornerType,
    /// `GetName(sBuff, SM_TBLOCK_SIZE)`.
    pub name: String,
}

/// Metadata of a recorded fillet edge, owned by fillet-geometry p2.
#[derive(Debug, Clone, Copy)]
pub struct TopoEdgeView<O> {
    /// `GetFilletEdgeType() == SM_FE_ON_EDGE`.
    pub on_edge: bool,
    /// Whether `GetCurve()` is non-null.
    pub has_curve: bool,
    /// `m_pFilletBrepEdge1`.
    pub brep_edge: Option<O>,
}

/// Stitch outputs read by this executive. Ordinary errors must still preserve the
/// counts already written by C++; `Unported` remains a `Result` error.
#[derive(Debug, Clone)]
pub struct StitchAttempt {
    /// `eStat` converted to a Rust error, if any.
    pub status: Option<SolidError>,
    /// `lNumStitched`.
    pub stitched: u64,
    /// `lNumLamina`.
    pub lamina: u64,
    /// `dMaxVGap`.
    pub max_vertex_gap: f64,
    /// `dMaxEGap`.
    pub max_edge_gap: f64,
}

impl StitchAttempt {
    /// The attempt a `SmBrep::StitchFaces` call ([`crate::topology::brep::p4::stitch_faces`])
    /// reports: its counts and gaps, or its failure as `status` with zero counts and
    /// gaps (the callers read none of them after a failure). [`SolidError::Unported`]
    /// propagates.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the stitch.
    pub fn from_stitch(r: Result<crate::topology::brep::p4::StitchOutcome>) -> Result<Self> {
        match r {
            Ok(o) => Ok(Self {
                status: None,
                stitched: u64::from(o.stitched_edges),
                lamina: u64::from(o.lamina_edges),
                max_vertex_gap: o.max_vertex_edge_gap,
                max_edge_gap: o.max_edge_face_trim_curve_gap,
            }),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(e) => Ok(Self {
                status: Some(e),
                stitched: 0,
                lamina: 0,
                max_vertex_gap: 0.0,
                max_edge_gap: 0.0,
            }),
        }
    }
}

/// A mark lock's context identity and mark type; the adapter keeps its real
/// `MarkLock` alive around the callback passed to `with_marks`.
#[derive(Debug, Clone, Copy)]
pub struct ContextMark {
    /// Adapter context identity (not an address).
    pub context: usize,
    /// Locked mark type, to select the corresponding current mark.
    pub mark_type: crate::geom::context::MarkType,
}

/// A band contact's limiting size and the target entities that locate it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BandFit<O> {
    /// The radius or common scale at which the bands meet.
    pub size: f64,
    /// What `size` measures.
    pub kind: FitKind,
    /// The first blend's target edge.
    pub edge: O,
    /// The shared target face, when the contact locates it.
    pub face: Option<O>,
    /// An interior point of the shared face, when it is named.
    pub at: Option<Point3>,
}

/// Not the fork's (SolidCraft #27668): a rail of a convex blend that runs off its face past
/// the far end of the face's side at an Nx1 end of mixed convexity
/// ([`SolverGeometryAccess::geometry_mixed_end_run`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndRun<O> {
    /// Whether the rail passes the side's far end by more than the solver's tolerance;
    /// else it passes through that end to within it (the rail of the largest blend that
    /// stays on the face there, or a hair past it).
    pub clear: bool,
    /// Whether the rail then runs into the body's material (a second wall hangs from the
    /// face there); else it leaves the body.
    pub into_material: bool,
    /// The largest size at which the rail stays on the face there: it passes through the
    /// side's far end, which the fit names with the face. `None` where it is not sized.
    pub fit: Option<FaceFit<O>>,
}

/// The largest size at which a blend's rails stay on its faces
/// ([`BrepCreationAccess::creation_largest_size_on_its_faces`]), and where its bound is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceFit<O> {
    /// The size.
    pub size: f64,
    /// What `size` measures.
    pub kind: FitKind,
    /// The face whose boundary bounds it, when named.
    pub face: Option<O>,
    /// The point of that face's boundary the blend's rail reaches at `size`, when named.
    pub at: Option<Point3>,
    /// Not the fork's (#26589): the boundary edge there is a smooth edge of the face, one
    /// the rail would roll over onto the face beyond (not a cliff, past which the overflow's
    /// construction continues the face). `false` where it is not told.
    pub smooth_bound: bool,
}

/// Where a solver's convex blend would cut the part
/// ([`BrepCreationAccess::creation_band_cuts_the_part`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolverCut<O> {
    /// `rdRadius`: the largest ball radius that keeps the part whole.
    pub radius: f64,
    /// `rdSetback`: that radius's setback from the edge to the first rail.
    pub setback: f64,
    /// `GetEdgeuse(0)->GetEdge()`, `None` without the edge use.
    pub edge: Option<O>,
    /// The generator is `SM_FSG_LINEAR` (a chamfer).
    pub chamfer: bool,
}

/// What a refusal's fit reads of a solver ([`BrepCreationAccess::creation_solver_fit`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolverFit<O> {
    /// `GetEdgeuse(0)->GetEdge()`.
    pub edge: O,
    /// `FitMargin(*pEdge)`: a thousand of the edge's tolerances.
    pub fit_margin: f64,
    /// The edge's tolerance: within it of a bound, a blend is at the bound (#2401).
    pub tolerance: f64,
    /// `GetSurface(i)->GetOffsetDistance()`, `None` without both offset surfaces.
    pub offsets: Option<[f64; 2]>,
}

/// The `SmStitch` switches passed to [`ExecutiveAccess::do_stitching`]. `Default` is
/// the configuration `DoFilleting` builds.
#[derive(Debug, Clone, Copy)]
#[allow(clippy::struct_excessive_bools)] // upstream independent switches
pub struct StitchSettings {
    /// `m_bDoRegionNesting`.
    pub do_region_nesting: bool,
    /// `m_bValidateResult`.
    pub validate_result: bool,
    /// `m_bIgnoreProblems`.
    pub ignore_problems: bool,
    /// `m_bFastEdgeCompare`.
    pub fast_edge_compare: bool,
    /// `m_bSqueezeSmallEdges`.
    pub squeeze_small_edges: bool,
    /// `m_bSplitEdgesWithVertices`.
    pub split_edges_with_vertices: bool,
    /// `m_bMakingManifoldSolid`.
    pub making_manifold_solid: bool,
    /// `m_bRemoveLaminarSlivers`.
    pub remove_laminar_slivers: bool,
}

impl Default for StitchSettings {
    fn default() -> Self {
        Self {
            do_region_nesting: true,
            validate_result: true,
            ignore_problems: true,
            fast_edge_compare: false,
            squeeze_small_edges: false,
            split_edges_with_vertices: true,
            making_manifold_solid: true,
            remove_laminar_slivers: false,
        }
    }
}
