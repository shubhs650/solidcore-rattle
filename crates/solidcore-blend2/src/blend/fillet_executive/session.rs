// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod insertion;

use std::collections::{BTreeMap, BTreeSet};

use super::p1::CornerCreation;
use super::p1::ExecutiveObjects;
use super::p2::FilletParameters;
use super::p2::RunOn;
use super::p2::SolverSpec;
use super::p3::BandFit;
use super::p3::CornerView;
use super::p3::ErrorInfo;
use super::p3::OpenEnd;
use super::p3::StitchAttempt;
use super::p3::VertexEntry;
use crate::blend::fillet_corner::p1::EndRibDrop;
use crate::blend::fillet_corner::p3::CornerFilletBrep;
use crate::blend::fillet_corner::p3::ExecutiveErrorObject;
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_corner::p3::MIXED_CORNER_OF_FOUR_EDGES;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletCornerType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::blend::fillet_section::section::OperationScope;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p1::MakeSurfaceBlendSih;
use crate::blend::fillet_standard_solver::p1::FilletLaw;
use crate::blend::fillet_standard_solver::p1::FilletSolverType;
use crate::blend::fillet_standard_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve_cache::CurveCache;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::heal::stitch::p1::{
    select_topology_to_keep, DefaultStitchCallback, KeepChoice, StitchCallback,
};
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub mod ball_regular;
pub mod cliff_overflow;
pub mod ease;
pub mod original_trim;
pub mod support_plan;
pub mod tangent_rollover;
pub mod touching_rails;
pub mod trace_reach;
pub mod trim_at_creases;
pub use trim_at_creases::straight_seam;

thread_local! {
    /// [`with_open_chains_one_offset`] is running on this thread.
    static OPEN_CHAINS_ONE_OFFSET: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// How many open chains (or single edges) this thread has chamfered station by station
    /// ([`open_chains_held_stationwise`]).
    static OPEN_CHAINS_STATIONWISE: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// How many open chains or single edges this thread has chamfered station by station (T-7073),
/// a count that only grows. A caller whose blend failed with the count moved knows the station
/// solve was in it, and may try the blend again with one offset for those chains
/// ([`with_open_chains_one_offset`]).
#[must_use]
pub fn open_chains_held_stationwise() -> u64 {
    OPEN_CHAINS_STATIONWISE.with(std::cell::Cell::get)
}

/// `f`, with the open chains and single edges whose wedge varies chamfered with one offset for
/// the chain, as before T-7073, not station by station.
pub fn with_open_chains_one_offset<T>(f: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            let before = self.0;
            OPEN_CHAINS_ONE_OFFSET.with(|c| c.set(before));
        }
    }
    let _restore = Restore(OPEN_CHAINS_ONE_OFFSET.with(|c| c.replace(true)));
    f()
}

/// Whether [`with_open_chains_one_offset`] is running on this thread.
pub fn open_chains_one_offset() -> bool {
    OPEN_CHAINS_ONE_OFFSET.with(std::cell::Cell::get)
}

/// Count one open chain taken station by station ([`open_chains_held_stationwise`]).
pub fn note_open_chain_stationwise() {
    OPEN_CHAINS_STATIONWISE.with(|c| c.set(c.get().wrapping_add(1)));
}
pub use original_trim::{OriginalSurfaceDeletion, OriginalSurfaceSelection};

pub const OP: &str = "blend::fillet_executive::session";

/// The tangency within which the band check takes two blended edges for one tangent chain
/// (`chains_among`), radians: 10 degrees, as a chamfer's chain (`two_offsets`) and an
/// edge's continuation (`edge_refusals`) take it.
pub const BAND_CHAIN_TANGENCY: f64 = 10.0 * (crate::math::PI / 180.0);

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Why a blended edge use has its fillet solver: the executive loads one for each blended
/// edge use before it classifies or builds a corner, and every edge use a corner names a
/// solver for is a blended one.
pub const SOLVER_OF_BLENDED_EDGEUSE: &str = "the executive loads a fillet solver for each blended edge use before it classifies or builds a corner, and the edge uses a corner takes solvers from are blended ones";

/// Why a fillet solver has its first edge use: each is built on the edge use it blends.
/// Why an Nx1 corner's gap has its other-side edge use and its face's extended surface once
/// it names an extended face: the corner's end sets all three together, when it builds the
/// extended surface and adds it to the session.
pub const GAP_EXTENSION_SET_TOGETHER: &str = "a gap's extended face, the edge use across it and the face's extended surface are set together, when the corner's end builds the extended surface and adds it";

/// Why a join corner holds the solver edge use the refusal names: the join is built on the
/// corner's solver edge uses, one per blend it joins, and names one of them.
pub const JOIN_EDGEUSES: &str = "a join corner holds its solver edge uses, one per blend it joins, and the refusal names one of them";

pub const SOLVER_ON_ITS_EDGEUSE: &str = "each fillet solver is built on the edge use it blends";

/// Why a corner id names a corner: the session hands out ids as indices of its corner
/// table, which only grows.
pub const CORNER_OF_ITS_ID: &str =
    "a corner id is an index of the session's corner table, which only grows";

/// A reviewed defect (section 6 of `docs/failure-codes-and-reproduction.md`): `why` says why
/// the missing thing is there. Status `SM_ERR_NULL_POINTER`, the fork's `NER`, as the phrase
/// cause it replaces had.
#[track_caller]
pub fn null_defect(op: &'static str, why: &'static str) -> SolidError {
    crate::error::Failure::new(op, crate::error::blend::BlendFailure::Defect { why })
        .with_status(crate::error::SM_ERR_NULL_POINTER)
        .into_error()
}

/// A reviewed defect, status `SM_ERR` (the default of a defect, as the cause it replaces had).
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    crate::error::Failure::new(op, crate::error::blend::BlendFailure::Defect { why }).into_error()
}

/// The target's edge use `id` without its edge: caller-body state.
pub fn edgeuse_without_edge(op: &'static str, id: EdgeuseId) -> SolidError {
    SolidError::blend_at(
        op,
        crate::error::blend::BlendFailure::EdgeUseWithoutEdge,
        EntityRef::Edgeuse(id),
    )
}

/// The target's edge `id` without a curve: caller-body state.
pub fn edge_without_curve(op: &'static str, id: EdgeId) -> SolidError {
    SolidError::blend_at(
        op,
        crate::error::blend::BlendFailure::EdgeWithoutCurve,
        EntityRef::Edge(id),
    )
}

pub(crate) use crate::blend::fillet_classification::FilletBody;
use crate::error::{TargetEdge, TargetFace, TargetVertex};

/// A reference to an actual object in a single executive's object store.
///
/// These identities are session-local. Bare solver/corner IDs and object values from
/// different sessions must not be mixed; they do not encode global provenance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum FilletObject {
    /// The session's one actual executive.
    Executive,
    /// One of its actual B-reps.
    Body(FilletBody),
    /// Topology in that body's typed arena (different bodies never alias).
    Topology(FilletBody, EntityRef),
    /// The retained curve of an edge; separate from its topology identity.
    Curve(FilletBody, EdgeId),
    /// Actual curve retained by an intermediate edge.
    IntermediateCurve(EdgeId),
    /// An actual operation-owned curve copy with checked issued identity.
    InsertionCurve(insertion::curves::CurveBinding),
    /// Actual trim curve retained by an edge use.
    UvCurve(FilletBody, EdgeuseId),
    /// Actual intermediate edge-use trim curve.
    IntermediateUvCurve(EdgeuseId),
    /// Original Surface instance with checked body and geometry identity.
    Surface(insertion::geometry::SurfaceBinding),
    /// The current actual Surface of a body-qualified Face getter.
    FaceSurface(insertion::geometry::InsertionBody, FaceId),
    /// The actual intermediate B-rep allocated during face construction.
    IntermediateBrep,
    /// Actual topology in the separately allocated intermediate body.
    IntermediateTopology(EntityRef),
    /// A geometry retained in the pseudo-B-rep.
    Geometry(crate::blend::fillet_geom::p1::FilletGeomId),
    /// A concrete solver in the session's solver slots.
    Solver(FilletSolverId),
    /// A concrete corner in the session's corner slots.
    Corner(FilletCornerId),
    /// The actual retained executive topology intersector.
    Intersector,
    /// An actual retained cross-section generator.
    Generator(u32),
    /// An attribute owned by the session's actual attribute store.
    Attribute(AttributeHandle),
    /// The session's retained self-intersection handler.
    SelfIntersectionHandler,
    /// A caller-supplied fillet law retained by the session.
    Law(u32),
    /// A surface the corner code names in an error note (`RecordFilletError`).
    CornerError(ExecutiveErrorObject),
    /// A fillet surface or centre line a solver names in an error note
    /// (`SmFilletSolver::RecordFilletError`).
    SolverError(crate::blend::fillet_solver::p2::SolverErrorObject),
}

impl ClassObject for FilletObject {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Curve(..)
            | Self::IntermediateCurve(_)
            | Self::InsertionCurve(_)
            | Self::UvCurve(..)
            | Self::IntermediateUvCurve(_) => ClassObjectKind::Curve,
            Self::Surface(_) | Self::FaceSurface(..) => ClassObjectKind::Surface,
            Self::Topology(_, entity) | Self::IntermediateTopology(entity) => match entity {
                EntityRef::Vertex(_) => ClassObjectKind::Vertex,
                EntityRef::Edge(_) => ClassObjectKind::Edge,
                EntityRef::Face(_) => ClassObjectKind::Face,
                EntityRef::Region(_) => ClassObjectKind::Region,
                EntityRef::Loop(_) => ClassObjectKind::Loop,
                EntityRef::Edgeuse(_) => ClassObjectKind::Edgeuse,
                EntityRef::Vertexuse(_) => ClassObjectKind::Vertexuse,
                EntityRef::Faceuse(_) => ClassObjectKind::Faceuse,
                EntityRef::Loopuse(_) => ClassObjectKind::Loopuse,
                EntityRef::Brep(_) | EntityRef::Shell(_) => ClassObjectKind::Other,
            },
            _ => ClassObjectKind::Other,
        }
    }
}

impl SolutionObject for FilletObject {
    fn kind(&self) -> ObjectKind {
        match self {
            Self::Curve(..)
            | Self::IntermediateCurve(_)
            | Self::InsertionCurve(_)
            | Self::UvCurve(..)
            | Self::IntermediateUvCurve(_) => ObjectKind::Curve,
            Self::Surface(_) | Self::FaceSurface(..) => ObjectKind::Surface,
            Self::Topology(_, EntityRef::Vertex(_))
            | Self::IntermediateTopology(EntityRef::Vertex(_)) => ObjectKind::Vertex,
            Self::Topology(_, EntityRef::Edge(_))
            | Self::IntermediateTopology(EntityRef::Edge(_)) => ObjectKind::Edge,
            Self::Topology(_, EntityRef::Face(_))
            | Self::IntermediateTopology(EntityRef::Face(_)) => ObjectKind::Face,
            _ => ObjectKind::Other,
        }
    }
}

/// A fillet session object as the caller's entity it is, when it is one (an object of the
/// session's target body): the mapping a refusal's site uses.
pub trait OfFilletObject: Sized {
    /// The caller's entity `object` is: `Some` only for one of the session's target body.
    fn of_fillet_object(object: &FilletObject) -> Option<Self>;
}

/// The topology of the caller's body a blend object is, when it is that: an object of the
/// fillet session's target body ([`crate::blend::fillet_classification::FilletBody::Target`]).
fn target_entity(object: &FilletObject) -> Option<EntityRef> {
    match *object {
        FilletObject::Topology(FilletBody::Target, entity) => Some(entity),
        _ => None,
    }
}

impl OfFilletObject for TargetEdge {
    /// The edge of the caller's body a blend object is: `Some` only for an edge of the fillet
    /// session's target body.
    fn of_fillet_object(object: &FilletObject) -> Option<Self> {
        match target_entity(object)? {
            EntityRef::Edge(e) => Some(Self::of_target(e)),
            _ => None,
        }
    }
}

impl OfFilletObject for TargetFace {
    /// The face of the caller's body a blend object is: `Some` only for a face of the fillet
    /// session's target body.
    fn of_fillet_object(object: &FilletObject) -> Option<Self> {
        match target_entity(object)? {
            EntityRef::Face(f) => Some(Self::of_target(f)),
            _ => None,
        }
    }
}

impl OfFilletObject for TargetVertex {
    /// The vertex of the caller's body a blend object is: `Some` only for a vertex of the
    /// fillet session's target body.
    fn of_fillet_object(object: &FilletObject) -> Option<Self> {
        match target_entity(object)? {
            EntityRef::Vertex(v) => Some(Self::of_target(v)),
            _ => None,
        }
    }
}

/// A surface/surface fillet's second base B-rep when its face is not in the target
/// (upstream `pBaseFace->GetBrep()` of the second rail), with its issued identity and
/// the intersector its rails merge through (see `session::surface`).
#[derive(Debug)]
pub struct SecondBase<'target> {
    pub body: &'target mut Brep,
    pub serial: u64,
    pub intersector:
        Option<crate::boolean::topology_intersector::p1::TopologyIntersector<FilletObject>>,
}

/// WR-459: the target's edges before filleting, each with its end vertices
/// (`edge::vertices`): the clean-up keeps an edge by its id only while it has those ends.
pub type CleanupKeptEdges = BTreeMap<EdgeId, Vec<Option<VertexId>>>;

/// (not upstream) How a chamfer's sizes are measured
/// ([`FilletSession::set_chamfers_as_before`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChamferMeasure {
    /// The sizes asked: a knife edge's distances along its faces from the edge, as on any other
    /// edge.
    Exact,
    /// As designs saved before were built: a knife edge's equal distances as the chord between
    /// the contacts of the ball of radius the distance.
    AsBefore,
}

/// The error of a refused Setback: its refusal as data where it has one
/// ([`SolidError::BlendRefused`]), else `SM_ERR`; the status is `SM_ERR` either way.
pub fn setback_refused(
    operation: &'static str,
    refusal: &crate::blend::blend_corner::setback::SetbackRefusal,
) -> SolidError {
    match refusal.refusal {
        Some(typed) => typed.error(operation, crate::error::SM_ERR),
        None => SolidError::blend(operation, crate::error::blend::BlendFailure::CornerRefused),
    }
}

/// The executive identity of an object the corner code records in an error note: the
/// target and fillet vertices are their topology; the other surfaces keep the corner
/// code's identity.
fn executive_error_object(object: ExecutiveErrorObject) -> FilletObject {
    match object {
        ExecutiveErrorObject::TargetVertex(v) => {
            FilletObject::Topology(FilletBody::Target, EntityRef::Vertex(v))
        }
        ExecutiveErrorObject::FilletVertex(v) => {
            FilletObject::Topology(FilletBody::Pseudo, EntityRef::Vertex(v))
        }
        other => FilletObject::CornerError(other),
    }
}

/// The executive identity of an object a solver records in an error note: the
/// filleted edge and the rails are their topology; the fillet surfaces and centre
/// lines keep the solver code's identity.
fn executive_solver_error_object(
    object: crate::blend::fillet_solver::p2::SolverErrorObject,
) -> FilletObject {
    use crate::blend::fillet_solver::p2::SolverErrorObject;
    match object {
        SolverErrorObject::FilletedEdge(e) => {
            FilletObject::Topology(FilletBody::Target, EntityRef::Edge(e))
        }
        SolverErrorObject::FilletEdge(e) => {
            FilletObject::Topology(FilletBody::Pseudo, EntityRef::Edge(e))
        }
        other => FilletObject::SolverError(other),
    }
}

/// Replay the solver's error notes (`SmFilletErrorInfo::NoteError` with the
/// intersection overload, made into a fresh record) into the executive's record: the
/// same field writes, with the surfaces, curves and edges added uniquely to the ones
/// already noted.
pub fn replay_solver_error(
    error: &mut ErrorInfo<FilletObject>,
    note: &ErrorInfo<crate::blend::fillet_solver::p2::SolverErrorObject>,
) {
    if *note == ErrorInfo::default() {
        return;
    }
    let map = |o: Option<crate::blend::fillet_solver::p2::SolverErrorObject>| {
        o.map(executive_solver_error_object)
    };
    error.code = note.code;
    error.status = note.status;
    error.edge_type = note.edge_type;
    // (not upstream) the note's own site, written below, or none of it
    error.no_room_without_site = note.no_room_without_site;
    // (not upstream) a solver's note is not explained by an earlier corner's classification
    error.corner_cause = None;
    error.edge = map(note.edge);
    for (from, to) in [
        (&note.surfaces, &mut error.surfaces),
        (&note.curves, &mut error.curves),
        (&note.edges, &mut error.edges),
    ] {
        for object in from {
            let object = map(*object);
            if !to.contains(&object) {
                to.push(object);
            }
        }
    }
    error.location = note.location;
    error.comment.clone_from(&note.comment);
    // the typed reason of a `NoRoom` the solver noted (the fork's circular section's
    // fold of its balls, WR-685)
    if note.no_room.is_some() {
        error.no_room = note.no_room;
    }
}

/// Replay one corner error note (`SmFilletErrorInfo::NoteError` with the corner
/// overload, made into a fresh record) into the executive's record: the same field
/// writes, with the surfaces added uniquely to the ones already noted.
pub fn replay_corner_error(
    error: &mut ErrorInfo<FilletObject>,
    note: &ErrorInfo<ExecutiveErrorObject>,
) {
    if *note == ErrorInfo::default() {
        return;
    }
    let map = |o: Option<ExecutiveErrorObject>| o.map(executive_error_object);
    error.code = note.code;
    error.status = note.status;
    error.corner_type = note.corner_type;
    error.vertex = map(note.vertex);
    error.no_room_without_site = false; // (not upstream: it names the vertex)
    error.corner_cause = None; // (not upstream: nor is it an earlier classification's)
    for surface in &note.surfaces {
        let surface = map(*surface);
        if !error.surfaces.contains(&surface) {
            error.surfaces.push(surface);
        }
    }
    error.fillet_vertices = note.fillet_vertices.map(map);
    if note.location.is_some() {
        error.location = note.location;
    }
    error.comment.clone_from(&note.comment);
    error.entity_name.clone_from(&note.entity_name);
}

/// (not upstream) Copies `body`'s own attributes ([`Brep::add_attribute`]) into the
/// session store under the body's issued identities (`serial`). The body keeps its
/// store: the caller empties it only once every body is seeded, so a failed seed leaves
/// each body's attributes where they were.
pub fn seed_body_attributes(attributes: &mut AttributeStore, body: &Brep, serial: u64) -> Result<()> {
    attributes.absorb(body.attribute_store().clone(), &|key| {
        crate::topology::loopuse::entity_of_notify_key(key)
            .map(|e| crate::topology::brep::p3::topology_ref(serial, e).key)
            .ok_or_else(|| invalid("attribute list names no object"))
    })
}

/// (not upstream) The session store's attributes of the live objects of `body`
/// (issued `serial`), keyed by the body's own identities; the lists of every other
/// object are cleared, as upstream's object destructor does.
pub fn body_attributes(
    attributes: &AttributeStore,
    body: &Brep,
    serial: u64,
) -> Result<AttributeStore> {
    let mut store = attributes.clone();
    store.retain_rekeyed(&|key| {
        crate::topology::brep::p3::topology_entity(serial, key)
            .filter(|&e| body.is_live_entity(e))
            .map(|e| crate::topology::loopuse::notify_ref(e).key)
    })?;
    // Only this body's attributes: those no object of it lists (the other body's, the
    // session's own) are not carried into its store.
    store.retain_listed();
    Ok(store)
}

/// The operation of the fork's `SmFilletExecutive::NoteOpenEnd` (WR-631).
pub const OP_NOTE_OPEN_END: &str = "blend::fillet_executive::session::note_open_end";

/// One solver's rails for the band check: per rail, the face it rolls on, its curve and its
/// kept interval.
pub type SolverRails = Vec<(
    FaceId,
    crate::curve::curve::Curve,
    crate::geom::extent1d::Extent1d,
)>;

/// The fork's `SmFilletPatchStitchCallback` (tangency-labs/smlib@1072d1b, behind
/// [`crate::kernel::UpstreamFixes::fillet_patch_keeps_fillet_edges`]; WR-546, #1377):
/// the stitch of the fillet body keeps a fillet's own edge where a corner's patch meets
/// it. An N-sided patch's faces are bounded by their surfaces' isoparametric curves,
/// the approximations the patch was fitted to, as far from the fillet's surface as the
/// fillet's exact edge is from the patch; `SmStitchCallback`'s choice between the two
/// is no choice at all. Every other pair takes that choice.
pub struct FilletPatchStitchCallback {
    /// The corner patch faces of the fillet body.
    pub patch_faces: BTreeSet<FaceId>,
}

/// Whether an edge's faces are all corner patches, none, or some of each (or it has
/// none at all).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PatchSide {
    NoPatch,
    PatchOnly,
    Mixed,
}

impl FilletPatchStitchCallback {
    /// `SideOf`.
    fn side_of(&self, b: &Brep, e: EdgeId) -> Result<PatchSide> {
        let faces = crate::topology::edge::faces(b, e, None)?;
        let patches = faces
            .iter()
            .filter(|&&f| self.patch_faces.contains(&f))
            .count();
        if faces.is_empty() || (patches > 0 && patches < faces.len()) {
            return Ok(PatchSide::Mixed);
        }
        Ok(if patches == 0 {
            PatchSide::NoPatch
        } else {
            PatchSide::PatchOnly
        })
    }
}

impl StitchCallback for FilletPatchStitchCallback {
    fn select_topology_to_keep(
        &mut self,
        k: &Kernel,
        b: &Brep,
        first: EntityRef,
        second: EntityRef,
        dist_between: f64,
    ) -> Result<KeepChoice> {
        let choice = select_topology_to_keep(self, k, b, first, second, dist_between)?;
        let (EntityRef::Edge(edge1), EntityRef::Edge(edge2)) = (first, second) else {
            return Ok(choice);
        };
        let (keep, drop) = match (self.side_of(b, edge1)?, self.side_of(b, edge2)?) {
            (PatchSide::PatchOnly, PatchSide::NoPatch) => (edge2, edge1),
            (PatchSide::NoPatch, PatchSide::PatchOnly) => (edge1, edge2),
            _ => return Ok(choice),
        };

        // How far the kept edge is from the faces of the one it replaces, measured as
        // the default choice measures it.
        let null = || {
            null_defect(
                OP,
                "the stitched intermediate body's edges carry curves and its faces surfaces, as the default choice measured them",
            )
        };
        let keep_curve = crate::topology::edge::curve(b, keep)?.ok_or_else(null)?;
        let keep_interval = crate::topology::edge::interval(b, keep)?;
        let mut max_distance = dist_between;
        for face in crate::topology::edge::faces(b, drop, None)? {
            let surface = crate::topology::face::p2::surface(b, face)?.ok_or_else(null)?;
            let dist = keep_curve
                .surface_max_distance_between(
                    k,
                    &keep_interval,
                    surface,
                    &crate::topology::face::p2::uv_domain(b, face)?,
                    0,
                    None,
                )?
                .max_distance;
            // smos_Max
            if dist > max_distance {
                max_distance = dist;
            }
        }
        Ok(KeepChoice {
            max_distance,
            keep_first: keep == edge1,
        })
    }
}

/// A sample of the band check whose foot on a band's run is an end of the band's own edge
/// ([`inside_band_past_run_end`]).
#[derive(Clone, Copy)]
pub struct PastRunEnd {
    /// The edge's end: the sample's foot on the run.
    pub end: crate::math::Point3,
    /// The edge's other end.
    pub other_end: crate::math::Point3,
    /// The sample.
    pub sample: crate::math::Point3,
    /// The point of the band's rail nearest the sample, by its parameter, inside the rail's
    /// kept part.
    pub on_rail: (f64, crate::math::Point3),
    /// The parameters of the ends of the rail's kept part.
    pub kept: [f64; 2],
}

/// The band check past an end of a band's own edge (#18563): whether the sample lies in the
/// band's run-on, the part of the band beside the rail's kept part past the edge's end. The
/// band's section at that end goes from the rail's point across from the end to the end. The
/// run-on is the rail's part from that point to the end of its kept part on the side away from
/// the edge (the side the point across from the edge's other end does not lie on). The sample
/// is in the run-on's band where its nearest point of the rail lies strictly within the
/// run-on, and it lies on the end's side of the rail in the end section's direction, further
/// than `tol` from the rail and short of that section's width by more than `apart`, as the
/// check beside the edge judges a sample. The section's direction is the end's, not the rail's
/// at the sample's nearest point: the two agree where the run-on is straight and stays on a
/// plane. A rail without a point across from either end, or a section no wider than `2 apart`,
/// takes no band there.
///
/// # Errors
/// Those of the drops onto the rail and its evaluation.
pub fn inside_band_past_run_end(
    k: &Kernel,
    rail: &crate::curve::curve::Curve,
    ivl: &crate::geom::extent1d::Extent1d,
    at: PastRunEnd,
    tol: f64,
    apart: f64,
) -> Result<bool> {
    use crate::geom::global_solver::SolverOperation;
    let PastRunEnd {
        end,
        other_end,
        sample,
        on_rail: (t, r),
        kept: [t0, t1],
    } = at;
    let drop = |q| {
        rail.drop_point(
            k,
            ivl,
            q,
            None,
            crate::math::BIG_DOUBLE,
            None,
            SolverOperation::Minimize,
        )
    };
    let across = drop(end)?;
    let across_other = drop(other_end)?;
    if !across.success || !across_other.success {
        return Ok(false);
    }
    // the run-on: from the point across from the end to the kept end on the side away from
    // the point across from the edge's other end
    let (lo, hi) = if across_other.parameter <= across.parameter {
        (across.parameter, t1)
    } else {
        (t0, across.parameter)
    };
    if !(t > lo && t < hi) {
        return Ok(false);
    }
    let section = end - rail.evaluate_point(k, across.parameter)?;
    let width = section.length();
    if !matches!(
        width.partial_cmp(&(2.0 * apart)),
        Some(core::cmp::Ordering::Greater)
    ) {
        return Ok(false);
    }
    let from_rail = (sample - r).dot(section * (1.0 / width));
    Ok(from_rail > tol && from_rail < width - apart && (sample - r).length() < width)
}

/// Whether `p`'s foot on an edge (`edge`: its curve, its interval and the ends of its curve)
/// is an end of the edge that no other blended edge meets (`corners`: the edge's ends that
/// other blended edges share, the band check's `corner_ends`), within `tol`: `p` lies past a
/// free end of the edge (#22798). A closed edge (both ends one point) has no end, and an edge
/// not gathered none either.
///
/// # Errors
/// Those of the drop onto the edge and its evaluation.
pub fn past_free_end(
    k: &Kernel,
    edge: Option<&(
        crate::curve::curve::Curve,
        crate::geom::extent1d::Extent1d,
        [crate::math::Point3; 2],
    )>,
    corners: &[(crate::math::Point3, Vec<usize>)],
    p: crate::math::Point3,
    tol: f64,
) -> Result<bool> {
    let Some((curve, ivl, [q0, q1])) = edge else {
        return Ok(false);
    };
    if (*q0 - *q1).length() <= tol {
        return Ok(false);
    }
    let dropped = drop_onto_edge(k, curve, ivl, p)?;
    if !dropped.success {
        return Ok(false);
    }
    let foot = curve.evaluate_point(k, dropped.parameter)?;
    let at_end = dropped.parameter <= ivl.min()
        || dropped.parameter >= ivl.max()
        || [*q0, *q1].iter().any(|&q| (foot - q).length() <= tol);
    let at_corner = corners.iter().any(|(q, _)| (foot - *q).length() <= tol);
    Ok(at_end && !at_corner)
}

/// Whether `p`'s foot on an edge (as for [`past_free_end`]) lies within `|p - foot|` (plus
/// `apart`) of an end that no other blended edge meets, and farther than that from the other end
/// (#19967).
///
/// # Errors
/// Those of the drop onto the edge and its evaluation.
pub fn near_free_end(
    k: &Kernel,
    edge: Option<&(
        crate::curve::curve::Curve,
        crate::geom::extent1d::Extent1d,
        [crate::math::Point3; 2],
    )>,
    corners: &[(crate::math::Point3, Vec<usize>)],
    p: crate::math::Point3,
    tol: f64,
    apart: f64,
) -> Result<bool> {
    let Some((curve, ivl, [q0, q1])) = edge else {
        return Ok(false);
    };
    if (*q0 - *q1).length() <= tol {
        return Ok(false);
    }
    let dropped = drop_onto_edge(k, curve, ivl, p)?;
    if !dropped.success {
        return Ok(false);
    }
    let foot = curve.evaluate_point(k, dropped.parameter)?;
    let reach = (p - foot).length() + apart;
    Ok([(*q0, *q1), (*q1, *q0)].into_iter().any(|(q, other)| {
        (foot - q).length() <= reach
            && (foot - other).length() > reach
            && !corners.iter().any(|(c, _)| (q - *c).length() <= tol)
    }))
}

/// The blends that meet a band's edge at a corner, as [`inside_corner_wedge`] reads them.
pub struct CornerWedge<'a> {
    /// Every blend's rails, with the face each rolls on and its kept interval.
    pub rails: &'a [SolverRails],
    /// Every blended edge's curve, its interval and the ends of the curve.
    pub edge_curves: &'a [(
        crate::curve::curve::Curve,
        crate::geom::extent1d::Extent1d,
        [crate::math::Point3; 2],
    )],
    /// The indices of the other blended edges at the corner.
    pub others: &'a [usize],
    /// The face the sample lies on.
    pub face: FaceId,
}

/// Whether a sample past a band's edge's end at a corner (#21749), already inside that band's
/// run-on ([`inside_band_past_run_end`]), lies in the material the corner takes off. Past a
/// corner where two edges meet on the face, each of the face's two sides keeps what lies
/// beyond its blend's rail; the blends run on past the corner to their mitre and take off what
/// neither side keeps. So the sample is inside where it also lies on the edge's side of the
/// rail of another edge at the corner with a rail on `face`, that rail run on past the corner:
/// further than `tol` from it in the direction of that band's section at `end`, however far
/// (past that edge's line too). Where no edge at the corner has a rail on `face` (a blended
/// side edge, whose blend rolls on other faces), or only a closed one, the end is judged as a
/// free one: inside.
///
/// # Errors
/// Those of the drops onto the rails and their evaluation; a drop that finds no point on a
/// rail, which a bounded curve always has, is a defect ([`band_defect`]).
pub fn inside_corner_wedge(
    k: &Kernel,
    wedge: &CornerWedge<'_>,
    end: crate::math::Point3,
    sample: crate::math::Point3,
    tol: f64,
    apart: f64,
) -> Result<bool> {
    use crate::geom::global_solver::SolverOperation;
    let mut on_face = false;
    for &c in wedge.others {
        let Some((_, _, [c0, c1])) = wedge.edge_curves.get(c) else {
            continue;
        };
        // a closed edge has no end at the corner to run on past
        if (*c0 - *c1).length() <= tol {
            continue;
        }
        let Some(own) = wedge.rails.get(c) else {
            continue;
        };
        for (_, rail, _) in own.iter().filter(|(f, _, _)| *f == wedge.face) {
            let ivl = rail.natural_interval();
            let drop = |q| {
                rail.drop_point(
                    k,
                    &ivl,
                    q,
                    None,
                    crate::math::BIG_DOUBLE,
                    None,
                    SolverOperation::Minimize,
                )
            };
            let across = drop(end)?;
            let on_rail = drop(sample)?;
            if !across.success || !on_rail.success {
                return Err(band_defect("a bounded curve always has a closest point"));
            }
            let section = end - rail.evaluate_point(k, across.parameter)?;
            let width = section.length();
            // a rail on the corner itself takes no band there
            if width <= 2.0 * apart {
                continue;
            }
            on_face = true;
            let r = rail.evaluate_point(k, on_rail.parameter)?;
            if (sample - r).dot(section * (1.0 / width)) > tol {
                return Ok(true);
            }
        }
    }
    Ok(!on_face)
}

/// A step of the band check that found nothing where a point always exists (a drop onto a
/// run edge that returns no point, a run without its band's edge): a reviewed
/// [`crate::error::blend::BlendFailure::Defect`], `why` saying why the point exists, since a
/// search that stops proves nothing about the geometry. Status `SM_ERR`; its origin is the
/// caller's line.
#[track_caller]
pub fn band_defect(why: &'static str) -> SolidError {
    defect("SmFilletExecutive::BandsClearOtherRails (fork)", why)
}

/// Why a band's run holds each edge it names: the run is built from its band's edges, whose
/// curves the check gathers before it walks the run.
pub const RUN_EDGE_GATHERED: &str =
    "a band's run is built from its band's edges, whose curves the check gathers first";

/// A point's foot on a band's run, as the band check finds it ([`foot_on_run`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FootOnRun<E> {
    /// The nearest of the point's feet on the run's edges: the edge it lies on, its
    /// parameter there and the foot.
    Found {
        edge: E,
        parameter: f64,
        point: crate::math::Point3,
    },
    /// A foot could not be found on an edge of the run, and the band check's sample lies
    /// off its face: the sample is dropped.
    SampleOffFace,
}

/// The band check's search for `point`'s foot on a band's run (`run`, one entry per edge):
/// on each edge, the closest point (`drop_onto`) evaluated at its parameter (`evaluate`),
/// and the nearest of those.
///
/// Where a foot cannot be found on an edge (a missing edge, a drop or an evaluation that
/// fails, or a drop that finds no point), nothing stands in for it, neither another edge's
/// foot nor another point (#19243). The sample is classified as for its other evaluations
/// (`off_face`): off its face it is dropped ([`FootOnRun::SampleOffFace`]), on it the failure
/// is returned. A drop that finds no point, and a run without edges, are a
/// [`band_defect`]: a bounded curve always has a closest point, and the run
/// always holds its band's edge.
///
/// # Errors
/// Those of `run`, `drop_onto`, `evaluate` and `off_face`, for a sample on its face.
pub fn foot_on_run<E>(
    point: crate::math::Point3,
    run: impl IntoIterator<Item = Result<E>>,
    mut drop_onto: impl FnMut(&E, crate::math::Point3) -> Result<crate::curve::curve::p6::DroppedPoint>,
    mut evaluate: impl FnMut(&E, f64) -> Result<crate::math::Point3>,
    off_face: impl FnOnce() -> Result<bool>,
) -> Result<FootOnRun<E>> {
    let mut nearest: Option<(f64, E, f64, crate::math::Point3)> = None;
    for edge in run {
        let foot_on_edge = || -> Result<(E, f64, crate::math::Point3)> {
            let edge = edge?;
            let on = drop_onto(&edge, point)?;
            if !on.success {
                return Err(band_defect("a bounded curve always has a closest point"));
            }
            let q = evaluate(&edge, on.parameter)?;
            Ok((edge, on.parameter, q))
        };
        match foot_on_edge() {
            Ok((edge, parameter, q)) => {
                let dist = (point - q).length();
                if nearest.as_ref().is_none_or(|&(best, ..)| dist < best) {
                    nearest = Some((dist, edge, parameter, q));
                }
            }
            Err(error) => {
                if off_face()? {
                    return Ok(FootOnRun::SampleOffFace);
                }
                return Err(error);
            }
        }
    }
    match nearest {
        Some((_, edge, parameter, point)) => Ok(FootOnRun::Found {
            edge,
            parameter,
            point,
        }),
        None => Err(band_defect("a band's run always holds its band's edge")),
    }
}

/// The closest point to `point` of a band run's edge curve over `interval` (the band check's
/// drop).
pub fn drop_onto_edge(
    k: &Kernel,
    curve: &crate::curve::curve::Curve,
    interval: &crate::geom::extent1d::Extent1d,
    point: crate::math::Point3,
) -> Result<crate::curve::curve::p6::DroppedPoint> {
    curve.drop_point(
        k,
        interval,
        point,
        None,
        crate::math::BIG_DOUBLE,
        None,
        crate::geom::global_solver::SolverOperation::Minimize,
    )
}

/// Whether `p` lies off `face` (the band check's classification of a sample).
pub fn sample_off_face(
    k: &Kernel,
    target: &mut Brep,
    face: FaceId,
    p: crate::math::Point3,
) -> Result<bool> {
    use crate::intersect::point_class::{PointClassType, PointClassification};
    let face_tol =
        crate::geom::tol::zone_tol3d(k, crate::topology::face::p2::tolerance(target, face)?);
    let mut on = PointClassification::<EntityRef>::new(face_tol);
    crate::query::face::p1::point_3d_classify(
        k,
        target,
        face,
        p,
        face_tol,
        true,
        &mut on,
        crate::query::face::p1::Point3dClassifyOptions::default(),
    )?;
    Ok(on.point_class() == PointClassType::Unknown)
}

/// The box of a curve's control polygon when that holds the whole curve for certain: a
/// B-spline or line whose points are finite and whose weights, if rational, are positive
/// (the convex hull property). Any other curve has none.
pub fn control_hull_box(curve: &crate::curve::curve::Curve) -> Option<Extent3d> {
    use crate::curve::curve::CurveKind;
    let (points, weights) = match curve.kind() {
        CurveKind::BSpline(c) => c.control_polygon().ok()?,
        CurveKind::Line(l) => l.base_with_nurb().ok()?.control_polygon().ok()?,
        _ => return None,
    };
    hull_of(&points, &weights)
}

/// The band check's box of a curve: [`control_hull_box`]'s, and for an ellipse (a hole's
/// rim, #13611) the box of its rational B-spline's control polygon, which holds it as a
/// B-spline's does.
pub fn band_hull_box(k: &Kernel, curve: &crate::curve::curve::Curve) -> Option<Extent3d> {
    use crate::curve::curve::CurveKind;
    if !matches!(curve.kind(), CurveKind::Ellipse(_)) {
        return control_hull_box(curve);
    }
    let (points, weights) = curve.bspline_part(k).ok()??.control_polygon().ok()?;
    hull_of(&points, &weights)
}

/// Outward-rounded upper bound on `|A - B|` given approximations `(a, b)` with per-coordinate
/// error bounds `(ea, eb)` (`|A - a| <= sqrt(3) * ea < 2 * ea`), using Higham's `gamma` and
/// `next_up` in the pair's own frame (`docs/definitions-and-certificates.md` §7).
pub fn distance_upper(a: crate::math::Point3, b: crate::math::Point3, ea: f64, eb: f64) -> Option<f64> {
    use crate::geom::certified::{distance, gamma, next_up, UNDERFLOW_ROOT};
    if !(a.x.is_finite()
        && a.y.is_finite()
        && a.z.is_finite()
        && b.x.is_finite()
        && b.y.is_finite()
        && b.z.is_finite()
        && ea.is_finite()
        && eb.is_finite()
        && ea >= 0.0
        && eb >= 0.0)
    {
        return None;
    }
    let d = distance(a, b);
    // `distance` rounds at most 5 times (`gamma(5) * |a - b| + UNDERFLOW_ROOT`); `gamma(6)`
    // covers the `gamma(5) / (1 - gamma(5))` amplification of using `d.value` plus the
    // multiplication's own rounding.
    let d_err = next_up(next_up(gamma(6) * d.value) + UNDERFLOW_ROOT);
    let pt_err = next_up(2.0 * ea + 2.0 * eb);
    let hi = next_up(d.value + next_up(d_err + pt_err));
    hi.is_finite().then_some(hi)
}

/// Certified outward-rounded box of the control hull of `curve` over `interval` using
/// [`Curve::piece_hull_points`](crate::curve::curve::Curve::piece_hull_points) (exact de Boor
/// split + derived `piece_slack` coordinate error bounds for lines, B-splines, and conics).
pub fn piece_hull_box(
    curve: &crate::curve::curve::Curve,
    interval: &crate::geom::extent1d::Extent1d,
) -> Option<Extent3d> {
    use crate::geom::certified::{next_down, next_up};
    let hull = curve.piece_hull_points(interval)?;
    let mut it = hull.into_iter();
    let (first, first_err) = it.next()?;
    if !(first.x.is_finite()
        && first.y.is_finite()
        && first.z.is_finite()
        && first_err.is_finite()
        && first_err >= 0.0)
    {
        return None;
    }
    let mut min_x = next_down(first.x - first_err);
    let mut min_y = next_down(first.y - first_err);
    let mut min_z = next_down(first.z - first_err);
    let mut max_x = next_up(first.x + first_err);
    let mut max_y = next_up(first.y + first_err);
    let mut max_z = next_up(first.z + first_err);
    for (p, err) in it {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite() && err.is_finite() && err >= 0.0)
        {
            return None;
        }
        min_x = min_x.min(next_down(p.x - err));
        min_y = min_y.min(next_down(p.y - err));
        min_z = min_z.min(next_down(p.z - err));
        max_x = max_x.max(next_up(p.x + err));
        max_y = max_y.max(next_up(p.y + err));
        max_z = max_z.max(next_up(p.z + err));
    }
    if !(min_x.is_finite()
        && min_y.is_finite()
        && min_z.is_finite()
        && max_x.is_finite()
        && max_y.is_finite()
        && max_z.is_finite())
    {
        return None;
    }
    let mut bx = Extent3d::from_point(crate::math::Point3::new(min_x, min_y, min_z));
    bx.add_point(crate::math::Point3::new(max_x, max_y, max_z));
    Some(bx)
}

/// Guaranteed downward-rounded lower bound on the Euclidean distance between two axis-aligned
/// bounding boxes `a` and `b` (`docs/definitions-and-certificates.md` §7).
pub fn aabb_distance_lower(a: &Extent3d, b: &Extent3d) -> f64 {
    use crate::geom::certified::next_down;
    let axis_gap = |a_min: f64, a_max: f64, b_min: f64, b_max: f64| -> f64 {
        if a_max < b_min {
            next_down(b_min - a_max).max(0.0)
        } else if b_max < a_min {
            next_down(a_min - b_max).max(0.0)
        } else {
            0.0
        }
    };
    let dx = axis_gap(a.min.x, a.max.x, b.min.x, b.max.x);
    let dy = axis_gap(a.min.y, a.max.y, b.min.y, b.max.y);
    let dz = axis_gap(a.min.z, a.max.z, b.min.z, b.max.z);
    let sq = |v: f64| next_down(v * v).max(0.0);
    let sum_sq = next_down(next_down(sq(dx) + sq(dy)) + sq(dz)).max(0.0);
    if sum_sq == 0.0 {
        0.0
    } else {
        next_down(sum_sq.sqrt()).max(0.0)
    }
}

/// Guaranteed downward-rounded lower bound on the Euclidean distance from `a` to point `p`.
pub fn aabb_point_distance_lower(a: &Extent3d, p: crate::math::Point3) -> f64 {
    aabb_distance_lower(a, &Extent3d::from_point(p))
}

/// Whether `curve` is an exact mathematical straight line segment (a convex set):
/// either `CurveKind::Line` or a degree-1 B-spline with 2 finite positive-weight control points.
fn is_exact_line_segment(curve: &crate::curve::curve::Curve) -> bool {
    use crate::curve::curve::CurveKind;
    match curve.kind() {
        CurveKind::Line(_) => true,
        CurveKind::BSpline(c) => {
            if c.degree().ok() != Some(1) {
                return false;
            }
            let Ok((pts, wts)) = c.control_polygon() else {
                return false;
            };
            pts.len() == 2
                && wts.iter().all(|w| *w > 0.0 && w.is_finite())
                && pts
                    .iter()
                    .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        }
        _ => false,
    }
}

/// Guaranteed outward-rounded band reach bounds `(rail_reach, [w_end0, w_end1])` for `rail`
/// alongside `edge`:
/// - `rail_reach = sqrt(2) * w_rail` bounds `|p - r|` for any sample `p` inside the band
///   beside `run` (`0 < (p - r)·chord < width` and `|p - e| < width` imply
///   `|p - r| < sqrt(2) * width`).
/// - `w_end[i]` bounds `dist(edge_ends[i], rail(kept))`, bounding `|p - edge_ends[i]|` for any
///   sample `p` inside the band past an open end of `edge`.
///
/// Uses the certified de Boor piece hull of `rail` over `active_ivl` against certified samples
/// on `edge`, plus certified samples of `rail` over `kept` against `edge`'s endpoints, with
/// every rounding accounted for via `nurbs::math::gamma` and `next_up` in the rail/edge pair's
/// own frame (`docs/definitions-and-certificates.md` §7).
pub fn band_reach_bound(
    k: &Kernel,
    rail: &crate::curve::curve::Curve,
    active_ivl: &crate::geom::extent1d::Extent1d,
    kept: &crate::geom::extent1d::Extent1d,
    edge: &crate::curve::curve::Curve,
    edge_ivl: &crate::geom::extent1d::Extent1d,
    edge_ends: [crate::math::Point3; 2],
) -> Option<(f64, [f64; 2])> {
    const RAIL_SUBDIV: usize = 32;
    const EDGE_SAMPLES: usize = 32;
    const RAIL_SAMPLES: usize = 16;
    let mut hull = rail.piece_hull_points(active_ivl)?;
    let deg = rail.degree().ok()?.max(1);
    if hull.is_empty()
        || hull.iter().any(|(p, e)| {
            !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite() && e.is_finite() && *e >= 0.0)
        })
    {
        return None;
    }
    let straight_edge = is_exact_line_segment(edge);
    // If the rail is a straight line segment beside a curved edge, subdivide it into
    // certified linear sub-segments along `active_ivl` so a single long chord does not
    // force a huge half-length distance to one midpoint edge witness.
    if !straight_edge && is_exact_line_segment(rail) && hull.len() == 2 {
        let mut subdiv = Vec::new();
        for idx in 0..=RAIL_SUBDIV {
            let t = active_ivl.evaluate(idx as f64 / RAIL_SUBDIV as f64);
            let p = rail.evaluate_point(k, t).ok()?;
            let err = rail.point_error_bound(t)?;
            if !(p.x.is_finite()
                && p.y.is_finite()
                && p.z.is_finite()
                && err.is_finite()
                && err >= 0.0)
            {
                return None;
            }
            subdiv.push((p, err));
        }
        hull = subdiv;
    }
    // 1. Guaranteed outward upper bound W_rail on max_{r in rail(active_ivl)} dist(r, edge):
    //    - When `edge` is an exact straight segment (convex set), `x -> dist(x, edge)` is
    //      convex on R^3, so every hull point `p` may pick its own nearest witness `q` on `edge`.
    //    - For a curved `edge`, every span of the split piece lies in the convex hull of
    //      `deg + 1` consecutive control points, and `x -> |x - Q|` is convex for any single
    //      exact witness point `Q` on `edge`.
    let mut e_pts = [(crate::math::Point3::new(0.0, 0.0, 0.0), 0.0_f64); EDGE_SAMPLES + 1];
    for (idx, slot) in e_pts.iter_mut().enumerate() {
        let t = edge_ivl.evaluate(idx as f64 / EDGE_SAMPLES as f64);
        let q = edge.evaluate_point(k, t).ok()?;
        let q_err = edge.point_error_bound(t)?;
        if !(q.x.is_finite()
            && q.y.is_finite()
            && q.z.is_finite()
            && q_err.is_finite()
            && q_err >= 0.0)
        {
            return None;
        }
        *slot = (q, q_err);
    }
    let &(first_q, first_q_err) = e_pts.first()?;
    let mut w_rail = 0.0_f64;
    if straight_edge {
        for &(p, p_err) in &hull {
            let mut best_q = first_q;
            let mut best_q_err = first_q_err;
            let mut best_d2 = (p - best_q).length_squared();
            for &(q, q_err) in e_pts.iter().skip(1) {
                let d2 = (p - q).length_squared();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_q = q;
                    best_q_err = q_err;
                }
            }
            let d = distance_upper(p, best_q, p_err, best_q_err)?;
            if d > w_rail {
                w_rail = d;
            }
        }
    } else {
        let span_len = (deg + 1).min(hull.len());
        let inv = 1.0 / f64::from(u32::try_from(span_len).ok()?);
        for start in 0..=hull.len().saturating_sub(span_len) {
            let Some(win) = hull.get(start..start + span_len) else {
                continue;
            };
            let mut cx = 0.0;
            let mut cy = 0.0;
            let mut cz = 0.0;
            for (p, _) in win {
                cx += p.x;
                cy += p.y;
                cz += p.z;
            }
            let center = crate::math::Point3::new(cx * inv, cy * inv, cz * inv);
            let mut best_q = first_q;
            let mut best_q_err = first_q_err;
            let mut best_d2 = (center - best_q).length_squared();
            for &(q, q_err) in e_pts.iter().skip(1) {
                let d2 = (center - q).length_squared();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_q = q;
                    best_q_err = q_err;
                }
            }
            for &(p, p_err) in win {
                let d = distance_upper(p, best_q, p_err, best_q_err)?;
                if d > w_rail {
                    w_rail = d;
                }
            }
        }
    }
    // 2. Guaranteed outward upper bound W_edge on max_{end in edge_ends} dist(end, rail(kept)):
    //    for any sampled point r on `rail(kept)` with error bound r_err,
    //    dist(end, rail) <= |end - R_true| <= distance_upper(end, r, 0, r_err).
    let mut w_end = [f64::INFINITY; 2];
    for idx in 0..=RAIL_SAMPLES {
        let t = kept.evaluate(idx as f64 / RAIL_SAMPLES as f64);
        let r = rail.evaluate_point(k, t).ok()?;
        let r_err = rail.point_error_bound(t)?;
        if !(r.x.is_finite()
            && r.y.is_finite()
            && r.z.is_finite()
            && r_err.is_finite()
            && r_err >= 0.0)
        {
            return None;
        }
        for (slot, &end) in w_end.iter_mut().zip(&edge_ends) {
            let d = distance_upper(end, r, 0.0, r_err)?;
            if d < *slot {
                *slot = d;
            }
        }
    }
    let sqrt2_hi = crate::geom::certified::next_up(std::f64::consts::SQRT_2);
    let rail_reach = crate::geom::certified::next_up(sqrt2_hi * w_rail);
    (rail_reach.is_finite() && w_end[0].is_finite() && w_end[1].is_finite())
        .then_some((rail_reach, w_end))
}

/// The box of control points `points` with `weights`, widened by rational division rounding
/// when rational: `None` where a weight is not positive or a point not finite.
fn hull_of(points: &[crate::math::Point3], weights: &[f64]) -> Option<Extent3d> {
    use crate::geom::certified::{gamma, next_down, next_up};
    if weights.iter().any(|w| !(*w > 0.0 && w.is_finite())) {
        return None;
    }
    let rational = !weights.is_empty();
    let mut it = points.iter();
    let first = *it.next()?;
    let mut hull = Extent3d::from_point(first);
    for &p in std::iter::once(&first).chain(it) {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
        if rational {
            let e = next_up(gamma(2) * p.x.abs().max(p.y.abs()).max(p.z.abs()));
            hull.add_point(crate::math::Point3::new(
                next_down(p.x - e),
                next_down(p.y - e),
                next_down(p.z - e),
            ));
            hull.add_point(crate::math::Point3::new(
                next_up(p.x + e),
                next_up(p.y + e),
                next_up(p.z + e),
            ));
        } else {
            hull.add_point(p);
        }
    }
    Some(hull)
}

/// The band check's box of an edge: a box holding the part of `curve` over the edge's
/// `interval`, for the curves [`band_hull_box`] bounds: the box of the control points of the spans that part covers
/// ([`crate::curve::curve::Curve::calculate_bounding_box`]). Those control points hold the
/// curve over those spans (the convex hull property, span by span), so the box is a
/// guaranteed bound as [`control_hull_box`]'s is. It is the box of an edge's own part of a
/// longer curve: the edges a loft leaves on one curve of many spans, each on its span, are
/// boxed round that span, not round the whole curve (#22590, where every one of 426 rim
/// edges had the 538 mm box of the whole rim and no pair was pruned). `None` where
/// [`band_hull_box`] gives none, or the box cannot be computed: that edge is not pruned.
pub fn edge_hull_box(
    k: &Kernel,
    curve: &crate::curve::curve::Curve,
    interval: &crate::geom::extent1d::Extent1d,
) -> Option<Extent3d> {
    band_hull_box(k, curve)?;
    let req = crate::nurbs::b_spline_curve::BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    let bx = curve
        .calculate_bounding_box(k, interval, req, false)
        .ok()?
        .normal?;
    let finite = (0..3).all(|i| bx.min_at(i).is_finite() && bx.max_at(i).is_finite());
    (bx.is_defined() && finite).then_some(bx)
}

/// The edges of `target` that continue `edges` across seams' vertices
/// ([`FilletParametersAccess::parameters_runs_on_across_seams`]): from each end of each
/// picked edge, each next piece of its curve while a seam's vertex splits it, up to
/// `SIDE_EDGE_CHAIN_STEPS` pieces, each named once and none of them picked.
///
/// # Errors
/// Those of the topology walks and the seam and tangency tests.
pub fn runs_on_across_seams(
    k: &Kernel,
    target: &mut Brep,
    edges: &[EdgeId],
    ang_tol_deg: f64,
) -> Result<Vec<RunOn<EdgeId>>> {
    use crate::blend::blend_corner::end::{side_edgeuse_across_seam_vertex, SIDE_EDGE_CHAIN_STEPS};
    use crate::topology::edgeuse::p1 as eu1;
    let mut taken: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let mut run_ons = Vec::new();
    for (source, &id) in edges.iter().enumerate() {
        // any of its edge uses walks the curve (the blend edge use, which evaluates the
        // faces, is chosen only for an edge that runs on)
        let Some(&eu) = crate::topology::edge::edgeuses(target, id, None, None)?.first() else {
            continue;
        };
        let mut face = None;
        let (start, end) = crate::topology::vertex::edge_vertex_pair(target, id)?;
        for at in [start, end].into_iter().flatten() {
            // along the curve from `at`: each next piece while a seam's vertex splits it
            let (mut curr, mut at) = (eu, at);
            for _ in 0..SIDE_EDGE_CHAIN_STEPS {
                let Some(next) = side_edgeuse_across_seam_vertex(k, target, curr, at, ang_tol_deg)?
                else {
                    break;
                };
                let next_edge =
                    eu1::edge(target, next)?.ok_or_else(|| invalid("edge use without edge"))?;
                if !taken.insert(next_edge) {
                    break;
                }
                // the faces each blend edge use lies on; an edge with none is refused when
                // its solver is made
                if face.is_none() {
                    face = match crate::topology::edge::blend_edgeuse(k, target, id)? {
                        Some(u) => Some(eu1::face(target, u)?),
                        None => Some(None),
                    };
                }
                let blended = crate::topology::edge::blend_edgeuse(k, target, next_edge)?;
                let flipped = match (blended, face.flatten()) {
                    (Some(u), Some(f)) => eu1::face(target, u)? != Some(f),
                    _ => false,
                };
                run_ons.push(RunOn {
                    source,
                    edge: next_edge,
                    flipped,
                });
                let (s, e) = crate::topology::vertex::edge_vertex_pair(target, next_edge)?;
                let Some(far) = (if s == Some(at) { e } else { s }) else {
                    break;
                };
                (curr, at) = (next, far);
            }
        }
    }
    Ok(run_ons)
}

/// The Nx1 corner refused at a cusp (solidcraft#13156).
pub const NX1_CUSP_SIDE_EDGE: &str = "Fillet Error: the blend's band runs off its face, which comes to a point at the vertex (a side edge leaves it along the blended edge)";

/// What a corner whose blend classification failed with `cause` at `vertex` of `target` gives
/// (`classify_ball`, `classify_setback`): an unsupported corner that keeps the classification's
/// error (#19803), except for a cancellation, an unported call or a certificate out of its work
/// budget (`is_unported_or_cancelled`), which is passed on as it is, as [`super::p3::caught`] and
/// the setback-request classification do (#20216): work given up is never reported as a corner
/// the kernel does not support.
///
/// # Errors
///
/// `cause`, where it is unported, cancelled or not certified.
pub fn unclassified_corner<O>(
    target: &Brep,
    vertex: VertexId,
    cause: SolidError,
) -> Result<CornerCreation<O>> {
    if cause.is_unported_or_cancelled() {
        return Err(cause);
    }
    let location = crate::topology::vertex::point(target, vertex).ok();
    Ok(CornerCreation::Unsupported {
        location,
        cause: Some(cause),
    })
}

/// Resolves the [`crate::blend::blend_corner::TurnChoice`] for a single `BlendCornerEvent::Turn`
/// corner at `vertex` from optional per-edge (and optionally per-vertex) overrides
/// `(edge, at_vertex, choice, order)`, taking the choice with the highest `order` (ties broken
/// deterministically by `Mitre < Auto < Swept`) and falling back to the session default
/// `default_turns` when no edge at the corner is overridden.
pub fn resolve_turn_choice(
    target: &Brep,
    vertex: VertexId,
    edgeuses: &[EdgeuseId],
    default_turns: crate::blend::blend_corner::TurnChoice,
    edge_turns: &[(
        EdgeId,
        Option<VertexId>,
        crate::blend::blend_corner::TurnChoice,
        u32,
    )],
) -> crate::blend::blend_corner::TurnChoice {
    use crate::blend::blend_corner::TurnChoice;
    if edge_turns.is_empty() {
        return default_turns;
    }
    let rank = |c: TurnChoice| -> u8 {
        match c {
            TurnChoice::Mitre => 0,
            TurnChoice::Auto => 1,
            TurnChoice::Swept => 2,
        }
    };
    let mut best: Option<(u32, u8, TurnChoice)> = None;
    for &eu in edgeuses {
        let Some(edge) = target.edgeuse(eu).ok().and_then(|u| u.edge) else {
            continue;
        };
        for &(_, _, choice, order) in edge_turns
            .iter()
            .filter(|&&(e, v, _, _)| e == edge && v.is_none_or(|v| v == vertex))
        {
            let key = (order, rank(choice));
            if best.is_none_or(|(bo, br, _)| key > (bo, br)) {
                best = Some((order, rank(choice), choice));
            }
        }
    }
    best.map_or(default_turns, |(_, _, choice)| choice)
}
