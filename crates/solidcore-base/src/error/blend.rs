// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Why a blend fails, in solidcore's terms: the cause of the typed blend failure record.
//!
//! Upstream: none. These describe failures of the blend subsystem (`crate::blend`: the
//! fillet and feature executives, the fillet geometry, solvers, sections, corners,
//! overflows, intersectors, outlines, removal and the exact and rolling-ball fillets).
//!
//! **The record.** A blend failure is a [`Failure`] (shared by every area) whose reason is
//! a [`BlendFailure`], the cause: typed, with the numbers the check computed. Its class is
//! [`BlendFailure::class`], an [`ErrorKind`] derived from the cause, so class and cause
//! cannot disagree; [`ErrorKind::is_defect`], [`ErrorKind::is_refusal`] and
//! [`ErrorKind::sized`] say what kind of failure it is. The failure's [`super::Site`] says
//! where it is on the caller's body and its [`super::Fit`] the size that builds, where the
//! check computed one.
//!
//! **Layout.** Each cause's doc names its class and the status difftest compares; the arms
//! of [`BlendFailure::class`] and `comparison_status` are the source. The enums that detail
//! a cause live in their own files under `error/blend/`. Every enum's variants and the arms
//! of every match on them are kept in name order, one arm per pattern, so changes that each
//! add a cause touch different lines unless their names fall next to each other; a test
//! checks the order.
//!
//! **Statuses.** Each failure also records, for difftest and the goldens only, the status
//! the C++ reports for it (crate-private, read through [`crate::SolidError::sm_status`] and
//! `upstream_status`); it never decides the type. The status a cause gives unless its
//! site says otherwise is named in its doc.
//!
//! **The phrase causes** (the nine causes `phrase_causes!` lists, [`BlendFailure::Failed`] first) are the
//! shape the blend sites were converted to before the record, some of them refusals not yet
//! moved onto it. Each keeps the kind its status had before the record, named per variant
//! ([`BlendFailure::PassedOn`] takes the kind of the status it carries), and reads as
//! neither a defect nor a refusal ([`BlendFailure::is_phrase`]); its phrase stays in its
//! message. They go class by class: a site that has a finer cause moves to it, and one that
//! is the kernel's fault to [`BlendFailure::Defect`], with its reason. A test counts the
//! library sites that build a phrase cause, per file, and lets the count only fall.
//! [`BlendFailure::StageFailed`] is the form of a defect not yet reviewed, also counted per
//! file. The conversion guide: `docs/failure-codes-and-reproduction.md` §6.
//!
//! Deviations: not upstream. The failure's `operation` path says which routine. No cause
//! names an entity of its own: a failure is at the entity the site it replaces named
//! (`SolidError::blend_at`), until the site moves onto the typed [`super::Site`]. A check
//! of a caller's arguments that returned a status is a cause of class
//! [`ErrorKind::InvalidInput`] keeping that status; the other checks of a caller's arguments
//! stay [`crate::SolidError::InvalidInput`]. Every cause stands in for the status its site
//! returned ([`BlendFailure::replaces_upstream_status`]), so the decisions that read an
//! upstream status read these alike. Only part of `crate::blend` uses these yet; the files
//! that still build bare statuses are listed, with their counts, in this module's ratchet
//! test.

use super::{
    EntityRef, ErrorKind, Failure, Reason, SM_ERR, SM_ERR_ASSERT_FAILURE, SM_ERR_BAD_INTERSECTIONS,
    SM_ERR_INVALID_INPUT, SM_ERR_NOT_CONVERGING, SM_ERR_NOT_WITHIN_TOLERANCE, SM_ERR_NULL_POINTER,
    SM_ERR_OUTSIDE_OF_DOMAIN,
};
use crate::blend::ids::FilStatus;

pub mod band;
pub mod cliff;
pub mod corner;
pub mod crease_trim;
pub mod crossing;
pub mod ease;
pub mod input;
pub mod keep;
pub mod law_corner;
pub mod no_room;
pub mod overflow;
pub mod rational;
pub mod refusal;
pub mod removal;
pub mod rib;
pub mod section;
pub mod set_up;
pub mod solver;
pub mod trace;
pub mod weld;

pub use band::BandInput;
pub use cliff::CliffInput;
pub use corner::CornerInput;
pub use corner::CornerPatchMiss;
pub use corner::CornerShape;
pub use corner::CornerStep;
pub use corner::MixedStep;
pub use crease_trim::CreaseTrimStop;
pub use crossing::CrossingInput;
pub use ease::EaseGeometry;
pub use ease::EaseInput;
pub use ease::EaseStop;
pub use input::BlendInput;
pub use keep::KeepStop;
pub use law_corner::LawCornerSearch;
pub use no_room::no_room_class;
pub(crate) use no_room::FitKind;
pub use no_room::FitSize;
pub use no_room::NoRoomReason;
pub use overflow::OverflowDrop;
pub use overflow::OverflowInput;
pub use rational::NodalArc;
pub use rational::SectionShape;
pub use rational::WeightStep;
pub use refusal::{BlendRefusal, SetbackTooLongWhy, SetbackTooShortWhy, SetbackUncertifiedWhy};
pub use removal::removal_class;
pub use removal::RemovalInput;
pub use removal::RemovalRefusal;
pub use removal::RemovalStop;
pub use rib::RibPoint;
pub use section::SectionDegeneracy;
pub use section::SectionInput;
pub use section::SectionLimit;
pub use section::SectionProof;
pub use set_up::FilletSetUp;
pub use solver::AnalyticShape;
pub use solver::BaseSolverMethod;
pub use solver::SolverFailure;
pub use trace::TraceFailure;
pub use weld::WeldGap;

/// The phrase causes, by variant name: the one list [`BlendFailure::is_phrase`] and the
/// phrase-site scan's test (`phrase_sites::BLEND`) read. It only shrinks, as sites move to
/// typed causes; a new variant is never a phrase cause, so it needs no line here.
/// `phrase_causes!(m(args))` expands to `m!(args; Failed, Missing, ...)`.
macro_rules! phrase_causes {
    ($then:ident($($args:tt)*)) => {
        $then!($($args)*; Failed, Missing, InvalidValue, Inconsistent, BadIntersections,
            NotConverged, OutsideDomain, NotWithinTolerance, PassedOn)
    };
}

/// Whether `cause` is one of the variants named.
macro_rules! matches_phrase_cause {
    ($cause:expr; $($variant:ident),*) => {
        matches!($cause, $(BlendFailure::$variant { .. })|*)
    };
}

/// Why a blend fails: the cause of the typed blend failure record. Its class is
/// [`BlendFailure::class`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BlendFailure {
    /// The search for the parameter `length` along a curve from parameter `start` stopped
    /// at parameter `stopped_at`: its Newton iteration stopped moving before the length
    /// was reached (a length past the curve's end is no failure). Not converged
    /// ([`ErrorKind::NotConverged`]); status `SM_ERR_NOT_CONVERGING`, as upstream's
    /// `FindParameterAtArcLength` reports it.
    ArcLengthNotConverged {
        /// The parameter the search starts from.
        start: f64,
        /// The arc length asked (negative: towards the curve's start).
        length: f64,
        /// The parameter where the iteration stopped.
        stopped_at: f64,
    },
    /// Intersections the routine needs are not usable, as the phrase says (for example "the
    /// two surfaces meet in more than two points"); upstream `SM_ERR_BAD_INTERSECTIONS`. A
    /// phrase cause ([`BlendFailure::is_phrase`]).
    BadIntersections(&'static str),
    /// The ball corner's triangle between its three contacts is not one rational patch
    /// from the pole tried: the far side's image under the stereographic projection is
    /// not one arc of under a half turn (the triangle is too large, or a contact lies at
    /// the pole's antipode), or a weight of the patch's net is not positive. Unsupported
    /// ([`ErrorKind::Unsupported`]): the corner's geometry, not the kernel's fault; a
    /// triangle too large for one patch is fanned into three.
    BallTriangleNotOnePatch {
        /// The contact the patch's pole was put at.
        pole: usize,
    },
    /// At the section at `s` along the trace a variable round's balls change their radius at
    /// least as fast as their centres move (`|r'| = rate >= |c'| = speed`): each ball holds
    /// the next, so no rolling-ball surface exists there (#15256). A refusal
    /// ([`ErrorKind::BallsFold`]).
    /// Status `SM_ERR`.
    BallsNest {
        /// The section's parameter along the trace.
        s: f64,
        /// `|r'|`: how fast the balls' radius changes along the trace.
        rate: f64,
        /// `|c'|`: how fast the balls' centres move along the trace.
        speed: f64,
    },
    /// An input the planar-band contact query reads is not there (a support, an edge use, an
    /// offset, a foot of a drop, ...): the input named. Status `SM_ERR_NULL_POINTER` and the
    /// kind of that status ([`ErrorKind::Missing`]), as the phrase cause it replaces; typed,
    /// so not a phrase cause ([`BlendFailure::is_phrase`]).
    BandInputMissing(BandInput),
    /// A vertex given to bevel is not a vertex of the filleted edges. A check of the
    /// caller's arguments ([`ErrorKind::InvalidInput`]); status `SM_ERR_NULL_POINTER`
    /// (upstream `NER` of its corner).
    BevelVertexNotFilleted,
    /// An end vertex of a blending rail that is not a mate of the face (a special case, such
    /// as a 4x2 concave corner) is not on its original face `face`: the point solve onto the
    /// face's surface found no point within `tolerance`, the largest tolerance it tried. An
    /// empty search ([`ErrorKind::NotFound`]); status `SM_ERR` (upstream's
    /// `SM_FE_END_PNT_DROP_FAILURE` on the fillet edge).
    BlendingRailEndOffFace {
        /// The original face.
        face: crate::topology::FaceId,
        /// The fillet B-rep's vertex at the rail's end.
        vertex: crate::topology::VertexId,
        /// True for the rail's end vertex, false for its start.
        at_end: bool,
        /// The largest tolerance the solve tried.
        tolerance: f64,
    },
    /// The 3D curve of a blending rail on a bilinear face `face` does not drop onto the
    /// face's surface within `tolerance`: the drop found no UV curve (a curve between the
    /// rails' ends that leaves a surface which is not planar). An empty search
    /// ([`ErrorKind::NotFound`]); status `SM_ERR`.
    BlendingRailOffFace {
        /// The original face.
        face: crate::topology::FaceId,
        /// The drop's tolerance: the face's.
        tolerance: f64,
    },
    /// The body's edge `edge` has no curve. An argument check ([`ErrorKind::InvalidInput`]):
    /// the body as supplied; status `SM_ERR_NULL_POINTER`.
    BodyEdgeWithoutCurve {
        /// The edge.
        edge: crate::topology::EdgeId,
    },
    /// A surface binding of the fillet insertion, or a fillet geometry's surface
    /// transferred to a face of the caller's owner body
    /// ([`crate::blend::fillet_geom::p1::FilletGeom::fillet_surface`]), is resolved after
    /// its face's surface was removed: a stale binding the caller kept past an edit of the
    /// body; the failure is at the face. A check of the caller's input
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_NULL_POINTER`.
    BoundSurfaceRemoved,
    /// The face named for a chamfer's first size is neither of its edge's two faces; the
    /// failure is at the edge. A check of the caller's arguments
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    ChamferFaceNotOfEdge,
    /// The chamfer size given for an edge is not one it can take: a distance, chord or angle
    /// that is not finite and positive, setbacks at the edge's wedge that are not finite and
    /// positive (an angle so small the second underflows to 0), offsets that overflow,
    /// any size where the edge's
    /// faces make no wedge (tangent or folded back), or on a knife edge any size but two
    /// distances, or distances whose feet cross; the failure is at the edge. An angle past the room a wedge leaves
    /// is [`crate::error::blend::BlendRefusal::ChamferAngleTooLarge`] instead. A
    /// check of the caller's arguments ([`ErrorKind::InvalidInput`]); status
    /// `SM_ERR_INVALID_INPUT`.
    ChamferSizeInvalid,
    /// A cliff face lacks geometry needed to trim the blend. Status `SM_ERR_NULL_POINTER`.
    /// Its class is [`ErrorKind::Missing`].
    CliffInputMissing {
        /// The face that lacks the input.
        face: crate::topology::FaceId,
        /// The missing geometry.
        input: CliffInput,
    },
    /// A rail of a cliff-rollover geometry is to be trimmed between its vertices, but its
    /// start vertex drops onto the rail's curve at `start`, past `end`, where its end vertex
    /// does: the rail's vertices run against its curve, and no trim that reverses the copy is
    /// built. A missing construction ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    CliffRailEndsReversed {
        /// The rail curve's parameter at the start vertex.
        start: f64,
        /// The rail curve's parameter at the end vertex.
        end: f64,
    },
    /// The fillet surface of a cliff does not cross the curve of the body's edge `edge` its
    /// cliff vertex is classified to: the curve/surface intersection found no point within
    /// `tolerance`. An empty search ([`ErrorKind::NotFound`]); status `SM_ERR`.
    CliffSurfaceMissesEdge {
        /// The body's edge.
        edge: crate::topology::EdgeId,
        /// The intersection's tolerance.
        tolerance: f64,
    },
    /// The interior section did not divide the periodic blend face. Status `SM_ERR`.
    /// Its class is [`ErrorKind::Failed`].
    ClosedCliffWouldNotSplit {
        /// The blend face in the sheet being trimmed.
        face: crate::topology::FaceId,
    },
    /// The two intersection curves of the fillet pairs at a corner where three fillets
    /// meet do not cross: the global search found no common point. An empty search
    /// ([`ErrorKind::NotFound`]); status `SM_ERR`.
    CornerCurvesDoNotMeet,
    /// The two intersection curves of the fillet pairs at a corner where three fillets
    /// meet cross `crossings` times, not once: the corner's vertex is built only at a
    /// single crossing. A missing construction ([`ErrorKind::Unsupported`]); status
    /// `SM_ERR`.
    CornerCurvesMeetMoreThanOnce {
        /// The crossings found.
        crossings: usize,
    },
    /// The step of the fillet executive that computes a corner's edges failed ("Fillet Corner
    /// Error: Corner Edge Computation Failure" in its error info): [`Self::ExecutiveStepFailed`]
    /// of that step, named apart so a caller can tell it by its kind
    /// ([`ErrorKind::CornerEdgesNotComputed`]), neither a defect nor a refusal on its own, so
    /// the kept cause decides; status `SM_ERR`.
    CornerEdgesNotComputed,
    /// A fillet corner step is given a corner, or a pseudo-B-rep, that is not as the corner
    /// topology makes it: `input` names what it lacks or holds otherwise, `entity` the
    /// entity it is about (of the pseudo-B-rep, of the target body, or the corner's vertex)
    /// where the step has one. A check of the caller's corner ([`ErrorKind::InvalidInput`]):
    /// the corner steps (`crate::blend::fillet_corner`) are public and read a `FilletCorner`
    /// and a `FilletBrep` that a caller can build part by part, while the fillet executive
    /// builds them whole before it runs the steps. Status that of the site it replaces
    /// ([`CornerInput::upstream_status`] unless the site says otherwise).
    CornerInputInvalid {
        /// What the corner or its pseudo-B-rep lacks or holds otherwise.
        input: CornerInput,
        /// The entity it is about, where the step has one.
        entity: Option<EntityRef>,
    },
    /// A corner patch surface has no live face in the intermediate body: building the face
    /// on that surface gave none, or it is gone. An empty search ([`ErrorKind::NotFound`]):
    /// neither a defect nor a refusal; status `SM_ERR_NULL_POINTER` (the fork's `NER` of
    /// `GetPatchFaces`).
    CornerPatchFaceNotFound {
        /// The surface's index among the corner's patch surfaces.
        surface: usize,
    },
    /// A fillet corner's surface, patch or face that the corner does not make: the miss
    /// named. Its class and status are the miss's ([`CornerPatchMiss::class`],
    /// [`CornerPatchMiss::upstream_status`]).
    CornerPatchNotMade(CornerPatchMiss),
    /// The drop of a degenerate corner's vertex onto one of its blend's base surfaces found
    /// `solutions` points, not one, and the side of a periodic seam the face's trim lies on
    /// does not pick one of them: no single foot to end the rails at. An empty search
    /// ([`ErrorKind::NotFound`]); status `SM_ERR`.
    CornerPointDropUnresolved {
        /// The points the drop found.
        solutions: usize,
    },
    /// A corner of the fillet was refused at its vertex (the fork's `bRefused`): the
    /// executive's error info holds the corner's error, comment and the size that builds.
    /// [`ErrorKind::Failed`], neither a defect nor a refusal on its own; status `SM_ERR`.
    CornerRefused,
    /// A fillet corner whose edges meet in a shape the corner topology does not build: the
    /// shape named. Unsupported ([`ErrorKind::Unsupported`]), a fact of the body's edges at
    /// the vertex; status that of the site it replaces ([`CornerShape::upstream_status`]).
    CornerShapeNotBuilt(CornerShape),
    /// The intersection of two surfaces at a fillet corner (two fillet surfaces, or a
    /// fillet surface and a side face's extended surface) failed: the intersection's
    /// error is kept as the cause and decides whether the failure is a defect or a
    /// refusal. A failed stage ([`ErrorKind::Failed`]); status `SM_ERR`.
    CornerSurfacesNotIntersected,
    /// A ball or chamfer corner has no construction at the step named: a solve that ends
    /// within rounding found or proved nothing, or the geometry is one the construction
    /// does not build. The step's class ([`CornerStep::class`]); status `SM_ERR`.
    CornerUnbuildable(CornerStep),
    /// The crease trim (#17673) has no construction to end a crease piece of curve kind
    /// `kind` exactly on the meet at its start or end (`at_end`), at parameter `t` of the
    /// crease: a curve with no control polygon (an offset, projected, composite, ...
    /// curve). Unsupported
    /// ([`ErrorKind::Unsupported`]): never a piece left ending short of its meet.
    /// Status `SM_ERR`.
    CreasePieceEndUnbuildable {
        /// The piece's curve kind.
        kind: &'static str,
        /// True for the piece's end, false for its start.
        at_end: bool,
        /// The end's parameter on the crease.
        t: f64,
    },
    /// A blend trimmed at its creases (the fork's `TrimAtCreases`, the bound of its open ends
    /// included) is not built for a reason with no blend-too-large reason
    /// ([`CreaseTrimStop`] says why, and gives the kind). The executive notes the refusal in
    /// its error info as well; status `SM_ERR`.
    CreaseTrimNotBuilt(CreaseTrimStop),
    /// The cross section at an N x 2 corner that is not a closed join lies on one fillet
    /// geometry on both sides: the matching of two adjacent geometries along their common
    /// edge is built only between two geometries. A missing construction
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR_NULL_POINTER` (upstream dereferences the
    /// second solver, which it leaves `NULL` here).
    CrossSectionOnOneGeometry,
    /// A cross-section type is given as unknown. A check of the caller's arguments
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    CrossSectionTypeUnknown,
    /// An input a rail's crossing of an edge is judged from is not there (the crossing's
    /// budget, an edge use's radial, the side edge's curve, the crossing's place on it): the
    /// input named. Status `SM_ERR_NULL_POINTER` and the kind of that status
    /// ([`ErrorKind::Missing`]); typed, so not a phrase cause ([`BlendFailure::is_phrase`]).
    CrossingInputMissing(CrossingInput),
    /// What a rail's crossing of an edge is judged from (a face normal or binormal at the
    /// crossing) was not a finite number, so the crossing is neither classed concave nor
    /// convex (#17016). A defect ([`ErrorKind::StageFailed`]), status `SM_ERR`.
    CrossingNotFinite,
    /// The curve of the body's edge `edge` (a tangent seam a fillet's cap edge runs along) is
    /// of kind `kind` (its type string), which is not of a B-spline class: the cap edge is a
    /// trimmed and extended B-spline copy of it, and this kind has none. An unsupported kind
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR` unless its site says otherwise
    /// (`SM_ERR_NULL_POINTER` where it replaces a `NER`).
    CurveKindNotBuilt {
        /// The body's edge.
        edge: crate::topology::EdgeId,
        /// The curve's kind, as its type string.
        kind: &'static str,
    },
    /// The closest-point solve onto the edge curve found no solution for this query
    /// point ([`ErrorKind::NotFound`]); status `SM_ERR`, not a refusal.
    CurveProjectionEmpty {
        /// The query point's x coordinate.
        x: f64,
        /// The query point's y coordinate.
        y: f64,
        /// The query point's z coordinate.
        z: f64,
    },
    /// A curve the step needs as a B-spline curve, a curve of edge `edge` (its 3D curve, or
    /// a UV trim curve of one of its uses; `None` where the step names no edge), is of kind `kind` (its type string), which is not of
    /// a B-spline class. An unsupported kind ([`ErrorKind::Unsupported`]); status `SM_ERR`
    /// unless its site says otherwise (`SM_ERR_NULL_POINTER` where upstream dereferences
    /// the failed cast).
    CurveWithoutNet {
        /// The edge whose curve (or edge use's UV trim curve) it is, where the step names one.
        edge: Option<crate::topology::EdgeId>,
        /// The curve's kind, as its type string.
        kind: &'static str,
    },
    /// A failure that is the kernel's fault, reviewed at its site, with the written reason:
    /// `why` names the step that failed and why that is the kernel's fault, not the
    /// geometry's. A defect ([`ErrorKind::StageFailed`]); status `SM_ERR` unless its site
    /// says otherwise.
    Defect {
        /// The step that failed, and why that is the kernel's fault.
        why: &'static str,
    },
    /// A curve or surface the ease of a round before a setback blends has no B-spline form
    /// (the fork's `SM_CAST_PTR(SmBSplineSurface/Curve, ..)`; [`EaseGeometry`] says which).
    /// A kind the ease does not build on ([`ErrorKind::Unsupported`]); status
    /// `SM_ERR_NULL_POINTER` (upstream `NER` of the cast).
    EaseGeometryNotBSpline(EaseGeometry),
    /// A thing the ease of a round before a setback reads lacks the input named
    /// ([`EaseInput`]: a corner's vertex, a round's solver, rail, surface or centre line, a
    /// solver's offset surface, a face's surface, an edge's curve or an edge use's face). The
    /// ease reads the caller's body and the rounds of the solvers a caller adds and drives
    /// through the session's own steps (`FilletSession::new_constant_radius_solver`,
    /// `load_solver`, `calc_solver_geometry`, `create_fillet_brep`) alike, so the cause names
    /// what is missing and leaves the blame open, as [`BlendFailure::CliffInputMissing`]
    /// does: status
    /// `SM_ERR_NULL_POINTER` (upstream `NER`) and the kind of that status
    /// ([`ErrorKind::Missing`]), neither a defect nor a refusal.
    EaseInputMissing(EaseInput),
    /// The ease of a round before a setback stops where the geometry gives it nothing to
    /// build on ([`EaseStop`] says which, and gives the kind); status `SM_ERR`.
    EaseNotBuilt(EaseStop),
    /// The edge at `index` of the edges given has no edge use the fillet can roll on (it
    /// does not lie between two faces it can blend). A check of the caller's arguments
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    EdgeNotFilletable {
        /// The edge's index in the edges given.
        index: usize,
    },
    /// The edge at `index` of the edges given is not a live edge of the target body. A check
    /// of the caller's arguments ([`ErrorKind::InvalidInput`]); status
    /// `SM_ERR_INVALID_INPUT`.
    EdgeNotInTarget {
        /// The edge's index in the edges given.
        index: usize,
    },
    /// The fillet insertion's split of an edge at `parameter` is declined by the native split
    /// (`MakeVertexSplitEdge`'s `SM_ERR`): the parameter lies outside the edge or within an
    /// end vertex's tolerance of an end, or the body is not open for edits. The intersector
    /// that asks for the split passes over a failed one. Neither a defect nor a refusal
    /// ([`ErrorKind::Failed`]); status `SM_ERR`.
    EdgeSplitDeclined {
        /// The edge parameter the split was asked at.
        parameter: f64,
    },
    /// An edge use of the caller's body a fillet reads (the first edge use of a solver the
    /// caller set up, or a solver's or side edge use the fillet geometry reads) has no edge;
    /// the failure is at the edge use. A check of the caller's
    /// input ([`ErrorKind::InvalidInput`]); status `SM_ERR_NULL_POINTER`.
    EdgeUseWithoutEdge,
    /// An edge of the caller's body a fillet reads (one a smooth sequence of filleted edges
    /// joins, a filleted edge, an edge of a face it crosses, or a filleted or side edge the
    /// fillet geometry's vertex calculators read) has no curve; the failure is at the edge.
    /// A check of the caller's body ([`ErrorKind::InvalidInput`]); status
    /// `SM_ERR_NULL_POINTER` unless its site says otherwise.
    EdgeWithoutCurve,
    /// The body's edge `edge` lacks a vertex at one of its ends. An argument check
    /// ([`ErrorKind::InvalidInput`]): the body as supplied; status `SM_ERR_NULL_POINTER`.
    EdgeWithoutVertices {
        /// The edge.
        edge: crate::topology::EdgeId,
    },
    /// The side curve of a fillet surface on its end face (their intersection, or the rib
    /// from a tangent end) could not be built: the stage's error is kept as the cause and
    /// decides whether the failure is a defect or a refusal. A failed stage
    /// ([`ErrorKind::Failed`]); status `SM_ERR`.
    EndRibNotBuilt,
    /// The exact blend given to the rational round cannot place the edge's middle round its
    /// cylinder's or cone's axis: from where the axis crosses the conic's plane, the half-line
    /// to the edge's middle (moved along the axis onto the plane) has no direction, or does
    /// not cross the conic ahead of the axis. The plane's section of a cylinder or cone
    /// encloses where its own axis crosses the plane, and an edge of that round lies off the
    /// axis, so the exact blend is not the one of the edge the caller's solver names. A check
    /// of the caller's input ([`ErrorKind::InvalidInput`]); status `SM_ERR`.
    ExactBlendAxisCannotPlaceEdge {
        /// The distance from where the axis crosses the plane to the edge's middle moved onto
        /// it, in the conic's own coordinates (where it is the unit circle); at or below the
        /// kernel's zero the half-line has no direction.
        length: f64,
        /// The discriminant of the half-line's line crossing the conic; negative: it misses
        /// (meaningless when `length` is at or below the kernel's zero).
        discriminant: f64,
        /// Where the half-line crosses the conic, in half-line lengths from the axis, when
        /// the crossing was computed; not positive: behind the axis.
        crossing: Option<f64>,
    },
    /// A step of the fillet executive failed (`FILEXEC_ERR`): the executive's error info
    /// says which (its code and comment, and for a blend too large its reason and the size
    /// that builds), and the error of the stage that failed, where there is one, is kept as
    /// the cause. [`ErrorKind::Failed`], neither a defect nor a refusal on its own, so the
    /// kept cause decides ([`crate::SolidError::is_defect`]); status `SM_ERR`.
    ExecutiveStepFailed,
    /// The body's edge `edge`, which a fillet edge runs along past its end, has `faces`
    /// faces, not two: the extension is the intersection of the edge's two faces' surfaces,
    /// and none is built for another number. A missing construction
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    ExtendedEdgeFaceCount {
        /// The body's edge.
        edge: crate::topology::EdgeId,
        /// The number of its faces.
        faces: usize,
    },
    /// The end of a kept rail's run past a face's boundary lies on the lines of two side
    /// edges of the face (straight edges that are not blended), and the extension joins the
    /// end to one side line only. A construction the overflow
    /// does not build ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    ExtensionEndOnTwoSideLines,
    /// A face given to a surface fillet, or a face of the caller's body a fillet reads, has
    /// no surface; the failure is at the face. A check of the caller's arguments and body
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT` (`SM_ERR_NULL_POINTER`
    /// where a stage reads the surface unchecked, upstream `NER`, and `SM_ERR` where the
    /// fork's tangent roll-over returns that).
    FaceHasNoSurface,
    /// The body's face `face` has no surface. An argument check
    /// ([`ErrorKind::InvalidInput`]): the body as supplied; status `SM_ERR_NULL_POINTER`.
    FaceWithoutSurface {
        /// The face.
        face: crate::topology::FaceId,
    },
    /// The routine could not continue, as the phrase says (for example "the fillet's law
    /// has no value at the base"). Upstream `return SE(SM_ERR)`. A phrase cause
    /// ([`BlendFailure::is_phrase`]).
    Failed(&'static str),
    /// A surface/surface fillet's offset surfaces meet in more than one curve, and the
    /// curves at `first` and `second` of the intersection cross: the fillet would cross
    /// itself, which it does not build. Unsupported ([`ErrorKind::Unsupported`]); status
    /// `SM_ERR`.
    FilletCrossesItself {
        /// The first curve's index in the intersection.
        first: usize,
        /// The second curve's index in the intersection.
        second: usize,
    },
    /// A fillet edge matches none of the `candidates` edges of the stitched fillet B-rep: no
    /// edge's midpoint lies on the fillet edge's curve, or near it, within the edges'
    /// tolerance (valid models reach it, for example a chamfer as wide as its face). An empty
    /// search ([`ErrorKind::NotFound`]); status `SM_ERR`.
    FilletEdgeMatchesNoBrepEdge {
        /// The edges of the fillet B-rep searched.
        candidates: usize,
    },
    /// The closest-point drop of a fillet-by-fillet edge's end vertex (`at_end`: its end, else
    /// its start) onto the edge's curve found no point within `tolerance`. An empty search
    /// ([`ErrorKind::NotFound`]); status `SM_ERR`.
    FilletEndOffIntersectionCurve {
        /// True for the edge's end vertex, false for its start.
        at_end: bool,
        /// The drop's tolerance.
        tolerance: f64,
    },
    /// A fillet end's start or end vertex (`at_end`) is classified to `class`, not to a
    /// side edge use (for example to a vertex of the body, where a rail ends exactly at
    /// one): no fillet end is built from a vertex that is not on a side edge. A missing
    /// construction ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    FilletEndVertexOffSideEdge {
        /// True for the fillet end's end vertex, false for its start.
        at_end: bool,
        /// What the vertex is classified to.
        class: crate::intersect::point_class::PointClassType,
    },
    /// A link of the fillet structures a routine is given (the fillet body, its corners and
    /// solvers) is not there, or not as the routine needs: the link named. The caller's
    /// input ([`ErrorKind::InvalidInput`]): a caller can build those structures with the
    /// public API and leave the link out; status `SM_ERR_NULL_POINTER` where upstream
    /// dereferences the link, `SM_ERR` where it checks it.
    FilletSetUpInvalid(FilletSetUp),
    /// The fillet vertex a vertex calculator runs on has no fillet corner, whose filleted
    /// vertex and kind the calculators read. The caller's input
    /// ([`ErrorKind::InvalidInput`]): the calculators are public, and a fillet vertex a
    /// caller builds need not have a corner; status `SM_ERR_NULL_POINTER` (upstream
    /// dereferences the corner).
    FilletVertexWithoutCorner,
    /// Neither end vertex of a fillet-by-fillet edge was placed: their calculations returned
    /// leaving the statuses `start` and `end`. The class is theirs
    /// ([`unplaced_ends_class`]): a rail that meets no side edge use
    /// ([`crate::blend::ids::FilStatus::NoIntRailEu`]) is an empty search, a
    /// solver that did not converge
    /// ([`crate::blend::ids::FilStatus::SolverNotConverge`]) is not converged,
    /// and any other status is a defect. Status `SM_ERR`.
    FilletXFilletEndsUnplaced {
        /// The start vertex's status.
        start: FilStatus,
        /// The end vertex's status.
        end: FilStatus,
    },
    /// The intersection of the two fillet surfaces of a fillet-by-fillet edge returned no
    /// curve within `tolerance`. An empty search ([`ErrorKind::NotFound`]); status `SM_ERR`.
    FilletsMeetInNoCurve {
        /// The intersection's tolerance.
        tolerance: f64,
    },
    /// The intersection of the two fillet surfaces of a fillet/fillet edge, from its
    /// processed end, failed: the intersection's error is kept as the cause and decides
    /// whether the failure is a defect or a refusal. A failed stage
    /// ([`ErrorKind::Failed`]); status `SM_ERR`.
    FilletsNotIntersected,
    /// A G^n cross-section is asked with an order outside 2 to 4, or a thumbweight of 1 or
    /// more. A check of the caller's arguments ([`ErrorKind::InvalidInput`]); status
    /// `SM_ERR_INVALID_INPUT`.
    GnSectionInvalid {
        /// The continuity order asked.
        order: usize,
        /// The thumbweight asked.
        thumbweight: f64,
    },
    /// A consistency check of the routine's own data did not hold, as the phrase says
    /// (upstream `AERN`, `SM_ERR_ASSERT_FAILURE`). A phrase cause
    /// ([`BlendFailure::is_phrase`]).
    Inconsistent(&'static str),
    /// An input supplied by the blend routine's caller (a solver slot or the body's
    /// topology or geometry) is not there: invalid input ([`ErrorKind::InvalidInput`]),
    /// not a defect or refusal. Status `SM_ERR_NULL_POINTER`; not a phrase cause.
    InputMissing(BlendInput),
    /// The 3D curve built between two rails' ends drops onto the surface of the face `face`
    /// as `curves` UV curves, not one: a curve that crosses a closed surface's seam or
    /// leaves the surface's domain has no one UV curve on it. Unsupported
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    InterpolantDropsToCurves {
        /// The body's face.
        face: crate::topology::FaceId,
        /// The UV curves the drop made.
        curves: usize,
    },
    /// The curve a surface/surface intersection picked has no UV curve on its first surface
    /// (or its second, `on_second`), and the surface's drop of it made none: a curve that
    /// crosses a closed surface's seam has no one UV curve on its domain, and a curve that
    /// leaves the surface has none either. Unsupported ([`ErrorKind::Unsupported`]); status
    /// `SM_ERR`.
    IntersectionCurveHasNoUvCurve {
        /// True for the second surface, false for the first.
        on_second: bool,
    },
    /// The curve a surface/surface intersection picked is of kind `kind` (its type string),
    /// which is not of a B-spline class: the result is a B-spline curve, trimmed or joined
    /// from it, and this kind has none. An unsupported kind ([`ErrorKind::Unsupported`]);
    /// status `SM_ERR` unless its site says otherwise (`SM_ERR_NULL_POINTER` where it
    /// replaces a `NER`).
    IntersectionCurveNotBSpline {
        /// The curve's kind, as its type string.
        kind: &'static str,
    },
    /// Neither end of the intersection curve of a fillet surface with a side face's
    /// extended surface, at a 3x2 mixed corner, drops onto the face `face` the corner's
    /// vertex is on, within ten times the solver's approximation tolerance. An empty
    /// search ([`ErrorKind::NotFound`]); status `SM_ERR`.
    IntersectionEndsOffFace {
        /// The face the vertex is on.
        face: crate::topology::FaceId,
    },
    /// A value the routine is given or computes with is not usable, as the phrase says
    /// (for example "a G^n section's order"). Upstream returns `SM_ERR_INVALID_INPUT` as a
    /// status here, so its kind is [`ErrorKind::InvalidInput`]. A phrase cause
    /// ([`BlendFailure::is_phrase`]); an argument check is [`crate::SolidError::InvalidInput`].
    InvalidValue(&'static str),
    /// The surface direction given for iso curves is neither u nor v. An argument check
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_NULL_POINTER`.
    IsoDirectionNotUOrV,
    /// A Join some of whose blends roll a rail over a smooth far edge of their faces has no
    /// blend whose rails roll on the two faces its shared section ends on, so the section
    /// has no ends to take (#16491). Unsupported ([`ErrorKind::Unsupported`]): the kernel
    /// builds no section for such a Join; status `SM_ERR`.
    JoinBlendsRollOffSection,
    /// A curve of kind `kind` that a blend joins end to end with another
    /// (`SmBSplineCurve::JoinWith`: a fillet corner's edge curves, a removed fillet's edge
    /// curves) has no B-spline part to join. Unsupported ([`ErrorKind::Unsupported`]); status
    /// `SM_ERR_NULL_POINTER` (upstream `NER` of the cast).
    JoinCurveNotBSpline {
        /// The curve's kind.
        kind: &'static str,
    },
    /// The `blend`th blend of a Join (0 for the first) has no ball found in the plane of the
    /// Join's shared section: the plane solve from the ball's feet at the corner's vertex
    /// stopped without a ball. The solve reports no residual, so the stop proves nothing
    /// about the ball. Not converged ([`ErrorKind::NotConverged`]); status `SM_ERR`.
    JoinSectionNotConverged {
        /// The blend's place among the Join's blends.
        blend: usize,
    },
    /// No feature came off the base: putting a kept feature's faces back was the only way not
    /// to leave its hole open, and no construction named why its base patch was not built
    /// (that is [`Reason::Defeature`]). The error that construction failed with, where there
    /// is one, is kept as the cause. A combination the defeature does not support
    /// ([`ErrorKind::Unsupported`]), as the named limits are; status `SM_ERR`.
    KeptFeatureLeavesBaseOpen,
    /// A round kept round a feature standing in its band (the fork's `KeepFeaturesInBands`)
    /// is not built ([`KeepStop`] says why, and gives the kind). The executive notes the
    /// refusal in its error info as well; status `SM_ERR`.
    KeptFeatureNotBuilt(KeepStop),
    /// A search the exact round at a radius law's corner makes finds nothing: the
    /// [`LawCornerSearch`] `what`, at the corner at index `corner` of the round's law corners.
    /// An empty search ([`ErrorKind::NotFound`]): neither a defect nor a refusal; status
    /// `SM_ERR_NULL_POINTER` (the fork's `NER` of the search's result).
    LawCornerNotFound {
        /// The corner's index among the round's law corners.
        corner: usize,
        /// What the search looked for.
        what: LawCornerSearch,
    },
    /// A base radius law, which has no value of its own, is evaluated. Unsupported
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    LawHasNoValue,
    /// A radius law is evaluated over an interval of zero length. A check of the caller's
    /// arguments ([`ErrorKind::InvalidInput`]); status `SM_ERR`.
    LawIntervalEmpty,
    /// A feature's loop does not split the body at the loop edge `edge`: the edge does not
    /// border exactly two faces, one in the feature and one outside it. An argument check
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_ASSERT_FAILURE`.
    LoopDoesNotSplitBody {
        /// The loop edge.
        edge: crate::topology::EdgeId,
    },
    /// The loop edges given branch at `vertex`: more than two of them meet there (a figure
    /// 8), so they do not chain into loops. An argument check ([`ErrorKind::InvalidInput`]);
    /// status `SM_ERR`.
    LoopEdgesBranch {
        /// The vertex where they branch.
        vertex: crate::topology::VertexId,
    },
    /// The face `face` a point or curve is built on (a mate vertex's face, or the face a
    /// rail/rail interpolation curve lies on) has a surface of kind `kind` (its type string),
    /// which is not of a B-spline class: the point or curve is evaluated on the surface's
    /// B-spline extension, and this kind has none. An unsupported kind
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR_NULL_POINTER` (the `NER` of the cast it
    /// replaces).
    MateFaceSurfaceNotBSpline {
        /// The body's face.
        face: crate::topology::FaceId,
        /// The surface's kind, as its type string.
        kind: &'static str,
    },
    /// Something the routine needs is missing, as the phrase says (for example "the edge
    /// use's edge"). Upstream `NER(ptr)` on a `NULL` pointer, or a `NULL` it would
    /// dereference. A phrase cause ([`BlendFailure::is_phrase`]).
    /// Status `SM_ERR_NULL_POINTER`.
    Missing(&'static str),
    /// The Mixed corner (a convex and a concave blend meeting at a tangent seam) has no
    /// construction for its geometry at the step named: a crossing its construction needs
    /// is not there, its shape is degenerate there, or the shape is one the construction
    /// does not build. The step's class ([`MixedStep::class`]); status `SM_ERR`.
    MixedCornerUnbuildable(MixedStep),
    /// The corner's vertex is computed from the fillet vertex `vertex` across a fillet edge,
    /// which is not processed yet: the fillet executive computes a corner's vertices in an
    /// order that processes it first, so only a caller running the corner calculators by
    /// hand out of order reaches this. The caller's set-up ([`ErrorKind::InvalidInput`]);
    /// status `SM_ERR`.
    NeighbourVertexNotProcessed {
        /// The fillet vertex across the edge.
        vertex: crate::topology::VertexId,
    },
    /// No blended edge's curve takes the drop of the middle of an extension's chain, so the
    /// side the blend takes off from is not known. An empty search ([`ErrorKind::NotFound`]);
    /// status `SM_ERR`.
    NoBlendedEdgeNearExtension,
    /// The fillet is given no edges, or the executive asked to preview its fillet holds no
    /// solver (no edge was set up). A check of the caller's arguments
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT` (`SM_ERR` for the
    /// preview).
    NoEdgesGiven,
    /// The faces or the loop edges a defeature was given make no feature: they do not bound
    /// a set of the body's faces that the loops split from the rest. An argument check
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_ASSERT_FAILURE`.
    NoFeatureMade,
    /// A surface fillet is given a face of the first surface's body where the first surface
    /// has none (it is itself that face, or a free surface). A check of the caller's
    /// arguments ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    NoFirstBody,
    /// A blend larger than its faces allow, for the reason named (classes 100 to 124, 128
    /// and 129; [`no_room_class`]): [`ErrorKind::FilletTooLarge`] (100) for a weld bead
    /// larger than its faces take ([`NoRoomReason::BeadCutsFace`],
    /// [`NoRoomReason::LegPastFace`], [`NoRoomReason::NoToeAtLeg`]). A refusal, but for
    /// [`NoRoomReason::CliffSubtractionLeavesNoSolid`], a defect
    /// ([`ErrorKind::CliffSubtractionLeavesNoSolid`]): the failure's fit, where the check
    /// computed one, is the size that builds.
    /// Status `SM_ERR`.
    NoRoom(NoRoomReason),
    /// The routine is asked about no vertex (`None` given for the vertex argument). The
    /// caller's input ([`ErrorKind::InvalidInput`]); status `SM_ERR_NULL_POINTER` (upstream
    /// dereferences it).
    NoVertexGiven,
    /// The nodal quartic has no usable regular arc for the reason named. The reason
    /// decides the class ([`NodalArc::class`]); status `SM_ERR`, not a phrase cause or
    /// refusal.
    NodalArcUnavailable {
        /// Why the nodal arc is unavailable.
        reason: NodalArc,
        /// The tangent cone's discriminant, where computed.
        discriminant: Option<f64>,
        /// Candidate arcs examined (zero before the candidate search).
        candidates: usize,
    },
    /// A blend surface not certified within its tolerance in the work its certificate is
    /// allowed: the G^n section's certificate would halve spans past its budget
    /// ([`crate::blend::fillet_section::section::GN_HALVING_BUDGET`]), or has more stations
    /// than the fork's stop (4096), with spans still over its target (a tenth of the
    /// tolerance). The round is refused (not built), but not as a fact of its geometry: the
    /// budget, not the geometry, decides it, so its class is [`ErrorKind::NotWithinTolerance`],
    /// not one of the refusal classes ([`ErrorKind::is_refusal`] is false), and no size is
    /// named (the budget says nothing about which size would certify). Like a cancellation, no fallback turns it into
    /// another result ([`crate::SolidError::is_unported_or_cancelled`]). Status `SM_ERR`: it
    /// stands for the fork's own stop, the status `SM_ERR` with "the blend could not be
    /// certified within its tolerance", which the port returned as
    /// [`BlendFailure::Failed`] before it was typed.
    NotCertified {
        /// The spans halved when it was refused.
        halvings: usize,
        /// The certificate's stations when it was refused.
        stations: usize,
    },
    /// An iteration did not converge, as the phrase says; upstream
    /// `SM_ERR_NOT_CONVERGING`. A phrase cause ([`BlendFailure::is_phrase`]).
    NotConverged(&'static str),
    /// A result is farther than the tolerance from where it must be, as the phrase says;
    /// upstream `SM_ERR_NOT_WITHIN_TOLERANCE`. A phrase cause
    /// ([`BlendFailure::is_phrase`]).
    NotWithinTolerance(&'static str),
    /// A parameter lies outside its domain, as the phrase says; upstream
    /// `SM_ERR_OUTSIDE_OF_DOMAIN`. A phrase cause ([`BlendFailure::is_phrase`]).
    OutsideDomain(&'static str),
    /// A face or edge a blend's overflow reads lacks the input named (a face's surface, an
    /// edge's curve or one of its vertices). The overflows' helpers, which the trims at
    /// creases and the kept features share, read the caller's body and the sheet the
    /// executive built alike, so the failure names no entity, and the cause
    /// names what is missing and leaves the blame open, as [`BlendFailure::CliffInputMissing`]
    /// does: status `SM_ERR_NULL_POINTER` (upstream `NER`) and the kind of that status
    /// ([`ErrorKind::Missing`]), neither a defect nor a refusal.
    OverflowInputMissing(OverflowInput),
    /// A point of the cliff overflow does not drop onto the geometry named
    /// ([`OverflowDrop`]): the closest-point search found no foot (within ten tolerances, for
    /// an edge's curve). An empty search ([`ErrorKind::NotFound`]); status `SM_ERR`.
    OverflowPointDoesNotDrop(OverflowDrop),
    /// A list of the fillet's parameters (cross-section types, radius types, radii) holds
    /// neither one entry nor one per edge. A check of the caller's arguments
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    ParameterListSizes {
        /// The edges to fillet.
        edges: usize,
        /// The cross-section types given.
        cross_sections: usize,
        /// The radius types given.
        radius_types: usize,
        /// The radii given.
        radii: usize,
    },
    /// A stage the routine calls failed, as the phrase says, and the routine answers with
    /// that stage's `status` (upstream `SER` of the stage's status, or a status chosen at
    /// run time). The stage's error is not kept as a cause: it may be a solidcore-side
    /// failure, which the bare status it replaces did not carry. A phrase cause
    /// ([`BlendFailure::is_phrase`]).
    PassedOn {
        /// What failed.
        what: &'static str,
        /// The status the routine answers with (a comparison detail).
        status: i32,
    },
    /// A list that takes one entry per edge holds `given` entries for `edges` edges. A
    /// check of the caller's arguments ([`ErrorKind::InvalidInput`]); status
    /// `SM_ERR_INVALID_INPUT`.
    PerEdgeListLength {
        /// The edges to fillet.
        edges: usize,
        /// The entries the list holds.
        given: usize,
    },
    /// An end given to a surface/plane crossing could not be put on the crossing within
    /// tolerance. An empty search ([`ErrorKind::NotFound`]); status `SM_ERR`.
    PlaneCurveEndOff {
        /// True for the crossing's end, false for its start.
        at_end: bool,
        /// The larger of the distance from the given end to the crossing point found and
        /// its distance to the plane; `None` when the drop or projection found no point.
        distance: Option<f64>,
    },
    /// The crossing's Hermite fit still has spans farther than a tenth of the tolerance
    /// from the exact curve when its station cap or its 20 refinement passes ran out, or
    /// when a pass found no point to split any of them at.
    /// Not within tolerance ([`ErrorKind::NotWithinTolerance`]); status `SM_ERR`.
    PlaneCurveFitCap {
        /// The stations held when fitting stopped.
        stations: usize,
        /// The refinement passes completed.
        passes: usize,
    },
    /// The crossing's trace leaves the surface's parameter domain in a direction it is not
    /// closed in, before reaching its end. Outside the domain ([`ErrorKind::OutsideDomain`]);
    /// status `SM_ERR`.
    PlaneCurveLeavesDomain {
        /// The station's surface parameter u.
        u: f64,
        /// The station's surface parameter v.
        v: f64,
    },
    /// A surface/plane trace's step was halved below its minimum at a station without a
    /// step being accepted: the march stopped. A defect ([`ErrorKind::StageFailed`]);
    /// status `SM_ERR`.
    PlaneCurveStepVanished {
        /// The last accepted station's surface parameter u.
        u: f64,
        /// The last accepted station's surface parameter v.
        v: f64,
        /// The step after halving.
        step: f64,
        /// The minimum step allowed.
        minimum: f64,
    },
    /// Tracing a surface/plane crossing found a station where the surface touches the
    /// plane: its tangent along the crossing has no length, so the crossing has no direction.
    /// Degenerate ([`ErrorKind::Degenerate`]); status `SM_ERR`.
    PlaneCurveTouches {
        /// The station's surface parameter u.
        u: f64,
        /// The station's surface parameter v.
        v: f64,
    },
    /// The natural quadric read off a support surface is not that surface at the point:
    /// its distance exceeds the tolerance or its normal turns from the surface's.
    /// Not within tolerance ([`ErrorKind::NotWithinTolerance`]); status `SM_ERR`.
    QuadricReadbackMismatch {
        /// The point's distance from the quadric.
        distance: f64,
        /// The largest distance allowed.
        tolerance: f64,
        /// The quadric normal dotted with the surface normal.
        normal_dot: f64,
        /// The smallest normal dot product allowed.
        minimum_normal_dot: f64,
    },
    /// The radius law of a round is not positive at `s`, where the section is built on it:
    /// a check on the caller's law ([`ErrorKind::InvalidInput`]), status `SM_ERR`.
    RadiusLawNotPositive {
        /// The law's parameter.
        s: f64,
        /// The radius the law gives there.
        radius: f64,
    },
    /// The radius type of the edge at `index` is not one an edge's fillet is set up with
    /// (a constant radius, a constant distance or a variable radius). A check of the
    /// caller's arguments ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    RadiusTypeNotForEdges {
        /// The edge's index in the edges given.
        index: usize,
        /// The radius type given.
        kind: crate::blend::ids::FilletSolverType,
    },
    /// The local solve of the crossing of two solvers' rails on the face `face` stopped
    /// without finding it. The solve reports neither its residual nor its iterations, so the
    /// stop proves nothing about the crossing. Not converged ([`ErrorKind::NotConverged`]);
    /// status `SM_ERR`.
    RailCrossingNotConverged {
        /// The face both rails lie on.
        face: crate::topology::FaceId,
    },
    /// At a blending corner a rail meets the side edge `edge` nowhere: every guess along
    /// the side edge, again with a doubled extension, and every continuation of the side
    /// edge past its far end found no point where the rail crosses it. An empty search
    /// ([`ErrorKind::NotFound`]); status `SM_ERR`. (At other corners the same miss is a
    /// vertex status the corner analyses, not a failure.)
    RailEndMissesSideEdge {
        /// The side edge of the body.
        edge: crate::topology::EdgeId,
    },
    /// The drop of a processed end vertex onto its rail failed with an error on its last
    /// attempt: that error is kept as the cause and decides whether the failure is a defect
    /// or a refusal (a drop that found no point is a [`BlendFailure::Defect`]). A failed
    /// stage ([`ErrorKind::Failed`]); status `SM_ERR`.
    RailEndNotDropped,
    /// Not upstream (solidcraft#25137): where the blend's corners at its two ends cut its rail
    /// back, the rail's ends pass each other along it by `overlap` (a length): the corners take
    /// the whole of the rail, so the blend is larger than its edge allows. The executive refuses
    /// it as no room (`NoRoomReason::CornersTakeWholeEdge`), with the largest size that fits
    /// where that follows from the corners. ([`ErrorKind::CornersTakeWholeEdge`]); status
    /// `SM_ERR_INVALID_INPUT`, the status of the negative interval upstream's trim makes there
    /// (`SetMinMax`), so the goldens read the status upstream returns.
    RailEndsCross {
        /// How far the ends pass each other, along the rail.
        overlap: f64,
    },
    /// The rail's curve does not cross the end face's surface (its extension, or an end
    /// cap's plane) within `tolerance`, the solver's approximation tolerance: the rail end
    /// at a mixed-convexity end has no crossing. An empty search ([`ErrorKind::NotFound`]);
    /// status `SM_ERR` (the vertex is marked `SurfIntFailure`).
    RailMissesEndSurface {
        /// The tolerance of the crossing.
        tolerance: f64,
    },
    /// The blending geometry's rail `rail` is not a blending rail: the fillet executive
    /// makes a blends geometry with blending rails only, so only a fillet B-rep set up by
    /// hand gives one. The caller's set-up ([`ErrorKind::InvalidInput`]); status `SM_ERR`.
    RailNotBlending {
        /// The rail.
        rail: crate::topology::EdgeId,
    },
    /// The sampled rational round is farther from its ball or supports than the body's
    /// tolerance ([`ErrorKind::NotWithinTolerance`]); status `SM_ERR`, not a refusal.
    RationalRoundOutOfTolerance {
        /// The sample's absolute radius error (zero for a chamfer).
        radius_error: f64,
        /// The sample's distance from its support (zero away from a rail).
        support_error: f64,
        /// The body's tolerance.
        tolerance: f64,
    },
    /// The rational representation cannot be formed at the named weight step
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR`, not a refusal.
    RationalWeightsUnavailable {
        /// The weight construction that stopped.
        step: WeightStep,
        /// Required segments, smaller endpoint weight, least coefficient, or weight ratio
        /// (the minimum weight instead when not positive), according to `step`.
        observed: f64,
        /// Segment cap, zero endpoint bound, subdivision depth reached, or ratio cap,
        /// according to `step`.
        limit: f64,
    },
    /// A thing of the body a fillet removal reads lacks the topology link named
    /// ([`RemovalInput`]). The removal reads the caller's body and the topology its own
    /// edits leave alike, so the cause names what is missing and leaves the blame open, as
    /// [`BlendFailure::EaseInputMissing`] does: status `SM_ERR_NULL_POINTER` (upstream
    /// `NER`) and the kind of that status ([`ErrorKind::Missing`]), neither a defect nor a
    /// refusal.
    RemovalInputMissing(RemovalInput),
    /// A fillet removal refuses the face it is asked to remove, for the reason named
    /// (classes 130 and 131; [`removal_class`]). A refusal that no size decides.
    /// Status `SM_ERR`.
    RemovalRefused(RemovalRefusal),
    /// A fillet removal stops where a search or a drop finds nothing or stops, where the
    /// geometry it reads gives it nothing to build on, or where an argument of its edits
    /// does not hold ([`RemovalStop`] says which, with its kind and status: `SM_ERR`, or
    /// `SM_ERR_NULL_POINTER` where upstream's `NER` returns it). A failed call it made is
    /// kept as the cause.
    RemovalStopped(RemovalStop),
    /// A tangent end rib on a face the certificate does not enclose still has a span whose
    /// midpoint is off the exact rib by more than the tolerance with `stations` stations,
    /// after `halvings` spans halved, when its station cap (1024 spans) ran out. Not within
    /// tolerance ([`ErrorKind::NotWithinTolerance`]); status `SM_ERR`.
    RibFitCap {
        /// The stations held when fitting stopped.
        stations: usize,
        /// The spans halved.
        halvings: usize,
    },
    /// The drop of `point` of a tangent end rib onto the fillet surface (or, `onto_end`, the
    /// end surface) stopped without a foot within `tolerance`, the rib's approximation
    /// tolerance: the solve that inverts the point on the surface did not converge. A
    /// defect ([`ErrorKind::StageFailed`]); status `SM_ERR`.
    RibPointNotDropped {
        /// Which point of the rib.
        point: RibPoint,
        /// True for the drop onto the end surface, false onto the fillet surface.
        onto_end: bool,
        /// The tolerance of the drop.
        tolerance: f64,
    },
    /// The Newton solve of a tangent end rib's exact point at `t` stopped (it did not
    /// converge in its 40 steps, or its system was singular): at a station of the last span
    /// count tried, so no fit was built, at a span's midpoint of that count, so the fit was
    /// not measured, or at the midpoint of a zero-speed rib's span to halve. A defect
    /// ([`ErrorKind::StageFailed`]); status `SM_ERR`.
    RibStationNotSolved {
        /// The rib's parameter at the span's midpoint.
        t: f64,
    },
    /// The two seam curves of a closed surface are asked for between two fillet vertices
    /// of which neither lies at the surface's corner at v-min (`(u, v) = (min, min)`) nor
    /// at its corner at v-max: both ends of the seam are cut off, and the seam curves are
    /// built only with at most one end cut. A missing construction
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    SeamCornersBothCut,
    /// The fillet vertex at the cut end of a closed surface's seam does not drop onto the
    /// seam's rib (the constant-u iso-curve at u-min) within `tolerance`: the drop that
    /// minimises the distance found no foot. An empty search ([`ErrorKind::NotFound`]);
    /// status `SM_ERR`.
    SeamCutOffRib {
        /// The tolerance of the drop.
        tolerance: f64,
    },
    /// The two seam curves of the surface a UV trim curve is made on are asked for, but
    /// the surface is not closed at its v-min or v-max corners. The fillet executive asks
    /// for them only on a closed join's fillet surface, which it closes, so only a caller
    /// passing another surface reaches this: the caller's input
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR`.
    SeamSurfaceNotClosed,
    /// A G^n section, its system or its stations degenerate where they are built (the
    /// section's area does not fall with its thumbweight, a weight or a length is zero, an
    /// arc is a half turn or more, a normal or tangent vanishes, the faces' normals agree, the
    /// rails or stations have no length, ...): [`ErrorKind::Degenerate`], status `SM_ERR`.
    SectionDegenerate(SectionDegeneracy),
    /// A G^n section's inputs do not fit together (a range past the round's stations, rails
    /// and a centre line over different intervals, a span past the definition's last
    /// station): a check on the caller's input ([`ErrorKind::InvalidInput`]), status
    /// `SM_ERR`.
    SectionInputInvalid(SectionInput),
    /// A plane's section of a natural quadric is not a conic the rational round can use.
    /// The reason decides the class ([`SectionShape::class`]); status `SM_ERR`, not a
    /// phrase cause or refusal.
    SectionNotConic {
        /// The shape of the unusable section.
        reason: SectionShape,
        /// The largest absolute eigenvalue of the plane's quadratic form.
        quadratic_scale: f64,
        /// The remaining one-variable quadratic's discriminant, where computed.
        discriminant: Option<f64>,
        /// The quadratic's value at its centre, where the section is centred.
        centered_value: Option<f64>,
    },
    /// A G^n section's certificate could not prove what it must (a weight or the radius
    /// positive over a box, an enclosure, a bound finite): its
    /// interval enclosures were too wide. Not a fact of the geometry, which a narrower box
    /// may prove, nor the kernel's fault: [`ErrorKind::NotWithinTolerance`], neither defect
    /// nor refusal, like [`BlendFailure::NotCertified`]. Status `SM_ERR`; a certificate
    /// that reads it (with its operation) subdivides the box.
    SectionNotProved(SectionProof),
    /// A G^n section's construction or certificate does not handle its input (a face that
    /// is not a NURBS surface, a weight that is not positive, a blend face whose definition
    /// it does not enclose, an order past the series it holds): [`ErrorKind::Unsupported`],
    /// status `SM_ERR`.
    SectionUnsupported(SectionLimit),
    /// An edge's curve of kind `kind`, in a smooth sequence of filleted edges, has no
    /// B-spline form to join; the failure is at the edge. Unsupported
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR_NULL_POINTER` (upstream `NER` of the
    /// cast).
    SequenceCurveNotBSpline {
        /// The curve's kind.
        kind: &'static str,
    },
    /// The plane of a set-back section passes through a point of the filleted edge that has
    /// `feet` closest points on a solver's offset surface, where the section's solve starts
    /// from the one closest point. Unsupported ([`ErrorKind::Unsupported`]): the kernel
    /// picks no start among several; status `SM_ERR`.
    SetBackFootNotUnique {
        /// The closest points found.
        feet: usize,
    },
    /// A rail's end was looked for along a chain of side edges, each continuing the last
    /// across a vertex (a seam's or a rolled-over edge's), and the chain reached `steps`
    /// edges, the most solidcore follows, without the end. Unsupported
    /// ([`ErrorKind::Unsupported`]): the bound keeps the search's recursion finite; status
    /// `SM_ERR`.
    SideEdgeChainPastBound {
        /// The most side edges followed.
        steps: usize,
    },
    /// The body's edge `edge`, along which an edge-on-edge fillet edge runs (or a piece of its
    /// side-edge chain), has a curve of kind `kind` (its type string), which is not of a
    /// B-spline class: the fillet edge's curve is a trimmed B-spline copy of it, and this
    /// kind has none. An unsupported kind ([`ErrorKind::Unsupported`]); status `SM_ERR`
    /// unless its site says otherwise (`SM_ERR_NULL_POINTER` where it replaces a `NER`).
    SideEdgeCurveNotBSpline {
        /// The body's edge.
        edge: crate::topology::EdgeId,
        /// The curve's kind, as its type string.
        kind: &'static str,
    },
    /// The body's side edge `edge`, along which an edge-on-edge fillet edge at a corner runs,
    /// has no edge use on the face of the edge use `edgeuse` the rail's end lies on, nor on
    /// the face across it: the chain from the corner's vertex to the rail's end has no
    /// start. An empty search ([`ErrorKind::NotFound`]); status `SM_ERR_NULL_POINTER` (the
    /// `NER` it replaces).
    SideEdgeOffRailFace {
        /// The body's side edge.
        edge: crate::topology::EdgeId,
        /// The body's edge use the rail's end lies on.
        edgeuse: crate::topology::EdgeuseId,
    },
    /// A fillet end's vertex lies on the body's side edge `edge` at its curve's parameter
    /// `t`, where that curve's derivative has no length (shorter than the kernel's zero): the
    /// curve's own parametrization stops there (for example at repeated control points), so
    /// the end has no direction to leave the side edge along. A fact of the caller's body,
    /// not of the fillet: a refusal no size decides ([`ErrorKind::SideEdgeDegenerate`]);
    /// status `SM_ERR`.
    SideEdgeTangentVanishes {
        /// The body's side edge.
        edge: crate::topology::EdgeId,
        /// The parameter on the edge's curve.
        t: f64,
    },
    /// A fillet size (a radius, a chamfer's distance, or a setback a chamfer's angle or
    /// chord gives at its edge's wedge) is below eight times the body's
    /// tolerance, the smallest the fillet builds. A check of the caller's arguments
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    SizeBelowResolution {
        /// The size given.
        size: f64,
        /// The body's tolerance.
        tolerance: f64,
    },
    /// A quantity a variable round's skin check computes (a distance from the skin to its
    /// balls, or the balls' radius rate and centre speed at a section) was still not a finite
    /// number, last at the section at `s` along the trace, when the refinement reached its
    /// most rounds or stations (#15256): a defect ([`ErrorKind::StageFailed`]). A value that
    /// is not finite before the cap splits its span instead.
    /// Status `SM_ERR`.
    SkinMeasureNotFinite {
        /// The section's parameter along the trace.
        s: f64,
    },
    /// A variable round's skin of balls' touch circles was still measured farther than
    /// `asked` from its balls when its refinement reached its most rounds or stations
    /// (#15256), or at a round after the first that left some span unmeasured (#27335): the
    /// worst distance measured was `reached` (infinite where a span's section
    /// could not be placed on the skin to be measured), with `stations` stations after
    /// `rounds` rounds. Not within the tolerance ([`ErrorKind::NotWithinTolerance`]): no
    /// tolerance is loosened and the skin is not kept.
    /// Status `SM_ERR`.
    SkinPastStationCap {
        /// The tolerance asked: the solver's approximation tolerance.
        asked: f64,
        /// The largest distance measured from the skin to its balls at the cap.
        reached: f64,
        /// The stations the skin had at the cap.
        stations: usize,
        /// The refinement rounds run.
        rounds: usize,
    },
    /// A failure of the fillet solver (`crate::blend::fillet_solver`): its class and status
    /// are the cause's ([`SolverFailure::class`], status `SM_ERR` unless the cause says
    /// otherwise). Typed, so not a phrase cause ([`BlendFailure::is_phrase`]).
    Solver(SolverFailure),
    /// The face a ball is asked to touch is named by an index past a fillet solver's two
    /// faces, first (0) and second (1). A check of the caller's arguments
    /// ([`ErrorKind::InvalidInput`]); status `SM_ERR_INVALID_INPUT`.
    SolverFaceIndexInvalid {
        /// The face index given.
        index: usize,
    },
    /// At a split end of a four-face bevel, the remaining rail does not cross the opposite
    /// fillet surface within `tolerance` (the tighter of the two solvers' approximation
    /// tolerances) of the end's point: the search found no crossing. An empty search
    /// ([`ErrorKind::NotFound`]); status `SM_ERR`.
    SplitEndRailMissesFillet {
        /// The tolerance of the search.
        tolerance: f64,
    },
    /// The support face `face` at an end of a four-face bevel whose two side-edge rail
    /// crossings both split is curved, and an end of the side edge lies off it. A split end
    /// on a planar support is cut by the plane through the corner, and one on a curved
    /// support by that face's own surface, which holds the side curve only where both of
    /// the edge's ends lie on the face. A refusal no size decides
    /// ([`ErrorKind::SplitEndNotPlanar`]); status `SM_ERR`.
    SplitEndSupportNotPlanar {
        /// The body's support face at the split end.
        face: crate::topology::FaceId,
    },
    /// A fillet edge's split face was recorded without the face that was split or the new
    /// face. The caller's input ([`ErrorKind::InvalidInput`]); status `SM_ERR_NULL_POINTER`
    /// (upstream dereferences both faces).
    SplitFaceNotGiven,
    /// A set-back rail at an N x 2 corner is shorter than the corner's tolerance, so it is
    /// to be squeezed out at an end whose vertex is of type `vertex_type`, not a rail/edge-use
    /// vertex: no squeeze is built at such an end. A missing construction
    /// ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    SqueezeEndNotRailEdgeuse {
        /// The type of the vertex the squeeze would delete.
        vertex_type: crate::blend::ids::FilletVertexType,
    },
    /// A surface/surface intersection asked for the curve that leaves its start along the
    /// heading it was given (`SrfSrfOptions::closed_by_start_direction`) found curves
    /// through both points, but none leaves the start along that heading. An empty search
    /// ([`ErrorKind::NotFound`]): the heading is computed by the kernel's own caller (the
    /// turned-back arc of `fillet_geom::p5`), so a miss is not the user's input; status
    /// `SM_ERR`.
    SrfSrfHeadingNotFollowed,
    /// A surface/surface intersection found no curve through its end points: of the
    /// `candidates` intersection curves, none passes within the approximation tolerance of
    /// both (or of the reference point). An empty search ([`ErrorKind::NotFound`]); status
    /// `SM_ERR`.
    SrfSrfNoCurveThroughEnds {
        /// The intersection curves found and tried.
        candidates: usize,
    },
    /// A stage of the blend failed with no reason the kernel names: a defect. The failure
    /// holds the operation, the status (for the goldens only) and where in solidcore's source
    /// it was built ([`Failure::origin`]). The form not yet reviewed: new code builds
    /// [`BlendFailure::Defect`], a named cause or a refusal instead.
    /// Its class is [`ErrorKind::StageFailed`] (127); status `SM_ERR` unless its site says otherwise.
    StageFailed,
    /// The solve of the ball's position at a station of the blend did not converge: a defect,
    /// never "no root" (a solve that stops proves nothing about the root).
    /// Its class is [`ErrorKind::StationDidNotConverge`] (125); status `SM_ERR`.
    StationDidNotConverge {
        /// The station: the blend's parameter along its spine.
        s: f64,
        /// The residual the solve stopped at (`None` where the solve does not report it).
        residual: Option<f64>,
        /// The tolerance it had to reach.
        tolerance: f64,
        /// The last step it took (`None` where the solve does not report it).
        step: Option<f64>,
        /// The iterations it took (`None` where the solve does not report them).
        iterations: Option<u32>,
    },
    /// The surface of the body's face `face` (or its extension) is of kind `kind` (its type
    /// string), which has no B-spline form, where a fillet edge runs along that face's
    /// extended edge: the extension is intersected only on surfaces with one. An
    /// unsupported kind ([`ErrorKind::Unsupported`]); status `SM_ERR` unless its site says
    /// otherwise (`SM_ERR_NULL_POINTER` where it replaces a `NER`).
    SurfaceKindNotBuilt {
        /// The body's face.
        face: crate::topology::FaceId,
        /// The surface's kind, as its type string.
        kind: &'static str,
    },
    /// The face `face` has a surface of kind `kind` (its type string) with no B-spline form,
    /// which the routine reads. An unsupported kind ([`ErrorKind::Unsupported`]); status
    /// `SM_ERR_NULL_POINTER`.
    SurfaceWithoutBSplineForm {
        /// The face.
        face: crate::topology::FaceId,
        /// The surface's kind, as its type string.
        kind: &'static str,
    },
    /// The end surface's parametrization is singular at a tangent end, at its `(u, v)`
    /// (its first derivatives there span no plane): the zero-speed rib's end conditions
    /// need its tangent plane there, and no construction is built at a singular point. A
    /// missing construction ([`ErrorKind::Unsupported`]); status `SM_ERR`.
    TangentEndSingular {
        /// The end surface's parameter u at the tangent end.
        u: f64,
        /// The end surface's parameter v at the tangent end.
        v: f64,
    },
    /// The fillet executive is given no target body, or is run before one is set. A check
    /// of the caller's arguments ([`ErrorKind::InvalidInput`]); status
    /// `SM_ERR_INVALID_INPUT` (`SM_ERR_NULL_POINTER` where a stage finds it unset).
    TargetNotGiven,
    /// The fillet trace failed, for the reason the [`TraceFailure`] names: the standard and
    /// custom fillet solvers, the fillet intersector and the law corners. Its class and
    /// status are the cause's ([`TraceFailure::class`]; the status as each [`TraceFailure`]
    /// variant says).
    Trace(TraceFailure),
    /// The trace of a fillet geometry's surface intersection, after every seam retry, did not
    /// reach `missed` of its `points` rail-end points (the first is where it starts). An empty
    /// search ([`ErrorKind::NotFound`]); status `SM_ERR`.
    TraceMissesRailEnd {
        /// The rail-end points after the first that the trace did not reach.
        missed: usize,
        /// The rail-end points.
        points: usize,
    },
    /// The collection of the faces the rails enclose reached past a rail (the trim leaks):
    /// the failure's site face, where the check names it, is the face it reached. A defect
    /// ([`ErrorKind::TrimLeaks`]).
    /// Status `SM_ERR`.
    TrimLoopDoesNotSeparate,
    /// The boundary loop of the faces the rails enclose is open: the failure's site vertex
    /// is where. A defect ([`ErrorKind::TrimLeaks`]).
    /// Status `SM_ERR`.
    TrimLoopOpen,
    /// The start or end (or both) of a fillet edge's UV trim curve does not drop onto the
    /// surface: neither the intersecting drops, at seven tolerances growing tenfold from
    /// a billionth of the surface's size, nor the drop that minimises the distance within
    /// `tolerance` found a point. An empty search ([`ErrorKind::NotFound`]); status
    /// `SM_ERR`.
    UvCurveEndOffSurface {
        /// True when the start found no point.
        start: bool,
        /// True when the end found no point.
        end: bool,
        /// The tolerance of the drop that minimises the distance.
        tolerance: f64,
    },
    /// The ends of a fillet edge's UV trim curve drop onto the surface `start_solutions`
    /// and `end_solutions` times (after the solutions within the parameter tolerance of
    /// the first are merged) in a way the curve is not built for: both more than twice,
    /// or one more than twice at points that differ in both parameters (not on a
    /// degenerate side). A missing construction ([`ErrorKind::Unsupported`]); status
    /// `SM_ERR`.
    UvCurveEndsUnresolved {
        /// The solutions of the start.
        start_solutions: usize,
        /// The solutions of the end.
        end_solutions: usize,
    },
    /// The surface a fillet edge's UV trim curve is made on (the surface of face `face`,
    /// where the caller names one) is of kind `kind` (its type string), which is not of a
    /// B-spline class: a trim curve between two points off a common iso-curve is the
    /// surface's section by a plane, made on its B-spline net, and this kind has none. An
    /// unsupported kind ([`ErrorKind::Unsupported`]); status `SM_ERR_NULL_POINTER` (the
    /// `NER` of the cast it replaces).
    UvCurveSurfaceNotBSpline {
        /// The face whose surface it is, where the caller names one.
        face: Option<crate::topology::FaceId>,
        /// The surface's kind, as its type string.
        kind: &'static str,
    },
    /// The edge at `index` of the edges given has a variable radius and no radius law. A
    /// check of the caller's arguments ([`ErrorKind::InvalidInput`]); status
    /// `SM_ERR_INVALID_INPUT`.
    VariableRadiusLawMissing {
        /// The edge's index in the edges given.
        index: usize,
    },
    /// A variable radius is asked and no list of radius laws is given. A check of the
    /// caller's arguments ([`ErrorKind::InvalidInput`]); status `SM_ERR_NULL_POINTER`
    /// (upstream dereferences the list).
    VariableRadiusLawsNotGiven,
    /// A weld bead the kernel does not build yet (#15129, `solidcore_blend::blend::weld_bead`), for
    /// the gap named: not a fact of the geometry and not a defect, so no size is named. Its
    /// class is [`ErrorKind::Unsupported`]. Not upstream.
    /// Status `SM_ERR`.
    WeldNotBuilt(WeldGap),
}

/// The class of [`BlendFailure::FilletXFilletEndsUnplaced`], from the statuses its end
/// vertices' calculations left: [`ErrorKind::NotFound`] where a rail met no side edge use
/// ([`FilStatus::NoIntRailEu`]), else [`ErrorKind::NotConverged`] where a solver did not
/// converge ([`FilStatus::SolverNotConverge`]), else [`ErrorKind::StageFailed`], a defect: a
/// vertex calculation that returns leaves one of those two statuses when it does not place
/// its vertex.
#[must_use]
pub const fn unplaced_ends_class(start: FilStatus, end: FilStatus) -> ErrorKind {
    if matches!(start, FilStatus::NoIntRailEu) || matches!(end, FilStatus::NoIntRailEu) {
        ErrorKind::NotFound
    } else if matches!(start, FilStatus::SolverNotConverge)
        || matches!(end, FilStatus::SolverNotConverge)
    {
        ErrorKind::NotConverged
    } else {
        ErrorKind::StageFailed
    }
}

impl BlendFailure {
    /// The entity the failure names, if any: the entity of a
    /// [`BlendFailure::CornerInputInvalid`] where its step has one.
    #[must_use]
    pub const fn entity(&self) -> Option<EntityRef> {
        match self {
            Self::CornerInputInvalid { entity, .. } => *entity,
            _ => None,
        }
    }

    /// The status the C++ reports for the failure unless its site says otherwise (a
    /// comparison detail).
    #[allow(
        clippy::match_same_arms,
        reason = "one arm per variant, sorted by name, so causes added in parallel touch disjoint lines"
    )]
    pub const fn comparison_status(&self) -> i32 {
        match self {
            Self::ArcLengthNotConverged { .. } => SM_ERR_NOT_CONVERGING,
            Self::BadIntersections(_) => SM_ERR_BAD_INTERSECTIONS,
            Self::BallTriangleNotOnePatch { .. } => SM_ERR,
            Self::BallsNest { .. } => SM_ERR,
            Self::BandInputMissing(_) => SM_ERR_NULL_POINTER,
            Self::BevelVertexNotFilleted => SM_ERR_NULL_POINTER,
            Self::BlendingRailEndOffFace { .. } => SM_ERR,
            Self::BlendingRailOffFace { .. } => SM_ERR,
            Self::BodyEdgeWithoutCurve { .. } => SM_ERR_NULL_POINTER,
            Self::BoundSurfaceRemoved => SM_ERR_NULL_POINTER,
            Self::ChamferFaceNotOfEdge => SM_ERR_INVALID_INPUT,
            Self::ChamferSizeInvalid => SM_ERR_INVALID_INPUT,
            Self::CliffInputMissing { .. } => SM_ERR_NULL_POINTER,
            Self::CliffRailEndsReversed { .. } => SM_ERR,
            Self::CliffSurfaceMissesEdge { .. } => SM_ERR,
            Self::ClosedCliffWouldNotSplit { .. } => SM_ERR,
            Self::CornerCurvesDoNotMeet => SM_ERR,
            Self::CornerCurvesMeetMoreThanOnce { .. } => SM_ERR,
            Self::CornerEdgesNotComputed => SM_ERR,
            Self::CornerInputInvalid { input, .. } => input.upstream_status(),
            Self::CornerPatchFaceNotFound { .. } => SM_ERR_NULL_POINTER,
            Self::CornerPatchNotMade(miss) => miss.upstream_status(),
            Self::CornerPointDropUnresolved { .. } => SM_ERR,
            Self::CornerRefused => SM_ERR,
            Self::CornerShapeNotBuilt(shape) => shape.upstream_status(),
            Self::CornerSurfacesNotIntersected => SM_ERR,
            Self::CornerUnbuildable(_) => SM_ERR,
            Self::CreasePieceEndUnbuildable { .. } => SM_ERR,
            Self::CreaseTrimNotBuilt(_) => SM_ERR,
            Self::CrossSectionOnOneGeometry => SM_ERR_NULL_POINTER,
            Self::CrossSectionTypeUnknown => SM_ERR_INVALID_INPUT,
            Self::CrossingInputMissing(_) => SM_ERR_NULL_POINTER,
            Self::CrossingNotFinite => SM_ERR,
            Self::CurveKindNotBuilt { .. } => SM_ERR,
            Self::CurveProjectionEmpty { .. } => SM_ERR,
            Self::CurveWithoutNet { .. } => SM_ERR,
            Self::Defect { .. } => SM_ERR,
            Self::EaseGeometryNotBSpline(_) => SM_ERR_NULL_POINTER,
            Self::EaseInputMissing(_) => SM_ERR_NULL_POINTER,
            Self::EaseNotBuilt(_) => SM_ERR,
            Self::EdgeNotFilletable { .. } => SM_ERR_INVALID_INPUT,
            Self::EdgeNotInTarget { .. } => SM_ERR_INVALID_INPUT,
            Self::EdgeSplitDeclined { .. } => SM_ERR,
            Self::EdgeUseWithoutEdge => SM_ERR_NULL_POINTER,
            Self::EdgeWithoutCurve => SM_ERR_NULL_POINTER,
            Self::EdgeWithoutVertices { .. } => SM_ERR_NULL_POINTER,
            Self::EndRibNotBuilt => SM_ERR,
            Self::ExactBlendAxisCannotPlaceEdge { .. } => SM_ERR,
            Self::ExecutiveStepFailed => SM_ERR,
            Self::ExtendedEdgeFaceCount { .. } => SM_ERR,
            Self::ExtensionEndOnTwoSideLines => SM_ERR,
            Self::FaceHasNoSurface => SM_ERR_INVALID_INPUT,
            Self::FaceWithoutSurface { .. } => SM_ERR_NULL_POINTER,
            Self::Failed(_) => SM_ERR,
            Self::FilletCrossesItself { .. } => SM_ERR,
            Self::FilletEdgeMatchesNoBrepEdge { .. } => SM_ERR,
            Self::FilletEndOffIntersectionCurve { .. } => SM_ERR,
            Self::FilletEndVertexOffSideEdge { .. } => SM_ERR,
            Self::FilletSetUpInvalid(_) => SM_ERR_NULL_POINTER,
            Self::FilletVertexWithoutCorner => SM_ERR_NULL_POINTER,
            Self::FilletXFilletEndsUnplaced { .. } => SM_ERR,
            Self::FilletsMeetInNoCurve { .. } => SM_ERR,
            Self::FilletsNotIntersected => SM_ERR,
            Self::GnSectionInvalid { .. } => SM_ERR_INVALID_INPUT,
            Self::Inconsistent(_) => SM_ERR_ASSERT_FAILURE,
            Self::InputMissing(_) => SM_ERR_NULL_POINTER,
            Self::InterpolantDropsToCurves { .. } => SM_ERR,
            Self::IntersectionCurveHasNoUvCurve { .. } => SM_ERR,
            Self::IntersectionCurveNotBSpline { .. } => SM_ERR,
            Self::IntersectionEndsOffFace { .. } => SM_ERR,
            Self::InvalidValue(_) => SM_ERR_INVALID_INPUT,
            Self::IsoDirectionNotUOrV => SM_ERR_NULL_POINTER,
            Self::JoinBlendsRollOffSection => SM_ERR,
            Self::JoinCurveNotBSpline { .. } => SM_ERR_NULL_POINTER,
            Self::JoinSectionNotConverged { .. } => SM_ERR,
            Self::KeptFeatureLeavesBaseOpen => SM_ERR,
            Self::KeptFeatureNotBuilt(_) => SM_ERR,
            Self::LawCornerNotFound { .. } => SM_ERR_NULL_POINTER,
            Self::LawHasNoValue => SM_ERR,
            Self::LawIntervalEmpty => SM_ERR,
            Self::LoopDoesNotSplitBody { .. } => SM_ERR_ASSERT_FAILURE,
            Self::LoopEdgesBranch { .. } => SM_ERR,
            Self::MateFaceSurfaceNotBSpline { .. } => SM_ERR_NULL_POINTER,
            Self::Missing(_) => SM_ERR_NULL_POINTER,
            Self::MixedCornerUnbuildable(_) => SM_ERR,
            Self::NeighbourVertexNotProcessed { .. } => SM_ERR,
            Self::NoBlendedEdgeNearExtension => SM_ERR,
            Self::NoEdgesGiven => SM_ERR_INVALID_INPUT,
            Self::NoFeatureMade => SM_ERR_ASSERT_FAILURE,
            Self::NoFirstBody => SM_ERR_INVALID_INPUT,
            Self::NoRoom(_) => SM_ERR,
            Self::NoVertexGiven => SM_ERR_NULL_POINTER,
            Self::NodalArcUnavailable { .. } => SM_ERR,
            Self::NotCertified { .. } => SM_ERR,
            Self::NotConverged(_) => SM_ERR_NOT_CONVERGING,
            Self::NotWithinTolerance(_) => SM_ERR_NOT_WITHIN_TOLERANCE,
            Self::OutsideDomain(_) => SM_ERR_OUTSIDE_OF_DOMAIN,
            Self::OverflowInputMissing(_) => SM_ERR_NULL_POINTER,
            Self::OverflowPointDoesNotDrop(_) => SM_ERR,
            Self::ParameterListSizes { .. } => SM_ERR_INVALID_INPUT,
            Self::PassedOn { status, .. } => *status,
            Self::PerEdgeListLength { .. } => SM_ERR_INVALID_INPUT,
            Self::PlaneCurveEndOff { .. } => SM_ERR,
            Self::PlaneCurveFitCap { .. } => SM_ERR,
            Self::PlaneCurveLeavesDomain { .. } => SM_ERR,
            Self::PlaneCurveStepVanished { .. } => SM_ERR,
            Self::PlaneCurveTouches { .. } => SM_ERR,
            Self::QuadricReadbackMismatch { .. } => SM_ERR,
            Self::RadiusLawNotPositive { .. } => SM_ERR,
            Self::RadiusTypeNotForEdges { .. } => SM_ERR_INVALID_INPUT,
            Self::RailCrossingNotConverged { .. } => SM_ERR,
            Self::RailEndMissesSideEdge { .. } => SM_ERR,
            Self::RailEndNotDropped => SM_ERR,
            Self::RailEndsCross { .. } => SM_ERR_INVALID_INPUT,
            Self::RailMissesEndSurface { .. } => SM_ERR,
            Self::RailNotBlending { .. } => SM_ERR,
            Self::RationalRoundOutOfTolerance { .. } => SM_ERR,
            Self::RationalWeightsUnavailable { .. } => SM_ERR,
            Self::RemovalInputMissing(_) => SM_ERR_NULL_POINTER,
            Self::RemovalRefused(_) => SM_ERR,
            Self::RemovalStopped(stop) => stop.status(),
            Self::RibFitCap { .. } => SM_ERR,
            Self::RibPointNotDropped { .. } => SM_ERR,
            Self::RibStationNotSolved { .. } => SM_ERR,
            Self::SeamCornersBothCut => SM_ERR,
            Self::SeamCutOffRib { .. } => SM_ERR,
            Self::SeamSurfaceNotClosed => SM_ERR,
            Self::SectionDegenerate(_) => SM_ERR,
            Self::SectionInputInvalid(_) => SM_ERR,
            Self::SectionNotConic { .. } => SM_ERR,
            Self::SectionNotProved(_) => SM_ERR,
            Self::SectionUnsupported(_) => SM_ERR,
            Self::SequenceCurveNotBSpline { .. } => SM_ERR_NULL_POINTER,
            Self::SetBackFootNotUnique { .. } => SM_ERR,
            Self::SideEdgeChainPastBound { .. } => SM_ERR,
            Self::SideEdgeCurveNotBSpline { .. } => SM_ERR,
            Self::SideEdgeOffRailFace { .. } => SM_ERR_NULL_POINTER,
            Self::SideEdgeTangentVanishes { .. } => SM_ERR,
            Self::SizeBelowResolution { .. } => SM_ERR_INVALID_INPUT,
            Self::SkinMeasureNotFinite { .. } => SM_ERR,
            Self::SkinPastStationCap { .. } => SM_ERR,
            Self::Solver(s) => s.comparison_status(),
            Self::SolverFaceIndexInvalid { .. } => SM_ERR_INVALID_INPUT,
            Self::SplitEndRailMissesFillet { .. } => SM_ERR,
            Self::SplitEndSupportNotPlanar { .. } => SM_ERR,
            Self::SplitFaceNotGiven => SM_ERR_NULL_POINTER,
            Self::SqueezeEndNotRailEdgeuse { .. } => SM_ERR,
            Self::SrfSrfHeadingNotFollowed => SM_ERR,
            Self::SrfSrfNoCurveThroughEnds { .. } => SM_ERR,
            Self::StageFailed => SM_ERR,
            Self::StationDidNotConverge { .. } => SM_ERR,
            Self::SurfaceKindNotBuilt { .. } => SM_ERR,
            Self::SurfaceWithoutBSplineForm { .. } => SM_ERR_NULL_POINTER,
            Self::TangentEndSingular { .. } => SM_ERR,
            Self::TargetNotGiven => SM_ERR_INVALID_INPUT,
            Self::Trace(t) => t.comparison_status(),
            Self::TraceMissesRailEnd { .. } => SM_ERR,
            Self::TrimLoopDoesNotSeparate => SM_ERR,
            Self::TrimLoopOpen => SM_ERR,
            Self::UvCurveEndOffSurface { .. } => SM_ERR,
            Self::UvCurveEndsUnresolved { .. } => SM_ERR,
            Self::UvCurveSurfaceNotBSpline { .. } => SM_ERR_NULL_POINTER,
            Self::VariableRadiusLawMissing { .. } => SM_ERR_INVALID_INPUT,
            Self::VariableRadiusLawsNotGiven => SM_ERR_NULL_POINTER,
            Self::WeldNotBuilt(_) => SM_ERR,
        }
    }

    /// The failure's class, its stable [`ErrorKind`], derived from the cause: see each
    /// variant. A phrase cause keeps the kind its status had before the record
    /// ([`ErrorKind::Failed`], [`ErrorKind::Missing`], [`ErrorKind::InvalidInput`], ...),
    /// named per variant; [`BlendFailure::PassedOn`] takes the kind of the status it carries
    /// ([`BlendFailure::is_phrase`]).
    #[must_use]
    #[allow(
        clippy::match_same_arms,
        reason = "one arm per variant, sorted by name, so causes added in parallel touch disjoint lines"
    )]
    pub const fn class(&self) -> ErrorKind {
        match self {
            Self::ArcLengthNotConverged { .. } => ErrorKind::NotConverged,
            Self::BadIntersections(_) => ErrorKind::Failed,
            Self::BallTriangleNotOnePatch { .. } => ErrorKind::Unsupported,
            Self::BallsNest { .. } => ErrorKind::BallsFold,
            Self::BandInputMissing(_) => ErrorKind::InvalidInput,
            Self::BevelVertexNotFilleted => ErrorKind::InvalidInput,
            Self::BlendingRailEndOffFace { .. } => ErrorKind::NotFound,
            Self::BlendingRailOffFace { .. } => ErrorKind::NotFound,
            Self::BodyEdgeWithoutCurve { .. } => ErrorKind::InvalidInput,
            Self::BoundSurfaceRemoved => ErrorKind::InvalidInput,
            Self::ChamferFaceNotOfEdge => ErrorKind::InvalidInput,
            Self::ChamferSizeInvalid => ErrorKind::InvalidInput,
            Self::CliffInputMissing { .. } => ErrorKind::InvalidInput,
            Self::CliffRailEndsReversed { .. } => ErrorKind::Unsupported,
            Self::CliffSurfaceMissesEdge { .. } => ErrorKind::NotFound,
            Self::ClosedCliffWouldNotSplit { .. } => ErrorKind::Failed,
            Self::CornerCurvesDoNotMeet => ErrorKind::NotFound,
            Self::CornerCurvesMeetMoreThanOnce { .. } => ErrorKind::Unsupported,
            Self::CornerEdgesNotComputed => ErrorKind::CornerEdgesNotComputed,
            Self::CornerInputInvalid { .. } => ErrorKind::InvalidInput,
            Self::CornerPatchFaceNotFound { .. } => ErrorKind::NotFound,
            Self::CornerPatchNotMade(miss) => miss.class(),
            Self::CornerPointDropUnresolved { .. } => ErrorKind::NotFound,
            Self::CornerRefused => ErrorKind::Failed,
            Self::CornerShapeNotBuilt(_) => ErrorKind::Unsupported,
            Self::CornerSurfacesNotIntersected => ErrorKind::Failed,
            Self::CornerUnbuildable(step) => step.class(),
            Self::CreasePieceEndUnbuildable { .. } => ErrorKind::Unsupported,
            Self::CreaseTrimNotBuilt(stop) => stop.class(),
            Self::CrossSectionOnOneGeometry => ErrorKind::Unsupported,
            Self::CrossSectionTypeUnknown => ErrorKind::InvalidInput,
            Self::CrossingInputMissing(_) => ErrorKind::InvalidInput,
            Self::CrossingNotFinite => ErrorKind::StageFailed,
            Self::CurveKindNotBuilt { .. } => ErrorKind::Unsupported,
            Self::CurveProjectionEmpty { .. } => ErrorKind::NotFound,
            Self::CurveWithoutNet { .. } => ErrorKind::Unsupported,
            Self::Defect { .. } => ErrorKind::StageFailed,
            Self::EaseGeometryNotBSpline(_) => ErrorKind::Unsupported,
            Self::EaseInputMissing(_) => ErrorKind::InvalidInput,
            Self::EaseNotBuilt(stop) => stop.class(),
            Self::EdgeNotFilletable { .. } => ErrorKind::InvalidInput,
            Self::EdgeNotInTarget { .. } => ErrorKind::InvalidInput,
            Self::EdgeSplitDeclined { .. } => ErrorKind::Failed,
            Self::EdgeUseWithoutEdge => ErrorKind::InvalidInput,
            Self::EdgeWithoutCurve => ErrorKind::InvalidInput,
            Self::EdgeWithoutVertices { .. } => ErrorKind::InvalidInput,
            Self::EndRibNotBuilt => ErrorKind::Failed,
            Self::ExactBlendAxisCannotPlaceEdge { .. } => ErrorKind::InvalidInput,
            Self::ExecutiveStepFailed => ErrorKind::Failed,
            Self::ExtendedEdgeFaceCount { .. } => ErrorKind::Unsupported,
            Self::ExtensionEndOnTwoSideLines => ErrorKind::Unsupported,
            Self::FaceHasNoSurface => ErrorKind::InvalidInput,
            Self::FaceWithoutSurface { .. } => ErrorKind::InvalidInput,
            Self::Failed(_) => ErrorKind::Failed,
            Self::FilletCrossesItself { .. } => ErrorKind::Unsupported,
            Self::FilletEdgeMatchesNoBrepEdge { .. } => ErrorKind::NotFound,
            Self::FilletEndOffIntersectionCurve { .. } => ErrorKind::NotFound,
            Self::FilletEndVertexOffSideEdge { .. } => ErrorKind::Unsupported,
            Self::FilletSetUpInvalid(_) => ErrorKind::InvalidInput,
            Self::FilletVertexWithoutCorner => ErrorKind::InvalidInput,
            Self::FilletXFilletEndsUnplaced { start, end } => unplaced_ends_class(*start, *end),
            Self::FilletsMeetInNoCurve { .. } => ErrorKind::NotFound,
            Self::FilletsNotIntersected => ErrorKind::Failed,
            Self::GnSectionInvalid { .. } => ErrorKind::InvalidInput,
            Self::Inconsistent(_) => ErrorKind::Failed,
            Self::InputMissing(_) => ErrorKind::InvalidInput,
            Self::InterpolantDropsToCurves { .. } => ErrorKind::Unsupported,
            Self::IntersectionCurveHasNoUvCurve { .. } => ErrorKind::Unsupported,
            Self::IntersectionCurveNotBSpline { .. } => ErrorKind::Unsupported,
            Self::IntersectionEndsOffFace { .. } => ErrorKind::NotFound,
            Self::InvalidValue(_) => ErrorKind::InvalidInput,
            Self::IsoDirectionNotUOrV => ErrorKind::InvalidInput,
            Self::JoinBlendsRollOffSection => ErrorKind::Unsupported,
            Self::JoinCurveNotBSpline { .. } => ErrorKind::Unsupported,
            Self::JoinSectionNotConverged { .. } => ErrorKind::NotConverged,
            Self::KeptFeatureLeavesBaseOpen => ErrorKind::Unsupported,
            Self::KeptFeatureNotBuilt(stop) => stop.class(),
            Self::LawCornerNotFound { .. } => ErrorKind::NotFound,
            Self::LawHasNoValue => ErrorKind::Unsupported,
            Self::LawIntervalEmpty => ErrorKind::InvalidInput,
            Self::LoopDoesNotSplitBody { .. } => ErrorKind::InvalidInput,
            Self::LoopEdgesBranch { .. } => ErrorKind::InvalidInput,
            Self::MateFaceSurfaceNotBSpline { .. } => ErrorKind::Unsupported,
            Self::Missing(_) => ErrorKind::Missing,
            Self::MixedCornerUnbuildable(step) => step.class(),
            Self::NeighbourVertexNotProcessed { .. } => ErrorKind::InvalidInput,
            Self::NoBlendedEdgeNearExtension => ErrorKind::NotFound,
            Self::NoEdgesGiven => ErrorKind::InvalidInput,
            Self::NoFeatureMade => ErrorKind::InvalidInput,
            Self::NoFirstBody => ErrorKind::InvalidInput,
            Self::NoRoom(reason) => no_room_class(*reason),
            Self::NoVertexGiven => ErrorKind::InvalidInput,
            Self::NodalArcUnavailable { reason, .. } => reason.class(),
            Self::NotCertified { .. } => ErrorKind::NotWithinTolerance,
            Self::NotConverged(_) => ErrorKind::NotConverged,
            Self::NotWithinTolerance(_) => ErrorKind::NotWithinTolerance,
            Self::OutsideDomain(_) => ErrorKind::OutsideDomain,
            Self::OverflowInputMissing(_) => ErrorKind::InvalidInput,
            Self::OverflowPointDoesNotDrop(_) => ErrorKind::NotFound,
            Self::ParameterListSizes { .. } => ErrorKind::InvalidInput,
            // built by no library site, and deleted with the other phrase causes (#21566)
            Self::PassedOn { status, .. } => super::kind_of_status(*status),
            Self::PerEdgeListLength { .. } => ErrorKind::InvalidInput,
            Self::PlaneCurveEndOff { .. } => ErrorKind::NotFound,
            Self::PlaneCurveFitCap { .. } => ErrorKind::NotWithinTolerance,
            Self::PlaneCurveLeavesDomain { .. } => ErrorKind::OutsideDomain,
            Self::PlaneCurveStepVanished { .. } => ErrorKind::StageFailed,
            Self::PlaneCurveTouches { .. } => ErrorKind::Degenerate,
            Self::QuadricReadbackMismatch { .. } => ErrorKind::NotWithinTolerance,
            Self::RadiusLawNotPositive { .. } => ErrorKind::InvalidInput,
            Self::RadiusTypeNotForEdges { .. } => ErrorKind::InvalidInput,
            Self::RailCrossingNotConverged { .. } => ErrorKind::NotConverged,
            Self::RailEndMissesSideEdge { .. } => ErrorKind::NotFound,
            Self::RailEndNotDropped => ErrorKind::Failed,
            Self::RailEndsCross { .. } => ErrorKind::CornersTakeWholeEdge,
            Self::RailMissesEndSurface { .. } => ErrorKind::NotFound,
            Self::RailNotBlending { .. } => ErrorKind::InvalidInput,
            Self::RationalRoundOutOfTolerance { .. } => ErrorKind::NotWithinTolerance,
            Self::RationalWeightsUnavailable { .. } => ErrorKind::Unsupported,
            Self::RemovalInputMissing(_) => ErrorKind::InvalidInput,
            Self::RemovalRefused(reason) => removal_class(*reason),
            Self::RemovalStopped(stop) => stop.class(),
            Self::RibFitCap { .. } => ErrorKind::NotWithinTolerance,
            Self::RibPointNotDropped { .. } => ErrorKind::StageFailed,
            Self::RibStationNotSolved { .. } => ErrorKind::StageFailed,
            Self::SeamCornersBothCut => ErrorKind::Unsupported,
            Self::SeamCutOffRib { .. } => ErrorKind::NotFound,
            Self::SeamSurfaceNotClosed => ErrorKind::InvalidInput,
            Self::SectionDegenerate(_) => ErrorKind::Degenerate,
            Self::SectionInputInvalid(_) => ErrorKind::InvalidInput,
            Self::SectionNotConic { reason, .. } => reason.class(),
            Self::SectionNotProved(_) => ErrorKind::NotWithinTolerance,
            Self::SectionUnsupported(_) => ErrorKind::Unsupported,
            Self::SequenceCurveNotBSpline { .. } => ErrorKind::Unsupported,
            Self::SetBackFootNotUnique { .. } => ErrorKind::Unsupported,
            Self::SideEdgeChainPastBound { .. } => ErrorKind::Unsupported,
            Self::SideEdgeCurveNotBSpline { .. } => ErrorKind::Unsupported,
            Self::SideEdgeOffRailFace { .. } => ErrorKind::NotFound,
            Self::SideEdgeTangentVanishes { .. } => ErrorKind::SideEdgeDegenerate,
            Self::SizeBelowResolution { .. } => ErrorKind::InvalidInput,
            Self::SkinMeasureNotFinite { .. } => ErrorKind::StageFailed,
            Self::SkinPastStationCap { .. } => ErrorKind::NotWithinTolerance,
            Self::Solver(s) => s.class(),
            Self::SolverFaceIndexInvalid { .. } => ErrorKind::InvalidInput,
            Self::SplitEndRailMissesFillet { .. } => ErrorKind::NotFound,
            Self::SplitEndSupportNotPlanar { .. } => ErrorKind::SplitEndNotPlanar,
            Self::SplitFaceNotGiven => ErrorKind::InvalidInput,
            Self::SqueezeEndNotRailEdgeuse { .. } => ErrorKind::Unsupported,
            Self::SrfSrfHeadingNotFollowed => ErrorKind::NotFound,
            Self::SrfSrfNoCurveThroughEnds { .. } => ErrorKind::NotFound,
            Self::StageFailed => ErrorKind::StageFailed,
            Self::StationDidNotConverge { .. } => ErrorKind::StationDidNotConverge,
            Self::SurfaceKindNotBuilt { .. } => ErrorKind::Unsupported,
            Self::SurfaceWithoutBSplineForm { .. } => ErrorKind::Unsupported,
            Self::TangentEndSingular { .. } => ErrorKind::Unsupported,
            Self::TargetNotGiven => ErrorKind::InvalidInput,
            Self::Trace(t) => t.class(),
            Self::TraceMissesRailEnd { .. } => ErrorKind::NotFound,
            Self::TrimLoopDoesNotSeparate => ErrorKind::TrimLeaks,
            Self::TrimLoopOpen => ErrorKind::TrimLeaks,
            Self::UvCurveEndOffSurface { .. } => ErrorKind::NotFound,
            Self::UvCurveEndsUnresolved { .. } => ErrorKind::Unsupported,
            Self::UvCurveSurfaceNotBSpline { .. } => ErrorKind::Unsupported,
            Self::VariableRadiusLawMissing { .. } => ErrorKind::InvalidInput,
            Self::VariableRadiusLawsNotGiven => ErrorKind::InvalidInput,
            Self::WeldNotBuilt(_) => ErrorKind::Unsupported,
        }
    }

    /// True for a phrase cause ([`BlendFailure::Failed`] to [`BlendFailure::PassedOn`]): a
    /// site not yet converted to the record. Its class is the kind its status had before the
    /// record, and it reads as neither a defect nor a refusal
    /// ([`crate::SolidError::is_defect`], [`crate::SolidError::is_refusal`]) until it moves to
    /// a typed cause.
    #[must_use]
    pub const fn is_phrase(&self) -> bool {
        phrase_causes!(matches_phrase_cause(self))
    }

    /// True when the failure stands in for a bare status its site returned (an
    /// [`crate::SolidError::Upstream`] before solidcore described it): the decisions that
    /// read an upstream status ([`crate::error::upstream_status`]) treat it as that status,
    /// and the goldens read it. Every cause does: the status stays reachable for the goldens
    /// while the cause, not the status, decides the type. [`BlendFailure::NotCertified`]
    /// stands for the fork's `SM_ERR` at its certificate's stop (and, past the work budget
    /// solidcore adds, for the same stop reached sooner).
    #[must_use]
    #[allow(
        clippy::match_same_arms,
        reason = "one arm per variant, sorted by name, so causes added in parallel touch disjoint lines"
    )]
    pub const fn replaces_upstream_status(&self) -> bool {
        match self {
            Self::ArcLengthNotConverged { .. } => true,
            Self::BadIntersections(_) => true,
            Self::BallTriangleNotOnePatch { .. } => true,
            Self::BallsNest { .. } => true,
            Self::BandInputMissing(_) => true,
            Self::BevelVertexNotFilleted => true,
            Self::BlendingRailEndOffFace { .. } => true,
            Self::BlendingRailOffFace { .. } => true,
            Self::BodyEdgeWithoutCurve { .. } => true,
            Self::BoundSurfaceRemoved => true,
            Self::ChamferFaceNotOfEdge => true,
            Self::ChamferSizeInvalid => true,
            Self::CliffInputMissing { .. } => true,
            Self::CliffRailEndsReversed { .. } => true,
            Self::CliffSurfaceMissesEdge { .. } => true,
            Self::ClosedCliffWouldNotSplit { .. } => true,
            Self::CornerCurvesDoNotMeet => true,
            Self::CornerCurvesMeetMoreThanOnce { .. } => true,
            Self::CornerEdgesNotComputed => true,
            Self::CornerInputInvalid { .. } => true,
            Self::CornerPatchFaceNotFound { .. } => true,
            Self::CornerPatchNotMade(_) => true,
            Self::CornerPointDropUnresolved { .. } => true,
            Self::CornerRefused => true,
            Self::CornerShapeNotBuilt(_) => true,
            Self::CornerSurfacesNotIntersected => true,
            Self::CornerUnbuildable(_) => true,
            Self::CreasePieceEndUnbuildable { .. } => true,
            Self::CreaseTrimNotBuilt(_) => true,
            Self::CrossSectionOnOneGeometry => true,
            Self::CrossSectionTypeUnknown => true,
            Self::CrossingInputMissing(_) => true,
            Self::CrossingNotFinite => true,
            Self::CurveKindNotBuilt { .. } => true,
            Self::CurveProjectionEmpty { .. } => true,
            Self::CurveWithoutNet { .. } => true,
            Self::Defect { .. } => true,
            Self::EaseGeometryNotBSpline(_) => true,
            Self::EaseInputMissing(_) => true,
            Self::EaseNotBuilt(_) => true,
            Self::EdgeNotFilletable { .. } => true,
            Self::EdgeNotInTarget { .. } => true,
            Self::EdgeSplitDeclined { .. } => true,
            Self::EdgeUseWithoutEdge => true,
            Self::EdgeWithoutCurve => true,
            Self::EdgeWithoutVertices { .. } => true,
            Self::EndRibNotBuilt => true,
            Self::ExactBlendAxisCannotPlaceEdge { .. } => true,
            Self::ExecutiveStepFailed => true,
            Self::ExtendedEdgeFaceCount { .. } => true,
            Self::ExtensionEndOnTwoSideLines => true,
            Self::FaceHasNoSurface => true,
            Self::FaceWithoutSurface { .. } => true,
            Self::Failed(_) => true,
            Self::FilletCrossesItself { .. } => true,
            Self::FilletEdgeMatchesNoBrepEdge { .. } => true,
            Self::FilletEndOffIntersectionCurve { .. } => true,
            Self::FilletEndVertexOffSideEdge { .. } => true,
            Self::FilletSetUpInvalid(_) => true,
            Self::FilletVertexWithoutCorner => true,
            Self::FilletXFilletEndsUnplaced { .. } => true,
            Self::FilletsMeetInNoCurve { .. } => true,
            Self::FilletsNotIntersected => true,
            Self::GnSectionInvalid { .. } => true,
            Self::Inconsistent(_) => true,
            Self::InputMissing(_) => true,
            Self::InterpolantDropsToCurves { .. } => true,
            Self::IntersectionCurveHasNoUvCurve { .. } => true,
            Self::IntersectionCurveNotBSpline { .. } => true,
            Self::IntersectionEndsOffFace { .. } => true,
            Self::InvalidValue(_) => true,
            Self::IsoDirectionNotUOrV => true,
            Self::JoinBlendsRollOffSection => true,
            Self::JoinCurveNotBSpline { .. } => true,
            Self::JoinSectionNotConverged { .. } => true,
            Self::KeptFeatureLeavesBaseOpen => true,
            Self::KeptFeatureNotBuilt(_) => true,
            Self::LawCornerNotFound { .. } => true,
            Self::LawHasNoValue => true,
            Self::LawIntervalEmpty => true,
            Self::LoopDoesNotSplitBody { .. } => true,
            Self::LoopEdgesBranch { .. } => true,
            Self::MateFaceSurfaceNotBSpline { .. } => true,
            Self::Missing(_) => true,
            Self::MixedCornerUnbuildable(_) => true,
            Self::NeighbourVertexNotProcessed { .. } => true,
            Self::NoBlendedEdgeNearExtension => true,
            Self::NoEdgesGiven => true,
            Self::NoFeatureMade => true,
            Self::NoFirstBody => true,
            Self::NoRoom(_) => true,
            Self::NoVertexGiven => true,
            Self::NodalArcUnavailable { .. } => true,
            Self::NotCertified { .. } => true,
            Self::NotConverged(_) => true,
            Self::NotWithinTolerance(_) => true,
            Self::OutsideDomain(_) => true,
            Self::OverflowInputMissing(_) => true,
            Self::OverflowPointDoesNotDrop(_) => true,
            Self::ParameterListSizes { .. } => true,
            Self::PassedOn { .. } => true,
            Self::PerEdgeListLength { .. } => true,
            Self::PlaneCurveEndOff { .. } => true,
            Self::PlaneCurveFitCap { .. } => true,
            Self::PlaneCurveLeavesDomain { .. } => true,
            Self::PlaneCurveStepVanished { .. } => true,
            Self::PlaneCurveTouches { .. } => true,
            Self::QuadricReadbackMismatch { .. } => true,
            Self::RadiusLawNotPositive { .. } => true,
            Self::RadiusTypeNotForEdges { .. } => true,
            Self::RailCrossingNotConverged { .. } => true,
            Self::RailEndMissesSideEdge { .. } => true,
            Self::RailEndNotDropped => true,
            Self::RailEndsCross { .. } => true,
            Self::RailMissesEndSurface { .. } => true,
            Self::RailNotBlending { .. } => true,
            Self::RationalRoundOutOfTolerance { .. } => true,
            Self::RationalWeightsUnavailable { .. } => true,
            Self::RemovalInputMissing(_) => true,
            Self::RemovalRefused(_) => true,
            Self::RemovalStopped(_) => true,
            Self::RibFitCap { .. } => true,
            Self::RibPointNotDropped { .. } => true,
            Self::RibStationNotSolved { .. } => true,
            Self::SeamCornersBothCut => true,
            Self::SeamCutOffRib { .. } => true,
            Self::SeamSurfaceNotClosed => true,
            Self::SectionDegenerate(_) => true,
            Self::SectionInputInvalid(_) => true,
            Self::SectionNotConic { .. } => true,
            Self::SectionNotProved(_) => true,
            Self::SectionUnsupported(_) => true,
            Self::SequenceCurveNotBSpline { .. } => true,
            Self::SetBackFootNotUnique { .. } => true,
            Self::SideEdgeChainPastBound { .. } => true,
            Self::SideEdgeCurveNotBSpline { .. } => true,
            Self::SideEdgeOffRailFace { .. } => true,
            Self::SideEdgeTangentVanishes { .. } => true,
            Self::SizeBelowResolution { .. } => true,
            Self::SkinMeasureNotFinite { .. } => true,
            Self::SkinPastStationCap { .. } => true,
            Self::Solver(_) => true,
            Self::SolverFaceIndexInvalid { .. } => true,
            Self::SplitEndRailMissesFillet { .. } => true,
            Self::SplitEndSupportNotPlanar { .. } => true,
            Self::SplitFaceNotGiven => true,
            Self::SqueezeEndNotRailEdgeuse { .. } => true,
            Self::SrfSrfHeadingNotFollowed => true,
            Self::SrfSrfNoCurveThroughEnds { .. } => true,
            Self::StageFailed => true,
            Self::StationDidNotConverge { .. } => true,
            Self::SurfaceKindNotBuilt { .. } => true,
            Self::SurfaceWithoutBSplineForm { .. } => true,
            Self::TangentEndSingular { .. } => true,
            Self::TargetNotGiven => true,
            Self::Trace(_) => true,
            Self::TraceMissesRailEnd { .. } => true,
            Self::TrimLoopDoesNotSeparate => true,
            Self::TrimLoopOpen => true,
            Self::UvCurveEndOffSurface { .. } => true,
            Self::UvCurveEndsUnresolved { .. } => true,
            Self::UvCurveSurfaceNotBSpline { .. } => true,
            Self::VariableRadiusLawMissing { .. } => true,
            Self::VariableRadiusLawsNotGiven => true,
            Self::WeldNotBuilt(_) => true,
        }
    }
}

impl core::fmt::Display for BlendFailure {
    /// A typed cause is worded from its class and its numbers; a phrase cause by its phrase.
    #[allow(
        clippy::match_same_arms,
        reason = "one arm per variant, sorted by name, so causes added in parallel touch disjoint lines"
    )]
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::ArcLengthNotConverged {
                start,
                length,
                stopped_at,
            } => write!(
                f,
                "{}: the search for the parameter {length} along the curve from {start} stopped at {stopped_at}",
                self.class()
            ),
            Self::BadIntersections(what) => f.write_str(what),
            Self::BallTriangleNotOnePatch { pole } => write!(
                f,
                "{}: the ball corner's triangle is not one rational patch from the pole at contact {pole}",
                self.class()
            ),
            Self::BallsNest { s, rate, speed } => write!(
                f,
                "{}: at s = {s} the balls' radius changes at {rate}, as fast as their centres move ({speed}): no rolling-ball surface exists there",
                self.class()
            ),
            Self::BandInputMissing(input) => write!(f, "{} is missing", input.what()),
            Self::BevelVertexNotFilleted => write!(
                f,
                "{}: a vertex given to bevel is not a vertex of the filleted edges",
                self.class()
            ),
            Self::BlendingRailEndOffFace {
                face,
                vertex,
                at_end,
                tolerance,
            } => write!(
                f,
                "{}: the blending rail's {} vertex {vertex:?} is not on its face {face:?} within {tolerance}",
                self.class(),
                if *at_end { "end" } else { "start" },
            ),
            Self::BlendingRailOffFace { face, tolerance } => write!(
                f,
                "{}: the blending rail's curve does not drop onto its bilinear face {face:?} within {tolerance}",
                self.class()
            ),
            Self::BodyEdgeWithoutCurve { edge } => {
                write!(f, "{}: edge {edge:?} has no curve", self.class())
            }
            Self::BoundSurfaceRemoved => write!(
                f,
                "{}: the face's surface was removed after its binding was captured",
                self.class()
            ),
            Self::ChamferFaceNotOfEdge => write!(
                f,
                "{}: the face named for the chamfer's first size is neither of its edge's faces",
                self.class()
            ),
            Self::ChamferSizeInvalid => write!(
                f,
                "{}: the chamfer size is not one the edge can take (sizes and setbacks finite and positive, offsets finite, faces that make a wedge, on a knife edge two distances)",
                self.class()
            ),
            Self::CliffInputMissing { face, input } => {
                write!(f, "cliff face {face:?} is missing its {}", input.what())
            }
            Self::CliffRailEndsReversed { start, end } => write!(
                f,
                "{}: the cliff rail's start vertex drops onto its curve at {start}, past its end vertex at {end}: no reversed trim is built",
                self.class()
            ),
            Self::CliffSurfaceMissesEdge { edge, tolerance } => write!(
                f,
                "{}: the cliff's fillet surface does not cross the edge {edge:?}'s curve within {tolerance}",
                self.class()
            ),
            Self::ClosedCliffWouldNotSplit { face } => write!(
                f,
                "the closed cliff blend face {face:?} does not divide at its interior section"
            ),
            // (the entity is the failure's site, which the failure prints)
            Self::CornerCurvesDoNotMeet => write!(
                f,
                "{}: the corner's two intersection curves do not cross",
                self.class()
            ),
            Self::CornerCurvesMeetMoreThanOnce { crossings } => write!(
                f,
                "{}: the corner's two intersection curves cross {crossings} times, not once",
                self.class()
            ),
            Self::CornerEdgesNotComputed => write!(
                f,
                "{}: the fillet executive could not compute the edges of a corner (the error info \
                 says which)",
                self.class()
            ),
            Self::CornerInputInvalid { input, .. } => {
                write!(f, "{}: the fillet corner given: {input:?}", self.class())
            }
            Self::CornerPatchFaceNotFound { surface } => write!(
                f,
                "{}: corner patch surface {surface} has no face in the intermediate body",
                self.class()
            ),
            Self::CornerPatchNotMade(miss) => write!(f, "{}: {miss:?}", self.class()),
            // (the entity is the failure's site, which the failure prints)
            Self::CornerPointDropUnresolved { solutions } => write!(
                f,
                "{}: the corner's vertex drops onto the surface at {solutions} points, not one",
                self.class()
            ),
            Self::CornerRefused => write!(
                f,
                "{}: a corner was refused at its vertex (the error info says why)",
                self.class()
            ),
            Self::CornerShapeNotBuilt(shape) => write!(f, "{}: {shape:?}", self.class()),
            Self::CornerSurfacesNotIntersected => write!(
                f,
                "{}: the intersection of the corner's surfaces failed",
                self.class()
            ),
            Self::CornerUnbuildable(step) => write!(
                f,
                "{}: the corner has no construction: {}",
                self.class(),
                step.what()
            ),
            Self::CreasePieceEndUnbuildable { kind, at_end, t } => write!(
                f,
                "{}: the crease piece's {} at t = {t} cannot be ended on its meet: no construction for a {kind} curve there",
                self.class(),
                if *at_end { "end" } else { "start" },
            ),
            Self::CreaseTrimNotBuilt(stop) => write!(f, "{}: {}", self.class(), stop.what()),
            Self::CrossSectionOnOneGeometry => write!(
                f,
                "{}: the N x 2 corner's cross section lies on one fillet geometry on both sides: no matching of a geometry with itself is built there",
                self.class()
            ),
            Self::CrossSectionTypeUnknown => {
                write!(f, "{}: a cross-section type is unknown", self.class())
            }
            Self::CrossingInputMissing(input) => write!(f, "{} is missing", input.what()),
            Self::CrossingNotFinite => write!(
                f,
                "{}: the rail's crossing of an edge is not judged from finite values",
                self.class()
            ),
            Self::CurveKindNotBuilt { edge, kind } => write!(
                f,
                "{}: the tangent seam {edge:?}'s curve is a {kind}, which is not of a B-spline class: no cap edge is copied from it",
                self.class()
            ),
            Self::CurveProjectionEmpty { x, y, z } => write!(
                f,
                "the edge curve has no closest-point solution for ({x}, {y}, {z})"
            ),
            Self::CurveWithoutNet { edge, kind } => {
                write!(f, "{}: the curve", self.class())?;
                if let Some(edge) = edge {
                    write!(f, " of edge {edge:?}")?;
                }
                write!(f, " is a {kind} curve, which is not of a B-spline class")
            }
            Self::Defect { why } => write!(f, "{}: {why}", self.class()),
            Self::EaseGeometryNotBSpline(geometry) => {
                write!(f, "{}: {}", self.class(), geometry.what())
            }
            Self::EaseInputMissing(input) => write!(f, "{}: {}", self.class(), input.what()),
            Self::EaseNotBuilt(stop) => write!(f, "{}: {}", self.class(), stop.what()),
            Self::EdgeNotFilletable { index } => write!(
                f,
                "{}: edge {index} of the edges given has no edge use the fillet can roll on",
                self.class()
            ),
            Self::EdgeNotInTarget { index } => write!(
                f,
                "{}: edge {index} of the edges given is not an edge of the target body",
                self.class()
            ),
            Self::EdgeSplitDeclined { parameter } => write!(
                f,
                "{}: the edge is not split at parameter {parameter} (outside the edge or at an end)",
                self.class()
            ),
            Self::EdgeUseWithoutEdge => {
                write!(f, "{}: an edge use of the body has no edge", self.class())
            }
            Self::EdgeWithoutCurve => write!(
                f,
                "{}: an edge of the body the fillet reads has no curve",
                self.class()
            ),
            Self::EdgeWithoutVertices { edge } => {
                write!(f, "{}: edge {edge:?} lacks an end vertex", self.class())
            }
            Self::EndRibNotBuilt => write!(
                f,
                "{}: the fillet surface's side curve on its end face could not be built",
                self.class()
            ),
            Self::ExactBlendAxisCannotPlaceEdge {
                length,
                discriminant,
                crossing,
            } => {
                write!(
                    f,
                    "{}: the exact blend given cannot place the edge's middle round the cylinder's or \
                     cone's axis (distance {length}, discriminant {discriminant}",
                    self.class()
                )?;
                if let Some(mu) = crossing {
                    write!(f, ", crossing at {mu}")?;
                }
                write!(f, "), so the blend given does not match this edge")
            }
            Self::ExecutiveStepFailed => write!(
                f,
                "{}: a step of the fillet executive failed (the error info says which)",
                self.class()
            ),
            Self::ExtendedEdgeFaceCount { edge, faces } => write!(
                f,
                "{}: the edge {edge:?} a fillet edge runs along past its end has {faces} faces, not two: no extension is built for it",
                self.class()
            ),
            Self::ExtensionEndOnTwoSideLines => write!(
                f,
                "{}: the end of a rail's run past a face's boundary lies on the lines of two of \
                 the face's side edges",
                self.class()
            ),
            Self::FaceHasNoSurface => {
                write!(f, "{}: a face of the fillet has no surface", self.class())
            }
            Self::FaceWithoutSurface { face } => {
                write!(f, "{}: face {face:?} has no surface", self.class())
            }
            Self::Failed(what) => f.write_str(what),
            Self::FilletCrossesItself { first, second } => write!(
                f,
                "{}: the offset surfaces' intersection curves {first} and {second} cross, so the fillet would cross itself",
                self.class()
            ),
            Self::FilletEdgeMatchesNoBrepEdge { candidates } => write!(
                f,
                "{}: the fillet edge matches none of the {candidates} edges of the fillet B-rep",
                self.class()
            ),
            Self::FilletEndOffIntersectionCurve { at_end, tolerance } => write!(
                f,
                "{}: the fillet-by-fillet edge's {} vertex does not drop onto the edge's curve within {tolerance}",
                self.class(),
                if *at_end { "end" } else { "start" },
            ),
            Self::FilletEndVertexOffSideEdge { at_end, class } => write!(
                f,
                "{}: the fillet end's {} vertex is classified to {class:?}, not to a side edge use: no fillet end is built there",
                self.class(),
                if *at_end { "end" } else { "start" },
            ),
            Self::FilletSetUpInvalid(part) => write!(f, "{}: {}", self.class(), part.what()),
            Self::FilletVertexWithoutCorner => write!(
                f,
                "{}: the fillet vertex has no fillet corner",
                self.class()
            ),
            Self::FilletXFilletEndsUnplaced { start, end } => write!(
                f,
                "{}: neither end vertex of the fillet-by-fillet edge is placed (start {start:?}, end {end:?})",
                self.class()
            ),
            Self::FilletsMeetInNoCurve { tolerance } => write!(
                f,
                "{}: the two fillet surfaces' intersection found no curve within {tolerance}",
                self.class()
            ),
            Self::FilletsNotIntersected => write!(
                f,
                "{}: the two fillet surfaces of the fillet/fillet edge could not be intersected from its processed end",
                self.class()
            ),
            Self::GnSectionInvalid { order, thumbweight } => write!(
                f,
                "{}: a G^n cross-section takes an order of 2 to 4 and a thumbweight below 1, not order {order} and thumbweight {thumbweight}",
                self.class()
            ),
            Self::Inconsistent(what) => write!(f, "a consistency check failed: {what}"),
            Self::InputMissing(input) => write!(f, "{} is missing", input.what()),
            Self::InterpolantDropsToCurves { face, curves } => write!(
                f,
                "{}: the curve between the rails' ends drops onto face {face:?} as {curves} UV curves, not one",
                self.class()
            ),
            Self::IntersectionCurveHasNoUvCurve { on_second } => write!(
                f,
                "{}: the intersection curve has no UV curve on the {} surface",
                self.class(),
                if *on_second { "second" } else { "first" },
            ),
            Self::IntersectionCurveNotBSpline { kind } => write!(
                f,
                "{}: the intersection curve is a {kind}, which has no B-spline form",
                self.class()
            ),
            Self::IntersectionEndsOffFace { face } => write!(
                f,
                "{}: neither end of the intersection curve is on face {face:?}",
                self.class()
            ),
            Self::InvalidValue(what) => f.write_str(what),
            Self::IsoDirectionNotUOrV => write!(
                f,
                "{}: the iso curves' direction is neither u nor v",
                self.class()
            ),
            Self::JoinBlendsRollOffSection => write!(
                f,
                "{}: no blend of the Join rolls on the two faces its shared section ends on",
                self.class()
            ),
            Self::JoinCurveNotBSpline { kind } => write!(
                f,
                "{}: a {kind} curve to join end to end has no B-spline part",
                self.class()
            ),
            Self::JoinSectionNotConverged { blend } => write!(
                f,
                "{}: the solve for blend {blend}'s ball in the Join's section plane stopped without a ball",
                self.class()
            ),
            Self::KeptFeatureLeavesBaseOpen => write!(
                f,
                "{}: no feature comes off: each kept feature would leave the base open",
                self.class()
            ),
            Self::KeptFeatureNotBuilt(stop) => write!(f, "{}: {}", self.class(), stop.what()),
            Self::LawCornerNotFound { corner, what } => write!(
                f,
                "{}: law corner {corner} has no {}",
                self.class(),
                what.what()
            ),
            Self::LawHasNoValue => {
                write!(
                    f,
                    "{}: a base radius law has no value of its own",
                    self.class()
                )
            }
            Self::LawIntervalEmpty => write!(
                f,
                "{}: the radius law is evaluated over an interval of zero length",
                self.class()
            ),
            Self::LoopDoesNotSplitBody { edge } => write!(
                f,
                "{}: the feature's loop does not split the body at edge {edge:?}",
                self.class()
            ),
            Self::LoopEdgesBranch { vertex } => write!(
                f,
                "{}: the loop edges branch at vertex {vertex:?}",
                self.class()
            ),
            Self::MateFaceSurfaceNotBSpline { face, kind } => write!(
                f,
                "{}: the face {face:?} has a {kind} surface, which is not of a B-spline class: no point or curve is built on it",
                self.class()
            ),
            Self::Missing(what) => write!(f, "{what} is missing"),
            Self::MixedCornerUnbuildable(step) => write!(
                f,
                "{}: the mixed corner has no construction: {}",
                self.class(),
                step.what()
            ),
            Self::NeighbourVertexNotProcessed { vertex } => write!(
                f,
                "{}: the corner's neighbouring fillet vertex {} is not processed yet",
                self.class(),
                vertex.index()
            ),
            Self::NoBlendedEdgeNearExtension => write!(
                f,
                "{}: no blended edge takes the drop of the middle of an extension's chain",
                self.class()
            ),
            Self::NoEdgesGiven => write!(f, "{}: no edges are given to fillet", self.class()),
            Self::NoFeatureMade => write!(
                f,
                "{}: the faces or loop edges given make no feature the loops split from the body",
                self.class()
            ),
            Self::NoFirstBody => write!(
                f,
                "{}: a face of the first surface's body is given where the first surface has no body",
                self.class()
            ),
            Self::NoRoom(reason) => write!(f, "{}: {reason:?}", self.class()),
            Self::NoVertexGiven => write!(f, "{}: no vertex given", self.class()),
            Self::NodalArcUnavailable {
                reason,
                discriminant,
                candidates,
            } => write!(
                f,
                "the nodal quartic has no usable arc: {reason:?} (discriminant {discriminant:?}, {candidates} candidates examined)"
            ),
            Self::NotCertified { halvings, stations } => write!(
                f,
                "the blend could not be certified within its tolerance in the work allowed \
                 ({halvings} spans halved, {stations} stations)"
            ),
            Self::NotConverged(what) => f.write_str(what),
            Self::NotWithinTolerance(what) => f.write_str(what),
            Self::OutsideDomain(what) => f.write_str(what),
            Self::OverflowInputMissing(input) => write!(f, "{}: {}", self.class(), input.what()),
            Self::OverflowPointDoesNotDrop(drop) => {
                write!(f, "{}: {}", self.class(), drop.what())
            }
            Self::ParameterListSizes {
                edges,
                cross_sections,
                radius_types,
                radii,
            } => write!(
                f,
                "{}: the fillet's parameter lists ({cross_sections} cross-section types, {radius_types} radius types, {radii} radii) each take one entry or one per edge, for {edges} edges",
                self.class()
            ),
            Self::PassedOn { what, .. } => f.write_str(what),
            Self::PerEdgeListLength { edges, given } => write!(
                f,
                "{}: a list of one entry per edge holds {given} entries for {edges} edges",
                self.class()
            ),
            Self::PlaneCurveEndOff { at_end, distance } => {
                write!(
                    f,
                    "{}: the crossing's {} is off the surface or the plane",
                    self.class(),
                    if *at_end { "end" } else { "start" },
                )?;
                match distance {
                    Some(distance) => write!(f, " by {distance}"),
                    None => f.write_str(": the drop or projection found no point"),
                }
            }
            Self::PlaneCurveFitCap { stations, passes } => write!(
                f,
                "{}: the crossing's Hermite fit is still off the exact curve by more than a tenth of the tolerance with {stations} stations after {passes} passes",
                self.class()
            ),
            Self::PlaneCurveLeavesDomain { u, v } => write!(
                f,
                "{}: the crossing leaves the surface's domain at (u, v) = ({u}, {v}) before its end",
                self.class()
            ),
            Self::PlaneCurveStepVanished {
                u,
                v,
                step,
                minimum,
            } => write!(
                f,
                "{}: the crossing's step at (u, v) = ({u}, {v}) was halved to {step}, below its minimum {minimum}, without an accepted step",
                self.class()
            ),
            Self::PlaneCurveTouches { u, v } => write!(
                f,
                "{}: the surface touches the plane at (u, v) = ({u}, {v}): the crossing has no direction",
                self.class()
            ),
            Self::QuadricReadbackMismatch {
                distance,
                tolerance,
                normal_dot,
                minimum_normal_dot,
            } => write!(
                f,
                "the quadric read off the support surface does not match it: distance {distance} (tolerance {tolerance}), normal dot {normal_dot} (minimum {minimum_normal_dot})"
            ),
            Self::RadiusLawNotPositive { s, radius } => write!(
                f,
                "{}: the radius law is {radius} at s = {s}, not positive",
                self.class()
            ),
            Self::RadiusTypeNotForEdges { index, kind } => write!(
                f,
                "{}: edge {index}'s radius type {kind:?} is not one an edge's fillet is set up with",
                self.class()
            ),
            Self::RailCrossingNotConverged { face } => write!(
                f,
                "{}: the local solve of the two rails' crossing on the face {face:?} stopped without finding it",
                self.class()
            ),
            Self::RailEndMissesSideEdge { edge } => write!(
                f,
                "{}: the rail meets the side edge {edge:?} nowhere",
                self.class()
            ),
            Self::RailEndNotDropped => write!(
                f,
                "{}: the drop of a processed end vertex onto its rail failed",
                self.class()
            ),
            Self::RailEndsCross { overlap } => write!(
                f,
                "{}: where the corners cut the rail back, its ends pass each other by {overlap}",
                self.class()
            ),
            Self::RailMissesEndSurface { tolerance } => write!(
                f,
                "{}: the rail does not cross the end face's surface within {tolerance}",
                self.class()
            ),
            Self::RailNotBlending { rail } => write!(
                f,
                "{}: rail {} of the blending geometry is not a blending rail",
                self.class(),
                rail.index()
            ),
            Self::RationalRoundOutOfTolerance {
                radius_error,
                support_error,
                tolerance,
            } => write!(
                f,
                "the rational round misses its definition: radius error {radius_error}, support error {support_error}, tolerance {tolerance}"
            ),
            Self::RationalWeightsUnavailable {
                step,
                observed,
                limit,
            } => write!(
                f,
                "the rational weights cannot be formed at {step:?}: observed {observed}, limit {limit}"
            ),
            Self::RemovalInputMissing(input) => write!(f, "{}: {}", self.class(), input.what()),
            Self::RemovalRefused(reason) => write!(f, "{}: {reason:?}", self.class()),
            Self::RemovalStopped(stop) => write!(f, "{}: {}", self.class(), stop.what()),
            Self::RibFitCap { stations, halvings } => write!(
                f,
                "{}: the tangent end rib is still off the exact rib by more than the tolerance with {stations} stations after {halvings} spans halved",
                self.class()
            ),
            Self::RibPointNotDropped {
                point,
                onto_end,
                tolerance,
            } => write!(
                f,
                "{}: the drop of the tangent end rib's {} onto the {} surface stopped without a foot within {tolerance}",
                self.class(),
                point.what(),
                if *onto_end { "end" } else { "fillet" },
            ),
            Self::RibStationNotSolved { t } => write!(
                f,
                "{}: the solve of the tangent end rib's exact point at t = {t} stopped",
                self.class()
            ),
            Self::SeamCornersBothCut => write!(
                f,
                "{}: neither end of the seam curves is at a corner of the closed surface: both ends cut off",
                self.class()
            ),
            Self::SeamCutOffRib { tolerance } => write!(
                f,
                "{}: the seam's cut end does not drop onto the seam's rib within {tolerance}",
                self.class()
            ),
            Self::SeamSurfaceNotClosed => write!(
                f,
                "{}: the surface whose seam curves are asked for is not closed",
                self.class()
            ),
            Self::SectionDegenerate(what) => write!(f, "{}: {}", self.class(), what.what()),
            Self::SectionInputInvalid(what) => write!(f, "{}: {}", self.class(), what.what()),
            Self::SectionNotConic {
                reason,
                quadratic_scale,
                discriminant,
                centered_value,
            } => write!(
                f,
                "the plane's quadric section is not a usable conic: {reason:?} (quadratic scale {quadratic_scale}, discriminant {discriminant:?}, centred value {centered_value:?})"
            ),
            Self::SectionNotProved(what) => write!(
                f,
                "{}: the section's certificate did not prove {}",
                self.class(),
                what.what()
            ),
            Self::SectionUnsupported(limit) => match limit {
                SectionLimit::CurveWeightNotPositive => {
                    write!(f, "{}: a curve's weights are not positive", self.class())
                }
                SectionLimit::DefinitionFaceNotOneRadius => write!(
                    f,
                    "{}: only a round of one radius between NURBS faces is certified by its definition",
                    self.class()
                ),
                SectionLimit::DegreeBelowOne => {
                    write!(f, "{}: a curve or face is of degree 0", self.class())
                }
                SectionLimit::FaceNotNurbs => write!(
                    f,
                    "{}: a face is not a NURBS surface: its section of order 2 and up cannot be built or certified",
                    self.class()
                ),
                SectionLimit::FaceWeightNotPositive => {
                    write!(f, "{}: a face's weights are not positive", self.class())
                }
                SectionLimit::OrderPastSeries { order, most } => write!(
                    f,
                    "{}: the order {order} is past the most the series hold ({most})",
                    self.class()
                ),
            },
            Self::SequenceCurveNotBSpline { kind } => write!(
                f,
                "{}: a {kind} curve of a smooth sequence of filleted edges has no B-spline form to join",
                self.class()
            ),
            Self::SetBackFootNotUnique { feet } => write!(
                f,
                "{}: the set-back section's point has {feet} closest points on the offset surface, not one",
                self.class()
            ),
            Self::SideEdgeChainPastBound { steps } => write!(
                f,
                "{}: the rail's end was not found within {steps} side edges",
                self.class()
            ),
            Self::SideEdgeCurveNotBSpline { edge, kind } => write!(
                f,
                "{}: the edge {edge:?}'s curve is a {kind}, which is not of a B-spline class: no fillet edge is copied from it",
                self.class()
            ),
            Self::SideEdgeOffRailFace { edge, edgeuse } => write!(
                f,
                "{}: the side edge {edge:?} has no use on the face of the edge use {edgeuse:?} the rail ends on, nor on the face across it",
                self.class()
            ),
            Self::SideEdgeTangentVanishes { edge, t } => write!(
                f,
                "{}: the side edge {edge:?}'s curve has no tangent at t = {t}, where the fillet's end meets it",
                self.class()
            ),
            Self::SizeBelowResolution { size, tolerance } => write!(
                f,
                "{}: the size {size} is below eight times the body's tolerance {tolerance}, the smallest a fillet builds",
                self.class()
            ),
            Self::SkinMeasureNotFinite { s } => write!(
                f,
                "{}: the skin check computed a value that is not finite at s = {s}",
                self.class()
            ),
            Self::SkinPastStationCap {
                asked,
                reached,
                stations,
                rounds,
            } => write!(
                f,
                "{}: the round's skin is {reached} from its balls, past {asked}, with {stations} stations after {rounds} rounds",
                self.class()
            ),
            Self::Solver(cause) => cause.fmt(f),
            Self::SolverFaceIndexInvalid { index } => write!(
                f,
                "{}: a fillet solver's faces are its first (0) and second (1), not face {index}",
                self.class()
            ),
            Self::SplitEndRailMissesFillet { tolerance } => write!(
                f,
                "{}: the bevel's remaining rail does not cross the opposite fillet surface within {tolerance} of the split end",
                self.class()
            ),
            Self::SplitEndSupportNotPlanar { face } => write!(
                f,
                "{}: the support face {face:?} at the bevel's split end is curved and an end of the side edge lies off it, so neither a plane nor that face's surface holds the split end's side curve",
                self.class()
            ),
            Self::SplitFaceNotGiven => write!(
                f,
                "{}: the face that was split or the new face was not given",
                self.class()
            ),
            Self::SqueezeEndNotRailEdgeuse { vertex_type } => write!(
                f,
                "{}: the set-back rail to squeeze ends at a {vertex_type:?} vertex, not a rail/edge-use vertex: no squeeze is built there",
                self.class()
            ),
            Self::SrfSrfHeadingNotFollowed => write!(
                f,
                "{}: no intersection curve through the points leaves the start along the heading given",
                self.class()
            ),
            Self::SrfSrfNoCurveThroughEnds { candidates } => write!(
                f,
                "{}: none of the {candidates} intersection curves passes through the end points",
                self.class()
            ),
            Self::StageFailed => write!(f, "{}", self.class()),
            Self::StationDidNotConverge {
                s,
                residual,
                tolerance,
                step,
                iterations,
            } => {
                let shown = |x: Option<String>| x.unwrap_or_else(|| "unreported".into());
                write!(
                    f,
                    "{}: the station at s = {s} did not converge: residual {} > {tolerance} after {} iterations (last step {})",
                    self.class(),
                    shown(residual.map(|r| r.to_string())),
                    shown(iterations.map(|n| n.to_string())),
                    shown(step.map(|d| d.to_string())),
                )
            }
            Self::SurfaceKindNotBuilt { face, kind } => write!(
                f,
                "{}: the face {face:?}'s surface is a {kind}, which has no B-spline form: its extended edge is not intersected on it",
                self.class()
            ),
            Self::SurfaceWithoutBSplineForm { face, kind } => write!(
                f,
                "{}: face {face:?}'s {kind} surface has no B-spline form",
                self.class()
            ),
            Self::TangentEndSingular { u, v } => write!(
                f,
                "{}: the end surface is singular at the tangent end, (u, v) = ({u}, {v}): no zero-speed rib is built there",
                self.class()
            ),
            Self::TargetNotGiven => {
                write!(f, "{}: the fillet has no target body", self.class())
            }
            Self::Trace(t) => write!(f, "{}: {t}", t.class()),
            Self::TraceMissesRailEnd { missed, points } => write!(
                f,
                "{}: the fillet surface's trace missed {missed} of its {points} rail-end points",
                self.class()
            ),
            Self::TrimLoopDoesNotSeparate => {
                write!(
                    f,
                    "{}: the faces the rails enclose reach past the rails (the trim loop does not separate)",
                    self.class()
                )
            }
            Self::TrimLoopOpen => write!(f, "{}: the trim loop is open", self.class()),
            Self::UvCurveEndOffSurface {
                start,
                end,
                tolerance,
            } => write!(
                f,
                "{}: the UV trim curve's {} not drop onto the surface (last tolerance {tolerance})",
                self.class(),
                match (start, end) {
                    (true, true) => "start and end do",
                    (true, false) => "start does",
                    _ => "end does",
                },
            ),
            Self::UvCurveEndsUnresolved {
                start_solutions,
                end_solutions,
            } => write!(
                f,
                "{}: the UV trim curve's ends drop onto the surface {start_solutions} and {end_solutions} times, which no curve is built for",
                self.class()
            ),
            Self::UvCurveSurfaceNotBSpline { face, kind } => {
                write!(f, "{}: the UV curve's surface", self.class())?;
                if let Some(face) = face {
                    write!(f, " of face {face:?}")?;
                }
                write!(f, " is a {kind} surface, which is not of a B-spline class")
            }
            Self::VariableRadiusLawMissing { index } => write!(
                f,
                "{}: edge {index} of the edges given has a variable radius and no radius law",
                self.class()
            ),
            Self::VariableRadiusLawsNotGiven => write!(
                f,
                "{}: a variable radius is asked and no radius laws are given",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::BeadsMeetAtVertex) => write!(
                f,
                "{}: this corner of weld beads meeting at a vertex is not built yet (#17916)",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::ConcaveNotProved) => write!(
                f,
                "{}: a concave weld bead is built only on planes and on the outside of cylinders, cones and spheres so far; on this face its arc is not proved to stay off the face",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::ConvexNotProved) => write!(
                f,
                "{}: a convex weld bead on a joint that is not a straight edge between two planes is built only on planes and on the outside of cylinders, cones and spheres so far; on this face its arc is not proved to stay off the face",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::CurvedJoint) => write!(
                f,
                "{}: the exact weld bead is built only along a straight edge between two planes; the bead body builds on any joint",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::FaceBeyondToe) => write!(
                f,
                "{}: a convex weld bead is not built where another face of the part stands over it beyond a toe (an undercut lip, a dovetail, a hem); this face crosses the toe's normal within the bead's reach",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::HalvesDifferAtCorner) => write!(
                f,
                "{}: two beads of two halves meet at this sharp outside corner with different halves on a face they share (their faces are named in other orders, and each half is its own face's); the corner joins them only where each face has the same half on both",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::ObtuseToe) => write!(
                f,
                "{}: a weld bead with an obtuse toe (one leg at most the other's cosine of the angle between the faces) is not built yet",
                self.class()
            ),
            Self::WeldNotBuilt(WeldGap::StripNotProved) => write!(
                f,
                "{}: a weld bead between two bodies is built only where its strip from the root to the toe is proved on the face; here the proof did not finish",
                self.class()
            ),
        }
    }
}

impl crate::SolidError {
    /// [`crate::SolidError::Failed`] for a blend routine that fails with `failure`.
    #[must_use]
    #[track_caller]
    pub fn blend(operation: &'static str, failure: BlendFailure) -> Self {
        Failure::new(operation, failure).into_error()
    }

    /// [`crate::SolidError::Failed`] for a blend routine that fails with `failure` about
    /// `entity` (where the bare status it replaces named one).
    #[must_use]
    #[track_caller]
    pub fn blend_at(operation: &'static str, failure: BlendFailure, entity: EntityRef) -> Self {
        Failure::new(operation, failure).at(entity).into_error()
    }

    /// [`crate::SolidError::Failed`] for a blend routine that could not continue, as the
    /// phrase says, with status [`SM_ERR`] (upstream `return SE(SM_ERR)`): a phrase
    /// cause. Only tests build it now: no site in the kernel keeps the phrase.
    #[cfg(any(feature = "test-support", feature = "test-support"))]
    #[must_use]
    #[track_caller]
    pub fn blend_failed(operation: &'static str, what: &'static str) -> Self {
        Self::blend(operation, BlendFailure::Failed(what))
    }

    /// [`crate::SolidError::Failed`] for something a blend routine needs that is not there,
    /// as the phrase says, with status [`SM_ERR_NULL_POINTER`] (upstream `NER(ptr)` on a
    /// `NULL` pointer): a phrase cause. Only tests build it now: no site in the kernel
    /// keeps the phrase (#19829).
    #[cfg(any(feature = "test-support", feature = "test-support"))]
    #[must_use]
    #[track_caller]
    pub fn blend_missing(operation: &'static str, what: &'static str) -> Self {
        Self::blend(operation, BlendFailure::Missing(what))
    }

    /// [`crate::SolidError::Failed`] for an input of the planar-band contact query that is
    /// not there ([`BlendFailure::BandInputMissing`]), with status [`SM_ERR_NULL_POINTER`].
    #[must_use]
    #[track_caller]
    pub fn blend_band_input_missing(operation: &'static str, input: BandInput) -> Self {
        Self::blend(operation, BlendFailure::BandInputMissing(input))
    }

    /// [`crate::SolidError::Failed`] for an input of a rail crossing's judgement that is not
    /// there ([`BlendFailure::CrossingInputMissing`]), with status [`SM_ERR_NULL_POINTER`].
    #[must_use]
    #[track_caller]
    pub fn blend_crossing_input_missing(operation: &'static str, input: CrossingInput) -> Self {
        Self::blend(operation, BlendFailure::CrossingInputMissing(input))
    }

    /// [`crate::SolidError::Failed`] for a value a blend routine is given or computes with
    /// that is not usable, as the phrase says, with status [`SM_ERR_INVALID_INPUT`]
    /// (upstream `return(SM_ERR_INVALID_INPUT)`): a phrase cause.
    #[cfg(feature = "test-support")]
    #[must_use]
    #[track_caller]
    pub fn blend_invalid_value(operation: &'static str, what: &'static str) -> Self {
        Self::blend(operation, BlendFailure::InvalidValue(what))
    }

    /// [`crate::SolidError::Failed`] for a fillet solver failure ([`BlendFailure::Solver`]),
    /// with the cause's status.
    #[must_use]
    #[track_caller]
    pub fn blend_solver(operation: &'static str, failure: SolverFailure) -> Self {
        Self::blend(operation, BlendFailure::Solver(failure))
    }

    /// [`crate::SolidError::Failed`] for a value the kernel built itself and then did not
    /// find (upstream `NER(ptr)` on a `NULL` pointer): a defect, [`BlendFailure::Defect`]
    /// with `why`, keeping the status [`SM_ERR_NULL_POINTER`].
    #[must_use]
    #[track_caller]
    pub fn blend_null_defect(operation: &'static str, why: &'static str) -> Self {
        Failure::new(operation, BlendFailure::Defect { why })
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    }

    /// The blend failure behind this error, for a [`crate::SolidError::Failed`] with a
    /// [`Reason::Blend`].
    #[must_use]
    pub fn blend_failure(&self) -> Option<&BlendFailure> {
        match self {
            Self::Failed(f) => match &f.reason {
                Reason::Blend(b) => Some(b),
                _ => None,
            },
            _ => None,
        }
    }
}
