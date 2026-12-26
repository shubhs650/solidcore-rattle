// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmFace`, part 2: the face's simple accessors (surface, UV domain, rectangular-trim
//! flag, tolerance, face uses, loops), sampled interior points, the face curve
//! collections (`CreateCurvesFromFace`, `CreateCurvesByTrimming`), the integrand
//! evaluators of `ComputePreciseProperties`, and the file-static helpers of
//! `SmFace.cpp` used by loop orientation, UV trim curve building and seam repair.
//!
//! Upstream: `source/SMLib/src/SmFace.cpp`, `source/SMLib/inc/SmFace.h`.
//!
//! | Rust                                    | Upstream                                          |
//! |-----------------------------------------|---------------------------------------------------|
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`class_type`], [`is_kind_of`] | `SmFace::GetType`, `GetTypeString`, `GetClassString`, `GetClassType`, `IsKindOf` |
//! | [`surface`], [`uv_domain`], [`rectangular_trim`], [`tolerance`] | `SmFace::GetSurface`, `GetUVDomain`, `GetRectangularTrim`, `GetTolerance` (`SM_USE_OLDTOL`) |
//! | [`set_uv_domain`], [`set_faceuse`]      | `SmFace::SetUVDomain`, `SetFaceuse`               |
//! | [`faceuses`], [`upward_faceuse`]        | `SmFace::GetFaceuses`, `GetUpwardFaceuse`         |
//! | [`outer_faceuse`]                       | `sm_OuterFaceuse` (static in the fork's `SmOffsetFaces.cpp`) |
//! | [`loops`], [`outer_loops`]              | `SmFace::GetLoops`, `GetOuterLoops`               |
//! | [`check_seam_crossing`]                 | `sm_CheckSeamCrossing` (static)                   |
//! | [`calculate_an_internal_point`]         | `SmFace::CalculateAnInternalPoint`                |
//! | [`are_connected`], [`Connection`]       | `sm_AreConnected` (static)                        |
//! | [`review_start_and_stop_on_seam_crv_classifies`], [`SeamCrvReview`] | `sms_ReviewStartAndStopOnSeamCrvClassifies` |
//! | [`PrecisePropertyLayout`]               | `SmPrecisePropertyLayout` (constructor, `Add`)    |
//! | [`OdeIsoCurveLength`]                   | `SmODEIsoCurveLengthIFEO` (constructor, `Evaluate`) |
//! | [`OdeArea`]                             | `SmODEAreaIFEO::Evaluate`                         |
//! | [`surface_knots_inside`]                | `sm_SurfaceKnotsInside` (static; the SolidCraft fork's tangency-labs/smlib@08d9a14) |
//! | [`trim_curve_breaks`]                   | `sm_TrimCurveBreaks` (static; the SolidCraft fork's tangency-labs/smlib@08d9a14) |
//! | [`create_curves_by_trimming`], [`TrimmedCurves`] | `SmFace::CreateCurvesByTrimming`         |
//! | [`create_curves_from_face`], [`FaceCurves`] | `SmFace::CreateCurvesFromFace`                |
//! | [`fix_uv_trim_curves`], [`fix_uv_trim_curves_notified`] | `sm_FixUVTrimCurves`              |
//! | `notified_end_point_edit` (private)     | `SmBSplineCurve::EditEndPoint`'s `SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT` |
//! | [`find_best_uv_curve`]                  | `sm_FindBestUVCurve` (static)                     |
//! | [`RescueSurfaceOwner`]                  | `SmRescueSurfaceOwner` (constructor, destructor)  |
//! | [`remove_suspect_split_at_seam_uv_trim_curves`] | `sm_RemoveSuspectSplitAtSeamUVTrimCurves` |
//! | [`points_in_face`], [`PointsInFace`]    | `SmFace::GetPointsInFace`                         |
//! | `vertex_edges` (private)                | `SmVertex::GetEdges` without face filter (`topology::vertex::edges`) |
//! | `edge_edgeuses` (private)               | `SmEdge::GetEdgeuses` without filters (CO-PORTED, `topology.edge`) |
//! | `loopuse_vertexuses` (private)          | `SmLoopuse::GetVertexuses` without filter (unit `topology.loopuse`) |
//!
//! Deviations:
//! - **Object model.** A face is a record in the [`Brep`]'s arenas; the methods are
//!   free functions taking the B-rep and the face's id. Pointer arguments and results
//!   are `Option`s of ids; out-params are return values (structs where there are
//!   several). `GetSurface`'s `SM_ASSERT_BREAK` and the other `SM_ASSERT`s are
//!   compiled out of the reference build and are not checked; where upstream then
//!   dereferences a null pointer (a face without surface or face use, an edge use
//!   without edge, vertex use or UV trim curve, an empty array's `GetLast`) the port
//!   returns [`SolidError::InvalidInput`]. `SER` / `NER` returns are
//!   topology failures ([`crate::error::topology::TopologyFailure`], status `SM_ERR` or
//!   `SM_ERR_NULL_POINTER`) or the callee's error.
//! - **`sm_CheckSeamCrossing`** returns `SM_SUCCESS` (`1000`, true as an
//!   `SmBoolean`) for a surface closed in neither direction; [`check_seam_crossing`]
//!   returns `false` there: no seam was crossed (WR-87). The unused surface argument
//!   and the kernel are dropped.
//! - **`SmPrecisePropertyLayout`** indices are `usize`; `0` still means "not selected".
//!   The evaluators take the derivative array as a slice and return
//!   [`SolidError::InvalidInput`] for an index outside it (upstream writes out of
//!   bounds).
//! - **Statuses ignored upstream** (`ComputeUVPoint` in `sm_AreConnected` and
//!   `sm_FixUVTrimCurves`, the vertex/edge evaluations and drops of
//!   `sm_FixUVTrimCurves`, `GetEnds`, the surface evaluations and the
//!   `CalculateUVDomainFromUVTrimCurves` of `GetPointsInFace`). The port returns the
//!   statuses the fork passes on (`SER`) and `sm_AreConnected` shows ends whose UV
//!   points cannot be computed not connected, as the fork (WR-663, tangency-labs/smlib
//!   6997962); the others stay ignored ([`SolidError::Unported`] still propagates): a
//!   failed `DropPoint` is no drop point, a failed evaluation keeps the previous value
//!   (initially [`Vec3::UNDEF`]).
//! - **`sm_FixUVTrimCurves` moves only the trims' ends** (WR-255,
//!   tangency-labs/solidcore#959/#570, the fork's tangency-labs/smlib@5af7070). Upstream
//!   drops the vertex's UV point onto each of the two curves, `Trim`s the curve there and
//!   `EditParameterization`s it back over its old interval before moving the end point.
//!   The stretch moves every interior parameter of the trim off its edge's by the trimmed
//!   length (a 1e-6 corner gap left a thread edge's trim 5e-5 off its edge, tolerance
//!   1e-5). Here only the trims' ends move onto the vertex's UV point (spread, below);
//!   the knots do not change.
//! - **Not upstream (#18162): the edited trims stay covered.** Upstream moves the two
//!   trims' ends in UV and leaves their edges' tolerances as they were, so a trim whose
//!   image was within its edge's tolerance can leave it (a 1.4e-7 step in UV is 1.4e-5 in
//!   3D on a face whose surface moves 100 per unit of UV). Where the edge's tolerance
//!   provably covered a trim before the edit (`trim_deviation_bound` at most the
//!   tolerance), it is raised to the edited trim's proved distance from the edge curve
//!   when that is larger, however far (`keep_trim_covered`: a tolerance below the trim's
//!   real distance is invalid, one above it only loose; the bound is the whole bisection's
//!   past the tolerance, so a loose enclosure is tightened first); it is never lowered. The edited trim's bound may stop at `KEEP_COVERED_PIECES` (64)
//!   pieces only while it may still show the trim within the tolerance (then nothing is
//!   raised); a trim an end value shows past it is bounded with every piece it needs.
//! - **Not upstream (#14257): the end move is spread.** Upstream moves each trim's end
//!   control point alone onto the vertex's UV point, which turns the end control leg by
//!   any angle when the gap is not small against it (WR-794). Here the control points
//!   within `END_MOVE_REACH` (20) gaps of the end along the control polygon move part of
//!   the way first (`spread_end_move`, which states what that keeps): no point of the trim
//!   moves by more than the gap, no control leg turns by more than `asin(1/20)` unless the
//!   whole polygon is shorter than the reach, and a trim whose end leg is at least 20 gaps
//!   long is edited as upstream.
//! - **Edit notifications.** [`fix_uv_trim_curves_notified`] notifies its two
//!   `EditEndPoint`s (`SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT`, caller and first data
//!   object the UV trim curve under its kernel-issued identity) through the caller's
//!   [`NotifyEnv`]; [`fix_uv_trim_curves`] has none and notifies nobody. Upstream
//!   callbacks read the curve's owner (the edge use holding it) and that edge use's
//!   edge through the pointers; here they are reported first
//!   ([`object::report_owner_link`]). `SmCurve::Notify`'s object cache drop has no
//!   counterpart (a UV trim curve keeps no object cache here).
//! - **`EditEndPoint`** (non-virtual `SmBSplineCurve`) is applied to B-spline and line
//!   UV trim curves (a line's NURB is made first and its analytic data refreshed
//!   after, as `SmLine::RefreshAnalytics`); a UV trim curve of another kind is
//!   [`SolidError::InvalidInput`].
//! - **`SmCrvOnSurf`** preserves a face surface's concrete dispatch in
//!   [`find_best_uv_curve`].
//! - **`sm_FindBestUVCurve`** edits the chosen candidate in place and then moves it out
//!   of its slot (upstream: returns the pointer and nulls the slot).
//! - **`SmRescueSurfaceOwner`** is a value holding the saved owner; its destructor is
//!   [`RescueSurfaceOwner::restore`].
//! - **`sms_ReviewStartAndStopOnSeamCrvClassifies`** drops the unused UV trim line and
//!   face-properties (debug only) arguments, and returns which end classifications
//!   remain (upstream: pointers into the classification). An empty classification is
//!   [`SolidError::InvalidInput`] (upstream reads `[0]` and `[-1]`).
//! - **`SmVertex::GetEdges`** is [`crate::topology::vertex::edges`], which walks the
//!   vertex's use list as upstream does (the co-port here scanned the B-rep's vertex uses
//!   naming the vertex, which also met stale ones whose edge use was gone).
//! - **`GetPointsInFace`** draws its V dither from a generator each call makes from the
//!   kernel's seed ([`Kernel::seeded_rng`]) instead of `srand(time(NULL))` / `rand()` (a
//!   uniform integer in `[0, RAND_MAX]`, glibc's `RAND_MAX`), so results asked for more
//!   than one point are not reproducible against upstream, and the
//!   same call on the same face gives the same points whatever the kernel ran before:
//!   point `i` of a call takes draw `i` of the seed's sequence. Point counts above
//!   [`MAX_POINTS_IN_FACE`] are [`SolidError::InvalidInput`] (upstream allocates
//!   them). The rectangular branch starts each column and row at the domain's minimum
//!   and sizes the columns by the domain's u length over the column count plus one,
//!   where upstream samples from `dUInc` / `dVInc` as fractions of the domain's lengths
//!   from zero, with a column increment left from the search count
//!   (`WR-86`
//!   and its `2026-10-31-domain-relative-grid` addendum). That corrects the origin and
//!   the column spacing, not uniform coverage for every count: counts above 30 still
//!   plan only `min(count, 30)` columns and stop once the requested count is reached, so
//!   when those rows do not divide the requested count the last sampled column is
//!   truncated and later columns are not sampled (31 points fill 16 of 30 columns), and
//!   the V dither is still drawn once per point. It takes the B-rep
//!   mutably: its UV-domain and iso-line classifications run on it (the classification's
//!   snapshot hands back the UV trim curves, the tolerance growth that fits them and the
//!   gap caches), so what upstream's `const` queries leave on the B-rep stays there.
//! - **`CreateCurvesByTrimming`** drops its unused `bForceUVClassify` argument; the
//!   output arrays are asked for with `want_3d` / `want_uv`.
//! - **`CalculateAnInternalPoint` / `CreateCurvesByTrimming`** take the B-rep mutably:
//!   their classifications run on it in place, so what upstream's `const` queries leave
//!   on the B-rep stays there. Callers that hold only `&Brep` (the topology solver's
//!   face silhouettes, `sm_CountContainedSamples`) use the crate-private `_snapshot`
//!   entries, which classify on a private copy and drop those edits (temporary; see
//!   `query::face::p2`).
//! - **Unported callees.** `SmCurveClassification::ReSet` in the constructor of a curve
//!   (`intersect.curve_class_p2`; `SmFace::CurveOnClassify` follows it), the face member
//!   `GetUpwardFaceuse` of an opaque handle in `SmCurveInterval::GetIvlBound_EdgeuseObj`,
//!   `SmFace::CalculateUVDomainFromUVTrimCurves` (`topology.face_p1`),
//!   `SmSurface::IsSingularity` of a non-plane
//!   (`surface.surface_p5`) return [`SolidError::Unported`]. A thick face's temporary
//!   `SmOffsetSurface` is built over a copy of the face surface (upstream shares it).
pub(crate) use ::solidcore_base::topology::face::p2::*;
pub(crate) use ::solidcore_geometry3::topology::face::p2::*;
pub(crate) use ::solidcore_geometry4::topology::face::p2::*;
pub(crate) use ::solidcore_geometry6::topology::face::p2::*;
pub(crate) use ::solidcore_geometry8::topology::face::p2::*;
pub(crate) use ::solidcore_brep1::topology::face::p2::*;
pub(crate) use ::solidcore_brep2::topology::face::p2::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER, SM_FALSE, SM_TRUE,
};
use crate::geom::a_object;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same, zone_tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::{Kernel, Rng};
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::query::face::p2::CurveOnClassifyCache;
use crate::query::face::p3 as qf3;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p7::approx_derivative_lengths;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, LoopuseStart, RegionId,
    VertexId, VertexuseId,
};
/// `SmFace::GetTypeString`.
pub const TYPE_STRING: &str = "SmFace_TYPE";
/// `SmFace::GetClassString`.
pub const CLASS_STRING: &str = "SmFace";

/// `UNSURE`: the "not yet known" value of an `SmBoolean` such as
/// [`crate::topology::Face::rectangular_trim`].
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `RAND_MAX` of the reference build's C library (glibc).
const RAND_MAX: f64 = 2_147_483_647.0;

/// The largest point count [`points_in_face`] accepts (upstream allocates any count).
pub const MAX_POINTS_IN_FACE: u64 = 1 << 20;

/// `SmFace::GetClassType`: [`TYPE`].
#[must_use]
pub const fn class_type() -> i64 {
    TYPE
}

/// `SmFace::IsKindOf`: [`TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    if t == TYPE {
        true
    } else {
        topo::is_kind_of(t)
    }
}

/// `GetRectangularTrim`: `1` when the face has one rectangular outer loop of four iso
/// UV trim curves spanning its UV domain, `0` when not, [`UNSURE`] when not known.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn rectangular_trim(b: &Brep, f: FaceId) -> Result<i32> {
    Ok(b.face(f)?.rectangular_trim)
}

/// `SetFaceuse`: sets the primary face use (`None` during deletion).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn set_faceuse(b: &mut Brep, f: FaceId, new_fu: Option<FaceuseId>) -> Result<()> {
    b.face_mut(f)?.faceuse = new_fu;
    Ok(())
}

/// `sm_OuterFaceuse` (the fork's offset faces, and SolidCraft's `outer_faceuse`): the face
/// use of `f` on the outside of its body: the upward one when it bounds the infinite region,
/// or a void region with material on the other side (a face standing in a closed cavity), else
/// its mate; `None` without face use.
///
/// The cavity is not upstream: there neither use bounds the infinite region, and the fork
/// takes the mate, the material's side of a pin joined into the cavity.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn outer_faceuse(b: &Brep, f: FaceId) -> Result<Option<FaceuseId>> {
    let Some(fu) = upward_faceuse(b, f)? else {
        return Ok(None);
    };
    let outside = match b.faceuse(fu)?.shell {
        Some(shell) => b.shell(shell)?.region == b.infinite_region(),
        None => false,
    };
    Ok(if outside || in_cavity(b, f)? {
        Some(fu)
    } else {
        b.faceuse(fu)?.mate
    })
}

/// Whether the upward side of face `f` is void and the other one material. A region the kernel
/// is unsure of is neither.
fn in_cavity(b: &Brep, f: FaceId) -> Result<bool> {
    Ok(match face_side_regions(b, f)? {
        [Some(up), Some(down)] => {
            b.region(up)?.is_void() == SM_TRUE && b.region(down)?.is_void() == SM_FALSE
        }
        _ => false,
    })
}

/// The regions on face `f`'s two sides, in the order of [`faceuses`] (primary, mate): each
/// its use's region (`SmFaceuse::GetRegion`, [`eu1::faceuse_region`]), `None` for a side with
/// no use, no shell or no region. Not upstream (the one reading of a face's two sides for the
/// measures, the stitch and the outward normal).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn face_side_regions(b: &Brep, f: FaceId) -> Result<[Option<RegionId>; 2]> {
    let side = |u: Option<FaceuseId>| match u {
        Some(u) => eu1::faceuse_region(b, u),
        None => Ok(None),
    };
    let (x, y) = faceuses(b, f)?;
    Ok([side(x)?, side(y)?])
}

// ---- co-ported accessors of other units -----------------------------------------------------

/// `SmEdge::GetEdgeuses` without filters (CO-PORTED from unit `topology.edge`): the
/// edge's edge use list from its head.
fn edge_edgeuses(b: &Brep, e: EdgeId) -> Result<Vec<EdgeuseId>> {
    Ok(b.edge(e)?.edgeuses.clone())
}

/// `SmVertex::GetEdges` without face filter (unit `topology.vertex`): the distinct edges
/// of the vertex's edge vertex uses, walked from the vertex's own vertex use list as
/// upstream does. (The co-port here walked every vertex use in the arena naming the
/// vertex, which also met vertex uses no longer on the vertex's list, whose edge use was
/// gone.)
fn vertex_edges(b: &Brep, v: VertexId) -> Result<Vec<EdgeId>> {
    crate::topology::vertex::edges(b, v, None)
}

// ---- unported callees ---------------------------------------------------------------------

/// The handles of the UV line classifications of [`calculate_an_internal_point`]: the
/// face, its surface, the UV line and the face's boundary topology and curves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UvLineHandle {
    Face,
    Surface,
    Line,
    Vertex(VertexId),
    Edge(EdgeId),
    Vertexuse(VertexuseId),
    Edgeuse(EdgeuseId),
    EdgeCurve(EdgeId),
    Trim(EdgeuseId),
}

impl ClassObject for UvLineHandle {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Face => ClassObjectKind::Face,
            Self::Surface => ClassObjectKind::Surface,
            Self::Line | Self::EdgeCurve(_) | Self::Trim(_) => ClassObjectKind::Curve,
            Self::Vertex(_) => ClassObjectKind::Vertex,
            Self::Edge(_) => ClassObjectKind::Edge,
            Self::Vertexuse(_) => ClassObjectKind::Vertexuse,
            Self::Edgeuse(_) => ClassObjectKind::Edgeuse,
        }
    }
}

/// The handles of a curve classification of face `f` (`SmFace::CurveOnClassify`): the
/// B-rep's topology (the face, its loops, edges, vertices and their uses), the face's
/// surface, and the classified curve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClassHandle {
    /// A face.
    Face(FaceId),
    /// A vertex.
    Vertex(VertexId),
    /// A loop.
    Loop(LoopId),
    /// An edge.
    Edge(EdgeId),
    /// A face use.
    Faceuse(FaceuseId),
    /// An edge use.
    Edgeuse(EdgeuseId),
    /// A vertex use.
    Vertexuse(VertexuseId),
    /// The surface of a face.
    Surface(FaceId),
    /// The 3D curve of an edge.
    EdgeCurve(EdgeId),
    /// The trim curve stored on an edge use.
    Trim(EdgeuseId),
    /// The classified curve (and its UV curve: upstream passes the same curve for both).
    Curve,
}

impl ClassObject for ClassHandle {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Face(_) => ClassObjectKind::Face,
            Self::Vertex(_) => ClassObjectKind::Vertex,
            Self::Loop(_) => ClassObjectKind::Loop,
            Self::Edge(_) => ClassObjectKind::Edge,
            Self::Faceuse(_) => ClassObjectKind::Faceuse,
            Self::Edgeuse(_) => ClassObjectKind::Edgeuse,
            Self::Vertexuse(_) => ClassObjectKind::Vertexuse,
            Self::Surface(_) => ClassObjectKind::Surface,
            Self::EdgeCurve(_) | Self::Trim(_) | Self::Curve => ClassObjectKind::Curve,
        }
    }
}

/// One interval of [`classify_free_curve_on_face`]: its parameter interval, the class of
/// its interior, and the class of each end with the edge it lies on (`None` off an edge).
#[derive(Debug, Clone, Copy)]
pub struct FaceCurveRun {
    /// `m_vInterval`.
    pub interval: Extent1d,
    /// `m_vStart`'s class and edge.
    pub start: (PointClassType, Option<EdgeId>),
    /// Parameter on the classified start edge, when there is one.
    pub start_edge_param: Option<f64>,
    /// `m_vMid`'s class.
    pub mid: PointClassType,
    /// `m_vEnd`'s class and edge.
    pub end: (PointClassType, Option<EdgeId>),
    /// Parameter on the classified end edge, when there is one.
    pub end_edge_param: Option<f64>,
    /// The vertex the start is classified at, when it is.
    pub start_vertex: Option<VertexId>,
    /// The vertex the end is classified at, when it is.
    pub end_vertex: Option<VertexId>,
}

/// `SmFace::CalculateUVDomainFromUVTrimCurves(rTrimUVDomain)` (unit `topology.face_p1`),
/// on the caller's B-rep: the UV trim curves the call makes (a cache upstream fills
/// through a `const` method) stay on it.
pub fn calculate_uv_domain_from_uv_trim_curves(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
) -> Result<Extent2d> {
    crate::topology::face::p1::calculate_uv_domain_from_uv_trim_curves(k, b, f, true, false, false)
        .map(|r| r.domain)
}

/// `pEU->NormalizedEvaluate(dT, TRUE, rUV)` (UV evaluation).
fn normalized_evaluate_uv(k: &Kernel, b: &mut Brep, eu: EdgeuseId, t: f64) -> Result<Point3> {
    Ok(eu3::normalized_evaluate(k, b, eu, t, true, false, true)?.point)
}

/// `pEU->GetOrCreateUVTrimCurve(rpUVCurve)` (its status is ignored upstream and passed
/// on by the fork; the curve is then dereferenced).
fn get_or_create_uv_trim_curve(k: &Kernel, b: &mut Brep, eu: EdgeuseId) -> Result<Curve> {
    let fetch = eu3::get_or_create_uv_trim_curve(k, b, eu, false, false, true)?;
    fetch.status?;
    eu1::uv_trim_curve(b, eu)?
        .0
        .cloned()
        .ok_or_else(|| null("CreateCurvesFromFace: edge use without UV trim curve"))
}

/// `SmOffsetSurface(dOffset, rSurface).EvaluateSimple(uv, 1, 1, TRUE, TRUE, TRUE, ..)`:
/// a temporary offset (not owning, default singularities, so its constructor runs the
/// surface's `IsPeriodic` and `GetSingularities`) over an exact evaluation copy of
/// `surface` that keeps its owner (upstream shares it; [`Surface`]'s `Clone` would run
/// the copy constructor's knot fix-up).
fn offset_evaluate_simple(
    k: &Kernel,
    surface: &Surface,
    offset: f64,
    uv: Point2,
    flags: EvaluateFlags,
) -> Result<Vec<Vec<Vec3>>> {
    let off = OffsetSurface::new(
        k,
        offset,
        surface.clone_for_evaluation()?,
        false,
        SS_UNKNOWN,
    )?;
    off.evaluate_simple(k, uv, 1, 1, flags)
}

/// `EvaluateSimple(.., TRUE, TRUE, TRUE, ..)`: from the left, upper half.
const fn simple_flags() -> EvaluateFlags {
    EvaluateFlags {
        u_side: Side::Left,
        v_side: Side::Left,
        only_upper_half: true,
        non_zero_tangents: true,
    }
}

/// Copies an evaluation into the caller's first-derivative block (entries it does not
/// have keep their values).
fn copy_block(pv: &mut [[Vec3; 2]; 2], r: &[Vec<Vec3>]) {
    for (ii, row) in pv.iter_mut().enumerate() {
        for (jj, slot) in row.iter_mut().enumerate() {
            if let Some(v) = r.get(ii).and_then(|x| x.get(jj)) {
                *slot = *v;
            }
        }
    }
}

/// `SmODEIntegrator(eval).RungeKuttaODEIntegrate(dY, x1, x2, eps, h1, 0, .., pYScale)`.
fn runge_kutta_ode_integrate(
    eval: &OdeIsoCurveLength<'_>,
    y: &mut [f64],
    x1: f64,
    x2: f64,
    eps: f64,
    h1: f64,
    y_scale: &[f64],
) -> Result<()> {
    let mut scratch = vec![0.0; y.len() + 1];
    let mut eval_calls = 0u64;
    crate::mass::integrator::OdeIntegrator::default().integrate(
        y,
        x1,
        x2,
        crate::mass::integrator::OdeOptions {
            accuracy: eps,
            initial_step: h1,
            minimum_step: 0.0,
            scale: Some(y_scale),
            quadrature: true,
            rounding: None,
            rate: None,
        },
        |t, _, dy| {
            eval_calls += 1;
            if (eval_calls & 63) == 1 {
                eval.kernel.check_cancelled(OP)?;
            }
            eval.evaluate(t, &mut scratch)?;
            for (d, v) in dy.iter_mut().zip(scratch.iter().skip(1)) {
                *d = *v;
            }
            Ok(())
        },
    )?;
    Ok(())
}

/// The result of [`review_start_and_stop_on_seam_crv_classifies`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeamCrvReview<O> {
    /// `rpFirstPtClassify != NULL`: the first interval's start classification is kept
    /// (it was not a false edge classification).
    pub first_kept: bool,
    /// `rpLastPtClassify != NULL`: the last interval's end classification is kept.
    pub last_kept: bool,
    /// `rpEdgeFirstSide`: the edge use bounding the first end.
    pub edge_first_side: Option<O>,
    /// `rpEdgeLastSide`: the edge use bounding the last end.
    pub edge_last_side: Option<O>,
    /// `lFalseEdgeClassifyCnt`: end classifications changed from edge to unknown.
    pub false_edge_classify_cnt: u64,
}

/// `sms_ReviewStartAndStopOnSeamCrvClassifies`: finds the edge uses bounding the two
/// ends of a seam curve classification; an end classified to an edge with no bounding
/// edge use of this face becomes [`PointClassType::Unknown`] (no object).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an empty classification; those of
/// `SmCurveInterval::GetIvlBound_EdgeuseObj`.
pub fn review_start_and_stop_on_seam_crv_classifies<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &mut CurveClassification<O>,
) -> Result<SeamCrvReview<O>> {
    // locals
    let size = classification.size();
    let last = size
        .checked_sub(1)
        .ok_or_else(|| null("ReviewStartAndStopOnSeamCrvClassifies: empty classification"))?;

    // init output
    let edge_first_side = classification.ivl_bound_edgeuse_obj(k, geometry, 0, true)?;
    let edge_last_side = classification.ivl_bound_edgeuse_obj(k, geometry, last, false)?;
    let mut out = SeamCrvReview {
        first_kept: true,
        last_kept: true,
        edge_first_side,
        edge_last_side,
        false_edge_classify_cnt: 0,
    };

    // check 1st ClassifyCrv End for error - classified to an edge but not using that edge side
    let first = &mut classification.at_mut(0)?.start;
    if first.point_class() == PointClassType::Edge && edge_first_side.is_none() {
        // remove the false CrvClassification EndPt SM_PC_EDGE classification
        first.set_class_object(PointClassType::Unknown, None);
        out.first_kept = false;
        out.false_edge_classify_cnt += 1;
    }

    // check last ClassifyCrv End
    let end = &mut classification.at_mut(last)?.end;
    if end.point_class() == PointClassType::Edge && edge_last_side.is_none() {
        end.set_class_object(PointClassType::Unknown, None);
        out.last_kept = false;
        out.false_edge_classify_cnt += 1;
    }

    // all done
    Ok(out)
}

/// Whether the UV line from `start` to `end` maps to one point of face `f`'s surface
/// within `tol`, at least `base_is_degenerate_point`'s rounding floor; `false` when the
/// surface or an evaluation is missing.
pub fn uv_line_collapses(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    start: Point2,
    end: Point2,
    tol: f64,
) -> bool {
    use crate::geom::tol::ScaledZero;
    let Some(surf) = b.face(f).ok().and_then(|face| face.surface.as_ref()) else {
        return false;
    };
    let Ok(p0) = surf.evaluate_point(k, start) else {
        return false;
    };
    let tol = tol
        .max(1000.0 * EFF_ZERO)
        .max(p0.max_dimension().scaled_zero());
    [1.0 / 3.0, 2.0 / 3.0, 1.0].into_iter().all(|t| {
        let uv = Point2::new(
            start.x + t * (end.x - start.x),
            start.y + t * (end.y - start.y),
        );
        surf.evaluate_point(k, uv)
            .is_ok_and(|p| p.distance(p0) <= tol)
    })
}

/// Whether the UV line from `start` to `end` is proved one point of face `f`'s surface, within
/// `tol` (not upstream, solidcraft#31827): the line runs along one parameter of a surface whose
/// iso curves are exact, and every control point of the iso curve under it lies within `tol` of
/// the first. With positive weights the curve lies in their hull, so none of it is farther.
/// `false` for any other line, surface or failed step: not proved.
#[must_use]
pub fn uv_line_at_pole(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    start: Point2,
    end: Point2,
    tol: f64,
) -> bool {
    let Some(surf) = b.face(f).ok().and_then(|face| face.surface.as_ref()) else {
        return false;
    };
    // (the other kinds approximate their iso curves)
    if !matches!(
        surf.kind(),
        SurfaceKind::Cone(_) | SurfaceKind::Sphere(_) | SurfaceKind::BSpline(_)
    ) {
        return false;
    }
    let (param, at) = match (start.x == end.x, start.y == end.y) {
        (true, false) => (SurfParamType::U, start.x),
        (false, true) => (SurfParamType::V, start.y),
        _ => return false,
    };
    let Ok(iso) = surf.create_iso_parametric_curve(k, param, at, 0.0, None, false) else {
        return false;
    };
    let CurveKind::BSpline(curve) = iso.curve.kind() else {
        return false;
    };
    let Ok((points, weights)) = curve.control_polygon() else {
        return false;
    };
    let positive = !curve.is_rational().unwrap_or(true) || weights.iter().all(|w| *w > 0.0);
    let near = |p: &Point3| {
        points
            .first()
            .is_some_and(|first| p.distance(*first) <= tol)
    };
    positive && !points.is_empty() && points.iter().all(near)
}

/// The result of [`points_in_face`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PointsInFace {
    /// `rUV`: the sampled surface parameters.
    pub uv: Vec<Point2>,
    /// `rPV`: for each UV point its position, then the surface normal.
    pub pv: Vec<Vec3>,
}

/// A dither of upstream's `((rand() - RAND_MAX/2) / (1.2*RAND_MAX))`, drawn from the
/// calling routine's own generator.
pub fn rand_dither(rng: &mut Rng) -> f64 {
    // an integer in [0, RAND_MAX] as rand() returns
    let r = (rng.next_f64() * (RAND_MAX + 1.0)).floor();
    let half = (RAND_MAX / 2.0).floor(); // RAND_MAX/2 in integer arithmetic
    (r - half) / (1.2 * RAND_MAX)
}

// ---- precise properties integrands ----------------------------------------------------------

/// `SM_PPF_AREA`.
pub const PPF_AREA: u64 = 0x01;
/// `SM_PPF_AREA_FIRST_MOMENTS`.
pub const PPF_AREA_FIRST_MOMENTS: u64 = 0x02;
/// `SM_PPF_AREA_SECOND_MOMENTS`.
pub const PPF_AREA_SECOND_MOMENTS: u64 = 0x04;
/// `SM_PPF_VOLUME`.
pub const PPF_VOLUME: u64 = 0x08;
/// `SM_PPF_VOLUME_FIRST_MOMENTS`.
pub const PPF_VOLUME_FIRST_MOMENTS: u64 = 0x10;
/// `SM_PPF_VOLUME_SECOND_MOMENTS`.
pub const PPF_VOLUME_SECOND_MOMENTS: u64 = 0x20;
/// `SM_PPF_ALL`.
pub const PPF_ALL: u64 = 0x3f;

/// The component layout of the precise property integrals (`SmPrecisePropertyLayout`):
/// one-based indices into the integrand array, `0` for a group not selected; component
/// `1` always controls the error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrecisePropertyLayout {
    /// `m_lNumComponents`.
    pub num_components: usize,
    /// `m_lArea`.
    pub area: usize,
    /// `m_lVolume`.
    pub volume: usize,
    /// `m_aMoments`: area first, area second (three groups of three), volume first,
    /// volume second (three groups of three) moments.
    pub moments: [usize; 8],
}

impl PrecisePropertyLayout {
    /// The layout of the `SM_PPF_*` groups selected in `flags`.
    #[must_use]
    pub fn new(flags: u64) -> Self {
        let mut l = Self {
            num_components: 1,
            area: 0,
            volume: 0,
            moments: [0; 8],
        };
        l.area = l.add(flags & PPF_AREA, 1);
        l.volume = l.add(flags & PPF_VOLUME, 1);
        let moment_flags = [
            PPF_AREA_FIRST_MOMENTS,
            PPF_AREA_SECOND_MOMENTS,
            PPF_AREA_SECOND_MOMENTS,
            PPF_AREA_SECOND_MOMENTS,
            PPF_VOLUME_FIRST_MOMENTS,
            PPF_VOLUME_SECOND_MOMENTS,
            PPF_VOLUME_SECOND_MOMENTS,
            PPF_VOLUME_SECOND_MOMENTS,
        ];
        for (m, mf) in l.moments.iter_mut().zip(moment_flags) {
            *m = {
                let selected = flags & mf;
                if selected == 0 {
                    0
                } else {
                    let index = l.num_components + 1;
                    l.num_components += 3;
                    index
                }
            };
        }
        l
    }

    /// `Add`: the next free index for `count` components when `selected` is non-zero,
    /// else `0`.
    pub fn add(&mut self, selected: u64, count: usize) -> usize {
        if selected == 0 {
            return 0;
        }
        let index = self.num_components + 1;
        self.num_components += count;
        index
    }
}

/// `rDyDxValues[i] += v` (`set`: `=`), out-of-range indices rejected.
fn put(dydx: &mut [f64], i: usize, v: f64, set: bool) -> Result<()> {
    let slot = dydx
        .get_mut(i)
        .ok_or_else(|| null("precise properties: component index outside the array"))?;
    if set {
        *slot = v;
    } else {
        *slot += v;
    }
    Ok(())
}

/// The integrand along a constant-U iso curve of the precise property integrals
/// (`SmODEIsoCurveLengthIFEO`): area and its moments of the surface (or, for a thick
/// face, of its two offset surfaces) and the volume under it and its moments.
#[derive(Debug, Clone, Copy)]
pub struct OdeIsoCurveLength<'a> {
    kernel: &'a Kernel,
    surface: &'a Surface,
    u_iso_value: f64,
    origin: Point3,
    face_thickness: f64,
    layout: &'a PrecisePropertyLayout,
    /// The v evaluated from the lower knot span (`bVFromLeft = FALSE`) rather than
    /// upstream's upper one: the end of a span-wise piece (WR-670); `None` for an
    /// integrand not limited to one piece.
    v_from_below: Option<f64>,
    /// The piece of the iso curve being integrated, where it is known to be straight
    /// ([`Self::with_straight_piece`]): read instead of the surface.
    straight: Option<StraightPiece>,
}

/// A piece of an iso-u curve that is linear in v, as is the surface's `S_u` along it: what
/// the surface's evaluation gives at any v of the piece, from its values at the two ends.
#[derive(Debug, Clone, Copy)]
pub struct StraightPiece {
    /// the v at the start, and one over the piece's length in v
    v0: f64,
    per_v: f64,
    /// the point and `S_u` at the start, `S_v` (constant), and the change of `S_u` to the end
    point: Vec3,
    du: Vec3,
    dv: Vec3,
    du_change: Vec3,
}

impl StraightPiece {
    /// The point and first partials at `v`, as `evaluate_simple_first_into` lays them out.
    fn at(&self, v: f64) -> [[Vec3; 2]; 2] {
        let along = v - self.v0;
        [
            [self.point + self.dv * along, self.dv],
            [self.du + self.du_change * (along * self.per_v), Vec3::ZERO],
        ]
    }

    /// Whether the normal `S_u x S_v`, linear in v along the piece, keeps its direction from
    /// one end to the other to within an angle of 1e-10.
    fn keeps_its_normal(&self) -> bool {
        let start = self.du.cross(self.dv);
        let end = (self.du + self.du_change).cross(self.dv);
        // (each a product of lengths, so a NaN is no answer of yes)
        start.dot(end) >= 0.0 && start.cross(end).length() <= 1e-10 * start.length() * end.length()
    }
}

impl<'a> OdeIsoCurveLength<'a> {
    /// The integrand on `surface` at `u = u_iso_value` relative to `origin` (`kernel`
    /// is the context of a thick face's temporary offset surfaces).
    #[must_use]
    pub const fn new(
        kernel: &'a Kernel,
        surface: &'a Surface,
        u_iso_value: f64,
        origin: Point3,
        face_thickness: f64,
        layout: &'a PrecisePropertyLayout,
    ) -> Self {
        Self {
            kernel,
            surface,
            u_iso_value,
            origin,
            face_thickness,
            layout,
            v_from_below: None,
            straight: None,
        }
    }

    /// The same integrand, evaluated at `v = end` from the knot span below `end`
    /// (`bVFromLeft = FALSE`), every other v as upstream (`TRUE`, the span above): the
    /// end of a piece that stops at a v knot of the surface lies in the piece's own
    /// span, so its value there is the one-sided limit from inside the piece (WR-670,
    /// #2091).
    #[must_use]
    pub const fn with_v_end_from_below(mut self, end: f64) -> Self {
        self.v_from_below = Some(end);
        self
    }

    /// Not upstream: the same integrand over the piece `v0 < v1` alone, for a face without
    /// thickness whose iso-u curve is linear in v over the piece, with `S_u` linear in v too
    /// (the caller's to know: a surface of degree 1 in v whose weights do not change with v,
    /// between two of its v knots). The surface is evaluated at the two ends, each from
    /// inside the piece, and not again: every v between them is read off the line.
    ///
    /// # Errors
    ///
    /// Those of the surface evaluation.
    pub fn with_straight_piece(mut self, v0: f64, v1: f64) -> Result<Self> {
        let at = |v: f64, v_side: Side| -> Result<[[Vec3; 2]; 2]> {
            let mut pv = [[Vec3::ZERO; 2]; 2];
            let mut flags = simple_flags();
            flags.v_side = v_side;
            let uv = Point2::new(self.u_iso_value, v);
            self.surface
                .evaluate_simple_first_into(self.kernel, uv, flags, &mut pv)?;
            Ok(pv)
        };
        // (`Left`: the span above the v, `Right`: the span below it)
        let (start, end) = (at(v0, Side::Left)?, at(v1, Side::Right)?);
        self.straight = Some(StraightPiece {
            v0,
            per_v: 1.0 / (v1 - v0),
            point: start[0][0],
            du: start[1][0],
            dv: start[0][1],
            du_change: end[1][0] - start[1][0],
        });
        Ok(self)
    }

    /// Not upstream: whether this integrand is, to rounding, a polynomial of degree 4 at most
    /// in v: that of a straight piece ([`Self::with_straight_piece`]) whose normal keeps its
    /// direction, as up a cylinder or a cone.
    ///
    /// The point is linear in v there, and so is the normal `S_u x S_v`. Between two vectors
    /// an angle `a` apart the length of the vector running linearly from one to the other is
    /// the lengths' linear blend to a relative `a^2 / 2` (1e-20 here), so the area element is
    /// linear too. The area's moments are it times a polynomial of the point of degree 2 at
    /// most; the volume element is the point's z times the normal's z, of degree 2, and its
    /// moments that times one of degree 2 at most.
    #[must_use]
    pub fn is_polynomial(&self) -> bool {
        self.straight.is_some_and(|piece| piece.keeps_its_normal())
    }

    /// `Evaluate`: fills `dydx` (all entries zeroed first) at `v = t`.
    ///
    /// # Errors
    ///
    /// Those of the surface evaluation (for a thick face, of constructing and
    /// evaluating its offset surfaces); [`SolidError::InvalidInput`] for a layout
    /// index outside `dydx`.
    #[allow(clippy::too_many_lines)] // one upstream function
    pub fn evaluate(&self, t: f64, dydx: &mut [f64]) -> Result<()> {
        self.kernel.work_counters.add_mass_iso_evaluation();
        let lay = self.layout;
        let mut pv = [[Vec3::ZERO; 2]; 2];
        let mut pv2 = [[Vec3::ZERO; 2]; 2];

        for d in dydx.iter_mut() {
            *d = 0.0;
        }

        let mut offset_area_sum = 0.0;
        for i in 0..2 {
            if self.face_thickness < EFF_ZERO && i == 1 {
                continue;
            }

            let uv = Point2::new(self.u_iso_value, t);
            let mut flags = simple_flags();
            // (exact: the end is the piece's own break value)
            if self.v_from_below == Some(t) {
                flags.v_side = Side::Right;
            }

            if let Some(piece) = &self.straight {
                pv = piece.at(t);
            } else if self.face_thickness < EFF_ZERO {
                self.surface
                    .evaluate_simple_first_into(self.kernel, uv, flags, &mut pv)?;
            } else if i == 0 {
                let r = offset_evaluate_simple(
                    self.kernel,
                    self.surface,
                    self.face_thickness / 2.0,
                    uv,
                    flags,
                )?;
                copy_block(&mut pv, &r);
            } else {
                pv2[0][0] = pv[0][0];
                pv2[1][0] = pv[1][0];
                pv2[0][1] = pv[0][1];
                let r = offset_evaluate_simple(
                    self.kernel,
                    self.surface,
                    -self.face_thickness / 2.0,
                    uv,
                    flags,
                )?;
                copy_block(&mut pv, &r);
            }

            pv[0][0] -= self.origin;

            // Compute first fundamental form
            let norm = pv[1][0].cross(pv[0][1]);
            let area_delta = norm.length();
            let mut ipnt = pv[0][0]; // Point to integrate
            put(dydx, 1, 0.0, true)?;
            if pv[1][0].length() > 0.0 {
                put(dydx, 1, area_delta, false)?; // the integration function used
            }
            // to control tolerances
            offset_area_sum += area_delta; // Also needed for thick-face volume, even without AREA.
            if lay.area != 0 {
                put(dydx, lay.area, area_delta, false)?;
            }

            // Compute area static moments
            let idx = lay.moments[0];
            if idx != 0 {
                put(dydx, idx, ipnt.x * area_delta, false)?;
                put(dydx, idx + 1, ipnt.y * area_delta, false)?;
                put(dydx, idx + 2, ipnt.z * area_delta, false)?;
            }

            let idx = lay.moments[1];
            if idx != 0 {
                // Compute area Ixx, Iyy, Izz
                put(dydx, idx, (ipnt.x * ipnt.x) * area_delta, false)?;
                put(dydx, idx + 1, (ipnt.y * ipnt.y) * area_delta, false)?;
                put(dydx, idx + 2, (ipnt.z * ipnt.z) * area_delta, false)?;

                // Compute area Iyz, Izx, Ixy
                put(dydx, idx + 3, (ipnt.y * ipnt.z) * area_delta, false)?;
                put(dydx, idx + 4, (ipnt.z * ipnt.x) * area_delta, false)?;
                put(dydx, idx + 5, (ipnt.x * ipnt.y) * area_delta, false)?;

                // Compute area second moments Ixx, Iyy, Izz about coordinate axes
                put(
                    dydx,
                    idx + 6,
                    (ipnt.y * ipnt.y + ipnt.z * ipnt.z) * area_delta,
                    false,
                )?;
                put(
                    dydx,
                    idx + 7,
                    (ipnt.x * ipnt.x + ipnt.z * ipnt.z) * area_delta,
                    false,
                )?;
                put(
                    dydx,
                    idx + 8,
                    (ipnt.x * ipnt.x + ipnt.y * ipnt.y) * area_delta,
                    false,
                )?;
            }

            // Volume moments need the local volume contribution
            if lay.volume == 0 && lay.moments[4] == 0 && lay.moments[5] == 0 {
                continue;
            }

            // If we have a thick face then we need to wait until the second
            // time around the loop.
            if self.face_thickness > EFF_ZERO && i == 0 {
                continue;
            }

            // Now Do Mass Properties
            if self.face_thickness < EFF_ZERO {
                // Do volumetric property
                let dist_to_plane = pv[0][0].z;
                let mut unit_norm = norm;
                if unit_norm.length_squared() > EFF_ZERO_SQ {
                    unit_norm = unit_norm.unitize()?;
                }
                let volume_delta = area_delta * dist_to_plane * unit_norm.z;
                if lay.volume != 0 {
                    put(dydx, lay.volume, volume_delta, true)?;
                }

                // Compute volume static moments
                let idx = lay.moments[4];
                if idx != 0 {
                    put(dydx, idx, ipnt.x * volume_delta, true)?;
                    put(dydx, idx + 1, ipnt.y * volume_delta, true)?;
                    put(dydx, idx + 2, ipnt.z * volume_delta / 2.0, true)?;
                }

                let idx = lay.moments[5];
                if idx != 0 {
                    // Compute Volume Moments Ixx, Iyy, Izz
                    put(dydx, idx, (ipnt.x * ipnt.x) * volume_delta, true)?;
                    put(dydx, idx + 1, (ipnt.y * ipnt.y) * volume_delta, true)?;
                    put(dydx, idx + 2, (ipnt.z * ipnt.z / 3.0) * volume_delta, true)?;

                    // Compute Volume Moments Iyz, Izx, Ixy
                    put(dydx, idx + 3, (ipnt.y * ipnt.z) * volume_delta / 2.0, true)?;
                    put(dydx, idx + 4, (ipnt.z * ipnt.x) * volume_delta / 2.0, true)?;
                    put(dydx, idx + 5, (ipnt.x * ipnt.y) * volume_delta, true)?;

                    // Compute Volume Second Moments Ixx, Iyy, Izz about Coordinate Axes
                    put(
                        dydx,
                        idx + 6,
                        (ipnt.y * ipnt.y + ipnt.z * ipnt.z / 3.0) * volume_delta,
                        true,
                    )?;
                    put(
                        dydx,
                        idx + 7,
                        (ipnt.x * ipnt.x + ipnt.z * ipnt.z / 3.0) * volume_delta,
                        true,
                    )?;
                    put(
                        dydx,
                        idx + 8,
                        (ipnt.x * ipnt.x + ipnt.y * ipnt.y) * volume_delta,
                        true,
                    )?;
                }
            } else {
                // Volume is average of areas times thickness of face.
                let volume_delta = offset_area_sum * self.face_thickness / 2.0;
                if lay.volume != 0 {
                    put(dydx, lay.volume, volume_delta, true)?;
                }

                // The thickness-direction centroid is only needed for moments.
                if lay.moments[4] == 0 && lay.moments[5] == 0 {
                    continue;
                }

                // Find New Center of Gravity for little volume.
                let norm_first = pv2[1][0].cross(pv2[0][1]);
                let area_delta_first = norm_first.length();

                // Perform a fake integration over the area to find the COG
                let delta = self.face_thickness / 100.0;
                let mut total_volume = delta * area_delta_first;
                let mut t_value = 0.0;
                for kkk in 0..100_u32 {
                    let tol = (f64::from(kkk) + 1.0) / 100.0;
                    let curr_area = area_delta_first + tol * (area_delta - area_delta_first);
                    let curr_volume = curr_area * delta;
                    let t2 = curr_volume / (curr_volume + total_volume);
                    t_value = t_value + t2 * (tol - t_value);
                    total_volume += curr_volume;
                }

                // Compute new center point
                let vec = pv[0][0] - pv2[0][0];
                ipnt = pv2[0][0] + vec * t_value;

                // Compute volume static moments
                let idx = lay.moments[4];
                if idx != 0 {
                    put(dydx, idx, ipnt.x * volume_delta, true)?;
                    put(dydx, idx + 1, ipnt.y * volume_delta, true)?;
                    put(dydx, idx + 2, ipnt.z * volume_delta, true)?;
                }

                let idx = lay.moments[5];
                if idx != 0 {
                    put(dydx, idx, (ipnt.x * ipnt.x) * volume_delta, true)?;
                    put(dydx, idx + 1, (ipnt.y * ipnt.y) * volume_delta, true)?;
                    put(dydx, idx + 2, (ipnt.z * ipnt.z) * volume_delta, true)?;
                    put(dydx, idx + 3, (ipnt.y * ipnt.z) * volume_delta, true)?;
                    put(dydx, idx + 4, (ipnt.z * ipnt.x) * volume_delta, true)?;
                    put(dydx, idx + 5, (ipnt.x * ipnt.y) * volume_delta, true)?;
                    put(
                        dydx,
                        idx + 6,
                        (ipnt.y * ipnt.y + ipnt.z * ipnt.z) * volume_delta,
                        true,
                    )?;
                    put(
                        dydx,
                        idx + 7,
                        (ipnt.x * ipnt.x + ipnt.z * ipnt.z) * volume_delta,
                        true,
                    )?;
                    put(
                        dydx,
                        idx + 8,
                        (ipnt.x * ipnt.x + ipnt.y * ipnt.y) * volume_delta,
                        true,
                    )?;
                }
            }
        }

        Ok(())
    }
}

/// The integrand along a UV boundary curve of the precise property integrals
/// (`SmODEAreaIFEO`): the iso-curve integral from `min_v` to the curve point, scaled
/// by the curve's negated `du/dt`.
#[derive(Debug, Clone, Copy)]
pub struct OdeArea<'a> {
    /// The context of a thick face's offset surfaces (`m_crSurface`'s).
    pub kernel: &'a Kernel,
    /// `m_crSurface`.
    pub surface: &'a Surface,
    /// `m_crUVCurve`.
    pub uv_curve: &'a Curve,
    /// `m_dMinV`.
    pub min_v: f64,
    /// `m_dIsoCurveAccuracy`.
    pub iso_curve_accuracy: f64,
    /// `m_pYScale`.
    pub y_scale: &'a [f64],
    /// `m_vOriginOfComputation`.
    pub origin: Point3,
    /// `m_dFaceThickness`.
    pub face_thickness: f64,
    /// `m_crLayout`.
    pub layout: &'a PrecisePropertyLayout,
}

impl OdeArea<'_> {
    /// `Evaluate`: replaces `dydx` by `0` followed by the iso-curve integral times
    /// `-du/dt`, the integrand's value at `t`. Where `du/dt` is exactly zero that value
    /// is zero, written without the iso-curve integral.
    ///
    /// Not upstream: upstream skips the point when `|du/dt| <= SM_EFF_ZERO` and leaves
    /// `dydx` as it was. The integrator's array then still holds the integrand of the
    /// previous step's start, so a step that starts where the trim turns in u (the
    /// middle of a symmetric arc, which a first step of half the span lands on) begins
    /// from a stale slope. Its error estimate sees a jump, the steps shrink until the
    /// stale value fits, and the accepted step keeps an error far above the requested
    /// accuracy (-5.1e-4 relative at 1e-4 on a quarter annulus).
    ///
    /// Not upstream either: the iso-curve integral runs piece by piece between the
    /// surface's v knots (WR-494, #1435), where upstream steps across them.
    ///
    /// # Errors
    ///
    /// Those of the curve evaluation and the inner integration evaluator.
    pub fn evaluate(&self, k: &Kernel, t: f64, dydx: &mut Vec<f64>) -> Result<()> {
        let pv = self.uv_curve.evaluate(k, t, 1, true, true)?;
        let p0 = pv
            .first()
            .copied()
            .ok_or_else(|| null("OdeArea: no curve point"))?;
        let p1 = pv
            .get(1)
            .copied()
            .ok_or_else(|| null("OdeArea: no curve tangent"))?;

        let num_components = self.y_scale.len();
        if p1.x == 0.0 {
            dydx.clear();
            dydx.resize(num_components + 1, 0.0);
            return Ok(());
        }
        let dy = self.iso_integral(k, p0.x, self.min_v, p0.y)?;
        dydx.clear();
        dydx.push(0.0);
        dydx.extend_from_slice(&dy);
        for v in dydx.iter_mut().skip(1) {
            // (* -1.0: an exact negation)
            *v = -(*v * p1.x);
        }

        Ok(())
    }

    /// The iso-curve integral at `u` from `v = from` to `v = to` (either way), each
    /// component of the layout: the inner integral of `Evaluate`, run piece by piece
    /// between the surface's v knots strictly between the two.
    ///
    /// Not upstream: upstream steps across the knots (WR-494, #1435), and runs only
    /// from its `m_dMinV` up to the curve point.
    ///
    /// # Errors
    ///
    /// Those of [`surface_knots_inside`] and of the inner integration.
    pub fn iso_integral(&self, k: &Kernel, u: f64, from: f64, to: f64) -> Result<Vec<f64>> {
        let num_components = self.y_scale.len();
        let eval = OdeIsoCurveLength::new(
            self.kernel,
            self.surface,
            u,
            self.origin,
            self.face_thickness,
            self.layout,
        );

        let mut dy = Vec::new();
        dy.resize(num_components, 0.0);
        // Along the iso-u line the integrand is smooth only within each knot span of
        // the surface: built from first derivatives, it is C^(p-m-1) at a v knot of
        // multiplicity m (p the degree), so discontinuous at a rational circle's double
        // knot, and a step across any knot has an error its estimate does not measure.
        // Integrated span by span, as the trim curve is (WR-494; the SolidCraft fork's
        // tangency-labs/smlib@08d9a14).
        let knots = if to >= from {
            surface_knots_inside(k, self.surface, SurfParamType::V, from, to)?
        } else {
            let mut down = surface_knots_inside(k, self.surface, SurfParamType::V, to, from)?;
            down.reverse();
            down
        };
        let mut piece_y = Vec::new();
        piece_y.resize(num_components, 0.0);
        // (the pieces `[a, b]` between `from`, the knots and `to`, in that order)
        let mut a = from;
        for b in knots.into_iter().chain(core::iter::once(to)) {
            piece_y.fill(0.0);
            // Each piece's ends (v knots, or the trim point) are evaluated in the
            // piece's own span: the integral over [a, b] is of the integrand's
            // restriction to that span, whose value at its upper end is the limit from
            // below. Upstream's `TRUE` takes the span above, so where the derivatives
            // jump at the knot (C0 at a rational circle's double knot, #1435; a G2 not
            // C2 loft, #2091) the piece's last sample was the next span's value: the
            // steps shrank toward every knot, and underflowed at tight accuracies
            // (WR-670). An ascending piece's upper end is b, a descending one's a; its
            // lower end lies in the span above it, upstream's side.
            let piece_eval = if b > a {
                eval.with_v_end_from_below(b)
            } else {
                eval.with_v_end_from_below(a)
            };
            // A failed inner integration is not a zero-area contribution.
            runge_kutta_ode_integrate(
                &piece_eval,
                &mut piece_y,
                a,
                b,
                self.iso_curve_accuracy,
                (b - a) / 2.0,
                self.y_scale,
            )?;
            for (total, part) in dy.iter_mut().zip(piece_y.iter()) {
                *total += *part;
            }
            a = b;
        }
        Ok(dy)
    }
}

/// `sm_SurfaceKnotsInside` (the SolidCraft fork's tangency-labs/smlib@08d9a14): the
/// unique knots of a B-spline-kind surface in `param`'s direction strictly inside
/// `(lo, hi)`, ascending; none for a surface not of the B-spline kind (smooth
/// everywhere). The knots are read as upstream's virtual `GetKnots` does, with the NURB
/// of a lazy analytic surface made ([`Surface::knots_with_nurb`]).
///
/// # Errors
///
/// Those of [`Surface::is_kind_of`] and [`Surface::knots_with_nurb`].
pub fn surface_knots_inside(
    k: &Kernel,
    surface: &Surface,
    param: SurfParamType,
    lo: f64,
    hi: f64,
) -> Result<Vec<f64>> {
    let mut knots = Vec::new();
    if !surface.is_kind_of(crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE)? {
        return Ok(knots);
    }
    let (all, _) = surface.knots_with_nurb(k, param, None)?;
    for &knot in &all {
        if knot > lo && knot < hi {
            knots.push(knot);
        }
    }
    Ok(knots)
}

/// `sm_TrimCurveBreaks` (the SolidCraft fork's tangency-labs/smlib@08d9a14): where the
/// precise-property integrand is not smooth along the UV trim curve `uv_curve` on
/// `surface`: the curve's own knots over its natural interval, and the parameters where
/// it crosses a knot line `u = k` of a B-spline surface (found per knot span by a sign
/// change of `u(t) - k` between `4 (degree + 1)` evenly spaced points, then at most 64
/// bisections). Ascending, the curve's ends included; breaks the integrator cannot step
/// between are merged into one, a curve knot kept over a crossing.
///
/// Not the fork's: the crossings of the lines `v = l` of `v_lines` (ascending), found the
/// same way, are breaks too: banded integration changes its iso-curve base there. The
/// span's points are evaluated once for all the lines.
///
/// # Errors
///
/// `SM_ERR` for fewer than two curve knots; those of the curve's knots, bounding box,
/// degree and evaluation and of [`surface_knots_inside`].
pub fn trim_curve_breaks(
    k: &Kernel,
    uv_curve: &Curve,
    surface: &Surface,
    v_lines: &[f64],
) -> Result<Vec<f64>> {
    let mut breaks = Vec::new();
    let ivl = uv_curve.natural_interval();
    let (knots, _) = uv_curve.knots(k, Some(&ivl))?;
    if knots.len() < 2 {
        return Err(Failure::new(
            "topology::face::trim_curve_breaks",
            TopologyFailure::Defect {
                why: "the UV trim curve has fewer than two knots in its natural \
                    interval; a B-spline curve has at least the knots at its two \
                    ends",
            },
        )
        .into_error());
    }
    let req = crate::nurbs::b_spline_curve::p2::BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    let bbox = uv_curve
        .calculate_bounding_box(k, &uv_curve.natural_interval(), req, true)?
        .normal
        .ok_or_else(|| null("trim_curve_breaks: bounding box not computed"))?;
    let u_lines = surface_knots_inside(k, surface, SurfParamType::U, bbox.min().x, bbox.max().x)?;
    let (v_lo, v_hi) = (bbox.min().y, bbox.max().y);
    // (the lines in either direction: `(true, l)` for `u = l`, `(false, l)` for `v = l`)
    let lines: Vec<(bool, f64)> = u_lines
        .iter()
        .map(|&l| (true, l))
        .chain(
            v_lines
                .iter()
                .filter(|&&l| l > v_lo && l < v_hi)
                .map(|&l| (false, l)),
        )
        .collect();

    let samples = 4 * (uv_curve.degree()? + 1);
    let coordinate = |t: f64, along_u: bool| -> Result<f64> {
        let p = uv_curve.evaluate_point(k, t)?;
        Ok(if along_u { p.x } else { p.y })
    };
    let mut points: Vec<(f64, Point2)> = Vec::new();
    for pair in knots.windows(2) {
        let &[a, b] = pair else {
            continue;
        };
        breaks.push(a);
        if lines.is_empty() {
            continue;
        }
        points.clear();
        for i in 0..=samples {
            // (`(dB - dA) * iS / lSamples`: an unsigned count converted to double)
            let t = if i == 0 {
                a
            } else {
                a + (b - a) * (i as f64) / (samples as f64)
            };
            let p = uv_curve.evaluate_point(k, t)?;
            points.push((t, Point2::new(p.x, p.y)));
        }
        for &(along_u, line) in &lines {
            let at = |p: &Point2| if along_u { p.x } else { p.y };
            for (i, pair) in points.windows(2).enumerate() {
                let &[(t0, p0), (t1, p1)] = pair else {
                    continue;
                };
                let (u0, u1) = (at(&p0), at(&p1));
                if (u0 - line) * (u1 - line) < 0.0 {
                    let mut lo = t0;
                    let mut hi = t1;
                    let mut u_lo = u0;
                    let mut bisections = 0;
                    while bisections < 64 && hi - lo > EFF_ZERO * (1.0 + hi.abs()) {
                        let mid = 0.5 * (lo + hi);
                        let u_mid = coordinate(mid, along_u)?;
                        if (u_lo - line) * (u_mid - line) <= 0.0 {
                            hi = mid;
                        } else {
                            lo = mid;
                            u_lo = u_mid;
                        }
                        bisections += 1;
                    }
                    breaks.push(0.5 * (lo + hi));
                } else if u1 == line && i + 1 < samples && (along_u || u0 != line) {
                    // (a trim lying along a v line breaks where it reaches it, not at
                    // every point it has on it)
                    breaks.push(t1);
                }
            }
        }
    }
    if let Some(&last) = knots.last() {
        breaks.push(last);
    }
    breaks.sort_by(f64::total_cmp);

    // A crossing found next to a knot (a corner of the trim curve on a knot line) is the
    // knot: breaks the integrator cannot step between are one, the curve's own knots and
    // ends kept. The integrator takes no step when its ends are `SM_ARE_SAME` or its
    // first step is `SM_ARE_SAME` as `SM_EFF_ZERO`, and the first step is half the span.
    let unsteppable = |a: f64, b: f64| {
        are_same(a, b) || are_same(0.5 * (b - a), EFF_ZERO) || 0.5 * (b - a) < EFF_ZERO
    };
    let mut distinct: Vec<f64> = Vec::new();
    for &brk in &breaks {
        if let Some(prev) = distinct.last_mut() {
            if unsteppable(*prev, brk) {
                if knots.contains(&brk) {
                    *prev = brk;
                }
                continue;
            }
        }
        distinct.push(brk);
    }
    Ok(distinct)
}

// ---- face curves ----------------------------------------------------------------------------

/// `new SmBSplineCurve(*SM_CAST_PTR(SmBSplineCurve, pCurve))`: the copy constructor of
/// the `SmBSplineCurve` part of a curve of a B-spline-derived kind (a slicing copy),
/// `None` for other kinds (the cast is null).
fn bspline_slice(curve: &Curve) -> Option<Curve> {
    let base = match curve.kind() {
        CurveKind::BSpline(c) => c.clone(),
        CurveKind::Line(c) => c.base.clone(),
        CurveKind::Ellipse(c) => c.base().clone(),
        CurveKind::Hyperbola(c) => c.base().clone(),
        CurveKind::Parabola(c) => c.base().clone(),
        _ => return None,
    };
    Some(Curve::from(base))
}

/// A trimmed slicing copy ([`bspline_slice`]) of `curve`; the trim's error after the
/// copy was made is returned with it.
pub fn trimmed_slice(k: &Kernel, curve: &Curve, interval: &Extent1d) -> Option<(Curve, Result<()>)> {
    let mut copy = bspline_slice(curve)?;
    let mut trim = *interval; // may snap sIvl by tol to existing knots
    let r = copy.trim(k, &mut trim, TrimMode::Notify);
    Some((copy, r))
}

/// The result of [`create_curves_by_trimming`].
#[derive(Debug, Clone, Default)]
pub struct TrimmedCurves {
    /// `cpOptNew3DCurves`: the 3D curves trimmed to the face (when asked for; B-spline
    /// copies, as the UV curves).
    pub curves_3d: Option<Vec<Curve>>,
    /// `cpOptNewUVCurves`: the UV curves trimmed to the face (when asked for; `None`
    /// entries for intervals of a non-B-spline UV curve). Upstream copies the
    /// `SmBSplineCurve` part of a derived curve (a line, conic, ...), so these are
    /// B-spline curves.
    pub uv_curves: Option<Vec<Option<Curve>>>,
}

/// The result of [`create_curves_from_face`].
#[derive(Debug, Clone, Default)]
pub struct FaceCurves {
    /// `rCurveLoops`: the number of curves of each edge loop.
    pub curve_loops: Vec<u64>,
    /// `pOpt3DCurves`: copies of the edge curves trimmed to their edges (when asked).
    pub curves_3d: Option<Vec<Curve>>,
    /// `pOptUVCurves`: copies of the UV trim curves, with gap-filling UV lines when
    /// only UV curves are asked for (when asked).
    pub uv_curves: Option<Vec<Curve>>,
    /// `rCurveOrients`: each curve's orientation in its loop.
    pub curve_orients: Vec<OrientType>,
    /// `rLoopPoints`: the point of each vertex loop.
    pub loop_points: Vec<Point3>,
    /// (not upstream) The indices into `uv_curves` of the gap-filling UV lines: where two
    /// consecutive edge uses of a loop end at one vertex at two parameters (a pole), so
    /// they stand for no edge of the face.
    pub filled_gaps: Vec<usize>,
    /// (not upstream) The edge of each curve of `curves_3d`, in the same order (filled
    /// only when 3D curves are asked for).
    pub edges: Vec<EdgeId>,
}

/// `CreateCurvesFromFace`: copies of the face's loop curves (3D and/or UV) of the face
/// use with orientation `orientation`, ready for building a face from curves.
///
/// # Errors
///
/// `SM_ERR` when neither curve kind is asked for; [`SolidError::NotFound`] for a
/// dangling id; [`SolidError::InvalidInput`] for missing topology upstream dereferences;
/// those of the evaluations and copies; [`SolidError::Unported`] for edge loops
/// (`SmSurface::DropCurve`, `SmSurface::DropPoint` and the others of
/// [`crate::topology::edgeuse::p3`] when a UV trim curve must be made).
pub fn create_curves_from_face(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    orientation: OrientType,
    want_3d: bool,
    want_uv: bool,
) -> Result<FaceCurves> {
    // check state
    if !want_3d && !want_uv {
        // Need one or the other
        return Err(SolidError::topology(OP, TopologyFailure::NoCurvesAskedFor));
    }

    // init outputs
    let mut out = FaceCurves {
        curves_3d: want_3d.then(Vec::new),
        uv_curves: want_uv.then(Vec::new),
        ..FaceCurves::default()
    };

    // select faceuse by orientation - get its loopuses
    let up =
        upward_faceuse(b, f)?.ok_or_else(|| null("CreateCurvesFromFace: face without face use"))?;
    let fu = if eu1::faceuse_orientation(b, up)? == orientation {
        up
    } else {
        eu1::faceuse_mate(b, up)?
            .ok_or_else(|| null("CreateCurvesFromFace: face use without mate"))?
    };
    let loopuses = eu1::faceuse_loopuses(b, fu, false, None)?;

    let uv_size = uv_domain(b, f)?.size();
    let hundredth_size = uv_size.length() / 100.0;

    // for every loop
    for lu in loopuses {
        // branch on Loop Type (vertex or edge loop)
        if let LoopuseStart::Vertexuse(_) = b.loopuse(lu)?.start {
            // add point locations of face's vertex loops
            let vus = loopuse_vertexuses(b, lu)?;
            let vu = vus
                .first()
                .copied()
                .flatten()
                .ok_or_else(|| null("CreateCurvesFromFace: vertex loop without vertex use"))?;
            let v = vu1::vertex(b, vu)?
                .ok_or_else(|| null("CreateCurvesFromFace: vertex use without vertex"))?;
            out.loop_points.push(b.vertex(v)?.point);
            continue;
        }

        // edge loop branch: get loop->edgeuses
        let edgeuses = eu1::loopuse_edgeuses(b, lu)?;
        out.curve_loops.push(edgeuses.len() as u64);

        let last_eu = *edgeuses
            .last()
            .ok_or_else(|| null("CreateCurvesFromFace: edge loop without edge uses"))?;
        let mut last_uv = normalized_evaluate_uv(k, b, last_eu, 1.0)?;

        // iter every edgeuse in this loop
        for &eu in &edgeuses {
            // evaluate edgeuse start point
            let curr_uv = normalized_evaluate_uv(k, b, eu, 0.0)?;

            // when saving just UVCurves
            // (not upstream, solidcraft#31827) The domain's diagonal mixes the units of its two
            // directions: on a pointed cone u runs over 1 whatever its size and v over its
            // height, so from a height of sqrt(9999) the gap at the apex, all of u, is below a
            // hundredth of it. A gap above a hundredth of the domain in its own direction is
            // filled too where its line is proved one point of the surface (a pole).
            let gap = curr_uv - last_uv;
            let wide = gap.x.abs() > uv_size.x / 100.0 || gap.y.abs() > uv_size.y / 100.0;
            let at_pole = |b: &Brep| {
                let at = |p: Point3| Point2::new(p.x, p.y);
                uv_line_at_pole(k, b, f, at(last_uv), at(curr_uv), b.tolerance())
            };
            if want_uv
                && !want_3d
                && (last_uv.distance(curr_uv) > hundredth_size || (wide && at_pole(b)))
            {
                // fill the gap with a line segment - add segment to output
                let line = BSplineCurve::create_line_segment(2, last_uv, curr_uv)?;
                if let Some(list) = out.uv_curves.as_mut() {
                    out.filled_gaps.push(list.len());
                    list.push(Curve::from(line));
                }
                out.curve_orients.push(OrientType::Same);
                if let Some(n) = out.curve_loops.last_mut() {
                    *n += 1;
                }
            }

            // move the lastUV point to end of this Edgeuse
            last_uv = normalized_evaluate_uv(k, b, eu, 1.0)?;

            // put this curve's orientation into output
            out.curve_orients.push(eu1::orientation(b, eu)?);

            // when saving UVCurves
            if want_uv {
                let uv_curve = get_or_create_uv_trim_curve(k, b, eu)?;
                let copy = uv_curve.copy(k)?;
                // NER(SM_CAST_PTR(SmBSplineCurve, pNewUV))
                if bspline_slice(&copy).is_none() {
                    return Err(Failure::new(
                        OP,
                        TopologyFailure::Defect {
                            why: "the copy of the edge use's UV trim curve is not a B-spline \
                                curve; the kernel makes UV trim curves only as B-spline curves \
                                and a copy keeps its curve's kind",
                        },
                    )
                    .with_status(SM_ERR_NULL_POINTER)
                    .into_error());
                }
                if let Some(list) = out.uv_curves.as_mut() {
                    list.push(copy);
                }
            }

            // when saving 3DCurves - place copy of 3DCurve in output
            if want_3d {
                let e = edge_deref(b, eu)?;
                let mut ivl = b.edge(e)?.interval;
                let mut copy = edge_curve(b, e)?.copy(k)?;
                copy.trim(k, &mut ivl, TrimMode::Notify)?;
                if let Some(list) = out.curves_3d.as_mut() {
                    list.push(copy);
                    out.edges.push(e);
                }
            }
        }
    }

    // all done
    Ok(out)
}

/// Not upstream (#21226): a copy for evaluation of the surface of `eu`'s face, the surface
/// [`edit_uv_end_point`] measures an end move on; `None` without a face or surface.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the copy.
pub fn edgeuse_surface_copy(b: &Brep, eu: EdgeuseId) -> Result<Option<Surface>> {
    let Some(f) = eu1::face(b, eu)? else {
        return Ok(None);
    };
    b.face(f)?
        .surface
        .as_ref()
        .map(Surface::clone_for_evaluation)
        .transpose()
}

/// The end (`edit_start`: the first) of the UV trim curve `curve` moved onto the UV point
/// `uv` as [`fix_uv_trim_curves`] moves it: with the end's own weight for a rational
/// curve, the control points next to the end moving part of the way, as far as the
/// move asks for on `surface` too ([`spread_end_move`]).
///
/// # Errors
/// [`SolidError::InvalidInput`] for a curve that is not a B-spline or line; those of the
/// edit.
pub fn edit_uv_end_point(
    k: &Kernel,
    curve: &mut Curve,
    uv: Point2,
    edit_start: bool,
    surface: Option<&Surface>,
) -> Result<()> {
    let weight = if curve.is_rational()? {
        // (status ignored, as in `fix_uv_trim_curves`)
        Some(curve.ends(k).map_or(crate::math::UNDEF_DOUBLE, |e| {
            if edit_start {
                e.start_weight
            } else {
                e.end_weight
            }
        }))
    } else {
        None
    };
    edit_end_point(
        curve,
        Point3::new(uv.x, uv.y, 0.0),
        edit_start,
        weight,
        surface.map(|s| (k, s)),
    )
}

/// `sm_FixUVTrimCurves`: closes the UV gap between the start of `eu_current`'s UV trim
/// curve and the end of `eu_previous`'s (its clockwise neighbour in the loop) by
/// moving their end control points onto the vertex's UV point, without upstream's trim
/// at their drop points and stretch back over their intervals (WR-255, module docs,
/// #570). The control points next to each end move part of the
/// way with it (`spread_end_move`, not upstream). Gaps below `SM_EFF_ZERO / 10` or above a twentieth of the
/// smaller side of `uv_domain` are left alone. `vertex` is the vertex between the two
/// edge uses; `tol_3d` and `uv_dist_between` (the current UV gap) as upstream.
/// Returns whether the curves were modified.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for missing
/// topology, curves or surface upstream dereferences; those of the curve evaluations
/// and edits.
#[allow(clippy::too_many_arguments)]
pub fn fix_uv_trim_curves(
    k: &Kernel,
    b: &mut Brep,
    eu_current: EdgeuseId,
    eu_previous: EdgeuseId,
    vertex: VertexId,
    tol_3d: f64,
    uv_dist_between: f64,
    uv_domain: &Extent2d,
) -> Result<bool> {
    fix_uv_trim_curves_notified(
        k,
        b,
        eu_current,
        eu_previous,
        vertex,
        tol_3d,
        uv_dist_between,
        uv_domain,
        None,
    )
}

/// `sm_RemoveSuspectSplitAtSeamUVTrimCurves`: deletes the UV trim curves of every other
/// edge use (from the first) of each edge at a vertex the classification's interval
/// ends classify to: the first interval's start and every interval's end. `vertex_of`
/// resolves a classification's vertex object.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// vertex object `vertex_of` cannot resolve or missing topology upstream dereferences;
/// those of [`eu1::delete_uv_trim_curve`].
pub fn remove_suspect_split_at_seam_uv_trim_curves<O: ClassObject + 'static>(
    b: &mut Brep,
    classification: &CurveClassification<O>,
    vertex_of: impl Fn(O) -> Option<VertexId>,
) -> Result<()> {
    let resolve = |o: Option<O>| -> Result<Option<VertexId>> {
        match o {
            None => Ok(None),
            Some(o) => vertex_of(o)
                .map(Some)
                .ok_or_else(|| null("RemoveSuspectSplitAtSeamUVTrimCurves: unresolved vertex")),
        }
    };
    let mut ends: Vec<Option<VertexId>> = Vec::new();

    // do the 1st interval start point once
    if let Some(first) = classification.intervals().first() {
        ends.push(resolve(first.start.vertex_object())?);
    }

    // for every interval end point
    for ivl in classification.intervals() {
        ends.push(resolve(ivl.end.vertex_object())?);
    }

    // when EndPoint classifies to a Vertex - remove all vertex->Edge->UVTrimCurves
    for v in ends.into_iter().flatten() {
        for e in vertex_edges(b, v)? {
            // for everyOther Edgeuse
            for eu in edge_edgeuses(b, e)?.into_iter().step_by(2) {
                eu1::delete_uv_trim_curve(b, eu)?;
            }
        }
    }
    Ok(())
}
