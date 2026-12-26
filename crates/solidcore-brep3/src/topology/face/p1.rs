// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmFace`, part 1: construction and destruction, loop insertion and removal, inner
//! loop deletion, the surface swap and replacement, orientation flip and turn-over, UV trim curve
//! removal, the trim boundary and UV domain built from the UV trim curves, the
//! rectangular-trim test,
//! geometry shrinking, and the seam repair of faces on periodic surfaces (`MoveSeam`,
//! `SplitAtSeam`).
//!
//! Upstream: `source/SMLib/src/SmFace.cpp`, `source/SMLib/inc/SmFace.h`.
//!
//! | Rust                                         | Upstream                                     |
//! |----------------------------------------------|----------------------------------------------|
//! | [`crate::topology::Face::new`]               | `SmFace::SmFace`                             |
//! | [`destroy`]                                  | `SmFace::~SmFace`                            |
//! | [`calculate_uv_domain_from_uv_trim_curves`], [`calculate_uv_domain_from_uv_trim_curves_into`], [`UvDomainFromTrim`] | `SmFace::CalculateUVDomainFromUVTrimCurves` |
//! | [`create_oriented_trim_boundary`], [`OrientedTrimBoundary`] | `SmFace::CreateOrientedTrimBoundary` |
//! | [`find_if_rectangular_trim`], [`RectangularTrim`] | `SmFace::FindIfRectangularTrim`          |
//! | [`trim_boundary_rectangle`]                  | (none: `FindIfRectangularTrim` without its edge count) |
//! | [`flip_face_orientation`]                    | `SmFace::FlipFaceOrientation`                |
//! | [`turn_over`]                                | (none: [`swap_uv`] on a face of one shell)   |
//! | [`set_surface`], [`set_surface_notified`]    | `SmFace::SetSurface`                         |
//! | [`insert_loop`]                              | `SmFace::InsertLoop`                         |
//! | [`remove_loop`]                              | `SmFace::RemoveLoop`                         |
//! | [`remove_uv_trim_curves`]                    | `SmFace::RemoveUVTrimCurves`                 |
//! | [`delete_inner_loop`], [`delete_inner_loop_with_kernel_callbacks`] | `SmFace::DeleteInnerLoop` |
//! | [`swap_uv`]                                  | `SmFace::SwapUV`                             |
//! | [`move_seam`], [`move_seam_notified`], [`MoveSeamOptions`], [`MoveSeamResult`], [`SeamProblem`] | `SmFace::MoveSeam` |
//! | [`split_at_seam`], [`SeamSplit`]             | `SmFace::SplitAtSeam`                        |
//! | [`complete_merged_face_seam`]                | (the fork's WR-599: `HasSeamProblem`, then `SplitAtSeam`, after a face merge) |
//! | [`shrink_geometry`], [`shrink_geometry_with`] | `SmFace::ShrinkGeometry`                    |
//! | [`FixSeamPlanType`]                          | `SmFixSeamPlanType` (`SmTypes.h`)            |
//!
//! Deviations:
//! - **A seam move needs a closed direction.** `move_seam` drops a crossed or near-miss
//!   seam reported in a direction the surface does not close in: closed means the net
//!   certifies its two boundary curves within the face's tolerance of each other
//!   everywhere, with equal boundary weights so the join's average stays within half
//!   that gap (`BSplineSurface::closes_within`; a creased closure counts, an unclamped
//!   net or a weight not positive certifies nothing), not a sampled test (#21491). Upstream splits the surface there and joins the open ends, so the face's
//!   surface no longer passes through its edges (11.8 away on `vase_rev.smb`), and the
//!   seam split that follows merges interval ends onto edge points up to 4.19 away,
//!   growing the vertex tolerances to 1.18-2.59 (#21368).
//! - **Shrink keeps exact trims and ends on knots (the fork's, not upstream).**
//!   `shrink_geometry` keeps the face's trim curves where its surface's trim keeps the
//!   surface's parameterization (WR-700, the fork's tangency-labs/smlib@6f811b8), and
//!   takes a bound within 64 ulp of the knot vector's largest |knot| of a B-spline knot as
//!   that knot (WR-702, @d80ea93; the fork scales by the knot's own magnitude, which misses a
//!   knot at 0).
//!   Upstream removes every trim curve and projects the edges again, and keeps a
//!   sliver span past a knot.
//! - **The combined seam walk builds the V extent the V walk would.** When both seams
//!   are moved, `move_seam`'s U walk also fills the V extent. Here it starts that extent
//!   at the first sample and measures each V span against the V period from the V
//!   minimum. Upstream starts it as the point at the V seam (so a span that does not
//!   touch it is disjoint and dropped) and uses the U period and U minimum (right only
//!   when both directions share them); either leaves a V extent smaller or shifted, and
//!   the new V seam can land on the face (WR-21697).
//! - **Object model.** A face is a record in the [`Brep`]'s arenas; the methods are free
//!   functions taking the B-rep and the face's id. Out-parameters are return values,
//!   with an additional UV-domain `_into` entry point for partial outputs on error.
//!   Where upstream dereferences null (a face without surface or face use, a loop
//!   without loop uses, an edge use without edge, an edge without curve, a loop use
//!   without face use) the port returns [`SolidError::InvalidInput`]. The identity a
//!   face, edge or edge use is known by (a surface's or curve's owner) comes from the
//!   caller's `key_of`, as [`crate::topology::edge::NotifyEnv`]'s.
//! - **The constructor** is [`crate::topology::Face::new`] (its `SM_NO_CONSTRUCTION`
//!   notification reaches only the object layer's user callback, which the port does
//!   not have). [`destroy`] stands for the destructor: arena records are never freed,
//!   so it notifies, unlinks the face use and drops a surface the face owns.
//! - **Side-effect free getters** whose result upstream only reads later
//!   (`GetUpwardLoopuses` of `CalculateUVDomainFromUVTrimCurves`, `GetBrep` and
//!   `SmTol::GetZoneTol3d` of `MoveSeam`, `GetBrep` of `SplitAtSeam`) are called where
//!   their result is first used.
//! - **Pointer identity.** `SetSurface` compares the new surface pointer with the
//!   current one; a surface passed by value is never the current one, so the "same
//!   surface" no-op has no counterpart. Without `delete_current` the old surface is
//!   handed back (upstream leaves it to its other owners).
//! - **Loop use lists.** `SmFaceuse::PostInsert` / `Remove` (inline `SmOwningTopology`
//!   list edits) append to / remove from [`crate::topology::Faceuse::loopuses`] and set /
//!   clear the loop use's face use. `Remove` of a loop use not on the face use's list is
//!   `SM_ERR`, as upstream's owner check.
//! - **`SwapUV` notifications.** [`swap_uv`] (no environment) sends the face's
//!   notifications under the empty environment and the surface's to nobody;
//!   [`swap_uv_with_notifications`] sends both through the caller's (the surface's
//!   under its notify identity from the env's context, reported owned by the face).
//!   The owner links of surfaces nested in an offset surface or a surface in a volume
//!   are not reported: a callback walking their owners finds none.
//! - **`CreateOrientedTrimBoundary`** returns the curves and per-loop counts in
//!   [`OrientedTrimBoundary`]. A failed `SmLine::CreateLineSegment` (only possible for
//!   coincident points, which the gap test excludes) is [`SolidError::InvalidInput`]
//!   (upstream adds an uninitialised pointer). `SM_CAST_PTR(SmBSplineCurve, ..)` of a
//!   3D edge curve of another kind is `SM_ERR_NULL_POINTER` (`NER`). The mirror of a
//!   line UV trim curve in `SwapUV` is the mirror of its NURB (as upstream's
//!   `MakeNurb` and `SmBSplineCurve` copy).
//! - **`MoveSeam` / `SplitAtSeam`** take the seam classifications and the optional face
//!   properties over any [`LoopObject`]; their output arrays are returned in
//!   [`MoveSeamResult`] / [`SeamSplit`]. Statuses upstream ignores (curve
//!   `EvaluateGeometric`, `DropPoint`, `DropVectors`, `ComputeUVPoint`, `GetKnots`,
//!   `SmPeriodicExtent1d::SetMinMax` / `AddInterval`, `CopyAndAddAnalytics`, the
//!   recursive `SplitAtSeam` / `HasSeamProblem` of `SplitAtSeam`) are ignored
//!   (`SplitAtSeam`'s `MergeIntervals` statuses are checked); [`SolidError::Unported`]
//!   always propagates. A failed drop leaves the UV
//!   point undefined (upstream's initial `rResultUV`). An empty vertex use list in the
//!   full-period branch of `MoveSeam` is [`SolidError::InvalidInput`] (upstream reads
//!   index 0 of an empty array), and the paired vertex use loop does not underflow on
//!   an empty pairing (upstream's unsigned `GetSize() - 1`). `SplitAt` / `JoinSurface`
//!   halves that are not plain B-spline surfaces (an assert upstream, then a C cast)
//!   are [`SolidError::InvalidInput`]. A failed `JoinSurface` (unchecked upstream,
//!   which then uses a null or stale joined surface: UB-138)
//!   returns its error. The `ShellSort` of the vertex parameters is a sort by value
//!   (equal doubles are indistinguishable). `SplitAtSeam`'s V pass after a U merge
//!   recurses on this face with the classifications of each new face, as upstream
//!   (UB-137).
//! - **`bUseJGU`** (`static constexpr FALSE` in `SplitAtSeam`) branches are dead code
//!   upstream and are not ported. The `SmTemporaryChangeValue`s of `SplitAtSeam`
//!   (the B-rep's editing flag, `GetDoingBooleanRef`) set both flags from the merges
//!   to the routine's end and restore them on every return.
//! - **`MergeIntervals`** edits the face's own B-rep
//!   ([`crate::topology::face::p4::BrepSeamObjects::for_merge`], through
//!   `CurveClassification::merge_intervals_mut`), so `MoveSeam` / `SplitAtSeam` take
//!   the kernel mutably and no caller classification geometry. Its notifications go
//!   to the merge objects' own empty records, not to `move_seam_notified`'s `env`.
//!   The seam curve upstream's classification owns is rebuilt from the face's surface
//!   as `HasSeamProblem` builds it (`merge_seam_intervals`); a vertex/face gap the
//!   merge reads is the vertex use's cached one (the merge holds the kernel). It
//!   returns handles; the port maps its new faces, edges and vertices to ids through
//!   the face's objects, else the caller's `resolve`, and returns
//!   [`SolidError::InvalidInput`] for a handle that does not resolve to an entity of
//!   the expected kind (upstream's lists hold the pointers directly). Its own status
//!   is ignored, as upstream, keeping the lists it filled before a failure.
//! - **`IsCrossedByEdge` / `HasNearMisses`** run on the face's own B-rep objects
//!   ([`crate::topology::face::p4::BrepSeamObjects`]) and return a plain boolean
//!   upstream; a failure of the port other than [`SolidError::Unported`] (or, for
//!   `HasNearMisses`, [`SolidError::InvalidInput`] for a handle the objects cannot
//!   resolve) reads as `FALSE`.
//! - **Notifications** (`SmFace::Notify`, `topology.face_p3`) run with the empty
//!   notification environment a B-rep face carries (as `topology::loopuse`'s do):
//!   `SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT` / `SM_NO_DESTRUCTION` with the face as the
//!   first data argument. `SetSurface`'s `SM_NO_CHANGE_GEOMETRY` has two forms:
//!   [`set_surface`] runs it in that empty environment with null data (upstream: the
//!   new surface, `SM_NO_GET_BREP(this)` (null) and the old surface). Upstream the
//!   surfaces only reach `SmTopology::Notify`, which copies the old surface's
//!   attributes to the new one (`SmAObject::Notify`) and hands them to the context's
//!   callbacks; the empty environment has no attribute store or callbacks to give them
//!   to. [`set_surface_notified`] (`SmBrep::ReplaceSurface`'s call) runs it in the
//!   caller's environment with the surfaces' identities ([`Surface::notify_key`]) the
//!   caller's context issued, so a change tracker sees the same event as upstream.
//!   `CreateUVTrimCurves` is `topology::face::p3::create_uv_trim_curves`.
//! - **`HasSeamProblem`** (`topology.face_p4`) runs on the face's own B-rep objects
//!   ([`crate::topology::face::p4::has_seam_problem_in_brep_mut`]), so the classification
//!   handle type must name them. The seam curves its classifications name are the
//!   handle type's temporaries (upstream's classifications own them); `SplitAtSeam`'s
//!   merges rebuild them (above), and a handle the merge cannot resolve is
//!   [`SolidError::InvalidInput`].
//!   `SmEdgeuse::NormalizedEvaluate` and `GetOrCreateUVTrimCurve` call
//!   [`crate::topology::edgeuse::p3`] (wired in PR #117).
//!   `SmBrep::ReplaceSurface` is [`brep_p2::replace_surface`], which reaches
//!   `SmFace::Notify`.
//! - **Bounds.** `SplitAtSeam` recurses into the faces its U merge made, once per face
//!   (upstream asserts the recursion only fixes V seams); the port carries a depth and
//!   returns [`SolidError::InvalidInput`] past [`MAX_SPLIT_AT_SEAM_DEPTH`]. Every other
//!   loop is over B-rep arrays, knots or a fixed sample count.
//! - **`DeleteInnerLoop`** notifies through the caller's environment
//!   ([`delete_inner_loop`]) or the kernel context's callbacks
//!   ([`delete_inner_loop_with_kernel_callbacks`]); its `RemoveLoop` sends the face's
//!   edit notifications there too (the [`remove_loop`] entry uses the empty environment
//!   above). The destructors' `~SmTopology` list removals (vertex use from its vertex,
//!   edge use from its edge, vertex and edge from the B-rep's lists) are explicit; the
//!   records leave their arenas. A loop without both loop uses, or an edge use without
//!   edge, vertex use or vertex (upstream dereferences null) is
//!   [`SolidError::InvalidInput`].
//! - **Not upstream: [`shrink_geometry_with`]** (tangency-labs/solidcore#472) passes
//!   [`TrimOptions`] to the surface trim; [`shrink_geometry`] uses the defaults
//!   (upstream). See `nurbs::b_spline_surface_n_lib::p2`'s Deviations.
//! - **Not upstream (WR-729):** [`swap_uv`] swaps its UV trims' control point
//!   coordinates exactly ([`BSplineCurve::create_transposed_curve`]) instead of
//!   mirroring them through upstream's rounded `u = v` mirror matrix.
pub(crate) use ::solidcore_geometry1::topology::face::p1::*;
pub(crate) use ::solidcore_brep1::topology::face::p1::*;
pub(crate) use ::solidcore_brep2::topology::face::p1::*;
use crate::methods::*;

use core::cmp::Ordering;

use crate::curve::curve::p2::evaluate_geometric;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::tol::are_same_to_tol;
use crate::geom::vector2d::Point2;
use crate::heal::face_props::{FaceProps, LoopObject, Tri};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{OrientType, TrimOptions};
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{self as brep_p2, OldSurface};
use crate::topology::brep::p3 as brep_p3;
use crate::topology::brep::p4 as brep_p4;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::loopuse as lu1;
use crate::topology::loopuse::QueryTopology;
use crate::topology::trimming_tools as tt;
use crate::topology::vertex as vx;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, VertexId, VertexuseId,
};

/// The deepest [`split_at_seam`] recursion accepted (upstream recurses once, from a U
/// merge into the V merges of the faces it made).
pub const MAX_SPLIT_AT_SEAM_DEPTH: usize = 8;

/// `SmFixSeamPlanType`: what [`move_seam`] did to a seam.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FixSeamPlanType {
    /// `SM_FSP_UNKNOWN`: not set.
    #[default]
    Unknown = 0,
    /// `SM_FSP_NO_CHANGES`: the face has no seam problem in this direction.
    NoChanges = 1,
    /// `SM_FSP_MOVE_OUT_OF_FACE`: the seam was moved out of the face.
    MoveOutOfFace = 2,
    /// `SM_FSP_MOVE_IN_FACE`: the seam was moved into the face (to be split there).
    MoveInFace = 3,
    /// `SM_FSP_SPLIT_FACE`: the face was split at the seam.
    SplitFace = 4,
}

/// `Notify(SM_NO_CHANGE_GEOMETRY, pSurface, SM_NO_GET_BREP(this), m_pSurface)`:
/// [`fp3::notify`] under the empty notification environment of
/// [`lu1::face_notify_data`]. The new and the old surface (data 1 and 3) have no object
/// identity in the B-rep model and the B-rep (data 2) none either, so all three data
/// arguments are null (see the Deviations).
fn face_notify_change_geometry(b: &mut Brep, f: FaceId) -> Result<()> {
    lu1::face_notify_data(b, f, NotifyOperation::ChangeGeometry, [None; 3])
}

/// `SmFace::GetUpwardVertexuses(rVertexuses)` (default arguments).
pub fn upward_vertexuses(b: &Brep, f: FaceId) -> Result<Vec<VertexuseId>> {
    super::p4::upward_vertexuses(b, f, false, None)
}

/// `SmFace::GetEdges(rEdges)` (default arguments).
pub fn face_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    super::p4::edges(b, f, None, false, None)
}

/// `SmFace::GetBrep() != NULL`.
pub fn has_brep(b: &Brep, f: FaceId) -> Result<bool> {
    Ok(super::p4::brep(b, f)?.is_some())
}

/// The seam problem of a face (`HasSeamProblem`'s enum outputs; `SM_SP_*` values).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeamProblem {
    /// `eCrossedSeam`: the seams face edges cross.
    pub crossed: SurfParamType,
    /// `eMissingSeam`: the seams no seam edge represents.
    pub missing: SurfParamType,
    /// `eNearMissSeam`: the seams face edges nearly touch.
    pub near_miss: SurfParamType,
}

/// `pEU->NormalizedEvaluate(dT, TRUE, rUV)` (UV evaluation; default arguments: no
/// first derivative, `bOKToMakeUVTrimCurve = TRUE`).
/// Read only ([`QueryTopology::Prepared`]), the UV trim curve must exist: nothing is made.
fn normalized_evaluate_uv(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    eu: EdgeuseId,
    t: f64,
) -> Result<Point3> {
    Ok(match b {
        // an existing trim is read: `normalized_evaluate` writes only to make a missing one
        QueryTopology::Mutable(b)
            if matches!(eu3::existing_uv_trim_curve(b, eu, true), Ok(Some(_))) =>
        {
            eu3::normalized_evaluate_existing_uv(k, b, eu, t, false)?
        }
        QueryTopology::Mutable(b) => {
            eu3::normalized_evaluate(k, b.edit()?, eu, t, true, false, true)?
        }
        QueryTopology::Prepared(b) | QueryTopology::Requested(b, _) => {
            eu3::normalized_evaluate_existing_uv(k, b, eu, t, false)?
        }
    }
    .point)
}

/// `pEU->GetOrCreateUVTrimCurve(rpUVCurve)` (default arguments: no distance or
/// deviation, `bOKToMakeUVTrimCurve = TRUE`): the returned status, and the edge use's
/// (or its mate's) UV trim curve afterwards, which a failing status can still leave
/// attached. Read only ([`QueryTopology::Prepared`]), the existing curve's fetch, and
/// [`SolidError::PreparationRequired`] where there is none: nothing is made.
fn fetch_uv_trim_curve(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    eu: EdgeuseId,
) -> Result<(std::result::Result<(), SolidError>, Option<Curve>)> {
    let fetch = match b {
        // an existing trim is read: the fetch writes only to make a missing one
        QueryTopology::Mutable(b) => match eu3::existing_uv_trim_curve(b, eu, false) {
            Ok(Some(fetch)) => fetch,
            _ => eu3::get_or_create_uv_trim_curve(k, b.edit()?, eu, false, false, true)?,
        },
        QueryTopology::Prepared(b) | QueryTopology::Requested(b, _) => {
            eu3::existing_uv_trim_curve(b, eu, false)?
                .ok_or(SolidError::PreparationRequired { operation: OP })?
        }
    };
    let curve = eu1::uv_trim_curve(b, eu)?.0.cloned();
    Ok((fetch.status, curve))
}

/// `SER(pEU->GetOrCreateUVTrimCurve(rpUVCurve))`: the UV trim curve; a failing status
/// returns, and a missing curve is the null dereference that follows upstream.
pub fn get_or_create_uv_trim_curve(k: &Kernel, b: &mut Brep, eu: EdgeuseId) -> Result<Curve> {
    uv_trim_curve_in(k, &mut QueryTopology::Mutable(b.into()), eu)
}

/// [`get_or_create_uv_trim_curve`] through `b`: read only ([`QueryTopology::Prepared`]),
/// the curve must exist ([`fetch_uv_trim_curve`]).
fn uv_trim_curve_in(k: &Kernel, b: &mut QueryTopology<'_>, eu: EdgeuseId) -> Result<Curve> {
    let (status, curve) = fetch_uv_trim_curve(k, b, eu)?;
    status?;
    curve.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the edge use has no UV trim curve after its fetch reported \
                    success; the fetch attaches the curve it finds or makes to the \
                    edge use or its mate before it reports success",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })
}

/// `rCrvClass.IsCrossedByEdge()`: upstream returns a plain boolean, so a failure other
/// than [`SolidError::Unported`] reads as `FALSE`.
pub fn is_crossed_by_edge<O: LoopObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    c: &CurveClassification<O>,
) -> Result<bool> {
    Ok(ignored(c.is_crossed_by_edge(geometry))?.unwrap_or(false))
}

/// `rCrvClass.HasNearMisses()` (default `bInSurfaceGaps = FALSE`): upstream returns a
/// plain boolean, so a failure reads as `FALSE`, except an unresolvable caller handle
/// ([`SolidError::InvalidInput`]) and [`SolidError::Unported`], which propagate.
pub fn has_near_misses<O: LoopObject + 'static>(
    k: &Kernel,
    c: &CurveClassification<O>,
    geometry: &impl ClassGeometry<O>,
) -> Result<bool> {
    match c.has_near_misses(k, geometry, false) {
        Ok(v) => Ok(v),
        Err(e)
            if e.is_unported_or_cancelled()
                || matches!(
                    e,
                    SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }
                ) =>
        {
            Err(e)
        }
        Err(_) => Ok(false),
    }
}

/// `pBrep->ReplaceSurface(this, pNewSurface, FALSE, NULL, FALSE)` of `MoveSeam`:
/// delete the old surface here ([`OldSurface::Delete`]), no modified-face list, no new
/// UV trim curves. Upstream ignores the status, which is always `SM_SUCCESS` without
/// new UV trim curves; only [`SolidError::Unported`] and the port's null-dereference
/// [`SolidError::InvalidInput`] can come back, and both propagate. Its face
/// notifications run under the empty environment of [`lu1::face_notify_as`] (the
/// B-rep carries no attribute store, topology records or context callbacks), with
/// the face notified as `this`.
pub fn replace_surface(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    this: ObjectRef,
    new_surface: Surface,
) -> Result<()> {
    let mut records = crate::topology::topology::NotifyRecords::new();
    let mut attributes = crate::geom::attribute::AttributeStore::default();
    let key_of = |e: EntityRef| {
        if e == EntityRef::Face(f) {
            this
        } else {
            lu1::notify_ref(e)
        }
    };
    let mut env = crate::topology::edge::NotifyEnv {
        records: &mut records,
        attributes: &mut attributes,
        context: None,
        key_of: &key_of,
    };
    brep_p2::replace_surface(
        k,
        b,
        &mut env,
        f,
        new_surface,
        this,
        OldSurface::Delete,
        false,
    )?;
    Ok(())
}

// ---- helpers ------------------------------------------------------------------------------

/// The surface of `f`, which upstream dereferences.
pub fn surface_deref(b: &Brep, f: FaceId) -> Result<&Surface> {
    fp2::surface(b, f)?.ok_or_else(|| null("face without surface"))
}

/// Component `i` (`0` u, else v) of a UV point (`SmPoint2d::operator[]`).
pub const fn comp(p: Point2, i: usize) -> f64 {
    if i == 0 {
        p.x
    } else {
        p.y
    }
}

/// The edge of `eu`, which upstream dereferences.
pub fn edge_deref(b: &Brep, eu: EdgeuseId) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| null("edge use without edge"))
}

// ---- destruction --------------------------------------------------------------------------

/// `~SmFace`: notifies the destruction, clears the face use and drops the surface when
/// the face (`this`) owns it.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::Unported`] for the
/// notification (`SmFace::Notify`, `topology.face_p3`).
pub fn destroy(b: &mut Brep, f: FaceId, this: ObjectRef) -> Result<()> {
    // Notify DESTRUCTION behavior: Notify(SM_NO_DESTRUCTION, this, NULL, NULL)
    lu1::face_notify_as(b, f, this, NotifyOperation::Destruction)?;
    let face = b.face_mut(f)?;
    face.faceuse = None;

    // If there is a surface and I own it then delete it.
    if face
        .surface
        .as_ref()
        .is_some_and(|s| s.owner() == Some(this))
    {
        face.surface = None;
    }
    Ok(())
}

// ---- oriented trim boundary ---------------------------------------------------------------

/// The outputs of [`create_oriented_trim_boundary`].
#[derive(Debug, Clone)]
pub struct OrientedTrimBoundary {
    /// `rLoops`: the number of curves of each (edge) loop.
    pub loops: Vec<usize>,
    /// `rTrimBoundary`: the curves, loop by loop (counter-clockwise for the first loop,
    /// clockwise for the others).
    pub curves: Vec<Curve>,
    /// Not upstream (#16735): the edge use each of [`OrientedTrimBoundary::curves`] is the
    /// trim (or trimmed edge curve) of, `None` for a UV line filling a gap; empty for a
    /// boundary not built by [`create_oriented_trim_boundary`].
    pub edgeuses: Vec<Option<EdgeuseId>>,
}

/// `CreateOrientedTrimBoundary`: copies of the face's boundary curves in loop order,
/// oriented so the face lies on their left: its UV trim curves (2D) when
/// `parameter_space`, else its trimmed 3D edge curves. With `parameter_space` and
/// `fill_singularities`, UV lines close the gaps between consecutive curves (surface
/// singularities). Only `loop_to_use` is walked when given. Missing UV trim curves are
/// made first. A copied UV trim curve is owned by its edge use (`key_of`).
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for a loop of another face; `SM_ERR_NULL_POINTER` for a 3D
/// edge curve that is not a B-spline kind; [`SolidError::InvalidInput`] where upstream
/// dereferences null; those of the copies, conversions, reversals and evaluations;
/// [`SolidError::Unported`] (`CreateUVTrimCurves`, and the deferred callees of
/// `NormalizedEvaluate` / `GetOrCreateUVTrimCurve`).
pub fn create_oriented_trim_boundary(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    parameter_space: bool,
    fill_singularities: bool,
    loop_to_use: Option<LoopId>,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<OrientedTrimBoundary> {
    oriented_trim_boundary_in(
        k,
        &mut QueryTopology::Mutable(b.into()),
        f,
        parameter_space,
        fill_singularities,
        loop_to_use,
        key_of,
    )
}

/// [`create_oriented_trim_boundary`] through `b`: read only ([`QueryTopology::Prepared`])
/// every UV trim curve it reads must exist, and nothing is made; where one is missing,
/// [`SolidError::PreparationRequired`].
///
/// # Errors
///
/// Those of [`create_oriented_trim_boundary`], and [`SolidError::PreparationRequired`].
#[allow(clippy::too_many_lines)] // one upstream routine
pub fn oriented_trim_boundary_in(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    f: FaceId,
    parameter_space: bool,
    fill_singularities: bool,
    loop_to_use: Option<LoopId>,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<OrientedTrimBoundary> {
    if let Some(l) = loop_to_use {
        if lu1::loop_face(b, l)? != Some(f) {
            return Err(SolidError::invalid_input(OP, "loop is not on this face"));
        }
    }

    let have_trimming_curves = match loop_to_use {
        Some(l) => tt::loop_uv_curves_present(b, l)?,
        None => tt::face_uv_curves_present(b, f)?,
    };

    // Create trimCurves for all Face->Edgeuses
    if !have_trimming_curves {
        match b {
            QueryTopology::Mutable(b) => create_uv_trim_curves(k, b.edit()?, f)?,
            QueryTopology::Prepared(_) | QueryTopology::Requested(..) => {
                return Err(SolidError::PreparationRequired { operation: OP });
            }
        }
    }

    let mut out = OrientedTrimBoundary {
        loops: Vec::new(),
        curves: Vec::new(),
        edgeuses: Vec::new(),
    };

    // get face's loop-use array
    let loopuses = if let Some(l) = loop_to_use {
        vec![lu1::loop_loopuses(b, l)?.0]
    } else {
        let fu = fp2::upward_faceuse(b, f)?.ok_or_else(|| null("face without face use"))?;
        eu1::faceuse_loopuses(b, fu, false, None)?
    };

    // WR-491: the periods of the directions in which the surface is closed
    let periods = if parameter_space && fill_singularities {
        seam_periods(k, b, f)?
    } else {
        [None, None]
    };

    // for every loop
    for lu in loopuses {
        // no work - lone vertex
        if lu1::is_vertex_loopuse(b, lu)? {
            continue;
        }

        // get array of loop's Edgeuses
        let edgeuses = eu1::loopuse_edgeuses(b, lu)?;
        let Some(&last_eu) = edgeuses.last() else {
            continue;
        };

        let first_curve = out.curves.len();
        // With the fix, a first pass shifts the curves after a seam wrap; a loop that does
        // not close that way is made again as upstream does.
        for wrap in [periods != [None, None], false] {
            out.curves.truncate(first_curve);
            out.edgeuses.truncate(first_curve);
            let mut shift = Vec3::new(0.0, 0.0, 0.0);

            // the last edge's end-point (status ignored)
            let mut last_pnt = Vec3::UNDEF;
            if let Some(p) = ignored(normalized_evaluate_uv(k, b, last_eu, 1.0))? {
                last_pnt = p;
            }

            let mut edges_in_loop = 0usize;

            // for every edgeuse in this loop
            for &eu in &edgeuses {
                if eu1::orientation(b, eu)? == OrientType::Same {
                    let uv_curve = uv_trim_curve_in(k, b, eu)?;
                    let ivl = uv_curve.natural_interval();

                    // get trim curve's start UV point
                    let mut pnt = uv_curve.evaluate_point(k, ivl.min())?;
                    if wrap {
                        shift = shift + seam_wrap(k, b, f, last_pnt, pnt, shift, periods)?;
                        pnt += shift;
                    }

                    // get dist from this start pt to last curve's end-point
                    let diff = pnt - last_pnt;
                    let scaled_zero = EFF_ZERO * (1.0 + pnt.max_dimension());
                    if diff.length_squared() > scaled_zero && parameter_space && fill_singularities
                    {
                        // If there is a gap create a line to fill it
                        edges_in_loop += 1;
                        out.curves.push(gap_line(last_pnt, pnt)?);
                        out.edgeuses.push(None);
                    }

                    // Get UVCurve->End UVPoint
                    last_pnt = uv_curve.evaluate_point(k, ivl.max())?;
                    if wrap {
                        last_pnt += shift;
                    }
                    edges_in_loop += 1;
                    if parameter_space {
                        // (status ignored upstream; only NER(pOrig))
                        let orig = match fetch_uv_trim_curve(k, b, eu)? {
                            (_, Some(orig)) => orig,
                            // the fetch failed and left no curve: its error is the cause
                            (Err(e), None) => {
                                return Err(Failure::new(OP, TopologyFailure::UvTrimCurveNotMade)
                                    .caused_by(e)
                                    .into_error());
                            }
                            (Ok(()), None) => {
                                return Err(Failure::new(
                                    OP,
                                    TopologyFailure::Defect {
                                        why: "the edge use has no UV trim curve after its \
                                            fetch reported success; the fetch attaches \
                                            the curve it finds or makes to the edge use \
                                            or its mate before it reports success",
                                    },
                                )
                                .with_status(SM_ERR_NULL_POINTER)
                                .into_error());
                            }
                        };
                        let mut bsc = orig.copy(k)?;
                        bsc.convert_to_2d(k)?;
                        let _ = bsc.set_owner(Some(key_of(EntityRef::Edgeuse(eu))), None);
                        if wrap {
                            shift_curve(k, &mut bsc, shift)?;
                        }
                        out.curves.push(bsc);
                    } else {
                        let e = edge_deref(b, eu)?;
                        out.curves.push(trimmed_edge_curve(k, b, e)?);
                    }
                    out.edgeuses.push(Some(eu));
                } else {
                    let mut bsc = if parameter_space {
                        let orig = uv_trim_curve_in(k, b, eu)?;
                        let mut bsc = orig.copy(k)?;
                        bsc.convert_to_2d(k)?;
                        let _ = bsc.set_owner(orig.owner(), None);
                        bsc
                    } else {
                        let e = edge_deref(b, eu)?;
                        let owner = edge_bspline_curve(b, e)?.owner();
                        let mut bsc = trimmed_edge_curve(k, b, e)?;
                        let _ = bsc.set_owner(owner, None);
                        bsc
                    };

                    let ivl = bsc.natural_interval();
                    let ivl = bsc.reverse_parameterization(k, &ivl)?;
                    let mut pnt = bsc.evaluate_point(k, ivl.min())?;
                    if wrap {
                        shift = shift + seam_wrap(k, b, f, last_pnt, pnt, shift, periods)?;
                        pnt += shift;
                    }
                    let diff = pnt - last_pnt;
                    let scaled_zero = EFF_ZERO * (1.0 + pnt.max_dimension());
                    if diff.length_squared() > scaled_zero && parameter_space && fill_singularities
                    {
                        // If there is a gap create a line to fill it
                        edges_in_loop += 1;
                        out.curves.push(gap_line(last_pnt, pnt)?);
                        out.edgeuses.push(None);
                    }
                    last_pnt = bsc.evaluate_point(k, ivl.max())?;
                    if wrap {
                        last_pnt += shift;
                    }
                    edges_in_loop += 1;
                    if wrap {
                        shift_curve(k, &mut bsc, shift)?;
                    }
                    out.curves.push(bsc);
                    out.edgeuses.push(Some(eu));
                }
            }

            // a loop shifted by a net period is not closed: upstream's gap lines instead
            if wrap && (shift.x != 0.0 || shift.y != 0.0) {
                continue;
            }
            out.loops.push(edges_in_loop);
            break;
        }
    }

    Ok(out)
}

/// The periods (natural domain lengths) of the directions in which the face's surface is
/// closed within twice the face tolerance (two of its points each that near a shared place), `None` in the others (WR-491).
fn seam_periods(k: &Kernel, b: &Brep, f: FaceId) -> Result<[Option<f64>; 2]> {
    let surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| null("face without surface"))?;
    let tolerance = fp2::tolerance(b, f)?;
    let dom = surface.natural_uv_domain_with_nurb(k)?;
    let mut periods = [None, None];
    for (slot, (length, direction)) in periods.iter_mut().zip([
        (dom.x_length(), SurfParamType::U),
        (dom.y_length(), SurfParamType::V),
    ]) {
        if length.is_finite()
            && length > 0.0
            && surface
                .is_closed(k, &dom, direction, Some(2.0 * tolerance), false)?
                .0
        {
            *slot = Some(length);
        }
    }
    Ok(periods)
}

/// The further shift that takes a curve starting at `start` (not yet shifted) onto
/// `last_end`, the shifted end of the curve before it, given the `shift` of the curves so
/// far: where the gap is whole periods in a closed direction up to [`SEAM_WRAP_RESIDUAL`]
/// (WR-491), a seam crossing. A gap along a singular side of the surface (a sphere's
/// pole, a cone's apex) is a surface singularity instead, whatever its length: no shift
/// (#1437).
fn seam_wrap(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    last_end: Point3,
    start: Point3,
    shift: Vec3,
    periods: [Option<f64>; 2],
) -> Result<Vec3> {
    let wrap = seam_wrap_of_gap(start + shift - last_end, periods);
    if (wrap.x == 0.0 && wrap.y == 0.0) || gap_is_singular(k, b, f, last_end - shift, start)? {
        return Ok(Vec3::new(0.0, 0.0, 0.0));
    }
    Ok(wrap)
}

/// Whether the UV line from `end` to `start` maps to one point on face `f`'s surface
/// within twice the face tolerance (the closedness test of [`seam_periods`]): sampled at
/// its quarter points, as on a sphere's pole or a cone's apex. Across a seam the line runs
/// round the whole surface instead (#1437, WR-491).
fn gap_is_singular(k: &Kernel, b: &Brep, f: FaceId, end: Point3, start: Point3) -> Result<bool> {
    let surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| null("face without surface"))?;
    let tolerance = 2.0 * fp2::tolerance(b, f)?;
    let at = |t: f64| {
        let p = end + (start - end) * t;
        surface.evaluate_point(k, Point2::new(p.x, p.y))
    };
    let anchor = at(0.0)?;
    for t in [0.25, 0.5, 0.75, 1.0] {
        if (at(t)? - anchor).length() > tolerance {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `curve` (2D) moved by `shift` in the parameter plane (WR-491).
fn shift_curve(k: &Kernel, curve: &mut Curve, shift: Vec3) -> Result<()> {
    if shift.x == 0.0 && shift.y == 0.0 {
        return Ok(());
    }
    let x = Vec3::new(1.0, 0.0, 0.0);
    let y = Vec3::new(0.0, 1.0, 0.0);
    curve.transform(
        k,
        &Axis2Placement::new(Point3::new(shift.x, shift.y, 0.0), x, y),
        None,
    )?;
    curve.convert_to_2d(k)
}

/// `SmLine::CreateLineSegment(ctx, 2, start, end, pLine)`.
fn gap_line(start: Point3, end: Point3) -> Result<Curve> {
    Line::create_line_segment(2, start, end, None)
        .map(Curve::from)
        .map_err(|_| null("CreateLineSegment failed (upstream adds an uninitialised curve)"))
}

/// `SM_CAST_PTR(SmBSplineCurve, pEdge->GetCurve())`, `NER` on null.
fn edge_bspline_curve(b: &Brep, e: EdgeId) -> Result<&Curve> {
    match b.edge(e)?.curve.as_ref() {
        Some(c) if c.is_kind_of(BSPLINE_CURVE_TYPE) => Ok(c),
        Some(_) => Err(SolidError::topology(
            OP,
            TopologyFailure::CurveNotBSpline {
                entity: Some(EntityRef::Edge(e)),
            },
        )),
        None => Err(SolidError::topology(OP, TopologyFailure::EdgeWithoutCurve)),
    }
}

/// A copy of edge `e`'s B-spline curve trimmed to the edge interval.
fn trimmed_edge_curve(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Curve> {
    let orig = edge_bspline_curve(b, e)?;
    let mut bsc = orig.copy(k)?;
    let mut edge_ivl = b.edge(e)?.interval;
    bsc.trim(k, &mut edge_ivl, TrimMode::Notify)?;
    Ok(bsc)
}

// ---- rectangular trim ---------------------------------------------------------------------

/// The outputs of [`find_if_rectangular_trim`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RectangularTrim {
    /// `rUVDomain`: the rectangle of the four iso UV trim curves (clamped to the natural
    /// domain); the "inside out" [`Extent2d::new`] when not rectangular.
    pub uv_domain: Extent2d,
    /// `rbRectangularTrim`: one outer loop of four iso UV trim curves.
    pub rectangular: bool,
    /// `rbNaturalTrim`: that rectangle is the surface's natural domain.
    pub natural: bool,
}

impl RectangularTrim {
    /// Not rectangular: the "inside out" domain, neither flag.
    pub const NONE: Self = Self {
        uv_domain: Extent2d::new(),
        rectangular: false,
        natural: false,
    };
}

/// `FindIfRectangularTrim`: whether the face is bounded by one loop of four iso UV
/// trim curves (after filling pole gaps), and that rectangle.
///
/// # Errors
///
/// `SM_ERR` when the trim boundary cannot be made (its error is not passed on);
/// [`SolidError::InvalidInput`] for a face without surface; those of
/// [`fp2::loops`], [`lu1::loop_edges`] and the bounding boxes;
/// [`SolidError::Unported`] from [`create_oriented_trim_boundary`].
pub fn find_if_rectangular_trim(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<RectangularTrim> {
    // naturally trimmed faces may only have 1 loop
    let face_loops = fp2::loops(b, f, false, None)?;
    let [l] = face_loops.as_slice() else {
        return Ok(RectangularTrim::NONE);
    };

    // naturally trimmed face outer loops with no poles have 4 edges, with poles 3 or 2.
    let n_edges = lu1::loop_edges(b, *l)?.len();
    if !(2..=4).contains(&n_edges) {
        return Ok(RectangularTrim::NONE);
    }

    trim_boundary_rectangle(k, b, f, key_of)
}

/// (Not upstream) [`find_if_rectangular_trim`] without its count of the loop's edges: the
/// face's trim boundary alone decides, one loop that is four iso UV curves once its gaps
/// at the surface's singularities are filled ([`create_oriented_trim_boundary`]), and
/// whether their rectangle is the surface's natural domain. The count, which expects a
/// pole to be an edge, refuses a face whose pole is a point: the face
/// `CreateFaceFromSurface` makes on a sphere's whole box has one edge, its seam used twice
/// (the degenerate pole sides are dropped), and its boundary is the natural rectangle.
///
/// # Errors
///
/// As [`find_if_rectangular_trim`].
pub fn trim_boundary_rectangle(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<RectangularTrim> {
    // init return value
    let mut out = RectangularTrim::NONE;

    // naturally trimmed faces may only have 1 loop
    if fp2::loops(b, f, false, None)?.len() != 1 {
        return Ok(out);
    }

    let boundary = match create_oriented_trim_boundary(k, b, f, true, true, None, key_of) {
        Ok(r) => r,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(e) => {
            return Err(Failure::new(OP, TopologyFailure::TrimBoundaryNotBuilt)
                .caused_by(e)
                .into_error());
        }
    };

    // No work - more than 1 loop or more than 4 edges.
    if boundary.loops.len() != 1 || boundary.curves.len() != 4 {
        return Ok(out);
    }

    // for every UVTrimCurve - building a union of each UVTrimCurve's bounding box
    let mut uv_bbox = crate::geom::extent3d::Extent3d::new();
    for (ii, crv) in boundary.curves.iter().enumerate() {
        let crv_bbox = uv_curve_box(k, crv)?;
        uv_bbox = if ii == 0 {
            crv_bbox
        } else {
            uv_bbox.union(&crv_bbox)
        };

        // When any edge is not an iso-parameter line - quit.
        let size = crv_bbox.size();
        if size.x > EFF_ZERO && size.y > EFF_ZERO {
            return Ok(out);
        }
    }

    let min = Point2::new(uv_bbox.min().x, uv_bbox.min().y);
    let max = Point2::new(uv_bbox.max().x, uv_bbox.max().y);
    let nat_domain = surface_deref(b, f)?.natural_uv_domain_with_nurb(k)?;

    // set output (SetMinMax's status ignored)
    let _ = out
        .uv_domain
        .set_min_max(nat_domain.clamp_point(min), nat_domain.clamp_point(max));
    out.rectangular = true;
    out.natural = out.uv_domain.max_boundary_dist(&nat_domain) < EFF_ZERO_PARAM;
    Ok(out)
}

/// (Not upstream) Turns face `f` over: [`swap_uv`] (`SmFace::SwapUV`), which swaps the
/// surface's `u` and `v` (its natural normal the other way), mirrors the UV trims and makes
/// the other face use and loop uses primary with the orientations to match, so the face's
/// side is the other one and a valid face stays valid (its upward use the Same one, its loops
/// counter-clockwise about the new normal). The surface is swapped exactly, for every kind
/// [`swap_uv`] takes; the trims are mirrored about `u = v`. Turning a face over twice gives its
/// uses, loops and surface back.
///
/// Only a face both of whose uses lie in one shell (a face of a sheet) is turned: a face
/// between two shells has the side its material gives it.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face whose uses lie in two shells, or without face use
/// or mate; those of [`swap_uv`].
pub fn turn_over(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<()> {
    let top = fp2::upward_faceuse(b, f)?.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the face has no upward face use; the kernel makes a face \
                    together with its two face uses and never takes one away while \
                    the face lives",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let bot = eu1::faceuse_mate(b, top)?.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the face's upward face use has no mate; the kernel makes a \
                    face's two face uses as a mated pair",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    if b.faceuse(top)?.shell != b.faceuse(bot)?.shell {
        return Err(SolidError::invalid_input(
            OP,
            "turning over a face between two shells, whose side its material gives",
        ));
    }
    swap_uv(k, b, f)
}

/// `SetSurface`: gives the face `surface` (owned by the face, `this`) and its natural
/// domain (`GetNaturalUVDomain`, which makes a lazy analytic's missing NURB). The
/// previous surface is dropped with `delete_current`, else returned.
/// The `SM_NO_CHANGE_GEOMETRY` notification runs with the empty notification
/// environment of a B-rep face and null data (see [`set_surface_notified`] for a
/// caller's environment and the surfaces' identities).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the `SM_NO_CHANGE_GEOMETRY`
/// notification ([`fp3::notify`]); [`SolidError::Unported`] from making the NURB.
pub fn set_surface(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    this: ObjectRef,
    surface: Surface,
    delete_current: bool,
) -> Result<Option<Surface>> {
    // inform the public
    face_notify_change_geometry(b, f)?;
    store_surface(k, b, f, this, surface, delete_current)
}

/// The face's surface replaced by `surface`, which is the face's surface at the same
/// parameters over the face's box and only reaches further (a continuation keeping its
/// parameters with a source bound of 0, `Surface::extended_sides_keeping_parameters`), with no
/// notification: nothing the face's loops, edge uses and vertex uses keep about the surface
/// (their UV trim curves, gaps and tolerances) changes, so nothing is dropped. The face's
/// domain stays the box it had: the face covers what it covered, and a face marked
/// rectangularly trimmed (its domain read as its bounds) stays true. Not upstream.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::Unported`] from making the NURB.
pub fn set_surface_continued(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    this: ObjectRef,
    surface: Surface,
) -> Result<()> {
    let domain = b.face(f)?.uv_domain;
    store_surface(k, b, f, this, surface, true)?;
    b.face_mut(f)?.uv_domain = domain;
    Ok(())
}

/// `SmFaceuse::PostInsert(lu)`: appends `lu` to `fu`'s loop uses.
fn faceuse_post_insert(b: &mut Brep, fu: FaceuseId, lu: LoopuseId) -> Result<()> {
    b.loopuse(lu)?;
    b.faceuse_mut(fu)?.loopuses.push(lu);
    b.loopuse_mut(lu)?.faceuse = Some(fu);
    Ok(())
}

/// `SmFaceuse::Remove(lu)`: unlinks `lu` from `fu`'s loop uses (`SM_ERR` when it is
/// not there).
fn faceuse_remove(b: &mut Brep, fu: FaceuseId, lu: LoopuseId) -> Result<()> {
    // (upstream's check that `lu` names `fu` as its face use cannot fail here: both callers
    // read `fu` from `lu` in the statement before)
    let list = &mut b.faceuse_mut(fu)?.loopuses;
    let Some(at) = list.iter().position(|&x| x == lu) else {
        return Err(Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the loop use names this face use as its owner but is not in \
                    the face use's list of loop uses; the kernel sets a loop use's \
                    owner and its list entry together",
            },
        )
        .into_error());
    };
    list.remove(at);
    b.loopuse_mut(lu)?.faceuse = None;
    Ok(())
}

/// `InsertLoop`: appends the loop's two loop uses to the face's two face uses (so an
/// outer loop can only be inserted into a face without loops).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without both loop uses or a face without
/// both face uses (upstream dereferences null); [`SolidError::Unported`]
/// (`SmFace::Notify`).
pub fn insert_loop(b: &mut Brep, f: FaceId, l: LoopId) -> Result<()> {
    face_notify(b, f, NotifyOperation::PreEdit)?;
    let (lu_1, lu_2) = lu1::loop_loopuses(b, l)?;
    let lu_2 = lu_2.ok_or_else(|| null("loop without second loop use"))?;
    let (fu_1, fu_2) = fp2::faceuses(b, f)?;
    let fu_1 = fu_1.ok_or_else(|| null("face without face use"))?;
    let fu_2 = fu_2.ok_or_else(|| null("face use without mate"))?;
    faceuse_post_insert(b, fu_1, lu_1)?;
    faceuse_post_insert(b, fu_2, lu_2)?;
    // (not upstream, #12063) the notice goes to the inserted loop's uses only
    lu1::face_notify_edit_loops(b, f, NotifyOperation::PostEdit, &[l])?;
    Ok(())
}

/// `RemoveLoop`: unlinks the loop's two loop uses from their face uses; nothing is
/// deleted.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a loop use without face use (`NER`); `SM_ERR` from the
/// list removal; [`SolidError::InvalidInput`] for a loop without both loop uses;
/// [`SolidError::Unported`] (`SmFace::Notify`).
pub fn remove_loop(b: &mut Brep, f: FaceId, l: LoopId) -> Result<()> {
    face_notify(b, f, NotifyOperation::PreEdit)?;
    let (lu_1, lu_2) = lu1::loop_loopuses(b, l)?;
    let lu_2 = lu_2.ok_or_else(|| null("loop without second loop use"))?;
    let fu_1 = lu1::faceuse(b, lu_1)?.ok_or_else(|| {
        // a loop taken off its face has loop uses on no face use: the caller's loop
        Failure::new(OP, TopologyFailure::LoopNotOnFace)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })?;
    let fu_2 = lu1::faceuse(b, lu_2)?.ok_or_else(|| {
        // as above, for the loop's other loop use
        Failure::new(OP, TopologyFailure::LoopNotOnFace)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })?;
    faceuse_remove(b, fu_1, lu_1)?;
    faceuse_remove(b, fu_2, lu_2)?;
    // (not upstream, #12063) the notice goes to the removed loop's uses on the face: none
    lu1::face_notify_edit_loops(b, f, NotifyOperation::PostEdit, &[l])?;
    Ok(())
}

/// Remove UV trims with the actual face notification records, attributes and context.
/// Geometry notifications inside lower trim ports retain their existing behavior.
///
/// # Errors
/// Those of [`remove_uv_trim_curves`] and the real face notification.
pub fn remove_uv_trim_curves_with_notifications(
    b: &mut Brep,
    f: FaceId,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<()> {
    remove_uv_trim_curves_notifying(b, f, &mut |b, op| {
        let this = (env.key_of)(EntityRef::Face(f));
        fp3::notify(b, f, env, None, op, [Some(this), None, None])
    })
}

/// `SwapUV`: transposes the face's UV domain, mirrors every UV trim curve about the
/// `u = v` line, swaps the surface's `u` and `v` and makes the other face use and loop
/// uses primary (reversing the face). The mirrors are made before anything changes, so a
/// failing mirror leaves the face unchanged.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face without B-rep, surface or face use, a loop use
/// without loop or mate, an edge use without mate; those of the mirror and surface
/// swap and of the edit notifications.
pub fn swap_uv(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<()> {
    swap_uv_notifying(k, b, f, &mut Unnotified)
}

/// [`swap_uv`] with its `SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT` (`this`,
/// `SM_NO_GET_BREP(this)`, `NULL`) sent through the caller's notification environment
/// (`env.key_of` names the face; `SM_NO_GET_BREP` is a null pointer upstream, so no
/// B-rep; the context's callbacks see them, as upstream's B-rep context's do), and so
/// are the surface's own (`SetCanonical`'s, `Surface::swap_uv_notifying`): `this` and
/// data 1 the edited surface under its identity from `env.context` (the face's
/// surface reported owned by the face first, the `GetOwner()` a callback reads),
/// data 2 `SM_NO_GET_OWNER` (null). Without context, a surface that has an identity
/// notifies its attributes only; one without has nothing to notify.
///
/// # Errors
///
/// Those of [`swap_uv`] and of the identity issue (an exhausted domain).
pub fn swap_uv_with_notifications(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<()> {
    let face = (env.key_of)(EntityRef::Face(f));
    // the face owns its surface (the link a callback's owner walk reads)
    if let Some(ctx) = env.context.as_deref_mut() {
        if let Some(s) = b.face_mut(f)?.surface.as_mut() {
            let key = ctx.geometry_key(s.notify_identity_slot())?;
            crate::geom::object::report_owner_link(Some(ctx), key, Some(face));
        }
    }
    swap_uv_notifying(k, b, f, &mut EnvNotified { env, face })
}

/// Where [`swap_uv_notifying`] sends the face's and the surface's edit notifications.
trait SwapUvNotify {
    /// The face's `Notify(op, this, SM_NO_GET_BREP(this), NULL)`.
    fn face(&mut self, b: &mut Brep, f: FaceId, op: NotifyOperation) -> Result<()>;
    /// An edited surface's `SmAObject::Notify` ([`Surface::swap_uv_notifying`]).
    fn surface(
        &mut self,
        slot: &mut IdentitySlot,
        type_code: i64,
        op: NotifyOperation,
    ) -> Result<()>;
}

/// [`swap_uv`]'s notifications: the face's under the empty environment
/// ([`face_notify`]), the surface's to nobody (no context or attribute store).
pub struct Unnotified;

impl SwapUvNotify for Unnotified {
    fn face(&mut self, b: &mut Brep, f: FaceId, op: NotifyOperation) -> Result<()> {
        face_notify(b, f, op)
    }

    fn surface(&mut self, _: &mut IdentitySlot, _: i64, _: NotifyOperation) -> Result<()> {
        Ok(())
    }
}

/// [`swap_uv_with_notifications`]' notifications, through `env`.
pub struct EnvNotified<'e, 'a> {
    env: &'e mut crate::topology::edge::NotifyEnv<'a>,
    face: ObjectRef,
}

impl SwapUvNotify for EnvNotified<'_, '_> {
    fn face(&mut self, b: &mut Brep, f: FaceId, op: NotifyOperation) -> Result<()> {
        // SM_NO_GET_BREP(this) is a null pointer upstream (SmTypes.h)
        fp3::notify(b, f, self.env, None, op, [Some(self.face), None, None])
    }

    fn surface(
        &mut self,
        slot: &mut IdentitySlot,
        type_code: i64,
        op: NotifyOperation,
    ) -> Result<()> {
        let env = &mut *self.env;
        let key = match env.context.as_deref_mut() {
            Some(ctx) => ctx.geometry_key(slot)?,
            None => match slot.value() {
                Some(v) => ObjectKey(v),
                None => return Ok(()),
            },
        };
        let this = ObjectRef { type_code, key };
        // SM_NO_GET_OWNER(this) is a null pointer upstream (SmTypes.h)
        crate::geom::a_object::notify(
            env.attributes,
            env.context.as_deref_mut(),
            op,
            this,
            Some(this),
            None,
            None,
        )
    }
}

/// [`swap_uv`]'s body, `notify` sending the face's and the surface's edit
/// notifications.
fn swap_uv_notifying(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    notify: &mut dyn SwapUvNotify,
) -> Result<()> {
    // GetBrep()->GetContext()
    if !has_brep(b, f)? {
        return Err(null(
            "SwapUV: face without B-rep (upstream dereferences null)",
        ));
    }
    surface_deref(b, f)?;

    // Mirror the UV trims and swap the surface (the steps that can fail) before changing
    // the face, so that a failure leaves the face unchanged.

    // (WR-729: upstream mirrors each trim about the plane through the origin with x axis
    // (1, 1, 0) unitised; the mirror about u = v is the swap of each control point's u
    // and v, made here exactly, where the rounded mirror matrix moves every coordinate by
    // an ulp and a trim's end on a domain bound past it)
    let transpose = BSplineCurve::create_transposed_curve;

    let upward = upward_loopuses(b, f)?;

    let mut to_set: Vec<(EdgeuseId, Curve)> = Vec::new();
    for &lu in &upward {
        // for every Edgeuse mated pair - mirror the UVTrimCurve
        for eu in eu1::loopuse_edgeuses(b, lu)? {
            if let Some(uv) = eu1::uv_trim_curve(b, eu)?.0 {
                // (upstream dereferences the mate only for an edge use with a curve)
                let eu_mate = eu1::mate(b, eu)?.ok_or_else(|| null("edge use without mate"))?;
                let mirrored = match uv.kind() {
                    CurveKind::BSpline(c) => transpose(c)?,
                    // (MakeNurb's status is ignored upstream: mirror the base as it is)
                    CurveKind::Line(c) => match c.base_with_nurb() {
                        Ok(base) => transpose(&base)?,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => transpose(c.base())?,
                    },
                    // the conics: MakeNurb (their override) when missing, then the
                    // SmBSplineCurve mirror of that NURB (statuses ignored as upstream)
                    CurveKind::Ellipse(c) => {
                        let mut c = c.clone();
                        if c.base().gw_nurb().is_none() {
                            ignore_status(c.make_nurb(k))?;
                        }
                        transpose(c.base())?
                    }
                    CurveKind::Parabola(c) => {
                        let mut c = c.clone();
                        if c.base().gw_nurb().is_none() {
                            ignore_status(c.make_nurb(None))?;
                        }
                        transpose(c.base())?
                    }
                    CurveKind::Hyperbola(c) => {
                        let mut c = c.clone();
                        if c.base().gw_nurb().is_none() {
                            ignore_status(c.make_nurb(None))?;
                        }
                        transpose(c.base())?
                    }
                    // A UV trim curve is an SmBSplineCurve*: upstream's only subclasses are
                    // SmLine, SmEllipse, SmHyperbola and SmParabola (the arms above);
                    // SmHermiteCurve, SmIsoCurve, SmOffsetCurve, SmProjectedCurve,
                    // SmCompositeCurve, SmConic, SmCrvOnSurf and SmCrvInVolume derive from
                    // SmCurve and cannot be one.
                    _ => return Err(null("UV trim curve is not a B-spline curve")),
                };
                to_set.push((eu_mate, Curve::from(mirrored)));
            }
        }
    }

    // prepare to Edit
    notify.face(b, f, NotifyOperation::PreEdit)?;

    // swap theSurface UV orientation
    b.face_mut(f)?
        .surface
        .as_mut()
        .ok_or_else(|| null("face without surface"))?
        .swap_uv_notifying(k, &mut |slot, type_code, op| {
            notify.surface(slot, type_code, op)
        })?;

    // Transpose the Face->UVDomain
    let d = fp2::uv_domain(b, f)?;
    let transpose = Extent2d::from_points(
        Point2::new(d.min().y, d.min().x),
        Point2::new(d.max().y, d.max().x),
    );
    fp2::set_uv_domain(b, f, &transpose)?;

    // Swap primary and secondary loopuses
    for &lu in &upward {
        let l = lu1::loop_(b, lu)?.ok_or_else(|| null("loop use without loop"))?;
        let mate = lu1::other_loopuse(b, lu)?;
        b.loop_mut(l)?.loopuse = mate;
    }

    for (eu, c) in to_set {
        // status ignored upstream
        ignore_status(eu1::set_uv_trim_curve(
            b,
            eu,
            eu1::UvTrimCurveArg::New(Box::new(c)),
            0.0,
            true,
            None,
        ))?;
    }

    // Swap the Face->Faceuses swapping the upper and lower faceuses with one another
    let fu = fp2::upward_faceuse(b, f)?.ok_or_else(|| null("face without face use"))?;
    b.faceuse_mut(fu)?.orientation = OrientType::Opposite;
    let fu_mate = eu1::faceuse_mate(b, fu)?.ok_or_else(|| null("face use without mate"))?;
    b.faceuse_mut(fu_mate)?.orientation = OrientType::Same;
    b.face_mut(f)?.faceuse = Some(fu_mate);

    notify.face(b, f, NotifyOperation::PostEdit)?;
    Ok(())
}

// ---- shrink -------------------------------------------------------------------------------

/// `ShrinkGeometry`: shrinks the face's UV domain to its UV trim curves (snapping to the
/// surface domain within a thousandth of the new domain's diagonal), trims the surface
/// to it, removes the UV trim curves and trims each edge curve owned by an edge to that
/// edge's interval. Nothing is done for a face without surface or whose surface has no
/// owner. `key_of` names the edges and edge uses a curve's owner chain may pass.
///
/// # Errors
///
/// Those of [`calculate_uv_domain_from_uv_trim_curves`] and [`Curve::edge`];
/// [`SolidError::Unported`] (`GetEdges`, `SmFace::Notify`).
pub fn shrink_geometry(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<()> {
    shrink_geometry_with(k, b, f, key_of, TrimOptions::default())
}

/// [`shrink_geometry`] with the [`TrimOptions`] of its surface trim (not upstream,
/// tangency-labs/solidcore#472). The fillet executive's shrink of the new fillet faces
/// passes [`TrimOptions::snap_roundoff_to_knots`], so that a face domain one rounding
/// error inside a knot does not leave a sliver span on a round. The default options
/// are upstream's `ShrinkGeometry`.
///
/// # Errors
///
/// Those of [`shrink_geometry`].
pub fn shrink_geometry_with(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
    trim: TrimOptions,
) -> Result<()> {
    shrink_geometry_notifying(k, b, f, key_of, trim, &mut |b, op| face_notify(b, f, op))
}

/// Shrink with default native trim options and the caller's actual face notifications.
/// The lower surface/curve ports keep their existing geometry notification behavior.
///
/// # Errors
/// Those of [`shrink_geometry`] and the real face notification.
pub fn shrink_geometry_with_notifications(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<()> {
    let key_of = env.key_of;
    shrink_geometry_notifying(k, b, f, key_of, TrimOptions::default(), &mut |b, op| {
        let this = (env.key_of)(EntityRef::Face(f));
        fp3::notify(b, f, env, None, op, [Some(this), None, None])
    })
}

fn shrink_geometry_notifying(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
    trim: TrimOptions,
    notify: &mut impl FnMut(&mut Brep, NotifyOperation) -> Result<()>,
) -> Result<()> {
    // no work - don't work on faces when in an intermediate state
    match fp2::surface(b, f)? {
        Some(s) if s.owner().is_some() => {}
        _ => return Ok(()),
    }

    // compute face domain from boundary curves
    let face_domain = calculate_uv_domain_from_uv_trim_curves(k, b, f, true, false, false)?.domain;
    let tol = face_domain.size().length() / 1000.0;

    // get surface's current natural UVDomain
    let surf_domain = surface_deref(b, f)?.natural_uv_domain_with_nurb(k)?;

    // If the face domain is dTol close within surface domain, choose the surface domain
    let mut min = face_domain.min();
    let mut max = face_domain.max();
    if min.x - surf_domain.min().x < tol {
        min.x = surf_domain.min().x;
    }
    if min.y - surf_domain.min().y < tol {
        min.y = surf_domain.min().y;
    }
    if surf_domain.max().x - max.x < tol {
        max.x = surf_domain.max().x;
    }
    if surf_domain.max().y - max.y < tol {
        max.y = surf_domain.max().y;
    }

    // Not upstream (WR-702, the fork's tangency-labs/smlib@d80ea93): a bound within
    // rounding of one of the surface's knots is that knot. A computed end parameter (a
    // trim curve's end control point, from knot insertion and evaluation on the surface's
    // parameters) lands a few roundings of those parameters either side of the knot it
    // stands for, and TrimWithDomain would space a bound just past a knot off it by its
    // snapping tolerance and keep a sliver span past the knot. The rounding is of the
    // parameters' magnitude, the knot vector's largest |knot|, not the knot's own (a knot
    // at 0 has none); 64 ulp of it is far above a few roundings and far below any span a
    // surface means (a span that short is the sliver).
    let surface = fp2::surface(b, f)?.ok_or_else(|| null("face without surface"))?;
    if surface.is_kind_of(B_SPLINE_SURFACE_TYPE)? {
        for dir in [SurfParamType::U, SurfParamType::V] {
            let (knots, _) = surface.knots_with_nurb(k, dir, None)?;
            let (lo, hi) = if dir == SurfParamType::U {
                (&mut min.x, &mut max.x)
            } else {
                (&mut min.y, &mut max.y)
            };
            let scale = knots.iter().fold(0.0_f64, |m, k| m.max(k.abs()));
            let round = 64.0 * f64::EPSILON * scale;
            for &knot in &knots {
                if (*lo - knot).abs() <= round {
                    *lo = knot;
                }
                if (*hi - knot).abs() <= round {
                    *hi = knot;
                }
            }
        }
    }

    // Not upstream (solidcraft#32125): keep a valid support across a thin face, as
    // in the B-rep's shrink. Its bounds can then extend beyond the rectangular trim.
    let kept_bounds = brep_p4::keep_shrink_bounds(k, surface, &surf_domain, &mut min, &mut max)?;

    // set the (revised) face domain
    let mut new_domain = Extent2d::from_points(min, max);
    fp2::set_uv_domain(b, f, &new_domain)?;

    // Not upstream (WR-700, the fork's tangency-labs/smlib@6f811b8): whether the trim
    // keeps the surface's parameterization, by its kind's construction
    // (`TrimKeepsParameterization`), asked before it is trimmed
    let same_map = match fp2::surface(b, f)? {
        Some(s) => s.trim_keeps_parameterization(k, &new_domain)?,
        None => false,
    };

    // Trim the surface (status ignored upstream, passed on by the fork)
    if let Some(s) = b.face_mut(f)?.surface.as_mut() {
        s.trim_with_domain_with(k, &mut new_domain, trim)?;
    }

    // remove all associated UVTrimCurves (status ignored upstream; passed on as the fork,
    // tangency-labs/smlib 6997962, which keeps the curve trims below ignored); not
    // where the trim kept the surface's parameterization (WR-700): they lie on it as
    // they did and are kept
    if !same_map {
        remove_uv_trim_curves_notifying(b, f, notify)?;
    } else if kept_bounds {
        notify(b, NotifyOperation::PreEdit)?;
    }

    // Now Trim all Curves to the face edges
    for e in face_edges(b, f)? {
        let Some(curve) = b.edge(e)?.curve.as_ref() else {
            return Err(null("edge without curve"));
        };
        let owner_of = |o: ObjectRef| -> Option<ObjectRef> {
            b.edgeuses()
                .ids()
                .find(|&eu| key_of(EntityRef::Edgeuse(eu)) == o)
                .and_then(|eu| b.edgeuse(eu).ok()?.edge)
                .map(|e| key_of(EntityRef::Edge(e)))
        };

        // skip curves without owners
        let Some(owner) = curve.edge(owner_of)? else {
            continue;
        };
        let Some(owner_edge) = b
            .edges()
            .ids()
            .find(|&x| key_of(EntityRef::Edge(x)) == owner)
        else {
            continue;
        };
        let mut ivl = b.edge(owner_edge)?.interval;

        // trim the curve to the used interval - status ignored
        if let Some(c) = b.edge_mut(e)?.curve.as_mut() {
            ignore_status(c.trim(k, &mut ivl, TrimMode::Notify))?;
        }
    }
    Ok(())
}

// ---- seams --------------------------------------------------------------------------------

/// Faces, edges and vertices a seam fix made (`pOptNewFaces`, `pOptNewSeamEdges`,
/// `pOptSeamVertices`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SeamSplit {
    /// New faces (not including the input face).
    pub faces: Vec<FaceId>,
    /// New seam edges.
    pub edges: Vec<EdgeId>,
    /// New vertices on the seam.
    pub vertices: Vec<VertexId>,
}

/// The flags of [`move_seam`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MoveSeamOptions {
    /// `bOkToMoveToCenter`: the seam may move into the face (to avoid sliver faces) when
    /// it cannot move out of it.
    pub ok_to_move_to_center: bool,
    /// `bOkToSplit`: the face may be split at the seam when it cannot move out of it.
    pub ok_to_split: bool,
}

/// The outputs of [`move_seam`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct MoveSeamResult {
    /// `eMoveSeamResult_U`.
    pub u: FixSeamPlanType,
    /// `eMoveSeamResult_V`.
    pub v: FixSeamPlanType,
    /// What the split made (with `ok_to_split`).
    pub split: SeamSplit,
}

/// Whether a seam direction value names `dir` (`== dir || == SM_SP_BOTH`).
pub fn names(p: SurfParamType, dir: SurfParamType) -> bool {
    p == dir || p == SurfParamType::Both
}

/// Whether a classification has a seam problem in the face (`size < 1` or a single
/// interval whose middle is not on the face means no problem).
pub fn class_is_quiet<O: LoopObject + 'static>(c: &CurveClassification<O>) -> bool {
    match c.intervals() {
        [] => true,
        [one] => one.mid.point_class() != PointClassType::Face,
        _ => false,
    }
}

/// The UV drop of curve point `param` of `curve` on `surface`
/// (`EvaluateGeometric` then `DropPoint` and `DropVectors`; statuses ignored upstream,
/// passed on as the fork, tangency-labs/smlib 6997962).
pub fn sample_uv(
    k: &Kernel,
    curve: &Curve,
    surface: &Surface,
    uv_domain: &Extent2d,
    param: f64,
    pv: &mut [Vec3; 2],
) -> Result<Point2> {
    let v = evaluate_geometric(k, curve, param, 1, true)?;
    if let [p, d, ..] = v.as_slice() {
        *pv = [*p, *d];
    }
    let uv = surface
        .drop_point::<NoObject>(k, pv[0], uv_domain, &DropPointOptions::default())?
        .result_uv;
    // DropVectors of the tangent (its output is never read)
    drop_vectors_at(k, surface, uv, Side::Left, Side::Left, &pv[1..])?;
    Ok(uv)
}

/// The UV point of vertex use `vu`: its cached vertex/face gap's face UV, else
/// `ComputeUVPoint(.., FALSE)` (status ignored upstream, passed on as the fork).
pub fn vertexuse_uv(k: &Kernel, b: &mut Brep, vu: VertexuseId) -> Result<Point2> {
    if let Some(Some(gap)) = ignored(vu1::vertex_face_gap(k, b, vu, false))? {
        return Ok(gap.face_uv);
    }
    vu1::compute_uv_point(k, b, vu, false)
}

/// Whether `surface` closes on itself in `dir` within `tol` as a seam join needs
/// ([`BSplineSurface::closes_within`] on its control net); `false` for a surface without
/// one.
///
/// [`BSplineSurface::closes_within`]: crate::nurbs::b_spline_surface::BSplineSurface::closes_within
pub fn net_closes(k: &Kernel, surface: &Surface, dir: SurfParamType, tol: f64) -> Result<bool> {
    let net = match surface.kind_with_nurb(k)? {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::ProceduralBlend(pb) => Some(pb.net()),
        SurfaceKind::BallPatch(bp) => Some(bp.net()),
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::Cone(c) => Some(c.rev().base()),
        SurfaceKind::Sphere(s) => Some(s.base().base()),
        SurfaceKind::Torus(t) => Some(t.base().base()),
        SurfaceKind::SurfOfRevolution(r) => Some(r.base()),
        SurfaceKind::SurfOfExtrusion(e) => Some(e.base()),
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => None,
    };
    match net {
        Some(net) => net.closes_within(dir, tol),
        None => Ok(false),
    }
}

/// `smos_Min(a, b)`: `a < b ? a : b` (unlike `f64::min`, a NaN `a` gives `b` and a
/// NaN `b` gives `b`).
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// Whether the periodic extent of direction `ii` covers the whole period.
pub fn periodic_full(u: &PeriodicExtent1d, v: &PeriodicExtent1d, ii: usize) -> bool {
    if ii == 0 {
        u.is_full_period()
    } else {
        v.is_full_period()
    }
}

/// `(min, max)` of two values, the first when they are equal.
pub fn order(a: f64, b: f64) -> (f64, f64) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// The bisection steps [`end_trim_on_seam`] takes at most: a bracket of doubles halves to
/// adjacent values in fewer than 2100 steps whatever its width (2^1024 down to 2^-1074).
const SEAM_CROSSING_BISECTIONS: usize = 2100;

/// The rounding of a base period's sides, far below any piece of a trim: a trim within it of
/// the base period is in it.
fn period_rounding(period: f64) -> f64 {
    1e-9 * period
}

/// Cuts away the sliver by which the trim of `eu` on `face` runs across a seam's line at one
/// of its ends, so that the trim ends on the line.
///
/// The seam merge splits an edge where its 3D curve meets the seam, and splits each use's
/// trim at that same parameter. A trim fitted to its edge (to within the edge's tolerance,
/// its parameter not the edge's exactly) meets the seam's line a little before or after
/// that parameter, so one of the two pieces has its end there a sliver across the line, and
/// no whole-period translation puts that piece in the base period. Its trim is then cut where
/// it meets the line, and the rest reparametrised onto the use's interval, as
/// `MakeVertexSplitEdge` does with a trim split parameter apart from the edge's
/// ([`crate::topology::brep::p1::make_vertex_split_uv_trim_curve`]).
///
/// Only a trim with one end across a line and the other end on the line's other side is
/// cut, which is a trim no whole-period translation fits; every other trim is left as it
/// is. The cut is the sliver's, and the trim it leaves is the edge's, by proof, not by
/// samples: the control hull of the part cut away lies on its own side of the line (to the
/// base period's rounding), so the trim meets the line nowhere before the cut; and the trim as
/// cut and reparametrised is proved within the edge's tolerance of the edge at every
/// parameter of the edge's interval (the same-parameter gap enclosed over the whole interval,
/// [`eu3::trim_same_parameter_deviation_bound`]), which covers the reparametrisation's shift
/// along the trim as well as the trim's new end. A cut not proved so is not made, and the
/// translation that follows refuses the trim as before. For B-splines the cut uses the
/// exact NURBS trim rather than the general trimmer's knot snapping: snapping can retain
/// precisely the sliver this repair must remove. The whole-edge proof still gates the cut.
///
/// # Errors
/// Those of the trim, its evaluation, hull, cut, reparametrisation and bound, and of the
/// surface's domain and closure.
pub fn end_trim_on_seam(k: &Kernel, b: &mut Brep, face: FaceId, eu: EdgeuseId) -> Result<()> {
    let Some(e) = eu1::edge(b, eu)? else {
        return Ok(());
    };
    let tolerance = crate::topology::edge::tolerance(b, e)?;
    if !tolerance.is_finite() {
        return Ok(());
    }
    let trim = get_or_create_uv_trim_curve(k, b, eu)?;
    let whole = trim.natural_interval();
    // The cuts the trim's ends call for: whether at its start, and where.
    let mut cuts = Vec::new();
    {
        let surface = surface_deref(b, face)?;
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        for (at, other) in [(whole.min(), whole.max()), (whole.max(), whole.min())] {
            for (dir, range) in [
                (SurfParamType::U, domain.u_interval()),
                (SurfParamType::V, domain.v_interval()),
            ] {
                let period = range.length();
                if !(period.is_finite() && period > 0.0) {
                    continue;
                }
                let round = period_rounding(period);
                let along = |p: Point3| if dir == SurfParamType::U { p.x } else { p.y };
                let end_at = along(trim.evaluate_point(k, at)?);
                // the seam's line nearest the trim's end
                let line = range.min() + ((end_at - range.min()) / period).round() * period;
                let past = end_at - line;
                let rest = along(trim.evaluate_point(k, other)?) - line;
                if !(past.is_finite() && rest.is_finite())
                    || past.abs() <= round
                    || rest.abs() <= round
                    || past.signum() == rest.signum()
                {
                    // the end on the line, the trim on one side of it, or not finite
                    continue;
                }
                if !surface.is_closed(k, &domain, dir, None, false)?.0 {
                    continue;
                }
                // Bisect to the crossing; `far` stays on the rest's side of the line.
                let (mut near, mut far) = (at, other);
                for _ in 0..SEAM_CROSSING_BISECTIONS {
                    let mid = 0.5 * (near + far);
                    if mid == near || mid == far {
                        break;
                    }
                    if (along(trim.evaluate_point(k, mid)?) - line).signum() == rest.signum() {
                        far = mid;
                    } else {
                        near = mid;
                    }
                }
                let cut = Extent1d::from_min_max(at.min(far), at.max(far));
                let Some(hull) = crate::topology::brep::p1::uv_hull_over(&trim, &cut)? else {
                    continue;
                };
                // how far the hull reaches onto the rest's side of the line
                let beyond = hull.iter().fold(f64::NEG_INFINITY, |reach, (p, err)| {
                    reach.max(rest.signum() * (along(*p) - line) + err)
                });
                if beyond > round {
                    continue;
                }
                cuts.push((at == whole.min(), far));
            }
        }
    }
    // Each cut is made only where the trim it leaves is proved on the edge: a cut at the other
    // end of a trim across a line (the rest of it on the line's far side, which the hull test
    // above does not tell from a sliver) leaves a trim far off its edge and is not made.
    let (mut keep_min, mut keep_max) = (whole.min(), whole.max());
    let mut kept = None;
    for (at_start, far) in cuts {
        let (lo, hi) = if at_start {
            (keep_min.max(far), keep_max)
        } else {
            (keep_min, keep_max.min(far))
        };
        if lo.partial_cmp(&hi) != Some(Ordering::Less) {
            continue;
        }
        let mut cut = trim.copy(k)?;
        let mut piece = Extent1d::from_min_max(lo, hi);
        if let CurveKind::BSpline(spline) = cut.kind() {
            let net = crate::nurbs::nurbs_crv::crv_trim(spline.nurb_ref()?, lo, hi)?;
            cut = Curve::from(BSplineCurve::from_nurb(net, 2, false));
        } else {
            cut.trim(k, &mut piece, TrimMode::Notify)?;
        }
        // The proof below covers the edge's interval, which need not have bit-identical
        // endpoints to the imported trim's. Mapping back onto the trim's interval can
        // leave an ulp-sized hole at the edge end and make that proof unavailable.
        cut.edit_parameterization_exactly(k, &b.edge(e)?.interval)?;
        if on_edge_within(k, b, face, eu, &cut, tolerance)? {
            (keep_min, keep_max) = (lo, hi);
            kept = Some(cut);
        }
    }
    let Some(trim) = kept else {
        return Ok(());
    };
    eu1::set_uv_trim_curve(
        b,
        eu,
        eu1::UvTrimCurveArg::New(Box::new(trim)),
        0.0,
        true,
        None,
    )?;
    Ok(())
}

/// Whether `trim`, a UV trim for `eu` on `face` on its edge's parameter, fits a whole-period
/// translation into the base period and, so translated, is proved within `tolerance` of the
/// edge at every parameter of the edge's interval: the same-parameter gap enclosed over the
/// whole interval ([`eu3::trim_same_parameter_deviation_bound`]). The translation leaves the
/// trim's image on the surface as it is; the bound reads the surface's net over the base
/// period. One not enclosed, with no exact data to enclose it from, or NaN, is not.
///
/// # Errors
/// Those of the translation and the bound.
pub fn on_edge_within(
    k: &Kernel,
    b: &Brep,
    face: FaceId,
    eu: EdgeuseId,
    trim: &Curve,
    tolerance: f64,
) -> Result<bool> {
    let Some(shift) = imported_trim_shift(k, b, face, trim)? else {
        return Ok(false);
    };
    let mut moved = trim.copy(k)?;
    if shift != Vec3::ZERO {
        let mut axis = Axis2Placement::default();
        axis.set_canonical(shift, Vec3::X, Vec3::Y)?;
        moved.transform(k, &axis, None)?;
        moved.convert_to_2d(k)?;
    }
    let gap = eu3::trim_same_parameter_deviation_bound(
        k,
        b,
        eu,
        &moved,
        tolerance,
        [tolerance, tolerance],
        Some(crate::query::curve_surface_gap::MAX_PIECES),
    )?;
    Ok(gap.is_some_and(|g| g <= tolerance))
}

/// A shared internal edge can hide a missing seam even with in-domain UV fits. Seam
/// status is derived from the connected sectors, not stored as a bit on an edge.
pub fn imported_internal_seam_needs_replacement(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    e: EdgeId,
) -> Result<bool> {
    let uses = crate::topology::edge::edgeuses(b, e, None, None)?;
    if uses.len() != 4 || !crate::topology::edge::is_manifold(b, e)? {
        return Ok(false);
    }
    for &eu in &uses {
        if eu1::face(b, eu)? != Some(f) {
            return Ok(false);
        }
    }
    for eu in uses {
        let trim = get_or_create_uv_trim_curve(k, b, eu)?;
        if imported_trim_shift(k, b, f, &trim)? != Some(Vec3::ZERO) {
            return Ok(true);
        }
        // The 3D edge may bow away from a trim fitted along the cut. Use the same
        // missing-sector predicate as the vertex-use validity check (Test #5).
        if let Some(vu) = eu1::vertexuse(b, eu)? {
            if crate::topology::vertexuse::is_sector_missing_seam(k, b, vu, true)?.missing {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Seam insertion needs the curve-on-surface representation (including its seam identity).
/// Once connected, store the exact iso curve in a form the record can carry. The iso's
/// parameter is the varying surface coordinate; restore the edge's parameter before the
/// notified replacement, and retain both sides' trims which that replacement invalidates.
pub fn store_imported_seam_curve(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<()> {
    let interval = b.edge(e)?.interval;
    let no_form = || {
        SolidError::topology(
            OP,
            TopologyFailure::CurveNotBSpline {
                entity: Some(EntityRef::Edge(e)),
            },
        )
    };
    let curve = crate::topology::brep::p5::exact_bspline_of_edge(k, b, e, interval, 0.0)?
        .ok_or_else(no_form)?;
    // An exact iso curve may still be an analytic Line or Ellipse with a NURBS
    // base. Store that base explicitly: exporting the analytic kind can omit the
    // form (Line) or convert the edge interval to its analytic parameter.
    let mut curve = Curve::from(
        crate::curve::from_parameters::b_spline_part(k, &curve)?
            .ok_or_else(no_form)?
            .into_owned(),
    );
    curve.edit_parameterization_exactly(k, &interval)?;
    let mut trims = Vec::new();
    for eu in crate::topology::edge::edgeuses(b, e, None, None)? {
        trims.push((eu, get_or_create_uv_trim_curve(k, b, eu)?));
    }
    crate::topology::edge::replace_3d_curve(b, e, Some(curve), env)?;
    for (eu, trim) in trims {
        eu1::set_uv_trim_curve(
            b,
            eu,
            eu1::UvTrimCurveArg::New(Box::new(trim)),
            0.0,
            true,
            None,
        )?;
    }
    Ok(())
}

/// The whole-period translation putting a trim in its surface's base domain, or `None`
/// when it must be split first. This uses the curve's tight box, not sample extrema or the
/// model tolerance. Knots and the edge parameter are unchanged by the translation.
pub fn imported_trim_shift(k: &Kernel, b: &Brep, f: FaceId, trim: &Curve) -> Result<Option<Vec3>> {
    let surface = surface_deref(b, f)?;
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let bounds = trim.calculate_tight_bounding_box(k, &trim.natural_interval())?;
    let mut shift = Vec3::ZERO;
    for (dir, range, low, high, out) in [
        (
            SurfParamType::U,
            domain.u_interval(),
            bounds.min().x,
            bounds.max().x,
            &mut shift.x,
        ),
        (
            SurfParamType::V,
            domain.v_interval(),
            bounds.min().y,
            bounds.max().y,
            &mut shift.y,
        ),
    ] {
        if !surface.is_closed(k, &domain, dir, None, false)?.0 {
            continue;
        }
        let period = range.length();
        if !(period.is_finite() && period > 0.0 && low.is_finite() && high.is_finite()) {
            return Ok(None);
        }
        let round = period_rounding(period);
        // Both endpoints of the base interval belong to it. In particular a seam's high
        // copy must stay high, rather than being wrapped onto its low copy.
        if low >= range.min() - round && high <= range.max() + round {
            continue;
        }
        let by = ((low - range.min()) / period + 1e-9).floor() * period;
        if low - by < range.min() - round || high - by > range.max() + round {
            return Ok(None);
        }
        *out = -by;
    }
    Ok(Some(shift))
}

/// `GetLast()`'s index of a classification of `size` intervals (the callers check
/// `GetSize() > 0` first); an empty one is `SM_ERR_ASSERT_FAILURE`.
pub fn last_index(size: usize) -> Result<usize> {
    size.checked_sub(1).ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the last interval of an empty curve classification is asked \
                    for; the seam merge reads it only after checking that the \
                    classification has intervals",
            },
        )
        .with_status(SM_ERR_ASSERT_FAILURE)
        .into_error()
    })
}

/// The vertex a seam classification's end names (upstream's `GetVertexObject`): the B-rep
/// vertex its handle names, as `MergeIntervals` resolves the classification's handles
/// ([`merge_intervals`]: the B-rep's own objects first, then the caller's `resolve`). The
/// ends `HasSeamProblem` classifies to vertices hold the B-rep's own handles, which the
/// caller's `resolve` need not know.
pub fn seam_vertex<O: LoopObject + 'static>(o: O, resolve: &dyn Fn(O) -> Option<EntityRef>) -> Option<VertexId> {
    match o.as_topology().or_else(|| resolve(o)) {
        Some(EntityRef::Vertex(v)) => Some(v),
        _ => None,
    }
}

// ---- DeleteInnerLoop --------------------------------------------------------------------

/// `DeleteInnerLoop`: removes the inner loop `l` from face `f` and deletes the loop, its
/// two loop uses, their edge uses and vertex uses, the loop's edges, and those of its
/// vertices no vertex use is left on. Notified through the caller's `env`:
/// `SM_NO_PRE_EDIT` of the face and of its B-rep, then `SM_NO_DESTRUCTION` of every
/// deleted object, each followed by `~SmAObject`'s `ClearAttributes` (SMLib's default
/// handlers: a deleted object's dependent attributes go with their last user).
///
/// # Errors
///
/// `SM_ERR` when `l` is the face's outer loop or not one of its loops, or one of its
/// edges is not lamina (another face, or another loop of this face, uses it); nothing
/// has changed then. [`SolidError::InvalidInput`] where upstream dereferences null (a
/// loop without both loop uses, an edge use without edge, vertex use or vertex) and
/// for a caller key in the kernel's reserved range; those of the notifications
/// ([`SolidError::Unported`]).
pub fn delete_inner_loop(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    f: FaceId,
    l: LoopId,
) -> Result<()> {
    brep_p3::with_caller_identities_for(k, b, env, None, 0, |k, b, env| {
        delete_inner_loop_in(k, b, env, f, l)
    })
}

/// [`delete_inner_loop`] for a caller without notification state of its own: through the
/// kernel context's callbacks, with the B-rep's own attributes
/// ([`Brep::add_attribute`]) lent for the edit
/// ([`crate::topology::brep::p3::with_kernel_callbacks`]).
///
/// # Errors
///
/// As [`delete_inner_loop`].
pub fn delete_inner_loop_with_kernel_callbacks(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    l: LoopId,
) -> Result<()> {
    brep_p3::with_kernel_callbacks(k, b, |k, b, env| delete_inner_loop(k, b, env, f, l))
}

/// [`delete_inner_loop`] once the identities are checked and seeded.
fn delete_inner_loop_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    f: FaceId,
    l: LoopId,
) -> Result<()> {
    // Check that this loop is indeed in this Face, and that it's not an outer loop.
    let face_loops = fp2::loops(b, f, false, None)?;

    // Outer loop? (for a face without loops upstream reads past its empty array; the
    // port compares with nothing and the membership test below fails)
    if face_loops.first() == Some(&l) {
        return Err(SolidError::topology(OP, TopologyFailure::LoopIsOuter));
    }

    // One of our loops?
    if !face_loops.contains(&l) {
        return Err(SolidError::topology(OP, TopologyFailure::LoopNotOnFace));
    }

    // Check that there are no other Faces connected to this Loop.
    let loop_edges = lu1::loop_edges(b, l)?
        .into_iter()
        .map(|e| e.ok_or_else(|| null("DeleteInnerLoop: edge use without edge")))
        .collect::<Result<Vec<EdgeId>>>()?;
    for &e in &loop_edges {
        if !crate::topology::edge::is_lamina(b, e)? {
            return Err(SolidError::topology(OP, TopologyFailure::LoopEdgeNotLamina));
        }
    }

    // Notify the face that we are about to start
    let data = face_edit_data(b, env, f)?;
    ignore_status(fp3::notify(b, f, env, None, NotifyOperation::PreEdit, data))?;

    // Must notify brep (owner) as well to delete the cache
    if has_brep(b, f)? {
        let brep = brep_p2::brep_ref(b);
        ignore_status(brep_p2::notify(
            b,
            env,
            None,
            NotifyOperation::PreEdit,
            [Some(brep_p2::NotifyArg::Object(brep)), None, None],
        ))?;
    }

    // Note, Loop's Loopuse's Edgeuses are required in order to retrieve the Loop's
    // Vertices, so get them first.
    let verts = lu1::loop_vertices(b, l)?
        .into_iter()
        .map(|v| v.ok_or_else(|| null("DeleteInnerLoop: vertex use without vertex")))
        .collect::<Result<Vec<VertexId>>>()?;

    // Now remove the ...uses.
    let (lu_1, lu_2) = lu1::loop_loopuses(b, l)?;
    let lu_2 = lu_2.ok_or_else(|| null("DeleteInnerLoop: loop without second loop use"))?;
    let mut eus_to_delete = Vec::new();
    let mut vus_to_delete = Vec::new();
    // For both Loopuses:
    for lu in [lu_1, lu_2] {
        eus_to_delete.extend(lu1::edgeuses(b, lu, None, None)?);
        vus_to_delete.extend(lu1::vertexuses(b, lu, None)?);
    }

    for vu in vus_to_delete {
        let vu = vu.ok_or_else(|| null("DeleteInnerLoop: edge use without vertex use"))?;
        destroy_vertexuse(k, b, env, vu)?; // Also deletes: nothing.
    }

    for eu in eus_to_delete {
        destroy_edgeuse(k, b, env, eu)?; // Also deletes: its uv trim curve.
    }

    // Now Vertices and Edges.
    for v in verts {
        if b.vertex(v)?.vertexuses.is_empty() {
            destroy_vertex(k, b, env, v)?; // Also deletes: nothing.
        }
    }
    for e in loop_edges {
        crate::topology::edge::destroy(k, b, e, env)?; // Also deletes: its curve.
    }

    // Finally, remove the Loop.
    // Removes the Loop and its Loopuses from the Face but deletes nothing.
    remove_loop_notified(b, env, f, l)?;

    for lu in [lu_1, lu_2] {
        destroy_loop_record(k, b, env, EntityRef::Loopuse(lu))?;
    }
    destroy_loop_record(k, b, env, EntityRef::Loop(l))
}

/// The data of the face's edit notifications: the face and `SM_NO_GET_BREP(this)`.
fn face_edit_data(
    b: &Brep,
    env: &crate::topology::edge::NotifyEnv<'_>,
    f: FaceId,
) -> Result<[Option<ObjectRef>; 3]> {
    let brep = if has_brep(b, f)? {
        Some(brep_p2::brep_ref(b))
    } else {
        None
    };
    Ok([Some((env.key_of)(EntityRef::Face(f))), brep, None])
}

/// [`remove_loop`] with the face's notifications through the caller's `env`.
fn remove_loop_notified(
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    f: FaceId,
    l: LoopId,
) -> Result<()> {
    // inform the public
    let data = face_edit_data(b, env, f)?;
    ignore_status(fp3::notify(b, f, env, None, NotifyOperation::PreEdit, data))?;
    let (lu_1, lu_2) = lu1::loop_loopuses(b, l)?;
    let lu_2 = lu_2.ok_or_else(|| null("loop without second loop use"))?;
    let fu_1 = lu1::faceuse(b, lu_1)?.ok_or_else(|| {
        // a loop taken off its face has loop uses on no face use: the caller's loop
        Failure::new(OP, TopologyFailure::LoopNotOnFace)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })?;
    let fu_2 = lu1::faceuse(b, lu_2)?.ok_or_else(|| {
        // as above, for the loop's other loop use
        Failure::new(OP, TopologyFailure::LoopNotOnFace)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })?;
    faceuse_remove(b, fu_1, lu_1)?;
    faceuse_remove(b, fu_2, lu_2)?;
    // (the port-only face loop list)
    b.face_mut(f)?.loops.retain(|&x| x != l);
    let data = face_edit_data(b, env, f)?;
    ignore_status(fp3::notify(
        b,
        f,
        env,
        None,
        NotifyOperation::PostEdit,
        data,
    ))
}

/// `delete pVU`: `~SmVertexuse` notifies `SM_NO_DESTRUCTION` (status ignored), then
/// `~SmTopology` takes it off its vertex's list and `~SmAObject` clears its attributes.
fn destroy_vertexuse(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    vu: VertexuseId,
) -> Result<()> {
    let this = (env.key_of)(EntityRef::Vertexuse(vu));
    crate::topology::edge::with_object_context(k, env, |n| {
        ignore_status(vu1::notify(
            b,
            vu,
            &mut *n.records,
            &mut *n.attributes,
            n.context.as_deref_mut(),
            NotifyOperation::Destruction,
            this,
            [Some(this), None, None],
        ))
    })?;
    if let Some(v) = b.vertexuse(vu)?.vertex {
        b.vertex_mut(v)?.vertexuses.retain(|&x| x != vu);
    }
    b.remove_vertexuse_record(vu)?;
    env.attributes.clear_attributes(this.key)
}

/// `delete pEU`: [`crate::topology::edgeuse::p2::destroy`] (`~SmEdgeuse`'s notification,
/// its UV trim curve, `~SmAObject`); `~SmTopology` takes it off its edge's list.
fn destroy_edgeuse(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    eu: EdgeuseId,
) -> Result<()> {
    let e = eu1::edge(b, eu)?;
    crate::topology::edgeuse::p2::destroy(k, b, eu, env)?;
    if let Some(e) = e {
        b.edge_mut(e)?.edgeuses.retain(|&x| x != eu);
    }
    Ok(())
}

/// `delete pVtx`: `~SmVertex` notifies `SM_NO_DESTRUCTION` (status ignored), then
/// `~SmTopology` takes it off the B-rep's vertex list and `~SmAObject` clears its
/// attributes.
fn destroy_vertex(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    v: VertexId,
) -> Result<()> {
    let this = (env.key_of)(EntityRef::Vertex(v));
    let key_of = env.key_of;
    crate::topology::edge::with_object_context(k, env, |n| {
        ignore_status(vx::notify(
            b,
            v,
            &mut *n.records,
            &mut *n.attributes,
            n.context.as_deref_mut(),
            NotifyOperation::Destruction,
            this,
            [Some(this), None, None],
            &|vu| key_of(EntityRef::Vertexuse(vu)),
        ))
    })?;
    b.remove_vertex_record(v)?;
    env.attributes.clear_attributes(this.key)
}

/// `delete pLU` / `delete pLoopToDelete` once off their face uses: `~SmLoopuse` /
/// `~SmLoop` notify `SM_NO_DESTRUCTION` (`SmTopology::Notify`, status ignored) and
/// `~SmAObject` clears the attributes.
fn destroy_loop_record(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
    entity: EntityRef,
) -> Result<()> {
    let this = (env.key_of)(entity);
    crate::topology::edge::with_object_context(k, env, |n| {
        ignore_status(crate::topology::topology::notify(
            &mut *n.records,
            &mut *n.attributes,
            n.context.as_deref_mut(),
            NotifyOperation::Destruction,
            this,
            Some(this),
            None,
            None,
        ))
    })?;
    match entity {
        EntityRef::Loopuse(lu) => drop(b.remove_loopuse_record(lu)?),
        EntityRef::Loop(l) => drop(b.remove_loop_record(l)?),
        _ => return Err(null("DeleteInnerLoop: not a loop or loop use")),
    }
    env.attributes.clear_attributes(this.key)
}
