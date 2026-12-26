// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Loops (`SmLoop`) and loop uses (`SmLoopuse`): a face boundary and its use on each
//! side of the face, their member walks (edge uses, edges, vertex uses, vertices in CCW
//! order), closure and connectivity predicates, orientation flipping, the UV corners
//! of a loop and the missing-seam test of its vertex sectors.
//!
//! Upstream: `source/SMLib/src/SmLoop.cpp`, `source/SMLib/inc/SmLoop.h`,
//! `source/SMLib/src/SmLoopuse.cpp`, `source/SMLib/inc/SmLoopuse.h`.
//!
//! | Rust                                         | Upstream                                         |
//! |----------------------------------------------|--------------------------------------------------|
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`is_kind_of`] | `SmLoopuse::GetType`, `GetTypeString`, `GetClassString`, `IsKindOf` |
//! | [`LOOP_TYPE`], [`LOOP_TYPE_STRING`], [`LOOP_CLASS_STRING`], [`loop_class_type`], [`loop_is_kind_of`] | `SmLoop::GetType`, `GetTypeString`, `GetClassString`, `GetClassType`, `IsKindOf` |
//! | [`crate::topology::Loopuse`]                 | `SmLoopuse` (members; `Default` is `SmLoopuse()`, `Drop` `~SmLoopuse`) |
//! | [`crate::topology::Loop`]                    | `SmLoop` (`m_pLU` is [`crate::topology::Loop::loopuse`]; `SmLoop()` / `~SmLoop`) |
//! | [`vertexuse`], [`faceuse`], [`loop_`], [`orientation`], [`other_loopuse`] | `SmLoopuse::GetVertexuse`, `GetFaceuse`, `GetLoop`, `GetOrientation`, `GetOtherLoopuse` |
//! | [`eu_or_vu`], [`loopuse_type`]               | `SmLoopuse::GetEUorVU`, `GetLoopuseType`         |
//! | [`is_vertex_loopuse`], [`is_edge_loopuse`]   | `SmLoopuse::IsVertexLoopuse`, `IsEdgeLoopuse`    |
//! | [`set_orientation`], [`set_loop`], [`set_edgeuse`] | `SmLoopuse::SetOrientation`, `SetLoop`, `SetEdgeuse` |
//! | [`collect_edgeuses`]                         | `SmLoopuse::CollectEdgeuses`                     |
//! | [`edges`], [`edgeuses`], [`vertexuses`], [`vertices`] | `SmLoopuse::GetEdges`, `GetEdgeuses`, `GetVertexuses`, `GetVertices` (`SmTArray` overloads) |
//! | [`shell`]                                    | `SmLoopuse::GetShell`                            |
//! | [`is_closed_3d`], [`Closed3d`]               | `SmLoopuse::IsClosed3d`                          |
//! | [`is_closed_ptrs`]                           | `SmLoopuse::IsClosedPtrs`                        |
//! | [`is_connected_to`]                          | `SmLoopuse::IsConnectedTo`                       |
//! | [`is_missing_seam_at_vertices`]              | `SmLoopuse::IsMissingSeamAtVertices`             |
//! | [`loop_face`], [`loop_loopuse`], [`loop_loopuses`] | `SmLoop::GetFace`, `GetLoopuse`, `GetLoopuses` |
//! | [`loop_vertices`], [`loop_edges`], [`loop_edgeuses`] | `SmLoop::GetVertices`, `GetEdges`, `GetEdgeuses` |
//! | [`flip_loop_orientation`]                    | `SmLoop::FlipLoopOrientation`                    |
//! | [`is_outer_loop`]                            | `SmLoop::IsOuterLoop`                            |
//! | [`loop_is_closed_3d`], [`loop_is_closed_ptrs`] | `SmLoop::IsClosed3d`, `IsClosedPtrs`           |
//! | [`loop_is_connected_to`]                     | `SmLoop::IsConnectedTo`                          |
//! | [`uv_corner_boundaries`], [`UvCorners`]      | `SmLoop::GetUVCornerBoundaries`                  |
//! | [`calc_quad_num`]                            | `sm_CalcQuadNum` (static)                        |
//! | [`is_loopuse_side_in_surface`], [`LoopuseSide`] | `SmLoopuse::IsLoopuseSideInSurface`           |
//!
//! Deviations:
//! - **Object model.** Loops and loop uses are records in the [`Brep`]'s arenas; the
//!   methods are free functions taking the B-rep and the id. Pointer arguments and
//!   results are `Option`s of ids, out-params are return values. `GetEUorVU` returns
//!   the start as an [`EntityRef`]; `GetLoopuseType` the `SmTopoTypes.h` code. The
//!   constructors' and destructors' `SmObject::Notify` calls are not modelled.
//! - **Null pointers.** `SM_ASSERT`s are compiled out of the reference build and are
//!   not checked; where upstream then dereferences a null pointer (a loop without loop
//!   use, a loop use without face use or mate, an edge use without edge or curve, ...)
//!   the port returns [`SolidError::InvalidInput`]. `NER` / `SER` returns are
//!   a [`TopologyFailure`](crate::error::topology::TopologyFailure) (`SM_ERR_NULL_POINTER`, `SM_ERR`). `FlipLoopOrientation`
//!   reads the mate's start as the same kind as the loop use's own (an edge use read
//!   as a vertex use, or the reverse, is undefined behaviour upstream) and swaps the
//!   owner of vertex uses that are loop vertex uses; any other combination is
//!   [`SolidError::InvalidInput`].
//! - **Attribute filters.** `pOptAttributeId` is an [`AttributeFilter`]: a predicate
//!   telling whether an entity holds an attribute with that id (`FindAttribute(id) !=
//!   NULL`); `None` keeps every entity. Entities passed to it are never null
//!   (upstream dereferences a null edge or vertex to test it:
//!   [`SolidError::InvalidInput`]).
//! - **CCW walks.** The walks of an edge loop stop with [`SolidError::InvalidInput`]
//!   after visiting more edge uses than the B-rep holds (upstream loops forever on a
//!   CCW chain that does not return to its start). `CollectEdgeuses` keeps upstream's
//!   own bound (`SM_ERR` after 100000 steps).
//! - **`IsClosed3d` (WR-93).** Upstream computes `dOverTol = XSectTol3d - Gap`, which
//!   is negative for a gap over tolerance, and keeps it only when it exceeds `0.0`:
//!   no gap ever counts as over tolerance, so the loop is always reported closed (with
//!   the largest gap). The port computes `Gap - XSectTol3d`, so an
//!   over-tolerance gap is reported open with its edge use, actual gap and tolerance;
//!   `bCheckAllGaps == FALSE` still stops the scan at the first over-tolerance gap,
//!   while `TRUE` keeps the largest tolerance exceedance (the first on a tie). The
//!   tolerances keep the `SmZoneTol3d` / `SmXSectTol3d` value semantics (`fabs`,
//!   `SM_USE_DEFAULT`; see [`tol::zone_tol3d`]), which is why it takes the [`Kernel`].
//!   The edge curve evaluations' statuses are ignored as upstream (a failed evaluation
//!   keeps the previous point, initially [`Vec3::UNDEF`]); [`SolidError::Unported`]
//!   still propagates. `SmLoop::IsClosed3d` of a loop without loop use returns `None`
//!   (closed, outputs not written).
//! - **`IsMissingSeamAtVertices`** ignores `ComputeUVSector`'s status, as upstream, and
//!   reads the missing-seam flags of the sector it returns.
//! - **`SmFace::Notify`** (the `PRE_EDIT` / `POST_EDIT` around `FlipLoopOrientation` of
//!   a loop on a face) runs with an empty attribute store and topology records and no
//!   context or trimmed surface cache: the B-rep keeps none of them.
//! - **Unported callees.** The `POST_EDIT` notification's `SmFace::GetUpwardEdgeuses`
//!   (`topology.face_p4`) returns [`SolidError::Unported`]; `SmEdgeuse::GetOrCreateUVTrimCurve`
//!   is wired (`topology.edgeuse_p3`, whose own deferred callees still return it).
//!   `SmShell::GetRegion` is the co-port
//!   [`eu1::shell_region`].
//! - **Collections.** Ordered membership sets deduplicate edges and vertices
//!   while the result vector preserves first occurrence and filter evaluation
//!   order, avoiding quadratic `AddUnique` scans on long loops (#431).
//! - **Prepared queries.** The shared UV-corner walk can also borrow prepared topology
//!   without mutation. It reports [`SolidError::Unported`] only if a trim curve needs
//!   creating at the point where the mutable walk would create it.
//! - **Local vertex zones (WR-381, not upstream).** `IsClosed3d` includes the
//!   uncertainty of a shared
//!   junction vertex when both curve ends meet that vertex within their own zones.
//!   An unrelated vertex or an endpoint outside those bounds cannot close a gap.
//! - **UV-corner failures (WR-262, #521).** `GetUVCornerBoundaries` does as the fork
//!   (tangency-labs/smlib 7a35f33): a trim curve that cannot be made is none (the 3D
//!   ends are dropped), an edge use whose ends cannot be evaluated adds no boundary,
//!   and failed drops stay ignored. Upstream ignores the failed endpoint evaluations
//!   as well, so there an edge use can reuse the preceding one's endpoints.
//! - The `std::unordered_set` overloads of `GetEdges` / `GetVertices`,
//!   `GetEdgeusesAndVertexuses`, `CalculateBoundingBox`, `GetTurningAngDeg`,
//!   `SmLoop::GetMaxSameDimGap3d`, `IsLamina`, `IsManifold`,
//!   `IsEmbedded`, `ContainsUVPoint`, `RebuildFromEdgeCurves`, `AssertValid`, `Draw`
//!   and `Dump` are not part of this unit.
pub(crate) use ::solidcore_geometry4::topology::loopuse::*;
pub(crate) use ::solidcore_geometry6::topology::loopuse::*;
pub(crate) use ::solidcore_geometry7::topology::loopuse::*;
pub(crate) use ::solidcore_geometry8::topology::loopuse::*;
use crate::methods::*;

use std::collections::BTreeSet;
use std::ops::Deref;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_NONE};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3 as face3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopId, LoopuseId,
    LoopuseStart, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

/// `SmLoopuse_TYPE` (`TOPO_BASE_TYPE + 4`).
pub const TYPE: i64 = 16004;
/// `SmLoopuse::GetTypeString`.
pub const TYPE_STRING: &str = "SmLoopuse_TYPE";
/// `SmLoopuse::GetClassString`.
pub const CLASS_STRING: &str = "SmLoopuse";

/// `SmLoop_TYPE` (`TOPO_BASE_TYPE + 3`).
pub const LOOP_TYPE: i64 = 16003;
/// `SmLoop::GetTypeString`.
pub const LOOP_TYPE_STRING: &str = "SmLoop_TYPE";
/// `SmLoop::GetClassString`.
pub const LOOP_CLASS_STRING: &str = "SmLoop";

/// `SmEdgeuse_TYPE`, a [`loopuse_type`].
pub const EDGEUSE_TYPE: i64 = 16005;
/// `SmVertexuse_TYPE`, a [`loopuse_type`].
pub const VERTEXUSE_TYPE: i64 = 16006;
/// `SmUnknown_TYPE`, the [`loopuse_type`] of a loop use not yet built.
pub const UNKNOWN_TYPE: i64 = 16999;

/// `CollectEdgeuses`' bound on the CCW walk ("It is highly unlikely that we will
/// ever have more than 100k edges").
const MAX_COLLECT_STEPS: u64 = 100_000;

/// `SmLoopuse::IsKindOf`: [`TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    if t == TYPE {
        true
    } else {
        topo::is_kind_of(t)
    }
}

/// `SmLoop::GetClassType` (static): [`LOOP_TYPE`].
#[must_use]
pub const fn loop_class_type() -> i64 {
    LOOP_TYPE
}

/// `SmLoop::IsKindOf`: [`LOOP_TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn loop_is_kind_of(t: i64) -> bool {
    if t == LOOP_TYPE {
        true
    } else {
        topo::is_kind_of(t)
    }
}

/// `GetOrientation`: [`OrientType::Same`] for an outer loop use,
/// [`OrientType::Opposite`] for an inner one.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn orientation(b: &Brep, lu: LoopuseId) -> Result<OrientType> {
    Ok(b.loopuse(lu)?.orientation)
}

/// `GetEUorVU`: the start edge use of an edge loop use or the vertex use of a vertex
/// loop use; `None` when there is none.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn eu_or_vu(b: &Brep, lu: LoopuseId) -> Result<Option<EntityRef>> {
    Ok(match b.loopuse(lu)?.start {
        LoopuseStart::Unknown => None,
        LoopuseStart::Edgeuse(eu) => eu.map(EntityRef::Edgeuse),
        LoopuseStart::Vertexuse(vu) => vu.map(EntityRef::Vertexuse),
    })
}

/// `GetLoopuseType`: [`EDGEUSE_TYPE`], [`VERTEXUSE_TYPE`] or [`UNKNOWN_TYPE`].
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn loopuse_type(b: &Brep, lu: LoopuseId) -> Result<i64> {
    Ok(match b.loopuse(lu)?.start {
        LoopuseStart::Unknown => UNKNOWN_TYPE,
        LoopuseStart::Edgeuse(_) => EDGEUSE_TYPE,
        LoopuseStart::Vertexuse(_) => VERTEXUSE_TYPE,
    })
}

/// `IsEdgeLoopuse`: the loop is a chain of edge uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_edge_loopuse(b: &Brep, lu: LoopuseId) -> Result<bool> {
    Ok(matches!(b.loopuse(lu)?.start, LoopuseStart::Edgeuse(_)))
}

/// `SetOrientation`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn set_orientation(b: &mut Brep, lu: LoopuseId, orientation: OrientType) -> Result<()> {
    b.loopuse_mut(lu)?.orientation = orientation;
    Ok(())
}

/// `SetLoop` (its `SM_ASSERT` that a loop is not replaced is compiled out).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn set_loop(b: &mut Brep, lu: LoopuseId, l: Option<LoopId>) -> Result<()> {
    b.loopuse_mut(lu)?.loop_ = l;
    Ok(())
}

/// `SetEdgeuse`: makes `eu` the start of the edge loop (cycling the loop's
/// definition); `SM_ERR` unless this is an edge loop use and `eu` one of its edge uses.
///
/// # Errors
///
/// a [`TopologyFailure`](crate::error::topology::TopologyFailure) (`SM_ERR`) as above; [`SolidError::NotFound`] for a
/// dangling id.
pub fn set_edgeuse(b: &mut Brep, lu: LoopuseId, eu: Option<EdgeuseId>) -> Result<()> {
    if is_edge_loopuse(b, lu)? {
        if let Some(eu) = eu {
            if eu1::loopuse(b, eu)? == Some(lu) {
                b.loopuse_mut(lu)?.start = LoopuseStart::Edgeuse(Some(eu));
                return Ok(());
            }
        }
    }
    Err(SolidError::topology(
        OP,
        TopologyFailure::EdgeUseNotOnLoopUse,
    ))
}

/// `CollectEdgeuses`: makes the loop use an edge loop use starting at `eu` and walks
/// `eu`'s CCW list, making each edge use a loop edge use of this loop use, until it
/// returns to `eu`.
///
/// # Errors
///
/// a [`TopologyFailure`](crate::error::topology::TopologyFailure) `SM_ERR_NULL_POINTER` for a null `eu` or a CCW list that
/// ends (the edge uses walked so far stay updated) and `SM_ERR` after
/// 100000 steps; [`SolidError::NotFound`] for a dangling id.
pub fn collect_edgeuses(b: &mut Brep, lu: LoopuseId, eu: Option<EdgeuseId>) -> Result<()> {
    // check state - input must be NonNULL
    let start = eu.ok_or_else(|| SolidError::topology(OP, TopologyFailure::NoStartEdgeUse))?;

    // local
    let mut count: u64 = 0;

    // Set Loopuse's 1st Edgeuse m_pEUorVU BackPtr and Type to Tgt Edgeuse
    b.loopuse_mut(lu)?.start = LoopuseStart::Edgeuse(Some(start));

    // for every sibling Edgeuse
    let mut cur = Some(start);
    loop {
        // check state - Edgeuse must be NonNULL
        let Some(this) = cur else {
            return Err(Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "an edge use reached on the walk round the loop has no \
                        counter-clockwise neighbour; the kernel links the edge uses of \
                        a loop into a closed ring before it collects them",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error());
        };

        // set pEdgeuse useType to SmLoopuse_TYPE and its BackPtr to this Loopuse
        // Skip the mutable access (and its geometry write-log note) when `owner` already
        // points to `lu`, as on surviving edges during manifold-edge deletion.
        let (owner, next) = {
            let r = b.edgeuse(this)?;
            (r.owner, r.ccw)
        };
        if owner != EdgeuseOwner::Loopuse(Some(lu)) {
            b.edgeuse_mut(this)?.owner = EdgeuseOwner::Loopuse(Some(lu));
        }

        // quit when finished walking the circular linked list
        if next == Some(start) {
            break;
        }

        // increment to the next sibling Edgeuse
        cur = next;

        // reality check - error past 100k edges
        count += 1;
        if count > MAX_COLLECT_STEPS {
            return Err(SolidError::topology(
                OP,
                TopologyFailure::LoopTooLong {
                    limit: MAX_COLLECT_STEPS,
                },
            ));
        }
    }

    // all done
    Ok(())
}

// ---- predicates -----------------------------------------------------------------------

/// The result of [`is_closed_3d`] (`IsClosed3d`'s return value and out-params).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Closed3d {
    /// The return value: no end-to-end gap exceeds its cross-section tolerance.
    pub closed: bool,
    /// `ppOptEdgeuse`: the edge use starting the reported gap (`None` for no gap).
    pub edgeuse: Option<EdgeuseId>,
    /// `pdOptMaxGap`: the reported gap's length.
    pub max_gap: f64,
    /// `psOptXSectTol3d`: the reported gap's cross-section tolerance.
    pub xsect_tol_3d: f64,
}

/// The 3D point of an edge use's end (`start` true: its start) on its edge curve;
/// `prev` when the evaluation fails (its status is ignored upstream).
fn edgeuse_end_point(
    k: &Kernel,
    b: &Brep,
    eu: EdgeuseId,
    start: bool,
    prev: Point3,
) -> Result<Point3> {
    let r = b.edgeuse(eu)?;
    let e = r
        .edge
        .ok_or_else(|| null("IsClosed3d: edge use without edge"))?;
    let edge = b.edge(e)?;
    let curve: &Curve = edge
        .curve
        .as_ref()
        .ok_or_else(|| null("IsClosed3d: edge without curve"))?;
    let ivl = edge.interval;
    let same = r.orientation == OrientType::Same;
    let t = if same == start { ivl.min() } else { ivl.max() };
    match curve.evaluate_point(k, t) {
        Ok(p) => Ok(p),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(prev),
    }
}

/// The vertex shared by the end of `previous` and the start of `next`.
pub fn junction_vertex(
    b: &Brep,
    previous: EdgeuseId,
    next: EdgeuseId,
) -> Result<Option<VertexId>> {
    let Some(mate) = eu1::mate(b, previous)? else {
        return Ok(None);
    };
    let Some(end_use) = eu1::vertexuse(b, mate)? else {
        return Ok(None);
    };
    let Some(start_use) = eu1::vertexuse(b, next)? else {
        return Ok(None);
    };
    let end = vu1::vertex(b, end_use)?;
    let start = vu1::vertex(b, start_use)?;
    Ok(end.filter(|v| Some(*v) == start))
}

/// The edge/edge bound, enlarged only when both endpoints meet their shared
/// vertex within their individual edge and vertex zones.
pub fn junction_tolerance(
    k: &Kernel,
    b: &Brep,
    previous: EdgeuseId,
    next: EdgeuseId,
    endpoints: [Point3; 2],
    zones: [f64; 2],
) -> Result<f64> {
    let [end, start] = endpoints;
    let [end_zone, start_zone] = zones;
    let edge_limit = tol::xsect_tol_3d_from_zones(k, end_zone, start_zone);
    let shared_vertex = if end.distance_squared(start) > edge_limit * edge_limit {
        junction_vertex(b, previous, next)?
    } else {
        None
    };
    if let Some(v) = shared_vertex {
        let vertex = b.vertex(v)?;
        let radius = tol::zone_tol3d(k, vertex.tolerance);
        if end.distance(vertex.point) <= radius + end_zone
            && start.distance(vertex.point) <= radius + start_zone
        {
            return Ok(edge_limit + 2.0 * radius);
        }
    }
    Ok(edge_limit)
}

/// `IsClosed3d`: whether every gap between an edge use's end and its CCW neighbour's
/// start is within their cross-section tolerance (`ZoneTol3d + ZoneTol3d`), with the
/// gap reported; `true` for a vertex loop use (outputs zero). The local vertex zone
/// also bounds a junction when both ends meet the same vertex within their individual
/// edge and vertex zones (WR-381). No stored tolerance is changed. The over-tolerance
/// test is `Gap - XSectTol3d > 0` and an over-tolerance gap is reported open; upstream's
/// `XSectTol3d - Gap > 0` never fires and so always reports closed (WR-93).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge use without edge or an edge without curve
/// (upstream dereferences them) or a CCW chain that does not close;
/// [`SolidError::Unported`] from the curve evaluation; [`SolidError::NotFound`] for a
/// dangling id.
pub fn is_closed_3d(k: &Kernel, b: &Brep, lu: LoopuseId, check_all_gaps: bool) -> Result<Closed3d> {
    // init output / no work - no Edgeuses
    if is_vertex_loopuse(b, lu)? {
        return Ok(Closed3d {
            closed: true,
            edgeuse: None,
            max_gap: 0.0,
            xsect_tol_3d: 0.0,
        });
    }

    // locals
    let mut this_end_point = Vec3::UNDEF;
    let mut next_start_point = Vec3::UNDEF;
    let mut max_gap_edgeuse: Option<EdgeuseId> = None;
    let mut max_gap_sq = 0.0;
    let mut max_gap_xsect_tol_3d = 0.0;

    let mut max_over_tol_edgeuse: Option<EdgeuseId> = None;
    let mut max_over_tol = 0.0;
    let mut max_over_tol_xsect_tol_3d = 0.0;

    let eus = edgeuses(b, lu, None, None)?;
    let num = eus.len();

    // for every Edgeuse - check for EdgeuseEnd-EdgeuseEnd gap sizes
    for (ii, &this_eu) in eus.iter().enumerate() {
        // This Edgeuse End Point
        let this_zone_tol_3d = tol::zone_tol3d(k, eu1::tolerance(b, this_eu)?);
        this_end_point = edgeuse_end_point(k, b, this_eu, false, this_end_point)?;

        // Next Edgeuse Start Point
        let next_eu = eus
            .get((ii + 1) % num)
            .copied()
            .ok_or_else(|| null("IsClosed3d: index"))?;
        let next_zone_tol_3d = tol::zone_tol3d(k, eu1::tolerance(b, next_eu)?);
        next_start_point = edgeuse_end_point(k, b, next_eu, true, next_start_point)?;

        // ThisEndPoint to NextStartPoint gap
        let gap_3d_sq = this_end_point.distance_squared(next_start_point);

        // The triangle inequality bounds a shared junction by both edge zones
        // plus twice the vertex zone, provided each endpoint meets that vertex, as
        // `CheckLoop` does (WR-381); upstream takes the edge/edge limit alone.
        let xsect_tol_3d = junction_tolerance(
            k,
            b,
            this_eu,
            next_eu,
            [this_end_point, next_start_point],
            [this_zone_tol_3d, next_zone_tol_3d],
        )?;
        let xsect_tol_3d_sq = tol::tol3d(xsect_tol_3d * xsect_tol_3d);

        // When Gap is largest - save maxGap values
        if gap_3d_sq > max_gap_sq {
            max_gap_edgeuse = Some(this_eu);
            max_gap_sq = gap_3d_sq;
            max_gap_xsect_tol_3d = xsect_tol_3d;
        }

        // When gap is bigger than XSectTol3d(ThisEdgeuse, NextEdgeuse)
        if gap_3d_sq > xsect_tol_3d_sq {
            // WR-93: upstream computes `tol - gap`, which is negative here and never
            // exceeds the zero initial maximum, so no gap is reported open.
            let over_tol = gap_3d_sq.sqrt() - xsect_tol_3d;

            // when OverTol is largest - save MaxOvertTol vals
            if over_tol > max_over_tol {
                max_over_tol_edgeuse = Some(this_eu);
                max_over_tol = over_tol;
                max_over_tol_xsect_tol_3d = xsect_tol_3d;
            }

            // when asked to quit early - quit
            if !check_all_gaps {
                break;
            }
        }
    }

    // set output
    let closed = max_over_tol_edgeuse.is_none();
    Ok(if closed {
        Closed3d {
            closed,
            edgeuse: max_gap_edgeuse,
            max_gap: max_gap_sq.sqrt(),
            xsect_tol_3d: max_gap_xsect_tol_3d,
        }
    } else {
        Closed3d {
            closed,
            edgeuse: max_over_tol_edgeuse,
            max_gap: max_over_tol + max_over_tol_xsect_tol_3d,
            xsect_tol_3d: max_over_tol_xsect_tol_3d,
        }
    })
}

/// `IsClosedPtrs`: whether the CCW links of the loop's edge uses return to the start
/// (`false` at a null link); `true` for a vertex loop use.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a CCW chain that neither ends nor returns to its
/// start; [`SolidError::NotFound`] for a dangling id.
pub fn is_closed_ptrs(b: &Brep, lu: LoopuseId) -> Result<bool> {
    // no work - no Edgeuses
    let Walk::Edges(start) = walk_start(b, lu)? else {
        return Ok(true);
    };
    let mut eu = start;
    let mut visited = 0usize;
    loop {
        // for NULL terminated lists
        let Some(cur) = eu else {
            return Ok(false);
        };
        visited += 1;
        if visited > b.edgeuses().len() + 1 {
            return Err(null("IsClosedPtrs: CCW chain does not close"));
        }

        // next iter
        eu = b.edgeuse(cur)?.ccw;

        // quit when we get back to the Starting Edgeuse
        if eu == start {
            return Ok(true);
        }
    }
}

/// `IsMissingSeamAtVertices`: whether the vertex sector of any of the loop's vertex
/// uses spans a seam of the face's surface that no seam edge marks; `false` without
/// surface or for a surface closed in neither direction (over its natural domain).
///
/// # Errors
///
/// Those of [`vu1::compute_uv_sector`] (made with `bOKToMakeUVTrimCurve = TRUE`) and
/// of the closure tests; [`SolidError::NotFound`] for a dangling id.
pub fn is_missing_seam_at_vertices(k: &Kernel, b: &mut Brep, lu: LoopuseId) -> Result<bool> {
    // locals
    let surface: Option<&Surface> = match faceuse(b, lu)? {
        Some(fu) => match eu1::faceuse_face(b, fu)? {
            Some(f) => b.face(f)?.surface.as_ref(),
            None => None,
        },
        None => None,
    };

    // low work - no surface or surface not closed
    let Some(surface) = surface else {
        return Ok(false);
    };
    let dom = surface.natural_uv_domain_with_nurb(k)?;
    if !surface.is_closed(k, &dom, SurfParamType::U, None, false)?.0
        && !surface.is_closed(k, &dom, SurfParamType::V, None, false)?.0
    {
        return Ok(false);
    }

    // for every Vertexuse
    for vu in vertexuses(b, lu, None)? {
        // skip NULL Vertexuses - should never happen
        let Some(vu) = vu else {
            continue;
        };

        // sector properties (status ignored)
        let sector = vu1::compute_uv_sector(k, b, vu, true)?;

        // check for missing Seam
        if sector.io.sector_missing_seam_u || sector.io.sector_missing_seam_v {
            return Ok(true);
        }
    }

    // all done
    Ok(false)
}

/// `GetVertices`: [`vertices`] of the primary loop use (no filter).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use; those of [`vertices`].
pub fn loop_vertices(b: &Brep, l: LoopId) -> Result<Vec<Option<VertexId>>> {
    vertices(b, primary(b, l)?, None)
}

/// `GetEdges`: [`edges`] of the primary loop use (no filter).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use; those of [`edges`].
pub fn loop_edges(b: &Brep, l: LoopId) -> Result<Vec<Option<EdgeId>>> {
    edges(b, primary(b, l)?, None)
}

/// The entity [`notify_ref`] gives the key `key`, if any (its inverse on keys). A
/// caller decoding notification keys relies on every event of the edit being keyed by
/// [`notify_ref`], as [`ArenaNotifyState`](crate::topology::brep::p2::ArenaNotifyState)
/// does; a change of that scheme changes this decoder with it. (The heal path's
/// tracker now decodes kernel identities, `topology::brep::p3::topology_entity`, since
/// part 5's plain edits run under them; this inverse also names the B-rep-owned
/// attribute store's keys, [`Brep::attributed_entities`](crate::topology::Brep::attributed_entities).)
pub fn entity_of_notify_key(key: ObjectKey) -> Option<EntityRef> {
    let raw = key.0.checked_sub(1)?;
    let kind = raw >> 32;
    let index = u32::try_from(raw & u64::from(u32::MAX)).ok()?;
    Some(match kind {
        0 => EntityRef::Brep(crate::topology::BrepId::from_index(index)),
        1 => EntityRef::Region(crate::topology::RegionId::from_index(index)),
        2 => EntityRef::Shell(ShellId::from_index(index)),
        3 => EntityRef::Faceuse(FaceuseId::from_index(index)),
        4 => EntityRef::Face(FaceId::from_index(index)),
        5 => EntityRef::Loopuse(LoopuseId::from_index(index)),
        6 => EntityRef::Loop(LoopId::from_index(index)),
        7 => EntityRef::Edgeuse(EdgeuseId::from_index(index)),
        8 => EntityRef::Edge(EdgeId::from_index(index)),
        9 => EntityRef::Vertexuse(VertexuseId::from_index(index)),
        10 => EntityRef::Vertex(VertexId::from_index(index)),
        _ => return None,
    })
}

/// `SmFace::Notify(SM_NO_PRE_EDIT / SM_NO_POST_EDIT, pFace, SM_NO_GET_BREP(pFace) (0), NULL)`: the
/// face itself is the first argument. The B-rep
/// carries no attribute store, topology records, context callbacks or trimmed surface
/// caches, so the notification runs with empty ones (upstream on a face and uses
/// without attributes or cache).
pub fn face_notify_edit(b: &mut Brep, f: FaceId, operation: NotifyOperation) -> Result<()> {
    face_notify_as(b, f, notify_ref(EntityRef::Face(f)), operation)
}

/// `SmFace::Notify(op, data1, data2, data3)` on face `f` with the entities as data
/// (`None` for a null datum), under the same empty environment as [`face_notify_edit`].
pub fn face_notify_data(
    b: &mut Brep,
    f: FaceId,
    operation: NotifyOperation,
    data: [Option<EntityRef>; 3],
) -> Result<()> {
    let mut records = crate::topology::topology::NotifyRecords::new();
    let mut attributes = AttributeStore::default();
    let key_of = |e: EntityRef| notify_ref(e);
    let mut env = NotifyEnv {
        records: &mut records,
        attributes: &mut attributes,
        context: None,
        key_of: &key_of,
    };
    let data = data.map(|d| d.map(notify_ref));
    face3::notify(b, f, &mut env, None, operation, data)
}

/// [`face_notify_edit`] passed on to the uses of `loops` only ([`face3::notify_loops`]):
/// for an edit of those loops alone, such as a loop moved onto or off the face.
pub fn face_notify_edit_loops(
    b: &mut Brep,
    f: FaceId,
    operation: NotifyOperation,
    loops: &[LoopId],
) -> Result<()> {
    let mut records = crate::topology::topology::NotifyRecords::new();
    let mut attributes = AttributeStore::default();
    let key_of = |e: EntityRef| notify_ref(e);
    let mut env = NotifyEnv {
        records: &mut records,
        attributes: &mut attributes,
        context: None,
        key_of: &key_of,
    };
    let this = notify_ref(EntityRef::Face(f));
    face3::notify_loops(
        b,
        f,
        &mut env,
        None,
        operation,
        [Some(this), None, None],
        Some(loops),
    )
}

/// [`face_notify_edit`] for a face notified under the identity `this` (the caller's
/// `this` pointer, which is the notification's first data argument).
pub fn face_notify_as(
    b: &mut Brep,
    f: FaceId,
    this: ObjectRef,
    operation: NotifyOperation,
) -> Result<()> {
    let mut records = crate::topology::topology::NotifyRecords::new();
    let mut attributes = AttributeStore::default();
    let key_of = |e: EntityRef| {
        if e == EntityRef::Face(f) {
            this
        } else {
            notify_ref(e)
        }
    };
    let mut env = NotifyEnv {
        records: &mut records,
        attributes: &mut attributes,
        context: None,
        key_of: &key_of,
    };
    face3::notify(b, f, &mut env, None, operation, [Some(this), None, None])
}

/// `FlipLoopOrientation`: swaps the starts of the loop's two loop uses (the vertex
/// uses of a vertex loop, with their owners; the edge use lists of an edge loop,
/// re-collected), notifying the face before and after.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use or mates of different
/// kinds (see the module docs); a [`TopologyFailure`](crate::error::topology::TopologyFailure) `SM_ERR_NULL_POINTER` for a
/// missing mate or start; those of [`collect_edgeuses`]; [`SolidError::Unported`] for
/// a loop on a face (the post-edit notification, `topology.face_p4`);
/// [`SolidError::NotFound`] for a dangling id.
pub fn flip_loop_orientation(b: &mut Brep, l: LoopId) -> Result<()> {
    let (lu1, lu2) = loop_loopuses(b, l)?;
    let lu2 = lu2.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the loop's loop use has no mate; the kernel makes a loop's two \
                    loop uses as a mated pair, one on each of the face's face uses",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let face = match faceuse(b, lu1)? {
        Some(fu) => eu1::faceuse_face(b, fu)?,
        None => None,
    };
    if let Some(f) = face {
        face_notify_edit(b, f, NotifyOperation::PreEdit)?;
    }

    let start1 = b.loopuse(lu1)?.start;
    let start2 = b.loopuse(lu2)?.start;
    if let LoopuseStart::Vertexuse(vu1) = start1 {
        // get Vertexuses for both mated Loopuses
        let vu1 = vu1.ok_or_else(|| {
            Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the loop use is of the vertex kind but names no vertex use; \
                        the kernel sets a loop use's kind and its vertex use together",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;
        let vu2 = match start2 {
            LoopuseStart::Vertexuse(Some(vu)) => vu,
            LoopuseStart::Vertexuse(None) | LoopuseStart::Edgeuse(None) | LoopuseStart::Unknown => {
                return Err(Failure::new(
                    OP,
                    TopologyFailure::Defect {
                        why: "the mate of a vertex loop use names no vertex use; the kernel \
                            makes the two loop uses of a vertex loop each with its vertex \
                            use",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error());
            }
            LoopuseStart::Edgeuse(Some(_)) => {
                return Err(null("FlipLoopOrientation: mate is not a vertex loop use"));
            }
        };
        for vu in [vu1, vu2] {
            if !matches!(b.vertexuse(vu)?.owner, VertexuseOwner::Loopuse(_)) {
                return Err(null(
                    "FlipLoopOrientation: vertex use is not a loop vertex use",
                ));
            }
        }

        // swap which vertexuse goes to which Loopuse - remember to set Vertexuse back
        // pointers
        b.loopuse_mut(lu1)?.start = LoopuseStart::Vertexuse(Some(vu2));
        b.loopuse_mut(lu2)?.start = LoopuseStart::Vertexuse(Some(vu1));
        b.vertexuse_mut(vu2)?.owner = VertexuseOwner::Loopuse(Some(lu1));
        b.vertexuse_mut(vu1)?.owner = VertexuseOwner::Loopuse(Some(lu2));
    } else {
        // get first Edgeuses for both mated Loopuses
        let LoopuseStart::Edgeuse(Some(eu1_)) = start1 else {
            return Err(Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the loop use is not a vertex loop use and names no first edge \
                        use; the kernel gives a loop use its first edge use when it \
                        collects the loop's edge uses",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error());
        };
        let eu2_ = match start2 {
            LoopuseStart::Edgeuse(Some(eu)) => eu,
            LoopuseStart::Edgeuse(None) | LoopuseStart::Vertexuse(None) | LoopuseStart::Unknown => {
                return Err(Failure::new(
                    OP,
                    TopologyFailure::Defect {
                        why: "the mate of an edge loop use names no first edge use; the \
                            kernel collects the edge uses of a loop's two loop uses \
                            together",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error());
            }
            LoopuseStart::Vertexuse(Some(_)) => {
                return Err(null("FlipLoopOrientation: mate is not an edge loop use"));
            }
        };

        // swap which Edgeuse goes to which Loopuse and rebuild the Edgeuse->CW/CCW
        // LinkedLists and back pointers
        collect_edgeuses(b, lu2, Some(eu1_))?;
        collect_edgeuses(b, lu1, Some(eu2_))?;
    }

    if let Some(f) = face {
        face_notify_edit(b, f, NotifyOperation::PostEdit)?;
    }
    Ok(())
}

/// `SmLoop::IsClosed3d`: [`is_closed_3d`] of the primary loop use; `None` (closed,
/// outputs not written) without loop use.
///
/// # Errors
///
/// Those of [`is_closed_3d`].
pub fn loop_is_closed_3d(
    k: &Kernel,
    b: &Brep,
    l: LoopId,
    check_all_gaps: bool,
) -> Result<Option<Closed3d>> {
    // no work - no Loopuse, report as ok
    match loop_loopuse(b, l)? {
        None => Ok(None),
        Some(lu) => is_closed_3d(k, b, lu, check_all_gaps).map(Some),
    }
}

/// `SmLoop::IsClosedPtrs`: [`is_closed_ptrs`] of the primary loop use; `true` without
/// loop use.
///
/// # Errors
///
/// Those of [`is_closed_ptrs`].
pub fn loop_is_closed_ptrs(b: &Brep, l: LoopId) -> Result<bool> {
    match loop_loopuse(b, l)? {
        None => Ok(true),
        Some(lu) => is_closed_ptrs(b, lu),
    }
}

/// `GetUVCornerBoundaries`: the sides of `uv_domain` (within `tol`) touched by the UV
/// ends of the loop's edge uses (their UV trim curves, made when missing, or the
/// dropped edge end points when one cannot be made), with each end's edge, sides and
/// parameter; [`SS_NONE`] and no ends without loop use.
///
/// # Errors
///
/// [`SolidError::Unported`] for a loop with edge uses (`GetOrCreateUVTrimCurve`);
/// those of [`edgeuses`]; [`SolidError::NotFound`] for a dangling id.
pub fn uv_corner_boundaries(
    k: &Kernel,
    b: &mut Brep,
    l: LoopId,
    uv_domain: &Extent2d,
    tol: f64,
) -> Result<UvCorners> {
    uv_corner_boundaries_with_topology(k, &mut QueryTopology::Mutable(b.into()), l, uv_domain, tol)
}

/// The result of [`is_loopuse_side_in_surface`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoopuseSide {
    /// The return value: `true` when every edge use's inside side lies in the surface.
    pub in_surface: bool,
    /// `*pOptOnNaturalBoundary`: some edge use tested runs on a natural boundary of the
    /// surface.
    pub on_natural_boundary: bool,
    /// `*pOptEdgeuseIndx`: the index of the first edge use that fails (`0` otherwise).
    pub edgeuse_index: usize,
}

/// `SmLoopuse::IsLoopuseSideInSurface(pOptPeriodicU, pOptPeriodicV,
/// pOptOnNaturalBoundary, pOptEdgeuseIndx)`: runs
/// [`is_edgeuse_side_in_surface`](crate::topology::edgeuse::p2::is_edgeuse_side_in_surface)
/// with 6 samples on the loop use's edge uses in order, stopping at the first that
/// fails. A vertex loop use is `true`.
///
/// # Errors
///
/// Those of [`edgeuses`] and of the edge use test.
pub fn is_loopuse_side_in_surface(
    k: &Kernel,
    b: &Brep,
    lu: LoopuseId,
    periodic_u: Option<bool>,
    periodic_v: Option<bool>,
) -> Result<LoopuseSide> {
    // init return value
    let mut out = LoopuseSide {
        in_surface: true,
        on_natural_boundary: false,
        edgeuse_index: 0,
    };

    // locals
    let smp_count = 6;
    let edgeuses = edgeuses(b, lu, None, None)?;

    // for every edgeuse - check Bounding Edge Side status
    for (ii, &eu) in edgeuses.iter().enumerate() {
        // check and remember Edgeuse Side status
        let side = crate::topology::edgeuse::p2::is_edgeuse_side_in_surface(
            k, b, eu, smp_count, periodic_u, periodic_v,
        )?;
        if side.on_natural_boundary {
            out.on_natural_boundary = true;
        }
        out.in_surface &= side.in_surface;

        // inform the public
        if !side.in_surface {
            out.edgeuse_index = ii;
            break;
        }
    }

    // all done
    Ok(out)
}

/// The box of loop `l` in its face's surface parameters: the union of the tight boxes of its
/// first loop use's edge uses' UV trim curves (made where the face has none yet), each the
/// trim's 3D box's first two coordinates. `None` when a trim curve can't be made (the fetch
/// records a failing status, or fails with an operation failure,
/// [`SolidError::is_operation_failure`]) or bounded (an operation failure), or the box isn't
/// finite with some width both ways.
///
/// # Errors
///
/// Those of the loop and edge use lookups, and the errors the trim curve's fetch or bound
/// returns that are not operation failures.
pub fn loop_uv_span(k: &Kernel, b: &mut Brep, l: LoopId) -> Result<Option<Extent2d>> {
    use crate::topology::edgeuse::p3::get_or_create_uv_trim_curve;
    let op_failure = SolidError::is_operation_failure;
    let (lu, _) = loop_loopuses(b, l)?;
    let mut span: Option<Extent2d> = None;
    for eu in eu1::loopuse_edgeuses(b, lu)? {
        let fetched = match get_or_create_uv_trim_curve(k, b, eu, false, false, true) {
            Ok(f) => f,
            Err(e) if op_failure(&e) => return Ok(None),
            Err(e) => return Err(e),
        };
        if fetched.status.is_err() {
            return Ok(None);
        }
        let (Some(uv), _) = eu1::uv_trim_curve(b, eu)? else {
            return Ok(None);
        };
        let e = match uv.calculate_tight_bounding_box(k, &uv.natural_interval()) {
            Ok(e) => e,
            Err(e) if op_failure(&e) => return Ok(None),
            Err(e) => return Err(e),
        };
        let e = Extent2d::from_bounds(e.min().x, e.min().y, e.max().x, e.max().y);
        span = Some(match span {
            Some(s) => s.union(&e),
            None => e,
        });
    }
    Ok(span.filter(|s| {
        let (lo, hi) = (s.min(), s.max());
        [lo.x, lo.y, hi.x, hi.y].iter().all(|x| x.is_finite()) && hi.x > lo.x && hi.y > lo.y
    }))
}
