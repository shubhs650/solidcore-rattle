// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmEdgeuse` and `SmFaceuse`, part 1: the edge use and face use queries (owner,
//! mate, radial, loop neighbours, face, shell, B-rep, connectivity), the UV trim curve
//! slot of a mated pair, the cached gap entry points, the face use loop/edge/neighbour
//! collections and the file-static helpers of `SmEdgeuse.cpp`.
//!
//! Upstream: `source/SMLib/src/SmEdgeuse.cpp`, `source/SMLib/inc/SmEdgeuse.h`,
//! `source/SMLib/src/SmFaceuse.cpp`, `source/SMLib/inc/SmFaceuse.h`.
//!
//! | Rust                                   | Upstream                                         |
//! |----------------------------------------|--------------------------------------------------|
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`is_kind_of`] | `SmEdgeuse::GetType`, `GetTypeString`, `GetClassString`, `IsKindOf` |
//! | [`FACEUSE_TYPE`], [`FACEUSE_TYPE_STRING`], [`FACEUSE_CLASS_STRING`], [`faceuse_is_kind_of`] | `SmFaceuse::GetType`, `GetTypeString`, `GetClassString`, `IsKindOf` |
//! | [`crate::topology::Edgeuse`]           | `SmEdgeuse` (members; `Default` is the constructor) |
//! | [`crate::topology::Faceuse`]           | `SmFaceuse` (members; `Default` is `SmFaceuse()`, `Drop` `~SmFaceuse`) |
//! | [`edge`]                               | `SmEdgeuse::GetEdge`                             |
//! | [`orientation`], [`set_orientation`]   | `SmEdgeuse::GetOrientation`, `SetOrientation`    |
//! | [`cw_edgeuse`], [`ccw_edgeuse`]        | `SmEdgeuse::GetCWEdgeuse`, `GetCCWEdgeuse`       |
//! | [`has_edge_face_gap`], [`has_edge_ccw_edge_gap`] | `SmEdgeuse::HasEdgeFaceGap`, `HasEdgeCCWEdgeGap` |
//! | [`is_max_edge_face_gap_init`]          | `SmEdgeuse::IsMaxEdgeFaceGapInit`                |
//! | [`is_strut`]                           | `SmEdgeuse::IsStrut`                             |
//! | [`vertexuse`]                          | `SmEdgeuse::GetVertexuse`                        |
//! | [`faceuse`], [`face`], [`loopuse`]     | `SmEdgeuse::GetFaceuse`, `GetFace`, `GetLoopuse` |
//! | [`is_loop_edgeuse`], [`is_shell_edgeuse`] | `SmEdgeuse::IsLoopEdgeuse`, `IsShellEdgeuse`  |
//! | [`corner_mate_edgeuse`]                | `SmEdgeuse::GetCornerMateEdgeuse`                |
//! | [`shell`], [`brep`]                    | `SmEdgeuse::GetShell`, `GetBrep`                 |
//! | [`is_connected_to`]                    | `SmEdgeuse::IsConnectedTo`                       |
//! | [`calc_dist_and_dev`]                  | `sm_CalcDistAndDev` (static)                     |
//! | [`are_seam_curves`]                    | `sm_AreSeamCurves` (static)                      |
//! | [`FindStepOff`]                        | `SmFindStepOffENFO` (constructor, destructor, `Evaluate`) |
//! | [`mate`], [`radial`]                   | `SmEdgeuse::GetMate`, `GetRadial`                |
//! | [`set_uv_trim_curve`], [`UvTrimCurveArg`] | `SmEdgeuse::SetUVTrimCurve`                   |
//! | [`delete_uv_trim_curve`]               | `SmEdgeuse::DeleteUVTrimCurve`                   |
//! | [`set_member_uv_trim_curve`]           | `SmEdgeuse::SetMemberUVTrimCurve`                |
//! | [`max_edge_face_gap`], [`edge_ccw_edge_gap`] | `SmEdgeuse::GetMaxEdgeFaceGap`, `GetEdgeCCWEdgeGap` |
//! | [`calc_max_edge_face_gap`], [`calc_edge_ccw_edge_gap`] | `SmEdgeuse::CalcMaxEdgeFaceGap`, `CalcEdgeCCWEdgeGap` |
//! | [`tolerance`]                          | `SmEdgeuse::GetTolerance` (`SM_USE_OLDTOL`)      |
//! | [`uv_trim_curve`], [`drop_curve_fail`] | `SmEdgeuse::GetUVTrimCurve`, `GetDropCurveFail`  |
//! | [`uv_trim_curve_pointer`]              | `SmEdgeuse::GetUVTrimCurvePointer`               |
//! | [`start_point_uv_loop_gap`]            | `SmEdgeuse::GetStartPointUVLoopGap`              |
//! | [`faceuse_shell`], [`faceuse_region`], [`faceuse_face`], [`faceuse_mate`], [`faceuse_orientation`] | `SmFaceuse::GetShell`, `GetRegion`, `GetFace`, `GetMate`, `GetOrientation` |
//! | [`faceuse_loopuses`], [`faceuse_edgeuses`] | `SmFaceuse::GetLoopuses`, `GetEdgeuses`      |
//! | [`faceuse_neighbors`]                  | `SmFaceuse::GetNeighbors`                        |
//! | [`faceuse_collect_adjacent`]           | `SmFaceuse::CollectAdjacentFaceuses`             |
//! | [`edgeuse_next`], [`edgeuse_last`]     | `SmTopology::GetNext`, `GetLast` of an edge use (CO-PORTED, `topology.topology` list links) |
//! | [`primary_edgeuse`], [`edge_is_lamina`], [`edge_brep`] | `SmEdge::GetPrimaryEdgeuse`, `IsLamina`, `GetBrep` (CO-PORTED, `topology.edge`) |
//! | [`loopuse_edgeuses`], [`loopuse_shell`] | `SmLoopuse::GetEdgeuses`, `GetShell` (unit `topology.loopuse`) |
//! | [`vertexuse_edgeuse`]                  | `SmVertexuse::GetEdgeuse` (CO-PORTED, `topology.vertexuse`) |
//! | [`shell_region`], [`shell_brep`]       | `SmShell::GetRegion`, `GetBrep` (unit `topology.shell`) |
//! | [`owning_topology_is_kind_of`]         | `SmOwningTopology::IsKindOf` (unit `topology.proto_topology_p1`) |
//!
//! Deviations:
//! - **Object model.** An edge or face use is a record in the [`Brep`]'s arenas; the
//!   methods are free functions taking the B-rep and the use's id. A pointer argument
//!   or result is an `Option` of an id. `GetBrep` returns the [`Brep`] when the owner
//!   chain reaches a region on the B-rep's region list. An edge use's `m_pNext` /
//!   `m_pLast` are its neighbours on its edge's edge use list
//!   ([`crate::topology::Edge::edgeuses`]). The constructors' and destructors'
//!   `SmObject::Notify` calls are not modelled; `SmFaceuse()` is `Faceuse::default()`
//!   and `~SmFaceuse` is `Drop`.
//! - **Null pointers.** Where upstream dereferences a null pointer (an edge use
//!   without edge, an edge without primary edge use, a loop edge use without vertex use
//!   or face use, ...) the port returns [`SolidError::InvalidInput`]. `SM_ASSERT`s are
//!   compiled out of the reference build and are not checked.
//! - **UV trim curves.** The curve is owned by the edge use holding it, which is
//!   therefore its owner (`SetOwner`). [`set_uv_trim_curve`] takes the curve as an
//!   [`UvTrimCurveArg`] (upstream's pointer comparison with the attached curve is
//!   [`UvTrimCurveArg::Current`]) and hands a detached old curve that it was not asked
//!   to delete back to the caller instead of leaking it. The copy of the
//!   `SmDropCurveFail` that `SetUVTrimCurve` allocates in its "no work" branch when no
//!   old record exists is never stored upstream (a local leak) and is not made here.
//!   [`set_member_uv_trim_curve`] returns the curve and record it replaces.
//! - **Out-params.** `GetUVTrimCurve` / `GetDropCurveFail` return the optional owner
//!   with the result; `CalcMaxEdgeFaceGap` / `CalcEdgeCCWEdgeGap` return the
//!   calculated gap (the reset gap when there is none) and `CalcEdgeCCWEdgeGap` takes
//!   whether its output is wanted (it decides whether the gap is set at all). The
//!   cached gaps are returned by value. `CollectAdjacentFaceuses` appends to the
//!   caller's list, as upstream (entries already there are not added again).
//! - **`sm_CalcDistAndDev`** reaches the solution's first object through a resolver
//!   (upstream `SM_CAST_PTR(SmSurface, ...)`). It and `GetStartPointUVLoopGap` answer
//!   as the fork (tangency-labs/smlib 666242b) where upstream ignores a failed status
//!   and reads the unwritten outputs (WR-263, WR-264, #521): a gap that cannot be
//!   measured (a failed evaluation or drop status) is `SM_BIG_DOUBLE`, a distance
//!   without the derivatives or normal is none ([`SolidError::Unported`] still
//!   propagates). `sm_AreSeamCurves`' unused edge use argument is dropped.
//! - **Unported callees.** `SmEdgeuse::EvaluateBinormal` is wired
//!   (`topology.edgeuse_p3`); its deferred callees return [`SolidError::Unported`]. The gap computations are [`crate::heal::gap`];
//!   `CalcMaxEdgeFaceGap`'s cross-section tolerance is the context one with no
//!   context (`SmTol::GetXSectTol3d(NULL)`: the B-rep records carry no context).
//! - **Co-ports.** The small accessors of other units this unit reaches are ported
//!   here (table above) and recorded as CO-PORTED in the port's unit plan.
//!   [`loopuse_edgeuses`] (no attribute or connection filter; callers here pass none)
//!   and [`loopuse_shell`] call unit `topology.loopuse`.

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::{context_xsect_tol_3d, SmallTopoType, ZONE_TOL_3D};
use crate::heal::gap::{EdgeEdgeGap, EdgeFaceGap, GapFunction};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p1::evaluate_1st_derivatives;
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::{
    topology as topo, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopId, LoopuseId,
    ObjectHandle, RegionId, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

const OP: &str = "topology::edgeuse::p1";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `SmEdge::GetPrimaryEdgeuse` (CO-PORTED from unit `topology.edge`): the head of the
/// edge's edge use list.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn primary_edgeuse(brep: &Brep, edge: EdgeId) -> Result<Option<EdgeuseId>> {
    Ok(brep.edge(edge)?.edgeuses.first().copied())
}

/// `SmEdge::GetBrep` (CO-PORTED from unit `topology.edge`): the B-rep reached
/// through the primary edge use's shell, `None` without primary edge use or shell
/// (upstream reports `SE(SM_ERR)` and returns `NULL`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`shell`].
pub fn edge_brep(brep: &Brep, edge: EdgeId) -> Result<Option<&Brep>> {
    let Some(eu) = primary_edgeuse(brep, edge)? else {
        return Ok(None);
    };
    match shell(brep, eu)? {
        None => Ok(None),
        Some(s) => shell_brep(brep, s),
    }
}

/// `SmLoopuse::GetEdgeuses` without filters (unit `topology.loopuse`): the edge uses
/// of an edge loop use in CCW order from its start edge use; empty for a vertex loop
/// use or a loop use without start.
///
/// # Errors
///
/// Those of [`crate::topology::loopuse::edgeuses`].
pub fn loopuse_edgeuses(brep: &Brep, lu: LoopuseId) -> Result<Vec<EdgeuseId>> {
    crate::topology::loopuse::edgeuses(brep, lu, None, None)
}

/// First edge use of an edge loop use (`None` for a vertex or unbuilt loop use).
pub fn loopuse_start_edgeuse(brep: &Brep, lu: LoopuseId) -> Result<Option<EdgeuseId>> {
    Ok(match brep.loopuse(lu)?.start {
        crate::topology::LoopuseStart::Edgeuse(eu) => eu,
        _ => None,
    })
}

/// `SmLoopuse::GetShell` (unit `topology.loopuse`): the shell of the owning face use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn loopuse_shell(brep: &Brep, lu: LoopuseId) -> Result<Option<ShellId>> {
    crate::topology::loopuse::shell(brep, lu)
}

/// `SmVertexuse::GetEdgeuse` (CO-PORTED from unit `topology.vertexuse`): the edge use
/// of an edge vertex use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertexuse_edgeuse(brep: &Brep, vu: VertexuseId) -> Result<Option<EdgeuseId>> {
    Ok(match brep.vertexuse(vu)?.owner {
        VertexuseOwner::Edgeuse(eu) => eu,
        _ => None,
    })
}

/// `SmShell::GetRegion`: delegates to unit `topology.shell`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn shell_region(brep: &Brep, s: ShellId) -> Result<Option<RegionId>> {
    crate::topology::shell::shell_region(brep, s)
}

/// `SmShell::GetBrep` (delegates to unit `topology.shell`): the B-rep of the owning
/// region.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn shell_brep(brep: &Brep, s: ShellId) -> Result<Option<&Brep>> {
    crate::topology::shell::shell_brep(brep, s)
}

// ---- simple edge use access ---------------------------------------------------------------

/// `GetEdge`: the owning edge.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn edge(brep: &Brep, eu: EdgeuseId) -> Result<Option<EdgeId>> {
    Ok(brep.edgeuse(eu)?.edge)
}

/// `GetOrientation`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn orientation(brep: &Brep, eu: EdgeuseId) -> Result<OrientType> {
    Ok(brep.edgeuse(eu)?.orientation)
}

/// `GetCWEdgeuse`: the clockwise loop neighbour.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn cw_edgeuse(brep: &Brep, eu: EdgeuseId) -> Result<Option<EdgeuseId>> {
    Ok(brep.edgeuse(eu)?.cw)
}

/// `IsLoopEdgeuse`: the edge use bounds a face (type `SmLoopuse_TYPE`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_loop_edgeuse(brep: &Brep, eu: EdgeuseId) -> Result<bool> {
    Ok(matches!(brep.edgeuse(eu)?.owner, EdgeuseOwner::Loopuse(_)))
}

/// `IsShellEdgeuse`: a wire edge use (type `SmShell_TYPE`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_shell_edgeuse(brep: &Brep, eu: EdgeuseId) -> Result<bool> {
    Ok(matches!(brep.edgeuse(eu)?.owner, EdgeuseOwner::Shell(_)))
}

/// `HasEdgeFaceGap`: [`is_loop_edgeuse`].
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn has_edge_face_gap(brep: &Brep, eu: EdgeuseId) -> Result<bool> {
    is_loop_edgeuse(brep, eu)
}

/// `IsMaxEdgeFaceGapInit`: the cached edge/face gap is set.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_max_edge_face_gap_init(brep: &Brep, eu: EdgeuseId) -> Result<bool> {
    Ok(brep.edgeuse(eu)?.max_edge_face_gap.is_init())
}

/// `GetVertexuse`: the vertex use at the edge use's start.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertexuse(brep: &Brep, eu: EdgeuseId) -> Result<Option<VertexuseId>> {
    Ok(brep.edgeuse(eu)?.vertexuse)
}

/// `GetLoopuse`: the loop use of a loop edge use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn loopuse(brep: &Brep, eu: EdgeuseId) -> Result<Option<LoopuseId>> {
    Ok(match brep.edgeuse(eu)?.owner {
        EdgeuseOwner::Loopuse(lu) => lu,
        _ => None,
    })
}

/// `GetFaceuse`: the face use of a loop edge use's loop use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuse(brep: &Brep, eu: EdgeuseId) -> Result<Option<FaceuseId>> {
    match loopuse(brep, eu)? {
        Some(lu) => Ok(brep.loopuse(lu)?.faceuse),
        None => Ok(None),
    }
}

/// `GetFace`: the face of a loop edge use's face use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a loop
/// use without face use (upstream dereferences it).
pub fn face(brep: &Brep, eu: EdgeuseId) -> Result<Option<FaceId>> {
    match loopuse(brep, eu)? {
        Some(lu) => {
            let fu = brep
                .loopuse(lu)?
                .faceuse
                .ok_or_else(|| null("GetFace: loop use without face use"))?;
            Ok(brep.faceuse(fu)?.face)
        }
        None => Ok(None),
    }
}

/// `GetShell`: the shell of a wire edge use, or of a loop edge use's face use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn shell(brep: &Brep, eu: EdgeuseId) -> Result<Option<ShellId>> {
    match brep.edgeuse(eu)?.owner {
        EdgeuseOwner::Shell(s) => Ok(s),
        EdgeuseOwner::Loopuse(Some(lu)) => loopuse_shell(brep, lu),
        EdgeuseOwner::Loopuse(None) | EdgeuseOwner::Unknown => Ok(None),
    }
}

/// `GetBrep`: the B-rep of the owning edge ([`edge_brep`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an edge
/// use without edge (upstream dereferences it).
pub fn brep(brep: &Brep, eu: EdgeuseId) -> Result<Option<&Brep>> {
    let e = brep
        .edgeuse(eu)?
        .edge
        .ok_or_else(|| null("GetBrep: edge use without edge"))?;
    edge_brep(brep, e)
}

/// `GetTolerance` (`SM_USE_OLDTOL`): the owning edge's tolerance, `SM_ZONE_TOL_3D`
/// without edge.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn tolerance(brep: &Brep, eu: EdgeuseId) -> Result<f64> {
    match brep.edgeuse(eu)?.edge {
        Some(e) => Ok(brep.edge(e)?.tolerance),
        None => Ok(ZONE_TOL_3D),
    }
}

// ---- mate and radial ------------------------------------------------------------------------

/// Shared implementation of [`mate`] (`is_mate = true`) and [`radial`] (`is_mate = false`)
/// with a single `edgeuse(eu)` and `edge(e)` lookup and branchless ring wrap-around.
fn mate_or_radial(brep: &Brep, eu: EdgeuseId, is_mate: bool) -> Result<Option<EdgeuseId>> {
    let eu_rec = brep.edgeuse(eu)?;
    let is_shell = matches!(eu_rec.owner, EdgeuseOwner::Shell(_));
    let Some(e) = eu_rec.edge else {
        return if is_shell {
            Ok(None)
        } else {
            Err(null("GetMate/GetRadial: edge use without edge"))
        };
    };
    let list = brep.edge(e)?.edgeuses.as_slice();
    let Some(&prim) = list.first() else {
        return if is_shell {
            Ok(None)
        } else {
            Err(null("GetMate/GetRadial: edge without primary edge use"))
        };
    };
    let forward = if is_shell {
        true
    } else {
        let prim_orient = if prim == eu {
            eu_rec.orientation
        } else {
            brep.edgeuse(prim)?.orientation
        };
        (prim_orient == eu_rec.orientation) == is_mate
    };
    let Some(i) = list.iter().position(|&x| x == eu) else {
        return Ok(None);
    };
    let next_i = if forward {
        if i + 1 == list.len() {
            0
        } else {
            i + 1
        }
    } else if i == 0 {
        list.len() - 1
    } else {
        i - 1
    };
    Ok(list.get(next_i).copied())
}

/// `GetMate`: the oppositely oriented edge use on the face's other side; the next
/// list member of a wire edge use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// non-wire edge use without edge or primary edge use.
pub fn mate(brep: &Brep, eu: EdgeuseId) -> Result<Option<EdgeuseId>> {
    mate_or_radial(brep, eu, true)
}

/// `GetRadial`: the oppositely oriented edge use on the adjacent face; the next
/// list member of a wire edge use.
///
/// # Errors
///
/// As [`mate`].
pub fn radial(brep: &Brep, eu: EdgeuseId) -> Result<Option<EdgeuseId>> {
    mate_or_radial(brep, eu, false)
}

/// `IsConnectedTo`: whether the edge use connects to `target` (its vertex use,
/// vertex, itself, edge, face, face use, loop, loop use, shell or region); `true` for
/// `None` and any other kind.
///
/// # Errors
///
/// Those of the queries reaching the target kind ([`face`], ...).
pub fn is_connected_to(brep: &Brep, eu: EdgeuseId, target: Option<EntityRef>) -> Result<bool> {
    // no work - no Topo
    let Some(target) = target else {
        return Ok(true);
    };
    match target {
        EntityRef::Vertexuse(vu) => Ok(vertexuse_edgeuse(brep, vu)? == Some(eu)),
        EntityRef::Vertex(v) => match vertexuse(brep, eu)? {
            Some(vu) => Ok(brep.vertexuse(vu)?.vertex == Some(v)),
            None => Ok(false),
        },
        EntityRef::Edgeuse(other) => Ok(other == eu),
        EntityRef::Edge(e) => Ok(edge(brep, eu)? == Some(e)),
        EntityRef::Face(f) => Ok(face(brep, eu)? == Some(f)),
        EntityRef::Faceuse(fu) => Ok(faceuse(brep, eu)? == Some(fu)),
        EntityRef::Loop(l) => match loopuse(brep, eu)? {
            Some(lu) => Ok(brep.loopuse(lu)?.loop_ == Some(l)),
            None => Ok(false),
        },
        EntityRef::Loopuse(lu) => Ok(loopuse(brep, eu)? == Some(lu)),
        EntityRef::Shell(s) => Ok(shell(brep, eu)? == Some(s)),
        EntityRef::Region(r) => match shell(brep, eu)? {
            Some(s) => Ok(shell_region(brep, s)? == Some(r)),
            None => Ok(false),
        },
        // arrive here when the target is an unsupported type - return TRUE
        EntityRef::Brep(_) => Ok(true),
    }
}

// ---- UV trim curves ---------------------------------------------------------------------

/// `GetUVTrimCurve`: the UV trim curve of the edge use or, when it holds none, of its
/// mate; with the edge use whose slot was read (the mate, possibly `None`, when the
/// edge use holds no curve).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`mate`] when the edge use
/// holds no curve.
pub fn uv_trim_curve(brep: &Brep, eu: EdgeuseId) -> Result<(Option<&Curve>, Option<EdgeuseId>)> {
    let r = brep.edgeuse(eu)?;
    if let Some(c) = r.uv_trim_curve.as_ref() {
        return Ok((Some(c), Some(eu)));
    }
    let m = mate(brep, eu)?;
    match m {
        Some(m) => Ok((brep.edgeuse(m)?.uv_trim_curve.as_ref(), Some(m))),
        None => Ok((None, None)),
    }
}

/// `GetDropCurveFail`: the drop-curve record of the edge use or, when it holds no UV
/// trim curve, of its mate; with the edge use whose slot was read (as
/// [`uv_trim_curve`]).
///
/// # Errors
///
/// As [`uv_trim_curve`].
pub fn drop_curve_fail(
    brep: &Brep,
    eu: EdgeuseId,
) -> Result<(Option<&DropCurveFail<ObjectHandle>>, Option<EdgeuseId>)> {
    let r = brep.edgeuse(eu)?;
    if r.uv_trim_curve.is_some() {
        return Ok((r.drop_curve_fail.as_deref(), Some(eu)));
    }
    match mate(brep, eu)? {
        Some(m) => Ok((brep.edgeuse(m)?.drop_curve_fail.as_deref(), Some(m))),
        None => Ok((r.drop_curve_fail.as_deref(), None)),
    }
}

/// `GetUVTrimCurvePointer`: the edge use's own UV trim curve slot.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn uv_trim_curve_pointer(brep: &Brep, eu: EdgeuseId) -> Result<Option<&Curve>> {
    Ok(brep.edgeuse(eu)?.uv_trim_curve.as_ref())
}

/// The UV trim curve [`set_uv_trim_curve`] is given (upstream's `pUVTrimCurve`).
#[derive(Debug, Clone)]
pub enum UvTrimCurveArg {
    /// `NULL`: remove the attached curve.
    Null,
    /// The curve already attached (`GetUVTrimCurve()`); `NULL` when none is.
    Current,
    /// A new curve; ownership passes to the edge use.
    New(Box<Curve>),
}

/// The handle a drop-curve record keeps for the edge use's B-rep (`GetBrep()`).
pub fn brep_handle(b: &Brep, eu: EdgeuseId) -> Result<Option<ObjectHandle>> {
    Ok(brep(b, eu)?.map(|x| ObjectHandle {
        kind: ObjectKind::Other,
        key: x.key(),
    }))
}

pub fn invalidate_face_tree(b: &Brep, eu: EdgeuseId) -> Result<()> {
    let Some(faceuse) = faceuse(b, eu)? else {
        return Ok(());
    };
    let Some(face) = faceuse_face(b, faceuse)? else {
        return Ok(());
    };
    if let Some(surface) = b.face(face)?.surface.as_ref() {
        // A tree under construction installs and reads these trims in one
        // build. An older stored tree must be invalidated even in that scope.
        if !b.is_surface_owner_cleared(face) || !surface.trim_cache_in_use() {
            surface.mark_trim_cache_face_modified();
        }
    }
    Ok(())
}

/// `SetUVTrimCurve`: attaches `curve` to the [`OrientType::Same`] member of the
/// mated pair (to the edge use itself without mate), stores a copy of
/// `drop_curve_fail` beside it, resets both vertex uses' vertex/face gaps, and raises
/// the edge tolerance to `2 * max_dist_to_surface` unless the B-rep only validates.
/// The curve attached before is removed: dropped with `delete_old`, else returned.
/// When `curve` is the attached curve (or both are `NULL`) nothing changes except the
/// attached drop-curve record, which takes `drop_curve_fail` (whose B-rep is set).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null (no edge, primary edge use, vertex use or B-rep);
/// [`SolidError::Unported`] when growing the edge tolerance must grow a vertex
/// tolerance (`SmVertex::SetTolerance`, unit `topology.vertex`).
pub fn set_uv_trim_curve(
    b: &mut Brep,
    eu: EdgeuseId,
    curve: UvTrimCurveArg,
    max_dist_to_surface: f64,
    delete_old: bool,
    drop_curve_fail: Option<&mut DropCurveFail<ObjectHandle>>,
) -> Result<Option<Curve>> {
    let mate_eu = mate(b, eu)?;
    set_uv_trim_curve_with_mate(
        b,
        eu,
        mate_eu,
        curve,
        max_dist_to_surface,
        delete_old,
        drop_curve_fail,
    )
}

/// [`set_uv_trim_curve`] with an already-resolved `mate_eu = mate(b, eu)?`, avoiding a
/// redundant mate lookup.
pub fn set_uv_trim_curve_with_mate(
    b: &mut Brep,
    eu: EdgeuseId,
    mate_eu: Option<EdgeuseId>,
    curve: UvTrimCurveArg,
    max_dist_to_surface: f64,
    delete_old: bool,
    drop_curve_fail: Option<&mut DropCurveFail<ObjectHandle>>,
) -> Result<Option<Curve>> {
    // locals: reuse `mate_eu` instead of calling `uv_trim_curve(b, eu)` (which resolves
    // `mate(b, eu)` a second time when `eu` holds no trim).
    let eu_has_trim = b.edgeuse(eu)?.uv_trim_curve.is_some();
    let (old_present, old_slot) = if eu_has_trim {
        (true, Some(eu))
    } else if let Some(m) = mate_eu {
        (b.edgeuse(m)?.uv_trim_curve.is_some(), Some(m))
    } else {
        (false, None)
    };
    let fail_slot = if eu_has_trim {
        eu
    } else {
        mate_eu.unwrap_or(eu)
    };

    // no work - pUVTrimCurve already saved
    let same = match &curve {
        UvTrimCurveArg::Null => !old_present,
        UvTrimCurveArg::Current => true,
        UvTrimCurveArg::New(_) => false,
    };
    if same {
        // when given a DropCurveFail - update the current DropCurveFail values
        if let Some(f) = drop_curve_fail {
            f.brep = brep_handle(b, eu)?;
            if let Some(old) = b.edgeuse_mut(fail_slot)?.drop_curve_fail.as_deref_mut() {
                old.assign(f);
            }
            // else: upstream copies it into a local that is never stored
        }
        return Ok(None);
    }
    // Installing a missing trim does not replace geometry a completed tree
    // read. It can also happen on a validation copy sharing the cache slot.
    if old_present {
        for member in [Some(eu), mate_eu].into_iter().flatten() {
            invalidate_face_tree(b, member)?;
        }
    }
    let new_curve = match curve {
        UvTrimCurveArg::New(c) => Some(*c),
        UvTrimCurveArg::Null | UvTrimCurveArg::Current => None,
    };

    // take the old UVTrimCurve off; delete it when asked
    let mut detached = None;
    if old_present {
        if let Some(slot) = old_slot {
            let old = b.edgeuse_mut(slot)?.uv_trim_curve.take();
            if !delete_old {
                detached = old;
            }
        }
    }

    // delete oldDropCurveFail and clear old UVTrimCurve pointers
    for x in [Some(eu), mate_eu].into_iter().flatten() {
        let r = b.edgeuse_mut(x)?;
        r.uv_trim_curve = None;
        r.drop_curve_fail = None;
    }

    // A new UVTrimCurve can change a Vertexuse UV point. So clear the old VertexFaceGaps.
    for x in [Some(eu), mate_eu].into_iter().flatten() {
        let vu = b
            .edgeuse(x)?
            .vertexuse
            .ok_or_else(|| null("SetUVTrimCurve: edge use without vertex use"))?;
        b.vertexuse_mut(vu)?.vertex_face_gap.reset();
    }

    // if given a New UVTrimCurve - save it
    if let Some(mut c) = new_curve {
        // `new SmDropCurveFail(*pOptDropCurveFail)`: the copy constructor copies the
        // UV curves only with a context, as `operator=`
        let copy = drop_curve_fail.map(|f| {
            let mut c = DropCurveFail::default();
            c.assign(f);
            Box::new(c)
        });
        let holder = match mate_eu {
            Some(m) => {
                if b.edgeuse(eu)?.orientation == OrientType::Same {
                    eu
                } else {
                    m
                }
            }
            // a UVTrimCurve is being temporarily placed onto a standalone Edgeuse
            None => eu,
        };
        // pUVTrimCurve->SetOwner(holder), under the B-rep's naming (a UV trim curve
        // notifies nothing)
        let _ = c.set_owner(Some(owner_ref_in(b, holder)), None);
        let r = b.edgeuse_mut(holder)?;
        r.uv_trim_curve = Some(c);
        r.drop_curve_fail = copy;

        // if only validating, then do not allow tolerances to change
        let validate_only = brep(b, eu)?
            .ok_or_else(|| null("SetUVTrimCurve: edge use without B-rep"))?
            .validate_only();
        if !validate_only {
            const TOL_FACTOR: f64 = 2.0;
            let e = edge(b, eu)?.ok_or_else(|| null("SetUVTrimCurve: edge use without edge"))?;
            let curr_tol = b.edge(e)?.tolerance;
            if curr_tol < TOL_FACTOR * max_dist_to_surface {
                crate::topology::edge::set_tolerance(
                    b,
                    e,
                    TOL_FACTOR * max_dist_to_surface,
                    true,
                    true,
                )?;
            }
        }
    }
    Ok(detached)
}

/// The identity edge use `eu` of `b` owns geometry under ([`Brep::owner_identity`]:
/// for a [`NamingScheme::Caller`](crate::topology::NamingScheme::Caller) B-rep the key recorded for it, else its notification
/// identity, the identity `check_brep` checks the owner against), a B-rep that
/// records no scheme included: upstream `SetUVTrimCurve` always owns the
/// new curve by its holder (`pUVTrimCurve->SetOwner(eu)`), so leaving it without owner
/// would differ from upstream for every B-rep made by `Brep::new`
/// (finding `topology.edgeuse_p1--uv-trim-owner-under-unknown-naming`); the
/// arena scheme names edge uses alike (`Brep::use_arena_naming` rebinds their trims).
pub fn owner_ref_in(b: &Brep, eu: EdgeuseId) -> ObjectRef {
    b.owner_identity(EntityRef::Edgeuse(eu))
}

/// `DeleteUVTrimCurve`: `SetUVTrimCurve(NULL, 0.0, TRUE, NULL)`.
///
/// # Errors
///
/// As [`set_uv_trim_curve`].
pub fn delete_uv_trim_curve(b: &mut Brep, eu: EdgeuseId) -> Result<()> {
    set_uv_trim_curve(b, eu, UvTrimCurveArg::Null, 0.0, true, None).map(|_| ())
}

// ---- gaps -------------------------------------------------------------------------------

/// The status of a gap calculation the `Get*Gap` callers ignore: a failed routine
/// ([`SolidError::is_failed_routine`]) or an NLib failure is dropped; every other error
/// propagates, among them [`SolidError::Unported`], [`SolidError::InvalidInput`] (a null
/// pointer upstream dereferences) and [`SolidError::NotFound`].
pub fn ignore_status<T>(r: Result<T>) -> Result<()> {
    match r {
        Err(e) if e.is_failed_routine() || e.is_nurbs_failure() => Ok(()),
        Err(e) => Err(e),
        Ok(_) => Ok(()),
    }
}

/// `GetMaxEdgeFaceGap`: the cached largest edge/face gap of a loop edge use
/// (calculated first when `force_calc` or not cached); `None` for other edge uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::Unported`] and
/// [`SolidError::InvalidInput`] from the calculation (its status is ignored, as
/// upstream).
pub fn max_edge_face_gap(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    force_calc: bool,
) -> Result<Option<EdgeFaceGap>> {
    // no work - no Gap
    if !has_edge_face_gap(b, eu)? {
        return Ok(None);
    }
    if force_calc || !b.edgeuse(eu)?.max_edge_face_gap.is_init() {
        ignore_status(calc_max_edge_face_gap(k, b, eu, true))?;
    }
    Ok(Some(b.edgeuse(eu)?.max_edge_face_gap))
}

/// [`max_edge_face_gap`] without `force_calc` of an edge use whose gap is already cached
/// ([`is_max_edge_face_gap_init`]): the cached gap, read without calculating anything, so
/// it needs only the B-rep to read. `None` for edge uses without an edge/face gap.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn cached_max_edge_face_gap(b: &Brep, eu: EdgeuseId) -> Result<Option<EdgeFaceGap>> {
    if !has_edge_face_gap(b, eu)? {
        return Ok(None);
    }
    Ok(Some(b.edgeuse(eu)?.max_edge_face_gap))
}

/// `CalcMaxEdgeFaceGap`: the largest gap between the edge's curve and the face's
/// surface (the longest sample of an `SmCrvSrfGapFunction` with 20 samples over the
/// edge interval), cached on the edge use and its mate when `cache` (the caches are
/// reset first). Non-loop edge uses have no such gap: the reset gap is returned.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null (no face, edge, curve or surface); `SM_ERR` for a
/// degenerate edge interval; those of [`GapFunction::max_gap_sample`] and
/// [`EdgeFaceGap::set`] ([`SolidError::Unported`]: the surface drop).
pub fn calc_max_edge_face_gap(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    cache: bool,
) -> Result<EdgeFaceGap> {
    // init output
    let out = EdgeFaceGap::new();

    // Get Mate (Mates share the same gaps)
    let mate_eu = mate(b, eu)?;

    // when asked - clear cache
    if cache {
        b.edgeuse_mut(eu)?.max_edge_face_gap.reset();
        if let Some(m) = mate_eu {
            b.edgeuse_mut(m)?.max_edge_face_gap.reset();
        }
    }

    // no work - no VertexEdge Gap
    if !has_edge_face_gap(b, eu)? {
        return Ok(out);
    }

    // Locals for Edge/UVTrimCurve gap calc
    let e = edge(b, eu)?.ok_or_else(|| null("CalcMaxEdgeFaceGap: edge use without edge"))?;
    let f = face(b, eu)?.ok_or_else(|| null("CalcMaxEdgeFaceGap: edge use without face"))?;

    // avoid infinite loop - don't call SmTol::GetXSectTol3d(pEdge,pFace); the context
    // tolerance is only used for the gap function
    let xsect_tol = context_xsect_tol_3d(k, None, SmallTopoType::NormalSize);

    // construct gap function
    let interval = b.edge(e)?.interval;
    if interval.min() == interval.max() {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::DegenerateEdgeInterval,
        ));
    }
    // (not upstream: a round's rail on its own face is bounded by the net's certificate,
    // with no drop onto the exact definition, [`blend_rail_gap`])
    if let Some(rail) = blend_rail_gap(k, b, eu)? {
        let gap = EdgeFaceGap {
            gap_3d: rail.gap_3d,
            edgeuse: Some(eu),
            edge_t: rail.edge_t,
            face_uv: rail.face_uv,
        };
        if cache {
            b.edgeuse_mut(eu)?.max_edge_face_gap = gap;
            if let Some(m) = mate_eu {
                let r = b.edgeuse_mut(m)?;
                r.max_edge_face_gap = gap;
                r.max_edge_face_gap.set_edgeuse(Some(m));
            }
        }
        return Ok(gap);
    }
    // (not upstream: the sample is a function of the edge's curve and interval, the surface
    // and the kernel's tolerances, so one taken of the same content before, by the fit
    // tolerance or the model check, is taken again from the kernel's memo, #20158)
    let key = crate::topology::edgeuse::p3::gap_sample_key(k, b, e, f)?;
    let memo = || {
        k.caches
            .fit_gap_memo
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    };
    let remembered = key.and_then(|key| memo().sample(key));
    let (edge_t, face_uv) = if let Some(at) = remembered {
        at
    } else {
        let curve = b
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| null("CalcMaxEdgeFaceGap: edge without curve"))?;
        let surface = b
            .face(f)?
            .surface
            .as_ref()
            .ok_or_else(|| null("CalcMaxEdgeFaceGap: face without surface"))?;
        let at = max_gap_sample_at(k, xsect_tol, curve, &interval, surface)?;
        if let Some(key) = key {
            memo().insert_sample(key, at);
        }
        at
    };

    // set Edge/Face gap - assigns m_pEdgeuse, m_dEdgeT and m_sFaceUV and computes the
    // gap
    let gap = EdgeFaceGap::with(k, b, Some(eu), edge_t, Some(face_uv))?;
    if cache {
        b.edgeuse_mut(eu)?.max_edge_face_gap = gap;
        // keep Mate gaps current
        if let Some(m) = mate_eu {
            let r = b.edgeuse_mut(m)?;
            r.max_edge_face_gap = gap;
            r.max_edge_face_gap.set_edgeuse(Some(m));
        }
    }

    // all done
    Ok(gap)
}

/// A round's rail on its own face, bounded by the net's certificate ([`blend_rail_gap`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlendRailGap {
    /// A bound of the distance from every point of the edge's curve over its interval to the
    /// face's exact surface: the net's bound (the one the kernel holds it to) plus the curve's
    /// proved distance from the net's row.
    pub gap_3d: f64,
    /// The middle of the edge's interval, the parameter the gap names.
    pub edge_t: f64,
    /// The rail's point of the face's parameters at `edge_t`.
    pub face_uv: Point2,
}

/// Not upstream: the edge/face gap of `eu` without sampling, where its face is a procedural
/// blend and its trim is an iso line of the blend's net on a boundary row (a round's rail on
/// its round: the build makes the rail that row and its trim the iso line). The gap is then at
/// most the row's certified bound plus how far the edge's curve is from the row
/// ([`crate::surface::procedural_blend::ProceduralBlend::rail_distance`]), every rounding
/// included, where [`calc_max_edge_face_gap`] drops every point it samples onto the exact
/// definition (a station solve each, two per span of the rail).
///
/// The bound is taken only where it decides what the sampled gap decides: within the B-rep's
/// tolerance, and `gap gain` times it below the edge's tolerance. A gap within those is one
/// every reader of the gap treats as the sampled one (the check and the healer compare it with
/// the edge's tolerance; the fit tolerance and a fillet's approximation tolerance take the
/// B-rep's tolerance or the edge's for any gap under them), and the sampled gap is never above
/// it. Elsewhere `None`, and the gap is sampled as before.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; a cancel and an empty fuel tank.
pub fn blend_rail_gap(k: &Kernel, b: &Brep, eu: EdgeuseId) -> Result<Option<BlendRailGap>> {
    use crate::nurbs::b_spline_surface::SurfParamType;
    use crate::surface::surface::SurfaceKind;
    if !has_edge_face_gap(b, eu)? {
        return Ok(None);
    }
    let (Some(e), Some(f)) = (edge(b, eu)?, face(b, eu)?) else {
        return Ok(None);
    };
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    let SurfaceKind::ProceduralBlend(blend) = surface.kind() else {
        return Ok(None);
    };
    let record = b.edge(e)?;
    let interval = record.interval;
    let (t0, t1) = (interval.min(), interval.max());
    if t0 >= t1 || !t0.is_finite() || !t1.is_finite() {
        return Ok(None);
    }
    let Some(crate::curve::curve::CurveKind::BSpline(curve)) =
        record.curve.as_ref().map(Curve::kind)
    else {
        return Ok(None);
    };
    // the row the trim runs along: every control point of the trim at one end of the net's
    // domain in u or in v, to a millionth of a millionth of the domain (the trim only names the
    // row; what is proved is how far the edge's curve is from that row, whatever the trim)
    let Some(trim) = uv_trim_curve(b, eu)?.0 else {
        return Ok(None);
    };
    let trim = match trim.kind() {
        crate::curve::curve::CurveKind::BSpline(c) => c,
        crate::curve::curve::CurveKind::Line(l) => l.base(),
        _ => return Ok(None),
    };
    let Ok(points) = trim.control_points() else {
        return Ok(None);
    };
    let domain = blend.net.natural_uv_domain();
    let row = |lo: f64, hi: f64, at: &dyn Fn(&crate::nurbs::math::CPoint) -> f64| {
        let near = 1e-12 * (hi - lo).abs();
        [lo, hi]
            .into_iter()
            .find(|&end| !points.is_empty() && points.iter().all(|p| (at(p) - end).abs() <= near))
    };
    let (constant, at) = if let Some(at) = row(domain.min().y, domain.max().y, &|p| p.y) {
        (SurfParamType::V, at)
    } else if let Some(at) = row(domain.min().x, domain.max().x, &|p| p.x) {
        (SurfParamType::U, at)
    } else {
        return Ok(None);
    };
    let Some(gap_3d) = blend.rail_distance(curve, [t0, t1], constant, at)? else {
        return Ok(None);
    };
    let decides =
        gap_3d <= b.tolerance() && crate::geom::tol::gap_gain(k) * gap_3d < record.tolerance;
    if !decides {
        return Ok(None);
    }
    let edge_t = 0.5 * (t0 + t1);
    let face_uv = match constant {
        SurfParamType::V => Point2::new(edge_t, at),
        _ => Point2::new(at, edge_t),
    };
    Ok(Some(BlendRailGap {
        gap_3d,
        edge_t,
        face_uv,
    }))
}

/// The largest-gap sample (edge parameter, face parameters) of `curve` over `interval` on
/// `surface`: the longest of an `SmCrvSrfGapFunction` with 20 samples, as
/// [`calc_max_edge_face_gap`] takes it.
pub fn max_gap_sample_at(
    k: &Kernel,
    xsect_tol: f64,
    curve: &Curve,
    interval: &Extent1d,
    surface: &Surface,
) -> Result<(f64, Point2)> {
    let mut gf = GapFunction::crv_srf(xsect_tol, curve, interval, surface, 20);
    // get max gap sample - forces lazy evaluation
    let sample = *gf.max_gap_sample(k, false)?;
    Ok((sample.this_param().x, sample.other_param()))
}

// ---- face uses --------------------------------------------------------------------------

/// `SmFaceuse::GetShell`: the owning shell.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuse_shell(b: &Brep, fu: FaceuseId) -> Result<Option<ShellId>> {
    Ok(b.faceuse(fu)?.shell)
}

/// `SmFaceuse::GetFace`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuse_face(b: &Brep, fu: FaceuseId) -> Result<Option<FaceId>> {
    Ok(b.faceuse(fu)?.face)
}

/// `SmFaceuse::GetLoopuses`: all loop uses; with `target_loops_only`, the outer loop
/// use (`target_loops` `None` or empty) or the uses of `target_loops` on this face use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// target loop without loop use or other loop use (upstream dereferences them).
pub fn faceuse_loopuses(
    b: &Brep,
    fu: FaceuseId,
    target_loops_only: bool,
    target_loops: Option<&[LoopId]>,
) -> Result<Vec<LoopuseId>> {
    let list = &b.faceuse(fu)?.loopuses;
    if !target_loops_only {
        // include all loopuses branch
        return Ok(list.clone());
    }
    let loops = match target_loops {
        Some(l) if !l.is_empty() => l,
        // Only use OuterLoop branch
        _ => return Ok(list.first().copied().into_iter().collect()),
    };
    // Use given Loops branch
    let mut out = Vec::new();
    for &l in loops {
        let lu = b
            .loop_(l)?
            .loopuse
            .ok_or_else(|| null("GetLoopuses: loop without loop use"))?;
        if b.loopuse(lu)?.faceuse == Some(fu) {
            out.push(lu);
            continue;
        }
        let other = b
            .loopuse(lu)?
            .mate
            .ok_or_else(|| null("GetLoopuses: loop use without other loop use"))?;
        if b.loopuse(other)?.faceuse == Some(fu) {
            out.push(other);
        }
    }
    Ok(out)
}

// ---- file-static helpers ------------------------------------------------------------------

/// `sm_CalcDistAndDev`: for a point dropped onto a surface, its distance along the
/// surface normal and its deviation in the normal plane (`want_dev`), or the
/// solution's value as the distance (without `want_dev`). Both are `-1` when the
/// solution's first object is not a surface or the normal is undefined. `surface_of`
/// resolves a surface handle.
///
/// # Errors
///
/// [`SolidError::Unported`] from the surface evaluations. Their other failures give no
/// distance (`-1`, as the fork, tangency-labs/smlib 666242b; WR-264), where upstream
/// measures from unset derivatives or a failed normal.
pub fn calc_dist_and_dev<'s, O: SolutionObject>(
    k: &Kernel,
    pt: Point3,
    sol: &Solution<O>,
    surface_of: impl FnOnce(O) -> Option<&'s Surface>,
    want_dev: bool,
) -> Result<(f64, Option<f64>)> {
    if !want_dev {
        return Ok((sol.start.solution_value, None));
    }

    // pDev is not Null.
    let mut dist = -1.0;
    let mut dev = -1.0;

    let srf = sol
        .objects
        .first()
        .copied()
        .flatten()
        .filter(|o| o.kind().is_kind_of(ObjectKind::Surface))
        .and_then(surface_of);
    let Some(srf) = srf else {
        return Ok((dist, Some(dev)));
    };

    // Find distance (along surface normal) and deviation (in normal plane).
    let [u, v, ..] = sol.start.parameters;
    let uv = Point2::new(u, v);
    let derivs = evaluate_1st_derivatives(k, srf, uv, Side::Left, Side::Left);
    // tangency-labs/smlib 666242b: no distance without the derivatives
    let Some((s_pt, s_su, s_sv)) = crate::error::ignored(derivs)? else {
        return Ok((dist, Some(dev)));
    };

    let mut norm = s_su.cross(s_sv);
    let mag = norm.length();
    if mag > EFF_ZERO {
        norm /= mag;
    } else {
        let n = srf.evaluate_normal(k, uv, Side::Left, Side::Left);
        // tangency-labs/smlib 666242b: no distance without the normal
        let Some(n) = crate::error::ignored(n)? else {
            return Ok((dist, Some(dev)));
        };
        norm = n;
        if norm.length() < 0.5 {
            return Ok((dist, Some(dev)));
        }
    }

    let diff = pt - s_pt;
    let dot = diff.dot(norm);
    dist = dot.abs();

    let d3d_dist = diff.length();

    // Pythagorean:
    dev = if dist >= d3d_dist {
        0.0 // (Shouldn't happen, just a check for Sqrt.)
    } else {
        crate::geom::vector3d::sqrt(d3d_dist * d3d_dist - dist * dist)
    };

    Ok((dist, Some(dev)))
}

/// `sm_AreSeamCurves`: whether two UV curves represent a surface seam: always when
/// `DropCurve` made them, else when their natural intervals agree with each other
/// and, to 1% of its length, with the edge domain.
#[must_use]
pub fn are_seam_curves(
    uv_curves: &[&Curve],
    edge_domain: &Extent1d,
    drop_curve_called: bool,
) -> bool {
    let [c1, c2] = uv_curves else {
        return false;
    };

    if drop_curve_called {
        return true; // DropCurve() will never return two curves except for seams.
    }

    // Check curve domains.
    let dom1 = c1.natural_interval();
    let dom2 = c2.natural_interval();
    if dom1.are_same(&dom2) {
        // The check vs. the Edge domain can have a little slop?  Say 1%.
        let tol = edge_domain.length() / 100.0;
        if dom1.are_equal(edge_domain, tol) {
            return true;
        }
    }
    false
}
