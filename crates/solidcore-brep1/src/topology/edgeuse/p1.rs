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
pub(crate) use ::solidcore_geometry4::topology::edgeuse::p1::*;
pub(crate) use ::solidcore_geometry6::topology::edgeuse::p1::*;
pub(crate) use ::solidcore_geometry8::topology::edgeuse::p1::*;
use crate::methods::*;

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
const OP_STEP: &str = "topology::edgeuse::p1::FindStepOff::evaluate";

/// `SmEdgeuse_TYPE` (`TOPO_BASE_TYPE + 5`).
pub const TYPE: i64 = 16005;
/// `SmEdgeuse::GetTypeString`.
pub const TYPE_STRING: &str = "SmEdgeuse_TYPE";
/// `SmEdgeuse::GetClassString`.
pub const CLASS_STRING: &str = "SmEdgeuse";

/// `SmFaceuse_TYPE` (`TOPO_BASE_TYPE + 22`).
pub const FACEUSE_TYPE: i64 = 16022;
/// `SmFaceuse::GetTypeString`.
pub const FACEUSE_TYPE_STRING: &str = "SmFaceuse_TYPE";
/// `SmFaceuse::GetClassString`.
pub const FACEUSE_CLASS_STRING: &str = "SmFaceuse";

/// `SmOwningTopology_TYPE` (`TOPO_BASE_TYPE + 10`).
pub const OWNING_TOPOLOGY_TYPE: i64 = crate::topology::proto_topology::p1::owning_topology::TYPE;

/// `SmEdgeuse::IsKindOf`: [`TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    if t == TYPE {
        true
    } else {
        topo::is_kind_of(t)
    }
}

/// `SmOwningTopology::IsKindOf` (unit `topology.proto_topology_p1`):
/// [`OWNING_TOPOLOGY_TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn owning_topology_is_kind_of(t: i64) -> bool {
    crate::topology::proto_topology::p1::owning_topology::is_kind_of(t)
}

/// `SmFaceuse::IsKindOf`: [`FACEUSE_TYPE`], then the `SmOwningTopology` chain.
#[must_use]
pub const fn faceuse_is_kind_of(t: i64) -> bool {
    if t == FACEUSE_TYPE {
        true
    } else {
        owning_topology_is_kind_of(t)
    }
}

// ---- co-ported accessors of other units ---------------------------------------------------

/// Position of `eu` on its edge's edge use list with that list, `None` when the edge
/// use is on no list.
fn list_of(brep: &Brep, eu: EdgeuseId) -> Result<Option<(usize, &[EdgeuseId])>> {
    let Some(e) = brep.edgeuse(eu)?.edge else {
        return Ok(None);
    };
    let list = brep.edge(e)?.edgeuses.as_slice();
    Ok(list.iter().position(|&x| x == eu).map(|i| (i, list)))
}

/// `SmTopology::GetNext` of an edge use: the next member of its edge's circular edge
/// use list (CO-PORTED list link of unit `topology.topology`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn edgeuse_next(brep: &Brep, eu: EdgeuseId) -> Result<Option<EdgeuseId>> {
    Ok(list_of(brep, eu)?.and_then(|(i, list)| list.get((i + 1) % list.len()).copied()))
}

/// `SmTopology::GetLast` of an edge use: the previous member of its edge's circular
/// edge use list (CO-PORTED list link of unit `topology.topology`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn edgeuse_last(brep: &Brep, eu: EdgeuseId) -> Result<Option<EdgeuseId>> {
    Ok(list_of(brep, eu)?
        .and_then(|(i, list)| list.get((i + list.len() - 1) % list.len()).copied()))
}

/// `SmEdge::IsLamina` (CO-PORTED from unit `topology.edge`): two edge uses, the
/// first a loop edge use (an edge on the boundary of one face).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn edge_is_lamina(brep: &Brep, edge: EdgeId) -> Result<bool> {
    let list = &brep.edge(edge)?.edgeuses;
    if list.len() != 2 {
        return Ok(false);
    }
    let Some(&first) = list.first() else {
        return Ok(false);
    };
    is_loop_edgeuse(brep, first)
}

/// `SetOrientation`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn set_orientation(brep: &mut Brep, eu: EdgeuseId, orientation: OrientType) -> Result<()> {
    brep.edgeuse_mut(eu)?.orientation = orientation;
    Ok(())
}

/// `GetCCWEdgeuse`: the counter-clockwise loop neighbour.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn ccw_edgeuse(brep: &Brep, eu: EdgeuseId) -> Result<Option<EdgeuseId>> {
    Ok(brep.edgeuse(eu)?.ccw)
}

/// `HasEdgeCCWEdgeGap`: [`is_loop_edgeuse`].
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn has_edge_ccw_edge_gap(brep: &Brep, eu: EdgeuseId) -> Result<bool> {
    is_loop_edgeuse(brep, eu)
}

/// `IsStrut`: a loop edge use whose radial partner is its clockwise neighbour (the
/// edge does not connect at this end).
///
/// # Errors
///
/// As [`radial`].
pub fn is_strut(brep: &Brep, eu: EdgeuseId) -> Result<bool> {
    let r = brep.edgeuse(eu)?;
    if matches!(r.owner, EdgeuseOwner::Loopuse(_)) {
        let cw = r.cw;
        return Ok(radial(brep, eu)? == cw);
    }
    Ok(false)
}

/// `GetCornerMateEdgeuse`: the loop neighbour sharing `vertex`: the clockwise one when
/// the edge use starts there, the counter-clockwise one when its mate does; `None`
/// otherwise and for a non-loop edge use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// missing vertex use or mate upstream dereferences.
pub fn corner_mate_edgeuse(
    brep: &Brep,
    eu: EdgeuseId,
    vertex: Option<VertexId>,
) -> Result<Option<EdgeuseId>> {
    if !is_loop_edgeuse(brep, eu)? {
        return Ok(None);
    }
    let r = brep.edgeuse(eu)?;
    let vu = r
        .vertexuse
        .ok_or_else(|| null("GetCornerMateEdgeuse: edge use without vertex use"))?;
    if brep.vertexuse(vu)?.vertex == vertex {
        return Ok(r.cw);
    }
    let m = mate(brep, eu)?.ok_or_else(|| null("GetCornerMateEdgeuse: edge use without mate"))?;
    let mvu = brep
        .edgeuse(m)?
        .vertexuse
        .ok_or_else(|| null("GetCornerMateEdgeuse: mate without vertex use"))?;
    if brep.vertexuse(mvu)?.vertex == vertex {
        return Ok(r.ccw);
    }
    Ok(None)
}

/// The curve and drop-curve record [`set_member_uv_trim_curve`] replaced.
pub type ReplacedUvTrimCurve = (Option<Curve>, Option<Box<DropCurveFail<ObjectHandle>>>);

/// `SetMemberUVTrimCurve`: places `curve` (and `drop_curve_fail` when given) on the
/// [`OrientType::Same`] member of the mated pair (this edge use when it is the `SAME`
/// one, else its mate) and makes that member the curve's owner. Replacing a
/// trim invalidates the face tree. Returns what the slots held.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] when the
/// owner is a missing mate (upstream dereferences it); those of [`mate`].
pub fn set_member_uv_trim_curve(
    b: &mut Brep,
    eu: EdgeuseId,
    mut curve: Curve,
    drop_curve_fail: Option<DropCurveFail<ObjectHandle>>,
) -> Result<ReplacedUvTrimCurve> {
    let owner = if b.edgeuse(eu)?.orientation == OrientType::Same {
        eu
    } else {
        mate(b, eu)?.ok_or_else(|| null("SetMemberUVTrimCurve: edge use without mate"))?
    };
    if b.edgeuse(owner)?.uv_trim_curve.is_some() {
        invalidate_face_tree(b, owner)?;
    }
    // pUVTrimCurve->SetOwner(pOwner), under the B-rep's naming (a UV trim curve notifies
    // nothing), as `set_uv_trim_curve`
    let _ = curve.set_owner(Some(owner_ref_in(b, owner)), None);
    let r = b.edgeuse_mut(owner)?;
    let old_curve = r.uv_trim_curve.replace(curve);
    let old_fail = match drop_curve_fail {
        Some(f) => r.drop_curve_fail.replace(Box::new(f)),
        None => None,
    };
    Ok((old_curve, old_fail))
}

/// `GetEdgeCCWEdgeGap`: the cached gap between a loop edge use's end and its
/// counter-clockwise neighbour's start (calculated first when `force_calc` or not
/// cached); `None` for other edge uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::Unported`] and
/// [`SolidError::InvalidInput`] from the calculation (its status is ignored, as
/// upstream).
pub fn edge_ccw_edge_gap(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    force_calc: bool,
) -> Result<Option<EdgeEdgeGap>> {
    // no work - no gap
    if !has_edge_ccw_edge_gap(b, eu)? {
        return Ok(None);
    }
    if force_calc || !b.edgeuse(eu)?.edge_ccw_edge_gap.is_init() {
        ignore_status(calc_edge_ccw_edge_gap(k, b, eu, false, true))?;
    }
    Ok(Some(b.edgeuse(eu)?.edge_ccw_edge_gap))
}

/// Not upstream: a largest-gap sample [`calc_max_edge_face_gap`] takes of an edge on a
/// procedural blend's face, detached from its B-rep so another kernel can take it
/// ([`blend_gap_samples`]). It holds evaluation copies of the edge's curve and the face's
/// surface ([`Curve::clone_for_evaluation`], [`Surface::clone_for_evaluation`] keeping the
/// surface's definition): the exact geometry, owners and tolerances the sample and its memo key
/// read.
pub struct BlendGapSample {
    curve: Curve,
    interval: Extent1d,
    surface: std::sync::Arc<Surface>,
}

impl BlendGapSample {
    /// Takes the sample on `k` and keeps it in `k`'s memo of edge/face gap samples under the key
    /// [`calc_max_edge_face_gap`] reads (`SharedMemos`' fit gaps): a check on a kernel sharing that
    /// memo then takes it from there. Nothing is taken where `k` has no key for it (its memo is
    /// off) or already holds it.
    ///
    /// The sample is a function of what its key names: the curve and interval, the surface and its
    /// face's tolerance, and the kernel's inputs. So it is the same on any kernel, at any time,
    /// as [`calc_max_edge_face_gap`] would take it in the check.
    ///
    /// # Errors
    ///
    /// Those of the gap function's evaluation ([`GapFunction::max_gap_sample`]); nothing is
    /// kept then.
    pub fn take(&self, k: &Kernel) -> Result<()> {
        let Some(key) = crate::topology::edgeuse::p3::gap_sample_key_of(
            k,
            &self.curve,
            &self.interval,
            &self.surface,
        ) else {
            return Ok(());
        };
        let memo = || {
            k.caches
                .fit_gap_memo
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
        };
        if memo().sample(key).is_some() {
            return Ok(());
        }
        let xsect_tol = context_xsect_tol_3d(k, None, SmallTopoType::NormalSize);
        let at = max_gap_sample_at(k, xsect_tol, &self.curve, &self.interval, &self.surface)?;
        memo().insert_sample(key, at);
        Ok(())
    }
}

/// Not upstream: the largest-gap samples [`calc_max_edge_face_gap`] would take, in a check of
/// `b` at `level` (`stitched`: a stitch's body's scope), of the edges on its procedural blend
/// faces: one per memo key, in the order of `b`'s faces and their edge uses. Each sample drops
/// every point of an edge onto the blend's exact definition, so a round's long rails cost a check
/// most of its time; the samples are independent of one another and of the B-rep, so a caller may
/// take them side by side on other kernels sharing `k`'s memos ([`BlendGapSample::take`]) before
/// the check, which then reads each one from the memo. Left out, as the check leaves them: a
/// sample `k`'s memo holds, an edge use whose gap the B-rep already stores
/// ([`is_max_edge_face_gap_init`]), and a face the check's memo would find clean
/// ([`crate::geom::check_memo`]). Edges on other faces are left to the check: their samples are
/// cheap.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of copying the geometry
/// ([`Surface::clone_for_evaluation`]).
pub fn blend_gap_samples(
    k: &Kernel,
    b: &Brep,
    level: u8,
    stitched: bool,
) -> Result<Vec<BlendGapSample>> {
    let blends: Vec<FaceId> = b
        .face_list()
        .iter()
        .copied()
        .filter(|&f| {
            b.face(f)
                .ok()
                .and_then(|r| r.surface.as_ref())
                .is_some_and(|s| {
                    matches!(
                        s.kind(),
                        crate::surface::surface::SurfaceKind::ProceduralBlend(_)
                    )
                })
        })
        .collect();
    if blends.is_empty() {
        return Ok(Vec::new());
    }
    let clean = crate::geom::check_memo::clean_faces_before_check(k, b, &blends, level, stitched);
    // the samples to take, by face, before anything is copied
    let mut wanted: Vec<(FaceId, Vec<EdgeId>)> = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for &f in blends.iter().filter(|f| !clean.contains(f)) {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        let Some(fu) = crate::topology::face::p2::upward_faceuse(b, f)? else {
            continue;
        };
        let mut edges = Vec::new();
        for eu in faceuse_edgeuses(b, fu, false, None)? {
            if !has_edge_face_gap(b, eu)?
                || is_max_edge_face_gap_init(b, eu)?
                || face(b, eu)? != Some(f)
                || blend_rail_gap(k, b, eu)?.is_some()
            {
                continue;
            }
            let Some(e) = edge(b, eu)? else {
                continue;
            };
            let record = b.edge(e)?;
            let interval = record.interval;
            let Some(curve) = record.curve.as_ref() else {
                continue;
            };
            if interval.min() == interval.max() {
                continue;
            }
            let Some(key) =
                crate::topology::edgeuse::p3::gap_sample_key_of(k, curve, &interval, surface)
            else {
                continue;
            };
            let held = k
                .caches
                .fit_gap_memo
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .sample(key)
                .is_some();
            if !held && seen.insert(key) {
                edges.push(e);
            }
        }
        if !edges.is_empty() {
            wanted.push((f, edges));
        }
    }
    if wanted.iter().map(|(_, edges)| edges.len()).sum::<usize>() < 2 {
        return Ok(Vec::new());
    }
    // one copy of each round's surface, shared by its samples
    let mut out = Vec::new();
    for (f, edges) in wanted {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        let surface = std::sync::Arc::new(surface.clone_for_evaluation_keeping_definition()?);
        for e in edges {
            let record = b.edge(e)?;
            let Some(curve) = record.curve.as_ref() else {
                continue;
            };
            out.push(BlendGapSample {
                curve: curve.clone_for_evaluation()?,
                interval: record.interval,
                surface: std::sync::Arc::clone(&surface),
            });
        }
    }
    Ok(out)
}

/// `CalcEdgeCCWEdgeGap`: the gap between the edge use's end and its counter-clockwise
/// neighbour's start, cached on the edge use when `cache` (the cache is reset first)
/// and returned when `want_output`. Non-loop edge uses have no such gap.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null (no counter-clockwise neighbour or edge);
/// those of [`EdgeEdgeGap::set_edge_edge_gap`] when the gap is cached or wanted.
pub fn calc_edge_ccw_edge_gap(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    want_output: bool,
    cache: bool,
) -> Result<Option<EdgeEdgeGap>> {
    // init output
    let out = want_output.then(EdgeEdgeGap::new);

    // locals
    let ccw = ccw_edgeuse(b, eu)?;

    // when asked - clear cache
    if cache {
        b.edgeuse_mut(eu)?.edge_ccw_edge_gap.reset();
    }

    // no work - no VertexEdge Gap
    if !has_edge_ccw_edge_gap(b, eu)? {
        return Ok(out);
    }

    // Locals for Edge/UVTrimCurve gap calc
    let e = edge(b, eu)?.ok_or_else(|| null("CalcEdgeCCWEdgeGap: edge use without edge"))?;
    let ivl = b.edge(e)?.interval;
    let edge_t = if orientation(b, eu)? == OrientType::Same {
        ivl.max()
    } else {
        ivl.min()
    };
    let ccw = ccw.ok_or_else(|| null("CalcEdgeCCWEdgeGap: edge use without CCW neighbour"))?;
    let ce = edge(b, ccw)?.ok_or_else(|| null("CalcEdgeCCWEdgeGap: CCW edge use without edge"))?;
    let civl = b.edge(ce)?.interval;
    let ccw_edge_t = if orientation(b, ccw)? == OrientType::Same {
        civl.min()
    } else {
        civl.max()
    };

    // set m_sEdgeCCWEdgeGap3d
    if cache {
        let g = EdgeEdgeGap::with(k, b, Some(eu), Some(ccw), edge_t, ccw_edge_t)?;
        b.edgeuse_mut(eu)?.edge_ccw_edge_gap = g;
    }

    // set output
    match out {
        Some(_) => Ok(Some(EdgeEdgeGap::with(
            k,
            b,
            Some(eu),
            Some(ccw),
            edge_t,
            ccw_edge_t,
        )?)),
        None => Ok(None),
    }
}

// ---- UV loop gap ------------------------------------------------------------------------

/// The edge interval of `eu`'s edge.
fn edge_interval(b: &Brep, eu: EdgeuseId, what: &'static str) -> Result<Extent1d> {
    let e = edge(b, eu)?.ok_or_else(|| null(what))?;
    Ok(b.edge(e)?.interval)
}

/// `GetStartPointUVLoopGap`: the UV distance between this edge use's start and its
/// clockwise neighbour's end, from the UV trim curves when both have one, else by
/// dropping the 3D end points onto the face's surface; `0` for a non-loop edge use,
/// one without clockwise neighbour, or a face without surface.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null; [`SolidError::Unported`] for the point drop
/// (`SmSurface::DropPoint`, unit `surface.surface_p5`). A gap that cannot be measured
/// (a failed curve evaluation or point drop) is `SM_BIG_DOUBLE`, as the fork has it
/// (WR-263; upstream measures from unwritten outputs).
pub fn start_point_uv_loop_gap(k: &Kernel, b: &Brep, eu: EdgeuseId) -> Result<f64> {
    // check state - only Loopuse Edgeuses have End_to_End gaps
    let r = b.edgeuse(eu)?;
    let Some(cw) = r.cw.filter(|_| matches!(r.owner, EdgeuseOwner::Loopuse(_))) else {
        return Ok(0.0);
    };

    // locals
    let this_ivl = edge_interval(b, eu, "GetStartPointUVLoopGap: edge use without edge")?;
    let start_param = if r.orientation == OrientType::Same {
        this_ivl.min()
    } else {
        this_ivl.max()
    };
    let cw_ivl = edge_interval(b, cw, "GetStartPointUVLoopGap: CW edge use without edge")?;
    let cw_end_param = if b.edgeuse(cw)?.orientation == OrientType::Same {
        cw_ivl.max()
    } else {
        cw_ivl.min()
    };
    let this_uv = uv_trim_curve(b, eu)?.0;
    let cw_uv = uv_trim_curve(b, cw)?.0;

    // When UVTrimCurves are available - use them to get EndPt UV Values
    let (Some(tc), Some(cc)) = (this_uv, cw_uv) else {
        // Drop 3d Points to Surface
        let surface = match face(b, eu)? {
            Some(f) => b.face(f)?.surface.as_ref(),
            None => None,
        };
        // check state - must have a surface
        let Some(surface) = surface else {
            return Ok(0.0);
        };
        // evaluate Edgeuse End 3dPoints
        let curve_of = |x: EdgeuseId| -> Result<_> {
            let e = edge(b, x)?.ok_or_else(|| null("GetStartPointUVLoopGap: no edge"))?;
            b.edge(e)?
                .curve
                .as_ref()
                .ok_or_else(|| null("GetStartPointUVLoopGap: edge without curve"))
        };
        let Some(start_3d) = crate::error::ignored(curve_of(eu)?.evaluate_point(k, start_param))?
        else {
            return Ok(BIG_DOUBLE);
        };
        let Some(cw_end_3d) = crate::error::ignored(curve_of(cw)?.evaluate_point(k, cw_end_param))?
        else {
            return Ok(BIG_DOUBLE);
        };

        // drop point to Surface (a failed drop status is a gap that cannot be measured,
        // `bSuccess` stays unread)
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let start_opts = DropPointOptions {
            operation: SolverOperation::Minimize,
            ..Default::default()
        };
        let start_drop = surface.drop_point::<NoObject>(k, start_3d, &domain, &start_opts);
        let Some(start_2d) = crate::error::ignored(start_drop)?.map(|d| d.result_uv) else {
            return Ok(BIG_DOUBLE);
        };
        let cw_opts = DropPointOptions {
            guess_uv: Some(start_2d),
            operation: SolverOperation::Minimize,
            ..Default::default()
        };
        let cw_drop = surface.drop_point::<NoObject>(k, cw_end_3d, &domain, &cw_opts);
        let Some(cw_end_2d) = crate::error::ignored(cw_drop)?.map(|d| d.result_uv) else {
            return Ok(BIG_DOUBLE);
        };
        return Ok(start_2d.distance(cw_end_2d));
    };
    let Some(start_uv) = crate::error::ignored(tc.evaluate_point(k, start_param))? else {
        return Ok(BIG_DOUBLE);
    };
    let Some(cw_end_uv) = crate::error::ignored(cc.evaluate_point(k, cw_end_param))? else {
        return Ok(BIG_DOUBLE);
    };

    // compute and return the EdgeEnd to EdgeEnd gap
    Ok(start_uv.distance(cw_end_uv))
}

/// `SmFaceuse::GetRegion`: the owning shell's region.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuse_region(b: &Brep, fu: FaceuseId) -> Result<Option<RegionId>> {
    match b.faceuse(fu)?.shell {
        Some(s) => shell_region(b, s),
        None => Ok(None),
    }
}

/// `SmFaceuse::GetMate`: the face's other face use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuse_mate(b: &Brep, fu: FaceuseId) -> Result<Option<FaceuseId>> {
    Ok(b.faceuse(fu)?.mate)
}

/// `SmFaceuse::GetOrientation`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuse_orientation(b: &Brep, fu: FaceuseId) -> Result<OrientType> {
    Ok(b.faceuse(fu)?.orientation)
}

/// `SmFaceuse::GetEdgeuses`: the distinct edge uses of the loop uses
/// [`faceuse_loopuses`] selects, in loop and CCW order.
///
/// # Errors
///
/// Those of [`faceuse_loopuses`] and [`loopuse_edgeuses`].
pub fn faceuse_edgeuses(
    b: &Brep,
    fu: FaceuseId,
    target_loops_only: bool,
    target_loops: Option<&[LoopId]>,
) -> Result<Vec<EdgeuseId>> {
    const LINEAR_DEDUP_LIMIT: usize = 32;
    let mut out: Vec<EdgeuseId> = Vec::new();
    let mut seen: Option<std::collections::HashSet<EdgeuseId>> = None;
    for lu in faceuse_loopuses(b, fu, target_loops_only, target_loops)? {
        for eu in loopuse_edgeuses(b, lu)? {
            let is_new = match seen.as_mut() {
                Some(set) => set.insert(eu),
                None => {
                    if out.contains(&eu) {
                        false
                    } else {
                        if out.len() >= LINEAR_DEDUP_LIMIT {
                            let mut set: std::collections::HashSet<EdgeuseId> =
                                out.iter().copied().collect();
                            set.insert(eu);
                            seen = Some(set);
                        }
                        true
                    }
                }
            };
            if is_new {
                out.push(eu);
            }
        }
    }
    Ok(out)
}

/// `SmFaceuse::GetNeighbors`: the distinct face uses across the radial partners of
/// every edge use (the face use itself when it is its own neighbour); with
/// `skip_lamina_edges`, neighbours on the same face are skipped.
///
/// # Errors
///
/// Those of [`loopuse_edgeuses`] and [`radial`]; [`SolidError::InvalidInput`] for an
/// edge use without face use when lamina edges are skipped.
pub fn faceuse_neighbors(
    b: &Brep,
    fu: FaceuseId,
    skip_lamina_edges: bool,
) -> Result<Vec<FaceuseId>> {
    let mut out: Vec<FaceuseId> = Vec::new();
    for lu in faceuse_loopuses(b, fu, false, None)? {
        for eu in loopuse_edgeuses(b, lu)? {
            let Some(rad) = radial(b, eu)? else {
                continue;
            };
            let Some(neighbor) = faceuse(b, rad)? else {
                continue;
            };
            // skip lamina edges when asked
            if skip_lamina_edges {
                let own = faceuse(b, eu)?
                    .ok_or_else(|| null("GetNeighbors: edge use without face use"))?;
                if b.faceuse(neighbor)?.face == b.faceuse(own)?.face {
                    continue;
                }
            }
            if !out.contains(&neighbor) {
                out.push(neighbor);
            }
        }
    }
    Ok(out)
}

/// `pEU->EvaluateBinormal(param, TRUE, point, binormal, NULL, &normal)` with its status
/// ignored: the face use normal, a zero vector where the evaluation failed (upstream
/// zeroes the output before it can fail). [`SolidError::Unported`] propagates.
fn binormal_face_normal(k: &Kernel, b: &mut Brep, eu: EdgeuseId, param: f64) -> Result<Vec3> {
    let options = crate::topology::edgeuse::p3::BinormalOptions::default();
    Ok(
        crate::error::ignored(crate::topology::edgeuse::p3::evaluate_binormal(
            k, b, eu, param, true, &options,
        ))?
        .map_or(Vec3::new(0.0, 0.0, 0.0), |r| r.face_normal),
    )
}

/// `SmFaceuse::CollectAdjacentFaceuses`: appends to `faceuses` the face uses reached
/// from this one across radial partners, not crossing lamina edges (and, with an
/// angle threshold, not across edges whose face normals differ by more).
///
/// # Errors
///
/// Those of [`faceuse_edgeuses`] and [`radial`]; [`SolidError::InvalidInput`] where
/// upstream dereferences null (no edge, radial partner or its face use);
/// [`SolidError::Unported`] and the binormal errors with a threshold
/// (`SmEdgeuse::EvaluateBinormal`, [`crate::topology::edgeuse::p3`]).
pub fn faceuse_collect_adjacent(
    k: &Kernel,
    b: &mut Brep,
    fu: FaceuseId,
    faceuses: &mut Vec<FaceuseId>,
    angle_threshold: Option<f64>,
) -> Result<()> {
    // init faceuse stack
    let mut stack = vec![fu];

    // while there are faceuses on the stack
    while let Some(top) = stack.pop() {
        for eu in faceuse_edgeuses(b, top, false, None)? {
            // skip lamina edges
            let e = edge(b, eu)?
                .ok_or_else(|| null("CollectAdjacentFaceuses: edge use without edge"))?;
            if edge_is_lamina(b, e)? {
                continue;
            }

            // add the radial partner's face to output list and faceuse stack
            let rad = radial(b, eu)?
                .ok_or_else(|| null("CollectAdjacentFaceuses: edge use without radial partner"))?;
            let fu_rad = faceuse(b, rad)?;

            if let Some(threshold) = angle_threshold {
                // the face use normals at the start, middle and end of the edge must
                // differ by no more than the threshold. The binormal statuses are
                // ignored upstream: `EvaluateBinormal` zeroes `*pOptFaceuseNormal`
                // before it can fail, so a failing evaluation leaves a zero normal, and
                // `AngleBetween` of a zero vector fails with `rdAngRad == 0` (so the
                // angle is 0 and the face use is kept). Only `Unported` propagates.
                let ivl = b.edge(e)?.interval;
                let mut too_far = false;
                for param in [ivl.min(), ivl.mid(), ivl.max()] {
                    let n_eu = binormal_face_normal(k, b, eu, param)?;
                    let n_rad = binormal_face_normal(k, b, rad, param)?;
                    // (status ignored; the angle is 0 on failure)
                    let angle = crate::error::ignored(n_eu.angle_between(n_rad))?.unwrap_or(0.0);
                    if angle > threshold {
                        too_far = true;
                        break;
                    }
                }
                if too_far {
                    continue;
                }
            }

            if fu_rad != Some(fu) && !fu_rad.is_some_and(|x| faceuses.contains(&x)) {
                // a NULL face use would be dereferenced when popped
                let x = fu_rad.ok_or_else(|| {
                    null("CollectAdjacentFaceuses: radial partner without face use")
                })?;
                stack.push(x);
                faceuses.push(x);
            }
        }
    }
    Ok(())
}

/// The equations of a step-off point (`SmFindStepOffENFO`): the point on `surface`
/// at distance `step_off_dist` from `point` in the plane through `point` with normal
/// `plane_normal`, in the surface parameters `x = [u v]`:
/// `F0 = |S - P|^2 - d^2`, `F1 = S . N - P . N`.
#[derive(Debug, Clone, Copy)]
pub struct FindStepOff<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,

    /// `m_dStepOffDist`.
    step_off_dist: f64,
    /// `m_crPoint`.
    point: Point3,
    /// `m_crPlaneNormal`.
    plane_normal: Vec3,
    /// `m_crSurface`.
    surface: &'a Surface,
}

impl<'a> FindStepOff<'a> {
    /// The equations for `point` on `surface` (the constructor).
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        step_off_dist: f64,
        point: Point3,
        plane_normal: Vec3,
        surface: &'a Surface,
    ) -> Self {
        Self {
            kernel: k,
            step_off_dist,
            point,
            plane_normal,
            surface,
        }
    }
}

impl EvalNFunctions for FindStepOff<'_> {
    /// `Evaluate`: `F` and, when asked, the Jacobian
    /// `[[2 Su.(S-P), 2 Sv.(S-P)], [Su.N, Sv.N]]` at `x`; never reports an answer.
    ///
    /// Errors: the surface evaluation's; `SM_ERR` for a (nearly) zero first partial;
    /// `InvalidInput` for `x` or `f` shorter than 2 or a Jacobian smaller than 2x2.
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        let (Some(&u), Some(&v)) = (x.first(), x.get(1)) else {
            return Err(SolidError::invalid_input(
                OP_STEP,
                "parameter array shorter than 2",
            ));
        };
        if f.len() < 2 {
            return Err(SolidError::invalid_input(
                OP_STEP,
                "function array shorter than 2",
            ));
        }

        let (s_point, s_du, s_dv) =
            evaluate_1st_derivatives(k, self.surface, Point2::new(u, v), Side::Left, Side::Left)?;

        let du_len_sq = s_du.length_squared();
        let dv_len_sq = s_dv.length_squared();
        // if we have a zero length tangent then we must fail
        if du_len_sq < EFF_ZERO_SQ || dv_len_sq < EFF_ZERO_SQ {
            return Err(SolidError::topology(
                OP_STEP,
                TopologyFailure::ZeroSurfaceTangent,
            ));
        }

        let s_minus_p = s_point - self.point;

        // Solve the following two equations.  What they do is find the
        // intersection of a plane and a surface at a given distance
        // from the original point.
        let plane_d = -self.plane_normal.dot(self.point);

        if let Some(jac) = jacobian {
            jac.set_at(0, 0, 2.0 * s_du.dot(s_minus_p))?;
            jac.set_at(0, 1, 2.0 * s_dv.dot(s_minus_p))?;
            jac.set_at(1, 0, s_du.dot(self.plane_normal))?;
            jac.set_at(1, 1, s_dv.dot(self.plane_normal))?;
        }

        // Compute function values
        let f0 = s_minus_p.dot(s_minus_p) - self.step_off_dist * self.step_off_dist;
        let f1 = s_point.dot(self.plane_normal) + plane_d;
        for (slot, value) in f.iter_mut().zip([f0, f1]) {
            *slot = value;
        }
        Ok(false)
    }
}
