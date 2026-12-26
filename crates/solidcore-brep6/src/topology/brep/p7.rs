// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmBrep`, part 7: reading a B-rep from a database file, making faces from edge uses
//! or from curves, gluing edges, copying faces between B-reps and merging the
//! self-intersection curves of a surface.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`.
//!
//! | Rust                                         | Upstream                                     |
//! |----------------------------------------------|----------------------------------------------|
//! | [`read_from_file`]                           | `SmBrep::ReadFromFile`                       |
//! | [`read_from_data`]                           | `SmBrep::ReadFromFile` after the file is read |
//! | [`make_face`], [`MakeFaceOptions`], [`NewFace`] | `SmBrep::MakeFace`                        |
//! | [`make_face_with_curves`], [`make_face_with_curves_with_kernel_context`], [`make_face_with_curve_owners`], [`FaceCurvesInput`] | `SmBrep::MakeFaceWithCurves` |
//! | [`glue_edges_general`]                       | `SmBrep::GlueEdgesGeneral`                   |
//! | [`copy_faces`], [`copy_faces_with_merge`]    | `SmBrep::CopyFaces`                          |
//! | [`unstitch`]                                 | `SmBrep::UnStitch` (the fork's, returning its status) |
//! | [`merge_self_intersection_curves`], [`SelfIntersectionCurve`] | `SmBrep::MergeSelfIntersectionCurves` |
//!
//! Deviations:
//! - **Object model.** The B-rep is a [`Brep`] of arenas; the methods are free functions
//!   taking it. Pointer arguments are `Option`s of ids (a null region is the infinite
//!   region), out-parameters are return values. Where upstream dereferences null the port
//!   returns [`SolidError::InvalidInput`] (`NER` is `SM_ERR_NULL_POINTER`).
//! - **`ReadFromFile`** takes the file's contents (the library reads no files: it must
//!   build for `wasm32-unknown-unknown`); the caller reads the file. The reader is
//!   [`BrepData::read_from_file`] (unit `topology.brep_data`), which bounds every count it
//!   reads and the nesting of its polymorphic readers (AGENTS.md section 1).
//! - **Cavities (not upstream).** After its UV trim curves, a read turns round each inner
//!   shell of a material region whose faces' volume is proved positive (a cavity the record
//!   turns inside out, counted as material as read): [`cavity_shells::orient_cavity_shells`].
//! - **Arena records.** `GlueEdgesGeneral` destroys the deleted edge's stable arena
//!   record after its last edgeuse pair moves, and the shell it merges away
//!   (`delete pDelShell`). Other plain `delete`s of edge uses, vertex uses and regions
//!   unlink the record (it stays as an orphan).
//!   `m_pEdgeListHead->Remove` takes the edge off [`Brep::edge_list`] before the
//!   transfers begin. The owning-list edits
//!   `SmEdge::Remove(eu)`, `SmVertex::Remove(vu)`, `SmRegion::Remove(shell)` and
//!   `SmBrep::Remove(region)` (inline `SmOwningTopology` operations) edit the records'
//!   use lists and back links.
//! - **Curves and surfaces are values.** `MakeFaceWithCurves` consumes its curves and
//!   surface (upstream: "all inputs are consumed"), so "two copies, never two references"
//!   holds by construction. `make_face_with_curve_owners` exposes curve-slot owners
//!   for callers that read the consumed curves' native owner pointers; discarded
//!   curves retain `None`, and completed slots survive a later failure. `MakeFace` takes the surface by value (`None` is a null
//!   pointer). `CopyFaces` copies from one B-rep into another one: upstream also allows
//!   the destination to be the source B-rep, which a shared and a mutable borrow cannot
//!   express (copy within one B-rep through a clone).
//! - **Exact pcurves (WR-722).** `MakeFaceWithCurves`'s keep step flips the orientations
//!   it matches the given UV curves by on a face made with its surface's orientation
//!   opposite, and `CopyFaces` without the merge passes the face's own trims on to its
//!   copy (`pbOptCrvOnSurf`).
//! - **Index checks.** Loop counts that add up to more curves, orientations or edge uses
//!   than given, and self-intersection UV curve arrays shorter than the 3D curves, are
//!   [`SolidError::InvalidInput`] (upstream reads past its arrays).
//! - **Flags.** `IsDegenerate`, `IsDegenerateCurve` and `IsDegeneratePoint` return flags
//!   upstream; a Rust error of those tests (other than [`SolidError::Unported`]) counts as
//!   "not degenerate".
//! - **Gap targets on curves on surfaces.** The optional-surface deformation path
//!   retains the actual surface kind and adjusts the UV curve using surface drops,
//!   preserving upstream's default orientation and tangent choices.
//! - **Statuses ignored upstream** (`LiftCurve`, `DeformToEndPointTargets`, `ConvertTo2D`
//!   of the UV curves, `GetEnds`, `CopyAndAddAnalytics`, `FindRadialSector`,
//!   `SetUVTrimCurve`, `TestClosureSplitRegion`, `sm_CheckAndFixUVTrimCurves`,
//!   `RebuildUVTrimCurves`, `MakeFaceuse`) are ignored; [`SolidError::Unported`] always
//!   propagates. A failed `LiftCurve` leaves no 3D curve (a degenerate one), as upstream;
//!   a failed `GetEnds` keeps the previous end point. A failed `CopyAndAddAnalytics` is
//!   [`SolidError::InvalidInput`] (upstream then dereferences the null copy), as is
//!   `pbOptCrvOnSurf` without UV curves (upstream loops over a null array).
//! - **Wire edges.** `MakeWireEdge` / `MakeWireEdgeVertex` (unit `topology.brep_p3`, wired
//!   by its PR #204) notify through the caller's notification environment, as the
//!   other edits here do.
//! - **Unported callees** return [`SolidError::Unported`]: `DeleteEdge`
//!   (`topology.brep_p4`). `GlueVertices` calls `topology.brep_p5` with the caller's
//!   notification environment. `CopyFaces` with the merge builds `boolean.merge_p2`'s
//!   merge and calls its `MakeFaceuse` (so it takes the kernel mutably, for the
//!   context's `DoingBoolean`). (not upstream: upstream's objects are their own
//!   identities) `CopyFaces` names the copies by `env.key_of` (`this_face` for faces)
//!   and the source by `env.key_of` too, or by its own naming in [`copy_faces_from`];
//!   two namings that coincide on the source's objects name the source in a private
//!   domain for the copy, and are refused where a source object's attribute list is on
//!   a key the copies' naming gives out (the copies would share it).
//!   `MergeSelfIntersectionCurves` classifies each UV curve with
//!   `intersect.curve_class_p4`'s constructor and `query.face_p2`'s `CurveOnClassify`,
//!   then `intersect.curve_class_p1`'s `SetCurve` and `intersect.curve_class_p5`'s
//!   `MergeIntervals`, over `topology.face_p3`'s [`IntersectObject`] handles (the merge's
//!   curve `i` is `Curve(i)`, its UV curves `UvCurve(i, false / true)`, the surface
//!   `Surface(face)`); their unported callees defer the call. The merges run
//!   `merge_intervals_mut` over the B-rep (upstream edits it through the
//!   classification's topology pointers), so `MergeIntoObject` makes its vertex loops,
//!   edge splits and edges in `b`; the caller's `curve_ref` names the curves of split
//!   edges in the notifications. The 3D curves are the call's copies of the caller's
//!   (`SetXSectCurveThroughPoint` edits those copies, not the caller's values, which
//!   are borrowed shared). The classification's
//!   borrowed interval array is not modelled (`lOptDataSize = 16` is passed through). The
//!   upstream interval loop around them is ported (`GetSize() != 1` skips before the
//!   second merge, `SM_ERR` after it, `SE(SM_ERR)` for a middle not on an edge).
//!   `SmShell::IsInnerShell` (merged shells) calls `topology.shell`'s port;
//!   `MakeFaceTopology` and `TestClosureSplitRegion(faceuse)` call `topology.brep_p6`'s;
//!   `MakeTopologyFromData` and `TestClosureSplitRegion(edge)` call
//!   `topology.brep_p10`'s (`ReadFromFile` takes that unit's [`TopologyEnv`]).
//!   `GetInfiniteRegion` is the inline read [`Brep::infinite_region`], and the glue's
//!   removal of an emptied region walks `topology.brep_p1`'s region list.
//!   `MakeFaceTopology` names the face by the notification environment's identity
//!   and builds it on a copy of the surface (with no surface identity: its owner
//!   changes are not notified), which `MakeFace` then replaces with its own
//!   (upstream: one shared surface whose owner `MakeFace` restores). The copy shares
//!   the original's cache slot, so a surface cache built while making the face stays
//!   with the installed surface as upstream's does. It claims its
//!   marks through a fresh [`Marks`] record per call, as each call takes a new mark.
//! - **Original-surface transfer ownership (#894).** Deliberately correcting pinned
//!   C++ `SmBrep.cpp:18859-18889`, the original-transfer path never restores the old
//!   owner after installation, even on a late failure. The installed original keeps
//!   its identity and partial topology; its owner, geometry-owner registration and
//!   cached tolerance agree with the installed face before returning the failure.
//!   The legacy-copy path retains upstream's owner-restoration behavior.
//! - **`MakeFace`** returns nothing when `MakeFaceTopology` fails; upstream still hands
//!   back the region and shell it may have made (`MakeFaceWithCurves` warns about it).
//! - **`GlueEdgesGeneral`**: the arena cannot share one curve between two edges, so
//!   upstream's `pSurvCurve == pDelCurve` short cut (no `CurveMaxDistanceBetween`) is taken
//!   only for two edges without curve (`NULL == NULL`). The glued-away edge leaves the
//!   owning list before transfers and is destroyed after its last edgeuse pair moves,
//!   as upstream does; unrelated typed ids remain valid.
//! - **Notification context.** Face-from-curves entrypoints share one algorithm.
//!   The kernel-context variant binds caller-owned stores to the actual kernel only
//!   during construction notifications; the external-context API keeps its
//!   explicit external context, including null.
//! - **`UnStitch`** requires one distinct surviving copy of each requested face in
//!   both directions, using the merge's source/output pairs. A refused transfer rolls
//!   back the body through [`Brep::with_rollback`].
//! - **Bounds.** No recursion; every loop is over input arrays or B-rep lists.
pub(crate) use ::solidcore_brep3::topology::brep::p7::*;
pub(crate) use ::solidcore_brep5::topology::brep::p7::*;
use crate::methods::*;

use crate::boolean::merge::p1::VertexCopy;
use crate::boolean::merge::p2::MergeContext;
use crate::boolean::merge::p2::MergeOperand;
use crate::boolean::merge::p2::TopologyCopy;
use crate::boolean::topology_intersector::p1::Relations;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::zone_tol3d;
use crate::geom::tools::{
    find_coincident_edge, find_first_vertex_within_tol_to_pnt, CoincidentEdgeQuery, VertexMatch,
};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::curve_class::p6::{MergeContext as ClassMergeContext, MergeIntervalBrep};
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, EFF_ZERO_DEG, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::InValueType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2 as qf2;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::cavity_shells;
use crate::topology::brep::p1;
use crate::topology::brep::p10::{self, MakeTopologyOptions, TopologyEnv};
use crate::topology::brep::p2;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep_data::BrepData;
use crate::topology::database_io::FileType;
use crate::topology::edge as ed;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3::{IntersectObject, IntersectObjects};
use crate::topology::topology_traverser::{self as tt, Marks};
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId, VertexuseId,
};

/// `TestClosureSplitRegion(TRUE, edge, aNewShells, aNewRegions)` (unit
/// `topology.brep_p10`; status ignored by the caller).
fn test_closure_split_region_edge(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut ed::NotifyEnv<'_>,
    e: EdgeId,
) -> Result<()> {
    p10::test_closure_split_region(k, b, env, true, e).map(|_| ())
}

/// The classification of a self-intersection curve (`SmCurveClassification`), over
/// [`IntersectObject`] handles: the curve at index `i` of the merge's curves is
/// [`IntersectObject::Curve`] `(i)`, its UV curves [`IntersectObject::UvCurve`].
type SelfClassification = CurveClassification<IntersectObject>;

/// `SmCurveClassification sCC(uvCurve, ivl, uvCurve, tol, 16, data, FALSE, TRUE,
/// &surface)` with `surface` the surface of `face`, then `CurveOnClassify(TRUE, sCC)` on
/// each of `faces` (the remaining arguments default).
fn classify_on_faces(
    k: &Kernel,
    objects: &mut SelfMergeObjects<'_, '_>,
    faces: &[FaceId],
    face: FaceId,
    uv_curve: IntersectObject,
    ivl: Extent1d,
    tol: f64,
) -> Result<SelfClassification> {
    let mut cc = CurveClassification::with_curve(
        k,
        &ClassificationInit {
            curve: Some(uv_curve),
            interval: ivl,
            uv_curve: Some(uv_curve),
            src_zone_tol_3d: zone_tol3d(k, tol),
            opt_data_size: 16,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: Some(IntersectObject::Surface(face, false)),
            surface2: None,
            uv_curve2: None,
            ti: None,
        },
    )?;
    for &f in faces {
        qf2::curve_on_classify_mut(k, f, objects, true, &mut cc, false, false, true)?;
    }
    Ok(cc)
}

/// The objects of [`merge_self_intersection_curves`]' merges over the B-rep they edit:
/// upstream's `MergeIntervals` edits the B-rep through the classification's `SmFace*`,
/// `SmEdge*` and `SmVertex*` pointers (a vertex loop, an edge split, a new edge), and
/// `SetXSectCurveThroughPoint` edits the merged 3D curve. The handles are those of
/// [`IntersectObjects`] over one B-rep (side `false`).
pub struct SelfMergeObjects<'a, 'e> {
    b: &'a mut Brep,
    curves_3d: &'a mut [Curve],
    uv1: &'a [Option<Curve>],
    uv2: &'a [Option<Curve>],
    env: &'a mut ed::NotifyEnv<'e>,
    curve_ref: &'a dyn Fn(EdgeId, i64) -> ObjectRef,
}

impl SelfMergeObjects<'_, '_> {
    /// The read-only objects over the same B-rep and curves.
    fn view(&self) -> IntersectObjects<'_> {
        IntersectObjects {
            b: &*self.b,
            other: &*self.b,
            side: false,
            curves_3d: &*self.curves_3d,
            uv1: self.uv1,
            uv2: self.uv2,
        }
    }
}

impl ClassGeometry<IntersectObject> for SelfMergeObjects<'_, '_> {
    fn classification_vertex_point(&self, o: IntersectObject) -> Option<Point3> {
        self.view().classification_vertex_point(o)
    }
    fn topology_zone_tol_3d(&self, o: IntersectObject) -> Option<f64> {
        self.view().topology_zone_tol_3d(o)
    }
    fn curve(&self, o: IntersectObject) -> Option<&Curve> {
        self.view().object_curve(o)
    }
    fn surface(&self, o: IntersectObject) -> Option<&Surface> {
        self.view().object_surface(o)
    }
    fn volume(&self, _o: IntersectObject) -> Option<&Volume> {
        None
    }
    fn point(&self, _o: IntersectObject) -> Option<Point3> {
        None
    }
    fn topology_entity(&self, o: IntersectObject) -> Option<(&Brep, EntityRef)> {
        self.view().object_entity(o)
    }
    fn topology_handle(&self, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle(e)
    }
    fn topology_handle_in(&self, brep: &Brep, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle_in(brep, e)
    }
}

impl ClassGeometryMut<IntersectObject> for SelfMergeObjects<'_, '_> {
    fn curve_mut(&mut self, o: IntersectObject) -> Option<&mut Curve> {
        match o {
            IntersectObject::Curve(i) => self.curves_3d.get_mut(i),
            _ => None,
        }
    }
    fn topology_entity_mut(&mut self, o: IntersectObject) -> Option<(&mut Brep, EntityRef)> {
        match o {
            // (both sides name this one B-rep)
            IntersectObject::Topology(e, _) => Some((&mut *self.b, e)),
            _ => None,
        }
    }
}

impl qf2::CurveOnClassifyObjects<IntersectObject> for SelfMergeObjects<'_, '_> {
    fn face(&self, f: FaceId) -> IntersectObject {
        self.view().face(f)
    }
    fn vertex(&self, v: VertexId) -> IntersectObject {
        self.view().vertex(v)
    }
    fn edge(&self, e: EdgeId) -> IntersectObject {
        self.view().edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> IntersectObject {
        self.view().vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> IntersectObject {
        self.view().edge_curve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().trim_curve(eu)
    }
    fn face_surface(&self, f: FaceId) -> Option<IntersectObject> {
        self.view().face_surface(f)
    }
    fn loop_id(&self, tgt_loop: IntersectObject) -> Option<LoopId> {
        self.view().loop_id(tgt_loop)
    }
}

impl qf2::FaceBrep for SelfMergeObjects<'_, '_> {
    fn brep(&self) -> &Brep {
        self.b
    }
}

impl qf2::CurveOnClassifyBrep<IntersectObject> for SelfMergeObjects<'_, '_> {
    fn brep_mut(&mut self) -> &mut Brep {
        self.b
    }
}

impl MergeIntervalBrep<IntersectObject> for SelfMergeObjects<'_, '_> {
    fn growth_is_bounded(&self) -> bool {
        // The merge glues the two edges one self-intersection curve's two UV preimages
        // make on the face; their distance is the construction's (the offset surface's)
        // or the data's own approximation of that curve, which neither edge's tolerance
        // carries. The bound has no δ to compare it with, as for the blend insertion (§8).
        false
    }
    fn merge_context(
        &mut self,
        o: IntersectObject,
    ) -> Option<ClassMergeContext<'_, IntersectObject>> {
        let IntersectObject::Topology(target, side) = o else {
            return None;
        };
        if !matches!(
            target,
            EntityRef::Vertex(_) | EntityRef::Edge(_) | EntityRef::Face(_) | EntityRef::Region(_)
        ) {
            return None;
        }
        Some(ClassMergeContext {
            brep: &mut *self.b,
            target,
            handle: Box::new(move |e| IntersectObject::Topology(e, side)),
            notifications: ed::NotifyEnv {
                records: &mut *self.env.records,
                attributes: &mut *self.env.attributes,
                context: self.env.context.as_deref_mut(),
                key_of: self.env.key_of,
            },
            curve_ref: self.curve_ref,
        })
    }
}

/// `sCC.SetCurve(curve_3d)` and `sCC.MergeIntervals(&newFaces, NULL, NULL, face)`: the
/// faces the merge made.
fn set_curve_and_merge(
    k: &mut Kernel,
    objects: &mut SelfMergeObjects<'_, '_>,
    cc: &mut SelfClassification,
    curve_3d: IntersectObject,
) -> Result<Vec<FaceId>> {
    cc.set_curve(Some(curve_3d), false);
    let merged = cc.merge_intervals_mut(k, objects, false)?;
    merged
        .faces
        .into_iter()
        .map(|o| match o {
            IntersectObject::Topology(EntityRef::Face(f), _) => Ok(f),
            _ => Err(null("merged face is not a face")),
        })
        .collect()
}

/// `SM_CAST_PTR(SmEdge, rCIvl.m_vMid.GetObject())` of an interval whose middle is on an
/// edge (upstream dereferences the result).
fn mid_edge(ivl: &CurveInterval<IntersectObject>) -> Result<EdgeId> {
    match ivl.mid.object() {
        Some(IntersectObject::Topology(EntityRef::Edge(e), _)) => Ok(e),
        _ => Err(null("interval middle on an edge without edge")),
    }
}

/// Merges `del_shell` into `keep_shell`, deletes it (`delete pDelShell`: its destruction
/// notification under `env`, its record and attribute uses) and drops the emptied
/// region (the shell-merging tails of `GlueEdgesGeneral`).
fn merge_shells(
    k: &mut Kernel,
    b: &mut Brep,
    mut del: ShellId,
    mut keep: ShellId,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<()> {
    // m_pInfiniteRegion (NULL when unset; pointer equality, NULL == NULL)
    let inf = b.infinite_region();
    let keep_region = eu1::shell_region(b, keep)?;
    let del_region = eu1::shell_region(b, del)?;
    if keep_region == inf {
        // ok.
    } else if del_region == inf
        // pKeepShell->IsInnerShell(bIsInner): swap when it succeeds with TRUE (asked
        // only when neither region is the infinite one)
        || ignored(crate::topology::Shell::is_inner_shell(k, b, keep))? == Some(true)
    {
        core::mem::swap(&mut del, &mut keep);
    }

    tt::remove_shell(k, b, del, keep)?;

    // remove it from its region, then the region when empty
    let reg = eu1::shell_region(b, del)?.ok_or_else(|| null("shell without region"))?;
    // pReg->Remove(pDelShell); delete pDelShell (SmBrep.cpp:10200, 10429: ~SmShell, ported
    // as shell::destroy); then pReg->GetSize()
    crate::topology::shell::region_remove_shell(b, reg, del)?;
    crate::topology::shell::destroy(k, b, del, env)?;
    if b.region(reg)?.shells.is_empty() {
        remove_emptied_region(b, reg)?;
    }
    Ok(())
}

/// `MakeFace` attempt variant preserving partial outputs (such as `region` on split).
#[allow(clippy::too_many_arguments)]
pub fn make_face_attempt(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    loops: &[usize],
    edgeuses: &[EdgeuseId],
    loop_vertices: &[VertexId],
    surface: Option<Surface>,
    uv_domain: &Extent2d,
    orientation: OrientType,
    opts: &MakeFaceOptions<'_>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<MakeFaceAttempt> {
    make_face_attempt_with_state(
        k,
        b,
        region,
        loops,
        edgeuses,
        loop_vertices,
        surface,
        uv_domain,
        orientation,
        opts,
        this_face,
        &mut ed::NotifyState::from_env(env),
    )
}

#[allow(clippy::too_many_arguments)]
fn make_face_attempt_with_state(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    loops: &[usize],
    edgeuses: &[EdgeuseId],
    loop_vertices: &[VertexId],
    surface: Option<Surface>,
    uv_domain: &Extent2d,
    orientation: OrientType,
    opts: &MakeFaceOptions<'_>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyState<'_>,
) -> Result<MakeFaceAttempt> {
    let Some(surface) = surface else {
        return Err(SolidError::topology(OP, TopologyFailure::NoSurfaceGiven));
    };
    let mut transfer = p6::FaceSurfaceTransfer::new(surface);
    let mut attempt = MakeFaceAttempt {
        status: Ok(()),
        region: None,
        shell: None,
        face: None,
    };
    make_face_transfer_attempt_with_state(
        k,
        b,
        region,
        loops,
        edgeuses,
        loop_vertices,
        &mut transfer,
        uv_domain,
        orientation,
        opts,
        this_face,
        env,
        true,
        &mut attempt,
    )?;
    Ok(attempt)
}

#[allow(clippy::too_many_arguments)]
pub fn make_face_transfer_attempt_with_state(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    loops: &[usize],
    edgeuses: &[EdgeuseId],
    loop_vertices: &[VertexId],
    transfer: &mut p6::FaceSurfaceTransfer,
    uv_domain: &Extent2d,
    orientation: OrientType,
    opts: &MakeFaceOptions<'_>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyState<'_>,
    legacy: bool,
    out: &mut MakeFaceAttempt,
) -> Result<()> {
    *out = MakeFaceAttempt {
        status: Ok(()),
        region: None,
        shell: None,
        face: None,
    };
    let old_owner = transfer
        .owned_surface()
        .ok_or_else(transfer_installed)?
        .owner();
    let region = region.or_else(|| b.infinite_region());
    let options = p6::FaceTopologyOptions {
        region,
        edge_loops: loops,
        edgeuses,
        loop_vertices,
        verify_radial_sectors: opts.verify_radial_sectors,
        calculate_trims: opts.calculate_trims,
        uv_curves: opts.uv_curves,
        surface_key: None,
    };
    let attempt = if legacy {
        // The copy shares the original's caches: upstream builds the face on the one
        // surface `MakeFace` keeps, so a cache made while building it stays with it.
        let mut copy = p6::FaceSurfaceTransfer::new(owned_surface(transfer)?.clone_sharing_cache())
            .with_outside(transfer.outside());
        p6::make_face_topology_transfer_attempt_with_state(
            k,
            b,
            &mut Marks::default(),
            env,
            &mut copy,
            orientation,
            &options,
        )
    } else {
        p6::make_face_topology_transfer_attempt_with_state(
            k,
            b,
            &mut Marks::default(),
            env,
            transfer,
            orientation,
            &options,
        )
    };
    // Only the legacy copy leaves the original outside the installed face.
    if legacy {
        transfer.surface_mut(b)?.set_owner(old_owner);
    }
    out.region = attempt.region;
    out.shell = attempt.shell;
    out.face = attempt.face;
    let result = (|| {
        if let Err(error) = attempt.status {
            if error.is_failed_routine() {
                out.status = Err(error);
                return Ok(());
            }
            return Err(error);
        }
        let new_face = attempt.face.ok_or_else(|| null("MakeFace made no face"))?;
        b.face_mut(new_face)?.uv_domain = *uv_domain;
        let tol = b.tolerance();
        face_set_tolerance(b, new_face, tol, true, true)?;
        let owner = this_face(new_face);
        if legacy {
            transfer.install(b, new_face)?;
        }
        transfer.surface_mut(b)?.set_owner(Some(owner));
        b.geometry_owner_keys
            .insert(EntityRef::Face(new_face), owner);
        b.sync_face_surface_tolerance(new_face)?;
        Ok(())
    })();
    if !legacy && (result.is_err() || out.status.is_err()) {
        if let Some(face) = transfer.installed_face() {
            // Topology may fail after installing the original. Keep that partial
            // result canonical without changing its status or construction order.
            let owner = this_face(face);
            transfer.surface_mut(b)?.set_owner(Some(owner));
            b.geometry_owner_keys.insert(EntityRef::Face(face), owner);
            b.sync_face_surface_tolerance(face)?;
        }
    }
    result
}

/// `MakeFace`: makes a face on `surface` (over `uv_domain`) in `region` (the infinite
/// region for `None`) from existing edge uses, `loops` giving the number of edge uses of
/// each loop (outer loop first, counter-clockwise when `orientation` is
/// [`OrientType::Same`]), and loop vertices. The face owns the surface and takes the
/// B-rep's tolerance. `this_face` names the new face for its surface's owner.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` without surface; those of the topology build and tolerance
/// propagation, including [`SolidError::Unported`] from their unfinished callees.
#[allow(clippy::too_many_arguments)]
pub fn make_face(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    loops: &[usize],
    edgeuses: &[EdgeuseId],
    loop_vertices: &[VertexId],
    surface: Option<Surface>,
    uv_domain: &Extent2d,
    orientation: OrientType,
    opts: &MakeFaceOptions<'_>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<NewFace> {
    make_face_with_state(
        k,
        b,
        region,
        loops,
        edgeuses,
        loop_vertices,
        surface,
        uv_domain,
        orientation,
        opts,
        this_face,
        &mut ed::NotifyState::from_env(env),
    )
}

#[allow(clippy::too_many_arguments)]
fn make_face_with_state(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    loops: &[usize],
    edgeuses: &[EdgeuseId],
    loop_vertices: &[VertexId],
    surface: Option<Surface>,
    uv_domain: &Extent2d,
    orientation: OrientType,
    opts: &MakeFaceOptions<'_>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyState<'_>,
) -> Result<NewFace> {
    let attempt = make_face_attempt_with_state(
        k,
        b,
        region,
        loops,
        edgeuses,
        loop_vertices,
        surface,
        uv_domain,
        orientation,
        opts,
        this_face,
        env,
    )?;
    attempt.status?;
    Ok(NewFace {
        region: attempt.region,
        shell: attempt.shell,
        face: attempt.face,
    })
}

/// `MakeFaceWithCurves`: makes a face on `surface` (over `uv_domain`, `orientation` as in
/// [`make_face`]) from loops of curves: with UV curves only, each is lifted to 3D (or made
/// a curve on surface when `crv_on_surf`) and gaps larger than the B-rep tolerance are
/// closed by moving the curve ends to the gap middles; then wire edges and vertices are
/// made per curve (degenerate curves dropped, coincident ones shared) and the face is
/// made from their edge uses. `this_face` names the new face for its surface's owner.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` without curves or loops, for a degenerate surface, or when a
/// loop does not close; `SM_ERR` for an edge shorter than the tolerance that closes;
/// [`SolidError::InvalidInput`] for loop counts exceeding the curves; those of the
/// evaluations; [`SolidError::Unported`] (see the module docs).
pub fn make_face_with_curves(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    surface: Surface,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<NewFace> {
    make_face_with_curves_impl(
        k,
        b,
        region,
        input,
        p6::FaceSurfaceTransfer::new(surface),
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &mut Vec::new(),
        &mut ed::NotifyState::from_env(env),
    )
}

/// [`make_face_with_curves`] of a face that closes a solid by itself, whose face use of
/// orientation `outside` (relative to the surface) its maker knows to lie outside that
/// solid: the split of the infinite region the face makes takes that face use's half as
/// the infinite one, with no ray fired
/// ([`p6::FaceSurfaceTransfer::with_outside`]). Not upstream.
///
/// # Errors
/// As [`make_face_with_curves`].
#[allow(clippy::too_many_arguments)]
pub fn make_face_with_curves_outside(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    surface: Surface,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    outside: Option<OrientType>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<NewFace> {
    make_face_with_curves_impl(
        k,
        b,
        region,
        input,
        p6::FaceSurfaceTransfer::new(surface).with_outside(outside),
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &mut Vec::new(),
        &mut ed::NotifyState::from_env(env),
    )
}

/// [`make_face_with_curve_owners`] without vertex slots: every curve is an edge unless it
/// is degenerate where it lies.
///
/// # Errors
/// As [`make_face_with_curves`].
#[allow(clippy::too_many_arguments)]
pub fn make_face_with_curve_owners(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    surface: Surface,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    curve_owners: &mut Vec<Option<EdgeId>>,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<NewFace> {
    make_face_with_curve_owners_at_vertices(
        k,
        b,
        region,
        input,
        surface,
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &[],
        false,
        curve_owners,
        env,
    )
}

/// [`make_face_with_curves`] retaining each input curve slot's owning edge.
/// Degenerate and coincident curves discarded by construction have no owner;
/// output slots preserve their original input positions. Completed owners remain
/// in `curve_owners` if a later construction step fails.
///
/// (not upstream) Each slot in `vertex_slots` stands for a vertex, not an edge: its curve
/// closes the UV loop (a pole's UV gap, where two edge uses end at one vertex at two
/// parameters) and is lifted as the others are, but made no edge, whatever it lifts to on
/// `surface`: the next curve starts at the vertex the one before it ends at (where the
/// slot closes the loop, the last curve ends at the loop's first vertex). It has no owner.
/// The join is topological: where the slot lifts to more than a point, the edges either
/// side end apart from the vertex they share, and the caller closes that gap. The local
/// operation intersects those edges again with the faces beside them, and its soundness
/// gate checks the body. Crate-private for that reason: nothing outside the crate can make
/// a face whose edges end off their vertices.
///
/// (not upstream) With `keep_uv_curves` the UV curves given also become the edge uses' UV
/// trim curves, as with curves on surface, while the 3D curves are lifted from them as
/// without: a face rebuilt on its own surface from its own loops keeps its trim curves
/// instead of having them dropped again later, which at a pole can end them at another
/// parameter than the given one (every parameter there lifts to the one point).
///
/// # Errors
/// As [`make_face_with_curves`].
#[allow(clippy::too_many_arguments)]
pub fn make_face_with_curve_owners_at_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    surface: Surface,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    vertex_slots: &[usize],
    keep_uv_curves: bool,
    curve_owners: &mut Vec<Option<EdgeId>>,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<NewFace> {
    let mut transfer = p6::FaceSurfaceTransfer::new(surface);
    let mut out = NewFace::default();
    make_face_with_curves_transfer_impl(
        k,
        b,
        region,
        input,
        &mut transfer,
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        vertex_slots,
        keep_uv_curves,
        curve_owners,
        &mut ed::NotifyState::from_env(env),
        &mut out,
        true,
        false,
    )?;
    Ok(out)
}

/// [`make_face_with_curves`] using caller-owned notification stores and the actual
/// kernel context. Geometry and construction order are identical to the legacy
/// entrypoint, including its incomplete topology barriers. `this_face` still
/// identifies the new face as the surface's owner; `stores.key_of` names entities
/// for topology notifications.
pub fn make_face_with_curves_with_kernel_context(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    surface: Surface,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    stores: &mut ed::NotificationStores<'_>,
) -> Result<NewFace> {
    make_face_with_curves_with_state(
        k,
        b,
        region,
        input,
        surface,
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &mut ed::NotifyState::from_kernel_stores(stores),
    )
}

/// `make_face_with_curves` reporting to the notification state the caller holds.
pub fn make_face_with_curves_with_state(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    surface: Surface,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    state: &mut ed::NotifyState<'_>,
) -> Result<NewFace> {
    make_face_with_curves_impl(
        k,
        b,
        region,
        input,
        p6::FaceSurfaceTransfer::new(surface),
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &mut Vec::new(),
        state,
    )
}

#[allow(clippy::too_many_lines)] // one upstream routine
fn make_face_with_curves_impl(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    mut transfer: p6::FaceSurfaceTransfer,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    curve_owners: &mut Vec<Option<EdgeId>>,
    state: &mut ed::NotifyState<'_>,
) -> Result<NewFace> {
    let mut out = NewFace::default();
    make_face_with_curves_transfer_impl(
        k,
        b,
        region,
        input,
        &mut transfer,
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &[],
        false,
        curve_owners,
        state,
        &mut out,
        true,
        false,
    )?;
    Ok(out)
}

/// [`make_face_with_curves`] with strict vertex matching (`0.0` extra tolerance on top of
/// `vertex_tolerance(v)`, i.e. `zone_tol` rather than `2 * zone_tol`), so valid narrow faces
/// whose edges lie in `(zone_tol, 2 * zone_tol]` do not collapse adjacent vertices.
#[allow(clippy::too_many_arguments)]
pub fn make_face_with_curves_strict(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    surface: Surface,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<NewFace> {
    let mut transfer = p6::FaceSurfaceTransfer::new(surface);
    let mut out = NewFace::default();
    make_face_with_curves_transfer_impl(
        k,
        b,
        region,
        input,
        &mut transfer,
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &[],
        false,
        &mut Vec::new(),
        &mut ed::NotifyState::from_env(env),
        &mut out,
        true,
        true,
    )?;
    Ok(out)
}

/// Constructs with the original surface, retaining its location and partial outputs on error.
#[allow(clippy::too_many_arguments)]
pub fn make_face_with_curves_transfer(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    transfer: &mut p6::FaceSurfaceTransfer,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    env: &mut ed::NotifyEnv<'_>,
    out: &mut NewFace,
) -> Result<()> {
    make_face_with_curves_transfer_impl(
        k,
        b,
        region,
        input,
        transfer,
        uv_domain,
        orientation,
        crv_on_surf,
        this_face,
        &[],
        false,
        &mut Vec::new(),
        &mut ed::NotifyState::from_env(env),
        out,
        false,
        false,
    )
}

#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn make_face_with_curves_transfer_impl(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    input: FaceCurvesInput,
    transfer: &mut p6::FaceSurfaceTransfer,
    uv_domain: &Extent2d,
    orientation: OrientType,
    crv_on_surf: Option<bool>,
    this_face: &dyn Fn(FaceId) -> ObjectRef,
    vertex_slots: &[usize],
    keep_uv_curves: bool,
    curve_owners: &mut Vec<Option<EdgeId>>,
    state: &mut ed::NotifyState<'_>,
    out: &mut NewFace,
    legacy: bool,
    strict_vertex_tol: bool,
) -> Result<()> {
    curve_owners.clear();
    let FaceCurvesInput {
        loops,
        curves_3d,
        mut uv_curves,
        orientations,
        loop_points,
    } = input;
    *out = NewFace::default();
    let surface = owned_surface(transfer)?;

    // check input
    if curves_3d.is_none() && uv_curves.is_none() {
        return Err(SolidError::invalid_input(OP, "no curves"));
    }
    if loops.is_empty() {
        return Err(SolidError::invalid_input(OP, "no loops"));
    }
    // GetInfiniteRegion() (an inline field read; NULL when unset)
    let region = region.or_else(|| b.infinite_region());
    // (the surface tests return flags upstream: a failed test is "no")
    if ignored(surface.is_degenerate_curve(k, EFF_ZERO_DEG, None, DEGENERATE_TOL_3D))?
        .unwrap_or(false)
    {
        return Err(SolidError::invalid_input(
            OP,
            "surface degenerates to a curve",
        ));
    }
    if ignored(surface.is_degenerate_point(k, DEGENERATE_TOL_3D, None))?.unwrap_or(false) {
        return Err(SolidError::invalid_input(
            OP,
            "surface degenerates to a point",
        ));
    }

    // locals
    let total: usize = loops
        .iter()
        .try_fold(0usize, |a, &n| a.checked_add(n))
        .ok_or_else(|| null("loop counts overflow"))?;
    let zone_tol = b.tolerance();
    let crv_on_surf = crv_on_surf == Some(true);

    // only UV curves: lift them to 3D, fixing gaps larger than tolerance
    let mut curves_3d: Vec<Option<Curve>> = if let Some(c) = curves_3d {
        c
    } else {
        {
            let uv = uv_curves.as_deref_mut().ok_or_else(|| null("no curves"))?;
            if total > uv.len() || total > orientations.len() {
                return Err(null("loop counts exceed the curves"));
            }
            let mut s3d: Vec<Option<Curve>> = Vec::new();
            let mut index = 0usize;
            for &n in &loops {
                // (index into s3d, curve) of the non-degenerate 3D curves of this loop
                let mut to_check: Vec<usize> = Vec::new();
                for jj in 0..n {
                    // (upstream converts the caller's curve: the copies made for the UV
                    // trim curves later are the converted ones)
                    let entry = uv
                        .get_mut(index + jj)
                        .ok_or_else(|| null("loop counts exceed the curves"))?;
                    entry.convert_to_2d(k)?;
                    let uv_curve = entry.clone_for_evaluation()?;
                    let new3d = if crv_on_surf {
                        let c = CrvOnSurf::new(
                            k,
                            uv_curve,
                            surface.clone_for_evaluation()?,
                            Some(*uv_domain),
                            2,
                        )?;
                        let c = Curve::from(c);
                        // (IsDegenerate returns a flag upstream: a failed test is "no")
                        if ignored(c.is_degenerate(k, EFF_ZERO, None))?.unwrap_or(false) {
                            None
                        } else {
                            Some(c)
                        }
                    } else {
                        let ivl = uv_curve.natural_interval();
                        Some(
                            surface
                                .lift_curve(k, uv_domain, &uv_curve, &ivl, zone_tol / 4.0, false)?
                                .curve,
                        )
                    };
                    if new3d.is_some() {
                        to_check.push(s3d.len());
                    }
                    s3d.push(new3d);
                }

                // the gap middles of gaps larger than tolerance (at each curve's start)
                let tol2 = zone_tol * zone_tol;
                let nc = to_check.len();
                let mut new_points: Vec<Option<Point3>> = vec![None; nc];
                // (sCurveStart / sCWCurveEnd keep the previous iteration's value when
                // GetEnds fails)
                let mut start = Point3::UNDEF;
                let mut cw_end = Point3::UNDEF;
                for jj in 0..nc {
                    let cw_jj = if jj == 0 { nc - 1 } else { jj - 1 };
                    let ci = *at(&to_check, jj)?;
                    let cwi = *at(&to_check, cw_jj)?;
                    // (upstream indexes the orientations by the position among the
                    // non-degenerate curves)
                    let cw_index = if jj == 0 {
                        index + n - 1
                    } else {
                        index + jj - 1
                    };
                    let o = *at(&orientations, index + jj)?;
                    let cwo = *at(&orientations, cw_index)?;
                    let c = at(&s3d, ci)?
                        .as_ref()
                        .ok_or_else(|| null("missing curve"))?;
                    let cw = at(&s3d, cwi)?
                        .as_ref()
                        .ok_or_else(|| null("missing curve"))?;
                    start = oriented_end(k, c, o, true, start)?;
                    cw_end = oriented_end(k, cw, cwo, false, cw_end)?;
                    if start.distance_squared(cw_end) > tol2 {
                        if let Some(slot) = new_points.get_mut(jj) {
                            *slot = Some((start + cw_end) / 2.0);
                        }
                    }
                }

                // deform the curves to the gap middles (statuses ignored)
                for jj in 0..nc {
                    let new_start = *at(&new_points, jj)?;
                    let new_end = *at(&new_points, if jj + 1 == nc { 0 } else { jj + 1 })?;
                    let ci = *at(&to_check, jj)?;
                    // (not upstream, solidcraft#29698) the targets are the curve's start and
                    // end in loop order, as the gaps above are read: a curve the loop runs
                    // against has them at its own end and start
                    let (new_start, new_end) =
                        if *at(&orientations, index + jj)? == OrientType::Same {
                            (new_start, new_end)
                        } else {
                            (new_end, new_start)
                        };
                    let Some(Some(curve)) = s3d.get_mut(ci) else {
                        return Err(null("missing curve"));
                    };
                    let deformed = curve.deform_to_end_point_targets_on_surface(
                        k,
                        new_start,
                        new_end,
                        true,
                        None,
                        InValueType::Unconstrained,
                        None,
                        InValueType::Unconstrained,
                        Some((surface, None)),
                    )?;
                    if let Some(d) = deformed {
                        if let Some(slot) = s3d.get_mut(ci) {
                            *slot = Some(d);
                        }
                    }
                }
                index += n;
            }
            s3d
        }
    };
    if total > curves_3d.len() || total > orientations.len() {
        return Err(null("loop counts exceed the curves"));
    }

    // make the wire edges and vertices of every loop
    let mut sorted_loops: Vec<usize> = Vec::new();
    let mut edges: Vec<EdgeId> = Vec::new();
    let mut edge_orients: Vec<u8> = Vec::new();
    let mut curve_total = 0usize;
    for &n in &loops {
        let mut degenerate = 0usize;
        let mut vertices: Vec<VertexId> = Vec::new();
        // (not upstream) the end vertex of the last edge made, which the next curve starts
        // at when a vertex slot stands between them
        let mut last_end: Option<VertexId> = None;
        let loop_edges_from = edges.len();
        let is_vertex_slot = |i: usize| vertex_slots.contains(&i);
        for jj in 0..n {
            let slot = curve_total + jj;
            curve_owners.push(None);
            if is_vertex_slot(slot) {
                // a vertex: no edge, its neighbours share the vertex
                degenerate += 1;
                continue;
            }
            let Some(curve) = curves_3d.get_mut(slot).and_then(Option::take) else {
                degenerate += 1;
                continue;
            };
            let ivl = curve.natural_interval();
            let is_degen = ignored(curve.is_degenerate(k, EFF_ZERO, None))?.unwrap_or(false);
            let approx_len = curve.approximate_length(k, &ivl, 5, false)?.0;
            if is_degen || approx_len < zone_tol {
                degenerate += 1;
                continue;
            }

            let (start_param, end_param, orient, mut l_orient) =
                if *at(&orientations, slot)? == OrientType::Same {
                    (ivl.min(), ivl.max(), OrientType::Same, 0u8)
                } else {
                    (ivl.max(), ivl.min(), OrientType::Opposite, 1u8)
                };

            // find or make the start vertex (after a vertex slot, the last edge's end)
            let start_pt = curve.evaluate_point(k, start_param)?;
            let joined = if jj > 0 && is_vertex_slot(slot - 1) {
                last_end
            } else {
                None
            };
            let mut m = match joined.map(|v| vertices.iter().position(|&w| w == v)) {
                Some(Some(index)) => VertexMatch {
                    found: true,
                    index,
                    distance: 0.0,
                },
                // With `strict_vertex_tol`, pass `0.0` so `find_first_vertex_within_tol_to_pnt`
                // compares against `vertex_tolerance(v)` (`zone_tol`) rather than `2 * zone_tol`,
                // keeping valid edges in `(zone_tol, 2 * zone_tol]` from collapsing onto adjacent
                // vertices.
                _ => find_first_vertex_within_tol_to_pnt(
                    b,
                    &vertices,
                    start_pt,
                    if strict_vertex_tol { 0.0 } else { zone_tol },
                )?,
            };
            if !vertices.is_empty() && !m.found {
                if m.distance < zone_tol * LOOP_GAP_ZONES {
                    m = find_first_vertex_within_tol_to_pnt(
                        b,
                        &vertices,
                        start_pt,
                        zone_tol + m.distance,
                    )?;
                }
                if !m.found {
                    return Err(SolidError::invalid_input(
                        OP,
                        "loop gap larger than tolerance",
                    ));
                }
            }
            let found_start = m.found;
            let start_vertex = if vertices.is_empty() {
                let (_shell, v) = super::p9::make_shell_vertex_with_context(
                    Some(&mut k.context),
                    b,
                    region,
                    start_pt,
                    state,
                )?;
                vertices.push(v);
                // (upstream assigns the new shell only when it already has one)
                v
            } else {
                *at(&vertices, m.index)?
            };

            // the end vertex
            let end_pt = curve.evaluate_point(k, end_param)?;
            // the loop's first vertex where only vertex slots follow to the loop's end and
            // one closes it
            let rest_vertices = (jj + 1..n).all(|i| is_vertex_slot(curve_total + i));
            let closes_at_vertex = rest_vertices
                && (jj + 1 < n || is_vertex_slot(curve_total))
                && !vertices.is_empty();
            let mut me = if closes_at_vertex {
                VertexMatch {
                    found: true,
                    index: 0,
                    distance: 0.0,
                }
            } else {
                find_first_vertex_within_tol_to_pnt(
                    b,
                    &vertices,
                    end_pt,
                    if strict_vertex_tol { 0.0 } else { zone_tol },
                )?
            };
            if jj + 1 == n && !me.found {
                if me.distance < zone_tol * 100.0 {
                    me = find_first_vertex_within_tol_to_pnt(
                        b,
                        &vertices,
                        end_pt,
                        zone_tol + me.distance,
                    )?;
                }
                if !me.found {
                    return Err(SolidError::invalid_input(OP, "loop does not close"));
                }
            }
            // (not upstream) an open curve whose ends lie more than the zone tolerance apart
            // is not an edge from a vertex to itself: an edge made so would have no face
            // across it and leave the body open. The search above reaches twice the zone
            // tolerance, so the end of a curve between the zone tolerance and twice it long
            // (a fillet's rail crossing a crease a few tolerances before the section it ends
            // at) finds the vertex the curve starts at. Its end is then matched by the
            // vertex's own tolerance only, as `strict_vertex_tol` matches every end, and
            // where no vertex is that near the curve ends at a new vertex of its own. Not
            // for the curve that closes the loop, nor where another curve of the loop has
            // both ends at that vertex too: a short seam the face lies on both sides of (a
            // cylinder a few tolerances high) is one edge at one vertex.
            if !strict_vertex_tol && me.found && found_start && jj + 1 < n && !closes_at_vertex {
                let end_vertex = *at(&vertices, me.index)?;
                if end_vertex == start_vertex
                    && start_pt.distance(end_pt) > zone_tol
                    && !seam_partner_at(
                        k,
                        b,
                        &curves_3d,
                        edges.get(loop_edges_from..).unwrap_or_default(),
                        slot + 1..curve_total + n,
                        end_vertex,
                        2.0 * zone_tol,
                    )?
                {
                    let strict = find_first_vertex_within_tol_to_pnt(b, &vertices, end_pt, 0.0)?;
                    if !(strict.found && *at(&vertices, strict.index)? == start_vertex) {
                        me = strict;
                    }
                }
            }

            if me.found {
                let end_vertex = *at(&vertices, me.index)?;
                last_end = Some(end_vertex);
                if found_start {
                    let query = CoincidentEdgeQuery {
                        start_vertex,
                        end_vertex,
                        curve: &curve,
                        // (a new input curve: no edge owns it)
                        curve_owner: None,
                        interval: ivl,
                        tolerance: zone_tol,
                    };
                    if let Some(c) = find_coincident_edge(k, b, &query, &edges, 0)? {
                        if c.max_deviation < zone_tol * 1.0e-3 {
                            // share the coincident edge (the curve is dropped)
                            let coin = *at(&edges, c.index)?;
                            edges.push(coin);
                            if !c.same_orientation {
                                l_orient = 1 - l_orient;
                            }
                            let coin_orient = *at(&edge_orients, c.index)?;
                            edge_orients.push(if coin_orient == l_orient {
                                coin_orient
                            } else {
                                1 - coin_orient
                            });
                            continue;
                        }
                    }
                }
                let e = state.with_kernel_env(k, |k, env| {
                    make_wire_edge(
                        k,
                        b,
                        region,
                        start_vertex,
                        end_vertex,
                        curve,
                        ivl,
                        orient,
                        env,
                    )
                })?;
                edges.push(e);
                if let Some(owner) = curve_owners.get_mut(slot) {
                    *owner = Some(e);
                }
                edge_orients.push(l_orient);
            } else {
                let (e, v) = state.with_kernel_env(k, |k, env| {
                    make_wire_edge_vertex(
                        k,
                        b,
                        region,
                        start_vertex,
                        curve,
                        ivl,
                        orient,
                        end_pt,
                        env,
                    )
                })?;
                edges.push(e);
                if let Some(owner) = curve_owners.get_mut(slot) {
                    *owner = Some(e);
                }
                edge_orients.push(l_orient);
                vertices.push(v);
                last_end = Some(v);
            }
        }
        curve_total += n;
        if n > degenerate {
            sorted_loops.push(n - degenerate);
        }
    }

    // vertex loops
    let mut loop_vertices: Vec<VertexId> = Vec::new();
    for &p in &loop_points {
        let (_shell, v) =
            super::p9::make_shell_vertex_with_context(Some(&mut k.context), b, region, p, state)?;
        loop_vertices.push(v);
    }

    // the edge use of each edge with the wanted orientation
    let mut face_edgeuses: Vec<EdgeuseId> = Vec::new();
    for (i, &e) in edges.iter().enumerate() {
        let o = *at(&edge_orients, i)?;
        for eu in ed::edgeuses(b, e, None, None)? {
            let eo = eu1::orientation(b, eu)?;
            if (eo == OrientType::Same && o == 0) || (eo == OrientType::Opposite && o == 1) {
                face_edgeuses.push(eu);
                break;
            }
        }
    }

    let mut made = MakeFaceAttempt {
        status: Ok(()),
        region: None,
        shell: None,
        face: None,
    };
    let result = make_face_transfer_attempt_with_state(
        k,
        b,
        region,
        &sorted_loops,
        &face_edgeuses,
        &loop_vertices,
        transfer,
        uv_domain,
        orientation,
        &MakeFaceOptions::default(),
        this_face,
        state,
        legacy,
        &mut made,
    );
    out.region = made.region;
    if made.shell.is_some() && out.shell.is_some() {
        out.shell = made.shell;
    }
    out.face = made.face;
    result?;
    made.status?;

    // with curves on surface (or, not upstream, when the caller keeps its UV curves): make
    // the UV trim curves from the given UV curves
    if crv_on_surf || keep_uv_curves {
        let face = out.face.ok_or_else(|| null("no new face"))?;
        // (upstream loops over cpOptUVCurves->GetSize(): a null array is dereferenced)
        let uv: Vec<Curve> = uv_curves
            .ok_or_else(|| null("crv_on_surf without UV curves (upstream dereferences null)"))?;
        // CreateUVTrimCurves(FALSE, &sNewUVCurves, &crCurveOrientations, ..). Not upstream
        // (WR-722): on a face made with its surface's orientation opposite, the
        // upward face use's edge uses run against the loop the orientations are given
        // along, so they are flipped to match them (upstream's tangent test in
        // sm_FindBestUVCurve refuses each exact curve there, and it is projected again)
        let flipped: Vec<OrientType>;
        let orients = if orientation == OrientType::Opposite {
            flipped = orientations
                .iter()
                .map(|&o| {
                    if o == OrientType::Same {
                        OrientType::Opposite
                    } else {
                        OrientType::Same
                    }
                })
                .collect();
            &flipped
        } else {
            &orientations
        };
        let r = face_create_uv_trim_curves(k, b, face, false, uv, orients);
        match r {
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(cause) if cause.upstream_status() == Some(crate::error::SM_ERR) => {
                // delete the edge uses of the face's edges
                for e in face_edges(b, face)? {
                    for eu in ed::edgeuses(b, e, None, None)? {
                        edge_remove(b, e, eu)?;
                    }
                }
                return Err(Failure::new(OP, TopologyFailure::UvTrimCurvesNotMade)
                    .caused_by(cause)
                    .into_error());
            }
            Ok(()) | Err(_) => {}
        }
    }
    Ok(())
}

// ---- GlueEdgesGeneral -----------------------------------------------------------------------

/// `GlueEdgesGeneral`: merges the edge uses of `to_delete` into `surviving` (edges with
/// common vertices; `relative_orientation` says how their curves run), drops the deleted
/// edge, widens the surviving edge's tolerance by `edge_gap`, merges the shells that now
/// touch and, with `do_region_nesting`, places the edge uses in their radial sectors and
/// tests for split regions. A wire `to_delete` is deleted. Nothing happens without both
/// edges or for one edge.
///
/// # Errors
///
/// `SM_ERR` when the edges do not share both vertices; those of the radial sector, edge
/// use and shell edits and of `SmBrep::Notify`'s representation checks;
/// [`SolidError::Unported`] (see the module docs).
#[allow(clippy::too_many_arguments)] // upstream's argument list
pub fn glue_edges_general(
    k: &mut Kernel,
    b: &mut Brep,
    surviving: Option<EdgeId>,
    relative_orientation: OrientType,
    edge_gap: f64,
    do_region_nesting: bool,
    to_delete: Option<EdgeId>,
    inside_faceuses: Option<&[FaceuseId]>,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<()> {
    glue_edges_general_searching(
        k,
        b,
        surviving,
        relative_orientation,
        edge_gap,
        do_region_nesting,
        p6::InfiniteHalf::Searched,
        to_delete,
        inside_faceuses,
        env,
    )
}

/// [`glue_edges_general`] for a caller that says how a split of the infinite region tells
/// its infinite half: by the search (`InfiniteHalf::Searched`, upstream's behaviour), or
/// from a face use the caller knows to lie outside the solid whose shell the glue closes
/// (`InfiniteHalf::Of`, not upstream). Without `do_region_nesting` nothing is split and
/// the argument is not read.
///
/// # Errors
///
/// Those of [`glue_edges_general`].
#[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream routine
pub(crate) fn glue_edges_general_searching(
    k: &mut Kernel,
    b: &mut Brep,
    surviving: Option<EdgeId>,
    relative_orientation: OrientType,
    edge_gap: f64,
    do_region_nesting: bool,
    infinite_half: p6::InfiniteHalf,
    to_delete: Option<EdgeId>,
    inside_faceuses: Option<&[FaceuseId]>,
    env: &mut ed::NotifyEnv<'_>,
) -> Result<()> {
    let (Some(surv), Some(del)) = (surviving, to_delete) else {
        return Ok(());
    };
    if surv == del {
        return Ok(());
    }

    // Notify(SM_NO_PRE_EDIT, this, NULL, NULL)
    let this = this_brep(b);
    brep_notify(b, env, NotifyOperation::PreEdit, [Some(this), None, None])?;

    // a wire edge is just deleted
    if ed::is_wire(b, del)? {
        // status ignored upstream
        delete_edge(k, b, del, env)?;
        return Ok(());
    }

    let surv_ref = (env.key_of)(EntityRef::Edge(surv));
    let brep_ref = p2::brep_ref(b);
    ed::notify(
        b,
        surv,
        env,
        NotifyOperation::PreEdit,
        [Some(surv_ref), Some(brep_ref), None],
    )?;
    // Notify(SM_NO_MERGE_IN_BREP, pSurvivingEdge, pEdgeToDelete, this)
    brep_notify(
        b,
        env,
        NotifyOperation::MergeInBrep,
        [
            Some(p2::NotifyArg::Entity(EntityRef::Edge(surv))),
            Some(p2::NotifyArg::Entity(EntityRef::Edge(del))),
            Some(p2::NotifyArg::Object(brep_ref)),
        ],
    )?;
    let brep_ref = p2::brep_ref(b);
    for f in ed::faces(b, del, None)? {
        // SmFace::Notify(SM_NO_PRE_EDIT, pFace, this, NULL)
        let face_ref = (env.key_of)(EntityRef::Face(f));
        crate::topology::face::p3::notify(
            b,
            f,
            env,
            None,
            NotifyOperation::PreEdit,
            [Some(face_ref), Some(brep_ref), None],
        )?;
    }

    // the same geometry: the same curve over the same interval, or curves within a
    // thousandth of the edge tolerance whose middles agree
    let mut same_geometry = false;
    if relative_orientation == OrientType::Same {
        let surv_ivl = ed::interval(b, surv)?;
        let del_ivl = ed::interval(b, del)?;
        if crate::geom::tol::are_same(surv_ivl.min(), del_ivl.min())
            && crate::geom::tol::are_same(surv_ivl.max(), del_ivl.max())
        {
            match (&b.edge(surv)?.curve, &b.edge(del)?.curve) {
                // when curves are the same (upstream's pointer test; in the arena only two
                // edges without curve)
                (None, None) => same_geometry = true,
                // test the geometry
                (Some(sc), Some(dc)) => {
                    let surv_tol = b.edge(surv)?.tolerance;
                    let tol = surv_tol / 100.0;
                    let dn = dc.natural_interval();
                    let md = sc.curve_max_distance_between(
                        k,
                        &sc.natural_interval(),
                        dc,
                        dn.min(),
                        dn.max(),
                        4,
                        Some(tol),
                    )?;
                    if md.distance < surv_tol / 1000.00 {
                        let t_mid = surv_ivl.evaluate(0.45678);
                        let sp = sc.evaluate_point(k, t_mid)?;
                        let dp = dc.evaluate_point(k, t_mid)?;
                        let tolerance = EFF_ZERO * (1.0 + sp.max_dimension());
                        if sp.distance(dp) < tolerance {
                            same_geometry = true;
                        }
                    }
                }
                // (upstream dereferences the null curve)
                _ => return Err(null("edge without curve")),
            }
        }
    }

    // both vertices must be shared
    let sv_st = ed::start_vertex(b, surv)?;
    let sv_end = ed::other_vertex(b, surv, sv_st)?;
    let dv_st = ed::start_vertex(b, del)?;
    let dv_end = ed::other_vertex(b, del, dv_st)?;
    let st_glued = sv_st == dv_st || sv_st == dv_end;
    let end_glued = sv_end == dv_st || sv_end == dv_end;
    if !st_glued || !end_glued {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::EdgesNotSharingVertices,
        ));
    }

    let mut surv_wire = ed::is_wire(b, surv)?;
    let to_delete_eus = ed::edgeuses(b, del, None, None)?;

    // Remove Edge from the Brep list - the edge record is not deleted
    b.remove_from_edge_list(del);

    let mut test_split: Vec<FaceuseId> = Vec::new();

    // every mated pair, from the end of the list
    let mut jj = to_delete_eus.len();
    while jj >= 2 {
        let deu1 = *at(&to_delete_eus, jj - 2)?;
        let deu2 = *at(&to_delete_eus, jj - 1)?;

        // the radial sector the pair goes into
        let mut sector_eu: Option<EdgeuseId> = None;
        let mut sector_fu: Option<FaceuseId> = None;
        if do_region_nesting {
            if let Some(s) = ignored(ed::find_radial_sector(
                k,
                b,
                surv,
                deu1,
                None,
                OrientType::Same,
                inside_faceuses,
            ))? {
                sector_eu = s.radial_edgeuse;
                sector_fu = s.coincident_faceuse;
            }
        }
        let mut sector = match sector_eu {
            Some(s) => s,
            None => eu1::primary_edgeuse(b, surv)?.ok_or_else(|| null("edge without edge use"))?,
        };

        // coincident faces: take the side whose regions match
        if sector_fu.is_some() {
            let reg = |b: &Brep, eu: Option<EdgeuseId>| -> Result<Option<RegionId>> {
                let eu = eu.ok_or_else(|| null("missing edge use"))?;
                match eu1::shell(b, eu)? {
                    Some(s) => eu1::shell_region(b, s),
                    None => Err(null("edge use without shell")),
                }
            };
            let mate = eu1::mate(b, sector)?;
            let r_del1 = reg(b, Some(deu1))?;
            let r_del2 = reg(b, Some(deu2))?;
            let r_sector = reg(b, Some(sector))?;
            let r_mate = reg(b, mate)?;
            let r_sec_rad = reg(b, eu1::radial(b, sector)?)?;
            let mate_rad = match mate {
                Some(m) => eu1::radial(b, m)?,
                None => None,
            };
            let r_mate_rad = reg(b, mate_rad)?;
            let (m1, m2, s1, s2) = if eu1::orientation(b, deu1)? == eu1::orientation(b, sector)? {
                (
                    r_del1 == r_sec_rad,
                    r_del2 == r_sector,
                    r_del1 == r_mate,
                    r_del2 == r_mate_rad,
                )
            } else {
                (
                    r_del1 == r_sector,
                    r_del2 == r_sec_rad,
                    r_del1 == r_mate_rad,
                    r_del2 == r_mate,
                )
            };
            let switch = if m1 && m2 {
                Some(false)
            } else if s1 && s2 {
                Some(true)
            } else if m1 || m2 {
                Some(false)
            } else if s1 || s2 {
                Some(true)
            } else {
                None
            };
            if switch == Some(true) {
                sector = mate_rad.ok_or_else(|| null("mate without radial"))?;
            }
        }

        // (sbCheckDEU1 is FALSE upstream: the region check of the pair is dead code)

        // different geometry: the pair's UV trim curve no longer fits (status ignored).
        // Not upstream (#18294): nor does one whose interval is no longer the surviving
        // edge's. The sector search may make deu1's trim curve on the edge to delete, after
        // `same_geometry` compared the edges, and a drop that comes back short trims that
        // edge to the curve (`create_uv_trim_curve`'s recovery), not the surviving one.
        if !same_geometry || !trim_curve_spans(b, deu1, surv)? {
            ignore_status(eu1::set_uv_trim_curve(
                b,
                deu1,
                eu1::UvTrimCurveArg::Null,
                0.0,
                true,
                None,
            ))?;
        }

        edge_remove(b, del, deu1)?;
        edge_remove(b, del, deu2)?;

        // a face use to test for a split region
        let shell_of = |b: &Brep, eu: EdgeuseId| eu1::shell(b, eu);
        let mut temp_fu: Option<FaceuseId> = None;
        let sector_mate = eu1::mate(b, sector)?.ok_or_else(|| null("edge use without mate"))?;
        if eu1::is_loop_edgeuse(b, sector)? && shell_of(b, sector)? == shell_of(b, sector_mate)? {
            temp_fu = eu1::faceuse(b, sector)?;
        } else if eu1::is_loop_edgeuse(b, deu1)? && shell_of(b, deu1)? == shell_of(b, deu2)? {
            temp_fu = eu1::faceuse(b, deu1)?;
        }
        if let Some(fu) = temp_fu {
            if !test_split.contains(&fu) {
                test_split.push(fu);
            }
        }

        if relative_orientation == OrientType::Opposite {
            let o1 = eu1::orientation(b, deu1)?;
            let o2 = eu1::orientation(b, deu2)?;
            eu1::set_orientation(b, deu1, o2)?;
            eu1::set_orientation(b, deu2, o1)?;
        }

        let surv_eus = if surv_wire {
            ed::edgeuses(b, surv, None, None)?
        } else {
            Vec::new()
        };
        ed::add_oriented_eu_pair(b, surv, deu1, deu2, Some(sector))?;
        // The moved edge uses now reference `surv`'s curve, interval and orientation, so
        // any gaps cached against `del` are stale (#21432).
        for moved in [deu1, deu2] {
            let use_ = b.edgeuse_mut(moved)?;
            use_.max_edge_face_gap.reset();
            use_.edge_ccw_edge_gap.reset();
            let (cw, vu) = (use_.cw, use_.vertexuse);
            if let Some(cw) = cw {
                b.edgeuse_mut(cw)?.edge_ccw_edge_gap.reset();
            }
            if let Some(vu) = vu {
                b.vertexuse_mut(vu)?.vertex_edge_gap.reset();
            }
        }

        // the surviving edge was a wire: drop its wire edge uses and their vertex uses
        if surv_wire {
            for eu in surv_eus {
                let vu =
                    eu1::vertexuse(b, eu)?.ok_or_else(|| null("edge use without vertex use"))?;
                edge_remove(b, surv, eu)?;
                let v = b
                    .vertexuse(vu)?
                    .vertex
                    .ok_or_else(|| null("vertex use without vertex"))?;
                let list = &mut b.vertex_mut(v)?.vertexuses;
                if let Some(at) = list.iter().position(|&x| x == vu) {
                    list.remove(at);
                }
                b.vertexuse_mut(vu)?.vertex = None;
            }
            surv_wire = false;
        }

        // widen the surviving edge's tolerance to enclose the gap
        let del_tol = b.edge(del)?.tolerance;
        let surv_tol = b.edge(surv)?.tolerance;
        // (smos_Max: a > b ? a : b)
        let max_tol = if del_tol > surv_tol {
            del_tol
        } else {
            surv_tol
        };
        let mut radius = edge_gap + max_tol;
        if radius < edge_gap * 2.0 {
            radius = edge_gap * 2.0;
        }
        if radius > surv_tol * 1.1 {
            ed::set_tolerance(b, surv, radius, true, true)?;
        }

        // Upstream destroys the deleted edge once its last pair has moved
        // (`delete pDeleteEdge`: its destruction notification and attribute cleanup).
        // `del` was already unlinked from `b.edge_list` above via `remove_from_edge_list`.
        if b.edge(del)?.edgeuses.is_empty() {
            ed::destroy_unlisted(k, b, del, env)?;
        }
        jj -= 2;
    }

    // merge the shells the surviving edge's edge uses now connect
    for eu in ed::edgeuses(b, surv, None, None)? {
        let radial = eu1::radial(b, eu)?.ok_or_else(|| null("edge use without radial"))?;
        let del_shell = eu1::shell(b, eu)?.ok_or_else(|| null("edge use without shell"))?;
        let keep_shell = eu1::shell(b, radial)?.ok_or_else(|| null("edge use without shell"))?;
        if del_shell != keep_shell {
            merge_shells(k, b, del_shell, keep_shell, env)?;
        }
    }

    if do_region_nesting {
        // Both region-nesting statuses stay ignored, as upstream does (the fork's 60a8a51
        // `SER`s them). By now the edges are merged and their shells joined: a returned
        // status would report this committed glue as failed, and a stitch that goes on past
        // failed glues (`ignore_problems`) would then skip the glue's bookkeeping (the glued edge's
        // tolerance raised to the gap it now spans). A region left unsplit here is what
        // upstream leaves too.
        let mut marks = Marks::default();
        let mut new_region = None;
        for fu in test_split {
            // each call first resets rpNewRegion to NULL
            let attempt = p6::test_closure_split_region_attempt_telling(
                k,
                b,
                &mut marks,
                env,
                infinite_half,
                fu,
            )?;
            ignore_status(attempt.status)?;
            new_region = attempt.region;
        }
        if ed::is_spine(b, surv)? && new_region.is_none() {
            ignore_status(test_closure_split_region_edge(k, b, env, surv))?;
        }
    }
    Ok(())
}

/// `MergeSelfIntersectionCurves`: imprints each self-intersection curve of the surface of
/// `face` on the face (through both UV curves) and glues the two edges made for it,
/// giving non-manifold edges with four face uses. Returns the glued edges. The merges
/// edit `b` (vertex loops, edge splits and new edges, notified in `env`); `curve_ref`
/// names an edge's curve by the edge and the curve's type code, the curve of an edge a
/// split makes included.
///
/// # Errors
///
/// `SM_ERR` when the second classification does not give one interval; those of the
/// classifications, their B-rep edits, vertex and edge gluing; [`SolidError::Unported`]
/// (the classifications' callees, `GlueVertices`, `GlueEdgesGeneral`'s callees).
pub fn merge_self_intersection_curves(
    k: &mut Kernel,
    b: &mut Brep,
    face: Option<FaceId>,
    tol_3d: f64,
    curves: &[SelfIntersectionCurve],
    env: &mut ed::NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
) -> Result<Vec<EdgeId>> {
    let mut new_edges = Vec::new();
    let mut all_faces: Vec<FaceId> = face.into_iter().collect();
    let face = match face {
        Some(f) => f,
        None if curves.is_empty() => return Ok(new_edges),
        None => return Err(null("surface owner is not a face")),
    };
    // the classifications' curves: curve i is IntersectObject::Curve(i), its UV curves
    // IntersectObject::UvCurve(i, false / true)
    let mut curves_3d: Vec<Curve> = curves.iter().map(|c| c.curve_3d.clone()).collect();
    let uv1: Vec<Option<Curve>> = curves.iter().map(|c| Some(c.uv_curve_1.clone())).collect();
    let uv2: Vec<Option<Curve>> = curves.iter().map(|c| Some(c.uv_curve_2.clone())).collect();
    for (i, c) in curves.iter().enumerate() {
        let tol = tol_3d;
        let curve_3d = IntersectObject::Curve(i);
        let mut merge_objects = SelfMergeObjects {
            b: &mut *b,
            curves_3d: &mut curves_3d,
            uv1: &uv1,
            uv2: &uv2,
            env: &mut *env,
            curve_ref,
        };
        let mut cc1 = classify_on_faces(
            k,
            &mut merge_objects,
            &all_faces,
            face,
            IntersectObject::UvCurve(i, false),
            c.uv_curve_1.natural_interval(),
            tol,
        )?;
        let new_faces = set_curve_and_merge(k, &mut merge_objects, &mut cc1, curve_3d)?;
        all_faces.extend(new_faces);
        // (the intervals are copied: the gluing below edits the B-rep the
        // classification's objects borrow)
        let intervals = cc1.intervals().to_vec();
        for ivl in &intervals {
            if ivl.mid.point_class() != PointClassType::Edge {
                continue;
            }
            let e1 = mid_edge(ivl)?;
            let mut merge_objects = SelfMergeObjects {
                b: &mut *b,
                curves_3d: &mut curves_3d,
                uv1: &uv1,
                uv2: &uv2,
                env: &mut *env,
                curve_ref,
            };
            let mut cc2 = classify_on_faces(
                k,
                &mut merge_objects,
                &all_faces,
                face,
                IntersectObject::UvCurve(i, true),
                ivl.interval,
                tol,
            )?;
            if cc2.size() != 1 {
                continue;
            }
            let new_faces = set_curve_and_merge(k, &mut merge_objects, &mut cc2, curve_3d)?;
            all_faces.extend(new_faces);
            let [ivl2] = cc2.intervals() else {
                return Err(SolidError::topology(
                    OP,
                    TopologyFailure::Defect {
                        why: "the classification held one interval before its merge and \
                              other than one after it; the merge only imprints its intervals",
                    },
                ));
            };
            if ivl2.mid.point_class() != PointClassType::Edge {
                // (SE(SM_ERR): the error is signalled, not returned)
                continue;
            }
            let e2 = mid_edge(ivl2)?;
            let st1 = ed::start_vertex(b, e1)?;
            let end1 = ed::other_vertex(b, e1, st1)?;
            let st2 = ed::start_vertex(b, e2)?;
            let end2 = ed::other_vertex(b, e2, st2)?;
            let v = |x: Option<VertexId>| x.ok_or_else(|| null("edge without vertex"));
            if st1 != st2 {
                glue_vertices(k, b, v(st1)?, v(st2)?, env)?;
            }
            if st1 != end1 && end1 != end2 {
                glue_vertices(k, b, v(end1)?, v(end2)?, env)?;
            }
            if e1 != e2 {
                glue_edges_general(
                    k,
                    b,
                    Some(e1),
                    OrientType::Same,
                    tol,
                    false,
                    Some(e2),
                    None,
                    env,
                )?;
            }
            new_edges.push(e1);
        }
    }
    Ok(new_edges)
}
