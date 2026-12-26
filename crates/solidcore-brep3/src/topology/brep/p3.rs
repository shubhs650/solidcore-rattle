// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
pub(crate) use ::solidcore_brep1::topology::brep::p3::*;
pub(crate) use ::solidcore_brep2::topology::brep::p3::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeHandle, ObjectKey};
use crate::geom::context::{
    is_reserved_key, Context, IdentitySlot, MarkLock, MarkType, ALL_MARKS, MAX_BREP_SERIAL,
    TOPOLOGY_KEY_BASE,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p1::OffsetParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep::p2::{self, NotifyArg, OldSurface};
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edge::{self, NotifyEnv, SetCurveOptions};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology as topo;
use crate::topology::topology_traverser::{self as tt, Entity, FaceTraversalMarks, Marks};
use crate::topology::trimming_tools;
use crate::topology::{
    vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, Region, RegionId, ShellId, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

pub const OP: &str = "topology::brep::p3";

/// Upstream dereferences null here (no `NER`): the FFI guard rejects the input.
pub const fn null_deref(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// A defect of the B-rep's own links ([`TopologyFailure::Defect`]), with the status
/// `SM_ERR_NULL_POINTER` of the `NER` it replaces.
pub fn broken_link(why: &'static str) -> SolidError {
    Failure::new(OP, TopologyFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// A defect ([`TopologyFailure::Defect`]) with the status `SM_ERR` of the `SER` it
/// replaces.
pub fn defect(why: &'static str) -> SolidError {
    SolidError::topology(OP, TopologyFailure::Defect { why })
}

/// Why an edge use has no edge.
pub const EU_NO_EDGE: &str =
    "an edge use has no edge, though the kernel links every edge use to its edge";
/// Why an edge use has no mate.
pub const EU_NO_MATE: &str =
    "an edge use has no mate, though the kernel makes edge uses in mated pairs";
/// Why a vertex use has no vertex.
pub const VU_NO_VERTEX: &str =
    "a vertex use has no vertex, though the kernel links every vertex use to its vertex";
/// Why a face use has no shell.
pub const FU_NO_SHELL: &str =
    "a face use has no shell, though the kernel puts every face use into a shell";
/// Why a loop has no loop use.
pub const LOOP_NO_LU: &str =
    "a loop has no loop use, though the kernel makes every loop with its loop uses";
/// Why a face has no upward face use.
pub const FACE_NO_UP_FU: &str =
    "the face has no upward face use, though the kernel makes every face with its two face uses";
/// Why a vertex loop use has no vertex use.
pub const LU_NO_VU: &str = "a vertex loop use has no vertex use, though the kernel makes every \
                        vertex loop use with its vertex use";

/// A call whose status upstream does not check (no `SER`, or a `void` `Notify`): only
/// [`SolidError::Unported`], the [`SolidError::InvalidInput`] of a null pointer
/// upstream dereferences and the [`SolidError::NotFound`] of a dangling id (a freed
/// pointer upstream) propagate.
pub fn ignore_soft<T>(r: Result<T>) -> Result<()> {
    match r {
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }
            | SolidError::NotFound { .. }),
        ) => Err(e),
        Ok(_) | Err(_) => Ok(()),
    }
}

// ---- the B-rep's own lists (SmOwningTopology::Remove on its list heads) ------------------

/// Methods of [`Brep`] that need more than its own crate has.
pub trait BrepInBrep3: Sized {
    fn remove_region_from_list(&mut self, r: RegionId) -> Result<()>;
}

impl BrepInBrep3 for Brep {
    /// `Remove(pRegion)` on the B-rep's region list: the head moves to the next
    /// region when it is removed (none when the list empties).
    fn remove_region_from_list(&mut self, r: RegionId) -> Result<()> {
        let order = p1::regions(self, None)?;
        if *self.region_list_head == Some(r) {
            let pos = order.iter().position(|&x| x == r);
            let next = pos
                .and_then(|i| order.get(i + 1).or_else(|| order.first()))
                .copied()
                .filter(|&x| x != r);
            *self.region_list_head = next;
        }
        self.fix_region_order();
        self.region_order.retain(|&x| x != r);
        self.region_mut(r)?.in_brep = false;
        Ok(())
    }
}

// ---- unported callees -----------------------------------------------------------------------

// ---- shells and regions (topology.shell) ----------------------------------------------------

// `SmBoolean` `TRUE`.
use crate::error::SM_TRUE as TRUE;

/// `SmRegion::SetIsVoid`.
pub fn region_set_is_void(b: &mut Brep, r: RegionId, is_void: i32) -> Result<()> {
    b.region_mut(r)?.set_is_void(is_void);
    Ok(())
}

/// `SmRegion::IsVoid` as a condition (`TRUE` and `UNSURE` are both non-zero).
pub fn region_is_void(b: &Brep, r: RegionId) -> Result<bool> {
    Ok(b.region(r)?.is_void() != 0)
}

/// `pNewR->m_bIsVoidFlag = pR->m_bIsVoidFlag` (the `SmRegion` member).
pub fn copy_region_void_flag(dst: &mut Brep, r: RegionId, src: &Brep, from: RegionId) -> Result<()> {
    let flag = src.region(from)?.is_void();
    dst.region_mut(r)?.set_is_void(flag);
    Ok(())
}

/// `SmRegion::GetShells` (no attribute filter).
pub fn region_shells(b: &Brep, r: RegionId) -> Result<Vec<ShellId>> {
    b.region(r)?.get_shells(None, |_, _| Ok(true))
}

/// `pShell->m_pList = x; pShell->UpdateListSize()` (the size is recomputed from the
/// members, [`shell::shell_list_size`]).
pub fn set_shell_head(b: &mut Brep, s: ShellId, members: ShellMembers) -> Result<()> {
    b.shell_mut(s)?.members = members;
    Ok(())
}

/// `pShell->m_tShellType = ty`.
pub fn set_shell_type(b: &mut Brep, s: ShellId, ty: ShellType) -> Result<()> {
    b.shell_mut(s)?.set_shell_type(ty.code());
    Ok(())
}

/// Copies the list links of a face use (`m_pNext`, `m_pLast` through the copy map)
/// into `fu`; links derived from the shell's members (`None`) stay derived, from the
/// copied shell's mapped members.
pub fn copy_faceuse_links(
    dst: &mut Brep,
    fu: FaceuseId,
    src: &Brep,
    from: FaceuseId,
    map: &p1::ObjectMap,
) -> Result<()> {
    let link =
        |x: Option<FaceuseId>| x.and_then(|x| mapped(EntityRef::Faceuse(x), map, as_faceuse));
    let links = src
        .faceuse(from)?
        .sibling_links
        .map(|(next, last)| (link(next), link(last)));
    dst.faceuse_mut(fu)?.sibling_links = links;
    Ok(())
}

/// `SmFace::Notify(operation, data1, data2, data3)` of face `f`
/// ([`crate::topology::face::p3::notify`], with no trim cache: none is kept for `b`).
pub fn face_notify(
    b: &mut Brep,
    f: FaceId,
    env: &mut NotifyEnv<'_>,
    operation: NotifyOperation,
    data: [Option<NotifyArg>; 3],
) -> Result<()> {
    let data = data.map(|d| {
        d.map(|d| match d {
            NotifyArg::Entity(e) => (env.key_of)(e),
            NotifyArg::Object(r) => r,
        })
    });
    crate::topology::face::p3::notify(b, f, env, None, operation, data)
}

/// `SmFace::GetVertices` (unit `topology.face_p4`).
pub fn face_vertices(b: &Brep, f: FaceId) -> Result<Vec<VertexId>> {
    // Upstream defaults (SmFace.h:671): no attribute filter, all loops.
    crate::topology::face::p4::vertices(b, f, None, false, None)
}

/// `SmEdgeuse::NormalizedEvaluate(t, bParameterSpaceEval, rPoint, &rFirstDeriv,
/// bOKToMakeUVTrimCurve)` (unit `topology.edgeuse_p3`): the point and first derivative
/// at normalized parameter `t`; a derivative the evaluation does not write keeps the
/// caller's default-constructed `SmVector3d` (`SM_UNDEF_DOUBLE`).
pub fn normalized_evaluate(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    t: f64,
    parameter_space: bool,
    ok_to_make_uv_trim_curve: bool,
) -> Result<(Point3, Vec3)> {
    let eval =
        eu3::normalized_evaluate(k, b, eu, t, parameter_space, true, ok_to_make_uv_trim_curve)?;
    Ok((eval.point, eval.first_deriv.unwrap_or(Vec3::UNDEF)))
}

/// The mark authority used by a deletion's shared traversal body.
pub enum DeletionMarks<'a> {
    /// A table of marks: the deletion's working state, read for its own questions only.
    Indexed(&'a mut Marks),
    /// The caller's notification records, which keep every mark after the call (upstream
    /// keeps them in the objects).
    Retained,
}
impl DeletionMarks<'_> {
    pub(super) fn with_marks<T>(
        &mut self,
        records: &mut crate::topology::topology::NotifyRecords,
        key_of: &dyn Fn(EntityRef) -> ObjectRef,
        body: impl FnOnce(&mut dyn FaceTraversalMarks) -> T,
    ) -> T {
        match self {
            Self::Indexed(marks) => body(*marks),
            Self::Retained => body(&mut RecordMarks { records, key_of }),
        }
    }
}

// ---- helpers --------------------------------------------------------------------------------

/// `pRegion` or, for `None`, `GetInfiniteRegion()`.
pub fn region_or_infinite(b: &Brep, region: Option<RegionId>) -> Option<RegionId> {
    region.or_else(|| b.infinite_region())
}

/// The topology entity `e` as a notification argument.
#[allow(clippy::unnecessary_wraps)]
pub const fn arg(e: EntityRef) -> Option<NotifyArg> {
    Some(NotifyArg::Entity(e))
}

/// The B-rep as a notification argument.
#[allow(clippy::unnecessary_wraps)]
pub const fn brep_arg(b: &Brep) -> Option<NotifyArg> {
    Some(NotifyArg::Object(p2::brep_ref(b)))
}

/// The edge use's vertex (`pEU->GetVertexuse()->GetVertex()`), `NER` on each.
pub fn eu_vertex(b: &Brep, eu: EdgeuseId) -> Result<(VertexuseId, VertexId)> {
    let vu = eu1::vertexuse(b, eu)?.ok_or_else(|| {
        broken_link(
            "an edge use has no vertex use, though the kernel gives every edge use the \
             vertex use at its start",
        )
    })?;
    let v = vertexuse::vertex(b, vu)?.ok_or_else(|| broken_link(VU_NO_VERTEX))?;
    Ok((vu, v))
}

/// `pV->Remove(pVU)`: takes the vertex use off the vertex's list.
pub fn vertex_remove_vertexuse(b: &mut Brep, v: VertexId, vu: VertexuseId) -> Result<()> {
    b.vertex_mut(v)?.vertexuses.retain(|&x| x != vu);
    Ok(())
}

/// `pE->Remove(pEU)`: takes the edge use off the edge's radial list.
pub fn edge_remove_edgeuse(b: &mut Brep, e: EdgeId, eu: EdgeuseId) -> Result<()> {
    b.edge_mut(e)?.edgeuses.retain(|&x| x != eu);
    Ok(())
}

/// `pFU->Remove(pLU)`: takes the loop use off the face use's list.
pub fn faceuse_remove_loopuse(b: &mut Brep, fu: FaceuseId, lu: LoopuseId) -> Result<()> {
    b.faceuse_mut(fu)?.loopuses.retain(|&x| x != lu);
    Ok(())
}

/// `m_pFaceListHead->Remove(pFace); delete pFace`: takes the face off the B-rep's face
/// list, notifies its destruction (`~SmFace`: `SmFace::Notify`, unit
/// `topology.face_p3`), drops the surface it owns, removes it from every attribute
/// it uses (`~SmAObject`'s `ClearAttributes`) and removes its record.
pub fn destroy_face(b: &mut Brep, env: &mut NotifyEnv<'_>, f: FaceId) -> Result<()> {
    b.remove_from_face_list(f);
    destroy_face_unlisted(b, env, f)
}

/// Same as [`destroy_face`] without scanning `face_list`: callers compact `face_list`
/// once afterwards via [`Brep::retain_face_list`].
///
/// Even when the destruction notification or attribute cleanup fails (e.g. `Cancelled`),
/// the face record and its owned surface link are still removed so a face whose face uses
/// were already removed is never left resolvable in the B-rep.
pub fn destroy_face_unlisted(b: &mut Brep, env: &mut NotifyEnv<'_>, f: FaceId) -> Result<()> {
    let notify_res = ignore_soft(face_notify(
        b,
        f,
        env,
        NotifyOperation::Destruction,
        [arg(EntityRef::Face(f)), None, None],
    ));
    let fref = (env.key_of)(EntityRef::Face(f));
    let clear_res = if notify_res.is_ok() {
        env.attributes.clear_attributes(fref.key)
    } else {
        Ok(())
    };
    let expected = p1::default_face_owner(b, f);
    let face = b.face_mut(f)?;
    face.faceuse = None;
    let owned = face
        .surface
        .as_ref()
        .is_some_and(|s| s.owner().is_some_and(|o| o == expected || o == fref));
    if owned {
        face.surface = None;
        b.set_geometry_owner_key(EntityRef::Face(f), None);
    }
    // delete pFace
    b.remove_face_record_unlisted(f)?;
    notify_res?;
    clear_res?;
    Ok(())
}

// ---- construction -----------------------------------------------------------------------------

/// `SmBrep(dThisModelSizeEstimate, dThisLargeSmallSizeRatio, pOptContextForStack)`: a
/// new B-rep with the given size estimate and large/small ratio (upstream defaults
/// [`tol::USE_DEFAULT`], which leave it the kernel context's), the zone tolerance of
/// that estimate ([`tol::brep_size_zone_tol_3d`]), editing disabled, and an
/// infinite void region as its only region; the construction is reported to the
/// context's callbacks (`SmObject::Notify`) under the new B-rep's own kernel identity
/// (the caller holds no key for it yet: [`topology_ref`] with the serial the kernel
/// context issues it, [`notify_serial`], so two new B-reps never share it, and a later
/// [`with_kernel_callbacks`] edit names it the same). [`Brep::key`] stays the caller's.
///
/// # Errors
///
/// Those of the B-rep's region list (a corrupt list); `InvalidInput` while the kernel
/// context's callbacks are lent (a construction inside a lent edit) or for an
/// exhausted identity domain; the construction notification's status is not checked,
/// as upstream.
pub fn new_brep(
    k: &mut Kernel,
    model_size_estimate: f64,
    large_small_size_ratio: f64,
) -> Result<Brep> {
    new_brep_in(k, model_size_estimate, large_small_size_ratio, None)
}

/// Construct under an already reserved caller identity, including the first
/// Construction notification. The native constructor body is shared with `new_brep`.
pub fn new_brep_for_caller(
    k: &mut Kernel,
    model_size_estimate: f64,
    large_small_size_ratio: f64,
    key: ObjectKey,
) -> Result<Brep> {
    if is_reserved_key(key) {
        return Err(RESERVED_KEY);
    }
    new_brep_in(k, model_size_estimate, large_small_size_ratio, Some(key))
}

fn new_brep_in(
    k: &mut Kernel,
    model_size_estimate: f64,
    large_small_size_ratio: f64,
    caller_key: Option<ObjectKey>,
) -> Result<Brep> {
    let mut b = Brep::new();
    // (its Euler operators name geometry owners by their notification identities)
    b.set_naming(crate::topology::NamingScheme::Notify);

    // When asked (should be extremly rare) set SystemTolerance sizes
    // (on the new B-rep alone: the kernel context keeps what its caller configured,
    // and is the tolerance of a B-rep made with the default)
    b.set_this_model_size_estimate(model_size_estimate);
    b.set_this_large_small_size_ratio(large_small_size_ratio);
    *b.tolerance = tol::brep_size_zone_tol_3d(k, &b);

    // Create infinite region and put into brep's region list
    let r = b.add_region_record(Region::default())?;
    b.set_infinite_region(Some(r));
    region_set_is_void(&mut b, r, TRUE)?;
    b.pre_insert_region(r)?;

    // report construction at SmObject::Notify level - skip other levels
    let this = if let Some(key) = caller_key {
        b.set_key(key);
        p2::brep_ref(&b)
    } else {
        let serial = notify_serial(&mut k.context, &mut b)?;
        ObjectRef {
            key: topology_ref(serial, brep_entity()).key,
            ..p2::brep_ref(&b)
        }
    };
    object::notify(
        Some(&mut k.context),
        NotifyOperation::Construction,
        this,
        Some(this),
        None,
        None,
    );
    Ok(b)
}

/// (not upstream) The part of `src`'s kept-trim cover record ([`Brep::trim_cover_raises`])
/// that holds on the copy `b`: each raised edge or vertex whose copy (`reverse_map`,
/// source to copy) still holds the raised value, so the copy fits along it as the source
/// does (`topology::edgeuse::p3::fit_tolerance`).
///
/// # Errors
///
/// Those of [`CopyBrepMap::get_at`] and of reading the copy's entities.
pub fn copy_trim_cover_raises(
    src: &Brep,
    b: &mut Brep,
    reverse_map: &CopyBrepMap<EntityRef>,
) -> Result<()> {
    let mut record = crate::topology::TrimCoverRaises {
        end_checked: src.trim_cover_raises().end_checked,
        ..Default::default()
    };
    for (&e, &(before, after)) in &src.trim_cover_raises().edges {
        if let Some(EntityRef::Edge(c)) = reverse_map.get_at(Some(EntityRef::Edge(e)))? {
            if b.edge(c)?.tolerance.to_bits() == after.to_bits() {
                record.edges.insert(c, (before, after));
            }
        }
    }
    for (&v, &(before, after)) in &src.trim_cover_raises().vertices {
        if let Some(EntityRef::Vertex(c)) = reverse_map.get_at(Some(EntityRef::Vertex(v)))? {
            if b.vertex(c)?.tolerance.to_bits() == after.to_bits() {
                record.vertices.insert(c, (before, after));
            }
        }
    }
    b.set_trim_cover_raises(record);
    Ok(())
}

/// A default `SmTopology` record (flags, user value, marks) for every object of `b`
/// that has none yet, under `key_of`, and for the B-rep itself ([`p2::brep_ref`]).
/// Every C++ topology object carries these fields; the arena keeps them in the
/// caller's [`NotifyEnv::records`], which `SmTopology::Notify` reads for every object a
/// notification names (e.g. both vertices of `SqueezeEdge`'s `SM_NO_MERGE_IN_BREP`).
/// Every edit seeds them ([`with_caller_identities`]), as a B-rep built upstream
/// already has them; a record the caller keeps is left as it is.
pub fn seed_records(
    records: &mut crate::topology::topology::NotifyRecords,
    b: &Brep,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) {
    // (the scan passes every slot, emptied ones too, and the B-rep's key)
    let visits = slot_counts(b).iter().sum::<usize>().saturating_add(1);
    if records.is_empty() {
        // Bulk build (sorted input is O(n)); the same map as entry-by-entry.
        let noted = records.take_visits();
        *records = entities(b)
            .map(|e| key_of(e).key)
            .chain([p2::brep_ref(b).key])
            .map(|k| (k, topo::Topology::default()))
            .collect();
        records.note_visits(usize::try_from(noted).unwrap_or(usize::MAX));
        records.note_visits(visits);
        return;
    }
    records.note_visits(visits);
    for e in entities(b) {
        records.or_default(key_of(e).key);
    }
    records.or_default(p2::brep_ref(b).key);
}

/// [`seed_records`] that visits only the objects `b` gained since this store last seeded
/// this B-rep value under this key scheme ([`seed_records_once`]), so seeding before each
/// of many small edits of a large B-rep walks each object once, not once per edit. The
/// store ends exactly as [`seed_records`] leaves it. The progress is shared with the
/// edits [`with_caller_identities`] runs on `b` under the same keys.
pub fn seed_records_since(
    records: &mut crate::topology::topology::NotifyRecords,
    b: &mut Brep,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) {
    let id = progress_id(b, b.notify_serial(), key_of);
    let instance = b.progress_tag();
    if seed_records_once(records, (id, instance), b, key_of).is_err() {
        seed_records(records, b, key_of);
    }
}

/// The kinds of topology keys with their class type codes (`GetType`), by kind number:
/// the B-rep, then region, shell, face use, face, loop use, loop, edge use, edge,
/// vertex use, vertex.
const TOPOLOGY_TYPE_CODES: [i64; 11] = [
    16011, 16012, 16013, 16022, 16002, 16004, 16003, 16005, 16016, 16006, 16021,
];

/// The B-rep itself as an entity of its topology keys (kind 0, index 0).
pub const fn brep_entity() -> EntityRef {
    EntityRef::Brep(crate::topology::BrepId::from_index(0))
}

/// The kernel-issued topology identity of `e` in the B-rep of serial `serial`
/// ([`notify_serial`]): its class type code and the key `TOPOLOGY_KEY_BASE | serial <<
/// 36 | kind << 32 | index` (kinds as [`topology_entity`] decodes them; the B-rep is
/// kind 0, index 0). Serials are at most `MAX_BREP_SERIAL` (higher bits are dropped).
#[must_use]
pub fn topology_ref(serial: u64, e: EntityRef) -> ObjectRef {
    let (kind, i): (usize, u32) = match e {
        EntityRef::Brep(_) => (0, 0),
        EntityRef::Region(x) => (1, x.index()),
        EntityRef::Shell(x) => (2, x.index()),
        EntityRef::Faceuse(x) => (3, x.index()),
        EntityRef::Face(x) => (4, x.index()),
        EntityRef::Loopuse(x) => (5, x.index()),
        EntityRef::Loop(x) => (6, x.index()),
        EntityRef::Edgeuse(x) => (7, x.index()),
        EntityRef::Edge(x) => (8, x.index()),
        EntityRef::Vertexuse(x) => (9, x.index()),
        EntityRef::Vertex(x) => (10, x.index()),
    };
    ObjectRef {
        type_code: TOPOLOGY_TYPE_CODES.get(kind).copied().unwrap_or(0),
        key: ObjectKey(
            TOPOLOGY_KEY_BASE
                | ((serial & MAX_BREP_SERIAL) << 36)
                | ((kind as u64) << 32)
                | u64::from(i),
        ),
    }
}

/// The entity of the B-rep of serial `serial` that [`topology_ref`] made `key` for;
/// `None` for any other key (another B-rep's, a geometry key, a caller's label).
#[must_use]
pub fn topology_entity(serial: u64, key: ObjectKey) -> Option<EntityRef> {
    use crate::topology::{BrepId, LoopId};
    if key.0 >> 62 != TOPOLOGY_KEY_BASE >> 62 || (key.0 >> 36) & MAX_BREP_SERIAL != serial {
        return None;
    }
    let i = u32::try_from(key.0 & 0xffff_ffff).ok()?;
    Some(match (key.0 >> 32) & 0xf {
        0 if i == 0 => EntityRef::Brep(BrepId::from_index(0)),
        1 => EntityRef::Region(RegionId::from_index(i)),
        2 => EntityRef::Shell(ShellId::from_index(i)),
        3 => EntityRef::Faceuse(FaceuseId::from_index(i)),
        4 => EntityRef::Face(FaceId::from_index(i)),
        5 => EntityRef::Loopuse(LoopuseId::from_index(i)),
        6 => EntityRef::Loop(LoopId::from_index(i)),
        7 => EntityRef::Edgeuse(EdgeuseId::from_index(i)),
        8 => EntityRef::Edge(EdgeId::from_index(i)),
        9 => EntityRef::Vertexuse(VertexuseId::from_index(i)),
        10 => EntityRef::Vertex(VertexId::from_index(i)),
        _ => return None,
    })
}

/// The serial `b`'s objects are notified under through `context` (their topology keys
/// hold it, [`topology_ref`]): the one `context`'s identity domain issued `b`, or a
/// fresh one, kept on `b`. The kernel issues it; a caller can only read it.
///
/// # Errors
///
/// `InvalidInput` once the domain has issued every serial (`MAX_BREP_SERIAL`).
pub fn notify_serial(context: &mut Context, b: &mut Brep) -> Result<u64> {
    context.brep_serial(b.notify_identity_slot())
}

/// The context an edit's geometry identities come from: the one its notifications go
/// through (`env.context`), else the kernel's (nothing is notified then).
pub fn issuer<'c>(kernel: &'c mut Context, env: Option<&'c mut Context>) -> &'c mut Context {
    match env {
        Some(c) => c,
        None => kernel,
    }
}

/// The number of objects [`entities`] yields.
pub fn entity_count(b: &Brep) -> usize {
    b.regions().len()
        + b.shells().len()
        + b.faceuses().len()
        + b.faces().len()
        + b.loopuses().len()
        + b.loops().len()
        + b.edgeuses().len()
        + b.edges().len()
        + b.vertexuses().len()
        + b.vertices().len()
}

/// The refusal of a caller key in the kernel's reserved key range.
pub const RESERVED_KEY: SolidError = SolidError::InvalidInput {
    operation: "topology::brep::p3",
    reason: "a topology key of the caller is in the kernel's reserved key range",
};

/// The objects of each kind an edit of `b` may still allocate: the next `window` ids
/// (arenas only append, so new objects take exactly these).
fn prospective_entities(b: &Brep, window: usize) -> impl Iterator<Item = EntityRef> {
    let next =
        move |len: usize| (len..len.saturating_add(window)).map_while(|i| u32::try_from(i).ok());
    let regions = next(b.regions().len()).map(|i| EntityRef::Region(RegionId::from_index(i)));
    let shells = next(b.shells().len()).map(|i| EntityRef::Shell(ShellId::from_index(i)));
    let faceuses = next(b.faceuses().len()).map(|i| EntityRef::Faceuse(FaceuseId::from_index(i)));
    let faces = next(b.faces().len()).map(|i| EntityRef::Face(FaceId::from_index(i)));
    let loopuses = next(b.loopuses().len()).map(|i| EntityRef::Loopuse(LoopuseId::from_index(i)));
    let loops =
        next(b.loops().len()).map(|i| EntityRef::Loop(crate::topology::LoopId::from_index(i)));
    let edgeuses = next(b.edgeuses().len()).map(|i| EntityRef::Edgeuse(EdgeuseId::from_index(i)));
    let edges = next(b.edges().len()).map(|i| EntityRef::Edge(EdgeId::from_index(i)));
    let vertexuses =
        next(b.vertexuses().len()).map(|i| EntityRef::Vertexuse(VertexuseId::from_index(i)));
    let vertices = next(b.vertices().len()).map(|i| EntityRef::Vertex(VertexId::from_index(i)));
    regions
        .chain(shells)
        .chain(faceuses)
        .chain(faces)
        .chain(loopuses)
        .chain(loops)
        .chain(edgeuses)
        .chain(edges)
        .chain(vertexuses)
        .chain(vertices)
}

/// The number of objects of one kind any edit here allocates at most: the B-rep's own
/// count (`DeleteFace` splits at most that many shells), one per object of a B-rep it
/// reads (copies and merges), three per entry of an input list (`CopyVertices` makes a
/// shell, vertex use and vertex for every entry, repeated ones included, as upstream)
/// and a few for the wire makers.
pub fn allocation_window(b: &Brep, source: Option<&Brep>, inputs: usize) -> usize {
    let n = entity_count(b);
    let m = source.map_or(0, entity_count);
    n.saturating_add(m)
        .saturating_add(inputs.saturating_mul(3))
        .saturating_add(16)
}

/// Every key `key_of` gives `b`'s objects, those an edit may allocate
/// ([`prospective_entities`], `window` of each kind) and the B-rep's own
/// ([`p2::brep_ref`]) is a caller key (below [`crate::geom::context::KERNEL_KEY_BASE`]) or
/// the object's own kernel identity in `context`'s domain ([`topology_ref`] with `b`'s
/// serial there, as [`with_kernel_callbacks`] names them). So no topology object, old or
/// new, shares a key with a curve, nor with another B-rep's kernel-named objects.
///
/// # Errors
///
/// `InvalidInput` for any other key in the reserved range.
pub fn check_keys(
    context: &Context,
    b: &Brep,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
    window: usize,
) -> Result<()> {
    let serial = context.issued_brep_serial(b.notify_identity());
    let own = |e: EntityRef, key: ObjectKey| {
        !is_reserved_key(key) || serial.is_some_and(|s| topology_entity(s, key) == Some(e))
    };
    let all_own = entities(b).into_iter().all(|e| own(e, key_of(e).key))
        && prospective_entities(b, window)
            .into_iter()
            .all(|e| own(e, key_of(e).key))
        && own(brep_entity(), p2::brep_ref(b).key);
    if all_own {
        Ok(())
    } else {
        Err(RESERVED_KEY)
    }
}

/// Runs the edit `edit` of `b` under the caller's identities: `env.key_of` for `b`'s
/// objects and `source` for those of a B-rep it reads (copies or merges from), the
/// B-reps by their [`Brep::key`]. Refuses a key in the kernel's reserved range first,
/// for the objects the edit may create too ([`check_keys`]), then gives every object of both a default `SmTopology` record
/// unless the caller keeps one ([`seed_records`]), as every upstream object carries
/// one; records the caller keeps are used as they are.
///
/// # Errors
///
/// `InvalidInput` for a reserved key; those of `edit`.
pub fn with_caller_identities<R>(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    source: Option<(&Brep, &dyn Fn(EntityRef) -> ObjectRef)>,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>) -> Result<R>,
) -> Result<R> {
    with_caller_identities_for(k, b, env, source, 0, edit)
}

/// [`with_caller_identities`] for an edit that allocates per entry of an input list of
/// `inputs` entries ([`allocation_window`]).
pub fn with_caller_identities_for<R>(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    source: Option<(&Brep, &dyn Fn(EntityRef) -> ObjectRef)>,
    inputs: usize,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>) -> Result<R>,
) -> Result<R> {
    let serial = {
        let context = env.context.as_deref().unwrap_or(&k.context);
        context.issued_brep_serial(b.notify_identity())
    };
    let id = progress_id(b, serial, env.key_of);
    let instance = b.progress_tag();
    {
        let window = allocation_window(b, source.map(|(src, _)| src), inputs);
        let progress = (id.clone(), std::sync::Arc::clone(&instance));
        check_keys_once(env.records, progress, serial, b, env.key_of, window)?;
        if let Some((src, key_of)) = source {
            // (a source is read, never added to)
            let context = env.context.as_deref().unwrap_or(&k.context);
            check_keys(context, src, key_of, 0)?;
            // (the tally: every slot of the source scanned, and the source itself; no
            // prospective object, the window being 0)
            env.records
                .note_visits(slot_counts(src).iter().sum::<usize>().saturating_add(1));
        }
    }
    seed_records_once(env.records, (id, instance), b, env.key_of)?;
    if let Some((src, key_of)) = source {
        seed_records(env.records, src, key_of);
    }
    edit(k, b, env)
}

/// The live-object count of each kind (what [`prospective_entities`] counts from).
fn live_counts(b: &Brep) -> [usize; KINDS] {
    [
        b.regions().len(),
        b.shells().len(),
        b.faceuses().len(),
        b.faces().len(),
        b.loopuses().len(),
        b.loops().len(),
        b.edgeuses().len(),
        b.edges().len(),
        b.vertexuses().len(),
        b.vertices().len(),
    ]
}

/// One past the last arena index (ids are `u32`).
const INDEX_END: usize = (u32::MAX as usize).saturating_add(1);

/// [`check_keys`] of `b` (no source) for one edit, deciding each arena index once
/// per store and B-rep value (`progress`: the [`progress_id`] and
/// [`Brep::progress_tag`]): an index's key depends on the index alone (`key_of`,
/// under the same id), so the objects and prospective indices the check covers are
/// the same, and only those not yet passed are asked. Those are the indices from
/// [`topo::SeedProgress::checked_to`] on, and the emptied slots below it that this
/// edit's window reaches (an index below it that was live then has passed, and an
/// emptied slot stays empty), so an edit asks its new objects and the window's
/// growth, not the whole B-rep. A refusal marks nothing.
pub fn check_keys_once(
    records: &mut topo::NotifyRecords,
    progress: (Vec<u64>, std::sync::Arc<()>),
    serial: Option<u64>,
    b: &Brep,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
    window: usize,
) -> Result<()> {
    let own = |e: EntityRef, key: ObjectKey| {
        !is_reserved_key(key) || serial.is_some_and(|s| topology_entity(s, key) == Some(e))
    };
    let (_, progress) = records
        .progress_for(progress.0, progress.1)
        .ok_or(RESERVED_KEY)?;
    // (the progress only moves once every index this edit covers has passed)
    let mut checked_to = progress.checked_to;
    let mut passed: Vec<(usize, usize)> = Vec::new();
    let mut skipped: Vec<(usize, usize)> = Vec::new();
    let mut visits = 0_usize;
    let kinds = live_counts(b)
        .into_iter()
        .zip(slot_counts(b))
        .zip(checked_to.iter_mut())
        .enumerate();
    for (kind, ((count, slots), to)) in kinds {
        let end = count.saturating_add(window).min(INDEX_END);
        let ask = |i: usize| {
            u32::try_from(i).is_ok_and(|index| {
                let e = kind_entity(kind, index);
                own(e, key_of(e).key)
            })
        };
        if let Some(unchecked) = progress.unchecked.get(kind) {
            for &i in unchecked.range(count..end) {
                if !ask(i) {
                    return Err(RESERVED_KEY);
                }
                passed.push((kind, i));
            }
        }
        let from = *to;
        *to = from.max(slots).max(end);
        visits = visits.saturating_add(to.saturating_sub(from));
        for i in from..*to {
            let covered = (count..end).contains(&i)
                || u32::try_from(i).is_ok_and(|index| is_live(b, kind, index));
            if !covered {
                // (an emptied slot outside the window)
                skipped.push((kind, i));
            } else if !ask(i) {
                return Err(RESERVED_KEY);
            }
        }
    }
    if !own(brep_entity(), p2::brep_ref(b).key) {
        return Err(RESERVED_KEY);
    }
    progress.checked_to = checked_to;
    // (the tally: the indices passed, where they were asked and where they leave the
    // unchecked set; the indices skipped; the B-rep's key)
    visits = visits
        .saturating_add(passed.len())
        .saturating_add(passed.len())
        .saturating_add(skipped.len())
        .saturating_add(1);
    for (kind, i) in passed {
        if let Some(unchecked) = progress.unchecked.get_mut(kind) {
            unchecked.remove(&i);
        }
    }
    for (kind, i) in skipped {
        if let Some(unchecked) = progress.unchecked.get_mut(kind) {
            unchecked.insert(i);
        }
    }
    records.note_visits(visits);
    Ok(())
}

/// [`seed_records`] of `b` for one edit, giving each live object its record once per
/// store and B-rep value (`progress`, as [`check_keys_once`]): records are only
/// removed through [`topo::NotifyRecords`]' own methods, which forget the progress,
/// and a live object below [`topo::SeedProgress::seeded_to`] was live, so seeded,
/// when the mark was set (arenas only append and empty slots for good). So only the
/// slots added since are visited, and the store ends exactly as a full seeding leaves
/// it.
pub fn seed_records_once(
    records: &mut topo::NotifyRecords,
    progress: (Vec<u64>, std::sync::Arc<()>),
    b: &Brep,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<()> {
    let brep_key = p2::brep_ref(b).key;
    let slots = slot_counts(b);
    let (_, progress) = records
        .progress_for(progress.0, progress.1)
        .ok_or(RESERVED_KEY)?;
    let from = progress.seeded_to;
    for (seeded_to, slots) in progress.seeded_to.iter_mut().zip(slots) {
        *seeded_to = slots.max(*seeded_to);
    }
    // (through the store's own methods, so a reset sees what was added)
    for (kind, (from, to)) in from.into_iter().zip(slots).enumerate() {
        records.note_visits(to.saturating_sub(from));
        for index in (from..to).map_while(|i| u32::try_from(i).ok()) {
            if is_live(b, kind, index) {
                records.or_default(key_of(kind_entity(kind, index)).key);
            }
        }
    }
    records.or_default(brep_key);
    records.note_visits(1);
    Ok(())
}

/// Lends the kernel context's notify callbacks and identity domain to a stand-in
/// context for `run` (`Context::lend_notify`; upstream notifies through the B-rep's
/// context, which a `&mut Kernel` edit cannot also borrow) and gives them back
/// afterwards, whatever `run` returns.
///
/// # Errors
///
/// `InvalidInput`, before anything changes, when they are already lent: a lent edit
/// nested in another would notify nobody, in another domain.
pub fn with_lent_context<R>(
    k: &mut Kernel,
    run: impl FnOnce(&mut Kernel, &mut Context) -> R,
) -> Result<R> {
    Context::with_lent_notifications(k, Context::default(), run)
}

/// Runs `edit` of `b` for a caller without identities of its own, notified through
/// `context`: `b`'s objects are named by their kernel identities ([`topology_ref`]
/// with `b`'s serial in `context`'s domain, [`notify_serial`]) and the B-rep by its
/// kernel key for the edit (`Brep::key` is restored afterwards, whatever the result),
/// with a default `SmTopology` record for every existing object of `b` from the start
/// (as every upstream object has one, so a notification sent before any p3 edit runs,
/// e.g. part 5's edge merge, finds the records it reads) and `b`'s own attributes
/// ([`Brep::add_attribute`]) under those identities, so the edit's notifications
/// propagate them as upstream's live on the objects; afterwards `b` gets back the
/// attributes left on its live objects, whatever the result (flags are not kept
/// between edits).
///
/// # Errors
///
/// Those of `edit`; `InvalidInput` for an exhausted identity domain.
pub fn kernel_named_edit<R>(
    k: &mut Kernel,
    context: &mut Context,
    b: &mut Brep,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>) -> Result<R>,
) -> Result<R> {
    let serial = notify_serial(context, b)?;
    let key_of = move |e: EntityRef| topology_ref(serial, e);
    let label = b.key();
    b.set_key(topology_ref(serial, brep_entity()).key);
    let mut records = std::mem::take(&mut k.notify_records);
    let scheme = KeyScheme {
        key_of: &key_of,
        entity_of: &|key| topology_entity(serial, key),
        brep_key: p2::brep_ref(b).key,
        serial: Some(serial),
    };
    reseed_records(&mut records, b, &scheme);
    let mut attributes = crate::geom::attribute::AttributeStore::default();
    // (not upstream) the B-rep's own attributes, under the edit's identities
    let seeded = p2::seed_brep_attributes(&mut attributes, b.take_attributes(), &key_of);
    let r = seeded.and_then(|()| {
        let mut env = NotifyEnv {
            records: &mut records,
            attributes: &mut attributes,
            context: Some(context),
            key_of: &key_of,
        };
        edit(k, b, &mut env)
    });
    // (not upstream: upstream's owners are pointers) the geometry the edit bound under
    // its kernel identities is owned by the B-rep's own once it ends, whatever the
    // result, so a B-rep whose scheme names its entities (`Notify`, `Arena`) keeps its
    // owners where `Brep::owner_identity` and the B-rep check look
    // (tangency-labs/solidcore#2115). A `Caller` B-rep keeps the keys its producer
    // recorded, and an `Unknown` one leaves naming to its caller.
    let naming = b.naming();
    let rebound = if matches!(
        naming,
        crate::topology::NamingScheme::Notify | crate::topology::NamingScheme::Arena
    ) {
        // (not upstream, #13844) only what was written since this value's last rebind under
        // `serial` can own geometry under these keys: that rebind left none (a scheme's
        // identity is never a kernel key, `TOPOLOGY_KEY_BASE`). Without that log, all of `b`.
        let written = b.geometry_written(serial);
        rebind_geometry_owners_among(b, written.as_ref(), key_of, |e| {
            crate::topology::scheme_owner_identity(naming, e)
        })
        .map(|asked| {
            k.work_counters.add_geometry_owner_visits(asked);
            b.mark_geometry_writes(serial);
        })
    } else {
        Ok(())
    };
    b.set_key(label);
    k.notify_records = records;
    let restored =
        p2::restore_decoded_attributes(b, attributes, &|key| topology_entity(serial, key));
    let r = r?;
    restored?;
    rebound?;
    Ok(r)
}

/// Rebinds the geometry `b`'s edges (their curves), edge uses (their UV trim curves) and
/// faces (their surfaces) own under one identity of the same entity (`from`) to another
/// (`to`), recording the new key (not upstream: upstream's owners are pointers, so an
/// owner has one identity). Geometry owned under any other identity is untouched.
///
/// # Errors
///
/// None in practice: the ids walked are `b`'s own.
pub fn rebind_geometry_owners(
    b: &mut Brep,
    session: impl Fn(EntityRef) -> ObjectRef,
    to: impl Fn(EntityRef) -> ObjectRef,
) -> Result<()> {
    rebind_geometry_owners_among(b, None, session, to).map(drop)
}

/// [`rebind_geometry_owners`] asking only the edges, edge uses and faces in `among` (all of
/// `b`'s for `None`), which hold every one whose geometry is owned under `session`: the same
/// candidates in the same order (ascending ids, as the arenas'), so the same writes. Returns
/// how many it asked, for `Kernel::work_counters`.
///
/// # Errors
///
/// None in practice: the ids written are those of `b`'s live entities.
fn rebind_geometry_owners_among(
    b: &mut Brep,
    among: Option<&crate::topology::GeometryWritten>,
    session: impl Fn(EntityRef) -> ObjectRef,
    to: impl Fn(EntityRef) -> ObjectRef,
) -> Result<u64> {
    // (not upstream) the candidates are found by reading, and only they are written (and
    // asked again), so an edit that bound nothing writes nothing: every edit of a stitch
    // ends here
    let owned = |e: EntityRef, owner: Option<ObjectRef>| owner == Some(session(e));
    let mut asked = 0;
    let edges = owned_ids(
        b.edges(),
        among.map(|w| &w.edges[..]),
        &mut asked,
        |id, edge| {
            edge.curve
                .as_ref()
                .is_some_and(|curve| owned(EntityRef::Edge(id), curve.owner()))
        },
    );
    for edge in edges {
        let e = EntityRef::Edge(edge);
        let new_owner = to(e);
        let rebound = b.edge_mut(edge)?.curve.as_mut().is_some_and(|curve| {
            let matched = owned(e, curve.owner());
            if matched {
                curve.set_owner(Some(new_owner), None);
            }
            matched
        });
        if rebound {
            b.set_geometry_owner_key(e, Some(new_owner));
        }
    }
    let edgeuses = owned_ids(
        b.edgeuses(),
        among.map(|w| &w.edgeuses[..]),
        &mut asked,
        |id, eu| {
            eu.uv_trim_curve
                .as_ref()
                .is_some_and(|curve| owned(EntityRef::Edgeuse(id), curve.owner()))
        },
    );
    for eu in edgeuses {
        let e = EntityRef::Edgeuse(eu);
        let new_owner = to(e);
        let rebound = b
            .edgeuse_mut(eu)?
            .uv_trim_curve
            .as_mut()
            .is_some_and(|curve| {
                let matched = owned(e, curve.owner());
                if matched {
                    curve.set_owner(Some(new_owner), None);
                }
                matched
            });
        if rebound {
            b.set_geometry_owner_key(e, Some(new_owner));
        }
    }
    let faces = owned_ids(
        b.faces(),
        among.map(|w| &w.faces[..]),
        &mut asked,
        |id, face| {
            face.surface
                .as_ref()
                .is_some_and(|surface| owned(EntityRef::Face(id), surface.owner()))
        },
    );
    for face in faces {
        let e = EntityRef::Face(face);
        let new_owner = to(e);
        let rebound = b.face_mut(face)?.surface.as_mut().is_some_and(|surface| {
            let matched = owned(e, surface.owner());
            if matched {
                surface.set_owner(Some(new_owner));
            }
            matched
        });
        if rebound {
            b.set_geometry_owner_key(e, Some(new_owner));
            b.sync_face_surface_tolerance(face)?;
        }
    }
    Ok(asked)
}

/// The ids of `arena`'s items for which `owned` holds, ascending: among `among` alone
/// (ascending; ids of no item skipped) when given, else among all. `asked` counts the ids
/// asked.
fn owned_ids<I: crate::topology::ArenaId + Copy, T>(
    arena: &crate::topology::Arena<I, T>,
    among: Option<&[I]>,
    asked: &mut u64,
    owned: impl Fn(I, &T) -> bool,
) -> Vec<I> {
    let count = among.map_or(arena.len(), <[I]>::len);
    *asked = asked.saturating_add(u64::try_from(count).unwrap_or(u64::MAX));
    match among {
        Some(ids) => ids
            .iter()
            .filter(|&&id| arena.get(id).is_some_and(|item| owned(id, item)))
            .copied()
            .collect(),
        None => arena
            .iter()
            .filter(|&(id, item)| owned(id, item))
            .map(|(id, _)| id)
            .collect(),
    }
}

/// Runs `edit` for a caller that keeps no notification state of its own (upstream's
/// objects carry it): through the kernel context's notify callbacks and identity
/// domain, lent for the edit and given back (`with_lent_context`), under the
/// kernel's identities (`kernel_named_edit`).
///
/// Not nestable: inside `edit`, notify through the `env` it is given. A
/// `with_kernel_callbacks` (or the healer's tracked edit) inside `edit` is refused.
///
/// # Errors
///
/// Those of `edit`; `InvalidInput` for a nested call (before anything changes) and for
/// an exhausted identity domain.
pub fn with_kernel_callbacks<R>(
    k: &mut Kernel,
    b: &mut Brep,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>) -> Result<R>,
) -> Result<R> {
    with_lent_context(k, |k, ctx| kernel_named_edit(k, ctx, b, edit))?
}

/// What [`edit_brep`] lends its edit: the notification environment and the traversal
/// marks that the lower-level topology operations take (`delete_face`,
/// `make_edge_in_face`, `stitch_faces`, ...). One set of marks serves the whole edit,
/// as marks are kept across calls under one context.
pub struct EditScope<'s, 'e> {
    /// The notification environment ([`with_kernel_callbacks`]'): the kernel's
    /// identities for the B-rep's objects, its context's callbacks and the B-rep's own
    /// attributes, given back when the edit ends.
    pub env: &'s mut NotifyEnv<'e>,
    /// The traversal marks.
    pub marks: Marks,
}

/// Runs `edit`, a composition of lower-level topology operations on `b`, in one scope
/// (not upstream: upstream's objects carry what a Rust caller must otherwise set up and
/// restore by hand):
///
/// - B-rep editing is enabled ([`Brep::set_editing_enabled`]) for the edit, and the
///   previous flag is restored afterwards;
/// - the notifications run as [`with_kernel_callbacks`] runs them, with `b`'s own
///   attributes carried through the edit and given back;
/// - [`EditScope::marks`] are made once for the edit;
/// - the cached topology fields are refreshed ([`Brep::refresh_cached_topology`])
///   before it returns, so they are true for the caller, as after a public operation.
///
/// All of this also happens when `edit` returns an error. Not nestable, as
/// [`with_kernel_callbacks`]: inside `edit`, pass the scope's `env` and `marks` on.
///
/// # Errors
///
/// Those of `edit`; those of [`with_kernel_callbacks`] (a nested call is refused before
/// anything changes).
pub fn edit_brep<R>(
    k: &mut Kernel,
    b: &mut Brep,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut EditScope<'_, '_>) -> Result<R>,
) -> Result<R> {
    let editing = b.editing_enabled();
    b.set_editing_enabled(true);
    let r = with_kernel_callbacks(k, b, |k, b, env| {
        let mut scope = EditScope {
            env,
            marks: Marks::default(),
        };
        edit(k, b, &mut scope)
    });
    b.set_editing_enabled(editing);
    b.refresh_cached_topology();
    r
}

/// The shift [`api_brep_copy`] moves `source_key`'s keys by when they meet the keys
/// `key_of` gives the same objects of the source (`live`), which the copy's objects
/// get: the first multiple of `1 << 44` that moves every source key off them and
/// stays below the kernel's reserved range; `None` when the namings are disjoint.
///
/// # Errors
///
/// `InvalidInput` when no such shift exists.
pub fn private_source_shift(
    live: &[EntityRef],
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    key_of: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<Option<u64>> {
    use std::collections::BTreeSet;
    let source: BTreeSet<u64> = live.iter().map(|&e| source_key(e).key.0).collect();
    let copy: BTreeSet<u64> = live.iter().map(|&e| key_of(e).key.0).collect();
    if source.is_disjoint(&copy) {
        return Ok(None);
    }
    for m in 1..64_u64 {
        let shift = m << 44;
        let clear = source.iter().all(|&key| {
            key.checked_add(shift)
                .is_some_and(|moved| !is_reserved_key(ObjectKey(moved)) && !copy.contains(&moved))
        });
        if clear {
            return Ok(Some(shift));
        }
    }
    Err(SolidError::invalid_input(
        OP,
        "no private domain for the source's names",
    ))
}

/// Identities and optional separate notification context of a copy's source.
/// `None` means the source shares the destination's notification context.
pub struct CopySource<'a> {
    /// Source topology identities; arena ids alone are not object identities.
    pub key_of: &'a dyn Fn(EntityRef) -> ObjectRef,
    /// Source callbacks when the bodies belong to distinct contexts.
    pub context: Option<&'a mut Context>,
}

// ---- MergeBrep ----------------------------------------------------------------------------------

/// `pFrom->Notify(SM_NO_COPY, pTo, data2, data3)`: every topology `Notify` override
/// (`SmFace::Notify` of `topology.face_p3` included) passes a copy straight to
/// `SmTopology::Notify`, which carries the flags and user values of `this` to `to`
/// (resetting its marks) and then the attributes and callbacks (`SmAObject`).
/// `Notify` is `void`: only the errors of [`ignore_soft`] propagate.
pub fn notify_copy_with_context(
    env: &mut NotifyEnv<'_>,
    source_context: Option<&mut Context>,
    this: ObjectRef,
    to: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) -> Result<()> {
    // (a new object's SmTopology constructor makes its record; an object the caller
    // keeps no record for has the constructor's values)
    for key in core::iter::once(this.key).chain(to.map(|t| t.key)) {
        env.records.or_default(key);
    }
    ignore_soft(topo::notify(
        &mut *env.records,
        &mut *env.attributes,
        match source_context {
            Some(context) => Some(context),
            None => env.context.as_deref_mut(),
        },
        NotifyOperation::Copy,
        this,
        to,
        data2,
        data3,
    ))
}

/// The copy recorded for `from` cast to the expected kind.
pub fn mapped<T>(
    from: EntityRef,
    map: &p1::ObjectMap,
    cast: impl Fn(EntityRef) -> Option<T>,
) -> Option<T> {
    p1::get_object_map(from, map).and_then(cast)
}

pub const fn as_region(e: EntityRef) -> Option<RegionId> {
    match e {
        EntityRef::Region(r) => Some(r),
        _ => None,
    }
}

pub const fn as_shell(e: EntityRef) -> Option<ShellId> {
    match e {
        EntityRef::Shell(s) => Some(s),
        _ => None,
    }
}

pub const fn as_loopuse(e: EntityRef) -> Option<LoopuseId> {
    match e {
        EntityRef::Loopuse(x) => Some(x),
        _ => None,
    }
}

pub const fn as_edgeuse(e: EntityRef) -> Option<EdgeuseId> {
    match e {
        EntityRef::Edgeuse(x) => Some(x),
        _ => None,
    }
}

pub const fn as_vertexuse(e: EntityRef) -> Option<VertexuseId> {
    match e {
        EntityRef::Vertexuse(x) => Some(x),
        _ => None,
    }
}

pub const fn as_faceuse(e: EntityRef) -> Option<FaceuseId> {
    match e {
        EntityRef::Faceuse(x) => Some(x),
        _ => None,
    }
}

// ---- DeleteFace ---------------------------------------------------------------------------------

/// The optional arguments of [`delete_face`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeleteFaceOptions {
    /// `bDeleteEdgesVertices` (default `FALSE`): also delete the edges and vertices
    /// left hanging (wire edges, shell vertices) once the face is gone.
    pub delete_edges_vertices: bool,
    /// `bDoRegionNesting` (default `TRUE`): combine regions and shells as needed.
    pub do_region_nesting: bool,
    /// `pOptRegionToKeep` (default `NULL`): the region kept when two merge.
    pub region_to_keep: Option<RegionId>,
}

impl Default for DeleteFaceOptions {
    fn default() -> Self {
        Self {
            delete_edges_vertices: false,
            do_region_nesting: true,
            region_to_keep: None,
        }
    }
}

pub fn resolve_merged_shell(
    merged_into: &std::collections::BTreeMap<ShellId, ShellId>,
    mut s: ShellId,
) -> ShellId {
    let mut hops = 0usize;
    while let Some(&next) = merged_into.get(&s) {
        if next == s || hops > merged_into.len() {
            break;
        }
        s = next;
        hops += 1;
    }
    s
}

/// All vertices on all loops of `fu`, used to build the post-deletion connectivity DSU.
fn faceuse_all_vertices(b: &Brep, fu: FaceuseId) -> Result<Vec<VertexId>> {
    let mut out = Vec::new();
    for lu in eu1::faceuse_loopuses(b, fu, false, None)? {
        if lu1::is_vertex_loopuse(b, lu)? {
            if let Some(vu) = lu1::vertexuse(b, lu)? {
                if let Some(v) = vertexuse::vertex(b, vu)? {
                    out.push(v);
                }
            }
        } else {
            for eu in lu1::edgeuses(b, lu, None, None)? {
                if let Some(vu) = eu1::vertexuse(b, eu)? {
                    if let Some(v) = vertexuse::vertex(b, vu)? {
                        out.push(v);
                    }
                }
            }
        }
    }
    Ok(out)
}

/// Map-backed disjoint-set union over vertices for offline reverse replay of deleted wire
/// edges (no slice indexing; `O(E log V)`).
#[derive(Default)]
struct VertexDsu {
    parent: std::collections::BTreeMap<VertexId, VertexId>,
    rank: std::collections::BTreeMap<VertexId, u8>,
    face_entry: std::collections::BTreeMap<VertexId, VertexId>,
    unseeded: std::collections::BTreeMap<VertexId, Vec<usize>>,
}

impl VertexDsu {
    fn find(&mut self, mut x: VertexId) -> VertexId {
        let mut root = x;
        while let Some(&p) = self.parent.get(&root) {
            if p == root {
                break;
            }
            root = p;
        }
        while let Some(&p) = self.parent.get(&x) {
            if p == root {
                break;
            }
            self.parent.insert(x, root);
            x = p;
        }
        root
    }

    fn union(&mut self, a: VertexId, b: VertexId) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return;
        }
        let rank_a = self.rank.get(&ra).copied().unwrap_or(0);
        let rank_b = self.rank.get(&rb).copied().unwrap_or(0);
        let (keep, drop) = if rank_a < rank_b { (rb, ra) } else { (ra, rb) };
        self.parent.insert(drop, keep);
        if rank_a == rank_b {
            self.rank.insert(keep, rank_a.saturating_add(1));
        }
        if let Some(fv) = self.face_entry.remove(&drop) {
            self.face_entry.entry(keep).or_insert(fv);
        }
        if let Some(mut moved) = self.unseeded.remove(&drop) {
            let dst = self.unseeded.entry(keep).or_default();
            if dst.len() < moved.len() {
                moved.append(dst);
                *dst = moved;
            } else {
                dst.append(&mut moved);
            }
        }
    }
}

/// Replays `deleted_wires` in reverse against the surviving face/wire graph of `shell` to
/// find the last `wire_split_shell` seed vertex `v2` that moved each surviving face
/// component into a new shell in per-edge deletion order.
fn compute_wire_split_seeds(
    b: &Brep,
    all_fus: &[FaceuseId],
    wires: &[EdgeuseId],
    deleted_wires: &[(VertexId, VertexId)],
) -> Result<Vec<VertexId>> {
    use std::collections::{BTreeMap, BTreeSet};

    if all_fus.is_empty() || deleted_wires.is_empty() {
        return Ok(Vec::new());
    }

    let mut dsu = VertexDsu::default();
    let mut face_verts: BTreeSet<VertexId> = BTreeSet::new();
    let mut incident: BTreeSet<VertexId> = BTreeSet::new();

    for &fu in all_fus {
        let verts = faceuse_all_vertices(b, fu)?;
        let Some(&first) = verts.first() else {
            continue;
        };
        for &v in &verts {
            face_verts.insert(v);
            incident.insert(v);
            let r = dsu.find(v);
            dsu.face_entry.entry(r).or_insert(v);
        }
        for &v in verts.iter().skip(1) {
            dsu.union(first, v);
        }
    }
    for &eu in wires {
        let (_, v1) = eu_vertex(b, eu)?;
        incident.insert(v1);
        if let Some(mate) = eu1::mate(b, eu)? {
            let (_, v2) = eu_vertex(b, mate)?;
            incident.insert(v2);
            dsu.union(v1, v2);
        }
    }

    let live_in_shell = incident.clone();
    let mut seen_roots: BTreeSet<VertexId> = BTreeSet::new();
    let mut comp_seeds: Vec<Option<VertexId>> = Vec::new();
    for &v in &face_verts {
        let r = dsu.find(v);
        if seen_roots.insert(r) {
            let idx = comp_seeds.len();
            comp_seeds.push(None);
            dsu.unseeded.insert(r, vec![idx]);
        }
    }

    // Replay deleted wire edges backwards from the last deleted edge to the first.
    // The first split putting a component on the `v2` side is the last `wire_split_shell`
    // call that reordered that component in forward execution.
    let mut wire_adj: BTreeMap<VertexId, Vec<VertexId>> = BTreeMap::new();
    for &(v1, v2) in deleted_wires.iter().rev() {
        let v1_live = incident.contains(&v1) || b.vertex(v1).is_ok();
        let v2_live = incident.contains(&v2) || b.vertex(v2).is_ok();
        if v1 != v2 && v1_live && v2_live {
            let r1 = dsu.find(v1);
            let r2 = dsu.find(v2);
            if r1 != r2 {
                if let Some(comps) = dsu.unseeded.remove(&r2) {
                    let seed = if live_in_shell.contains(&v2) {
                        Some(v2)
                    } else {
                        // `v2` was a deleted wire vertex (or only survives on another
                        // shell): trace the still-present wire chain from `v2` to the
                        // first vertex on a surviving face/wire of this shell.
                        let mut stack = vec![v2];
                        let mut seen = BTreeSet::from([v2]);
                        let mut entry = None;
                        while let Some(u) = stack.pop() {
                            if live_in_shell.contains(&u) {
                                entry = Some(u);
                                break;
                            }
                            if let Some(nbrs) = wire_adj.get(&u) {
                                for &w in nbrs {
                                    if seen.insert(w) {
                                        stack.push(w);
                                    }
                                }
                            }
                        }
                        entry.or_else(|| dsu.face_entry.get(&r2).copied())
                    };
                    if let Some(seed) = seed {
                        for c in comps {
                            if let Some(slot) = comp_seeds.get_mut(c) {
                                *slot = Some(seed);
                            }
                        }
                    }
                }
            }
        }
        wire_adj.entry(v1).or_default().push(v2);
        wire_adj.entry(v2).or_default().push(v1);
        incident.insert(v1);
        incident.insert(v2);
        dsu.union(v1, v2);
    }

    Ok(comp_seeds.into_iter().flatten().collect())
}

/// First vertex on any loop of `fu`, used as a seed for shell traversal.
fn faceuse_seed_vertex(b: &Brep, fu: FaceuseId) -> Result<Option<VertexId>> {
    for lu in eu1::faceuse_loopuses(b, fu, false, None)? {
        if lu1::is_vertex_loopuse(b, lu)? {
            if let Some(vu) = lu1::vertexuse(b, lu)? {
                if let Some(v) = vertexuse::vertex(b, vu)? {
                    return Ok(Some(v));
                }
            }
        } else if let Some(EntityRef::Edgeuse(eu)) = lu1::eu_or_vu(b, lu)? {
            if let Some(vu) = eu1::vertexuse(b, eu)? {
                if let Some(v) = vertexuse::vertex(b, vu)? {
                    return Ok(Some(v));
                }
            }
        }
    }
    Ok(None)
}

/// Generation-stamped arena-index mask with overflow `BTreeSet` fallback for O(1) membership
/// and O(1) reset across shells without any out-of-bounds panic risk.
pub struct StampMask {
    stamps: Vec<u32>,
    gen: u32,
    overflow: std::collections::BTreeSet<u32>,
}

impl StampMask {
    fn new() -> Self {
        Self {
            stamps: Vec::new(),
            gen: 0,
            overflow: std::collections::BTreeSet::new(),
        }
    }

    fn clear_for_slots(&mut self, slots: usize) {
        self.overflow.clear();
        if self.stamps.len() < slots {
            self.stamps.resize(slots, 0);
        }
        if let Some(next) = self.gen.checked_add(1) {
            self.gen = next;
        } else {
            self.stamps.fill(0);
            self.gen = 1;
        }
    }

    #[inline]
    fn contains(&self, raw: u32) -> bool {
        let idx = raw as usize;
        match self.stamps.get(idx) {
            Some(&s) => s == self.gen,
            None => self.overflow.contains(&raw),
        }
    }

    #[inline]
    fn insert(&mut self, raw: u32) {
        let idx = raw as usize;
        if let Some(slot) = self.stamps.get_mut(idx) {
            *slot = self.gen;
        } else {
            self.overflow.insert(raw);
        }
    }
}

/// Reconciles every surviving touched shell after a batch deletion: destroys empty
/// shells, gives surviving isolated vertices their own vertex shells, and splits any
/// disconnected shell into one shell per connected component in a single pass.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn reconcile_shells_after_batch(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    touched_shells: &std::collections::BTreeSet<ShellId>,
    merged_into: &std::collections::BTreeMap<ShellId, ShellId>,
    shell_wire_edges: &std::collections::BTreeMap<ShellId, Vec<EdgeId>>,
    deleted_edges: &std::collections::BTreeSet<EdgeId>,
    deleted_wire_endpoints: &std::collections::BTreeMap<ShellId, Vec<(VertexId, VertexId)>>,
) -> Result<()> {
    use std::collections::{BTreeMap, BTreeSet};

    if touched_shells.is_empty() {
        return Ok(());
    }

    // Resolve surviving wire edgeuses from the pre-indexed wire map (avoids rescanning
    // `edge_list`).
    let mut shell_wires: BTreeMap<ShellId, Vec<EdgeuseId>> = BTreeMap::new();
    let mut seen_wires: BTreeSet<EdgeId> = BTreeSet::new();
    for wire_list in shell_wire_edges.values() {
        for &e in wire_list {
            if deleted_edges.contains(&e) || !seen_wires.insert(e) || !edge::is_wire(b, e)? {
                continue;
            }
            let Some(eu) = eu1::primary_edgeuse(b, e)? else {
                continue;
            };
            if let EdgeuseOwner::Shell(Some(raw_s)) = b.edgeuse(eu)?.owner {
                let s = resolve_merged_shell(merged_into, raw_s);
                if s != raw_s {
                    b.edgeuse_mut(eu)?.owner = EdgeuseOwner::Shell(Some(s));
                    if let Some(mate) = eu1::mate(b, eu)? {
                        b.edgeuse_mut(mate)?.owner = EdgeuseOwner::Shell(Some(s));
                    }
                }
                if touched_shells.contains(&s) {
                    shell_wires.entry(s).or_default().push(eu);
                }
            }
        }
    }

    let mut shell_iso_verts: BTreeMap<ShellId, Vec<VertexuseId>> = BTreeMap::new();
    let mut iso_candidates: Vec<(VertexuseId, ShellId)> = Vec::new();
    for &v in b.vertex_list() {
        let Some(&vu) = b.vertex(v)?.vertexuses.first() else {
            continue;
        };
        if let VertexuseOwner::Shell(Some(raw_s)) = b.vertexuse(vu)?.owner {
            iso_candidates.push((vu, raw_s));
        }
    }
    for (vu, raw_s) in iso_candidates {
        let s = resolve_merged_shell(merged_into, raw_s);
        if s != raw_s {
            b.vertexuse_mut(vu)?.owner = VertexuseOwner::Shell(Some(s));
        }
        if touched_shells.contains(&s) {
            shell_iso_verts.entry(s).or_default().push(vu);
        }
    }

    let mut visited_fus = StampMask::new();
    let mut visited_eus = StampMask::new();
    let mut comp_fu_mask = StampMask::new();

    for &shell in touched_shells {
        if merged_into.contains_key(&shell) {
            continue;
        }
        let all_fus = match &b.shell(shell)?.members {
            ShellMembers::Faceuses(list) => list.clone(),
            _ => Vec::new(),
        };
        let wires = shell_wires.remove(&shell).unwrap_or_default();
        let iso_verts = shell_iso_verts.remove(&shell).unwrap_or_default();

        if all_fus.is_empty() && wires.is_empty() && iso_verts.is_empty() {
            if let Some(r) = eu1::shell_region(b, shell)? {
                shell::region_remove_shell(b, r, shell)?;
            }
            shell::destroy(k, b, shell, env)?;
            continue;
        }

        let region = eu1::shell_region(b, shell)?.ok_or(null_deref("shell without region"))?;

        if all_fus.is_empty() && wires.is_empty() {
            // Only isolated vertices remain: keep the first in `shell`, spawn new vertex
            // shells for the rest.
            let mut iter = iso_verts.into_iter();
            if let Some(first_vu) = iter.next() {
                set_shell_type(b, shell, ShellType::Vertex)?;
                set_shell_head(b, shell, ShellMembers::Vertexuse(first_vu))?;
                b.vertexuse_mut(first_vu)?.owner = VertexuseOwner::Shell(Some(shell));
            }
            for vu in iter {
                let new_s = b.add_shell_record(crate::topology::Shell {
                    region: Some(region),
                    ..crate::topology::Shell::default()
                })?;
                shell::region_post_insert_shell(b, region, new_s)?;
                set_shell_type(b, new_s, ShellType::Vertex)?;
                set_shell_head(b, new_s, ShellMembers::Vertexuse(vu))?;
                b.vertexuse_mut(vu)?.owner = VertexuseOwner::Shell(Some(new_s));
            }
            continue;
        }

        // Any isolated vertices alongside faces/wires get their own vertex shells.
        for vu in iso_verts {
            let new_s = b.add_shell_record(crate::topology::Shell {
                region: Some(region),
                ..crate::topology::Shell::default()
            })?;
            shell::region_post_insert_shell(b, region, new_s)?;
            set_shell_type(b, new_s, ShellType::Vertex)?;
            set_shell_head(b, new_s, ShellMembers::Vertexuse(vu))?;
            b.vertexuse_mut(vu)?.owner = VertexuseOwner::Shell(Some(new_s));
        }

        let wire_split_seeds = deleted_wire_endpoints
            .get(&shell)
            .map(|dw| compute_wire_split_seeds(b, &all_fus, &wires, dw))
            .transpose()?
            .unwrap_or_default();

        // Partition `all_fus` and `wires` into connected components in one pass.
        // Track visited entities explicitly because `shell_traversal_with_marks` advances
        // `lock`'s mark generation on each call.
        let mut lock = MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
        let mut marks = Marks::default();
        visited_fus.clear_for_slots(b.faceuses().slot_count());
        let track_eus = !wires.is_empty();
        if track_eus {
            visited_eus.clear_for_slots(b.edgeuses().slot_count());
        }
        let mut components: Vec<(Vec<FaceuseId>, Vec<EdgeuseId>, bool)> = Vec::new();

        let walk_res: Result<()> = (|| {
            for &seed_v in &wire_split_seeds {
                let mut comp_eus = Vec::new();
                let mut comp_fus = Vec::new();
                tt::shell_traversal_with_marks(
                    k,
                    b,
                    &mut marks,
                    seed_v,
                    shell,
                    Some(&mut comp_eus),
                    Some(&mut comp_fus),
                    &lock,
                )?;
                if comp_fus.iter().any(|fu| visited_fus.contains(fu.index())) {
                    continue;
                }
                for &fu in &comp_fus {
                    visited_fus.insert(fu.index());
                }
                if track_eus {
                    for &eu in &comp_eus {
                        visited_eus.insert(eu.index());
                    }
                }
                if !comp_fus.is_empty() || !comp_eus.is_empty() {
                    components.push((comp_fus, comp_eus, true));
                }
            }
            for &fu in &all_fus {
                if visited_fus.contains(fu.index()) {
                    continue;
                }
                let Some(seed_v) = faceuse_seed_vertex(b, fu)? else {
                    continue;
                };
                let mut comp_eus = Vec::new();
                let mut comp_fus = Vec::new();
                tt::shell_traversal_with_marks(
                    k,
                    b,
                    &mut marks,
                    seed_v,
                    shell,
                    Some(&mut comp_eus),
                    Some(&mut comp_fus),
                    &lock,
                )?;
                for &fu_id in &comp_fus {
                    visited_fus.insert(fu_id.index());
                }
                if track_eus {
                    for &eu_id in &comp_eus {
                        visited_eus.insert(eu_id.index());
                    }
                }
                if !comp_fus.is_empty() || !comp_eus.is_empty() {
                    components.push((comp_fus, comp_eus, false));
                }
            }
            for &eu in &wires {
                if visited_eus.contains(eu.index()) {
                    continue;
                }
                let (_, seed_v) = eu_vertex(b, eu)?;
                let mut comp_eus = Vec::new();
                let mut comp_fus = Vec::new();
                tt::shell_traversal_with_marks(
                    k,
                    b,
                    &mut marks,
                    seed_v,
                    shell,
                    Some(&mut comp_eus),
                    Some(&mut comp_fus),
                    &lock,
                )?;
                for &fu_id in &comp_fus {
                    visited_fus.insert(fu_id.index());
                }
                for &eu_id in &comp_eus {
                    visited_eus.insert(eu_id.index());
                }
                if !comp_fus.is_empty() || !comp_eus.is_empty() {
                    components.push((comp_fus, comp_eus, false));
                }
            }
            Ok(())
        })();
        lock.release(core::slice::from_mut(&mut k.context))?;
        walk_res?;

        if components.len() <= 1 {
            if all_fus.is_empty() {
                if let Some((_, comp0_eus, _)) = components.first() {
                    if let Some(&first_eu) = comp0_eus
                        .iter()
                        .find(|&&eu| eu1::is_shell_edgeuse(b, eu).unwrap_or(false))
                        .or_else(|| wires.first())
                    {
                        set_shell_type(b, shell, ShellType::Wire)?;
                        set_shell_head(b, shell, ShellMembers::Edgeuse(first_eu))?;
                    }
                }
            } else if let Some((mut comp0_fus, _, true)) = components.pop() {
                // Match `wire_split_shell`'s face-use order when a wire split moved this
                // component out of the wire-bearing shell.
                for &fu in &all_fus {
                    if !visited_fus.contains(fu.index()) {
                        comp0_fus.push(fu);
                    }
                }
                shell::shell_set_faceuses(b, shell, comp0_fus)?;
            }
            if let Some(faces) = crate::topology::integrity::derived_shell_faces(b, shell) {
                b.shell_mut(shell)?.faces = faces;
            }
            continue;
        }

        // Multiple disconnected components: matching `delete_face_nesting`, move each
        // earlier component into a new shell in `O(|shell|)` total time and keep the last
        // component in `shell`. Unseeded components preserve their original `all_fus` order.
        let Some((mut last_fus, last_eus, last_seeded)) = components.pop() else {
            continue;
        };
        if !last_seeded && !last_fus.is_empty() {
            comp_fu_mask.clear_for_slots(b.faceuses().slot_count());
            for &fu in &last_fus {
                comp_fu_mask.insert(fu.index());
            }
            last_fus = all_fus
                .iter()
                .copied()
                .filter(|fu| comp_fu_mask.contains(fu.index()))
                .collect();
        }
        for &fu in &all_fus {
            if !visited_fus.contains(fu.index()) {
                last_fus.push(fu);
            }
        }

        for (mut comp_fus, comp_eus, seeded) in components {
            if !seeded && !comp_fus.is_empty() {
                comp_fu_mask.clear_for_slots(b.faceuses().slot_count());
                for &fu in &comp_fus {
                    comp_fu_mask.insert(fu.index());
                }
                comp_fus = all_fus
                    .iter()
                    .copied()
                    .filter(|fu| comp_fu_mask.contains(fu.index()))
                    .collect();
            }
            let new_shell = b.add_shell_record(crate::topology::Shell {
                region: Some(region),
                ..crate::topology::Shell::default()
            })?;
            shell::region_post_insert_shell(b, region, new_shell)?;

            if comp_fus.is_empty() {
                let mut first_wire: Option<EdgeuseId> = None;
                for &eu in &comp_eus {
                    if eu1::is_shell_edgeuse(b, eu)? {
                        if first_wire.is_none() {
                            first_wire = Some(eu);
                        }
                        b.edgeuse_mut(eu)?.owner = EdgeuseOwner::Shell(Some(new_shell));
                    }
                }
                if let Some(first_wire) = first_wire {
                    set_shell_type(b, new_shell, ShellType::Wire)?;
                    set_shell_head(b, new_shell, ShellMembers::Edgeuse(first_wire))?;
                }
            } else {
                set_shell_type(b, new_shell, ShellType::Faceuse)?;
                shell::shell_set_faceuses(b, new_shell, comp_fus)?;
                for &eu in &comp_eus {
                    if eu1::is_shell_edgeuse(b, eu)? {
                        b.edgeuse_mut(eu)?.owner = EdgeuseOwner::Shell(Some(new_shell));
                    }
                }
                if let Some(faces) = crate::topology::integrity::derived_shell_faces(b, new_shell) {
                    b.shell_mut(new_shell)?.faces = faces;
                }
            }
        }

        if last_fus.is_empty() {
            if let Some(&first_eu) = last_eus
                .iter()
                .find(|&&eu| eu1::is_shell_edgeuse(b, eu).unwrap_or(false))
            {
                set_shell_type(b, shell, ShellType::Wire)?;
                set_shell_head(b, shell, ShellMembers::Edgeuse(first_eu))?;
            }
            b.shell_mut(shell)?.faces.clear();
        } else {
            set_shell_type(b, shell, ShellType::Faceuse)?;
            shell::shell_set_faceuses(b, shell, last_fus)?;
            if let Some(faces) = crate::topology::integrity::derived_shell_faces(b, shell) {
                b.shell_mut(shell)?.faces = faces;
            }
        }
    }

    Ok(())
}

/// The region nesting part of [`delete_face`] (under its mark lock): drops the shell
/// when nothing is left in it, else splits the topology left in it into connected
/// shells (the last new shell's children go back to the original shell).
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn delete_face_nesting(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    marks: &mut DeletionMarks<'_>,
    lock: &mut MarkLock,
    shell: ShellId,
    any_edgeuse: Option<EdgeuseId>,
    verts: &mut [Option<VertexId>],
    vertex_count: &mut usize,
    new_shell_vertex_count: usize,
) -> Result<()> {
    // (unsigned counts upstream)
    let remaining = |c: usize| c.wrapping_sub(new_shell_vertex_count);
    let mut vertices_needing_new_shell = 0usize;
    if any_edgeuse.is_none() && remaining(*vertex_count) == 0 {
        let r = eu1::shell_region(b, shell)?.ok_or(null_deref("shell without region"))?;
        shell::region_remove_shell(b, r, shell)?;
        // delete pShell
        shell::destroy(k, b, shell, env)?;
    } else {
        // Vertex-only loops supply no boundary edgeuse. An attached wire
        // can nevertheless survive after the shell loses its last faceuse.
        let mut any_edgeuse = any_edgeuse;
        if shell::shell_list_size(b, shell)? == 0 && any_edgeuse.is_none() {
            'vertices: for v in verts.iter().flatten().copied() {
                for vu in vertex::vertexuses(b, v)? {
                    if !vertexuse::is_edge_vertexuse(b, vu)? {
                        continue;
                    }
                    let eu = vertexuse::edgeuse(b, vu)?
                        .ok_or(null_deref("edge vertex use without edge use"))?;
                    if eu1::is_shell_edgeuse(b, eu)? && eu1::shell(b, eu)? == Some(shell) {
                        any_edgeuse = Some(eu);
                        break 'vertices;
                    }
                }
            }
        }

        // See if shell is now a wire shell - if it is point it to an edgeuse
        if shell::shell_list_size(b, shell)? == 0 {
            if let Some(eu) = any_edgeuse {
                set_shell_head(b, shell, ShellMembers::Edgeuse(eu))?;
                set_shell_type(b, shell, ShellType::Wire)?;
            }
        }
        // (an empty list is only an SE(SM_ERR) upstream)

        // single/multiple shell check
        let mut need_traversal = true;
        for v in verts.iter().flatten().copied() {
            // subtract shell vertices - they already have been given their new shells
            if vertex::is_shell_vertex(b, v)? {
                *vertex_count = vertex_count.wrapping_sub(1);
                continue;
            }
            if need_traversal {
                // The walk answers one question: which of the face's vertices the shell
                // still joins to `v`, so it ends at the last of them (not upstream), with a
                // table of marks and with the caller's records alike. Upstream's walk marked
                // everything joined to `v`; those marks belong to this delete's mark
                // generation, released at its end, and nothing reads them after it (#6478:
                // a blend's face deletes walked 548,247 faces on 408 chamfered rims, now
                // 1,594).
                // (a vertex whose test fails stays asked about, so the loop reports the
                // failure after the walk, as before)
                let mut asked = verts
                    .iter()
                    .flatten()
                    .copied()
                    .filter(|&x| !vertex::is_shell_vertex(b, x).unwrap_or(false))
                    .collect();
                marks.with_marks(env.records, env.key_of, |marks| {
                    tt::shell_traversal_to_vertices(k, b, marks, v, shell, &mut asked, lock)
                })?;
                need_traversal = false;
            }
            // subtract marked vertices - they have a home in the original Shell
            if marks.with_marks(env.records, env.key_of, |marks| {
                marks.is_marked(k, Entity::Vertex(v), lock.mark_type())
            }) {
                *vertex_count = vertex_count.wrapping_sub(1);
            }
        }

        // The shell vertices counted in new_shell_vertex_count are already subtracted
        // above.
        vertices_needing_new_shell = *vertex_count;
    }

    // if any vertices no longer connect to pShell - need 1 or more new shells
    if vertices_needing_new_shell == 0 {
        return Ok(());
    }
    lock.new_mark(core::slice::from_mut(&mut k.context))?;
    let mut last_new_shell: Option<ShellId> = None;
    let mut count = verts.len();
    while count > 0 {
        // Now remove all vertices which have been touched by previous traversal.
        for slot in verts.iter_mut() {
            let Some(v) = *slot else { continue };
            if marks.with_marks(env.records, env.key_of, |marks| {
                marks.is_marked(k, Entity::Vertex(v), lock.mark_type())
            }) || vertex::is_shell_vertex(b, v)?
            {
                *slot = None;
                count -= 1;
            }
        }
        if count == 0 {
            break;
        }

        // Now try to find a vertex to traverse again.
        let Some(v) = verts.iter().flatten().copied().next() else {
            break;
        };
        let r = eu1::shell_region(b, shell)?.ok_or(null_deref("shell without region"))?;
        let new_shell = b.add_shell_record(crate::topology::Shell {
            region: Some(r),
            ..crate::topology::Shell::default()
        })?;
        last_new_shell = Some(new_shell);
        shell::region_post_insert_shell(b, r, new_shell)?;
        let mut faceuses = Vec::new();
        let mut edgeuses = Vec::new();
        marks.with_marks(env.records, env.key_of, |marks| {
            tt::shell_traversal_with_marks(
                k,
                b,
                marks,
                v,
                shell,
                Some(&mut edgeuses),
                Some(&mut faceuses),
                lock,
            )
        })?;

        if let (true, Some(&eu)) = (faceuses.is_empty(), edgeuses.first()) {
            // Wire shell
            set_shell_head(b, new_shell, ShellMembers::Edgeuse(eu))?;
            set_shell_type(b, new_shell, ShellType::Wire)?;
        } else if faceuses.is_empty() && edgeuses.is_empty() {
            // Vertex shell
            set_shell_type(b, new_shell, ShellType::Vertex)?;
            let vu = vertex::primary_vertexuse(b, v)?.ok_or(null_deref("vertex without use"))?;
            set_shell_head(b, new_shell, ShellMembers::Vertexuse(vu))?;
            b.vertexuse_mut(vu)?.owner = VertexuseOwner::Shell(Some(new_shell));
        } else {
            // Faceuse shell
            set_shell_type(b, new_shell, ShellType::Faceuse)?;
        }

        // Link all wire edges back to new shell
        for &eu in &edgeuses {
            if eu1::is_shell_edgeuse(b, eu)? {
                b.edgeuse_mut(eu)?.owner = EdgeuseOwner::Shell(Some(new_shell));
                // remember to remove the wire from pShell when appropriate (not with
                // Remove: m_pList = NULL, m_lListSize = 0)
                if b.shell(shell)?.is_wire_shell()
                    && b.shell(shell)?.members == ShellMembers::Edgeuse(eu)
                {
                    set_shell_head(b, shell, ShellMembers::Empty)?;
                }
            }
        }

        // Transfer faceuses from the old shell to the new shell
        shell::shell_move_faceuses(b, shell, new_shell, &faceuses)?;
    }

    // If it's still a Faceuse Shell, pShell should be empty and pLastNewShell should
    // contain something.
    if b.shell(shell)?.is_faceuse_shell() {
        let ok = shell::shell_list_size(b, shell)? == 0
            && b.shell(shell)?.members == ShellMembers::Empty
            && match last_new_shell {
                Some(s) => b.shell(s)?.members != ShellMembers::Empty,
                None => false,
            };
        if !ok {
            return Err(defect(
                "the face use shell still holds members, or no new shell was made, after the \
                 split that moves every member of it into a new shell",
            ));
        }
    }

    // rather than delete pShell - move entities in pLastNewShell to pShell and delete
    // pLastNewShell
    let last = last_new_shell.ok_or(null_deref("no new shell"))?;
    let r = eu1::shell_region(b, shell)?.ok_or(null_deref("shell without region"))?;
    shell::transfer_children(k, b, last, shell, None)?;
    shell::region_remove_shell(b, r, last)?;
    shell::destroy(k, b, last, env)
}

/// The unlinking part of `delete pFU` for each face use (the caller then removes the
/// records): `SmTopology`'s destructor
/// removes a member still in its owner's list (`m_pListOwner->Remove(this)`, status
/// ignored). After region nesting merged the two shells, the mate face use is in the
/// surviving shell, which upstream's explicit `Remove`s no longer reach.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; the corrupt-list errors of
/// [`shell::shell_remove_faceuse`].
pub fn delete_faceuses(b: &mut Brep, faceuses: [FaceuseId; 2]) -> Result<()> {
    for x in faceuses {
        if let Some(owner) = eu1::faceuse_shell(b, x)? {
            ignore_soft(shell::shell_remove_faceuse(b, owner, x))?;
        }
    }
    Ok(())
}

// ---- slit loops where solids touch (not upstream; issue #746) --------------------------------

/// The bound on [`split_disconnected_shells`]' splits of one shell (the fork's 1024 passes).
pub const MAX_SHELL_SPLITS: usize = 1024;

pub type SliverFailureCounts = std::collections::BTreeMap<(i64, u64, u64), usize>;

/// The two uses of `e` that are not on face `f`, in the order of the edge's use list, when
/// the list is `f`'s pair and one other face's pair.
pub fn other_face_edge_uses(b: &Brep, e: EdgeId, f: FaceId) -> Result<Option<[EdgeuseId; 2]>> {
    let list = &b.edge(e)?.edgeuses;
    if list.len() != 4 {
        return Ok(None);
    }
    let mut rest = Vec::with_capacity(2);
    for &eu in list {
        if eu1::face(b, eu)? != Some(f) {
            rest.push(eu);
        }
    }
    let [first, second] = rest[..] else {
        return Ok(None);
    };
    let other = eu1::face(b, first)?;
    if other.is_none() || other != eu1::face(b, second)? {
        return Ok(None);
    }
    Ok(Some([first, second]))
}

// ---- wire edges -------------------------------------------------------------------------------

/// The curve the new wire edge gets: `curve` itself when no edge owns it, else a copy
/// (see the module Deviations: upstream's copy is a sliced `SmCurve`).
pub fn wire_curve(curve: &Curve) -> Curve {
    // (Curve's Clone resets the owner, as the copy constructor)
    curve.clone()
}

/// The identity `curve` is notified under through `context`: the curve object's own
/// kernel-issued key ([`Curve::notify_key`]) when `context`'s identity domain issued
/// it, else a fresh key of that domain, kept on the curve (see the module's
/// Deviations). Upstream passes the `SmCurve` object itself.
///
/// # Errors
///
/// `InvalidInput` once the domain has issued every geometry key.
pub fn curve_identity(context: &mut Context, curve: &mut Curve) -> Result<ObjectRef> {
    let slot: &mut IdentitySlot = curve.notify_identity_slot();
    let key = context.geometry_key(slot)?;
    Ok(ObjectRef {
        type_code: curve.type_code(),
        key,
    })
}

/// The identity edge `e`'s curve is notified under through `context`
/// ([`Curve::notify_key`]; issued by `context` when it has none of its domain), `None`
/// without a curve.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; `InvalidInput` for an exhausted identity
/// domain.
pub fn edge_curve_identity(
    context: &mut Context,
    b: &mut Brep,
    e: EdgeId,
) -> Result<Option<ObjectRef>> {
    b.edge_mut(e)?
        .curve
        .as_mut()
        .map(|c| curve_identity(context, c))
        .transpose()
}

/// The identity face `f`'s surface is notified under through `context`
/// ([`Surface::notify_key`]; issued by `context` when it has none of its domain),
/// `None` without a surface.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; `InvalidInput` for an exhausted identity
/// domain.
pub fn face_surface_identity(
    context: &mut Context,
    b: &mut Brep,
    f: FaceId,
) -> Result<Option<ObjectRef>> {
    b.face_mut(f)?
        .surface
        .as_mut()
        .map(|s| {
            let type_code = s.type_code();
            let key = context.geometry_key(s.notify_identity_slot())?;
            Ok(ObjectRef { type_code, key })
        })
        .transpose()
}

/// [`edge_curve_identity`] through the edit's issuing context ([`issuer`]).
pub fn edge_curve_ref(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
) -> Result<Option<ObjectRef>> {
    edge_curve_identity(issuer(&mut k.context, env.context.as_deref_mut()), b, e)
}

/// `SmEdge_TYPE`.
pub const fn edge_type_code() -> i64 {
    edge::TYPE
}

/// The loop part of [`squeeze_edge`]: every edge use of the squeezed edge is taken out
/// of its loop (its UV trim curve deleted; a loop of only this edge becomes a vertex
/// loop at `survivor`).
pub fn squeeze_loops(
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    edgeuses: &[EdgeuseId],
    e: EdgeId,
    survivor: VertexId,
) -> Result<()> {
    for &eu in edgeuses {
        if let Some(face) = eu1::face(b, eu)? {
            ignore_soft(face_notify(
                b,
                face,
                env,
                NotifyOperation::PreEdit,
                [arg(EntityRef::Face(face)), brep_arg(b), None],
            ))?;
        }

        // remove UVTrimCurves
        b.edgeuse_mut(eu)?.uv_trim_curve = None;

        // See if squeeze edge is a strut edge in CW / CCW direction.
        let eu_cw = eu1::cw_edgeuse(b, eu)?.ok_or(null_deref("edge use without CW"))?;
        let strut_start = eu1::edge(b, eu_cw)? == Some(e);
        let eu_ccw = eu1::ccw_edgeuse(b, eu)?.ok_or(null_deref("edge use without CCW"))?;
        let strut_end = eu1::edge(b, eu_ccw)? == Some(e);

        // Make sure loop's primary edgeuse is not pEU.
        let lu = eu1::loopuse(b, eu)?.ok_or(null_deref("edge use without loop use"))?;
        if b.loopuse(lu)?.start == LoopuseStart::Edgeuse(Some(eu)) {
            b.loopuse_mut(lu)?.start = LoopuseStart::Edgeuse(Some(eu_cw));
        }

        // When edgeuse is a strut on both ends ... convert loop into a vertex loop.
        if strut_start && strut_end {
            let vu = b.add_vertexuse_record(Vertexuse {
                vertex: Some(survivor),
                owner: VertexuseOwner::Loopuse(Some(lu)),
                ..Vertexuse::default()
            })?;
            b.vertex_mut(survivor)?.vertexuses.insert(0, vu);
            b.loopuse_mut(lu)?.start = LoopuseStart::Vertexuse(Some(vu));
        }

        // Change neighbor edgeuse pointers to skip this squeeze edge.
        b.edgeuse_mut(eu_cw)?.ccw = Some(eu_ccw);
        b.edgeuse_mut(eu_ccw)?.cw = Some(eu_cw);
    }
    Ok(())
}

pub fn as_bspline_surface(s: &Surface) -> Option<&BSplineSurface> {
    match s.kind() {
        SurfaceKind::BSpline(x) => Some(x),
        SurfaceKind::Plane(x) => Some(x.base()),
        SurfaceKind::SurfOfRevolution(x) => Some(x.base()),
        SurfaceKind::SurfOfExtrusion(x) => Some(x.base()),
        SurfaceKind::Cone(x) => Some(x.rev().base()),
        SurfaceKind::Torus(x) => Some(x.base().base()),
        SurfaceKind::Sphere(x) => Some(x.base().base()),
        SurfaceKind::ProceduralBlend(x) => Some(x.net()),
        // (the fork's SmBallPatch is an SmBSplineSurface too: its net)
        SurfaceKind::BallPatch(x) => Some(x.net()),
        _ => None,
    }
}

/// The `SmBSplineCurve` part of a curve that is a kind of it (`SmLine`, the conics).
pub fn curve_bspline_base(c: &Curve) -> Option<&BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(x) => Some(x),
        CurveKind::Line(x) => Some(x.base()),
        CurveKind::Ellipse(x) => Some(x.base()),
        CurveKind::Parabola(x) => Some(x.base()),
        CurveKind::Hyperbola(x) => Some(x.base()),
        _ => None,
    }
}

// ---- OrientTrimmedSurfaces ----------------------------------------------------------------------

/// What [`orient_trimmed_surfaces`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrientResult {
    /// `rbMaybeNotClosedSolid`: inconsistent ray votes, the B-rep may not be a closed
    /// solid.
    pub maybe_not_closed_solid: bool,
}

/// The ray vote of one face in [`orient_trimmed_surfaces`].
pub enum RayVotes {
    /// The face separates two regions: it is done (swapped unless its upward face use
    /// faces the infinite region).
    Skip,
    /// The reverse / same votes and whether the rays were inconsistent.
    Votes {
        reverse: u32,
        same: u32,
        maybe_not_closed: bool,
    },
}

/// Whether one ray of [`orient_ray_votes`] leaving the face at `start` ends inside, from its
/// face hits (each a point and whether it is a limit root): the hits within `tolerance` of
/// one another are one, the one at the start is not counted (upstream counts the distinct
/// points less one, unsigned), and an odd count is inside. (Not upstream) `None` where a hit
/// farther than `tolerance` from the start is a limit root: the ray decides nothing.
pub fn ray_inside(hits: &[(Point3, bool)], start: Point3, tolerance: f64) -> Option<bool> {
    let mut points: Vec<Point3> = Vec::new();
    for &(p, limit_root) in hits {
        if limit_root && p.distance(start) >= tolerance {
            return None;
        }
        if !points.iter().any(|q| p.distance(*q) < tolerance) {
            points.push(p);
        }
    }
    let n = points.len().wrapping_sub(1);
    Some(n % 2 == 1)
}
