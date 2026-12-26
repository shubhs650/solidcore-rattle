// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmBrep` construction and copying, face and edge removal, wire edges, the
//! orientation of trimmed surfaces and the NURBS conversion of plan unit
//! `topology.brep_p3`.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`,
//! `source/SM_API/src/SmApiQueries.cpp`.
//!
//! | Rust                            | Upstream                                         |
//! |---------------------------------|--------------------------------------------------|
//! | [`new_brep`]                    | `SmBrep::SmBrep(double, double, SmContext*)`     |
//! | `new_brep_for_caller` (crate)   | the same constructor under a reserved caller identity |
//! | [`copy_brep`]                   | `SmBrep::SmBrep(const SmBrep&, SmCopyBrepMap*, SmCopyBrepMap*, SmBoolean, SmBoolean)` |
//! | [`api_brep_copy`]               | `SmApiBrepCopy`                                  |
//! | [`brep_copy`]                   | `SmApiBrepCopy` for a caller without notification state (the B-rep's own naming) |
//! | [`copy_vertices`], [`copy_vertices_with_context`], [`CopySource`] | `SmBrep::CopyVertices`                           |
//! | [`delete_face`], [`DeleteFaceOptions`] | `SmBrep::DeleteFace`                      |
//! | [`remove_slit_loops_where_solids_touch`] | not upstream: the fork's `SmBrep::RemoveSlitLoopsWhereSolidsTouch` (issue #746) |
//! | [`split_disconnected_shells`]  | not upstream: the fork's `SmBrep::SplitDisconnectedShells` (issue #746); its parts regrouped by nesting (below) |
//! | [`make_wire_edge`]              | `SmBrep::MakeWireEdge`                           |
//! | [`make_wire_edge_vertex`]       | `SmBrep::MakeWireEdgeVertex`                     |
//! | [`merge_brep`], [`merge_brep_with_context`] | `SmBrep::MergeBrep`                              |
//! | [`orient_trimmed_surfaces`]     | `SmBrep::OrientTrimmedSurfaces`                  |
//! | [`squeeze_edge`]                | `SmBrep::SqueezeEdge`                            |
//! | [`turn_to_nurbs`]               | `SmBrep::TurnToNURBS`                            |
//! | [`topology_ref`], [`topology_entity`], [`notify_serial`] | (an object's address in the notifications, for callers without identities of their own) |
//! | [`edge_curve_identity`]         | (the `m_pCurve` object's address in the notifications) |
//! | [`face_surface_identity`]       | (the `m_pSurface` object's address in the notifications) |
//! | [`with_kernel_callbacks`]       | (for callers without notification state: the B-rep context's callbacks) |
//! | [`edit_brep`], [`EditScope`]    | (not upstream: one scope for composing topology operations: editing flag, notifications, marks, cached topology) |
//! | `Brep::remove_from_*_list` (crate) | `SmOwningTopology::Remove` on the B-rep's list heads (and `~SmTopology`) |
//!
//! Deviations: out-params become return values; `rpNewEdge`/`rpNewVertex` are only
//! returned on success. The context of a stack-allocated B-rep
//! (`pOptContextForStack`) is the kernel. Notifications go to the caller's
//! [`NotifyEnv`] (the B-rep spatial cache is not kept: no `BrepCacheSlot`).
//!
//! - **Records.** Upstream `delete` of a topology object is the removal of its arena
//!   record, after the object left its owning list (`~SmTopology`): `DeleteFace` and
//!   `SqueezeEdge` remove every record they delete (the face, its face uses, loops,
//!   loop uses and vertex uses, the merged region; the squeezed edge, its edge uses and
//!   vertex uses and the deleted vertex), each after its last read (finding
//!   finding `topology.brep_p3--deleted-records-stay-in-arenas`). Arena ids
//!   are never reused, so the other records keep theirs. The copy constructors build a
//!   new [`Brep`] and return it;
//!   `MergeBrep` copies from another [`Brep`] (a self-merge, `MergeBrep(*this)`, cannot
//!   be expressed).
//! - **Merge region (WR-24294).** [`merge_brep_with_context`] takes the region the
//!   source's infinite region maps onto (`outside`); upstream maps it onto the
//!   destination's infinite region always, which stays the default.
//! - **Copy failures.** The copy constructor propagates every `MergeBrep` failure,
//!   rather than returning a partial body as upstream's ignored status (`SE`) can.
//!   `MergeBrep` ignores the list inserts' statuses (`SE(PostInsert(..))`) as upstream.
//! - **Sliced curve copy.** `MakeWireEdge`/`MakeWireEdgeVertex` copy a curve that
//!   already belongs to an edge with `new SmCurve(*pCurve)`, a base-class copy without
//!   geometry; the port clones the curve with its geometry (`Curve`'s `Clone`, the
//!   copy constructor of the curve kinds). Recorded as `WR-168`; unreached today (the wire fixtures pass curves no
//!   edge owns).
//! - **Offset surfaces.** `TurnToNURBS` approximates an `SmOffsetSurface` of a B-spline
//!   kind base and extends it; upstream hands `CreateExtendedSurface` a placeholder
//!   `new SmSurface` that the call overwrites (and leaks), so the port has no
//!   placeholder.
//! - **Edge use marks.** `SqueezeEdge` marks the squeezed edge uses (and their radial
//!   partners, which are squeezed too); upstream never reads those marks (the check is
//!   commented out) and deletes the edge uses, so the port does not record them.
//! - **Mark locks.** `SmNewMarkAndLock` is released by its destructor, which cannot
//!   fail; the port releases it explicitly and reports a release failure (a mark
//!   bookkeeping fault) as an error. An `OrientTrimmedSurfaces` that fails returns no
//!   `rbMaybeNotClosedSolid` (upstream may have set it before the failure).
//! - **Limit roots (not upstream).** A ray pair of `OrientTrimmedSurfaces` with a counted
//!   face hit that is a limit root (one of two crossings of a leaf whose certified pass
//!   stopped at its limit, the other perhaps unreported:
//!   [`crate::geom::solution_array::Solution::limit_root`]) gives no vote, and the next test
//!   point is tried, as `topology_traverser::is_inner_shell` abandons such a ray.
//! - **Shell walk.** `DeleteFace` marks everything its shell joins to the first vertex
//!   of the deleted face, then reads the marks of that face's vertices. The port's walk
//!   ends when the last of those vertices is marked, with a table of marks
//!   ([`delete_face`]) and with the caller's records ([`delete_face_with_body_identity`])
//!   alike: the same answer, and the same marks as far as the walk goes. The marks are
//!   of the delete's own mark generation, which nothing reads after it (#6478).
//! - **Split shells' regions.** The fork's `SplitDisconnectedShells` gives each part a
//!   bounded region's split shell leaves a region of its own. The port regroups the parts
//!   by nesting: a void part lying directly inside an outer part stays in that part's
//!   region (a cavity that touched the body's outside along a slit), and only parts apart
//!   from each other bound solids of their own (solids touching along a curve).
//! - **Use notifications.** As elsewhere in the crate, the destructors and
//!   constructors of uses, loops, shells and regions do not notify
//!   (`SM_NO_DESTRUCTION` / `SM_NO_CONSTRUCTION` at `SmObject` level; `new_brep`'s own
//!   construction is reported); faces, edges and vertices do.
//! - **B-rep-owned attributes.** Upstream's attributes live on the objects; the port's
//!   live in each [`Brep`]'s own store ([`Brep::add_attribute`]). An edit under the
//!   kernel's identities (`kernel_named_edit`, [`with_kernel_callbacks`]) lends `b`'s
//!   store to the edit under those identities and gives back the lists of `b`'s live
//!   objects afterwards; [`api_brep_copy`] lends the source's to the copy and the copy
//!   keeps what the `SM_NO_COPY` notifications give it (a reference attribute becomes
//!   one per B-rep). [`merge_brep`] lends `other`'s store the same way and gives `b` the
//!   lists the merged-in objects end with, as upstream's `MergeBrep` carries the merged
//!   B-rep's attributes (`topology.brep_p3`'s `attributed_merge` cases); [`copy_brep`]
//!   uses only the caller's `env`.
//! - **Notification identities.** Upstream names every object in a notification by
//!   its address. Topology keeps the [`NotifyEnv`] contract: `b`'s objects are named
//!   by the caller's `env.key_of`, the objects of a B-rep an edit only reads
//!   (`MergeBrep`, `CopyVertices`, the copy constructors) by the caller's `source_key`
//!   (the two B-reps' ids overlap), and each B-rep by its [`Brep::key`]. Keeping these
//!   distinct per object is the caller's part, as an upstream caller's objects are its
//!   own; the records and attributes it keeps under them are used as they are (an
//!   object without a record gets the default one its constructor would make,
//!   `seed_records`). Only objects with no caller key get kernel-issued identities:
//!   a curve is `(domain, counter)`, issued once per context domain and kept on the
//!   [`Curve`] ([`Curve::notify_key`]); a caller without notification state of its own
//!   ([`with_kernel_callbacks`], the healer's tracked edits) names topology by
//!   `(B-rep serial, kind, arena index)` ([`topology_ref`]), the serial issued once per
//!   B-rep and domain and kept on the [`Brep`] ([`notify_serial`]). Both are issued by
//!   the one context the notifications go through (`env.context`, else `k.context`),
//!   have no public setter, and a clone (upstream's copy constructor: another object)
//!   starts without one. Kernel keys have the top bit set (topology `0b10`, geometry
//!   `0b11`); every edit refuses (`InvalidInput`) a caller key in that range before it
//!   changes anything (`check_keys`), unless it is the object's own kernel identity.
//!   The lending adapters are not nestable: one inside another (whose kernel context
//!   then holds no callbacks) is refused before anything changes
//!   (`Context::lend_notify`). Independent contexts can issue equal keys by default.
//!   A shared attribute store must supply disjoint topology keys and coordinate its
//!   geometry sequences. `SweepStore` does this with store-owned allocation state;
//!   the identity domains and callbacks stay distinct. A lease that is not returned
//!   leaves its context a new domain; an object re-entering a domain is renamed.
//! - **Copied shell lists.** `MergeBrep`'s second pass copies `pS->m_pList` through the
//!   copy map and `m_lListSize` verbatim; the arena's size is recomputed from the
//!   members ([`shell::shell_list_size`]), and a face-use list's other members are the
//!   mapped members in order (upstream links them through the copied `m_pNext` /
//!   `m_pLast`), so every member must be mapped (`NER` otherwise). Every face use of
//!   the source is copied, so both agree on every reachable path.
//! - **No recursion.** Every loop is bounded by its input lists; `DeleteFace`'s shell
//!   split loop removes at least one vertex per pass.
pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
pub(crate) use ::solidcore_brep1::topology::brep::p3::*;
pub(crate) use ::solidcore_brep2::topology::brep::p3::*;
pub(crate) use ::solidcore_brep3::topology::brep::p3::*;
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

// ---- unported callees -----------------------------------------------------------------------

// ---- shells and regions (topology.shell) ----------------------------------------------------

// `SmBoolean` `TRUE`.
use crate::error::SM_TRUE as TRUE;

/// `SmBrep::MakeShellVertex(pRegion, crPoint, rpNewShell, rpNewVertex)`
/// ([`super::p9::make_shell_vertex`]), notifying through `env`.
fn make_shell_vertex(
    b: &mut Brep,
    region: Option<RegionId>,
    point: Point3,
    env: &mut NotifyEnv<'_>,
) -> Result<(ShellId, VertexId)> {
    super::p9::make_shell_vertex(b, region, point, env)
}

/// `SmBrep::DeleteEdge(pEdge, pOptSurfaceToKeep)` (unit `topology.brep_p4`;
/// `surface_to_keep` is `NULL`, the default, at every call here).
fn delete_edge(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    surface_to_keep: Option<FaceId>,
) -> Result<()> {
    super::p4::delete_edge(
        k,
        b,
        &mut super::p4::DeleteEnv::from_notify(env),
        e,
        surface_to_keep,
    )
}

/// `SmBrep::DeleteVertex(pVertex)` (unit `topology.brep_p4`).
fn delete_vertex(k: &mut Kernel, b: &mut Brep, env: &mut NotifyEnv<'_>, v: VertexId) -> Result<()> {
    super::p4::delete_vertex(k, b, &mut super::p4::DeleteEnv::from_notify(env), v)
}

/// `SmBrep::CalculateBoundingBox(rBox, bApprox, bTight, bExpandByZoneTol3d)` (unit
/// `query.brep`).
pub fn brep_bounding_box(
    k: &Kernel,
    b: &Brep,
    approx: bool,
    tight: bool,
    expand_by_zone_tol_3d: bool,
) -> Result<Extent3d> {
    crate::query::brep::calculate_bounding_box(
        k,
        b,
        crate::query::brep::BoundingBoxOptions {
            approx,
            tight,
            expand_by_zone_tol_3d,
        },
    )
}

/// `SmBrep::Notify` of this B-rep without spatial cache.
pub fn brep_notify(
    b: &Brep,
    env: &mut NotifyEnv<'_>,
    operation: NotifyOperation,
    data: [Option<NotifyArg>; 3],
) -> Result<()> {
    brep_notify_with_identity(b, env, operation, data, None)
}

fn brep_notify_with_identity(
    b: &Brep,
    env: &mut NotifyEnv<'_>,
    operation: NotifyOperation,
    data: [Option<NotifyArg>; 3],
    body: Option<ObjectRef>,
) -> Result<()> {
    // an object made by the edit has its (default) SmTopology record from its
    // constructor upstream; the arena's live in the caller's map, so one is added the
    // first time the edit names the object (seed_records covers the rest)
    for d in data.into_iter().flatten() {
        if let NotifyArg::Entity(e) = d {
            let key = (env.key_of)(e).key;
            env.records.or_default(key);
        }
    }
    let identity = body.unwrap_or_else(|| p2::brep_ref(b));
    env.records.or_default(identity.key);
    match body {
        Some(body) => p2::notify_with_body_identity(b, env, None, operation, data, body),
        None => p2::notify(b, env, None, operation, data),
    }
}

/// The copy constructor `SmBrep(crBrepToCopy, pOptCopyBrepMap, pOptReverseMap,
/// bCopyAttributes, bAddAnalytics)`: a new B-rep with `src`'s editing and validation
/// flags, tolerance, size estimate and ratio, and a copy of its topology and geometry
/// ([`merge_brep`]; `add_analytics`, upstream default `TRUE`, recognises analytic
/// surfaces). `copy_map` gets copy to source, `reverse_map` source to copy.
/// `copy_attributes` (default `TRUE`) is unused upstream. `env` notifies the copy's
/// objects under `env.key_of`, the copy itself included: its [`Brep::key`] is
/// `env.key_of(EntityRef::Brep(_))`'s, set before anything is notified (the caller's
/// identity for the new object, as upstream's is its own address); `source_key` is
/// the identity of `src`'s objects (the two B-reps' ids overlap), and `src` keeps its
/// own [`Brep::key`].
///
/// # Errors
///
/// Those of [`merge_brep`], [`p2::set_tolerance`] and the notification;
/// `InvalidInput` for a caller key in the kernel's reserved range.
#[allow(clippy::too_many_arguments)]
pub fn copy_brep(
    k: &mut Kernel,
    env: &mut NotifyEnv<'_>,
    src: &Brep,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    copy_attributes: bool,
    add_analytics: bool,
) -> Result<Brep> {
    let _ = copy_attributes;
    // (not upstream) a source whose read raised tolerances to cover its kept trims passes
    // that record to the copy: the copy's entities come from the source-to-copy map, a
    // local one when the caller gives none
    let mut own_reverse = CopyBrepMap::new();
    let carry = !src.trim_cover_raises().is_empty();
    let mut reverse_map = match reverse_map {
        Some(m) => Some(m),
        None if carry => Some(&mut own_reverse),
        None => None,
    };
    let mut b = Brep::new();
    b.set_key((env.key_of)(brep_entity()).key);
    // (not upstream) the copy's geometry is owned by `env.key_of`'s identities
    // (`SetOwner(pNewE)` etc. in `MergeBrep`), recorded per entity
    b.set_naming(crate::topology::NamingScheme::Caller);
    b.set_editing_enabled(src.editing_enabled());
    b.set_validate_only(src.validate_only());

    // Create infinite region and put into brep's region list
    let r = b.add_region_record(Region::default())?;
    b.set_infinite_region(Some(r));
    b.pre_insert_region(r)?;

    // copy tolerances
    p2::set_tolerance(k, &mut b, src.tolerance(), true, true)?;
    *b.model_size_estimate = *src.model_size_estimate;
    *b.large_small_size_ratio = *src.large_small_size_ratio;
    *b.tolerance = *src.tolerance;

    with_caller_identities(k, &mut b, env, Some((src, source_key)), |k, b, env| {
        // A failed merge has only part of the source's topology: never return it as a copy.
        merge_brep_in(
            k,
            env,
            b,
            src,
            CopySource {
                key_of: source_key,
                context: None,
            },
            copy_map,
            reverse_map.as_deref_mut(),
            add_analytics,
            None,
        )?;

        // inform the public about the construction and the copy
        ignore_soft(brep_notify(
            b,
            env,
            NotifyOperation::Construction,
            [
                brep_arg(b),
                Some(NotifyArg::Object(p2::brep_ref(src))),
                None,
            ],
        ))
    })?;
    if carry {
        if let Some(map) = reverse_map.as_deref() {
            copy_trim_cover_raises(src, &mut b, map)?;
        }
    }
    Ok(b)
}

/// `SmApiBrepCopy`: a copy of `brep` that preserves its surface types (the copy
/// constructor without maps, `bAddAnalytics = FALSE`). `source_key` is the
/// notification identity of `brep`'s objects (see [`copy_brep`]).
///
/// (not upstream: upstream's attributes live on the objects.) `brep`'s own attributes
/// ([`Brep::add_attribute`]) go to the copy as the copy's `SM_NO_COPY` notifications
/// carry them (SMLib's `Copy` handler: copy and reference attributes are passed on,
/// temporary ones are not); the copy owns the attributes its objects end with, also
/// those the caller seeded in `env`. `env.attributes` keeps the copy's lists, but not
/// `brep`'s, which are lent for the copy only (a standalone attribute of `brep`
/// stays there without users).
///
/// Each naming must give distinct objects distinct keys where they carry attributes
/// ([`crate::topology::loopuse::notify_ref`] does; [`Brep::owner_identity`] outside the
/// notification scheme does not: a face, an edge and a vertex of one index share a key).
/// (not upstream) The two namings may coincide (both `notify_ref`, the B-rep's own
/// naming): the source is then named in a private domain for the copy, so its lists
/// and records are not the copy's.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for no B-rep; `InvalidInput` (before anything changes) when
/// `source_key` gives two objects of `brep` the key of one of its attribute lists, and
/// (after the copy) when `env.key_of` gives two of the copy's objects the key of one of
/// their lists; those of [`copy_brep`].
pub fn api_brep_copy(
    k: &mut Kernel,
    env: &mut NotifyEnv<'_>,
    brep: Option<&Brep>,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<Brep> {
    api_brep_copy_mapped(k, env, brep, source_key, None, None)
}

/// [`api_brep_copy`], with optional maps from copy to source and from source to copy.
fn api_brep_copy_mapped(
    k: &mut Kernel,
    env: &mut NotifyEnv<'_>,
    brep: Option<&Brep>,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
) -> Result<Brep> {
    let Some(brep) = brep else {
        return Err(SolidError::topology(OP, TopologyFailure::NoBrepGiven));
    };
    // (not upstream: upstream names objects by their addresses) a source naming that
    // gives `brep`'s objects the keys `env.key_of` gives them names the copy's objects
    // too (the copy is built with `brep`'s arena ids), so source and copy would share
    // records and attribute lists. The copy then names the source in a private
    // domain, with the caller's records of the source copied there and dropped after.
    let live = p2::live_entities(brep);
    let shift = private_source_shift(&live, source_key, env.key_of)?;
    let shifted = |e: EntityRef| {
        let r = source_key(e);
        ObjectRef {
            type_code: r.type_code,
            key: ObjectKey(r.key.0 + shift.unwrap_or(0)),
        }
    };
    let source: &dyn Fn(EntityRef) -> ObjectRef = if shift.is_some() {
        &shifted
    } else {
        source_key
    };
    if shift.is_some() {
        for &e in &live {
            if let Some(&r) = env.records.get(&source_key(e).key) {
                env.records.insert(shifted(e).key, r);
            }
        }
    }
    // (not upstream) lend `brep`'s own attributes to the copy under `source`
    let lent_keys: std::collections::BTreeSet<ObjectKey> = brep
        .attribute_store()
        .attributed_objects()
        .into_iter()
        .filter_map(crate::topology::loopuse::entity_of_notify_key)
        .map(|e| source(e).key)
        .collect();
    // an object of `brep` sharing a lent list's key would pass that list to its copy
    p2::distinct_listed_keys(brep, source, &|key| lent_keys.contains(&key), OP)?;
    let before: Vec<(ObjectKey, usize)> = lent_keys
        .iter()
        .map(|&key| (key, env.attributes.attributes(key).len()))
        .collect();
    p2::seed_brep_attributes(env.attributes, brep.attribute_store().clone(), source)?;
    // the handles the lend added, taken back exactly after the copy
    let lent: Vec<(ObjectKey, Vec<AttributeHandle>)> = before
        .into_iter()
        .map(|(key, n)| {
            (
                key,
                env.attributes.attributes(key).into_iter().skip(n).collect(),
            )
        })
        .collect();
    let copy = copy_brep(k, env, brep, source, copy_map, reverse_map, true, false);
    for (key, handles) in lent {
        for h in handles {
            env.attributes.remove_attribute(key, h, false)?;
        }
    }
    if shift.is_some() {
        for &e in &live {
            env.records.remove(&shifted(e).key);
        }
    }
    let mut copy = copy?;
    p2::restore_keyed_attributes(&mut copy, env.attributes, env.key_of)?;
    // (not upstream: the port's cached topology fields, true for the caller)
    copy.refresh_cached_topology();
    Ok(copy)
}

/// `SmApiBrepCopy(pBrep, rpResult)` for a caller without notification state of its
/// own: a standalone copy of `brep` that owns its topology and geometry, as a body
/// built by [`new_brep`] and the primitives does, with `brep`'s surface types kept (the
/// copy constructor without maps, `bAddAnalytics = FALSE`). Mutating, transforming or
/// querying the copy never touches `brep`, and `brep` keeps its own attributes.
///
/// The copy's objects are named the B-rep's own way ([`NamingScheme::Notify`],
/// [`crate::topology::loopuse::notify_ref`]), as a freshly built body's are, so it
/// combines with other bodies (booleans, merges) exactly as two primitives do and
/// [`check_brep`](crate::topology::brep::validation::check_brep) checks its owners
/// under that naming. `brep`'s own attributes ([`Brep::add_attribute`]) go to the
/// copy as their [`Behavior`](crate::geom::attribute::Behavior) says (SMLib's `Copy`
/// handler: copy and reference attributes are passed on, temporary ones are not); the
/// copy owns them.
///
/// (not upstream) Upstream's copy is notified through the B-rep's context; this copy
/// keeps no records and notifies no callbacks (as the arena-only copies of the
/// boolean list operands, `boolean::merge::p3`), so it may run inside any edit. A
/// caller that needs the copy's notifications or names its bodies itself uses
/// [`api_brep_copy`] with its [`NotifyEnv`].
///
/// [`NamingScheme::Notify`]: crate::topology::NamingScheme::Notify
///
/// # Errors
///
/// Those of [`api_brep_copy`] (the two namings are the B-rep's own and never share an
/// attribute key).
pub fn brep_copy(k: &mut Kernel, brep: &Brep) -> Result<Brep> {
    brep_copy_into(k, brep, None, None)
}

/// [`brep_copy`] and the copy of each of `brep`'s entities: the copy's ids are its own
/// (numbered as it is built, not `brep`'s), so a caller holding `brep`'s ids maps them through
/// this, never by id or by place in a list.
///
/// # Errors
///
/// Those of [`brep_copy`].
pub fn brep_copy_mapped(k: &mut Kernel, brep: &Brep) -> Result<(Brep, CopyBrepMap<EntityRef>)> {
    let mut map = CopyBrepMap::default();
    let copy = brep_copy_into(k, brep, None, Some(&mut map))?;
    Ok((copy, map))
}

/// [`brep_copy`] and a map from each copied entity to its source entity.
///
/// # Errors
///
/// Those of [`brep_copy`].
pub fn brep_copy_with_source_map(
    k: &mut Kernel,
    brep: &Brep,
) -> Result<(Brep, CopyBrepMap<EntityRef>)> {
    let mut map = CopyBrepMap::new();
    let copy = brep_copy_into(k, brep, Some(&mut map), None)?;
    Ok((copy, map))
}

fn brep_copy_into(
    k: &mut Kernel,
    brep: &Brep,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
) -> Result<Brep> {
    use crate::topology::loopuse::notify_ref;
    let mut state = p2::ArenaNotifyState::default();
    let mut env = state.env(None);
    // both B-reps under their own naming: `api_brep_copy` names the source in a
    // private domain for the copy, so the source's attribute lists stay its own
    let mut copy =
        api_brep_copy_mapped(k, &mut env, Some(brep), &notify_ref, copy_map, reverse_map)?;
    // (not upstream) `copy_brep` records every geometry owner under `env.key_of`,
    // which is the Notify scheme's own identity: the copy is named as a fresh body
    copy.set_naming(crate::topology::NamingScheme::Notify);
    Ok(copy)
}

/// `CopyVertices`: copies each vertex of `src` into `dest` as a shell vertex of its
/// infinite region at the same point, reporting each copy (`SM_NO_COPY`, which carries
/// the flags, user values and attributes to the copy). Returns the new vertices
/// (`pNewVertices`). `env` notifies `dest`'s objects under `env.key_of`; `source_key`
/// is the identity of `src`'s (the two B-reps' ids overlap).
///
/// # Errors
///
/// Those of `SmBrep::MakeShellVertex` ([`super::p9::make_shell_vertex`]);
/// [`SolidError::NotFound`] for a dangling id; `InvalidInput` for a caller key in the
/// kernel's reserved range.
pub fn copy_vertices(
    k: &mut Kernel,
    src: &Brep,
    vertices: &[VertexId],
    dest: &mut Brep,
    env: &mut NotifyEnv<'_>,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<Vec<VertexId>> {
    copy_vertices_with_context(
        k,
        src,
        vertices,
        dest,
        env,
        CopySource {
            key_of: source_key,
            context: None,
        },
    )
}

/// [`copy_vertices`] with the source's own callbacks when its context differs.
pub fn copy_vertices_with_context(
    k: &mut Kernel,
    src: &Brep,
    vertices: &[VertexId],
    dest: &mut Brep,
    env: &mut NotifyEnv<'_>,
    source: CopySource<'_>,
) -> Result<Vec<VertexId>> {
    let inputs = vertices.len();
    with_caller_identities_for(
        k,
        dest,
        env,
        Some((src, source.key_of)),
        inputs,
        |_, dest, env| copy_vertices_in(src, source, vertices, dest, env),
    )
}

/// [`copy_vertices`] once the identities are checked and seeded.
fn copy_vertices_in(
    src: &Brep,
    mut source: CopySource<'_>,
    vertices: &[VertexId],
    dest: &mut Brep,
    env: &mut NotifyEnv<'_>,
) -> Result<Vec<VertexId>> {
    let mut out = Vec::new();
    // for every vertex - copy as Shell vertex
    for &v in vertices {
        let coords = vertex::point(src, v)?;
        let inf = dest.infinite_region();

        // make new ShellVertex
        let (_, new_v) = make_shell_vertex(dest, inf, coords, env)?;

        // inform the public - propogate attributes and report copy
        let this = (source.key_of)(EntityRef::Vertex(v));
        let to = (env.key_of)(EntityRef::Vertex(new_v));
        notify_copy_with_context(
            env,
            source.context.as_deref_mut(),
            this,
            Some(to),
            Some(p2::brep_ref(dest)),
            Some(p2::brep_ref(src)),
        )?;
        out.push(new_v);
    }
    Ok(out)
}

/// `MergeBrep`: adds a copy of `other`'s topology graph (regions except the infinite
/// one, which is mapped onto this B-rep's, shells, faces, loops, edges, vertices and
/// their uses, with copies of the surfaces, curves and UV trim curves) to `b`, without
/// intersection or coincidence checks. Surfaces are copied with
/// `CopyAndAddAnalytics` when `add_analytics` (upstream default `TRUE`), else with
/// `Copy`. Every new object is reported (`SM_NO_COPY`) once the graph is complete.
/// `copy_map` gets copy to source, `reverse_map` source to copy (`sm_SetObjectMap`).
/// `env` notifies `b`'s objects under `env.key_of`; `source_key` is the identity of
/// `other`'s (the two B-reps' ids overlap).
///
/// # Errors
///
/// [`SolidError::Unported`] from the geometry copies (`SmCone::IsNurbSurfaceCone`,
/// `surface.cone_p2`, when analytics are added) and those of the copies (`SER`);
/// `SM_ERR_NULL_POINTER` for a UV trim curve that is not a kind of `SmBSplineCurve`
/// (`NER` after `SM_CAST_PTR`); [`SolidError::NotFound`] / [`SolidError::InvalidInput`]
/// for a dangling id or a null pointer upstream dereferences, `InvalidInput` for a
/// caller key in the kernel's reserved range.
#[allow(clippy::too_many_arguments)]
pub fn merge_brep(
    k: &mut Kernel,
    env: &mut NotifyEnv<'_>,
    b: &mut Brep,
    other: &Brep,
    source_key: &dyn Fn(EntityRef) -> ObjectRef,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    add_analytics: bool,
) -> Result<()> {
    merge_brep_with_context(
        k,
        env,
        b,
        other,
        CopySource {
            key_of: source_key,
            context: None,
        },
        copy_map,
        reverse_map,
        add_analytics,
        None,
    )
}

/// [`merge_brep`] with source callbacks resolved independently of the destination.
///
/// `outside` (not upstream) is the region of `b` that `other`'s infinite region is
/// mapped onto: the void the merged faces' outer sides face. `None` is `b`'s infinite
/// region, as upstream. A fillet on the edges of a cavity passes the cavity's region,
/// where its faces are stitched (`blend::fillet_executive::session::original_merge`).
#[allow(clippy::too_many_arguments)]
pub fn merge_brep_with_context(
    k: &mut Kernel,
    env: &mut NotifyEnv<'_>,
    b: &mut Brep,
    other: &Brep,
    source: CopySource<'_>,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    add_analytics: bool,
    outside: Option<RegionId>,
) -> Result<()> {
    with_caller_identities(k, b, env, Some((other, source.key_of)), |k, b, env| {
        merge_brep_lending(
            k,
            env,
            b,
            other,
            source,
            copy_map,
            reverse_map,
            add_analytics,
            outside,
        )
    })
}

/// (not upstream: upstream's attributes live on the objects `MergeBrep` copies, so the
/// copies' `SM_NO_COPY` notifications carry them.) [`merge_brep_in`] with `other`'s own
/// attributes ([`Brep::add_attribute`]) lent to the merge under the source naming, as
/// [`api_brep_copy`] lends them (in a private domain when the source naming gives
/// `other`'s objects the keys `env.key_of` gives them), taken back after it; the lists
/// the notifications gave the merged-in objects then join `b`'s own store. `env` keeps
/// those lists too, and `b`'s objects from before the merge keep theirs as they were.
/// Nothing is lent when `other` has no own lists, or when `env` already holds lists
/// under the source naming of `other`'s listed objects (a caller that seeded them,
/// whose own give-back then names `b`'s lists).
#[allow(clippy::too_many_arguments)]
fn merge_brep_lending(
    k: &Kernel,
    env: &mut NotifyEnv<'_>,
    b: &mut Brep,
    other: &Brep,
    source: CopySource<'_>,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    add_analytics: bool,
    outside: Option<RegionId>,
) -> Result<()> {
    let source_key = source.key_of;
    let live = p2::live_entities(other);
    let shift = private_source_shift(&live, source_key, env.key_of)?;
    let own_listed: Vec<EntityRef> = other
        .attribute_store()
        .attributed_objects()
        .into_iter()
        .filter_map(crate::topology::loopuse::entity_of_notify_key)
        .collect();
    // a caller that keeps `other`'s lists in `env` itself, under the source naming (the
    // primitive model, `boolean::merge`'s `combine_brep`), carries them already: nothing
    // is lent, and `b`'s own store is that caller's to give back
    let kept = shift.is_none()
        && own_listed
            .iter()
            .any(|&e| !env.attributes.attributes(source_key(e).key).is_empty());
    if own_listed.is_empty() || kept {
        return merge_brep_in(
            k,
            env,
            b,
            other,
            source,
            copy_map,
            reverse_map,
            add_analytics,
            outside,
        );
    }
    let shifted = |e: EntityRef| {
        let r = source_key(e);
        ObjectRef {
            type_code: r.type_code,
            key: ObjectKey(r.key.0 + shift.unwrap_or(0)),
        }
    };
    let named: &dyn Fn(EntityRef) -> ObjectRef = if shift.is_some() {
        &shifted
    } else {
        source_key
    };
    if shift.is_some() {
        for &e in &live {
            if let Some(&r) = env.records.get(&source_key(e).key) {
                env.records.insert(shifted(e).key, r);
            }
        }
    }
    let lent_keys: std::collections::BTreeSet<ObjectKey> =
        own_listed.iter().map(|&e| named(e).key).collect();
    // an object of `other` sharing a lent list's key would pass that list to its copy
    p2::distinct_listed_keys(other, named, &|key| lent_keys.contains(&key), OP)?;
    let before: Vec<(ObjectKey, usize)> = lent_keys
        .iter()
        .map(|&key| (key, env.attributes.attributes(key).len()))
        .collect();
    p2::seed_brep_attributes(env.attributes, other.attribute_store().clone(), named)?;
    // the handles the lend added, taken back exactly after the merge
    let lent: Vec<(ObjectKey, Vec<AttributeHandle>)> = before
        .into_iter()
        .map(|(key, n)| {
            (
                key,
                env.attributes.attributes(key).into_iter().skip(n).collect(),
            )
        })
        .collect();
    let existing: std::collections::BTreeSet<EntityRef> =
        p2::live_entities(b).into_iter().collect();
    let merged = merge_brep_in(
        k,
        env,
        b,
        other,
        CopySource {
            key_of: named,
            context: source.context,
        },
        copy_map,
        reverse_map,
        add_analytics,
        outside,
    );
    for (key, handles) in lent {
        for h in handles {
            env.attributes.remove_attribute(key, h, false)?;
        }
    }
    if shift.is_some() {
        for &e in &live {
            env.records.remove(&shifted(e).key);
        }
    }
    merged?;
    // the merged-in objects' lists, from the merge's store into `b`'s own
    let new: std::collections::BTreeMap<ObjectKey, EntityRef> = p2::live_entities(b)
        .into_iter()
        .filter(|e| !existing.contains(e))
        .map(|e| ((env.key_of)(e).key, e))
        .collect();
    if new.is_empty() || env.attributes.attributed_objects().is_empty() {
        return Ok(());
    }
    let mut store = env.attributes.clone();
    store.retain_rekeyed(&|key| {
        new.get(&key)
            .map(|&e| crate::topology::loopuse::notify_ref(e).key)
    })?;
    store.retain_listed();
    let mut own = b.take_attributes();
    let absorbed = own.absorb(store, &Ok::<ObjectKey, SolidError>);
    b.set_attributes(own);
    absorbed
}

/// [`merge_brep`] once the identities are checked and seeded.
#[allow(clippy::too_many_lines, clippy::too_many_arguments)]
fn merge_brep_in(
    k: &Kernel,
    env: &mut NotifyEnv<'_>,
    b: &mut Brep,
    other: &Brep,
    mut source: CopySource<'_>,
    mut copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    mut reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    add_analytics: bool,
    outside: Option<RegionId>,
) -> Result<()> {
    let source_key = source.key_of;
    let mut map = p1::ObjectMap::new();
    let set = |orig: EntityRef,
               copy: EntityRef,
               map: &mut p1::ObjectMap,
               cm: &mut Option<&mut CopyBrepMap<EntityRef>>,
               rm: &mut Option<&mut CopyBrepMap<EntityRef>>| {
        p1::set_object_map(orig, Some(copy), map, cm.as_deref_mut(), rm.as_deref_mut());
    };

    // We need to copy everything except the infinite region.
    // (not upstream) `outside`, when given, takes the place of this B-rep's infinite
    // region: the void the merged faces face.
    let my_inf = match outside {
        Some(region) => {
            b.region(region)?;
            Some(region)
        }
        None => b.infinite_region(),
    };
    let other_inf = other.infinite_region();

    // process Regions and shells
    // Map the infintite regions of the Breps.
    if let Some(o) = other_inf {
        p1::set_object_map(
            EntityRef::Region(o),
            my_inf.map(EntityRef::Region),
            &mut map,
            copy_map.as_deref_mut(),
            reverse_map.as_deref_mut(),
        );
    }
    let regions = p1::regions(other, None)?;
    for &r in &regions {
        let new_r = if let Some(x) = mapped(EntityRef::Region(r), &map, as_region) {
            x
        } else {
            let x = b.add_region_record(Region::default())?;
            set(
                EntityRef::Region(r),
                EntityRef::Region(x),
                &mut map,
                &mut copy_map,
                &mut reverse_map,
            );
            b.post_insert_region(x)?;
            x
        };

        // copy IsVoid state from old to new region
        copy_region_void_flag(b, new_r, other, r)?;

        // for every ThisRegion->shell
        for s in region_shells(other, r)? {
            let new_s = b.add_shell_record(crate::topology::Shell {
                region: Some(new_r),
                ..crate::topology::Shell::default()
            })?;
            set(
                EntityRef::Shell(s),
                EntityRef::Shell(new_s),
                &mut map,
                &mut copy_map,
                &mut reverse_map,
            );
            // set up new Shell (SE upstream: PostInsert cannot fail there; here only on
            // a corrupt list)
            shell::region_post_insert_shell(b, new_r, new_s)?;
            let ty = other.shell(s)?.shell_type;
            set_shell_type(b, new_s, ty)?;
        }
    }

    // for faces and their loops
    let faces = p1::faces(other, None)?;
    // Faces whose surface kind changes under `add_analytics` may change UV
    // parameterisation, so their surface-dependent gap caches are left reset.
    let mut reparameterized_faces = std::collections::BTreeSet::new();
    for &f in &faces {
        let fu1 = other
            .face(f)?
            .faceuse
            .ok_or(null_deref("face without face use"))?;
        let fu2 = other
            .faceuse(fu1)?
            .mate
            .ok_or(null_deref("face use without mate"))?;

        // Allocate new face and faceuses
        let new_f = b.add_face_record(crate::topology::Face::new(ShellId::from_index(0)))?;
        let new_fu1 = b.add_faceuse_record(crate::topology::Faceuse::default())?;
        let new_fu2 = b.add_faceuse_record(crate::topology::Faceuse::default())?;
        // (add_face_record joined the face list; upstream's PostInsert below)
        b.remove_from_face_list(new_f);

        // Relate the Faces and Faceuses.
        set(
            EntityRef::Face(f),
            EntityRef::Face(new_f),
            &mut map,
            &mut copy_map,
            &mut reverse_map,
        );
        set(
            EntityRef::Faceuse(fu1),
            EntityRef::Faceuse(new_fu1),
            &mut map,
            &mut copy_map,
            &mut reverse_map,
        );
        set(
            EntityRef::Faceuse(fu2),
            EntityRef::Faceuse(new_fu2),
            &mut map,
            &mut copy_map,
            &mut reverse_map,
        );

        // Set Copy Face data
        let src_face = other.face(f)?;
        let face_surf = src_face
            .surface
            .as_ref()
            .ok_or(null_deref("face without surface"))?;
        let mut new_surface = if add_analytics {
            face_surf.copy_and_add_analytics(k)?
        } else {
            face_surf.copy(k)?
        };
        if add_analytics
            && core::mem::discriminant(face_surf.kind())
                != core::mem::discriminant(new_surface.kind())
        {
            reparameterized_faces.insert(f);
        }
        let owner = (env.key_of)(EntityRef::Face(new_f));
        *new_surface.owner_mut() = Some(owner);
        let (rect, dom, ftol) = (
            src_face.rectangular_trim,
            src_face.uv_domain,
            src_face.tolerance,
        );
        {
            let nf = b.face_mut(new_f)?;
            nf.rectangular_trim = rect;
            nf.surface = Some(new_surface);
            nf.uv_domain = dom;
            nf.tolerance = ftol;
        }

        b.geometry_owner_keys.insert(EntityRef::Face(new_f), owner);
        b.sync_face_surface_tolerance(new_f)?;

        // add newFace to target Brep FaceList
        b.face_list.push(new_f);

        // Connect up face and faceuses and set FU fields
        let (o1, o2) = (
            other.faceuse(fu1)?.orientation,
            other.faceuse(fu2)?.orientation,
        );
        {
            let x = b.faceuse_mut(new_fu1)?;
            x.face = Some(new_f);
            x.mate = Some(new_fu2);
            x.orientation = o1;
        }
        {
            let x = b.faceuse_mut(new_fu2)?;
            x.face = Some(new_f);
            x.mate = Some(new_fu1);
            x.orientation = o2;
        }
        b.face_mut(new_f)?.faceuse = Some(if o1 == OrientType::Same {
            new_fu1 // FU1 is primary faceuse
        } else {
            new_fu2 // FU2 is primary faceuse
        });

        // for every face->loop
        for l in face2::loops(other, f, false, None)? {
            let lu1_ = other
                .loop_(l)?
                .loopuse
                .ok_or(null_deref("loop without loop use"))?;
            let lu2_ = other
                .loopuse(lu1_)?
                .mate
                .ok_or(null_deref("loop use without mate"))?;

            // Now allocate new loop and loopuses
            let new_l = b.add_loop_record(crate::topology::Loop {
                face: new_f,
                edges: Vec::new(),
                loopuse: None,
            })?;
            let new_lu1 = b.add_loopuse_record(crate::topology::Loopuse::default())?;
            let new_lu2 = b.add_loopuse_record(crate::topology::Loopuse::default())?;

            // Relate Loops and Loopuses.
            set(
                EntityRef::Loop(l),
                EntityRef::Loop(new_l),
                &mut map,
                &mut copy_map,
                &mut reverse_map,
            );
            set(
                EntityRef::Loopuse(lu1_),
                EntityRef::Loopuse(new_lu1),
                &mut map,
                &mut copy_map,
                &mut reverse_map,
            );
            set(
                EntityRef::Loopuse(lu2_),
                EntityRef::Loopuse(new_lu2),
                &mut map,
                &mut copy_map,
                &mut reverse_map,
            );

            // Connect up faceuses and loopuses and loops
            b.loop_mut(new_l)?.loopuse = Some(if o1 == OrientType::Same {
                new_lu1
            } else {
                new_lu2
            });
            b.face_mut(new_f)?.loops.push(new_l);
            let (s1, s2) = (other.loopuse(lu1_)?, other.loopuse(lu2_)?);
            let start_kind = |s: LoopuseStart| match s {
                LoopuseStart::Unknown => LoopuseStart::Unknown,
                LoopuseStart::Edgeuse(_) => LoopuseStart::Edgeuse(None),
                LoopuseStart::Vertexuse(_) => LoopuseStart::Vertexuse(None),
            };
            let (or1, st1, or2, st2) = (
                s1.orientation,
                start_kind(s1.start),
                s2.orientation,
                start_kind(s2.start),
            );
            {
                let x = b.loopuse_mut(new_lu1)?;
                x.loop_ = Some(new_l);
                x.mate = Some(new_lu2);
                x.faceuse = Some(new_fu1);
                x.orientation = or1;
                x.start = st1;
            }
            {
                let x = b.loopuse_mut(new_lu2)?;
                x.loop_ = Some(new_l);
                x.mate = Some(new_lu1);
                x.faceuse = Some(new_fu2);
                x.orientation = or2;
                x.start = st2;
            }
            b.faceuse_mut(new_fu1)?.loopuses.push(new_lu1);
            b.faceuse_mut(new_fu2)?.loopuses.push(new_lu2);
        }
    }

    // for edges and their edgeuses
    let edges = p1::edges(other, None)?;
    for &e in &edges {
        let src_e = other.edge(e)?;
        let curve = src_e
            .curve
            .as_ref()
            .ok_or(null_deref("edge without curve"))?;
        let mut new_c = curve.copy(k)?;
        let (ivl, etol) = (src_e.interval, src_e.tolerance);
        let new_e = b.add_edge_record(crate::topology::Edge {
            vertices: [VertexId::from_index(0); 2],
            edgeuses: Vec::new(),
            interval: ivl,
            tolerance: etol,
            curve: None,
        })?;
        let owner = (env.key_of)(EntityRef::Edge(new_e));
        let _ = new_c.set_owner(Some(owner), None);
        b.edge_mut(new_e)?.curve = Some(new_c);
        b.geometry_owner_keys.insert(EntityRef::Edge(new_e), owner);

        // Relate the Edges.
        set(
            EntityRef::Edge(e),
            EntityRef::Edge(new_e),
            &mut map,
            &mut copy_map,
            &mut reverse_map,
        );

        // Now do edgeuses
        for eu in edge::edgeuses(other, e, None, None)? {
            let src_eu = other.edgeuse(eu)?;
            let owner = match src_eu.owner {
                EdgeuseOwner::Unknown => EdgeuseOwner::Unknown,
                EdgeuseOwner::Loopuse(x) => EdgeuseOwner::Loopuse(
                    x.and_then(|x| mapped(EntityRef::Loopuse(x), &map, as_loopuse)),
                ),
                EdgeuseOwner::Shell(x) => {
                    EdgeuseOwner::Shell(x.and_then(|x| mapped(EntityRef::Shell(x), &map, as_shell)))
                }
            };
            let uv = match &src_eu.uv_trim_curve {
                Some(c) => {
                    let new_curve = c.copy(k)?;
                    // m_pUVTrimCurve = SM_CAST_PTR(SmBSplineCurve, pNewCurve); NER(..)
                    if curve_bspline_base(&new_curve).is_none() {
                        return Err(SolidError::topology(
                            OP,
                            TopologyFailure::CurveNotBSpline {
                                entity: Some(EntityRef::Edgeuse(eu)),
                            },
                        ));
                    }
                    Some(new_curve)
                }
                None => None,
            };
            let orientation = src_eu.orientation;
            let new_eu = b.add_edgeuse_record(crate::topology::Edgeuse {
                edge: Some(new_e),
                owner,
                orientation,
                ..crate::topology::Edgeuse::default()
            })?;
            // pNewEU->m_pUVTrimCurve = pNewCurve; pNewCurve->SetOwner(pNewEU): the copy's
            // edge use is named by the caller's key, recorded so trims made later
            // (`SetUVTrimCurve`) are named alike
            let eu_owner = (env.key_of)(EntityRef::Edgeuse(new_eu));
            b.geometry_owner_keys
                .insert(EntityRef::Edgeuse(new_eu), eu_owner);
            if let Some(mut c) = uv {
                let _ = c.set_owner(Some(eu_owner), None);
                b.edgeuse_mut(new_eu)?.uv_trim_curve = Some(c);
            }

            // add copied edgeuse to pNewE within the Brep
            b.edge_mut(new_e)?.edgeuses.push(new_eu);

            // Relate the Edgeuses.
            set(
                EntityRef::Edgeuse(eu),
                EntityRef::Edgeuse(new_eu),
                &mut map,
                &mut copy_map,
                &mut reverse_map,
            );
        }
    }

    // for vertices and their vertexuses
    let vertices = p1::vertices(other, None)?;
    for &v in &vertices {
        let src_v = other.vertex(v)?;
        let (point, vtol) = (src_v.point, src_v.tolerance);
        let new_v = b.add_vertex_record(crate::topology::Vertex::default())?;

        // set copy vertex values (SetPoint notifies a vertex without uses: nothing)
        b.vertex_mut(new_v)?.point = point;
        b.vertex_mut(new_v)?.tolerance = vtol;

        // Relate the Vertices.
        set(
            EntityRef::Vertex(v),
            EntityRef::Vertex(new_v),
            &mut map,
            &mut copy_map,
            &mut reverse_map,
        );

        // for every vertex->vertexuse
        for vu in vertex::vertexuses(other, v)? {
            let new_vu = b.add_vertexuse_record(Vertexuse {
                vertex: Some(new_v),
                ..Vertexuse::default()
            })?;
            b.vertex_mut(new_v)?.vertexuses.push(new_vu);

            // Relate the Vertexuses.
            set(
                EntityRef::Vertexuse(vu),
                EntityRef::Vertexuse(new_vu),
                &mut map,
                &mut copy_map,
                &mut reverse_map,
            );

            // set copied vertexuse values
            let owner = match other.vertexuse(vu)?.owner {
                VertexuseOwner::Unknown => VertexuseOwner::Unknown,
                VertexuseOwner::Edgeuse(x) => VertexuseOwner::Edgeuse(
                    x.and_then(|x| mapped(EntityRef::Edgeuse(x), &map, as_edgeuse)),
                ),
                VertexuseOwner::Loopuse(x) => VertexuseOwner::Loopuse(
                    x.and_then(|x| mapped(EntityRef::Loopuse(x), &map, as_loopuse)),
                ),
                VertexuseOwner::Shell(x) => VertexuseOwner::Shell(
                    x.and_then(|x| mapped(EntityRef::Shell(x), &map, as_shell)),
                ),
            };
            b.vertexuse_mut(new_vu)?.owner = owner;
        }
    }

    // Second pass of copying: the non-hierarchial relationships.
    for &r in &regions {
        for s in region_shells(other, r)? {
            let new_s = mapped(EntityRef::Shell(s), &map, as_shell);
            let Some(new_s) = new_s else { continue };
            // pNewS->m_pList = map(pS->m_pList), m_lListSize copied (an empty list is
            // skipped upstream; an unmapped head is NULL). A face-use list's other
            // members follow from the copied face-use links, so they are the mapped
            // members in the same order.
            let new_list = match &other.shell(s)?.members {
                ShellMembers::Empty => continue,
                ShellMembers::Edgeuse(x) => mapped(EntityRef::Edgeuse(*x), &map, as_edgeuse)
                    .map_or(ShellMembers::Empty, ShellMembers::Edgeuse),
                ShellMembers::Vertexuse(x) => mapped(EntityRef::Vertexuse(*x), &map, as_vertexuse)
                    .map_or(ShellMembers::Empty, ShellMembers::Vertexuse),
                ShellMembers::Faceuses(list) => {
                    let head = list.first().copied();
                    if head
                        .and_then(|x| mapped(EntityRef::Faceuse(x), &map, as_faceuse))
                        .is_none()
                    {
                        ShellMembers::Empty
                    } else {
                        let mut members = Vec::new();
                        for &x in list {
                            members.push(
                                mapped(EntityRef::Faceuse(x), &map, as_faceuse)
                                    .ok_or(null_deref("unmapped face use"))?,
                            );
                        }
                        ShellMembers::Faceuses(members)
                    }
                }
            };
            set_shell_head(b, new_s, new_list)?;
        }
    }

    // for faces and loops
    for &f in &faces {
        let fu1 = other
            .face(f)?
            .faceuse
            .ok_or(null_deref("face without face use"))?;
        let fu2 = other
            .faceuse(fu1)?
            .mate
            .ok_or(null_deref("face use without mate"))?;
        let new_face = mapped(EntityRef::Face(f), &map, |x| match x {
            EntityRef::Face(x) => Some(x),
            _ => None,
        })
        .ok_or(null_deref("unmapped face"))?;
        for (from, to) in [
            (fu1, mapped(EntityRef::Faceuse(fu1), &map, as_faceuse)),
            (fu2, mapped(EntityRef::Faceuse(fu2), &map, as_faceuse)),
        ] {
            let to = to.ok_or(null_deref("unmapped face use"))?;
            // set newFU ListOwner, Next, and Last Value
            let shell = other
                .faceuse(from)?
                .shell
                .and_then(|s| mapped(EntityRef::Shell(s), &map, as_shell));
            b.faceuse_mut(to)?.shell = shell;
            copy_faceuse_links(b, to, other, from, &map)?;
            // (the face record's shell: GetShell is the primary face use's list owner)
            if b.face(new_face)?.faceuse == Some(to) {
                if let Some(s) = shell {
                    b.face_mut(new_face)?.shell = s;
                }
            }
        }

        // for every loop
        for l in face2::loops(other, f, false, None)? {
            let lu1_ = other
                .loop_(l)?
                .loopuse
                .ok_or(null_deref("loop without loop use"))?;
            let lu2_ = other
                .loopuse(lu1_)?
                .mate
                .ok_or(null_deref("loop use without mate"))?;
            for from in [lu1_, lu2_] {
                let to = mapped(EntityRef::Loopuse(from), &map, as_loopuse)
                    .ok_or(null_deref("unmapped loop use"))?;
                let start = match other.loopuse(from)?.start {
                    LoopuseStart::Unknown => LoopuseStart::Unknown,
                    LoopuseStart::Edgeuse(x) => LoopuseStart::Edgeuse(
                        x.and_then(|x| mapped(EntityRef::Edgeuse(x), &map, as_edgeuse)),
                    ),
                    LoopuseStart::Vertexuse(x) => LoopuseStart::Vertexuse(
                        x.and_then(|x| mapped(EntityRef::Vertexuse(x), &map, as_vertexuse)),
                    ),
                };
                b.loopuse_mut(to)?.start = start;
            }
        }
    }

    // edges and edgeuse
    for &e in &edges {
        for eu in edge::edgeuses(other, e, None, None)? {
            let new_eu = mapped(EntityRef::Edgeuse(eu), &map, as_edgeuse)
                .ok_or(null_deref("unmapped edge use"))?;
            let src = other.edgeuse(eu)?;
            let (ccw, cw) = if src.ccw.is_some() {
                (
                    src.ccw
                        .and_then(|x| mapped(EntityRef::Edgeuse(x), &map, as_edgeuse)),
                    src.cw
                        .and_then(|x| mapped(EntityRef::Edgeuse(x), &map, as_edgeuse)),
                )
            } else {
                // Wire edge
                (None, None)
            };
            let vu = src
                .vertexuse
                .and_then(|x| mapped(EntityRef::Vertexuse(x), &map, as_vertexuse));
            // Preserve valid cached gaps across exact geometry copies (#21432),
            // remapping entity ids to the destination B-rep so callers (such as
            // `update_tolerances_after_boolean` after a copy) do not re-measure
            // untouched edges.
            let keep_face_cache = reparameterized_faces.is_empty()
                || eu1::face(other, eu)
                    .ok()
                    .flatten()
                    .is_none_or(|f| !reparameterized_faces.contains(&f));
            let max_edge_face_gap = if keep_face_cache {
                src.max_edge_face_gap
                    .edgeuse
                    .and_then(|u| mapped(EntityRef::Edgeuse(u), &map, as_edgeuse))
                    .map(|mapped_eu| {
                        let mut gap = src.max_edge_face_gap;
                        gap.edgeuse = Some(mapped_eu);
                        gap
                    })
            } else {
                None
            };
            let edge_ccw_edge_gap = if src.edge_ccw_edge_gap.is_init()
                && src.edge_ccw_edge_gap.edgeuse0 == Some(eu)
                && src.edge_ccw_edge_gap.edgeuse1 == src.ccw
            {
                match (
                    src.edge_ccw_edge_gap
                        .edgeuse0
                        .and_then(|u| mapped(EntityRef::Edgeuse(u), &map, as_edgeuse)),
                    src.edge_ccw_edge_gap
                        .edgeuse1
                        .and_then(|u| mapped(EntityRef::Edgeuse(u), &map, as_edgeuse)),
                ) {
                    (Some(e0), Some(e1)) => {
                        let mut gap = src.edge_ccw_edge_gap;
                        gap.edgeuse0 = Some(e0);
                        gap.edgeuse1 = Some(e1);
                        Some(gap)
                    }
                    _ => None,
                }
            } else {
                None
            };
            let x = b.edgeuse_mut(new_eu)?;
            x.ccw = ccw;
            x.cw = cw;
            x.vertexuse = vu;
            if let Some(gap) = max_edge_face_gap {
                x.max_edge_face_gap = gap;
            }
            if let Some(gap) = edge_ccw_edge_gap {
                x.edge_ccw_edge_gap = gap;
            }
        }
        // the edge record's vertex pair (`GetVertex` reads it through the edge uses)
        let new_e = mapped(EntityRef::Edge(e), &map, |x| match x {
            EntityRef::Edge(x) => Some(x),
            _ => None,
        })
        .ok_or(null_deref("unmapped edge"))?;
        // Upstream has no such pair: it copies the edge and vertex use links above and
        // reads the ends through them. Take the source's ends the same way (its cached
        // pair is not maintained by topology edits, so it can be stale on a Boolean's
        // result). An edge without edge uses, or whose uses do not name both ends, keeps
        // its cached pair, so the copy never fails where upstream's does not.
        let [cached_start, cached_end] = other.edge(e)?.vertices;
        let [a, c] = match edge::start_end_vertices(other, e) {
            Ok((start, end)) => [start.unwrap_or(cached_start), end.unwrap_or(cached_end)],
            Err(_) => [cached_start, cached_end],
        };
        let va = mapped(EntityRef::Vertex(a), &map, |x| match x {
            EntityRef::Vertex(x) => Some(x),
            _ => None,
        });
        let vc = mapped(EntityRef::Vertex(c), &map, |x| match x {
            EntityRef::Vertex(x) => Some(x),
            _ => None,
        });
        if let (Some(va), Some(vc)) = (va, vc) {
            b.edge_mut(new_e)?.vertices = [va, vc];
        }
    }

    // vertexuses: cached gaps and UV point (remapped now that every vertex use is in `map`)
    for &v in &vertices {
        for vu in vertex::vertexuses(other, v)? {
            let new_vu = mapped(EntityRef::Vertexuse(vu), &map, as_vertexuse)
                .ok_or_else(|| null_deref("unmapped vertex use"))?;
            let src = other.vertexuse(vu)?;
            let keep_face_cache = reparameterized_faces.is_empty()
                || vertexuse::faceuse(other, vu)
                    .ok()
                    .flatten()
                    .and_then(|fu| other.faceuse(fu).ok()?.face)
                    .is_none_or(|f| !reparameterized_faces.contains(&f));
            let vertex_edge_gap = src
                .vertex_edge_gap
                .vertexuse
                .and_then(|u| mapped(EntityRef::Vertexuse(u), &map, as_vertexuse))
                .map(|mapped_vu| {
                    let mut gap = src.vertex_edge_gap;
                    gap.vertexuse = Some(mapped_vu);
                    gap
                });
            let vertex_face_gap = if keep_face_cache {
                src.vertex_face_gap
                    .vertexuse
                    .and_then(|u| mapped(EntityRef::Vertexuse(u), &map, as_vertexuse))
                    .map(|mapped_vu| {
                        let mut gap = src.vertex_face_gap;
                        gap.vertexuse = Some(mapped_vu);
                        gap
                    })
            } else {
                None
            };
            let x = b.vertexuse_mut(new_vu)?;
            if let Some(gap) = vertex_edge_gap {
                x.vertex_edge_gap = gap;
            }
            if let Some(gap) = vertex_face_gap {
                x.vertex_face_gap = gap;
            }
            if keep_face_cache {
                x.uv_point = src.uv_point;
            }
        }
    }

    // Third pass of copying: Notify on all new topology.
    // (SM_NO_GET_BREP(..) is ((SmObject*)(0)) in the pinned SmTypes.h)
    let mut copy_notify = |env: &mut NotifyEnv<'_>, from: EntityRef, to: Option<EntityRef>| {
        let to = to.map(|t| (env.key_of)(t));
        notify_copy_with_context(
            env,
            source.context.as_deref_mut(),
            source_key(from),
            to,
            None,
            None,
        )
    };
    for &r in &regions {
        for s in region_shells(other, r)? {
            copy_notify(
                env,
                EntityRef::Shell(s),
                p1::get_object_map(EntityRef::Shell(s), &map),
            )?;
        }
        copy_notify(
            env,
            EntityRef::Region(r),
            p1::get_object_map(EntityRef::Region(r), &map),
        )?;
    }
    for &f in &faces {
        let fu1 = other
            .face(f)?
            .faceuse
            .ok_or(null_deref("face without face use"))?;
        let fu2 = other
            .faceuse(fu1)?
            .mate
            .ok_or(null_deref("face use without mate"))?;
        for l in face2::loops(other, f, false, None)? {
            let lu1_ = other
                .loop_(l)?
                .loopuse
                .ok_or(null_deref("loop without loop use"))?;
            let lu2_ = other
                .loopuse(lu1_)?
                .mate
                .ok_or(null_deref("loop use without mate"))?;
            for x in [
                EntityRef::Loop(l),
                EntityRef::Loopuse(lu1_),
                EntityRef::Loopuse(lu2_),
            ] {
                copy_notify(env, x, p1::get_object_map(x, &map))?;
            }
        }
        for x in [
            EntityRef::Face(f),
            EntityRef::Faceuse(fu1),
            EntityRef::Faceuse(fu2),
        ] {
            copy_notify(env, x, p1::get_object_map(x, &map))?;
        }
    }
    for &e in &edges {
        for eu in edge::edgeuses(other, e, None, None)? {
            let x = EntityRef::Edgeuse(eu);
            copy_notify(env, x, p1::get_object_map(x, &map))?;
        }
        let x = EntityRef::Edge(e);
        copy_notify(env, x, p1::get_object_map(x, &map))?;
    }
    for &v in &vertices {
        for vu in vertex::vertexuses(other, v)? {
            let x = EntityRef::Vertexuse(vu);
            copy_notify(env, x, p1::get_object_map(x, &map))?;
        }
        let x = EntityRef::Vertex(v);
        copy_notify(env, x, p1::get_object_map(x, &map))?;
    }
    Ok(())
}

/// `DeleteFace`: removes face `f` and its loops and uses from the B-rep. Its lamina
/// edges become wire edges, its other edges lose this face's edge uses; with region
/// nesting the regions on either side merge (keeping the region to keep, else the
/// infinite or void one) and the remaining topology of the shell is split into
/// connected shells. With `delete_edges_vertices` the edges that became wires and the
/// vertices that became shell vertices are deleted too; they are returned
/// (`pOptDeletedEdgesVertices`, stale upstream).
///
/// `marks` is the deletion's working table. The walk that asks whether `f`'s vertices are
/// still joined to the shell ends when the last of them is marked (not upstream, which
/// walks on over the shell), so afterwards the table holds the marks that question
/// needed, not a marking of the shell.
///
/// # Errors
///
/// `SM_ERR` when editing is disabled, the face is not in the B-rep, or the topology is
/// inconsistent; `SM_ERR_NULL_POINTER` for a missing face use, shell, edge use mate,
/// vertex use or vertex (`NER`); those of `SmFace::Notify`
/// ([`crate::topology::face::p3::notify`]); [`SolidError::Unported`] for every face in
/// the B-rep: `SmFace::GetVertices` (`topology.face_p4`), `DeleteEdge`/`DeleteVertex`
/// (`topology.brep_p4`);
/// `InvalidInput` for a caller key in the kernel's reserved range.
pub fn delete_face(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    marks: &mut Marks,
    f: FaceId,
    options: DeleteFaceOptions,
) -> Result<Vec<EntityRef>> {
    with_caller_identities(k, b, env, None, |k, b, env| {
        delete_face_in(
            k,
            b,
            env,
            &mut DeletionMarks::Indexed(marks),
            f,
            options,
            None,
        )
    })
}

/// Delete a face using the actual notification records for traversal marks and
/// an explicitly issued B-rep notification identity. The records keep the marks of the
/// walk, which ends at the deleted face's last vertex as with a table of marks (#6478).
///
/// # Errors
/// Those of [`delete_face`]. Earlier edits and retained marks remain on failure.
pub fn delete_face_with_body_identity(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
    options: DeleteFaceOptions,
    body: ObjectRef,
) -> Result<Vec<EntityRef>> {
    with_caller_identities(k, b, env, None, |k, b, env| {
        delete_face_in(
            k,
            b,
            env,
            &mut DeletionMarks::Retained,
            f,
            options,
            Some(body),
        )
    })
}

/// Deletes `f` without removing its edges/vertices or re-nesting regions while already inside an
/// edit (`with_caller_identities` already active).
pub fn delete_face_preserving_edges_in_edit(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
) -> Result<Vec<EntityRef>> {
    delete_face_in(
        k,
        b,
        env,
        &mut DeletionMarks::Retained,
        f,
        DeleteFaceOptions {
            delete_edges_vertices: false,
            do_region_nesting: false,
            region_to_keep: None,
        },
        None,
    )
}

/// [`delete_face`] once the identities are checked and seeded ([`with_caller_identities`]).
#[allow(clippy::too_many_lines)]
fn delete_face_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    marks: &mut DeletionMarks<'_>,
    f: FaceId,
    options: DeleteFaceOptions,
    body: Option<ObjectRef>,
) -> Result<Vec<EntityRef>> {
    let DeleteFaceOptions {
        delete_edges_vertices,
        do_region_nesting,
        region_to_keep,
    } = options;
    // init output
    let mut deleted = Vec::new();

    // check state - m_bEditingEnabled must be on
    if !b.editing_enabled() {
        return Err(SolidError::topology(OP, TopologyFailure::EditingDisabled));
    }

    // Check if face is in brep
    if !b.face_list().contains(&f) {
        return Err(SolidError::topology(OP, TopologyFailure::NotInBrep));
    }

    // tell Brep it's about to change
    ignore_soft(brep_notify_with_identity(
        b,
        env,
        NotifyOperation::PreEdit,
        [
            body.map(NotifyArg::Object).or_else(|| brep_arg(b)),
            None,
            None,
        ],
        body,
    ))?;
    ignore_soft(face_notify(
        b,
        f,
        env,
        NotifyOperation::PreEdit,
        [arg(EntityRef::Face(f)), None, None],
    ))?;
    ignore_soft(brep_notify_with_identity(
        b,
        env,
        NotifyOperation::RmFromBrep,
        [
            arg(EntityRef::Face(f)),
            body.map(NotifyArg::Object).or_else(|| brep_arg(b)),
            None,
        ],
        body,
    ))?;

    // Get all vertices for later new shell detection
    let mut verts: Vec<Option<VertexId>> = face_vertices(b, f)?.into_iter().map(Some).collect();
    let orig_vertices: Vec<VertexId> = verts.iter().flatten().copied().collect();

    let fu = face2::upward_faceuse(b, f)?.ok_or_else(|| broken_link(FACE_NO_UP_FU))?;
    let other_fu = eu1::faceuse_mate(b, fu)?.ok_or(null_deref("face use without mate"))?;

    let mut shell = eu1::faceuse_shell(b, fu)?.ok_or_else(|| broken_link(FU_NO_SHELL))?;
    let mut other_shell = eu1::faceuse_shell(b, other_fu)?;

    // Take care of the case where we have two Regions being combined as a result of
    // this operation.
    if do_region_nesting && Some(shell) != other_shell {
        let os = other_shell.ok_or(null_deref("face use without shell"))?;
        let other_region = eu1::shell_region(b, os)?;
        if let Some(keep) = region_to_keep {
            if Some(keep) == other_region {
                // Swap shells -- keep the specified Region (`os` is `other_fu`'s shell)
                (shell, other_shell) = (os, Some(shell));
            }
        } else {
            let other_r = other_region.ok_or(null_deref("shell without region"))?;
            if other_region == b.infinite_region()
                || (region_is_void(b, other_r)?
                    && eu1::shell_region(b, shell)? != b.infinite_region())
            {
                // Swap shells -- keep the infinite (or void) region.
                (shell, other_shell) = (os, Some(shell));
            }
        }
        let os = other_shell.ok_or(null_deref("face use without shell"))?;

        // Transfer all stuff from other shell to shell
        tt::remove_shell(k, b, os, shell)?;

        // Now pOtherShell should be empty - remove it from region and delete it.
        let surviving = eu1::shell_region(b, shell)?.ok_or(null_deref("shell without region"))?;
        let del_region = eu1::shell_region(b, os)?.ok_or(null_deref("shell without region"))?;
        if surviving == del_region {
            // Should not happen
            return Err(defect(
                "the face's two face uses lie in different shells of one region, though each \
                 side of a face faces the region its shell bounds",
            ));
        }
        shell::region_remove_shell(b, del_region, os)?;
        shell::destroy(k, b, os, env)?;
        other_shell = None;
        for s in region_shells(b, del_region)? {
            shell::region_remove_shell(b, del_region, s)?;
            shell::region_post_insert_shell(b, surviving, s)?;
        }
        if Some(del_region) == b.infinite_region() {
            b.set_infinite_region(Some(surviving));
            region_set_is_void(b, surviving, TRUE)?;
        }

        // allow attributes to propagate and inform the public of Region merges
        ignore_soft(brep_notify_with_identity(
            b,
            env,
            NotifyOperation::MergeInBrep,
            [
                arg(EntityRef::Region(surviving)),
                arg(EntityRef::Region(del_region)),
                body.map(NotifyArg::Object).or_else(|| brep_arg(b)),
            ],
            body,
        ))?;

        // Remove and Delete the DelRegion
        b.remove_region_from_list(del_region)?;
        b.remove_region_record(del_region)?;
    }

    let mut new_wire_edges: Vec<EdgeId> = Vec::new();
    let mut any_edgeuse: Option<EdgeuseId> = None;
    let mut new_shell_vertex_count = 0usize;

    // for every loop in FaceToBeDeleted - remove use connections to vertices and edges
    // then delete the loop and its loopuses
    for lu in eu1::faceuse_loopuses(b, fu, false, None)? {
        let other_lu = lu1::other_loopuse(b, lu)?.ok_or(null_deref("loop use without mate"))?;
        let l = lu1::loop_(b, lu)?;

        if lu1::is_vertex_loopuse(b, lu)? {
            // Single vertex loop - either remove vertexuses belonging to loops or change
            // them to shell vertexuses.
            let vu = lu1::vertexuse(b, lu)?.ok_or_else(|| broken_link(LU_NO_VU))?;
            let v = vertexuse::vertex(b, vu)?.ok_or_else(|| broken_link(VU_NO_VERTEX))?;
            let other_vu = lu1::vertexuse(b, other_lu)?.ok_or_else(|| broken_link(LU_NO_VU))?;
            let n_vus = vertex::vertexuses(b, v)?.len();
            // Remove vertexuses from the vertex.
            vertex_remove_vertexuse(b, v, other_vu)?;
            vertex_remove_vertexuse(b, v, vu)?;
            // delete pOtherVU
            b.remove_vertexuse_record(other_vu)?;
            if n_vus == 2 {
                // If there were only two VU - convert vertex to a shell vertex
                let new_s = b.add_shell_record(crate::topology::Shell::default())?;
                let r = eu1::shell_region(b, shell)?.ok_or(null_deref("shell without region"))?;
                b.shell_mut(new_s)?.region = Some(r);
                shell::region_post_insert_shell(b, r, new_s)?;
                b.vertex_mut(v)?.vertexuses.insert(0, vu);

                // Link up shell and vertexuse
                set_shell_type(b, new_s, ShellType::Vertex)?;
                set_shell_head(b, new_s, ShellMembers::Vertexuse(vu))?;
                b.vertexuse_mut(vu)?.owner = VertexuseOwner::Shell(Some(new_s));

                // count the number of shell vertics made
                new_shell_vertex_count += 1;
            } else {
                // vertex was attached to this face and through other vertexuses to
                // other wires or other faces - just delete VU and straighten out the
                // rest later.
                b.remove_vertexuse_record(vu)?;
            }
        } else {
            for eu in lu1::edgeuses(b, lu, None, None)? {
                if any_edgeuse.is_none() {
                    any_edgeuse = Some(eu);
                }
                let mate = eu1::mate(b, eu)?.ok_or_else(|| broken_link(EU_NO_MATE))?;
                let e = eu1::edge(b, eu)?.ok_or_else(|| broken_link(EU_NO_EDGE))?;
                if eu1::face(b, mate)? != eu1::face(b, eu)? {
                    return Err(defect(
                        "an edge use of the face and its mate lie on different faces, though \
                         an edge use's mate is its edge's use on the face's other side",
                    ));
                }

                if edge::is_lamina(b, e)? {
                    // Don't delete edgeuses convert them to wire edge edgeuses
                    for x in [eu, mate] {
                        let r = b.edgeuse_mut(x)?;
                        r.owner = EdgeuseOwner::Shell(Some(shell));
                        r.ccw = None;
                        r.cw = None;
                    }
                    // TRUE = delete existing UVTrimCurve
                    ignore_soft(eu1::set_uv_trim_curve(
                        b,
                        eu,
                        eu1::UvTrimCurveArg::Null,
                        0.0,
                        true,
                        None,
                    ))?;

                    // remember the chanded edges
                    new_wire_edges.push(e);
                } else {
                    // Easy just remove and delete edgeuses/vertexuses from the list
                    edge_remove_edgeuse(b, e, eu)?;
                    edge_remove_edgeuse(b, e, mate)?;
                    let (vu1, v1) = eu_vertex(b, eu)?;
                    vertex_remove_vertexuse(b, v1, vu1)?;
                    let (vu2, v2) = eu_vertex(b, mate)?;
                    vertex_remove_vertexuse(b, v2, vu2)?;
                    // delete pEU; delete pEUMate (the vertex uses' destructors notify
                    // nothing)
                    crate::topology::edgeuse::p2::destroy(k, b, eu, env)?;
                    crate::topology::edgeuse::p2::destroy(k, b, mate, env)?;
                    if any_edgeuse == Some(eu) {
                        any_edgeuse = None;
                    }
                    // delete pVU1; delete pVU2
                    b.remove_vertexuse_record(vu1)?;
                    b.remove_vertexuse_record(vu2)?;
                }
            }
        }

        // The target loop and its loopuses are no longer connected to any edges or
        // vertices: remove the loopuse connections from the faceuses.
        if let Some(l) = l {
            b.face_mut(f)?.loops.retain(|&x| x != l);
        }
        let lfu = lu1::faceuse(b, lu)?.ok_or(null_deref("loop use without face use"))?;
        faceuse_remove_loopuse(b, lfu, lu)?;
        let ofu = lu1::faceuse(b, other_lu)?.ok_or(null_deref("loop use without face use"))?;
        faceuse_remove_loopuse(b, ofu, other_lu)?;
        // delete pL; delete pLU; delete pOtherLU
        if let Some(l) = l {
            b.remove_loop_record(l)?;
        }
        b.remove_loopuse_record(lu)?;
        b.remove_loopuse_record(other_lu)?;
    }

    // Take care of face and faceuses - remove from lists
    shell::shell_remove_faceuse(b, shell, fu)?;
    if let Some(os) = other_shell {
        shell::shell_remove_faceuse(b, os, other_fu)?;
    }

    // Don't allow stale pointers to remain in the Faces.
    for x in [fu, other_fu] {
        if let Some(face) = eu1::faceuse_face(b, x)? {
            face2::set_faceuse(b, face, None)?;
        }
    }

    // delete pFU; delete pOtherFU
    delete_faceuses(b, [fu, other_fu])?;
    b.remove_faceuse_record(fu)?;
    b.remove_faceuse_record(other_fu)?;

    if do_region_nesting {
        // If there are no vertices and no edges then the entire shell goes away.
        let mut vertex_count = verts.len();
        let mut lock = MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
        let res = delete_face_nesting(
            k,
            b,
            env,
            marks,
            &mut lock,
            shell,
            any_edgeuse,
            &mut verts,
            &mut vertex_count,
            new_shell_vertex_count,
        );
        lock.release(core::slice::from_mut(&mut k.context))?;
        res?;
    }

    // It's now OK to remove and delete the FaceToDelete
    destroy_face(b, env, f)?;

    if delete_edges_vertices {
        // delete every edge converted into a wire
        for e in new_wire_edges {
            deleted.push(EntityRef::Edge(e));
            match body {
                Some(body) => super::p4::delete_edge_with_body_identity(
                    k,
                    b,
                    &mut super::p4::DeleteEnv::from_notify(env),
                    e,
                    None,
                    body,
                ),
                None => delete_edge(k, b, env, e, None),
            }?;
        }

        // remove vertices that have become shell vertices
        for v in orig_vertices {
            if vertex::is_shell_vertex(b, v)? {
                deleted.push(EntityRef::Vertex(v));
                match body {
                    Some(body) => super::p4::delete_vertex_with_body_identity(
                        k,
                        b,
                        &mut super::p4::DeleteEnv::from_notify(env),
                        v,
                        body,
                    ),
                    None => delete_vertex(k, b, env, v),
                }?;
            }
        }
    }
    Ok(deleted)
}

/// Batch equivalent of `TopologyIntersector::DeleteFaces`: deletes `faces`, removes
/// resulting wire edges (except any in `keep_wires`) and resulting isolated shell
/// vertices, compacts B-rep and shell lists in linear passes, and reconciles shell
/// connectivity once at the end instead of per deleted face and wire edge.
///
/// Returns `(deleted_edges, deleted_vertices)` in first-seen order so callers can
/// prune mate tables without repeating entity walks.
pub fn delete_faces_batch(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    faces: &[FaceId],
    keep_wires: Option<&[EdgeId]>,
) -> Result<(Vec<EdgeId>, Vec<VertexId>)> {
    if faces.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    with_caller_identities(k, b, env, None, |k, b, env| {
        delete_faces_batch_in(k, b, env, faces, keep_wires)
    })
}

#[allow(clippy::too_many_lines)]
fn delete_faces_batch_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    faces: &[FaceId],
    keep_wires: Option<&[EdgeId]>,
) -> Result<(Vec<EdgeId>, Vec<VertexId>)> {
    use std::collections::{BTreeMap, BTreeSet};

    if !b.editing_enabled() {
        return Err(SolidError::topology(OP, TopologyFailure::EditingDisabled));
    }

    let mut in_brep: BTreeSet<FaceId> = p1::faces(b, None)?.into_iter().collect();
    // Validate membership and uniqueness for the entire batch before mutating anything.
    for &f in faces {
        if !in_brep.remove(&f) {
            return Err(SolidError::topology(OP, TopologyFailure::NotInBrep));
        }
    }

    // Pre-index existing wire edges by owning shell once so multi-region merges pass
    // explicit wire candidates to `transfer_children` instead of rescanning `edge_list`.
    let mut shell_wire_edges: BTreeMap<ShellId, Vec<EdgeId>> = BTreeMap::new();
    for e in p1::edges(b, None)? {
        if !edge::is_wire(b, e)? {
            continue;
        }
        if let Some(eu) = eu1::primary_edgeuse(b, e)? {
            if let EdgeuseOwner::Shell(Some(s)) = b.edgeuse(eu)?.owner {
                shell_wire_edges.entry(s).or_default().push(e);
            }
        }
    }

    let keep_wire_set: BTreeSet<EdgeId> = keep_wires
        .map(|ws| ws.iter().copied().collect())
        .unwrap_or_default();

    let mut candidate_edges: Vec<EdgeId> = Vec::new();
    let mut seen_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut candidate_vertices: Vec<VertexId> = Vec::new();
    let mut seen_vertices: BTreeSet<VertexId> = BTreeSet::new();

    let mut deleted_faces: BTreeSet<FaceId> = BTreeSet::new();
    let mut removed_faceuses: BTreeSet<FaceuseId> = BTreeSet::new();
    let mut touched_shells: BTreeSet<ShellId> = BTreeSet::new();
    let mut merged_into: BTreeMap<ShellId, ShellId> = BTreeMap::new();

    // ---- Phase 1: unlink and destroy all faces ----
    let phase1_res: Result<()> = (|| {
        for &f in faces {
            for e in tt::face_edges(b, f)? {
                if seen_edges.insert(e) {
                    candidate_edges.push(e);
                }
            }
            for v in face_vertices(b, f)? {
                if seen_vertices.insert(v) {
                    candidate_vertices.push(v);
                }
            }

            ignore_soft(brep_notify(
                b,
                env,
                NotifyOperation::PreEdit,
                [brep_arg(b), None, None],
            ))?;
            ignore_soft(face_notify(
                b,
                f,
                env,
                NotifyOperation::PreEdit,
                [arg(EntityRef::Face(f)), None, None],
            ))?;
            ignore_soft(brep_notify(
                b,
                env,
                NotifyOperation::RmFromBrep,
                [arg(EntityRef::Face(f)), brep_arg(b), None],
            ))?;

            let fu = face2::upward_faceuse(b, f)?.ok_or_else(|| broken_link(FACE_NO_UP_FU))?;
            let other_fu = eu1::faceuse_mate(b, fu)?.ok_or(null_deref("face use without mate"))?;

            let mut shell = eu1::faceuse_shell(b, fu)?.ok_or_else(|| broken_link(FU_NO_SHELL))?;
            let mut other_shell = eu1::faceuse_shell(b, other_fu)?;

            // Region merge when the two sides of the face belong to different shells.
            if Some(shell) != other_shell {
                let os = other_shell.ok_or(null_deref("face use without shell"))?;
                let other_region = eu1::shell_region(b, os)?;
                let other_r = other_region.ok_or(null_deref("shell without region"))?;
                if other_region == b.infinite_region()
                    || (region_is_void(b, other_r)?
                        && eu1::shell_region(b, shell)? != b.infinite_region())
                {
                    (shell, other_shell) = (os, Some(shell));
                }
                let os = other_shell.ok_or(null_deref("face use without shell"))?;

                // Flush any deferred face-use removals from both shells before transferring
                // children so `transfer_children` only sees live face uses.
                if !removed_faceuses.is_empty() {
                    shell::shell_retain_faceuses(b, os, &removed_faceuses)?;
                    shell::shell_retain_faceuses(b, shell, &removed_faceuses)?;
                }

                let moved_wires = shell_wire_edges.remove(&os).unwrap_or_default();
                let wire_candidates: Vec<Option<EdgeId>> =
                    moved_wires.iter().copied().map(Some).collect();
                shell::transfer_children(k, b, os, shell, Some(&wire_candidates))?;
                if !moved_wires.is_empty() {
                    shell_wire_edges
                        .entry(shell)
                        .or_default()
                        .extend(moved_wires);
                }

                let surviving =
                    eu1::shell_region(b, shell)?.ok_or(null_deref("shell without region"))?;
                let del_region =
                    eu1::shell_region(b, os)?.ok_or(null_deref("shell without region"))?;
                if surviving == del_region {
                    return Err(defect(
                        "the face's two face uses lie in different shells of one region, though each \
                         side of a face faces the region its shell bounds",
                    ));
                }
                shell::region_remove_shell(b, del_region, os)?;
                shell::destroy(k, b, os, env)?;
                merged_into.insert(os, shell);
                touched_shells.remove(&os);

                for s in region_shells(b, del_region)? {
                    shell::region_remove_shell(b, del_region, s)?;
                    shell::region_post_insert_shell(b, surviving, s)?;
                }
                if Some(del_region) == b.infinite_region() {
                    b.set_infinite_region(Some(surviving));
                    region_set_is_void(b, surviving, TRUE)?;
                }

                ignore_soft(brep_notify(
                    b,
                    env,
                    NotifyOperation::MergeInBrep,
                    [
                        arg(EntityRef::Region(surviving)),
                        arg(EntityRef::Region(del_region)),
                        brep_arg(b),
                    ],
                ))?;

                b.remove_region_from_list(del_region)?;
                b.remove_region_record(del_region)?;
            }

            touched_shells.insert(shell);

            for lu in eu1::faceuse_loopuses(b, fu, false, None)? {
                let other_lu =
                    lu1::other_loopuse(b, lu)?.ok_or(null_deref("loop use without mate"))?;
                let l = lu1::loop_(b, lu)?;

                if lu1::is_vertex_loopuse(b, lu)? {
                    let vu = lu1::vertexuse(b, lu)?.ok_or_else(|| broken_link(LU_NO_VU))?;
                    let v = vertexuse::vertex(b, vu)?.ok_or_else(|| broken_link(VU_NO_VERTEX))?;
                    let other_vu =
                        lu1::vertexuse(b, other_lu)?.ok_or_else(|| broken_link(LU_NO_VU))?;
                    let n_vus = vertex::vertexuses(b, v)?.len();
                    vertex_remove_vertexuse(b, v, other_vu)?;
                    vertex_remove_vertexuse(b, v, vu)?;
                    b.remove_vertexuse_record(other_vu)?;
                    if n_vus == 2 {
                        // Defer vertex-shell creation to Phase 3/4: Phase 3 will delete this
                        // isolated shell vertex if it came from a deleted face.
                        b.vertex_mut(v)?.vertexuses.push(vu);
                        b.vertexuse_mut(vu)?.owner = VertexuseOwner::Shell(Some(shell));
                    } else {
                        b.remove_vertexuse_record(vu)?;
                    }
                } else {
                    for eu in lu1::edgeuses(b, lu, None, None)? {
                        let mate = eu1::mate(b, eu)?.ok_or_else(|| broken_link(EU_NO_MATE))?;
                        let e = eu1::edge(b, eu)?.ok_or_else(|| broken_link(EU_NO_EDGE))?;
                        if eu1::face(b, mate)? != eu1::face(b, eu)? {
                            return Err(defect(
                                "an edge use of the face and its mate lie on different faces, though \
                                 an edge use's mate is its edge's use on the face's other side",
                            ));
                        }
                        if edge::is_lamina(b, e)? {
                            for x in [eu, mate] {
                                let r = b.edgeuse_mut(x)?;
                                r.owner = EdgeuseOwner::Shell(Some(shell));
                                r.ccw = None;
                                r.cw = None;
                            }
                            ignore_soft(eu1::set_uv_trim_curve(
                                b,
                                eu,
                                eu1::UvTrimCurveArg::Null,
                                0.0,
                                true,
                                None,
                            ))?;
                            shell_wire_edges.entry(shell).or_default().push(e);
                        } else {
                            edge_remove_edgeuse(b, e, eu)?;
                            edge_remove_edgeuse(b, e, mate)?;
                            let (vu1, v1) = eu_vertex(b, eu)?;
                            vertex_remove_vertexuse(b, v1, vu1)?;
                            let (vu2, v2) = eu_vertex(b, mate)?;
                            vertex_remove_vertexuse(b, v2, vu2)?;
                            crate::topology::edgeuse::p2::destroy(k, b, eu, env)?;
                            crate::topology::edgeuse::p2::destroy(k, b, mate, env)?;
                            b.remove_vertexuse_record(vu1)?;
                            b.remove_vertexuse_record(vu2)?;
                        }
                    }
                }

                if let Some(l) = l {
                    b.face_mut(f)?.loops.retain(|&x| x != l);
                }
                let lfu = lu1::faceuse(b, lu)?.ok_or(null_deref("loop use without face use"))?;
                faceuse_remove_loopuse(b, lfu, lu)?;
                let ofu =
                    lu1::faceuse(b, other_lu)?.ok_or(null_deref("loop use without face use"))?;
                faceuse_remove_loopuse(b, ofu, other_lu)?;
                if let Some(l) = l {
                    b.remove_loop_record(l)?;
                }
                b.remove_loopuse_record(lu)?;
                b.remove_loopuse_record(other_lu)?;
            }

            for x in [fu, other_fu] {
                if let Some(face) = eu1::faceuse_face(b, x)? {
                    face2::set_faceuse(b, face, None)?;
                }
                removed_faceuses.insert(x);
            }
            b.remove_faceuse_record(fu)?;
            b.remove_faceuse_record(other_fu)?;

            let destroy_res = destroy_face_unlisted(b, env, f);
            if b.face(f).is_err() {
                deleted_faces.insert(f);
            }
            destroy_res?;
        }
        Ok(())
    })();

    b.retain_face_list(&deleted_faces);
    for &s in &touched_shells {
        if !merged_into.contains_key(&s) {
            let retain_res = shell::shell_retain_faceuses(b, s, &removed_faceuses);
            if phase1_res.is_ok() {
                retain_res?;
            }
        }
    }
    phase1_res?;

    // ---- Phase 2: delete resulting wire edges (excluding keep_wires) ----
    let mut deleted_edges: Vec<EdgeId> = Vec::new();
    let mut deleted_edge_set: BTreeSet<EdgeId> = BTreeSet::new();
    let mut deleted_wire_endpoints: BTreeMap<ShellId, Vec<(VertexId, VertexId)>> = BTreeMap::new();

    let phase2_res: Result<()> = (|| {
        for e in candidate_edges {
            if keep_wire_set.contains(&e) || !edge::is_wire(b, e)? {
                continue;
            }
            ignore_status(brep_notify(
                b,
                env,
                NotifyOperation::PreEdit,
                [brep_arg(b), None, None],
            ))?;
            {
                let this = (env.key_of)(EntityRef::Edge(e));
                let mut n = NotifyEnv {
                    records: env.records,
                    attributes: env.attributes,
                    context: Some(env.context.as_deref_mut().unwrap_or(&mut k.context)),
                    key_of: env.key_of,
                };
                ignore_status(edge::notify(
                    b,
                    e,
                    &mut n,
                    NotifyOperation::PreEdit,
                    [Some(this), None, None],
                ))?;
            }
            ignore_status(brep_notify(
                b,
                env,
                NotifyOperation::RmFromBrep,
                [arg(EntityRef::Edge(e)), brep_arg(b), None],
            ))?;

            let eu = eu1::primary_edgeuse(b, e)?.ok_or(null_deref("wire edge without edge use"))?;
            let eu_mate = eu1::mate(b, eu)?.ok_or_else(|| broken_link(EU_NO_MATE))?;
            let raw_shell = eu1::shell(b, eu)?.ok_or_else(|| broken_link(FU_NO_SHELL))?;
            let shell = resolve_merged_shell(&merged_into, raw_shell);
            touched_shells.insert(shell);

            edge_remove_edgeuse(b, e, eu)?;
            edge_remove_edgeuse(b, e, eu_mate)?;
            b.edgeuse_mut(eu)?.edge = None;
            b.edgeuse_mut(eu_mate)?.edge = None;

            let (vu1, v1) = eu_vertex(b, eu)?;
            vertex_remove_vertexuse(b, v1, vu1)?;
            let (vu2, v2) = eu_vertex(b, eu_mate)?;
            vertex_remove_vertexuse(b, v2, vu2)?;

            for (v, vu, use_eu) in [(v1, vu1, eu), (v2, vu2, eu_mate)] {
                b.edgeuse_mut(use_eu)?.vertexuse = None;
                if vertex::vertexuses(b, v)?.is_empty() {
                    b.vertex_mut(v)?.vertexuses.push(vu);
                    b.vertexuse_mut(vu)?.owner = VertexuseOwner::Shell(Some(shell));
                } else {
                    b.remove_vertexuse_record(vu)?;
                }
            }

            if b.shell(shell)?.members == ShellMembers::Edgeuse(eu)
                || b.shell(shell)?.members == ShellMembers::Edgeuse(eu_mate)
            {
                set_shell_head(b, shell, ShellMembers::Empty)?;
            }

            let destroy_res = edge::destroy_unlisted(k, b, e, env);
            if b.edge(e).is_err() {
                deleted_edge_set.insert(e);
            }
            destroy_res?;
            for use_eu in [eu, eu_mate] {
                let rec = b.edgeuse_mut(use_eu)?;
                rec.ccw = None;
                rec.cw = None;
            }
            crate::topology::edgeuse::p2::destroy(k, b, eu, env)?;
            crate::topology::edgeuse::p2::destroy(k, b, eu_mate, env)?;

            deleted_wire_endpoints
                .entry(shell)
                .or_default()
                .push((v1, v2));
            deleted_edges.push(e);
        }
        Ok(())
    })();
    b.retain_edge_list(&deleted_edge_set);
    phase2_res?;

    // ---- Phase 3: delete resulting isolated shell vertices ----
    let mut deleted_vertices: Vec<VertexId> = Vec::new();
    let mut deleted_vertex_set: BTreeSet<VertexId> = BTreeSet::new();

    let phase3_res: Result<()> = (|| {
        for v in candidate_vertices {
            if !vertex::is_shell_vertex(b, v)? {
                continue;
            }
            ignore_status(brep_notify(
                b,
                env,
                NotifyOperation::PreEdit,
                [brep_arg(b), None, None],
            ))?;
            {
                let this = (env.key_of)(EntityRef::Vertex(v));
                let key_of = env.key_of;
                ignore_status(vertex::notify(
                    b,
                    v,
                    env.records,
                    env.attributes,
                    Some(env.context.as_deref_mut().unwrap_or(&mut k.context)),
                    NotifyOperation::PreEdit,
                    this,
                    [Some(this), None, None],
                    &|vu| key_of(EntityRef::Vertexuse(vu)),
                ))?;
            }
            ignore_status(brep_notify(
                b,
                env,
                NotifyOperation::RmFromBrep,
                [arg(EntityRef::Vertex(v)), brep_arg(b), None],
            ))?;

            let vertexuses = vertex::vertexuses(b, v)?;
            let Some(&vu) = vertexuses.first() else {
                b.remove_vertex_record_unlisted(v)?;
                deleted_vertices.push(v);
                deleted_vertex_set.insert(v);
                continue;
            };
            let VertexuseOwner::Shell(shell_opt) = b.vertexuse(vu)?.owner else {
                return Err(null_deref("shell vertex use without a shell"));
            };
            let raw_shell = shell_opt.ok_or(null_deref("shell vertex use without a shell"))?;
            let shell = resolve_merged_shell(&merged_into, raw_shell);
            if !merged_into.contains_key(&shell) {
                touched_shells.insert(shell);
                if b.shell(shell)?.members == ShellMembers::Vertexuse(vu) {
                    set_shell_head(b, shell, ShellMembers::Empty)?;
                }
            }

            vertex_remove_vertexuse(b, v, vu)?;
            b.remove_vertex_record_unlisted(v)?;
            deleted_vertex_set.insert(v);
            b.remove_vertexuse_record(vu)?;

            deleted_vertices.push(v);
        }
        Ok(())
    })();
    b.retain_vertex_list(&deleted_vertex_set);
    phase3_res?;

    // ---- Phase 4: reconcile shell connectivity once per touched surviving shell ----
    reconcile_shells_after_batch(
        k,
        b,
        env,
        &touched_shells,
        &merged_into,
        &shell_wire_edges,
        &deleted_edge_set,
        &deleted_wire_endpoints,
    )?;

    Ok((deleted_edges, deleted_vertices))
}

/// Not upstream (#16640): collapses the faces of no area whose loop is two edges between the
/// same two vertices, where two surfaces graze each other within tolerance (an arc that
/// crosses the plane of a coplanar face by a fraction of the tolerance). Such a face is the
/// sliver the classification kept between two edges that coincide to within their
/// tolerance, yet were never made one edge: each of the two edges bounds one other face.
/// The face goes (as [`delete_face`] removes it, without the region nesting a solid that
/// stays closed does not need), the first edge takes over the other edge's two uses, with
/// the larger of the two tolerances, and the other edge is destroyed, so the two faces
/// that met the sliver meet at one edge. A face whose edges do not have that shape, or
/// whose uses do not pair up as the radial list of a solid edge's does, is left as it is.
/// Returns whether a face was collapsed.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a loop, edge use or edge the topology lacks (`NER`); those of
/// the face deletion, the topology reads and the edge destruction.
pub fn collapse_zero_area_two_edge_faces(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
) -> Result<bool> {
    let faces = p1::faces(b, None)?;
    collapse_zero_area_two_edge_faces_among(k, b, env, &faces)
}

/// [`collapse_zero_area_two_edge_faces`] over `faces` only (in their order): a caller that
/// has proved which faces are slivers (`crate::heal::tolerance_defects`) collapses those and
/// leaves every other face as it is. A face of `faces` already gone is skipped.
///
/// # Errors
///
/// As [`collapse_zero_area_two_edge_faces`].
pub fn collapse_zero_area_two_edge_faces_among(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    faces: &[FaceId],
) -> Result<bool> {
    collapse_two_edge_faces_among_inner(k, b, env, faces, true)
}

/// Like [`collapse_zero_area_two_edge_faces_among`], but allows collapsing faces whose
/// edges were already certified coincident in 3D even when small tolerances leave a
/// microscopic nonzero or inverted UV loop area (`require_zero_area == false`).
pub fn collapse_certified_two_edge_faces_among(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    faces: &[FaceId],
) -> Result<bool> {
    collapse_two_edge_faces_among_inner(k, b, env, faces, false)
}

fn collapse_two_edge_faces_among_inner(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    faces: &[FaceId],
    require_zero_area: bool,
) -> Result<bool> {
    let mut collapsed = false;
    for &f in faces {
        if b.face(f).is_err() {
            continue;
        }
        let loops = face2::loops(b, f, false, None)?;
        let [l] = loops[..] else {
            continue;
        };
        let lu = b.loop_(l)?.loopuse.ok_or_else(|| broken_link(LOOP_NO_LU))?;
        let uses = lu1::edgeuses(b, lu, None, None)?;
        let [use1, use2] = uses[..] else {
            continue;
        };
        let (Some(keep), Some(gone)) = (eu1::edge(b, use1)?, eu1::edge(b, use2)?) else {
            continue;
        };
        if keep == gone {
            continue;
        }
        // the edges run between the same two vertices, the same way
        let ends = edge::start_end_vertices(b, keep)?;
        if ends != edge::start_end_vertices(b, gone)? || ends.0 == ends.1 || ends.0.is_none() {
            continue;
        }
        // the loop has no area; a test that could not answer reads as area, except that a
        // cancellation (or an unported status) stops the collapse, never swallowed (#21915)
        let area =
            match crate::topology::face::p3::compute_loop_orientation(k, b, f, l, None, false) {
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                area => area,
            };
        if require_zero_area && !matches!(area, Ok(OrientType::Unknown)) {
            continue;
        }
        if collapse_two_edge_face_edges(k, b, env, f, keep, gone, true)?.is_some() {
            collapsed = true;
        }
    }
    Ok(collapsed)
}

/// Deletes two-edge face `f`, moves the adjacent face's edge uses from `gone` onto `keep`,
/// and destroys `gone`. Returns the moved edge-use pair on success, or `None` when the
/// manifold/radial checks decline the collapse.
pub fn collapse_two_edge_face_edges(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
    keep: EdgeId,
    gone: EdgeId,
    grow_tolerance: bool,
) -> Result<Option<[EdgeuseId; 2]>> {
    // each edge is used by this face and by one other, as a solid edge is
    let (Some(rest_keep), Some(rest_drop)) = (
        other_face_edge_uses(b, keep, f)?,
        other_face_edge_uses(b, gone, f)?,
    ) else {
        return Ok(None);
    };
    // the uses of the other edge, in the order the list keeps its pairs: the use that
    // runs with the list's primary use first, on the opposite side of the face
    let primary = eu1::orientation(b, rest_keep[0])?;
    let drop_pair = if eu1::orientation(b, rest_drop[0])? == primary {
        rest_drop
    } else {
        [rest_drop[1], rest_drop[0]]
    };
    let (Some(r_keep), Some(r_drop)) =
        (eu1::radial(b, rest_keep[0])?, eu1::radial(b, drop_pair[0])?)
    else {
        return Ok(None);
    };
    if eu1::orientation(b, drop_pair[0])? != primary
        || eu1::orientation(b, rest_keep[1])? == primary
        || eu1::orientation(b, drop_pair[1])? == primary
        || eu1::face(b, r_keep)? != Some(f)
        || eu1::face(b, r_drop)? != Some(f)
        || eu1::faceuse(b, r_keep)? == eu1::faceuse(b, r_drop)?
    {
        return Ok(None);
    }
    let Some(other_face) = eu1::face(b, drop_pair[0])? else {
        return Ok(None);
    };

    delete_face_in(
        k,
        b,
        env,
        &mut DeletionMarks::Retained,
        f,
        DeleteFaceOptions {
            delete_edges_vertices: false,
            do_region_nesting: false,
            region_to_keep: None,
        },
        None,
    )?;

    // the other face's uses move to the edge that stays
    for eu in drop_pair {
        b.edgeuse_mut(eu)?.edge = Some(keep);
    }
    let tolerance = if grow_tolerance {
        b.edge(keep)?.tolerance.max(b.edge(gone)?.tolerance)
    } else {
        b.edge(keep)?.tolerance
    };
    {
        let kept = b.edge_mut(keep)?;
        kept.edgeuses = rest_keep.into_iter().chain(drop_pair).collect();
        kept.tolerance = tolerance;
    }
    b.edge_mut(gone)?.edgeuses.clear();
    for l in face2::loops(b, other_face, false, None)? {
        for used in &mut b.loop_mut(l)?.edges {
            if used.edge == gone {
                used.edge = keep;
            }
        }
    }
    edge::destroy(k, b, gone, env)?;
    Ok(Some(drop_pair))
}

/// Moves every vertex use of `del_vertex` onto `survivor`, updates edge vertex caches,
/// notifies `MergeInBrep` and vertex `Destruction`, and deletes `del_vertex`.
/// Requires `del_vertex != survivor` and no remaining edges referencing `del_vertex` without
/// moving their vertex uses (all vertex uses of `del_vertex` move to `survivor`).
pub fn merge_vertex_into(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    survivor: VertexId,
    del_vertex: VertexId,
) -> Result<()> {
    if survivor == del_vertex {
        return Ok(());
    }
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::MergeInBrep,
        [
            arg(EntityRef::Vertex(survivor)),
            arg(EntityRef::Vertex(del_vertex)),
            brep_arg(b),
        ],
    ))?;
    for vu in vertex::vertexuses(b, del_vertex)? {
        vertex_remove_vertexuse(b, del_vertex, vu)?;
        b.vertex_mut(survivor)?.vertexuses.push(vu);
        b.vertexuse_mut(vu)?.vertex = Some(survivor);
    }
    for e in vertex::edges(b, survivor, None)? {
        let verts = &mut b.edge_mut(e)?.vertices;
        for slot in verts.iter_mut() {
            if *slot == del_vertex {
                *slot = survivor;
            }
        }
    }
    let vref = (env.key_of)(EntityRef::Vertex(del_vertex));
    let key_of = env.key_of;
    ignore_soft(vertex::notify(
        b,
        del_vertex,
        &mut *env.records,
        &mut *env.attributes,
        env.context.as_deref_mut(),
        NotifyOperation::Destruction,
        vref,
        [Some(vref), None, None],
        &|vu| key_of(EntityRef::Vertexuse(vu)),
    ))?;
    b.remove_from_vertex_list(del_vertex);
    b.remove_vertex_record(del_vertex)?;
    let _ = k;
    Ok(())
}

/// Folds a consecutive coincident pair `(keep, gone)` out of `face`'s `loop_id`, stitching
/// `other_keep` and `other_gone` onto `keep` and destroying `gone`.
/// Both edges must share the same start/end vertices and each have four uses (two on `face`
/// among `unlink_eus`, two on a distinct adjacent face), with `loop_id` holding at least four
/// edgeuses before the fold. Returns `Ok(false)` cleanly if radial or orientation checks fail.
pub fn fold_two_edge_hairpin(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    face: FaceId,
    loop_id: crate::topology::LoopId,
    unlink_eus: [EdgeuseId; 4],
    keep: EdgeId,
    gone: EdgeId,
) -> Result<bool> {
    if keep == gone {
        return Ok(false);
    }
    let ends = edge::start_end_vertices(b, keep)?;
    if ends != edge::start_end_vertices(b, gone)? || ends.0 == ends.1 || ends.0.is_none() {
        return Ok(false);
    }
    let (Some(rest_keep), Some(rest_drop)) = (
        other_face_edge_uses(b, keep, face)?,
        other_face_edge_uses(b, gone, face)?,
    ) else {
        return Ok(false);
    };
    let primary = eu1::orientation(b, rest_keep[0])?;
    let drop_pair = if eu1::orientation(b, rest_drop[0])? == primary {
        rest_drop
    } else {
        [rest_drop[1], rest_drop[0]]
    };
    let (Some(r_keep), Some(r_drop)) =
        (eu1::radial(b, rest_keep[0])?, eu1::radial(b, drop_pair[0])?)
    else {
        return Ok(false);
    };
    if eu1::orientation(b, drop_pair[0])? != primary
        || eu1::orientation(b, rest_keep[1])? == primary
        || eu1::orientation(b, drop_pair[1])? == primary
        || eu1::face(b, r_keep)? != Some(face)
        || eu1::face(b, r_drop)? != Some(face)
        || eu1::faceuse(b, r_keep)? == eu1::faceuse(b, r_drop)?
    {
        return Ok(false);
    }
    let Some(other_face) = eu1::face(b, drop_pair[0])? else {
        return Ok(false);
    };
    if other_face == face || eu1::face(b, rest_keep[0])? == Some(other_face) {
        return Ok(false);
    }
    let (lu0, Some(lu1)) = lu1::loop_loopuses(b, loop_id)? else {
        return Ok(false);
    };
    let (mut c0, mut c1) = (0_usize, 0_usize);
    for &eu in &unlink_eus {
        if eu1::face(b, eu)? != Some(face) {
            return Ok(false);
        }
        let Some(e) = eu1::edge(b, eu)? else {
            return Ok(false);
        };
        if e != keep && e != gone {
            return Ok(false);
        }
        let lu = eu1::loopuse(b, eu)?;
        if lu == Some(lu0) {
            c0 += 1;
        } else if lu == Some(lu1) {
            c1 += 1;
        } else {
            return Ok(false);
        }
    }
    if c0 != 2
        || c1 != 2
        || lu1::edgeuses(b, lu0, None, None)?.len() < 4
        || lu1::edgeuses(b, lu1, None, None)?.len() < 4
    {
        return Ok(false);
    }

    ignore_soft(face_notify(
        b,
        face,
        env,
        NotifyOperation::PreEdit,
        [arg(EntityRef::Face(face)), brep_arg(b), None],
    ))?;

    for &eu in &unlink_eus {
        b.edgeuse_mut(eu)?.uv_trim_curve = None;
        let eu_cw = eu1::cw_edgeuse(b, eu)?.ok_or(null_deref("edge use without CW"))?;
        let eu_ccw = eu1::ccw_edgeuse(b, eu)?.ok_or(null_deref("edge use without CCW"))?;
        let lu = eu1::loopuse(b, eu)?.ok_or(null_deref("edge use without loop use"))?;
        if b.loopuse(lu)?.start == LoopuseStart::Edgeuse(Some(eu)) {
            b.loopuse_mut(lu)?.start = LoopuseStart::Edgeuse(Some(eu_cw));
        }
        b.edgeuse_mut(eu_cw)?.ccw = Some(eu_ccw);
        b.edgeuse_mut(eu_ccw)?.cw = Some(eu_cw);

        let vu = eu1::vertexuse(b, eu)?.ok_or(null_deref("edge use without vertex use"))?;
        let v = vertexuse::vertex(b, vu)?.ok_or(null_deref("vertex use without vertex"))?;
        let e = eu1::edge(b, eu)?.ok_or(null_deref("edge use without edge"))?;
        edge_remove_edgeuse(b, e, eu)?;
        vertex_remove_vertexuse(b, v, vu)?;
        {
            let rec = b.edgeuse_mut(eu)?;
            rec.ccw = None;
            rec.cw = None;
        }
        crate::topology::edgeuse::p2::destroy(k, b, eu, env)?;
        b.remove_vertexuse_record(vu)?;
    }

    let mut remaining_edges = Vec::new();
    for eu in lu1::edgeuses(b, lu0, None, None)? {
        let rec = b.edgeuse(eu)?;
        remaining_edges.push(crate::topology::LoopEdge {
            edge: rec.edge.ok_or(null_deref("loop edgeuse without edge"))?,
            forward: rec.orientation == OrientType::Same,
        });
    }
    b.loop_mut(loop_id)?.edges = remaining_edges;

    for eu in drop_pair {
        b.edgeuse_mut(eu)?.edge = Some(keep);
    }
    let tolerance = b.edge(keep)?.tolerance.max(b.edge(gone)?.tolerance);
    {
        let kept = b.edge_mut(keep)?;
        kept.edgeuses = rest_keep.into_iter().chain(drop_pair).collect();
        kept.tolerance = tolerance;
    }
    b.edge_mut(gone)?.edgeuses.clear();
    for l in face2::loops(b, other_face, false, None)? {
        for used in &mut b.loop_mut(l)?.edges {
            if used.edge == gone {
                used.edge = keep;
            }
        }
    }
    edge::destroy(k, b, gone, env)?;
    Ok(true)
}

/// Binds `curve` (owned by nobody, or copied) to the new edge `e` (`SetCurve(.., FALSE)`
/// then `SetOwner(edge)`).
pub fn bind_wire_curve(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    curve: Curve,
) -> Result<()> {
    let mut new_curve = if curve
        .owner()
        .is_some_and(|o| o.type_code == edge_type_code())
    {
        // (a copy: another object, of an identity of its own)
        wire_curve(&curve)
    } else {
        // upstream binds the caller's curve object itself: it is moved in, with its
        // identity, and no second binding can reuse it
        curve
    };
    let _ = new_curve.set_owner(None, None);
    let new_ref = curve_identity(
        issuer(&mut k.context, env.context.as_deref_mut()),
        &mut new_curve,
    )?;
    edge::set_curve(
        b,
        e,
        Some(new_curve),
        SetCurveOptions {
            delete_old_curve: false,
            ..SetCurveOptions::default()
        },
        env,
        [Some(new_ref), None],
    )?;
    // connect Curve to Edge
    let edge_ref = (env.key_of)(EntityRef::Edge(e));
    if let Some(c) = b.edge_mut(e)?.curve.as_mut() {
        let _ = c.set_owner(Some(edge_ref), None);
    }
    b.set_geometry_owner_key(EntityRef::Edge(e), Some(edge_ref));
    Ok(())
}

/// `MakeWireEdge`: a new wire edge in `region` (the infinite region for `None`) from
/// `start` to `end` along `curve` over `interval` (`OrientType::Same`: the curve runs
/// from `start` to `end`), with the B-rep tolerance; a vertex further than a quarter
/// of the tolerance from its curve end refreshes its tolerance. Reported as
/// `SM_NO_ADD_TO_BREP`.
///
/// # Errors
///
/// Those of [`p2::make_edge_topology`], of the curve evaluation and of the tolerance
/// refresh; `InvalidInput` for a caller key in the kernel's reserved range or an
/// exhausted identity domain.
#[allow(clippy::too_many_arguments)]
pub fn make_wire_edge(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    region: Option<RegionId>,
    start: VertexId,
    end: VertexId,
    curve: Curve,
    interval: &Extent1d,
    orientation: OrientType,
) -> Result<EdgeId> {
    with_caller_identities(k, b, env, None, |k, b, env| {
        make_wire_edge_in(k, b, env, region, start, end, curve, interval, orientation)
    })
}

/// [`make_wire_edge`] once the identities are checked and seeded ([`with_caller_identities`]).
#[allow(clippy::too_many_arguments)]
fn make_wire_edge_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    region: Option<RegionId>,
    start: VertexId,
    end: VertexId,
    curve: Curve,
    interval: &Extent1d,
    orientation: OrientType,
) -> Result<EdgeId> {
    // Check for region default.
    let region = region_or_infinite(b, region);

    // make new edge connected to vertices and region
    let e = p2::make_edge_topology(k, b, region, start, end, env)?;

    // Set edge parameters
    let t = b.tolerance();
    edge::set_tolerance(b, e, t, true, true)?;
    edge::set_interval(b, e, interval)?;
    edge::set_orientation(b, e, orientation)?;

    // bind the curve (or a copy of it) to the new edge
    bind_wire_curve(k, b, env, e, curve)?;

    // set vertex tolerances to include edge end points (pCurve: the bound curve, the
    // caller's object moved in, or its identical copy)
    let bound = b
        .edge(e)?
        .curve
        .as_ref()
        .ok_or(null_deref("wire edge without curve"))?;
    let (p_start, p_end) = (
        bound.evaluate_point(k, interval.min())?,
        bound.evaluate_point(k, interval.max())?,
    );
    let mut tol_sq = b.tolerance();
    tol_sq = (tol_sq / 4.0) * (tol_sq / 4.0);
    if p_start.distance_squared(vertex::point(b, start)?) > tol_sq {
        vertex::refresh_tolerance(b, start, false)?;
    }
    if p_end.distance_squared(vertex::point(b, end)?) > tol_sq {
        vertex::refresh_tolerance(b, end, false)?;
    }

    // Notify of construction of new edge
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::AddToBrep,
        [arg(EntityRef::Edge(e)), brep_arg(b), None],
    ))?;
    Ok(e)
}

/// `MakeWireEdgeVertex`: a new wire edge in `region` (the infinite region for `None`)
/// from `start` to a new vertex at `end_point` along `curve` over `interval`, both with
/// the B-rep tolerance; both vertices refresh their tolerances. Reported as
/// `SM_NO_ADD_TO_BREP` (vertex, then edge). Returns `(edge, vertex)`.
///
/// # Errors
///
/// Those of [`p2::make_edge_vertex_topology`] and of the tolerance refresh;
/// `InvalidInput` for a caller key in the kernel's reserved range or an exhausted
/// identity domain.
#[allow(clippy::too_many_arguments)]
pub fn make_wire_edge_vertex(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    region: Option<RegionId>,
    start: VertexId,
    curve: Curve,
    interval: &Extent1d,
    orientation: OrientType,
    end_point: Point3,
) -> Result<(EdgeId, VertexId)> {
    with_caller_identities(k, b, env, None, |k, b, env| {
        make_wire_edge_vertex_in(
            k,
            b,
            env,
            region,
            start,
            curve,
            interval,
            orientation,
            end_point,
        )
    })
}

/// [`make_wire_edge_vertex`] once the identities are checked and seeded ([`with_caller_identities`]).
#[allow(clippy::too_many_arguments)]
fn make_wire_edge_vertex_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    region: Option<RegionId>,
    start: VertexId,
    curve: Curve,
    interval: &Extent1d,
    orientation: OrientType,
    end_point: Point3,
) -> Result<(EdgeId, VertexId)> {
    // Check for region default.
    let region = region_or_infinite(b, region);

    let (e, v) = p2::make_edge_vertex_topology(b, region, start)?;
    let vref = (env.key_of)(EntityRef::Vertex(v));
    let uref = |vu: VertexuseId| (env.key_of)(EntityRef::Vertexuse(vu));
    vertex::set_point(
        b,
        v,
        end_point,
        &mut *env.records,
        &mut *env.attributes,
        env.context.as_deref_mut(),
        vref,
        &uref,
    )?;

    // Set edge and vertex tolerance vector
    let t = b.tolerance();
    edge::set_tolerance(b, e, t, true, true)?;
    vertex::set_tolerance(b, v, t, true, true)?;

    // Set up interval and orientation
    edge::set_interval(b, e, interval)?;
    edge::set_orientation(b, e, orientation)?;

    // bind the curve (or a copy of it) to the new edge
    bind_wire_curve(k, b, env, e, curve)?;

    vertex::refresh_tolerance(b, start, false)?;
    vertex::refresh_tolerance(b, v, false)?;

    // Notify of construction of new edge and vertex
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::AddToBrep,
        [arg(EntityRef::Vertex(v)), brep_arg(b), None],
    ))?;
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::AddToBrep,
        [arg(EntityRef::Edge(e)), brep_arg(b), None],
    ))?;
    Ok((e, v))
}

// ---- SqueezeEdge --------------------------------------------------------------------------------

/// `SqueezeEdge`: squeezes the [vertex-edge-vertex] of edge `e` into the vertex
/// `survivor`: the edge's uses and their vertex uses are removed (loops of just this
/// edge become vertex loops, neighbours skip it, its UV trim curves go), the other
/// vertex's uses move to `survivor`, and the edge and other vertex are deleted. The
/// edge must not be closed.
///
/// # Errors
///
/// `SM_ERR` when `survivor` is not a vertex of `e`, `e` is closed, or a wire edge's
/// other vertex has fewer than two edges (or that edge fewer than two uses);
/// those of `SmFace::Notify` ([`crate::topology::face::p3::notify`]) for an edge in a
/// face; `InvalidInput` for a corrupt shell list, a caller key in the kernel's reserved
/// range or an exhausted identity domain.
pub fn squeeze_edge(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    survivor: VertexId,
) -> Result<()> {
    with_caller_identities(k, b, env, None, |k, b, env| {
        squeeze_edge_in(k, b, env, e, survivor)
    })
}

/// [`squeeze_edge`] once the identities are checked and seeded ([`with_caller_identities`]).
#[allow(clippy::too_many_lines)]
fn squeeze_edge_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    survivor: VertexId,
) -> Result<()> {
    // get edge vertices
    let v1 = edge::vertex(b, e)?;
    let v2 = edge::other_vertex(b, e, v1)?;

    // check intput - pSurvivingVertex must be one of the edge's vertices
    if v1 != Some(survivor) && v2 != Some(survivor) {
        return Err(SolidError::topology(OP, TopologyFailure::VertexNotOnEdge));
    }

    // check input - edge cannot be a closed loop
    if v1 == v2 {
        return Err(SolidError::topology(OP, TopologyFailure::ClosedEdge));
    }

    // notify Brep and edge they are about to be modified
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::PreEdit,
        [brep_arg(b), None, None],
    ))?;
    let eref = (env.key_of)(EntityRef::Edge(e));
    let bref = p2::brep_ref(b);
    ignore_soft(edge::notify(
        b,
        e,
        env,
        NotifyOperation::PreEdit,
        [Some(eref), Some(bref), None],
    ))?;
    let cref = edge_curve_ref(k, b, env, e)?;
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::RmFromBrep,
        [
            arg(EntityRef::Edge(e)),
            brep_arg(b),
            cref.map(NotifyArg::Object),
        ],
    ))?;

    // locals - vertex to delete, edge->edgeuses
    let del_vertex =
        edge::other_vertex(b, e, Some(survivor))?.ok_or(null_deref("edge without other vertex"))?;
    let edgeuses = edge::edgeuses(b, e, None, None)?;

    // Special case if pEdgeToSqueeze is a wire.
    if vertexuse::edge_is_wire(b, e)? {
        for &eu in &edgeuses {
            let Some(shell) = eu1::shell(b, eu)? else {
                continue;
            };
            // SM_CAST_PTR(SmEdgeuse, pShell->GetList()) == pEU
            if b.shell(shell)?.members != ShellMembers::Edgeuse(eu) {
                continue;
            }
            // We have to change the Shell's pointer to an edge use on the edge on the
            // other side of the vertex that's being deleted.
            let edges = vertex::edges(b, del_vertex, None)?;
            let [e0, e1, ..] = edges[..] else {
                return Err(SolidError::topology(OP, TopologyFailure::WireEndSqueezed));
            };
            let surviving_edge = if e0 == e { e1 } else { e0 };
            let surviving_eus = edge::edgeuses(b, surviving_edge, None, None)?;
            let [s0, s1, ..] = surviving_eus[..] else {
                return Err(defect(
                    "an edge at the vertex has fewer than two edge uses, though the kernel \
                     makes every edge with its two mated edge uses",
                ));
            };
            let surviving_eu = if eu1::orientation(b, eu)? == eu1::orientation(b, s0)? {
                s0
            } else {
                s1
            };
            set_shell_head(b, shell, ShellMembers::Edgeuse(surviving_eu))?;
        }
    } else {
        // Not a wire edge: so it's in a Loop, on a Face.
        let mut lock = MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
        let res = squeeze_loops(b, env, &edgeuses, e, survivor);
        lock.release(core::slice::from_mut(&mut k.context))?;
        res?;
    }

    // Remove and destroy all squeezeEdge->edgeuses and corresponding vertexuses.
    for &eu in &edgeuses {
        // (dereferenced unchecked upstream)
        let vu = eu1::vertexuse(b, eu)?.ok_or(null_deref("edge use without vertex use"))?;
        let v = vertexuse::vertex(b, vu)?.ok_or(null_deref("vertex use without vertex"))?;
        edge_remove_edgeuse(b, e, eu)?;
        vertex_remove_vertexuse(b, v, vu)?;
        // delete pEU; delete pVU
        b.remove_edgeuse_record(eu)?;
        b.remove_vertexuse_record(vu)?;
    }

    // inform public two vertices are being merged into one
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::MergeInBrep,
        [
            arg(EntityRef::Vertex(survivor)),
            arg(EntityRef::Vertex(del_vertex)),
            brep_arg(b),
        ],
    ))?;

    // Move all deleteVertex->vertexuses to survivingVertex.
    for vu in vertex::vertexuses(b, del_vertex)? {
        vertex_remove_vertexuse(b, del_vertex, vu)?;
        b.vertex_mut(survivor)?.vertexuses.push(vu);
        let v_rec = b.vertexuse_mut(vu)?;
        v_rec.vertex = Some(survivor);
        v_rec.vertex_face_gap.reset();
        v_rec.vertex_edge_gap.reset();
    }

    // Delete squeezeEdge and deleteVertex now that they are removed from the topology
    // graph.
    let vref = (env.key_of)(EntityRef::Vertex(del_vertex));
    let key_of = env.key_of;
    ignore_soft(vertex::notify(
        b,
        del_vertex,
        &mut *env.records,
        &mut *env.attributes,
        env.context.as_deref_mut(),
        NotifyOperation::Destruction,
        vref,
        [Some(vref), None, None],
        &|vu| key_of(EntityRef::Vertexuse(vu)),
    ))?;
    b.remove_from_vertex_list(del_vertex);
    ignore_soft(edge::notify(
        b,
        e,
        env,
        NotifyOperation::Destruction,
        [Some(eref), None, None],
    ))?;
    let expected = p1::default_edge_owner(b, e);
    let owned = b
        .edge(e)?
        .curve
        .as_ref()
        .is_some_and(|c| c.owner().is_some_and(|o| o == expected || o == eref));
    if owned {
        b.edge_mut(e)?.curve = None;
        b.set_geometry_owner_key(EntityRef::Edge(e), None);
    }
    // delete pDelVertex; delete pEdgeToSqueeze (the vertex's record goes last, after
    // the edge's destruction notification that still names it)
    b.remove_edge_record(e)?;
    b.remove_vertex_record(del_vertex)?;
    Ok(())
}

/// `TurnToNURBS`: makes every face surface and edge curve of the B-rep a plain
/// B-spline: a B-spline kind (`SmPlane`, `SmSurfOfRevolution`, `SmSphere`, `SmCone`, `SmTorus`) gets its B-spline
/// copy (`ReplaceSurface`, which rebuilds the UV trim curves); an `SmOffsetSurface` of a
/// B-spline kind is approximated (`ApproximateOffsetSurface` at ten times the B-rep
/// tolerance, chord length; a failed approximation skips the face), extended by 2% of
/// its box diagonal (`CreateExtendedSurface`, G1) and replaces the face's surface; a
/// curve of another type is copied (B-spline kinds), lifted (`SmCrvOnSurf`) or
/// approximated. Surfaces of other kinds are kept.
///
/// # Errors
///
/// those of [`p2::replace_surface`] (its `SmFace::Notify` and `CreateUVTrimCurves`,
/// `topology::face::p3`) for any face with an analytic surface; those of the curve lift / approximation;
/// `SM_ERR_NULL_POINTER` when a curve could not be made a B-spline or an offset's base
/// is not a B-spline kind (`NER`); those of the offset's bounding box and extension;
/// `InvalidInput` for a caller key in the kernel's reserved range or an exhausted
/// identity domain.
pub fn turn_to_nurbs(k: &mut Kernel, b: &mut Brep, env: &mut NotifyEnv<'_>) -> Result<()> {
    with_caller_identities(k, b, env, None, |k, b, env| {
        turn_to_nurbs_in(
            k,
            b,
            env,
            &|f| arena_identity(CacheObject::Face(f)),
            &|e| arena_identity(CacheObject::Edge(e)),
            &|e| arena_identity(CacheObject::Edge(e)),
        )
    })
}

/// The same conversion with the actual geometry owners of a caller-key edit.
/// The arena entrypoint retains its legacy owner convention; native construction
/// and production stores supply the identities held by their geometry objects.
pub(crate) fn turn_to_nurbs_with_geometry_owners(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    geometry_owner: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<()> {
    let key_of = env.key_of;
    with_caller_identities(k, b, env, None, |k, b, env| {
        turn_to_nurbs_in(
            k,
            b,
            env,
            &|f| geometry_owner(EntityRef::Face(f)),
            &|e| geometry_owner(EntityRef::Edge(e)),
            &|e| key_of(EntityRef::Edge(e)),
        )
    })
}

/// [`turn_to_nurbs`] once the identities are checked and seeded ([`with_caller_identities`]).
fn turn_to_nurbs_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    face_owner: &dyn Fn(FaceId) -> ObjectRef,
    edge_owner: &dyn Fn(EdgeId) -> ObjectRef,
    new_edge_owner: &dyn Fn(EdgeId) -> ObjectRef,
) -> Result<()> {
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::PreEdit,
        [brep_arg(b), None, None],
    ))?;

    // for every Brep->Surface (GetSurfaces, then the surface's face)
    let faces = p1::surface_owners(b, None, face_owner)?;
    for f in faces {
        let surface = b
            .face(f)?
            .surface
            .as_ref()
            .ok_or(null_deref("face without surface"))?;
        let Some(_) = as_bspline_surface(surface) else {
            // (only an offset surface has the offset surface's type code)
            let SurfaceKind::OffsetSurface(offset) = surface.kind() else {
                continue;
            };

            // it is an offset surface (ApproximateOffsetSurface's
            // GetOrCreateGwNurbPointer makes a missing NURB; NER there without one)
            let base = with_nurb(k, offset.base_surface())?.ok_or_else(|| {
                SolidError::topology(
                    OP,
                    TopologyFailure::SurfaceWithoutNurbs {
                        entity: Some(EntityRef::Face(f)),
                    },
                )
            })?;

            // offset tolerance should be quite large compared to brep tol
            let approx_tol_3d = b.tolerance() * 10.0;

            // convert (approximate) offset surface to NURB (1 = chord length)
            let new_bss = match base.approximate_offset_surface(
                offset.offset_distance(),
                approx_tol_3d,
                OffsetParamType::ChordLength,
            ) {
                Ok(x) => x,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // SE(SM_ERR_INVALID_INPUT); continue
                Err(_) => continue,
            };

            // delete current UV trimming curves (status not checked upstream)
            ignore_soft(trimming_tools::clear_uv_trim_curves(b, f))?;

            // first extend the new surface in all directions by a small amount
            let new_surface = Surface::from(new_bss);
            let domain = new_surface.natural_uv_domain_with_nurb(k)?;
            // (status not checked upstream; fork 60a8a51 passes it on: `SER`)
            let srf_bbox = new_surface
                .calculate_bounding_box(k, &domain, [true, false, false], true)?
                .normal_box
                .unwrap_or_else(Extent3d::new);
            let mut size = srf_bbox.size().length();
            if size >= 1.0e15 || size <= 0.0 {
                size = 1.0;
            }
            let extend_distance = 0.02 * size;
            let ext = new_surface
                .extended_sides(
                    k,
                    &crate::surface::side::BoxSide::ALL,
                    crate::surface::extend::Continuity::Tangent,
                    extend_distance,
                )?
                .surface;
            let face_ref = (env.key_of)(EntityRef::Face(f));
            p2::replace_surface(k, b, env, f, ext, face_ref, OldSurface::Delete, true)?;
            continue;
        };
        if surface.type_code() == BSplineSurface::TYPE {
            continue;
        }
        // new SmBSplineSurface(*pBSS): the copy constructor's GetOrCreateGwNurbPointer
        // makes a missing NURB first
        let new_bss = Surface::from(
            with_nurb(k, surface)?
                .ok_or_else(|| {
                    broken_link(
                        "the surface gave no NURBS form, though `with_nurb` gives one for \
                         every kind `as_bspline_surface` found a B-spline in",
                    )
                })?
                .into_owned(),
        );
        let face_ref = (env.key_of)(EntityRef::Face(f));
        p2::replace_surface(k, b, env, f, new_bss, face_ref, OldSurface::Delete, true)?;
    }

    // for every Brep->Curve
    let edges = p1::curve_owners(b, None, edge_owner)?;
    for e in edges {
        let curve = b.edge(e)?.curve.as_ref().ok_or_else(|| {
            broken_link("the edge has no curve, though `curve_owners` listed it for its curve")
        })?;
        if curve.type_code() == BSplineCurve::TYPE {
            // SetCurve(pCurve, FALSE) with the edge's own curve: nothing happens
            continue;
        }
        let edge_tol = b.edge(e)?.tolerance;
        let approx_tol = 0.5 * edge_tol;
        let mut bsc: Option<Curve> = None;

        // Copy pCurve if it's a kind of SmBSplineCurve. The copy constructor's
        // GetOrCreateGwNurbPointer makes a missing NURB first: a line or conic whose
        // NURB was never built would otherwise give a B-spline without one, which the
        // scaling transform then refuses (status 1001).
        if let Some(base) = crate::curve::from_parameters::b_spline_part(k, curve)? {
            bsc = Some(Curve::from(base.into_owned()));
        }

        // LiftCurve is pCurve is an SmCrvOnSurf (status ignored)
        if let CurveKind::CrvOnSurf(cos) = curve.kind() {
            // (`*SM_CAST_PTR(SmBSplineCurve, GetUVCurve())`: dereferenced unchecked)
            if curve_bspline_base(cos.uv_curve()).is_none() {
                return Err(null_deref("curve on surface without a B-spline UV curve"));
            }
            // (`pCrvOnSurf->GetBaseSurface()`: the curve's own surface, not a copy)
            let base = cos.surface();
            let ivl = b.edge(e)?.interval;
            match base.lift_curve(
                k,
                &base.natural_uv_domain_with_nurb(k)?,
                cos.uv_curve(),
                &ivl,
                approx_tol,
                false,
            ) {
                Ok(l) => bsc = Some(l.curve),
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Err(_) => {}
            }
        }

        // Approximate pCurve if we don't have a SmBSplineCurve yet; we must have one after
        let bsc = if let Some(bsc) = bsc {
            bsc
        } else {
            // (upstream ignores the knots' status; their failure is kept as the cause)
            let mut knots_failure = None;
            let (knots, _) = match curve.knots(k, None) {
                Ok(x) => x,
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Err(err) => {
                    knots_failure = Some(err);
                    (Vec::new(), Vec::new())
                }
            };
            let opts = crate::curve::curve::p1::ApproximateCurveOptions::default();
            match curve.approximate_curve(k, &knots, approx_tol, &opts) {
                Ok(a) => a.curve,
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Err(err) => {
                    return Err(Failure::new(OP, TopologyFailure::CurveNotApproximated)
                        .caused_by(knots_failure.unwrap_or(err))
                        .into_error())
                }
            }
        };

        // Update the edge: drop the old curve (TRUE = delete preExisting Curve)
        // (the new curve exists while the old one does: distinct identities)
        let old_ref = edge_curve_ref(k, b, env, e)?.ok_or_else(|| {
            broken_link(
                "the edge's curve has no identity, though the edge has a curve and every curve \
                 is given one",
            )
        })?;
        let mut bsc = bsc;
        let r = curve_identity(issuer(&mut k.context, env.context.as_deref_mut()), &mut bsc)?;
        edge::set_curve(
            b,
            e,
            None,
            SetCurveOptions {
                delete_old_curve: true,
                ..SetCurveOptions::default()
            },
            env,
            [None, Some(old_ref)],
        )?;
        let mut new_curve = bsc;
        let _ = new_curve.set_owner(None, None);
        edge::set_curve(
            b,
            e,
            Some(new_curve),
            SetCurveOptions::default(),
            env,
            [Some(r), None],
        )?;
        let edge_ref = new_edge_owner(e);
        if let Some(c) = b.edge_mut(e)?.curve.as_mut() {
            let _ = c.set_owner(Some(edge_ref), None);
        }
        b.set_geometry_owner_key(EntityRef::Edge(e), Some(edge_ref));
    }
    Ok(())
}
