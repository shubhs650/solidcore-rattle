// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::heal_data::p3` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::error::heal::HealFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{ignored as ignore_soft, EntityRef, Failure, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::heal::face_props::{HealerOpType, LoopObject};
use crate::kernel::Kernel;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p4;
use crate::topology::topology::TrackTopologyChanges;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

use super::p2::{EdgeProps, FacePropsEntry, FacePropsId, HealData, PropsStore, VertexProps};

use crate::curve::curve::Curve;
use crate::geom::object::ObjectRef;
use crate::heal::face_props::{FaceProps, PropStage, TriedLinkType};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::ClassGeometry;
use crate::math::{Point3, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edge::NotifyEnv;
use crate::topology::face::p1::{self as fp1, SeamProblem};
use crate::topology::vertex;

pub const OP: &str = "heal::heal_data::p3";

/// A defect ([`HealFailure::Defect`]) with the status `SM_ERR` of the `SE(SM_ERR)` it
/// replaces.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    Failure::new(OP, HealFailure::Defect { why }).into_error()
}
/// Maximum number of nested `UpdateTargetLists` catch-up passes.
pub const MAX_TARGET_UPDATE_DEPTH: u64 = 32;

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `SmTemporaryChangeValue<SmBoolean>(pBrep->m_bEditingEnabled, TRUE)`.
pub fn with_editing_enabled<T>(b: &mut Brep, op: impl FnOnce(&mut Brep) -> Result<T>) -> Result<T> {
    let saved = b.editing_enabled();
    b.set_editing_enabled(true);
    let r = op(b);
    b.set_editing_enabled(saved);
    r
}

/// Per-operation topology notifications, in the same order as the native tracker.
#[derive(Default)]
pub struct Changes {
    pub removed: Vec<EntityRef>,
    pub added: Vec<Option<EntityRef>>,
}

impl Changes {
    pub fn append(&mut self, other: Self) {
        // Native notification lists use AddUnique; a later removal also
        // cancels an earlier add. A survivor re-added by a merge goes last.
        for e in other.removed {
            if !self.removed.contains(&e) {
                self.removed.push(e);
            }
            self.added.retain(|x| *x != Some(e));
        }
        for e in other.added {
            if !self.added.contains(&e) {
                self.added.push(e);
            }
        }
    }
}

// The context callback, not a mutation's nominal inputs/outputs, owns these lists
// (`SmTrackTopologyChanges`, then `UpdateTargetLists(GetRmList(), GetAddList(), ..)`).
// The edits run without a notification environment, so part 5 names `b`'s objects by
// their kernel identities (its plain entry points' `plain_edit`:
// `topology::brep::p3::topology_ref` with `b`'s serial in the kernel context's domain),
// which `topology::brep::p3::topology_entity` inverts with that serial. A key it did not
// issue is an error, never a guessed identity.
pub fn capture_changes<T>(
    k: &mut Kernel,
    b: &mut Brep,
    edit: impl FnOnce(&mut Kernel, &mut Brep) -> Result<T>,
) -> Result<(T, Changes)> {
    use crate::geom::context::NotifyCallback;
    use crate::topology::topology::TopologyChangeCallback;
    if k.context.sys_notify_callback().is_some() {
        // Native StartTracking preserves a preexisting callback, leaving this
        // tracker's own arrays empty. StopTracking preserves that callback too.
        // These are the actual empty native arrays, not guessed edit identities.
        let value = edit(k, b)?;
        return Ok((value, Changes::default()));
    }
    k.context
        .set_sys_notify_callback(Some(Box::new(TopologyChangeCallback::new(1))));
    let result = edit(k, b);
    let captured = k
        .context
        .sys_notify_callback()
        .and_then(NotifyCallback::as_any)
        .and_then(|a| a.downcast_ref::<TopologyChangeCallback>())
        .filter(|callback| callback.tracker() == 1)
        .map(|callback| (callback.lists(), callback.failure()));
    if captured.is_some() {
        k.context.set_sys_notify_callback(None);
    }
    let value = result?;
    let (mut lists, failure) =
        captured.ok_or_else(|| invalid("edit replaced its topology tracker"))?;
    if let Some(error) = failure {
        return Err(error);
    }
    let serial = b.notify_serial();
    // StopTracking: the connected edges and faces of the added vertices and edges
    // (`SmTopologyChangeCallback::RecordDependencies`), once the edit is complete.
    // Without a serial no object of `b` has a kernel identity to record.
    if let Some(serial) = serial {
        lists.record_dependencies(
            b,
            &|key| crate::topology::brep::p3::topology_entity(serial, key),
            &|e| crate::topology::brep::p3::topology_ref(serial, e).key,
        )?;
    }
    let decode = |key| {
        serial
            .and_then(|s| crate::topology::brep::p3::topology_entity(s, key))
            .ok_or_else(|| invalid("tracked object without a kernel identity of this B-rep"))
    };
    let removed = lists
        .rm_list
        .iter()
        .map(|&key| decode(key))
        .collect::<Result<Vec<_>>>()?;
    let added = lists
        .add_list
        .iter()
        .map(|&key| decode(key).map(Some))
        .collect::<Result<Vec<_>>>()?;
    Ok((value, Changes { removed, added }))
}

/// Tracker key of the edit trackers (one at a time).
const EDIT_TRACKER: u64 = 0x4845_414c; // "HEAL"

/// Runs the B-rep edit `edit` under a topology tracker, as the healer's loops do
/// (`SmTrackTopologyChanges sTopologyChanges(m_pBrep, TRUE)`, SmHealData.cpp:3341 and
/// the later loops), and returns its result with what the tracker recorded
/// (`SmTopologyChangeCallback::Execute`, `topology::topology`): the removed and the
/// added faces, edges and vertices. The edit also borrows the kernel (mark locks),
/// so the kernel context's notify callbacks are lent to a context of their own for
/// the edit's notifications and given back afterwards
/// (`topology::brep::p3::with_lent_context`); a callback already installed there (an
/// outer tracker) keeps the edit's notifications, and the tracker then records
/// nothing, as upstream. The healer keeps no notification identities of its own, so
/// `b`'s objects are named by their kernel identities
/// (`topology::brep::p3::kernel_named_edit`), and the tracker's lists are decoded with
/// `b`'s serial. Notification records and attributes are scratch: nothing in the
/// healer reads them. A failed edit still reports what was tracked before it failed
/// (callers that ignore its status keep those changes). Not nestable: a tracked edit
/// (or a `topology::brep::p3::with_kernel_callbacks`) inside `edit` is refused, before
/// anything changes.
pub fn tracked_edit<R>(
    k: &mut Kernel,
    b: &mut Brep,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>) -> Result<R>,
) -> (Result<R>, Changes) {
    use crate::topology::brep::p3 as brep_p3;
    let lent = brep_p3::with_lent_context(k, |k, ctx| {
        // (the tracker reads its B-rep only to tell it from null)
        let mut tracker = TrackTopologyChanges::new(
            Some(crate::topology::BrepId::from_index(0)),
            EDIT_TRACKER,
            true,
            Some(&mut *ctx),
        );
        let r = brep_p3::kernel_named_edit(k, ctx, b, edit);
        let serial = b.notify_serial();
        // StopTracking, with its dependency recording (`RecordDependencies`); without a
        // serial no object of `b` has a kernel identity to record
        let stopped = match serial {
            Some(serial) => tracker.stop_tracking_with_brep(
                Some(&mut *ctx),
                b,
                &|key| brep_p3::topology_entity(serial, key),
                &|e| brep_p3::topology_ref(serial, e).key,
            ),
            None => Ok(()),
        };
        let r = match (r, stopped) {
            (Ok(_), Err(e)) => Err(e),
            (r, _) => r,
        };
        let edit_entity = |key: ObjectKey| {
            serial
                .and_then(|s| brep_p3::topology_entity(s, key))
                .filter(|e| {
                    matches!(
                        e,
                        EntityRef::Face(_) | EntityRef::Edge(_) | EntityRef::Vertex(_)
                    )
                })
        };
        let changes = Changes {
            removed: tracker
                .rm_list()
                .into_iter()
                .filter_map(edit_entity)
                .collect(),
            added: tracker.add_list().into_iter().map(edit_entity).collect(),
        };
        tracker.finish(Some(ctx));
        (r, changes)
    });
    lent.unwrap_or_else(|e| (Err(e), Changes::default()))
}

pub fn seam_problem<O: LoopObject + 'static>(p: &FaceProps<O>) -> bool {
    !p.bad_missing_seam.is_false()
        || !p.bad_crossed_seam.is_false()
        || !p.bad_near_miss_seam.is_false()
}
pub fn has_u(d: SurfParamType) -> bool {
    matches!(d, SurfParamType::U | SurfParamType::Both)
}
pub fn has_v(d: SurfParamType) -> bool {
    matches!(d, SurfParamType::V | SurfParamType::Both)
}
pub fn face_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, false, None)
}
pub fn face_vertices(b: &Brep, f: FaceId) -> Result<Vec<VertexId>> {
    crate::topology::face::p4::vertices(b, f, None, false, None)
}
/// [`squeeze_face`]'s new edges, deleted edges, deleted vertices and tracked changes.
pub type SqueezedFaceParts = (Vec<EdgeId>, Vec<EdgeId>, Vec<VertexId>, Changes);
/// The face as the owner of its surface (`this` of the face's members): the surface's
/// owner, or the face's arena identity when it has none.
pub fn face_ref(b: &Brep, f: FaceId) -> Result<ObjectRef> {
    Ok(b.face(f)?
        .surface
        .as_ref()
        .and_then(Surface::owner)
        .unwrap_or_else(|| arena_identity(CacheObject::Face(f))))
}

/// The seam problem of the face properties (`m_eBadCrossedSeam`, `m_eBadMissingSeam`,
/// `m_eBadNearMissSeam`).
pub fn props_seam_problem<O: LoopObject + 'static>(p: &FaceProps<O>) -> SeamProblem {
    SeamProblem {
        crossed: p.bad_crossed_seam_dir,
        missing: p.bad_missing_seam_dir,
        near_miss: p.bad_near_miss_seam_dir,
    }
}

/// Classification geometry that resolves nothing: the seam members read it only without
/// face properties, and the healer always passes them.
pub struct NoGeometry;

impl<O> ClassGeometry<O> for NoGeometry {
    fn curve(&self, _: O) -> Option<&Curve> {
        None
    }
    fn surface(&self, _: O) -> Option<&Surface> {
        None
    }
    fn volume(&self, _: O) -> Option<&Volume> {
        None
    }
    fn point(&self, _: O) -> Option<Point3> {
        None
    }
}

/// Runs `op` on the face properties' two classifications (`*m_pCrvClassU`,
/// `*m_pCrvClassV`, dereferenced unchecked upstream), lent out of `p` for the call.
pub fn with_classes<O: LoopObject + 'static, T>(
    p: &mut FaceProps<O>,
    op: impl FnOnce(
        &mut CurveClassification<O>,
        &mut CurveClassification<O>,
        &FaceProps<O>,
    ) -> Result<T>,
) -> Result<T> {
    let (Some(mut cu), Some(mut cv)) = (p.crv_class_u.take(), p.crv_class_v.take()) else {
        return Err(invalid("seam props without classifications"));
    };
    let r = op(&mut cu, &mut cv, p);
    p.crv_class_u = Some(cu);
    p.crv_class_v = Some(cv);
    r
}
/// Classification geometry that resolves topology handles to the healed B-rep and
/// nothing else: `HasDeadTopologyPointObject` only asks where a vertex, edge or face
/// point classification's object lives (`SmBrep::IsLiveTopologyMember`).
pub struct BrepTopology<'a>(pub &'a Brep);

impl<O: LoopObject + 'static> ClassGeometry<O> for BrepTopology<'_> {
    fn curve(&self, _: O) -> Option<&Curve> {
        None
    }
    fn surface(&self, _: O) -> Option<&Surface> {
        None
    }
    fn volume(&self, _: O) -> Option<&Volume> {
        None
    }
    fn point(&self, _: O) -> Option<Point3> {
        None
    }
    fn topology_entity(&self, o: O) -> Option<(&Brep, EntityRef)> {
        o.as_topology().map(|e| (self.0, e))
    }
    /// The healed B-rep is the only one the handles reach: a constant id (the first);
    /// any other B-rep has none.
    fn brep_id(&self, brep: &Brep) -> Option<crate::topology::BrepId> {
        core::ptr::eq(core::ptr::from_ref(brep), core::ptr::from_ref(self.0)).then_some(crate::topology::BrepId::from_index(0))
    }
}

pub fn classification_has_dead_topology<O: LoopObject + 'static>(
    b: &Brep,
    class: Option<&CurveClassification<O>>,
) -> Result<bool> {
    match class {
        None => Ok(false),
        Some(class) => class.has_dead_topology_point_object(&BrepTopology(b), Some(b)),
    }
}
pub fn classified_edges<O: LoopObject + 'static>(class: Option<&CurveClassification<O>>) -> Result<Vec<EdgeId>> {
    let class = class.ok_or_else(|| invalid("crossed seam without classification"))?;
    // FindEdgeObjects(sThisSplitEdges, NULL, 2): the handles name the B-rep's edges
    class
        .find_edge_objects(&NoGeometry, None, 2)?
        .into_iter()
        .map(|o| match o.as_topology() {
            Some(EntityRef::Edge(e)) => Ok(e),
            _ => Err(invalid("classified edge object is not a B-rep edge")),
        })
        .collect()
}
