// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep::store::merge` has in this crate, besides all that the crates below have under this name.


use super::super::access::BTreeEdgeMap;
use super::super::access::SweepMergeId;
use super::body_keys;
use super::body_pair_mut;
use super::entry;
use super::entry_mut;
use super::invalid;
use super::Body;
use super::BodyEntry;
use super::BodySlots;
use super::ContextId;
use super::Identities;
use super::KernelEntry;
use super::OP;
use crate::boolean::merge::p1::MergeOptions;
use crate::boolean::merge::p2::MergeOperand;
use crate::boolean::merge::p3::BooleanDriver;
use crate::boolean::merge::p4::{BooleanKernels, ManifoldIntersector, ManifoldState};
use crate::boolean::merge::p4::ManifoldNotificationKeys;
use crate::error::{sweep::SweepFailure, EntityRef, Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::geom::attribute::{ids, Attribute, AttributeStore, Behavior, ObjectKey};
use crate::geom::context::MarkLock;
use crate::geom::object::NotifyOperation;
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::topology::brep::p3 as brep_p3;
use crate::topology::brep::{p1 as bp, p2 as bp2};
use crate::topology::edge::NotifyEnv;
use crate::topology::topology::Topology;
use crate::topology::{Brep, BrepId, FaceId};
use std::collections::BTreeMap;

/// Why the merge's primary operand missing at a merge call is the kernel's fault (a
/// reviewed defect).
pub const NO_PRIMARY: &str = "the merge session holds its primary body from its setup to its end; set_operands restores it after each call";
/// Why the merge's other operand missing at a Boolean of the merge is the kernel's fault:
/// the session check every store call on the merge makes first
/// ([`SweepFailure::MergeOtherBodyConsumed`]) has already refused a consumed other body.
pub const NO_OTHER: &str = "every store call on a merge first refuses a session whose other body was consumed, and with the sweep's default merge options only a final Merge or Union consumes it";
/// What a store call on a merge whose other body was consumed says
/// ([`SweepFailure::MergeOtherBodyConsumed`]).
#[cfg(feature = "test-support")]
use crate::error::sweep::MERGE_OTHER_CONSUMED as CONSUMED_OTHER;

pub fn kernels_mut<'s>(
    kernels: &'s mut [KernelEntry<'_>],
    primary: ContextId,
    other: ContextId,
) -> Result<(&'s mut Kernel, Option<&'s mut Kernel>)> {
    let a = primary.0 as usize;
    let b = other.0 as usize;
    if a == b {
        return Ok((
            &mut kernels
                .get_mut(a)
                .ok_or_else(|| invalid("unknown context"))?
                .kernel,
            None,
        ));
    }
    let (left, right) = kernels
        .split_at_mut_checked(a.max(b))
        .ok_or_else(|| invalid("unknown context"))?;
    let (a, b) = if a < b {
        (left.get_mut(a), right.first_mut())
    } else {
        (right.first_mut(), left.get_mut(b))
    };
    Ok((
        &mut a.ok_or_else(|| invalid("unknown context"))?.kernel,
        Some(&mut b.ok_or_else(|| invalid("unknown context"))?.kernel),
    ))
}

// Restore each surviving operand to its original slot; deletion must invalidate
// the handle even when the Boolean returns an error after consuming an operand.
/// Returns a Boolean operand to its slot: an owned body as owned, a borrowed caller
/// body into the caller's own B-rep (still borrowed). A borrowed body the Boolean
/// deleted leaves its slot empty and the caller's B-rep empty, and is reported:
/// upstream would leave the caller holding a deleted B-rep.
fn restore_body<'caller>(
    bodies: &mut BodySlots<'caller>,
    id: BrepId,
    context: ContextId,
    namespace: u32,
    body: Option<Brep>,
    borrowed: Option<&'caller mut Brep>,
) -> Result<()> {
    let slot = bodies
        .get_mut(id.index() as usize)
        .ok_or_else(|| invalid("body slot lost"))?;
    let consumed_borrow = body.is_none() && borrowed.is_some();
    *slot = match (body, borrowed) {
        (Some(b), Some(original)) => {
            *original = b;
            Some(Body::Borrowed(original))
        }
        (Some(b), None) => Some(Body::Owned(Box::new(b))),
        (None, _) => None,
    }
    .map(|body| BodyEntry {
        context,
        namespace,
        body,
    });
    if consumed_borrow {
        return Err(invalid("a Boolean deleted a borrowed caller body"));
    }
    Ok(())
}

/// Moves a Boolean operand out of its slot entry: an owned body itself, or a
/// borrowed caller body's content together with the borrow it returns to
/// ([`restore_body`]). A retained HCR scene is never an operand: its slot is left
/// as it is.
pub fn take_operand<'caller>(
    slot: Option<&mut Option<BodyEntry<'caller>>>,
    what: &'static str,
) -> Result<(Brep, Option<&'caller mut Brep>)> {
    let entry = slot
        .and_then(|slot| slot.take_if(|e| !matches!(e.body, Body::Hcr(_))))
        .ok_or_else(|| invalid(what))?;
    match entry.body {
        Body::Owned(b) => Ok((*b, None)),
        Body::Borrowed(original) => Ok((core::mem::take(original), Some(original))),
        Body::Hcr(_) => Err(invalid(what)),
    }
}

pub fn curve_keys(
    identities: Identities<'_>,
    id: BrepId,
    body: &Brep,
) -> BTreeMap<crate::topology::EdgeId, ObjectRef> {
    body.edges()
        .iter()
        .filter_map(|(edge, record)| {
            record.curve.as_ref().and_then(|curve| {
                if let Some(provider) = identities.0 {
                    Some((edge, provider.curve(id, edge, curve)))
                } else {
                    curve.notify_key().map(|key| {
                        (
                            edge,
                            ObjectRef {
                                key,
                                type_code: curve.type_code(),
                            },
                        )
                    })
                }
            })
        })
        .collect()
}
pub fn curve_key(
    curves: &BTreeMap<crate::topology::EdgeId, ObjectRef>,
    identities: Identities<'_>,
    body: BrepId,
    edge: crate::topology::EdgeId,
    type_code: i64,
) -> Result<ObjectRef> {
    curves.get(&edge).copied().map_or_else(
        || {
            identities
                .0
                .ok_or_else(|| invalid("new split curve needs its caller identity"))?
                .new_curve(body, edge, type_code)
        },
        Ok,
    )
}

pub fn clear_deleted(
    records: &mut crate::topology::topology::NotifyRecords,
    attributes: &mut AttributeStore,
    keys: &[ObjectKey],
) -> Result<()> {
    for key in keys {
        attributes.clear_attributes(*key)?;
    }
    for key in keys {
        records.remove(key);
    }
    Ok(())
}

// The native Boolean may consume either operand, including on an error. Return
// surviving bodies to their original slots even if a caller callback unwinds.
pub struct BooleanBodies<'a, 'caller> {
    pub slots: &'a mut BodySlots<'caller>,
    pub primary: Option<Brep>,
    pub other: Option<Brep>,
    /// The caller B-reps that borrowed operands return to ([`restore_body`]).
    pub primary_borrow: Option<&'caller mut Brep>,
    pub other_borrow: Option<&'caller mut Brep>,
    pub primary_meta: (BrepId, ContextId, u32),
    pub other_meta: (BrepId, ContextId, u32),
    pub primary_keys: Vec<ObjectKey>,
    pub other_keys: Vec<ObjectKey>,
    pub records: &'a mut crate::topology::topology::NotifyRecords,
    pub attributes: &'a mut AttributeStore,
    pub cleanup_errors: &'a mut Vec<SolidError>,
}
impl Drop for BooleanBodies<'_, '_> {
    fn drop(&mut self) {
        for (body, borrowed, (id, context, namespace), keys) in [
            (
                &mut self.primary,
                self.primary_borrow.take(),
                self.primary_meta,
                &self.primary_keys,
            ),
            (
                &mut self.other,
                self.other_borrow.take(),
                self.other_meta,
                &self.other_keys,
            ),
        ] {
            if body.is_none() {
                if let Err(error) = clear_deleted(self.records, self.attributes, keys) {
                    self.cleanup_errors.push(error);
                }
            }
            if let Err(error) =
                restore_body(self.slots, id, context, namespace, body.take(), borrowed)
            {
                self.cleanup_errors.push(error);
            }
        }
    }
}

/// Whether a `RegisterExistingSSI(pSkip2, pSurfUser)` pair of `SmMerge::PiecewiseMerge`
/// (`SmMerge.cpp:638`) can ever be found by the next Merge, whose operands are the
/// final result `destination` (`m_vTI.m_pBrep = pFinalResult`, cpp:647) and the new
/// face B-rep `primary` (`m_vTI.m_pOther = m_vTI.m_pBrep`, cpp:646), before the table
/// is cleared after it (`ClearExistingSSI`, cpp:682). Upstream keys the table by
/// surface pointer and `SmTopologyIntersector::CheckIfHaveExistingSSI`
/// (`SmTopologyIntersector.cpp:184-248`) matches a pair only when both pointers are
/// the queried operand surfaces, so a pair naming a surface of any other body is
/// registered but never matches. The port's table keys surfaces by per-body face id,
/// where such a pair could alias an operand face, so it is not registered instead.
pub fn next_merge_pair(
    destination: BrepId,
    primary: Option<BrepId>,
    skip_body: BrepId,
    user_body: BrepId,
) -> bool {
    skip_body == destination && primary == Some(user_body) && skip_body != user_body
}
