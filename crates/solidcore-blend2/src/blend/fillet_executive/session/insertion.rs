// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod corner;
pub mod geometry;
pub mod live;

use super::invalid;
use super::Attribute;
use super::AttributeHandle;
use super::AttributeStore;
use super::Behavior;
use super::Brep;
use super::EdgeId;
use super::EntityRef;
use super::ErrorInfo;
use super::FaceId;
use super::FilletBody;
use super::FilletBrep;
use super::FilletObject;
use super::Kernel;
use super::Result;
use crate::blend::fillet_geom::p1::{FaceDomains, SplitHints};
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::geom::attribute::ObjectKey;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;

/// Actual users of E which are live intermediate edges, in attribute-user order.
/// Membership is verified against live intermediate edges and issued keys.
/// # Errors
/// Missing actual attribute/body identity.
pub fn edge_attribute_users(
    attributes: &AttributeStore,
    attribute: AttributeHandle,
    intermediate: &Brep,
) -> Result<Vec<EdgeId>> {
    let serial = intermediate
        .notify_serial()
        .ok_or_else(|| invalid("intermediate body has no kernel identity"))?;
    let mut edges = Vec::new();
    for user in attributes.users(attribute)? {
        if let Some(EntityRef::Edge(edge)) =
            crate::topology::brep::p3::topology_entity(serial, user)
        {
            if intermediate.edge(edge).is_ok()
                && crate::topology::brep::p3::topology_ref(serial, EntityRef::Edge(edge)).key
                    == user
            {
                edges.push(edge);
            }
        }
    }
    Ok(edges)
}

/// Whether `edge` is a live intermediate edge carrying `attribute`.
/// # Errors
/// Missing actual attribute/body identity.
pub fn has_edge_attribute(
    attributes: &AttributeStore,
    attribute: AttributeHandle,
    intermediate: &Brep,
    edge: EdgeId,
) -> Result<bool> {
    let serial = intermediate
        .notify_serial()
        .ok_or_else(|| invalid("intermediate body has no kernel identity"))?;
    if intermediate.edge(edge).is_err() {
        let _ = attributes.has_attribute(ObjectKey(0), attribute)?;
        return Ok(false);
    }
    let key = crate::topology::brep::p3::topology_ref(serial, EntityRef::Edge(edge)).key;
    attributes.has_attribute(key, attribute)
}

/// One actual face marker, owned by `with_face_marker` until its scope ends.
#[derive(Debug)]
pub struct FaceMarker {
    handle: AttributeHandle,
    face: ObjectRef,
    restore_editing: Option<bool>,
}
impl FaceMarker {
    /// The actual attribute, including users propagated by topology operations.
    #[must_use]
    pub const fn attribute(&self) -> AttributeHandle {
        self.handle
    }
    /// The original actual face in its issued body domain.
    #[must_use]
    pub const fn original_face(&self) -> ObjectRef {
        self.face
    }
    fn finish(self, attributes: &mut AttributeStore, target: &mut Brep) -> Result<()> {
        let cleanup = attributes.destroy(self.handle);
        if let Some(editing) = self.restore_editing {
            target.set_editing_enabled(editing);
        }
        cleanup
    }
}

/// Native stack-marker scope. Rail callers use id777 with editing enabled;
/// side callers use id778 without changing editing. Cleanup runs on every result.
/// # Errors
/// Actual identity/attribute errors or the body's original error.
pub fn with_face_marker<T>(
    attributes: &mut AttributeStore,
    target: &mut Brep,
    face: FaceId,
    id: u64,
    enable_editing: bool,
    body: impl FnOnce(&mut AttributeStore, &mut Brep, &FaceMarker) -> Result<T>,
) -> Result<T> {
    let marker = begin_face_marker(attributes, target, face, id, enable_editing)?;
    let result = body(attributes, target, &marker);
    let cleanup = end_face_marker(attributes, target, marker);
    match result {
        Err(error) => Err(error),
        Ok(value) => cleanup.map(|()| value),
    }
}

pub fn begin_face_marker(
    attributes: &mut AttributeStore,
    target: &mut Brep,
    face: FaceId,
    id: u64,
    enable_editing: bool,
) -> Result<FaceMarker> {
    target.face(face)?;
    let serial = target
        .notify_serial()
        .ok_or_else(|| invalid("target body has no kernel identity"))?;
    let actual = crate::topology::brep::p3::topology_ref(serial, EntityRef::Face(face));
    let restore_editing = enable_editing.then(|| target.editing_enabled());
    if enable_editing {
        target.set_editing_enabled(true);
    }
    let result = (|| {
        let handle = attributes.insert(Attribute::new(id, Behavior::StandaloneReference))?;
        if let Err(error) = attributes.add_attribute(actual.key, handle) {
            let _ = attributes.destroy(handle);
            return Err(error);
        }
        Ok(FaceMarker {
            handle,
            face: actual,
            restore_editing,
        })
    })();
    if result.is_err() {
        if let Some(editing) = restore_editing {
            target.set_editing_enabled(editing);
        }
    }
    result
}

pub fn end_face_marker(
    attributes: &mut AttributeStore,
    target: &mut Brep,
    marker: FaceMarker,
) -> Result<()> {
    marker.finish(attributes, target)
}
/// The split's kept face domains for its classifications. `None` when the kernel runs every
/// result-invariant shortcut in full (`memoize_curve_caches` off), so each one is worked out
/// per point as before #6478, to check that keeping them changes nothing.
pub fn kept_domains<'d>(k: &Kernel, domains: &'d FaceDomains) -> Option<&'d FaceDomains> {
    k.memoize_curve_caches.then_some(domains)
}
