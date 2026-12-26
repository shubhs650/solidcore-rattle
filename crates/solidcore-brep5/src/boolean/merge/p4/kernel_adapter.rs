// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4::kernel_adapter` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::merge::p4::kernel_adapter::*;
pub(crate) use ::solidcore_brep4::boolean::merge::p4::kernel_adapter::*;

use super::arena_pair;
use super::arena_pair::H;
use super::notification_keys::{ManifoldNotificationKeys, NotificationKeys};
use super::BooleanKernels;
use super::FixedGaps;
use super::MadeFaceuse;
use super::ManifoldIntersector;
use super::ManifoldState;
use super::MergeEntity;
use crate::boolean::merge::p1;
use crate::boolean::merge::p2::{self, MergeContext, MergeOperand, TopologyCopy};
use crate::boolean::merge::p5;
use crate::boolean::topology_intersector::p1::{set_subset_objects, Relations};
use crate::error::boolean::BooleanFailure;
use crate::error::{Result, SolidError};
use crate::geom::a_object::{BooleanOperation, REGION_TYPE};
use crate::geom::attribute::{ids, AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, MarkLock, MarkType};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::topology::brep::p1 as bp;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::shell::{RegionLookup, RegionRef};
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::{Brep, BrepId, EdgeId, FaceId, FaceuseId, RegionId, VertexId};
use crate::EntityRef;
use std::collections::{BTreeMap, BTreeSet};

pub const OP: &str = "boolean::merge::p4::kernel_adapter";

// Cache construction takes only &Kernel; preserve the caller's settings and
// seed for that read-only work rather than evaluating under defaults.
fn cache_kernel(k: &Kernel, context: &Context) -> Kernel {
    k.metadata_view(context)
}

pub fn cache_kernels(k: &Kernel, other: Option<&Kernel>, context: &Context) -> [Kernel; 2] {
    [
        cache_kernel(k, context),
        other.map_or_else(|| cache_kernel(k, context), |k| cache_kernel(k, &k.context)),
    ]
}

/// Hands the geometry a merge made under the adapter's namespace back to the B-rep's
/// own naming: a face's surface (an edge's curve) owned under that face's (edge's)
/// [`notification_key`] in `namespace` is the record's own geometry (upstream's owner
/// is the record), so it takes the record's name in `b`'s recorded scheme
/// ([`Brep::owner_identity`]: notification or arena identity, or a caller's recorded
/// key) and the face's tolerance is re-recorded on it. An edge use's UV trim curve
/// owned under the edge use's key likewise takes the edge use's name (upstream's owner
/// is the edge use; `SmEdgeuse::AssertValid` test #6). Called when the namespace ends
/// with the merge (its records and attributes go with it); a B-rep of unknown scheme
/// is left as it is.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling record (none in practice).
pub fn adopt_namespace_owners(b: &mut Brep, namespace: u32, other: bool) -> Result<()> {
    use crate::topology::NamingScheme;
    let name = |e: EntityRef| -> Option<ObjectRef> {
        match b.naming() {
            NamingScheme::Unknown => None,
            _ => Some(b.owner_identity(e)),
        }
    };
    let faces: Vec<(FaceId, ObjectRef)> = bp::faces(b, None)?
        .into_iter()
        .filter_map(|f| name(EntityRef::Face(f)).map(|n| (f, n)))
        .collect();
    let edges: Vec<(EdgeId, ObjectRef)> = bp::edges(b, None)?
        .into_iter()
        .filter_map(|e| name(EntityRef::Edge(e)).map(|n| (e, n)))
        .collect();
    for (f, own) in faces {
        let merged = notification_key(namespace, other, EntityRef::Face(f));
        let adopted = b.face_mut(f)?.surface.as_mut().is_some_and(|surface| {
            let matched = surface.owner() == Some(merged);
            if matched {
                surface.set_owner(Some(own));
            }
            matched
        });
        if adopted {
            b.set_geometry_owner_key(EntityRef::Face(f), Some(own));
            b.sync_face_surface_tolerance(f)?;
        }
    }
    for (e, own) in edges {
        let merged = notification_key(namespace, other, EntityRef::Edge(e));
        let adopted = b.edge_mut(e)?.curve.as_mut().is_some_and(|curve| {
            let matched = curve.owner().map(|o| o.key) == Some(merged.key)
                && curve.owner().map(|o| o.type_code) == Some(merged.type_code);
            if matched {
                curve.set_owner(Some(own), None);
            }
            matched
        });
        if adopted {
            b.set_geometry_owner_key(EntityRef::Edge(e), Some(own));
        }
    }
    // An edge use's UV trim curve is owned by the edge use (`SmEdgeuse` test #6); one
    // the merge set under the namespace takes the edge use's own name
    // ([`Brep::owner_identity`]: its notification identity under the notification and
    // arena schemes, its recorded key or else that identity under a caller's).
    if b.naming() != NamingScheme::Unknown {
        let uses: Vec<_> = b.edgeuses().iter().map(|(id, _)| id).collect();
        for eu in uses {
            let merged = notification_key(namespace, other, EntityRef::Edgeuse(eu));
            let own = b.owner_identity(EntityRef::Edgeuse(eu));
            if let Some(trim) = b.edgeuse_mut(eu)?.uv_trim_curve.as_mut() {
                if trim.owner() == Some(merged) {
                    trim.set_owner(Some(own), None);
                }
            }
        }
    }
    Ok(())
}

// The original namespace adapter imports geometry with arena owner labels.
// Temporarily bind those owned objects to the same identities as its notifications
// while a native edit runs. Caller-key stores already use their actual identities.
pub struct GeometryOwnerScope<'a, 'keys> {
    pub body: &'a mut Brep,
    pub keys: NotificationKeys<'keys>,
    pub other: bool,
    pub edges: Vec<(EdgeId, ObjectRef)>,
    pub faces: Vec<(FaceId, ObjectRef)>,
}
impl<'a, 'keys> GeometryOwnerScope<'a, 'keys> {
    pub fn new(body: &'a mut Brep, keys: NotificationKeys<'keys>, other: bool) -> Result<Self> {
        let naming = body.naming();
        let mut scope = Self {
            body,
            keys,
            other,
            edges: Vec::new(),
            faces: Vec::new(),
        };
        if matches!(keys, NotificationKeys::Namespace(_)) {
            for edge in crate::topology::brep::p1::edges(scope.body, None)? {
                let expected =
                    crate::topology::scheme_owner_identity(naming, EntityRef::Edge(edge));
                if let Some(curve) = scope.body.edge_mut(edge)?.curve.as_mut() {
                    if curve.owner() == Some(expected) {
                        scope.edges.push((edge, expected));
                        curve.set_owner(Some(keys.object(other, EntityRef::Edge(edge))), None);
                    }
                }
            }
            for face in crate::topology::brep::p1::faces(scope.body, None)? {
                let expected =
                    crate::topology::scheme_owner_identity(naming, EntityRef::Face(face));
                let rebound = scope
                    .body
                    .face_mut(face)?
                    .surface
                    .as_mut()
                    .is_some_and(|surface| {
                        let matched = surface.owner() == Some(expected);
                        if matched {
                            surface.set_owner(Some(keys.object(other, EntityRef::Face(face))));
                        }
                        matched
                    });
                if rebound {
                    scope.faces.push((face, expected));
                    scope.body.sync_face_surface_tolerance(face)?;
                }
            }
        }
        Ok(scope)
    }
}
impl Drop for GeometryOwnerScope<'_, '_> {
    fn drop(&mut self) {
        for &(edge, expected) in &self.edges {
            if let Ok(record) = self.body.edge_mut(edge) {
                if let Some(curve) = record.curve.as_mut() {
                    if curve.owner() == Some(self.keys.object(self.other, EntityRef::Edge(edge))) {
                        curve.set_owner(Some(expected), None);
                    }
                }
            }
        }
        for &(face, expected) in &self.faces {
            let restored = self.body.face_mut(face).is_ok_and(|record| {
                record.surface.as_mut().is_some_and(|surface| {
                    let matched = surface.owner()
                        == Some(self.keys.object(self.other, EntityRef::Face(face)));
                    if matched {
                        surface.set_owner(Some(expected));
                    }
                    matched
                })
            });
            if restored {
                let _ = self.body.sync_face_surface_tolerance(face);
            }
        }
    }
}

pub struct Regions<'a> {
    pub body_ids: (BrepId, BrepId),
    pub keys: NotificationKeys<'a>,
    pub primary: &'a Brep,
    pub other: &'a Brep,
}

impl RegionLookup for Regions<'_> {
    fn resolve_region(&self, object: ObjectKey) -> Result<RegionRef<'_>> {
        if let NotificationKeys::Caller(keys) = self.keys {
            for (brep, key_of, ordinal) in
                [(self.primary, keys.primary, 0), (self.other, keys.other, 1)]
            {
                for (region_id, _) in brep.regions().iter() {
                    if key_of(EntityRef::Region(region_id)).key == object {
                        return Ok(RegionRef {
                            brep,
                            brep_id: if ordinal == 0 {
                                self.body_ids.0
                            } else {
                                self.body_ids.1
                            },
                            region_id,
                        });
                    }
                }
            }
            return Err(SolidError::invalid_input(
                OP,
                "not an operand region identity",
            ));
        }
        let NotificationKeys::Namespace(namespace) = self.keys else {
            return Err(SolidError::invalid_input(
                OP,
                "not an operand region identity",
            ));
        };
        if object.0 >> 37 != u64::from(namespace) || (object.0 >> 32) & 15 != 1 {
            return Err(SolidError::invalid_input(
                OP,
                "not an operand region identity",
            ));
        }
        let other = (object.0 >> 36) & 1 != 0;
        let brep = if other { self.other } else { self.primary };
        let region_id = RegionId::from_index(object.0 as u32);
        brep.region(region_id)?;
        Ok(RegionRef {
            brep,
            brep_id: BrepId::from_index(namespace * 2 + u32::from(other)),
            region_id,
        })
    }
}
