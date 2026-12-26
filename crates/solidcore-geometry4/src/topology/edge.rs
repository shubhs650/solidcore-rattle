// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::edge::*;
pub(crate) use ::solidcore_geometry3::topology::edge::*;

use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same_to_tol, scaled_zero2};
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertexuse as vu1;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopuseId;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

pub const OP: &str = "topology::edge";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- collections --------------------------------------------------------------------------

/// The optional attribute filter of the collection queries (`pOptAttributeId`): only
/// entities carrying an attribute with id `attribute_id` in `attributes`, where each
/// entity is attributed under `key_of(entity)`.
#[derive(Clone, Copy)]
pub struct AttributeFilter<'a> {
    /// The attribute store.
    pub attributes: &'a AttributeStore,
    /// `*pOptAttributeId`.
    pub attribute_id: u64,
    /// The identity each topology entity is attributed under.
    pub key_of: &'a dyn Fn(EntityRef) -> ObjectKey,
}

impl core::fmt::Debug for AttributeFilter<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("AttributeFilter")
            .field("attribute_id", &self.attribute_id)
            .finish_non_exhaustive()
    }
}

impl AttributeFilter<'_> {
    /// `FindAttribute(attribute_id) != NULL` of `entity`.
    #[must_use]
    pub fn matches(&self, entity: EntityRef) -> bool {
        self.attributes
            .find_attribute((self.key_of)(entity), self.attribute_id)
            .is_some()
    }
}

/// The caller's state [`notify`] and [`set_curve`] pass notifications through.
/// A missing context means no context callbacks, not the kernel's context.
pub struct NotifyEnv<'a> {
    /// The topology records (`SmTopology` members) of the notified objects, keyed by
    /// their notification identities. The caller's own keys ([`NotifyEnv::key_of`]) are
    /// the caller's to keep distinct; the kernel-issued ones (curves, objects of callers
    /// without identities of their own) are unique only within one identity domain
    /// (`geom::context`), so a store holding them belongs to one domain: not shared
    /// across two contexts, nor across a `Context::take_notify_lease` that is not given
    /// back.
    pub records: &'a mut topo::NotifyRecords,
    /// The attribute store (keyed like [`NotifyEnv::records`], and scoped the same way).
    pub attributes: &'a mut AttributeStore,
    /// The context of the objects (`GetContext`).
    pub context: Option<&'a mut Context>,
    /// The identity each topology entity is notified under (the caller's; keys from
    /// `geom::context::KERNEL_KEY_BASE` up are the kernel's).
    pub key_of: &'a dyn Fn(EntityRef) -> ObjectRef,
}

impl core::fmt::Debug for NotifyEnv<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NotifyEnv")
            .field("records", &self.records.len())
            .finish_non_exhaustive()
    }
}
