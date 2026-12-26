// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::a_object` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::a_object::*;
pub(crate) use ::solidcore_geometry4::geom::a_object::*;
pub(crate) use ::solidcore_geometry6::geom::a_object::*;

use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::math::Vec3;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::topology;
use crate::topology::topology::TopologyRecords;

/// `SmSAGObject::Notify`: drops the saved display list (no graphics here) and passes
/// the notification to `SmOwningTopology::Notify` (which is
/// [`topology::topology::notify`]; `this` and the data objects that operation
/// touches need records in `records`).
///
/// # Errors
///
/// Errors of [`topology::topology::notify`].
pub fn sag_notify<R: TopologyRecords + ?Sized>(
    records: &mut R,
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) -> Result<()> {
    sag_notify_with_regions(
        records, attributes, context, operation, this, data1, data2, data3, None,
    )
}

/// SAG notification with the caller's actual region lookup.
///
/// # Errors
/// Topology/attribute errors or failed region resolution.
pub fn sag_notify_with_regions<R: TopologyRecords + ?Sized>(
    records: &mut R,
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
    regions: Option<&dyn topology::shell::RegionLookup>,
) -> Result<()> {
    topology::topology::notify_with_regions(
        records, attributes, context, operation, this, data1, data2, data3, regions,
    )
}
