// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::attributes` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_offset1::offset::offset_executive::attributes::*;

use std::collections::BTreeMap;

use super::p2::OffsetNotifications;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object::BREP_TYPE;
use crate::geom::attribute::{ids, AttributeStore, ObjectKey};
use crate::geom::object::ObjectRef;
use crate::sweep::topology_sweep::store::SweepIdentities;
use crate::topology::loopuse;
use crate::topology::topology::{NotifyRecords, Topology};
use crate::topology::{Brep, BrepId, EdgeId, NamingScheme, Region, RegionId, Shell};

/// Hands the attributes of an offset's returned B-rep back to it: an inset shell's
/// result is the original's arena (it carries `original_key`), under
/// [`OffsetNotifications::original_key_of`]; every other result is the result arena,
/// under [`OffsetNotifications::result_key_of`] (a merging `PiecewiseMerge`'s B-rep
/// takes the result identities when it replaces the offset temporary).
pub fn finish_attributes(
    result: &mut Brep,
    original_key: ObjectKey,
    notifications: &OffsetNotifications<'_>,
) -> Result<()> {
    let key_of = if result.key() == original_key {
        notifications.original_key_of
    } else {
        notifications.result_key_of
    };
    write_back_attributes(result, key_of, notifications.attributes)?;
    record_result_owners(result, key_of)
}
