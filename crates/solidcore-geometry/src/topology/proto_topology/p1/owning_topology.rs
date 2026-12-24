// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1::owning_topology` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeSet;

use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::topology::topology as topo;
use crate::topology::topology::Topology;

/// `SmOwningTopology_TYPE` (`TOPO_BASE_TYPE + 10`).
pub const TYPE: i64 = 16010;

/// `SmOwningTopology::IsKindOf`: [`TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    if t == TYPE {
        true
    } else {
        topo::is_kind_of(t)
    }
}
