// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1::owning_topology` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::topology::proto_topology::p1::owning_topology::*;
pub use ::solidcore_brep1::topology::proto_topology::p1::owning_topology::*;

use std::collections::BTreeSet;

use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::topology::topology::{self as topo, Topology, TopologyRecords};

#[cfg(test)]
pub mod tests {

    use super::*;

    /// Linking with an object missing is an `SM_ERR` that says so.
    #[test]
    fn inserting_without_an_object_is_a_typed_failure() {
        let mut records = crate::topology::topology::NotifyRecords::new();
        let e = OwningTopology::default()
            .insert_after(&mut records, None, None)
            .unwrap_err();
        assert_eq!(e.upstream_status(), Some(crate::error::SM_ERR));
        assert_eq!(e.operation(), OP_INSERT_AFTER);
        assert_eq!(e.topology_failure(), Some(&TopologyFailure::NothingToLink));
    }
}
