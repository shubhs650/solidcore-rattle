// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::sweep::topology_sweep::*;
pub use ::solidcore_brep5::sweep::topology_sweep::*;
pub use ::solidcore_brep7::sweep::topology_sweep::*;

pub mod access;
pub mod engine;
pub mod store;

use std::collections::BTreeMap;

use crate::error::sweep::{SweepFailure, SweepRecord};
use crate::error::{Result, SolidError};
use crate::topology::{BrepId, EdgeId, FaceId, RegionId, VertexId};

use crate::geom::tol::ZONE_TOL_3D;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn defaults() {
        let g = SweepGeometryCreation::default();
        assert!(g.make_analytics);
        assert_eq!(g.eps, ZONE_TOL_3D);
        let mut h = SweepGeometryCreation::new(1e-3);
        h.set_make_analytics(false);
        assert!(!h.make_analytics);
        assert_eq!(SweepCheckType::Unknown.code(), 4);
    }
}
