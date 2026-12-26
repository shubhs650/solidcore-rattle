// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::integrity` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry6::topology::integrity::*;
pub use ::solidcore_brep1::topology::integrity::*;

use std::collections::BTreeSet;

use crate::error::{EntityRef, Result, SolidError};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::shell::ShellMembers;
use crate::topology::{
    edge, Arena, ArenaId, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopEdge,
    LoopId, LoopuseId, LoopuseStart, RegionId, ShellId, VertexId, VertexuseId, VertexuseOwner,
};
#[cfg(doc)]
use crate::topology::{Edge, Face, Loop, Shell};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::kernel::Kernel;
    use crate::math::Point3;
    use crate::primitive::api_primitives::create_box;

    #[test]
    fn a_box_is_intact_and_a_stale_end_pair_is_reported() {
        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 1.0, 2.0, 3.0).unwrap();
        b.refresh_cached_topology();
        check(&b).unwrap();
        let (e, rec) = b.edges().iter().next().unwrap();
        let swapped = [rec.vertices[1], rec.vertices[0]];
        b.edge_mut(e).unwrap().vertices = swapped;
        assert!(matches!(
            check(&b),
            Err(SolidError::NotFound {
                entity: EntityRef::Edge(_),
                ..
            })
        ));
        b.refresh_cached_topology();
        check(&b).unwrap();
    }
}
