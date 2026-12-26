// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::thin_features` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::thin_features::*;
pub use ::solidcore_offset3::offset::thin_features::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use crate::blend::feature_executive::{defeature_and_rebuild, remove_patch_rims, RebuildBrepType};
use crate::boolean::api_brep::{boolean_difference, boolean_union};
use crate::error::offset::OffsetFailure;
use crate::error::{Reason, Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::offset::offset_executive::consumed::{beyond_shoulder, plane, within_width};
use crate::offset::offset_executive::p2::{
    inset_face_collapses, inset_face_folds, shell_brep_simple, ShellOptions,
};
use crate::offset::wall_room::{feature_wall_room, thicker_under_a_cap, WallRoom};
use crate::primitive::api_primitives::create_sphere;
use crate::query::distance_bound::face_distance_lower_bound;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p2::is_manifold_solid;
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, loopuse, vertex, Brep, EdgeId, FaceId};

pub use crate::offset::wall_room::ThickWall;

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::error::Failure;

    /// An offset not certified either way sends the shell on to the feature taken off, as one
    /// that folds does (solidcraft#35632 answers the first where it answered the second); an
    /// offset refused for a cause no narrow feature has does not.
    #[test]
    fn an_offset_not_certified_counts_as_a_thin_feature() {
        let face = FaceId::from_index(0);
        let refused = |why| {
            refused_for_a_thin_feature(
                &Failure::new("offset::thin_features::tests", why).into_error(),
            )
        };
        let distance = -1.0;
        assert!(refused(OffsetFailure::NotCertified { face, distance }));
        assert!(refused(OffsetFailure::Folds {
            face,
            distance,
            largest: 0.5,
            at: None
        }));
        assert!(!refused(OffsetFailure::ShellVoidsTouch {
            face,
            at: [0.0; 3]
        }));
    }
}
