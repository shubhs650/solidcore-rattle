// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::cancel` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::offset_executive::cancel::*;
pub use ::solidcore_offset2::offset::offset_executive::cancel::*;
pub use ::solidcore_offset3::offset::offset_executive::cancel::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use super::attributes;
use super::p1::OffsetExecutive;
use super::p2::OffsetNotifications;
use crate::blend::feature_executive::copy_faces_carrying;
use crate::boolean::api_brep::{boolean_2d, Boolean2d, Boolean2dOutcome};
use crate::error::offset::OffsetFailure;
use crate::error::{EntityRef, Failure, Result, SolidError};
use crate::geom::tol::USE_DEFAULT;
use crate::kernel::Kernel;
use crate::math::{max2, Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::{p1 as bp1, p3 as bp3, p5 as bp5};
use crate::topology::edge::{NotificationStores, NotifyState};
use crate::topology::face::p2 as face2;
use crate::topology::shell::ShellMembers;
use crate::topology::{loopuse, Brep, FaceId, FaceuseId};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::math::det;

    fn plane(id: u32, x: f64, normal_x: f64) -> PlanarFace {
        PlanarFace {
            id: FaceId::from_index(id),
            origin: Point3::new(x, 0.0, 0.0),
            normal: Vec3::new(normal_x, 0.0, 0.0),
        }
    }

    #[test]
    fn opposite_planes_cancel_only_within_the_booleans_bound() {
        let near = det::powi(2f64, 30);
        let gap = det::powi(2f64, -20);
        let tolerance = 1e-7;
        // Within the roundoff cutoff at this magnitude, but beyond twice the tolerance.
        assert!(!opposite(
            plane(1, near, 1.0),
            plane(2, near + gap, -1.0),
            tolerance
        ));
        assert!(opposite(
            plane(1, near, 1.0),
            plane(2, near, -1.0),
            tolerance
        ));
        assert!(!opposite(plane(1, 0.0, 1.0), plane(2, 1.0, 1.0), tolerance));
    }
}
