// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::screw_reach` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::screw_reach::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

#[allow(unused_imports)]
use ::solidcore_blend::methods::*;
pub mod round_end;
pub(in crate::offset) use round_end::cap_contact;
pub mod rounded_seam;

use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::procedural_sweep::section_order::{
    cap_axial_motion, cap_box_parameters, cap_disk_parameters, cap_slab, parallel_cylinder_band,
    plane_clears_thread, screw_meridian, slab_cylinder_band, unit_screw_axis, Affine, Band, Flank,
};
use crate::surface::procedural_sweep::ScrewAxialLift;
use crate::surface::procedural_sweep::{
    screw_offset::ScrewOffsetSection, ProceduralSweep, ScrewMotion,
};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{Brep, FaceId};
use solidcore_kernel::blend::fillet_section::interval::box3::{boxed, dot, norm, subtract, Box3};
use solidcore_kernel::blend::fillet_section::interval::Ivl;
use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::TAU,
};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn sections_on_a_tilted_axis_keep_their_common_meridian() {
        let origin = Vec3::new(0.0, -1.7537542377575964e-15, 153.5840812163513);
        let axis = Vec3::new(0.0, -1.1418854244972904e-17, 1.0);
        let first = [
            Vec3::new(0.0, 10.125, 154.75),
            Vec3::new(0.0, 8.646835306586812, 153.8965812163513),
        ];
        let second = [
            Vec3::new(0.0, 8.646835306586812, 153.2715812163513),
            Vec3::new(0.0, 10.125, 152.4181624327026),
        ];
        let (radial, [unit, _]) =
            screw_meridian(origin, axis, &[first[0], first[1], second[0], second[1]]).unwrap();
        assert_eq!(radial, axis.cross(Vec3::X));
        let orthogonality = dot(boxed(axis.to_array()), unit);
        assert!(orthogonality.lo <= 0.0 && orthogonality.hi >= 0.0);

        let [a, b] = second;
        let outside = Vec3::new(1.0e-18, b.y, b.z);
        assert!(screw_meridian(origin, axis, &[first[0], first[1], a, outside]).is_none());
    }
}
