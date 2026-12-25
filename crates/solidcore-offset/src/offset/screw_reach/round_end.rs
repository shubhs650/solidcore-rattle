// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::screw_reach::round_end` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::screw_reach::round_end::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{boxed, dot, norm, subtract, Kernel, Result, Surface, SurfaceKind, Vec3};
use crate::geom::axis2_placement::Axis2Placement;
use crate::surface::procedural_blend::{exact::circle_round_torus, BlendRef};
use solidcore_kernel::blend::fillet_section::interval::box3::scale;
use solidcore_kernel::blend::fillet_section::interval::Ivl;

use crate::surface::procedural_sweep::section_order::{unit_screw_axis, Affine, Flank};
use solidcore_kernel::blend::fillet_section::interval::sin_cos_certified;

#[cfg(test)]
pub mod tests {

    use super::inner_rail;

    #[test]
    fn rounded_thread_uses_the_cylinder_on_the_occupied_side() {
        let tolerance = 1e-8;
        assert_eq!(inner_rail(7.0, 5.0, 2.0, tolerance), Some(false));
        assert_eq!(inner_rail(3.0, 5.0, 2.0, tolerance), Some(true));
        assert_eq!(inner_rail(5.0, 5.0, 2.0, tolerance), None);
        assert_eq!(inner_rail(7.0 + 2.0 * tolerance, 5.0, 2.0, tolerance), None);
    }
}
