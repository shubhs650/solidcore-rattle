// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::screw_reach::rounded_seam` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::screw_reach::rounded_seam::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{boxed, dot, subtract, Box3};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::surface::procedural_blend::exact::circle_round_torus;
use crate::surface::procedural_sweep::section_order::thread_cap_corner;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::seam_turn::{join_split_ends, turn_seam, turned_by};
use crate::topology::brep::{p1 as brep1, p3 as brep3, p4 as brep4};
use crate::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};

pub mod inner_rail;

#[cfg(test)]
pub mod tests {

    use super::{boxed, clears_ray, Box3, Vec3};
    fn xy(x: f64, y: f64) -> Box3 {
        boxed(Vec3::new(x, y, 0.0).to_array())
    }

    #[test]
    fn one_flank_crosses_the_quarter_ray_but_both_clear_the_opposite_cut() {
        let reach = 1e-4;
        let quarter = Vec3::Y;
        let front = Vec3::X;
        let first = [xy(3.0, 3.0), xy(-2.0, 4.0)];
        let other = [xy(5.0, -0.5), xy(4.0, 3.0)];
        assert!(!clears_ray(first, quarter, front, reach));
        assert!(clears_ray(other, quarter, front, reach));
        assert!(clears_ray(first, -front, quarter, reach));
        assert!(clears_ray(other, -front, quarter, reach));
        assert!(!clears_ray(
            [xy(-5.0, 1.0), xy(-4.0, -2.0)],
            -front,
            quarter,
            reach
        ));
    }

    #[test]
    fn the_cut_needs_clearance_beyond_the_zone_at_both_ends() {
        let tolerance = 0.125;
        let cut = Vec3::Y;
        for x in [tolerance / 2.0, tolerance] {
            assert!(!clears_ray(
                [xy(x, 3.0), xy(2.0, 3.0)],
                cut,
                Vec3::X,
                tolerance
            ));
        }
        assert!(clears_ray(
            [xy(2.0 * tolerance, 3.0), xy(2.0, 3.0)],
            cut,
            Vec3::X,
            tolerance
        ));
        assert!(clears_ray(
            [xy(-5.0, -2.0), xy(5.0, -2.0)],
            cut,
            Vec3::X,
            tolerance
        ));
        assert!(!clears_ray(
            [xy(0.0, 3.0), xy(0.0, 5.0)],
            cut,
            Vec3::X,
            tolerance
        ));
    }
}
