// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::band_islands` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::band_islands::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use crate::blend::chamfer_side::wedge_at_middle;
use crate::error::{EntityRef, Result};
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::mass::integrator::properties::region_material;
use crate::math::{Point3, Vec3};
use crate::query::api_queries::{
    edge_closest_point, face_internal_point, face_normal_at_edge, face_normal_at_point,
};
use crate::query::brep::BrepClassifier;
use crate::topology::{edge, Brep, EdgeId, FaceId};

#[cfg(test)]
pub mod tests {

    use super::{band_width, probe_step, radius_of_chord};

    /// A twentieth of the depth, clear of the far face's zone where that is too little, and
    /// never past the middle.
    #[test]
    fn a_shallow_islands_probe_stands_clear_of_its_far_face() {
        let zone = 0.01;
        for (depth, step) in [(4.0, 0.2), (0.2, 0.02), (0.1, 0.02), (0.03, 0.015)] {
            assert!((probe_step(depth, zone) - step).abs() < 1e-12, "{depth}");
        }
    }

    #[test]
    fn a_square_edges_band_is_its_radius_wide() {
        let w = band_width(3.0, std::f64::consts::FRAC_PI_2);
        assert!((w - 3.0).abs() < 1e-12, "{w}");
    }

    /// A chord across rails `d` from an edge, whose faces meet at `pi - wedge` inside the part, is
    /// `2 d cos(wedge / 2)` wide (the triangle's base): its round's band is `d` wide.
    #[test]
    fn a_chords_round_has_its_rails_at_the_chords_ends() {
        for degrees in [30.0_f64, 60.0, 90.0, 120.0, 150.0] {
            let wedge = degrees.to_radians();
            let d = 3.0;
            let chord = 2.0 * d * crate::math::det::cos(wedge / 2.0);
            let w = band_width(radius_of_chord(chord, wedge), wedge);
            assert!((w - d).abs() < 1e-12, "{degrees}: {w}");
        }
    }
}
