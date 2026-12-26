// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::on_face` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::blend::blend_corner::on_face::*;
pub use ::solidcore_geometry7::blend::blend_corner::on_face::*;
pub use ::solidcore_geometry10::blend::blend_corner::on_face::*;

use std::borrow::Cow;
use std::collections::VecDeque;

use cad_geom::interval::{round_up, Ivl};

use crate::blend::blend_setback::SpringCurve;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::extent3d::Extent3d;
use crate::geom::vector3d::sqrt;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};

#[cfg(test)]
pub mod tests {

    use super::*;

    /// A quarter circle of radius `r` about `(cx, cy)` in z = 0, from angle 0 to 90 degrees:
    /// the rational quadratic with middle weight `cos 45`.
    fn quarter(cx: f64, cy: f64, r: f64) -> Vec<Hom> {
        let w = 0.5f64.sqrt();
        vec![
            [cx + r, cy, 0.0, 1.0],
            [(cx + r) * w, (cy + r) * w, 0.0, w],
            [cx, cy + r, 0.0, 1.0],
        ]
    }

    /// A segment from `a` to `b`, degree 1.
    fn segment(a: [f64; 3], b: [f64; 3]) -> Vec<Hom> {
        vec![[a[0], a[1], a[2], 1.0], [b[0], b[1], b[2], 1.0]]
    }

    #[test]
    fn a_segment_near_a_circle_is_clear_by_more_than_the_gap_and_near_within_it() {
        let k = Kernel::default();
        let arc = vec![quarter(0.0, 0.0, 10.0)];
        // the line x + y = c outside the circle is closest to the arc at 45 degrees, c / sqrt 2
        // - 10 away, and runs along it within twice that for a hundredth of a turn
        let c = 2.0f64.sqrt() * (10.0 + 1e-3);
        let chord = segment([c, 0.0, 0.0], [0.0, c, 0.0]);
        assert_eq!(
            clear_of(&k, &chord, &arc, 0.9e-3).unwrap(),
            Clearance::Clear
        );
        assert_eq!(clear_of(&k, &chord, &arc, 1.1e-3).unwrap(), Clearance::Near);
        // inside it, crossing it twice: near at any gap
        let c = 2.0f64.sqrt() * (10.0 - 1e-3);
        let chord = segment([c, 0.0, 0.0], [0.0, c, 0.0]);
        assert_eq!(clear_of(&k, &chord, &arc, 0.0).unwrap(), Clearance::Near);
    }

    #[test]
    fn pieces_far_apart_are_clear_at_once_and_a_bad_weight_is_near() {
        let k = Kernel::default();
        let far = vec![quarter(100.0, 0.0, 1.0)];
        let chord = segment([0.0, 0.0, 0.0], [1.0, 1.0, 0.0]);
        assert_eq!(clear_of(&k, &chord, &far, 1e-6).unwrap(), Clearance::Clear);
        let mut bad = quarter(100.0, 0.0, 1.0);
        bad[1][3] = 0.0;
        assert_eq!(clear_of(&k, &chord, &[bad], 1e-6).unwrap(), Clearance::Near);
    }
}
