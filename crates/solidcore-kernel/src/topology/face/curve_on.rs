// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::curve_on` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::topology::face::curve_on::*;
pub use ::solidcore_brep8::topology::face::curve_on::*;

use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionType;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::query::brep::BrepFaceServices;
use crate::topology::brep_cache::CacheObject;
use crate::topology::face::{p1, p2};
use crate::topology::{Brep, FaceId};

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::indexing_slicing)]
pub mod tests {

    use super::*;
    use crate::curve::line::Line;
    use crate::math::Point3;
    use crate::primitive::api_primitives::create_box;
    use crate::topology::brep::p1 as brep1;

    /// The faces of a 10 by 20 by 30 box at the origin that the segment `p` to `q` lies on.
    fn faces_holding(p: [f64; 3], q: [f64; 3]) -> usize {
        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 10.0, 20.0, 30.0).unwrap();
        let line = Curve::from(
            Line::create_line_segment(
                3,
                Point3::new(p[0], p[1], p[2]),
                Point3::new(q[0], q[1], q[2]),
                None,
            )
            .unwrap(),
        );
        let interval = line.natural_interval();
        brep1::faces(&b, None)
            .unwrap()
            .into_iter()
            .filter(|f| curve_lies_on_face(&k, &mut b, *f, &line, interval, 1.0e-6).unwrap())
            .count()
    }

    #[test]
    fn a_segment_across_a_face_lies_on_that_face_only() {
        assert_eq!(faces_holding([2.0, 3.0, 30.0], [8.0, 15.0, 30.0]), 1);
        assert_eq!(faces_holding([0.0, 5.0, 10.0], [0.0, 15.0, 20.0]), 1);
    }

    #[test]
    fn a_segment_off_the_surface_or_past_the_trim_lies_on_no_face() {
        assert_eq!(
            faces_holding([2.0, 3.0, 29.0], [8.0, 15.0, 29.0]),
            0,
            "inside the box"
        );
        assert_eq!(
            faces_holding([2.0, 3.0, 31.0], [8.0, 15.0, 31.0]),
            0,
            "above the box"
        );
        assert_eq!(
            faces_holding([-5.0, 3.0, 30.0], [8.0, 15.0, 30.0]),
            0,
            "on the top's plane, running past its edge"
        );
        assert_eq!(
            faces_holding([2.0, 3.0, 29.0], [8.0, 15.0, 30.0]),
            0,
            "tilted off the top"
        );
    }

    #[test]
    fn a_tolerance_that_is_not_positive_is_refused() {
        let mut k = Kernel::default();
        let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 1.0, 1.0, 1.0).unwrap();
        let line = Curve::from(
            Line::create_line_segment(
                3,
                Point3::new(0.2, 0.2, 1.0),
                Point3::new(0.8, 0.8, 1.0),
                None,
            )
            .unwrap(),
        );
        let f = brep1::faces(&b, None).unwrap()[0];
        assert!(curve_lies_on_face(&k, &mut b, f, &line, line.natural_interval(), 0.0).is_err());
    }
}
