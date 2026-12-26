// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve_plane` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops2::curve_plane::*;

use solidcore::curve::plane_of::plane_of as kernel_plane_of;
use solidcore::geom::tol::{context_zone_tol_3d, SmallTopoType};
use solidcore_record::brep::{check_curve, Budget, Curve};

use crate::session::run;
use crate::{Error, Result};

#[cfg(test)]
pub mod tests {

    use super::*;

    fn spline(points: &[[f64; 3]]) -> Curve {
        Curve::Spline {
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            points: points.to_vec(),
        }
    }

    #[test]
    fn a_planar_spline_and_line_give_their_plane() {
        let wave = spline(&[
            [0.0, 0.0, 5.0],
            [10.0, 4.0, 5.0],
            [20.0, -3.0, 5.0],
            [30.0, 2.0, 5.0],
        ]);
        let line = Curve::Line {
            start: [30.0, 2.0, 5.0],
            end: [0.0, 0.0, 5.0],
        };
        let plane = plane_of(&[wave, line]).unwrap().unwrap();
        assert_eq!(plane.origin, [0.0, 0.0, 5.0]);
        assert!(plane.normal[2].abs() > 1.0 - 1e-15, "{:?}", plane.normal);
    }

    #[test]
    fn a_twisted_spline_or_collinear_lines_give_none() {
        let twisted = spline(&[
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 1.0],
        ]);
        assert_eq!(plane_of(&[twisted]), Ok(None));
        let a = Curve::Line {
            start: [0.0, 0.0, 0.0],
            end: [1.0, 1.0, 1.0],
        };
        let b = Curve::Line {
            start: [2.0, 2.0, 2.0],
            end: [5.0, 5.0, 5.0],
        };
        assert_eq!(plane_of(&[a, b]), Ok(None));
        assert_eq!(plane_of(&[]), Err(Error::Argument));
    }
}
