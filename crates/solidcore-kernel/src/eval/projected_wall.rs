// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::projected_wall` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::eval::projected_wall::*;

use std::f64::consts::{PI, TAU};

use super::vec::VecExt;
use super::{Curve, CurveEval, Frame, Surface, SurfaceEval};
use crate::math::{det, Vec3};

#[cfg(test)]
pub mod tests {

    use super::*;

    fn over_xy(curve: &Curve, interval: [f64; 2]) -> Option<ProjectedWall> {
        let heights = height_extrema(curve, interval, Vec3::ZERO, Vec3::Z)?;
        wall(curve, interval, Vec3::ZERO, Vec3::Z, heights, 1e-5)
    }

    #[test]
    fn a_wall_may_end_at_the_floor_but_cannot_cross_it() {
        let line = |last| Curve::Line {
            start: [-1.0, 0.0, 0.75],
            end: [1.0, 0.0, last],
        };
        assert!(over_xy(&line(0.0), [0.0, 1.0]).is_some());
        assert!(over_xy(&line(-0.5), [0.0, 1.0]).is_none());
    }

    #[test]
    fn a_round_wall_checks_lateral_offset_as_well_as_height_variation() {
        let circle = |tilt| Curve::Circle {
            frame: Frame {
                origin: [0.0, 0.0, 0.5],
                x_axis: [det::cos(tilt), 0.0, -det::sin(tilt)],
                y_axis: [0.0, 1.0, 0.0],
            },
            radius: 0.01,
        };
        let aligned = over_xy(&circle(0.0), [0.0, TAU]).unwrap();
        assert!(matches!(aligned.surface, Surface::Cylinder { .. }));
        assert!(over_xy(&circle(0.0005), [0.0, TAU]).is_none());
    }

    #[test]
    fn a_wall_arc_uses_its_exact_peak_and_cannot_turn_back_in_projection() {
        let circle = Curve::Circle {
            frame: Frame {
                origin: [0.0, 0.0, 3.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 0.0, 1.0],
            },
            radius: 2.0,
        };
        let interval = [0.02, PI + 0.02];
        let [_, [t, high]] = height_extrema(&circle, interval, Vec3::ZERO, Vec3::Z).unwrap();
        assert!((t - PI / 2.0).abs() < 1e-14 && (high - 5.0).abs() < 1e-14);
        assert!(over_xy(&circle, [0.02, PI]).is_some());
        assert!(over_xy(&circle, interval).is_none());
    }
}
