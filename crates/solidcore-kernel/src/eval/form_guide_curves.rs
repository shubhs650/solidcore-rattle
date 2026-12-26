// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::form_guide_curves` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::eval::form_guide_curves::*;
pub use ::solidcore_geometry2::eval::form_guide_curves::*;
pub use ::solidcore_geometry3::eval::form_guide_curves::*;

use super::{form, geometry::Curve, pcurve::insert_guide_knot};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn restriction_retains_rational_controls_and_original_conic_interval() {
        let source = Curve::Circle {
            frame: super::super::geometry::Frame {
                origin: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
            },
            radius: 3.0,
        };
        let range = [0.2_f64, 1.7_f64];
        let controls = source_curve(&source, range, &mut 4096).unwrap();
        assert_eq!(controls.len(), 2);
        for (control, parameter) in [
            (controls[0][0], range[0]),
            (*controls[1].last().unwrap(), range[1]),
        ] {
            let [x, y, z, w] = control;
            assert!((x / w - 3.0 * crate::math::det::cos(parameter)).abs() < 1e-12);
            assert!((y / w - 3.0 * crate::math::det::sin(parameter)).abs() < 1e-12);
            assert_eq!(z, 0.0);
        }
        assert!(source_curve(&source, range, &mut 32).is_err());
    }
}
