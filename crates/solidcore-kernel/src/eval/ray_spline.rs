// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::ray_spline` has in this crate, besides all that the crates below have under this name.
#![allow(missing_docs)]

pub use ::solidcore_base::eval::ray_spline::*;
pub use ::solidcore_geometry1::eval::ray_spline::*;

use super::ray_tensor::{Control, Interval as I, ProofError, MAX_DEGREE};

pub use solidcore_nurbs::clamped::MAX_CONTROLS;
use solidcore_nurbs::clamped::MAX_KNOTS;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn hostile_trim_axes_and_grid_directions_are_checked() {
        let controls = vec![[I::point(1.0); 4]; 4];
        assert!(matches!(
            trim_parity(&controls, [I::UNIT; 2], [0.; 2], usize::MAX, 0, &mut 1000),
            Err(SplineError::InvalidSpline)
        ));
        let mut grid = Grid::new([2, 2], controls).unwrap();
        let mut axis = Axis::new(&[0., 0., 1., 1.], 2, &mut 1000).unwrap();
        assert!(matches!(
            axis.spans(&mut grid, usize::MAX, [0., 1.], &mut 1000),
            Err(SplineError::InvalidSpline)
        ));
        assert!(matches!(
            grid.copy_span([usize::MAX, 0], [1, 1], &mut [[I::ZERO; 4]]),
            Err(SplineError::InvalidSpline)
        ));
    }
}
