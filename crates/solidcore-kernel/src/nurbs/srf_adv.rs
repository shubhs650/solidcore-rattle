// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::srf_adv` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::nurbs::srf_adv::*;
pub use ::solidcore_geometry2::nurbs::srf_adv::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;

use crate::error::{nurbs::NurbsFailure, Result, SolidError};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn allocation_failures_and_degree_range_are_errors() {
        assert!(filled(usize::MAX, 0.0_f64, "t").is_err());
        // Byte counts past isize::MAX, so the reservation fails on every target; sizes
        // the OS merely cannot back (2^40 x 2^40) are granted lazily on macOS and the
        // zero fill then commits terabytes.
        assert!(grid(1 << 61, 1, 0.0_f64, "t").is_err());
        assert!(grid(1, 1 << 61, 0.0_f64, "t").is_err());
        assert_eq!(filled(3, 1.5_f64, "t").unwrap(), vec![1.5; 3]);
        assert_eq!(degree(DEGREE_RANGE_MAX, "t").unwrap(), DEGREE_RANGE_MAX);
        assert!(degree(DEGREE_RANGE_MAX + 1, "t").is_err());
    }
}
