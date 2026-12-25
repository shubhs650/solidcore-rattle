// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::bspline_coincide::exact_rat` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::surface::bspline_coincide::exact_rat::*;

use core::cmp::Ordering;

use super::try_vec;

#[cfg(test)]
#[allow(clippy::unwrap_used)]
pub mod tests {

    use super::*;

    #[test]
    fn bernstein_contact_includes_a_zero_endpoint_and_resists_rescaling() {
        // With the bound subtracted the numerator is 3x(x-1)².
        // Moving the negative coefficient one representable step crosses it.
        for power in [-600, 0, 600] {
            let scale = crate::math::det::powi(2., power);
            let below = f64::from_bits((-scale).to_bits() + 1);
            for (middle, inside) in [(-scale, true), (below, false)] {
                let (a, b, c, d) = (scale, 2. * scale, middle, 4. * scale);
                assert_eq!(cubic_at_least([a, b, c, d], scale), inside);
                assert_eq!(cubic_at_least([d, c, b, a], scale), inside);
            }
        }
        assert!(!cubic_at_least([0., 0., -1., 1.], 0.));
        assert!(!cubic_at_least([1., -1., 0., 0.], 0.));
    }

    #[test]
    fn exact_rat_handles_extreme_gauges_and_tiny_shifts() {
        let big = ExactRat::from_f64(crate::math::det::powi(2.0, 600)).unwrap();
        let small = ExactRat::from_f64(crate::math::det::powi(2.0, -600)).unwrap();
        assert_eq!(big.mul(&small).unwrap(), ExactRat::one());
        assert!(big.sub(&big).unwrap().is_zero());

        let a = ExactRat::from_f64(1000.0).unwrap();
        let shift = crate::math::det::powi(2.0, -38);
        let b = ExactRat::from_f64(1000.0 + shift).unwrap();
        let diff = b.sub(&a).unwrap();
        assert!(!diff.is_zero());
        assert_eq!(diff, ExactRat::from_f64(shift).unwrap());
    }

    #[test]
    fn exact_rat_matches_i128_arithmetic() {
        let vals = [
            0.0,
            1.0,
            -1.0,
            0.5,
            -0.375,
            16384.0,
            1e-10,
            1e10,
            0.3,
            1.0 / 3.0,
        ];
        for &a in &vals {
            let ra = ExactRat::from_f64(a).unwrap();
            assert!((ra.to_f64_approx() - a).abs() <= 1e-15 * a.abs().max(1.0));
            for &b in &vals {
                let rb = ExactRat::from_f64(b).unwrap();
                let sum = ra.add(&rb).unwrap();
                assert_eq!(sum.sub(&rb).unwrap(), ra);
                assert_eq!(ra.add(&rb).unwrap(), rb.add(&ra).unwrap());
                assert_eq!(ra.mul(&rb).unwrap(), rb.mul(&ra).unwrap());
                if !rb.is_zero() {
                    assert_eq!(ra.mul(&rb).unwrap().div(&rb).unwrap(), ra);
                }
                assert_eq!(ra.cmp_val(&rb).unwrap(), a.total_cmp(&b));
            }
        }
    }
}
