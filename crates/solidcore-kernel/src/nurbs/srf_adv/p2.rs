// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::srf_adv::p2` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::nurbs::srf_adv::p2::*;

use crate::error::{nurbs::NurbsFailure, Result, SolidError};
use crate::math::Vec3;
use crate::nurbs::index::oob;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{float_op_is_bad, FloatOp};
use crate::nurbs::srf_basic::Surface;

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::nurbs::math::{CPoint, NOW};

    #[test]
    fn normal_derivs_of_a_plane_vanish() {
        let net = (0..=1)
            .map(|i| {
                (0..=1)
                    .map(|j| CPoint::new(f64::from(i), f64::from(j), 0.0, NOW))
                    .collect()
            })
            .collect();
        let s = Surface::new(
            net,
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
        )
        .unwrap();
        let nd = eval_pt_normal_deriv(&s, 0.3, 0.6, Side::Left, Side::Left).unwrap();
        for v in [nd.nu, nd.nv, nd.nuu, nd.nuv, nd.nvv] {
            assert_eq!(v.length(), 0.0);
        }
    }

    #[test]
    fn degenerate_normal_is_an_error() {
        let net = (0..=1)
            .map(|_| {
                (0..=1)
                    .map(|j| CPoint::new(0.0, f64::from(j), 0.0, NOW))
                    .collect()
            })
            .collect();
        let s = Surface::new(
            net,
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
        )
        .unwrap();
        let e = eval_pt_normal_deriv(&s, 0.3, 0.6, Side::Left, Side::Left);
        assert!(matches!(
            e,
            Err(ref e) if matches!(e.nurbs_failure(), Some(NurbsFailure::Numerical))
        ));
    }
}
