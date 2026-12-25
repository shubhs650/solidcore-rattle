// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::refined_net::cubic` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::surface::procedural_sweep::refined_net::cubic::*;

use super::{atan, bad, Ivl, Result};
use crate::blend::fillet_section::interval::{sin_cos_certified, tan_certified};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn cubic_lift_matches_the_screw_at_both_ends() {
        let tau = Ivl::from(0.2);
        let left = Ivl::from(0.2);
        let right = Ivl::from(0.6);
        let parent = Ivl::from(0.7);
        let rise = Ivl::from(-0.9);
        let two = Ivl::from(2.0);
        let ([first, _, _, last], _) = subarc(left, right, parent, tau, rise).unwrap();
        for (u, column) in [(left, first), (right, last)] {
            let expected = rise * (parent + two * atan(tau * (two * u - Ivl::from(1.0))));
            assert!((column.lift / column.weight - expected).mag() < 1e-12);
        }
    }
}
