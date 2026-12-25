// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `lump` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::lump::*;

use solidcore::geom::vector3d::Vec3;
use solidcore::open_direction as k;

#[cfg(test)]
pub mod tests {

    use super::{stands, Bound};

    #[test]
    fn a_pin_short_of_its_top_falls_and_whole_stands() {
        let (wall, top, base) = (
            Bound::Axis { a: [0.0, 0.0, 1.0] },
            Bound::Plane { n: [0.0, 0.0, 1.0] },
            Bound::Base { n: [0.0, 0.0, 1.0] },
        );
        assert!(stands(&[wall, top, base], 1e-9));
        assert!(!stands(&[wall, base], 1e-9));
        assert!(stands(&[Bound::Closed, base], 1e-9));
    }
}
