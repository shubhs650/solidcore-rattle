// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::touching_rails` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::fillet_executive::session::touching_rails::*;
pub use ::solidcore_blend6::blend::fillet_executive::session::touching_rails::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::{invalid, FilletObject, SessionObjects};
use crate::blend::fillet_geom::p1::{FilletEdgeType, FilletGeomId, FilletGeomType};
use crate::curve::curve::Curve;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::topology::{EdgeId, FaceId};

#[cfg(test)]
pub mod tests {

    use super::pieces_between;
    use crate::math::Point3;

    /// A rail along x from 0 to 10, its parameter its x.
    fn at(x: f64) -> (f64, Point3) {
        (x, Point3::new(x, 0.0, 0.0))
    }

    fn spans(pieces: &[crate::geom::extent1d::Extent1d]) -> Vec<(f64, f64)> {
        pieces.iter().map(|p| (p.min(), p.max())).collect()
    }

    /// A touch nearer the rail's end than the stitch keeps is not split at, so no sliver is
    /// left at the end (#35676); one near its start, or near the last split, neither.
    #[test]
    fn no_piece_is_shorter_than_the_stitch_keeps() {
        let ends = [at(0.0), at(10.0)];
        let one_point = 0.2;
        assert_eq!(
            spans(&pieces_between(ends, &[at(4.0), at(9.9)], one_point)),
            vec![(0.0, 4.0), (4.0, 10.0)]
        );
        assert_eq!(
            spans(&pieces_between(
                ends,
                &[at(0.1), at(4.0), at(4.15), at(7.0)],
                one_point
            )),
            vec![(0.0, 4.0), (4.0, 7.0), (7.0, 10.0)]
        );
        // a touch past the stitch's reach of the end still splits
        assert_eq!(
            spans(&pieces_between(ends, &[at(9.7)], one_point)),
            vec![(0.0, 9.7), (9.7, 10.0)]
        );
        // only touches at the ends: one piece, nothing to split
        assert_eq!(
            spans(&pieces_between(ends, &[at(9.95)], one_point)),
            vec![(0.0, 10.0)]
        );
    }
}
