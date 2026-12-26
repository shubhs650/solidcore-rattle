// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `tangent` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::tangent::*;
pub use ::solidcore_ops3::tangent::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use solidcore::query::edge_turn::{convex_at, crease_closings, turn_at};
use solidcore::query::tangent_edge::{tangent_all_along, Tangency};
use solidcore::topology::edgeuse::{p1 as eu1, p3 as eu3};
use solidcore::topology::VertexId;
use solidcore::topology::{edge, face, vertex};
use solidcore::{Brep, EdgeId, FaceId, Kernel, SolidError};

use crate::session::with_body;
use crate::{Body, Error, Order, Result};

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)] // test helpers
pub mod tests {
pub use ::solidcore_ops1::tangent::tests::*;

#[allow(unused_imports)]
use ::solidcore::methods::*;

    use std::cell::Cell;

    use super::tangent_face_chain_ordered;
    use crate::sweep::{extrude, Curve, DraftCorner};

    /// A stadium's four walls as a sheet (extruded without caps): two flats and two half
    /// cylinders, each meeting the next across a smooth vertical edge, and eight one-face
    /// edges top and bottom. A pick of one wall joins the other three, and three faces join
    /// across three edges: the fourth vertical edge lies between two walls that have both
    /// joined, and a one-face edge has no face across it, so deciding any of those nine
    /// changes nothing. The walk once decided all twelve.
    #[test]
    fn a_face_walk_decides_only_the_edges_that_can_join_a_face() {
        let half_turn = std::f64::consts::FRAC_PI_2;
        let profile = [
            Curve::Line {
                start: [0.0, 0.0, 0.0],
                end: [20.0, 0.0, 0.0],
            },
            Curve::Arc {
                center: [20.0, 5.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                reference: [1.0, 0.0, 0.0],
                radius: 5.0,
                start: -half_turn,
                end: half_turn,
            },
            Curve::Line {
                start: [20.0, 10.0, 0.0],
                end: [0.0, 10.0, 0.0],
            },
            Curve::Arc {
                center: [0.0, 5.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                reference: [1.0, 0.0, 0.0],
                radius: 5.0,
                start: half_turn,
                end: 3.0 * half_turn,
            },
        ];
        let sheet = extrude(
            &profile,
            [0.0, 0.0, 1.0],
            4.0,
            0.0,
            DraftCorner::default(),
            false,
        )
        .unwrap();
        let (record, order) = sheet.to_record().unwrap();
        assert_eq!(record.faces.len(), 4);
        // SolidCraft's smooth-edge angle: half a degree
        let angle = 0.008_726_646_259_971_648;
        DECIDED.with(|n| n.set(0));
        let chain = tangent_face_chain_ordered(&sheet, &order, &[0], angle).unwrap();
        let decided = DECIDED.with(Cell::get);
        let mut members = chain.members.clone();
        members.sort_unstable();
        assert_eq!(members, vec![0, 1, 2, 3], "{chain:?}");
        assert!(chain.undecided.is_empty(), "{chain:?}");
        assert_eq!(decided, 3, "{chain:?}");
    }
}
