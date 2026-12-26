// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `tangent` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use solidcore::query::edge_turn::{convex_at, crease_closings, turn_at};
use solidcore::query::tangent_edge::{tangent_all_along, Tangency};
use solidcore::topology::edgeuse::{p1 as eu1, p3 as eu3};
use solidcore::topology::VertexId;
use solidcore::topology::{edge, face, vertex};
use solidcore::{Brep, EdgeId, FaceId, Kernel, SolidError};
use crate::Error;
use crate::Order;
use crate::Result;

#[cfg(feature = "test-support")]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)] // test helpers
pub mod tests {

#[allow(unused_imports)]
use ::solidcore::methods::*;

    use std::cell::Cell;

    thread_local! {
        /// Edges [`super::Smooth::of`] decided on this thread (not those it already knew).
        pub static DECIDED: Cell<usize> = const { Cell::new(0) };
    }
}
