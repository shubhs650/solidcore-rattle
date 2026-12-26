// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub use ::solidcore_ops1::prism::*;
pub use ::solidcore_ops2::prism::*;
pub use ::solidcore_ops3::prism::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::blend::fillet_section::interval::Ivl;
use solidcore::boolean::api_brep::{boolean_2d, boolean_2d_with_edge_history, Boolean2dOutcome};
use solidcore::boolean::edge_history::{BoundaryHistory, EdgeSources};
use solidcore::error::Reason;
use solidcore::eval::Frame;
use solidcore::kernel::{Kernel, Tolerances};
use solidcore::primitive::api_trim_ops::{create_planar_faces, create_planar_faces_with_edges};
use solidcore::primitive::primitive_creation::Boolean2d;
use solidcore::prism::{
    bridge, extrude, fill, measure, profile as kp, reach, read, section, sheet,
};
use solidcore::topology::EdgeId;
use solidcore::Brep;
use solidcore_convert as convert;
use solidcore_record::{
    BoundaryLoop, InputBoundary, Loop2, Plane, Region2, RegionWithHistory, Seg2, Vec2, Vec3,
};

pub use solidcore::error::fill::{FillFailure, FillSide};
pub use solidcore::prism::fill::{Contour, FillNote, FillOptions};
pub use solidcore::prism::measure::Interval;
pub use solidcore::prism::placement::LoopPlacement;
pub use solidcore::prism::profile::ProfileRefusal;

use crate::body::Contract;
use crate::body::{finish, Body, Expect};
use crate::boolean::{union_all_with, BooleanOp};
use crate::order::{self, Order};
use crate::session::{read_body, run, run_on, Answer};
use crate::{Error, Result};

pub use solidcore_record::projection::{PlanarPiece, PlanarSpline};

#[cfg(test)]
pub mod grouping_tests {

#[allow(unused_imports)]
use ::solidcore::methods::*;

    use super::*;

    fn square(x: f64, size: f64) -> cad_geom::Aabb3 {
        cad_geom::Aabb3 {
            min: Vec3::new(x, 0.0, 0.0),
            max: Vec3::new(x + size, size, 0.0),
        }
    }

    #[test]
    fn coincident_boxes_use_one_sweep_representative() {
        let mut boxes = vec![square(0.0, 1.0); 50_000];
        boxes.push(square(0.5, 1.0));
        boxes.push(square(10.0, 1.0));
        let groups = groups_of_meeting(&boxes);
        assert!(groups.iter().take(50_001).all(|g| *g == groups[0]));
        assert_ne!(groups[50_001], groups[0]);
    }
}
