// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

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

pub(crate) use solidcore::error::fill::{FillFailure, FillSide};
pub(crate) use solidcore::prism::fill::{Contour, FillNote, FillOptions};
pub(crate) use solidcore::prism::measure::Interval;
pub(crate) use solidcore::prism::placement::LoopPlacement;
pub(crate) use solidcore::prism::profile::ProfileRefusal;
use crate::order::{self, Order};
use crate::{Error, Result};

pub use solidcore_record::projection::{PlanarPiece, PlanarSpline};
