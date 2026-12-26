// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_ops1::prism::*;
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

use crate::body::Contract;
use crate::body::{finish, Body, Expect};
use crate::order::{self, Order};
use crate::session::{read_body, run, run_on, Answer};
use crate::{Error, Result};

/// A uniform prism along a plane's normal, as [`prism_section`] proves it.
#[derive(Clone, Debug, PartialEq)]
pub struct PrismSection {
    /// The level of its bottom cap above the plane.
    pub lo: f64,
    /// The level of its top cap (`lo < hi`).
    pub hi: f64,
    /// Its section, exact: lines and arcs, the outer loop counter-clockwise, the holes clockwise.
    pub region: Region2,
    /// How far the levels and section may be off the body's caps, including frame conversion.
    pub tolerance: f64,
    /// An enclosure of its volume.
    pub volume: Interval,
}

impl Answer for PrismSection {}

pub(crate) use solidcore_record::projection::{PlanarPiece, PlanarSpline};

/// Edges read in a plane, with the tolerance they were read to.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarEdges {
    /// How far a piece read as a line or arc may lie from its edge (mm).
    pub tolerance: Option<f64>,
    /// Each edge's pieces, `None` for one not read exactly in a plane parallel to the plane.
    pub pieces: Vec<Option<Vec<PlanarPiece>>>,
}

impl Answer for PlanarEdges {}

/// A planar face of a body lying in a plane, as [`planar_faces_on`] reads it.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarFaceOn {
    /// The face's index in the body's record.
    pub face: usize,
    /// The face's outward unit normal.
    pub outward: Vec3,
    /// The face as regions in the plane's coordinates, holes included.
    pub regions: Vec<Region2>,
}

impl Answer for Vec<PlanarFaceOn> {}
impl Answer for Vec<Region2> {}
