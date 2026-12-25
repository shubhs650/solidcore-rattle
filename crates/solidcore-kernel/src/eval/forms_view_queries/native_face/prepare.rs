// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::forms_view_queries::native_face::prepare` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::eval::forms_view_queries::native_face::prepare::*;
use super::{
    control, enclosure, spend, valid_controls, zip, HPoint, Interval, JoinBand, PreparedFace,
    Result, Tile, TrimEndpoint, TrimPiece, Vec3, MAX_CONTROLS, MAX_DEGREE, MAX_DEPTH,
};
use crate::eval::vec::VecExt;
use crate::eval::{spline::EvalSurface, SurfaceEval};
use std::collections::BTreeMap;

#[cfg(test)]
#[path = "tests.rs"]
pub mod tests;
