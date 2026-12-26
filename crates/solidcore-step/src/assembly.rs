// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `assembly` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_step1::assembly::*;
pub use ::solidcore_step2::assembly::*;
pub use ::solidcore_step3::assembly::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, TAU};

use crate::kernel::{CurveEval, SurfaceEval};
use solidcore_ops::curve_gap::GapFace;
use solidcore_ops::pcurve::{self, EdgeUse, TrimEdge, TrimFace, TrimUse, Trims};
use solidcore_record::Vec3;
use solidcore_record::brep::{
    self, Brep, Curve as BCurve, Curve2, Edge, EdgeUseRef, Face, Frame, Loop, Natural, OrientedEdge, OrientedFace, Region, Shell,
    Surface as BSurface, Vertex,
};

use crate::geom::P3;
use crate::read::R;
use crate::topology::swept::Extent;
use solidcore::math::det;
pub mod reseam;
pub mod seams;
pub mod touching;
pub mod tracked;
pub mod walls;
pub mod wound;

#[cfg(test)]
#[path = "assembly_tests.rs"]
pub mod tests;
