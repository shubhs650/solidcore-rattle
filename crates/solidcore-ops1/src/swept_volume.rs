// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `swept_volume` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::BTreeMap;

use solidcore::sweep::swept_volume::{self as kernel, Characteristic, Reach, Refusal, Side};
use solidcore_record::brep::sweep::{SweepDefinition, SweepMap, SweepMotion};
use solidcore_record::brep::Budget;
use solidcore_record::brep::{
    Brep as Record, Curve2, Edge, Face, Frame, Loop, OrientedEdge, OrientedFace, Region, Shell,
    Surface,
};

use crate::body::Body;
use crate::face_surface::{Exact, FaceSurface};
use crate::split::{split_faces, Tool};
use crate::{Error, Result};

pub use solidcore::sweep::swept_volume::moves::Moves;
pub use solidcore::sweep::swept_volume::Motion;
