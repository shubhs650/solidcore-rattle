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
use crate::{Error, Result};

pub(crate) use solidcore::sweep::swept_volume::moves::Moves;
pub(crate) use solidcore::sweep::swept_volume::Motion;
