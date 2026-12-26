// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface_intersection` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::intersect::patch as kpatch;
use solidcore::surface::surface::p2::TsectCurveType;
use solidcore_record::brep::{Curve, Curve2};

use crate::error::INVALID_INPUT;
use crate::{Error, Result};

pub(crate) use solidcore::intersect::patch::{Method, PatchSpec, TouchPoint};
