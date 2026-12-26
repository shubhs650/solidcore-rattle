// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `form_clearance` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeMap;

use solidcore::form_clearance as kernel;
use solidcore::form_limit::ControlCage;
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::Vec3;
use crate::Result;

pub(crate) use kernel::{raise::Raises, Answer, Want, Why, MAX_LOOKS};
