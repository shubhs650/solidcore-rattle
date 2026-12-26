// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `form_pipe` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::form_cage::{record_cage, CageGeometry};
use solidcore::form_pipe as kernel;
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::Vec3;

pub(crate) use kernel::{JOIN_TOLERANCE, MAX_PATHS, MAX_PATH_SAMPLES};
