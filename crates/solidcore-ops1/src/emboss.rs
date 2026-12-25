// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `emboss` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::eval::SurfaceEval;
use solidcore_record::brep::{Brep, Loop};
use solidcore_record::Vec3;

use solidcore::query::api_queries::face_internal_point;

use crate::body::Body;
use crate::error::{Error, Result};
use crate::query::Query;
use crate::session::with_body;

pub use cad_geom::emboss_patch::{patch_outline, picked_pieces};
