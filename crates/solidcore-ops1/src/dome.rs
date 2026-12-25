// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `dome` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


pub use solidcore::error::dome::{DomeRefusal, DomeShape};

use solidcore::topology::Brep;

use crate::body::Body;
use crate::error::status;
use crate::history::{recorded_into, History, Made};
use crate::order::{self, Order};
use crate::session::with_body;
use crate::stitch::sew;
use crate::trim::remove_faces;
use crate::{Error, Result};
use solidcore::topology::brep::dome::dome_cap;
