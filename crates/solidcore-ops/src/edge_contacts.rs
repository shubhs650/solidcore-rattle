// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `edge_contacts` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::edge_contacts::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::HashMap;

use solidcore::query::edge_contacts::{self as q, SideEdge};
use solidcore::topology::{EdgeId, FaceId};
use solidcore::{Point3, Vec3};

use crate::body::Body;
use crate::order::Order;
use crate::session::with_body;
use crate::{Error, Result};

#[cfg(test)]
#[path = "edge_contacts_tests.rs"]
pub mod tests;
