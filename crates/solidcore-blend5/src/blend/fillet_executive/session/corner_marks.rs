// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::corner_marks` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::invalid;
use super::FilletObject;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeValue, Behavior, TagData};
use crate::topology::brep::p1;
use crate::topology::FaceId;

pub const OP: &str = "blend::fillet_executive::session::corner_marks";
