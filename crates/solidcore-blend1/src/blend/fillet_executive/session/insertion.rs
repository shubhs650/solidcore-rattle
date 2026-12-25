// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
pub mod curves;
pub mod geometry;

use super::Attribute;
use super::AttributeHandle;
use super::AttributeStore;
use super::Behavior;
use super::Brep;
use super::EdgeId;
use super::EntityRef;
use super::FaceId;
use super::FilletBody;
use super::Kernel;
use super::Result;
use crate::blend::fillet_geom::p1::{FaceDomains, SplitHints};
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::geom::attribute::ObjectKey;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
