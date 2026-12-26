// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) mod corner {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::corner::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::corner::*;
}
pub(crate) mod geometry {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::geometry::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::geometry::*;
}
pub mod live;

use super::invalid;
use super::Attribute;
use super::AttributeHandle;
use super::AttributeStore;
use super::Behavior;
use super::Brep;
use super::EdgeId;
use super::EntityRef;
use super::ErrorInfo;
use super::FaceId;
use super::FilletBody;
use super::FilletBrep;
use super::FilletCorner;
use super::FilletObject;
use super::Kernel;
use super::Result;
use super::SolverObject;
use crate::blend::fillet_executive::topology_changes::TopologyChangesAccess;
use crate::blend::fillet_geom::p1::{FaceDomains, SplitHints};
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::geom::attribute::ObjectKey;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
