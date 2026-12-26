// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p3` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_executive::p3::*;
pub use ::solidcore_blend2::blend::fillet_executive::p3::*;
pub use ::solidcore_blend3::blend::fillet_executive::p3::*;
pub use ::solidcore_blend6::blend::fillet_executive::p3::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use crate::blend::fillet_corner::p1::keeping_cause;
use crate::blend::fillet_executive::p1::ExecutiveObjects;
use crate::blend::fillet_executive::session::ball_regular::{BallCheck, BallStation};
use crate::blend::fillet_geom::p1::{FilStatus, FilletCornerType, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p5::RailsFit;
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::error::blend::{BlendFailure, SolverFailure};
pub use crate::error::blend::{FitKind, FitSize, NoRoomReason};
use crate::error::{Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::c_general;
use crate::geom::object::NotifyOperation;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{Point3, BIG_DOUBLE};
use crate::topology::proto_topology::p1::CopyBrepMap;

#[cfg(test)]
#[path = "p3_tests.rs"]
pub mod tests;
