// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::sweep::topology_sweep::*;

pub mod engine;
pub mod store;

use std::collections::BTreeMap;

use crate::error::sweep::{SweepFailure, SweepRecord};
use crate::error::{Result, SolidError};
use crate::topology::{BrepId, EdgeId, FaceId, RegionId, VertexId};

use crate::geom::tol::ZONE_TOL_3D;
