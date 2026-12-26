// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::topology::brep::validation::*;

pub mod spatial;

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::math::UNDEF_DOUBLE;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
