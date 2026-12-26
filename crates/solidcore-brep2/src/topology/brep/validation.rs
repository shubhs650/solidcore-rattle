// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::topology::brep::validation::*;
pub(crate) use ::solidcore_geometry1::topology::brep::validation::*;
pub(crate) use ::solidcore_brep1::topology::brep::validation::*;

pub mod assert_valid;
pub use assert_valid::standalone_curve_assert_valid;
pub mod pointers;
pub(crate) mod spatial {
    pub(crate) use ::solidcore_geometry1::topology::brep::validation::spatial::*;
    pub(crate) use ::solidcore_brep1::topology::brep::validation::spatial::*;
}

pub use assert_valid::edge_ends;
pub(crate) use pointers::validate_geometry;
pub(crate) use pointers::{curve_clears, GROWTH_PAST_RATIO};
pub(crate) use pointers::edge_tube_reaches;
pub(crate) use pointers::edge_tube_reaches_trimmed;
pub use pointers::validate_pointers;
pub use pointers::vertex_ball_reaches;
pub(crate) use pointers::PointerCheck;
pub use pointers::{validate_pointers_excluding, validate_pointers_traced};

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId};
