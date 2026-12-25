// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::topology::brep::validation::*;

pub mod assert_valid;
pub use assert_valid::standalone_curve_assert_valid;

pub use assert_valid::{assert_test_face34, edge_ends, edges_read_in_radial_order};
pub use assert_valid::check_brep_local;
pub use assert_valid::curve_assert_valid;
pub use assert_valid::validate_and_update_tolerances;
pub use assert_valid::BrepCheck;
pub use assert_valid::CheckLevel;
pub use assert_valid::FailureClass;
pub use assert_valid::ToleranceGaps;
pub use assert_valid::ValidityScope;
pub use pointers::validate_geometry;
pub use pointers::{curve_clears, GROWTH_PAST_RATIO};
pub use pointers::{
    edge_tube_reaches, edge_tube_reaches_trimmed, validate_pointers, vertex_ball_reaches,
    PointerCheck,
};
pub use pointers::{validate_pointers_excluding, validate_pointers_traced};
pub use soundness::lost_manifold;
pub use soundness::Soundness;
pub use soundness::Standing;
pub use wide_vertices::update_tolerances_after_boolean;

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId};
