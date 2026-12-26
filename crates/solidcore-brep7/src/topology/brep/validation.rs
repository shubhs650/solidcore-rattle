// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::topology::brep::validation::*;
pub(crate) use ::solidcore_geometry1::topology::brep::validation::*;
pub(crate) use ::solidcore_brep1::topology::brep::validation::*;
pub(crate) use ::solidcore_brep2::topology::brep::validation::*;
pub(crate) use ::solidcore_brep3::topology::brep::validation::*;
pub(crate) use ::solidcore_brep4::topology::brep::validation::*;
pub(crate) use ::solidcore_brep5::topology::brep::validation::*;
pub(crate) use ::solidcore_brep6::topology::brep::validation::*;

pub mod assert_valid;
pub(crate) use assert_valid::standalone_curve_assert_valid;
pub(crate) mod pointers {
    pub(crate) use ::solidcore_brep1::topology::brep::validation::pointers::*;
    pub(crate) use ::solidcore_brep2::topology::brep::validation::pointers::*;
}
pub mod soundness;
pub(crate) mod spatial {
    pub(crate) use ::solidcore_geometry1::topology::brep::validation::spatial::*;
    pub(crate) use ::solidcore_brep1::topology::brep::validation::spatial::*;
}
pub(crate) mod wide_vertices {
    pub(crate) use ::solidcore_brep3::topology::brep::validation::wide_vertices::*;
    pub(crate) use ::solidcore_brep4::topology::brep::validation::wide_vertices::*;
}

pub(crate) use assert_valid::{assert_test_face34, edge_ends, edges_read_in_radial_order};
pub use assert_valid::assert_valid;
pub use assert_valid::assert_valid_scoped;
pub use assert_valid::check_brep;
pub use assert_valid::check_brep_full;
pub(crate) use assert_valid::check_brep_local;
pub use assert_valid::check_brep_scoped;
pub use assert_valid::check_brep_with_keys;
pub use assert_valid::check_brep_with_keys_scoped;
pub(crate) use assert_valid::curve_assert_valid;
pub(crate) use assert_valid::validate_and_update_tolerances;
pub(crate) use assert_valid::BrepCheck;
pub(crate) use assert_valid::CheckLevel;
pub(crate) use assert_valid::FailureClass;
pub(crate) use assert_valid::ToleranceGaps;
pub(crate) use assert_valid::ValidityScope;
pub(crate) use pointers::validate_geometry;
pub(crate) use pointers::{curve_clears, GROWTH_PAST_RATIO};
pub(crate) use pointers::{
    edge_tube_reaches, edge_tube_reaches_trimmed, validate_pointers, vertex_ball_reaches,
    PointerCheck,
};
pub(crate) use pointers::{validate_pointers_excluding, validate_pointers_traced};
pub(crate) use soundness::lost_manifold;
pub use soundness::soundness;
pub use soundness::standing;
pub use soundness::volume_sign;
pub(crate) use soundness::Soundness;
pub(crate) use soundness::Standing;
pub(crate) use wide_vertices::update_tolerances_after_boolean;

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId};
