// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::topology::brep::validation::*;
pub use ::solidcore_geometry1::topology::brep::validation::*;
pub use ::solidcore_brep1::topology::brep::validation::*;
pub use ::solidcore_brep2::topology::brep::validation::*;
pub use ::solidcore_brep3::topology::brep::validation::*;
pub use ::solidcore_brep4::topology::brep::validation::*;
pub use ::solidcore_brep5::topology::brep::validation::*;
pub use ::solidcore_brep6::topology::brep::validation::*;
pub use ::solidcore_brep7::topology::brep::validation::*;

pub mod assert_valid;
pub mod crossing;
pub(crate) use assert_valid::standalone_curve_assert_valid;
pub mod pointers;
pub mod soundness {
    pub use ::solidcore_brep5::topology::brep::validation::soundness::*;
    pub use ::solidcore_brep7::topology::brep::validation::soundness::*;
}
pub mod spatial;
pub mod wide_vertices;

pub(crate) use assert_valid::{assert_test_face34, edge_ends, edges_read_in_radial_order};
pub use assert_valid::{
    assert_valid, assert_valid_scoped, check_brep, check_brep_full, check_brep_local,
    check_brep_scoped, check_brep_with_keys, check_brep_with_keys_scoped, curve_assert_valid,
    validate_and_update_tolerances, BrepCheck, CheckLevel, FailureClass, ToleranceGaps,
    ValidityScope,
};
pub use pointers::validate_geometry;
pub(crate) use pointers::{curve_clears, GROWTH_PAST_RATIO};
pub use pointers::{
    edge_tube_reaches, edge_tube_reaches_trimmed, validate_pointers, vertex_ball_reaches,
    PointerCheck,
};
pub(crate) use pointers::{validate_pointers_excluding, validate_pointers_traced};
pub use soundness::lost_manifold;
pub use soundness::{soundness, standing, volume_sign, Soundness, Standing};
pub use wide_vertices::update_tolerances_after_boolean;

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId};
