// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::wide_vertices` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::brep::validation::wide_vertices::*;

use super::assert_valid::{CheckLevel, ToleranceGaps};
use crate::error::{Result, SolidError};
use crate::geom::tol::LARGE_SMALL_SIZE_RATIO;
use crate::kernel::Kernel;
use crate::topology::brep::p1;
use crate::topology::{edge, Brep, EdgeId, VertexId};
use crate::Point3;

/// The tolerance update a boolean's result gets (`validate_and_update_tolerances` at level 2,
/// tolerances only grown), after [`centre_wide_vertices`].
///
/// # Errors
/// Those of [`centre_wide_vertices`] and [`super::assert_valid::validate_and_update_tolerances`].
pub fn update_tolerances_after_boolean(k: &mut Kernel, b: &mut Brep) -> Result<ToleranceGaps> {
    centre_wide_vertices(k, b)?;
    // (not upstream) the faces the update found clean on a body before are skipped
    super::assert_valid::update_tolerances_remembering(k, b, CheckLevel::Level2 as u8)
}
