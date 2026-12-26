// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep1::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::*;

pub mod brep;
pub(crate) mod edge {
    pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::edge::*;
    pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::edge::*;
}
pub mod face;
pub(crate) mod seams {
    pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::seams::*;
    pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::seams::*;
}
pub use face::assert_test_face34;

pub(crate) use edge::edge_ends;

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::{
    object_info, validate_pointers_excluding, validate_pointers_traced, Object, PointerCheck,
    UV_TRIM_SPACE,
};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::{
    obj_type_string, AssertArray, AssertReport, ObjectKey, ReportSpec,
};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, FaceId, NamingScheme};

pub use brep::ToleranceGaps;

/// `SmBrep::ValidateAndUpdateTolerances(bValidateOnly, rbTolerancesViolatedOrUpdated,
/// .., pAList, eTestLevel)`: for every face's upward-faceuse edge use (an edge use and
/// its mate once) the vertex/edge and vertex/face gaps at both ends and the edge/face
/// gap. Unless `validate_only`, a vertex with a gap over half its tolerance (not upstream,
/// WR-679: upstream takes the whole tolerance) is grown to twice its larger gap, and an
/// edge with an edge/face gap over its tolerance is grown (with its vertices) to twice the
/// gap when the gap is under the B-rep's box diagonal / 800; tolerances only grow. The
/// gaps still over half the vertex tolerance (tests 0-3) or over the edge tolerance (test
/// 4) are then reported into `reports` (list 2 of `SmBrep`, about the edge use) at
/// `level` (0..4), in native order. Returns whether a gap was over its tolerance and the largest vertex gaps.
///
/// # Errors
///
/// [`crate::error::topology::TopologyFailure::Failed`] (`SM_ERR`) for an edge use end
/// without vertex (upstream's `NER`, after the reports and updates of the earlier edge
/// uses);
/// [`SolidError::InvalidInput`] for a level above 4 or broken topology links upstream
/// would dereference; those of the gap and bounding box computations.
pub fn validate_and_update_tolerances(
    k: &mut Kernel,
    b: &mut Brep,
    validate_only: bool,
    reports: Option<&mut AssertArray>,
    level: u8,
) -> Result<ToleranceGaps> {
    if level > LEVEL_GIVEN {
        return Err(super::invalid("invalid assert test level"));
    }
    let mut rep = Rep {
        array: reports,
        level,
        stitched: false,
    };
    let (ok, gaps) = brep::validate_and_update(k, b, &mut rep, validate_only)?;
    if !ok {
        return Err(SolidError::topology(
            "topology::brep::validation::validate_and_update_tolerances",
            crate::error::topology::TopologyFailure::VertexuseWithoutVertex,
        ));
    }
    Ok(gaps)
}

/// [`validate_and_update_tolerances`] growing tolerances, with no report list, skipping the
/// faces it found clean on a body before where the kernel's memo is on (not upstream;
/// `brep::validate_and_update_remembering`): the same tolerances and the same outputs where it
/// skips, since a skipped face is one whose tests would grow and report nothing.
///
/// # Errors
/// As [`validate_and_update_tolerances`].
pub(crate) fn update_tolerances_remembering(
    k: &mut Kernel,
    b: &mut Brep,
    level: u8,
) -> Result<ToleranceGaps> {
    let Some(salt) = crate::geom::check_memo::update_salt(k, b, level) else {
        return validate_and_update_tolerances(k, b, false, None, level);
    };
    if level > LEVEL_GIVEN {
        return Err(super::invalid("invalid assert test level"));
    }
    let mut rep = Rep {
        array: None,
        level,
        stitched: false,
    };
    let (ok, gaps) = brep::validate_and_update_remembering(k, b, &mut rep, salt)?;
    if !ok {
        return Err(SolidError::topology(
            "topology::brep::validation::validate_and_update_tolerances",
            crate::error::topology::TopologyFailure::VertexuseWithoutVertex,
        ));
    }
    Ok(gaps)
}
