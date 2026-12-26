// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::sheets::revolution` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry2::offset::construction::sheets::revolution::*;
pub use ::solidcore_geometry5::offset::construction::sheets::revolution::*;
pub use ::solidcore_geometry7::offset::construction::sheets::revolution::*;

pub mod joint;

pub(super) use joint::MAX_ORDER;

use super::{
    breakpoints, greville_of, interpolate_1d_held, invalid, joint_meets, judge_patches,
    offset_patches, patch_evals, patches, point_and_normal_in, positive, prove_patches,
    record_bound, sample_tables, sampled_patch_bound, smooth_pole_boundary, span_of, strip_of,
    Binomials, CertifiedOffset, PatchEval, PatchProof, PoleSide, ProofJob, DEGREE,
    MAX_REGULARITY_PATCHES, MAX_ROUNDS, MAX_SPANS, OP,
};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, MAX_DERIVATIVE};
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::insert_knots;
use crate::nurbs::srf_tool::p2::elevate_degree;
use crate::surface::offset_definition::offset_partials;

/// The turned construction alone within `budget`, refused with [`SolidError::NotConverged`] where
/// it is spent, and with the error of any step that fails, where [`revolution_offset`] builds the
/// general net instead (a test spends a smaller budget on the same path).
///
/// # Errors
///
/// [`SolidError::NotConverged`] where the profile's net is not certified within `tol` in the
/// budget's rounds, its spans or [`MAX_REGULARITY_PATCHES`] patches; a cancel; those of the
/// decompositions and of the net's construction.
#[cfg(test)]
pub(super) fn revolution_offset_within(
    k: &Kernel,
    s: &Nurb,
    d: f64,
    tol: f64,
    budget: Budget,
) -> Result<Option<CertifiedOffset>> {
    turned(k, s, d, tol, budget).map_err(Refusal::into_error)
}
