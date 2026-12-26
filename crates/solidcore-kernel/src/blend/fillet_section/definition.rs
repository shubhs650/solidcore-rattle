// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::definition` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::blend::fillet_section::definition::*;
pub use ::solidcore_geometry8::blend::fillet_section::definition::*;

use crate::math::det;
use core::cmp::Ordering;

use super::form::{gn_form, gn_form_t, Bern, GnSectionFormT};
use super::interval::Ivl;
use super::section::gn_equal_area_w;
use super::series::{Ser, Trunc, VSer, MAX_E, MAX_K, MAX_S};
use super::shared_profile::StationRule;
use super::station::{
    feet_on_knots, foot_pieces, gn_solve_station_with, may_kink, FootPiece, GnStation,
    StationOptions,
};
use super::tay::{gn_half_angle, gn_invert, gn_target, gn_wedge_cos, Ring, Tay, TAY};
use crate::error::blend::{BlendFailure, SectionDegeneracy};
use crate::error::{Result, SolidError};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::surface::procedural_blend::{
    count_evaluation, count_solve, BlendDefinition, DefinitionIdentity, ProceduralBlend,
};
use crate::surface::surface::Surface;
use std::sync::Arc;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn a_power_of_a_zero_constant_is_a_typed_failure() {
        let error = t2_pow(&T2::new(1, 1, 0.0), 0.5).unwrap_err();
        assert_eq!(
            error,
            SolidError::blend(
                OP,
                BlendFailure::SectionDegenerate(SectionDegeneracy::WeightOrLengthZero)
            )
        );
        assert_eq!(error.upstream_status(), Some(crate::error::SM_ERR));
    }
}
