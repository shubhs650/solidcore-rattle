// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::sheets` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::certificate::nurbs_partials_over_box;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::{Result, SolidError};
use crate::geom::certified::{next_down, next_up};
use crate::geom::nurbs_enclosure::{knot_cuts, partials_over_piece, Shift};
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::nurbs_srf::{decompose_srf, srf_band_bezier};
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};

use super::bernstein::{
    add3_bounded, basis_table, cross, cross_bounded, deriv_u3, deriv_u3_bounded, deriv_v3,
    deriv_v3_bounded, div_v1_3, div_v1_3_bounded, dot, dot_bounded, eval3, flip_v3, mul3,
    mul3_bounded, restrict3, rounded_up, scale3, scale3_bounded, sub3, sub3_bounded, transpose_uv3,
    unbounded3, Bernstein2, Bernstein3, Binomials, Bounded, Bounded3, MAX_DEGREE,
};

pub const OP: &str = "offset::construction::sheets";

pub mod revolution;

/// `x > 0` (false for NaN).
pub fn positive(x: f64) -> bool {
    x > 0.0
}

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}
