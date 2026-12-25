// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::crv_in_volume` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::at;
use crate::curve::curve::p2::is_kind_of as curve_is_kind_of;
use crate::curve::curve::p2::KnotsWithStatus;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::CRV_IN_VOLUME_TYPE;
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, BIG_DOUBLE, BOUNDED_INFINITE_PARAM, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::srf_in_volume::transform_axis2_placement;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::volume::p1::{
    lift_first_derivative, lift_second_derivative, lift_third_derivative,
};
use crate::surface::volume::EvalOptions;
use crate::topology::database_io::{DatabaseReader, FileType};

pub const OP: &str = "curve::crv_in_volume::CrvInVolume";
pub const OP_KNOTS: &str = "curve::crv_in_volume::CrvInVolume::knots";
pub const OP_MULTS: &str = "curve::crv_in_volume::CrvInVolume::generate_mults";
pub const OP_CONTS: &str = "curve::crv_in_volume::CrvInVolume::calculate_continuities";
pub const OP_READ: &str = "curve::crv_in_volume::CrvInVolume::read_from_db";
pub const OP_EXACT: &str = "curve::crv_in_volume::CrvInVolume::make_exact_b_spline_if_possible_with";

/// `MAX_DERIVS` of `Evaluate`: the volume lifts go up to third derivatives.
pub const MAX_DERIVS: usize = 3;

/// `SM_CONTINUITY_ANGLE` (degrees): the default G1 angle tolerance.
pub const CONTINUITY_ANGLE: f64 = 0.5;

// ---- continuity codes ---------------------------------------------------------------

/// The `SmContinuityType` of integer `code` (the C cast in `ReadFromDB`); `None`
/// outside the enum.
#[must_use]
pub const fn continuity_from_code(code: i64) -> Option<ContinuityType> {
    Some(match code {
        0 => ContinuityType::Undefined,
        1 => ContinuityType::Discontinuous,
        2 => ContinuityType::C0,
        3 => ContinuityType::G1,
        4 => ContinuityType::G1R,
        5 => ContinuityType::G1G2,
        6 => ContinuityType::G1G2G3,
        7 => ContinuityType::C1,
        8 => ContinuityType::C1G2,
        9 => ContinuityType::C1G2G3,
        10 => ContinuityType::C1C2,
        11 => ContinuityType::C1C2G3,
        12 => ContinuityType::C1C2C3,
        13 => ContinuityType::CInfinity,
        _ => return None,
    })
}
