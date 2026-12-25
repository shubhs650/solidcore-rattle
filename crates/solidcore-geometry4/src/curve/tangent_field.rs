// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::tangent_field` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2 as curve_base;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::p2::TANGENT_FIELD_TYPE;
use crate::error::curve::CurveFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{EFF_ZERO, PI};
use crate::topology::database_io::{DatabaseReader, FileType};

/// `SmTangentField_TYPE` (`GetType`).
pub const TYPE: i64 = TANGENT_FIELD_TYPE;
/// `SmTangentField::GetTypeString`.
pub const TYPE_STRING: &str = "SmTangentField_TYPE";
/// `SmTangentField::GetClassString`.
pub const CLASS_STRING: &str = "SmTangentField";

pub const OP_CREATE: &str = "curve::tangent_field::TangentField::create";
const OP_EVALUATE: &str = "curve::tangent_field::TangentField::evaluate";

/// `SmTangentField::IsKindOf`: `SmTangentField_TYPE` or a base type
/// (`SmCrvOnSurf`, `SmCurve`, ...).
#[must_use]
pub fn is_kind_of(t: i64) -> bool {
    // CO-PORT(curve.crv_on_surf): SmCrvOnSurf::IsKindOf
    t == TANGENT_FIELD_TYPE || t == CRV_ON_SURF_TYPE || curve_base::is_kind_of(t)
}

/// How the tangents vary along the field (`SmTangentDirType`). Upstream only
/// supports [`TangentDirType::Interpolate`]; the stored type is not used otherwise.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TangentDirType {
    /// `SM_CONSTANT_DIR` (`0`).
    Constant,
    /// `SM_INTERPOLATE_DIR` (`1`).
    Interpolate,
    /// `SM_PERPENDICULAR_DIR` (`2`).
    Perpendicular,
}

impl TangentDirType {
    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> u64 {
        match self {
            Self::Constant => 0,
            Self::Interpolate => 1,
            Self::Perpendicular => 2,
        }
    }
}

/// `Evaluate` over the field's (virtual) `EvaluatePoint`.
pub fn field_evaluate(
    evaluate_point: impl Fn(f64) -> Result<Point3>,
    t: f64,
    num_derivs: usize,
) -> Result<Vec<Vec3>> {
    if num_derivs == 0 {
        return Ok(vec![evaluate_point(t)?]);
    }

    // get 1st derivative using finite differences
    if num_derivs == 1 {
        // Currently just use divided diff.
        let p0 = evaluate_point(t)?;
        let delta_t = 1.0e-8;
        let param1 = t + delta_t;
        let tangent1 = evaluate_point(param1)?;
        let diff = tangent1 - p0;
        return Ok(vec![p0, diff / delta_t]);
    }
    // Can not go higher than 1st derivative
    Err(SolidError::curve(
        OP_EVALUATE,
        CurveFailure::TooManyDerivatives {
            asked: num_derivs,
            most: 1,
        },
    ))
}

/// The members `SmTangentField` adds to its `SmCrvOnSurf` base: what a base-class
/// method needs to rebuild the derived object for its virtual calls.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TangentFieldMembers {
    /// `m_eType`.
    pub dir_type: u64,
    /// `m_vStartTangentField`.
    pub start_tangent: Vec3,
    /// `m_vEndTangentField`.
    pub end_tangent: Vec3,
}

/// The members of a tangent field read by [`read_from_db`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TangentFieldRecord {
    /// The raw `SmTangentDirType` value (upstream casts whatever was stored).
    pub dir_type: u64,
    /// `m_vStartTangentField`.
    pub start_tangent: Vec3,
    /// `m_vEndTangentField`.
    pub end_tangent: Vec3,
}
