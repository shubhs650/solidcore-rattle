// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::offset_curve` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::is_kind_of as curve_is_kind_of;
use crate::curve::curve::p2::OFFSET_CURVE_TYPE;
use crate::error::curve::CurveFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

pub const OP_EVAL: &str = "curve::offset_curve::OffsetCurve::evaluate";
pub const OP_EVAL_POINT: &str = "curve::offset_curve::OffsetCurve::evaluate_point";
pub const OP_TRIM: &str = "curve::offset_curve::OffsetCurve::trim";
pub const OP_BASE: &str = "curve::offset_curve::OffsetCurve";
pub const OP_WRITE: &str = "curve::offset_curve::OffsetCurve::write_to_db";

/// The unit binormal derivatives failed for a binormal `unitize` accepted: they refuse only
/// the binormals it refuses, so this is the kernel's fault.
pub fn binormal_defect() -> SolidError {
    SolidError::curve(
        OP_EVAL,
        CurveFailure::Defect {
            why: "the unit binormal derivatives failed for a binormal that unitized, and they \
                  refuse only the binormals unitizing refuses",
        },
    )
}

/// Derivatives [`OffsetCurve::evaluate`] computes (`clMaxDerivs`).
pub const MAX_DERIVS: usize = 3;

// `UNSURE` (`SmTypes.h`), the initial `SmBoolean` members of the empty constructor.
use crate::error::SM_UNSURE as UNSURE;
