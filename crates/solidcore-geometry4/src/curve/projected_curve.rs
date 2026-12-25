// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::projected_curve` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2 as curve_base;
use crate::curve::curve::p2::PROJECTED_CURVE_TYPE;
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::ProjectionType;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

pub const OP: &str = "curve::projected_curve::ProjectedCurve";
pub const OP_READ: &str = "curve::projected_curve::ProjectedCurve::read_from_db";

/// Whether a projected curve owns its base curve (`m_bOwnsCurve`, an `SmBoolean`
/// whose three values the edits test differently).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum OwnsCurve {
    /// `FALSE` (the constructor default): the base curve is borrowed.
    #[default]
    No = 0,
    /// `TRUE`: the base curve is owned (always after `ReadFromDB`). Accepted by
    /// [`ProjectedCurve::transform`] (WR-29).
    Yes = 1,
    /// `UNSURE` (2): the member initialiser; the only value upstream's `Transform`
    /// accepts (it tests `m_bOwnsCurve < 2`).
    Unsure = 2,
}
