// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::geom_utility::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::geom::GeomFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::tol::in_tol;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::det;
use crate::math::{max2, max3, rad_to_deg, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};

/// Continuity between two curve evaluations (`SmContinuityType`); discriminants are
/// the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ContinuityType {
    /// `SM_CT_UNDEFINED`.
    Undefined = 0,
    /// `SM_CT_DISCONTINUOUS`: discontinuous position.
    Discontinuous = 1,
    /// `SM_CT_C0`: continuous position.
    C0 = 2,
    /// `SM_CT_G1`: continuous first-derivative direction.
    G1 = 3,
    /// `SM_CT_G1R`: G1-ruled.
    G1R = 4,
    /// `SM_CT_G1_G2`: G1 plus continuous curvature vector.
    G1G2 = 5,
    /// `SM_CT_G1_G2_G3`: G1, G2 and G3.
    G1G2G3 = 6,
    /// `SM_CT_C1`: continuous first derivative.
    C1 = 7,
    /// `SM_CT_C1_G2`: C1 plus continuous curvature vector.
    C1G2 = 8,
    /// `SM_CT_C1_G2_G3`: C1, G2 and G3.
    C1G2G3 = 9,
    /// `SM_CT_C1_C2`: C1 plus continuous second derivative.
    C1C2 = 10,
    /// `SM_CT_C1_C2_G3`: C1, C2 and G3.
    C1C2G3 = 11,
    /// `SM_CT_C1_C2_C3`: continuous up to the third derivative.
    C1C2C3 = 12,
    /// `SM_CT_CINFINITY`: unlimited continuity.
    CInfinity = 13,
}
