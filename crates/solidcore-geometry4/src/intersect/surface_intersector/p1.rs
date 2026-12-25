// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector::p1` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_law::FilletLaw;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::det;
use crate::math::{
    max2, max3, min2, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::TsectCurveType;

use super::sphere_span;

/// `SM_MAX_USER_DOUBLES`.
pub const MAX_USER_DOUBLES: usize = 4;

// ---- intersection point ------------------------------------------------------------------

/// The type of an intersection point (`SmIntersectionPointType`); the order is
/// upstream's (some code compares ranks).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum IntersectionPointType {
    /// `SM_IP_UNDEFINED`: cleared value of a deleted point.
    Undefined = 0,
    /// `SM_IP_UNKNOWN`.
    #[default]
    Unknown = 1,
    /// `SM_IP_CROSSING`: the surface normals are not parallel.
    Crossing = 2,
    /// `SM_IP_TANGENT_POINT`: the surfaces touch at the point.
    TangentPoint = 3,
    /// `SM_IP_TANGENT_CURVE`: the point is on a tangent curve.
    TangentCurve = 4,
    /// `SM_IP_SINGULARITY`: the nexus of 4 or 6 intersection curves.
    Singularity = 5,
    /// `SM_IP_COINCIDENCE`: the second fundamental forms match.
    Coincidence = 6,
    /// `SM_IP_TOUCHING`: the only point of intersection of two natural boundaries.
    Touching = 7,
}

impl IntersectionPointType {
    /// A tangent point, tangent curve or coincidence point (the fork's
    /// `sm_IsTangentType`, fix WR-76, #392).
    #[must_use]
    pub const fn is_tangent_type(self) -> bool {
        matches!(
            self,
            Self::TangentPoint | Self::TangentCurve | Self::Coincidence
        )
    }

    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }

    /// The type of an upstream enum value.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        Some(match code {
            0 => Self::Undefined,
            1 => Self::Unknown,
            2 => Self::Crossing,
            3 => Self::TangentPoint,
            4 => Self::TangentCurve,
            5 => Self::Singularity,
            6 => Self::Coincidence,
            7 => Self::Touching,
            _ => return None,
        })
    }
}

/// Which of the two intersected surfaces (upstream `ULONG lSrf`, 0 or 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SrfIndex {
    /// `m_cpSurface[0]`.
    First,
    /// `m_cpSurface[1]`.
    Second,
}

impl SrfIndex {
    /// The upstream index (0 or 1).
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::First => 0,
            Self::Second => 1,
        }
    }
}

pub const fn pick<T>(a: &[T; 2], s: SrfIndex) -> &T {
    match s {
        SrfIndex::First => &a[0],
        SrfIndex::Second => &a[1],
    }
}

pub fn pick_mut<T>(a: &mut [T; 2], s: SrfIndex) -> &mut T {
    match s {
        SrfIndex::First => &mut a[0],
        SrfIndex::Second => &mut a[1],
    }
}

/// `m_eUVParamType[s][t]` is a natural boundary classification (start, end or both).
pub const fn is_boundary_type(t: ExtentPointType) -> bool {
    matches!(
        t,
        ExtentPointType::Start | ExtentPointType::End | ExtentPointType::Both
    )
}
