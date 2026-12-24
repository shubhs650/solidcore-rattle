// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p1` has in this crate, besides all that the crates below have under this name.


use crate::error::nurbs::BSplineFailure;
use core::sync::atomic::{AtomicBool, Ordering};
use std::borrow::Cow;
use std::sync::{Arc, OnceLock};

use crate::error::{Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ};
use crate::nurbs::math::NOW;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

/// `SmSurfParamType`: a surface parameter direction (or side); discriminants are the
/// upstream values. The queries here treat [`SurfParamType::U`] as u and every other
/// value as v (or, for [`BSplineSurface::number_control_points`], as "both").
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SurfParamType {
    /// `SM_SP_U`: the u direction.
    U = 0,
    /// `SM_SP_V`: the v direction.
    V = 1,
    /// `SM_SP_UNKNOWN`.
    Unknown = 2,
    /// `SM_SP_BOTH`.
    Both = 3,
    /// `SM_SP_NEITHER`.
    Neither = 4,
    /// `SM_SP_UMIN`.
    UMin = 5,
    /// `SM_SP_VMIN`.
    VMin = 6,
    /// `SM_SP_UMAX`.
    UMax = 7,
    /// `SM_SP_VMAX`.
    VMax = 8,
    /// `SM_SP_OUT`.
    Out = 9,
}

impl SurfParamType {
    /// The enumerator of a stored value (`(SmSurfParamType) lValue`), `None` outside
    /// the enum.
    #[must_use]
    pub const fn from_code(code: u64) -> Option<Self> {
        Some(match code {
            0 => Self::U,
            1 => Self::V,
            2 => Self::Unknown,
            3 => Self::Both,
            4 => Self::Neither,
            5 => Self::UMin,
            6 => Self::VMin,
            7 => Self::UMax,
            8 => Self::VMax,
            9 => Self::Out,
            _ => return None,
        })
    }
}
