// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::side` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::nurbs::srf_basic::Surface as Net;

/// One side of a parameter box.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BoxSide {
    /// `u = umin`.
    UMin,
    /// `u = umax`.
    UMax,
    /// `v = vmin`.
    VMin,
    /// `v = vmax`.
    VMax,
}

impl BoxSide {
    /// Every side, in the order `UMin, UMax, VMin, VMax`.
    pub const ALL: [Self; 4] = [Self::UMin, Self::UMax, Self::VMin, Self::VMax];

    /// The side as the kernel's extension direction.
    #[must_use]
    pub const fn param(self) -> SurfParamType {
        match self {
            Self::UMin => SurfParamType::UMin,
            Self::UMax => SurfParamType::UMax,
            Self::VMin => SurfParamType::VMin,
            Self::VMax => SurfParamType::VMax,
        }
    }

    /// Whether the side is a `u = const` line (the box grows across it in u).
    #[must_use]
    pub const fn is_u(self) -> bool {
        matches!(self, Self::UMin | Self::UMax)
    }

    /// Whether the side is at the box's high end.
    #[must_use]
    pub const fn is_high(self) -> bool {
        matches!(self, Self::UMax | Self::VMax)
    }

    /// The point of the side at `t` in `[0, 1]` along it.
    #[must_use]
    pub fn point(self, dom: &Extent2d, t: f64) -> Point2 {
        let (lo, hi) = (dom.min(), dom.max());
        let across = |a: f64, b: f64| a + t * (b - a);
        match self {
            Self::UMin => Point2::new(lo.x, across(lo.y, hi.y)),
            Self::UMax => Point2::new(hi.x, across(lo.y, hi.y)),
            Self::VMin => Point2::new(across(lo.x, hi.x), lo.y),
            Self::VMax => Point2::new(across(lo.x, hi.x), hi.y),
        }
    }

    /// The side's fixed parameter on `dom`.
    #[must_use]
    pub fn at(self, dom: &Extent2d) -> f64 {
        match self {
            Self::UMin => dom.min().x,
            Self::UMax => dom.max().x,
            Self::VMin => dom.min().y,
            Self::VMax => dom.max().y,
        }
    }
}
