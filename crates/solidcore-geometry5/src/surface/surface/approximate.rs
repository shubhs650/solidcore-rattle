// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::approximate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::surface::approximate::*;

use std::borrow::Cow;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::nurbs::b_spline_curve::{ControlPointForm, KnotType};
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::{insert_knot, insert_knots};
use crate::nurbs::srf_tool::p2::elevate_degree;
use crate::nurbs::srf_tool::p3::remove_all_knots;
use crate::nurbs::srf_tool::p4::remove_knots_constrained;

use super::p2::B_SPLINE_SURFACE_TYPE;
use super::p2::MAX_GEOMETRY_NESTING;

pub const OP_APPROX: &str = "surface::surface::approximate::approximate_surface";
pub const OP_ROOT: &str = "surface::surface::approximate::root_surface";

/// A bicubic Bezier patch (`SmCubicBezierSurface`): its 4x4 control points,
/// `points[v][u]` (`m_vP[v][u]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CubicBezierSurface {
    /// `m_vP`: row `v`, column `u`.
    pub points: [[Point3; 4]; 4],
}

impl Default for CubicBezierSurface {
    fn default() -> Self {
        Self {
            points: [[Point3::ZERO; 4]; 4],
        }
    }
}
