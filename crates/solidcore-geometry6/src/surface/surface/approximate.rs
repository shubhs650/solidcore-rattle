// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::approximate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::surface::approximate::*;
pub(crate) use ::solidcore_geometry5::surface::surface::approximate::*;

use std::borrow::Cow;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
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

use super::p2::{Surface, SurfaceKind, B_SPLINE_SURFACE_TYPE, MAX_GEOMETRY_NESTING};

/// The result of [`Surface::approximate_surface`].
#[derive(Debug, Clone)]
pub struct ApproximatedSurface {
    /// `rpNewBSplineSurface`: the approximating surface with the fewest subdivisions
    /// within the tolerance; `None` after a failure, which only
    /// [`Surface::approximate_surface_ignoring_status`] returns as a result (the
    /// finest allowed subdivision still out of the tolerance, among others).
    pub surface: Option<Surface>,
    /// `dAchievedTol`: the largest sampled distance of the last test (`0` for a copied
    /// B-spline, `-1` when nothing was tested).
    pub achieved_tol: f64,
    /// The status upstream returns and its caller ignores
    /// ([`Surface::approximate_surface_ignoring_status`]); always `None` from
    /// [`Surface::approximate_surface`], which returns it as `Err`.
    pub failure: Option<SolidError>,
}
