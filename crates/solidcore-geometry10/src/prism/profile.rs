// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_base::prism::profile::*;
pub(crate) use ::solidcore_geometry2::prism::profile::*;
pub(crate) use ::solidcore_geometry3::prism::profile::*;
pub(crate) use ::solidcore_geometry4::prism::profile::*;
pub(crate) use ::solidcore_geometry5::prism::profile::*;
pub(crate) use ::solidcore_geometry6::prism::profile::*;
pub(crate) use ::solidcore_geometry7::prism::profile::*;
pub(crate) use ::solidcore_geometry9::prism::profile::*;
 // NaN-refusing tests, kept as written

pub mod line_family;

use crate::math::det;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt;

use crate::curve::curve::Curve;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::{Result, SolidError};
use crate::eval::Frame;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::Bounded;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_basic::CONIC_ANGLE_TOL_DEG;
use crate::nurbs::crv_common::DEFAULT_ANGLE_TOL;

pub(crate) use crossing::{loop_crosses, loops_meet, near_miss};
pub(crate) use crossing::{on_arc, on_seg};

/// `gamma_k = k u / (1 - k u)` (Higham §3.1): the kernel's one copy.
pub(crate) use crate::nurbs::math::gamma;
