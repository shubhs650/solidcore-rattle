// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::primitive::primitive_creation::p1::*;

pub mod boolean;
pub mod offset_profile;
pub mod primitives;
pub use primitives::Boolean2d;

use std::collections::BTreeMap;

use crate::curve::curve::p2::Curve;
use crate::curve::curve::p3::compute_crvs_normal;
use crate::error::{EntityRef, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::crv_adv::p1::CurveEnd;
use crate::topology::RegionId;
