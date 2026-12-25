// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p3::access` has in this crate, besides all that the crates below have under this name.


use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::Curve;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::object::ObjectRef;
use crate::heal::stitch::p2::MinGapRequest;
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::sweep::topology_sweep::access::FaceRef;
use crate::sweep::topology_sweep::access::RegionRef;
use crate::topology::brep::p3::DeleteFaceOptions;
use crate::topology::brep::p8::FaceBuildEnv;
use crate::topology::topology_traverser::Marks;
use crate::topology::{Brep, BrepId, EdgeId, FaceId};

/// The turn (degrees) of a skin's section curves across a knot below which the walls on either
/// side are one: the kernel's own first-derivative tolerance ([`crate::math::EFF_ZERO_SQRT`], as
/// an angle), rounding between spans of one curve and no more.
pub const SKIN_CORNER_ANGLE_DEG: f64 =
    crate::math::EFF_ZERO_SQRT * (180.0 / core::f64::consts::PI);
