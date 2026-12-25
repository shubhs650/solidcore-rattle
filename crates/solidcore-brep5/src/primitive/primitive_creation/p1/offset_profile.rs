// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p1::offset_profile` has in this crate, besides all that the crates below have under this name.


use super::primitives::new_brep;
use super::Boolean2d;
use crate::curve::composite_curve::{CompositeCurve, OffsetCornerType, OffsetParams};
use crate::curve::curve::Curve;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::knots::Side;
use crate::topology::Brep;

pub const OP: &str = "primitive::primitive_creation::p1::offset_profile";

/// Why a face the profile's planar faces were just built as has no surface.
pub const NEW_FACE_SURFACE: &str = "a face `planar_faces` just built has no surface, though it builds \
                                every face on the plane of its curves";
