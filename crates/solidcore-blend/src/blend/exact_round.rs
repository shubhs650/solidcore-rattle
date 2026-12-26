// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::exact_round` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend5::blend::exact_round::*;
pub use ::solidcore_blend8::blend::exact_round::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_corner::ball::ball_triangle_face;
use crate::eval::{Curve, Curve2, Frame, Surface};
use crate::math::det;
use crate::surface::face_surface::record_face;
use crate::topology::FaceId;
use crate::{Brep, Kernel, Vec3};

pub mod chain;

#[cfg(test)]
pub mod tests;
