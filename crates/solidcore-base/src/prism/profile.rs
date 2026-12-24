// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]



use crate::math::det;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt;
use crate::error::{Result, SolidError};
use crate::geom::certified::Bounded;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{Point2, Vec2};

/// `gamma_k = k u / (1 - k u)` (Higham §3.1): the kernel's one copy.
pub use crate::nurbs::math::gamma;
