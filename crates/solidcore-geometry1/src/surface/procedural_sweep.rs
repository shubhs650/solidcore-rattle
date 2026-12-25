// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]


use crate::math::det;
use std::f64::consts::TAU;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::Point2;
use crate::nurbs::math::gamma;
pub mod section_order;
