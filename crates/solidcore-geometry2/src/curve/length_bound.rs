// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::length_bound` has in this crate, besides all that the crates below have under this name.


use crate::error::curve::CurveFailure;
use crate::error::query::QueryFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::math::PI;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use cad_geom::interval::{norm3_upper, round_up, Ivl};

pub mod simpson;

/// A homogeneous point `(x w, y w, z w, w)` in difference form.
#[derive(Clone, Copy)]
pub struct H {
    pub x: Vec3,
    pub w: f64,
}
