// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::read` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

 // NaN-refusing tests, kept as written

use crate::math::det;
use std::f64::consts::{PI, TAU};

use super::profile::{cross2, derivative, halves, point_of, product, Seg2, H2};
use super::profile::{height, to_local, MAX_BEZIER_DEGREE};
use crate::eval::Frame;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{NOW, NOZ};
use crate::topology::edge;
use crate::topology::EdgeId;

/// A free-form curve of several Bézier spans in a plane, as the one B-spline it is: its degree,
/// clamped knots, control points in the frame's coordinates, and weights (empty: polynomial).
/// Its first and last control points are its ends.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarSpline {
    /// Its degree.
    pub degree: usize,
    /// Its clamped knots.
    pub knots: Vec<f64>,
    /// Its control points.
    pub points: Vec<Point2>,
    /// Its weights (empty: all one).
    pub weights: Vec<f64>,
}
