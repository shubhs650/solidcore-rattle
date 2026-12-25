// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::knot_lines` has in this crate, besides all that the crates below have under this name.


use crate::error::{ignored, Result};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::math::{EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;

/// The cosine of one degree: the surface is smooth across a knot line where its normals
/// on the two sides agree within that angle (`SmSurface::CalculateContinuities`' limit
/// for a `G1` knot line).
pub const SMOOTH_COSINE: f64 = 0.999_847_695_156_391_3;

/// A first derivative jumps across a knot line where its two sides differ by more than
/// this fraction of the longer one ([`EFF_ZERO_SQRT`]). Below it the UV curve's corner is
/// under a millionth of a radian, which no piece can turn into a small radius, and the
/// two sides are one: a rational circle's double knots, across which the surface is `C1`.
const JUMP: f64 = EFF_ZERO_SQRT;

/// Whether the two sides `a` and `b` of a first derivative at a knot differ by more than
/// [`JUMP`] of the longer. The drop asks it of the surface's partials across a knot line
/// ([`KnotLines::settle`]) and of the dropped curve's derivative at a knot of its own (`p3`'s
/// span walk).
#[must_use]
pub fn derivative_jumps(a: Vec3, b: Vec3) -> bool {
    (a - b).length() > JUMP * a.length().max(b.length())
}
