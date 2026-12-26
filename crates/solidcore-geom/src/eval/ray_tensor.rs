// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::ray_tensor` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::eval::ray_tensor::*;

use crate::geom::certified::next_up;

/// An outward enclosure of a scalar quantity (moved to `cad-geom`, which keeps its arithmetic
/// and outward rounding unchanged; the tests below pin the two bit for bit).
pub(crate) use cad_geom::interval::Interval;

/// Four homogeneous coefficient enclosures. A ray query uses two line
/// equations, a depth numerator and its denominator in these slots.
pub type Control = [Interval; 4];

/// The ray-box test and the triangle-bounds test on it (moved to `cad-geom`, unchanged).
pub(crate) use cad_geom::interval::{ray_bounds, ray_meets_triangle_bounds};
