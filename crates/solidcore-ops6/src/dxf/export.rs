// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `dxf::export` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops1::dxf::export::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::prism::arc_conversion as kernel;
use solidcore::prism::profile::Loop2 as KernelLoop;
use solidcore_convert as convert;
use solidcore_record::{Seg2, Vec2};

pub mod bounds;
pub use bounds::{
    axis_nonzero, bulged_bounds, ellipse_bounds, point_bounds, scaled_axis, supporting_circle,
    transform_anchor, transformed_point, union_bounds, Bounds,
};
pub(crate) use kernel::{
    arc_fields_finite, distinct_degrees, finite_degrees, finite_span, PathRefusal, PathShape,
    PathStyle, ScalarEncoding, Vertex, MAX_PATH_ITEMS,
};
pub(crate) use solidcore::prism::transform::scaled_positive;
