// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::pcurve` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::math::gamma;
use crate::nurbs::math::NOW;
use crate::nurbs::math::UNIT;
use crate::SolidError;
use std::collections::HashMap;

/// Most knots a cut takes (the neutral `solidcore-nurbs`' bound, which its cut checks).
use solidcore_nurbs::knot_cut::MAX_KNOTS;

/// The knot span of a parameter (moved to the neutral `solidcore-nurbs`, re-exported here).
pub use solidcore_nurbs::find_span;

/// Boehm insertion and the exact cut (moved to the neutral `solidcore-nurbs`, re-exported here).
pub use solidcore_nurbs::knot_cut::insert_guide_knot;
#[cfg(feature = "test-support")]
use solidcore_nurbs::knot_cut::insert_knot;
pub use solidcore_nurbs::knot_cut::{drop_unsupported_knots, segment};
use solidcore_nurbs::knot_cut::{segment_data, SegmentError};
