// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::primitive::primitive_creation::p3::*;
pub(crate) use ::solidcore_brep3::primitive::primitive_creation::p3::*;

pub mod ruled;
pub(crate) use geometry::bspline_with_nurb;
pub(crate) use geometry::{prepare_curve_sweep, PreparedCurveSweep};
pub use ruled::{ruled_surface_from_offset, OffsetRuleOptions};
pub use ruled::{ruled_wall_from_offset, RuledWall};
