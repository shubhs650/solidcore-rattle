// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::primitive::primitive_creation::p3::*;
pub(crate) use ::solidcore_brep3::primitive::primitive_creation::p3::*;
pub(crate) use ::solidcore_brep4::primitive::primitive_creation::p3::*;
pub(crate) use ::solidcore_brep5::primitive::primitive_creation::p3::*;

pub mod access;
pub use access::PrimitiveAccess;
pub(crate) use geometry::bspline_with_nurb;
pub(crate) use geometry::{prepare_curve_sweep, PreparedCurveSweep};
pub(crate) use ruled::{ruled_surface_from_offset, OffsetRuleOptions};
pub(crate) use ruled::{ruled_wall_from_offset, RuledWall};
