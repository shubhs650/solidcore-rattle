// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p3` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::primitive::primitive_creation::p3::*;
pub use ::solidcore_brep3::primitive::primitive_creation::p3::*;
pub use ::solidcore_brep4::primitive::primitive_creation::p3::*;
pub use ::solidcore_brep5::primitive::primitive_creation::p3::*;
pub use ::solidcore_brep7::primitive::primitive_creation::p3::*;
pub use ::solidcore_brep8::primitive::primitive_creation::p3::*;

pub mod access {
    pub use ::solidcore_brep5::primitive::primitive_creation::p3::access::*;
    pub use ::solidcore_brep7::primitive::primitive_creation::p3::access::*;
}
pub mod construct;
pub mod geometry;
pub mod ruled;
pub mod skin_sources;
pub mod sweeps;

pub use super::p1::PrimitiveCreation;
pub use access::PrimitiveAccess;
pub use construct::{join_collinear_path_lines, BlendPrimitiveOptions};
pub(super) use geometry::bspline_with_nurb;
pub use geometry::{prepare_curve_sweep, PreparedCurveSweep};
pub use ruled::{ruled_surface_from_offset, OffsetRuleOptions};
pub(crate) use ruled::{ruled_wall_from_offset, RuledWall};
pub use sweeps::RepeatedSweepOptions;
