// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::primitive::primitive_creation::p2::*;
pub(crate) use ::solidcore_brep5::primitive::primitive_creation::p2::*;
pub(crate) use ::solidcore_brep7::primitive::primitive_creation::p2::*;

pub mod blend;
pub mod curve_sweeps;
pub mod planar_path;
pub mod rotational;
pub mod skin;
pub mod taper;
pub(crate) mod taper_walls {
    pub(crate) use ::solidcore_brep5::primitive::primitive_creation::p2::taper_walls::*;
    pub(crate) use ::solidcore_brep7::primitive::primitive_creation::p2::taper_walls::*;
}

pub use super::p1::PrimitiveCreation;
pub(crate) use access::PrimitiveCreationAccess;
pub use skin::points_on_a_line;
pub(crate) use taper_walls::{CornerRefusal, TaperCornerRefusal};

use crate::curve::curve::Curve;
use crate::error::Result;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
