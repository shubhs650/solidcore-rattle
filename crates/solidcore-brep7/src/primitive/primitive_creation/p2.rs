// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::primitive::primitive_creation::p2::*;
pub(crate) use ::solidcore_brep5::primitive::primitive_creation::p2::*;

pub mod access;
pub mod taper_walls;
pub use access::PrimitiveCreationAccess;
pub use taper_walls::{CornerRefusal, TaperCornerRefusal};

use crate::curve::curve::Curve;
use crate::error::Result;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
