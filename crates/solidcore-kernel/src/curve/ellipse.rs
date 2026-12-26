// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::curve::ellipse::*;
pub use ::solidcore_geometry6::curve::ellipse::*;
pub use ::solidcore_geometry8::curve::ellipse::*;
pub use ::solidcore_geometry9::curve::ellipse::*;

pub mod p1;
pub mod p2;

pub use p1::CIRCLE_CLASS_TYPE;
pub use p2::{
    Ellipse, EllipseCanonical, EllipseIntersection, EllipseOptions, EllipseStartPlanePoint,
    PolarConversion,
};

use crate::curve::curve::{Curve, CurveKind};
use crate::geom::tol::coincidence_reach_3d;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::math::gamma;
