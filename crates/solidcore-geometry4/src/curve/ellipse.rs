// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse` has in this crate, besides all that the crates below have under this name.


pub mod p1;
pub mod p2;

pub use p1::CIRCLE_CLASS_TYPE;
pub use p2::EllipseCanonical;
pub use p2::EllipseIntersection;
pub use p2::EllipseOptions;
pub use p2::EllipseStartPlanePoint;
use crate::math::Point3;
use crate::nurbs::math::gamma;
