// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::spline_interpolation` has in this crate, besides all that the crates below have under this name.


use super::spline_space::contract;
use crate::{Result, SolidError, Vec3};

pub use solidcore_nurbs::interpolation::Interpolated;
