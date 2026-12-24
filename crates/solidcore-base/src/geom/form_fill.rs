// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::form_fill` has in this crate, besides all that the crates below have under this name.

use crate::error::nurbs::NurbsFailure;
use crate::{Result, SolidError, Vec3};

pub mod basis;
pub mod linkage;

pub use solidcore_nurbs::form_fill::Refusal;
// the Coons corner join, which quad_cap qualifies its corners with
use solidcore_nurbs::form_fill::{compatible_corner, CORNER_JOIN_MM};
