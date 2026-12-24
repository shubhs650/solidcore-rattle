// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::ordered_solve` has in this crate, besides all that the crates below have under this name.

use crate::error::nurbs::{LinearSolveFailure, NurbsFailure};
use crate::SolidError;

pub use solidcore_nurbs::ordered_solve::{Band, Normal, MAX_COORDINATES, MAX_SHARED_UNKNOWNS};
