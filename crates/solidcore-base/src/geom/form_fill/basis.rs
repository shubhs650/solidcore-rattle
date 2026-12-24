// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::form_fill::basis` has in this crate, besides all that the crates below have under this name.


use crate::{Result, Vec3};
use solidcore_nurbs::form_fill::basis as moved;

/// The U index, V index and scalar coefficient of a tensor derivative row.
pub use solidcore_nurbs::form_fill::basis::Term;
