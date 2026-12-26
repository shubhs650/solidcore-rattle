// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `datum` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::datum::*;
pub use ::solidcore_ops2::datum::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::error::ErrorKind;
use solidcore::geom::datum as kd;
use solidcore_record::brep::{Brep, Curve, Surface};

use crate::face_surface::{Exact, FaceSurface};
use crate::label::edge_curve_interval;
use crate::session::{run, Answer};
use crate::{Error, Result};

pub use cad_refusals::DatumRefusal;

#[cfg(test)]
// The tests check against closed forms (unit normals, distances); ops itself computes none.
#[allow(clippy::disallowed_methods)]
pub mod tests;
