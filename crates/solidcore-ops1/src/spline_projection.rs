// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `spline_projection` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::curve::spline_projection as kernel;
use solidcore_convert as convert;
use solidcore_record::brep::{Curve, Surface};
use solidcore_record::{Plane, Vec3};

use crate::{Error, Result};

pub(crate) use crate::prism::{PlanarPiece, PlanarSpline};
