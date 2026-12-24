// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.


pub mod bead;

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
