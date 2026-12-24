// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep_data` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// `UNSURE`: the "not set" value of an `SmBoolean`.
pub use crate::error::SM_UNSURE as UNSURE;
