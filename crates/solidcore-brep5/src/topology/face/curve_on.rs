// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::curve_on` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionType;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::query::brep::BrepFaceServices;
use crate::topology::brep_cache::CacheObject;
use crate::topology::face::{p1, p2};
use crate::topology::{Brep, FaceId};

pub const OP: &str = "topology::face::curve_on";
