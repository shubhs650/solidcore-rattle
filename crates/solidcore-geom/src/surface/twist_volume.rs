// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::twist_volume` has in this crate, besides all that the crates below have under this name.


use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::{is_zero, ZONE_TOL_3D};
use crate::geom::transform::Transform;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{max4, EFF_ZERO_DEG, INFINITE_PARAMETER, PI, UNDEF_DOUBLE};
use crate::surface::volume::p1::is_kind_of as volume_is_kind_of;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

pub use crate::surface::volume::p1::TWIST_VOLUME_TYPE;
