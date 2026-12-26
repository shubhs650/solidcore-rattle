// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::point_class::*;
pub(crate) use ::solidcore_geometry3::intersect::point_class::*;
pub(crate) use ::solidcore_geometry4::intersect::point_class::*;

use crate::error::intersect::IntersectFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::assert_array::labels::{FACE_TYPE, SPACE_BEND_TYPE, SPACE_UNBEND_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject};
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::UNINIT_TOL;
use crate::geom::tol::ZONE_TOL_3D;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::NoObject;
use crate::surface::volume::Volume;
use crate::topology::edge;
use crate::topology::edgeuse;
use crate::topology::face;
use crate::topology::loopuse;
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::FaceId;

/// `SmVolume::EvaluatePoint(uvw, point)` (compounding, the default).
pub fn volume_evaluate_point(volume: &Volume, uvw: Point3) -> Result<Point3> {
    volume.evaluate_point(uvw, true)
}
