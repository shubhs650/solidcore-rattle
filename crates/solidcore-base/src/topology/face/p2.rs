// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER, SM_FALSE, SM_TRUE,
};
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Rng;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopId;
use crate::topology::LoopuseId;
use crate::topology::RegionId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

/// `UNSURE`: the "not yet known" value of an `SmBoolean` such as
/// [`crate::topology::Face::rectangular_trim`].
pub use crate::error::SM_UNSURE as UNSURE;
