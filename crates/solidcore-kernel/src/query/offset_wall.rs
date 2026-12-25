// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::offset_wall` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::query::offset_wall::*;

use crate::error::{Result, SolidError};
use crate::geom::extent3d::Extent3d;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::query::api_queries::{
    edge_closest_point, face_bounding_box, face_normal_at_uv, face_parameters_at_point,
    surface_closest_point,
};
use crate::query::distance_bound::surface_distance_lower_bound;
use crate::query::face::p1::point_on_face;
use crate::query::face_surface_feet;
use crate::surface::face_evaluation as fe;
use crate::surface::face_surface::FaceSurface;
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_wall::{
    medial_ball, mid_revolution, offset_bound, offset_relation, prove_kept_bound, Ball, Relation,
    Revolution, Side,
};
use crate::topology::brep::p1 as bp1;
use crate::topology::face::p2::{loops, outer_faceuse};
use crate::topology::loopuse::loop_edges;
use crate::topology::{edge, face};
use crate::{Brep, EdgeId, FaceId};

#[cfg(test)]
#[path = "offset_wall_tests.rs"]
pub mod tests;
