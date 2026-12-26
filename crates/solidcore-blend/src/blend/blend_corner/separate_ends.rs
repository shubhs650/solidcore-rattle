// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::separate_ends` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::blend_corner::separate_ends::*;
pub use ::solidcore_blend5::blend::blend_corner::separate_ends::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_corner::mixed::leaving;
use crate::blend::blend_refusal::{round_too_small, setback_below_resolution};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError, SM_ERR};
use crate::geom::certified::{cross_length, distance, next_down, next_up, unit, unit_error};
use crate::geom::expansion;
use crate::geom::extent3d::Extent3d;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::math::gamma;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, FaceId, VertexId};

pub mod corridor;

use corridor::{
    check_corridor, placed_rail_limit, rail_reach, resolved_vertex, Clearance, Corridor,
};
pub use selection::{plan, SeparateEndPlan};
