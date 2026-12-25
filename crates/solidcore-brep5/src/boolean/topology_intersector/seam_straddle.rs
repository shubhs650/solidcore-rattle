// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::seam_straddle` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::solution_array::SolutionObject;
use crate::intersect::point_class::{ClassObject, PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::max2;
use crate::topology::proto_topology::{ProtoTopologyManager, SeamStraddle};

pub const OP: &str = "boolean::topology_intersector::seam_straddle::define_proto_vertices_on_seams";
