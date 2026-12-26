// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::rollover` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::blend_corner::rollover::*;
pub use ::solidcore_blend4::blend::blend_corner::rollover::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod crease;
pub mod geometry;

use std::collections::{BTreeMap, BTreeSet};

use crate::blend::blend_corner::mixed::{leaving, mixed_ring};
use crate::blend::chain_seams::{analytic_seam_in_gap, TurnedSeam};
use crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::error::{Result, SolidError};
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::query::face::p1::{point_3d_classify_at, Point3dClassifyOptions};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::seam_turn::turn_seam;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
