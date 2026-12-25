// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::thin_features` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use crate::blend::feature_executive::{defeature_and_rebuild, remove_patch_rims, RebuildBrepType};
use crate::boolean::api_brep::{boolean_difference, boolean_union};
use crate::error::offset::OffsetFailure;
use crate::error::{Reason, Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::offset::offset_executive::consumed::{beyond_shoulder, plane, within_width};
use crate::offset::wall_room::{feature_wall_room, thicker_under_a_cap, WallRoom};
use crate::primitive::api_primitives::create_sphere;
use crate::query::distance_bound::face_distance_lower_bound;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p2::is_manifold_solid;
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, loopuse, vertex, Brep, EdgeId, FaceId};

pub use crate::offset::wall_room::ThickWall;
