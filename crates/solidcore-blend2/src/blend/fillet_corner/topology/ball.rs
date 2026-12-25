// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::ball` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{defect, missing_defect, new_corner_vertex, NO_PRIMARY_EU, OP_NX2};
use crate::blend::blend_corner::ball::BallCorner;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::error::{EntityRef, Result};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::Brep;

/// Why a missing face of the ball corner's ring is the kernel's fault.
pub const NO_RING_FACE: &str = "two edge uses next to each other in the ball corner's ring share \
     no face, though the ball's classification makes a ball only of a ring with a face between \
     each two";
