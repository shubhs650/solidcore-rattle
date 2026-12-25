// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::swept_turn` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::defect;
use super::find_side_edgeuse;
use super::missing_defect;
use super::new_corner_vertex;
use super::radial;
use super::NO_PRIMARY_EU;
use super::OP_NX2;
use crate::blend::blend_corner::swept::SweptTurn;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::error::{EntityRef, Result};
use crate::intersect::point_class::PointClassType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edgeuse::p1 as eu1;

/// Why a missing edge use or face the swept turn's classification found is the kernel's fault.
pub const CLASSIFIED: &str = "the swept turn's unblended edge use, side edge use or common face is \
     not found, though the swept classification makes a swept turn only where the same \
     lookups find all three";
