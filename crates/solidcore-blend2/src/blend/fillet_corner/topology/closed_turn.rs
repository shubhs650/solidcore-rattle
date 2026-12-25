// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::closed_turn` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{defect, missing_defect, need, new_corner_vertex};
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::error::{EntityRef, Result, SolidError};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::{edge, Brep};

pub const OP: &str = "blend::fillet_corner::topology::make_closed_turn_topology";
