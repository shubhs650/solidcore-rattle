// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::mixed` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::defect;
use super::missing_defect;
use super::new_corner_vertex;
use super::NO_PRIMARY_EU;
use super::OP_NX2;
use crate::blend::blend_corner::mixed::{mixed_ring, MixedCorner};
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::error::{EntityRef, Result};
use crate::intersect::point_class::PointClassType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::EdgeuseId;

/// Why a blend geometry without its solver is the kernel's fault.
pub const NO_GEOM_SOLVER: &str = "a blend's geometry does not name its solver, though each geometry \
     is made naming the solver it belongs to";
