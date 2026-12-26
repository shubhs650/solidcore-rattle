// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p1` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;
pub(crate) use crate::blend::fillet_executive::supported::is_radius_supported;
pub(crate) use crate::blend::fillet_executive::supported::SUPPORTED_TOLERANCES;
use crate::blend::fillet_geom::p1::{FilStatus, FilletCornerType, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_law::null_defect;
pub(crate) use crate::blend::fillet_law::{
    BSPLINE_FILLET_LAW_TYPE, FILLET_LAW_TYPE, LINEAR_FILLET_LAW_TYPE,
};
pub(crate) use crate::blend::fillet_standard_solver::p1::{FilletLaw, FilletLawKind};
#[cfg(feature = "test-support")]
use crate::blend::round_room::RoundRefusal;
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::error::blend::BlendFailure;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::Surface;
use crate::topology::brep::{p4 as brep_p4, p5 as brep_p5};
use crate::topology::edge as topo_edge;
use crate::topology::face::{p1 as face_p1, p2 as face_p2};
use crate::topology::{loopuse, vertex, Brep, EdgeId};
