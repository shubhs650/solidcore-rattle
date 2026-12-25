// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::end_corners` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    find_side_edgeuse, missing_defect, need, new_corner_vertex, radial, shape_not_built,
    NO_SOLVER_OF_BLENDED_EU, NO_SOLVER_SURFACE,
};
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_solver::p1::seam_periods;
use crate::error::blend::{BlendFailure, CornerShape};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{Solution, SolutionType};
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p2::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::normalized_evaluate_read_only;
use crate::topology::{vertex, Brep, EdgeuseId, ObjectHandle, VertexId};

pub const OP: &str = "blend::fillet_corner::topology::end_corners";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}
