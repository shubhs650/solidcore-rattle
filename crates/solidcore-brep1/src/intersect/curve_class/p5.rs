// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p5::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p5::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p5::*;

use super::p1::{
    missing_defect, out_of_bounds, set_xsect_curve_through_point, EDGE_NO_VERTEX, EVAL_1ST,
};
use super::p2::refine_cci_to_surfaces_in;
use super::p2::RefineCci;
use super::p6::Imprint;
use super::p6::ReadOnly as ReadOnlyImprint;
use super::{
    make_consistent_classifications, src_zone_tol_3d_of, CurveClassification, CurveInterval,
};
use crate::curve::contact::NativeSupport;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{
    map_to_1d_on_curve, xsect_tol3d, xsect_tol_3d_from_zones, ANG_TOL_DEG, USE_DEFAULT,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, periodic_trim_witness, ClassGeometry, ClassObject, ClassObjectKind,
    PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max3, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::math::NOW;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::Brep;
use crate::EntityRef;

/// A point class inside an object of the classification (an edge, a face or a region).
pub fn contained_mid(c: PointClassType) -> bool {
    matches!(
        c,
        PointClassType::Edge | PointClassType::Face | PointClassType::Region
    )
}
