// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry5::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry7::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry10::surface::surface::assert_valid::*;

use crate::math::det;
use std::borrow::Cow;
use std::collections::BTreeSet;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::TANGENT_FIELD_TYPE;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::error::nurbs::NurbsFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::labels::{
    AXIS2_PLACEMENT_TYPE, B_SPLINE_SURFACE_TYPE, CONE_TYPE, CRV_ON_SURF_TYPE, CYLINDER_TYPE,
    FACE_TYPE, OFFSET_SURFACE_TYPE, PLANE_TYPE, SPHERE_TYPE, SRF_IN_VOLUME_TYPE, SURFACE_TYPE,
    SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE, TORUS_TYPE, TORUS_WITH_SPINDLE_APEX,
};
use crate::geom::assert_array::{
    assert_label_list, AssertArray, AssertReport, AssertReportLabel, ObjectKey, ReportSpec,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_point_distance, plane_point_distance};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{OperandObject, SolutionType};
use crate::geom::tol::{
    approx_tol3d, approx_tol_3d, are_same, are_same_to_tol, is_degenerate_curve, is_zero,
    is_zero_to_tol, tol3d, xsect_tol_3d_from_zones, zone_tol_3d, zone_tol_3d_of_curve,
    SmallTopoType, ANG_TOL_DEG, ZONE_TOL_3D,
};
use crate::geom::vector3d::asin as sm_asin;
use crate::kernel::Kernel;
use crate::math::{
    max2, min2, rad_to_deg, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD,
    EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::ControlPointNet;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, UNIT};
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surf_of_extrusion::{CurveOrientType, SurfOfExtrusion};
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::torus::Torus;

use crate::topology::brep_cache::CacheObject;

use super::p1::SurfaceSolveContext;
use super::p2::{CURVE_BOUNDED_SURFACE_TYPE, MAX_GEOMETRY_NESTING};
use super::{Surface, SurfaceKind};

pub mod wrapped;
