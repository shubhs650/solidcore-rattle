// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::edge_support::FanParameter;
use crate::blend::fillet_classification::{FilletClassObject, LegacyClassificationObjects};
use crate::blend::fillet_custom_solver::{InitialValues, JacobianLoad, OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::{
    BoundaryTrimmingType, FilletBrep, FilletGeom, FilletGeomId, FilletGeomType, FilletSolverId,
    FilletVertexType,
};
use crate::blend::fillet_intersector::HandlingAlgorithmType;
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_standard_solver::p1::CircularCrossSectionFsg;
use crate::blend::fillet_standard_solver::p1::LinearCrossSectionFsg;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::error::blend::{BaseSolverMethod, BlendFailure, SolverFailure};
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::matrix::Matrix;
use crate::geom::object::OBJECT_TYPE;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::{ClassObject, PointClassType};
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::cone::Cone;
use crate::surface::offset_surface::{closed_turn, SS_UNKNOWN};
use crate::surface::sphere::Sphere;
use crate::surface::surface::p1::evaluate_1st_derivatives;
use crate::surface::surface::p2::drop_vectors;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::face::p2 as face_p2;
use crate::topology::{edge, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::topology::{vertex, VertexuseId};

// ---- small types ----------------------------------------------------------------------

/// `SmFilStatus` (`SmFilletGeom.h`) is unit `blend.fillet_geom_p1`'s
/// [`FilStatus`] (one type per class): the
/// processing status of a solver and of fillet geometries, vertices and edges.
pub(crate) use crate::blend::fillet_geom::p1::FilStatus;

#[path = "p1/rails.rs"]
pub mod rails;
pub(crate) use crate::blend::ids::FilletSolverType;
pub use rails::{
    compute_support_edge, split_rail, split_rail_along, RailOwnership, RetainedRailOwnership,
};
