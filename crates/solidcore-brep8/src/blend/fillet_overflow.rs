// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_overflow` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::blend::fillet_overflow::*;
pub(crate) use ::solidcore_brep7::blend::fillet_overflow::*;

pub mod shallow_bore;

pub use shallow_bore::shallow_bore_creases;

use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CliffInput, OverflowDrop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, BrepQuery, SideObject, SidedFaceServices};
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2::classify_free_curve_on_face;
use crate::topology::{edge, face, vertex, Brep, BrepId, EdgeId, EdgeuseId, FaceId, VertexId};
