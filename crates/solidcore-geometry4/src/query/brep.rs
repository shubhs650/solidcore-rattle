// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::brep::*;

pub mod ray;
pub use ray::PreparationRequest;

use core::cell::OnceCell;
use crate::error::intersect::IntersectFailure;
use crate::error::query::QueryFailure;
use crate::error::{native_failure, EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeValue, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::tol::SmallTopoType;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Counted;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::query::edge as qe;
use crate::query::face::{p1 as qf1, p3 as qf3};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep_cache::arena_identity;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::face;
use crate::topology::vertex;
use crate::topology::BrepId;
use crate::topology::FaceId;
use crate::topology::NamingScheme;
use crate::topology::RegionId;

pub const OP_TIGHT_BOX: &str = "query::brep::calculate_tight_bounding_box";
