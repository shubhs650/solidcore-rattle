// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edge` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::edge::*;

use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same_to_tol, scaled_zero2};
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::topology::face::p2 as face2;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopuseId;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

/// `SmEdge::GetType`: `SmEdge_TYPE`.
pub const TYPE: i64 = 16016;
