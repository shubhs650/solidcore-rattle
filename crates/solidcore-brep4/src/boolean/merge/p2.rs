// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p2` has in this crate, besides all that the crates below have under this name.


use std::collections::{BTreeMap, BTreeSet};

use crate::boolean::merge::p1;
use crate::boolean::merge::p1::MergeOptions;
use crate::boolean::merge::p1::VertexCopy;
use crate::boolean::topology_intersector::p1::Relations;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{native_failure, Failure, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::surface::surface::p2::{Surface, SurfaceKind};
use crate::topology::brep::p7::{self as brep_p7, MakeFaceOptions};
use crate::topology::edgeuse::{p1 as eu, p3 as eu3};
use crate::topology::topology as topo;
use crate::topology::{
    edge, loopuse, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, ShellId,
    VertexId,
};

/// A dereference of a null pointer upstream (undefined behaviour).
pub const fn dangling(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::InvalidInput { operation, reason }
}
