// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p10` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::{BSPLINE_CURVE_TYPE, LINE_TYPE};
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef, Shape};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::brep::p1;
use crate::topology::brep::p6;
use crate::topology::brep::p9;
use crate::topology::brep_cache::{make_brep_cache, CacheObject, CacheSource};
use crate::topology::brep_data::{BrepData, TopologyData, NO_OBJECT, UNSURE};
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::shell::{ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::{
    edge, vertex, Brep, BrepId, Edge, EdgeId, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse,
    FaceuseId, Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId,
    Vertex, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

/// `SM_HEALER_VERSION`: B-rep data written by an older healer is healed when read.
pub const HEALER_VERSION: u64 = 10;
