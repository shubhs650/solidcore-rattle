// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p2` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeMap;

use crate::curve::curve::p2::is_curve_class;
use crate::curve::curve::{p8::CurveIntersectOptions, Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, native_failure, EntityRef, Failure, Result, SolidError, SM_ERR,
    SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::{self, BREP_TYPE};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{zone_tol3d, ZONE_TOL_3D};
use crate::geom::tree::NodeGeomType;
use crate::heal::gap::{EdgeEdgeGap, VertexEdgeGap};
use crate::intersect::curve_class::p1::{CurveClassification, IntervalPosition};
use crate::intersect::curve_class::p7::CoincidentMaybe;
use crate::intersect::curve_class::ClassificationInit;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep as qbrep;
use crate::query::edge as qedge;
use crate::query::face::p1 as qface1;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::brep::p1;
use crate::topology::brep_cache;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::edge::AttributeFilter;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1::{self as eu1, UvTrimCurveArg};
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p3 as face3;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    vertex, Brep, BrepEdit, BrepId, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, FaceId,
    ObjectHandle, RegionId, Shell, ShellId, Vertex, VertexId, Vertexuse, VertexuseId,
    VertexuseOwner,
};

/// What [`ArenaNotifyState::seed`] has visited, for the tests of the callers that must not
/// seed a whole B-rep for each edit they make (solidcraft#15786). Compiled only for tests.
/// Counted on the thread that seeds: `cargo test` runs a crate's tests side by side in one
/// process, and a process-wide counter would mix in the seedings of every other test that
/// touched a B-rep while the measuring test ran (#29786).
#[cfg(feature = "test-support")]
pub mod seeded {

    use std::cell::Cell;

    thread_local! {
        pub static CALLS: Cell<u64> = const { Cell::new(0) };
        pub static ENTITIES: Cell<u64> = const { Cell::new(0) };
    }

    pub fn note(entities: usize) {
        CALLS.with(|c| c.set(c.get() + 1));
        ENTITIES.with(|c| c.set(c.get() + entities as u64));
    }
}
