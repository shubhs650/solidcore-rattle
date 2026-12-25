// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p8` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, ErrorKind, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::point_set::{PointContainment, PointSequence};
use crate::geom::solution_array::{SolutionArray, SolutionType, SortKey};
use crate::geom::tol::{self, SmallTopoType};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p3::{self, DeleteFaceOptions};
use crate::topology::brep::p5::{self, EdgeInFace};
use crate::topology::brep::p7::{self, FaceCurvesInput};
use crate::topology::brep::{p1, p9};
use crate::topology::edge::NotifyEnv;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse;
use crate::topology::topology_traverser::Marks;
use crate::topology::trimming_tools::curve_loops::{
    CurveIntersections, CurveKey, CurveLoops, IsoXSectSegment, LoopObject, StoreDomains,
};
use crate::topology::trimming_tools::{find_outer_loops, loop_polygon};
use crate::topology::vertex;
use crate::topology::{Brep, EdgeId, FaceId, LoopId, RegionId, ShellId, VertexId};

/// The state the Euler operators of the face builders take: the caller's notification
/// environment, the topology marks of [`p3::delete_face`] and the identity the new
/// faces' surfaces are owned under (see [`p7::make_face_with_curves`]).
pub struct FaceBuildEnv<'a, 'e> {
    /// The notification environment.
    pub env: &'a mut NotifyEnv<'e>,
    /// The topology marks.
    pub marks: &'a mut Marks,
    /// The identity of a new face (`this` of `SmFace`, the owner of its surface).
    pub this_face: &'a dyn Fn(FaceId) -> ObjectRef,
}
