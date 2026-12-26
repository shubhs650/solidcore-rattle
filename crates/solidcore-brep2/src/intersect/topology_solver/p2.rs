// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::topology_solver::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::intersect::topology_solver::p2::*;

use super::p1::TopologyObjects;
use super::p1;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::{
    GlobalSolve, OperationCategory, SolutionRequested, SolverOperation,
};
use crate::geom::object::{Shape, ShapeMember};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::solution_array::{Solution, SolutionArray, SolutionType, SortKey};
use crate::geom::tol::{are_same, zone_tol3d};
use crate::geom::tree::{AuxDataType, Tree, TreeOwner};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec2};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::query::face::p2 as qf2;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::POINT_CLASS_UNKNOWN;

/// (not upstream, #26758) Whether the segment `segment` may come within `tol` of `bbox`;
/// false only when it provably cannot. The box, grown by `tol` along each axis (a box
/// holding every point within `tol` of it) and by a margin far above this test's
/// rounding, is clipped against the segment one axis at a time (the slab test). A box that holds its object (the cache's boxes hold their vertex, edge or face
/// grown by its tolerance, which the box cull already relies on) is then met by every
/// segment that comes within `tol` of the object. An empty box or a non-finite value
/// answers true, leaving the decision to the box cull.
/// (not upstream, #26758) Whether a face on `surface` lies inside the box the B-rep gives it,
/// so the segment cull may skip the face when the query segment misses that box. A face box
/// is made from the face's edges and vertices when the surface is linear in one direction
/// (`query::face::p1::loose_face_box`): that holds the face only where the lines of that
/// direction are straight across the face, ending on its edges, as on a plane (a planar face
/// lies in the hull of its edges) or a cylinder or cone. A spline linear in a direction of
/// several spans bends at an inner knot that is no edge, and may leave that box (a review case
/// on #26759); a surface of revolution or extrusion may be such a spline; a sphere's or a
/// torus's box is that of the surface itself. A surface that keeps a procedural definition or
/// a fitted net may be evaluated off the net its box holds. So only planes, cones (cylinders),
/// spheres and tori with neither are skipped; every other face is kept.
pub fn face_box_holds_surface(surface: &Surface) -> bool {
    use crate::surface::surface::SurfaceKind;
    matches!(
        surface.kind(),
        SurfaceKind::Plane(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
    ) && surface.procedural_definition().is_none()
        && !surface.net_is_fitted()
}

/// The three B-rep cache trees, with object handles resolved by the adapter.
/// These are the `GetVertexTree`, `GetCurveTree`, and `GetSurfaceTree` views.
#[derive(Debug, Clone, Copy)]
pub struct TopologyTrees<'t, O> {
    /// Vertices.
    pub vertices: &'t Tree<O>,
    /// Edge curves.
    pub curves: &'t Tree<O>,
    /// Face surfaces.
    pub surfaces: &'t Tree<O>,
}

/// Options shared by the static topology-solver entry points.
#[derive(Debug, Clone, Copy)]
pub struct TopologySolveOptions<'v> {
    /// Operation to solve.
    pub operation: SolverOperation,
    /// Which solutions to keep.
    pub requested: SolutionRequested,
    /// Geometric tolerance.
    pub tolerance_3d: f64,
    /// Initial squared best answer (including the signed convention).
    pub best_answer_so_far_sq: f64,
    /// Optional operation vectors, empty for the upstream null pointer.
    pub opt_vectors: &'v [crate::math::Vec3],
}
