// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::topology_solver::p1` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::error::intersect::IntersectFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::{Extent3d, LineHit};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, ObjectZoneTol, OperationCategory, PreferredSolution,
    SolutionPairType, SolutionRequested, SolverOperation, MAX_SOLVER_TREES,
};
use crate::geom::object::{Shape, ShapeMember};
use crate::geom::solution_array::{
    ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType, SortKey, MAX_TREES,
};
use crate::geom::tol::{zone_tol_3d, SmallTopoType};
use crate::geom::tree::Tree;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::intersect::point_class::PointClassification;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::query::face::p2::{
    point_classify_prepared, point_classify_requested, PointClassifyOptions,
};
use crate::surface::cone::ray::CylinderRay;
use crate::surface::surface::p2::{surface_cache, Surface, SurfaceKind, B_SPLINE_SURFACE_TYPE};
use crate::surface::surface_cache::p1::{AltCacheKey, AltSrfCacheType};
use crate::surface::trim_srf_cache::POINT_CLASS_UNKNOWN;

/// The objects a topology solve works on, as seen through their handles: the
/// geometry behind a tree object and the topology accessors the local solvers
/// call (upstream reaches these through casts of `SmObject*` and the
/// `SmVertex`/`SmEdge`/`SmFace`/`SmSurface` members).
// (the bound was that of `surface_solve_context` alone, but a proof can't call a `dyn`'s method that has one)
pub trait TopologyObjects<O: Copy + PartialEq> {
    /// Optional owning-face cache service for surface solves.
    fn surface_solve_context(
        &self,
    ) -> Option<Box<dyn crate::surface::surface::p1::SurfaceSolveContext<O> + '_>> {
        None
    }

    /// An optional live topology classifier for callers that can prepare trims in place.
    fn classify_face_point(
        &self,
        _k: &Kernel,
        _face: O,
        _uv: Point2,
        _tolerance: f64,
        _boundaries: bool,
        _use_uv: bool,
    ) -> Option<Result<i32>> {
        None
    }

    /// Optional live `Point3DClassify` test, including the native tolerance retry.
    fn classifies_on_face(
        &self,
        _k: &Kernel,
        _face: O,
        _point: Point3,
        _tolerance: f64,
    ) -> Option<Result<bool>> {
        None
    }

    /// Optional operation-local request for a UV trim needed by classification.
    fn uv_trim_preparation(&self) -> Option<&crate::query::brep::RayPreparation> {
        None
    }

    /// (not upstream, #26689) Whether `error`, from the local solve of one object pair, is
    /// a preparation this adapter has recorded and makes before it runs the whole solve
    /// again: the traversal then goes on to the other pairs, so one attempt records every
    /// preparation it reaches instead of only the first. The solve may then return `Ok`
    /// without the answers of the pairs that asked, so an adapter that says `true` must
    /// discard that result and run the solve again. `false` (the default) ends the solve
    /// with the error, as upstream.
    fn defers_preparation(&self, _error: &SolidError) -> bool {
        false
    }

    /// The cache associated with a B-rep handle. Adapters that expose B-reps
    /// provide this, or override `brep_trees` with their own tree storage.
    fn brep_cache(&self, _brep: O) -> Result<&crate::topology::brep_cache::BrepCache<O>> {
        Err(SolidError::invalid_input(
            "intersect::topology_solver::p1::TopologyObjects::brep_cache",
            "adapter has no B-rep cache mapping",
        ))
    }

    /// The B-rep's three cache trees, addressed by this adapter's handles.
    fn brep_trees(&self, brep: O) -> Result<super::p2::TopologyTrees<'_, O>> {
        const OP: &str = "intersect::topology_solver::p1::TopologyObjects::brep_trees";
        let cache = self.brep_cache(brep)?;
        // the caller's cache has no trees until its `build_trees` runs
        let not_built = || SolidError::intersect(OP, IntersectFailure::NotSetUp);
        Ok(super::p2::TopologyTrees {
            vertices: cache.vertex_tree().ok_or_else(not_built)?,
            curves: cache.curve_tree().ok_or_else(not_built)?,
            surfaces: cache.surface_tree().ok_or_else(not_built)?,
        })
    }

    /// The object represented by a typed shape member, inverse of `shape_member`.
    /// Only nonempty shape trees require this mapping; an unsupported adapter
    /// returns an input error rather than inventing an object handle.
    fn shape_member_object(&self, _member: ShapeMember) -> Result<O> {
        Err(SolidError::invalid_input(
            "intersect::topology_solver::p2::TopologyObjects::shape_member_object",
            "adapter has no shape-member mapping",
        ))
    }

    /// The geometry stored in a shape tree: vertices themselves, edge curves,
    /// and face surfaces. Shape trees use topology keys on the Rust side, whereas
    /// the upstream object lists store the corresponding geometry pointers.
    fn shape_geometry_object(&self, member: ShapeMember) -> Result<O> {
        let object = self.shape_member_object(member)?;
        match member {
            ShapeMember::Vertex(_) => Ok(object),
            ShapeMember::Edge(_) => self.edge_curve(object)?.ok_or_else(|| {
                SolidError::intersect(
                    "intersect::topology_solver::p2::shape_geometry_object",
                    IntersectFailure::EdgeWithoutCurve,
                )
            }),
            ShapeMember::Face(_) => self.face_surface(object),
            ShapeMember::Other => Err(SolidError::invalid_input(
                "intersect::topology_solver::p2::shape_geometry_object",
                "not a shape geometry member",
            )),
        }
    }

    /// The curve a curve handle refers to (the `SmCurve*` cast of a tree object).
    fn curve(&self, object: O) -> Result<&Curve>;

    /// The handle naming the analytic replacement (an `SmLine` of a straight
    /// curve) the curve cache of `curve` may make; `None` when there is none to
    /// name.
    fn analytic_curve_handle(&self, curve: O) -> Option<O>;

    /// `SmVertex::GetPoint`.
    fn vertex_point(&self, vertex: O) -> Result<Point3>;

    /// `SmVertex::GetTolerance`.
    fn vertex_tolerance(&self, vertex: O) -> Result<f64>;

    /// `SmCurve::GetEdge`: the edge a curve defines, if any.
    fn curve_edge(&self, curve: O) -> Result<Option<O>>;

    /// `SmEdge::GetCurve`: the handle of an edge's curve, if any.
    fn edge_curve(&self, edge: O) -> Result<Option<O>>;

    /// `SmEdge::GetInterval`.
    fn edge_interval(&self, edge: O) -> Result<Extent1d>;

    /// `SmEdge::GetTolerance`.
    fn edge_tolerance(&self, edge: O) -> Result<f64>;

    /// `SmSurface::GetFace`: the face a surface defines, if any.
    fn surface_face(&self, surface: O) -> Result<Option<O>>;

    /// `SmFace::GetSurface`.
    fn face_surface(&self, face: O) -> Result<O>;

    /// The surface a surface handle refers to (the `SmSurface*` of a face's
    /// `GetSurface`).
    fn surface(&self, surface: O) -> Result<&Surface>;

    /// `SmFace::GetUVDomain`.
    fn face_uv_domain(&self, face: O) -> Result<Extent2d>;

    /// `SmFace::GetTolerance`.
    fn face_tolerance(&self, face: O) -> Result<f64>;

    /// The B-rep and face record a face handle names, for the face members that work
    /// on the B-rep (`SmFace::PointClassify`). `None` (the default) is a handle the
    /// adapter cannot resolve: a gap in the caller's adapter, which the caller reports.
    fn face_entity(&self, face: O) -> Option<(&crate::topology::Brep, crate::topology::FaceId)> {
        let _ = face;
        None
    }

    /// Optional live lend of the B-rep and face record a face handle names, for the face
    /// members whose lazy queries edit the B-rep as upstream's do (`SmFace::CurveOnClassify`
    /// makes UV trim curves): `f` runs on the adapter's own B-rep, mutably. `None` (the
    /// default) leaves the caller to [`TopologyObjects::face_entity`].
    fn with_face_entity_mut(
        &self,
        _face: O,
        _f: &mut dyn FnMut(&mut crate::topology::Brep, crate::topology::FaceId) -> Result<()>,
    ) -> Option<Result<()>> {
        None
    }

    /// `SmSurface::GetOwner`.
    fn surface_owner(&self, surface: O) -> Result<Option<O>>;

    /// The member an edge or face handle is for `SmShape::IsInShape`.
    fn shape_member(&self, object: O) -> ShapeMember;

    /// `SmTol::GetZoneTol3d(const SmObject*)` of a non-null handle (`SM_USE_OLDTOL`):
    /// a topology object's own `GetTolerance`, a curve's edge's or a surface's face's
    /// tolerance (the system zone tolerance when it has none), a B-rep's tolerance,
    /// and the system zone tolerance for other objects.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] by default: an adapter that cannot resolve its handles
    /// to their B-rep entities.
    fn object_zone_tol_3d(&self, k: &Kernel, object: O) -> Result<f64> {
        let _ = (k, object);
        // UNPORTED(geom.tol): SmTol::GetZoneTol3d(const SmObject*) on a handle this
        // adapter does not resolve to its B-rep entity
        // Proof (unreachable): only Rayfire solvers read this; the library ones
        // (offset_geometry_creation, brep p2) pass a resolver or override
        // object_zone_tol_3d; 0 hits in the green difftest sweep.
        Err(SolidError::unported(
            "SmTol::GetZoneTol3d(const SmObject*)",
            "geom.tol",
        ))
    }
}
