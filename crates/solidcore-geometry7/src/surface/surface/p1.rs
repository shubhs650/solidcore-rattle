// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p1::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::a_object::{CacheId, ObjectCacheType};
use crate::geom::assert_array::labels::FACE_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{directional_derivs, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{Branch, GlobalSolver, SolverOperation};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue};
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{
    is_zero_to_tol, scaled_zero2, tol3d, zone_tol_3d as kernel_zone_tol_3d, ScaledZero,
    SmallTopoType, ANG_TOL_RAD,
};
use crate::geom::tree::{AuxDataType, NodeClass, NodeData, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use std::borrow::Cow;

#[cfg(feature = "test-support")]
use crate::math::EFF_ZERO_DEG;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::certificate::{axis_foot, meridian_collapse, on_circle, Collapse, OnCircle};
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::plane::Plane;
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::surface::surface_cache::p1::{
    SolveModes, SurfaceCache, SurfaceCacheOptions, SurfaceCacheState,
};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

use super::p2::check_geometry_nesting;
use super::p2::cs_are_perpen_disjoint;
use super::p2::evaluate_geometric;
use super::p2::original_surface;
use super::p2::DropCurveFail;
use super::p2::NestedGeometry;
use super::p2::STEP_SURFACE_TYPE;
use super::p2::SURF_OF_EXTRUSION_TYPE;
use super::p2::SURF_OF_REVOLUTION_TYPE;
use super::{Surface, SurfaceContinuities, SurfaceKind};

// ---- tolerances of surfaces (SmTol co-ports) ----------------------------------------------

/// `SmTol::GetZoneTol3d(const SmObject*)` of a surface: its face's tolerance when it
/// has a face (the tolerance the B-rep cached on the surface,
/// [`Surface::owner_zone_tol_3d`]), else the system zone tolerance.
///
/// # Errors
///
/// Those of [`Surface::face_zone_tol_3d`]: [`SolidError::Unported`]
/// (`SmFace::GetTolerance`, `topology.face_p2`) for a surface with a face whose
/// tolerance was not cached on it.
pub fn zone_tol_3d(k: &Kernel, surface: &Surface) -> Result<f64> {
    match surface.face_zone_tol_3d()? {
        Some(tol) => Ok(tol),
        None => Ok(kernel_zone_tol_3d(k, SmallTopoType::NormalSize)),
    }
}

/// The caller's operation-scoped topology access for surface solves. Cache
/// preparation is mutable (it may attach UV trims); classification borrows the
/// prepared topology afterward. One context can serve several surfaces of the
/// same B-rep without keeping overlapping mutable borrows in their caches.
/// Preparation may update trims and tolerance metadata, not the input surface's
/// evaluated geometry or the intersected 3D curve. Numerical evaluation uses the
/// returned cache's exact surface copy, refreshed with the final face tolerance.
/// Retained caches are valid only for the same edit-free geometry/topology state.
pub trait SurfaceSolveContext<O: Copy + PartialEq> {
    /// Builds this surface's cache at the point the numerical operation first
    /// requests it, with its decomposition tree ready for the solve.
    ///
    /// # Errors
    /// Those of cache preparation and the caller's identity resolution.
    fn build_surface_cache(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        handle: Option<O>,
    ) -> Result<SurfaceCache<O>>;

    /// This surface's cache as `smsurf_GetSurfaceCache` hands it out to a reader that
    /// does not call `GetTree` (the state bits `GlobalPointSolve`'s fast-drop face
    /// test reads). Upstream's factory defers the tree during a Boolean operation, and
    /// upstream's tree build changes those bits (it turns point testing off on a face
    /// without UV trim curves), so a context that keeps face caches answers the cache
    /// without the deferred tree; by default the solve's cache. No build writes the
    /// point test bit here: whether the test runs is asked of the face (its loop uses)
    /// each time, so the answer does not depend on whether or how the face's cache was
    /// built before (upstream's does), as for the live readers (`intersect::point_class`,
    /// `topology::vertexuse`).
    ///
    /// Only those state bits are answered ([`SurfaceCacheState`]), read from a kept
    /// cache in place: the values the cache handed out would read.
    ///
    /// # Errors
    /// As [`SurfaceSolveContext::build_surface_cache`].
    fn surface_cache_without_get_tree(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        handle: Option<O>,
    ) -> Result<SurfaceCacheState<O>> {
        self.build_surface_cache(k, surface, handle)?.state()
    }

    /// This surface's cache for a solve that only reads it, as
    /// [`SurfaceSolveContext::build_surface_cache`] builds it: a context that keeps
    /// face caches may hand every such reader one copy of a kept cache
    /// ([`LentSurfaceCache::Shared`]) when reads leave that copy as it was; by default
    /// the cache built for this solve.
    ///
    /// # Errors
    /// As [`SurfaceSolveContext::build_surface_cache`].
    fn lend_surface_cache(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        handle: Option<O>,
    ) -> Result<LentSurfaceCache<O>> {
        self.build_surface_cache(k, surface, handle)
            .map(LentSurfaceCache::Owned)
    }

    /// Read-only classification of the topology prepared by this context.
    fn face_queries(&self) -> Option<&dyn FaceQueries<O>>;

    /// The geometric interval of a bounded line operand, if this context has one.
    /// A window used to search for contacts does not supply an operand interval.
    fn line_operand_interval(&self, _curve: O) -> Option<Extent1d> {
        None
    }

    /// The searches of the certified line pass this context's operation keeps for its
    /// solves that repeat one on the same inputs
    /// ([`crate::surface::surface::certified_line::LinePasses`]; not upstream). By default
    /// none: every solve searches.
    fn line_passes(
        &self,
    ) -> Option<&core::cell::RefCell<crate::surface::surface::certified_line::LinePasses>> {
        None
    }
}

/// The caller's face-aware cache preparation for a surface/surface intersection.
///
/// `handles` name the two intersected surfaces in their caches (the first is the
/// dispatching surface, the second its argument); each is passed to
/// [`SurfaceSolveContext::build_surface_cache`] when a cache is first requested.
pub struct SurfaceIntersectContext<'a, O: Copy + PartialEq> {
    /// The operation-scoped cache and face service.
    pub solver: &'a mut dyn SurfaceSolveContext<O>,
    /// The handles naming the two surfaces in their caches.
    pub handles: [Option<O>; 2],
}

/// [`is_point_valid`] with the trimmed cache's operation-scoped face queries, in a
/// solve running in `modes` (its point test, not the cache's built one).
/// As upstream's `sm_IsPointValid`, a failed native classification keeps the
/// candidate; an unavailable Rust capability still propagates as `Unported`.
///
/// # Errors
/// Missing owning-face context and unported classification dependencies.
pub fn is_point_valid_with<O: Copy + PartialEq>(
    k: &Kernel,
    owner: Option<TreeOwner>,
    cache: &SurfaceCache<O>,
    modes: SolveModes,
    uv: Point2,
    tolerance: Option<f64>,
    faces: Option<&dyn FaceQueries<O>>,
) -> Result<bool> {
    if !is_surface_cache_owner(owner) {
        return Ok(true);
    }
    Ok(
        ignore_native_classification(cache.point_test_with_under(k, modes, uv, tolerance, faces))?
            .is_none_or(|(valid, _)| valid),
    )
}

/// Whether the generatrix `gen` lies within `tol` of the circle its arc test nominated
/// (`frame`'s origin and Z axis, `radius`).
///
/// A circle (an [`crate::curve::ellipse::Ellipse`] of the circle class whose two radii are
/// equal) is its own arc by definition: its arc test returns its own placement and radius,
/// not a circle fitted to samples ([`crate::curve::ellipse::Ellipse::is_arc`]), so it is
/// [`OnCircle::Within`] at any `tol`; its NURB only represents that circle, to rounding.
/// Any other curve is bounded over its whole NURB ([`on_circle`]), and a curve without an
/// exact NURB form is [`OnCircle::Unproved`].
///
/// # Errors
///
/// Those of [`on_circle`].
pub fn generatrix_on_circle(
    k: &Kernel,
    gen: &Curve,
    frame: &crate::geom::axis2_placement::Axis2Placement,
    radius: f64,
    tol: f64,
) -> Result<OnCircle> {
    if is_exact_circle(gen) {
        return Ok(OnCircle::Within);
    }
    match gen.b_spline_base().and_then(|b| b.gw_nurb()) {
        Some(nurb) => on_circle(k, nurb, frame.origin(), frame.z_axis(), radius, tol),
        None => Ok(OnCircle::Unproved),
    }
}
