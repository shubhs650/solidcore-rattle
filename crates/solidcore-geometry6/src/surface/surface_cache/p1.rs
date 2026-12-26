// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurfaceCache`, part 1: the cache object ([`SurfaceCache`]) with its simple
//! queries, the decomposition node data ([`BezierAux2d`], [`BezierPatch`]) with their
//! lazily built polar boxes, the boundary bounding planes of a patch
//! ([`PatchBoundaryBoundingPlanes`]), the alternate curve caches ([`AltSrfCache`]),
//! the Bezier approximation and size tolerances of sub-patches, the top of the
//! decomposition tree and the classification of its leaves against a face.
//!
//! Upstream: `source/SMLib/src/SmSurfaceCache.cpp`, `source/SMLib/inc/SmSurfaceCache.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`PatchBoundaryBoundingPlanes`], [`PB_SAMPLE_COUNT`] | `SmPatchBoundaryBoundingPlanes`, `SM_PB_SAMPLECOUNT` |
//! | [`PatchBoundaryBoundingPlanes::new`]              | `SmPatchBoundaryBoundingPlanes(const SmSurface*, const SmExtent2d&)` |
//! | `Drop` (implicit)                                 | `~SmPatchBoundaryBoundingPlanes`                 |
//! | [`PatchBoundaryBoundingPlanes::compute_bounding_planes`] | `ComputeBoundingPlanes`                    |
//! | [`PatchBoundaryBoundingPlanes::create_boundary_curve_for_index`] | `CreateBoundaryCurveForIndex`      |
//! | [`PatchBoundaryBoundingPlanes::boundary_uv_end_points`] | `GetBoundaryUVEndPoints`                   |
//! | [`check_bounding_plane_separating_halfspace`]     | `sm_CheckBoundingPlaneSeparatingHalfspace` (static) |
//! | [`compute_plane_from_3_points`], [`PlaneFrom3Points`] | `sm_ComputePlaneFrom3Points` (static)        |
//! | [`compute_bezier_approximation`], `compute_bezier_approximation_memo` (crate) | `sm_ComputeBezierApproximation` (static) |
//! | `PoleMemo`                                      | (none: see the singularity memo deviation)       |
//! | [`cull_array`]                                    | `sm_CullArray` (static)                          |
//! | [`BezierAux2d`], [`BezierAux2d::uv_domain`]       | `SmBezierAux2d`, `GetUVDomain`                   |
//! | [`SurfaceCache::polar_box`], [`SurfaceCache::polar_box_unstored`] | `SmBezierAux2d::GetPolarBox`     |
//! | [`SurfaceCache::build_polar_box`]                 | `SmBezierAux2d::BuildPolarBox`                   |
//! | [`BezierPatch`], [`BezierPatch::pseudo_box`], [`BezierPatch::bezier`] | `SmBezierPatch`, `GetPseudoBox`, `GetBezierPtr` |
//! | [`AltSrfCache`], [`AltSrfCacheType`], [`AltCacheKey`] | `SmAltSrfCache`, `SmAltSrfCacheType`, the user data arguments |
//! | [`AltSrfCache::new`]                              | `SmAltSrfCache::SmAltSrfCache`                   |
//! | `Drop` (implicit)                                 | `SmAltSrfCache::~SmAltSrfCache`                  |
//! | [`AltSrfCache::match_cache`]                      | `SmAltSrfCache::MatchCache`                      |
//! | [`AltSrfCache::copy_of_curves`], [`AltSrfCache::copy_of_curves_partial`], [`CopyOfCurves`] | `SmAltSrfCache::GetCopyOfCurves` |
//! | [`SurfaceCache`], [`SurfaceCacheOptions`], [`SurfaceCache::new`] | `SmSurfaceCache`, its constructor arguments, the field initialisation of `SmSurfaceCache::SmSurfaceCache` (see deviations) |
//! | [`SurfaceCache::has_cached_curves`]               | `SmSurfaceCache::HasCachedCurves`                |
//! | [`SurfaceCache::find_unmarked_leaf_node`]         | `SmSurfaceCache::FindUnmarkedLeafNode`           |
//! | [`SurfaceCache::first_bezier_patch`]              | `SmTreeNode::GetFirstBezierPatch` (unit `geom.tree`) on the cache's data |
//! | [`SurfaceCache::surface_continuity`]              | `SmSurfaceCache::GetSurfaceContinuity` (see deviations) |
//! | [`SurfaceCache::connected_region`], [`ConnectedRegion`] | `SmSurfaceCache::GetConnectedRegion`       |
//! | [`SurfaceCache::mark_face_containment`]           | `SmSurfaceCache::MarkFaceContainment`            |
//! | [`SurfaceCache::mark_face_containment_with`], [`FaceContainmentClassifier`] | `MarkFaceContainment` with the virtual `PointClassify` of a derived cache |
//! | [`SurfaceCache::build_tree_top`]                  | `SmSurfaceCache::BuildTreeTop`                   |
//! | [`SurfaceCache::iso_boundary_curves`], [`IsoBoundaryCurves`] | `SmSurfaceCache::GetIsoBoundaryCurves` |
//! | [`SurfaceCache::size_tolerances_from_corners`], [`SizeTolerances`] | `ComputeSizeTolerances` (corner point version) |
//! | [`SurfaceCache::size_tolerances_from_surface`]    | `ComputeSizeTolerances` (surface version)        |
//! | [`SurfaceCache::corners`], [`Corners`]            | `SmSurfaceCache::GetCorners`                     |
//! | [`SurfaceCache::face`]                            | `SmSurfaceCache::GetFace`                        |
//! | [`SurfaceCache::point_test`]                      | `SmSurfaceCache::PointTest`                      |
//! | [`SurfaceCache::point_classify`]                  | `SmSurfaceCache::PointClassify`                  |
//! | [`SurfaceCache::point_test_with`], [`SurfaceCache::point_classify_with`] | virtual trimmed-cache point queries with an operation-scoped face service |
//! | [`SurfaceCache::is_trimmed`]                      | the retained `SmTrimSrfCache` dynamic type       |
//! | [`SurfaceCache::implant_edgeuse`], [`SurfaceCache::implant_poly_edge`] | `ImplantEdgeuse`, `ImplantPolyEdge` (base class) |
//! | [`SurfaceCache::process_boundary_curves`]         | `GetProcessBoundaryCurves`                       |
//! | [`SurfaceCache::patch_count`], [`SurfaceCache::patch_at`] | `GetPatchCount`, `GetPatchAt`            |
//! | [`SurfaceCache::u_continuities`], [`SurfaceCache::v_continuities`] | `GetUContinuitiesArray`, `GetVContinuitiesArray` |
//! | [`SurfaceCache::surface`]                         | `SmSurfaceCache::GetSurface`                     |
//! | [`SurfaceCache::patch_boundary_bounding_planes`]  | `GetPatchBoundaryBoundingPlanes`                 |
//! | [`TYPE`], [`TYPE_STRING`], [`SurfaceCache::type_code`], [`SurfaceCache::type_string`] | `GetType`, `GetTypeString` (`SM_COMMON`) |
//! | [`is_kind_of`], [`SurfaceCache::is_kind_of`]      | `SmSurfaceCache::IsKindOf`                       |
//!
//! Deviations:
//! - **Ownership.** Upstream holds a pointer to its surface; the cache owns the
//!   [`Surface`] it is built for (moved in, so its owner is kept). The surface's
//!   handle in the caller's object space (`O`, see [`crate::geom::tree`]) is optional;
//!   it is what `mBA_pSurface` of a node compares against. Subdivision surfaces
//!   (`m_sSubdivisionSurfaces`) are kept with their handles.
//!   [`PatchBoundaryBoundingPlanes`] does not hold the surface: its methods take it.
//! - **Node data.** `SmTreeNode::m_pData` points at an `SmBezierPatch` (in the cache's
//!   `m_sBezMgr`) or an `SmBezierAux2d` (in `m_sAuxMgr`). Here the tree node keeps the
//!   fields the tree itself reads ([`SurfaceAux`]: split direction, mark, class, face,
//!   surface) and the arena slot of the rest, which lives in the cache's
//!   [`SurfaceCache::patches`] / [`SurfaceCache::auxs`] arenas in allocation order.
//!   `m_pOwningTreeNode` is [`BezierAux2d::owning_tree_node`]. The vertex, edge-use and
//!   poly-edge lists are `Vec`s of caller handles. The tree learns the surface handle
//!   ([`Tree::set_owner_surface`], `SmSurfaceCache::GetSurface` behind
//!   `SmTree::GetOwnerObject`); as the tree cannot reach the arenas,
//!   [`SurfaceCache::first_bezier_patch`] answers `SmTreeNode::GetFirstBezierPatch`
//!   for cache trees.
//! - **Construction.** `SmSurfaceCache::SmSurfaceCache` (unit `surface.surface_cache_p3`)
//!   only initialises fields; [`SurfaceCache::new`] does the same so the cache can
//!   exist before its tree is built ([`crate::surface::surface_cache::p3`] builds it). The byte-size bookkeeping (`m_lBezierSize`,
//!   `m_lTotalBezSize`, `sm_ComputeNurbSurfaceSize`) has no counterpart.
//!   `SmSurfaceCache::GetTree` is [`SurfaceCache::get_tree`] (same unit).
//! - **Virtual dispatch.** The surface calls go through the surface kind: the
//!   [`BSplineSurface`] overrides (`CreateIsoParametricCurve`, `CalculateBoundingBox`)
//!   are used; the curve-bounded surface runs the base class bodies
//!   (`SmSurface::CreateIsoParametricCurve`, `surface.surface_p5`;
//!   `SmSurface::CalculateBoundingBox`, `surface.surface_p1`), and
//!   `SmSurface::IsSingularity` (`surface.surface_p5`; only the plane overrides it,
//!   with "no singularity", wired by `surface.surface_cache_p2`).
//!   `SmSurface::GetFace` (`surface.surface_p1`) follows the surface owner chain;
//!   [`SurfaceCache::face`] additionally needs a validated caller-handle binding.
//!   `EvaluateNormal` is
//!   [`Surface::evaluate_normal`] (`surface::surface::p7`, with the plane and
//!   curve-bounded overrides). An `SmPlane` is an
//!   `SmBSplineSurface` upstream: the cast gives its B-spline part. The iso curves
//!   (`CreateIsoParametricCurve`, virtual: an `SmLine` for a plane, an `SmCircle` in
//!   the sweep direction of a surface of revolution) are held as [`Curve`], so the
//!   derived classes' overrides stay in effect. Where upstream
//!   casts with `SM_CAST_PTR(SmBSplineSurface, ...)` and `NER`s, a non-B-spline surface
//!   gives `SM_ERR_NULL_POINTER`. `PointClassify` is the base class body (`SM_ERR`); the
//!   trimmed surface cache overrides belong to `surface.trim_srf_cache`, which runs
//!   `MarkFaceContainment` through [`SurfaceCache::mark_face_containment_with`]: the
//!   [`FaceContainmentClassifier`] stands for the virtual `PointClassify` and for
//!   `SmTol::GetZoneTol3d` of a node's face (an opaque handle here).
//! - **Out-params** become return values; where upstream leaves an output untouched
//!   on a failure the port returns `None` for it. `GetIsoBoundaryCurves` returns
//!   copies of the cached curves instead of shared pointers.
//!   `SmAltSrfCache::GetCopyOfCurves` stops at a cached curve that is not a B-spline
//!   (upstream leaves the uncopied cached pointers in the output array).
//! - **Cache copies.** `map_handles` uses exact, fallible evaluation copies of
//!   surfaces, retaining their owner and face tolerance. Infallible `Clone` keeps
//!   the existing geometry-copy semantics (including NURBS knot fix-up), not an
//!   exact evaluation snapshot; its face binding is retained only when the copied
//!   surface still reaches the validated owner key.
//! - **Ignored statuses** stay ignored (`GetKnots` in `GetSurfaceContinuity`, the
//!   bounding box calls of `BuildPolarBox`, `GetCopyOfCurves` in `HasCachedCurves`,
//!   `SetMinMax` in `GetCorners`), except [`SolidError::Unported`], which is always
//!   propagated.
//! - **Undefined behaviour.** Where upstream would read through a null or mistyped
//!   `m_pData`, index past an array (`GetPatchAt`, which would also grow the patch
//!   list; a continuity array longer than the knot list) or dereference a null
//!   subdivision surface, the port returns [`SolidError::InvalidInput`].
//! - **Cyclic trees.** `FindUnmarkedLeafNode` walks child links: on a tree whose links
//!   form a cycle it never ends (its stack grows without bound). The port stops after
//!   more pops than an acyclic tree allows (the initial stack length plus one, times
//!   the node count plus one) with [`SolidError::InvalidInput`].
//! - **Singularity memo (performance only).** `sm_ComputeBezierApproximation` calls
//!   `IsSingularity` at every patch corner, which calls `GetSingularities` (36 surface
//!   evaluations) whenever the corner is not singular by its own derivatives. That
//!   result depends only on the surface and the kernel, so inside one
//!   [`SurfaceCache::subdivide_to_tolerances_with`] call (one surface, one kernel) the
//!   splits of [`SurfaceCache::subdivide_node_split`] compute it once (`PoleMemo`)
//!   and pass it to [`Surface::is_singularity_with_poles`] (upstream's overload taking
//!   the singular sides and pole points). The values are the ones the lazy call would
//!   compute; when that call fails with [`SolidError::Unported`] the memo is not used.
//!   Upstream also copies no surface per split (`subdivide_node_split` borrows it).
//! - **V continuity loop bound (WR-42).** `GetSurfaceContinuity` uses
//!   `iv + 1 < rVConts.GetSize() - 1` in V, skipping the last internal V knot.
//!   `surface_continuity` checks every internal V knot (`iv + 1 < rVConts.GetSize()`),
//!   as the U loop does.
//! - **Not ported here.** `GetNthBoundingPlane`, `AddCurvesToCache`, the destructor
//!   (`surface.surface_cache_p2`, [`crate::surface::surface_cache::p2`]), the tree construction
//!   (`surface.surface_cache_p3`, [`crate::surface::surface_cache::p3`]),
//!   `GetBoundingPlane`, `GetBrep`, `GetMemoryUsed`, `AssertValid`, the `Dump` and
//!   `Draw` functions (other units or debug output).
pub(crate) use ::solidcore_geometry4::surface::surface_cache::p1::*;
pub(crate) use ::solidcore_geometry5::surface::surface_cache::p1::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::object;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::{zone_tol_3d, SmallTopoType};
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, Tree, TreeNode,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::NOW;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::surface::p1::SurfaceBoxes;
use crate::surface::surface::p5::SS_NONE;
use crate::surface::surface::{Surface, SurfaceKind};

/// `SM_CAST_PTR(SmBSplineSurface, surface)` for callers that run only non-virtual
/// `SmBSplineSurface` members: an `SmPlane` gives its B-spline part. Callers that
/// reach a virtual member deal with planes first.
pub fn bspline_of(surface: &Surface) -> Option<&BSplineSurface> {
    bspline_of_kind(surface.kind())
}

/// [`bspline_of`] of a surface kind (a made kind with its NURB, say).
pub fn bspline_of_kind(kind: &SurfaceKind) -> Option<&BSplineSurface> {
    match kind {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::ProceduralBlend(pb) => {
            let b = pb.net();
            Some(b)
        }
        SurfaceKind::BallPatch(bp) => {
            let b = bp.net();
            Some(b)
        }
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::Cone(s) => Some(s.rev().base()),
        SurfaceKind::Sphere(s) => Some(s.base().base()),
        SurfaceKind::Torus(s) => Some(s.base().base()),
        SurfaceKind::SurfOfRevolution(s) => Some(s.base()),
        SurfaceKind::SurfOfExtrusion(s) => Some(s.base()),
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => None,
    }
}

/// `new SmBSplineCurve(*pCurve)` for an `SmBSplineCurve*` that may point at an `SmLine` or
/// `SmCircle` (the iso curves of a plane or a sweep): the copy constructor of the base
/// class makes a plain B-spline curve, dropping the derived class.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a curve that is not of a B-spline kind.
pub fn copy_as_bspline(curve: &Curve) -> Result<Curve> {
    // (an SmLine makes its NURB when the copy constructor asks for it)
    if let CurveKind::Line(l) = curve.kind() {
        return Ok(Curve::from(l.base_with_nurb()?.into_owned()));
    }
    bspline_curve_of(curve)
        .map(|b| Curve::from(b.clone()))
        .ok_or_else(|| SolidError::surface(OP_COPY, SurfaceFailure::CurveNotBSplineKind))
}

/// `SM_CAST_PTR(SmBSplineCurve, curve)`: the B-spline (base) of the B-spline kinds.
pub const fn bspline_curve_of(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Hermite(_)
        | CurveKind::Conic(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => None,
    }
}

/// The `GetSingularities` outputs `SmSurface::IsSingularity(uv, eSingDir)` reads when a
/// point is not singular by its own derivatives (`SM_SS_*` sides and the four pole
/// points), memoised for one surface and one kernel (see the module deviations).
/// Performance only: every use gives the values the lazy call would.
#[derive(Debug, Clone, Default, PartialEq)]
pub enum PoleMemo {
    /// Not computed yet.
    #[default]
    Empty,
    /// The call failed with [`SolidError::Unported`]: the lazy path is used.
    Unported,
    /// The sides and pole points.
    Poles(u64, Vec<Point3>),
}

/// What [`SurfaceCache::mark_face_containment_with`] asks of the cache's face: the
/// virtual `PointClassify` of the derived cache and `SmTol::GetZoneTol3d` of a node's
/// face handle (the handles are opaque to the cache).
pub trait FaceContainmentClassifier<O> {
    /// `SmTol::GetZoneTol3d(pAux->m_pFace)` for a node's (non-null) face.
    ///
    /// # Errors
    ///
    /// The implementor's.
    fn zone_tol_3d(&mut self, k: &Kernel, face: O) -> Result<f64>;

    /// `PointClassify(uv, tol)`: the `SmPointClassificationType` value and the object
    /// the point is in or on.
    ///
    /// # Errors
    ///
    /// The implementor's (upstream `SER`s them).
    fn point_classify(
        &mut self,
        k: &Kernel,
        uv_point: Point2,
        src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)>;
}

/// The base class answers of [`FaceContainmentClassifier`]: `PointClassify` is
/// `SM_ERR`, a node face's tolerance is unreachable.
pub struct BaseClassifier;

impl<O> FaceContainmentClassifier<O> for BaseClassifier {
    fn zone_tol_3d(&mut self, _k: &Kernel, _face: O) -> Result<f64> {
        // UNPORTED(geom.tol): SmTol::GetZoneTol3d(const SmObject*) on an opaque handle. Every
        // arm it dispatches to is ported (topology::{vertex, edge, face::p2, edgeuse::p1}::tolerance,
        // Brep::tolerance) but each takes `&Brep` and none is in scope here; wire once this code
        // receives the owning B-rep (justified: findings.md "stubs naming green units")
        // Proof (unreachable): BaseClassifier only fronts the SM_ERR PointClassify path; 0
        // hits in the green difftest sweep.
        Err(SolidError::unported(
            "SmTol::GetZoneTol3d(const SmObject*)",
            "geom.tol",
        ))
    }

    fn point_classify(
        &mut self,
        _k: &Kernel,
        _uv_point: Point2,
        _src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)> {
        Err(SolidError::surface(
            OP_CLASSIFY,
            SurfaceFailure::UnsupportedCacheKind,
        ))
    }
}

/// Copies of the curves of an [`AltSrfCache`] (`GetCopyOfCurves`' output arrays;
/// `None` for an array not asked for or not filled).
#[derive(Debug, Clone, Default)]
pub struct CopyOfCurves {
    /// `pCopyOf3DCurvesInCache`.
    pub curves_3d: Option<Vec<Curve>>,
    /// `pCopyOfUVCurvesInCache`.
    pub curves_uv: Option<Vec<Curve>>,
}

/// Extra curves stored with a surface cache (`SmAltSrfCache`): silhouette curves and
/// the data used to make them.
#[derive(Debug, Clone)]
pub struct AltSrfCache {
    /// `m_eSrfCacheType`.
    cache_type: AltSrfCacheType,
    /// `m_dApproxTol`.
    approx_tol: f64,
    /// `m_dAngleTol`.
    angle_tol: f64,
    /// `m_vUserVec`.
    user_vec: Vec3,
    /// `m_bUserBool`.
    user_bool: bool,
    /// `m_lUserLong`.
    user_long: i64,
    /// `m_dUserDouble`.
    user_double: f64,
    /// `m_cpUserPointer`.
    user_pointer: Option<u64>,
    /// `m_pCached3DCurves`.
    cached_3d_curves: Option<Vec<Curve>>,
    /// `m_pCachedUVCurves`.
    cached_uv_curves: Option<Vec<Curve>>,
}

impl AltSrfCache {
    /// A cache of `curves_3d` / `curves_uv` (consumed) made with the given
    /// parameters (`SmAltSrfCache::SmAltSrfCache`). Missing user data is stored as
    /// zero / `FALSE`.
    #[must_use]
    pub fn new(
        curves_3d: Option<Vec<Curve>>,
        curves_uv: Option<Vec<Curve>>,
        cache_type: AltSrfCacheType,
        approx_tol: f64,
        angle_tol: f64,
        key: &AltCacheKey,
    ) -> Self {
        Self {
            cache_type,
            approx_tol,
            angle_tol,
            user_vec: key.vec.unwrap_or(Vec3::new(0.0, 0.0, 0.0)),
            user_bool: key.boolean.unwrap_or(false),
            user_long: key.long.unwrap_or(0),
            user_double: key.double.unwrap_or(0.0),
            user_pointer: key.pointer,
            cached_3d_curves: curves_3d,
            cached_uv_curves: curves_uv,
        }
    }

    /// The cache type (`m_eSrfCacheType`).
    #[must_use]
    pub const fn cache_type(&self) -> AltSrfCacheType {
        self.cache_type
    }

    /// Whether the cache was made with the given parameters (`MatchCache`): same
    /// type, every given user value equal (vectors and doubles within a scaled
    /// `SM_EFF_ZERO`), tolerances within `SM_EFF_ZERO`.
    #[must_use]
    pub fn match_cache(
        &self,
        cache_type: AltSrfCacheType,
        approx_tol: f64,
        angle_tol: f64,
        key: &AltCacheKey,
    ) -> bool {
        let scale = key.vec.map_or(EFF_ZERO, |v| v.max_dimension() * EFF_ZERO);

        // when any AltSrfCache parameters differ - return FALSE
        !(cache_type != self.cache_type
            || key.boolean.is_some_and(|b| b != self.user_bool)
            || key.long.is_some_and(|l| l != self.user_long)
            || key.pointer.is_some_and(|p| Some(p) != self.user_pointer)
            || key
                .vec
                .is_some_and(|v| (v - self.user_vec).length_squared() > scale * scale)
            || key
                .double
                .is_some_and(|d| (d - self.user_double).abs() > EFF_ZERO)
            || (approx_tol - self.approx_tol).abs() > EFF_ZERO
            || (angle_tol - self.angle_tol).abs() > EFF_ZERO)
    }

    /// Copies (as plain B-spline curves) of the cached 3D and/or UV curves
    /// (`GetCopyOfCurves`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when a list asked for is not cached or holds a curve
    /// that is not a B-spline.
    pub fn copy_of_curves(&self, want_3d: bool, want_uv: bool) -> Result<CopyOfCurves> {
        let (copies, status) = self.copy_of_curves_partial(want_3d, want_uv);
        status.map(|()| copies)
    }

    /// [`AltSrfCache::copy_of_curves`] keeping what was copied before a failure (the
    /// output arrays upstream fills in order) next to the status.
    pub fn copy_of_curves_partial(
        &self,
        want_3d: bool,
        want_uv: bool,
    ) -> (CopyOfCurves, Result<()>) {
        let mut out = CopyOfCurves::default();
        for (want, cached, slot) in [
            (want_3d, &self.cached_3d_curves, 0),
            (want_uv, &self.cached_uv_curves, 1),
        ] {
            if !want {
                continue;
            }
            let Some(cached) = cached else {
                return (
                    out,
                    Err(SolidError::surface(
                        OP_COPY,
                        SurfaceFailure::CurvesNotCached,
                    )),
                );
            };
            let mut list = Vec::with_capacity(cached.len());
            for c in cached {
                let Some(bsc) = bspline_curve_of(c) else {
                    return (
                        out,
                        Err(SolidError::surface(
                            OP_COPY,
                            SurfaceFailure::CurveNotBSplineKind,
                        )),
                    );
                };
                list.push(Curve::from(bsc.copy()));
            }
            if slot == 0 {
                out.curves_3d = Some(list);
            } else {
                out.curves_uv = Some(list);
            }
        }
        (out, Ok(()))
    }
}

/// Whether none of `roots`, with all they own, keeps state a read changes
/// ([`SurfaceCache::reads_leave_unchanged`]).
///
/// # Errors
///
/// The geometry nesting bound ([`Surface::check_evaluation_copy_depth`]).
fn reads_change_nothing<'a>(
    roots: impl Iterator<Item = crate::surface::surface::p2::NestedGeometry<'a>>,
) -> Result<bool> {
    use crate::curve::curve::CurveKind as Kind;
    use crate::surface::surface::p2::{any_nested_geometry, NestedGeometry};
    const OP: &str = "surface::surface_cache::p1::reads_leave_unchanged";
    let keeps_read_state = |g: NestedGeometry<'_>| match g {
        NestedGeometry::Surface(s) => matches!(s.kind(), SurfaceKind::OffsetSurface(_)),
        NestedGeometry::Curve(c) => {
            matches!(c.kind(), Kind::CrvOnSurf(_) | Kind::TangentField(_))
        }
        NestedGeometry::Volume(_) => false,
    };
    for root in roots {
        if any_nested_geometry(root, 0, OP, keeps_read_state)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The output of [`SurfaceCache::iso_boundary_curves`].
#[derive(Debug, Clone)]
pub struct IsoBoundaryCurves {
    /// `rbCurvesAreCached`: the curves are (now) held by the cache.
    pub cached: bool,
    /// `rIsoCurves`: minimum u, minimum v, maximum u, maximum v iso curves.
    pub curves: [Curve; 4],
}

/// The iso boundary curves a [`SurfaceCache`] keeps (`m_apIsoBoundaryCurves`) and the
/// tolerance they were made with (`m_dIsoCurveTolerance`), held by themselves so that a
/// search which only reads a cache need not copy it to keep them ([`CacheReader`]).
#[derive(Debug, Clone)]
pub struct EdgeCurves {
    pub curves: Option<[Curve; 4]>,
    pub tolerance: f64,
}

/// A surface cache that is read, not changed, with the iso boundary curves its reader
/// makes held beside it (not upstream, which keeps them in the cache). It answers what a
/// copy of the cache holding those curves would, without the copy: a dense surface's
/// tree takes hundreds of megabytes.
#[derive(Debug)]
pub struct CacheReader<'c, O> {
    pub cache: &'c SurfaceCache<O>,
    /// The surface the iso boundary curves are made of; `None` for the cache's own.
    pub surface: Option<Surface>,
    pub edges: EdgeCurves,
}

impl<'c, O: Copy + PartialEq> CacheReader<'c, O> {
    /// Reads `cache` as it is, its iso boundary curves as they are.
    pub fn of(cache: &'c SurfaceCache<O>) -> Self {
        Self {
            cache,
            surface: None,
            edges: EdgeCurves {
                curves: cache.iso_boundary_curves.clone(),
                tolerance: cache.iso_curve_tolerance,
            },
        }
    }

    /// Reads `cache` in place of its [`SurfaceCache::clone_for_evaluation`]; `None` when
    /// only that copy will do: a read would leave the cache changed
    /// ([`SurfaceCache::reads_leave_unchanged`]), or its face binding is out of date, which
    /// the copy drops.
    ///
    /// # Errors
    ///
    /// Those of the copy.
    pub fn in_place_of_a_copy(cache: &'c SurfaceCache<O>) -> Result<Option<Self>> {
        cache.check_evaluation_copy_depth()?;
        let bound = cache.trimmed_face_key;
        if (bound.is_some() && bound != cache.surface.reached_face())
            || !matches!(cache.reads_leave_unchanged(), Ok(true))
        {
            return Ok(None);
        }
        let curves = match &cache.iso_boundary_curves {
            Some([a, b, c, d]) => Some([
                a.clone_for_evaluation()?,
                b.clone_for_evaluation()?,
                c.clone_for_evaluation()?,
                d.clone_for_evaluation()?,
            ]),
            None => None,
        };
        Ok(Some(Self {
            cache,
            surface: Some(cache.surface.clone_for_evaluation()?),
            edges: EdgeCurves {
                curves,
                tolerance: cache.iso_curve_tolerance,
            },
        }))
    }

    /// The cache read. Its own iso boundary curves are not the reader's.
    pub const fn cache(&self) -> &'c SurfaceCache<O> {
        self.cache
    }

    /// [`SurfaceCache::map_handles`]: a copy that keeps the reader's iso boundary curves.
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceCache::map_handles`].
    pub fn map_handles<P: Copy + PartialEq>(
        &self,
        map: impl Fn(O) -> Result<P>,
    ) -> Result<SurfaceCache<P>> {
        let mut copy = self.cache.map_handles(map)?;
        copy.set_edge_curves(self.edges.clone());
        Ok(copy)
    }

    /// [`SurfaceCache::reads_leave_unchanged`] of the cache and the reader's curves.
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceCache::reads_leave_unchanged`].
    pub fn reads_leave_unchanged(&self) -> Result<bool> {
        use crate::surface::surface::p2::NestedGeometry;
        let edges = self.edges.curves.iter().flatten();
        Ok(self.cache.reads_leave_unchanged()?
            && reads_change_nothing(edges.map(NestedGeometry::Curve))?)
    }

    /// The iso boundary curves the reader holds.
    fn into_edge_curves(self) -> EdgeCurves {
        self.edges
    }
}

/// Runs `read` on `caches` through a [`CacheReader`] each, then keeps the iso boundary
/// curves the readers made in the caches, as reading the caches themselves would.
pub fn read_caches<O: Copy + PartialEq, T>(
    caches: &mut [SurfaceCache<O>],
    read: impl FnOnce(&mut [CacheReader<'_, O>]) -> T,
) -> T {
    let mut readers: Vec<_> = caches.iter().map(CacheReader::of).collect();
    let answer = read(&mut readers);
    let made: Vec<_> = readers
        .into_iter()
        .map(CacheReader::into_edge_curves)
        .collect();
    for (cache, edges) in caches.iter_mut().zip(made) {
        cache.lazy_polar.clear();
        cache.set_edge_curves(edges);
    }
    answer
}

/// The two modes a solve on a surface cache runs in. A solve starts from the values
/// the cache was built with ([`SurfaceCache::solve_modes`]); a caller that needs other
/// values for its own solve gives them to that solve instead of writing them into the
/// cache, so the cache keeps its built values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SolveModes {
    /// `m_bPointTestEnabled`: keep only solutions inside the trim boundaries.
    pub point_test_enabled: bool,
    /// `m_bProcessBoundaryCurves`: local solvers also look on the boundary curves.
    pub process_boundary_curves: bool,
}

impl SolveModes {
    /// The modes of a solve on `cache`: `chosen` when the caller chose them for its
    /// solve, else the cache's built values.
    #[must_use]
    pub const fn of<O>(cache: &SurfaceCache<O>, chosen: Option<Self>) -> Self {
        match chosen {
            Some(modes) => modes,
            None => Self {
                point_test_enabled: cache.point_test_enabled,
                process_boundary_curves: cache.process_boundary_curves,
            },
        }
    }
}

/// The Bezier decomposition of a surface (`SmSurfaceCache`). `O` is the caller's
/// object handle type of the decomposition [`Tree`].
#[derive(Debug)]
#[allow(clippy::struct_excessive_bools)] // upstream's SmBoolean members
pub struct SurfaceCache<O> {
    /// Whether this cache originated from a trimmed cache; preserved by `into_base`.
    pub trimmed_dispatch: bool,
    /// Mapped face handle for trimmed point-test dispatch.
    pub trimmed_face: Option<O>,
    /// Owner key validated when `trimmed_face` was bound (never an arena index).
    pub trimmed_face_key: Option<object::ObjectRef>,
    /// `m_apAltSrfCaches[0..m_lNumAltCaches]`, newest first.
    pub alt_caches: Vec<AltSrfCache>,
    /// `m_pTree`.
    pub tree: Option<Tree<O>>,
    /// `m_cpSurface` (owned, see the module deviations).
    pub surface: Surface,
    /// The surface's handle (what `mBA_pSurface` compares against).
    pub surface_handle: Option<O>,
    /// `m_sUVDomain`: the domain the cache covers.
    pub uv_domain: Extent2d,
    /// `m_pUContinuities`: continuity at every u knot.
    pub u_continuities: Vec<ContinuityType>,
    /// `m_pVContinuities`: continuity at every v knot.
    pub v_continuities: Vec<ContinuityType>,
    /// `m_sBezMgr`: the patches of `SM_AD_BEZIER_SURFACE` nodes, in allocation order.
    pub patches: Vec<BezierPatch<O>>,
    /// `m_sAuxMgr`: the data of `SM_AD_BEZIER_SURFACE_HEAD` / `SM_AD_AUX_DATA` nodes.
    pub auxs: Vec<BezierAux2d<O>>,
    /// The tessellation controls.
    pub opts: SurfaceCacheOptions,
    /// `m_dIsoCurveTolerance`: tolerance of the cached iso boundary curves.
    pub iso_curve_tolerance: f64,
    /// `m_eTessellationAlgorithm`.
    pub tessellation_algorithm: TessAlgorithmType,
    /// `m_dStartFastSubdivisionAngleDeg`.
    pub start_fast_subdivision_angle_deg: f64,
    /// `m_bSwitchToFastSubdivision`.
    pub switch_to_fast_subdivision: bool,
    /// `m_dTrimSubdivisionFactor`.
    pub trim_subdivision_factor: f64,
    /// `m_apIsoBoundaryCurves`: the cached natural boundary iso curves.
    pub iso_boundary_curves: Option<[Curve; 4]>,
    /// `m_sSubdivisionSurfaces`: construction surfaces with their handles.
    pub subdivision_surfaces: Vec<(O, Surface)>,
    /// Names the halves of a split subdivision surface (see
    /// [`SurfaceCache::set_subdivision_handles`]).
    pub subdivision_handles: Option<fn(u64) -> O>,
    /// Handles named so far by `subdivision_handles`.
    pub subdivision_handle_count: u64,
    /// `m_sBoundingPlanes`.
    pub bounding_planes: PatchBoundaryBoundingPlanes,
    /// `m_bHaveTSurfaceCache`: the tree holds the face boundary lists.
    pub have_t_surface_cache: bool,
    /// `m_bFaceWasModified`.
    pub face_was_modified: bool,
    /// `m_bProcessBoundaryCurves`: local solvers also look on the boundary curves.
    pub process_boundary_curves: bool,
    /// `m_bPointTestEnabled`: keep only solutions inside the trim boundaries, unless a
    /// caller switched point testing off for a scope (a tree build, a trace, a
    /// solver's copy of the cache). On a trimmed cache it is on outside such scopes,
    /// and no build writes it: whether a trimmed cache tests a point also needs its
    /// face to have loop uses, which the readers ask of the face each time (not
    /// upstream, where the build stores that answer, so it depended on when and in
    /// which mode the cache was built). A plain cache has it off.
    pub point_test_enabled: bool,
    /// `m_bFaceContainmentDone`.
    pub face_containment_done: FaceContainment,
    /// The singularity memo of the running
    /// [`SurfaceCache::subdivide_to_tolerances_with`] (performance only; `None`
    /// outside it).
    pub pole_memo: Option<PoleMemo>,
    /// Not upstream (T-3586): the polar boxes [`Self::polar_box_unstored`] built for callers
    /// that hold the cache shared, kept until the cache next changes.
    pub lazy_polar: LazyPolarBoxes,
}

/// Whether `surface`'s polar box is kept in its [`PolarMemo`]: B-spline, plane, cone,
/// sphere and torus surfaces build it from their own value (their net, their own
/// `EvaluateNormal`), as their continuity and boundary memos; the other kinds hold
/// curves, other surfaces or volumes with state of their own, and build it each time.
pub fn polar_memo_kind(surface: &Surface) -> bool {
    matches!(
        surface.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
    )
}

impl<O: Clone> Clone for SurfaceCache<O> {
    fn clone(&self) -> Self {
        // Keep the prior infallible copy semantics; exact evaluation copies can
        // fail their nesting guard and belong in `map_handles` instead.
        let surface = self.surface.clone_keeping_owner();
        let binding_current = self
            .trimmed_face_key
            .is_some_and(|key| surface.reached_face() == Some(key));
        Self {
            trimmed_dispatch: self.trimmed_dispatch,
            trimmed_face: if binding_current {
                self.trimmed_face.clone()
            } else {
                None
            },
            trimmed_face_key: self.trimmed_face_key.filter(|_| binding_current),
            alt_caches: self.alt_caches.clone(),
            tree: self.tree.clone(),
            surface,
            surface_handle: self.surface_handle.clone(),
            uv_domain: self.uv_domain,
            u_continuities: self.u_continuities.clone(),
            v_continuities: self.v_continuities.clone(),
            patches: self.patches.clone(),
            auxs: self.auxs.clone(),
            opts: self.opts,
            iso_curve_tolerance: self.iso_curve_tolerance,
            tessellation_algorithm: self.tessellation_algorithm,
            start_fast_subdivision_angle_deg: self.start_fast_subdivision_angle_deg,
            switch_to_fast_subdivision: self.switch_to_fast_subdivision,
            trim_subdivision_factor: self.trim_subdivision_factor,
            iso_boundary_curves: self.iso_boundary_curves.clone(),
            subdivision_surfaces: self.subdivision_surfaces.clone(),
            subdivision_handles: self.subdivision_handles,
            subdivision_handle_count: self.subdivision_handle_count,
            bounding_planes: self.bounding_planes.clone(),
            have_t_surface_cache: self.have_t_surface_cache,
            face_was_modified: self.face_was_modified,
            process_boundary_curves: self.process_boundary_curves,
            point_test_enabled: self.point_test_enabled,
            face_containment_done: self.face_containment_done,
            pole_memo: None,
            lazy_polar: LazyPolarBoxes::default(),
        }
    }
}

impl<O: Clone> SurfaceCache<O> {
    /// A copy standing for this same cache where upstream keeps using it (the
    /// boundary start-point search of `SmSurfaceIntersector::DoIntersection` runs on
    /// the intersector's own caches): the surfaces and iso boundary curves are exact
    /// evaluation copies, since [`Clone`] runs the copy constructor's knot fix-up,
    /// which moves near-coincident knots of a fillet surface.
    ///
    /// # Errors
    ///
    /// An owned geometry chain deeper than the evaluation-copy bound.
    pub fn clone_for_evaluation(&self) -> Result<Self> {
        let mut c = self.clone();
        c.surface = self.surface.clone_for_evaluation()?;
        let mut subdivision_surfaces = Vec::new();
        for (o, s) in &self.subdivision_surfaces {
            subdivision_surfaces.push((o.clone(), s.clone_for_evaluation()?));
        }
        c.subdivision_surfaces = subdivision_surfaces;
        c.iso_boundary_curves = match &self.iso_boundary_curves {
            Some([a, b, cc, d]) => Some([
                a.clone_for_evaluation()?,
                b.clone_for_evaluation()?,
                cc.clone_for_evaluation()?,
                d.clone_for_evaluation()?,
            ]),
            None => None,
        };
        Ok(c)
    }
}

impl<O: Copy + PartialEq> SurfaceCache<O> {
    /// A cache of `surface` over `uv_domain` with the tessellation controls `opts`,
    /// without tree (the field initialisation of `SmSurfaceCache::SmSurfaceCache`).
    #[must_use]
    pub fn new(surface: Surface, uv_domain: Extent2d, opts: SurfaceCacheOptions) -> Self {
        Self {
            trimmed_dispatch: false,
            trimmed_face: None,
            trimmed_face_key: None,
            alt_caches: Vec::new(),
            tree: None,
            surface,
            surface_handle: None,
            uv_domain,
            u_continuities: Vec::new(),
            v_continuities: Vec::new(),
            patches: Vec::new(),
            auxs: Vec::new(),
            opts,
            iso_curve_tolerance: 0.001,
            tessellation_algorithm: TessAlgorithmType::FasterTessellation,
            start_fast_subdivision_angle_deg: 30.0,
            switch_to_fast_subdivision: false,
            trim_subdivision_factor: 20.0,
            iso_boundary_curves: None,
            subdivision_surfaces: Vec::new(),
            subdivision_handles: None,
            subdivision_handle_count: 0,
            bounding_planes: PatchBoundaryBoundingPlanes::new(uv_domain),
            have_t_surface_cache: false,
            face_was_modified: false,
            process_boundary_curves: true,
            point_test_enabled: false,
            face_containment_done: FaceContainment::NotDone,
            pole_memo: None,
            lazy_polar: LazyPolarBoxes::default(),
        }
    }

    /// Sets the handle of the cached surface (compared with the nodes'
    /// `mBA_pSurface`, and the tree's owner object).
    pub fn set_surface_handle(&mut self, handle: Option<O>) {
        self.lazy_polar.clear();
        self.surface_handle = handle;
        if let Some(t) = self.tree.as_mut() {
            t.set_owner_surface(handle);
        }
    }

    /// Synchronizes the evaluation copy with its owning face's final tolerance.
    pub fn set_owner_zone_tol_3d(&mut self, tolerance: f64) {
        self.lazy_polar.clear();
        self.surface.set_owner_zone_tol_3d(Some(tolerance));
    }

    /// Whether this cache retains trimmed-cache dispatch, including after unwrapping.
    #[must_use]
    pub const fn is_trimmed(&self) -> bool {
        self.trimmed_dispatch
    }

    /// Keys a face binding to the cache surface's owner as it is now: after the surface
    /// and its face were renamed together (a B-rep copied into new arenas, its handles
    /// mapped), the bound face is that surface's face again.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::face`].
    pub(crate) fn rekey_trimmed_face(&mut self) -> Result<()> {
        self.lazy_polar.clear();
        if self.trimmed_face_key.is_some() {
            self.trimmed_face_key = self.surface.face()?;
        }
        Ok(())
    }

    /// Takes the face binding of `other` ([`Self::bind_trimmed_face`]): a copy of a cache
    /// standing for `other`, a cache made for the same surface, binds the face as `other`
    /// does.
    pub fn take_trimmed_face_of(&mut self, other: &Self) {
        self.lazy_polar.clear();
        self.trimmed_face = other.trimmed_face;
        self.trimmed_face_key = other.trimmed_face_key;
    }

    /// Records a face handle only after checking the source surface's owner key.
    pub(crate) fn bind_trimmed_face(&mut self, key: object::ObjectRef, face: O) -> Result<()> {
        self.lazy_polar.clear();
        if self.surface.face()? != Some(key) {
            return Err(invalid(
                OP_CLASSIFY,
                "surface owner does not match supplied face",
            ));
        }
        self.trimmed_face_key = Some(key);
        self.trimmed_face = Some(face);
        Ok(())
    }

    /// The handle of the cached surface.
    #[must_use]
    pub const fn surface_handle(&self) -> Option<O> {
        self.surface_handle
    }

    /// Copies this cache with its object handles translated by `map` (tree, node
    /// data, surface handle, subdivision surfaces), everything else unchanged. A Rust
    /// adapter like [`Tree::map_objects`]: it lets a solve whose solutions name other
    /// objects (a curve beside the surface) run over this cache. The copy names no
    /// further subdivision halves (`set_subdivision_handles`, construction only).
    /// `map` must name the same target object every time it receives the same
    /// source handle.
    ///
    /// # Errors
    ///
    /// Those of `map` and the bounded exact surface evaluation copies.
    pub fn map_handles<P: Copy + PartialEq>(
        &self,
        map: impl Fn(O) -> Result<P>,
    ) -> Result<SurfaceCache<P>> {
        self.map_handles_with_surface(&map, |surface| map(surface).map(Some))
    }

    pub fn map_handles_with_surface<P: Copy + PartialEq>(
        &self,
        map: impl Fn(O) -> Result<P>,
        map_surface: impl Fn(O) -> Result<Option<P>>,
    ) -> Result<SurfaceCache<P>> {
        let map_aux = |a: &BezierAux2d<O>| map_aux(a, &map);
        let mut patches = Vec::new();
        for p in &self.patches {
            patches.push(BezierPatch {
                aux: map_aux(&p.aux)?,
                bezier: p.bezier.clone(),
                u_curve_conts: p.u_curve_conts,
                v_curve_conts: p.v_curve_conts,
                pseudo_box: p.pseudo_box,
            });
        }
        let mut auxs = Vec::new();
        for a in &self.auxs {
            auxs.push(map_aux(a)?);
        }
        let mut subdivision_surfaces = Vec::new();
        for (o, s) in &self.subdivision_surfaces {
            if let Some(handle) = map_surface(*o)? {
                subdivision_surfaces.push((handle, s.clone_for_evaluation()?));
            }
        }
        let surface = self.surface.clone_for_evaluation()?;
        let binding_current = self.trimmed_face_key == surface.face()?;
        Ok(SurfaceCache {
            trimmed_dispatch: self.trimmed_dispatch,
            trimmed_face: self
                .trimmed_face
                .filter(|_| binding_current)
                .map(&map)
                .transpose()?,
            trimmed_face_key: self.trimmed_face_key.filter(|_| binding_current),
            alt_caches: self.alt_caches.clone(),
            tree: self
                .tree
                .as_ref()
                .map(|t| t.map_objects_with_surface(&map, &map_surface))
                .transpose()?,
            surface,
            surface_handle: self.surface_handle.map(map_surface).transpose()?.flatten(),
            uv_domain: self.uv_domain,
            u_continuities: self.u_continuities.clone(),
            v_continuities: self.v_continuities.clone(),
            patches,
            auxs,
            opts: self.opts,
            iso_curve_tolerance: self.iso_curve_tolerance,
            tessellation_algorithm: self.tessellation_algorithm,
            start_fast_subdivision_angle_deg: self.start_fast_subdivision_angle_deg,
            switch_to_fast_subdivision: self.switch_to_fast_subdivision,
            trim_subdivision_factor: self.trim_subdivision_factor,
            iso_boundary_curves: self.iso_boundary_curves.clone(),
            subdivision_surfaces,
            subdivision_handles: None,
            subdivision_handle_count: self.subdivision_handle_count,
            bounding_planes: self.bounding_planes.clone(),
            have_t_surface_cache: self.have_t_surface_cache,
            face_was_modified: self.face_was_modified,
            process_boundary_curves: self.process_boundary_curves,
            point_test_enabled: self.point_test_enabled,
            face_containment_done: self.face_containment_done,
            pole_memo: None,
            lazy_polar: LazyPolarBoxes::default(),
        })
    }

    /// The key of this cache's base tree in its surface's [`BaseTreeMemo`], with the
    /// surface handle; `None` when the build must not be memoised: the memo is off
    /// ([`Kernel::memoize_curve_caches`]) or a proof is counting work, the surface is
    /// not a pure value ([`polar_memo_kind`]) or has no handle, or the cache is not as
    /// [`SurfaceCache::new`] left it in something the key does not hold. A cancel token
    /// that counts its polls keeps the memo, as it keeps the surface's other memos: a
    /// kernel counting its polls does the work, and counts the work, of one that does
    /// not.
    pub fn base_tree_key(&self, k: &Kernel) -> Option<(BaseTreeKey, O)> {
        let handle = self.surface_handle?;
        if k.context.proof_work().is_some() || !polar_memo_kind(&self.surface) {
            return None;
        }
        let as_made = self.tree.is_none()
            && self.patches.is_empty()
            && self.auxs.is_empty()
            && self.alt_caches.is_empty()
            && self.subdivision_surfaces.is_empty()
            && self.subdivision_handles.is_none()
            && self.u_continuities.is_empty()
            && self.v_continuities.is_empty()
            && self.iso_boundary_curves.is_none()
            && self.bounding_planes == PatchBoundaryBoundingPlanes::new(self.uv_domain);
        if !as_made {
            return None;
        }
        let kernel = crate::curve::curve::p5::CurveMemoKey::of_kernel(k)?
            .with_owner_zone_tol(self.surface.owner_zone_tol_3d());
        let inputs: LazyPolarInputs = (
            kernel,
            k.blend_net_tolerance.get().to_bits(),
            k.uncertified(),
        );
        Some((
            (
                inputs,
                self.surface.reached_face(),
                self.base_tree_scalars().bits(),
                [
                    self.surface.procedural_definition().is_some(),
                    self.surface.net_is_fitted(),
                ],
            ),
            handle,
        ))
    }

    fn base_tree_scalars(&self) -> BaseTreeScalars {
        BaseTreeScalars {
            uv_domain: self.uv_domain,
            opts: self.opts,
            iso_curve_tolerance: self.iso_curve_tolerance,
            tessellation_algorithm: self.tessellation_algorithm,
            start_fast_subdivision_angle_deg: self.start_fast_subdivision_angle_deg,
            switch_to_fast_subdivision: self.switch_to_fast_subdivision,
            trim_subdivision_factor: self.trim_subdivision_factor,
            trimmed_dispatch: self.trimmed_dispatch,
            have_t_surface_cache: self.have_t_surface_cache,
            face_was_modified: self.face_was_modified,
            process_boundary_curves: self.process_boundary_curves,
            point_test_enabled: self.point_test_enabled,
            face_containment_done: self.face_containment_done,
            subdivision_handle_count: self.subdivision_handle_count,
        }
    }

    /// What the base tree build just made of this cache, to keep; `None` when it made
    /// something the parts do not hold (a subdivision surface, an alternate cache, an
    /// iso boundary curve) or named an object other than the surface (`handle`).
    pub fn base_tree_parts(&self, handle: O) -> Result<Option<std::sync::Arc<BaseTreeParts>>> {
        let Some(tree) = &self.tree else {
            return Ok(None);
        };
        if !self.subdivision_surfaces.is_empty()
            || !self.alt_caches.is_empty()
            || self.iso_boundary_curves.is_some()
            || self.subdivision_handles.is_some()
            || self.surface_handle != Some(handle)
        {
            return Ok(None);
        }
        let other = core::cell::Cell::new(false);
        let map = |o: O| {
            if o != handle {
                other.set(true);
            }
            Ok(())
        };
        let tree = tree.map_objects(map)?;
        let mut patches = Vec::new();
        for p in &self.patches {
            patches.push(BezierPatch {
                aux: map_aux(&p.aux, &map)?,
                bezier: p.bezier.clone(),
                u_curve_conts: p.u_curve_conts,
                v_curve_conts: p.v_curve_conts,
                pseudo_box: p.pseudo_box,
            });
        }
        let mut auxs = Vec::new();
        for a in &self.auxs {
            auxs.push(map_aux(a, &map)?);
        }
        if other.get() {
            return Ok(None);
        }
        Ok(Some(std::sync::Arc::new(BaseTreeParts {
            tree,
            patches,
            auxs,
            u_continuities: self.u_continuities.clone(),
            v_continuities: self.v_continuities.clone(),
            bounding_planes: self.bounding_planes.clone(),
            scalars: self.base_tree_scalars(),
        })))
    }

    /// Makes this cache what the base tree build that `parts` was taken of would make
    /// it: the cache is as that one was before its build ([`SurfaceCache::base_tree_key`]).
    pub fn restore_base_tree(&mut self, parts: &BaseTreeParts, handle: O) -> Result<()> {
        self.lazy_polar.clear();
        let map = |()| Ok(handle);
        self.tree = Some(parts.tree.map_objects(map)?);
        let mut patches = Vec::new();
        for p in &parts.patches {
            patches.push(BezierPatch {
                aux: map_aux(&p.aux, &map)?,
                bezier: p.bezier.clone(),
                u_curve_conts: p.u_curve_conts,
                v_curve_conts: p.v_curve_conts,
                pseudo_box: p.pseudo_box,
            });
        }
        self.patches = patches;
        let mut auxs = Vec::new();
        for a in &parts.auxs {
            auxs.push(map_aux(a, &map)?);
        }
        self.auxs = auxs;
        self.u_continuities.clone_from(&parts.u_continuities);
        self.v_continuities.clone_from(&parts.v_continuities);
        self.bounding_planes = parts.bounding_planes.clone();
        let s = parts.scalars;
        self.uv_domain = s.uv_domain;
        self.opts = s.opts;
        self.iso_curve_tolerance = s.iso_curve_tolerance;
        self.tessellation_algorithm = s.tessellation_algorithm;
        self.start_fast_subdivision_angle_deg = s.start_fast_subdivision_angle_deg;
        self.switch_to_fast_subdivision = s.switch_to_fast_subdivision;
        self.trim_subdivision_factor = s.trim_subdivision_factor;
        self.trimmed_dispatch = s.trimmed_dispatch;
        self.have_t_surface_cache = s.have_t_surface_cache;
        self.face_was_modified = s.face_was_modified;
        self.process_boundary_curves = s.process_boundary_curves;
        self.point_test_enabled = s.point_test_enabled;
        self.face_containment_done = s.face_containment_done;
        self.subdivision_handle_count = s.subdivision_handle_count;
        Ok(())
    }

    /// The fast-drop state bits of this cache, read in place.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::face`].
    pub fn state(&self) -> Result<SurfaceCacheState<O>> {
        Ok(SurfaceCacheState {
            trimmed: self.trimmed_dispatch,
            point_test_enabled: self.point_test_enabled,
            face_was_modified: self.face_was_modified,
            surface_face: self.surface.face()?,
            face_key: self.trimmed_face_key,
            face: self.trimmed_face,
        })
    }

    /// The state bits `self.map_handles(|o| Ok(map(o)))` would answer
    /// ([`SurfaceCache::state`] of that copy), read without making the copy: the copy
    /// keeps the bits, and its surface (an evaluation copy, which keeps the owner) reaches
    /// the same face, so only a face binding that is not current is dropped, as the copy
    /// drops it. The copy's errors are kept: its evaluation copies' nesting bound
    /// ([`SurfaceCache::check_evaluation_copy_depth`]).
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceCache::map_handles`] with an infallible map.
    pub fn mapped_state<P: Copy + PartialEq>(
        &self,
        map: impl Fn(O) -> P,
    ) -> Result<SurfaceCacheState<P>> {
        self.check_evaluation_copy_depth()?;
        let surface_face = self.surface.face()?;
        let binding_current = self.trimmed_face_key == surface_face;
        Ok(SurfaceCacheState {
            trimmed: self.trimmed_dispatch,
            point_test_enabled: self.point_test_enabled,
            face_was_modified: self.face_was_modified,
            surface_face,
            face_key: self.trimmed_face_key.filter(|_| binding_current),
            face: self.trimmed_face.filter(|_| binding_current).map(map),
        })
    }

    /// The nesting bound the evaluation copies of [`SurfaceCache::map_handles`] check
    /// (its subdivision surfaces, then its surface), without copying: each
    /// [`Surface::clone_for_evaluation`] first walks its whole geometry against the
    /// bound, and fails only there.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::clone_for_evaluation`].
    pub(crate) fn check_evaluation_copy_depth(&self) -> Result<()> {
        for (_, s) in &self.subdivision_surfaces {
            s.check_evaluation_copy_depth(0)?;
        }
        self.surface.check_evaluation_copy_depth(0)
    }

    /// Whether reading this cache leaves it as it was, so that one copy of it can be
    /// handed to every reader in turn ([`LentSurfaceCache::Shared`]) instead of a copy
    /// each: none of its geometry (its surface, subdivision surfaces, iso boundary
    /// curves and alternate curve caches, with all they own) keeps state a read
    /// changes that a later read sees. Those kinds are an offset surface (the
    /// extension its evaluators make, which sets the domain the next evaluation uses)
    /// and a curve on a surface, alone or as a tangent field's base (the breaks and
    /// approximation it makes on first use). What other geometry writes through `&self` is a memo whose hit
    /// answers what a fresh build answers, or a flag a solve sets and restores.
    ///
    /// # Errors
    ///
    /// The geometry nesting bound ([`Surface::check_evaluation_copy_depth`]).
    pub fn reads_leave_unchanged(&self) -> Result<bool> {
        use crate::surface::surface::p2::NestedGeometry;
        let surfaces = core::iter::once(&self.surface)
            .chain(self.subdivision_surfaces.iter().map(|(_, s)| s))
            .map(NestedGeometry::Surface);
        let alt_curves = self.alt_caches.iter().flat_map(|a| {
            a.cached_3d_curves
                .iter()
                .chain(a.cached_uv_curves.iter())
                .flatten()
        });
        let curves = self
            .iso_boundary_curves
            .iter()
            .flatten()
            .chain(alt_curves)
            .map(NestedGeometry::Curve);
        reads_change_nothing(surfaces.chain(curves))
    }

    /// `SmSurfaceCache_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        TYPE
    }

    /// `"SmSurfaceCache_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        TYPE_STRING
    }

    /// [`is_kind_of`] (`IsKindOf`).
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        is_kind_of(t)
    }

    /// The cached surface (`GetSurface`).
    #[must_use]
    pub const fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The cached surface, mutable: only for the bookkeeping of the surface object it
    /// stands for (its cache slot), never its geometry.
    pub fn surface_mut(&mut self) -> &mut Surface {
        self.lazy_polar.clear();
        &mut self.surface
    }

    /// The cached surface and the singularity memo of the running
    /// [`SurfaceCache::subdivide_to_tolerances_with`] (`None` outside it).
    pub fn surface_and_pole_memo(&mut self) -> (&Surface, Option<&mut PoleMemo>) {
        self.lazy_polar.clear();
        (&self.surface, self.pole_memo.as_mut())
    }

    /// Starts a singularity memo for `self.surface` when none is running; `true` when
    /// this call started it (and must end it with [`SurfaceCache::end_pole_memo`]).
    pub fn begin_pole_memo(&mut self) -> bool {
        self.lazy_polar.clear();
        if self.pole_memo.is_some() {
            return false;
        }
        self.pole_memo = Some(PoleMemo::default());
        true
    }

    /// Drops the singularity memo.
    pub fn end_pole_memo(&mut self) {
        self.lazy_polar.clear();
        self.pole_memo = None;
    }

    /// The domain the cache covers (`GetUVDomain`).
    #[must_use]
    pub const fn uv_domain(&self) -> Extent2d {
        self.uv_domain
    }

    /// Replaces the domain the cache covers (upstream assigns `m_sUVDomain`, e.g.
    /// `SmTrimSrfCache::BuildTree` reducing it to the face domain); the boundary
    /// bounding planes keep the domain they were made with, as upstream.
    pub fn set_uv_domain(&mut self, uv_domain: Extent2d) {
        self.lazy_polar.clear();
        self.uv_domain = uv_domain;
    }

    /// The tessellation controls.
    #[must_use]
    pub const fn options(&self) -> &SurfaceCacheOptions {
        &self.opts
    }

    /// The tessellation controls, mutable (upstream's derived caches assign the
    /// protected tolerance members, e.g. `SmTessSrfCache::TestAgainstTolerances`).
    pub fn options_mut(&mut self) -> &mut SurfaceCacheOptions {
        self.lazy_polar.clear();
        &mut self.opts
    }

    /// The decomposition tree as stored (`m_pTree`), without building it.
    #[must_use]
    pub const fn tree(&self) -> Option<&Tree<O>> {
        self.tree.as_ref()
    }

    /// The decomposition tree as stored, mutable.
    pub fn tree_mut(&mut self) -> Option<&mut Tree<O>> {
        self.lazy_polar.clear();
        self.tree.as_mut()
    }

    /// Replaces the decomposition tree (upstream assigns `m_pTree`); the tree's
    /// owner object becomes the cache's surface handle.
    pub fn set_tree(&mut self, tree: Option<Tree<O>>) {
        self.lazy_polar.clear();
        self.tree = tree;
        let handle = self.surface_handle;
        if let Some(t) = self.tree.as_mut() {
            t.set_owner_surface(handle);
        }
    }

    /// The patch arena (`m_sBezMgr`).
    #[must_use]
    pub fn patches(&self) -> &[BezierPatch<O>] {
        &self.patches
    }

    /// The patch arena, mutable.
    pub fn patches_mut(&mut self) -> &mut Vec<BezierPatch<O>> {
        self.lazy_polar.clear();
        &mut self.patches
    }

    /// The aux arena (`m_sAuxMgr`).
    #[must_use]
    pub fn auxs(&self) -> &[BezierAux2d<O>] {
        &self.auxs
    }

    /// The aux arena, mutable.
    pub fn auxs_mut(&mut self) -> &mut Vec<BezierAux2d<O>> {
        self.lazy_polar.clear();
        &mut self.auxs
    }

    /// The alternate caches, newest first (`m_apAltSrfCaches`).
    #[must_use]
    pub fn alt_caches(&self) -> &[AltSrfCache] {
        &self.alt_caches
    }

    /// The alternate caches, mutable (at most [`MAX_ALT_CACHES`] are kept by
    /// `AddCurvesToCache`, unit `surface.surface_cache_p2`).
    pub fn alt_caches_mut(&mut self) -> &mut Vec<AltSrfCache> {
        self.lazy_polar.clear();
        &mut self.alt_caches
    }

    /// The subdivision surfaces with their handles (`m_sSubdivisionSurfaces`).
    pub fn subdivision_surfaces_mut(&mut self) -> &mut Vec<(O, Surface)> {
        self.lazy_polar.clear();
        &mut self.subdivision_surfaces
    }

    /// Sets how the cache names new subdivision surfaces: `make(n)` is the handle of
    /// the `n`-th surface named (`n` counts from 0 and is never reused). Upstream
    /// stores the surface pointers; a cache that holds subdivision surfaces on its
    /// nodes (`SmTessSrfCache`) needs this to split them (`SubdivideNode`).
    pub fn set_subdivision_handles(&mut self, make: Option<fn(u64) -> O>) {
        self.lazy_polar.clear();
        self.subdivision_handles = make;
    }

    /// A new subdivision surface handle, `None` when the cache cannot name them.
    pub fn new_subdivision_handle(&mut self) -> Option<O> {
        self.lazy_polar.clear();
        let make = self.subdivision_handles?;
        let n = self.subdivision_handle_count;
        self.subdivision_handle_count = n.saturating_add(1);
        Some(make(n))
    }

    /// The continuity at every u knot (`GetUContinuitiesArray`).
    #[must_use]
    pub fn u_continuities(&self) -> &[ContinuityType] {
        &self.u_continuities
    }

    /// The continuity at every v knot (`GetVContinuitiesArray`).
    #[must_use]
    pub fn v_continuities(&self) -> &[ContinuityType] {
        &self.v_continuities
    }

    /// Sets the knot continuity arrays (filled by the tree construction).
    pub fn set_continuities(&mut self, u: Vec<ContinuityType>, v: Vec<ContinuityType>) {
        self.lazy_polar.clear();
        self.u_continuities = u;
        self.v_continuities = v;
    }

    /// The tolerance of the cached iso boundary curves (`m_dIsoCurveTolerance`).
    #[must_use]
    pub const fn iso_curve_tolerance(&self) -> f64 {
        self.iso_curve_tolerance
    }

    /// The boundary bounding planes of the cache domain
    /// (`GetPatchBoundaryBoundingPlanes`).
    pub fn patch_boundary_bounding_planes(&mut self) -> &mut PatchBoundaryBoundingPlanes {
        self.lazy_polar.clear();
        &mut self.bounding_planes
    }

    /// Whether local solvers also look on the boundary curves
    /// (`GetProcessBoundaryCurves`).
    #[must_use]
    pub const fn process_boundary_curves(&self) -> bool {
        self.process_boundary_curves
    }

    /// The modes a solve on this cache starts from: the values it was built with.
    #[must_use]
    pub const fn solve_modes(&self) -> SolveModes {
        SolveModes::of(self, None)
    }

    /// The number of patches (`GetPatchCount`).
    #[must_use]
    pub fn patch_count(&self) -> usize {
        self.patches.len()
    }

    /// The first generation patch at `(u_index, v_index)` of a `u_count x v_count`
    /// grid (`GetPatchAt`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an index outside the grid or the patch list (upstream
    /// asserts, and grows the list).
    pub fn patch_at(
        &self,
        u_index: usize,
        v_index: usize,
        u_count: usize,
        v_count: usize,
    ) -> Result<&BezierPatch<O>> {
        if u_index >= u_count || v_index >= v_count {
            return Err(invalid(OP_PATCH, "index outside the grid"));
        }
        let index = u_index
            .checked_mul(v_count)
            .and_then(|i| i.checked_add(v_index))
            .ok_or_else(|| invalid(OP_PATCH, "index overflow"))?;
        self.patches
            .get(index)
            .ok_or_else(|| invalid(OP_PATCH, "index outside the patch list"))
    }

    /// The face owning the surface (`GetFace`, through `SmSurface::GetFace`).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::face`]; [`SolidError::Unported`] when a face-owned surface
    /// has no validated caller-handle binding, or the binding's owner became stale.
    pub fn face(&self) -> Result<Option<O>> {
        bound_face(
            self.surface.face()?,
            self.trimmed_face_key,
            self.trimmed_face,
        )
    }

    /// Whether `uv_point` passes the trim boundary test (`PointTest`): always with
    /// point testing disabled, else when it lies in the cache domain for an
    /// untrimmed cache. A trimmed cache whose surface has no face has no trim
    /// boundaries and keeps every point. Trimmed classification requires
    /// [`Self::point_test_with`].
    ///
    /// # Errors
    ///
    /// A trimmed cache of a face with testing enabled cannot fall back to its
    /// rectangle: it reports an unported operation-scoped classifier.
    pub fn point_test(&self, uv_point: Point2) -> Result<bool> {
        self.point_test_under(self.solve_modes(), uv_point)
    }

    /// [`Self::point_test`] in a solve running in `modes`.
    ///
    /// # Errors
    ///
    /// As [`Self::point_test`].
    pub fn point_test_under(&self, modes: SolveModes, uv_point: Point2) -> Result<bool> {
        if !modes.point_test_enabled || (self.trimmed_dispatch && self.face_was_modified) {
            return Ok(true);
        }
        if self.trimmed_dispatch {
            if self.face()?.is_none() {
                return Ok(true);
            }
            return Err(SolidError::unported(
                "prepared face classifier for bound trim",
                "query.face_p2",
            ));
        }
        Ok(self.uv_domain.contains_point(uv_point, 0.0))
    }

    /// Point test with trimmed-cache dispatch. A trimmed cache tests only when its
    /// surface has a face with loop uses (asked of the face through `queries`); a
    /// face without loop uses, or no face, keeps every point. Bound trimmed caches
    /// fail closed when the operation-scoped face-query service is absent.
    pub fn point_test_with(
        &self,
        k: &Kernel,
        uv_point: Point2,
        opt_tol: Option<f64>,
        queries: Option<&dyn crate::surface::surface_cache::face_context::FaceQueries<O>>,
    ) -> Result<(bool, Option<O>)> {
        self.point_test_with_under(k, self.solve_modes(), uv_point, opt_tol, queries)
    }

    /// [`Self::point_test_with`] in a solve running in `modes`.
    ///
    /// # Errors
    ///
    /// As [`Self::point_test_with`].
    pub fn point_test_with_under(
        &self,
        k: &Kernel,
        modes: SolveModes,
        uv_point: Point2,
        opt_tol: Option<f64>,
        queries: Option<&dyn crate::surface::surface_cache::face_context::FaceQueries<O>>,
    ) -> Result<(bool, Option<O>)> {
        if !self.trimmed_dispatch {
            return Ok((self.point_test_under(modes, uv_point)?, None));
        }
        if !modes.point_test_enabled || self.face_was_modified {
            return Ok((true, None));
        }
        let Some(face) = self.face()? else {
            return Ok((true, None));
        };
        let service = queries.ok_or_else(|| {
            SolidError::unported("prepared face classifier for bound trim", "query.face_p2")
        })?;
        if !service.face_has_loopuses(face)? {
            return Ok((true, None));
        }
        let tol = match opt_tol {
            Some(t) => t,
            None => service.face_zone_tol_3d(face)?,
        };
        let (class, object) = service.face_point_classify(k, face, uv_point, tol)?;
        Ok((matches!(class, 102..=104), object))
    }

    /// Classifies a point with the operation-scoped trimmed-cache override.
    /// Unlike point testing, classification does not skip disabled or modified caches.
    pub fn point_classify_with(
        &self,
        k: &Kernel,
        uv_point: Point2,
        src_zone_tol_3d: f64,
        queries: &dyn crate::surface::surface_cache::face_context::FaceQueries<O>,
    ) -> Result<(i32, Option<O>)> {
        if !self.trimmed_dispatch {
            return self.point_classify(uv_point, src_zone_tol_3d);
        }
        let face = self.face()?.ok_or_else(|| {
            SolidError::surface(OP_CLASSIFY, SurfaceFailure::TrimmedCacheHasNoFace)
        })?;
        let (class, object) = queries.face_point_classify(k, face, uv_point, src_zone_tol_3d)?;
        Ok((class, if class == 100 { None } else { object }))
    }

    /// `PointClassify`: the base class has no trim boundaries to classify against.
    ///
    /// # Errors
    ///
    /// Always `SM_ERR` (only the trimmed surface caches implement it).
    pub fn point_classify(
        &self,
        _uv_point: Point2,
        _src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)> {
        Err(SolidError::surface(
            OP_CLASSIFY,
            SurfaceFailure::UnsupportedCacheKind,
        ))
    }

    /// `ImplantEdgeuse`: only the trimmed surface caches implant edge uses.
    ///
    /// # Errors
    ///
    /// Always `SM_ERR`.
    pub fn implant_edgeuse(&mut self, _edgeuse: O, _do_subdivision: bool) -> Result<()> {
        self.lazy_polar.clear();
        Err(SolidError::surface(
            OP_IMPLANT_EU,
            SurfaceFailure::UnsupportedCacheKind,
        ))
    }

    /// `ImplantPolyEdge`: only the trimmed surface caches implant poly edges.
    ///
    /// # Errors
    ///
    /// Always `SM_ERR`.
    pub fn implant_poly_edge(&mut self, _poly_edge: O, _node: NodeId) -> Result<()> {
        self.lazy_polar.clear();
        Err(SolidError::surface(
            OP_IMPLANT_PE,
            SurfaceFailure::UnsupportedCacheKind,
        ))
    }

    /// The copies of the curves of the first alternate cache matching the parameters
    /// (`HasCachedCurves`); `None` when no cache matches. A failing copy (ignored
    /// upstream) leaves the lists copied before it.
    ///
    /// # Errors
    ///
    /// None in practice (the copy status is ignored).
    pub fn has_cached_curves(
        &self,
        cache_type: AltSrfCacheType,
        approx_tol: f64,
        angle_tol: f64,
        key: &AltCacheKey,
        want_3d: bool,
        want_uv: bool,
    ) -> Result<Option<CopyOfCurves>> {
        // for every AltCache
        for alt in &self.alt_caches {
            // when cache parameters match input values
            if alt.match_cache(cache_type, approx_tol, angle_tol, key) {
                // get copies of curves and return
                let (copies, _status) = alt.copy_of_curves_partial(want_3d, want_uv);
                return Ok(Some(copies));
            }
        }
        // didn't find a matching altCache
        Ok(None)
    }

    // ---- node data ----------------------------------------------------------------

    /// The tree, or an error (upstream dereferences a null `m_pTree`).
    pub fn tree_ref(&self, operation: &'static str) -> Result<&Tree<O>> {
        self.tree
            .as_ref()
            .ok_or_else(|| invalid(operation, "cache has no tree"))
    }

    /// The tree-held subdivision fields of `node`; `None` for a null `m_pData`.
    pub fn surface_fields(
        &self,
        node: NodeId,
        operation: &'static str,
    ) -> Result<Option<SurfaceAux<O>>> {
        match self.tree_ref(operation)?.node(node)?.data {
            NodeData::Surface(a) => Ok(Some(a)),
            NodeData::None => Ok(None),
            NodeData::ObjectList(_) | NodeData::Curve(_) => Err(invalid(
                operation,
                "node data is not surface subdivision data",
            )),
        }
    }

    /// The `SmBezierAux2d` of `node` (its patch's base for `SM_AD_BEZIER_SURFACE`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the node has no surface data in this cache.
    pub fn aux(&self, node: NodeId) -> Result<&BezierAux2d<O>> {
        let tree = self.tree_ref(OP_AUX)?;
        let n = tree.node(node)?;
        let NodeData::Surface(SurfaceAux {
            slot: Some(slot), ..
        }) = n.data
        else {
            return Err(invalid(OP_AUX, "node has no surface data in this cache"));
        };
        let found = if n.aux_type == AuxDataType::BezierSurface {
            self.patches.get(slot).map(|p| &p.aux)
        } else {
            self.auxs.get(slot)
        };
        found.ok_or_else(|| invalid(OP_AUX, "node data slot out of range"))
    }

    /// Mutable [`SurfaceCache::aux`].
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the node has no surface data in this cache.
    pub fn aux_mut(&mut self, node: NodeId) -> Result<&mut BezierAux2d<O>> {
        self.lazy_polar.clear();
        let tree = self.tree_ref(OP_AUX)?;
        let n = tree.node(node)?;
        let NodeData::Surface(SurfaceAux {
            slot: Some(slot), ..
        }) = n.data
        else {
            return Err(invalid(OP_AUX, "node has no surface data in this cache"));
        };
        let found = if n.aux_type == AuxDataType::BezierSurface {
            self.patches.get_mut(slot).map(|p| &mut p.aux)
        } else {
            self.auxs.get_mut(slot)
        };
        found.ok_or_else(|| invalid(OP_AUX, "node data slot out of range"))
    }

    /// The `SmBezierPatch` of an `SM_AD_BEZIER_SURFACE` node.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for other nodes.
    pub fn patch(&self, node: NodeId) -> Result<&BezierPatch<O>> {
        let tree = self.tree_ref(OP_AUX)?;
        let n = tree.node(node)?;
        match (n.aux_type, n.data) {
            (AuxDataType::BezierSurface, NodeData::Surface(SurfaceAux { slot: Some(s), .. })) => {
                self.patches
                    .get(s)
                    .ok_or_else(|| invalid(OP_AUX, "node data slot out of range"))
            }
            _ => Err(invalid(OP_AUX, "node is not a Bezier patch node")),
        }
    }

    /// The surface a node's `mBA_pSurface` handle refers to.
    ///
    /// # Errors
    ///
    /// `InvalidInput` without a handle or for a handle the cache does not hold.
    pub fn node_surface(&self, handle: Option<O>) -> Result<&Surface> {
        let h = handle.ok_or_else(|| invalid(OP_POLAR, "node has no surface"))?;
        if Some(h) == self.surface_handle {
            return Ok(&self.surface);
        }
        self.subdivision_surfaces
            .iter()
            .find(|(sh, _)| *sh == h)
            .map(|(_, s)| s)
            .ok_or_else(|| invalid(OP_POLAR, "node surface not held by the cache"))
    }

    /// The Bezier patch describing `node`'s shape, falling back to its ancestors
    /// (`SmTreeNode::GetFirstBezierPatch` answered from the cache's data): the
    /// construction Bezier of a patch node, else the NURB of the node's subdivision
    /// surface (of the owner surface only at the top); `None` for nodes that are not
    /// subdivision nodes or have no shape.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for nodes without surface data, unknown surface handles or
    /// cyclic parent links.
    pub fn first_bezier_patch(&self, node: NodeId) -> Result<Option<&NurbSurface>> {
        const OP: &str = "surface::surface_cache::p1::SurfaceCache::first_bezier_patch";
        let tree = self.tree_ref(OP)?;
        // upstream recurses into the parent; a loop with a cycle guard here
        let mut cur = node;
        for _ in 0..=tree.nodes().len() {
            let n = tree.node(cur)?;
            // check the AuxData Object for type SmBezier Patch
            if n.aux_type == AuxDataType::BezierSurface {
                if let Some(b) = self.patch(cur)?.bezier() {
                    return Ok(Some(b));
                }
            }
            // check AuxData object for type SmBezierAux2d
            if !n.aux_type.is_surface_subdivision() {
                return Ok(None);
            }
            let owner_surface = tree.owner_object()?;
            let fields = self
                .surface_fields(cur, OP)?
                .ok_or_else(|| invalid(OP, "node has no surface data"))?;
            // if the AuxData has a temporary Subdivision Surface pointer - use it
            if fields.surface.is_some() && (n.parent.is_none() || owner_surface != fields.surface) {
                // (upstream casts to SmBSplineSurface* unchecked)
                let bss = bspline_of(self.node_surface(fields.surface)?)
                    .ok_or_else(|| invalid(OP, "subdivision surface is not a B-spline"))?;
                return Ok(bss.gw_nurb());
            }
            // else try to get the parent's shape - skip the owner surface
            match n.parent {
                Some(p) if owner_surface != fields.surface => cur = p,
                _ => return Ok(None),
            }
        }
        Err(invalid(OP, "tree node links are cyclic"))
    }

    // ---- tree queries -------------------------------------------------------------

    /// Pops nodes off `stack` until it finds an unmarked leaf of class `class`
    /// (`FindUnmarkedLeafNode`); unmarked parents push their children. Nodes
    /// without data are skipped. The stack is left in an unknown state.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a node with non-surface data or a missing node.
    pub fn find_unmarked_leaf_node(
        &self,
        class: NodeClass,
        stack: &mut Vec<NodeId>,
    ) -> Result<Option<NodeId>> {
        let tree = self.tree_ref(OP_FIND)?;
        // each entry of the stack expands to at most every node of an acyclic tree
        let visit_limit = stack
            .len()
            .saturating_add(1)
            .saturating_mul(tree.nodes().len().saturating_add(1));
        let mut visits = 0usize;
        // while nodes are to be processed
        while let Some(id) = stack.pop() {
            visits += 1;
            if visits > visit_limit {
                return Err(invalid(OP_FIND, "tree node links are cyclic"));
            }
            let node = tree.node(id)?;
            let aux = match node.data {
                NodeData::Surface(a) => a,
                // ERR_MSG "Null node"
                NodeData::None => continue,
                NodeData::ObjectList(_) | NodeData::Curve(_) => {
                    return Err(invalid(
                        OP_FIND,
                        "node data is not surface subdivision data",
                    ));
                }
            };

            // skip already searched nodes
            if aux.is_marked {
                continue;
            }

            // Add child Nodes to stack and continue. Check leafNodes for containment
            if let Some(c1) = node.child1 {
                stack.push(c1);
                if let Some(c2) = node.child2 {
                    stack.push(c2);
                }
            } else if aux.node_class == class {
                return Ok(Some(id));
            }
        }
        Ok(None)
    }

    /// The unmarked leaves connected to the leaf `start` through shared sides that
    /// have its class, marking them (`GetConnectedRegion`), and the first marked
    /// neighbour classified inside or outside. Nothing for a node that is not a
    /// subdivision leaf.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for nodes with non-surface data, missing nodes or links;
    /// those of the neighbour search.
    pub fn connected_region(&mut self, start: NodeId) -> Result<ConnectedRegion> {
        self.lazy_polar.clear();
        let mut out = ConnectedRegion::default();
        let tree = self
            .tree
            .as_mut()
            .ok_or_else(|| invalid(OP_REGION, "cache has no tree"))?;

        let start_node = *tree.node(start)?;

        // no work - Node is not from a surface spatial decomposition tree
        if !start_node.aux_type.is_surface_subdivision() {
            return Ok(out);
        }

        // no work - pStartLeafNode is not a leaf node
        if start_node.child1.is_some() || start_node.child2.is_some() {
            return Ok(out);
        }

        let node_class = match start_node.data {
            NodeData::Surface(a) => a.node_class,
            _ => {
                return Err(invalid(
                    OP_REGION,
                    "start node has no surface subdivision data",
                ));
            }
        };

        // start stack and output list with start node
        let mut stack = vec![start];
        out.nodes.push(start);

        // mark all nodes placed in the connectedNodes list
        set_marked(tree, start)?;

        // while stack continues to hold nodes
        while let Some(id) = stack.pop() {
            // get node's neighbors
            let neighbors = tree.neighbors(id)?;

            // for every neighbor node
            for nb in neighbors {
                let nb_aux = match tree.node(nb)?.data {
                    NodeData::Surface(a) => a,
                    // ERR_MSG "Null node"
                    NodeData::None => continue,
                    NodeData::ObjectList(_) | NodeData::Curve(_) => {
                        return Err(invalid(
                            OP_REGION,
                            "neighbour has no surface subdivision data",
                        ));
                    }
                };

                // skip marked nodes - save 1st INSIDE/OUTSIDE pointer
                if nb_aux.is_marked {
                    if out.classified_neighbor.is_none()
                        && (nb_aux.node_class == NodeClass::Inside
                            || nb_aux.node_class == NodeClass::Outside)
                    {
                        out.classified_neighbor = Some(nb);
                    }
                    continue;
                }

                // for nodes of the same type as the start node
                if nb_aux.node_class == node_class {
                    stack.push(nb);
                    out.nodes.push(nb);
                    set_marked(tree, nb)?;
                }
            }
        }
        Ok(out)
    }

    /// Builds the top of the tree over the `u_count x v_count` first generation
    /// nodes `nodes` (v index fastest), pairing neighbours row- or column-wise
    /// (the shorter combined box first) into `SM_AD_BEZIER_SURFACE_HEAD` parents
    /// until one node is left, which becomes the top node (`BuildTreeTop`). The aux
    /// arena is reset first.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a missing tree, too few nodes, or nodes without surface
    /// data.
    pub fn build_tree_top(
        &mut self,
        nodes: &[NodeId],
        u_count: usize,
        v_count: usize,
    ) -> Result<()> {
        self.lazy_polar.clear();
        let mut num_u = u_count;
        let mut num_v = v_count;

        // init aux memory manager
        self.auxs.clear();

        let mut curr: Vec<NodeId> = nodes.to_vec();
        let mut next: Vec<NodeId> = Vec::with_capacity(curr.len());
        let at = |v: &[NodeId], i: usize| -> Result<NodeId> {
            v.get(i)
                .copied()
                .ok_or_else(|| invalid(OP_TOP, "fewer nodes than the grid"))
        };

        // while current generation has more than 1 node
        while num_u > 1 || num_v > 1 {
            let mut combine = SplitDir::U;
            if num_u == 1 {
                combine = SplitDir::V;
            } else if num_v != 1 {
                // more than 1 U and more than 1 V nodes: combine the shorter way
                let tree = self.tree_ref(OP_TOP)?;
                let n00 = tree.node(at(&curr, 0)?)?.bbox;
                let n01 = tree.node(at(&curr, 1)?)?.bbox;
                let n10 = tree.node(at(&curr, num_v)?)?.bbox;
                let ext_v = n00.union(&n01);
                let ext_u = n00.union(&n10);
                let diff_u = ext_u.max() - ext_u.min();
                let diff_v = ext_v.max() - ext_v.min();
                if diff_v.length_squared() < diff_u.length_squared() {
                    combine = SplitDir::V;
                }
            }

            if combine == SplitDir::V {
                // Combine along rows of V: this combination shrinks the rows
                for ii in 0..num_u {
                    let mut kk = 1;
                    while kk < num_v {
                        let n1 = at(&curr, ii * num_v + kk - 1)?;
                        let n2 = at(&curr, ii * num_v + kk)?;
                        next.push(self.combine_nodes(n1, n2, SplitDir::V)?);
                        kk += 2;
                    }
                    if num_v % 2 == 1 {
                        // Add on last element if had odd number
                        next.push(at(&curr, ii * num_v + num_v - 1)?);
                    }
                }
                num_v = num_v.div_ceil(2);
            } else {
                // Combine in V direction
                let mut ii = 1;
                while ii < num_u {
                    for kk in 0..num_v {
                        let n1 = at(&curr, (ii - 1) * num_v + kk)?;
                        let n2 = at(&curr, ii * num_v + kk)?;
                        next.push(self.combine_nodes(n1, n2, SplitDir::U)?);
                    }
                    ii += 2;
                }
                // If have odd number of rows add on last one
                if num_u % 2 == 1 {
                    for kk in 0..num_v {
                        next.push(at(&curr, (num_u - 1) * num_v + kk)?);
                    }
                }
                num_u = num_u.div_ceil(2);
            }

            // Swap arrays
            std::mem::swap(&mut curr, &mut next);
            next.clear();
        }

        let top = at(&curr, 0)?;
        self.tree
            .as_mut()
            .ok_or_else(|| invalid(OP_TOP, "cache has no tree"))?
            .set_top_node(Some(top));
        Ok(())
    }

    /// A new `SM_AD_BEZIER_SURFACE_HEAD` parent of `n1` and `n2` split in `split`.
    fn combine_nodes(&mut self, n1: NodeId, n2: NodeId, split: SplitDir) -> Result<NodeId> {
        self.lazy_polar.clear();
        let uv = {
            let a1 = self.aux(n1)?;
            let a2 = self.aux(n2)?;
            a1.uv_domain.union(&a2.uv_domain)
        };
        let aux_slot = self.auxs.len();
        let tree = self
            .tree
            .as_mut()
            .ok_or_else(|| invalid(OP_TOP, "cache has no tree"))?;
        let b1 = tree.node(n1)?.bbox;
        let b2 = tree.node(n2)?.bbox;
        let new_id = tree.add_node(TreeNode {
            parent: None,
            child1: Some(n1),
            child2: Some(n2),
            bbox: b1.union(&b2),
            aux_type: AuxDataType::BezierSurfaceHead,
            data: NodeData::Surface(SurfaceAux {
                split_dir: split,
                is_marked: false,
                node_class: NodeClass::Unknown,
                face: None,
                surface: None,
                slot: Some(aux_slot),
            }),
            geom_type: NodeGeomType::Default,
        });
        tree.node_mut(n1)?.parent = Some(new_id);
        tree.node_mut(n2)?.parent = Some(new_id);
        self.auxs.push(BezierAux2d {
            uv_domain: uv,
            owning_tree_node: Some(new_id),
            ..BezierAux2d::default()
        });
        Ok(new_id)
    }

    /// The iso boundary curves this cache keeps, taken out of it.
    pub fn take_edge_curves(&mut self) -> EdgeCurves {
        EdgeCurves {
            curves: self.iso_boundary_curves.take(),
            tolerance: self.iso_curve_tolerance,
        }
    }

    /// Keeps `edges` as this cache's iso boundary curves.
    pub fn set_edge_curves(&mut self, edges: EdgeCurves) {
        self.iso_boundary_curves = edges.curves;
        self.iso_curve_tolerance = edges.tolerance;
    }

    /// Side lengths and aspect ratios of the quad with corners `u0v0`, `u1v0`,
    /// `u1v1`, `u0v1` (`ComputeSizeTolerances`, corner point version).
    #[must_use]
    pub fn size_tolerances_from_corners(
        u0v0: Point3,
        u1v0: Point3,
        u1v1: Point3,
        u0v1: Point3,
    ) -> SizeTolerances {
        let bot_dist = (u0v0 - u1v0).length();
        let top_dist = (u0v1 - u1v1).length();
        let left_dist = (u0v0 - u0v1).length();
        let right_dist = (u1v0 - u1v1).length();

        let max_u = max2(bot_dist, top_dist);
        let max_v = max2(left_dist, right_dist);
        let min_u = min2(bot_dist, top_dist);
        let min_v = min2(left_dist, right_dist);

        // Scaled Zero
        let scaled_zero = EFF_ZERO * (1.0 + u0v0.max_dimension() + u1v1.max_dimension());

        size_output(max_u, max_v, min_u, min_v, scaled_zero)
    }
}
