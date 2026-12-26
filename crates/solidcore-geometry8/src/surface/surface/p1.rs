// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurface`, part 1: the STEP surface wrapper [`StepSurface`] (`SmSTEPSurface`), the
//! surface caches (`CacheMakeOrValidate`, the base `CalculateBoundingBox`,
//! `GetDomainWithContinuity`), the owner and face queries, the evaluation wrappers
//! (`Evaluate1stDerivatives`, `Evaluate2ndDerivatives`, `EvaluateSTEP`, `EvaluateSimple`,
//! directional derivatives), the degeneracy, periodicity and boundary tests, the
//! constructors of the file-local solver and evaluator classes of `SmSurface.cpp`, and a
//! few standalone helpers (`smsurf_EvaluateNormalSection`, `sm_CrossedSeamOrPole`, the
//! tree node validity tests).
//!
//! Deviations: compound evaluation copies carry a depth counter checked by Surface against
//! [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING). The caches
//! hold an exact copy of their surface (`clone_for_evaluation`) where upstream holds a
//! pointer to it: `Clone` is the copy constructor, whose second knot fixup changed a
//! knot vector the first fixup had left non-monotone (PR #147 round 4). Unlike `Clone`
//! the copy keeps the surface's owner, so the cache sees the owning face as upstream's
//! pointer does.
//!
//! Upstream: `source/SMLib/src/SmSurface.cpp`, `source/SMLib/inc/SmSurface.h`,
//! `source/SMLib/src/SmSTEPSurface.cpp`, `source/SMLib/inc/SmSTEPSurface.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`StepSurface`]                                   | `SmSTEPSurface` (constructors, destructor, `GetNaturalUVDomain`, `operator==`, `EvaluatePoint`, `Evaluate`, `GetDomainWithContinuity`, `GetKnots`, `ReadFromDB`, `WriteToDB`, `IsKindOf`, `SetContext`, `GetType`, `GetTypeString`, `GetClassString`) |
//! | [`Surface::new`] (part 2), `Clone`                | `SmSurface::SmSurface` (both)                    |
//! | [`Surface::approx_eq`], [`Surface::base_eq`]      | `operator==` (virtual), `SmSurface::operator==`  |
//! | [`Surface::set_owner`], [`Surface::face`]         | `SetOwner`, `GetFace`                            |
//! | [`Surface::calculate_bounding_box`], [`SurfaceBoxes`] | `CalculateBoundingBox` (base body)           |
//! | [`Surface::certified_bounding_box`] | not upstream: a box that bounds the surface over a domain and shrinks with it |
//! | [`Surface::approximate_size`]                     | `ApproximateSize`                                |
//! | [`validate_surface_cache`], [`make_surface_cache`], [`make_trim_srf_cache`], [`cache_tolerances`] | `CacheMakeOrValidate` |
//! | [`make_trim_srf_cache_with_face`], [`get_surface_cache_with_face`] | `CacheMakeOrValidate(SM_OC_TRIMSRF)`, `smsurf_GetSurfaceCache` of a face's surface |
//! | [`Surface::compute_param_direction`]              | `ComputeParamDirection`                          |
//! | [`Surface::evaluate_directional_derivs`]          | `EvaluateDirectionalDerivs`                      |
//! | [`Surface::create_offset_surface`]                | `CreateOffsetSurface`                            |
//! | [`Surface::create_silhouette_curves`]             | `CreateSilhouetteCurves`                         |
//! | [`Surface::evaluate_1st_derivatives`], [`Surface::evaluate_2nd_derivatives`] | `Evaluate1stDerivatives`, `Evaluate2ndDerivatives` |
//! | [`Surface::evaluate_step`], [`Surface::evaluate_step_point`], [`Surface::evaluate_simple`] | `EvaluateSTEP`, `EvaluateSTEPPoint`, `EvaluateSimple` |
//! | [`Surface::domain_with_continuity`], [`Surface::domain_with_continuity_from_cache`] | `GetDomainWithContinuity`                        |
//! | [`Surface::convert_domain_from_step_to_nurbs`], [`Surface::convert_domain_from_nurbs_to_step`] | `ConvertDomainFromSTEPToNURBS`, `ConvertDomainFromNURBSToSTEP` |
//! | [`Surface::is_periodic`]                          | `IsPeriodic`                                     |
//! | [`Surface::is_degenerate_point`], [`base_is_degenerate_point`] | `IsDegeneratePoint`                 |
//! | [`Surface::is_degenerate_curve`], [`base_is_degenerate_curve`] | `IsDegenerateCurve`                 |
//! | [`Surface::is_flat_corner`], [`Surface::is_on_boundary`], [`Surface::is_in_domain`], [`Surface::is_analytic`] | `IsFlatCorner`, `IsOnBoundary`, `IsInDomain`, `IsAnalytic` |
//! | [`find_uv_curve_ivl_in_domain`]                   | `FindUVCurveIvlInDomain` (static)                |
//! | [`Surface::snap_to_knots`]                        | `SnapToKnots`                                    |
//! | [`evaluate_normal_section`]                       | `smsurf_EvaluateNormalSection`                   |
//! | [`crossed_seam_or_pole`]                          | `sm_CrossedSeamOrPole` (static)                  |
//! | [`surface_to_evaluate`], [`is_point_valid`], [`is_node_valid`] | `sm_GetSurfaceToEvaluate`, `sm_IsPointValid`, `sm_IsNodeValid` (static) |
//! | [`zone_tol_3d`], [`map_to_2d_dir`], [`map_to_2d`], [`scaled_zero_of_surface`] | `SmTol::GetZoneTol3d(const SmObject*)` for surfaces, `SmTol::MapTo2d` (surface overloads), `SmTol::GetScaledZero(const SmSurface&)` (co-ports) |
//! | [`map_to_2d_on_curve`]                            | `SmTol::MapTo2d(const SmTol3d&, double, const SmCurve&, const SmSurface&)` (co-port, first ported privately by `intersect.curve_class_p1`) |
//! | [`SurfaceEval::fails_eval`], [`SurfaceEval::pos`], ... | `SmSurfaceEval::FailsEval`, `Pos`, `Su`, `Sv`, `Suu`, `Suv`, `Svv` |
//! | [`DropCurveFail::copy_of`]                        | `SmDropCurveFail` copy constructor               |
//! | [`IsoCurveLengthIntegrand::evaluate`], [`AreaIntegrand`] | `SmIsoCurveLengthIFEO::Evaluate`, `SmAreaIFEO::Evaluate` |
//! | [`FindSingularParamWithGivenTangentDir`]          | `SmFindSingularParamWithGivenTangentDirEFO` (constructor, `Evaluate`) |
//! | [`evaluate_1st_derivatives`], [`evaluate_2nd_derivatives`], [`SecondDerivatives`], [`evaluate_directional_derivs`] | `Evaluate1stDerivatives`, `Evaluate2ndDerivatives`, `EvaluateDirectionalDerivs` for code generic over [`SurfaceEvaluate`] (first co-ported by `surface.surface_p7`) |
//! | [`CsiGlobalSolver`], [`CsGlobalSolver`], [`LsiGlobalSolver::new`], [`SpGlobalSolver::new`], [`SsGlobalSolver::new`] | the constructors of `SmCSIGlobalSolver`, `SmCSGlobalSolver` (and its `BranchMayContainAnswers`), `SmLSIGlobalSolver`, `SmSPGlobalSolver`, `SmSSGlobalSolver` |
//! | [`CsIntersectEnfo`], [`CsNormalizeEnfo`], [`FindPsNormalEnfo`], [`SspIntersectEnfo`], [`SsiNormalizeEnfo`], [`SsNormalizeEnfo`], [`SssIntersectEnfo`] | the constructors of `SmCSIntersectENFO`, `SmCSNormalizeENFO`, `SmFindPSNormalENFO`, `SmSSPIntersectENFO`, `SmSSINormalizeENFO`, `SmSSNormalizeENFO`, `SmSSSIntersectENFO` |
//!
//! Deviations:
//! - **Zero tests far from the origin (#18634).** [`base_is_degenerate_curve`] calls a
//!   derivative zero within the caller's tolerance (at least `SM_EFF_ZERO`), or within
//!   `SM_EFF_ZERO (1 + max |P|)` only when the length it spans across the domain side is
//!   too, not whenever it is within `max(tol, SM_EFF_ZERO (1 + max |P|))` (every zero
//!   here is one upstream finds too). [`base_is_degenerate_point`] floors its
//!   tolerance with `max(1000 SM_EFF_ZERO, SM_EFF_ZERO (1 + max(|P0|, |P1|)))`, not
//!   upstream's `1000 SM_EFF_ZERO (1 + |P0| + |P1|)`; the scaled part is the Level 2
//!   check's own coincidence resolution (`SmBSplineCurve` tests 3 and 4,
//!   `SM_EFF_ZERO (1 + max |coord|)`). The floor is never above upstream's, equals it at
//!   `P = 0`, and near the origin the callers' `tol_3d` (at least 1e-6) dominates both.
//!   [`Surface::is_periodic`] keeps upstream's seam gap test; when the squared gap
//!   exceeds `SM_EFF_ZERO` (the allowance at the origin) it also needs the squared chord
//!   from the seam to the middle of the domain to exceed the scaled allowance at some
//!   sample, so a surface nowhere wider than the gap it allows far from the origin is
//!   not closed (every periodic answer here is one upstream gives too, and every surface
//!   whose gap is within `SM_EFF_ZERO` keeps upstream's answer). A wide surface far
//!   out with a seam gap under upstream's allowance is still called periodic, as
//!   upstream. Upstream refused, or mis-seamed, faces far from the origin (a box 1e-3
//!   wide at 1e6, 2e-4 wide at 1e5).
//! - **Nesting.** `StepSurface::new` returns `InvalidInput` when the base surface would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING)
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream).
//! - **STEP surfaces.** `m_pSurface` is an owned copy ([`Box<Surface>`]) whether or not
//!   upstream owns it (`m_bOwnsSurface` is kept as a flag); `None` is the empty
//!   constructor's null pointer, where upstream would crash the methods return
//!   [`SolidError::InvalidInput`] (or an uninitialised domain). `GetMemoryUsed` has
//!   no counterpart. Nested STEP surfaces read from a database are
//!   bounded by the reader's nesting limit. Temporary evaluation copies retain
//!   exact nested geometry and share `Surface`'s `MAX_GEOMETRY_NESTING` owned-geometry bound.
//! - **Caches.** Upstream keeps a surface's cache on the surface and reuses it until it
//!   changes. [`make_surface_cache`] and [`make_trim_srf_cache`] build a fresh cache for
//!   the caller (the build is deterministic); [`validate_surface_cache`] is the rest of
//!   `CacheMakeOrValidate` (the cache type check and the reuse of an existing cache,
//!   whose face state the caller passes in). The members that query a cache
//!   (`CalculateBoundingBox`, `GetDomainWithContinuity`, `CreateSilhouetteCurves`)
//!   build one as `smsurf_GetSurfaceCache` would: the trimmed surface cache. A cache
//!   made during a Boolean operation still waits for `GetTree` to build its tree, as
//!   upstream's; a new one made outside one is built. Upstream's cache of a surface
//!   object lives on, so a cache first made during a Boolean operation answers empty
//!   continuity arrays to the readers that call no `GetTree` (`GetDomainWithContinuity`,
//!   `LiftCurve`) long after, and the answer depends on what ran before. Here the
//!   arrays are a function of the surface ([`Surface::continuities`]), which those
//!   readers ask directly: they get no cache at all, so a read during a Boolean
//!   operation builds no tree and makes no UV trim curves. No history of the surface's
//!   caches is kept (the fast-drop face test asks the face whether to test, not the
//!   cache's build: [`SurfaceSolveContext::surface_cache_without_get_tree`]). The rest
//!   of the cache (its UV domain, face
//!   containment and modified-face state) is rebuilt as before. The debug cache
//!   counters are not modelled. The owner of a face's surface is an
//!   [`ObjectRef`] the surface cannot follow to the B-rep: a caller holding the face
//!   builds the cache with [`make_trim_srf_cache_with_face`] /
//!   [`get_surface_cache_with_face`], giving `GetFace()` as a
//!   [`CacheFace`]; without it a face-owned surface's trimmed cache stops at
//!   `GetFace` ([`SolidError::Unported`]).
//! - **End-knot clamp.** `GetDomainWithContinuity` decides whether to clamp the domain at
//!   the first or last knot from the start point's parameter (`crUV.x < dKnots[0]`,
//!   `crUV.x > dKnots[n-1]`, and the same in v). Upstream compares the direction's
//!   component (`sVec.x`) with the knot, so off the domain its answer depends on the
//!   direction's length (WR-20239). On and near the domain both tests set the bound to
//!   the end knot, so only start points off the domain change: they get the span next
//!   to them.
//! - **Silhouettes.** `CreateSilhouetteCurves` always computes both the 3D and the
//!   UV curves (upstream's output arrays are optional) and returns them. It does not
//!   copy the surface's `SM_AI_COLOR` attribute onto the traced curves: a free
//!   [`Surface`] or [`Curve`] has no attribute list, so a caller holding the
//!   surface's attributes adds it. A traced curve or UV curve that is not a B-spline
//!   (upstream's `SM_CAST_PTR` null, then dereferenced) is `SM_ERR_NULL_POINTER`.
//! - **Owners.** `m_pOwner` is an [`ObjectRef`]. `SetOwner`'s `SM_NO_CHANGE_OWNER`
//!   notification is the object layer's (see part 2's `notify`). `GetFace` follows
//!   owner chains through surfaces upstream; the owning surfaces (`SmOffsetSurface`,
//!   `SmSrfInVolume`) hold their base by value and do not become its owner, so a
//!   surface owner returns `InvalidInput` (an offset passes its face down to its
//!   base's box instead).
//! - **Evaluation failures.** `IsDegeneratePoint`, `IsDegenerateCurve` and
//!   `IsFlatCorner` ignore `Evaluate`'s status upstream and read stale or undefined
//!   values on failure; the port returns the error. `IsPeriodic` ignores it as upstream
//!   ([`Surface::evaluate_ignoring_status`]: a B-spline keeps the derivatives it wrote
//!   before its zero-tangent repair failed, and curve bounded and STEP surfaces pass
//!   the array on to their basis; an offset's failure after a partial write keeps the
//!   previous values) and keeps upstream's `SER` inside a boolean function: a failing
//!   `Unitize` returns `TRUE`.
//! - **Unported callees.** `ApproximateSize` of kinds other than B-splines needs
//!   `SmIsoCurve` over any surface (the ported iso curve holds a B-spline), the zone
//!   tolerance of a surface with a face is the one its B-rep cached on it
//!   ([`Surface::owner_zone_tol_3d`]) and needs `SmFace::GetTolerance`
//!   (`topology.face_p2`) for a bare face handle without it: those calls return
//!   [`SolidError::Unported`]. Every tree build
//!   needs `SmSurface::CalculateContinuities` (`surface.surface_p6`), whose iso curves
//!   exist for the B-spline, plane and revolution kinds.
//!   [`map_to_2d_on_curve`] ports the UV-curve and the general 3D branch of
//!   `SmTol::MapTo2d(.., SmCurve, SmSurface)`; the same-surface `SmCrvOnSurf` branch
//!   (`SmTol.cpp:1118-1123`) is `Unported`.
//! - **Solver and evaluator classes.** Their classes belong to the units of their
//!   `Evaluate` / `LocalSolve` members; the structs and constructors live here. `m_pSurf`
//!   (the owner object of a surface tree upstream) is passed in by the caller.
//! - **`SmDropCurveFail` copy constructor.** [`DropCurveFail::copy_of`]; the derived
//!   `Clone` also copies the UV curves of a record without context.
pub(crate) use ::solidcore_geom::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p1::*;
use crate::methods::*;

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
use crate::intersect::surface_silhouette::SurfaceSilhouette;
use crate::intersect::surface_tracer::SurfaceTrace;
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
use crate::surface::trim_srf_cache::{CacheFace, TrimSrfCache};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

use super::p2::check_geometry_nesting;
use super::p2::cs_are_perpen_disjoint;
use super::p2::evaluate_geometric;
use super::p2::original_surface;
use super::p2::DropCurveFail;
use super::p2::LsiGlobalSolver;
use super::p2::NestedGeometry;
use super::p2::SurfaceEval;
use super::p2::SurfaceEvaluate;
use super::p2::STEP_SURFACE_TYPE;
use super::p2::SURF_OF_EXTRUSION_TYPE;
use super::p2::SURF_OF_REVOLUTION_TYPE;
use super::p7::SpGlobalSolver;
use super::{Surface, SurfaceContinuities, SurfaceKind};

/// The point and first partial derivatives `(P, S_u, S_v)` at `uv`, zero first
/// derivatives replaced by short, properly directed ones
/// (`SmSurface::Evaluate1stDerivatives`).
///
/// # Errors
///
/// Those of the surface's `Evaluate`.
pub fn evaluate_1st_derivatives<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
) -> Result<(Point3, Vec3, Vec3)> {
    if let Some([point, du, dv]) = surface.first_partials(k, uv, u_side, v_side)? {
        return Ok((point, du, dv));
    }
    let mut out = [[Vec3::ZERO; 4]; 4];
    if surface.evaluate_upper_into(k, uv, 1, side_flags(u_side, v_side, true), &mut out)? {
        return Ok((out[0][0], out[1][0], out[0][1]));
    }
    let m = surface.evaluate(k, uv, 1, 1, side_flags(u_side, v_side, true))?;
    Ok((
        at_checked(&m, 0, 0)?,
        at_checked(&m, 1, 0)?,
        at_checked(&m, 0, 1)?,
    ))
}

/// The point and the first and second partial derivatives at `uv`, zero first
/// derivatives replaced (`SmSurface::Evaluate2ndDerivatives`).
///
/// # Errors
///
/// Those of the surface's `Evaluate`.
pub fn evaluate_2nd_derivatives<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
) -> Result<SecondDerivatives> {
    let mut fast = [[Vec3::ZERO; 3]; 3];
    if surface.second_partials_into(k, uv, u_side, v_side, true, &mut fast)? {
        let [[point, dv, dvv], [du, duv, _], [duu, _, _]] = fast;
        return Ok(SecondDerivatives {
            point,
            du,
            dv,
            duv,
            duu,
            dvv,
        });
    }
    let m = surface.evaluate(k, uv, 2, 2, side_flags(u_side, v_side, true))?;
    Ok(SecondDerivatives {
        point: at_checked(&m, 0, 0)?,
        du: at_checked(&m, 1, 0)?,
        dv: at_checked(&m, 0, 1)?,
        duv: at_checked(&m, 1, 1)?,
        duu: at_checked(&m, 2, 0)?,
        dvv: at_checked(&m, 0, 2)?,
    })
}

/// The position and the directional derivatives up to `highest_deriv` (at most 3) of
/// the surface along `uv_dir` at `uv`, from exact (not zero-corrected) partial
/// derivatives (`SmSurface::EvaluateDirectionalDerivs`).
///
/// # Errors
///
/// `SM_ERR` for `highest_deriv > 3`; those of `Evaluate` and `smgu_DirectionalDerivs`.
pub fn evaluate_directional_derivs<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    uv_dir: Vec2,
    highest_deriv: usize,
    u_side: Side,
    v_side: Side,
) -> Result<Vec<Vec3>> {
    const OP: &str = "surface::surface::p1::evaluate_directional_derivs";
    // check state
    if highest_deriv > 3 {
        return Err(SolidError::surface(
            OP,
            SurfaceFailure::DerivativeOrderTooHigh { max: 3 },
        ));
    }

    // make the surface evaluation
    let mut out = [[Vec3::ZERO; 4]; 4];
    if surface.evaluate_upper_into(
        k,
        uv,
        highest_deriv,
        side_flags(u_side, v_side, false),
        &mut out,
    )? {
        let dir = uv_dir.unitize().unwrap_or(uv_dir);
        let (x, y) = (dir.x, dir.y);
        let d0 = out[0][0];
        if highest_deriv == 0 {
            return Ok(vec![d0]);
        }
        let d1 = x * out[1][0] + y * out[0][1];
        if highest_deriv == 1 {
            return Ok(vec![d0, d1]);
        }
        let d2 = x * x * out[2][0] + 2.0 * x * y * out[1][1] + y * y * out[0][2];
        if highest_deriv == 2 {
            return Ok(vec![d0, d1, d2]);
        }
        let d3 = x * x * x * out[3][0]
            + 3.0 * x * x * y * out[2][1]
            + 3.0 * x * y * y * out[1][2]
            + y * y * y * out[0][3];
        return Ok(vec![d0, d1, d2, d3]);
    }

    let m = surface.evaluate(
        k,
        uv,
        highest_deriv,
        highest_deriv,
        side_flags(u_side, v_side, false),
    )?;

    // pass the call along (smgu_DirectionalDerivs reads the matrix row-major,
    // `[i * (highest_deriv + 1) + j]`)
    let mut derivs = Vec::new();
    for i in 0..=highest_deriv {
        for j in 0..=highest_deriv {
            derivs.push(
                m.get(i)
                    .and_then(|r| r.get(j))
                    .copied()
                    .unwrap_or(Vec3::UNDEF),
            );
        }
    }
    directional_derivs(uv_dir, highest_deriv, highest_deriv, &derivs)
}

/// Methods of [`StepSurface`] that need more than its own crate has.
pub trait StepSurfaceInGeometry8: Sized {
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_ignoring_status(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Option<Vec<Vec<Vec3>>>>;
    fn knots(
        &self,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
    fn knots_with_nurb(
        &self,
        k: &Kernel,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
    fn knots_of(
        &self,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
        k: Option<&Kernel>,
    ) -> Result<(Vec<f64>, Vec<usize>)>;
}

impl StepSurfaceInGeometry8 for StepSurface {
    /// The base surface's STEP point at `uv` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` without base surface; those of [`Surface::evaluate_step_point`].
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        self.base()?.evaluate_step_point(k, uv)
    }

    /// The base surface's STEP derivatives at `uv` (`Evaluate`;
    /// `bNonZeroTangents` is not used).
    ///
    /// # Errors
    ///
    /// `InvalidInput` without base surface; those of [`Surface::evaluate_step`].
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.base()?
            .evaluate_step(k, uv, highest_u_deriv, highest_v_deriv, flags)
    }

    /// [`StepSurface::evaluate`] for a caller that ignores its status: what the base
    /// surface's `EvaluateSTEP` leaves in the caller's array
    /// ([`Surface::evaluate_step_ignoring_status`]).
    ///
    /// # Errors
    ///
    /// `InvalidInput` without base surface; those of
    /// [`Surface::evaluate_step_ignoring_status`].
    fn evaluate_ignoring_status(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Option<Vec<Vec<Vec3>>>> {
        self.base()?
            .evaluate_step_ignoring_status(k, uv, highest_u_deriv, highest_v_deriv, flags)
    }

    /// The knots of a single Bezier segment over the STEP domain (`GetKnots`): the
    /// domain ends in `param`'s direction (those inside `ivl` when given), each with
    /// multiplicity `degree + 1`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` without base surface.
    fn knots(
        &self,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        self.knots_of(param, ivl, None)
    }

    /// [`StepSurface::knots`] whose multiplicity reads the base's `GetDegree` with its
    /// NURB made ([`Surface::degree_with_nurb`]): upstream's
    /// `m_pSurface->GetDegree` makes a lazy base's NURB first.
    ///
    /// # Errors
    ///
    /// Those of [`StepSurface::knots`]; [`SolidError::Unported`] from the make.
    fn knots_with_nurb(
        &self,
        k: &Kernel,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        self.knots_of(param, ivl, Some(k))
    }

    /// The body of [`StepSurface::knots`]; with a kernel the base's degree is read with
    /// its NURB made.
    fn knots_of(
        &self,
        param: SurfParamType,
        ivl: Option<&Extent1d>,
        k: Option<&Kernel>,
    ) -> Result<(Vec<f64>, Vec<usize>)> {
        let base = self.base()?;
        let uv_domain = base.step_uv_domain();
        let mut knots = Vec::with_capacity(2);

        // output single bezier segment for the surface
        let (lo, hi) = if param == SurfParamType::U {
            (uv_domain.min().x, uv_domain.max().x)
        } else {
            (uv_domain.min().y, uv_domain.max().y)
        };
        match ivl {
            None => {
                knots.push(lo);
                knots.push(hi);
            }
            Some(ivl) => {
                // (ContainsValue's default tolerance: 0)
                if ivl.contains_value(lo, 0.0) {
                    knots.push(lo);
                }
                if ivl.contains_value(hi, 0.0) {
                    knots.push(hi);
                }
            }
        }

        // when asked - set multiplicities
        let degree = match k {
            Some(k) => base.degree_with_nurb(k, param)?,
            None => base.degree(param),
        };
        let num_knots = degree + 1;
        let mults = vec![num_knots; knots.len()];
        Ok((knots, mults))
    }
}

/// `SmTol::MapTo2d(rTol3d, rUV, rUVDir, rSurface)`: the 3D tolerance `tol_3d` mapped
/// to the parameter space of `surface` at `uv` in the UV direction `uv_dir` (the
/// smaller of the two directional values for a zero direction). Near singular first
/// derivatives the mapped value is a hundredth of the domain side.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluation (its other failures are ignored, as
/// upstream: the derivatives are then zero).
pub fn map_to_2d_dir(
    k: &Kernel,
    tol_3d: f64,
    uv: Point2,
    uv_dir: Vec2,
    surface: &Surface,
) -> Result<f64> {
    // evaluate SurfacePt = rSurface(rUVTrimCurve(dParam))
    let (_, du, dv) = first_derivatives_or_zero(k, surface, uv)?;

    // locals
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let scaled_zero = EFF_ZERO;
    let du_size = du.length();
    let dv_size = dv.length();

    // Scale dTol3d to dTolUV in the U and V directions - limit scaled dTolUV values when
    // rDU or rDV are very small (near singularities)
    let scaled_u = if du_size < scaled_zero {
        uv_domain.u_interval().length() / 100.0
    } else {
        tol_3d / du_size
    };
    let scaled_v = if dv_size < scaled_zero {
        uv_domain.v_interval().length() / 100.0
    } else {
        tol_3d / dv_size
    };

    // get directional Tol2d value when [dDirU dDirV] is not the zero vector
    //     otherwise limit Tol2d = Min(dScaledU, dScaledV)
    let size = (uv_dir.x * uv_dir.x + uv_dir.y * uv_dir.y).sqrt();
    Ok(if size < scaled_zero {
        scaled_u.min(scaled_v)
    } else {
        uv_dir.x.abs() / size * scaled_u + uv_dir.y.abs() / size * scaled_v
    })
}

/// `SmTol::MapTo2d(rTol3d, rUV, rSurface)`: [`map_to_2d_dir`] in the direction of
/// the larger first derivative (the smaller UV tolerance).
///
/// # Errors
///
/// Those of [`map_to_2d_dir`].
pub fn map_to_2d(k: &Kernel, tol_3d: f64, uv: Point2, surface: &Surface) -> Result<f64> {
    // evaluate SurfacePt = rSurface(rUVTrimCurve(dParam))
    let (_, du, dv) = first_derivatives_or_zero(k, surface, uv)?;

    // pick the max 1st deriv direction
    let uv_dir = if du.length_squared() > dv.length_squared() {
        Vec2::new(1.0, 0.0)
    } else {
        Vec2::new(0.0, 1.0)
    };

    // pass the call along for Max 1st deriv (yields Min Tol2d value)
    map_to_2d_dir(k, tol_3d, uv, uv_dir, surface)
}

/// `SmTol::MapTo2d(rTol3d, dParam, rTrimCurve, rSurface)` (the result as an
/// `SmTol2d`): for a UV curve, `tol_3d` mapped to the parameter space of `surface` at
/// the curve point `trim_curve(param)` in the curve direction, by [`map_to_2d_dir`]
/// (the curve evaluation's status is ignored, as upstream; a failed evaluation leaves
/// undefined vectors).
///
/// The UV-curve branch (`GetDim() == 2`), the same-surface `SmCrvOnSurf` branch (the
/// curve is a curve on exactly this `surface` object, [`std::ptr::eq`] with its base
/// surface as upstream's `&rSurface == GetBaseSurface()`; its UV curve is evaluated) and
/// the general 3D branch (the point and tangent dropped to the surface with
/// `SmSurface::DropPoint` and `DropVectors`) are ported. A curve on a copy of the surface
/// takes the 3D branch, as upstream's pointer comparison does for a distinct object.
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluations and the drop.
pub fn map_to_2d_on_curve(
    k: &Kernel,
    tol_3d: f64,
    param: f64,
    trim_curve: &Curve,
    surface: &Surface,
) -> Result<f64> {
    // `&rSurface == ((SmCrvOnSurf &)rTrimCurve).GetBaseSurface()`: object identity of the
    // curve's base surface (a reference comparison here: a copy of the surface is
    // another object, as upstream's pointer comparison)
    let own_surface = match trim_curve.kind() {
        CurveKind::CrvOnSurf(c) => std::ptr::eq(core::ptr::from_ref(surface), core::ptr::from_ref(c.surface())),
        _ => false,
    };

    // evaluate SurfacePt = rSurface(rUVTrimCurve(dParam)) for UVTrimCurves and SmCrvOnSurfs
    let mut pd = [Vec3::UNDEF; 2];
    let evaluated = match trim_curve.kind() {
        // (`GetUVCurve()->Evaluate(dParam, 1, TRUE, sPD)`)
        CurveKind::CrvOnSurf(c) if own_surface => c.uv_curve().evaluate(k, param, 1, true, true),
        _ => trim_curve.evaluate(k, param, 1, true, true),
    };
    if let Some(d) = ignored(evaluated)? {
        for (slot, v) in pd.iter_mut().zip(d) {
            *slot = v;
        }
    }
    let [p0, p1] = pd;
    let (uv, uv_dir) = if trim_curve.dim() == 2 || own_surface {
        (Point2::new(p0.x, p0.y), Vec2::new(p1.x, p1.y))
    } else {
        // general 3 dim Curve: drop its point and tangent to the surface's UV space
        // (statuses ignored upstream: the UV stays undefined when the drop fails)
        let drop = ignored(surface.drop_point::<crate::surface::surface::p4::NoObject>(
            k,
            p0,
            &surface.natural_uv_domain_with_nurb(k)?,
            &crate::surface::surface::p5::DropPointOptions::default(),
        ))?;
        let uv = drop.map_or(Point2::UNDEF, |d| d.result_uv);
        let uv_dir = ignored(crate::surface::surface::p7::drop_vectors_at(
            k,
            surface,
            uv,
            Side::Left,
            Side::Left,
            &[p1],
        ))?
        .and_then(|v| v.first().copied())
        .unwrap_or(Vec2::UNDEF);
        (uv, uv_dir)
    };

    // pass the call along
    Ok(tol3d(map_to_2d_dir(k, tol_3d, uv, uv_dir, surface)?))
}

/// `Evaluate1stDerivatives(uv, TRUE, TRUE, ..)` with its status ignored: zero
/// vectors on failure, except [`SolidError::Unported`], which is returned.
fn first_derivatives_or_zero(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
) -> Result<(Point3, Vec3, Vec3)> {
    Ok(
        ignored_surface_result(surface.evaluate_1st_derivatives(k, uv, true, true))?.unwrap_or((
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
        )),
    )
}

/// The tolerances of a new surface cache (`CacheMakeOrValidate`): the size estimate
/// is half the summed distances from the domain midpoint to the domain corners and
/// to the points at `(0.9, 0.1)` and `(0.1, 0.9)`.
///
/// # Errors
///
/// Those of the evaluations.
pub fn cache_tolerances(k: &Kernel, surface: &Surface) -> Result<CacheTolerances> {
    // Get some point positions scattered over the Surface's Natural Domain.
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let p1 = surface.evaluate_point(k, uv_domain.min())?;
    let p_mid = surface.evaluate_point(k, uv_domain.evaluate(0.5, 0.5))?;
    let p_mid2 = surface.evaluate_point(k, uv_domain.evaluate(0.9, 0.1))?;
    let p_mid3 = surface.evaluate_point(k, uv_domain.evaluate(0.1, 0.9))?;
    let p2 = surface.evaluate_point(k, uv_domain.max())?;

    // get an Idea of surface's size.
    let size =
        (p_mid.distance(p1) + p_mid.distance(p2) + p_mid.distance(p_mid2) + p_mid.distance(p_mid3))
            / 2.0;

    // use surface size estimate to set chordHeight tolerance
    let mut chord_height_tol = size / 40.0; // Tessellation CH is 1/40th of estimated surface size
    let mut angle_tol_rad = 20.0 * PI / 180.0; // Angle tolerance of 20 degrees

    // Loosen tolerances on analytic surfaces - they don't need as much subdivision.
    // (GetDegree makes a missing NURB: a lazy extrusion's or cone's 0 is not its degree)
    if surface.degree_with_nurb(k, SurfParamType::U)? <= 2
        && surface.degree_with_nurb(k, SurfParamType::V)? <= 2
    {
        chord_height_tol = size / 15.0;
        angle_tol_rad *= 2.0;
    }
    Ok(CacheTolerances {
        chord_height_tol,
        angle_tol_rad,
    })
}

/// `SmSurface::CacheMakeOrValidate(SM_OC_SURFACE, ..)` building a new cache: the
/// surface's [`SurfaceCache`] over its natural domain with the [`cache_tolerances`],
/// built (`BuildTree()`). `handle` is the surface's handle in the caller's object
/// space.
///
/// # Errors
///
/// Those of the tolerances and of the tree build (upstream then has no cache).
pub fn make_surface_cache<O: Copy + PartialEq>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
) -> Result<SurfaceCache<O>> {
    let tol = cache_tolerances(k, surface)?;

    // construct new SurfaceCache Object
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    // the cache refers to the surface itself upstream (`m_cpSurface`): an exact copy,
    // not `Clone` (the copy constructor, which fixes the knot vectors up again)
    let mut cache = SurfaceCache::new(
        surface.clone_for_evaluation()?,
        uv_domain,
        cache_options(tol),
    );
    cache.set_surface_handle(handle);

    // build the surface subdivision tree
    cache.build_tree(k, false)?;
    Ok(cache)
}

/// `SmSurface::CacheMakeOrValidate(SM_OC_TRIMSRF, ..)` building a new cache: the
/// surface's [`TrimSrfCache`] with the [`cache_tolerances`], its tree built unless
/// the context is doing a Boolean operation (then [`SurfaceCache::get_tree`] builds
/// it on first use).
///
/// # Errors
///
/// Those of the tolerances and of the tree build (upstream then deletes the cache).
pub fn make_trim_srf_cache<O: Copy + PartialEq>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
) -> Result<TrimSrfCache<O>> {
    let tol = cache_tolerances(k, surface)?;

    // construct new SurfaceCache Object
    // the cache refers to the surface itself upstream (`m_cpSurface`): an exact copy,
    // not `Clone` (the copy constructor, which fixes the knot vectors up again)
    let mut cache = TrimSrfCache::new(surface.clone_for_evaluation()?, cache_options(tol));
    cache.base_mut().set_surface_handle(handle);
    trim_srf_cache_tree(k, &mut cache, |c| c.build_tree(k))?;
    // a face surface whose owner is cleared keeps it (SmCacheMgr::AddToObjectCache)
    surface.keep_standalone_trim_cache(&cache)?;
    Ok(cache)
}

/// [`make_trim_srf_cache`] for a surface owned by `face` (`GetFace()`): the tree build
/// creates the face's UV trim curves and implants its boundary
/// ([`TrimSrfCache::build_tree_with_face`]). `surface` is the face's surface (a copy:
/// the face's B-rep is changed through `face` while the cache is built).
///
/// # Errors
///
/// As [`make_trim_srf_cache`], and those of the face reads.
pub fn make_trim_srf_cache_with_face<O: Copy + PartialEq>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
    face: &mut dyn CacheFace<O>,
) -> Result<TrimSrfCache<O>> {
    let tol = cache_tolerances(k, surface)?;

    // construct new SurfaceCache Object
    let mut cache = TrimSrfCache::new(surface.clone_for_evaluation()?, cache_options(tol));
    cache.base_mut().set_surface_handle(handle);
    if let Some(owner) = surface.face()? {
        cache.bind_face(owner, face.face(), face.zone_tol_3d(k, face.face())?)?;
    }
    trim_srf_cache_tree(k, &mut cache, |c| c.build_tree_with_face(k, face))?;
    Ok(cache)
}

/// `smsurf_GetSurfaceCache` of a surface owned by `face`: its trimmed surface cache
/// ([`make_trim_srf_cache_with_face`]), else its surface cache, built fresh and
/// wrapped as it is ([`TrimSrfCache::from_base`]: no trimmed cache state, so the face
/// classification does not consult it, as upstream finds no trimmed cache then).
///
/// # Errors
///
/// As [`get_surface_cache`].
pub fn get_surface_cache_with_face<O: Copy + PartialEq>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
    face: &mut dyn CacheFace<O>,
) -> Result<TrimSrfCache<O>> {
    // if possible - get or make TrimSrfCache
    match ignored_trim_cache_result(make_trim_srf_cache_with_face(k, surface, handle, face))? {
        Some(c) => Ok(c),
        // else - get or make SurfaceCache
        None => Ok(TrimSrfCache::from_base(make_surface_cache(
            k, surface, handle,
        )?)),
    }
}

/// `smsurf_GetSurfaceCache` of a surface without face (`GetFace()` is `NULL`): its
/// trimmed surface cache built standalone ([`make_trim_srf_cache`]), else its surface
/// cache wrapped as one, as [`get_surface_cache_with_face`] wraps it.
///
/// # Errors
///
/// As [`get_surface_cache_with_face`].
pub fn get_trim_surface_cache<O: Copy + PartialEq>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
) -> Result<TrimSrfCache<O>> {
    // if possible - get or make TrimSrfCache
    match ignored_trim_cache_result(make_trim_srf_cache(k, surface, handle))? {
        Some(c) => Ok(c),
        // else - get or make SurfaceCache
        None => Ok(TrimSrfCache::from_base(make_surface_cache(
            k, surface, handle,
        )?)),
    }
}

/// `smsurf_GetSurfaceCache`: the surface's trimmed surface cache, else its surface
/// cache, built fresh.
///
/// # Errors
///
/// Those of [`make_surface_cache`] when both fail; [`SolidError::Unported`] from
/// either.
pub fn get_surface_cache<O: Copy + PartialEq>(
    k: &Kernel,
    surface: &Surface,
    handle: Option<O>,
) -> Result<SurfaceCache<O>> {
    // if possible - get or make TrimSrfCache
    match ignored_surface_result(make_trim_srf_cache(k, surface, handle))? {
        Some(c) => Ok(c.into_base()),
        // else - get or make SurfaceCache
        None => make_surface_cache(k, surface, handle),
    }
}

// ---- the SmSurface members of this unit ---------------------------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part4: Sized {
    fn evaluate_1st_derivatives(
        &self,
        k: &Kernel,
        uv: Point2,
        u_from_left: bool,
        v_from_left: bool,
    ) -> Result<(Point3, Vec3, Vec3)>;
    fn evaluate_2nd_derivatives(
        &self,
        k: &Kernel,
        uv: Point2,
        u_from_left: bool,
        v_from_left: bool,
    ) -> Result<[Vec3; 6]>;
    fn evaluate_step(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_step_ignoring_status(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Option<Vec<Vec<Vec3>>>>;
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn compute_param_direction(&self, k: &Kernel, uv: Point2, vec: Vec3) -> Result<Vec2>;
    fn evaluate_directional_derivs(
        &self,
        k: &Kernel,
        uv: Point2,
        uv_dir: Vec2,
        highest_deriv: usize,
        u_from_left: bool,
        v_from_left: bool,
    ) -> Result<Vec<Vec3>>;
    fn domain_with_continuity(
        &self,
        k: &Kernel,
        min_continuity: ContinuityType,
        uv: Point2,
        uv_vector: Vec2,
    ) -> Result<Extent2d>;
    fn domain_with_continuity_from_cache<O: Copy + PartialEq>(
        &self,
        k: &Kernel,
        min_continuity: ContinuityType,
        uv: Point2,
        uv_vector: Vec2,
        cache: &SurfaceCache<O>,
    ) -> Result<Extent2d>;
    fn domain_with_continuity_using(
        &self,
        k: &Kernel,
        min_continuity: ContinuityType,
        uv: Point2,
        uv_vector: Vec2,
        conts: &SurfaceContinuities,
    ) -> Result<Extent2d>;
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
    ) -> Result<SurfaceBoxes>;
    fn certified_net(&self, k: &Kernel) -> Result<Option<Cow<'_, BSplineSurface>>>;
    fn calculate_bounding_box_with_guesses(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
        pseudo_guess: Option<&PseudoBox>,
        polar_guess: Option<&PolarBox>,
    ) -> Result<SurfaceBoxes>;
    fn natural_uv_domain_with_nurb_itself(&self, k: &Kernel) -> Result<Extent2d>;
    fn step_uv_domain_with_nurb(&self, k: &Kernel) -> Result<Extent2d>;
    fn step_uv_domain_with_nurb_at(&self, k: &Kernel, depth: usize) -> Result<Extent2d>;
    fn natural_uv_domain_with_nurb_at(&self, k: &Kernel, depth: usize) -> Result<Extent2d>;
    fn stand_in_key_domain(&self, k: &Kernel) -> Result<Extent2d>;
    fn analytic_base_with_nurb(&self, k: &Kernel) -> Result<&BSplineSurface>;
    fn base_calculate_bounding_box(
        &self,
        k: &Kernel,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
    ) -> Result<SurfaceBoxes>;
    fn approximate_size(&self, k: &Kernel, domain: Option<&Extent2d>) -> Result<Vec2>;
    fn is_periodic(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        surf_param: SurfParamType,
    ) -> Result<bool>;
    fn is_on_boundary(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        uv_point: Point2,
        tol_3d: Option<f64>,
    ) -> Result<(bool, SurfParamType, Option<f64>, Option<f64>)>;
    fn is_in_domain(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        uv_point: Point2,
        tol_3d: Option<f64>,
    ) -> Result<bool>;
    fn snap_to_knots(
        &self,
        k: &Kernel,
        uv_original: Point2,
        uv_snap_tolerance: f64,
    ) -> Result<Point2>;
}

impl SurfaceInGeometry8Part4 for Surface {
    /// The point and first derivatives at `uv` with non-zero tangents
    /// (`Evaluate1stDerivatives`).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::evaluate`].
    fn evaluate_1st_derivatives(
        &self,
        k: &Kernel,
        uv: Point2,
        u_from_left: bool,
        v_from_left: bool,
    ) -> Result<(Point3, Vec3, Vec3)> {
        evaluate_1st_derivatives(k, self, uv, side(u_from_left), side(v_from_left))
    }

    /// The point, first and second derivatives at `uv` with non-zero tangents
    /// (`Evaluate2ndDerivatives`): `[P, Du, Dv, Duv, Duu, Dvv]`.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::evaluate`].
    fn evaluate_2nd_derivatives(
        &self,
        k: &Kernel,
        uv: Point2,
        u_from_left: bool,
        v_from_left: bool,
    ) -> Result<[Vec3; 6]> {
        let d = evaluate_2nd_derivatives(k, self, uv, side(u_from_left), side(v_from_left))?;
        Ok([d.point, d.du, d.dv, d.duv, d.duu, d.dvv])
    }

    /// The derivatives at `uv` in the STEP parameterisation (`EvaluateSTEP`): the
    /// curve bounded surface's basis surface, else the base default, [`Surface::evaluate`]
    /// with non-zero tangents (`flags.non_zero_tangents` is not used).
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn evaluate_step(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.check_evaluation_copy_depth(0)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::CurveBounded(s) => {
                s.basis()
                    .evaluate_step(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            // the SmSurfOfRevolution override (the side and half flags are not used)
            SurfaceKind::Cone(s) => Ok(s
                .evaluate_step(uv, highest_u_deriv, highest_v_deriv)?
                .chunks(highest_v_deriv + 1)
                .map(<[Vec3]>::to_vec)
                .collect()),
            // the SmSphere override (the side and half flags are not used)
            SurfaceKind::Sphere(s) => Ok(s
                .evaluate_step(uv, highest_u_deriv, highest_v_deriv)?
                .chunks(highest_v_deriv + 1)
                .map(<[Vec3]>::to_vec)
                .collect()),
            SurfaceKind::SurfOfRevolution(s) => {
                let d = s.evaluate_step_at(k, uv, highest_u_deriv, highest_v_deriv)?;
                Ok(d.chunks(highest_v_deriv + 1)
                    .map(<[Vec3]>::to_vec)
                    .collect())
            }
            // the SmSurfOfExtrusion override (the side and half flags are not used)
            SurfaceKind::SurfOfExtrusion(s) => Ok(s
                .evaluate_step(k, uv, highest_u_deriv, highest_v_deriv)?
                .chunks(highest_v_deriv + 1)
                .map(<[Vec3]>::to_vec)
                .collect()),
            // the SmTorus override (the side and half flags are not used)
            SurfaceKind::Torus(s) => Ok(s
                .evaluate_step(uv, highest_u_deriv, highest_v_deriv)?
                .chunks(highest_v_deriv + 1)
                .map(<[Vec3]>::to_vec)
                .collect()),
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => {
                // pass the call along
                self.evaluate(
                    k,
                    uv,
                    highest_u_deriv,
                    highest_v_deriv,
                    EvaluateFlags {
                        non_zero_tangents: true,
                        ..flags
                    },
                )
            }
        }
    }

    /// [`Surface::evaluate_step`] for a caller that ignores its status: the derivative
    /// array it leaves, `None` when it fails before writing it. A curve bounded surface
    /// passes the caller's array on to its basis surface; the `SmSurfOfRevolution`
    /// override fails before writing; the base default is
    /// [`Surface::evaluate_ignoring_status`] with non-zero tangents.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::evaluate_ignoring_status`]; [`SolidError::Unported`].
    fn evaluate_step_ignoring_status(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Option<Vec<Vec<Vec3>>>> {
        match self.kind() {
            SurfaceKind::CurveBounded(s) => s.basis().evaluate_step_ignoring_status(
                k,
                uv,
                highest_u_deriv,
                highest_v_deriv,
                flags,
            ),
            SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_) => {
                ignored(self.evaluate_step(k, uv, highest_u_deriv, highest_v_deriv, flags))
            }
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => self.evaluate_ignoring_status(
                k,
                uv,
                highest_u_deriv,
                highest_v_deriv,
                EvaluateFlags {
                    non_zero_tangents: true,
                    ..flags
                },
            ),
        }
    }

    /// The point at `uv` in the STEP parameterisation (`EvaluateSTEPPoint`): the curve
    /// bounded surface's basis surface, else [`Surface::evaluate_point`].
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        self.check_evaluation_copy_depth(0)?;
        match self.kind_with_nurb(k)? {
            SurfaceKind::CurveBounded(s) => s.basis().evaluate_step_point(k, uv),
            SurfaceKind::Cone(s) => s.evaluate_step_point(uv),
            SurfaceKind::Sphere(s) => s.evaluate_step_point(uv),
            SurfaceKind::Torus(s) => s.evaluate_step_point(uv),
            SurfaceKind::SurfOfRevolution(s) => s.evaluate_step_point_at(k, uv),
            SurfaceKind::SurfOfExtrusion(s) => s.evaluate_step_point(k, uv),
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_) => self.evaluate_point(k, uv),
        }
    }

    /// The derivatives at `uv` without zero-tangent adjustments (`EvaluateSimple`):
    /// the B-spline's and the plane's overrides, the curve bounded surface's basis
    /// surface, else the base default, [`Surface::evaluate`] with exact tangents.
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn evaluate_simple(
        &self,
        k: &Kernel,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.check_evaluation_copy_depth(0)?;
        match self.kind() {
            SurfaceKind::BSpline(s) => s.evaluate_simple(
                uv,
                highest_u_deriv,
                highest_v_deriv,
                flags.u_side == Side::Left,
                flags.v_side == Side::Left,
                flags.only_upper_half,
            ),
            SurfaceKind::ProceduralBlend(s) => {
                s.evaluate_simple(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::BallPatch(s) => s.net().evaluate_simple(
                uv,
                highest_u_deriv,
                highest_v_deriv,
                flags.u_side == Side::Left,
                flags.v_side == Side::Left,
                flags.only_upper_half,
            ),
            // inherited from SmBSplineSurface, which reads m_pNurb: upstream's analytic
            // surfaces always hold one (the port makes it on demand, kind_with_nurb)
            SurfaceKind::Cone(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_) => self.analytic_base_with_nurb(k)?.evaluate_simple(
                uv,
                highest_u_deriv,
                highest_v_deriv,
                flags.u_side == Side::Left,
                flags.v_side == Side::Left,
                flags.only_upper_half,
            ),
            SurfaceKind::Plane(s) => {
                s.evaluate_simple(uv, highest_u_deriv, highest_v_deriv, flags.only_upper_half)
            }
            SurfaceKind::CurveBounded(s) => {
                s.basis()
                    .evaluate_simple(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::OffsetSurface(s) => {
                s.evaluate_simple(k, uv, highest_u_deriv, highest_v_deriv, flags)
            }
            SurfaceKind::SrfInVolume(s) => s.evaluate_simple(
                k,
                uv,
                highest_u_deriv,
                highest_v_deriv,
                flags.u_side,
                flags.v_side,
                flags.only_upper_half,
            ),
            SurfaceKind::Step(_) => {
                // pass the call along
                self.evaluate(
                    k,
                    uv,
                    highest_u_deriv,
                    highest_v_deriv,
                    EvaluateFlags {
                        non_zero_tangents: false,
                        ..flags
                    },
                )
            }
        }
    }

    /// The UV direction that the tangent plane maps onto `vec` (its projection) at
    /// `uv` (`ComputeParamDirection`; not unitised). Outside the domain the point is
    /// clamped for the check unless out-of-bounds evaluation is enabled, but the
    /// evaluation uses `uv` as given (as upstream).
    ///
    /// # Errors
    ///
    /// Those of the evaluation; those of [`vec_lin_comb_two_vectors`] (parallel first
    /// derivatives).
    fn compute_param_direction(&self, k: &Kernel, uv: Point2, vec: Vec3) -> Result<Vec2> {
        // clamp input when outOfBounds evals are disabled (the clamped point is only
        // checked; it always lies in the domain)
        let _domain = self.natural_uv_domain_with_nurb(k)?;

        // surface eval (status ignored upstream; passed on as the fork does, WR-663,
        // tangency-labs/smlib 21dcf69)
        let derivs = first_block(&self.evaluate(k, uv, 1, 1, upper_flags(false))?);

        // decompose the projection of crVec onto the tangent plane into Du and Dv
        // components
        vec_lin_comb_two_vectors(derivs[1][0], derivs[0][1], vec)
    }

    /// The position and the directional derivatives up to `highest_deriv` (at most 3)
    /// in the UV direction `uv_dir` (unitised) at `uv`
    /// (`EvaluateDirectionalDerivs`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `highest_deriv > 3`; those of the evaluation and of
    /// [`directional_derivs`].
    fn evaluate_directional_derivs(
        &self,
        k: &Kernel,
        uv: Point2,
        uv_dir: Vec2,
        highest_deriv: usize,
        u_from_left: bool,
        v_from_left: bool,
    ) -> Result<Vec<Vec3>> {
        evaluate_directional_derivs(
            k,
            self,
            uv,
            uv_dir,
            highest_deriv,
            side(u_from_left),
            side(v_from_left),
        )
    }

    /// The domain around `uv` that is at least `min_continuity` continuous
    /// (`GetDomainWithContinuity`): the STEP surface's override, else the base body,
    /// which shrinks the natural domain to the knots of lower continuity around `uv`,
    /// using `uv_vector` to pick a side at a discontinuity. The continuities are the
    /// surface's own ([`Surface::continuities`]); upstream reads its cache's arrays,
    /// which are empty until that cache's tree is built, so its answer off the natural
    /// domain depends on what ran before. No cache is made here.
    ///
    /// Off the natural domain in a direction (not upstream, #20239), the answer in that
    /// direction is the span next to `uv`: from the end knot on `uv`'s side to the
    /// nearest knot of lower continuity (or the other end knot). Upstream picked the
    /// end from `uv_vector`'s component, so its answer changed with the vector's length
    /// and could collapse to zero width.
    ///
    /// A curve-bounded surface answers for its basis (not upstream, whose
    /// `SmCurveBoundedSurface` does not override `GetKnots` and so leaves an
    /// uninitialised domain, WR-663). That is exact: the kind holds only its basis, its
    /// boundary curves and `implicit_outer` (`curve_bounded_surface.rs` 114-123); every
    /// evaluator passes `uv` to the basis unchanged (`evaluate`, `evaluate_point`,
    /// `evaluate_normal`, `evaluate_step`, ..., `curve_bounded_surface.rs` 325-488); its
    /// natural domain is the basis's (`curve_bounded_surface.rs` 316-318, dispatched at
    /// `p2.rs` 2323); and every edit that would reparameterise it is refused for the
    /// kind (`base_edit` / `base_split_at` in `p2.rs`: `reverse` 3343, `reparameterize`
    /// 3438, `swap_uv` 3525, `transform` 3705, `trim_with_domain` 3748, `split_at`
    /// 3837). So its continuity domain
    /// around `uv` is the basis's. No other query of the kind changes (its knots stay
    /// the base error).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::continuities`] (among them the knot queries, which upstream
    /// ignores: a cache with its tree has the arrays, and `GetKnots` cannot then fail;
    /// one without the tree has none, and the fork answers an uninitialised domain when
    /// `GetKnots` fails, WR-663) and `InvalidInput` for an unknown knot position.
    fn domain_with_continuity(
        &self,
        k: &Kernel,
        min_continuity: ContinuityType,
        uv: Point2,
        uv_vector: Vec2,
    ) -> Result<Extent2d> {
        // (before the STEP test: a basis can be a STEP surface)
        let surface = self.geometry();
        if let SurfaceKind::Step(s) = surface.kind() {
            return s.domain_with_continuity();
        }
        let conts = surface.continuities(k)?;
        surface.domain_with_continuity_using(k, min_continuity, uv, uv_vector, &conts)
    }

    /// [`Surface::domain_with_continuity`] for a caller holding the surface's cache
    /// (`DomainWithContinuity`): upstream's `smsurf_GetSurfaceCache(this)` returns the
    /// one cache of the surface, whose arrays it reads. Here the continuities are those
    /// of the cache's surface (an exact copy of this one), whatever the cache's state;
    /// for a curve-bounded surface, those of its basis, which answers (as
    /// [`Surface::domain_with_continuity`]).
    ///
    /// # Errors
    ///
    /// As [`Surface::domain_with_continuity`].
    fn domain_with_continuity_from_cache<O: Copy + PartialEq>(
        &self,
        k: &Kernel,
        min_continuity: ContinuityType,
        uv: Point2,
        uv_vector: Vec2,
        cache: &SurfaceCache<O>,
    ) -> Result<Extent2d> {
        // (before the STEP test: a basis can be a STEP surface)
        let surface = self.geometry();
        if let SurfaceKind::Step(s) = surface.kind() {
            return s.domain_with_continuity();
        }
        let conts = if matches!(self.kind(), SurfaceKind::CurveBounded(_)) {
            // (the basis's own: the cache's surface is the curve-bounded copy)
            surface.continuities(k)?
        } else {
            cache.surface().continuities(k)?
        };
        surface.domain_with_continuity_using(k, min_continuity, uv, uv_vector, &conts)
    }

    fn domain_with_continuity_using(
        &self,
        k: &Kernel,
        min_continuity: ContinuityType,
        uv: Point2,
        uv_vector: Vec2,
        conts: &SurfaceContinuities,
    ) -> Result<Extent2d> {
        // Start out with natural domain and then shrink it if needed
        let ret_domain = self.natural_uv_domain_with_nurb(k)?;
        let mut min = ret_domain.min();
        let mut max = ret_domain.max();

        let mut vec = uv_vector;
        if vec.x.abs() < EFF_ZERO * 1000.00 {
            vec.x = 0.0;
        }
        if vec.y.abs() < EFF_ZERO * 1000.00 {
            vec.y = 0.0;
        }

        // For each dimension
        {
            // (the continuities have the knots: no failure left for the fork's
            // uninitialised domain, WR-663)
            let knots = self.knots_with_nurb(k, SurfParamType::U, None)?.0;
            let u_conts = &conts.u;
            let n = u_conts.len();
            for (i, &cont) in u_conts.iter().enumerate() {
                if (cont as i32) < (min_continuity as i32) {
                    let ki = knot_at(&knots, i)?;
                    // (WR-20239: upstream compares `sVec.x`, a direction component,
                    // with the knot; the start point's parameter is compared here)
                    if i == 0 && uv.x < ki {
                        min.x = ki;
                    } else if i == n - 1 && uv.x > ki {
                        max.x = ki;
                    } else if (ki - uv.x).abs() < EFF_ZERO_SQRT {
                        if vec.x <= 0.0 && i > 0 {
                            // Right boundary
                            max.x = ki;
                            break;
                        }
                        // Left boundary
                        if i + 1 == knots.len() {
                            max.x = ki;
                        } else {
                            min.x = ki;
                        }
                    } else if ki < uv.x {
                        // Move up minimum
                        min.x = ki;
                    } else {
                        // dKnots[i] > crUV.x
                        max.x = ki;
                        break;
                    }
                }
            }
        }

        {
            let knots = self.knots_with_nurb(k, SurfParamType::V, None)?.0;
            let v_conts = &conts.v;
            let n = v_conts.len();
            for (j, &cont) in v_conts.iter().enumerate() {
                if (cont as i32) < (min_continuity as i32) {
                    let kj = knot_at(&knots, j)?;
                    // (WR-20239: as for u, the start point's parameter, not `sVec.y`)
                    if j == 0 && uv.y < kj {
                        min.y = kj;
                    } else if j == n - 1 && uv.y > kj {
                        max.y = kj;
                    } else if (kj - uv.y).abs() < EFF_ZERO_SQRT {
                        // (upstream tests the unfiltered vector here)
                        if uv_vector.y <= 0.0 && j > 0 {
                            // Right boundary
                            max.y = kj;
                            break;
                        }
                        // Left boundary
                        if j + 1 == knots.len() {
                            max.y = kj;
                        } else {
                            min.y = kj;
                        }
                    } else if kj < uv.y {
                        // Move up minimum
                        min.y = kj;
                    } else {
                        // dKnots[j] > crUV.y
                        max.y = kj;
                        break;
                    }
                }
            }
        }

        Ok(Extent2d::from_points(min, max))
    }

    /// The bounding boxes of the whole surface from its surface cache's top node
    /// (`CalculateBoundingBox`): the B-spline override for B-splines and planes, else
    /// the base body. `want` selects the boxes (`[normal, pseudo, polar]`); with
    /// `expand_pos_boxes_by_zone_tol_3d` the normal and pseudo boxes grow by a
    /// twentieth of the top box's bounding sphere radius. `uv_domain` and the basis
    /// guesses are not used by the base body.
    ///
    /// # Errors
    ///
    /// Those of the surface cache and of the polar box; [`SolidError::Unported`]:
    /// `SmFace::GetTolerance` (`topology.face_p2`) when a B-spline or plane with a
    /// face expands its boxes and the face's tolerance is not cached on the surface
    /// ([`Surface::owner_zone_tol_3d`]).
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
    ) -> Result<SurfaceBoxes> {
        self.calculate_bounding_box_with_guesses(
            k,
            uv_domain,
            want,
            expand_pos_boxes_by_zone_tol_3d,
            None,
            None,
        )
    }

    /// The net the surface is evaluated on, for the kinds whose net is the surface: a
    /// B-spline's own, or the NURB of a cone, sphere, torus, surface of revolution or
    /// surface of extrusion, made when missing; `None` for every other kind (not upstream;
    /// the one list of these kinds, read by [`Surface::certified_bounding_box`] and the
    /// certified line solve, [`super::certified_line`]). A B-spline whose net is a fitted
    /// approximation of a definition ([`Surface::net_is_fitted`]: a swept wall, or an
    /// evaluation copy of one) is evaluated on its net too, which is then not the surface:
    /// the line solve refuses it there.
    ///
    /// # Errors
    ///
    /// Those of making a missing NURB.
    fn certified_net(&self, k: &Kernel) -> Result<Option<Cow<'_, BSplineSurface>>> {
        Ok(match self.kind() {
            SurfaceKind::BSpline(s) => Some(Cow::Borrowed(s)),
            SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::SurfOfRevolution(_) => {
                Some(Cow::Borrowed(self.analytic_base_with_nurb(k)?))
            }
            SurfaceKind::SurfOfExtrusion(_) => Some(self.extrusion_base_with_nurb(k)?),
            _ => None,
        })
    }

    /// [`Surface::calculate_bounding_box`] with upstream's optional basis guesses
    /// (`pOptPseudoBasisGuess`, `pOptPolarBasisGuess`): the B-spline override uses them,
    /// an offset surface passes them to its base surface, the base body ignores them.
    ///
    /// # Errors
    ///
    /// As [`Surface::calculate_bounding_box`].
    fn calculate_bounding_box_with_guesses(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
        pseudo_guess: Option<&PseudoBox>,
        polar_guess: Option<&PolarBox>,
    ) -> Result<SurfaceBoxes> {
        match self.kind() {
            // (SmSurfOfRevolution inherits the B-spline override)
            SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_) => {
                // the B-spline override expands by its face's tolerance (GetFace()):
                // the owner is held here, not by the B-spline, so the face's cached
                // tolerance is passed down (the GetBrep() arm is reached only without
                // a face, where a surface's GetBrep is null: SM_ZONE_TOL_3D)
                let expand_tolerance = if expand_pos_boxes_by_zone_tol_3d && (want[0] || want[1]) {
                    self.face_zone_tol_3d()?
                } else {
                    None
                };
                let req = crate::nurbs::b_spline_surface::BoundingBoxRequest {
                    normal: want[0],
                    pseudo: want[1],
                    polar: want[2],
                    pseudo_guess,
                    polar_guess,
                    expand_by_zone_tol: expand_pos_boxes_by_zone_tol_3d,
                    expand_tolerance,
                };
                let r = match self.kind() {
                    SurfaceKind::BSpline(s) => s.calculate_bounding_box(k, uv_domain, &req)?,
                    SurfaceKind::Plane(p) => plane_bounding_box(k, p, uv_domain, &req)?,
                    // SmProceduralBlend::CalculateBoundingBox: the net's boxes grown by the
                    // bound, so they hold the definition's points; the analytic polar box
                    // takes the blend's own (virtual) EvaluateNormal
                    SurfaceKind::ProceduralBlend(pb) => {
                        pb.calculate_bounding_box(k, uv_domain, &req, self)?
                    }
                    // (the fork's SmBallPatch inherits SmBSplineSurface's, run for the patch)
                    SurfaceKind::BallPatch(bp) => {
                        bp.net()
                            .calculate_bounding_box_of(k, uv_domain, &req, Some(self))?
                    }
                    // (SmBSplineSurface::CalculateBoundingBox reads the NURB through
                    // GetOrCreateGwNurbPointer, which makes a missing one)
                    _ => self.analytic_base_with_nurb(k)?.calculate_bounding_box_of(
                        k,
                        uv_domain,
                        &req,
                        Some(self),
                    )?,
                };
                Ok(SurfaceBoxes {
                    normal_box: r.normal,
                    pseudo_box: r.pseudo,
                    polar_box: r.polar,
                })
            }
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) | SurfaceKind::SrfInVolume(_) => {
                self.base_calculate_bounding_box(k, want, expand_pos_boxes_by_zone_tol_3d)
            }
            // (the basis guesses are passed along to the base surface's boxes)
            SurfaceKind::OffsetSurface(s) => s.calculate_bounding_box_with(
                k,
                self,
                uv_domain,
                want,
                expand_pos_boxes_by_zone_tol_3d,
                |base| {
                    base.calculate_bounding_box_with_guesses(
                        k,
                        uv_domain,
                        [true, true, true],
                        expand_pos_boxes_by_zone_tol_3d,
                        pseudo_guess,
                        polar_guess,
                    )
                },
            ),
        }
    }

    /// [`Surface::natural_uv_domain_if_built`] as upstream's `GetNaturalUVDomain`, which makes a
    /// missing NURB (`GetOrCreateGwNurbPointer`): a lazy cone, sphere, torus or surface
    /// of revolution reads the domain of the NURB its `MakeNurb` gives
    /// ([`Surface::kind_with_nurb`]), where [`Surface::natural_uv_domain_if_built`] answers the
    /// NURB-less base's empty domain; an offset surface reads its base's (or extended
    /// surface's) the same way ([`OffsetSurface::natural_uv_domain_with_nurb`]), and so
    /// does a lazy surface of extrusion (`SmSurfOfExtrusion` does not override
    /// `GetNaturalUVDomain`: its made NURB's domain, whatever the generator's kind).
    /// A curve bounded surface and a surface in a volume pass the call to their basis /
    /// base surface, and a STEP surface answers its base's STEP domain
    /// ([`Surface::step_uv_domain_with_nurb`]), so a lazy analytic under them is made
    /// as upstream's virtual calls make it. Every other kind answers as
    /// [`Surface::natural_uv_domain_if_built`].
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the make; `InvalidInput` for a curve bounded, STEP
    /// or volume chain deeper than [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
    fn natural_uv_domain_with_nurb_itself(&self, k: &Kernel) -> Result<Extent2d> {
        self.natural_uv_domain_with_nurb_at(k, 0)
    }

    /// [`Surface::step_uv_domain`] as upstream's `GetSTEPUVDomain`, whose base default
    /// is the virtual `GetNaturalUVDomain` ([`Surface::natural_uv_domain_with_nurb`]):
    /// the kinds with their own STEP domain answer it, a surface in a volume its base's,
    /// the others their natural domain with a lazy NURB made.
    ///
    /// # Errors
    ///
    /// As [`Surface::natural_uv_domain_with_nurb`].
    fn step_uv_domain_with_nurb(&self, k: &Kernel) -> Result<Extent2d> {
        self.step_uv_domain_with_nurb_at(k, 0)
    }

    /// [`Surface::step_uv_domain_with_nurb`] at chain depth `depth`.
    fn step_uv_domain_with_nurb_at(&self, k: &Kernel, depth: usize) -> Result<Extent2d> {
        Ok(match self.kind() {
            SurfaceKind::Plane(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_) => self.step_uv_domain(),
            SurfaceKind::SrfInVolume(s) => s.surface().step_uv_domain_with_nurb_at(
                k,
                nesting_depth(depth, "surface::surface::p1::step_uv_domain_with_nurb")?,
            )?,
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_) => self.natural_uv_domain_with_nurb_at(k, depth)?,
        })
    }

    /// [`Surface::natural_uv_domain_with_nurb`] at chain depth `depth`.
    fn natural_uv_domain_with_nurb_at(&self, k: &Kernel, depth: usize) -> Result<Extent2d> {
        const OP: &str = "surface::surface::p1::natural_uv_domain_with_nurb";
        Ok(match self.kind_with_nurb(k)? {
            SurfaceKind::CurveBounded(s) => s
                .basis()
                .natural_uv_domain_with_nurb_at(k, nesting_depth(depth, OP)?)?,
            SurfaceKind::SrfInVolume(s) => s
                .surface()
                .natural_uv_domain_with_nurb_at(k, nesting_depth(depth, OP)?)?,
            SurfaceKind::Step(s) => match s.surface() {
                Some(base) => base.step_uv_domain_with_nurb_at(k, nesting_depth(depth, OP)?)?,
                None => s.natural_uv_domain(),
            },
            SurfaceKind::Cone(s) => s.rev().base().natural_uv_domain(),
            SurfaceKind::SurfOfRevolution(s) => s.base().natural_uv_domain(),
            SurfaceKind::Sphere(s) => s.base().base().natural_uv_domain(),
            SurfaceKind::Torus(s) => s.base().base().natural_uv_domain(),
            SurfaceKind::OffsetSurface(s) => s.natural_uv_domain_with_nurb(k)?,
            // (the made kind: its base holds the NURB unless the make failed)
            SurfaceKind::SurfOfExtrusion(s) => s.natural_uv_domain_for_query(),
            // (the other kinds are never lazy)
            _ => self.natural_uv_domain_if_built(),
        })
    }

    /// [`Surface::natural_uv_domain_with_nurb`] for the port's stand-in object key of
    /// this surface (where upstream names `this` in a solution, and reads its natural
    /// domain only if and when it compares objects): a lazy plane's, cone's, sphere's,
    /// torus's or surface of revolution's domain is read from a NURB made on a copy, so
    /// taking the key does not make and keep the surface's NURB ahead of upstream (a
    /// solver built next tests whether the surface has one).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::natural_uv_domain_with_nurb`].
    fn stand_in_key_domain(&self, k: &Kernel) -> Result<Extent2d> {
        match self.kind() {
            SurfaceKind::Plane(p) => Ok(p.natural_uv_domain_without_keeping()),
            _ => match self.revolution_natural_uv_domain_without_keeping(k)? {
                Some(domain) => Ok(domain),
                None => self.natural_uv_domain_with_nurb(k),
            },
        }
    }

    /// The B-spline part of an analytic kind with its NURB (`GetOrCreateGwNurbPointer`
    /// from a `const` method: [`Surface::kind_with_nurb`], which makes a missing NURB
    /// once and keeps it on the surface).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a kind that is not analytic;
    /// [`SolidError::Unported`] from the make.
    fn analytic_base_with_nurb(&self, k: &Kernel) -> Result<&BSplineSurface> {
        Ok(match self.kind_with_nurb(k)? {
            SurfaceKind::Cone(s) => s.rev().base(),
            SurfaceKind::Sphere(s) => s.base().base(),
            SurfaceKind::Torus(s) => s.base().base(),
            SurfaceKind::SurfOfRevolution(s) => s.base(),
            SurfaceKind::SurfOfExtrusion(s) => s.base(),
            _ => return unreachable_kind(),
        })
    }

    /// The base body of [`Surface::calculate_bounding_box`].
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when no surface cache can be made (upstream's `NER` on
    /// `smsurf_GetSurfaceCache`; [`SolidError::Unported`] from it passes through); those
    /// of the polar box; `SM_ERR_NULL_POINTER` (`InvalidInput`) for a top node without
    /// surface data.
    fn base_calculate_bounding_box(
        &self,
        k: &Kernel,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
    ) -> Result<SurfaceBoxes> {
        // a polar box asks the cache's top node for it, whose build asks this
        // surface's CalculateBoundingBox again: upstream recurses without bound when
        // that is this base body (curve-bounded and STEP surfaces), or for an offset
        // surface whose natural (extended) domain reaches past its base domain (its
        // override then runs this body again for the nodes outside)
        let recurses = match self.kind() {
            SurfaceKind::OffsetSurface(s) => !self
                .natural_uv_domain_with_nurb(k)?
                .is_contained_by(&s.base_surface().natural_uv_domain_with_nurb(k)?, EFF_ZERO),
            _ => true,
        };
        if want[2] && recurses {
            return Err(SolidError::invalid_input(OP_BOX, POLAR_RECURSION));
        }

        // get or create SurfaceCache with Subdivision Tree containing Bounding boxes
        // (smsurf_GetSurfaceCache returns NULL when no cache can be made: NER)
        let mut cache = match get_surface_cache::<()>(k, self, None) {
            Ok(cache) => cache,
            Err(e)
                if e.is_unported_or_cancelled()
                    || matches!(e, SolidError::PreparationRequired { .. }) =>
            {
                return Err(e);
            }
            Err(e) => {
                return Err(super::p7::chained(
                    OP_BOX,
                    SurfaceFailure::SurfaceCacheNotBuilt,
                    e,
                ))
            }
        };
        let top = cache
            .get_tree(k)?
            .top_node()
            .ok_or(SolidError::invalid_input(
                OP_BOX,
                "surface tree without top node",
            ))?;
        let (bbox, aux_type) = {
            let tree = cache.get_tree(k)?;
            let node = tree.node(top)?;
            (node.bbox, node.aux_type)
        };
        let mut out = SurfaceBoxes::default();

        // set the normal box = cached normal box increased by a small amount
        if want[0] {
            let mut normal_box = bbox;
            // Expand it a little just to be safe
            if expand_pos_boxes_by_zone_tol_3d {
                let radius = normal_box.sphere_bound().radius;
                normal_box.expand_absolute(radius / 20.0);
            }
            out.normal_box = Some(normal_box);
        }

        // set the psuedo box = cached pseudo box increased by a small amount
        if want[1] {
            if aux_type == AuxDataType::BezierSurface {
                let mut pseudo = *cache.patch(top)?.pseudo_box();
                if expand_pos_boxes_by_zone_tol_3d {
                    let radius = bbox.sphere_bound().radius;
                    pseudo.expand_absolute(radius / 20.0);
                }
                out.pseudo_box = Some(pseudo);
            } else {
                let min_point = bbox.min();
                let max_point = bbox.max();
                let mut pseudo = PseudoBox::new();
                pseudo.set_basis(
                    Vec3::new(1.0, 0.0, 0.0),
                    Vec3::new(0.0, 1.0, 0.0),
                    Vec3::new(0.0, 0.0, 1.0),
                )?;
                pseudo.set_intervals(
                    Extent1d::from_min_max(min_point.x, max_point.x),
                    Extent1d::from_min_max(min_point.y, max_point.y),
                    Extent1d::from_min_max(min_point.z, max_point.z),
                );
                out.pseudo_box = Some(pseudo);
            }
        }

        // set the polar box = cached polar box increased by a small amount
        if want[2] {
            out.polar_box = Some(cache.polar_box(k, top)?);
        }
        Ok(out)
    }

    /// The approximate lengths of the mid iso curves (`ApproximateSize`): `x` the
    /// length of the `v` iso curve through the midpoint of `domain` (default the
    /// natural domain), `y` that of the `u` iso curve (`ApproximateLength` with 5
    /// samples).
    ///
    /// # Errors
    ///
    /// Those of the evaluation copy and of the length.
    fn approximate_size(&self, k: &Kernel, domain: Option<&Extent2d>) -> Result<Vec2> {
        let dom = match domain {
            Some(d) => *d,
            None => self.natural_uv_domain_with_nurb(k)?,
        };
        let param = 0.5;
        let uv_mid = dom.evaluate(param, param);

        // upstream's SmIsoCurve holds the surface itself and evaluates through its
        // virtual Evaluate; a B-spline keeps the plain copy it always used
        let iso = |param: SurfParamType, value: f64| -> Result<Curve> {
            Ok(Curve::from(match self.kind() {
                SurfaceKind::BSpline(bs) => IsoCurve::new(bs.clone(), param, value, true, true),
                _ => IsoCurve::from_surface(
                    k,
                    self.clone_for_evaluation()?,
                    param,
                    value,
                    true,
                    true,
                )?,
            }))
        };

        let iso1 = iso(SurfParamType::U, uv_mid.x)?;
        let size_v = iso1
            .approximate_length(k, &iso1.natural_interval(), 5, false)?
            .0;

        let iso2 = iso(SurfParamType::V, uv_mid.y)?;
        let size_u = iso2
            .approximate_length(k, &iso2.natural_interval(), 5, false)?
            .0;

        Ok(Vec2::new(size_u, size_v))
    }

    /// Whether the surface is periodic across its `surf_param` boundaries of
    /// `uv_domain` (`IsPeriodic`): at six interior samples, positions on both sides of
    /// the possible seam whose squared gap is within the scaled zero, and equal tangent
    /// directions (to the angle tolerance, checked again unitised). A surface whose
    /// squared gap exceeds `SM_EFF_ZERO` (the allowance at the origin) must also reach
    /// farther than the scaled zero from the seam somewhere (its squared chord to the
    /// middle of the domain across it exceeds it at some sample, #18634).
    ///
    /// Upstream ignores the evaluation statuses and goes on with what a failed
    /// evaluation left; here, as the fork (WR-663, tangency-labs/smlib 21dcf69), a
    /// surface that cannot be evaluated at a sample is not shown periodic (`false`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] and [`SolidError::Cancelled`] of the evaluation. A
    /// failing `Unitize` returns `true`, as upstream's `SER` inside a boolean function.
    fn is_periodic(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        surf_param: SurfParamType,
    ) -> Result<bool> {
        const NUM_TEST_POINTS: u32 = 7;

        // locals
        let ang_tol_rad_sq = ANG_TOL_RAD * ANG_TOL_RAD;
        let mut wide = false;
        let mut gap_square = 0.0_f64;

        // for every internal sample points (don't do end points)
        for ii in 1..NUM_TEST_POINTS {
            // Place sUVMin and sUVMax on either side of the possible seam
            let norm_param = f64::from(ii) / f64::from(NUM_TEST_POINTS);
            let uv = uv_domain.evaluate(norm_param, norm_param);
            let mut uv_min = uv;
            let mut uv_max = uv;
            if surf_param == SurfParamType::U {
                uv_min.x = uv_domain.min().x;
                uv_max.x = uv_domain.max().x;
            } else {
                // eSurfParam == SM_SP_V
                uv_min.y = uv_domain.min().y;
                uv_max.y = uv_domain.max().y;
            }

            // surface evaluations on either side of the possible seam (a surface that
            // cannot be evaluated is not shown periodic, as the fork, WR-663,
            // tangency-labs/smlib 21dcf69)
            let Some(d) = ignored(self.evaluate(k, uv_min, 1, 1, upper_flags(true)))? else {
                return Ok(false);
            };
            let p_min = first_block(&d);
            let Some(d) = ignored(self.evaluate(k, uv_max, 1, 1, upper_flags(true)))? else {
                return Ok(false);
            };
            let p_max = first_block(&d);

            let scaled_zero = p_max[0][0].scaled_zero();

            // Check position difference.
            let gap = (p_min[0][0] - p_max[0][0]).length_squared();
            if gap > scaled_zero {
                return Ok(false);
            }
            gap_square = gap_square.max(gap);

            // Is the surface wider across the seam here than the gap the test allows?
            if !wide {
                let mut uv_mid = uv;
                if surf_param == SurfParamType::U {
                    uv_mid.x = uv_domain.evaluate(0.5, 0.5).x;
                } else {
                    uv_mid.y = uv_domain.evaluate(0.5, 0.5).y;
                }
                // (a middle that cannot be evaluated leaves upstream's answer)
                wide = match ignored(self.evaluate(k, uv_mid, 0, 0, upper_flags(true)))? {
                    Some(d) => (first_block(&d)[0][0] - p_min[0][0]).length_squared() > scaled_zero,
                    None => true,
                };
            }

            // Check tangent-vector directions, in V, then in U.
            for (i, j) in [(0, 1), (1, 0)] {
                let (d_min, d_max) = (block_at(&p_min, i, j), block_at(&p_max, i, j));
                if (d_min - d_max).length_squared() > ang_tol_rad_sq {
                    // Do G1 test
                    let (Ok(a), Ok(b)) = (d_min.unitize(), d_max.unitize()) else {
                        return Ok(true);
                    };
                    if (a - b).length_squared() > ang_tol_rad_sq {
                        return Ok(false);
                    }
                }
            }
        } // end iter every internal sample point

        // A surface nowhere wider across the seam than the gap the test allows, whose
        // seam gap the same test would see at the origin (squared gap above
        // `SM_EFF_ZERO`, the allowance at `P = 0`), is not closed: its start, middle and
        // end are one point to the test only because it lies far from the origin
        // (#18634: upstream's squared gap of `SM_EFF_ZERO * (1 + max |P|)` admits gaps of
        // 1e-6 sqrt(1 + max |P|), so a plane 2e-4 wide at 1e5 from the origin was found
        // periodic and its face reported a crossed or missing seam). A surface whose gap
        // is within `SM_EFF_ZERO` keeps upstream's answer wherever it lies.
        Ok(wide || gap_square <= EFF_ZERO) // passed all tests
    }

    /// Whether `uv` lies on a boundary of `uv_domain` within the natural domain, to
    /// `tol_3d` mapped to UV space (default the surface's zone tolerance)
    /// (`IsOnBoundary`): the side ([`SurfParamType::U`], [`SurfParamType::V`],
    /// [`SurfParamType::Both`] or [`SurfParamType::Neither`]) and the boundary values
    /// in `u` and `v` (`None` off those boundaries).
    ///
    /// # Errors
    ///
    /// Those of the tolerances.
    fn is_on_boundary(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        uv_point: Point2,
        tol_3d: Option<f64>,
    ) -> Result<(bool, SurfParamType, Option<f64>, Option<f64>)> {
        // pick a tolerance
        let tol_3d = match tol_3d {
            Some(t) => t,
            None => zone_tol_3d(k, self)?,
        };

        let tol_2d_u = map_to_2d_dir(k, tol_3d, uv_point, Vec2::new(1.0, 0.0), self)?;
        let tol_2d_v = map_to_2d_dir(k, tol_3d, uv_point, Vec2::new(0.0, 1.0), self)?;

        // test point against boundaries
        let (b_u, o_u) = uv_domain
            .u_interval()
            .is_value_on_boundary(uv_point.x, tol_2d_u);
        let (b_v, o_v) = uv_domain
            .v_interval()
            .is_value_on_boundary(uv_point.y, tol_2d_v);

        let param_side = match (b_u, b_v) {
            (true, true) => SurfParamType::Both,
            (true, false) => SurfParamType::U,
            (false, true) => SurfParamType::V,
            (false, false) => SurfParamType::Neither,
        };

        // return boundary value while making sure point is in natural domain
        let natural = self.natural_uv_domain_with_nurb(k)?;
        let on = param_side != SurfParamType::Neither
            && natural.u_interval().contains_value(uv_point.x, tol_2d_u)
            && natural.v_interval().contains_value(uv_point.y, tol_2d_v);
        Ok((on, param_side, b_u.then_some(o_u), b_v.then_some(o_v)))
    }

    /// Whether `uv_point` lies in the natural domain to `tol_3d` mapped to UV space
    /// (default the surface's zone tolerance), or in `uv_domain` to the numerical
    /// tolerance (`IsInDomain`).
    ///
    /// # Errors
    ///
    /// Those of the tolerances.
    fn is_in_domain(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        uv_point: Point2,
        tol_3d: Option<f64>,
    ) -> Result<bool> {
        // low work - inside to numerical tolerance
        if uv_domain.contains_point(uv_point, EFF_ZERO) {
            return Ok(true);
        }

        // pick a tolerance
        let tol_3d = match tol_3d {
            Some(t) => t,
            None => zone_tol_3d(k, self)?,
        };

        let tol_2d_u = map_to_2d_dir(k, tol_3d, uv_point, Vec2::new(1.0, 0.0), self)?;
        let tol_2d_v = map_to_2d_dir(k, tol_3d, uv_point, Vec2::new(0.0, 1.0), self)?;

        // return boundary value while making sure point is in natural domain
        let natural = self.natural_uv_domain_with_nurb(k)?;
        Ok(natural.u_interval().contains_value(uv_point.x, tol_2d_u)
            && natural.v_interval().contains_value(uv_point.y, tol_2d_v))
    }

    /// `uv_original` with each coordinate moved to the nearest knot closer than
    /// `uv_snap_tolerance` (`SnapToKnots`). Its virtual `GetKnots` makes a lazy
    /// surface's NURB first ([`Surface::knots_with_nurb`]).
    ///
    /// # Errors
    ///
    /// Those of the knot queries.
    fn snap_to_knots(
        &self,
        k: &Kernel,
        uv_original: Point2,
        uv_snap_tolerance: f64,
    ) -> Result<Point2> {
        let mut uv_snapped = uv_original;

        let mut min_snap_dist = BIG_DOUBLE;
        for &knot in &self.knots_with_nurb(k, SurfParamType::U, None)?.0 {
            let snap_dist = (knot - uv_original.x).abs();
            if snap_dist < min_snap_dist && snap_dist < uv_snap_tolerance {
                uv_snapped.x = knot;
                min_snap_dist = snap_dist;
            }
        }

        min_snap_dist = BIG_DOUBLE;
        for &knot in &self.knots_with_nurb(k, SurfParamType::V, None)?.0 {
            let snap_dist = (knot - uv_original.y).abs();
            if snap_dist < min_snap_dist && snap_dist < uv_snap_tolerance {
                uv_snapped.y = knot;
                min_snap_dist = snap_dist;
            }
        }
        Ok(uv_snapped)
    }
}

/// `SmBSplineSurface::CalculateBoundingBox` on an `SmPlane`: the B-spline body on the
/// plane's B-spline part for the normal and pseudo boxes; the polar box comes from the
/// virtual `EvaluateNormal`, the plane's axis (`SmPlane::EvaluateNormal`), so it is the
/// box of that one vector (planar and analytic: no basis guess).
///
/// # Errors
///
/// Those of the B-spline body.
pub(crate) fn plane_bounding_box(
    k: &Kernel,
    plane: &Plane,
    uv_domain: &Extent2d,
    req: &crate::nurbs::b_spline_surface::BoundingBoxRequest<'_>,
) -> Result<crate::nurbs::b_spline_surface::BoundingBoxes> {
    let base_req = crate::nurbs::b_spline_surface::BoundingBoxRequest {
        polar: false,
        polar_guess: None,
        ..*req
    };
    let mut r = plane
        .base_for_query()
        .calculate_bounding_box(k, uv_domain, &base_req)?;
    if req.polar {
        let mut pb = PolarBox::new();
        pb.add_vector(plane.evaluate_normal(), None);
        r.polar = Some(pb);
    }
    Ok(r)
}

// ---- SmSurfaceEval accessors ---------------------------------------------------------

impl SurfaceEval<'_> {
    /// Evaluates if needed and reports a failed evaluation (`FailsEval`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn fails_eval(&mut self) -> Result<bool> {
        self.eval()?;
        Ok(self.flags()[3])
    }

    /// `values()[i][j]` after evaluating.
    fn value(&mut self, i: usize, j: usize) -> Result<Vec3> {
        self.eval()?;
        Ok(self
            .values()
            .get(i)
            .and_then(|r| r.get(j))
            .copied()
            .unwrap_or(Vec3::ZERO))
    }

    /// The position (`Pos`).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn pos(&mut self) -> Result<Point3> {
        self.value(0, 0)
    }

    /// `Su`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn su(&mut self) -> Result<Vec3> {
        self.value(1, 0)
    }

    /// `Sv`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn sv(&mut self) -> Result<Vec3> {
        self.value(0, 1)
    }

    /// `Suu`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn suu(&mut self) -> Result<Vec3> {
        self.value(2, 0)
    }

    /// `Suv`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn suv(&mut self) -> Result<Vec3> {
        self.value(1, 1)
    }

    /// `Svv`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the evaluation.
    pub fn svv(&mut self) -> Result<Vec3> {
        self.value(0, 2)
    }
}

// ---- SmFindSingularParamWithGivenTangentDirEFO ------------------------------------------------

/// The function whose zero is the singular parameter where the unit tangent across a
/// singular boundary points along `dir` (`SmFindSingularParamWithGivenTangentDirEFO`):
/// `F(s) = Dot((w/|w|)', dir)`, `F'(s) = Dot((w/|w|)'', dir)` with `w` the derivative
/// across the singular direction at `(s, t)` (`t` from `uv`).
#[derive(Debug, Clone, Copy)]
pub struct FindSingularParamWithGivenTangentDir<'s> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'s Kernel,

    /// `m_pSurface`.
    pub surface: &'s Surface,
    /// `m_rUV`: its `t` coordinate picks the boundary.
    pub uv: Point2,
    /// `m_rDir`: the desired tangent direction.
    pub dir: Vec3,
    /// `m_eSingularDirection`: [`SurfParamType::U`] (`s` is `u`) or `V`.
    pub singular_direction: SurfParamType,
    /// `m_dDistTol3d`.
    pub dist_tol_3d: f64,
}

impl<'s> FindSingularParamWithGivenTangentDir<'s> {
    /// The constructor.
    #[must_use]
    pub const fn new(
        k: &'s Kernel,
        surface: &'s Surface,
        uv: Point2,
        dir: Vec3,
        singular_direction: SurfParamType,
        dist_tol_3d: f64,
    ) -> Self {
        Self {
            kernel: k,
            surface,
            uv,
            dir,
            singular_direction,
            dist_tol_3d,
        }
    }

    /// `F(param)`, `F'(param)` and the found flag (always false: tight convergence)
    /// (`Evaluate`).
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    pub fn evaluate(&self, param: f64) -> Result<(f64, f64, bool)> {
        let k = self.kernel;
        // branch on parametric direction to build local values
        let (uv_point, w, ws, wss) = if self.singular_direction == SurfParamType::U {
            (Point2::new(param, self.uv.y), (0, 1), (1, 1), (2, 1))
        } else {
            (Point2::new(self.uv.x, param), (1, 0), (1, 1), (1, 2))
        };

        // evaluate Surface to get Surf derivatives w, w', and w"
        let m = self
            .surface
            .evaluate(k, uv_point, 3, 3, upper_flags(true))?;

        // compute Unitized derivitaves of w (using w' and w") (status ignored upstream;
        // its SM_ERR is passed on as the fork does, WR-663, tangency-labs/smlib 21dcf69)
        let derivs =
            at(&m, w.0, w.1).unitized_derivative2(at(&m, ws.0, ws.1), at(&m, wss.0, wss.1));
        let Ok([unit_t, unit_tt]) = derivs else {
            return Err(SolidError::surface(
                "surface::surface::p1::FindSingularParamWithGivenTangentDir::evaluate",
                SurfaceFailure::ZeroLengthTangent,
            ));
        };

        // compute F(s) and F'(s)
        Ok((unit_t.dot(self.dir), unit_tt.dot(self.dir), false))
    }
}

impl EvalFunction for FindSingularParamWithGivenTangentDir<'_> {
    fn evaluate(&mut self, t: f64, out: &mut FunctionValue, _signal_errors: bool) -> Result<()> {
        // init output
        out.f = 0.0;
        out.f_prime = 0.0;
        out.found_answer = false;
        let (f, f_prime, found) = FindSingularParamWithGivenTangentDir::evaluate(self, t)?;
        out.f = f;
        out.f_prime = f_prime;
        out.found_answer = found;
        Ok(())
    }
}

// ---- solver constructors ------------------------------------------------------------------

/// The curve/surface intersection solver (`SmCSIGlobalSolver`); its solves belong to
/// unit `surface.surface_p9`.
#[derive(Debug)]
pub struct CsiGlobalSolver<'t, 's, O> {
    /// Caller context for virtual evaluations.
    pub kernel: &'s Kernel,

    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// Curve geometry supplied by the caller for leaf solves (part 9).
    pub curve: Option<&'s Curve>,
    /// Cache supplying the surface patches for leaf solves (part 9).
    pub surface_cache: Option<&'s SurfaceCache<O>>,
    /// The modes the caller chose for this solve; `None` runs in the surface cache's
    /// built modes ([`SolveModes::of`]).
    pub modes: Option<SolveModes>,
    /// The prepared owning-face classifier for trimmed candidate acceptance.
    pub face_queries: Option<&'s dyn FaceQueries<O>>,
    /// `m_pSurf`.
    pub surface: Option<&'s Surface>,
    /// `m_bFoundCoincidence`.
    pub found_coincidence: bool,
    /// `m_crInterval`.
    pub interval: Extent1d,
    /// `m_crUVDomain`.
    pub uv_domain: Extent2d,
    /// The handles and parameter domains of the solve's curve and surface, which the
    /// solutions name (`IdenticalSolutions` reads them through upstream's objects);
    /// `None` reads them from the handles themselves.
    pub operands: Option<SolveOperands<O>>,
}

impl<'t, 's, O: SolutionObject> CsiGlobalSolver<'t, 's, O> {
    /// The constructor: two trees, three variables.
    #[must_use]
    pub fn new(
        k: &'s Kernel,
        curve_tree: &'t Tree<O>,
        surface_tree: &'t Tree<O>,
        surface: Option<&'s Surface>,
        found_coincidence: bool,
        interval: Extent1d,
        uv_domain: Extent2d,
    ) -> Self {
        Self {
            kernel: k,
            base: GlobalSolver::with_trees_and_kernel(k, curve_tree, surface_tree, 3),
            curve: None,
            surface_cache: None,
            modes: None,
            face_queries: None,
            surface,
            found_coincidence,
            interval,
            uv_domain,
            operands: None,
        }
    }
}

impl<'t, 's, O: SolutionObject> LsiGlobalSolver<'t, 's, O> {
    /// The constructor (`SmLSIGlobalSolver`): one tree, two variables.
    #[must_use]
    pub fn new(
        k: &'s Kernel,
        surface_tree: &'t Tree<O>,
        surface: Option<&'s Surface>,
        uv_domain: Extent2d,
        line_point: Point3,
        line_vector: Vec3,
        line_interval: Option<Extent1d>,
        ray_fire: bool,
        distance_tolerance: f64,
    ) -> Self {
        Self {
            kernel: k,
            base: GlobalSolver::with_tree_and_kernel(k, surface_tree, 2),
            surface,
            uv_domain,
            line_point,
            line_vector,
            line_interval,
            ray_fire,
            distance_tolerance,
            surface_cache: None,
            modes: None,
            face_queries: None,
            face_cache: None,
        }
    }
}

impl<'t, 's, O: SolutionObject> SpGlobalSolver<'t, 's, O> {
    /// The constructor (`SmSPGlobalSolver`): the point tree and the surface tree, two
    /// variables.
    #[must_use]
    pub fn new(
        k: &'s Kernel,
        point_tree: &'t Tree<O>,
        surface_tree: &'t Tree<O>,
        surface: Option<&'s Surface>,
        uv_domain: Extent2d,
    ) -> Self {
        Self {
            kernel: k,
            base: GlobalSolver::with_trees_and_kernel(k, point_tree, surface_tree, 2),
            surface,
            uv_domain,
            surface_cache: None,
            modes: None,
            face_queries: None,
            leaves_solved: 0,
        }
    }
}

// ---- evaluator constructors -------------------------------------------------------------

/// Curve/surface intersection equations (`SmCSIntersectENFO`); `Evaluate` is in unit
/// `surface.surface_p4` (`EvalNFunctions`).
#[derive(Debug, Clone, Copy)]
pub struct CsIntersectEnfo<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,

    /// `m_crCurve`.
    pub curve: &'a Curve,
    /// `m_crSurface`.
    pub surface: &'a Surface,
    /// `m_dSquaredTolerance` (not used).
    pub squared_tolerance: f64,
    /// `m_lCount`: calls to `Evaluate`.
    pub count: u64,
    /// `m_dLastSum`.
    pub last_sum: f64,
    /// `m_bDoMinimize`.
    pub do_minimize: bool,
}

impl<'a> CsIntersectEnfo<'a> {
    /// The constructor: no calls yet, intersecting (not minimizing).
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        curve: &'a Curve,
        surface: &'a Surface,
        squared_tolerance: f64,
    ) -> Self {
        Self {
            kernel: k,
            curve,
            surface,
            squared_tolerance,
            count: 0,
            last_sum: 0.0,
            do_minimize: false,
        }
    }
}

/// Curve/surface normal equations (`SmCSNormalizeENFO`).
#[derive(Debug, Clone, Copy)]
pub struct CsNormalizeEnfo<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,

    /// `m_crCurve`.
    pub curve: &'a Curve,
    /// `m_crSurface`.
    pub surface: &'a Surface,
    /// `m_eSolverOperation`.
    pub solver_operation: SolverOperation,
    /// `m_dDistanceTolerance` (not used).
    pub distance_tolerance: f64,
    /// `m_cpOptVectors`: the direction to minimize for signed directed minimizes.
    pub opt_vectors: Option<&'a [Vec3]>,
    /// `m_dSquaredTolerance` (not used).
    pub squared_tolerance: f64,
}

impl<'a> CsNormalizeEnfo<'a> {
    /// The constructor.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        curve: &'a Curve,
        surface: &'a Surface,
        solver_operation: SolverOperation,
        distance_tolerance: f64,
        opt_vectors: Option<&'a [Vec3]>,
        squared_tolerance: f64,
    ) -> Self {
        Self {
            kernel: k,
            curve,
            surface,
            solver_operation,
            distance_tolerance,
            opt_vectors,
            squared_tolerance,
        }
    }
}

/// Point/surface normal equations (`SmFindPSNormalENFO`).
#[derive(Debug, Clone, Copy)]
pub struct FindPsNormalEnfo<'a> {
    /// Caller context retained by evaluation callbacks.
    pub kernel: &'a Kernel,

    /// `m_crPoint`.
    pub point: Point3,
    /// `m_crSurface`.
    pub surface: &'a Surface,
    /// `m_dSquaredTolerance`.
    pub squared_tolerance: f64,
    /// `m_eSolverOperation` (not used).
    pub solver_operation: SolverOperation,
}

impl<'a> FindPsNormalEnfo<'a> {
    /// The constructor.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        point: Point3,
        surface: &'a Surface,
        squared_tolerance: f64,
        solver_operation: SolverOperation,
    ) -> Self {
        Self {
            kernel: k,
            point,
            surface,
            squared_tolerance,
            solver_operation,
        }
    }
}
