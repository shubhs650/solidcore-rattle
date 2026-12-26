// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmSurface`, part 2: the surface object ([`Surface`]: a concrete surface kind plus
//! the owner pointer) with its type queries and owner, the virtual interface of
//! `SmSurface` dispatched over the surface kinds (evaluation, domains, degrees,
//! knots, parameterisation edits, trimming, splitting, extension, copying, reading
//! from a database stream), the lazy evaluator [`SurfaceEval`], the derivative
//! surface definition [`DerivSurfDefinition`], the drop-curve failure record
//! [`DropCurveFail`], the standalone surface numerics (`smsurf_*`: chain-rule lifts,
//! geometric properties, point classification, vector drops) and the file-static
//! helpers of `SmSurface.cpp` owned by this unit.
//!
//!
//! Upstream: `source/SMLib/src/SmSurface.cpp`, `source/SMLib/inc/SmSurface.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`Surface`], [`SurfaceKind`]                      | `SmSurface` (and its derived classes)            |
//! | [`SurfaceEvaluate`]                               | the evaluation virtuals generic callers use      |
//! | `Drop` (implicit), `Clone`                        | `~SmSurface`, copy constructor (owner reset)     |
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`Surface::type_code`], [`Surface::type_string`], [`Surface::class_string`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`is_kind_of`], [`Surface::is_kind_of`]           | `SmSurface::IsKindOf`                            |
//! | [`Surface::owner`]                                | `GetOwner`                                       |
//! | [`Surface::copy`], [`Surface::copy_and_add_analytics`] | `Copy`, `CopyAndAddAnalytics`               |
//! | [`Surface::adjust_step_uv_domain`]                | `AdjustSTEPUVDomain`                             |
//! | [`Surface::drop_point_fast`]                      | `DropPointFast`                                  |
//! | [`Surface::evaluate`], [`Surface::evaluate_point`] | `Evaluate`, `EvaluatePoint`                     |
//! | [`Surface::natural_uv_domain_if_built`], [`Surface::step_uv_domain`] | `GetNaturalUVDomain`, `GetSTEPUVDomain` |
//! | [`Surface::degree`], [`Surface::number_control_points`] | `GetDegree`, `GetNumberControlPoints`       |
//! | [`Surface::max_analytic_domain`]                  | `GetMaxAnalyticDomain`                           |
//! | [`Surface::is_bilinear`], [`Surface::is_parallel_to_vector`] | `IsBilinear`, `IsParallelToVector`    |
//! | [`Surface::intersect_with_plane`]                 | `IntersectWithPlane`                             |
//! | [`Surface::reverse`], [`Surface::reparameterize`] | `Reverse`, `Reparameterize`                      |
//! | [`Surface::split_at`], [`Surface::step_inversion`] | `SplitAt`, `STEPInversion`                      |
//! | [`Surface::step_inversion_unbounded`]            | none (#2578: `STEPInversion` without the domain) |
//! | [`Surface::swap_uv`], [`Surface::transform`], [`Surface::trim_with_domain`], [`Surface::trim_with_domain_with`] | `SwapUV`, `Transform`, `TrimWithDomain` |
//! | [`Surface::trim_keeps_parameterization`]          | `TrimKeepsParameterization` (fork, WR-700)       |
//! | [`Surface::knots`]                                | `GetKnots`                                       |
//! | [`Surface::convert_uv_from_step_to_nurbs`], [`Surface::convert_uv_from_nurbs_to_step`] | `ConvertUVFromSTEPToNURBS`, `ConvertUVFromNURBSToSTEP` |
//! | [`Surface::curve_on_classify`]                    | `CurveOnClassify`                                |
//! | [`Surface::global_surface_intersect`], [`base_global_surface_intersect`], [`SurfaceIntersection`] | `GlobalSurfaceIntersect` (virtual: the `SmPlane` override in `surface::plane::p2`; the `SmSurface` body) |
//! | [`Surface::global_surface_intersect_with_partial`] | `GlobalSurfaceIntersect` with the outputs left in the caller's arrays on a failure |
//! | [`Surface::point_based_surface_intersect`], [`PointIntersection`] | `PointBasedSurfaceIntersect` (UV point version) |
//! | [`Surface::read_from_db`]                         | `SmSurface::ReadFromDB`                          |
//! | [`Surface::create_plane_with_3d_curves`], [`PlaneWith3dCurves`] | `CreatePlaneWith3DCurves`          |
//! | [`derivative_limit`], [`normal_limit`]            | `GetDerivativeLimit`, `GetNormalLimit` (static)  |
//! | [`notify`]                                        | `SmSurface::Notify`                              |
//! | `base_*` functions                                | the `SmSurface.h` inline defaults of the virtuals |
//! | [`SurfaceEval`]                                   | `SmSurfaceEval` (constructors, `operator=`, `SetUV`, `SetSectDir`, `GetUV`, `Eval`) |
//! | [`DerivSurfDefinition`], [`TangencyType`], [`CurvatureType`], [`BlendEndType`] | `SmDerivSurfDefinition` (constructor, `AssertValid`, `IsFromSurfaceBoundaryCurve`, `GetNumDerivs`, `CreateCrossSectionCurves`, `SkinDerivSurface`, `GetClassString`, `GetClassType`), `SmTangencyType`, `SmCurvatureType`, `SmBlendEndType` |
//! | [`DropCurveFail`], [`DropCurveFailArgs`], [`CreateUvTrimCurvePathType`] | `SmDropCurveFail` (`operator=`, `UnInit`, `Set`), `SmCreateUVTrimCurvePathType` |
//! | [`lift_second_derivative`], [`lift_third_derivative`] | `smsurf_LiftSecondDerivative`, `smsurf_LiftThirdDerivative` |
//! | [`scale_step_angular_derivatives`]                | `smsurf_ScaleSTEPAngularDerivatives`             |
//! | [`evaluate_geometric`], [`GeometricProperties`]   | `smsurf_EvaluateGeometric`                       |
//! | [`compute_surface_point_type`], [`LocalSurfaceType`], [`SurfaceSideType`] | `smsurf_ComputeSurfacePointType`, `SmLocalSurfaceType`, `SmSurfaceSideType` |
//! | [`drop_vectors`]                                  | `smsurf_DropVectors`                             |
//! | [`surface_cache`]                                 | `smsurf_GetSurfaceCache`                         |
//! | [`original_surface`]                              | `sm_GetOriginalSurface` (static)                 |
//! | [`cc_local_solve`]                                | `sm_CCLocalSolve` (static)                       |
//! | [`merge_double_arrays`]                           | `sm_MergeDoubleArrays` (static)                  |
//! | [`convert_to_parameter_delta`]                    | `sm_ConvertToParameterDelta` (static)            |
//! | [`cs_are_perpen_disjoint`]                        | `sm_CsArePerpenDisjoint` (static)                |
//! | [`intersect_and_split`], [`intersect_curve_and_split`] | `sm_IntersectAndSplit`, `sm_IntersectCurveAndSplit` (static) |
//! | [`set_up_breaks`]                                 | `sm_SetUpBreaks` (static)                        |
//! | [`map_uv`], [`is_even`]                           | `s_MapUV`, `s_IsEven` (static)                   |
//! | [`LsiGlobalSolver`]                               | `SmLSIGlobalSolver` (`BranchMayContainAnswers`)  |
//! | [`IsoCurveLengthIntegrand`]                       | `SmIsoCurveLengthIFEO` (constructor)             |
//!
//! Deviations:
//! - **`SwapUV` keeps an analytic's definition (WR-701).** As the fork's
//!   tangency-labs/smlib@0c00de7 (`SwapUVDefinition`), a cone, sphere, torus or surface
//!   of revolution swapped by [`Surface::swap_uv`] keeps its frame, generator and
//!   domains, and only rebuilds its polar converter on the transposed net. The swap is
//!   made on a copy first: a net the converter refuses fails the swap with the surface as
//!   it was and nothing notified. A plane keeps the definition its `ToggleSwapUVBit`
//!   swapped. Upstream re-derives each from the net, status ignored.
//! - **Output arrays.** `GlobalSurfaceIntersect`'s output arrays are a
//!   `&mut SurfaceIntersection` threaded through the kind dispatchers and the special
//!   cases that can fail after appending (the `*_into` functions), so a failure leaves in
//!   it what upstream leaves in the caller's arrays
//!   ([`Surface::global_surface_intersect_with_partial`]). The general intersection
//!   resets them first (`SmSurfaceIntersector::DoIntersection`): a special case that asks
//!   for it keeps none of its own outputs.
//! - **A torus second** (not upstream): a sphere, cone, cylinder or surface of revolution
//!   first runs the torus's special cases (`torus_special_cases_into`, which also take a
//!   cylinder) with the torus first and swaps the UV curves, so both orders take the same
//!   closed form; upstream's dispatch of the first surface has no torus case, and the
//!   torus's own takes no cylinder.
//! - **Touching loops** (not upstream, WR-405, tangency-labs/solidcore#892):
//!   `create_plane_with_3d_curves`
//!   joins a loop touching another loop of its face at a vertex into that loop
//!   (`join_touching_loops`, the SolidCraft fork's `JoinTouchingLoops`).
//! - **`IsParallelToVector`** (WR-39, #2145): [`Surface::is_parallel_to_vector`] is
//!   `false` for a vector that cannot be unitised and tests the control net against the
//!   chord direction ([`BSplineSurface::is_parallel_to_vector`],
//!   [`Plane::is_parallel_to_vector`]) for every `SmBSplineSurface`-derived kind
//!   (`BSpline`, `Plane`, `Cone`, `SurfOfRevolution`, `SurfOfExtrusion`, `Sphere`,
//!   `Torus`).
//! - **Edit notifications.** `SwapUV`'s `Notify` calls (`SetCanonical`'s for the
//!   kinds built on `SmBSplineSurface`, `SmSrfInVolume`'s own) need a context and an
//!   attribute store the surface does not hold: [`Surface::swap_uv`] notifies nobody
//!   (only `SmSurface::Notify`'s trimmed surface cache deletion runs) and the
//!   crate-private `Surface::swap_uv_notifying` hands each edited surface's identity
//!   slot to the caller's hook (the face's `SwapUV` sends them through its
//!   environment). A trimmed surface cache in use when the swap notifies stays with its
//!   caller (upstream deletes the object the caller holds).
//! - **Nesting.** [`MAX_GEOMETRY_NESTING`] (32, the database reader's bound; upstream
//!   fixtures nest at most 3) bounds wrapper geometry across curves, surfaces and
//!   volumes, including deep-cloned retained-definition surfaces. Wrapper checks and
//!   B-rep snapshots use the non-recursive `check_geometry_nesting` before recursive
//!   copying (no limit upstream). Off-snapshot infallible clones still rely on their
//!   callers' nesting invariants. 32 rather than 64 because a 64-deep
//!   offset chain overflows the 1 MiB wasm32 stack unoptimised (`topology::database_io`,
//!   "Stack use").
//! - **Owner tolerance.** A surface holds only an owner handle, never its B-rep, so the
//!   face tolerance upstream reads through `GetFace()->GetTolerance()` is cached on the
//!   surface by the B-rep ([`Surface::owner_zone_tol_3d`], kept in step where a face
//!   record's surface or tolerance changes) together with the face it belongs to; an
//!   owner change drops it, the copy constructor resets it and a bare face handle
//!   without it returns [`SolidError::Unported`] (`SmFace::GetTolerance`).
//! - Evaluation dispatch and copies check all owned surface, curve and volume branches,
//!   including curve-on-surface children, against the same bound before invoking
//!   recursive copies. The surface evaluator also bounds its wrapper traversal (a loop)
//!   to 64 levels and retains B-spline output written before zero-tangent correction
//!   fails, as upstream accessors do. Leaf B-spline and plane checks avoid allocating a
//!   traversal stack, while preserving the same depth-limit rejection.
//! - **Object model.** `SmSurface` is not abstract upstream, but every ported surface
//!   is a derived class: the [`SurfaceKind`] variants. The ported kinds are
//!   [`BSplineSurface`], [`CurveBoundedSurface`] (unit
//!   `surface.curve_bounded_surface`) and [`Plane`] (unit `surface.plane_p1`: the
//!   inherited `SmBSplineSurface` methods run on its B-spline part, re-dispatched to
//!   the plane's overrides; `Transform`, `TrimWithDomain`, `ReadFromDB`,
//!   `IntersectWithPlane` and `GlobalSurfaceIntersect` are those of
//!   `surface.plane_p2`, `STEPInversion` needs the point solvers of
//!   `surface.surface_p1`) and [`SurfOfRevolution`] (units
//!   `surface.surf_of_revolution_p1` and `_p3`: the inherited `SmBSplineSurface`
//!   methods run on its B-spline part, `Reverse` then rebuilds its analytic data through
//!   the virtual `RebuildSTEPFromNURBParameters` and `SwapUV` keeps it (WR-701); `STEPInversion`,
//!   `AdjustSTEPUVDomain` and `TrimWithDomain` belong to `surface.surf_of_revolution_p2`;
//!   `Reverse`, `Reparameterize`, `SwapUV`, `Transform`, the parameter conversions and
//!   `DropPointFast` take the kernel for it); the other analytic and generated surfaces
//!   (`SmCone`/`SmCylinder` are retained in the `Cone` variant by integration #76,
//!   `SmSphere` and `SmTorus` in the `Sphere` and `Torus` variants, `SmSurfOfExtrusion`
//!   in the `SurfOfExtrusion` variant: its overrides, else the inherited
//!   `SmBSplineSurface` bodies on its B-spline part). Each virtual method is one `match`: a
//!   kind that overrides it calls its own method, the others run the base-class body
//!   ported here. The base bodies are also public as `base_*` functions (they are
//!   what a kind without an override runs, and what difftest compares with an
//!   upstream `SmSurface()`).
//! - **Owner.** `m_pOwner` is an [`ObjectRef`] instead of a pointer; `Clone` resets
//!   it, as the copy constructor. `SetOwner` belongs to unit `surface.surface_p1`.
//!   The constructor and destructor notifications and the debug cache counters are
//!   not modelled; [`notify`] is the `Notify` override for callers that keep the
//!   surface's [`AObject`] state. `m_bUseNewPointSolvers` is always `TRUE`
//!   (`sbUseNewPointSolvers`) and is not stored.
//! - **Arguments.** Out-params become return values; `SmContext` arguments only
//!   choose where upstream allocates; evaluation, solvers and callbacks explicitly
//!   retain the caller's Kernel, including implicit iso curves. `Evaluate`'s internal
//!   `bDoZeroSampling` argument is not exposed (always `TRUE`). `SmSurfaceEval::Eval`'s
//!   `bSignalFails` only controls a debug assertion and is dropped. Upstream's
//!   error-reporting macros (`ERR`, `SE`) only log; where the base default returns a
//!   value after them (`GetNaturalUVDomain`, `GetDegree`, ...) the port returns the
//!   same value.
//! - **Unported callees.** `GlobalSurfaceIntersect` runs
//!   `SmSurfaceIntersector::DoIntersection` (unit `intersect.surface_intersector_p5`);
//!   `CreatePlaneWith3DCurves`
//!   needs `SmTrimmingTools` (`topology.trimming_tools`); `smsurf_GetSurfaceCache`
//!   needs the cache store to make surface caches (`SmSurface::CacheMakeOrValidate`,
//!   `surface.surface_p1`); the polar box test of `sm_CsArePerpenDisjoint` needs the
//!   `SmBezierPatch` of a tree node, which the tree reaches once the tree construction
//!   (`surface.surface_cache_p3`) hands the cache's patch data over;
//!   `ReadFromDB` of the analytic and generated surfaces needs their units. Those
//!   calls return [`SolidError::Unported`].
//! - **`SmDerivSurfDefinition`.** The reference curves are borrowed
//!   ([`Option<&Curve>`]). `AssertValid` runs every test (all are `SM_LEVEL_0` and the
//!   release build ignores the test level and the test requests), so it takes only
//!   the report list and the object key. `SkinDerivSurface` takes the rails mutably:
//!   upstream skins with two rails synchronise them in place through a const cast.
//! - **`SmDropCurveFail`.** The pointers it stores (context, surface, curve, UV curve
//!   array, B-rep) are never dereferenced except to copy UV curves when a context is
//!   given; they are caller handles here ([`Option<O>`]) and the context is a flag.
//!   `operator=` is [`DropCurveFail::assign`] (the copy constructor, unit
//!   `surface.surface_p1`, is `Clone`).
//! - **`smsurf_ComputeSurfacePointType`** keeps upstream's bug: the `v` side is
//!   written to the `u` side's output, and the `v` output is never written. So the
//!   `u` output stays an optional `&mut` argument and the `v` output is a flag.
//! - **`sm_MergeDoubleArrays`** keeps upstream's early exit: values left in one array
//!   after the other is exhausted are dropped.
//! - **`sm_CreateCrossSectionCurves`** keeps upstream's use of the start second
//!   derivatives for the Taylor series' third-derivative term.
//! - **`SmLSIGlobalSolver`.** The constructor is unit `surface.surface_p1`; the
//!   struct's fields are public. `LocalSolve` is unit `surface.surface_p10`
//!   ([`LsiGlobalSolver::local_solve_branch`]; it reads the node patches through the
//!   borrowed `surface_cache`), `IdenticalSolutions` (`surface.surface_p5`) returns
//!   [`SolidError::Unported`]. A
//!   failing `SmExtent3d::IntersectLine` (zero line vector, undefined box) leaves
//!   upstream's hit count uninitialised; the port returns its error.
//! - **Not ported here.** The destructors of the file-local evaluator classes
//!   (`SmFindSingularParamWithGivenTangentDirEFO`, `SmCSIntersectENFO`,
//!   `SmCSNormalizeENFO`, `SmFindPSNormalENFO`, `SmSSPIntersectENFO`,
//!   `SmSSINormalizeENFO`, `SmSSNormalizeENFO`, `SmSSSIntersectENFO`) and of
//!   `SmSurfaceEval`, `SmDerivSurfDefinition`, `SmDropCurveFail` and
//!   `SmLSIGlobalSolver` are implicit `Drop`; the classes themselves belong to other
//!   units.
//! - **Cache slot.** A face surface keeps its trimmed surface cache in its cache slot
//!   ([`Surface::take_trim_cache`], [`Surface::store_trim_cache`], [`TrimCacheSlot`]):
//!   the face lookups (`query::face::p2::face_surface_cache`) make, validate and reuse
//!   it as `SmCacheMgrTSrf::CacheMakeOrValidate` does, and a face-unaware lookup made
//!   while the face's `CreateUVTrimCurve(s)` / `IntersectVertices` has cleared the
//!   owner ([`Surface::begin_owner_cleared`]) keeps the standalone cache it made
//!   ([`Surface::keep_standalone_trim_cache`]). The stored cache's own surface copy
//!   gets a slot of its own (no self-reference); a cache taken out shares the slot
//!   again until it is stored. Other surface caches are built afresh instead of being
//!   kept on the surface (`m_pCacheObj`). Whether upstream's cache had its tree built
//!   is not modelled: the continuity arrays upstream reads from a cache without
//!   `GetTree` are a function of the surface alone ([`Surface::continuities`]), so
//!   every cache answers them the same, built or not. The slot is shared by the
//!   surface and its evaluation copies (which stand for upstream's pointers to the one
//!   object); `Clone` starts an empty slot, as the copy constructor leaves
//!   `m_pCacheObj` null.
//! - **Lazy NURB degree and knots.** Upstream `GetDegree` / `GetKnots` make a missing
//!   NURB (`GetOrCreateGwNurbPointer`); [`Surface::degree`] and [`Surface::knots`] read
//!   the stored base, so a lazy extrusion, cone, sphere or torus answers `0` / the
//!   NURB-less base. [`Surface::degree_with_nurb`] and [`Surface::knots_with_nurb`] answer
//!   as upstream and serve the callers that hold a kernel. `SurfaceEvaluate::knots`,
//!   `Surface::snap_to_knots` and `Surface::domain_with_continuity_from_cache` take the
//!   kernel for it. Callers without one still read the stored base:
//!   `SurfaceCache::surface_continuity`, the offset surface's and the surface-in-volume's
//!   inherent `knots`, and `IsoCurve::knots` (a kernel would change their signatures).
//! - **Made NURB.** An analytic kind without a NURB makes one for `const` queries
//!   ([`Surface::kind_with_nurb`]), as upstream's `GetOrCreateGwNurbPointer`. A plane
//!   and a surface of extrusion keep it in their own NURB slot (filled once from
//!   `&self`), so `kind()`, copies and `operator==` see it as upstream. A cone, sphere,
//!   torus or surface of revolution's `MakeNurb` also rebuilds its polar converter and
//!   may trim its generator, so the surface keeps the whole made kind (`MadeKindSlot`,
//!   filled once from `&self`) and [`Surface::kind`] answers it from then on: `kind()`
//!   readers, copies (`Clone` copies the made object; [`Surface::copy`] first makes the
//!   source's NURB, as the copy constructor does) and `operator==` see it. Evaluation
//!   copies share the cell (upstream's pointer to the one object); `&mut` access moves
//!   the made kind into the surface first, on a cell of its own, so an edit applies to
//!   the made object and reaches no other surface. `Clone` itself cannot make a missing
//!   NURB first (that needs the [`Kernel`]). As upstream's NURB on the
//!   object, neither is keyed on the [`Kernel`] the make used.
pub(crate) use ::solidcore_base::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;

use std::borrow::Cow;
use std::sync::{Arc, Mutex, PoisonError};

use super::p1::ignored_surface_result;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurvePropertyType};
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, native_failure, EntityRef, Failure, Result, SolidError, SM_ERR};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::assert_array::labels::DERIV_SURF_DEFINITION_TYPE;
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, plane_drop_point, vec_lin_comb_two_vectors,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::polynomial::solve_quadratic;
use crate::geom::solution_array::{OperandObject, Solution, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, eff_zero_param, scaled_zero2, tol3d};
use crate::geom::tree::{AuxDataType, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::intersect::curve_class::{CurveClassification, ResetOptions};
use crate::intersect::point_class::{ClassGeometry, ClassObject, PointClassType};
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{
    EvaluateFlags, OrientType, SkinnedSurfaceOptions, TrimOptions,
};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::surface::ball_patch::{BallPatch, BALL_PATCH_TYPE};
use crate::surface::cone::Cone;
use crate::surface::curve_bounded_surface::CurveBoundedSurface;
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::p2::PlaneIntersectWarning;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::procedural_blend::exact::ExactRound;
use crate::surface::procedural_blend::{
    BlendRef, KeptDefinition, ProceduralBlend, PROCEDURAL_BLEND_TYPE,
};
use crate::surface::procedural_sweep::{DefinitionRef, ProceduralSweep, SweepRef};
use crate::surface::sphere::Sphere;
use crate::surface::srf_in_volume::SrfInVolume;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::StepSurface;
use crate::surface::surface::p3::SingularitiesMemo;
use crate::surface::surface::p6::ContinuityMemo;
use crate::surface::surface::p8::BoundaryMemo;
use crate::surface::surface::p8::FaceSolveCache;
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo, SolveModes, SurfaceCache};
use crate::surface::torus::Torus;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::database_io::DatabaseReader;
use crate::topology::FaceId;

/// The concrete kind of a [`Surface`] (the derived classes of `SmSurface`).
#[derive(Debug, Clone)]
pub enum SurfaceKind {
    /// Native cone/cylinder class, including analytic state and its NURB.
    Cone(Box<Cone>),
    /// `SmBSplineSurface`.
    BSpline(BSplineSurface),
    /// `SmCurveBoundedSurface`.
    CurveBounded(CurveBoundedSurface),
    /// `SmPlane` (an `SmBSplineSurface`).
    Plane(Plane),
    /// `SmSurfOfRevolution` (an `SmBSplineSurface`; boxed, it is the largest kind).
    SurfOfRevolution(Box<SurfOfRevolution>),
    /// `SmSTEPSurface` (unit `surface.surface_p1`): another surface in its STEP
    /// parameterisation.
    Step(StepSurface),
    /// `SmOffsetSurface` (unit `surface.offset_surface`): another surface moved along
    /// its normal.
    OffsetSurface(OffsetSurface),
    /// `SmSrfInVolume`.
    SrfInVolume(Box<SrfInVolume>),
    /// `SmSphere` (an `SmSurfOfRevolution`; boxed, it holds one).
    Sphere(Box<Sphere>),
    /// `SmTorus` (an `SmSurfOfRevolution`; boxed, it holds one).
    Torus(Box<Torus>),
    /// `SmSurfOfExtrusion` (an `SmBSplineSurface`; boxed, it holds a generator).
    SurfOfExtrusion(Box<SurfOfExtrusion>),
    /// Not upstream (opt-in, the fork's `SmProceduralBlend`, an `SmBSplineSurface`): a
    /// blend by its definition on its certified net (boxed, it holds two supports).
    ProceduralBlend(Box<ProceduralBlend>),
    /// Not upstream (opt-in, the fork's `SmBallPatch`, an `SmBSplineSurface`): a rational
    /// patch on a sphere with the sphere as its definition (boxed, it holds a net).
    BallPatch(Box<BallPatch>),
}

/// A surface (`SmSurface`): its concrete kind and the object owning it (`m_pOwner`:
/// a face, another surface or a curve).
#[derive(Debug)]
pub struct Surface {
    pub kind: SurfaceKind,
    pub owner: Option<ObjectRef>,
    /// For a surface owned by another surface (the base of an owning
    /// `SmOffsetSurface`): the face upstream's `GetFace` reaches by continuing up that
    /// surface's own owner chain. The owning surface holds this surface by value, so it
    /// cannot walk up; the owner keeps this in step ([`Surface::set_owner`]).
    pub owner_chain_face: Option<ObjectRef>,
    /// The stored zone tolerance (`SmFace::m_sZoneTol3d`, [`crate::topology::Face`]'s
    /// `tolerance`) of the face this surface reaches ([`Surface::reached_face`]), with
    /// that face: the B-rep keeps it in step when it attaches a surface to a face or sets
    /// a face tolerance. Valid only while the recorded face is still the one reached, so
    /// an owner change can never leave another face's tolerance behind.
    pub owner_zone_tol_3d: Option<(ObjectRef, f64)>,
    /// The state of the surface's cache slot (`SmAObject::m_pCacheObj`), shared with
    /// its evaluation copies ([`CacheSlot`]).
    pub cache_slot: CacheSlot,
    /// The identity a context issued this surface object for its notifications
    /// (upstream passes the object itself, known by address); a copy has none.
    pub notify_identity: IdentitySlot,
    /// The kind a cone, sphere, torus or surface of revolution made its NURB in on
    /// first use from a `const` method ([`Surface::kind_with_nurb`], [`MadeKindSlot`]);
    /// [`Surface::kind`] answers it once filled.
    pub made_kind: MadeKindSlot,
    /// Not upstream: the memo of the natural boundary curves `CoincidenceCheck` makes
    /// (`BoundaryMemo`); a copy starts an empty one, an edit replaces it.
    pub boundary_memo: BoundaryMemo,
    /// Not upstream: the memo of the singular sides `GetSingularities` finds
    /// (`SingularitiesMemo`); a copy starts an empty one, an edit replaces it.
    pub singularities_memo: SingularitiesMemo,
    /// Not upstream: the memo of the continuity arrays ([`Surface::continuities`],
    /// `ContinuityMemo`); an exact copy shares it, a [`Clone`] starts an empty one, an
    /// edit replaces it.
    pub continuity_memo: ContinuityMemo,
    /// Not upstream (#2485, #2488): a round of an exact class or a blend corner's face,
    /// this surface its net, keeps its definition here ([`Surface::procedural_blend`]). A
    /// copy, a piece, an extension and an edit of the parametrization carry it (the
    /// definition is a set the net is on, or within its bound of); a motion moves it; an
    /// evaluation copy, which only evaluates, has none.
    pub definition: Option<Box<KeptDefinition>>,
    /// Not upstream: whether the stored net is a fitted approximation of a definition (a
    /// bound above 0: a swept wall, a Setback or Mixed corner's patch), kept by an
    /// evaluation copy, which drops the definition itself, so that what proves a final
    /// answer on the net alone ([`Surface::net_is_fitted`]) never takes such a net for its
    /// surface. A copy carries it.
    pub fitted_net: bool,
}

/// The trimmed surface cache a surface's cache slot holds: the `SM_OC_TRIMSRF` entry of
/// upstream's global cache queue for the surface (`SmCacheMgr::GetObjectCache`), in the
/// handle space of the surface's face ([`EntityRef`]).
#[derive(Debug, Default)]
pub enum TrimCacheSlot {
    /// No trimmed cache.
    #[default]
    Empty,
    /// The cache, not in use. Its own surface copy does not share the slot (that would
    /// make the slot own itself).
    Stored(Box<TrimSrfCache<EntityRef>>),
    /// The cache is in use: a caller took it out ([`Surface::take_trim_cache`]) and puts
    /// it back when done. Upstream's lookups in the meantime find that same object
    /// (it is in the queue before its tree is built).
    CheckedOut,
}

/// What a [`CacheSlot`] holds.
#[derive(Default)]
pub struct SlotState {
    trim: TrimCacheSlot,
    /// The face was modified while the trimmed cache was in use.
    face_modified_while_out: bool,
    /// The faces whose `CreateUVTrimCurve(s)` has cleared this surface's owner (one
    /// entry per active clearing, innermost last; see
    /// [`Surface::begin_owner_cleared`]).
    cleared_for: Vec<FaceId>,
    /// A trimmed cache copy this slot is still owed ([`Surface::defer_cache_copy_of`]):
    /// made from the source slot's stored cache the first time either slot is used.
    pending: Option<PendingCopy>,
    /// The slots owed a copy of this slot's stored cache, made before this slot is
    /// next used ([`CacheSlot::with`]).
    dependents: Vec<std::sync::Weak<Mutex<SlotState>>>,
}

/// A trimmed cache copy a slot is owed: the source slot, and the owner the copied
/// cache's surface takes, as the surface owed the copy had it when the copy was
/// deferred ([`Surface::adopt_owner_of`] of [`Surface::copy_cache_slot_of`]).
pub struct PendingCopy {
    source: Arc<Mutex<SlotState>>,
    owner: Option<ObjectRef>,
    owner_chain_face: Option<ObjectRef>,
    owner_zone_tol_3d: Option<(ObjectRef, f64)>,
}

impl core::fmt::Debug for PendingCopy {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // (not the source slot: it can be large)
        f.debug_struct("PendingCopy")
            .field("owner", &self.owner)
            .finish_non_exhaustive()
    }
}

/// The cache slot of a surface. Upstream keeps a surface's cache on the surface object
/// and everything that works on the surface reaches it through a pointer; the port
/// passes evaluation copies ([`Surface::clone_for_evaluation`]) where upstream passes
/// that pointer. The slot records what a later reader of the cache can observe, shared
/// between a surface and its evaluation copies so that what is done through any of
/// them is seen by all: once one has been made, the surface's trimmed surface cache
/// itself ([`TrimCacheSlot`]). `Clone` (the copy constructor, which leaves `m_pCacheObj` null)
/// starts an empty slot. Single-threaded use only orders the accesses, so the result
/// is deterministic.
#[derive(Default)]
pub struct CacheSlot(Arc<Mutex<SlotState>>);

/// The fields a slot printed before deferred copies existed, in the same form: a
/// surface's `Debug` text (which some tests hash) does not change with them.
/// (`pending` and `dependents` are left out on purpose, and `finish_non_exhaustive`
/// would change the text.)
#[allow(clippy::missing_fields_in_debug)]
impl core::fmt::Debug for SlotState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SlotState")
            .field("trim", &self.trim)
            .field("face_modified_while_out", &self.face_modified_while_out)
            .field("cleared_for", &self.cleared_for)
            .finish()
    }
}

/// The slot as it reads ([`CacheSlot::with`]): the copies it owes or is owed are
/// made first, so it prints what it would hold had they been made when deferred.
impl core::fmt::Debug for CacheSlot {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.settle();
        f.debug_tuple("CacheSlot").field(&self.0).finish()
    }
}

impl CacheSlot {
    /// The same slot (an evaluation copy stands for the same surface object).
    fn share(&self) -> Self {
        Self(Arc::clone(&self.0))
    }

    /// Whether `self` and `other` are the same slot (stand for the same surface
    /// object): an identity test, never an ordering.
    fn same(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    fn with<R>(&self, f: impl FnOnce(&mut SlotState) -> R) -> R {
        self.settle();
        f(&mut lock_slot(&self.0))
    }

    /// Makes the deferred copies that involve this slot: the one it is owed, then the
    /// ones it owes, so that every slot reads, and is read, as if the copies had been
    /// made when they were deferred. Neither slot changed in between: each change goes
    /// through [`CacheSlot::with`], which settles first.
    fn settle(&self) {
        let (owed, owes) = {
            let s = lock_slot(&self.0);
            (
                s.pending.as_ref().map(|p| Arc::clone(&p.source)),
                !s.dependents.is_empty(),
            )
        };
        if let Some(source) = owed {
            Self(source).make_owed_copies();
        }
        if owes {
            self.make_owed_copies();
        }
    }

    /// Gives every slot owed a copy of this slot's stored cache its copy (the copy
    /// [`Surface::copy_cache_slot_of`] makes with an identity map), with no two slot
    /// locks held at once.
    fn make_owed_copies(&self) {
        let owed_here = lock_slot(&self.0)
            .pending
            .as_ref()
            .map(|p| Arc::clone(&p.source));
        if let Some(source) = owed_here {
            // (not reached: a slot owed a copy is settled before it is copied from)
            Self(source).make_owed_copies();
        }
        let dependents = core::mem::take(&mut lock_slot(&self.0).dependents);
        for dependent in dependents.iter().filter_map(std::sync::Weak::upgrade) {
            let pending = lock_slot(&dependent).pending.take();
            let Some(pending) = pending.filter(|p| Arc::ptr_eq(&p.source, &self.0)) else {
                continue;
            };
            let copied = match &lock_slot(&self.0).trim {
                TrimCacheSlot::Stored(cache) => cache.map_handles(Ok),
                TrimCacheSlot::Empty | TrimCacheSlot::CheckedOut => continue,
            };
            // (the copy's errors were checked when it was deferred)
            let Ok(mut copy) = copied else {
                continue;
            };
            let surface = copy.base_mut().surface_mut();
            surface.cache_slot = Self(Arc::clone(&dependent));
            surface.owner = pending.owner;
            surface.owner_chain_face = pending.owner_chain_face;
            surface.owner_zone_tol_3d = pending.owner_zone_tol_3d;
            surface.update_owned_bases();
            if copy.base_mut().rekey_trimmed_face().is_ok() {
                Surface::store_trim_cache(copy);
            }
        }
    }
}

/// Locks a slot's state. A poisoned lock only means a panic unwound through
/// [`CacheSlot::with`]; every write leaves the state consistent, so it stays usable.
fn lock_slot(slot: &Mutex<SlotState>) -> std::sync::MutexGuard<'_, SlotState> {
    slot.lock().unwrap_or_else(PoisonError::into_inner)
}

/// `GetOrCreateGwNurbPointer` called from a `const` method of a cone (or cylinder),
/// sphere, torus or surface of revolution that has no NURB yet (a plane and an
/// extrusion keep theirs in their own [`NurbSlot`](crate::nurbs::b_spline_surface)):
/// upstream runs the virtual `MakeNurb` on the object and keeps the result, so every
/// later reader sees it. `SmSurfOfRevolution::MakeNurbWithSweepParams` changes more
/// than the NURB: it may trim the generator (`AdjustSTEPInterval`) and it rebuilds the
/// polar converter. The slot therefore keeps the whole made kind, filled once from
/// `&self`, and [`Surface::kind`] answers it from then on, so `kind()` readers, the copy
/// constructor ([`Clone`]) and `operator==` see the made object, as upstream.
///
/// The cell sits behind an `Arc` so that an evaluation copy (upstream's pointer to the
/// same object, [`Surface::clone_for_evaluation`]) shares it, as it shares a plane's
/// NURB cell: a NURB made through the copy stays on the surface. Every `&mut` access to
/// the kind first moves the made kind into the surface ([`MadeKindSlot::take_for_edit`]),
/// leaving this surface a cell of its own, so an edit applies to the made object (as
/// upstream's edits do) and never reaches another surface sharing the cell. The made
/// kind depends only on the surface's own data, so the result is deterministic.
#[derive(Debug, Default)]
pub struct MadeKindSlot(Arc<std::sync::OnceLock<Box<SurfaceKind>>>);

impl MadeKindSlot {
    /// The same cell (an evaluation copy stands for the same surface object).
    fn shared(&self) -> Self {
        Self(Arc::clone(&self.0))
    }

    /// The made kind, if any.
    pub fn get(&self) -> Option<&SurfaceKind> {
        self.0.get().map(AsRef::as_ref)
    }

    /// Stores `made` when no kind was made yet (the first fill wins, as upstream's
    /// `GetOrCreateGwNurbPointer` makes once) and returns the stored kind.
    pub fn fill(&self, made: SurfaceKind) -> &SurfaceKind {
        self.0.get_or_init(|| Box::new(made))
    }

    /// Takes the made kind out for an edit of this surface and leaves this surface an
    /// empty cell of its own. A cell shared with evaluation copies keeps its kind for
    /// them; this surface then takes an exact copy of it.
    fn take_for_edit(&mut self) -> Option<SurfaceKind> {
        match Arc::try_unwrap(core::mem::take(&mut self.0)) {
            Ok(cell) => cell.into_inner().map(|made| *made),
            Err(shared) => shared.get().map(|made| clone_kind_exact(made)),
        }
    }
}

/// An exact copy of a kind kept in a [`MadeKindSlot`] (a cone, sphere, torus or surface
/// of revolution): the B-spline objects are copied as they are
/// ([`SurfOfRevolution::clone_exact`]), not through the copy constructor's knot fix-up,
/// and a torus keeps its inside-out flag, which its copy constructor resets.
pub fn clone_kind_exact(kind: &SurfaceKind) -> SurfaceKind {
    match kind {
        SurfaceKind::Cone(s) => {
            let mut c = s.as_ref().clone();
            c.rev = s.rev().clone_exact();
            SurfaceKind::Cone(Box::new(c))
        }
        SurfaceKind::Sphere(s) => {
            let mut c = s.as_ref().clone();
            c.base = s.base().clone_exact();
            SurfaceKind::Sphere(Box::new(c))
        }
        SurfaceKind::Torus(s) => {
            let mut c = s.as_ref().clone();
            c.base = s.base().clone_exact();
            c.inside_out = s.inside_out;
            SurfaceKind::Torus(Box::new(c))
        }
        SurfaceKind::SurfOfRevolution(s) => {
            SurfaceKind::SurfOfRevolution(Box::new(s.clone_exact()))
        }
        other => other.clone(),
    }
}

/// The copy constructor: copies the geometry, resets the owner (an owning offset in it
/// then re-owns its base, whose chain no longer reaches a face).
impl Clone for Surface {
    fn clone(&self) -> Self {
        let mut s = Self {
            // (the made kind when a `const` query made the NURB: the copy constructor
            // copies the object as it is)
            kind: self.kind().clone(),
            owner: None,
            owner_chain_face: None,
            owner_zone_tol_3d: None,
            cache_slot: CacheSlot::default(),
            notify_identity: IdentitySlot::new(),
            made_kind: MadeKindSlot::default(),
            boundary_memo: BoundaryMemo::new(),
            singularities_memo: SingularitiesMemo::new(),
            continuity_memo: ContinuityMemo::new(),
            definition: self.definition.clone(),
            fitted_net: self.fitted_net,
        };
        s.update_owned_bases();
        s
    }
}

impl Surface {
    /// Copies an extension for a standalone intersection. A screw support's identical net
    /// keeps its geometry memos between edges. The copied surface owns its own trim cache.
    #[must_use]
    pub fn copy_for_extension_intersection(&self) -> Self {
        let mut copy = self.clone();
        if self.is_unowned_normal_offset_screw()
            && matches!(self.kind(), SurfaceKind::BSpline(net) if net.copies_as_is_for_queries())
        {
            copy.continuity_memo = self.continuity_memo.share();
        }
        copy
    }

    /// A temporary evaluation copy: retain the owner and exact NURBS data rather
    /// than invoking the upstream copy constructor's knot fix-up.
    pub fn clone_for_evaluation(&self) -> Result<Self> {
        self.clone_for_evaluation_depth(0)
    }

    /// A [`Surface::clone_for_evaluation`] that keeps this surface's definition
    /// ([`Surface::procedural_blend`]): a copy an operation builds geometry from, as a shell's
    /// working body does when it offsets each face, where an evaluation copy, which only
    /// evaluates, has none. Only this surface's own definition is kept: a nested surface inside
    /// its kind (an offset's or a STEP surface's base) is still an evaluation copy without one,
    /// as it has no face of its own. Not upstream: a round of an exact class keeps its
    /// definition beside its net (#2485), so a copy that drops it offsets the net instead of the
    /// definition.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::clone_for_evaluation`].
    pub fn clone_for_evaluation_keeping_definition(&self) -> Result<Self> {
        let mut copy = self.clone_for_evaluation()?;
        copy.definition.clone_from(&self.definition);
        Ok(copy)
    }

    /// Check every owned geometry branch before invoking recursive `Clone` impls.
    /// This includes trim curves, curve-on-surface children and volume chains, not only
    /// the surface basis.
    pub fn check_evaluation_copy_depth(&self, initial_depth: usize) -> Result<()> {
        // These stored variants own no nested geometry when no definition is retained.
        // Preserve the depth-limit error
        // through the general walker, but avoid its stack allocation for leaves.
        if initial_depth <= MAX_GEOMETRY_NESTING && self.definition.is_none() {
            use crate::curve::curve::CurveKind;
            let is_leaf_curve = |c: &Curve| {
                matches!(
                    c.kind(),
                    CurveKind::BSpline(_)
                        | CurveKind::Hermite(_)
                        | CurveKind::Hyperbola(_)
                        | CurveKind::Conic(_)
                        | CurveKind::Line(_)
                        | CurveKind::Ellipse(_)
                        | CurveKind::Parabola(_)
                )
            };
            let gen_leaf = |gen: Option<&Curve>| match gen {
                None => true,
                Some(c) => initial_depth < MAX_GEOMETRY_NESTING && is_leaf_curve(c),
            };
            let is_shallow_leaf = match &self.kind {
                SurfaceKind::BSpline(_) | SurfaceKind::BallPatch(_) | SurfaceKind::Plane(_) => true,
                SurfaceKind::Cone(s) => gen_leaf(s.rev().gen_curve()),
                SurfaceKind::Sphere(s) => gen_leaf(s.base().gen_curve()),
                SurfaceKind::Torus(s) => gen_leaf(s.base().gen_curve()),
                SurfaceKind::SurfOfRevolution(s) => gen_leaf(s.gen_curve()),
                SurfaceKind::SurfOfExtrusion(s) => gen_leaf(s.gen_curve()),
                _ => false,
            };
            if is_shallow_leaf {
                return Ok(());
            }
        }
        check_geometry_nesting(
            NestedGeometry::Surface(self),
            initial_depth,
            "surface::surface::p2::clone_for_evaluation",
        )
    }

    /// The same nesting bound for a temporary curve evaluation copy.
    pub fn check_curve_evaluation_copy_depth(
        curve: &Curve,
        initial_depth: usize,
    ) -> Result<()> {
        check_geometry_nesting(
            NestedGeometry::Curve(curve),
            initial_depth,
            "curve::curve::p2::clone_for_evaluation",
        )
    }

    /// Bound a volume chain before its field-wise, exact recursive `Clone`.
    pub(crate) fn check_volume_evaluation_copy_depth(
        volume: &crate::surface::volume::Volume,
        initial_depth: usize,
    ) -> Result<()> {
        check_geometry_nesting(
            NestedGeometry::Volume(volume),
            initial_depth,
            "surface::surface::p2::clone_for_evaluation",
        )
    }
}

/// A root for [`check_geometry_nesting`].
#[derive(Clone, Copy)]
pub enum NestedGeometry<'a> {
    /// A surface and everything it owns.
    Surface(&'a Surface),
    /// A curve and everything it owns.
    Curve(&'a Curve),
    /// A volume map and the rest of its chain.
    Volume(&'a crate::surface::volume::Volume),
}

/// The work stack of [`check_geometry_nesting`]: the first [`PENDING_INLINE`]
/// entries on the stack, the rest on the heap, so the walk of a shallow geometry (an
/// analytic surface and its generating curve, checked on every evaluation)
/// allocates nothing. One last-in, first-out stack: an entry goes inline only while
/// none is on the heap, and the heap ones are taken first.
#[derive(Default)]
pub struct PendingGeometry<'a> {
    inline: [Option<(NestedGeometry<'a>, usize)>; PENDING_INLINE],
    inline_len: usize,
    spill: Vec<(NestedGeometry<'a>, usize)>,
}

impl<'a> PendingGeometry<'a> {
    pub fn push(&mut self, entry: (NestedGeometry<'a>, usize)) {
        if self.spill.is_empty() {
            if let Some(slot) = self.inline.get_mut(self.inline_len) {
                *slot = Some(entry);
                self.inline_len += 1;
                return;
            }
        }
        self.spill.push(entry);
    }

    pub fn pop(&mut self) -> Option<(NestedGeometry<'a>, usize)> {
        if let Some(entry) = self.spill.pop() {
            return Some(entry);
        }
        self.inline_len = self.inline_len.checked_sub(1)?;
        self.inline.get_mut(self.inline_len)?.take()
    }
}

/// Walk `root` without recursion and fail when any owned geometry lies deeper than
/// [`MAX_GEOMETRY_NESTING`], counting `root` itself at `initial_depth`. A wrapper
/// constructor passes its new inner geometry at depth 1.
///
/// # Errors
///
/// `InvalidInput` (at `op`) past [`MAX_GEOMETRY_NESTING`].
pub fn check_geometry_nesting(
    root: NestedGeometry<'_>,
    initial_depth: usize,
    op: &'static str,
) -> Result<()> {
    any_nested_geometry(root, initial_depth, op, |_| false).map(|_| ())
}

/// The walk of [`check_geometry_nesting`], stopping at the first geometry (`root`
/// included) for which `found` holds: whether there is one.
///
/// # Errors
///
/// As [`check_geometry_nesting`], for the geometry walked before the first found.
pub(crate) fn any_nested_geometry(
    root: NestedGeometry<'_>,
    initial_depth: usize,
    op: &'static str,
    mut found: impl FnMut(NestedGeometry<'_>) -> bool,
) -> Result<bool> {
    use crate::curve::curve::CurveKind;
    type Geometry<'a> = NestedGeometry<'a>;
    let mut pending = PendingGeometry::default();
    pending.push((root, initial_depth));
    while let Some((geometry, depth)) = pending.pop() {
        if depth > MAX_GEOMETRY_NESTING {
            return Err(SolidError::invalid_input(
                op,
                "owned geometry nesting exceeds MAX_GEOMETRY_NESTING",
            ));
        }
        if found(geometry) {
            return Ok(true);
        }
        let mut push = |geometry| pending.push((geometry, depth + 1));
        match geometry {
            Geometry::Surface(surface) => {
                use crate::surface::procedural_blend::corner::CornerDefinition;

                if let Some(definition) = &surface.definition {
                    match definition.as_ref() {
                        KeptDefinition::Round(round) => {
                            for support in &round.supports {
                                push(Geometry::Surface(support));
                            }
                        }
                        KeptDefinition::Corner(corner) => match corner {
                            CornerDefinition::Swept(swept) => {
                                push(Geometry::Surface(&swept.common));
                            }
                            CornerDefinition::End(end) => {
                                push(Geometry::Surface(&end.support));
                            }
                            CornerDefinition::Mixed(mixed) => {
                                for blend in &mixed.blends {
                                    push(Geometry::Surface(blend));
                                }
                                push(Geometry::Surface(&mixed.common));
                            }
                            CornerDefinition::TightCorner(tc) => {
                                push(Geometry::Surface(&tc.base));
                                push(Geometry::Surface(&tc.cylinder));
                                for wall in &tc.walls {
                                    push(Geometry::Surface(wall));
                                }
                            }
                            // Clone shares a Setback's fill instead of cloning its surfaces; a
                            // Ball holds a sphere and B-spline boundary curves, nothing nested.
                            CornerDefinition::Setback(_) | CornerDefinition::Ball(_) => {}
                        },
                        // a section blend's definition holds frames, no geometry
                        KeptDefinition::Sweep(_) | KeptDefinition::SectionBlend(_) => {}
                        KeptDefinition::FootBlend(blend) => {
                            for i in 0..2 {
                                if let Some(support) = blend.support(i) {
                                    push(Geometry::Surface(support));
                                }
                            }
                        }
                        KeptDefinition::Draft(draft) => push(Geometry::Surface(&draft.source)),
                        KeptDefinition::Offset(offset) => push(Geometry::Surface(&offset.base)),
                    }
                }
                match &surface.kind {
                    SurfaceKind::BSpline(_) | SurfaceKind::BallPatch(_) | SurfaceKind::Plane(_) => {
                    }
                    SurfaceKind::ProceduralBlend(p) => {
                        for support in p.supports() {
                            push(Geometry::Surface(support));
                        }
                    }
                    SurfaceKind::Cone(s) => {
                        if let Some(c) = s.rev().gen_curve() {
                            push(Geometry::Curve(c));
                        }
                    }
                    SurfaceKind::Sphere(s) => {
                        if let Some(c) = s.base().gen_curve() {
                            push(Geometry::Curve(c));
                        }
                    }
                    SurfaceKind::Torus(s) => {
                        if let Some(c) = s.base().gen_curve() {
                            push(Geometry::Curve(c));
                        }
                    }
                    SurfaceKind::SurfOfRevolution(s) => {
                        if let Some(c) = s.gen_curve() {
                            push(Geometry::Curve(c));
                        }
                    }
                    SurfaceKind::SurfOfExtrusion(s) => {
                        if let Some(c) = s.gen_curve() {
                            push(Geometry::Curve(c));
                        }
                    }
                    SurfaceKind::Step(s) => {
                        if let Some(s) = s.surface() {
                            push(Geometry::Surface(s));
                        }
                    }
                    SurfaceKind::CurveBounded(s) => {
                        for c in s.boundaries_3d().iter().chain(s.boundaries_uv()) {
                            push(Geometry::Curve(c));
                        }
                        push(Geometry::Surface(s.basis()));
                    }
                    SurfaceKind::SrfInVolume(s) => {
                        push(Geometry::Volume(s.volume()));
                        push(Geometry::Surface(s.surface()));
                    }
                    SurfaceKind::OffsetSurface(s) => {
                        push(Geometry::Surface(s.base_surface()));
                        if let Some(e) = s.extended_base_surface() {
                            push(Geometry::Surface(e));
                        }
                    }
                }
            }
            Geometry::Curve(curve) => match curve.kind() {
                CurveKind::Projected(c) => push(Geometry::Curve(c.curve())),
                CurveKind::Iso(c) => push(Geometry::Surface(c.surface())),
                CurveKind::Offset(c) => {
                    if let Some(c) = c.base_curve() {
                        push(Geometry::Curve(c));
                    }
                }
                CurveKind::CrvInVolume(c) => {
                    push(Geometry::Volume(c.volume()));
                    push(Geometry::Curve(c.curve()));
                }
                CurveKind::CrvOnSurf(c) => {
                    push(Geometry::Curve(c.uv_curve()));
                    push(Geometry::Surface(c.surface()));
                }
                CurveKind::TangentField(c) => {
                    push(Geometry::Curve(c.base().uv_curve()));
                    push(Geometry::Surface(c.base().surface()));
                }
                CurveKind::Composite(c) => {
                    for segment in c.segments() {
                        push(Geometry::Curve(&segment.curve));
                    }
                }
                CurveKind::BSpline(_)
                | CurveKind::Hermite(_)
                | CurveKind::Hyperbola(_)
                | CurveKind::Conic(_)
                | CurveKind::Line(_)
                | CurveKind::Ellipse(_)
                | CurveKind::Parabola(_) => {}
            },
            Geometry::Volume(volume) => {
                if let Some(next) = volume.next_map() {
                    push(Geometry::Volume(next));
                }
            }
        }
    }
    Ok(false)
}

impl Surface {
    /// Bounded traversal of compound surfaces for an evaluation copy (at most
    /// [`MAX_GEOMETRY_NESTING`]).
    pub fn clone_for_evaluation_depth(&self, depth: usize) -> Result<Self> {
        self.check_evaluation_copy_depth(depth)?;
        let kind = match &self.kind {
            SurfaceKind::BSpline(s) => SurfaceKind::BSpline(s.clone_exact()),
            SurfaceKind::ProceduralBlend(pb) => {
                SurfaceKind::ProceduralBlend(Box::new(pb.clone_for_evaluation(depth + 1)?))
            }
            SurfaceKind::BallPatch(bp) => SurfaceKind::BallPatch(Box::new(bp.clone_exact())),
            SurfaceKind::Plane(s) => SurfaceKind::Plane(s.clone_shared()),
            SurfaceKind::Cone(s) => SurfaceKind::Cone(Box::new(Cone {
                rev: s.rev().clone_for_evaluation(depth + 1)?,
                base_radius: s.base_radius,
                semi_angle_deg: s.semi_angle_deg,
                inside_out: s.inside_out,
                cylinder: s.cylinder,
            })),
            SurfaceKind::Sphere(s) => SurfaceKind::Sphere(Box::new(Sphere {
                base: s.base().clone_for_evaluation(depth + 1)?,
                radius: s.radius,
                inside_out: s.inside_out,
            })),
            SurfaceKind::Torus(s) => SurfaceKind::Torus(Box::new(Torus {
                base: s.base().clone_for_evaluation(depth + 1)?,
                major_radius: s.major_radius,
                minor_radius: s.minor_radius,
                inside_out: s.inside_out,
            })),
            SurfaceKind::SurfOfRevolution(s) => {
                SurfaceKind::SurfOfRevolution(Box::new(s.clone_for_evaluation(depth + 1)?))
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                SurfaceKind::SurfOfExtrusion(Box::new(s.clone_for_evaluation_shared(depth + 1)?))
            }
            SurfaceKind::Step(s) => SurfaceKind::Step(s.clone_for_evaluation(depth + 1)?),
            SurfaceKind::CurveBounded(s) => {
                SurfaceKind::CurveBounded(s.clone_for_evaluation(depth + 1)?)
            }
            SurfaceKind::SrfInVolume(s) => {
                SurfaceKind::SrfInVolume(Box::new(s.clone_for_evaluation(depth + 1)?))
            }
            SurfaceKind::OffsetSurface(s) => {
                SurfaceKind::OffsetSurface(s.clone_for_evaluation(depth + 1)?)
            }
        };
        Ok(Self {
            kind,
            owner: self.owner,
            owner_chain_face: self.owner_chain_face,
            owner_zone_tol_3d: self.owner_zone_tol_3d,
            cache_slot: self.cache_slot.share(),
            notify_identity: IdentitySlot::new(),
            made_kind: self.made_kind.shared(),
            boundary_memo: BoundaryMemo::new(),
            singularities_memo: SingularitiesMemo::new(),
            continuity_memo: self.continuity_memo.share(),
            // The definition goes, what it says of the net stays; a screw sweep's goes with the
            // copy as its label only, which no evaluation reads, so the exact intersections of
            // a wall (`procedural_sweep::cylinder_section`) still know what it is.
            definition: self.kept_sweep().map(|sweep| {
                let mut label = sweep.clone();
                label.make_label();
                Box::new(KeptDefinition::Sweep(label))
            }),
            fitted_net: self.net_is_fitted(),
        })
    }

    /// Detaches the NURB cells this surface's planes and surfaces of extrusion (and the
    /// made-kind cells of its cones, spheres, tori and surfaces of revolution) share
    /// with evaluation copies, through the whole surface tree (offset, STEP,
    /// curve-bounded and in-volume bases). Iterative (an explicit stack), so no input
    /// depth bound applies. Surfaces held by curves (a curve-bounded surface's trim
    /// curves, generator curves) are not reached.
    pub(crate) fn detach_nurb_cells(&mut self) {
        let mut stack: Vec<&mut Surface> = vec![self];
        while let Some(s) = stack.pop() {
            // (a kept made kind moves into the surface, on a cell of its own)
            s.take_made_kind_for_edit();
            match &mut s.kind {
                SurfaceKind::Plane(p) => p.detach_nurb(),
                SurfaceKind::SurfOfExtrusion(e) => e.detach_nurb(),
                SurfaceKind::ProceduralBlend(p) => stack.extend(p.supports_mut()),
                SurfaceKind::Step(st) => stack.extend(st.nested_surfaces_mut()),
                SurfaceKind::CurveBounded(c) => stack.extend(c.nested_surfaces_mut()),
                SurfaceKind::SrfInVolume(v) => stack.extend(v.nested_surfaces_mut()),
                SurfaceKind::OffsetSurface(o) => stack.extend(o.nested_surfaces_mut()),
                _ => {}
            }
        }
    }

    /// Gives this surface, an evaluation copy ([`Surface::clone_for_evaluation`]) about to
    /// be edited, a cache slot and NURB cells of its own
    /// ([`Surface::detach_nurb_cells`]), so that nothing it caches after its edits reaches
    /// the surface it was copied from.
    pub fn detach_for_edit(&mut self) {
        self.cache_slot = CacheSlot::default();
        self.detach_nurb_cells();
    }

    /// This surface as a B-rep's [`Snapshot`](crate::topology::Snapshot) keeps it: an
    /// exact copy ([`Surface::clone_exact_bounded`]: its kind, its owner, the face its
    /// owner chain reaches and that face's tolerance, its exact round and its made NURB)
    /// under this object's notification identity, with an empty cache slot (a cache an
    /// edit builds on this surface is not the snapshot's).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for geometry nested deeper than `MAX_GEOMETRY_NESTING`.
    pub(crate) fn snapshot_copy(&self) -> Result<Self> {
        self.check_evaluation_copy_depth(0)?;
        let mut copy = self.clone_exact_bounded();
        copy.cache_slot = CacheSlot::default();
        copy.notify_identity = self.notify_identity.duplicate_for_snapshot();
        Ok(copy)
    }

    /// Exact recursive copy after the caller has validated the complete geometry graph.
    #[must_use]
    pub fn clone_exact_bounded(&self) -> Self {
        let kind = match &self.kind {
            SurfaceKind::BSpline(s) => SurfaceKind::BSpline(s.clone_exact()),
            SurfaceKind::ProceduralBlend(pb) => {
                SurfaceKind::ProceduralBlend(Box::new(pb.clone_exact_bounded()))
            }
            SurfaceKind::BallPatch(bp) => SurfaceKind::BallPatch(Box::new(bp.clone_exact())),
            SurfaceKind::Plane(s) => SurfaceKind::Plane(s.clone_shared()),
            SurfaceKind::Cone(s) => {
                let mut c = s.as_ref().clone();
                c.rev = s.rev().clone_exact();
                SurfaceKind::Cone(Box::new(c))
            }
            SurfaceKind::Sphere(s) => {
                let mut c = s.as_ref().clone();
                c.base = s.base().clone_exact();
                SurfaceKind::Sphere(Box::new(c))
            }
            SurfaceKind::Torus(s) => {
                // (an exact evaluation copy: the copy constructor's reset of the
                // inside-out flag does not apply)
                let mut c = s.as_ref().clone();
                c.base = s.base().clone_exact();
                c.inside_out = s.inside_out;
                SurfaceKind::Torus(Box::new(c))
            }
            SurfaceKind::SurfOfRevolution(s) => {
                SurfaceKind::SurfOfRevolution(Box::new(s.clone_exact()))
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                let mut c = s.clone_exact();
                c.base = s.base().clone_exact_shared();
                SurfaceKind::SurfOfExtrusion(Box::new(c))
            }
            SurfaceKind::Step(s) => SurfaceKind::Step(s.clone_exact_bounded()),
            SurfaceKind::CurveBounded(s) => SurfaceKind::CurveBounded(s.clone_exact_bounded()),
            SurfaceKind::SrfInVolume(s) => {
                SurfaceKind::SrfInVolume(Box::new(s.clone_exact_bounded()))
            }
            SurfaceKind::OffsetSurface(s) => SurfaceKind::OffsetSurface(s.clone_exact_bounded()),
        };
        Self {
            kind,
            owner: self.owner,
            owner_chain_face: self.owner_chain_face,
            owner_zone_tol_3d: self.owner_zone_tol_3d,
            cache_slot: self.cache_slot.share(),
            notify_identity: IdentitySlot::new(),
            made_kind: self.made_kind.shared(),
            boundary_memo: BoundaryMemo::new(),
            singularities_memo: SingularitiesMemo::new(),
            continuity_memo: self.continuity_memo.share(),
            definition: self.definition.clone(),
            fitted_net: self.fitted_net,
        }
    }
}

impl From<BSplineSurface> for Surface {
    fn from(s: BSplineSurface) -> Self {
        Self::new(SurfaceKind::BSpline(s))
    }
}

impl From<Cone> for Surface {
    fn from(s: Cone) -> Self {
        Self::new(SurfaceKind::Cone(Box::new(s)))
    }
}

impl From<Torus> for Surface {
    fn from(s: Torus) -> Self {
        Self::new(SurfaceKind::Torus(Box::new(s)))
    }
}

impl From<Sphere> for Surface {
    fn from(s: Sphere) -> Self {
        Self::new(SurfaceKind::Sphere(Box::new(s)))
    }
}

impl From<StepSurface> for Surface {
    fn from(s: StepSurface) -> Self {
        Self::new(SurfaceKind::Step(s))
    }
}

impl From<BallPatch> for Surface {
    fn from(s: BallPatch) -> Self {
        Self::new(SurfaceKind::BallPatch(Box::new(s)))
    }
}

impl From<ProceduralBlend> for Surface {
    fn from(s: ProceduralBlend) -> Self {
        Self::new(SurfaceKind::ProceduralBlend(Box::new(s)))
    }
}

impl From<Plane> for Surface {
    fn from(s: Plane) -> Self {
        Self::new(SurfaceKind::Plane(s))
    }
}

impl From<SurfOfExtrusion> for Surface {
    fn from(s: SurfOfExtrusion) -> Self {
        Self::new(SurfaceKind::SurfOfExtrusion(Box::new(s)))
    }
}

impl From<SurfOfRevolution> for Surface {
    fn from(s: SurfOfRevolution) -> Self {
        Self::new(SurfaceKind::SurfOfRevolution(Box::new(s)))
    }
}

/// The curves of a surface/surface intersection (`GlobalSurfaceIntersect`'s
/// outputs): one entry per intersection curve in each array.
#[derive(Debug, Clone, Default)]
pub struct SurfaceIntersection {
    /// `pOpt3DCurves`: the 3D intersection curves.
    pub curves_3d: Vec<Curve>,
    /// `pOptSurface1UVCurves`: their UV curves on this surface (`None` for a null
    /// entry).
    pub surface1_uv_curves: Vec<Option<Curve>>,
    /// `pOptSurface2UVCurves`: their UV curves on the other surface (`None` for a
    /// null entry).
    pub surface2_uv_curves: Vec<Option<Curve>>,
    /// `pOptCurveTypes`: the kind of each intersection.
    pub curve_types: Vec<TsectCurveType>,
    /// `pOptDeviations`: the maximum distance of each curve from the surfaces.
    pub deviations: Vec<f64>,
}

/// The curve of a point-based surface/surface intersection
/// (`PointBasedSurfaceIntersect`'s outputs). Each member is `None` where upstream
/// leaves the out-param `NULL` or unset (it is set only when exactly one curve was
/// found).
#[derive(Debug, Clone, Default)]
pub struct PointIntersection {
    /// `rp3DCurve`: the 3D curve (`None` when no curve passes through all points).
    pub curve_3d: Option<Curve>,
    /// `rpSurface1UVCurve`: its UV curve on this surface.
    pub surface1_uv_curve: Option<Curve>,
    /// `rpSurface2UVCurve`: its UV curve on the other surface.
    pub surface2_uv_curve: Option<Curve>,
    /// `reCurveType`: the kind of intersection.
    pub curve_type: Option<TsectCurveType>,
    /// `rdDeviation`: the maximum distance between the curve and the surfaces.
    pub deviation: Option<f64>,
}

/// The plane through a set of coplanar curves (`CreatePlaneWith3DCurves`' outputs).
#[derive(Debug, Clone)]
pub struct PlaneWith3dCurves {
    /// `rpNewPlanarSurface`: the plane (a bilinear B-spline, copied with analytics).
    pub plane: Surface,
    /// `sLoopCounts`: the number of curves in each loop.
    pub loop_counts: Vec<usize>,
    /// `sOrderedCurves`: indices into the input curves, ordered into loops (outer
    /// loop counter-clockwise followed by its inner loops clockwise).
    pub ordered_curves: Vec<usize>,
    /// `sOrients`: the orientation of each ordered curve in its loop.
    pub orients: Vec<OrientType>,
    /// `*pOuterLoopCounts`: the number of loops in each outer loop.
    pub outer_loop_counts: Vec<usize>,
}

impl Surface {
    /// The key this surface object is notified under, once a context has issued it one
    /// (the kernel issues it; there is no setter).
    #[must_use]
    pub fn notify_key(&self) -> Option<crate::geom::attribute::ObjectKey> {
        self.notify_identity
            .value()
            .map(crate::geom::attribute::ObjectKey)
    }

    /// The slot of this surface object's notification identity, for the context that
    /// issues it.
    pub fn notify_identity_slot(&mut self) -> &mut IdentitySlot {
        &mut self.notify_identity
    }

    /// A surface of the given kind without owner (and without cache).
    #[must_use]
    pub fn new(kind: SurfaceKind) -> Self {
        Self {
            kind,
            owner: None,
            owner_chain_face: None,
            owner_zone_tol_3d: None,
            cache_slot: CacheSlot::default(),
            notify_identity: IdentitySlot::new(),
            made_kind: MadeKindSlot::default(),
            boundary_memo: BoundaryMemo::new(),
            singularities_memo: SingularitiesMemo::new(),
            continuity_memo: ContinuityMemo::new(),
            definition: None,
            fitted_net: false,
        }
    }

    /// The blend this surface is by its definition (#2485, #2488): a procedural blend, a
    /// round of an exact class or a blend corner's face whose definition this surface (its
    /// net) carries. Every blend face is reached here, whatever its kind; `None` for a
    /// surface that is no blend's.
    #[must_use]
    pub fn procedural_blend(&self) -> Option<BlendRef<'_>> {
        match self.definition.as_deref() {
            Some(KeptDefinition::Round(round)) => {
                return Some(BlendRef::Exact { round, net: self })
            }
            Some(KeptDefinition::Corner(corner)) => {
                return Some(BlendRef::Corner { corner, net: self })
            }
            Some(KeptDefinition::Draft(draft)) => {
                return Some(BlendRef::Draft { draft, net: self })
            }
            Some(KeptDefinition::SectionBlend(blend)) => {
                return Some(BlendRef::SectionBlend { blend, net: self })
            }
            Some(KeptDefinition::FootBlend(blend)) => {
                return Some(BlendRef::FootBlend {
                    blend: blend.as_ref(),
                    net: self,
                })
            }
            Some(KeptDefinition::Sweep(_) | KeptDefinition::Offset(_)) | None => {}
        }
        match self.kind() {
            SurfaceKind::ProceduralBlend(p) => Some(BlendRef::Procedural(p)),
            _ => None,
        }
    }

    /// The swept wall this surface is by its definition (#2572): a B-spline net carrying a
    /// [`ProceduralSweep`]; `None` for any other surface.
    #[must_use]
    pub fn procedural_sweep(&self) -> Option<SweepRef<'_>> {
        match (self.definition.as_deref(), self.kind()) {
            (Some(KeptDefinition::Sweep(sweep)), SurfaceKind::BSpline(net))
                if !sweep.is_label() =>
            {
                Some(SweepRef { sweep, net })
            }
            _ => None,
        }
    }

    /// The screw-swept wall's definition this B-spline net keeps, live or as its label only
    /// ([`ProceduralSweep::is_label`]): what a record names the wall by. `None` for any other
    /// surface.
    #[must_use]
    pub fn kept_sweep(&self) -> Option<&ProceduralSweep> {
        match (self.definition.as_deref(), self.kind()) {
            (Some(KeptDefinition::Sweep(sweep)), SurfaceKind::BSpline(_)) => Some(sweep),
            _ => None,
        }
    }

    /// A live offset screw with no owner or pending face trim context.
    pub fn is_unowned_normal_offset_screw(&self) -> bool {
        self.owner().is_none()
            && self.cache_slot.with(|slot| {
                slot.cleared_for.is_empty() && matches!(slot.trim, TrimCacheSlot::Empty)
            })
            && self
                .kept_sweep()
                .is_some_and(|sweep| !sweep.is_label() && sweep.normal_offset_source().is_some())
    }

    /// Whether the stored net is a fitted approximation of a definition rather than the
    /// surface itself (not upstream): a definition kept with a bound other than 0 (a swept
    /// wall, a Setback or Mixed corner's patch; a bound that is not a number counts), or an
    /// evaluation copy of such a surface, which keeps this though it drops the definition.
    /// A plain B-spline, an analytic surface and a net whose definition is exact (bound 0:
    /// an exact round, a drafted face, a section blend, a Ball, Swept or End corner) are
    /// their nets.
    #[must_use]
    pub fn net_is_fitted(&self) -> bool {
        self.fitted_net
            || self
                .procedural_definition()
                .is_some_and(|d| d.bound() != 0.0)
    }

    /// The definition this surface is the net of, whatever made it (#2572): a blend's
    /// ([`Surface::procedural_blend`]) or a sweep's ([`Surface::procedural_sweep`]).
    #[must_use]
    pub fn procedural_definition(&self) -> Option<DefinitionRef<'_>> {
        if let Some(blend) = self.procedural_blend() {
            return Some(DefinitionRef::Blend(blend));
        }
        if let Some(offset) = self.offset_definition() {
            return Some(DefinitionRef::Offset(offset));
        }
        self.procedural_sweep().map(DefinitionRef::Sweep)
    }

    /// The offset sheet's definition this surface is the net of: a B-spline net keeping
    /// `S + d n` ([`crate::surface::offset_definition`]); `None` for any other surface.
    #[must_use]
    pub fn offset_definition(&self) -> Option<&OffsetDefinition> {
        match (self.definition.as_deref(), self.kind()) {
            (Some(KeptDefinition::Offset(offset)), SurfaceKind::BSpline(_)) => Some(offset),
            _ => None,
        }
    }

    /// The certified bound of the net from the definition it keeps, 0 when it keeps none.
    #[must_use]
    pub fn certified_bound(&self) -> f64 {
        self.procedural_definition().map_or(0.0, |d| d.bound())
    }

    /// Keeps `offset` as the definition of this surface, a certified offset sheet's net.
    pub fn set_offset_definition(&mut self, offset: OffsetDefinition) {
        self.definition = Some(Box::new(KeptDefinition::Offset(offset)));
    }

    /// Keeps `sweep` as the definition of this surface, its net (#2572).
    pub fn set_sweep_definition(&mut self, sweep: ProceduralSweep) {
        self.definition = Some(Box::new(KeptDefinition::Sweep(sweep)));
    }

    /// Keeps `round` as the definition of this surface, its exact net (#2485); `None`
    /// drops any definition kept.
    pub fn set_exact_round(&mut self, round: Option<ExactRound>) {
        self.definition = round.map(|r| Box::new(KeptDefinition::Round(r)));
    }

    /// The definition this surface keeps that reads it through a map of its parameters
    /// (an exact round's leader map #2485, a sweep's #2572), to carry an edit of the net's
    /// parametrisation into it; `None` for any other surface.
    pub fn kept_map_mut(&mut self) -> Option<&mut KeptDefinition> {
        self.definition
            .as_deref_mut()
            .filter(|kept| kept.has_parameter_map())
    }

    /// Keeps `corner` as the definition of this surface, a blend corner's face (#2488).
    pub fn set_corner_definition(&mut self, corner: CornerDefinition) {
        self.definition = Some(Box::new(KeptDefinition::Corner(corner)));
    }

    /// Keeps `draft` as the definition of this surface, a drafted face's
    /// ([`crate::offset::draft`]).
    pub fn set_draft_definition(
        &mut self,
        draft: crate::offset::draft::definition::DraftDefinition,
    ) {
        self.definition = Some(Box::new(KeptDefinition::Draft(draft)));
    }

    /// Keeps `blend` as the definition of this surface, a multi-section blend's net
    /// ([`crate::sweep::section_blend`], #3140).
    pub fn set_section_blend_definition(
        &mut self,
        blend: crate::sweep::section_blend::SectionBlendDefinition,
    ) {
        self.definition = Some(Box::new(KeptDefinition::SectionBlend(blend)));
    }

    /// Keeps `blend` as the definition of this surface, a foot blend's section face's net
    /// ([`crate::blend::foot_blend`], a weld bead's, #15129).
    pub fn set_foot_blend_definition(
        &mut self,
        blend: crate::blend::foot_blend::FootBlendDefinition,
    ) {
        self.definition = Some(Box::new(KeptDefinition::FootBlend(Box::new(blend))));
    }

    /// Drops any definition this surface keeps.
    pub fn clear_definition(&mut self) {
        self.definition = None;
    }

    /// This surface's definition carried onto `piece`, a piece, extension or copy of it
    /// (#2485, #2488). A sweep's (#2572) is read point for point on its B-spline net: a
    /// piece of another kind keeps none, but keeps that its net is fitted, as an evaluation
    /// copy does: it is made from the fitted net, not from the sweep. What an evaluation copy
    /// keeps of a definition it dropped, that its net is fitted ([`Surface::net_is_fitted`]),
    /// is carried too: a copy or piece of such a copy is still a fitted net.
    pub fn carry_definition(&self, mut piece: Self) -> Self {
        piece.fitted_net = self.fitted_net;
        let sweep = matches!(
            self.definition.as_deref(),
            Some(KeptDefinition::Sweep(_) | KeptDefinition::Offset(_))
        );
        if sweep && !matches!(piece.kind(), SurfaceKind::BSpline(_)) {
            piece.definition = None;
            // (the definition goes, what it says of the net stays)
            piece.fitted_net = self.net_is_fitted();
            return piece;
        }
        piece.definition.clone_from(&self.definition);
        piece
    }

    /// Takes this surface's trimmed surface cache out of its cache slot (shared with its
    /// evaluation copies) for use, leaving [`TrimCacheSlot::CheckedOut`] until
    /// [`Surface::store_trim_cache`] returns it: [`TrimCacheSlot::Stored`] with the cache,
    /// whose own surface copy shares this slot again while it is out; otherwise what the
    /// slot holds ([`TrimCacheSlot::Empty`] or [`TrimCacheSlot::CheckedOut`]), unchanged.
    #[must_use]
    pub fn take_trim_cache(&self) -> TrimCacheSlot {
        let taken = self.cache_slot.with(|s| match &s.trim {
            TrimCacheSlot::Stored(_) => core::mem::replace(&mut s.trim, TrimCacheSlot::CheckedOut),
            TrimCacheSlot::Empty => TrimCacheSlot::Empty,
            TrimCacheSlot::CheckedOut => TrimCacheSlot::CheckedOut,
        });
        match taken {
            TrimCacheSlot::Stored(mut cache) => {
                cache.base_mut().surface_mut().cache_slot = self.cache_slot.share();
                TrimCacheSlot::Stored(cache)
            }
            other => other,
        }
    }

    /// Stores `cache` as the trimmed surface cache of the surface it caches (whose cache
    /// slot its own surface copy shares: upstream's
    /// `SmCacheMgr::AddToObjectCache(SM_OC_TRIMSRF, ..)`, or the return of a cache taken
    /// with [`Surface::take_trim_cache`]). A face
    /// modification noted while the cache was out ([`Surface::mark_trim_cache_face_modified`])
    /// is applied to it. The cache's own surface copy then gets a slot of its own, so
    /// that the slot does not own itself.
    pub fn store_trim_cache(mut cache: TrimSrfCache<EntityRef>) {
        let slot = cache.base().surface().cache_slot.share();
        cache.base_mut().surface_mut().cache_slot = CacheSlot::default();
        slot.with(|s| {
            if core::mem::take(&mut s.face_modified_while_out) {
                cache.base_mut().face_was_modified = true;
            }
            s.trim = TrimCacheSlot::Stored(Box::new(cache));
        });
    }

    /// `SetCacheObj(new SmTrimSrfCache(*this))`: attaches a new trimmed surface cache
    /// with the default tolerances and no tree, set up by `configure`, as this
    /// surface's (a caller that makes the cache itself).
    ///
    /// # Errors
    ///
    /// Those of the surface copy.
    pub fn attach_trim_cache(
        &self,
        configure: impl FnOnce(&mut TrimSrfCache<EntityRef>),
    ) -> Result<()> {
        let mut cache = TrimSrfCache::new(
            self.clone_for_evaluation()?,
            crate::surface::surface_cache::p1::SurfaceCacheOptions::default(),
        );
        configure(&mut cache);
        Self::store_trim_cache(cache);
        Ok(())
    }

    /// `SmFace::Notify(SM_NO_PRE_EDIT)` on this face surface's trimmed surface cache
    /// (`GetObjectCache(SM_OC_TRIMSRF, ..)`): sets its `m_bFaceWasModified`; a cache in
    /// use gets it when it is stored again.
    pub fn mark_trim_cache_face_modified(&self) {
        self.cache_slot.with(|s| match &mut s.trim {
            TrimCacheSlot::Stored(cache) => cache.base_mut().face_was_modified = true,
            TrimCacheSlot::CheckedOut => s.face_modified_while_out = true,
            TrimCacheSlot::Empty => {}
        });
    }

    /// Takes the owner of `other` (the same surface object as it is now): a cache's
    /// copy of the surface it caches follows that surface's owner.
    pub fn adopt_owner_of(&mut self, other: &Self) {
        self.owner = other.owner;
        self.owner_chain_face = other.owner_chain_face;
        self.owner_zone_tol_3d = other.owner_zone_tol_3d;
        self.update_owned_bases();
    }

    /// Marks this surface's trimmed surface cache as in use without one having been
    /// stored (a cache under construction: upstream adds it to the queue before its
    /// tree is built).
    pub fn check_out_trim_cache(&self) {
        self.cache_slot.with(|s| s.trim = TrimCacheSlot::CheckedOut);
    }

    /// Whether this surface's cache slot holds a stored trimmed surface cache (not in use)
    /// for which `keep` holds; the slot is only read (not upstream: lets a lookup that
    /// would reuse that cache as it is tell so before it takes it).
    pub fn stored_trim_cache_is(
        &self,
        keep: impl FnOnce(&TrimSrfCache<EntityRef>) -> bool,
    ) -> bool {
        self.cache_slot.with(|s| match &s.trim {
            TrimCacheSlot::Stored(cache) => keep(cache),
            TrimCacheSlot::Empty | TrimCacheSlot::CheckedOut => false,
        })
    }

    /// Deletes this surface's trimmed surface cache (`SmCacheMgr::DeleteObjectsCache(
    /// SM_OC_TRIMSRF, ..)`), or ends a checkout without returning a cache (a build that
    /// failed).
    pub fn delete_trim_cache(&self) {
        self.cache_slot.with(|s| {
            s.trim = TrimCacheSlot::Empty;
            s.face_modified_while_out = false;
        });
    }

    /// Whether this surface's cache slot holds a trimmed surface cache (stored or in
    /// use).
    #[must_use]
    pub fn has_trim_cache(&self) -> bool {
        self.cache_slot
            .with(|s| !matches!(s.trim, TrimCacheSlot::Empty))
    }

    /// Records that face `f`'s `CreateUVTrimCurve(s)` cleared this face surface's owner
    /// (the start of its `SmTemporaryChangeValue<SmObject*>(m_pOwner, NULL)` scope), for
    /// this surface and every copy that shares its cache slot: a face-unaware
    /// `smsurf_GetSurfaceCache` of it in the meantime makes the standalone trimmed cache
    /// upstream keeps on the surface ([`Surface::keep_standalone_trim_cache`]).
    /// [`Surface::end_owner_cleared`] ends it.
    pub fn begin_owner_cleared(&self, f: FaceId) {
        self.cache_slot.with(|s| s.cleared_for.push(f));
    }

    /// Ends the innermost [`Surface::begin_owner_cleared`] scope of face `f`.
    pub fn end_owner_cleared(&self, f: FaceId) {
        self.cache_slot.with(|s| {
            if let Some(i) = s.cleared_for.iter().rposition(|&g| g == f) {
                s.cleared_for.remove(i);
            }
        });
    }

    /// `SmCacheMgrTSrf::CacheMakeOrValidate` keeping the trimmed cache it made with
    /// the surface: for a face surface whose owner is cleared
    /// ([`Surface::begin_owner_cleared`]) and that has no trimmed cache yet, a copy of
    /// the standalone `cache` just built for it (its handles all name the surface,
    /// which becomes the face's) is stored as the surface's trimmed cache, so that the
    /// face's later lookups reuse it as upstream's do. Any other surface keeps nothing
    /// (the port builds its caches afresh).
    ///
    /// # Errors
    ///
    /// Those of the handle mapping (a cache of this surface has only the surface's
    /// handle, so none in practice).
    pub fn keep_standalone_trim_cache<O: Copy + PartialEq>(
        &self,
        cache: &TrimSrfCache<O>,
    ) -> Result<()> {
        let face = self.cache_slot.with(|s| match s.trim {
            TrimCacheSlot::Empty => s.cleared_for.last().copied(),
            TrimCacheSlot::Stored(_) | TrimCacheSlot::CheckedOut => None,
        });
        if let Some(f) = face {
            if cache.base().surface().shares_cache_slot_with(self) {
                Self::store_trim_cache(cache.map_handles(|_| Ok(EntityRef::Face(f)))?);
            }
        }
        Ok(())
    }

    /// Whether this surface's trimmed surface cache is in use (taken out of its slot
    /// by a caller that has not given it back yet).
    #[must_use]
    pub fn trim_cache_in_use(&self) -> bool {
        self.cache_slot
            .with(|s| matches!(s.trim, TrimCacheSlot::CheckedOut))
    }

    /// Gives this surface (a copy of `src` standing for it in a B-rep copied into new
    /// arenas, its owner already renamed) what `src`'s cache slot holds: its kept
    /// trimmed surface cache, the cache's topology handles renamed by
    /// `map` and its face binding keyed to this surface's owner. `src` keeps its own.
    /// Upstream has one surface object, so nothing is copied there; this keeps a copy's
    /// later cache lookups seeing the cache the original's earlier ones made
    /// ([`Clone`] gives a copy an empty slot).
    ///
    /// # Errors
    ///
    /// Those of `map` and of the cache copy; [`SolidError::InvalidInput`] when `src`'s
    /// trimmed cache is in use.
    pub fn copy_cache_slot_of(
        &self,
        src: &Self,
        map: impl Fn(EntityRef) -> Result<EntityRef>,
    ) -> Result<()> {
        match src.take_trim_cache() {
            TrimCacheSlot::Empty => {}
            TrimCacheSlot::CheckedOut => {
                return Err(SolidError::invalid_input(
                    "surface::copy_cache_slot_of",
                    "the trimmed surface cache is in use",
                ))
            }
            TrimCacheSlot::Stored(cache) => {
                let copied = cache.map_handles(&map).and_then(|mut copy| {
                    let surface = copy.base_mut().surface_mut();
                    surface.cache_slot = self.cache_slot.share();
                    surface.adopt_owner_of(self);
                    copy.base_mut().rekey_trimmed_face()?;
                    Ok(copy)
                });
                Self::store_trim_cache(*cache);
                Self::store_trim_cache(copied?);
            }
        }
        Ok(())
    }

    /// [`Surface::copy_cache_slot_of`] with an identity map, made the first time this
    /// surface's slot or `src`'s is used rather than now (not upstream): a trial copy
    /// of a B-rep ([`crate::topology::Brep::clone_for_trial`]) reads few of its faces'
    /// caches. The copy is the one this call would make now, whenever it is made: the
    /// owner it takes is this surface's now, and neither slot changes before it is made
    /// ([`CacheSlot::settle`]). Its errors are found now, without copying
    /// ([`TrimSrfCache::mapped_state`]). `self` must have a slot of its own, with no
    /// cache yet ([`Surface::detach_for_edit`]).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::copy_cache_slot_of`].
    pub(crate) fn defer_cache_copy_of(&self, src: &Self) -> Result<()> {
        let dependent = Arc::downgrade(&self.cache_slot.0);
        let deferred = src.cache_slot.with(|s| {
            let deferred = match &s.trim {
                TrimCacheSlot::Empty => false,
                TrimCacheSlot::CheckedOut => {
                    return Err(SolidError::invalid_input(
                        "surface::copy_cache_slot_of",
                        "the trimmed surface cache is in use",
                    ))
                }
                TrimCacheSlot::Stored(cache) => {
                    cache.mapped_state(|o| o)?;
                    true
                }
            };
            if deferred {
                s.dependents.retain(|d| d.strong_count() > 0);
                s.dependents.push(dependent);
            }
            Ok(deferred)
        })?;
        if deferred {
            self.cache_slot.with(|s| {
                s.pending = Some(PendingCopy {
                    source: Arc::clone(&src.cache_slot.0),
                    owner: self.owner,
                    owner_chain_face: self.owner_chain_face,
                    owner_zone_tol_3d: self.owner_zone_tol_3d,
                });
            });
        }
        Ok(())
    }

    /// Makes this surface share `other`'s cache slot: `self` is a copy that stands for
    /// the same surface object (a private snapshot of a B-rep standing for the B-rep
    /// itself).
    pub fn share_cache_slot_of(&mut self, other: &Self) {
        self.cache_slot = other.cache_slot.share();
    }

    /// Whether `self` and `other` share one cache slot (stand for the same surface
    /// object).
    #[must_use]
    pub fn shares_cache_slot_with(&self, other: &Self) -> bool {
        self.cache_slot.same(&other.cache_slot)
    }

    /// A copy as [`Clone`] that shares this surface's cache slot, standing for the same
    /// surface object as far as its caches go: a cache built on the copy is this
    /// surface's (a port-side stand-in for one upstream surface pointer).
    #[must_use]
    pub fn clone_sharing_cache(&self) -> Self {
        let mut copy = self.clone();
        copy.cache_slot = self.cache_slot.share();
        copy
    }

    /// The boundary curve memo of `CoincidenceCheck` (see `BoundaryMemo`).
    pub const fn boundary_memo(&self) -> &BoundaryMemo {
        &self.boundary_memo
    }

    /// Not upstream: the digest `digest` makes of this surface's exact net
    /// ([`crate::surface::surface::exact_pieces::exact_nurbs_surface`], the net
    /// `NetSurface::of_exact` reads), made once and kept (`BoundaryMemo`; a copy starts
    /// without it, an edit drops it). Kept as it is first made: the net is this surface's
    /// own data (a B-spline's, a ball patch's) or the NURB its kind makes once and keeps
    /// ([`Self::kind_with_nurb`], a plane's or an extrusion's NURB slot), so every later
    /// read of the net, through any kernel, reads the same bits, and the digest of those
    /// bits is the one `digest` would make again.
    pub fn exact_net_digest(
        &self,
        digest: impl FnOnce() -> crate::geom::content::ContentId,
    ) -> crate::geom::content::ContentId {
        *self.boundary_memo.1.get_or_init(digest)
    }

    /// The memo of the singular sides `GetSingularities` finds (see `SingularitiesMemo`).
    pub const fn singularities_memo(&self) -> &SingularitiesMemo {
        &self.singularities_memo
    }

    /// The memo of the continuity arrays [`Surface::continuities`] computes (see
    /// `ContinuityMemo`).
    pub const fn continuity_memo(&self) -> &ContinuityMemo {
        &self.continuity_memo
    }

    /// The memo of the polar boxes the surface's caches build (see `PolarMemo`): kept in the
    /// continuity memo, which an exact copy shares, a [`Clone`] starts afresh and an edit
    /// replaces, as this memo needs, and which `Debug` does not print.
    pub const fn polar_memo(&self) -> &PolarMemo {
        self.continuity_memo.polar()
    }

    /// The memo of the decomposition the surface's trimmed caches start from (see
    /// `BaseTreeMemo`): kept in the continuity memo, as [`Surface::polar_memo`].
    pub const fn base_tree_memo(&self) -> &BaseTreeMemo {
        self.continuity_memo.base_tree()
    }

    /// The concrete kind: once a `const` query made a cone's, sphere's, torus's or
    /// surface of revolution's missing NURB ([`Surface::kind_with_nurb`]), the made kind
    /// kept on this surface (`MadeKindSlot`), as upstream keeps the made NURB on the
    /// object.
    #[must_use]
    pub fn kind(&self) -> &SurfaceKind {
        self.made_kind.get().unwrap_or(&self.kind)
    }

    /// The surface whose geometry this one is: through every curve-bounded layer, its
    /// basis surface (a curve-bounded surface is its basis over the same parameters:
    /// [`crate::surface::curve_bounded_surface`]); any other surface itself.
    #[must_use]
    pub fn geometry(&self) -> &Self {
        let mut s = self;
        // (bounded: construction caps the nesting at MAX_GEOMETRY_NESTING)
        while let SurfaceKind::CurveBounded(c) = s.kind() {
            s = c.basis();
        }
        s
    }

    /// Moves a kind made by [`Surface::kind_with_nurb`] into this surface before an
    /// edit (the edit applies to the made object, as upstream's), detaching it from the
    /// evaluation copies sharing the cell.
    pub fn take_made_kind_for_edit(&mut self) {
        if let Some(made) = self.made_kind.take_for_edit() {
            self.kind = made;
        }
    }

    /// Not upstream: the content digest of this surface ([`crate::geom::content`]): equal
    /// for two surfaces that evaluate alike bit for bit, whichever objects they are; `None`
    /// for a kind that has no digest yet or a surface keeping a blend's definition.
    #[must_use]
    pub fn content_id(&self) -> Option<crate::geom::content::ContentId> {
        crate::geom::content::content_id(self)
    }

    /// The concrete kind, mutable: a kind made by [`Surface::kind_with_nurb`] is moved
    /// into the surface first, and a plane's or extrusion's NURB cell (and a made kind's
    /// cell) is detached from the evaluation copies sharing it, so an edit applies to
    /// the made object and stays with this surface.
    pub fn kind_mut(&mut self) -> &mut SurfaceKind {
        self.take_made_kind_for_edit();
        match &mut self.kind {
            SurfaceKind::Plane(s) => s.detach_nurb(),
            SurfaceKind::SurfOfExtrusion(s) => s.detach_nurb(),
            _ => {}
        }
        // an edit makes another surface value: start an empty boundary memo
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        &mut self.kind
    }

    /// Whether a made kind is kept ([`MadeKindSlot`]; for tests).
    #[cfg(feature = "test-support")]
    pub fn has_made_nurb(&self) -> bool {
        self.made_kind.get().is_some()
    }

    /// Whether `self` and `other` share one made-kind cell (stand for the same surface
    /// object; for tests).
    #[cfg(feature = "test-support")]
    pub fn shares_made_kind_with(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.made_kind.0, &other.made_kind.0)
    }

    /// The concrete kind, by value (a made kind, [`Surface::kind`], when one is kept).
    #[must_use]
    pub fn into_kind(mut self) -> SurfaceKind {
        self.take_made_kind_for_edit();
        self.kind
    }

    /// The owner (`GetOwner`).
    #[must_use]
    pub const fn owner(&self) -> Option<ObjectRef> {
        self.owner
    }

    /// The owner, mutable (`m_pOwner`; [`Surface::set_owner`] is `SetOwner`, which also
    /// keeps the bases this surface owns in step).
    pub fn owner_mut(&mut self) -> &mut Option<ObjectRef> {
        &mut self.owner
    }

    /// The face reached through a surface owner (see the field).
    pub(crate) const fn owner_chain_face(&self) -> Option<ObjectRef> {
        self.owner_chain_face
    }

    /// Makes this surface owned by an owning surface (`m_pSurface->SetOwner(this)`)
    /// whose own owner chain reaches `chain_face`, and passes that down to the bases
    /// this surface owns in turn.
    pub fn set_surface_owner(&mut self, owner: ObjectRef, chain_face: Option<ObjectRef>) {
        self.owner = Some(owner);
        self.owner_chain_face = chain_face;
        // a new owner chain: the cached face tolerance belonged to the old one
        self.owner_zone_tol_3d = None;
        self.update_owned_bases();
    }

    /// Restores an owner state copied from another surface (for a field-wise copy of an
    /// owning surface: [`Clone`] resets the owner), and passes it down the bases this
    /// surface owns.
    pub fn restore_owner_state(&mut self, from: &Self) {
        self.owner = from.owner;
        self.owner_chain_face = from.owner_chain_face;
        self.owner_zone_tol_3d = from.owner_zone_tol_3d;
        self.update_owned_bases();
    }

    /// A copy standing for this same object where upstream shares it (the base of a
    /// non-owning `SmOffsetSurface` is the caller's surface, owner included):
    /// [`Clone`] resets the owner, this keeps it.
    pub fn clone_keeping_owner(&self) -> Self {
        let mut c = self.clone();
        c.restore_owner_state(self);
        c
    }

    /// Passes the face this surface reaches down the chain of bases it owns (an owning
    /// offset's base, its base's base, ...). Iterative: the chain length is bounded by
    /// `MAX_SURFACE_NESTING` at construction but is walked without recursion.
    pub(crate) fn update_owned_bases(&mut self) {
        let face = self.reached_face();
        // the bases reach the same face, so they carry its cached tolerance too
        let tol = face.zip(self.owner_zone_tol_3d());
        let mut cur = self;
        while let SurfaceKind::OffsetSurface(off) = &mut cur.kind {
            let Some(base) = off.owned_base_mut() else {
                break;
            };
            base.owner = Some(crate::surface::offset_surface::BASE_OWNER);
            base.owner_chain_face = face;
            base.owner_zone_tol_3d = tol;
            cur = base;
        }
    }

    /// The zone tolerance of the owning face (`GetFace()->GetTolerance()`,
    /// `SmFace::m_sZoneTol3d`), when the B-rep has recorded it on this surface
    /// ([`Surface::set_owner_zone_tol_3d`]); `None` for a surface without face, or for a
    /// bare owner handle whose B-rep never recorded the face's tolerance.
    #[must_use]
    pub fn owner_zone_tol_3d(&self) -> Option<f64> {
        match (self.reached_face(), self.owner_zone_tol_3d) {
            (Some(face), Some((cached, tol))) if face == cached => Some(tol),
            _ => None,
        }
    }

    /// Records the zone tolerance of the face this surface reaches (`None` clears it),
    /// and passes it down the bases this surface owns. Called by the B-rep wherever a
    /// face record's surface or tolerance changes; a surface reaching no face records
    /// nothing.
    pub fn set_owner_zone_tol_3d(&mut self, tol: Option<f64>) {
        self.owner_zone_tol_3d = tol.and_then(|t| self.reached_face().map(|f| (f, t)));
        self.update_owned_bases();
    }

    /// `GetFace() ? GetFace()->GetTolerance() : none`: `Ok(None)` for a surface without
    /// face, the cached face tolerance ([`Surface::owner_zone_tol_3d`]) for one with a
    /// face.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::face`]; [`SolidError::Unported`] (`SmFace::GetTolerance`,
    /// `topology.face_p2`) for a surface with a face whose B-rep has not recorded the
    /// face's tolerance on it (a bare owner handle: the surface cannot reach the B-rep).
    pub fn face_zone_tol_3d(&self) -> Result<Option<f64>> {
        if self.face()?.is_none() {
            return Ok(None);
        }
        match self.owner_zone_tol_3d() {
            Some(tol) => Ok(Some(tol)),
            // UNPORTED(topology.face_p2): SmFace::GetTolerance (a bare face handle
            // without the tolerance its B-rep records here)
            // Proof (unreachable): a B-rep face's surface always carries the face
            // tolerance: Brep::add_face_record and each set_owner(Some(face)) rebind (merge
            // adapter, sweep store, brep p7, primitive merge) call
            // sync_face_surface_tolerance; 0 hits in the green difftest sweep, only
            // hand-built owners in unit tests reach this.
            None => Err(SolidError::unported(
                "SmFace::GetTolerance",
                "topology.face_p2",
            )),
        }
    }

    /// `GetFace()`'s result: the owner when it is a face, the face reached through a
    /// surface owner, else none.
    pub fn reached_face(&self) -> Option<ObjectRef> {
        match self.owner {
            Some(o) if o.type_code == crate::geom::assert_array::labels::FACE_TYPE => Some(o),
            Some(o) if crate::surface::surface::p1::is_surface_type(o.type_code) => {
                self.owner_chain_face
            }
            _ => None,
        }
    }

    // ---- type queries ---------------------------------------------------------------

    /// The type code (`GetType`).
    #[must_use]
    pub fn type_code(&self) -> i64 {
        match &self.kind {
            SurfaceKind::BSpline(_) => BSplineSurface::TYPE,
            SurfaceKind::ProceduralBlend(s) => s.type_code(),
            SurfaceKind::BallPatch(s) => s.type_code(),
            SurfaceKind::CurveBounded(s) => s.type_code(),
            SurfaceKind::Step(s) => s.type_code(),
            SurfaceKind::SrfInVolume(s) => s.type_code(),
            SurfaceKind::Plane(s) => s.type_code(),
            SurfaceKind::Cone(s) => s.type_code(),
            SurfaceKind::Sphere(s) => s.type_code(),
            SurfaceKind::Torus(s) => s.type_code(),
            SurfaceKind::SurfOfRevolution(s) => s.type_code(),
            SurfaceKind::SurfOfExtrusion(s) => s.type_code(),
            SurfaceKind::OffsetSurface(s) => s.type_code(),
        }
    }

    /// The type name (`GetTypeString`).
    #[must_use]
    pub fn type_string(&self) -> &'static str {
        match &self.kind {
            SurfaceKind::BSpline(s) => s.type_string(),
            SurfaceKind::ProceduralBlend(s) => s.type_string(),
            SurfaceKind::BallPatch(s) => s.type_string(),
            SurfaceKind::CurveBounded(s) => s.type_string(),
            SurfaceKind::Step(s) => s.type_string(),
            SurfaceKind::SrfInVolume(s) => s.type_string(),
            SurfaceKind::Plane(s) => s.type_string(),
            SurfaceKind::Cone(s) => s.type_string(),
            SurfaceKind::Sphere(s) => s.type_string(),
            SurfaceKind::Torus(s) => s.type_string(),
            SurfaceKind::SurfOfRevolution(s) => s.type_string(),
            SurfaceKind::SurfOfExtrusion(s) => s.type_string(),
            SurfaceKind::OffsetSurface(s) => s.type_string(),
        }
    }

    /// The class name (`GetClassString`).
    #[must_use]
    pub fn class_string(&self) -> &'static str {
        match &self.kind {
            SurfaceKind::BSpline(s) => s.class_string(),
            SurfaceKind::ProceduralBlend(s) => s.class_string(),
            SurfaceKind::BallPatch(s) => s.class_string(),
            SurfaceKind::CurveBounded(s) => s.class_string(),
            SurfaceKind::Step(s) => s.class_string(),
            SurfaceKind::SrfInVolume(s) => s.class_string(),
            SurfaceKind::Plane(s) => s.class_string(),
            SurfaceKind::Cone(s) => s.class_string(),
            SurfaceKind::Sphere(s) => s.class_string(),
            SurfaceKind::Torus(s) => s.class_string(),
            SurfaceKind::SurfOfRevolution(s) => s.class_string(),
            SurfaceKind::SurfOfExtrusion(s) => s.class_string(),
            SurfaceKind::OffsetSurface(s) => s.class_string(),
        }
    }

    /// `IsKindOf`: the concrete type or one of its base types.
    ///
    /// # Errors
    ///
    /// Those of the kind's `IsKindOf`.
    pub fn is_kind_of(&self, t: i64) -> Result<bool> {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.is_kind_of(t),
            SurfaceKind::ProceduralBlend(s) => s.is_kind_of(t),
            SurfaceKind::BallPatch(s) => s.is_kind_of(t),
            SurfaceKind::CurveBounded(s) => Ok(s.is_kind_of(t)),
            SurfaceKind::Step(_) => Ok(StepSurface::is_kind_of(t)),
            SurfaceKind::SrfInVolume(s) => Ok(s.is_kind_of(t)),
            SurfaceKind::Plane(s) => s.is_kind_of(t),
            SurfaceKind::Cone(s) => s.is_kind_of(t),
            SurfaceKind::Sphere(s) => s.is_kind_of(t),
            SurfaceKind::Torus(s) => s.is_kind_of(t),
            SurfaceKind::SurfOfRevolution(s) => s.is_kind_of(t),
            SurfaceKind::SurfOfExtrusion(s) => s.is_kind_of(t),
            SurfaceKind::OffsetSurface(_) => Ok(OffsetSurface::is_kind_of(t)),
        }
    }

    // ---- simple queries -------------------------------------------------------------

    /// The natural parameter domain (`GetNaturalUVDomain`) as far as it is built, without
    /// a kernel: unlike upstream, which makes a missing NURB first, a lazy cone, sphere,
    /// torus or surface of revolution (no NURB yet) answers its NURB-less base's empty
    /// domain. Callers that hold a kernel use [`Surface::natural_uv_domain_with_nurb`];
    /// this is for surfaces known to be built (B-splines, planes, made NURBs) and for
    /// kernel-free code.
    #[must_use]
    pub fn natural_uv_domain_if_built(&self) -> Extent2d {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.natural_uv_domain(),
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                s.natural_uv_domain()
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                s.natural_uv_domain()
            }
            SurfaceKind::CurveBounded(s) => s.natural_uv_domain(),
            SurfaceKind::Step(s) => s.natural_uv_domain(),
            SurfaceKind::SrfInVolume(s) => s.natural_uv_domain(),
            SurfaceKind::Plane(s) => s.natural_uv_domain(),
            SurfaceKind::Cone(s) => s.rev().base().natural_uv_domain(),
            SurfaceKind::SurfOfRevolution(s) => s.base().natural_uv_domain(),
            SurfaceKind::SurfOfExtrusion(s) => s.natural_uv_domain_for_query(),
            SurfaceKind::Sphere(s) => s.base().base().natural_uv_domain(),
            SurfaceKind::Torus(s) => s.base().base().natural_uv_domain(),
            SurfaceKind::OffsetSurface(s) => s.natural_uv_domain(),
        }
    }

    /// The STEP parameter domain (`GetSTEPUVDomain`; the plane's analytic domain,
    /// else the base default, the natural domain).
    #[must_use]
    pub fn step_uv_domain(&self) -> Extent2d {
        match self.kind() {
            SurfaceKind::Plane(s) => s.step_uv_domain(),
            SurfaceKind::Cone(s) => s.rev().step_uv_domain(),
            SurfaceKind::Sphere(s) => s.step_uv_domain(),
            // (GetSTEPUVDomain is not overridden)
            SurfaceKind::Torus(s) => s.base().step_uv_domain(),
            SurfaceKind::SurfOfRevolution(s) => s.step_uv_domain(),
            SurfaceKind::SurfOfExtrusion(s) => s.step_uv_domain(),
            SurfaceKind::SrfInVolume(s) => s.step_uv_domain(),
            SurfaceKind::BSpline(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::Step(_)
            | SurfaceKind::OffsetSurface(_) => base_step_uv_domain(self),
        }
    }

    /// The degree in `param`'s direction (`GetDegree`).
    #[must_use]
    pub fn degree(&self, param: SurfParamType) -> usize {
        match self.kind() {
            SurfaceKind::BSpline(s) => s.degree(param),
            SurfaceKind::ProceduralBlend(pb) => {
                let s = pb.net();
                s.degree(param)
            }
            SurfaceKind::BallPatch(bp) => {
                let s = bp.net();
                s.degree(param)
            }
            SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) => base_degree(),
            SurfaceKind::SrfInVolume(s) => s.degree(param),
            SurfaceKind::Plane(s) => s.base_for_query().degree(param),
            SurfaceKind::Cone(s) => s.rev().base().degree(param),
            SurfaceKind::SurfOfRevolution(s) => s.base().degree(param),
            SurfaceKind::SurfOfExtrusion(s) => s.base().degree(param),
            SurfaceKind::Sphere(s) => s.base().base().degree(param),
            SurfaceKind::Torus(s) => s.base().base().degree(param),
            SurfaceKind::OffsetSurface(s) => s.degree(),
        }
    }

    /// Whether this surface is a cone, sphere, torus or surface of revolution without
    /// NURB (one [`Surface::kind_with_nurb`] makes and keeps).
    pub fn revolution_nurb_missing(&self) -> bool {
        match self.kind() {
            SurfaceKind::Cone(s) => s.rev().base().gw_nurb().is_none(),
            SurfaceKind::Sphere(s) => s.base().base().gw_nurb().is_none(),
            SurfaceKind::Torus(s) => s.base().base().gw_nurb().is_none(),
            SurfaceKind::SurfOfRevolution(s) => s.base().gw_nurb().is_none(),
            _ => false,
        }
    }

    /// Whether an analytic [`Self::step_inversion`] answered
    /// (`SmSurface::STEPInversionAnswered`, the SolidCraft fork's tangency-labs/smlib
    /// dfc7cb6): it succeeded, or failed with an answer's cause: the point is off the
    /// surface ([`SurfaceFailure::PointOffSurface`]) or outside a surface of revolution's
    /// sweep ([`SurfaceFailure::PointOutsideSweep`]), or their phrase forms. Any other
    /// cause is a failure.
    #[must_use]
    pub fn step_inversion_answered<T>(status: &Result<T>) -> bool {
        match status {
            Ok(_) => true,
            Err(e) => matches!(
                e.surface_failure(),
                Some(
                    SurfaceFailure::PointOffSurface
                        | SurfaceFailure::OffSurface(_)
                        | SurfaceFailure::PointOutsideSweep
                        | SurfaceFailure::OutsideDomain(_)
                )
            ),
        }
    }

    /// Not upstream (#22596): whether this surface keeps a definition it is the net of (a
    /// blend's, an offset's or a sweep's): a move transforms it with its net, and
    /// [`Surface::restore_kind`] does not set it back.
    pub fn keeps_definition(&self) -> bool {
        self.definition.is_some()
    }

    /// Not upstream (#22596): this surface's geometry set back to `kind`, a copy of its kind from
    /// before a temporary move away, in place of the move back
    /// ([`crate::topology::brep::p5::transform_temporarily`]), clearing what a transform clears
    /// (the made kind, the memos and the stored trimmed-surface cache); the owners and identity
    /// stay. `false`, and nothing changed, for a surface with a kept definition, which moves with
    /// its net.
    pub fn restore_kind(&mut self, kind: &SurfaceKind) -> bool {
        if self.keeps_definition() {
            return false;
        }
        self.take_made_kind_for_edit();
        self.boundary_memo = BoundaryMemo::new();
        self.singularities_memo = SingularitiesMemo::new();
        self.continuity_memo = ContinuityMemo::new();
        delete_stored_trim_cache(&self.cache_slot);
        self.kind = kind.clone();
        true
    }

    /// Whether [`Surface::transform`] is this surface's own edit of its own data: a plane, a
    /// cone, a sphere, a torus or a B-spline that is the net of no kept definition. `false` for
    /// a kind with no transform (the base `SM_ERR`: curve bounded, step), for a kind that moves
    /// through other geometry it holds (a revolution's or an extrusion's curve, an offset's
    /// base, a volume's, a blend's supports), and for the net of a kept definition, which
    /// moves with it and may refuse. Read by a caller that must know before it moves a copy
    /// whether the move is the surface's alone (#27205).
    #[must_use]
    pub fn transforms_by_itself(&self) -> bool {
        self.definition.is_none()
            && match &self.kind {
                SurfaceKind::Plane(_)
                | SurfaceKind::Cone(_)
                | SurfaceKind::Sphere(_)
                | SurfaceKind::Torus(_)
                | SurfaceKind::BSpline(_) => true,
                SurfaceKind::SurfOfRevolution(_)
                | SurfaceKind::SurfOfExtrusion(_)
                | SurfaceKind::ProceduralBlend(_)
                | SurfaceKind::BallPatch(_)
                | SurfaceKind::CurveBounded(_)
                | SurfaceKind::Step(_)
                | SurfaceKind::OffsetSurface(_)
                | SurfaceKind::SrfInVolume(_) => false,
            }
    }

    /// An exact round's definition carried onto `continuation`, this surface's own NURBS
    /// net continued Natural (`surface::extend`'s analytic kinds): the analytic class
    /// continued, still on S (#2487). A corner's face (#2488), whose net continued leaves its
    /// patch's definition, carries none.
    pub fn carry_round_on_continuation(&self, continuation: Self) -> Self {
        if matches!(self.definition.as_deref(), Some(KeptDefinition::Round(_))) {
            self.carry_definition(continuation)
        } else {
            continuation
        }
    }
}

/// A proved common ellipse plane with a canvas enclosing certified curve hulls.
/// The caller supplies loop order independently; no sampled nesting is used here.
///
/// # Errors
///
/// A missing common ellipse support, unavailable certified curve bounds, or a
/// degenerate or nonfinite canvas; errors from the curve bounds.
pub fn plane_on_ellipses(k: &Kernel, curves: &[Curve]) -> Result<Surface> {
    const OP: &str = "surface::plane_on_ellipses";
    let frame = common_ellipse_plane(curves)?
        .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::NoCommonEllipsePlane))?;
    let mut bounds = crate::geom::extent3d::Extent3d::new();
    for curve in curves {
        let extent = curve
            .certified_bounding_box(k, &curve.natural_interval())?
            .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::EllipseBoundsNotCertified))?;
        bounds = bounds.union(&extent);
    }
    ellipse_plane_canvas(frame, bounds)
}

fn ellipse_plane_canvas(
    frame: Axis2Placement,
    extent: crate::geom::extent3d::Extent3d,
) -> Result<Surface> {
    use crate::blend::fillet_section::interval::Ivl;
    let sphere = extent.sphere_bound();
    let (face_center, face_radius) = (sphere.center, sphere.radius);
    let box_expansion = 1.1;
    // The canvas grows the curves' bounding sphere by 10%, as
    // `Surface::create_plane_with_3d_curves` does; the support S is the
    // analytic curve's stored origin and axes.
    let components = |v: Vec3| [Ivl::from(v.x), Ivl::from(v.y), Ivl::from(v.z)];
    let norm = |v: [Ivl; 3]| {
        v.into_iter()
            .map(|v| v * v)
            .fold(Ivl::from(0.0), |a, b| a + b)
            .sqrt()
    };
    let [xx, xy, xz] = components(frame.x_axis());
    let [yx, yy, yz] = components(frame.y_axis());
    let normal_length = norm([xy * yz - xz * yy, xz * yx - xx * yz, xx * yy - xy * yx]);
    let [cx, cy, cz] = components(face_center);
    let [ox, oy, oz] = components(frame.origin());
    let distance = norm([cx - ox, cy - oy, cz - oz]);
    let radius = Ivl::from(box_expansion) * (Ivl::from(face_radius) + distance);
    // Dual-basis bounds also cover stored frames whose axes are not
    // exactly unit length or orthogonal. Rounded intervals enclose the
    // division; they do not decide whether the curves share a plane.
    let u = (radius * norm([yx, yy, yz]) / normal_length).hi;
    let v = (radius * norm([xx, xy, xz]) / normal_length).hi;
    if !(normal_length.lo > 0.0 && u.is_finite() && u > 0.0 && v.is_finite() && v > 0.0) {
        return Err(SolidError::surface(
            "surface::plane_on_ellipses",
            SurfaceFailure::PlaneCanvasNotFinite,
        ));
    }
    Ok(Surface::from(Plane::from_stored(
        frame,
        Vec2::new(1.0, 1.0),
        Extent2d::from_bounds(-u, -v, u, v),
        BSplineSurface::new(),
    )))
}

/// The exact plane of an all-ellipse boundary (`None` when a curve is not an
/// ellipse). Ellipses off the first one's stored plane are refused rather than
/// fitted within a tolerance.
fn common_ellipse_plane(curves: &[Curve]) -> Result<Option<Axis2Placement>> {
    use crate::curve::curve::CurveKind;
    use crate::geom::expansion as exact;
    if !curves
        .iter()
        .all(|c| matches!(c.kind(), CurveKind::Ellipse(_)))
    {
        return Ok(None);
    }
    let Some(CurveKind::Ellipse(first)) = curves.first().map(Curve::kind) else {
        return Ok(None);
    };
    let frame = *first.position();
    let (x, y) = (frame.x_axis(), frame.y_axis());
    let bad = || {
        SolidError::surface(
            "surface::plane_on_ellipses",
            SurfaceFailure::EllipsesNotOnOneExactPlane,
        )
    };
    let origin = exact::det3(x, y, frame.origin()).ok_or_else(bad)?;
    for curve in curves {
        let CurveKind::Ellipse(ellipse) = curve.kind() else {
            return Err(bad());
        };
        let other = ellipse.position();
        let in_plane = exact::det3(x, y, other.origin())
            .is_some_and(|d| exact::is_zero(&exact::sub(&d, &origin)));
        if !in_plane
            || exact::det3(x, y, other.x_axis()).is_none_or(|d| !exact::is_zero(&d))
            || exact::det3(x, y, other.y_axis()).is_none_or(|d| !exact::is_zero(&d))
        {
            return Err(bad());
        }
    }
    Ok(Some(frame))
}

/// Not upstream: the starts [`join_touching_loops`] compares, each curve's start (as its
/// loop runs it) evaluated once, on its first use. The search walks its pairs in upstream's
/// order and evaluates a start where upstream first does, so it evaluates the same curves in
/// the same order (the same first failing one) and compares the same values: a curve's
/// start depends on the curve and its orientation only.
///
/// A pair of loops is passed over only when every start of both is already known, all
/// finite, and their boxes are farther apart along some axis than the tolerance (with
/// margin, [`join_skip_tolerance`]): then no start of one is within the tolerance of a
/// start of the other, so upstream compares them all and joins nothing. Passing over a pair
/// evaluates nothing (its starts are known), so the evaluations are not reordered.
pub struct JoinStarts {
    /// Each curve's start run forwards (`[0]`) and backwards (`[1]`), once evaluated.
    pub known: Vec<[Option<Point3>; 2]>,
}

impl JoinStarts {
    pub fn new(curve_count: usize) -> Self {
        Self {
            known: vec![[None, None]; curve_count],
        }
    }

    pub fn slot((index, orient): (usize, OrientType)) -> (usize, usize) {
        (index, usize::from(orient != OrientType::Same))
    }

    /// The start already evaluated for `member`, if any.
    pub fn known(&self, member: (usize, OrientType)) -> Option<Point3> {
        let (index, side) = Self::slot(member);
        self.known.get(index)?.get(side).copied().flatten()
    }

    /// The box of the starts of loop `at` (`members`), kept in `boxes` once known; `None`
    /// while a start of the loop is not yet evaluated or when one is not finite (or the
    /// loop is empty).
    pub fn loop_box(
        &self,
        boxes: &mut [Option<LoopStartBox>],
        at: usize,
        members: &[(usize, OrientType)],
    ) -> Option<LoopStartBox> {
        if let Some(known) = boxes.get(at).copied().flatten() {
            return Some(known);
        }
        let mut found: Option<LoopStartBox> = None;
        for &member in members {
            let p = self.known(member)?;
            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                return None;
            }
            found = Some(match found {
                None => LoopStartBox { lo: p, hi: p },
                Some(b) => LoopStartBox {
                    lo: Point3::new(b.lo.x.min(p.x), b.lo.y.min(p.y), b.lo.z.min(p.z)),
                    hi: Point3::new(b.hi.x.max(p.x), b.hi.y.max(p.y), b.hi.z.max(p.z)),
                },
            });
        }
        if let (Some(slot), Some(b)) = (boxes.get_mut(at), found) {
            *slot = Some(b);
        }
        found
    }
}

// ---- base-class defaults ----------------------------------------------------------------

/// `SmSurface::Copy`: `SM_ERR`.
pub fn base_copy() -> Result<Surface> {
    Err(base_err())
}

/// `SmSurface::CopyAndAddAnalytics`: `Copy`, which fails for the base class.
pub fn base_copy_and_add_analytics() -> Result<Surface> {
    base_copy()
}

/// `SmSurface::GetSTEPUVDomain`: the natural domain of `surface`.
#[must_use]
pub fn base_step_uv_domain(surface: &Surface) -> Extent2d {
    // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
    surface.natural_uv_domain_if_built()
}

/// `SmSurface::GlobalSurfaceIntersect`: the intersection curves of `this` over
/// `uv_domain` with `other` over `other_uv_domain`, through `SmAdvSurfaceIntersector`
/// (the general intersection of the kinds without an override, and the fall-back of the
/// overrides): [`crate::intersect::surface_intersector::p5::do_intersection`].
///
/// # Errors
///
/// A screw-swept wall's definition (live or its label) and its net, for the exact
/// intersections a wall has in closed form.
pub fn screw_wall(s: &Surface) -> Option<(&ProceduralSweep, &BSplineSurface)> {
    match (s.kept_sweep(), s.kind()) {
        (Some(sweep), SurfaceKind::BSpline(net)) => Some((sweep, net)),
        _ => None,
    }
}

/// `SmSurface::IntersectWithPlane`: `SM_ERR` (no output is set).
pub fn base_intersect_with_plane() -> Result<(bool, SurfaceIntersection)> {
    Err(base_err())
}

/// `SmSurface::SplitAt`: `SM_ERR`.
pub fn base_split_at() -> Result<(Surface, Surface)> {
    Err(base_err())
}

/// `SmSurface::Notify` of an edited surface ([`Surface::swap_uv_notifying`]): its
/// `SM_NO_PRE_EDIT` deletes the stored trimmed surface cache
/// (`SmCacheMgr::DeleteObjectsCache(SM_OC_TRIMSRF, this)`; a cache in use stays with
/// its caller), then `notify` gets the event (`SmAObject::Notify`).
pub fn edit_notify(
    cache_slot: &CacheSlot,
    slot: &mut IdentitySlot,
    type_code: i64,
    notify: &mut SurfaceEditNotify<'_>,
    operation: NotifyOperation,
) -> Result<()> {
    if operation == NotifyOperation::PreEdit {
        delete_stored_trim_cache(cache_slot);
    }
    notify(slot, type_code, operation)
}

/// `SmCacheMgr::DeleteObjectsCache(SM_OC_TRIMSRF, this)` of `SmSurface::Notify`'s
/// `SM_NO_PRE_EDIT`: the stored trimmed surface cache goes (a cache in use stays with
/// its caller).
pub fn delete_stored_trim_cache(cache_slot: &CacheSlot) {
    cache_slot.with(|s| {
        if matches!(s.trim, TrimCacheSlot::Stored(_)) {
            s.trim = TrimCacheSlot::Empty;
            s.face_modified_while_out = false;
        }
    });
}

/// `SmSurface::Notify`: drops the surface's trimmed-surface cache before an edit and
/// on destruction, then passes the notification to `SmAObject::Notify`.
///
/// # Errors
///
/// Those of `SmCacheMgr::DeleteObjectsCache` and `SmAObject::Notify`.
pub fn notify<T>(
    caches: &mut CacheStore<T>,
    object: &mut AObject,
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) -> Result<()> {
    match operation {
        NotifyOperation::PreEdit | NotifyOperation::Destruction => {
            a_object::delete_objects_cache(caches, object)?;
        }
        // SM_NO_UNKNOWN only prints a message; every other event has nothing to do here
        _ => {}
    }

    // Propagate notification up hierarchy
    a_object::notify(attributes, context, operation, this, data1, data2, data3)
}

/// The options controlling how derivative surfaces are built
/// (`SmDerivSurfDefinition`; see `SmSurface.h` for their meaning).
#[derive(Debug, Clone, Copy)]
pub struct DerivSurfDefinition<'c> {
    /// `m_lNumSamples`.
    pub num_samples: u64,
    /// `m_eTangencyType`.
    pub tangency_type: TangencyType,
    /// `m_dStartDerivDirAngleDeg`.
    pub start_deriv_dir_angle_deg: f64,
    /// `m_dEndDerivDirAngleDeg`.
    pub end_deriv_dir_angle_deg: f64,
    /// `m_pTangentReference` (not owned).
    pub tangent_reference: Option<&'c Curve>,
    /// `m_dStartTanLength`.
    pub start_tan_length: f64,
    /// `m_dEndTanScale`.
    pub end_tan_scale: f64,
    /// `m_dStartAngleDeg`.
    pub start_angle_deg: f64,
    /// `m_dEndAngleDeg`.
    pub end_angle_deg: f64,
    /// `m_vVector`.
    pub vector: Vec3,
    /// `m_eCurvatureType`.
    pub curvature_type: CurvatureType,
    /// `m_eBlendEndType`.
    pub blend_end_type: BlendEndType,
    /// `m_dStartRadius`.
    pub start_radius: f64,
    /// `m_dEndRadScale`.
    pub end_rad_scale: f64,
    /// `m_pCurvatureReference` (not owned).
    pub curvature_reference: Option<&'c Curve>,
    /// `m_bFlipCurvature`.
    pub flip_curvature: bool,
}

impl Default for DerivSurfDefinition<'_> {
    /// `SmDerivSurfDefinition()`: 100 samples, matching neighbours, G2 from the
    /// surface, no cusps, unit start tangent length and end tangent scale, zero
    /// angles, radii and vector, no reference curves.
    fn default() -> Self {
        Self {
            num_samples: 100,
            tangency_type: TangencyType::MatchNeighbors, // preserve previous behavior
            start_deriv_dir_angle_deg: 0.0,
            end_deriv_dir_angle_deg: 0.0,
            tangent_reference: None,
            start_tan_length: 1.0,
            end_tan_scale: 1.0,
            start_angle_deg: 0.0,
            end_angle_deg: 0.0,
            vector: Vec3::new(0.0, 0.0, 0.0),
            curvature_type: CurvatureType::G2FromSurface,
            blend_end_type: BlendEndType::NoCusp,
            start_radius: 0.0,
            end_rad_scale: 0.0,
            curvature_reference: None,
            flip_curvature: false,
        }
    }
}

/// The `SM_ASSERT_BOOLEAN_REPORT` / `SM_ASSERT_VALUE_REPORT` macros of
/// `SmDerivSurfDefinition::AssertValid` (release build: the predicate always runs):
/// `true` when `passed`; otherwise, with a list, a report for test `test_index`
/// (tolerance `tol`, value `val`) is added unless an equal one is there.
fn deriv_report(
    list: &mut Option<&mut AssertArray>,
    key: ObjectKey,
    test_index: u64,
    passed: bool,
    tol: f64,
    val: f64,
) -> Result<bool> {
    if passed {
        if let Some(l) = list.as_deref_mut() {
            l.set_last_add(false);
        }
        return Ok(true);
    }
    if let Some(l) = list.as_deref_mut() {
        let r = AssertReport::new(ReportSpec {
            reporter: Some(key),
            test_index,
            test_class: DERIV_SURF_DEFINITION_TYPE,
            owner: Some(key),
            owner_type: DERIV_SURF_DEFINITION_TYPE,
            owner_type_string: Some(DerivSurfDefinition::CLASS_STRING),
            other: None,
            other_type: 0,
            other_type_string: Some("NULL"),
            tol3d: tol3d(tol),
            value: val,
            list_index: 0,
            message: None,
        })?;
        l.add_unique_delete_duplicate(r);
    }
    Ok(false)
}

impl DerivSurfDefinition<'_> {
    /// `GetClassString()`.
    pub const CLASS_STRING: &'static str = "SmDerivSurfDefinition";
    /// `GetTypeString()`.
    pub const TYPE_STRING: &'static str = "SmDerivSurfDefinition_TYPE";
    /// `SmDerivSurfDefinition_TYPE`.
    pub const TYPE: i64 = DERIV_SURF_DEFINITION_TYPE;

    /// The class name (`GetClassString`).
    #[must_use]
    pub fn class_string(&self) -> &'static str {
        Self::CLASS_STRING
    }

    /// The class type (`GetClassType`).
    #[must_use]
    pub const fn class_type(&self) -> i64 {
        Self::TYPE
    }

    /// Whether the surface is built from a surface boundary curve
    /// (`IsFromSurfaceBoundaryCurve`).
    #[must_use]
    pub fn is_from_surface_boundary_curve(&self) -> bool {
        self.tangency_type == TangencyType::NoTangency
            || self.tangency_type == TangencyType::TanToEdges
            || self.tangency_type == TangencyType::MatchNeighbors
            || self.tangency_type == TangencyType::DirToReferenceCurve
    }

    /// The number of cross derivatives the curvature type needs (`GetNumDerivs`).
    #[must_use]
    pub const fn num_derivs(&self) -> usize {
        match self.curvature_type {
            CurvatureType::NoCurvature => 1,
            CurvatureType::G3FromSurface => 3,
            CurvatureType::G2FromSurface
            | CurvatureType::G2FromCurve
            | CurvatureType::FromParameters => 2,
        }
    }

    /// Whether the stored options are consistent (`AssertValid`); failed checks are
    /// reported to `list` (as object `key`).
    ///
    /// # Errors
    ///
    /// Those of [`AssertReport::new`].
    pub fn assert_valid(&self, list: Option<&mut AssertArray>, key: ObjectKey) -> Result<bool> {
        type T = TangencyType;
        type C = CurvatureType;
        let mut list = list;
        let tt = self.tangency_type;
        let ct = self.curvature_type;

        // init return
        let mut rtn = true;

        // Building from a basecurve or a surface boundary curve
        let base_curve = tt == T::G1FromCurve
            || tt == T::AlongVector
            || tt == T::PerpendicularToVector
            || tt == T::ParallelToCurvature
            || tt == T::PerpendicularToCurvature;

        // enough sample points
        rtn &= deriv_report(
            &mut list,
            key,
            0,
            self.num_samples >= 1,
            UNDEF_DOUBLE,
            UNDEF_DOUBLE,
        )?;

        // m_dStartDerivDirAngleDeg, m_dEndDerivDirAngleDeg limited to +/-360 degrees
        let start = self.start_deriv_dir_angle_deg;
        let end = self.end_deriv_dir_angle_deg;
        let ok = (tt != T::TanToEdges && tt != T::MatchNeighbors)
            || (is_contained(start, -360.0, 360.0) && is_contained(end, -360.0, 360.0));
        let val = if start < -360.0 || start > 360.0 {
            start
        } else {
            end
        };
        rtn &= deriv_report(&mut list, key, 1, ok, EFF_ZERO, val)?;

        // CrossTangent reference
        let has_ref = self.tangent_reference.is_some();
        #[allow(clippy::nonminimal_bool)] // upstream's predicate, kept as written
        let ok = (base_curve && tt == T::G1FromCurve && has_ref)
            || (!base_curve && tt == T::DirToReferenceCurve && has_ref)
            || !has_ref;
        rtn &= deriv_report(&mut list, key, 2, ok, UNDEF_DOUBLE, UNDEF_DOUBLE)?;

        // CrossTangent length interpolation
        let ok = self.start_tan_length >= 0.0 && self.end_tan_scale >= 0.0;
        let val = smos_max(self.start_tan_length, self.end_tan_scale);
        rtn &= deriv_report(&mut list, key, 3, ok, 0.0, val)?;

        // Rotate angles about basecurve limited to +/-360 degrees
        let start = self.start_angle_deg;
        let end = self.end_angle_deg;
        let ok = is_contained(start, -360.0, 360.0) && is_contained(end, -360.0, 360.0);
        let val = if start < -360.0 || start > 360.0 {
            start
        } else {
            end
        };
        rtn &= deriv_report(&mut list, key, 4, ok, EFF_ZERO, val)?;

        // m_vVector value
        let ok = (tt != T::AlongVector && tt != T::PerpendicularToVector)
            || self.vector.is_initialized();
        rtn &= deriv_report(&mut list, key, 5, ok, UNDEF_DOUBLE, UNDEF_DOUBLE)?;

        // curvature type
        let ok = (base_curve && (ct == C::G2FromCurve || ct == C::FromParameters))
            || (!base_curve && (ct == C::G2FromSurface || ct == C::G3FromSurface))
            || ct == C::NoCurvature;
        rtn &= deriv_report(&mut list, key, 6, ok, UNDEF_DOUBLE, UNDEF_DOUBLE)?;

        // Dvv lengths
        let ok = self.start_radius >= 0.0 && self.end_rad_scale >= 0.0;
        let val = smos_max(self.start_radius, self.end_rad_scale);
        rtn &= deriv_report(&mut list, key, 7, ok, 0.0, val)?;

        let ok = ct != C::G2FromCurve || self.curvature_reference.is_some();
        rtn &= deriv_report(&mut list, key, 8, ok, UNDEF_DOUBLE, UNDEF_DOUBLE)?;

        // all done
        Ok(rtn)
    }

    /// One cross-section curve per sample (`CreateCrossSectionCurves`): a uniform
    /// interpolating curve of degree `2 * derivatives + 1` on `[0, 1]` with the given
    /// start position and derivatives and the given end values or, without end
    /// values, the values at `s = 1` of the start Taylor series.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for arrays of different sizes, a derivative without the lower ones,
    /// end values not matching the start values' orders, or end derivatives without
    /// end positions (and vice versa); those of
    /// [`BSplineCurve::create_interpolating_curve`].
    pub fn create_cross_section_curves(
        &self,
        values: &CrossSectionValues<'_>,
    ) -> Result<Vec<BSplineCurve>> {
        let err = || SolidError::surface(OP_DERIV, SurfaceFailure::CrossSectionValuesDisagree);
        let n = values.start_pos.len();
        let size_ok = |a: Option<&[Vec3]>| a.is_none_or(|a| a.len() == n);
        let start2 = values.start_2nd_derivs;
        let start3 = values.start_3rd_derivs;
        let end_pos = values.end_pos;
        let end1 = values.end_1st_derivs;
        let end2 = values.end_2nd_derivs;
        let end3 = values.end_3rd_derivs;

        // size constraint
        if values.start_1st_derivs.len() != n
            || !size_ok(start2)
            || !size_ok(start3)
            || !size_ok(end_pos)
            || !size_ok(end1)
            || !size_ok(end2)
            || !size_ok(end3)
        {
            return Err(err());
        }

        // lesser derivative constraint
        if (start3.is_some() && start2.is_none())
            || (end3.is_some() && end2.is_none())
            || (end2.is_some() && end1.is_none())
            || (end1.is_some() && end_pos.is_none())
        {
            return Err(err());
        }

        // just start or matching end and start value constraints
        if end3.is_some() != start3.is_some() || end2.is_some() != start2.is_some() {
            return Err(err());
        }

        // start pos and 1st deriv are always required - just require end pos when end 1st derivs are given
        if end1.is_some() != end_pos.is_some() {
            return Err(err());
        }

        // pick crossSection degree high enough to interpolate all the given end values
        let num_derivatives: usize = if start3.is_some() {
            3
        } else if start2.is_some() {
            2
        } else {
            1
        };
        let degree = num_derivatives * 2 + 1;

        // CreateInterpolatingCurve() locals
        let mut tgt_pnts = [Vec3::UNDEF; 2];
        let mut tgt_1sts = [Vec3::UNDEF; 2];
        let mut tgt_higher = vec![Vec3::UNDEF; if num_derivatives == 3 { 4 } else { 2 }];
        let mut c = Vec3::new(0.0, 0.0, 0.0);
        let mut d = Vec3::new(0.0, 0.0, 0.0);
        let out_of_range = || {
            SolidError::surface(
                OP_DERIV,
                SurfaceFailure::Defect {
                    why: "a cross-section value index is out of range, though the size checks \
                          above match every array to the sample count and size the buffers",
                },
            )
        };
        let at = |a: &[Vec3], i: usize| a.get(i).copied().ok_or_else(out_of_range);
        let set = |a: &mut [Vec3], i: usize, v: Vec3| -> Result<()> {
            *a.get_mut(i).ok_or_else(out_of_range)? = v;
            Ok(())
        };

        let mut cross_sections = Vec::with_capacity(n);
        // for every sample input
        for ii in 0..n {
            let p0 = at(values.start_pos, ii)?;
            let d0 = at(values.start_1st_derivs, ii)?;
            // shuffle start input for CreateInterpolatingCurve() call
            tgt_pnts[0] = p0;
            tgt_1sts[0] = d0;
            if let Some(s2) = start2 {
                set(&mut tgt_higher, 0, at(s2, ii)?)?;
            }
            if let Some(s3) = start3 {
                set(&mut tgt_higher, 2, at(s3, ii)?)?;
            }

            if let (Some(ep), Some(e1)) = (end_pos, end1) {
                // given end values
                tgt_pnts[1] = at(ep, ii)?;
                tgt_1sts[1] = at(e1, ii)?;
                if let Some(e2) = end2 {
                    set(&mut tgt_higher, 1, at(e2, ii)?)?;
                }
                if let Some(e3) = end3 {
                    set(&mut tgt_higher, 3, at(e3, ii)?)?;
                }
            } else {
                // Compute end points using 1st, 2nd, or 3rd degree taylor series approximation
                // get high order taylor series coefficients
                if let Some(s2) = start2 {
                    c = at(s2, ii)?;
                }
                if let (Some(s2), Some(_)) = (start2, start3) {
                    // upstream reads the 2nd derivatives here
                    d = at(s2, ii)?;
                }

                // Compute CrossSection(s) for s = 1
                tgt_pnts[1] = p0 + d0 + c / 2.0 + d / 6.0;
                tgt_1sts[1] = d0 + c + d / 2.0;
                if start2.is_some() {
                    set(&mut tgt_higher, 1, c + d)?;
                }
                if start3.is_some() {
                    set(&mut tgt_higher, 3, d)?;
                }
            }

            // build an interpolating curve that equals target values at Curve(0) evaluations
            let curve = BSplineCurve::create_interpolating_curve(
                ParamMethod::Uniform,
                3,
                degree,
                &tgt_pnts,
                &tgt_1sts,
                if num_derivatives >= 2 {
                    Some(&tgt_higher)
                } else {
                    None
                },
                false,
            )?;
            cross_sections.push(curve);
        }

        Ok(cross_sections)
    }
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub(crate) use crate::error::SM_ERR_UNKNOWN;

impl Surface {
    /// Not upstream (#20158): the content digest of how this surface evaluates and drops
    /// points ([`Surface::evaluate_point`], [`Surface::drop_point`],
    /// [`Surface::natural_uv_domain_with_nurb`]). Unlike [`crate::geom::content::Content`],
    /// this ignores `definition` and `fitted_net` because direct evaluation and point drop
    /// read only [`Surface::kind`] (and [`Surface::face_zone_tol_3d`] /
    /// [`Kernel::blend_net_tolerance`], which the caller digests alongside this), and also
    /// covers [`SurfaceKind::ProceduralBlend`] iteratively (bounded to 32 nested surfaces,
    /// no recursion) so swept, lofted, and filleted faces all get a digest.
    pub fn eval_content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        use crate::geom::content::Content;
        const MAX_EVAL_SURFACES: usize = 32;
        let mut stack = vec![self];
        let mut visited = 0usize;
        while let Some(surface) = stack.pop() {
            visited += 1;
            if visited > MAX_EVAL_SURFACES {
                return None;
            }
            let Self {
                kind: _,
                owner: _,
                owner_chain_face: _,
                owner_zone_tol_3d: _,
                cache_slot: _,
                notify_identity: _,
                made_kind: _,
                boundary_memo: _,
                singularities_memo: _,
                continuity_memo: _,
                definition: _,
                fitted_net: _,
            } = surface;
            match surface.kind() {
                SurfaceKind::BSpline(s) => {
                    d.tag(1);
                    s.write_evaluation_content(d)?;
                }
                SurfaceKind::Plane(s) => {
                    d.tag(2);
                    s.content(d)?;
                }
                SurfaceKind::Cone(s) => {
                    d.tag(3);
                    s.content(d)?;
                }
                SurfaceKind::Sphere(s) => {
                    d.tag(4);
                    s.content(d)?;
                }
                SurfaceKind::Torus(s) => {
                    d.tag(5);
                    s.content(d)?;
                }
                SurfaceKind::SurfOfRevolution(s) => {
                    d.tag(6);
                    s.content(d)?;
                }
                SurfaceKind::SurfOfExtrusion(s) => {
                    d.tag(7);
                    s.content(d)?;
                }
                SurfaceKind::ProceduralBlend(pb) => {
                    d.tag(8);
                    pb.eval_content_head(d)?;
                    stack.push(&pb.def.supports[1]);
                    stack.push(&pb.def.supports[0]);
                }
                // check-once: an offset (a shell's or a thicken's face), as it evaluates: its
                // distance, flags and extension, then its base
                SurfaceKind::OffsetSurface(s) => {
                    d.tag(9);
                    s.content_head(d, Surface::eval_content)?;
                    stack.push(s.base_surface());
                }
                _ => return None,
            }
        }
        Some(())
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]): the kind as it evaluates
/// (with the NURB a cone, sphere or torus made, [`Surface::kind`]). The owners, the
/// tolerance recorded from the face reached (a copy has neither) and the notification
/// identity say which object the surface is and who owns it, not what it is; a digest of a
/// neighbourhood writes the face's tolerance itself. The cache slot and the memos are caches.
/// A surface that keeps a corner's, a draft's or a section blend's definition, and the kinds
/// that hold other surfaces or volumes with state of their own, have no digest yet; a surface
/// of revolution or extrusion has its generator curve's (none for a curve kind with none), and
/// an offset its base's (none for a base with none).
impl crate::geom::content::Content for Surface {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            kind: _,
            owner: _,
            owner_chain_face: _,
            owner_zone_tol_3d: _,
            cache_slot: _,
            notify_identity: _,
            made_kind: _,
            boundary_memo: _,
            singularities_memo: _,
            continuity_memo: _,
            definition,
            fitted_net: _,
        } = self;
        // Not upstream (#11615): of the kept definitions, a screw-swept wall's has a digest
        // (a thread's or a coil's), a certified offset sheet's and an exact round's (check-once:
        // a shell's faces and a plane or cylinder fillet's, so a later feature's check meets them
        // as clean instead of testing them against their exact definitions again), each written
        // before its net with whether the net is fitted to it; the others (corners, drafts,
        // section and foot blends) have none yet, so their faces are never clean
        if let Some(definition) = definition {
            match definition.as_ref() {
                KeptDefinition::Sweep(sweep) => {
                    d.tag(0x5EE9);
                    sweep.content(d)?;
                }
                KeptDefinition::Offset(offset) => {
                    d.tag(0x0FF5);
                    offset.content(d)?;
                }
                KeptDefinition::Round(round) => {
                    d.tag(0xE0D7);
                    round.content(d)?;
                }
                _ => return None,
            }
            d.bool(self.net_is_fitted());
        }
        match self.kind() {
            SurfaceKind::BSpline(s) => {
                d.tag(1);
                s.content(d)
            }
            SurfaceKind::Plane(s) => {
                d.tag(2);
                s.content(d)
            }
            SurfaceKind::Cone(s) => {
                d.tag(3);
                s.content(d)
            }
            SurfaceKind::Sphere(s) => {
                d.tag(4);
                s.content(d)
            }
            SurfaceKind::Torus(s) => {
                d.tag(5);
                s.content(d)
            }
            // check-once: a surface of revolution or of extrusion (a plane or cylinder fillet's
            // round, a revolved or extruded face), as it evaluates: its generator through the
            // curve's own digest (none for a curve kind with none), with the tags
            // [`Surface::eval_content`] writes them under
            SurfaceKind::SurfOfRevolution(s) => {
                d.tag(6);
                s.content(d)
            }
            SurfaceKind::SurfOfExtrusion(s) => {
                d.tag(7);
                s.content(d)
            }
            // Not upstream: a procedural blend (a round rolled between two faces), as it
            // evaluates and drops points ([`Surface::eval_content`]: its net and definition)
            // with whether its net is fitted, and its two supports' own digests. So the faces
            // and edges of a fillet a later operation leaves as they were are met again as clean,
            // not measured again on the exact blend at every step after it. A support with no
            // digest of its own (another blend among them) leaves the blend with none, as before.
            SurfaceKind::ProceduralBlend(pb) => {
                d.tag(8);
                pb.eval_content_head(d)?;
                d.bool(self.net_is_fitted());
                for support in &pb.def.supports {
                    if matches!(support.kind(), SurfaceKind::ProceduralBlend(_)) {
                        return None;
                    }
                    support.content(d)?;
                }
                Some(())
            }
            // check-once: an offset (a shell's or a thicken's face): its distance, flags and
            // extension ([`OffsetSurface::content_head`]) and its base's own digest, under the
            // tag [`Surface::eval_content`] writes it with. So an edge's gap to such a face is
            // sampled once (`FitGapMemo`) and the body check keeps the face clean.
            SurfaceKind::OffsetSurface(s) => {
                d.tag(9);
                s.content_head(d, crate::geom::content::Content::content)?;
                s.base_surface().content(d)
            }
            _ => None,
        }
    }
}
