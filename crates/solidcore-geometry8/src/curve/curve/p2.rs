// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmCurve`, part 2: the curve object ([`Curve`]: a concrete curve kind plus the
//! owner pointer) with its type queries, equality and owner links, the virtual
//! interface of `SmCurve` dispatched over the curve kinds (evaluation, knots, ends,
//! degree and control point counts, parameterisation edits, trimming, copying,
//! analytic conversion, reading from a database stream), the base-class numerics
//! (sampled length, STEP evaluation, Frenet frames, continuity between two curves,
//! chord step-off, splitting, the surface gap sampler), the file-static helpers of
//! the Hermite approximation and tessellation drivers, and the box tests of the
//! curve global solvers.
//!
//! Upstream: `source/SMLib/src/SmCurve.cpp`, `source/SMLib/inc/SmCurve.h`.
//!
//! | Rust                                              | Upstream                                         |
//! |---------------------------------------------------|--------------------------------------------------|
//! | [`Curve`], [`CurveKind`]                          | `SmCurve` (and its derived classes)              |
//! | `Drop` (implicit), `Clone`                        | `~SmCurve`, copy constructor (owner reset)       |
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`Curve::type_code`], [`Curve::type_string`], [`Curve::class_string`] | `GetType`, `GetClassType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`is_kind_of`], [`Curve::is_kind_of`]             | `SmCurve::IsKindOf`                              |
//! | [`Curve::approx_eq`]                              | `operator==`                                     |
//! | [`Curve::owner`], [`Curve::set_owner`], [`OwnerChange`] | `GetOwner`, `SetOwner`                     |
//! | [`Curve::notify_key`] | (none: the object's kernel-issued identity in notifications; CO-PORTED by `topology.brep_p3`) |
//! | [`Curve::edge`]                                   | `GetEdge`                                        |
//! | [`notify`]                                        | `SmCurve::Notify`                                |
//! | [`CurveEvaluate`]                                 | the evaluation virtuals the base numerics call   |
//! | [`Curve::calculate_continuities`]                 | `CalculateContinuities`                          |
//! | [`Curve::convert_to_2d`]                          | `ConvertTo2D`                                    |
//! | [`Curve::create_analytic_curve`]                  | `CreateAnalyticCurve`                            |
//! | [`Curve::copy`]                                   | `Copy`                                           |
//! | [`Curve::drop_point_fast`]                        | `DropPointFast`                                  |
//! | [`Curve::evaluate`], [`Curve::evaluate_point`]    | `Evaluate`, `EvaluatePoint`                      |
//! | [`Curve::degree`], [`Curve::dim`], [`Curve::natural_interval`] | `GetDegree`, `GetDim`, `GetNaturalInterval` |
//! | [`Curve::number_natural_knots`], [`Curve::number_control_points`] | `GetNumberNaturalKnots`, `GetNumberControlPoints` |
//! | [`Curve::is_analytic`], [`Curve::is_bounded`], [`Curve::is_rational`] | `IsAnalytic`, `IsBounded`, `IsRational` |
//! | [`Curve::has_repeated_end_control_points`]        | `HasRepeatedEndControlPoints`                    |
//! | [`Curve::reverse_parameterization`], [`Curve::edit_parameterization`] | `ReverseParameterization`, `EditParameterization` |
//! | [`Curve::step_inversion`]                         | `STEPInversion`                                  |
//! | [`Curve::transform`], [`Curve::trim`]             | `Transform`, `Trim`                              |
//! | [`Curve::knots`], [`Curve::ends`], [`base_ends`]  | `GetKnots`, `GetEnds`                            |
//! | [`Curve::null_segments`]                          | `GetNullSegments` (`SmBSplineCurve`'s override)  |
//! | [`Curve::intersect_with_line`], [`LineIntersection`] | `IntersectWithLine`                           |
//! | [`approximate_length`], [`Curve::approximate_length`] | `ApproximateLength`                          |
//! | [`Curve::convert_t_from_nurbs_to_step`], [`Curve::convert_t_from_step_to_nurbs`] | `ConvertTFromNURBSToSTEP`, `ConvertTFromSTEPToNURBS` |
//! | [`Curve::create_by_split_curve`]                  | `CreateBySplitCurve`                             |
//! | [`Curve::surface_max_distance_between`], [`SurfaceGap`] | `SurfaceMaxDistanceBetween`              |
//! | [`evaluate_step`]                                 | `EvaluateSTEP`                                   |
//! | [`euclidian_step_off`], [`StepOff`]               | `EuclidianStepOff`                               |
//! | [`evaluate_geometric`]                            | `EvaluateGeometric`                              |
//! | [`evaluate_continuity`], [`CurveContinuity`]      | `EvaluateContinuity`                             |
//! | [`Curve::read_from_db`]                           | `SmCurve::ReadFromDB`                            |
//! | [`convert_to_parameter_delta`]                    | `sm_ConvertToParameterDelta` (static)            |
//! | [`push_point`], [`pop_stack`], [`stack_look`]     | `sm_PushPoint`, `sm_PopStack`, `sm_StackLook` (static) |
//! | [`flush_crv`]                                     | `sm_FlushCrv` (static)                           |
//! | [`add_to_curve`]                                  | `sm_AddToCurve` (static)                         |
//! | [`snap_sol_to_specified_endpoint`]                | `sm_SnapSolToSpecifiedEndpoint` (static)         |
//! | [`unitize_tangent`]                               | `sm_UnitizeTangent` (static)                     |
//! | [`proj_signed_angle`]                             | `sm_GetProjSignedAngle` (static)                 |
//! | [`output`]                                        | `sm_Output` (static)                             |
//! | [`test_step`], [`TessStepResult`]                 | `sm_TestStep`, `SmTessStepTestResultType`        |
//! | [`find_test_params`]                              | `sm_FindTestParams` (static)                     |
//! | [`CcGlobalSolver`]                                | `SmCCGlobalSolver` (constructor, `BranchMayContainAnswers`; `LocalSolve` is unit `curve.curve_p9`) |
//! | [`CpGlobalSolver`]                                | `SmCPGlobalSolver` (constructor, `BranchMayContainAnswers`; `LocalSolve` is unit `curve.curve_p1`) |
//! | `GlobalSolve::identical_solutions` for [`CcGlobalSolver`] / [`CpGlobalSolver`], `TreeCurves` (private) | `SmGlobalSolver::IdenticalSolutions` (not overridden upstream: a solution's curve handle resolves to the curve its tree decomposes) |
//! | [`CurvePropertyGs`], [`CurvePropertyType`]        | `SmCurvePropertyGS` (constructor, `FindBestSubdivisionNode`, `BranchMayContainAnswers`), `SmCurvePropertyType` |
//! | [`CciGlobalSolver`]                               | `SmCCIGlobalSolver` (constructor; `LocalSolve` is unit `curve.curve_p7`) |
//! | [`LengthIntegrand`]                               | `SmLengthIFEO` (constructor, `Evaluate`)         |
//! | [`FindCurveDistanceExtrema`]                      | `SmFindCurveDistanceExtremaEFO` (constructor, destructor) |
//!
//! Deviations:
//! - Temporary evaluation copies retain owners and exact NURBS data throughout
//!   owned curve, surface and volume branches, rejecting nesting deeper than
//!   [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING)
//!   before any recursive copy.
//! - **Object model.** `SmCurve` is abstract; its derived classes become the
//!   [`CurveKind`] variants. The ported kinds are [`BSplineCurve`],
//!   [`HermiteCurve`], [`Conic`], [`IsoCurve`], [`ProjectedCurve`], [`OffsetCurve`],
//!   [`CrvInVolume`], [`CrvOnSurf`], [`Hyperbola`] and [`Parabola`] (each an
//!   `SmBSplineCurve`: the variant runs the B-spline methods on its base where it does
//!   not override them) and [`Line`] (`SmLine`, derived from
//!   `SmBSplineCurve`: the inherited B-spline queries run on its B-spline part, made
//!   with its NURB, see [`crate::curve::line`]) and [`CompositeCurve`]
//!   (`SmCompositeCurve`, see [`crate::curve::composite_curve`]); the other analytic and
//!   generated curves (`SmEllipse`,
//!   ...) join the enum in their own units. Each virtual method is
//!   one `match`: a kind that overrides it calls its own method, the others run the
//!   base-class body ported here (the `SmCurve.h` inline defaults: `SM_ERR`,
//!   `FALSE`, `TRUE`, `3`, `2`, `0`, an empty answer). The base numerics that the
//!   kinds call on themselves are generic over [`CurveEvaluate`] (the evaluation
//!   virtuals), so a B-spline, Hermite or conic curve can use them without being
//!   wrapped.
//! - **Owner.** `m_pOwner` is an [`ObjectRef`] (type code and key) instead of a
//!   pointer. `GetEdge` follows owners that are curves or edge uses through a
//!   caller-supplied lookup (their owner pointers live in other objects) and fails
//!   with `InvalidInput` on an owner cycle (upstream loops forever). `SetOwner`
//!   cannot reach the curve's context: it returns the `SM_NO_CHANGE_OWNER`
//!   notification ([`OwnerChange`]) for the caller to deliver, together with the
//!   edge's B-rep (`SM_NO_GET_BREP`), which the caller supplies. `Clone` resets the
//!   owner, as the copy constructor. The constructor and destructor notifications
//!   (`SM_NO_CONSTRUCTION`, `SM_NO_DESTRUCTION`) and the debug cache counter are
//!   not modelled; [`notify`] is the `Notify` override for callers that keep the
//!   curve's [`AObject`] state.
//! - **Cache memo.** A [`Curve`] carries a memo of its curve cache (`CurveMemo`, see
//!   `curve.curve_p5`), which upstream keeps in `SmCacheMgr`. `Clone` and the
//!   evaluation copies share it; every `&mut` edit of the geometry (`kind_mut` and the
//!   editing methods) starts an empty one.
//! - **Arguments.** Out-params become return values; `SmContext` arguments only
//!   choose where upstream allocates and are dropped, as are arguments upstream
//!   marks `NotUsed` (`EvaluateSTEP`'s zone tolerance, `sm_TestStep`'s current
//!   parameter, `sm_FindTestParams`' degree) and `Evaluate`'s `bFromLeft` for
//!   Hermite and line curves. Solutions of the line overrides (`DropPointFast`,
//!   `IntersectWithLine`) name no objects here (the curve has no object reference). `EditParameterization`'s
//!   and `Trim`'s notify flags become [`TrimMode`] (trim) or are dropped (the
//!   B-spline edit does not notify here, see its unit). `bOptCreateAnalytics` of
//!   [`flush_crv`] is honoured as upstream (`USE_ANALYTICS` is defined).
//! - **Statuses ignored upstream.** Where upstream ignores an evaluation status
//!   (`ApproximateLength`, `GetEnds`, the trims of `CreateBySplitCurve`) the port
//!   ignores the error too and keeps upstream's values (the previous sample, or
//!   [`Vec3::UNDEF`] for a never-written `SmVector3d`), except
//!   [`SolidError::Unported`], which is always propagated so a missing port is
//!   never hidden.
//! - **`EuclidianStepOff`** returns `SM_ERR` *with* its outputs when it leaves the
//!   interval or does not converge; here that is `Ok` with
//!   [`StepOff::converged`] `false`. A failing evaluation is an error (upstream's
//!   end parameter is then the start parameter).
//! - **Solvers.** The four curve solvers are structs holding a [`GlobalSolver`] and
//!   implementing [`GlobalSolve`]. Their `LocalSolve` overrides belong to units
//!   `curve.curve_p9` (`SmCCGlobalSolver`, ported there; the solver carries its two
//!   curves and the kernel, [`CcGlobalSolver::with_curves`]), `curve.curve_p1` (`SmCPGlobalSolver`,
//!   ported there; the solver carries its curve, [`CpGlobalSolver::curve`]),
//!   `curve.curve_p3` (`SmCurvePropertyGS`, ported there; the solver carries the
//!   curve it evaluates, [`CurvePropertyGs::curve`], since a tree's owner object is
//!   only the caller's handle) and `curve.curve_p7`
//!   (`SmCCIGlobalSolver`, ported there; the solver carries its two curves and the
//!   kernel, [`CciGlobalSolver::with_curves`]). Curve tree nodes
//!   hold `SmBezierSpan` / `SmBezierAux1d` data built by the curve cache
//!   ([`crate::curve::curve_cache`]), read from the tree
//!   ([`Tree::curve_aux`], [`Tree::curve_span`]); the span end points are those the
//!   cache stored when it built the tree (`GetEnds`); a node pointing at other data
//!   is [`SolidError::InvalidInput`] (upstream casts whatever `m_pData` holds). A node without data (upstream `NER` on a
//!   null `m_pData`) makes `BranchMayContainAnswers` return
//!   `SM_ERR_NULL_POINTER`, which callers read as `TRUE`: the port answers `true`;
//!   in `FindBestSubdivisionNode` a missing child is `SM_ERR_NULL_POINTER`
//!   ([`CurveFailure::CurveNodeWithoutChild`]). Optional vectors or values a property
//!   needs but the caller did not give are [`SolidError::InvalidInput`] (upstream
//!   reads through a null or short array). By default `SmCurvePropertyGS`'s corner
//!   loop keeps upstream's `dZV = 1.0 * j` (see `WR-35` below).
//! - **Not ported here.** `HasIntervals` / `SetIntervals` of `SmCCIntersectENFO` and
//!   `SmBestLineFitENFO` and the destructors of the evaluator classes
//!   (`SmCurvePropertyEFO`, `SmCCTangentIntENFO`, `SmCCIntersectENFO`,
//!   `SmFindCCNormalENFO`, `SmFindPCExtremaEFO`, `SmCPDistAtENFO`) are trivial
//!   members of classes whose constructors and `Evaluate` belong to other units
//!   (`curve.curve_p3`, `_p4`, ...); they are written with those classes (the
//!   destructors are implicit `Drop`). `SmLengthIFEO` is a plain struct: the
//!   integrator interface it implements (`SmIntegFuncEvalObj`) is unit
//!   `mass.integrator`.
//! - **Unported callees.** `SurfaceMaxDistanceBetween` (over any
//!   [`crate::surface::surface::p2::SurfaceEvaluate`]) needs `SmSurface::DropPoint`
//!   (`surface.surface_p5`) and `LocalCurveSolve`'s evaluator (`SmCSNormalizeENFO`,
//!   `surface.surface_p1`), and
//!   `ReadFromDB` of the analytic and generated curve types needs their units;
//!   those calls return [`SolidError::Unported`].
//! - **Derivative order bound.** [`Curve::evaluate`] returns
//!   [`SolidError::InvalidInput`] for a Hermite or line kind (whose evaluators are
//!   infallible) when `num_derivs` exceeds [`crate::curve::MAX_EVAL_DERIVS`]; the other
//!   kinds' evaluators check the bound themselves or fail earlier (B-splines at
//!   `NL_MAXDER`).
//! - **No length (WR-663).** `ApproximateLength` is `SM_UNDEF_DOUBLE` (no turn angle)
//!   when an evaluation or a turn angle fails, as the fork (tangency-labs/smlib 8311f8e).
//! - **Statuses passed on (WR-663).** The statuses SMLib drops are passed on, as the
//!   fork (tangency-labs/smlib 8311f8e):`CreateBySplitCurve`'s trims,
//!   `SurfaceMaxDistanceBetween`'s samples, `sm_FlushCrv`'s arc `EditParameterization`;
//!   `SmCurvePropertyGS::BranchMayContainAnswers` rules nothing out (`TRUE`) when an angle
//!   cannot be measured.
//! - **Property solver branch bounds (WR-35, #2144).** [`CurvePropertyGs`] fixes three
//!   upstream defects in `SmCurvePropertyGS`: [`CurvePropertyGs::may_contain_answers`]
//!   evaluates `dZV = 1.0 * k` so all eight bounding-box corners are tested for the
//!   `SM_CP_MINIMIZE_*ANGLE*` properties, converts `m_dMaxTurningAngleDeg` to radians
//!   (`SM_DEG2RAD`) before testing `dAngle +/- turn` against `SM_PI / 2` for
//!   `SM_CP_PERPENDICULAR_TO_VECTOR` and `SM_CP_MAXIMA_TO_PLANE`, and
//!   [`CurvePropertyGs::new`] populates [`GlobalSolver::opt_vectors`] (`base.opt_vectors`)
//!   instead of leaving the base `SmGlobalSolver::m_cpOptVectors` shadowed and empty.
//! - **Conic zero-tangent evaluation (`WR-27`, #2202).** [`Curve::evaluate`],
//!   [`Curve::evaluate_into`], and `<Conic as CurveEvaluate>::evaluate` use the computed
//!   second derivative in `SmConic::Evaluate`'s `bNonZeroTangents` fallback when
//!   `num_derivs == 2`.
pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry3::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry4::curve::curve::p2::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p2::*;
use crate::methods::*;

use crate::curve::composite_curve::CompositeCurve;
use crate::curve::conic::Conic;
use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p5::CurveMemo;
use crate::curve::ellipse::Ellipse;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::hyperbola::Hyperbola;
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::curve::offset_curve::OffsetCurve;
use crate::curve::parabola::Parabola;
use crate::curve::projected_curve::ProjectedCurve;
use crate::curve::tangent_field::TangentFieldCurve;
use crate::error::curve::{BaseCurveMethod, CurveFailure, FastDropBlock};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::{
    resolve_object_zone_tol_3d, Branch, GlobalSolve, GlobalSolver, ObjectZoneTol,
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ParameterDomains, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol_3d, zone_tol_3d, SmallTopoType};
use crate::geom::tree::{AuxDataType, NodeData, Tree, TreeNode};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{acos, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{
    AnalyticCurve, BSplineCurve, BSplineCurveForm, CanonicalData, Ends, KnotType, NurbCircleParam,
    ProjectionType,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::gamma;
use crate::surface::surface::p2::{Surface, SurfaceEvaluate};
use crate::topology::database_io::DatabaseReader;

// ---- the evaluation interface ---------------------------------------------------------

/// The evaluation virtuals of `SmCurve` that the base-class numerics call on
/// `this`: implemented by every curve kind and by [`Curve`] (which dispatches).
pub trait CurveEvaluate {
    /// Image-space dimension (`GetDim`).
    fn dim(&self) -> u64;

    /// The natural parameter interval (`GetNaturalInterval`).
    fn natural_interval(&self) -> Extent1d;

    /// Position and derivatives `0..=num_derivs` at `t` (`Evaluate`), from the left
    /// or right at a knot; with `non_zero_tangents` a zero first derivative is
    /// replaced by a tolerance-sized one along the limiting direction.
    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>>;

    /// Not upstream: [`CurveEvaluate::evaluate`] written into `out` without an allocation,
    /// for the curves that can (each entry to `num_derivs` that fits is written; the rest
    /// are left as they are). `false` when this curve cannot, and the caller evaluates.
    ///
    /// # Errors
    ///
    /// Those of [`CurveEvaluate::evaluate`].
    /// (the port's name, and not `evaluate_into`: another method of [`Curve`] has that)
    fn try_evaluate_into(
        &self,
        _k: &Kernel,
        _t: f64,
        _num_derivs: usize,
        _out: &mut [Vec3],
    ) -> Result<bool> {
        Ok(false)
    }

    /// The point at `t` (`EvaluatePoint`).
    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3>;

    /// The virtual `IsClosed(crInterval, dTol)`: the base class
    /// ([`crate::curve::curve::p4::is_closed_base`]) unless the kind overrides it.
    ///
    /// # Errors
    ///
    /// Those of the evaluations.
    fn is_closed_virtual(&self, k: &Kernel, interval: &Extent1d, tol: f64) -> Result<bool> {
        crate::curve::curve::p4::is_closed_base(k, self, interval, tol)
    }

    /// `SM_CAST_PTR(SmCrvOnSurf, this)`: the curve as a curve on a surface, if it is
    /// one.
    fn as_crv_on_surf(&self) -> Option<&CrvOnSurf> {
        None
    }
}

impl CurveEvaluate for BSplineCurve {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        self.charge_query_native(k, num_derivs, non_zero_tangents, OP_EVAL)?;
        Self::evaluate(self, t, num_derivs, from_left, non_zero_tangents)
    }

    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3> {
        self.charge_query_point(k, OP_EVAL)?;
        Self::evaluate_point(self, t)
    }
}

impl CurveEvaluate for HermiteCurve {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        _k: &Kernel,
        t: f64,
        num_derivs: usize,
        _from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Self::evaluate(self, t, num_derivs, non_zero_tangents)
    }

    fn evaluate_point(&self, _k: &Kernel, t: f64) -> Result<Point3> {
        Ok(Self::evaluate_point(self, t))
    }
}

impl CurveEvaluate for Conic {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        _k: &Kernel,
        t: f64,
        num_derivs: usize,
        _from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Conic::evaluate(self, t, num_derivs, non_zero_tangents)
    }

    fn evaluate_point(&self, _k: &Kernel, t: f64) -> Result<Point3> {
        Ok(Self::evaluate_point(self, t))
    }
}

impl CurveEvaluate for IsoCurve {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Self::evaluate_itself(self, k, t, num_derivs, from_left, non_zero_tangents)
    }

    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3> {
        Self::evaluate_point_itself(self, k, t)
    }
}

impl CurveEvaluate for ProjectedCurve {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Self::evaluate_itself(self, k, t, num_derivs, from_left, non_zero_tangents)
    }

    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3> {
        Self::evaluate_point_itself(self, k, t)
    }
}

impl CurveEvaluate for OffsetCurve {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Self::evaluate_itself(self, k, t, num_derivs, from_left, non_zero_tangents)
    }

    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3> {
        Self::evaluate_point_itself(self, k, t)
    }
}

impl CurveEvaluate for Curve {
    fn dim(&self) -> u64 {
        Self::dim(self)
    }

    fn natural_interval(&self) -> Extent1d {
        Self::natural_interval(self)
    }

    fn evaluate(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        Self::evaluate_itself(self, k, t, num_derivs, from_left, non_zero_tangents)
    }

    fn try_evaluate_into(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        out: &mut [Vec3],
    ) -> Result<bool> {
        let CurveKind::Line(c) = &self.kind else {
            return Ok(false);
        };
        // as [`Curve::evaluate`] does for a line (a line reads neither flag)
        self.charge_query_evaluation(k, num_derivs, false)?;
        crate::curve::check_eval_derivs(num_derivs, OP_EVAL)?;
        c.evaluate_into(t, num_derivs, out);
        Ok(true)
    }

    fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3> {
        Self::evaluate_point_itself(self, k, t)
    }

    fn is_closed_virtual(&self, k: &Kernel, interval: &Extent1d, tol: f64) -> Result<bool> {
        Self::is_closed(self, k, interval, tol)
    }

    fn as_crv_on_surf(&self) -> Option<&CrvOnSurf> {
        match &self.kind {
            CurveKind::CrvOnSurf(c) => Some(c),
            CurveKind::TangentField(c) => Some(c.base()),
            _ => None,
        }
    }
}

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry8Part6: Sized {
    fn number_natural_knots(&self, k: &Kernel) -> Result<usize>;
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>>;
    fn evaluate_into(
        &self,
        k: &Kernel,
        t: f64,
        from_left: bool,
        non_zero_tangents: bool,
        out: &mut [Vec3],
    ) -> Result<()>;
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3>;
    fn calculate_continuities(
        &self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
    fn knots_with_status(
        &self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<KnotsWithStatus>;
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)>;
    fn ends(&self, k: &Kernel) -> Result<Ends>;
    fn convert_t_from_nurbs_to_step(&self, k: &Kernel, nurbs_param: f64) -> Result<f64>;
    fn convert_t_from_step_to_nurbs(&self, k: &Kernel, step_param: f64) -> Result<f64>;
    fn approximate_length(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        samples: usize,
        want_turn_angle: bool,
    ) -> Result<(f64, Option<f64>)>;
    fn intersect_with_line(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Line,
        other_interval: &Extent1d,
        tol: f64,
    ) -> Result<LineIntersection>;
    fn convert_to_2d(&mut self, k: &Kernel) -> Result<()>;
    fn edit_parameterization(&mut self, k: &Kernel, new_param: &Extent1d) -> Result<()>;
    fn edit_parameterization_exactly(
        &mut self,
        k: &Kernel,
        new_param: &Extent1d,
    ) -> Result<()>;
    fn reverse_parameterization(
        &mut self,
        k: &Kernel,
        old_interval: &Extent1d,
    ) -> Result<Extent1d>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()>;
    fn trim_with_zone_tol(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<()>;
    fn trim_with_source(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome>;
    fn trim_with_zone_tol_impl(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
        collect_source: bool,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome>;
    fn copy(&self, k: &Kernel) -> Result<Self>;
    fn copy_with_source(
        &self,
        k: &Kernel,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)>;
    fn copy_impl(
        &self,
        k: &Kernel,
        collect_source: bool,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)>;
    fn create_analytic_curve(&self, k: &Kernel, interval: &Extent1d) -> Result<Option<Self>>;
}

impl CurveInGeometry8Part6 for Curve {
    /// Knots with repeats (`GetNumberNaturalKnots`; base default `2`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline without NURB.
    fn number_natural_knots(&self, k: &Kernel) -> Result<usize> {
        match &self.kind {
            CurveKind::BSpline(c) => c.number_natural_knots(),
            CurveKind::Hyperbola(c) => c.base().number_natural_knots(),
            CurveKind::Ellipse(c) => c.base().number_natural_knots(),
            CurveKind::Parabola(c) => c.base().number_natural_knots(),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Iso(_)
            | CurveKind::Composite(_) => Ok(2),
            CurveKind::Offset(c) => c.number_natural_knots(k),
            CurveKind::Projected(c) => c.number_natural_knots(k),
            CurveKind::CrvInVolume(c) => c.number_natural_knots_ref(k),
            CurveKind::CrvOnSurf(c) => c.number_natural_knots_ref(k),
            CurveKind::TangentField(c) => c.base().number_natural_knots_ref(k),
            CurveKind::Line(c) => Ok(c.number_natural_knots()),
        }
    }

    /// Position and derivatives `0..=num_derivs` at `t` (`Evaluate`).
    ///
    /// # Errors
    ///
    /// Those of the kind's evaluator; [`SolidError::InvalidInput`] for a Hermite or
    /// line kind when `num_derivs` exceeds [`crate::curve::MAX_EVAL_DERIVS`].
    fn evaluate_itself(
        &self,
        k: &Kernel,
        t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        self.charge_query_evaluation(k, num_derivs, non_zero_tangents)?;
        match &self.kind {
            CurveKind::Composite(_) => Err(SolidError::curve(
                OP_BASE,
                CurveFailure::NoEvaluationOfItsOwn,
            )),
            CurveKind::BSpline(c) => c.evaluate(t, num_derivs, from_left, non_zero_tangents),
            CurveKind::Hermite(c) => {
                // Preserve the dispatcher operation in errors for excessive orders.
                crate::curve::check_eval_derivs(num_derivs, OP_EVAL)?;
                c.evaluate(t, num_derivs, non_zero_tangents)
            }
            CurveKind::Hyperbola(c) => {
                c.base()
                    .evaluate(t, num_derivs, from_left, non_zero_tangents)
            }
            CurveKind::Ellipse(c) => c
                .base()
                .evaluate(t, num_derivs, from_left, non_zero_tangents),
            CurveKind::Conic(c) => c.evaluate(t, num_derivs, non_zero_tangents),
            CurveKind::Parabola(c) => {
                c.base()
                    .evaluate(t, num_derivs, from_left, non_zero_tangents)
            }
            CurveKind::Projected(c) => c.evaluate(k, t, num_derivs, from_left, non_zero_tangents),
            CurveKind::Iso(c) => c.evaluate(k, t, num_derivs, from_left, non_zero_tangents),
            CurveKind::Offset(c) => c.evaluate(k, t, num_derivs, from_left, non_zero_tangents),
            CurveKind::CrvInVolume(c) => c.evaluate(k, t, num_derivs, from_left, non_zero_tangents),
            CurveKind::CrvOnSurf(c) => c.evaluate(k, t, num_derivs, from_left, non_zero_tangents),
            // SmTangentField::Evaluate (bFromLeft and bNonZeroTangents unused)
            CurveKind::TangentField(c) => c.evaluate_derivs(k, t, num_derivs),
            CurveKind::Line(c) => {
                // The line evaluator is infallible: bound its output size here.
                crate::curve::check_eval_derivs(num_derivs, OP_EVAL)?;
                Ok(c.evaluate(t, num_derivs))
            }
        }
    }

    /// [`Curve::evaluate`] into the caller's slice (`num_derivs = out.len() - 1`):
    /// the entries the evaluation returns are written, the others are set to
    /// [`Vec3::UNDEF`] (what `at` reads for a missing entry). The B-spline kinds
    /// evaluate without a heap allocation ([`BSplineCurve::evaluate_into`]).
    ///
    /// # Errors
    ///
    /// As [`Curve::evaluate`]; `SM_ERR` for an empty `out`.
    fn evaluate_into(
        &self,
        k: &Kernel,
        t: f64,
        from_left: bool,
        non_zero_tangents: bool,
        out: &mut [Vec3],
    ) -> Result<()> {
        let base = match &self.kind {
            CurveKind::BSpline(c) => Some(c),
            CurveKind::Hyperbola(c) => Some(c.base()),
            CurveKind::Ellipse(c) => Some(c.base()),
            CurveKind::Parabola(c) => Some(c.base()),
            CurveKind::Composite(_)
            | CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Line(_) => None,
        };
        if let Some(b) = base {
            self.charge_query_evaluation(k, out.len().saturating_sub(1), non_zero_tangents)?;
            return b.evaluate_into(t, from_left, non_zero_tangents, out);
        }
        let num_derivs = out
            .len()
            .checked_sub(1)
            .ok_or_else(|| SolidError::curve(OP_EVAL, CurveFailure::NoEvaluationSlots))?;
        let pv = self.evaluate(k, t, num_derivs, from_left, non_zero_tangents)?;
        for (i, slot) in out.iter_mut().enumerate() {
            *slot = at(&pv, i);
        }
        Ok(())
    }

    /// The point at `t` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// Those of the kind's evaluator.
    fn evaluate_point_itself(&self, k: &Kernel, t: f64) -> Result<Point3> {
        self.charge_query_point(k)?;
        match &self.kind {
            CurveKind::Composite(_) => Err(SolidError::curve(
                OP_BASE,
                CurveFailure::NoEvaluationOfItsOwn,
            )),
            CurveKind::BSpline(c) => c.evaluate_point(t),
            CurveKind::Hermite(c) => Ok(c.evaluate_point(t)),
            CurveKind::Hyperbola(c) => c.base().evaluate_point(t),
            CurveKind::Ellipse(c) => c.base().evaluate_point(t),
            CurveKind::Conic(c) => Ok(c.evaluate_point(t)),
            CurveKind::Parabola(c) => c.base().evaluate_point(t),
            CurveKind::Projected(c) => c.evaluate_point(k, t),
            CurveKind::Iso(c) => c.evaluate_point(k, t),
            CurveKind::Offset(c) => c.evaluate_point(k, t),
            CurveKind::CrvInVolume(c) => c.evaluate_point(k, t),
            CurveKind::CrvOnSurf(c) => c.evaluate_point(k, t),
            CurveKind::TangentField(c) => c.evaluate_point(k, t),
            CurveKind::Line(c) => Ok(c.evaluate_point(t)),
        }
    }

    /// The minimum interior continuity and the continuity at every knot
    /// (`CalculateContinuities`).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::calculate_continuities`].
    fn calculate_continuities(
        &self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        match &self.kind {
            CurveKind::Composite(_) => Err(base_err(BaseCurveMethod::CalculateContinuities)),
            CurveKind::BSpline(c) => c.calculate_continuities(k, angle_tol),
            CurveKind::Hyperbola(c) => c.base().calculate_continuities(k, angle_tol),
            CurveKind::Ellipse(c) => c.base().calculate_continuities(k, angle_tol),
            CurveKind::Hermite(c) => Ok(c.calculate_continuities()),
            CurveKind::Conic(c) => Ok(c.calculate_continuities()),
            CurveKind::Parabola(c) => c.base().calculate_continuities(k, angle_tol),
            CurveKind::Projected(c) => c.calculate_continuities(k, angle_tol),
            CurveKind::Iso(c) => c.calculate_continuities(k),
            CurveKind::Offset(c) => c.calculate_continuities(k, angle_tol),
            CurveKind::CrvInVolume(c) => c.calculate_continuities_ref(k, angle_tol),
            CurveKind::CrvOnSurf(c) => c.calculate_continuities_ref(k, angle_tol),
            // SmCrvOnSurf::CalculateContinuities on the derived object (its Evaluate)
            CurveKind::TangentField(c) => {
                c.base()
                    .calculate_continuities_as(k, angle_tol, Some(c.members()))
            }
            CurveKind::Line(c) => c.base_with_nurb()?.calculate_continuities(k, angle_tol),
        }
    }

    /// Unique knots and multiplicities, optionally limited to `interval`
    /// (`GetKnots`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline without NURB.
    fn knots_with_status(
        &self,
        k: &Kernel,
        interval: Option<&Extent1d>,
    ) -> Result<KnotsWithStatus> {
        match &self.kind {
            CurveKind::CrvInVolume(c) => c.knots_with_status_ref(k, interval),
            CurveKind::CrvOnSurf(c) => c.knots_with_status(k, interval),
            CurveKind::TangentField(c) => c.base().knots_with_status(k, interval),
            _ => {
                let (knots, mults) = self.knots(k, interval)?;
                Ok(KnotsWithStatus::success(knots, mults))
            }
        }
    }

    /// Unique knots and multiplicities, optionally limited to `interval`
    /// (`GetKnots`), with a failing status as the error.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline without NURB.
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)> {
        self.charge_query_knots(k)?;
        match &self.kind {
            CurveKind::Composite(c) => c.knots(k, interval),
            CurveKind::BSpline(c) => c.knots(interval),
            CurveKind::Hyperbola(c) => c.base().knots(interval),
            CurveKind::Ellipse(c) => c.base().knots(interval),
            CurveKind::Parabola(c) => c.base().knots(interval),
            CurveKind::Hermite(c) => {
                let (k, m) = c.knots(interval);
                Ok((k, m.into_iter().map(|v| v as usize).collect()))
            }
            CurveKind::Conic(c) => {
                let (k, m) = c.knots(interval);
                Ok((k, m.into_iter().map(|v| v as usize).collect()))
            }
            CurveKind::Projected(c) => c.knots(k, interval),
            CurveKind::Iso(c) => c.knots(interval),
            CurveKind::Offset(c) => c.knots(k, interval),
            CurveKind::CrvInVolume(c) => c.knots_ref(k, interval),
            CurveKind::CrvOnSurf(c) => c.knots_ref(k, interval),
            CurveKind::TangentField(c) => c.base().knots_ref(k, interval),
            CurveKind::Line(c) => c.base_with_nurb()?.knots(interval),
        }
    }

    /// The end points and end weights (`GetEnds`; base: the natural interval end
    /// points and weights `1`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a B-spline without NURB.
    fn ends(&self, k: &Kernel) -> Result<Ends> {
        match &self.kind {
            CurveKind::Composite(c) => base_ends(k, c),
            CurveKind::BSpline(c) => c.ends(),
            CurveKind::Hyperbola(c) => c.base().ends(),
            CurveKind::Ellipse(c) => c.base().ends(),
            CurveKind::Hermite(c) => base_ends(k, c),
            CurveKind::Conic(c) => base_ends(k, c),
            CurveKind::Parabola(c) => c.base().ends(),
            CurveKind::Projected(c) => base_ends(k, c),
            CurveKind::Iso(c) => base_ends(k, c),
            CurveKind::Offset(c) => base_ends(k, c),
            CurveKind::CrvInVolume(c) => base_ends(k, c.as_ref()),
            CurveKind::CrvOnSurf(c) => base_ends(k, c.as_ref()),
            CurveKind::TangentField(c) => base_ends(k, c.as_ref()),
            CurveKind::Line(c) => c.ends_copy(),
        }
    }

    /// `ConvertTFromNURBSToSTEP` (base: the identity; a line maps its domains, an
    /// ellipse converts through its polar table).
    ///
    /// # Errors
    ///
    /// Those of [`Ellipse::convert_t_from_nurbs_to_step`].
    fn convert_t_from_nurbs_to_step(&self, k: &Kernel, nurbs_param: f64) -> Result<f64> {
        match &self.kind {
            CurveKind::Line(c) => Ok(c.convert_t_from_nurbs_to_step(nurbs_param)),
            CurveKind::Ellipse(c) => c.convert_t_from_nurbs_to_step(k, nurbs_param),
            _ => Ok(nurbs_param),
        }
    }

    /// `ConvertTFromSTEPToNURBS` (base: the identity; a line maps its domains, an
    /// ellipse converts through its polar table).
    ///
    /// # Errors
    ///
    /// Those of [`Ellipse::convert_t_from_step_to_nurbs`].
    fn convert_t_from_step_to_nurbs(&self, k: &Kernel, step_param: f64) -> Result<f64> {
        match &self.kind {
            CurveKind::Line(c) => Ok(c.convert_t_from_step_to_nurbs(step_param)),
            CurveKind::Ellipse(c) => c.convert_t_from_step_to_nurbs(k, step_param),
            _ => Ok(step_param),
        }
    }

    /// `ApproximateLength`: polygon length through `samples + 1` equally spaced
    /// parameters of `interval`, and for 2D curves with `want_turn_angle` the UV
    /// turning angle in degrees.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an evaluator.
    fn approximate_length(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        samples: usize,
        want_turn_angle: bool,
    ) -> Result<(f64, Option<f64>)> {
        match &self.kind {
            CurveKind::Line(c) => Ok(c.approximate_length(interval, want_turn_angle)),
            _ => approximate_length(k, self, interval, samples, want_turn_angle),
        }
    }

    /// `IntersectWithLine` of this curve over `interval` and `other` over
    /// `other_interval` (base: no solutions, ask the general intersector; a line
    /// intersects analytically, its solutions' objects are `NULL` here).
    ///
    /// # Errors
    ///
    /// Those of [`Line::intersect_with_line`].
    fn intersect_with_line(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Line,
        other_interval: &Extent1d,
        tol: f64,
    ) -> Result<LineIntersection> {
        match &self.kind {
            CurveKind::Ellipse(c) => {
                let r = c.intersect_with_line(
                    k,
                    interval,
                    other,
                    other_interval,
                    tol,
                    0.0,
                    None,
                    None,
                )?;
                Ok(LineIntersection {
                    solutions: r.solutions,
                    needs_more_intersections: r.needs_more_intersections,
                })
            }
            CurveKind::Line(c) => {
                let r = c.intersect_with_line(interval, other, other_interval, tol, None, None)?;
                Ok(LineIntersection {
                    solutions: r.solutions,
                    needs_more_intersections: r.needs_more_intersections,
                })
            }
            _ => Ok(LineIntersection {
                solutions: Vec::new(),
                needs_more_intersections: true,
            }),
        }
    }

    /// `ConvertTo2D` (base: `SM_ERR`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the conversion; those of
    /// [`BSplineCurve::convert_to_2d`].
    fn convert_to_2d(&mut self, k: &Kernel) -> Result<()> {
        self.memo = CurveMemo::new();
        match &mut self.kind {
            CurveKind::BSpline(c) => c.convert_to_2d(),
            CurveKind::Hyperbola(c) => c.base.convert_to_2d(),
            CurveKind::Ellipse(c) => c.convert_to_2d(k),
            CurveKind::Parabola(c) => c.base_mut().convert_to_2d(),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => Err(base_err(BaseCurveMethod::ConvertTo2d)),
            CurveKind::Line(c) => c.convert_to_2d_owned(self.owner),
        }
    }

    /// `EditParameterization` (base: `SM_ERR`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the edit; those of
    /// [`BSplineCurve::edit_parameterization`].
    fn edit_parameterization(&mut self, k: &Kernel, new_param: &Extent1d) -> Result<()> {
        self.memo = CurveMemo::new();
        match &mut self.kind {
            CurveKind::BSpline(c) => c.edit_parameterization(new_param),
            CurveKind::Hyperbola(c) => c.base.edit_parameterization(new_param),
            CurveKind::Ellipse(c) => c.edit_parameterization(k, new_param, true, self.owner),
            CurveKind::Parabola(c) => c.base_mut().edit_parameterization(new_param),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::Composite(_) => Err(base_err(BaseCurveMethod::EditParameterization)),
            CurveKind::Projected(c) => c.edit_parameterization(k, new_param),
            CurveKind::CrvInVolume(c) => c.edit_parameterization(k, new_param),
            CurveKind::CrvOnSurf(c) => c.edit_parameterization(k, new_param),
            CurveKind::TangentField(c) => c.base_mut().edit_parameterization(k, new_param),
            CurveKind::Line(c) => c.edit_parameterization_owned(self.owner, new_param),
        }
    }

    /// (not upstream) [`Self::edit_parameterization`] whose natural interval is then
    /// `new_param` exactly: where the natural interval's ends were already the same as
    /// `new_param`'s within the scaled zero, the edit leaves them as they are, and the
    /// knots of a B-spline's, a line's or a conic's NURB are then mapped onto `new_param`,
    /// so an edge that keeps `new_param` as its interval lies inside its curve. Every
    /// point is kept. The other kinds are left as [`Self::edit_parameterization`] leaves
    /// them.
    ///
    /// # Errors
    ///
    /// Those of [`Self::edit_parameterization`] and of [`BSplineCurve::reparam_to`].
    fn edit_parameterization_exactly(
        &mut self,
        k: &Kernel,
        new_param: &Extent1d,
    ) -> Result<()> {
        self.edit_parameterization(k, new_param)?;
        if self.natural_interval() == *new_param {
            return Ok(());
        }
        self.memo = CurveMemo::new();
        match &mut self.kind {
            CurveKind::BSpline(c) => c.reparam_to(new_param),
            CurveKind::Hyperbola(c) => c.base_mut().reparam_to(new_param),
            CurveKind::Parabola(c) => c.base_mut().reparam_to(new_param),
            CurveKind::Ellipse(c) => {
                c.base_mut().reparam_to(new_param)?;
                c.notify(k, NotifyOperation::PostEdit)
            }
            CurveKind::Line(c) => {
                c.ensure_nurb(self.owner)?;
                c.base_mut().reparam_to(new_param)
            }
            _ => Ok(()),
        }
    }

    /// `ReverseParameterization` (base: `SM_ERR`): the new interval of `old_interval`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the edit; those of
    /// [`BSplineCurve::reverse_parameterization`].
    fn reverse_parameterization(
        &mut self,
        k: &Kernel,
        old_interval: &Extent1d,
    ) -> Result<Extent1d> {
        let owner = self.owner;
        self.memo = CurveMemo::new();
        match &mut self.kind {
            CurveKind::BSpline(c) => c.reverse_parameterization(old_interval),
            CurveKind::Hyperbola(c) => c.reverse_parameterization(old_interval, owner),
            CurveKind::Ellipse(c) => c.reverse_parameterization(k, old_interval, owner),
            CurveKind::Parabola(c) => c.reverse_parameterization(old_interval, owner),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Iso(_)
            | CurveKind::Composite(_) => Err(base_err(BaseCurveMethod::ReverseParameterization)),
            CurveKind::Projected(c) => c.reverse_parameterization(k, old_interval),
            CurveKind::Offset(c) => Ok(c.reverse_parameterization(old_interval)),
            CurveKind::CrvInVolume(c) => c.reverse_parameterization(k, old_interval),
            CurveKind::CrvOnSurf(c) => c.reverse_parameterization(k, old_interval),
            CurveKind::TangentField(c) => c.base_mut().reverse_parameterization(k, old_interval),
            CurveKind::Line(c) => Ok(c.reverse_parameterization(old_interval)),
        }
    }

    /// `Transform` (base: `SM_ERR`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the edit; those of [`BSplineCurve::transform`].
    /// A volume append is refused if it would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_at_depth(k, rotate_n_move, scale, 0)
    }

    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        self.memo = CurveMemo::new();
        match &mut self.kind {
            CurveKind::Composite(c) => c.transform_at_depth(k, rotate_n_move, scale, depth),
            CurveKind::BSpline(c) => c.transform(rotate_n_move, scale),
            CurveKind::Hyperbola(c) => c.transform(rotate_n_move, scale),
            CurveKind::Ellipse(c) => c.transform(k, rotate_n_move, scale),
            CurveKind::Parabola(c) => c.transform(rotate_n_move, scale),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_) => Err(base_err(BaseCurveMethod::Transform)),
            CurveKind::Projected(c) => c.transform_at_depth(k, rotate_n_move, scale, depth),
            CurveKind::CrvInVolume(c) => c.transform_at_depth(rotate_n_move, scale, depth),
            CurveKind::CrvOnSurf(c) => c.transform_at_depth(k, rotate_n_move, scale, depth),
            CurveKind::TangentField(c) => {
                c.base_mut()
                    .transform_at_depth(k, rotate_n_move, scale, depth)
            }
            CurveKind::Line(c) => c.transform(rotate_n_move, scale),
        }
    }

    /// `Trim` (base: `SM_ERR`); `trim_interval` may be snapped.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without the edit; those of [`BSplineCurve::trim`].
    fn trim(&mut self, k: &Kernel, trim_interval: &mut Extent1d, mode: TrimMode) -> Result<()> {
        self.trim_with_zone_tol(
            k,
            trim_interval,
            mode,
            zone_tol_3d(k, SmallTopoType::NormalSize),
        )
    }

    /// `Trim` with the caller-resolved owning object's 3D zone tolerance.
    fn trim_with_zone_tol(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
    ) -> Result<()> {
        self.trim_with_zone_tol_impl(k, trim_interval, mode, zone_tol_3d, false)
            .map(|_| ())
    }

    /// The same physical trim returning actual source-domain evidence only on success.
    fn trim_with_source(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome> {
        self.trim_with_zone_tol_impl(
            k,
            trim_interval,
            mode,
            zone_tol_3d(k, SmallTopoType::NormalSize),
            true,
        )
    }

    fn trim_with_zone_tol_impl(
        &mut self,
        k: &Kernel,
        trim_interval: &mut Extent1d,
        mode: TrimMode,
        zone_tol_3d: f64,
        collect_source: bool,
    ) -> Result<crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome> {
        use crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome;
        self.memo = CurveMemo::new();
        match &mut self.kind {
            CurveKind::BSpline(c) => {
                if collect_source {
                    c.trim_with_zone_tol_observed(trim_interval, mode, zone_tol_3d)
                } else {
                    c.trim_with_zone_tol(trim_interval, mode, zone_tol_3d)
                        .map(|()| TrimSourceOutcome::Uncertified)
                }
            }
            CurveKind::Hyperbola(c) => c
                .base
                .trim_with_zone_tol(trim_interval, mode, zone_tol_3d)
                .map(|()| TrimSourceOutcome::Uncertified),
            CurveKind::Ellipse(c) => {
                if collect_source {
                    c.trim_with_zone_tol_observed(k, trim_interval, mode, zone_tol_3d)
                } else {
                    c.trim_with_zone_tol(k, trim_interval, mode, zone_tol_3d)
                        .map(|()| TrimSourceOutcome::Uncertified)
                }
            }
            CurveKind::Parabola(c) => c
                .base_mut()
                .trim_with_zone_tol(trim_interval, mode, zone_tol_3d)
                .map(|()| TrimSourceOutcome::Uncertified),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Iso(_)
            | CurveKind::Composite(_) => Err(base_err(BaseCurveMethod::Trim)),
            CurveKind::Projected(c) => c
                .trim_with_zone_tol(k, trim_interval, mode, zone_tol_3d)
                .map(|()| TrimSourceOutcome::Uncertified),
            CurveKind::Offset(c) => c
                .trim(trim_interval, mode == TrimMode::IntervalOnly)
                .map(|()| TrimSourceOutcome::Uncertified),
            CurveKind::CrvInVolume(c) => c
                .trim_with_zone_tol(k, trim_interval, mode, zone_tol_3d)
                .map(|()| TrimSourceOutcome::Uncertified),
            CurveKind::CrvOnSurf(c) => c
                .trim_with_zone_tol(k, trim_interval, mode, zone_tol_3d)
                .map(|()| TrimSourceOutcome::Uncertified),
            CurveKind::TangentField(c) => c
                .base_mut()
                .trim_with_zone_tol(k, trim_interval, mode, zone_tol_3d)
                .map(|()| TrimSourceOutcome::Uncertified),
            CurveKind::Line(c) => {
                if collect_source {
                    c.trim_owned_observed(self.owner, trim_interval, mode)
                } else {
                    c.trim_owned(self.owner, trim_interval, mode)
                        .map(|()| TrimSourceOutcome::Uncertified)
                }
            }
        }
    }

    /// `Copy` (base: `SM_ERR`): an exact copy without owner.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for kinds without `Copy` (Hermite curves).
    fn copy(&self, k: &Kernel) -> Result<Self> {
        self.copy_impl(k, false).map(|(copied, _)| copied)
    }

    /// The same copy, returning evidence from its actual native construction only on success.
    fn copy_with_source(
        &self,
        k: &Kernel,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)> {
        self.copy_impl(k, true)
    }

    fn copy_impl(
        &self,
        k: &Kernel,
        collect_source: bool,
    ) -> Result<(Self, crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome)> {
        use crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome;

        match &self.kind {
            CurveKind::Composite(c) => c
                .copy(k)
                .map(|copied| (Self::from(copied), CopySourceOutcome::Uncertified)),
            CurveKind::BSpline(c) => {
                let (copied, outcome) = if collect_source {
                    c.copy_with_source()
                } else {
                    (c.copy(), CopySourceOutcome::Uncertified)
                };
                Ok((Self::from(copied), outcome))
            }
            CurveKind::Ellipse(c) => {
                let (copied, outcome) = if collect_source {
                    c.copy_with_source(k)?
                } else {
                    (c.copy(k)?, CopySourceOutcome::Uncertified)
                };
                Ok((Self::from(copied), outcome))
            }
            CurveKind::Hyperbola(c) => Ok((Self::from(c.copy()), CopySourceOutcome::Uncertified)),
            CurveKind::Parabola(c) => Ok((Self::from(c.copy()), CopySourceOutcome::Uncertified)),
            CurveKind::Hermite(_) | CurveKind::Conic(_) | CurveKind::Iso(_) => {
                Err(base_err(BaseCurveMethod::Copy))
            }
            CurveKind::Projected(c) => c
                .copy(k)
                .map(|copied| (Self::from(copied), CopySourceOutcome::Uncertified)),
            CurveKind::Offset(c) => c
                .copy()
                .map(|copied| (Self::from(copied), CopySourceOutcome::Uncertified)),
            CurveKind::CrvInVolume(c) => c
                .copy()
                .map(|copied| (Self::from(copied), CopySourceOutcome::Uncertified)),
            CurveKind::CrvOnSurf(c) => c
                .copy(k)
                .map(|copied| (Self::from(copied), CopySourceOutcome::Uncertified)),
            // SmCrvOnSurf::Copy (not overridden): `new SmCrvOnSurf(*this)`, the base only
            CurveKind::TangentField(c) => c
                .base()
                .copy(k)
                .map(|copied| (Self::from(copied), CopySourceOutcome::Uncertified)),
            CurveKind::Line(c) => {
                let (copied, outcome) = if collect_source {
                    c.copy_with_source()
                } else {
                    (c.copy(), CopySourceOutcome::Uncertified)
                };
                Ok((Self::from(copied), outcome))
            }
        }
    }

    /// `CreateAnalyticCurve` (base: no analytic curve): an analytic equivalent
    /// over `interval`, if any.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineCurve::create_analytic_curve`].
    fn create_analytic_curve(&self, k: &Kernel, interval: &Extent1d) -> Result<Option<Self>> {
        match &self.kind {
            CurveKind::BSpline(c) => match c.create_analytic_curve(k, interval)? {
                None => Ok(None),
                Some(AnalyticCurve::Line(l)) => Ok(Some(Self::from(l))),
                Some(AnalyticCurve::Circle(e)) => Ok(Some(Self::from(*e))),
            },
            CurveKind::Hyperbola(c) => match c.base().create_analytic_curve(k, interval)? {
                None => Ok(None),
                Some(AnalyticCurve::Line(l)) => Ok(Some(Self::from(l))),
                Some(AnalyticCurve::Circle(e)) => Ok(Some(Self::from(*e))),
            },
            CurveKind::Ellipse(c) => match c.base().create_analytic_curve(k, interval)? {
                None => Ok(None),
                Some(AnalyticCurve::Line(l)) => Ok(Some(Self::from(l))),
                Some(AnalyticCurve::Circle(e)) => Ok(Some(Self::from(*e))),
            },
            CurveKind::Parabola(c) => match c.base().create_analytic_curve(k, interval)? {
                None => Ok(None),
                Some(AnalyticCurve::Line(l)) => Ok(Some(Self::from(l))),
                Some(AnalyticCurve::Circle(e)) => Ok(Some(Self::from(*e))),
            },
            CurveKind::Line(c) => Ok(c.clone().create_analytic_curve(interval)?.map(Self::from)),
            CurveKind::Hermite(_)
            | CurveKind::Conic(_)
            | CurveKind::Projected(_)
            | CurveKind::Iso(_)
            | CurveKind::Offset(_)
            | CurveKind::CrvInVolume(_)
            | CurveKind::CrvOnSurf(_)
            | CurveKind::TangentField(_)
            | CurveKind::Composite(_) => Ok(None),
        }
    }
}

// ---- base-class numerics --------------------------------------------------------------

/// `SmCurve::GetEnds`: the points at the natural interval ends and weights `1`.
/// Evaluation statuses are ignored, as upstream (an unevaluated end is
/// [`Vec3::UNDEF`]).
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluator.
pub fn base_ends<C: CurveEvaluate + ?Sized>(k: &Kernel, curve: &C) -> Result<Ends> {
    let ivl = curve.natural_interval();
    let point = |t: f64| -> Result<Point3> {
        Ok(ignored(curve.evaluate_point(k, t))?.unwrap_or(Vec3::UNDEF))
    };
    Ok(Ends {
        start: point(ivl.min())?,
        end: point(ivl.max())?,
        start_weight: 1.0,
        end_weight: 1.0,
    })
}

/// Evaluation whose failure upstream ignores: `None` keeps the caller's previous
/// values; [`SolidError::Unported`] is propagated.
fn eval_ignored<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    t: f64,
    num_derivs: usize,
    non_zero_tangents: bool,
) -> Result<Option<Vec<Vec3>>> {
    ignored(curve.evaluate(k, t, num_derivs, true, non_zero_tangents))
}

/// `SmCurve::ApproximateLength`: the length of the polygon through the curve
/// points at `samples + 1` equally spaced parameters of `interval` and, for a 2D
/// curve with `want_turn_angle`, the turning angle of its tangent in degrees
/// (`pOptUVTurnAngDeg`; `None` otherwise). A curve that cannot be evaluated (or
/// whose turn angle cannot be measured) has no length: `SM_UNDEF_DOUBLE` and no turn
/// angle, as the fork (tangency-labs/smlib 8311f8e).
///
/// # Errors
///
/// [`SolidError::Unported`] from the evaluator.
pub fn approximate_length<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    interval: &Extent1d,
    samples: usize,
    want_turn_angle: bool,
) -> Result<(f64, Option<f64>)> {
    // init output
    let mut ret = 0.0;

    // as the fork, a curve that cannot be evaluated has no length: SM_UNDEF_DOUBLE
    // (tangency-labs/smlib 8311f8e)
    let undef = Ok((crate::math::UNDEF_DOUBLE, None));

    // switch for turning angles
    if curve.dim() == 2 && want_turn_angle {
        let z = Vec3::new(0.0, 0.0, 1.0);
        let mut turn_ang_rad = 0.0;

        // Get Start and end Points
        let mut last = match eval_ignored(k, curve, interval.min(), 1, true)? {
            Some(v) => [at(&v, 0), at(&v, 1)],
            None => return undef,
        };
        let mut curr = match eval_ignored(k, curve, interval.max(), 1, true)? {
            Some(v) => [at(&v, 0), at(&v, 1)],
            None => return undef,
        };

        // Get base of ActTurnAngRad = BaseTurnAngRad +- N*2PI
        let base_turn_ang_rad = match z.ccw_angle_between(last[1], curr[1]) {
            Err(e) if !e.is_unported_or_cancelled() => return undef,
            r => r?,
        };

        // for every sample point - assume enough sample points that every turn is less than 180 degrees
        for ii in 1..=samples {
            // normalized parameter
            let param = if ii < samples {
                interval.evaluate(ii as f64 / samples as f64)
            } else {
                interval.max()
            };

            // Evaluate and accumulate distance
            match eval_ignored(k, curve, param, 1, true)? {
                Some(v) => curr = [at(&v, 0), at(&v, 1)],
                None => return undef,
            }
            ret += curr[0].distance(last[0]);

            // accumulate turn angle
            let this_turn_ang_rad = match z.ccw_angle_between(last[1], curr[1]) {
                Err(e) if !e.is_unported_or_cancelled() => return undef,
                r => r?,
            };
            turn_ang_rad += this_turn_ang_rad;

            // for next iter
            last = curr;
        }

        // Get N of ActTurnAngRad = BaseTurnAngRad +- N*2PI
        let n = ((turn_ang_rad - base_turn_ang_rad) / (2.0 * PI)).round();

        // set TurnAngDeg output
        let turn_deg = (base_turn_ang_rad + n * 2.0 * PI) * (180.0 / PI);
        Ok((ret, Some(turn_deg)))
    } else {
        let point = |t: f64| -> Result<Option<Point3>> { ignored(curve.evaluate_point(k, t)) };

        // Get Start Point
        let Some(mut last) = point(interval.min())? else {
            return undef;
        };

        // for every sample point
        for ii in 1..=samples {
            // normalized parameter
            let param = if ii < samples {
                interval.evaluate(ii as f64 / samples as f64)
            } else {
                interval.max()
            };

            // evaluate and accumulate distance
            let Some(curr) = point(param)? else {
                return undef;
            };
            ret += curr.distance(last);

            // next iter
            last = curr;
        }
        Ok((ret, None))
    }
}

/// `SmCurve::EvaluateSTEP`: the NURBS evaluation with exact tangents.
///
/// # Errors
///
/// Those of the evaluator.
pub fn evaluate_step<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    step_param: f64,
    num_derivs: usize,
    from_left: bool,
) -> Result<Vec<Vec3>> {
    // pass the call along
    curve.evaluate(k, step_param, num_derivs, from_left, false)
}

/// `SmCurve::EvaluateGeometric`: `[position, first derivative, curvature vector,
/// torsion vector]` up to `num_vectors` (at most 3).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for `num_vectors > 3` (an upstream assert); those of
/// the evaluator and of [`frenet_from_derivatives`].
pub fn evaluate_geometric<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    param: f64,
    num_vectors: usize,
    from_left: bool,
) -> Result<Vec<Vec3>> {
    if num_vectors > 3 {
        return Err(SolidError::InvalidInput {
            operation: OP_GEOM,
            reason: "at most 3 geometric vectors",
        });
    }
    let pvvv = curve.evaluate(k, param, num_vectors, from_left, false)?;
    // pass the call along
    frenet_from_derivatives(&pvvv, num_vectors)
}

/// `SmCurve::EvaluateContinuity`: the continuity between `this` at `this_param`
/// and `other` at `other_param` (each from the left or right), with
/// `continuity_angle_tol` degrees for G1 (upstream default `SM_CONTINUITY_ANGLE`,
/// 0.5).
///
/// # Errors
///
/// Those of the evaluators and of [`evaluate_curve_continuity`].
pub fn evaluate_continuity<A, B>(
    k: &Kernel,
    this: &A,
    this_param: f64,
    this_from_left: bool,
    other: &B,
    other_param: f64,
    other_from_left: bool,
    continuity_angle_tol: f64,
) -> Result<CurveContinuity>
where
    A: CurveEvaluate + ?Sized,
    B: CurveEvaluate + ?Sized,
{
    // evaluate the curves (exact tangent values)
    let left = this.evaluate(k, this_param, 3, this_from_left, false)?;
    let right = other.evaluate(k, other_param, 3, other_from_left, false)?;

    let eval_left = CurveEval {
        position: at(&left, 0),
        first: at(&left, 1),
        second: at(&left, 2),
        third: Some(at(&left, 3)),
    };
    let eval_right = CurveEval {
        position: at(&right, 0),
        first: at(&right, 1),
        second: at(&right, 2),
        third: Some(at(&right, 3)),
    };
    let continuity = evaluate_curve_continuity(&eval_left, &eval_right, continuity_angle_tol)?;

    // set outputs
    Ok(CurveContinuity {
        continuity,
        this_eval: [at(&left, 0), at(&left, 1), at(&left, 2)],
        other_eval: [at(&right, 0), at(&right, 1), at(&right, 2)],
    })
}

/// `SmCurve::EuclidianStepOff`: the parameter whose point is `step_off_distance`
/// (chord length) from the point at `start_param`, searching forward
/// (`forward`, `SM_OT_SAME`) or backward within `interval`, to relative accuracy
/// `tol_3d`.
///
/// # Errors
///
/// Those of the evaluator.
pub fn euclidian_step_off<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    interval: &Extent1d,
    start_param: f64,
    forward: bool,
    step_off_distance: f64,
    tol_3d: f64,
) -> Result<StepOff> {
    // init outputs
    let mut out = StepOff {
        converged: true,
        clamped: false,
        end_param: start_param,
    };

    // no work - spacing equal to zero
    if step_off_distance.abs() < EFF_ZERO {
        return Ok(out);
    }

    // get start evaluation point
    let pv = curve.evaluate(k, start_param, 1, true, true)?;
    let sign = if forward { 1.0 } else { -1.0 };

    // guess param value expected to be dStepOffDistance from initial point
    let mut end_param = start_param + sign * step_off_distance / at(&pv, 1).length();

    let mut count = 0u32;
    let mut num_outside = 0u32;
    while count < 30 {
        count += 1;

        // clamp guesses outside of the interval range
        if !interval.contains_value(end_param, 0.0) {
            // count number of outside guesses - quit if count exceeds 3
            num_outside += 1;
            end_param = interval.clamp_value(end_param);
            if num_outside > 3 {
                out.converged = false;
                out.clamped = true;
                out.end_param = end_param;
                return Ok(out);
            }
        }

        // check the guessed distance
        let pv2 = curve.evaluate(k, end_param, 1, true, true)?;
        let dist = at(&pv2, 0).distance(at(&pv, 0));

        // success stop: distance is less than tolerance
        if (dist / step_off_distance - 1.0).abs() < tol_3d {
            break;
        }

        // get a new guess
        let delta = (step_off_distance - dist) / at(&pv2, 1).length();
        end_param += sign * delta;

        // failure stop: failed to converge within 30 reps
        if count == 30 {
            out.converged = false;
            out.end_param = end_param;
            return Ok(out);
        }
    }

    out.end_param = end_param;
    Ok(out)
}

/// `sm_SnapSolToSpecifiedEndpoint`: with `vec_to_inside` (the curve tangent
/// pointing from the wanted end into the curve), a solution within `snap_tol` of
/// an interval end is snapped to that end when the end's inward tangent agrees
/// with `vec_to_inside`, and marked bad when it opposes it. Returns the solution
/// and whether it is good.
///
/// # Errors
///
/// Those of the evaluator.
pub fn snap_sol_to_specified_endpoint<C: CurveEvaluate + ?Sized>(
    k: &Kernel,
    curve: &C,
    interval: &Extent1d,
    vec_to_inside: Option<Vec3>,
    solution: f64,
    snap_tol: f64,
) -> Result<(f64, bool)> {
    // init output
    let mut good = true;
    let mut solution = solution;
    let mut min_bound = false;

    // All solutions are good when cpVecToCrvInside == NULL
    let Some(vec_to_inside) = vec_to_inside else {
        return Ok((solution, good));
    };

    // The given point on the curve:
    let sol_pnt = curve.evaluate_point(k, solution)?;

    // Check the start point
    let pv = curve.evaluate(k, interval.min(), 1, true, true)?;
    let min_gap = at(&pv, 0).distance(sol_pnt);

    // when MinBoundary/Solution gap is less than tolerance
    if min_gap < snap_tol {
        min_bound = true;

        // snap Solution to start boundary
        if vec_to_inside.dot(at(&pv, 1)) < 0.0 {
            good = false;
        } else {
            good = true;
            solution = interval.min();
        }
    }

    // get MaxBoundaryPoint and gap
    let pv = curve.evaluate(k, interval.max(), 1, true, true)?;
    let max_gap = at(&pv, 0).distance(sol_pnt);

    // when MaxBoundary/Solution gap is less than tolerance and we haven't snapped to the minBoundary
    if max_gap < snap_tol && (!min_bound || !good) {
        // snap Solution to end boundary
        let tan = -at(&pv, 1);
        if vec_to_inside.dot(tan) < 0.0 {
            good = false;
        } else {
            good = true;
            solution = interval.max();
        }
    }
    Ok((solution, good))
}

/// The min/max separation function of two equally parameterised curves
/// (`SmFindCurveDistanceExtremaEFO`; its `Evaluate` is unit `curve.curve_p4`).
#[derive(Debug, Clone, Copy)]
pub struct FindCurveDistanceExtrema<'a> {
    /// Caller context for virtual evaluations.
    pub kernel: &'a Kernel,

    /// `m_pCurve1`.
    pub curve1: &'a Curve,
    /// `m_pCurve2`.
    pub curve2: &'a Curve,
    /// `m_sDomain`: domain of interest on the curves.
    pub domain: Extent1d,
    /// `m_dTol`: stopping tolerance.
    pub tol: f64,
}

impl<'a> FindCurveDistanceExtrema<'a> {
    /// `SmFindCurveDistanceExtremaEFO(pCurve1, pCurve2, rsDomain, dTol)`.
    #[must_use]
    pub const fn new(
        k: &'a Kernel,
        curve1: &'a Curve,
        curve2: &'a Curve,
        domain: Extent1d,
        tol: f64,
    ) -> Self {
        Self {
            kernel: k,
            curve1,
            curve2,
            domain,
            tol,
        }
    }
}

/// Curve/curve global solver (`SmCCGlobalSolver`): one parameter per tree.
#[derive(Debug, Clone)]
pub struct CcGlobalSolver<'t, O> {
    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_crInterval1`: interval of the first curve.
    pub interval1: Extent1d,
    /// `m_crInterval2`: interval of the second curve.
    pub interval2: Extent1d,
    /// The curves the two trees decompose (upstream reads them back from the trees'
    /// curve caches, `GetOwner()->GetCurve()`); `None` until set with
    /// [`CcGlobalSolver::with_curves`].
    pub curves: Option<[&'t Curve; 2]>,
    /// The kernel the local solves run in (upstream reaches it through the curves'
    /// context); `None` until set with [`CcGlobalSolver::with_curves`].
    pub kernel: Option<&'t Kernel>,
    /// Best feasible distance of a rejected projected-minimum candidate.
    pub(super) rejected_projected_distance: f64,
}

impl<'t, O: SolutionObject + 't> CcGlobalSolver<'t, O> {
    /// `SmCCGlobalSolver(pPointTree, pCurveTree, crInterval1, crInterval2)`.
    #[must_use]
    pub fn new(
        tree1: &'t Tree<O>,
        tree2: &'t Tree<O>,
        interval1: Extent1d,
        interval2: Extent1d,
    ) -> Self {
        Self {
            base: GlobalSolver::with_trees(tree1, tree2, 1),
            interval1,
            interval2,
            curves: None,
            kernel: None,
            rejected_projected_distance: f64::INFINITY,
        }
    }

    /// The solver with `curve1` and `curve2`, the curves its trees were built for,
    /// and the kernel `k`, which [`GlobalSolve::local_solve`] needs.
    #[must_use]
    pub fn with_curves(mut self, curve1: &'t Curve, curve2: &'t Curve, k: &'t Kernel) -> Self {
        self.curves = Some([curve1, curve2]);
        self.kernel = Some(k);
        self.base.fixes = k.fixes;
        self.base.cancel.clone_from(&k.cancel);
        self
    }

    /// `SmCCGlobalSolver::BranchMayContainAnswers`: the base test, except for
    /// `SM_SO_NORMALIZE` and `SM_SO_PROJECTED_TANGENCY`, which cull span pairs whose
    /// chords and turning angles rule out common normals or tangents.
    /// `SM_SO_SURFACE_PROJECTED_INTERSECT` runs the base test with the second curve
    /// as the second tree's owner object.
    ///
    /// # Errors
    ///
    /// Those of the base test and of the vector and tree queries;
    /// [`SolidError::Unported`] once the curve span data is needed.
    pub fn may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        let op = self.base.operation;
        if op == SolverOperation::SurfaceProjectedIntersect {
            // The base test, with the second tree's owner curve (upstream
            // `apBranch[1]->GetOwnerObject()`) read from the solver's curves.
            if let (Some([_, curve2]), Some(k)) = (self.curves, self.kernel) {
                return self.base.surface_projected_may_contain_answers(
                    branch,
                    Some((k, curve2.as_crv_on_surf())),
                );
            }
        }
        if op != SolverOperation::Normalize && op != SolverOperation::ProjectedTangency {
            return self.base.branch_may_contain_answers(branch);
        }

        let node1 = self.base.branch_node(branch, 0)?;
        let node2 = self.base.branch_node(branch, 1)?;

        // Make sure nodes are SmBezierSpan types
        if !is_curve_aux(node1) || !is_curve_aux(node2) {
            return Ok(true);
        }

        // NER on the span data: SM_ERR_NULL_POINTER, read as TRUE by the callers
        if !has_data(node1) || !has_data(node2) {
            return Ok(true);
        }
        let tree1 = self.base.tree(0)?;
        let tree2 = self.base.tree(1)?;
        let turn1 = span_max_turning_angle_deg(tree1, node1)?;
        let turn2 = span_max_turning_angle_deg(tree2, node2)?;

        // Can't check for Normals when accumulated angle turning in both spans exceeds 90
        if turn1 + turn2 > 90.0 {
            return Ok(true);
        }

        let (start1, mut end1) = span_ends(tree1, node1)?;
        let (mut start2, mut end2) = span_ends(tree2, node2)?;

        // for PROJECTED_TANGENCY - project endPoints to common plane
        if op == SolverOperation::ProjectedTangency {
            let normal = self.base.opt_vector(0)?;
            end1 = point_project_to_plane(end1, start1, normal);
            start2 = point_project_to_plane(start2, start1, normal);
            end2 = point_project_to_plane(end2, start1, normal);
        }

        // get 1st and 2nd curve endPoint chord lines
        let line_vec1 = end1 - start1;
        let line_vec2 = end2 - start2;

        // If we don't have good lines quit here with a TRUE
        if line_vec1.length_squared() < EFF_ZERO_SQ || line_vec2.length_squared() < EFF_ZERO_SQ {
            return Ok(true);
        }

        // get closest line between 1st and 2nd curve endPoint chordLines
        if let Ok((t1, t2)) = line_line_closest_point(start1, line_vec1, start2, line_vec2) {
            let p1 = start1 + t1 * line_vec1;
            let p2 = start2 + t2 * line_vec2;
            let vec = p1 - p2;

            // when gap vector is zero
            if vec.length_squared() < EFF_ZERO_SQ {
                // Coplanarity - get angle between chords lines
                let ang = line_vec1.angle_between(line_vec2)?;
                let mut ang_deg = ang * 180.0 / PI;
                if ang_deg > 90.0 {
                    ang_deg = 180.0 - ang_deg;
                }

                // when angle is larger than the combined turning angle
                let combined = turn1 + turn2;
                if ang_deg * 0.99 - EFF_ZERO > combined {
                    // no normalized solution possible
                    return Ok(false);
                }
            }
        }

        // For now this is as far as we go with the projected tangency
        if op == SolverOperation::ProjectedTangency {
            return Ok(true);
        }

        // First Test to see if segment 2 is outside of valid angle of segment1
        if turn1 < 90.0 {
            let (ang1, t1) = segment_point_angle_deg_to_perp(start1, end1, start2);
            let (ang2, t2) = segment_point_angle_deg_to_perp(start1, end1, end2);
            if min2(ang1, ang2) > turn1 && (t1 - t2).abs() < EFF_ZERO {
                return Ok(false);
            }
        }

        // Now test to see if segment 1 is outside of valid angle of segment 2
        if turn2 < 90.0 {
            let (ang1, t1) = segment_point_angle_deg_to_perp(start2, end2, start1);
            let (ang2, t2) = segment_point_angle_deg_to_perp(start2, end2, end1);
            if min2(ang1, ang2) > turn2 && (t1 - t2).abs() < EFF_ZERO {
                return Ok(false);
            }
        }

        // all done - there may be an answer here
        Ok(true)
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for CcGlobalSolver<'t, O> {
    fn solver(&self) -> &GlobalSolver<'t, O> {
        &self.base
    }

    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O> {
        &mut self.base
    }

    fn branch_may_contain_answers(&mut self, branch: &Branch) -> Result<bool> {
        self.may_contain_answers(branch)
    }

    fn local_solve(&mut self, branch: &Branch) -> Result<bool> {
        self.local_solve_branch(branch)
    }

    /// `SmGlobalSolver::IdenticalSolutions` (not overridden upstream), with each
    /// solution curve's natural interval read from the curve its tree decomposes
    /// (see `TreeCurves`).
    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        let trees = [self.base.trees[0], self.base.trees[1]];
        let curves = self
            .curves
            .map_or([None, None], |[c1, c2]| [Some(c1), Some(c2)]);
        let domains = TreeCurves { trees, curves };
        self.base.identical_solutions_in(sol1, sol2, &domains)
    }
}

/// Curve/point global solver (`SmCPGlobalSolver`): a point tree and a curve tree,
/// one parameter.
#[derive(Debug, Clone)]
pub struct CpGlobalSolver<'t, O> {
    /// Caller context for virtual evaluations.
    pub kernel: &'t Kernel,

    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_crInterval`: the curve interval to query.
    pub interval: Extent1d,
    /// The curve the curve tree decomposes (upstream reads it back from the tree's
    /// curve cache, `GetOwner()->GetCurve()`); `None` until set with
    /// [`CpGlobalSolver::with_curve`].
    pub curve: Option<&'t Curve>,
    /// The caller's `SmTol::GetZoneTol3d(const SmObject*)` of the solution handles
    /// ([`GlobalSolve::object_zone_tol_3d`]); `None` defers.
    pub zone_tol_3d: Option<ObjectZoneTol<'t, O>>,
}

impl<'t, O: SolutionObject + 't> CpGlobalSolver<'t, O> {
    /// `SmCPGlobalSolver(rContext, pPointTree, pCurveTree, crInterval)`.
    #[must_use]
    pub fn new(
        k: &'t Kernel,
        point_tree: &'t Tree<O>,
        curve_tree: &'t Tree<O>,
        interval: Extent1d,
    ) -> Self {
        Self {
            kernel: k,
            base: GlobalSolver::with_trees_and_kernel(k, point_tree, curve_tree, 1),
            interval,
            curve: None,
            zone_tol_3d: None,
        }
    }

    /// The solver with the curve its curve tree decomposes (needed by
    /// `LocalSolve`).
    #[must_use]
    pub const fn with_curve(mut self, curve: &'t Curve) -> Self {
        self.curve = Some(curve);
        self
    }

    /// `SmCPGlobalSolver::BranchMayContainAnswers`: the base test, except for
    /// `SM_SO_NORMALIZE`, which culls spans no perpendicular from the point can
    /// reach given their turning angle.
    ///
    /// # Errors
    ///
    /// Those of the base test and of the tree queries; [`SolidError::Unported`] once
    /// the curve span data is needed.
    pub fn may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        // Use general BranchMayContainAnswers() check for all cases but NORMALIZE
        if self.base.operation != SolverOperation::Normalize {
            return self.base.branch_may_contain_answers(branch);
        }

        let point_node = self.base.branch_node(branch, 0)?;
        let curve_node = self.base.branch_node(branch, 1)?;
        // NER on the span data: SM_ERR_NULL_POINTER, read as TRUE by the callers
        if !has_data(curve_node) {
            return Ok(true);
        }
        let test_pnt = point_node.bbox.min();

        // no culling - When Curve node is not part of a curve decomposition tree
        if !is_curve_aux(curve_node) {
            return Ok(true);
        }

        // no culling until BezSpan's turning angle gets down below 90 degrees
        let curve_tree = self.base.tree(1)?;
        let turn = span_max_turning_angle_deg(curve_tree, curve_node)?;
        if turn > 90.0 {
            return Ok(true);
        }

        // First check whether the given point is within tolerance of either end point.
        let (pt0, pt1) = span_ends(curve_tree, curve_node)?;
        let tol = self.base.tolerance_3d;
        if test_pnt.closer_than(tol, pt0) {
            return Ok(true);
        }
        if test_pnt.closer_than(tol, pt1) {
            return Ok(true);
        }

        // compute the angle from 90 degrees for the testPoint to the span chord segment
        let (ang_deg_from_perp, _t) = segment_point_angle_deg_to_perp(pt0, pt1, test_pnt);

        // cull cases where no perp drop point is possible
        if ang_deg_from_perp * 0.99 - EFF_ZERO > turn {
            return Ok(false);
        }
        Ok(true)
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for CpGlobalSolver<'t, O> {
    fn solver(&self) -> &GlobalSolver<'t, O> {
        &self.base
    }

    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O> {
        &mut self.base
    }

    fn object_zone_tol_3d(&self, object: O) -> Result<f64> {
        resolve_object_zone_tol_3d(self.zone_tol_3d, object)
    }

    fn branch_may_contain_answers(&mut self, branch: &Branch) -> Result<bool> {
        self.may_contain_answers(branch)
    }

    fn local_solve(&mut self, branch: &Branch) -> Result<bool> {
        let k = self.kernel;
        self.local_solve_branch(k, branch)
    }

    /// `SmGlobalSolver::IdenticalSolutions` (not overridden upstream), with the
    /// solution curve's natural interval read from the curve the curve tree
    /// decomposes (see `TreeCurves`).
    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        let domains = TreeCurves {
            trees: [None, self.base.trees[1]],
            curves: [None, self.curve],
        };
        self.base.identical_solutions_in(sol1, sol2, &domains)
    }
}

/// Curve property global solver (`SmCurvePropertyGS`): one curve tree, one
/// parameter.
#[derive(Debug, Clone)]
pub struct CurvePropertyGs<'t, O> {
    /// Caller context for virtual evaluations.
    pub kernel: &'t Kernel,

    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_crInterval`: the curve interval to examine.
    pub interval: Extent1d,
    /// `m_eCurveProperty`: the property to find.
    pub property: CurvePropertyType,
    /// `m_cpdPropertyValue` (`None` = null).
    pub property_value: Option<f64>,
    /// `m_cpOptVectors` (this class's own member; [`CurvePropertyGs::new`] also forwards
    /// it to `base.opt_vectors`, which upstream leaves shadowed and empty).
    pub opt_vectors: Vec<Vec3>,
    /// The curve the tree decomposes (upstream reads it back as the tree node's
    /// owner object, `pCurveNode->GetOwnerObject()`); `None` until set with
    /// [`CurvePropertyGs::with_curve`].
    pub curve: Option<&'t Curve>,
}

impl<'t, O: SolutionObject + 't> CurvePropertyGs<'t, O> {
    /// `SmCurvePropertyGS(pCurveTree, crInterval, eCurveProperty, cpdPropertyValue,
    /// cpOptVectors)`.
    #[must_use]
    pub fn new(
        k: &'t Kernel,
        curve_tree: &'t Tree<O>,
        interval: Extent1d,
        property: CurvePropertyType,
        property_value: Option<f64>,
        opt_vectors: Vec<Vec3>,
    ) -> Self {
        let mut base = GlobalSolver::with_tree_and_kernel(k, curve_tree, 1);
        base.opt_vectors.clone_from(&opt_vectors);
        Self {
            kernel: k,
            base,
            interval,
            property,
            property_value,
            opt_vectors,
            curve: None,
        }
    }

    /// The solver with `curve`, the curve its tree was built for (the owner object
    /// of the tree's nodes upstream), which [`GlobalSolve::local_solve`] evaluates.
    #[must_use]
    pub const fn with_curve(mut self, curve: &'t Curve) -> Self {
        self.curve = Some(curve);
        self
    }

    /// Optional vector `i` (`m_cpOptVectors[i]`; reads `base.opt_vectors` when it is
    /// populated).
    pub(crate) fn opt(&self, i: usize) -> Result<Vec3> {
        let vecs = if self.base.opt_vectors.is_empty() {
            &self.opt_vectors
        } else {
            &self.base.opt_vectors
        };
        let err = SolidError::InvalidInput {
            operation: OP_GS,
            reason: "missing optional vector",
        };
        vecs.get(i).copied().ok_or(err)
    }

    /// `*m_cpdPropertyValue`.
    pub(crate) fn value(&self) -> Result<f64> {
        self.property_value.ok_or(SolidError::InvalidInput {
            operation: OP_GS,
            reason: "missing property value",
        })
    }

    /// `SmCurvePropertyGS::FindBestSubdivisionNode`: for the angle and projected
    /// point properties, always tree 0, visiting first the child whose box centre is
    /// angularly closer to the plane (or nearer / farther from the projected
    /// point); the base choice otherwise.
    ///
    /// # Errors
    ///
    /// `InvalidInput` ([`CurveFailure::CurveNodeWithoutChild`], status
    /// `SM_ERR_NULL_POINTER`) for a node without both children; those of the base choice and of the vector queries.
    pub fn best_subdivision_node(&self, branch: &Branch) -> Result<(usize, bool)> {
        use CurvePropertyType as P;
        let prop = self.property;
        if !matches!(
            prop,
            P::MinimizeAngleToPlane
                | P::MinimizeDirectedAngle
                | P::MinimizeCcwAngle
                | P::ProjectedPointMinimize
                | P::ProjectedPointMaximize
        ) {
            return self.base.find_best_subdivision_node(branch);
        }

        // take the branch whose bounding box centre is angularly closer to the plane
        let mut swap = false;
        let curve_node = self.base.branch_node(branch, 0)?;
        let tree = self.base.tree(0)?;
        let null = || SolidError::curve(OP_GS, CurveFailure::CurveNodeWithoutChild);
        let node1 = tree.node(curve_node.child1.ok_or_else(null)?)?;
        let node2 = tree.node(curve_node.child2.ok_or_else(null)?)?;
        let sph1 = node1.bbox.sphere_bound();
        let sph2 = node2.bbox.sphere_bound();
        let mut cent1 = sph1.center;
        let mut cent2 = sph2.center;
        if matches!(
            prop,
            P::MinimizeAngleToPlane | P::MinimizeDirectedAngle | P::MinimizeCcwAngle
        ) {
            let (o0, o1, o2) = (self.opt(0)?, self.opt(1)?, self.opt(2)?);
            // Project sVec1 to the projection plane
            let mut vec1 = o1.cross(cent1 - o0).cross(o1);
            if vec1.length_squared() < EFF_ZERO {
                return Ok((0, swap));
            }
            vec1 = vec1.unitize()?;
            let cos_theta1 = property_angle(prop, o1, o2, vec1)?;

            let mut vec2 = o1.cross(cent2 - o0).cross(o1); // Project vector to plane
            if vec2.length_squared() < EFF_ZERO {
                return Ok((0, swap));
            }
            vec2 = vec2.unitize()?;
            let cos_theta2 = property_angle(prop, o1, o2, vec2)?;

            if cos_theta2 < cos_theta1 {
                swap = true;
            }
        } else {
            let (o0, o1) = (self.opt(0)?, self.opt(1)?);
            // Project points to the plane and see which is better branch to persue
            cent1 = point_project_to_plane(cent1, o0, o1);
            cent2 = point_project_to_plane(cent2, o0, o1);
            if prop == P::ProjectedPointMinimize {
                if cent1.distance_squared(o0) > cent2.distance_squared(o0) {
                    swap = true;
                }
            } else if cent1.distance_squared(o0) < cent2.distance_squared(o0) {
                // Maximize
                swap = true;
            }
        }
        Ok((0, swap))
    }

    /// `SmCurvePropertyGS::BranchMayContainAnswers`: false when the node's box (or
    /// span) cannot hold the property (see the per-property tests upstream).
    ///
    /// # Errors
    ///
    /// Those of the vector and tree queries; [`SolidError::InvalidInput`] for a
    /// missing optional vector or value; [`SolidError::Unported`] once the curve span
    /// data is needed.
    pub fn may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        use CurvePropertyType as P;
        let curve_node = self.base.branch_node(branch, 0)?;
        // NER on the span data: SM_ERR_NULL_POINTER, read as TRUE by the callers
        if !has_data(curve_node) {
            return Ok(true);
        }
        let bbox = curve_node.bbox;
        let tol = self.base.tolerance_3d;
        let best_sq = self.base.best_answer_so_far_sq;
        let prop = self.property;

        match prop {
            // false when the target point is further from the box than the best answer
            P::ProjectedPointMinimize => {
                let (o0, o1) = (self.opt(0)?, self.opt(1)?);
                let sph = bbox.sphere_bound();
                let center = point_project_to_plane(sph.center, o0, o1);
                let mut dist = o0.distance(center) - sph.radius - tol;
                if dist < 0.0 {
                    dist = 0.0;
                }
                if dist * dist > best_sq {
                    return Ok(false);
                }
                return Ok(true);
            }
            // false when the target point is closer to the box than the best answer
            P::ProjectedPointMaximize => {
                let (o0, o1) = (self.opt(0)?, self.opt(1)?);
                let sph = bbox.sphere_bound();
                let center = point_project_to_plane(sph.center, o0, o1);
                let dist = o0.distance(center) + sph.radius + tol;
                if dist * dist < best_sq {
                    return Ok(false);
                }
                return Ok(true);
            }
            // false when min/max distances to bbox don't bracket the target distance
            P::DistanceToPoint => {
                let point_box = Extent3d::from_point(self.opt(0)?);
                let v = self.value()?;
                let rad_squared = v * v;

                let dist_sq = point_box.max_distance_squared(&bbox);
                if dist_sq < rad_squared - EFF_ZERO {
                    return Ok(false);
                }
                let dist_sq = point_box.min_distance_squared(&bbox);
                if dist_sq > rad_squared + EFF_ZERO {
                    return Ok(false);
                }

                // Also, if curve box contains point:
                if dist_sq < EFF_ZERO_SQ {
                    let size_sq = bbox.size().length_squared();
                    if size_sq < rad_squared - EFF_ZERO {
                        return Ok(false);
                    }
                }
                return Ok(true);
            }
            // false when no bbox corner angle is less than the current best answer
            P::MinimizeAngleToPlane | P::MinimizeDirectedAngle | P::MinimizeCcwAngle => {
                let (o0, o1, o2) = (self.opt(0)?, self.opt(1)?, self.opt(2)?);
                for i in 0..2u32 {
                    let xv = f64::from(i);
                    for j in 0..2u32 {
                        let yv = f64::from(j);
                        for k in 0..2u32 {
                            // WR-35: upstream writes `dZV = 1.0 * j` instead of `k`.
                            let zv = f64::from(k);
                            let test_pnt = bbox.evaluate(xv, yv, zv);
                            let mut vec = o1.cross(test_pnt - o0).cross(o1);
                            if vec.length_squared() < EFF_ZERO {
                                return Ok(true);
                            }
                            vec = vec.unitize()?;
                            // as the fork, an angle that cannot be measured rules
                            // nothing out (tangency-labs/smlib 8311f8e)
                            let cos_theta = match property_angle(prop, o1, o2, vec) {
                                Ok(c) => c,
                                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                                Err(_) => return Ok(true),
                            };
                            if (cos_theta * cos_theta.abs()) + EFF_ZERO_SQRT < best_sq {
                                return Ok(true);
                            }
                        }
                    }
                }
                // If all of points pass the test then we are done with this branch
                return Ok(false);
            }
            // false when bbox does not intersect the cylinder radius
            P::CylinderIntersection => {
                let cyl_radius = self.value()?;
                let sph = bbox.sphere_bound();
                let (o0, o1) = (self.opt(0)?, self.opt(1)?);
                let vec = o1.cross(sph.center - o0).cross(o1);
                if (vec.length() - cyl_radius).abs() - tol > sph.radius {
                    return Ok(false);
                }
                return Ok(true);
            }
            // false when bbox and pseudo bbox does not intersect plane
            P::PlaneIntersection => {
                let abc = self.opt(0)?;
                let d = self.value()?;
                let sph = bbox.sphere_bound();
                let dist = sph.center.dot(abc) + d;

                if dist.abs() > sph.radius + tol {
                    return Ok(false);
                }
                let mut ret = dist.abs() < tol;

                // Here we'll test corners then other points to get a tighter test
                let crosses = |p: Point3| {
                    let d2 = abc.dot(p) + d;
                    dist * d2 < 0.0 || d2.abs() < tol
                };
                if crosses(bbox.max()) {
                    ret = true;
                }
                for corner in [
                    None,
                    Some((1.0, 0.0, 0.0)),
                    Some((1.0, 1.0, 0.0)),
                    Some((1.0, 0.0, 1.0)),
                    Some((0.0, 1.0, 0.0)),
                    Some((0.0, 1.0, 1.0)),
                    Some((0.0, 0.0, 1.0)),
                ] {
                    if ret {
                        break;
                    }
                    let p = match corner {
                        None => bbox.min(),
                        Some((x, y, z)) => bbox.evaluate(x, y, z),
                    };
                    if crosses(p) {
                        ret = true;
                    }
                }

                // bounding box completely on one side of plane
                if !ret {
                    return Ok(ret);
                }

                // Let's try the tighter pseudo box test
                if curve_node.aux_type == AuxDataType::BezierCurve {
                    let corners = span_pseudo_box_corners(self.base.tree(0)?, curve_node)?;
                    let dist = abc.dot(corners[0]) + d;
                    if dist.abs() < tol {
                        return Ok(true);
                    }
                    for c in corners.iter().skip(1) {
                        let d2 = abc.dot(*c) + d;
                        if dist * d2 < 0.0 || d2.abs() < tol {
                            return Ok(true);
                        }
                    }
                    return Ok(false);
                }
                return Ok(true);
            }
            _ => {}
        }

        // Make sure that the nodes have data in them
        if !is_curve_aux(curve_node) {
            return Ok(true);
        }

        // Don't try to make the call too soon - wait for angle to get down below 90 degrees
        let tree = self.base.tree(0)?;
        let turn = span_max_turning_angle_deg(tree, curve_node)?;
        if turn > 90.0 {
            return Ok(true);
        }

        // return false when turning angle is not near 90 degrees
        if prop == P::PerpendicularToVector || prop == P::MaximaToPlane {
            let (line_pt, end) = span_ends(tree, curve_node)?;
            let line_vec = end - line_pt;

            // no solutions for degenerate spans
            if line_vec.length_squared() < EFF_ZERO_SQ {
                return Ok(false);
            }

            let reference = if prop == P::PerpendicularToVector {
                self.opt(0)?
            } else {
                self.opt(1)?
            };
            if reference.length_squared() < EFF_ZERO_SQ {
                return Ok(false);
            }
            let angle = line_vec.angle_between(reference)?;
            // WR-35: `turn` is in degrees (`m_dMaxTurningAngleDeg`) while `angle` is
            // in radians; convert `turn` (`SM_DEG2RAD`).
            let turn_bound = turn * (PI / 180.0);

            // If the angle is not near 90 degrees then we can return a FALSE
            if angle + turn_bound < PI / 2.0 || angle - turn_bound > PI / 2.0 {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

impl<O: SolutionObject> CurvePropertyGs<'_, O> {
    /// Not upstream (tangency-labs/solidcraft#31834): for
    /// [`CurvePropertyType::PlaneIntersection`], whether the curve lies farther from the plane
    /// than two bodies' tolerances together over the middle of the way between two of its
    /// single crossings with it, so that they are two crossings and not one contact.
    ///
    /// [`GlobalSolver::identical_solutions`] calls two crossings one wherever their parameters
    /// agree within 1e-4 of the curve's interval. On a circle of radius `r` that is an arc whose
    /// sagitta grows with `r`: a plane 1e-4 below the top of a circle of radius 8000 crosses it
    /// at two points 2.5 apart, 5.6e-5 of the interval, and one of the two was lost, with it one
    /// of the two circles the plane cuts from a torus.
    ///
    /// **What proves it.** The limit is the intersection tolerance ([`xsect_tol_3d`]), or the
    /// solve's own where that is larger. A point of the curve between the two crossings that is
    /// farther from the plane than the limit proves that the curve leaves the plane's tolerance
    /// band between them, so they are not one contact. A reading counts only where it passes the
    /// limit by more than its rounding: the evaluated point's
    /// ([`Curve::point_error_bound`]) and the four rounded terms of its distance from the plane
    /// ([`gamma`]: Higham, *Accuracy and Stability of Numerical Algorithms*, §3.1). Nothing is
    /// ever read from a point that is not past the limit: with any such reading, or a curve
    /// kind without a rounding bound, the two stay one solution, as before.
    ///
    /// Any one reading is a proof. All of 1/4, 1/2 and 3/4 of the way are asked for only to keep
    /// more thin stretches as they were: with the middle alone, a plane 2.02e-5 to 2.2e-5
    /// inside a torus of tube radius 8000 gave both circles and the boolean then refused, where
    /// it had left the torus whole. It fits how a boolean places faces, by stepping off the
    /// crossing into the stretch beside it, where faces no farther apart than the limit read as
    /// lying on each other.
    ///
    /// On a closed curve two crossings either side of its ends have parameters a whole interval
    /// apart and are never called identical, so the way between them never runs through the
    /// ends. A plane the curve touches, or runs along within the bound, keeps one solution.
    fn curve_leaves_plane_between(&self, sol1: &Solution<O>, sol2: &Solution<O>) -> Result<bool> {
        if self.property != CurvePropertyType::PlaneIntersection
            || sol1.solution_type != SolutionType::SingleValue
            || sol2.solution_type != SolutionType::SingleValue
        {
            return Ok(false);
        }
        let (Some(curve), Some(offset)) = (self.curve, self.property_value) else {
            return Ok(false);
        };
        let (k, normal) = (self.kernel, self.opt(0)?);
        let bound = xsect_tol_3d(k, SmallTopoType::NormalSize).max(self.base.tolerance_3d);
        let (t1, t2) = (sol1.start.param(0)?, sol2.start.param(0)?);
        for f in [0.25, 0.5, 0.75] {
            let t = t1 + (t2 - t1) * f;
            let Some(point) = ignored(curve.evaluate_point(k, t))? else {
                return Ok(false);
            };
            let Some(error) = curve.point_error_bound(t) else {
                return Ok(false);
            };
            let gap = (point.dot(normal) + offset).abs();
            // (`error` is a bound on each coordinate's)
            let terms = (point.x * normal.x).abs()
                + (point.y * normal.y).abs()
                + (point.z * normal.z).abs()
                + offset.abs();
            let along = normal.x.abs() + normal.y.abs() + normal.z.abs();
            let rounding = (error * along + gamma(4) * terms) * (1.0 + gamma(8));
            if !(gap.is_finite() && gap > bound + rounding) {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for CurvePropertyGs<'t, O> {
    fn solver(&self) -> &GlobalSolver<'t, O> {
        &self.base
    }

    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O> {
        &mut self.base
    }

    fn branch_may_contain_answers(&mut self, branch: &Branch) -> Result<bool> {
        self.may_contain_answers(branch)
    }

    fn find_best_subdivision_node(&self, branch: &Branch) -> Result<(usize, bool)> {
        self.best_subdivision_node(branch)
    }

    fn local_solve(&mut self, branch: &Branch) -> Result<bool> {
        let k = self.kernel;
        self.local_solve_branch(k, branch)
    }

    /// `SmGlobalSolver::IdenticalSolutions` (not overridden upstream), with the
    /// solution curve's natural interval read from the curve the tree decomposes (see
    /// `TreeCurves`), as for `CcGlobalSolver`.
    ///
    /// Not upstream (tangency-labs/solidcraft#31834): two crossings of a plane it calls
    /// identical stay one unless the curve leaves the plane between them
    /// (`curve_leaves_plane_between`).
    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        let domains = TreeCurves {
            trees: [self.base.trees[0], None],
            curves: [self.curve, None],
        };
        let (pair, preferred) = self.base.identical_solutions_in(sol1, sol2, &domains)?;
        if pair == SolutionPairType::Identical && self.curve_leaves_plane_between(sol1, sol2)? {
            return Ok((SolutionPairType::DiffParameters, None));
        }
        Ok((pair, preferred))
    }
}

/// Curve/curve intersection global solver (`SmCCIGlobalSolver`): two curve trees,
/// two parameters.
#[derive(Debug, Clone)]
pub struct CciGlobalSolver<'t, O> {
    /// The `SmGlobalSolver` state.
    pub base: GlobalSolver<'t, O>,
    /// `m_crInterval1`.
    pub interval1: Extent1d,
    /// `m_crInterval2`.
    pub interval2: Extent1d,
    /// `m_bDoProjection`: projected, rotated-projected or perspective intersection.
    pub do_projection: bool,
    /// `m_eProjectionType`, used with [`CciGlobalSolver::do_projection`].
    pub projection_type: ProjectionType,
    /// `m_bSelfIntersection`: both trees are the same tree.
    pub self_intersection: bool,
    /// The curves the two trees decompose (upstream reads them back as the tree
    /// nodes' owner objects, `pCurveNode->GetOwnerObject()`); `None` until set with
    /// [`CciGlobalSolver::with_curves`].
    pub curves: Option<[&'t Curve; 2]>,
    /// The kernel the local solves run in (upstream reaches it through the curves'
    /// context); `None` until set with [`CciGlobalSolver::with_curves`].
    pub kernel: Option<&'t Kernel>,
}

impl<'t, O: SolutionObject + 't> CciGlobalSolver<'t, O> {
    /// `SmCCIGlobalSolver(pCurve1Tree, pCurve2Tree, crInterval1, crInterval2,
    /// bDoProjection, eProjectionType)` (upstream defaults `FALSE`,
    /// `SM_PT_PARALLEL`).
    #[must_use]
    pub fn new(
        tree1: &'t Tree<O>,
        tree2: &'t Tree<O>,
        interval1: Extent1d,
        interval2: Extent1d,
        do_projection: bool,
        projection_type: ProjectionType,
    ) -> Self {
        Self {
            base: GlobalSolver::with_trees(tree1, tree2, 2),
            interval1,
            interval2,
            do_projection,
            projection_type,
            self_intersection: core::ptr::eq(core::ptr::from_ref(tree1), core::ptr::from_ref(tree2)),
            curves: None,
            kernel: None,
        }
    }

    /// The solver with `curve1` and `curve2`, the curves its trees were built for
    /// (the owner objects of the trees' nodes upstream), and the kernel `k`, which
    /// [`GlobalSolve::local_solve`] needs.
    #[must_use]
    pub fn with_curves(mut self, curve1: &'t Curve, curve2: &'t Curve, k: &'t Kernel) -> Self {
        self.curves = Some([curve1, curve2]);
        self.kernel = Some(k);
        self.base.cancel.clone_from(&k.cancel);
        self.base.fixes = k.fixes;
        self
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for CciGlobalSolver<'t, O> {
    fn solver(&self) -> &GlobalSolver<'t, O> {
        &self.base
    }

    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O> {
        &mut self.base
    }

    fn local_solve(&mut self, branch: &Branch) -> Result<bool> {
        self.local_solve_branch(branch)
    }

    /// `SmGlobalSolver::IdenticalSolutions` (not overridden upstream), with each
    /// solution curve's natural interval read from the curve its tree decomposes (see
    /// `TreeCurves`), as for `CcGlobalSolver`.
    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        let trees = [self.base.trees[0], self.base.trees[1]];
        let curves = self
            .curves
            .map_or([None, None], |[c1, c2]| [Some(c1), Some(c2)]);
        let domains = TreeCurves { trees, curves };
        self.base.identical_solutions_in(sol1, sol2, &domains)
    }
}
