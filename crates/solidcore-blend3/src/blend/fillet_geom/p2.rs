// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Fillet geometry, part 2: the surface/surface intersection curve between two points
//! (`sm_SrfSrfIntersection`), the fillet vertex calculators that intersect two rails,
//! a rail with a side edge, or a fillet with a cross-sectional or set-back plane, the
//! rail/rail interpolation edge of a corner, the split-face bookkeeping of a fillet
//! edge, and the fillet vertex / fillet edge constructors and the fillet geometry
//! destructor.
//!
//! Upstream: `source/SMLib/src/SmFilletGeom.cpp`, `source/SMLib/inc/SmFilletGeom.h`.
//!
//! | Rust                                              | Upstream                                     |
//! |---------------------------------------------------|----------------------------------------------|
//! | [`srf_srf_intersection`], [`SrfSrfCurves`], [`SrfSrfOptions`] | `sm_SrfSrfIntersection`          |
//! | [`FilletVertex::new`](super::p1::FilletVertex::new) (in `p1`) | `SmFilletVertex::SmFilletVertex` |
//! | [`FilletBrep::calc_rail_int_rail`]                | `SmFilletVertex::CalcRailIntRail`            |
//! | [`FilletBrep::calc_rail_int_edgeuse`]             | `SmFilletVertex::CalcRailIntEdgeuse`         |
//! | [`FilletBrep::calc_vert_on_cross_section`]        | `SmFilletVertex::CalcVertOnCrossSection`     |
//! | [`FilletBrep::calc_set_back_vert`]                | `SmFilletVertex::CalcSetBackVert`            |
//! | [`FilletBrep::calc_join_section`]                 | the fork's `SmFilletVertex::CalcJoinSection` (`SmBlendCornerJoin.cpp`, 543d25a; WR-697) |
//! | [`FilletBrep::new_fillet_edge`](super::p1::FilletBrep::new_fillet_edge) (in `p1`) | `SmFilletEdge::SmFilletEdge` |
//! | [`FilletBrep::calc_rail_rail_interpolation`]      | `SmFilletEdge::CalcRailRailInterpolation`    |
//! | [`FilletBrep::update_edge_split_face`]            | `SmFilletEdge::UpdateSplitFace`              |
//! | [`FilletBrep::destroy_geom`]                      | `SmFilletGeom::~SmFilletGeom`                |
//!
//! Deviations:
//! - **A rollover's piece ends at a Join on the shared ball (solidcore-native).**
//!   `CalcRailIntEdgeuse` of a piece of a rollover partway along
//!   (`FilletGeomType::TangentRollover`), at a Join, takes the other blend's ball there where
//!   it is one of the piece's offsets and touches the side edge (`joined_rollover_end`): the
//!   piece's rail end parameters name its replaced offset, and its rollover guesses its first
//!   rail crossing, which can lie far along it.
//! - **A blend's net to the intersection's tolerance (#2510).** `SrfSrfIntersection`
//!   evaluates a blend by its definition as its certified net where the net's bound is
//!   within its approximation tolerance
//!   ([`crate::surface::procedural_blend::NetScope::within`]).
//! - **Rail end on the continued surface (WR-630, #960).** `CalcRailIntEdgeuse` evaluates the
//!   rail's end on its base surface with out-of-bounds evaluation on (the fork's
//!   tangency-labs/smlib@3f22e97).
//! - **A closed curve between two points (not upstream).** `SrfSrfIntersection` trims a
//!   closed candidate curve between the parameters its end points drop to, so the curve could
//!   run from the start the other way round: a point at the curve's closure has two parameters
//!   (the interval's ends) and the drop gives either, and the curve between the points may run
//!   through the closure. With `SrfSrfOptions::closed_by_start_direction` (off by default,
//!   set for the cap edge of a rail ending inside the face it rolled onto, whose start
//!   direction is the edge's own tangent there), the curve that leaves the start along the
//!   start direction is taken (`closure_ends`, `through_closure`); one run through the closure
//!   has no UV curve on a surface whose seam it crosses. A curve that leaves the start
//!   against it, traced or a candidate, is passed over (`leaves_along`), and with none left
//!   the intersection fails (`BlendFailure::SrfSrfHeadingNotFollowed`).
//! - **A rail's end at a side edge starts from the round's corner section (#13538).**
//!   `CalcRailIntEdgeuse`'s first guess on the side edge is where the ball's section through
//!   the filleted edge's end there touches it ([`edge_section`]), not upstream's fraction of
//!   the edge's length by the radius. Faces that hold a second ball at the side edge (two
//!   crossing cylinders, whose offsets continued as themselves are whole circles, hold the
//!   round of each crossing) let a guess away from the corner solve onto the other ball. The
//!   rest of upstream's guesses follow unchanged.
//! - **Two rails' crossing on an edge shorter than twice the radius (#17511, not upstream).**
//!   `CalcRailIntRail`'s guess is the midpoint of the points twice the radius along each edge.
//!   Where that length runs past an edge's far end, the point is not on the edge (a quarter
//!   circle of radius 10 rounded 8: it lay by the arc's far end, and the solve found the rails'
//!   other crossing, a ball past the arc's end). There, and only there, the guess is the rails'
//!   crossing to second order at the vertex (`second_order_rail_guess`, `rails_crossing`): each
//!   rail its edge's osculating circle on the edge's own span, offset as far as the round's
//!   centre stands off the side face (the side's offset surface), the crossing ahead of the
//!   vertex along both nearest the rails' points there, else the midpoint of those points. For
//!   straight and circular edges on a plane between square faces it is the crossing itself.
//!   A rail within its edge's tolerance of its tangent line over the corner is that line
//!   (#25628): a straight edge's curvature of rounding noise made a circle that met the other
//!   rail again about 1e24 mm on, and that crossing was taken.
//!   The same rails say whether two rounds next to each other round a vertex of four edges have
//!   a crossing beside the vertex to mitre on (`rails_cross_beside_vertex`, read by
//!   [`crate::blend::blend_corner::end_face_mitre`]).
//! - **Rails rolled over a smooth far edge, the whole length (#15767, solidcore-native).** A
//!   solver's rail rolled before the trace onto the face beyond a smooth far edge of its face
//!   (`FilletSolver::rolled_faces`, [`crate::blend::fillet_tangent_rollover`]) has its section's
//!   parameters on that face's surface: a mate on that side is evaluated on it (`mate_point`; on
//!   the edge's pipe, the rail's support, where it rolled onto a sharp edge), and a join's
//!   shared section takes its feet guess there (the vertex's foot taken to the rolled-over
//!   edge's nearest point, dropped on that surface) and its ends from a blend whose
//!   rails roll on the section's two faces. At a corner where only the second blend rolled, the
//!   side it rolled on being the mate's (`CalcRailIntEdgeuse`), the rolled blend places the vertex
//!   and its mate: the other's section there lies on its own face's continuation, which it leaves
//!   only in its own rollover after the trace. Without a rolled rail all of this is upstream's.
//! - **Object model.** As in `blend.fillet_geom_p1` and `_p4`, fillet vertices, edges
//!   and geometries are ids of the [`FilletBrep`] (`self`). `GetFilletSolver()` is an
//!   opaque [`FilletSolverId`] resolved in the caller's `solvers` table (index `id.0`;
//!   an id not in the table is [`SolidError::InvalidInput`], a geometry without a
//!   solver where upstream dereferences it `SM_ERR_NULL_POINTER`). The rollover
//!   caller can supply its single live solver with its actual id through
//!   `calc_rail_int_edgeuse_with_solver_ops`, which retains derived virtual
//!   operations. An unresolved adjacent id is an error.
//!   The target B-rep
//!   (the classifications, original faces and the solvers' edge uses) is `target`. The
//!   constructors `SmFilletVertex(SmFilletCorner*)` and `SmFilletEdge(SmFilletBrep*,
//!   SmFilletCorner*)` were co-ported with `blend.fillet_geom_p1` as
//!   [`FilletVertex::new`](super::p1::FilletVertex::new) and
//!   [`FilletBrep::new_fillet_edge`](super::p1::FilletBrep::new_fillet_edge) and are
//!   this unit's; `~SmFilletGeom` is [`FilletBrep::destroy_geom`] (the geometry stays in
//!   the append-only table; its centre line, owned vertices and offset surfaces go).
//! - **Vertices.** `sm_SrfSrfIntersection` takes the points of its `SmVertex`
//!   arguments (as `sm_TwoPntsIntersection` does in `blend.fillet_geom_p1`); the start
//!   direction is updated in place (`sm_TwoPntsIntersection` unitises it).
//! - **Curves.** The intersection curves keep their kind ([`Curve`]): upstream returns
//!   `SmBSplineCurve*` pointers to whatever `SmBSplineCurve`-derived object the
//!   intersector made (`SmLine`, `SmEllipse`, ...). A best curve of a kind not derived
//!   from `SmBSplineCurve` (upstream: `SM_CAST_PTR` gives `NULL`, then dereferenced) is
//!   `SM_ERR_NULL_POINTER`; such a UV curve counts as missing, as upstream, and is
//!   rebuilt by `DropCurve`.
//! - **Lazy plane NURBs.** `sm_SrfSrfIntersection` starts with `GetNaturalUVDomain` of
//!   both surfaces, which upstream makes a plane's NURB in place (finding "Lazy NURB through `const_cast`"); the port's query does not, so the routine works on
//!   copies of such planes with their NURB made (the caller's surfaces stay as they
//!   were, where upstream's now hold a NURB).
//! - **Tolerances.** `sm_SrfSrfIntersection`'s tolerance is an `SmApproxTol3d`
//!   parameter: the double converts on entry ([`approx_tol3d`]); `DropCurve`'s too.
//!   Face tolerances passed to `DropCurve` / `LiftCurve` convert the same way.
//!   Arc-length walks on edge curves explicitly carry the live edge's zone
//!   tolerance into their length caches, independently of integration accuracy.
//!   A reversed copy has no owner and retains the ordinary system tolerance.
//! - **Face surfaces.** `CalcRailRailInterpolation` drops onto and lifts from
//!   `pFace->GetSurface()`. The port evaluates a copy that keeps the surface's owner and
//!   face tolerance (`clone_for_evaluation`, not the copy constructor), through
//!   `BrepFaceServices` with the face's handle, so the surface cache is the face's
//!   trimmed one made on `target`, as `smsurf_GetSurfaceCache` finds it through
//!   `GetFace()`. The drop and the re-drop share one services object, so the cache the
//!   first one makes is the one the other uses; the lifts read the surface's own
//!   continuities and make no cache (upstream's `LiftCurve` reads the cache's arrays
//!   through `smsurf_GetSurfaceCache`). Upstream keeps that cache in
//!   the surface's slot (`GetCacheObj`; `SM_USE_GLOBAL_CACHE` is off), even when it is
//!   the plain cache `smsurf_GetSurfaceCache` falls back to after a failed trimmed
//!   build: `CacheMakeOrValidate(SM_OC_TRIMSRF, ..)` returns it as it is, and remakes
//!   only the cache of a face marked modified while B-rep editing is off. Nothing
//!   changes `target` between these calls. The lift of the concave `NxN` cubic
//!   interpolant runs after `sm_CreateCubicRailRailInterpolant`, which may change
//!   `target` (its `ComputeUVPoint` can make UV trim curves, and `RailRailIntersect`
//!   runs on it). Upstream's lift reuses the slot's cache there unless the face was
//!   marked modified; the port's makes none. The difftest does not reach that lift (the
//!   shim's corner is `SM_FCR_UNKNOWN`). The copy keeps the
//!   face tolerance it had when copied: a cache build whose `CreateUVTrimCurves` raises
//!   the face's tolerance (even on failure) leaves later calls reading the old value
//!   through the copy, where `pSurf` reads `GetFace()->GetTolerance()` live
//!   (`calc_blending_rail` has the same limit; no case shows it).
//! - **Statuses.** Upstream ignores the status of `IntersectWithPlane`,
//!   `sm_TwoPntsIntersection`, `GetRailIndexOfSideEU` and `SetMinMax` here; so does the
//!   port, except that [`SolidError::Unported`] always propagates. An intersector that
//!   fails part-way may have appended curves upstream; the Rust intersectors return
//!   nothing on failure. `FindParameterAtArcLength`'s `SM_ERR_NOT_CONVERGING` is an
//!   error where upstream `SER`s it.
//! - **Failures (#15034, TE-B-02 #19810).** No check in this file decides a refusal (the
//!   rail/edge-use miss at a corner that is not a blending corner is the vertex's
//!   `NoIntRailEu` status, which the executive reads, not a failure). Each failure keeps
//!   upstream's status and is built where it happens (its origin is that file and line):
//!   a solve that stopped is a not-converged cause with what it knows
//!   ([`BlendFailure::ArcLengthNotConverged`], [`BlendFailure::RailCrossingNotConverged`],
//!   [`BlendFailure::JoinSectionNotConverged`]); an empty search is a not-found cause
//!   ([`BlendFailure::SrfSrfNoCurveThroughEnds`], [`BlendFailure::RailEndMissesSideEdge`]);
//!   what the kernel does not build is an unsupported cause naming it (a curve or surface
//!   kind, a seam-crossing curve with no UV curve, a side edge chain past its bound, a
//!   set-back point with several feet, a Join whose blends roll off its section); a
//!   heading no curve follows is an empty search ([`BlendFailure::SrfSrfHeadingNotFollowed`],
//!   the heading is the kernel's own); an edge without its curve or a face without its
//!   surface ([`BlendFailure::EdgeWithoutCurve`], [`BlendFailure::FaceHasNoSurface`]) and a
//!   split face recorded without its faces are the caller's input. So is every link of
//!   the fillet structures the routines are given, which a caller can build with the
//!   public API (`FilletBrep::new`, `insert_fillet_vertex`, `set_fillet_corner`,
//!   `add_geom`, a caller's solvers and corners): a vertex without its corner
//!   ([`BlendFailure::FilletVertexWithoutCorner`]) and any other link that is not there or
//!   not as its kind needs ([`BlendFailure::FilletSetUpInvalid`], naming the link;
//!   `SM_ERR_NULL_POINTER` for a `NER`, else `SM_ERR`). The rest are reviewed defects
//!   ([`BlendFailure::Defect`]) whose reasons are the `const`s at the end of the file, each
//!   about state the kernel itself just built or computed: an evaluation without the
//!   derivatives it was asked for, an index or element that the code before it guarantees,
//!   a curve the kernel built of a kind it always builds, and a drop or closest point over a
//!   bounded domain, which has a minimum, finding none.
//! - **Fillet corners.** A vertex's or edge's `SmFilletCorner*` is a [`FilletCornerId`]
//!   that the caller's [`CornerLookup`] resolves to the [`FilletCorner`] (unit
//!   `blend.fillet_corner_p1`) whose filleted vertex, set-back distance, flags, fillet
//!   edges, type and `TestRailRailInterpolationCurve` the calculators read.
//! - **Solver virtuals.** The `solvers` table holds base [`FilletSolver`]s, so
//!   `RailRailIntersect` and the virtual `PointOnPlaneSolve` run with the base
//!   `SmFilletSolver` virtuals (`impl FilletSolverOps for FilletSolver`), as for the
//!   base `SmFilletSolver` the difftest shims build; the virtuals' changes to the
//!   solver (offsets, surface extensions) stay in the table. When both solvers of
//!   `RailRailIntersect` / `sm_CreateCubicRailRailInterpolant` are the same table entry
//!   (one object upstream, which Rust cannot lend twice) the second runs on a copy and
//!   its changes are dropped (finding "`blend.fillet_solver_p2`: back-edges
//!   into the solver from `blend.fillet_geom`").
//! - **Unported callees.** `SmTemporaryRadiusChange` (`blend.fillet_executive_p2`)
//!   for a solver (its set-up is a no-op for a `NULL` solver). Each stub replaces only
//!   its call; the code behind it is ported.
//! - **Record writes.** `SetPoint` on a fillet vertex and `SetCurve` on a fillet edge
//!   apply the `SM_NO_CHANGE_GEOMETRY` resets directly (as `_p1` and `_p4` do: the
//!   pseudo B-rep has no notification environment); `SetOwner` of the new curve is
//!   implied by the edge holding it.
//! - **Arguments.** Out-params become return values; `iDebugLevel` and debug drawing
//!   are dropped. One input-driven recursion: `calc_rail_int_edgeuse_with_solvers`
//!   continues a missed rail end on the next side edge across a seam's vertex (the fork's
//!   63c7962) by calling itself, at most `SIDE_EDGE_CHAIN_STEPS` (64) deep, then `SM_ERR`
//!   (the fork has no bound; a chain of seam vertices is a few edges long).
//! - **Eased corners (the fork's, tangency-labs/smlib `e74bbd3`, #1376).** At a corner
//!   with an ease (`FilletCorner::ease_dist > 0`, never by default)
//!   `calc_rail_rail_interpolation` takes at least two derivatives and the G2/G3 fairing
//!   branch (`g2_rail_rail_curve`, private) that upstream's `TRUE` condition leaves
//!   unreachable, with the fork's changes to it. A rail running backwards negates only
//!   its odd derivatives (upstream negates all); only the first is read without an ease,
//!   so the pinned results are unchanged.
pub(crate) use ::solidcore_blend2::blend::fillet_geom::p2::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::borrow::Cow;

use super::p1::SplitHints;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_custom_solver::ConstantRadiusAssistedFs;
use crate::blend::fillet_solver::edge_section::edge_section;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSolverType, FilletSurfaceGeneratorType,
};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{approx_tol3d, zone_tol3d, ANG_TOL_RAD};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::query::brep::BrepFaceServices;
use crate::surface::normal_cone::{crossing_line_in_ball, CrossingLine};
use crate::surface::plane::p2::stop_on_warning;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled_in_place;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::edgeuse::p3::{
    evaluate_binormal, get_or_create_uv_trim_curve, BinormalOptions,
};
use crate::topology::face::p2 as face2;
use crate::topology::vertex;
use crate::topology::vertexuse as vertexuse_unit;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle, VertexId, VertexuseId};

use super::p1::{
    adjust_uv_on_seam, create_cubic_rail_rail_interpolant, evaluate_mate,
    interpolate_endpts_and_tangents, two_pnts_intersection, CornerLookup, FilStatus, FilletBrep,
    FilletCornerId, FilletCornerType, FilletEdgeType, FilletGeomId, FilletSolverId,
    FilletVertexType, SurfaceHandle,
};
use super::p4::{set_edge_curve, set_vertex_point};
use super::surface_plane_curve::{ends_on_both, surface_plane_curve};

/// A co-ported `ConstantRadiusAssistedFs` view of a base [`FilletSolver`], for the
/// `blend.fillet_geom_p1` helpers that take one (they read only base members).
fn as_assisted(fs: &FilletSolver) -> ConstantRadiusAssistedFs {
    ConstantRadiusAssistedFs {
        solver: fs.clone(),
        fillet_radii: [0.0; 2],
        plain: false,
    }
}

/// `solvers[i]` for an index from [`solver_index`], for writing (the virtuals change the
/// solver: offsets, surface extensions).
fn solver_at_mut<'s>(
    solvers: &'s mut [FilletSolver],
    i: usize,
    op: &'static str,
) -> Result<&'s mut FilletSolver> {
    solvers
        .get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(op, "fillet solver id not in the solver table"))
}

/// Runs `f` on solvers `i` and `j` of the table, the two `SmFilletSolver*` upstream
/// passes (`this` and `pOtherFillet`). When both are the same table entry (one object
/// upstream, which Rust cannot borrow twice) the second runs on a copy of it: its changes
/// are dropped (finding "`blend.fillet_solver_p2`: back-edges into the
/// solver from `blend.fillet_geom`").
fn with_solver_pair<R>(
    solvers: &mut [FilletSolver],
    i: usize,
    j: usize,
    op: &'static str,
    f: impl FnOnce(&mut FilletSolver, &mut FilletSolver) -> Result<R>,
) -> Result<R> {
    if i == j {
        let mut copy = solver_at(solvers, j, op)?.clone();
        return f(solver_at_mut(solvers, i, op)?, &mut copy);
    }
    let missing = || SolidError::invalid_input(op, "fillet solver id not in the solver table");
    let (lo, hi) = if i < j { (i, j) } else { (j, i) };
    let (head, tail) = solvers.split_at_mut(hi);
    let a = head.get_mut(lo).ok_or_else(missing)?;
    let b = tail.first_mut().ok_or_else(missing)?;
    if i < j {
        f(a, b)
    } else {
        f(b, a)
    }
}

/// The index of solver `id` in the caller's table (index `id.0`).
fn solver_index(solvers: &[FilletSolver], id: FilletSolverId, op: &'static str) -> Result<usize> {
    usize::try_from(id.0)
        .ok()
        .filter(|&i| i < solvers.len())
        .ok_or_else(|| SolidError::invalid_input(op, "fillet solver id not in the solver table"))
}

/// `solvers[i]` for an index from [`solver_index`].
fn solver_at<'s>(
    solvers: &'s [FilletSolver],
    i: usize,
    op: &'static str,
) -> Result<&'s FilletSolver> {
    solvers
        .get(i)
        .ok_or_else(|| SolidError::invalid_input(op, "fillet solver id not in the solver table"))
}

// Preserve real solver ids when a caller owns one solver rather than an indexed
// executive table. Missing adjacent solvers are resolver errors, never defaults.
/// The solvers `SmFilletVertex::CalcRailIntRail` reaches through its two geometries:
/// the caller's indexed table, or the live session's retained concrete solvers.
pub enum RailRailSolvers<'a> {
    Indexed(&'a mut [FilletSolver]),
    Live(Vec<(FilletSolverId, &'a mut dyn FilletSolverOps)>),
}

impl RailRailSolvers<'_> {
    /// The position of solver `id` (table index or live entry).
    fn index(&self, id: FilletSolverId, op: &'static str) -> Result<usize> {
        match self {
            Self::Indexed(solvers) => solver_index(solvers, id, op),
            Self::Live(solvers) => solvers
                .iter()
                .position(|(key, _)| *key == id)
                .ok_or_else(|| SolidError::invalid_input(op, "unresolved fillet solver")),
        }
    }

    fn at(&self, i: usize, op: &'static str) -> Result<&FilletSolver> {
        match self {
            Self::Indexed(solvers) => solver_at(solvers, i, op),
            Self::Live(solvers) => solvers
                .get(i)
                .map(|(_, ops)| ops.solver())
                .ok_or_else(|| SolidError::invalid_input(op, "unresolved fillet solver")),
        }
    }

    /// Whether solver `i` rolls a round of one chord length (a constant-distance solver that
    /// holds no chamfer's setbacks), whose radius is an unknown of its solves.
    fn holds_a_chord(&self, i: usize) -> Result<bool> {
        match self {
            Self::Indexed(_) => Ok(false),
            Self::Live(solvers) => match solvers.get(i) {
                Some((_, ops)) => Ok(ops.solver_type()? == FilletSolverType::ConstDist
                    && ops.solver().station_setbacks().is_none()),
                None => Ok(false),
            },
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn rail_rail_intersect(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        i: usize,
        uv_guess: Point2,
        rail_index1: usize,
        j: usize,
        rail_index2: usize,
        tsect1: &mut TsectPnt,
        tsect2: &mut TsectPnt,
        hold_end_radii: bool,
        op: &'static str,
    ) -> Result<bool> {
        match self {
            Self::Indexed(solvers) => rail_rail_intersect(
                k,
                target,
                solvers,
                i,
                uv_guess,
                rail_index1,
                j,
                rail_index2,
                tsect1,
                tsect2,
                hold_end_radii,
                op,
            ),
            Self::Live(solvers) => {
                let missing = || SolidError::invalid_input(op, "unresolved fillet solver pair");
                if i == j {
                    return Err(missing());
                }
                let (lo, hi) = if i < j { (i, j) } else { (j, i) };
                let (head, tail) = solvers.split_at_mut(hi);
                let a = &mut *head.get_mut(lo).ok_or_else(missing)?.1;
                let b = &mut *tail.first_mut().ok_or_else(missing)?.1;
                let (s1, s2) = if i < j { (a, b) } else { (b, a) };
                FilletSolver::rail_rail_intersect(
                    s1,
                    s2,
                    k,
                    Some(target),
                    uv_guess,
                    rail_index1,
                    rail_index2,
                    tsect1,
                    tsect2,
                    hold_end_radii,
                )
            }
        }
    }
}

/// The solvers `SmFilletEdge::CalcRailRailInterpolation` reaches: the caller's
/// indexed table, or a live session's retained solvers.
pub enum InterpolationSolvers<'a> {
    Indexed(&'a mut [FilletSolver]),
    Context(&'a mut dyn super::p5::FilletEdgeContext),
}

impl InterpolationSolvers<'_> {
    fn solver(&self, id: FilletSolverId, op: &'static str) -> Result<&FilletSolver> {
        match self {
            Self::Indexed(solvers) => solver_at(solvers, solver_index(solvers, id, op)?, op),
            Self::Context(context) => context.solver(id),
        }
    }

    fn cubic<R>(
        &mut self,
        id1: FilletSolverId,
        id2: FilletSolverId,
        op: &'static str,
        f: impl FnOnce(&mut dyn FilletSolverOps, &mut dyn FilletSolverOps) -> Result<R>,
    ) -> Result<R> {
        match self {
            Self::Indexed(solvers) => {
                let i = solver_index(solvers, id1, op)?;
                let j = solver_index(solvers, id2, op)?;
                with_solver_pair(solvers, i, j, op, |a, b| f(a, b))
            }
            Self::Context(context) => {
                let (a, b) = context.solver_pair_ops_mut(id1, id2)?;
                f(a, b)
            }
        }
    }
}

pub enum RailSolvers<'a> {
    Indexed(&'a mut [FilletSolver]),
    Live(FilletSolverId, &'a mut dyn FilletSolverOps),
    LiveSet(Vec<(FilletSolverId, &'a mut dyn FilletSolverOps)>),
}

impl RailSolvers<'_> {
    pub fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver> {
        match self {
            Self::Indexed(solvers) => {
                solver_at(solvers, solver_index(solvers, id, OP_RAIL_EU)?, OP_RAIL_EU)
            }
            Self::Live(key, solver) if *key == id => Ok(solver.solver()),
            Self::LiveSet(solvers) => solvers
                .iter()
                .find(|(key, _)| *key == id)
                .map(|(_, solver)| solver.solver())
                .ok_or_else(|| {
                    SolidError::invalid_input(OP_RAIL_EU, "unresolved adjacent fillet solver")
                }),
            Self::Live(..) => Err(SolidError::invalid_input(
                OP_RAIL_EU,
                "unresolved adjacent fillet solver",
            )),
        }
    }

    pub fn solver_mut(&mut self, id: FilletSolverId) -> Result<&mut FilletSolver> {
        Ok(self.solver_ops_mut(id)?.solver_mut())
    }

    pub fn solver_ops_mut(&mut self, id: FilletSolverId) -> Result<&mut (dyn FilletSolverOps + '_)> {
        match self {
            Self::Indexed(solvers) => {
                let index = solver_index(solvers, id, OP_RAIL_EU)?;
                let solver = solvers.get_mut(index).ok_or_else(|| {
                    SolidError::invalid_input(
                        OP_RAIL_EU,
                        "fillet solver id not in the solver table",
                    )
                })?;
                Ok(solver)
            }
            Self::Live(key, solver) if *key == id => Ok(&mut **solver),
            Self::LiveSet(solvers) => solvers
                .iter_mut()
                .find(|(key, _)| *key == id)
                .map(|(_, solver)| -> &mut dyn FilletSolverOps { &mut **solver })
                .ok_or_else(|| {
                    SolidError::invalid_input(OP_RAIL_EU, "unresolved adjacent fillet solver")
                }),
            Self::Live(..) => Err(SolidError::invalid_input(
                OP_RAIL_EU,
                "unresolved adjacent fillet solver",
            )),
        }
    }

    fn variable_radius_mut(
        &mut self,
        id: FilletSolverId,
    ) -> Result<Option<&mut crate::blend::fillet_standard_solver::p1::VariableRadiusFs>> {
        Ok(self.solver_ops_mut(id)?.variable_radius_mut())
    }

    fn geom_solver(fb: &FilletBrep, g: FilletGeomId) -> Result<FilletSolverId> {
        fb.geom(g)?.fillet_solver().ok_or_else(|| {
            SolidError::blend_solver(
                OP_RAIL_EU,
                SolverFailure::FilletGeomWithoutSolver { fillet_geom: g },
            )
        })
    }

    pub fn offset_surface<'a>(
        &'a self,
        fb: &'a FilletBrep,
        g: FilletGeomId,
        i: usize,
    ) -> Result<Option<&'a crate::surface::offset_surface::OffsetSurface>> {
        let geom = fb.geom(g)?;
        let own = geom
            .off_surfs
            .get(i)
            .ok_or_else(|| SolidError::invalid_input(OP_RAIL_EU, "rail index past 1"))?;
        if let Some(surface) = own {
            return Ok(Some(&surface.surface));
        }
        Ok(self
            .solver(Self::geom_solver(fb, g)?)?
            .surface(i)?
            .map(|slot| &slot.surface.surface))
    }
}

/// `SmFilletSolver::GetEdgeuse(i)`, dereferenced (`NULL` is
/// [`SolverFailure::SolverEdgeUseMissing`] at the caller's line: `SM_ERR_NULL_POINTER`).
#[track_caller]
pub fn solver_edgeuse(fs: &FilletSolver, i: usize, op: &'static str) -> Result<EdgeuseId> {
    match fs.edgeuse(i)? {
        Some(eu) => Ok(eu),
        None => Err(SolidError::blend_solver(
            op,
            SolverFailure::SolverEdgeUseMissing { index: i },
        )),
    }
}

/// `SmFilletSolver::GetSurface(i)`, dereferenced (`NULL` is a [`missing_set_up`] at the
/// caller's line).
#[track_caller]
fn solver_surface<'s>(
    fs: &'s FilletSolver,
    i: usize,
    op: &'static str,
) -> Result<&'s crate::surface::offset_surface::OffsetSurface> {
    match fs.surface(i)? {
        Some(slot) => Ok(&slot.surface.surface),
        None => Err(missing_set_up(op, FilletSetUp::SolverOffsetSurface)),
    }
}

/// Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): the face beyond
/// that rail `rail` of geometry `g`'s solver rolls on, where it rolls over a smooth far edge of
/// its face (its section's parameters there are on that face's surface), else `None`.
fn rolled_face_of(
    fb: &FilletBrep,
    solvers: &RailSolvers<'_>,
    g: FilletGeomId,
    rail: usize,
) -> Result<Option<FaceId>> {
    let solver = solvers.solver(RailSolvers::geom_solver(fb, g)?)?;
    Ok(solver.rolled_faces.get(rail).copied().flatten())
}

/// The point of a mate vertex at `uv`, the parameters of rail `rail`'s side of geometry `g`'s
/// section: on the surface of `face`, the mate's classification face, or of the face beyond
/// where the rail rolls over a smooth far edge ([`rolled_face_of`]). Where the rail rolled onto
/// a sharp edge, its section's parameters are on its support, the edge's pipe, not on the face
/// beyond (tangency-labs/solidcore#3683: evaluated on that face, a step's turned cylinder put
/// the mate on its wall by its seam): the point is the support's at `uv`, read past its domain
/// as the rail end's own point is.
///
/// # Errors
/// [`missing_set_up`] without the rail's offset surface; those of the evaluations.
#[allow(clippy::too_many_arguments)]
fn mate_point(
    fb: &FilletBrep,
    k: &Kernel,
    solvers: &RailSolvers<'_>,
    target: &Brep,
    g: FilletGeomId,
    rail: usize,
    face: FaceId,
    uv: Point2,
) -> Result<Point3> {
    let solver = solvers.solver(RailSolvers::geom_solver(fb, g)?)?;
    if solver.rolled_edges.get(rail).is_some_and(Option::is_some) {
        let base = solvers
            .offset_surface(fb, g, rail)?
            .ok_or_else(|| missing_set_up(OP_RAIL_EU, FilletSetUp::RailOffsetSurface))?
            .base_surface();
        return with_out_of_bounds_enabled_in_place(base, || base.evaluate_point(k, uv));
    }
    let face = rolled_face_of(fb, solvers, g, rail)?.unwrap_or(face);
    evaluate_mate(k, target, face, uv)
}

/// Whether geometry `g`'s rail on the far side from the side edge use `side_eu` (its mate's
/// side at a Join) rolled over a smooth far edge of its face, the whole length, and its rail on
/// `side_eu`'s face did not (`FilletSolver::rolled_faces`, not upstream). `false` where `g` has
/// no rail on `side_eu`'s face.
fn rolls_only_at_mate(
    fb: &FilletBrep,
    solvers: &RailSolvers<'_>,
    g: FilletGeomId,
    side_eu: EdgeuseId,
    target: &Brep,
) -> Result<bool> {
    let Some(rail) = ignore_status(
        fb.rail_index_of_side_eu_resolved(g, side_eu, target, &|id| solvers.solver(id)),
    )?
    else {
        return Ok(false);
    };
    let other = other_srf(rail, OP_RAIL_EU)?.index();
    Ok(rolled_face_of(fb, solvers, g, rail)?.is_none()
        && rolled_face_of(fb, solvers, g, other)?.is_some())
}

/// Whether either rail of geometry `g`'s solver rolled over a smooth far edge of its face, the
/// whole length (`FilletSolver::rolled_faces`, not upstream).
fn rolls_anywhere(fb: &FilletBrep, solvers: &RailSolvers<'_>, g: FilletGeomId) -> Result<bool> {
    let solver = solvers.solver(RailSolvers::geom_solver(fb, g)?)?;
    Ok(solver.rolled_faces.iter().any(Option::is_some))
}

/// Not upstream: the start of geometry `g`'s solve at vertex `v` taken from the ball of `other`,
/// the other blend at the same Join vertex, where `start` (`g`'s rail end there) is no ball of
/// `g`'s own offsets and `other`'s is one of both blends'. A rollover partway along `g`'s rail
/// replaces one of its offsets (`FilletGeomType::TangentRollover`) and keeps the rail end's
/// parameters, which name a point of the replaced offset, not of its new one; at a Join the
/// two blends share one section, so the other blend's ball centre, dropped on each of `g`'s
/// offsets' surfaces, gives parameters on both. `None` where `start` is a ball of `g`'s offsets
/// already (each offset's point at its parameters the same, within `tol`), where `other` has no
/// such ball at `v`, or where its centre is not on both of `g`'s offsets: nothing is changed.
///
/// # Errors
/// Those of the lookups, evaluations and drops.
#[allow(clippy::too_many_arguments)] // the vertex, the two geometries, their solvers and tolerances
fn seed_from_joined_ball(
    fb: &FilletBrep,
    k: &Kernel,
    solvers: &RailSolvers<'_>,
    v: VertexId,
    g: FilletGeomId,
    other: FilletGeomId,
    start: &TsectPnt,
    tol: f64,
) -> Result<Option<TsectPnt>> {
    let centre_of = |geom: FilletGeomId, tsect: &TsectPnt| -> Result<Option<Point3>> {
        let mut points = [Point3::default(); 2];
        for (j, slot) in points.iter_mut().enumerate() {
            let Some(offset) = solvers.offset_surface(fb, geom, j)? else {
                return Ok(None);
            };
            *slot = offset.evaluate_point(k, tsect.uv_pos(srf(j, OP_RAIL_EU)?))?;
        }
        let [a, b] = points;
        Ok((a.distance(b) <= tol).then(|| a + (b - a) * 0.5))
    };
    if centre_of(g, start)?.is_some() {
        return Ok(None);
    }
    let Some(vu) = fb.vu_at_rail_end(v, Some(other), None, None)? else {
        return Ok(None);
    };
    let Some(centre) = centre_of(other, fb.fillet_vertexuse(vu)?.tsect_pnt())? else {
        return Ok(None);
    };
    let mut seeded = start.clone();
    for j in 0..2 {
        let Some(offset) = solvers.offset_surface(fb, g, j)? else {
            return Ok(None);
        };
        let base = offset.base_surface();
        let domain = base.natural_uv_domain_with_nurb(k)?;
        let dropped =
            base.drop_point::<NoObject>(k, centre, &domain, &DropPointOptions::default())?;
        if !dropped.success
            || offset
                .evaluate_point(k, dropped.result_uv)?
                .distance(centre)
                > tol
        {
            return Ok(None);
        }
        *seeded.uv_pos_mut(srf(j, OP_RAIL_EU)?) = dropped.result_uv;
    }
    Ok(Some(seeded))
}

/// Not upstream: the side edge's parameter where the ball `seeded` (on geometry `g`'s offsets,
/// [`seed_from_joined_ball`]) touches rail `rail_index`'s face, where that contact lies on the
/// side edge of `side_eu` within `tol`. `None` where it lies off the edge.
///
/// # Errors
/// Those of the lookups, evaluations and the point solve.
#[allow(clippy::too_many_arguments)] // the geometry, its rail, the side edge and the ball
fn joined_ball_on_side_edge(
    fb: &FilletBrep,
    k: &Kernel,
    solvers: &RailSolvers<'_>,
    target: &Brep,
    g: FilletGeomId,
    rail_index: usize,
    side_eu: EdgeuseId,
    seeded: &TsectPnt,
    tol: f64,
) -> Result<Option<f64>> {
    let Some(offset) = solvers.offset_surface(fb, g, rail_index)? else {
        return Ok(None);
    };
    let contact = offset
        .base_surface()
        .evaluate_point(k, seeded.uv_pos(srf(rail_index, OP_RAIL_EU)?))?;
    let Some(side_edge) = eu1::edge(target, side_eu)? else {
        return Ok(None);
    };
    let Some(curve) = edge::curve(target, side_edge)? else {
        return Ok(None);
    };
    foot_within(k, curve, &edge::interval(target, side_edge)?, contact, tol)
}

/// Not upstream: the end at vertex `v` of rail `rail_index` of `g`, a piece of a rollover
/// partway along (`FilletGeomType::TangentRollover`: its offset on one side replaced), where
/// `v` is a Join's section end on side edge use `side_eu` and `joined` its two blends. The piece
/// ends on the blends' shared ball, which neither its rail end's parameters (on the replaced
/// offset) nor its rollover guesses (its first rail crossing, the rollover's, which can lie far
/// along it) start the search from. Where the other blend's ball at `v` is one of the piece's
/// offsets and its contact on the piece's rail lies on the side edge
/// ([`seed_from_joined_ball`], [`joined_ball_on_side_edge`]), both within the tolerance the
/// ordinary search accepts its end at (the solver's approximation tolerance and the side
/// edge's), `tsect` becomes that ball and the side edge's parameter there is returned. `None`
/// otherwise: `tsect` is left as it is and the search runs as before.
///
/// # Errors
/// Those of the lookups, evaluations, drops and the point solve.
#[allow(clippy::too_many_arguments)] // the vertex, the Join, the piece, its rail and its end
fn joined_rollover_end(
    fb: &FilletBrep,
    k: &Kernel,
    solvers: &RailSolvers<'_>,
    target: &Brep,
    v: VertexId,
    joined: (Option<FilletGeomId>, Option<FilletGeomId>),
    g: FilletGeomId,
    rail_index: usize,
    side_eu: EdgeuseId,
    tsect: &mut TsectPnt,
) -> Result<Option<f64>> {
    let (Some(a), Some(b)) = joined else {
        return Ok(None);
    };
    let other = if a == g { b } else { a };
    if other == g || fb.geom(g)?.fillet_geom_type() != super::p1::FilletGeomType::TangentRollover {
        return Ok(None);
    }
    // the tolerance the ordinary search accepts its rail end at
    // (`FilletSolver::rail_edgeuse_intersect`): the solver's and the side edge's
    let fs = solvers.solver(RailSolvers::geom_solver(fb, g)?)?;
    let Some(side_edge) = eu1::edge(target, side_eu)? else {
        return Ok(None);
    };
    let tol = joined_end_tolerance(fs.approx_tol_3d, edge::tolerance(target, side_edge)?);
    let Some(seeded) = seed_from_joined_ball(fb, k, solvers, v, g, other, tsect, tol)? else {
        return Ok(None);
    };
    let Some(t) =
        joined_ball_on_side_edge(fb, k, solvers, target, g, rail_index, side_eu, &seeded, tol)?
    else {
        return Ok(None);
    };
    *tsect = seeded;
    tsect.curve_parameter = t;
    if matches!(
        tsect.point_type,
        IntersectionPointType::Undefined | IntersectionPointType::Unknown
    ) {
        tsect.point_type = IntersectionPointType::Crossing;
    }
    Ok(Some(t))
}

/// Not upstream: whether geometry `g`'s rail on the far side from side edge use `side_eu` (its
/// mate's side at a Join) lies on the face of vertex `v`'s mate: its own face there, or the face
/// it rolled onto the whole length. `None` where `v` has no mate classified on a face or `g` has
/// no rail on `side_eu`'s face.
///
/// # Errors
/// Those of the lookups.
fn mate_on_own_face(
    fb: &FilletBrep,
    solvers: &RailSolvers<'_>,
    target: &Brep,
    v: VertexId,
    g: FilletGeomId,
    side_eu: EdgeuseId,
) -> Result<Option<bool>> {
    let Some(mate) = fb.fillet_vertex(v)?.mate(0) else {
        return Ok(None);
    };
    let Some(mate_face) = as_face(fb.fillet_vertex(mate)?.point_class_object(), OP_RAIL_EU)? else {
        return Ok(None);
    };
    let Some(rail) = ignore_status(
        fb.rail_index_of_side_eu_resolved(g, side_eu, target, &|id| solvers.solver(id)),
    )?
    else {
        return Ok(None);
    };
    let other = other_srf(rail, OP_RAIL_EU)?.index();
    let face = if let Some(rolled) = rolled_face_of(fb, solvers, g, other)? {
        Some(rolled)
    } else {
        let fs = solvers.solver(RailSolvers::geom_solver(fb, g)?)?;
        eu1::face(target, solver_edgeuse(fs, other, OP_RAIL_EU)?)?
    };
    Ok(Some(face == Some(mate_face)))
}

/// `pFilSolver1->RailRailIntersect(sUVGuess, lRailIndex1, pFilSolver2, lRailIndex2,
/// rbFound, rTsectPnt1, rTsectPnt2)` on solvers `solver_index1` and `solver_index2` of
/// the table: whether the rails meet; the two intersection points are in/out.
#[allow(clippy::too_many_arguments)]
fn rail_rail_intersect(
    k: &Kernel,
    target: &mut Brep,
    solvers: &mut [FilletSolver],
    solver_index1: usize,
    uv_guess: Point2,
    rail_index1: usize,
    solver_index2: usize,
    rail_index2: usize,
    tsect1: &mut TsectPnt,
    tsect2: &mut TsectPnt,
    hold_end_radii: bool,
    op: &'static str,
) -> Result<bool> {
    with_solver_pair(solvers, solver_index1, solver_index2, op, |s1, s2| {
        FilletSolver::rail_rail_intersect(
            s1,
            s2,
            k,
            Some(target),
            uv_guess,
            rail_index1,
            rail_index2,
            tsect1,
            tsect2,
            hold_end_radii,
        )
    })
}

/// `pFilSolver->PointOnPlaneSolve(crPlaneOrig, crPlaneNormal, crDomain1, crDomain2,
/// crUV1, crUV2, rbFound, rTsectPnt)` (a virtual: the base
/// `SmFilletSolver::PointOnPlaneSolve` of an indexed table's solver, the concrete
/// solver's of a live session): whether a fillet point was found on the plane, and the
/// point (in/out).
#[allow(clippy::too_many_arguments)]
pub fn point_on_plane_solve(
    k: &Kernel,
    fs: &mut dyn FilletSolverOps,
    target: Option<&mut Brep>,
    plane_orig: Point3,
    plane_normal: Vec3,
    domain1: &Extent2d,
    domain2: &Extent2d,
    uv1: Point2,
    uv2: Point2,
    tsect_pnt: &TsectPnt,
) -> Result<(bool, TsectPnt)> {
    let mut tsect = tsect_pnt.clone();
    let found = FilletSolverOps::point_on_plane_solve(
        fs,
        k,
        target,
        plane_orig,
        plane_normal,
        domain1,
        domain2,
        uv1,
        uv2,
        &mut tsect,
    )?;
    Ok((found, tsect))
}

/// The two contact points in the order of the shared section's vertices. The
/// continued plane is evaluated beyond the cliff rim, and a curved support keeps
/// the same extension that its solver used.
pub fn cliff_section_feet(
    k: &Kernel,
    fs: &FilletSolver,
    tsect: &TsectPnt,
    first: usize,
) -> Result<[Point3; 2]> {
    let foot = |side: SrfIndex| {
        let offset = solver_surface(fs, side.index(), OP_JOIN)?;
        let uv = tsect.uv_pos(side);
        if let SurfaceKind::Plane(plane) = offset.base_surface().kind() {
            return Ok(plane.evaluate_point(uv));
        }
        let support = offset.clone();
        support.set_offset_distance(0.0);
        support.evaluate_point(k, uv)
    };
    Ok([
        foot(srf(first, OP_JOIN)?)?,
        foot(other_srf(first, OP_JOIN)?)?,
    ])
}

/// `SmFilletGeom::RailEdgeuseIntersect(lRailIndex, pSideEU, dGuess, rbFound,
/// rTsectPnt, rdEdgeuseParameter)` (part 6) on geometry `g`'s solver in `solvers`: the
/// edge use parameter when the rail meets the side edge use; the intersection point
/// `tsect` is in/out. While it runs the solver holds `g` as its geometry for surfaces,
/// as upstream's `SetFilletGeomForSurfaces(this)`.
#[allow(clippy::too_many_arguments)]
fn rail_edgeuse_intersect(
    fb: &mut FilletBrep,
    k: &Kernel,
    g: FilletGeomId,
    solvers: &mut RailSolvers<'_>,
    target: &mut Brep,
    temp_radius_solver: Option<FilletSolverId>,
    rail_index: usize,
    side_eu: EdgeuseId,
    guess: f64,
    tsect: &mut TsectPnt,
) -> Result<Option<f64>> {
    use crate::blend::fillet_executive::p2::DirectTemporaryRadiusChange;

    let change = match temp_radius_solver {
        Some(si) => {
            let vrfs = solvers.variable_radius_mut(si)?;
            DirectTemporaryRadiusChange::new(vrfs, target, rail_index, side_eu)?
        }
        None => DirectTemporaryRadiusChange::default(),
    };
    let si = RailSolvers::geom_solver(fb, g)?;
    let result = {
        let fs = solvers.solver_ops_mut(si)?;
        fb.rail_edgeuse_intersect_with_geometry(k, g, fs, target, rail_index, side_eu, guess, tsect)
    };
    if let Some(si) = temp_radius_solver {
        if let Ok(vrfs) = solvers.variable_radius_mut(si) {
            change.revert(vrfs);
        }
    }
    result
}

/// The rail's point of `tsect`, the section where geometry `g`'s rail `rail_index` ends, on the
/// rail's base surface.
///
/// Not upstream (WR-630; the fork's tangency-labs/smlib@3f22e97): on the base surface
/// continued, as the solve found it (over the surface's extended domain). Clamped to the
/// surface's own domain, a rail meeting a side edge's line just past the edge's end (a cliff
/// overflow) was placed on the edge's end vertex instead.
///
/// # Errors
///
/// Without the rail's offset surface; those of the evaluation.
fn rail_surface_point(
    fb: &FilletBrep,
    k: &Kernel,
    solvers: &RailSolvers<'_>,
    g: FilletGeomId,
    rail_index: usize,
    tsect: &TsectPnt,
) -> Result<Point3> {
    let uv = tsect.uv_pos(srf(rail_index, OP_RAIL_EU)?);
    let base = solvers
        .offset_surface(fb, g, rail_index)?
        .ok_or_else(|| missing_set_up(OP_RAIL_EU, FilletSetUp::RailOffsetSurface))?
        .base_surface();
    with_out_of_bounds_enabled_in_place(base, || base.evaluate_point(k, uv))
}

/// Where the rolling ball in the normal section at the vertex touches one support.
/// The end topology also needs this point to size a continuation along a tangent seam.
pub fn corner_section_contact(
    k: &Kernel,
    ops: &mut dyn FilletSolverOps,
    target: &mut Brep,
    vertex: Option<VertexId>,
    rail_index: usize,
) -> Result<Option<Point3>> {
    let (Some(vertex), Some(edgeuse)) = (vertex, ops.solver().edgeuse(0)?) else {
        return Ok(None);
    };
    let Some(edge_id) = eu1::edge(target, edgeuse)? else {
        return Ok(None);
    };
    let edge_interval = edge::interval(target, edge_id)?;
    let t = if edge::start_vertex(target, edge_id)? == Some(vertex) {
        edge_interval.min()
    } else if edge::end_vertex(target, edge_id)? == Some(vertex) {
        edge_interval.max()
    } else {
        return Ok(None);
    };
    let Some(curve) = edge::curve(target, edge_id)?.cloned() else {
        return Ok(None);
    };
    let (Some(first), Some(second)) = (ops.solver().surface(0)?, ops.solver().surface(1)?) else {
        return Ok(None);
    };
    let domains = [
        first
            .surface
            .base_surface()
            .natural_uv_domain_with_nurb(k)?,
        second
            .surface
            .base_surface()
            .natural_uv_domain_with_nurb(k)?,
    ];
    let Some(section) = edge_section(ops, k, target, &curve, t, &domains)? else {
        return Ok(None);
    };
    let Some(rail) = ops.solver().surface(rail_index)? else {
        return Ok(None);
    };
    let srf = if rail_index == 0 {
        SrfIndex::First
    } else {
        SrfIndex::Second
    };
    let contact = rail
        .surface
        .base_surface()
        .evaluate_point(k, section.uv_pos(srf))?;
    Ok(Some(contact))
}

/// Where the round of `ops`'s edge touches `side_edge` at the corner `vertex`: the rail
/// `rail_index`'s contact of the ball's section in the plane through the edge's end at
/// `vertex`, normal to the edge there ([`edge_section`]), dropped onto the side edge within
/// `interval`. That section starts on the edge, so it is the ball of this round, not one the
/// faces hold elsewhere. `None` where `vertex` ends neither end of the solver's edge, or the
/// section is not found.
///
/// # Errors
///
/// Those of the topology queries, the section, the evaluation and the drop.
fn corner_section_on_side_edge(
    k: &Kernel,
    ops: &mut dyn FilletSolverOps,
    target: &mut Brep,
    vertex: Option<VertexId>,
    rail_index: usize,
    side_edge: EdgeId,
    interval: &Extent1d,
) -> Result<Option<f64>> {
    let Some(contact) = corner_section_contact(k, ops, target, vertex, rail_index)? else {
        return Ok(None);
    };
    let Some(side_curve) = edge::curve(target, side_edge)? else {
        return Ok(None);
    };
    let sols = side_curve.global_point_solve(
        k,
        interval,
        SolverOperation::Minimize,
        contact,
        ops.solver().approx_tol_3d,
        SolutionRequested::Single,
        &GlobalPointSolveOptions::<ObjectHandle>::default(),
    )?;
    if sols.len() != 1 {
        return Ok(None);
    }
    sols.get(0).map(|sol| sol.start.param(0)).transpose()
}

/// Not upstream (#17511): `CalcRailIntRail`'s guess where an edge is shorter than twice the
/// radius, in the common face's parameters: the rails' crossing to second order at the vertex
/// ([`rails_crossing`]). Each rail is its edge's osculating circle there (a line for a straight
/// edge), on the edge's own span of its curve (`ends`: the edge, its parameter at the vertex
/// and whether it leaves the vertex forwards), offset as far as the round's centre stands off
/// the side face, read from that face's offset surface and taken within the common face.
/// `closing` is the rail whose round's other face closes to a point at the vertex
/// ([`rails_crossing`]).
///
/// # Errors
/// A [`BlendFailure::Defect`] for a missing end, an edge curve without a second derivative
/// or a point that drops onto a face nowhere; [`BlendFailure::EdgeWithoutCurve`] for an edge
/// without its curve and [`BlendFailure::FilletSetUpInvalid`] for no common face; those of
/// the evaluations, drops and unitisations.
fn second_order_rail_guess(
    k: &Kernel,
    target: &Brep,
    face: Option<FaceId>,
    pairs: [(&FilletSolver, usize); 2],
    ends: [Option<(EdgeId, f64, bool)>; 2],
    closing: Option<usize>,
) -> Result<Point2> {
    const OP: &str = OP_RAIL_RAIL;
    let common = face_surface(target, face, OP)?;
    let rails = rails_at_vertex(k, target, common, pairs, ends, OP)?;
    foot_uv(k, common, rails_crossing(rails, closing), OP)
}

/// [`second_order_rail_guess`] round the outside of a corner ([`rails_crossing_behind`]).
///
/// # Errors
/// As [`second_order_rail_guess`].
fn behind_rail_guess(
    k: &Kernel,
    target: &Brep,
    face: Option<FaceId>,
    pairs: [(&FilletSolver, usize); 2],
    ends: [Option<(EdgeId, f64, bool)>; 2],
) -> Result<Option<Point2>> {
    const OP: &str = OP_RAIL_RAIL;
    let common = face_surface(target, face, OP)?;
    let rails = rails_at_vertex(k, target, common, pairs, ends, OP)?;
    rails_crossing_behind(rails)
        .map(|p| foot_uv(k, common, p, OP))
        .transpose()
}

/// The rails of two rounds on their common face (`common`, its surface) to second order at
/// the vertex they meet at ([`RailAtVertex`]): each on its edge's own span of its curve
/// (`ends`: the edge, its parameter at the vertex and whether it leaves the vertex forwards),
/// offset as far as the round's centre stands off the side face, read from that face's offset
/// surface (`pairs`: each round's solver and its rail on the common face) and taken within
/// the common face.
///
/// # Errors
/// As [`second_order_rail_guess`], at the operation `op`.
pub fn rails_at_vertex(
    k: &Kernel,
    target: &Brep,
    common: &Surface,
    pairs: [(&FilletSolver, usize); 2],
    ends: [Option<(EdgeId, f64, bool)>; 2],
    op: &'static str,
) -> Result<[RailAtVertex; 2]> {
    let uv_at = |srf: &Surface, p: Point3| foot_uv(k, srf, p, op);
    let mut rails = [RailAtVertex {
        point: Point3::new(0.0, 0.0, 0.0),
        leaving: Vec3::new(0.0, 0.0, 0.0),
        binormal: Vec3::new(0.0, 0.0, 0.0),
        curvature: 0.0,
        offset: 0.0,
        tolerance: 0.0,
    }; 2];
    for ((slot, (fs, index)), end) in rails.iter_mut().zip(pairs).zip(ends) {
        let (e, vertex_param, from_min) = end.ok_or_else(|| defect(op, NO_RAIL_END))?;
        let ivl = edge::interval(target, e)?;
        let curve =
            edge::curve(target, e)?.ok_or_else(|| edge_without_curve_status(op, e, SM_ERR))?;
        // the span the edge runs along from the vertex (the flag picks the span that starts
        // at the parameter; an edge's curve can run on past its end, into the next edge's)
        let pv = curve.evaluate(k, vertex_param, 2, from_min, true)?;
        let (Some(&at), Some(&d1), Some(&d2)) = (pv.first(), pv.get(1), pv.get(2)) else {
            return Err(defect(op, SHORT_EVALUATION));
        };
        // the way the edge leaves the vertex: towards its middle
        let unit = d1.unitize()?;
        let mid = curve.evaluate_point(k, ivl.mid())?;
        let leaving = if unit.dot(mid - at) < 0.0 {
            -unit
        } else {
            unit
        };
        // the round's centre lies on the side face's offset surface: its point over the
        // vertex is the vertex moved by the offset, taken within the common face
        let side = solver_surface(fs, usize::from(index == 0), op)?;
        let side_offset = side.evaluate_point(k, uv_at(side.base_surface(), at)?)? - at;
        let common_normal =
            common.evaluate_normal(k, uv_at(common, at)?, Side::Left, Side::Left)?;
        let in_face = side_offset - common_normal * side_offset.dot(common_normal);
        let binormal = in_face.unitize()?;
        // the edge's curvature towards the rail side (either direction of travel)
        let curvature = (d2 - unit * d2.dot(unit)).dot(binormal) / d1.dot(d1);
        *slot = RailAtVertex {
            point: at,
            leaving,
            binormal,
            curvature,
            offset: in_face.length(),
            tolerance: edge::tolerance(target, e)?,
        };
    }
    Ok(rails)
}

/// Methods of [`FilletBrep`] that need more than its own crate has.
pub trait FilletBrepInBlend3: Sized {
    fn calc_rail_int_rail(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_rail_int_rail_with_solver_ops(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_rail_int_rail_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut RailRailSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_rail_int_edgeuse(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_rail_int_edgeuse_with_solver_ops(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solver_id: FilletSolverId,
        solver: &mut dyn FilletSolverOps,
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_rail_int_edgeuse_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    #[allow(clippy::too_many_arguments)]
    #[allow(clippy::too_many_arguments)]
    fn end_face_run_on_rail_face(
        &self,
        k: &Kernel,
        target: &mut Brep,
        corners: CornerLookup<'_>,
        corner: FilletCornerId,
        solvers: &RailSolvers<'_>,
        g1: FilletGeomId,
        rail_index: usize,
    ) -> Result<Option<FaceId>>;
    fn calc_rail_int_edgeuse_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &mut Brep,
        near: Option<VertexId>,
        depth: usize,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_vert_on_cross_section(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_edge_param: Option<f64>,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_vert_on_cross_section_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_edge_param: Option<f64>,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_vert_on_cross_section_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_edge_param: Option<f64>,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_join_section(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_join_section_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_join_section_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_set_back_vert(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &Brep,
    ) -> Result<()>;
    fn calc_set_back_vert_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_set_back_vert_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &Brep,
    ) -> Result<()>;
    fn calc_rail_rail_interpolation(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        opt_corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()>;
    fn calc_rail_rail_interpolation_with_context(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        opt_corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &mut dyn super::p5::FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn calc_rail_rail_interpolation_with_solvers(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        opt_corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &mut InterpolationSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()>;
    fn update_edge_split_face(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
    ) -> Result<()>;
    fn update_edge_split_face_apart_from(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
        split: SplitHints<'_>,
    ) -> Result<()>;
}

impl FilletBrepInBlend3 for FilletBrep {
    /// `SmFilletVertex::CalcRailIntRail`: the vertex where the rails of its two fillet
    /// geometries meet in their common face (the vertex's classification face), from a
    /// guess between the points two fillet radii along each filleted edge; its mates get
    /// the matching points on their faces.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, solver, offset surface, edge use, curve or
    /// UV trim curve; `SM_ERR` without exactly two fillet geometries and when the rails
    /// do not meet (the vertex is then `SM_FV_SOLVER_NOT_CONVERGE`); those of the
    /// evaluations; those of [`CornerLookup::corner`] (`corners` resolves the vertex's corner) and those
    /// of `RailRailIntersect` (its `SmTemporaryRadiusChange`,
    /// `blend.fillet_executive_p2`).
    fn calc_rail_int_rail(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_rail_int_rail_with_solvers(
            k,
            v,
            corners,
            &mut RailRailSolvers::Indexed(solvers),
            target,
        )
    }

    /// [`Self::calc_rail_int_rail`] with the retained concrete solvers of the vertex's
    /// two fillet geometries, each with its actual identity (live executive sessions,
    /// whose solvers are not one indexed table).
    ///
    /// # Errors
    /// As [`Self::calc_rail_int_rail`]; a geometry whose solver is not one of `solvers`
    /// (or both geometries on one solver) is [`SolidError::InvalidInput`].
    fn calc_rail_int_rail_with_solver_ops(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_rail_int_rail_with_solvers(
            k,
            v,
            corners,
            &mut RailRailSolvers::Live(solvers),
            target,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_rail_int_rail_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut RailRailSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()> {
        const OP: &str = OP_RAIL_RAIL;
        // First, make sure we have a corner and exactly two FilletGeom's.
        let corner = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| no_corner(OP))?;
        let geoms = self.vertex_fillet_geoms(v)?;
        let [fillet_geom1, fillet_geom2] = *geoms.as_slice() else {
            return Err(invalid_set_up(OP, FilletSetUp::VertexGeoms));
        };

        let cp_vertex = corners.corner(corner)?.filleted_vertex();
        let s1 = solvers.index(self.geom_solver_id(fillet_geom1, OP)?, OP)?;
        let s2 = solvers.index(self.geom_solver_id(fillet_geom2, OP)?, OP)?;
        let fs1 = solvers.at(s1, OP)?;
        let fs2 = solvers.at(s2, OP)?;

        // Get the common face, and the indices of the rail curves.
        let face = as_face(self.fillet_vertex(v)?.point_class_object(), OP)?;
        let rail_index1 = fs1.find_index_of_rail_on_face(target, face)?;
        let rail_index2 = fs2.find_index_of_rail_on_face(target, face)?;

        // Figure a guess uv for the intersection of the rail curves in the face: twice
        // the fillet radius along each filleted edge from the common vertex.
        let mut uv = [Point3::new(0.0, 0.0, 0.0); 2];
        let mut ends: [Option<(EdgeId, f64, bool)>; 2] = [None, None];
        let mut leavings: [Option<Vec3>; 2] = [None, None];
        let mut past_end = false;
        let pairs = [(fs1, rail_index1), (fs2, rail_index2)];
        for (((slot, end), leaving), (fs, index)) in uv
            .iter_mut()
            .zip(ends.iter_mut())
            .zip(leavings.iter_mut())
            .zip(pairs)
        {
            let offset_distance = solver_surface(fs, index, OP)?.offset_distance().abs();
            let eu = solver_edgeuse(fs, index, OP)?;
            let e = eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP, eu))?;
            let ivl = edge::interval(target, e)?;
            let curve = edge::curve(target, e)?.ok_or_else(|| edge_without_curve(OP, e))?;
            let owner_zone_tol_3d = Some(edge::tolerance(target, e)?);

            let at_vertex = rail_end_at_vertex(target, eu, e, &ivl, cp_vertex, OP)?;
            let (_, vertex_param, from_min) = at_vertex;
            let offset_param = if from_min {
                arc_length_param(
                    k,
                    curve,
                    ivl.min(),
                    2.0 * offset_distance,
                    owner_zone_tol_3d,
                    OP,
                )?
            } else {
                arc_length_param(
                    k,
                    curve,
                    ivl.max(),
                    -2.0 * offset_distance,
                    owner_zone_tol_3d,
                    OP,
                )?
            };
            // Not upstream (#17511): whether twice the radius runs past the edge's far end
            past_end |= offset_param < ivl.min() || offset_param > ivl.max();
            *end = Some(at_vertex);
            *leaving = leaving_direction(k, curve, vertex_param, from_min)?;
            let fetch = get_or_create_uv_trim_curve(k, target, eu, false, false, true)?;
            fetch.status?;
            let trim_curve = eu1::uv_trim_curve(target, eu)?
                .0
                .filter(|c| is_b_spline_kind(c))
                .ok_or_else(|| missing_set_up(OP, FilletSetUp::UvTrimCurve))?;
            *slot = trim_curve.evaluate_point(k, offset_param)?;
        }

        // Their midpoint is the guess. Not upstream (#17511): where an edge is shorter than
        // twice the radius, that point lies past the edge's end and so does not exist on it
        // (a round of 8 on a quarter circle of radius 10: the midpoint lay by the arc's far
        // end and the solve found the rails' other crossing, a ball past the arc's end);
        // there the guess is where the rails cross to second order at the vertex
        // ([`rails_crossing`]). Likewise where the two edges meet nearly tangentially (within
        // ~5 degrees of straight): the two 2*offset steps nearly cancel, leaving curvature
        // asymmetry to bias the midpoint onto the spurious second branch of a line-circle
        // rail crossing rather than the true corner branch.
        let near_tangent = matches!(leavings, [Some(a), Some(b)] if a.dot(b) <= -0.996);
        let closing = {
            let the_corner = corners.corner(corner)?;
            let side = match (
                the_corner.all_eus.as_deref(),
                the_corner.solver_eus.as_deref(),
            ) {
                (Some(all @ [_, _, _]), Some(blended)) => {
                    all.iter().find(|eu| !blended.contains(eu)).copied()
                }
                _ => None,
            };
            match side {
                Some(side) => closing_rail(
                    k,
                    target,
                    side,
                    cp_vertex,
                    leavings,
                    the_corner.tangency_tol_radians,
                )?,
                None => None,
            }
        };
        let mid_guess = || {
            let [uv0, uv1] = uv;
            let mid_uv = (uv0 + uv1) * 0.5;
            Point2::new(mid_uv.x, mid_uv.y)
        };
        let uv_guess = if past_end {
            second_order_rail_guess(
                k,
                target,
                face,
                [(fs1, rail_index1), (fs2, rail_index2)],
                ends,
                closing,
            )?
        } else if near_tangent {
            ignore_status(second_order_rail_guess(
                k,
                target,
                face,
                [(fs1, rail_index1), (fs2, rail_index2)],
                ends,
                closing,
            ))?
            .unwrap_or_else(mid_guess)
        } else {
            mid_guess()
        };
        // Not upstream (solidcore#3453): elsewhere the midpoint stays the guess, but where
        // the rails cross twice it can lie past halfway to their other crossing. A round
        // whose side face meets the common face at a shallow kink stands off its edge by
        // far less than its radius, so the midpoint (about a radius off each edge) is no
        // nearer the corner than the other crossing: a round of 3 on a straight edge and on
        // one 12.7 degrees off a circle's tangent found the crossing 4.9 mm on, where the
        // ball touches the circle past the arc's end. The rails' crossing to second order is
        // solved from as well, and taken only where it is another crossing nearer the corner's
        // vertex: the second-order guess can also reach a neighbouring corner's crossing (a notch
        // narrower than its chamfers), which lies farther off, and there the midpoint's crossing
        // stays the corner. Where the midpoint's solve finds none the vertex fails as before.
        let second_guess = if past_end || near_tangent {
            None
        } else {
            ignore_status(second_order_rail_guess(
                k,
                target,
                face,
                [(fs1, rail_index1), (fs2, rail_index2)],
                ends,
                closing,
            ))?
        };
        // the crossing round the outside of a corner, for two rounds of one chord length
        let behind_guess = if solvers.holds_a_chord(s1)? && solvers.holds_a_chord(s2)? {
            ignore_status(behind_rail_guess(
                k,
                target,
                face,
                [(fs1, rail_index1), (fs2, rail_index2)],
                ends,
            ))?
            .flatten()
        } else {
            None
        };
        // two crossings within the filleted edges' tolerance are one
        let mut same_tol = 0.0_f64;
        for (e, _, _) in ends.iter().flatten() {
            same_tol = same_tol.max(edge::tolerance(target, *e)?);
        }

        // Get the TsectPnts and call the solver.
        let (vu1, mut tsect1) = self.rail_end_tsect(v, Some(fillet_geom1), None, OP)?;
        let (vu2, mut tsect2) = self.rail_end_tsect(v, Some(fillet_geom2), None, OP)?;
        let (start1, start2) = (tsect1.clone(), tsect2.clone());
        // WR-300 (the fork's tangency-labs/smlib@465b62b): the radii are held at their
        // end values only at a corner calculated as constant radius, as the rail/side-edge
        // search holds them; upstream holds them anywhere, so the rails met at a ball that
        // is not the law's.
        let hold_end_radii = corners.corner(corner)?.is_calc_as_const_rad();
        let found = solvers.rail_rail_intersect(
            k,
            target,
            s1,
            uv_guess,
            rail_index1,
            s2,
            rail_index2,
            &mut tsect1,
            &mut tsect2,
            hold_end_radii,
            OP,
        );
        // Not upstream: a round of one chord length solves for its radius too, and its equations
        // hold as well for the ball on the far side of both surfaces, of the radius reversed.
        // Round the outside of a corner the rails cross behind the vertex, and the midpoint lies
        // ahead of it, on that ball's side: the solve ran against the radius' bound of 0 and
        // found no crossing. There it is solved again from the crossing itself.
        let found = match (behind_guess, &found) {
            (Some(guess), Ok(false)) => {
                (tsect1, tsect2) = (start1.clone(), start2.clone());
                solvers.rail_rail_intersect(
                    k,
                    target,
                    s1,
                    guess,
                    rail_index1,
                    s2,
                    rail_index2,
                    &mut tsect1,
                    &mut tsect2,
                    hold_end_radii,
                    OP,
                )
            }
            _ => found,
        };
        // the second-order guess's crossing, where it is another one nearer the corner's vertex
        let found = match (second_guess, &found) {
            (Some(guess), Ok(true)) => {
                let (mut second1, mut second2) = (start1, start2);
                let second = ignore_status(solvers.rail_rail_intersect(
                    k,
                    target,
                    s1,
                    guess,
                    rail_index1,
                    s2,
                    rail_index2,
                    &mut second1,
                    &mut second2,
                    hold_end_radii,
                    OP,
                ))?;
                let parted = if second == Some(true) {
                    let common = face_surface(target, face, OP)?;
                    let at = |t: &TsectPnt| -> Result<Point3> {
                        common.evaluate_point(k, t.uv_pos(srf(rail_index1, OP)?))
                    };
                    let (one, two) = (at(&tsect1)?, at(&second1)?);
                    match cp_vertex {
                        Some(cv) => {
                            let corner_pnt = vertex::point(target, cv)?;
                            two.distance(one) > same_tol
                                && two.distance(corner_pnt) < one.distance(corner_pnt)
                        }
                        None => false,
                    }
                } else {
                    false
                };
                if parted {
                    (tsect1, tsect2) = (second1, second2);
                    Ok(true)
                } else {
                    found
                }
            }
            _ => found,
        };
        // the vertex uses' points are written in place, also on a failure
        self.fillet_vertexuse_mut(vu1)?.set_tsect_pnt(&tsect1);
        self.fillet_vertexuse_mut(vu2)?.set_tsect_pnt(&tsect2);
        let found = found?;
        if !found {
            self.fillet_vertex_mut(v)?
                .set_status(FilStatus::SolverNotConverge);
            return Err(match face {
                Some(face) => Failure::new(OP, BlendFailure::RailCrossingNotConverged { face })
                    .at(EntityRef::Face(face))
                    .into_error(),
                // no common face: a stop of the solve all the same, keeping `SM_ERR`
                None => invalid_set_up(OP, FilletSetUp::PointClassFace),
            });
        }

        // Save the SolutionPoints
        let uv_pt = tsect1.uv_pos(srf(rail_index1, OP)?);
        let pnt = face_surface(target, face, OP)?.evaluate_point(k, uv_pt)?;
        self.set_processed(v, uv_pt, pnt)?;

        // Calculate Mate if needed
        for j in 0..2 {
            let Some(mate) = self.fillet_vertex(v)?.mate(j) else {
                continue;
            };
            let f = as_face(self.fillet_vertex(mate)?.point_class_object(), OP)?;
            let vu = self.vu_at_rail_end(mate, Some(fillet_geom1), None, None)?;
            let uv_pt = if vu.is_some() {
                tsect1.uv_pos(other_srf(rail_index1, OP)?)
            } else {
                tsect2.uv_pos(other_srf(rail_index2, OP)?)
            };
            let pt = face_surface(target, f, OP)?.evaluate_point(k, uv_pt)?;
            self.set_processed(mate, uv_pt, pt)?;
        }
        Ok(())
    }

    /// `SmFilletVertex::CalcRailIntEdgeuse(pOptFG)`: the vertex where the rail of its
    /// first (and second) fillet geometry crosses the side edge use its classification
    /// maps to, sought from a sequence of guesses along the side edge (a second round
    /// with a doubled extension factor), projected onto the side edge's curve; its mates
    /// get the matching points. With `opt_fg`, only that geometry is processed.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, side edge use, curve, mate face or solver;
    /// `SM_ERR` without a fillet geometry and, for a blending corner, when no
    /// intersection is found; those of the evaluations and solves;
    /// those of [`CornerLookup::corner`] (`corners` resolves the vertex's corner);
    /// [`SolidError::Unported`] for the temporary radius change of a solver
    /// (`blend.fillet_executive_p2`) and those of `SmFilletSolver::RailEdgeuseIntersect`.
    fn calc_rail_int_edgeuse(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_rail_int_edgeuse_with_solvers(
            k,
            v,
            opt_fg,
            corners,
            &mut RailSolvers::Indexed(solvers),
            target,
            None,
            0,
        )
    }

    /// Calculate a rail/side-edge vertex using the retained concrete solver's
    /// virtual operations and actual identity. Geometry-owned offset surfaces are
    /// used before the solver.
    ///
    /// # Errors
    /// As [`Self::calc_rail_int_edgeuse`]; resolving an adjacent solver with another
    /// id returns [`SolidError::InvalidInput`] rather than fabricating its state.
    fn calc_rail_int_edgeuse_with_solver_ops(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solver_id: FilletSolverId,
        solver: &mut dyn FilletSolverOps,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_rail_int_edgeuse_with_solvers(
            k,
            v,
            opt_fg,
            corners,
            &mut RailSolvers::Live(solver_id, solver),
            target,
            None,
            0,
        )
    }

    /// Calculate a rail/side-edge vertex using the retained concrete solvers of all
    /// its fillet geometries (an Nx2 corner's side vertex lies on two), each with its
    /// actual identity.
    ///
    /// # Errors
    /// As [`Self::calc_rail_int_edgeuse`]; a geometry whose solver is not one of
    /// `solvers` is [`SolidError::InvalidInput`].
    fn calc_rail_int_edgeuse_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_rail_int_edgeuse_with_solvers(
            k,
            v,
            opt_fg,
            corners,
            &mut RailSolvers::LiveSet(solvers),
            target,
            None,
            0,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    /// `near` (the fork's `cpNear`, 63c7962): the side edge's end the search starts from,
    /// `None` for the corner's vertex, else where the side edge continues a missed one;
    /// `depth` counts those continuations (at most
    /// [`crate::blend::blend_corner::end::SIDE_EDGE_CHAIN_STEPS`], then `SM_ERR`; the fork
    /// has no bound).
    #[allow(clippy::too_many_arguments)]
    /// Not upstream (#23834): the face the rail at `rail_index` lies on (its original face),
    /// where the corner is a convex round's End on its end face: only there does the rail end
    /// on the end face's tangent continuation past its side edge
    /// ([`side_edgeuse_across_end_face_run_on`]). A convex round takes material off up to the
    /// body's surface, the end face and its continuation; a concave round adds material up to
    /// its end face's plane, which a face beyond does not bound. A chamfer keeps its End as
    /// before, and so does a sheet's edge (no material to call it convex). `None` there, and
    /// where a lookup fails: the run-on is then not taken, the path before #23834.
    ///
    /// # Errors
    /// Only an unported or cancelled step's.
    ///
    /// [`side_edgeuse_across_end_face_run_on`]:
    ///     crate::blend::blend_corner::end::side_edgeuse_across_end_face_run_on
    #[allow(clippy::too_many_arguments)]
    fn end_face_run_on_rail_face(
        &self,
        k: &Kernel,
        target: &mut Brep,
        corners: CornerLookup<'_>,
        corner: FilletCornerId,
        solvers: &RailSolvers<'_>,
        g1: FilletGeomId,
        rail_index: usize,
    ) -> Result<Option<FaceId>> {
        let mut find = || -> Result<Option<FaceId>> {
            let the_corner = corners.corner(corner)?;
            if !the_corner
                .blend
                .is_some_and(crate::blend::blend_corner::BlendCorner::is_end_on_end_face)
            {
                return Ok(None);
            }
            let geom = self.geom(g1)?;
            match geom.fillet_solver() {
                Some(id) if solvers.solver(id)?.chamfer.is_none() => {}
                _ => return Ok(None),
            }
            let Some(eu) = the_corner
                .solver_eus
                .as_deref()
                .and_then(|eus| eus.first().copied())
            else {
                return Ok(None);
            };
            let Some(e) = eu1::edge(target, eu)? else {
                return Ok(None);
            };
            if !edge::is_manifold(target, e)?
                || crate::blend::fillet_solver::p5::is_concave_edge(k, target, e)?
            {
                return Ok(None);
            }
            match geom.rail(rail_index) {
                Some(rail) => Ok(self.fillet_edge(rail)?.original_face()),
                None => Ok(None),
            }
        };
        match find() {
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(None),
            Ok(face) => Ok(face),
        }
    }

    fn calc_rail_int_edgeuse_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_fg: Option<FilletGeomId>,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &mut Brep,
        near: Option<VertexId>,
        depth: usize,
    ) -> Result<()> {
        const OP: &str = OP_RAIL_EU;
        let corner = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| no_corner(OP))?;

        // get original Brep vertex (or the side edge's near end)
        let cp_vertex = match near {
            Some(near) => Some(near),
            None => corners.corner(corner)?.filleted_vertex(),
        };

        // get this filletVertex->filletEdgeuse[type == SM_FE_RAIL]->FilletGeom(s)
        let geoms = self.vertex_fillet_geoms(v)?;

        // check state - at least 1 railEdge must be connected to this vertex
        let total_geoms = geoms.len();
        let first = *geoms
            .first()
            .ok_or_else(|| invalid_set_up(OP, FilletSetUp::VertexGeoms))?;
        let mut fillet_geom1 = Some(first);
        let mut fillet_geom2 = if total_geoms == 2 {
            geoms.get(1).copied()
        } else {
            None
        };

        // get original Brep Edgeuse connected to this FilletVertex
        let side_eu1 = as_edgeuse(self.fillet_vertex(v)?.point_class_object(), OP)?;

        // get vertexuse that is connected to a pFilletGeom1->filletRailEdge
        let vu1 = self.vu_at_rail_end(v, Some(first), None, None)?;

        // Set dGuessEdgeParameters to run from one edgeEnd to the other
        let side_eu1 =
            side_eu1.ok_or_else(|| missing_set_up(OP, FilletSetUp::PointClassEdgeUse))?;
        let side_edge =
            eu1::edge(target, side_eu1)?.ok_or_else(|| edge_use_without_edge(OP, side_eu1))?;
        let ivl = edge::interval(target, side_edge)?;

        // side edgeuse was carefully selected based on its orientation
        let is_closed = edge::is_closed(target, side_edge)?;
        let from_start = if is_closed {
            eu1::orientation(target, side_eu1)? == OrientType::Same
        } else {
            edge::start_vertex(target, side_edge)? == cp_vertex
        };

        // Make the first guess a fraction of the length based on radius.
        let mut guess_param = if from_start {
            ivl.evaluate(0.01)
        } else {
            ivl.evaluate(0.99)
        };
        let side_edge_length = edge::curve(target, side_edge)?
            .ok_or_else(|| edge_without_curve(OP, side_edge))?
            .approximate_length(k, &ivl, 5, false)?
            .0;
        if let Some(off_srf) = solvers.offset_surface(self, first, 0)? {
            let rad = off_srf.offset_distance().abs();
            if side_edge_length > rad / 2.0 {
                let mut frac = rad / side_edge_length;
                if !from_start {
                    frac = 1.0 - frac;
                }
                guess_param = ivl.evaluate(frac);
            }
        }

        let fracs: [f64; 8] = if from_start {
            [0.05, 0.1, 0.23, 0.5, 0.77, 0.9, 0.95, 0.99]
        } else {
            [0.95, 0.9, 0.77, 0.5, 0.23, 0.1, 0.05, 0.01]
        };
        let mut guess_edge_parameters = [guess_param; 9];
        for (slot, f) in guess_edge_parameters.iter_mut().skip(1).zip(fracs) {
            *slot = ivl.evaluate(f);
        }

        // Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): at a Join
        // whose mate lies on the face the second blend's rail rolled onto, the whole length
        // (`join::rolled_sides`), while the first blend rolled nowhere, the second blend's
        // section at the corner is the ball there: the first blend's, on its own face's offset,
        // touches that face's continuation past the rolled-over edge, where its rail rolls over
        // only later, in its own rollover. The rolled blend's end then places the vertex and its
        // mate, solved on the side edge's other use (its own face's), and the first blend's end
        // is solved as the second blend's always is. Both corners' sections then end the rails
        // on the vertices they are trimmed to; the first blend's rollover solves the vertex
        // again, from its piece rolled over, at the same ball. The guesses on the side edge stay
        // those set up above from the side edge use the corner chose (`from_start` from its
        // orientation on a closed edge) and the first blend's radius: they are parameters of
        // the edge's curve, shared by both edge uses, and upstream's second blend below already
        // searches its edge use with them.
        let (mut side_eu1, mut vu1) = (side_eu1, vu1);
        if let (None, Some(g1), Some(g2)) = (opt_fg, fillet_geom1, fillet_geom2) {
            if g1 != g2 {
                let side_eu2 = eu1::radial(target, side_eu1)?;
                if let Some(side_eu2) = side_eu2 {
                    if rolls_only_at_mate(self, solvers, g2, side_eu2, target)?
                        && !rolls_anywhere(self, solvers, g1)?
                    {
                        fillet_geom1 = Some(g2);
                        fillet_geom2 = Some(g1);
                        side_eu1 = side_eu2;
                        vu1 = self.vu_at_rail_end(v, Some(g2), None, None)?;
                    }
                }
            }
        }

        // Not upstream: at a Join of blends neither of which rolled over a smooth edge the whole
        // length, whose mate lies on one blend's own face and not on the other's (a side where
        // the other blend's face comes to a point at the vertex, `cusp_sides`), the blend on the
        // mate's face places the vertex and its mate: the other's section at the vertex, on its
        // own face's offset, names no point of the mate's face (`mate_on_own_face`)
        if let (None, Some(g1), Some(g2)) = (opt_fg, fillet_geom1, fillet_geom2) {
            // a blend rolled over the whole length is placed by the rule above
            if g1 != g2
                && !rolls_anywhere(self, solvers, g1)?
                && !rolls_anywhere(self, solvers, g2)?
            {
                if let Some(side_eu2) = eu1::radial(target, side_eu1)? {
                    if mate_on_own_face(self, solvers, target, v, g1, side_eu1)? == Some(false)
                        && mate_on_own_face(self, solvers, target, v, g2, side_eu2)? == Some(true)
                    {
                        fillet_geom1 = Some(g2);
                        fillet_geom2 = Some(g1);
                        side_eu1 = side_eu2;
                        vu1 = self.vu_at_rail_end(v, Some(g2), None, None)?;
                    }
                }
            }
        }

        // the Join's two blends, before one side may be dropped below
        let joined = (fillet_geom1, fillet_geom2);

        // Sometimes, we may just need to do one side
        if let Some(fg) = opt_fg {
            if Some(fg) == fillet_geom1 {
                fillet_geom2 = None;
            } else if Some(fg) == fillet_geom2 {
                fillet_geom1 = None;
            }
        }

        // Not upstream (#29741): where the first geometry's rail met the side edge, as a
        // parameter of that edge's curve (shared by both its uses)
        let mut first_end: Option<(EdgeId, f64)> = None;

        // For FilletGeom1: find the rail/sideEdge intersection, place it on the
        // sideEdge curve, save it and update any mates
        if let Some(g1) = fillet_geom1 {
            // its status is ignored upstream (lRailIndex stays 0); fork 9b7cd48 passes
            // this on (SER)
            let rail_index = self
                .rail_index_of_side_eu_resolved(g1, side_eu1, target, &|id| solvers.solver(id))?;
            // Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): a rail rolled over a smooth far
            // edge of its solver's face, the whole length, lies on the face beyond, which the
            // side edge at the corner does not bound. The rail ends on the next side edge, across
            // the vertex where the rolled-over edge meets this one; it is solved there, on that
            // edge's use on the rail's face (the side edge's UV curve must be on the rail's
            // surface), as a rail continues across a seam's vertex.
            let rolled = {
                let si = RailSolvers::geom_solver(self, g1)?;
                let solver = solvers.solver(si)?;
                solver
                    .rolled_faces
                    .get(rail_index)
                    .copied()
                    .flatten()
                    .map(|face| (face, solver.tangency_tolerance))
            };
            if let Some((rolled, tol_rad)) = rolled {
                let on_rolled = eu1::face(target, side_eu1)? == Some(rolled)
                    || match eu1::radial(target, side_eu1)? {
                        Some(r) => eu1::face(target, r)? == Some(rolled),
                        None => false,
                    };
                let far = if edge::start_vertex(target, side_edge)? == cp_vertex {
                    edge::end_vertex(target, side_edge)?
                } else if edge::end_vertex(target, side_edge)? == cp_vertex {
                    edge::start_vertex(target, side_edge)?
                } else {
                    None
                };
                if let (false, Some(far)) = (on_rolled, far) {
                    let beyond = crate::blend::blend_corner::end::side_edgeuse_across_rolled_edge(
                        k,
                        target,
                        side_eu1,
                        far,
                        Some(rolled),
                        tol_rad,
                    )?;
                    let on_face = match beyond {
                        Some(b) => eu1::radial(target, b)?,
                        None => None,
                    };
                    if let Some(next) = on_face {
                        if depth >= crate::blend::blend_corner::end::SIDE_EDGE_CHAIN_STEPS {
                            return Err(SolidError::blend(
                                OP,
                                BlendFailure::SideEdgeChainPastBound {
                                    steps: crate::blend::blend_corner::end::SIDE_EDGE_CHAIN_STEPS,
                                },
                            ));
                        }
                        self.fillet_vertex_mut(v)?.set_point_class(
                            crate::intersect::point_class::PointClassType::Edgeuse,
                            Some(EntityRef::Edgeuse(next)),
                        );
                        return self.calc_rail_int_edgeuse_with_solvers(
                            k,
                            v,
                            opt_fg,
                            corners,
                            solvers,
                            target,
                            Some(far),
                            depth + 1,
                        );
                    }
                }
            }

            let vu1 = vu1.ok_or_else(|| missing_set_up(OP, FilletSetUp::RailEndVertexUse))?;
            let mut tsect1 = self.fillet_vertexuse(vu1)?.tsect_pnt().clone();
            // Not upstream (#13538): the rail's end continues the round from its section at
            // the corner, so the search starts where that section touches the side edge, not
            // at a fraction of the edge's length. Where the faces meet the rail end's solve
            // twice (two cylinders crossing: the round at each of their crossings), the first
            // guess decides which ball the solve finds. The section is the one at the corner's
            // vertex also where the rail's end is looked for on a side edge past it (a rail
            // rolled over a smooth far edge of its face, or one running on across a seam's
            // vertex), where the side edge's near end `cp_vertex` ends no end of the solver's
            // edge. On a side edge chain (the side edge's near end is not the corner's vertex)
            // its guess goes in front of the default ones, which all stay: the radius-based
            // guess, which looked for the end there before, is still tried next. At the corner's
            // own side edge it takes the radius-based guess's place.
            let si = RailSolvers::geom_solver(self, g1)?;
            let section_vertex = corners.corner(corner)?.filleted_vertex();
            let corner_guess = corner_section_on_side_edge(
                k,
                solvers.solver_ops_mut(si)?,
                target,
                section_vertex,
                rail_index,
                side_edge,
                &ivl,
            )?;
            let at_corner = section_vertex == cp_vertex;
            let mut found = false;
            let mut edgeuse_parameter = 0.0;
            if let Some(t) = joined_rollover_end(
                self,
                k,
                solvers,
                target,
                v,
                joined,
                g1,
                rail_index,
                side_eu1,
                &mut tsect1,
            )? {
                found = true;
                edgeuse_parameter = t;
            }
            for guess in rail_end_guesses(corner_guess, at_corner, &guess_edge_parameters) {
                if found {
                    break;
                }
                // Temporarily change this to a constant-radius function.
                let temp_si = if corners.corner(corner)?.is_calc_as_const_rad() {
                    let si = RailSolvers::geom_solver(self, g1)?;
                    let _ = solvers.solver(si)?;
                    Some(si)
                } else {
                    None
                };

                // rTsectPnt1 is the vertex use's own point: written in place also on a
                // failure
                let r = rail_edgeuse_intersect(
                    self,
                    k,
                    g1,
                    solvers,
                    target,
                    temp_si,
                    rail_index,
                    side_eu1,
                    guess,
                    &mut tsect1,
                );
                if r.is_err() {
                    self.fillet_vertexuse_mut(vu1)?.set_tsect_pnt(&tsect1);
                }
                if let Some(p) = r? {
                    found = true;
                    edgeuse_parameter = p;
                    break;
                }
            }

            // Try once more with a bigger extension. [B465]
            if !found {
                let si = RailSolvers::geom_solver(self, g1)?;
                let fs = solvers.solver_mut(si)?;
                let ext_factor = fs.extension_factor();
                fs.set_extension_factor(2.0 * ext_factor);

                // WR-300 (#1023): upstream's retry holds the radius at a corner not
                // calculated as constant radius too; this holds it only as the first
                // search did.
                let retry_si = if corners.corner(corner)?.is_calc_as_const_rad() {
                    Some(si)
                } else {
                    None
                };
                for guess in rail_end_guesses(corner_guess, at_corner, &guess_edge_parameters) {
                    let _ = solvers.solver(si)?;
                    let r = rail_edgeuse_intersect(
                        self,
                        k,
                        g1,
                        solvers,
                        target,
                        retry_si,
                        rail_index,
                        side_eu1,
                        guess,
                        &mut tsect1,
                    );
                    if r.is_err() {
                        self.fillet_vertexuse_mut(vu1)?.set_tsect_pnt(&tsect1);
                    }
                    if let Some(p) = r? {
                        found = true;
                        edgeuse_parameter = p;
                        break;
                    }
                }
            }
            self.fillet_vertexuse_mut(vu1)?.set_tsect_pnt(&tsect1);

            // Not upstream (#10876): in the Roll-over's second pass (its corner at V), a
            // rail's end found on a straight side edge's line continued past its far end (the
            // end away from the corner's vertex) is not on the side edge: it is looked for
            // across the cliff's tangent seam there (below). One found behind the corner's
            // vertex stays as any pass takes it.
            // Not upstream (#23834): nor is one found there where the end face runs on
            // tangentially past that far end into a face H (a rib's side into the fillet at its
            // foot): it is looked for on the edge between the rail's face and H (below). A
            // side edge with no line to continue on holds the solve at that far end, which it
            // takes within its tolerance: a rail that misses the end by more than the corner's
            // runs past it there too.
            if found && !is_closed {
                let slack = EFF_ZERO * (1.0 + ivl.length());
                let far_is_max = edge::start_vertex(target, side_edge)? == cp_vertex;
                let (past_far, at_far) = if far_is_max {
                    (
                        edgeuse_parameter > ivl.max() + slack,
                        edgeuse_parameter >= ivl.max() - slack,
                    )
                } else {
                    (
                        edgeuse_parameter < ivl.min() - slack,
                        edgeuse_parameter <= ivl.min() + slack,
                    )
                };
                let misses_far = !past_far && at_far && {
                    let on_rail = rail_surface_point(self, k, solvers, g1, rail_index, &tsect1)?;
                    let end = edge::curve(target, side_edge)?
                        .ok_or_else(|| edge_without_curve(OP, side_edge))?
                        .evaluate_point(k, if far_is_max { ivl.max() } else { ivl.min() })?;
                    on_rail.distance(end) > corners.corner(corner)?.approx_tol_3d
                };
                if past_far || misses_far {
                    let far = if far_is_max {
                        edge::end_vertex(target, side_edge)?
                    } else {
                        edge::start_vertex(target, side_edge)?
                    };
                    let tol_deg =
                        crate::math::rad_to_deg(corners.corner(corner)?.tangency_tol_radians);
                    let rail_face = self.end_face_run_on_rail_face(
                        k, target, corners, corner, solvers, g1, rail_index,
                    )?;
                    let runs_on = match (far, rail_face) {
                        (Some(far), Some(rail_face)) => {
                            crate::blend::blend_corner::end::side_edgeuse_across_end_face_run_on(
                                k, target, side_eu1, far, rail_face, tol_deg,
                            )?
                            .is_some()
                        }
                        _ => false,
                    };
                    if (past_far && corners.corner(corner)?.roll_over) || runs_on {
                        found = false;
                    }
                }
            }

            // SolidCraft change (the fork's 63c7962): a side edge
            // split only by a seam ending on it (a cylinder's seam on its rim) continues
            // across that vertex: the rail that runs past the edge's far end ends on the next
            // edge, between the same two faces. Its end is looked for there, from that vertex
            // on.
            if !found && !is_closed {
                let far = if edge::start_vertex(target, side_edge)? == cp_vertex {
                    edge::end_vertex(target, side_edge)?
                } else if edge::end_vertex(target, side_edge)? == cp_vertex {
                    edge::start_vertex(target, side_edge)?
                } else {
                    None
                };
                let tol_deg = crate::math::rad_to_deg(corners.corner(corner)?.tangency_tol_radians);
                let mut next = match far {
                    Some(far) => crate::blend::blend_corner::end::side_edgeuse_across_seam_vertex(
                        k, target, side_eu1, far, tol_deg,
                    )?,
                    None => None,
                };
                // Not upstream (#10876): the Roll-over's concave chain ends on the cliff,
                // whose faces run on tangentially across a seam that meets the side edge's
                // far end; the rail that runs past that end ends on the next edge, between
                // the face beyond the seam and the same face of the rail (the edge the
                // rolled-over rail's search takes, `side_edgeuse_across_rolled_edge`), its
                // use on the face that corresponds to the side edge use's
                if next.is_none() && corners.corner(corner)?.roll_over {
                    let tol_rad = corners.corner(corner)?.tangency_tol_radians;
                    let beyond = match far {
                        Some(far) => {
                            crate::blend::blend_corner::end::side_edgeuse_across_rolled_edge(
                                k, target, side_eu1, far, None, tol_rad,
                            )?
                        }
                        None => None,
                    };
                    if let Some(b) = beyond {
                        next = if eu1::face(target, b)? == eu1::face(target, side_eu1)? {
                            Some(b)
                        } else {
                            eu1::radial(target, b)?
                        };
                    }
                }
                // Not upstream (#23834): where the end face runs on tangentially past the side
                // edge's far end into a face H (a rib's side into the fillet at its foot), the
                // rail that runs past that end ends on the edge between the rail's face and H
                let mut run_on = None;
                if next.is_none() {
                    let rail_face = self.end_face_run_on_rail_face(
                        k, target, corners, corner, solvers, g1, rail_index,
                    )?;
                    next = match (far, rail_face) {
                        (Some(far), Some(rail_face)) => {
                            crate::blend::blend_corner::end::side_edgeuse_across_end_face_run_on(
                                k, target, side_eu1, far, rail_face, tol_deg,
                            )?
                        }
                        _ => None,
                    };
                    run_on = next;
                }
                if let (Some(next), Some(far)) = (next, far) {
                    if depth >= crate::blend::blend_corner::end::SIDE_EDGE_CHAIN_STEPS {
                        return Err(SolidError::blend(
                            OP,
                            BlendFailure::SideEdgeChainPastBound {
                                steps: crate::blend::blend_corner::end::SIDE_EDGE_CHAIN_STEPS,
                            },
                        ));
                    }
                    let record = self.fillet_vertex_mut(v)?;
                    record.set_point_class(
                        crate::intersect::point_class::PointClassType::Edgeuse,
                        Some(EntityRef::Edgeuse(next)),
                    );
                    record.set_end_face_run_on(run_on);
                    return self.calc_rail_int_edgeuse_with_solvers(
                        k,
                        v,
                        opt_fg,
                        corners,
                        solvers,
                        target,
                        Some(far),
                        depth + 1,
                    );
                }
            }

            // when still not found
            if !found {
                // Not upstream (#32020): an End at the side edge's far end too, which this one's
                // blend may meet
                let own = corners.corner(corner)?.filleted_vertex();
                let (start, end) = edge::start_end_vertices(target, side_edge)?;
                let facing = [start, end]
                    .into_iter()
                    .flatten()
                    .find(|&far| !is_closed && Some(far) != own && corners.end_at(far));
                if facing.is_some() {
                    let si = RailSolvers::geom_solver(self, g1)?;
                    solvers.solver_mut(si)?.extend_to_facing_end = true;
                }
                let record = self.fillet_vertex_mut(v)?;
                record.facing_end = facing;
                record.set_status(FilStatus::NoIntRailEu);
                // Sometimes the fillet can still succeed.
                if corners.corner(corner)?.is_blending_corner() {
                    return Err(Failure::new(
                        OP,
                        BlendFailure::RailEndMissesSideEdge { edge: side_edge },
                    )
                    .at(EntityRef::Edge(side_edge))
                    .into_error());
                }
                return Ok(());
            }

            // force solution to lie on SideEdge->Curve: the rail/base surface point
            let pnt = rail_surface_point(self, k, solvers, g1, rail_index, &tsect1)?;

            // project it onto the side edge's curve
            let side_e =
                eu1::edge(target, side_eu1)?.ok_or_else(|| edge_use_without_edge(OP, side_eu1))?;
            let curve =
                edge::curve(target, side_e)?.ok_or_else(|| edge_without_curve(OP, side_e))?;
            let (_found, solution) = curve.local_point_solve::<()>(
                k,
                &curve.natural_interval(),
                SolverOperation::Minimize,
                pnt,
                &PointSolveOptions::default(),
                edgeuse_parameter,
            )?;
            edgeuse_parameter = solution.start.param(0)?;
            first_end = Some((side_e, edgeuse_parameter));

            // set outputs: the point and the classification's curve parameter
            set_vertex_point(self.brep_mut(), v, pnt)?;
            self.fillet_vertex_mut(v)?
                .set_original_t_param(edgeuse_parameter);

            if fillet_geom1 == fillet_geom2 {
                // Seam cases: the uv on the other side may need adjusting
                let bin = evaluate_binormal(
                    k,
                    target,
                    side_eu1,
                    edgeuse_parameter,
                    false,
                    &BinormalOptions::default(),
                )?;
                let other_index = other_srf(rail_index, OP)?.index();
                let other_surf = solvers
                    .offset_surface(self, g1, other_index)?
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::RailOffsetSurface))?
                    .base_surface();
                let mut other_uv = tsect1.uv_pos(srf(other_index, OP)?);
                adjust_uv_on_seam(k, other_surf, bin.binormal, &mut other_uv)?;
                *tsect1.uv_pos_mut(srf(other_index, OP)?) = other_uv;
                self.fillet_vertexuse_mut(vu1)?.set_tsect_pnt(&tsect1);
            }

            // Calculate FilletVertex->Mates if needed (at most two)
            for j in 0..2 {
                let Some(mate) = self.fillet_vertex(v)?.mate(j) else {
                    continue;
                };
                if self.vu_at_rail_end(mate, Some(g1), None, None)?.is_none() {
                    continue;
                }
                let face = as_face(self.fillet_vertex(mate)?.point_class_object(), OP)?
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::PointClassFace))?;
                let other_index = other_srf(rail_index, OP)?;
                let uv1 = tsect1.uv_pos(other_index);
                let pnt1 =
                    mate_point(self, k, solvers, target, g1, other_index.index(), face, uv1)?;
                self.set_processed(mate, uv1, pnt1)?;
                break;
            }

            // done with this FilletVertex
            self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        }

        // Process intersection for adjacent solver if presented
        if let Some(g2) = fillet_geom2 {
            let side_eu2 = eu1::radial(target, side_eu1)?;
            // its status is ignored upstream; fork 9b7cd48 passes this on (SER)
            // upstream dereferences a NULL side edge use there
            let side_eu2 =
                side_eu2.ok_or_else(|| missing_set_up(OP, FilletSetUp::RadialEdgeUse))?;
            let other_rail_index =
                self.rail_index_of_side_eu_resolved(g2, side_eu2, target, &|id| {
                    solvers.solver(id)
                })?;

            let (vu2, mut tsect2) = self.rail_end_tsect(v, Some(g2), vu1, OP)?;
            let mut found = false;
            let mut edgeuse_parameter2 = 0.0;
            if let Some(t) = joined_rollover_end(
                self,
                k,
                solvers,
                target,
                v,
                joined,
                g2,
                other_rail_index,
                side_eu2,
                &mut tsect2,
            )? {
                found = true;
                edgeuse_parameter2 = t;
            }
            for &guess in &guess_edge_parameters {
                if found {
                    break;
                }
                // Temporarily change this to a constant-radius function.
                let si = RailSolvers::geom_solver(self, g2)?;
                let _ = solvers.solver(si)?;
                // WR-300 (#1023): upstream holds the adjacent round's radius here at every
                // corner; this holds it only at a corner calculated as constant radius, as
                // the first round's search and retry do. Where the side edge is not square
                // to the round's edge, the ball meeting it is not the end's, and the end
                // radius put the rail's end off the round.
                let temp_si = if corners.corner(corner)?.is_calc_as_const_rad() {
                    Some(si)
                } else {
                    None
                };
                let r = rail_edgeuse_intersect(
                    self,
                    k,
                    g2,
                    solvers,
                    target,
                    temp_si,
                    other_rail_index,
                    side_eu2,
                    guess,
                    &mut tsect2,
                );
                if r.is_err() {
                    self.fillet_vertexuse_mut(vu2)?.set_tsect_pnt(&tsect2);
                }
                if let Some(p) = r? {
                    found = true;
                    edgeuse_parameter2 = p;
                    break;
                }
            }
            // Not upstream (#29741): both rails end at this one vertex. Where the second
            // rail's end was found away from the first's on the side edge (farther than the
            // zone tolerance, within which points are one), it is sought again from the
            // first's, and the end found there replaces it if it is the first's. The guesses
            // from the radius alone can lie nearer another crossing of the rail's offset with
            // the side edge (where a face cuts a cylinder at a shallow angle, the ball that
            // touches the cylinder's surface past the edge that cut it away), which the solve
            // then finds. Ends that agree are left as found, to the last bit.
            let side_edge2 = eu1::edge(target, side_eu2)?;
            if let Some((e, t1)) = first_end.filter(|&(e, _)| found && Some(e) == side_edge2) {
                let zone = k.tolerances.zone_tol_3d;
                let on_edge = |target: &Brep, t: f64| -> Result<Point3> {
                    edge::curve(target, e)?
                        .ok_or_else(|| edge_without_curve(OP, e))?
                        .evaluate_point(k, t)
                };
                let first = on_edge(target, t1)?;
                if on_edge(target, edgeuse_parameter2)?.distance(first) > zone {
                    let si = RailSolvers::geom_solver(self, g2)?;
                    let _ = solvers.solver(si)?;
                    let temp_si = corners.corner(corner)?.is_calc_as_const_rad().then_some(si);
                    let mut again = tsect2.clone();
                    // a failed search leaves the end found first
                    if let Ok(Some(t2)) = rail_edgeuse_intersect(
                        self,
                        k,
                        g2,
                        solvers,
                        target,
                        temp_si,
                        other_rail_index,
                        side_eu2,
                        t1,
                        &mut again,
                    ) {
                        if on_edge(target, t2)?.distance(first) <= zone {
                            tsect2 = again;
                            edgeuse_parameter2 = t2;
                        }
                    }
                }
            }
            self.fillet_vertexuse_mut(vu2)?.set_tsect_pnt(&tsect2);

            // when no intersection was found
            if !found {
                self.fillet_vertex_mut(v)?
                    .set_status(FilStatus::SolverNotConverge);
                return Ok(());
            }

            if fillet_geom1 == fillet_geom2 {
                // Seam cases
                let bin = evaluate_binormal(
                    k,
                    target,
                    side_eu2,
                    edgeuse_parameter2,
                    false,
                    &BinormalOptions::default(),
                )?;
                let other_index = other_srf(other_rail_index, OP)?.index();
                let other_surf = solvers
                    .offset_surface(self, g2, other_index)?
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::RailOffsetSurface))?
                    .base_surface();
                let mut other_uv = tsect2.uv_pos(srf(other_index, OP)?);
                adjust_uv_on_seam(k, other_surf, bin.binormal, &mut other_uv)?;
                *tsect2.uv_pos_mut(srf(other_index, OP)?) = other_uv;
                self.fillet_vertexuse_mut(vu2)?.set_tsect_pnt(&tsect2);
            }

            // Calculate Mate if needed (at most two)
            for jj in 0..2 {
                let Some(mate) = self.fillet_vertex(v)?.mate(jj) else {
                    continue;
                };
                if self.fillet_vertex(mate)?.is_processed() {
                    continue;
                }
                if self.vu_at_rail_end(mate, Some(g2), None, None)?.is_none() {
                    continue;
                }
                let face = as_face(self.fillet_vertex(mate)?.point_class_object(), OP)?
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::PointClassFace))?;
                let other_index = other_srf(other_rail_index, OP)?;
                let uv1 = tsect2.uv_pos(other_index);
                let pnt1 =
                    mate_point(self, k, solvers, target, g2, other_index.index(), face, uv1)?;
                self.set_processed(mate, uv1, pnt1)?;
                break;
            }

            // done with this FilletVertex
            self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        }

        Ok(())
    }

    /// `SmFilletVertex::CalcVertOnCrossSection(pOptEdgeParam)`: the vertex on the
    /// cross-sectional plane of the filleted edge at the corner vertex (or at
    /// `opt_edge_param`), solved by `PointOnPlaneSolve` from the vertex's UV points on
    /// the two faces (stepped off the edge first where a surface's first derivatives are
    /// nearly parallel, and again, up to three tries, when the solve fails); its other
    /// rail end and its mate get the matching points.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, solver, edge use, curve or surface; `SM_ERR`
    /// without a fillet geometry; those of the evaluations; those of [`CornerLookup::corner`]
    /// (`corners` resolves the vertex's corner).
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_vert_on_cross_section(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_edge_param: Option<f64>,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_vert_on_cross_section_with_solvers(
            k,
            v,
            opt_edge_param,
            corners,
            &mut RailSolvers::Indexed(solvers),
            target,
        )
    }

    /// [`Self::calc_vert_on_cross_section`] with the live session's concrete solvers of
    /// the vertex's geometries (`PointOnPlaneSolve` is the concrete solver's virtual).
    ///
    /// # Errors
    /// As [`Self::calc_vert_on_cross_section`]; an unresolved geometry solver.
    fn calc_vert_on_cross_section_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_edge_param: Option<f64>,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_vert_on_cross_section_with_solvers(
            k,
            v,
            opt_edge_param,
            corners,
            &mut RailSolvers::LiveSet(solvers),
            target,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_vert_on_cross_section_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        opt_edge_param: Option<f64>,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()> {
        const OP: &str = OP_CROSS;
        let corner = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| no_corner(OP))?;
        let cp_vertex = corners.corner(corner)?.filleted_vertex();

        // Determine where the cross-sectional plane is
        let geoms = self.vertex_fillet_geoms(v)?;
        let total_geoms = geoms.len();
        let fillet_geom1 = *geoms
            .first()
            .ok_or_else(|| invalid_set_up(OP, FilletSetUp::VertexGeoms))?;
        let s1 = self.geom_solver_id(fillet_geom1, OP)?;
        let fs1 = solvers.solver(s1)?;
        let eu = solver_edgeuse(fs1, 0, OP)?;
        let e = eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP, eu))?;
        let ivl = edge::interval(target, e)?;
        let owner_zone_tol_3d = Some(edge::tolerance(target, e)?);
        let mut vert_at_edge_start = true;
        let mut param = ivl.min();
        if let Some(p) = opt_edge_param {
            param = p;
        } else if edge::start_vertex(target, e)? != cp_vertex {
            param = ivl.max();
            vert_at_edge_start = false;
        }
        let curve = edge::curve(target, e)?
            .ok_or_else(|| edge_without_curve(OP, e))?
            .clone();
        let pv = curve.evaluate(k, param, 1, true, true)?;
        let plane_orig = pv
            .first()
            .copied()
            .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
        let plane_normal = pv
            .get(1)
            .copied()
            .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
        let (vu1, mut tsect) = self.rail_end_tsect(v, Some(fillet_geom1), None, OP)?;

        // the vertex's UV points on the solver's two faces
        let vertexuses = match cp_vertex {
            Some(cv) => vertex::vertexuses(target, cv)?,
            None => return Err(missing_set_up(OP, FilletSetUp::CornerVertex)),
        };
        let mut uvs = [Point2::new(0.0, 0.0); 2];
        for (i, slot) in uvs.iter_mut().enumerate() {
            let face = eu1::face(target, solver_edgeuse(fs1, i, OP)?)?;
            for &vu in &vertexuses {
                let fu = vertexuse_unit::faceuse(target, vu)?
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::VertexUseFaceUse))?;
                if target.faceuse(fu)?.face == face {
                    // its status is ignored upstream (the point is then whatever the
                    // call left; here the previous value); fork 9b7cd48 passes this on
                    // (SER)
                    *slot = vertexuse_unit::compute_uv_point(k, target, vu, true)?;
                    break;
                }
            }
        }

        // Determine if we need to step off the edge to avoid convergence problems
        let stepoff_dist = solver_surface(fs1, 0, OP)?.offset_distance().abs();
        let mut curve_stepoff_dist = stepoff_dist;
        let curve_len = curve.approximate_length(k, &ivl, 10, false)?.0;
        let max_stepoff_dist = curve_len * 0.15;
        if curve_stepoff_dist > max_stepoff_dist {
            curve_stepoff_dist = max_stepoff_dist;
        }
        if !vert_at_edge_start {
            curve_stepoff_dist = -curve_stepoff_dist;
        }

        for j in 0..2 {
            let surf = solver_surface(fs1, j, OP)?;
            let uv = uvs.get(j).copied().unwrap_or(Point2::new(0.0, 0.0));
            let flags = EvaluateFlags {
                u_side: Side::Left,
                v_side: Side::Left,
                only_upper_half: true,
                non_zero_tangents: true,
            };
            let m = surf.evaluate(k, uv, 1, 1, flags)?;
            let du = m
                .get(1)
                .and_then(|r| r.first())
                .copied()
                .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
            let dv = m
                .first()
                .and_then(|r| r.get(1))
                .copied()
                .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
            let deg = rad2deg(du.angle_between(dv)?);
            if !(30.0..=150.0).contains(&deg) {
                // May lead to potential failures, step off the boundary: along the
                // edge first, then off the boundary edge
                param = arc_length_param(
                    k,
                    &curve,
                    param,
                    2.0 * curve_stepoff_dist,
                    owner_zone_tol_3d,
                    OP,
                )?;
                uvs = find_stepoff_uv(k, target, fs1, param, stepoff_dist)?;
                break;
            }
        }

        let domain1 = solver_surface(fs1, 0, OP)?.natural_uv_domain_with_nurb(k)?;
        let domain2 = solver_surface(fs1, 1, OP)?.natural_uv_domain_with_nurb(k)?;
        let mut found_solution = false;

        // If the solver doesn't succeed the first time, step off along the edge.
        for _ in 0..3 {
            let [u0, u1] = uvs;
            let (found, t) = point_on_plane_solve(
                k,
                solvers.solver_ops_mut(s1)?,
                None,
                plane_orig,
                plane_normal,
                &domain1,
                &domain2,
                u0,
                u1,
                &tsect,
            )?;
            found_solution = found;
            tsect = t;
            if found_solution {
                break;
            }

            // No solution found there, step off the vertex along the edge and again
            param = arc_length_param(k, &curve, param, curve_stepoff_dist, owner_zone_tol_3d, OP)?;
            uvs = find_stepoff_uv(k, target, solvers.solver(s1)?, param, stepoff_dist)?;
        }
        self.fillet_vertexuse_mut(vu1)?.set_tsect_pnt(&tsect);

        if !found_solution {
            self.fillet_vertex_mut(v)?
                .set_status(FilStatus::SolverNotConverge);
            return Ok(());
        }

        let face1 = as_face(self.fillet_vertex(v)?.point_class_object(), OP)?;
        let mut rail_index = 0;
        if eu1::face(target, eu)? != face1 {
            rail_index = 1;
        }
        let uv1 = tsect.uv_pos(srf(rail_index, OP)?);
        let pnt1 = face_surface(target, face1, OP)?.evaluate_point(k, uv1)?;
        self.set_processed(v, uv1, pnt1)?;

        let mut other_rail_index = 0;
        let vu2 = if total_geoms == 1 {
            other_rail_index = rail_index;
            self.vu_at_rail_end(v, Some(fillet_geom1), Some(vu1), None)?
        } else {
            let fillet_geom2 = *geoms.get(1).ok_or_else(|| defect(OP, SECOND_GEOM))?;
            let vu2 = self.vu_at_rail_end(v, Some(fillet_geom2), Some(vu1), None)?;
            let s2 = self.geom_solver_id(fillet_geom2, OP)?;
            let eu2 = solver_edgeuse(solvers.solver(s2)?, 0, OP)?;
            if eu1::face(target, eu2)? != face1 {
                other_rail_index = 1;
            }
            vu2
        };
        if let Some(vu2) = vu2 {
            let mut tsect2 = self.fillet_vertexuse(vu2)?.tsect_pnt().clone();
            *tsect2.uv_pos_mut(srf(other_rail_index, OP)?) = tsect.uv_pos(srf(rail_index, OP)?);
            *tsect2.uv_pos_mut(other_srf(other_rail_index, OP)?) =
                tsect.uv_pos(other_srf(rail_index, OP)?);
            self.fillet_vertexuse_mut(vu2)?.set_tsect_pnt(&tsect2);
        }

        // Calculate Mate if needed
        let Some(mate) = self.fillet_vertex(v)?.mate(0) else {
            return Ok(());
        };
        if self
            .vu_at_rail_end(mate, Some(fillet_geom1), None, None)?
            .is_none()
        {
            return Ok(());
        }
        let face2 = as_face(self.fillet_vertex(mate)?.point_class_object(), OP)?;
        let uv2 = tsect.uv_pos(other_srf(rail_index, OP)?);
        let pnt2 = face_surface(target, face2, OP)?.evaluate_point(k, uv2)?;
        self.set_processed(mate, uv2, pnt2)?;
        Ok(())
    }

    /// The fork's `SmFilletVertex::CalcJoinSection` (`SmBlendCornerJoin.cpp`, 543d25a;
    /// WR-697): a Join's shared section (`SM_FV_JOIN_SECTION` `v` and its mate), each
    /// blend's section in the plane through the corner's vertex square to the first
    /// blend's edge there. Each blend's section is its ball's: `PointOnPlaneSolve` on the
    /// blend's own faces, started from the ball's feet at the vertex (the vertex stepped
    /// the ball's radius along each face's binormal of the edge). It sets the blend's rail
    /// end here (and a closed blend's other one). The section's ends are the first
    /// blend's feet, on `v`'s face and on its mate's.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, mate, faces, filleted vertex, solver, edge
    /// use, edge, curve, offset or base surface or rail-end vertex use; `SM_ERR` without a
    /// fillet geometry and, after setting `SM_FV_SOLVER_NOT_CONVERGE`, when a blend has
    /// no ball in the plane; a stationwise cliff join whose contact points differ;
    /// those of the evaluations and solves.
    fn calc_join_section(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_join_section_with_solvers(
            k,
            v,
            corners,
            &mut RailSolvers::Indexed(solvers),
            target,
        )
    }

    /// [`Self::calc_join_section`] with the live session's concrete solvers of the
    /// vertex's geometries (`PointOnPlaneSolve` is the concrete solver's virtual).
    ///
    /// # Errors
    /// As [`Self::calc_join_section`]; an unresolved geometry solver.
    fn calc_join_section_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_join_section_with_solvers(
            k,
            v,
            corners,
            &mut RailSolvers::LiveSet(solvers),
            target,
        )
    }

    #[allow(clippy::too_many_lines)] // one fork routine
    fn calc_join_section_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()> {
        const OP: &str = OP_JOIN;
        let corner = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| no_corner(OP))?;
        let mate = self
            .fillet_vertex(v)?
            .mate(0)
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::Mate))?;
        let first_face = as_face(self.fillet_vertex(v)?.point_class_object(), OP)?
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::PointClassFace))?;
        let other_face = as_face(self.fillet_vertex(mate)?.point_class_object(), OP)?
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::PointClassFace))?;
        let owner = corners.corner(corner)?;
        let at_cliff = owner
            .blend
            .is_some_and(crate::blend::blend_corner::BlendCorner::is_cliff_join);
        let cp_vertex = owner
            .filleted_vertex()
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::CornerVertex))?;
        let seam_face = owner.seam_short_of_rails;

        let geoms = self.vertex_fillet_geoms(v)?;
        if geoms.is_empty() {
            return Err(invalid_set_up(OP, FilletSetUp::VertexGeoms));
        }

        // the plane: through the vertex, square to the first blend's edge
        let mut plane_orig = Point3::default();
        let mut plane_normal = Vec3::default();
        // Not the fork's (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): whether
        // a blend of the join rolled a rail over a smooth far edge of its face
        let mut any_rolled = false;
        let mut stationwise = false;
        for &g in &geoms {
            let fs = solvers.solver(self.geom_solver_id(g, OP)?)?;
            any_rolled |= fs.rolled_faces.iter().any(Option::is_some);
            stationwise |= fs.station_setbacks().is_some();
        }
        let check_cliff = at_cliff && stationwise && !any_rolled && geoms.len() == 2;
        let mut cliff_section = None;
        let mut ends = None;
        for (gg, &g) in geoms.iter().enumerate() {
            let sid = self.geom_solver_id(g, OP)?;
            let fs = solvers.solver(sid)?;
            let eu = solver_edgeuse(fs, 0, OP)?;
            let e = eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP, eu))?;
            let curve = edge::curve(target, e)?
                .ok_or_else(|| edge_without_curve(OP, e))?
                .clone();
            let ivl = edge::interval(target, e)?;
            let param = if edge::start_vertex(target, e)? == Some(cp_vertex) {
                ivl.min()
            } else {
                ivl.max()
            };
            if gg == 0 {
                let pv = curve.evaluate(k, param, 1, true, true)?;
                plane_orig = pv
                    .first()
                    .copied()
                    .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
                plane_normal = pv
                    .get(1)
                    .copied()
                    .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
            }

            // the ball's feet at the vertex, on each of the blend's faces
            let mut uvs = [Point2::new(0.0, 0.0); 2];
            // (#21940) the solver's rail on the face whose seam ends inside the band
            let mut seam_rail = None;
            for (ii, slot) in uvs.iter_mut().enumerate() {
                let fs = solvers.solver(sid)?;
                let side_eu = solver_edgeuse(fs, ii, OP)?;
                let on_seam_face = seam_face.is_some() && eu1::face(target, side_eu)? == seam_face;
                let offset = solver_surface(fs, ii, OP)?;
                let distance = offset.offset_distance().abs();
                let base = offset.base_surface().clone();
                let b = evaluate_binormal(
                    k,
                    target,
                    side_eu,
                    param,
                    false,
                    &BinormalOptions::default(),
                )?;
                let bin = b.binormal * distance;
                // Not the fork's (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): a
                // rail rolled over a smooth far edge of its face rolls on the face beyond, whose
                // surface the edge use's parameters are not on. Its foot is the vertex stepped
                // into the edge use's face, taken to the nearest point of the rolled-over edge
                // (on the face beyond) and dropped on that face's surface.
                // The join is on the supports continued across the sharp rim.
                // Project onto the infinite plane. A trimmed drop would pin this
                // foot to the old rim and shorten the chord.
                if at_cliff {
                    if let SurfaceKind::Plane(plane) = base.kind() {
                        *slot = plane.project_point_to_uv_domain(b.point + bin);
                        continue;
                    }
                }
                if let Some(onto) = fs.rolled_faces.get(ii).copied().flatten() {
                    let tangency = fs.tangency_tolerance;
                    let foot = b.point + bin;
                    let Some(from) = eu1::face(target, side_eu)? else {
                        return Err(Failure::new(
                            OP,
                            BlendFailure::Solver(SolverFailure::EdgeUseWithoutFace),
                        )
                        .with_status(SM_ERR)
                        .into_error());
                    };
                    let seed = crate::blend::fillet_tangent_rollover::rolled_edge_point(
                        k, target, from, onto, foot, tangency,
                    )?
                    .unwrap_or(foot);
                    let domain = base.natural_uv_domain_with_nurb(k)?;
                    let dropped = base.drop_point::<NoObject>(
                        k,
                        seed,
                        &domain,
                        &DropPointOptions::default(),
                    )?;
                    if !dropped.success {
                        // the rolled rail's foot does not drop onto the face beyond
                        return Err(defect(OP, FOOT_NO_DROP));
                    }
                    *slot = dropped.result_uv;
                    continue;
                }
                // Not the fork's: the foot is the surface's point nearest the vertex stepped
                // along the binormal, solved in 3D from the edge use's parameters, which keep it
                // on the edge use's side of a seam. The fork stepped the parameters by the
                // binormal's first-order image, which is no foot where the parameterisation is
                // singular on or near the step: at a sphere's pole the image is unbounded, and
                // from a vertex a few degrees off a pole the step crosses it onto the wrong
                // meridian. The section solve then starts away from the ball and cannot reach it.
                let domain = base.natural_uv_domain_with_nurb(k)?;
                let dropped = base.drop_point::<NoObject>(
                    k,
                    b.point + bin,
                    &domain,
                    &DropPointOptions {
                        guess_uv: Some(b.uv),
                        ..DropPointOptions::default()
                    },
                )?;
                if !dropped.success {
                    // the foot does not drop onto the surface: a defect, as for a rolled
                    // rail's foot above
                    return Err(defect(OP, FOOT_NO_DROP));
                }
                // a closed surface names the foot once per period: take the name nearest the
                // edge use's parameters, as the section solve continues from them across a seam
                // (`period_name_nearest`, which leaves a direction collapsing there, a sphere's
                // pole, alone).
                let foot = crate::blend::fillet_solver::p1::period_name_nearest(
                    k,
                    &base,
                    dropped.result_uv,
                    b.uv,
                )?;
                // Not the fork's (tangency-labs/solidcraft#21940): at a Join whose side seam ends
                // inside the band (`FilletCorner::seam_short_of_rails`, this foot's face: a
                // sphere turned so that its seam runs from a closed rim's vertex into the face,
                // ending at a pole short of the rails), the rails never cross the seam, and the
                // name nearest the edge use's parameters, on the seam's other side, lies past the
                // domain's end: the foot's name in the domain is taken (the same point of the
                // surface, moved by whole periods only). Where the rails do cross the seam at
                // the vertex, the name on the edge use's side stays, as above.
                if on_seam_face {
                    seam_rail = Some(ii);
                }
                let foot = if on_seam_face
                    && !domain.contains_point(foot, 0.0)
                    && domain.contains_point(dropped.result_uv, 0.0)
                {
                    dropped.result_uv
                } else {
                    foot
                };
                *slot = foot;
            }

            let (vu, tsect) = self.rail_end_tsect(v, Some(g), None, OP)?;
            let fs = solvers.solver(sid)?;
            let mut domain1 = solver_surface(fs, 0, OP)?.natural_uv_domain_with_nurb(k)?;
            let mut domain2 = solver_surface(fs, 1, OP)?.natural_uv_domain_with_nurb(k)?;
            let [uv0, uv1] = uvs;
            if at_cliff {
                domain1.add_point(uv0);
                domain2.add_point(uv1);
            }
            // (#21940) the blend's rails never cross the seam that ends inside the band: its rail
            // ends' feet on that face keep their names in the domain (`c1_collect_points`). Set
            // each time the section is solved, so a corner rebuilt without such a seam (another
            // size, another pass) names them as upstream again.
            solvers.solver_ops_mut(sid)?.solver_mut().rail_end_names = match seam_rail {
                Some(rail) => crate::blend::fillet_solver::p1::RailEndNames::InDomain { rail },
                None => crate::blend::fillet_solver::p1::RailEndNames::TrimCurveSide,
            };
            let (found, tsect) = point_on_plane_solve(
                k,
                solvers.solver_ops_mut(sid)?,
                // The constant-distance solver seeds from the other edge use.
                (at_cliff && stationwise).then_some(&mut *target),
                plane_orig,
                plane_normal,
                &domain1,
                &domain2,
                uv0,
                uv1,
                &tsect,
            )?;
            if !found {
                if !check_cliff {
                    self.fillet_vertexuse_mut(vu)?.set_tsect_pnt(&tsect);
                }
                self.fillet_vertex_mut(v)?
                    .set_status(FilStatus::SolverNotConverge);
                // SER_MSG: no ball of the blend lies in the shared section's plane
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::JoinSectionNotConverged { blend: gg },
                ));
            }
            if check_cliff {
                let fs = solvers.solver(sid)?;
                let first = self.rail_index_of_vertexuse(g, Some(vu))?;
                let feet = cliff_section_feet(k, fs, &tsect, first)?;
                let tol = fs.approx_tol_3d.max(target.tolerance());
                let rail_ends = [Some(vu), self.vu_at_rail_end(v, Some(g), Some(vu), None)?];
                if let Some((reference_ends, reference_tsect, reference, reference_tol)) =
                    cliff_section.take()
                {
                    check_cliff_section(reference, feet, reference_tol + tol)?;
                    for (ends, point) in [(reference_ends, &reference_tsect), (rail_ends, &tsect)] {
                        for end in ends.into_iter().flatten() {
                            self.fillet_vertexuse_mut(end)?.set_tsect_pnt(point);
                        }
                    }
                } else {
                    let [p_first, p_other] = feet;
                    ends = Some((
                        tsect.uv_pos(srf(first, OP)?),
                        p_first,
                        tsect.uv_pos(other_srf(first, OP)?),
                        p_other,
                    ));
                    cliff_section = Some((rail_ends, tsect, feet, tol));
                }
                continue;
            }

            self.fillet_vertexuse_mut(vu)?.set_tsect_pnt(&tsect);
            // a closed blend's other rail end here
            if let Some(other_vu) = self.vu_at_rail_end(v, Some(g), Some(vu), None)? {
                self.fillet_vertexuse_mut(other_vu)?.set_tsect_pnt(&tsect);
            }

            // the section's ends: the first blend's feet. Not the fork's (solidcore-native,
            // [`crate::blend::fillet_tangent_rollover`]): where a blend of the join rolled a rail
            // over a smooth far edge of its face, those of the first blend whose rails roll on
            // the section's two faces, a rolled rail on the face beyond (`join::rolled_sides`
            // puts the section's end there when only the other blend rolls over); a blend
            // still on its own face there has its feet on that face's surface, not the face
            // beyond's. Not the fork's either: where the first blend has no rail on the
            // section's first face (a side where its face comes to a point at the vertex, which
            // `join::cusp_sides` ends on the other blend's face), those of the blend whose rails
            // lie on the section's two faces, so each foot's parameters are on its face's
            // surface
            let fs = solvers.solver(sid)?;
            let mut rolls_on = [None; 2];
            for (rail, slot) in rolls_on.iter_mut().enumerate() {
                *slot = match fs.rolled_faces.get(rail).copied().flatten() {
                    Some(face) => Some(face),
                    None => eu1::face(target, solver_edgeuse(fs, rail, OP)?)?,
                };
            }
            let first = if !any_rolled && gg == 0 && rolls_on.contains(&Some(first_face)) {
                Some(usize::from(eu1::face(target, eu)? != Some(first_face)))
            } else if ends.is_some() {
                None
            } else {
                match rolls_on {
                    [a, b] if a == Some(first_face) && b == Some(other_face) => Some(0),
                    [a, b] if b == Some(first_face) && a == Some(other_face) => Some(1),
                    _ => None,
                }
            };
            if let Some(first) = first {
                let uv_first = tsect.uv_pos(srf(first, OP)?);
                let uv_other = tsect.uv_pos(other_srf(first, OP)?);
                let foot_on_support = |face, uv| -> Result<Point3> {
                    let surface = face_surface(target, Some(face), OP)?;
                    // (#32012) a plane's own extent may end at the face's edge (a box's side, a
                    // face read from a STEP file): a foot past it is on the plane all the same,
                    // not on that edge
                    let past_extent = matches!(surface.kind(), SurfaceKind::Plane(_))
                        && (at_cliff
                            || !surface
                                .natural_uv_domain_with_nurb(k)?
                                .contains_point(uv, 0.0));
                    if past_extent {
                        let mut extended = surface.clone_for_evaluation()?;
                        crate::surface::surface::p3::set_out_of_bounds_enabled(&mut extended, true);
                        return extended.evaluate_point(k, uv);
                    }
                    surface.evaluate_point(k, uv)
                };
                let p_first = foot_on_support(first_face, uv_first)?;
                let p_other = foot_on_support(other_face, uv_other)?;
                ends = Some((uv_first, p_first, uv_other, p_other));
            }
        }
        if let Some((uv_first, p_first, uv_other, p_other)) = ends {
            self.set_processed(v, uv_first, p_first)?;
            self.set_processed(mate, uv_other, p_other)?;
        } else {
            // no blend of the join rolls on the two faces its shared section ends on (before
            // the cusp's case, only a rolled blend could leave none: the first blend's rail on
            // the first face always placed the ends)
            return Err(SolidError::blend(
                OP,
                BlendFailure::JoinBlendsRollOffSection,
            ));
        }
        Ok(())
    }

    /// `SmFilletVertex::CalcSetBackVert`: the vertex on the plane normal to the
    /// filleted edge at the corner's set-back distance from the corner vertex, solved by
    /// `PointOnPlaneSolve` from the plane origin's closest points on the solver's
    /// surfaces; its mate gets the matching point.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without corner, solver, edge use, curve, surface or face;
    /// `SM_ERR` without exactly one fillet geometry and unless each surface has exactly
    /// one closest point; those of the evaluations and solves; those of [`CornerLookup::corner`]
    /// (`corners` resolves the vertex's corner).
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_set_back_vert(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &Brep,
    ) -> Result<()> {
        self.calc_set_back_vert_with_solvers(
            k,
            v,
            corners,
            &mut RailSolvers::Indexed(solvers),
            target,
        )
    }

    /// [`Self::calc_set_back_vert`] with the live session's concrete solver of the
    /// vertex's geometry (`PointOnPlaneSolve` is the concrete solver's virtual).
    ///
    /// # Errors
    /// As [`Self::calc_set_back_vert`]; an unresolved geometry solver.
    fn calc_set_back_vert_with_live_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: Vec<(FilletSolverId, &mut dyn FilletSolverOps)>,
        target: &Brep,
    ) -> Result<()> {
        self.calc_set_back_vert_with_solvers(
            k,
            v,
            corners,
            &mut RailSolvers::LiveSet(solvers),
            target,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_set_back_vert_with_solvers(
        &mut self,
        k: &Kernel,
        v: VertexId,
        corners: CornerLookup<'_>,
        solvers: &mut RailSolvers<'_>,
        target: &Brep,
    ) -> Result<()> {
        const OP: &str = OP_SETBACK;
        let corner = self
            .fillet_vertex(v)?
            .fillet_corner()
            .ok_or_else(|| no_corner(OP))?;
        let cp_vertex = corners.corner(corner)?.filleted_vertex();

        let geoms = self.vertex_fillet_geoms(v)?;
        let [fillet_geom] = *geoms.as_slice() else {
            return Err(invalid_set_up(OP, FilletSetUp::VertexGeoms));
        };
        let si = self.geom_solver_id(fillet_geom, OP)?;
        let fs = solvers.solver(si)?;
        let eu = solver_edgeuse(fs, 0, OP)?;
        let e = eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP, eu))?;
        // each edge's own (the fork's 61547af, GetSetBackDistAlong; the corner's one setback
        // elsewhere)
        let set_back_dist = corners.corner(corner)?.set_back_dist_along(target, e)?;
        let (plane_orig, plane_normal) =
            set_back_frame(k, target, e, cp_vertex, set_back_dist, OP)?;

        let surf1 = solver_surface(fs, 0, OP)?;
        let surf2 = solver_surface(fs, 1, OP)?;
        let domain1 = surf1.natural_uv_domain_with_nurb(k)?;
        let domain2 = surf2.natural_uv_domain_with_nurb(k)?;
        let (vu, tsect) = self.rail_end_tsect(v, Some(fillet_geom), None, OP)?;

        let tol = fs.this_approx_tol_3d();
        let closest = |surf: &crate::surface::offset_surface::OffsetSurface,
                       domain: &Extent2d|
         -> Result<Point2> {
            let surf = Surface::from(surf.clone());
            // the solutions name the surface (`this` of `GlobalPointSolve`), as upstream's
            // do: `IdenticalSolutions` merges near-duplicates within `1e-4` of its domain
            // before the `!= 1` count below
            let solutions = surf.global_point_solve(
                k,
                Some(SurfaceHandle(&surf)),
                domain,
                SolverOperation::Minimize,
                plane_orig,
                zone_tol3d(k, tol),
                None,
                SolutionRequested::All,
            )?;
            let s = match solutions.as_slice() {
                [s] => s,
                [] => return Err(defect(OP, NO_CLOSEST_POINT)),
                feet => {
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::SetBackFootNotUnique { feet: feet.len() },
                    ))
                }
            };
            Ok(Point2::new(s.start.param(0)?, s.start.param(1)?))
        };
        let uv1 = closest(surf1, &domain1)?;
        let uv2 = closest(surf2, &domain2)?;

        // find filletPoint on given plane that satisfies geometry requirements
        let (found, tsect) = point_on_plane_solve(
            k,
            solvers.solver_ops_mut(si)?,
            None,
            plane_orig,
            plane_normal,
            &domain1,
            &domain2,
            uv1,
            uv2,
            &tsect,
        )?;
        self.fillet_vertexuse_mut(vu)?.set_tsect_pnt(&tsect);
        if !found {
            self.fillet_vertex_mut(v)?
                .set_status(FilStatus::SolverNotConverge);
            return Ok(());
        }
        let face1 = as_face(self.fillet_vertex(v)?.point_class_object(), OP)?
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::PointClassFace))?;
        let mut rail_index = 1;
        if eu1::face(target, eu)? == Some(face1) {
            rail_index = 0;
        }
        let uv1 = tsect.uv_pos(srf(rail_index, OP)?);
        let pnt1 = face_surface(target, Some(face1), OP)?.evaluate_point(k, uv1)?;
        self.set_processed(v, uv1, pnt1)?;

        // Calculate Mate if needed
        let Some(mate) = self.fillet_vertex(v)?.mate(0) else {
            return Ok(());
        };
        let Some(vu2) = self.vu_at_rail_end(mate, Some(fillet_geom), None, None)? else {
            return Ok(());
        };
        let mut tsect2 = self.fillet_vertexuse(vu2)?.tsect_pnt().clone();
        for s in [SrfIndex::First, SrfIndex::Second] {
            *tsect2.uv_pos_mut(s) = tsect.uv_pos(s);
        }
        self.fillet_vertexuse_mut(vu2)?.set_tsect_pnt(&tsect2);
        let face2 = as_face(self.fillet_vertex(mate)?.point_class_object(), OP)?;
        let uv2 = tsect.uv_pos(other_srf(rail_index, OP)?);
        let pnt2 = face_surface(target, face2, OP)?.evaluate_point(k, uv2)?;
        self.set_processed(mate, uv2, pnt2)?;
        Ok(())
    }

    /// `SmFilletEdge::CalcRailRailInterpolation(crContext, pOptCorner)`: the curve of a
    /// rail/rail interpolation edge between its two fillet vertices, tangent to the
    /// incoming rails: in 3D on a planar original face, when a vertex is not a mate or
    /// when a rail has no UV curve (then lifted, reparametrised by arc length and
    /// dropped again), else in the face's UV space (lifted to 3D). The edge gets the 3D
    /// curve, its mate edge use the UV curve. With a corner, the corner's cross-section
    /// solver picks the continuity, and a concave `NxN` corner may replace the curve by a
    /// cubic rail/rail interpolant. At a corner with an ease (the fork's, `e74bbd3`) the
    /// curve is the faired G2 (or G3) interpolant of the rails' ends instead, meeting the
    /// rails curvature-continuously. The drops and lifts run on the original face's own
    /// surface (`target` holds the face): its trimmed surface cache and the face
    /// tolerance it carries.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without original face, B-spline surface, rail, edge use or
    /// curve; `SM_ERR` when a vertex does not drop onto its rail within 100 times the
    /// tolerance or a drop gives other than one UV curve; those of the evaluations,
    /// constructions, lifts and `SmSurface::DropCurve` (and of the face's surface cache
    /// the drops make); those of [`CornerLookup::corner`] (`corners`
    /// resolves `opt_corner`) and of the corner's `TestRailRailInterpolationCurve`.
    fn calc_rail_rail_interpolation(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        opt_corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &mut [FilletSolver],
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_rail_rail_interpolation_with_solvers(
            k,
            e,
            opt_corner,
            corners,
            &mut InterpolationSolvers::Indexed(solvers),
            target,
        )
    }

    /// [`Self::calc_rail_rail_interpolation`] with the retained solvers of a live
    /// executive session ([`super::p5::FilletEdgeContext`]).
    ///
    /// # Errors
    /// As [`Self::calc_rail_rail_interpolation`]; those of
    /// [`super::p5::FilletEdgeContext::solver_pair_ops_mut`] where a concave `NxN`
    /// corner's curve crosses the corner (the cubic interpolant's rail/rail solve runs
    /// on the live concrete solvers).
    fn calc_rail_rail_interpolation_with_context(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        opt_corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        context: &mut dyn super::p5::FilletEdgeContext,
        target: &mut Brep,
    ) -> Result<()> {
        self.calc_rail_rail_interpolation_with_solvers(
            k,
            e,
            opt_corner,
            corners,
            &mut InterpolationSolvers::Context(context),
            target,
        )
    }

    #[allow(clippy::too_many_lines)] // one upstream routine
    fn calc_rail_rail_interpolation_with_solvers(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        opt_corner: Option<FilletCornerId>,
        corners: CornerLookup<'_>,
        solvers: &mut InterpolationSolvers<'_>,
        target: &mut Brep,
    ) -> Result<()> {
        const OP: &str = OP_INTERP;
        let mut fsg_type = FilletSurfaceGeneratorType::Circular; // Default
        let mut num_derivatives: usize = 1; // 0 - linear; 1, 2, or 3 for G1, G2 or G3

        // when given a corner - use its properties to pick a lNumDerivatives value
        if let Some(corner) = opt_corner {
            let mut fillet_edges = Vec::new();
            corners.corner(corner)?.fillet_edges(&mut fillet_edges);
            let total_edges = fillet_edges.len();
            if total_edges <= 4 {
                let index = fillet_edges
                    .iter()
                    .position(|&x| x == e)
                    .ok_or_else(|| invalid_set_up(OP, FilletSetUp::InterpolationEdgeAtCorner))?;
                let test_edge = *fillet_edges
                    .get((index + 2) % total_edges)
                    .ok_or_else(|| defect(OP, INDEX_IN_LIST))?;
                if self.fillet_edge(test_edge)?.fillet_edge_type() != FilletEdgeType::CrossSection {
                    return Err(invalid_set_up(OP, FilletSetUp::OppositeCrossSection));
                }
                let prim_eu = primary_edgeuse(self.brep(), test_edge)?
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::PrimaryEdgeUse))?;
                let fillet_geom = self
                    .fillet_edgeuse(prim_eu)?
                    .fillet_geom()
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::CrossSectionGeom))?;
                let id = self.geom_solver_id(fillet_geom, OP)?;
                let fsg = solvers
                    .solver(id, OP)?
                    .fillet_surface_generator()
                    .ok_or_else(|| missing_set_up(OP, FilletSetUp::SurfaceGenerator))?;
                fsg_type = fsg.fillet_surface_generator_type();
                num_derivatives = match fsg_type {
                    FilletSurfaceGeneratorType::Linear => 0,
                    FilletSurfaceGeneratorType::BlendCurve => {
                        usize::try_from(fsg.continuity().unwrap_or(1)).unwrap_or(1)
                    }
                    _ => 1,
                };
            }
        }
        // The fork's (tangency-labs/smlib `e74bbd3`, #1376): at a corner whose rounds ease
        // into their curvature-continuous sections before the setback
        // (`SmFilletCorner::m_dEaseDist`), the curve meets each rail curvature-continuously:
        // the G2 interpolation of the rails' ends below, which meets a straight rail with
        // zero curvature. Without an ease (the default) nothing changes.
        let meet_rails_g2 = match opt_corner {
            Some(corner) => corners.corner(corner)?.ease_dist() > 0.0,
            None => false,
        };
        if meet_rails_g2 && num_derivatives < 2 {
            num_derivatives = 2;
        }
        // sPntVec[4]: at most three derivatives are read
        let num_derivatives = num_derivatives.min(3);

        let start_fv = edge::vertex(self.brep(), e)?
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::EdgeVertices))?;
        let end_fv = edge::other_vertex(self.brep(), e, Some(start_fv))?
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::EdgeVertices))?;

        let face = self
            .fillet_edge(e)?
            .original_face()
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::OriginalFace))?;
        // the face's own surface (evaluated as a copy that keeps its owner and the face
        // tolerance: the drops below make its trimmed surface cache on `target`
        // through the face, as `smsurf_GetSurfaceCache` reaches `GetFace()`; the cubic
        // interpolant needs the target B-rep mutably)
        let face_srf = face2::surface(target, face)?
            .ok_or_else(|| face_without_surface(OP, face))?
            .clone_for_evaluation()?;
        let face_srf = &face_srf;
        let handle = Some(CacheObject::Surface(face));
        // SM_CAST_PTR(SmBSplineSurface, ..) and NER: every kind derived from
        // SmBSplineSurface (planes, cones and cylinders, spheres, tori, surfaces of
        // revolution and extrusion), with the NURB its GetDegree reads
        let surf_net = crate::topology::brep::p3::with_nurb(k, face_srf)?.ok_or_else(|| {
            Failure::new(
                OP,
                BlendFailure::MateFaceSurfaceNotBSpline {
                    face,
                    kind: face_srf.type_string(),
                },
            )
            .at(EntityRef::Face(face))
            .into_error()
        })?;
        let uv_domain = face_srf.natural_uv_domain_with_nurb(k)?;
        let tol = face2::tolerance(target, face)?;

        // Determine if we want to work on 2D or 3D
        let mut project_and_lift = false;
        let mut create_crv_on_3d = false;
        let is_plane = match Plane::is_nurb_surface_plane(k, &surf_net, 1.0) {
            Ok(p) => p.is_some(),
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            // an SER status inside is a TRUE return upstream
            Err(_) => true,
        };
        if is_plane
            || self.fillet_vertex(start_fv)?.fillet_vertex_type() != FilletVertexType::Mate
            || self.fillet_vertex(end_fv)?.fillet_vertex_type() != FilletVertexType::Mate
        {
            // planar face, or the special 4x2 concave cases
            create_crv_on_3d = true;
        }

        // Get "incoming" rail-curve parameter at start vertex
        let rail1 = self
            .first_rail_at(start_fv)?
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::InterpolationEndRail))?;
        let eu1_id = primary_edgeuse(self.brep(), rail1)?
            .and_then(|p| eu1::mate(self.brep(), p).ok().flatten())
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::PrimaryEdgeUseMate))?;
        let mut curve1: Option<Curve> = eu1::uv_trim_curve(self.brep(), eu1_id)?.0.cloned();
        if !create_crv_on_3d && curve1.is_none() {
            create_crv_on_3d = true;
            project_and_lift = true;
        }

        let mut start_pnt;
        if create_crv_on_3d {
            curve1 = edge::curve(self.brep(), rail1)?.cloned();
            start_pnt = self.vertex_point(start_fv)?;
        } else {
            let uv = self.fillet_vertex(start_fv)?.original_uv();
            start_pnt = Point3::new(uv.x, uv.y, 0.0);
        }
        let curve1 = curve1.ok_or_else(|| missing_set_up(OP, FilletSetUp::RailCurve))?;

        let mut dropping_tol = tol;
        if !create_crv_on_3d {
            dropping_tol = (uv_domain.size().max_dimension() + 1.0) * EFF_ZERO;
        }

        let drop_onto = |curve: &Curve, pnt: Point3| -> Result<f64> {
            let mut scale = 1.0;
            while scale < 100.1 {
                let d = curve.drop_point(
                    k,
                    &curve.natural_interval(),
                    pnt,
                    None,
                    scale * dropping_tol,
                    None,
                    SolverOperation::Minimize,
                )?;
                if d.success {
                    return Ok(d.parameter);
                }
                scale *= 10.0;
            }
            Err(invalid_set_up(OP, FilletSetUp::RailEndOffRail))
        };
        let param1 = drop_onto(&curve1, start_pnt)?;

        let orient1 = eu1::orientation(self.brep(), eu1_id)?;
        let rail1_vertex = edge::vertex(self.brep(), rail1)?;
        let same_orient1 = !((rail1_vertex != Some(start_fv) && orient1 == OrientType::Same)
            || (rail1_vertex == Some(start_fv) && orient1 == OrientType::Opposite));

        // Get "incoming" rail-curve parameter at end vertex
        let rail2 = self
            .first_rail_at(end_fv)?
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::InterpolationEndRail))?;
        let eu2_id = primary_edgeuse(self.brep(), rail2)?
            .and_then(|p| eu1::mate(self.brep(), p).ok().flatten())
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::PrimaryEdgeUseMate))?;
        let mut curve2: Option<Curve> = eu1::uv_trim_curve(self.brep(), eu2_id)?.0.cloned();
        if !create_crv_on_3d && curve2.is_none() {
            create_crv_on_3d = true;
            project_and_lift = true;
        }

        let end_pnt;
        if create_crv_on_3d {
            curve2 = edge::curve(self.brep(), rail2)?.cloned();
            start_pnt = self.vertex_point(start_fv)?;
            end_pnt = self.vertex_point(end_fv)?;
        } else {
            let uv = self.fillet_vertex(end_fv)?.original_uv();
            end_pnt = Point3::new(uv.x, uv.y, 0.0);
        }
        let curve2 = curve2.ok_or_else(|| missing_set_up(OP, FilletSetUp::RailCurve))?;
        let param2 = drop_onto(&curve2, end_pnt)?;

        let orient2 = eu1::orientation(self.brep(), eu2_id)?;
        let rail2_vertex = edge::vertex(self.brep(), rail2)?;
        let same_orient2 = (rail2_vertex != Some(end_fv) && orient2 == OrientType::Same)
            || (rail2_vertex == Some(end_fv) && orient2 == OrientType::Opposite);

        // Calc tangent (and higher derivatives) from the rail at start vertex
        // (the fork's, `e74bbd3`: run backwards, the odd derivatives change sign, the even
        // ones do not; upstream negates every derivative. Only the first derivative is read
        // unless the curve meets the rails G2, so without an ease this is the pinned result.)
        let mut pnt_vec1 = curve1.evaluate(k, param1, num_derivatives, true, true)?;
        if !same_orient1 {
            for d in pnt_vec1.iter_mut().skip(1).take(num_derivatives).step_by(2) {
                *d = -*d;
            }
        }
        // Calc tangent from the other rail
        let mut pnt_vec2 = curve2.evaluate(k, param2, num_derivatives, true, true)?;
        if !same_orient2 {
            for d in pnt_vec2.iter_mut().skip(1).take(num_derivatives).step_by(2) {
                *d = -*d;
            }
        }

        let new_curve = if fsg_type == FilletSurfaceGeneratorType::Linear {
            // Linear cases
            BSplineCurve::create_line_segment(3, start_pnt, end_pnt)?
        } else if !meet_rails_g2 {
            // In G1 cases, we create the 3d curve and then drop it onto the surface
            // (upstream's `TRUE` branch; the fork's `!bMeetRailsG2`: without an ease the
            // G2/G3 fairing branch below is unreachable, as upstream)
            let mut start_vec = pnt_vec1.get(1).copied().unwrap_or(Vec3::UNDEF);
            let mut end_vec = pnt_vec2.get(1).copied().unwrap_or(Vec3::UNDEF);
            interpolate_endpts_and_tangents(start_pnt, end_pnt, &mut start_vec, &mut end_vec, 3)?
        } else {
            // G1, G2 & G3 cases (reached only at an eased corner, the fork's `e74bbd3`)
            g2_rail_rail_curve(
                start_pnt,
                end_pnt,
                &mut pnt_vec1,
                &mut pnt_vec2,
                num_derivatives,
            )?
        };

        // The drop and the re-drop share the face's surface cache (the lift reads the
        // surface's own continuities and makes none): upstream keeps it in the surface's
        // cache slot, the plain cache smsurf_GetSurfaceCache falls back to when the
        // trimmed build fails included, and nothing edits the face between these calls
        let mut services = BrepFaceServices::new(target);

        // p3DCurve, an SmBSplineCurve: a B-spline, or the line / conic iso curve
        // LiftCurve's sm_ExtractIsoCurve makes
        let mut curve_3d: Option<Curve>;
        let mut uv_curve: Option<Curve>;
        if create_crv_on_3d {
            // Compute UV-curve by projecting 3d curve onto the surface
            let c3 = Curve::from(new_curve);
            let uv_curves = surface_drop_curve_with_context(
                k,
                face_srf,
                &uv_domain,
                &c3,
                &c3.natural_interval(),
                tol,
                DropSolveContext {
                    solver: &mut services,
                    handle,
                },
            )?;
            // Will replace the original UV-curve when we have only one result
            if uv_curves.len() != 1 {
                return Err(Failure::new(
                    OP,
                    BlendFailure::InterpolantDropsToCurves {
                        face,
                        curves: uv_curves.len(),
                    },
                )
                .at(EntityRef::Face(face))
                .into_error());
            }
            uv_curve = uv_curves.into_iter().next();
            curve_3d = Some(c3);
        } else {
            let mut uv = new_curve;
            // its status is ignored upstream; fork 9b7cd48 passes this on (SER)
            uv.convert_to_2d()?;
            uv_curve = Some(Curve::from(uv));
            curve_3d = None;
        }

        if !create_crv_on_3d || project_and_lift {
            // Lift the 3d curve
            let uv = uv_curve
                .as_ref()
                .ok_or_else(|| broken_link(OP, NO_UV_CURVE))?;
            let lifted = face_srf.lift_curve(
                k,
                &uv_domain,
                uv,
                &uv.natural_interval(),
                approx_tol3d(k, tol),
                false,
            )?;
            let mut c3 = lifted.curve;

            // Reparametrize the curve with arc-length for non-blend type
            if fsg_type != FilletSurfaceGeneratorType::BlendCurve {
                b_spline_base_mut(&mut c3)
                    .ok_or_else(|| broken_link(OP, LIFT_NOT_BSPLINE))?
                    .reparametrize_with_arc_length()?;
                // Reproject the 3d curve back onto the surface
                let uv_curves = surface_drop_curve_with_context(
                    k,
                    face_srf,
                    &uv_domain,
                    &c3,
                    &c3.natural_interval(),
                    tol,
                    DropSolveContext {
                        solver: &mut services,
                        handle,
                    },
                )?;
                // the UV curve may cross the seam of a closed surface or leave its
                // domain (the 2D interpolant is built in UV), so the re-drop need not
                // give one curve
                if uv_curves.len() != 1 {
                    return Err(Failure::new(
                        OP,
                        BlendFailure::InterpolantDropsToCurves {
                            face,
                            curves: uv_curves.len(),
                        },
                    )
                    .at(EntityRef::Face(face))
                    .into_error());
                }
                uv_curve = uv_curves.into_iter().next();
            }
            curve_3d = Some(c3);
        }
        // the services lend `target`, which the corner test reads and the cubic
        // interpolant below changes
        drop(services);

        if let Some(corner) = opt_corner {
            let the_corner = corners.corner(corner)?;
            if the_corner.corner_type() == FilletCornerType::NByNConcave {
                // p3DCurve is an SmBSplineCurve* (its virtuals dispatch on the curve)
                let c3 = curve_3d
                    .as_ref()
                    .filter(|c| b_spline_base(c).is_some())
                    .ok_or_else(|| broken_link(OP, LIFT_NOT_BSPLINE))?;
                // Test and see if this edge intersects with the original corner
                if the_corner.test_rail_rail_interpolation_curve(k, target, c3)? {
                    // Corner vertex is on the opposite side of the curve
                    let solver_of_single_geom =
                        |fb: &Self, fv: VertexId| -> Result<FilletSolverId> {
                            let geoms = fb.vertex_fillet_geoms(fv)?;
                            let [g] = *geoms.as_slice() else {
                                return Err(invalid_set_up(OP, FilletSetUp::VertexGeoms));
                            };
                            let id = fb.geom_solver_id(g, OP)?;
                            solvers.solver(id, OP)?;
                            Ok(id)
                        };
                    let si1 = solver_of_single_geom(self, start_fv)?;
                    let si2 = solver_of_single_geom(self, end_fv)?;

                    // Re-compute UV-curve
                    let uv = uv_curve
                        .as_ref()
                        .ok_or_else(|| broken_link(OP, NO_UV_CURVE))?;
                    let ivl = uv.natural_interval();
                    let pv = uv.evaluate(k, ivl.min(), 1, true, true)?;
                    let start_uv_pnt = pv
                        .first()
                        .copied()
                        .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
                    let start_uv_vec = pv
                        .get(1)
                        .copied()
                        .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
                    let pv = uv.evaluate(k, ivl.max(), 1, true, true)?;
                    let end_uv_pnt = pv
                        .first()
                        .copied()
                        .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
                    let end_uv_vec = -pv
                        .get(1)
                        .copied()
                        .ok_or_else(|| defect(OP, SHORT_EVALUATION))?;
                    let corner_vertex = corners
                        .corner(corner)?
                        .filleted_vertex()
                        .ok_or_else(|| missing_set_up(OP, FilletSetUp::CornerVertex))?;
                    // WR-300 (the fork's tangency-labs/smlib@465b62b): the rails' meeting
                    // point holds the radii only at a corner calculated as constant radius.
                    let hold_end_radii = the_corner.is_calc_as_const_rad();
                    let new_uv = solvers.cubic(si1, si2, OP, |s1, s2| {
                        create_cubic_rail_rail_interpolant(
                            k,
                            target,
                            s1,
                            s2,
                            face,
                            corner_vertex,
                            start_uv_pnt,
                            start_uv_vec,
                            end_uv_pnt,
                            end_uv_vec,
                            0.3,
                            hold_end_radii,
                        )
                    })?;
                    let new_uv = Curve::from(new_uv);
                    // Lift the UV-curve (on the face's surface again; the lift reads the
                    // surface's own continuities and makes no cache, where upstream's
                    // reuses the cache its surface keeps unless the face was marked
                    // modified)
                    let lifted = face_srf.lift_curve(
                        k,
                        &uv_domain,
                        &new_uv,
                        &new_uv.natural_interval(),
                        approx_tol3d(k, tol),
                        false,
                    )?;
                    curve_3d = Some(lifted.curve);
                    uv_curve = Some(new_uv);
                    self.fillet_edge_mut(e)?
                        .set_status(FilStatus::CubicRailRailInterpolate);
                }
            }
        }

        // set p3DCurve as this FilletEdge's geometry (side effect: the edge uses' UV
        // trim curves go), then the mate edge use's UV curve
        let curve_3d = curve_3d.ok_or_else(|| broken_link(OP, NO_CURVE_3D))?;
        set_edge_curve(self.brep_mut(), e, Some(curve_3d))?;
        let mate_eu = primary_edgeuse(self.brep(), e)?
            .and_then(|p| eu1::mate(self.brep(), p).ok().flatten())
            .ok_or_else(|| missing_set_up(OP, FilletSetUp::PrimaryEdgeUseMate))?;
        self.set_edgeuse_uv_curve(mate_eu, uv_curve, true, true)?;
        Ok(())
    }

    /// `SmFilletEdge::UpdateSplitFace(pOrigFace, pNewFace)`: when the edge's original
    /// face is `orig_face` (which was split, making `new_face`), records the split:
    /// the new face becomes the original face (and the old one a split face) when
    /// `ShouldSwapFaces` says so, else the new face is a split face.
    ///
    /// # Errors
    ///
    /// [`SolidError::NotFound`] when `e` is not a fillet edge; `SM_ERR_NULL_POINTER`
    /// for a `NULL` face (upstream's `ShouldSwapFaces` dereferences both); those of
    /// `ShouldSwapFaces` (`target` holds the faces, `corners` resolves the edge's
    /// corner).
    fn update_edge_split_face(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
    ) -> Result<()> {
        self.update_edge_split_face_apart_from(
            k,
            e,
            orig_face,
            new_face,
            target,
            corners,
            SplitHints::default(),
        )
    }

    /// [`Self::update_edge_split_face`] with a proved box holding the split-off face:
    /// a rail apart from it stays on its original face without classifying a point.
    /// A saving only; not upstream (#2811).
    fn update_edge_split_face_apart_from(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        orig_face: Option<FaceId>,
        new_face: Option<FaceId>,
        target: &mut Brep,
        corners: &[FilletCorner],
        split: SplitHints<'_>,
    ) -> Result<()> {
        let rail_face = self.fillet_edge(e)?.original_face();
        if rail_face == orig_face {
            // This FilletEdge was in the Face that got split.
            // a NULL face has no id here (sm_ClassifyFacePoint would dereference it)
            let (Some(orig), Some(new)) = (orig_face, new_face) else {
                return Err(SolidError::blend(OP_SPLIT, BlendFailure::SplitFaceNotGiven));
            };
            let swap =
                self.should_swap_faces_apart_from(k, e, orig, new, target, corners, split)?;
            if swap {
                let fe = self.fillet_edge_mut(e)?;
                fe.set_original_face(Some(new));
                fe.add_split_face(orig); // pOrigFace is now a Split Face.
            } else {
                self.fillet_edge_mut(e)?.add_split_face(new);
            }
        }
        Ok(())
    }
}

/// `sm_FindStepoffUV(pFilSolver, dParam, dStepoffDist, sUVs)` over a base
/// [`FilletSolver`]: for each of its edge uses, the step-off point dropped onto the
/// edge use's face.
fn find_stepoff_uv(
    k: &Kernel,
    target: &mut Brep,
    fs: &FilletSolver,
    curve_param: f64,
    stepoff_dist: f64,
) -> Result<[Point2; 2]> {
    super::p1::find_stepoff_uv(k, target, &as_assisted(fs), curve_param, stepoff_dist)
}
