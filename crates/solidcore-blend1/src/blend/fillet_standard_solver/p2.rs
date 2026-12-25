// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_standard_solver::p2` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::edge_support::FanParameter;
use crate::blend::fillet_custom_solver::face_owner;
use crate::blend::fillet_custom_solver::offset_compute_inward_vector;
use crate::blend::fillet_custom_solver::offset_evaluate_1st;
use crate::blend::fillet_custom_solver::offset_evaluate_2nd;
use crate::blend::fillet_custom_solver::offset_evaluate_point;
use crate::blend::fillet_custom_solver::offset_local_point_solve;
use crate::blend::fillet_custom_solver::surface_global_point_solve;
use crate::blend::fillet_custom_solver::unique_surface_foot;
use crate::blend::fillet_custom_solver::InitialValues;
use crate::blend::fillet_custom_solver::JacobianLoad;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_custom_solver::SurfaceId;
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_law::RoundSection;
use crate::blend::fillet_solver::p1::seam_periods;
use crate::blend::fillet_solver::p1::wrap_closed_directions;
use crate::blend::fillet_solver::p1::OffsetSurfaceSlot;
use crate::blend::fillet_solver::p1::SeamDomain;
use crate::blend::fillet_solver::p3::{law_station, StepSolveOutcome};
use crate::blend::fillet_standard_solver::p1::BoundaryTrimmingType;
use crate::blend::fillet_standard_solver::p1::CircularCrossSectionFsg;
use crate::blend::fillet_standard_solver::p1::DistanceInitialValues;
use crate::blend::fillet_standard_solver::p1::FilletLaw;
use crate::blend::fillet_standard_solver::p1::FilletLawKind;
use crate::blend::fillet_standard_solver::p1::FilletSolverType;
use crate::blend::fillet_standard_solver::p1::JacobianSurfaces;
use crate::blend::fillet_standard_solver::p1::CONSTANT_RADIUS_ASSISTED_FS_TYPE;
use crate::blend::fillet_standard_solver::p1::CURVE_BASED_FS_TYPE;
use crate::blend::fillet_standard_solver::p1::FIRST_PARTIALS;
use crate::blend::law_corners::{ArcApproximation, LawCornerPieces};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::trace::defect;
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure, TraceFailure};
use crate::error::{ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd, NdSolution};
use crate::geom::matrix::Matrix;
use crate::geom::vector2d::Point2;
use crate::intersect::adv_surface_intersector::NoSurfaceHandle;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::intersect::surface_intersector::p4::LawIntersectionOptions;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::{closed_turn, SS_UNKNOWN};
use crate::surface::surface::p3::{out_of_bounds_enabled, set_out_of_bounds_enabled};
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as edgeuse;
use crate::topology::edgeuse::p3 as edgeuse_p3;
use crate::topology::face::p2 as face;
use crate::topology::{edge, vertexuse, Brep, EdgeuseId, ObjectHandle, VertexuseId};

const OP: &str = "blend::fillet_standard_solver::p2";
pub const OP_CR_INIT: &str = "blend::fillet_standard_solver::p2::constant_radius_load_initial_values";
pub const OP_GUESS: &str = "blend::fillet_standard_solver::p2::GuessSphereSolve::evaluate";
pub const OP_PLANE: &str =
    "blend::fillet_standard_solver::p2::ConstantRadiusAssistedFs::point_on_plane_solve";
pub const OP_CD_CTOR: &str = "blend::fillet_standard_solver::p2::ConstantDistanceFs::from_edgeuse";
pub const OP_VR_CTOR: &str = "blend::fillet_standard_solver::p2::VariableRadiusFs::new";
pub const OP_VR_JAC: &str = "blend::fillet_standard_solver::p2::VariableRadiusFs::load_jacobian";
pub const OP_VR_INIT: &str = "blend::fillet_standard_solver::p2::VariableRadiusFs::load_initial_values";
pub const OP_VR_RECALC: &str =
    "blend::fillet_standard_solver::p2::VariableRadiusFs::re_calc_fillet_geom";
pub const OP_SS_CALC: &str = "blend::fillet_standard_solver::p2::SurfaceSurfaceFs::calc_fillet_geom";

// ---- shared helpers -----------------------------------------------------------------------

pub fn at(x: &[f64], i: usize, op: &'static str) -> Result<f64> {
    x.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "array index out of range"))
}

pub fn put(f: &mut [f64], i: usize, v: f64, op: &'static str) -> Result<()> {
    let slot = f
        .get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(op, "rF index out of range"))?;
    *slot = v;
    Ok(())
}

pub fn put_j(j: &mut Matrix, row: usize, col: usize, v: f64, op: &'static str) -> Result<()> {
    j.set_at(row, col, v)
        .map_err(|_| SolidError::invalid_input(op, "Jacobian index out of range"))
}

pub fn plus(a: usize, b: usize, op: &'static str) -> Result<usize> {
    a.checked_add(b)
        .ok_or_else(|| SolidError::invalid_input(op, "index overflow"))
}

pub fn minus(a: usize, b: usize, op: &'static str) -> Result<usize> {
    a.checked_sub(b)
        .ok_or_else(|| SolidError::invalid_input(op, "index underflow"))
}

pub fn interval_at<'a>(ivls: &'a mut ExtentNd, i: usize, op: &'static str) -> Result<&'a mut Extent1d> {
    ivls.get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(op, "rIntervals index out of range"))
}

/// The variable radius solver's stations on a closed edge (its curve ends where it starts),
/// their t (`user_doubles[0]`) unwrapped along the loop; `None` where the edge is open or no t
/// moves. Each station's t is its foot on the edge's curve, and the station that closes the
/// loop, at the point where the curve both starts and ends, takes the curve's first parameter
/// rather than its last: sorted by t, the loop's last station came first, the round's
/// stations stopped short of its end, and `Build` seeded its stations from feet a loop apart
/// (a variable round of a cylinder's rim failed, #18542). In the trace's order (the stations'
/// curve parameter) each t is moved by whole loops to within half a loop of the one before,
/// and all of them then by whole loops to put their middle within the curve's interval.
fn closed_loop_ts(
    leader: &BSplineCurve,
    points: &[TsectPnt],
    tol: f64,
) -> Result<Option<Vec<TsectPnt>>> {
    let whole = leader.natural_interval();
    let period = whole.length();
    if !(period > 0.0 && period.is_finite()) || points.len() < 2 {
        return Ok(None);
    }
    let start = leader.evaluate_point(whole.min())?;
    let end = leader.evaluate_point(whole.max())?;
    if start.distance(end) > tol {
        return Ok(None);
    }
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&i, &j| {
        let cp = |i: usize| points.get(i).map_or(f64::NAN, |p| p.curve_parameter);
        cp(i).total_cmp(&cp(j))
    });
    let mut out = points.to_vec();
    let mut prev: Option<f64> = None;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &i in &order {
        let Some(slot) = out.get_mut(i).and_then(|p| p.user_doubles.first_mut()) else {
            continue;
        };
        if !slot.is_finite() {
            continue;
        }
        if let Some(p) = prev {
            *slot += ((p - *slot) / period).round() * period;
        }
        prev = Some(*slot);
        lo = lo.min(*slot);
        hi = hi.max(*slot);
    }
    // (the stations' middle within the curve's interval: a whole loop's stations then start
    // at its first parameter, one piece's lie on its own part of the loop)
    let shift = if lo.is_finite() && hi.is_finite() {
        let mid = 0.5 * (lo + hi);
        let within = 0.5 * (whole.min() + whole.max());
        ((within - mid) / period).round() * period
    } else {
        0.0
    };
    let mut moved = false;
    for (p, q) in out.iter_mut().zip(points) {
        if let (Some(t), Some(&t0)) = (p.user_doubles.first_mut(), q.user_doubles.first()) {
            if t.is_finite() {
                *t += shift;
                moved |= *t != t0;
            }
        }
    }
    Ok(moved.then_some(out))
}

/// Upstream `if (status != SM_SUCCESS) return SM_ERR;` after loading the equations: any
/// failure becomes `SM_ERR`, as [`SolverFailure::JacobianNotLoaded`] caused by the
/// failure; [`SolidError::Unported`] and [`SolidError::InvalidInput`] (an input upstream
/// reads out of bounds) pass through.
pub fn as_sm_err(e: SolidError, op: &'static str) -> SolidError {
    match e {
        // a certificate's work budget spent: never flattened into a status
        e if e.is_not_certified() => e,
        SolidError::Unported { .. }
        | SolidError::Cancelled { .. }
        | SolidError::OutOfFuel { .. }
        | SolidError::InvalidInput { .. }
        | SolidError::PortInvariant { .. } => e,
        _ => Failure::new(op, BlendFailure::Solver(SolverFailure::JacobianNotLoaded))
            .caused_by(e)
            .into_error(),
    }
}

/// `Evaluate1stDerivatives(uv, TRUE, TRUE, ..)` of an offset surface:
/// `EvaluateNormal(uv, TRUE, TRUE, ..)` (`SmOffsetSurface::EvaluateNormal`), keeping a
/// base extension it makes.
pub fn offset_evaluate_normal(k: &Kernel, s: &mut OffsetSurface, uv: Point2) -> Result<Vec3> {
    s.surface
        .evaluate_normal_extending(k, uv, Side::Left, Side::Left)
}

/// `SmTemporaryChangeValue<SmBoolean>(pBSpline ? pBSpline->GetOutOfBoundsEnabled() :
/// bTmp, TRUE)` on an offset's base: turns on out-of-bounds evaluation of an
/// `SmBSplineSurface` base (a B-spline surface, a plane or a surface of revolution) and
/// returns the value to restore; `None` for other kinds (upstream changes a local).
pub fn enable_base_out_of_bounds(s: &mut OffsetSurface) -> Option<bool> {
    let base = s.surface.base_surface_mut();
    let old = out_of_bounds_enabled(base)?;
    set_out_of_bounds_enabled(base, true);
    Some(old)
}

pub fn restore_base_out_of_bounds(s: &mut OffsetSurface, old: Option<bool>) {
    if let Some(old) = old {
        set_out_of_bounds_enabled(s.surface.base_surface_mut(), old);
    }
}

/// `SE(SmEdgeuse::EvaluateBinormal(dT, FALSE, rPnt, rBinVec, NULL, &rFaceuseNormal))`:
/// the binormal and face use normal of an edge use. The status is only signalled:
/// after a failure the binormal keeps its `SM_UNDEF_DOUBLE` initial value and the face
/// use normal is zero (`EvaluateBinormal` zeroes it once the edge use passed its loop
/// check) or `SM_UNDEF_DOUBLE`. Only [`SolidError::Unported`] propagates.
fn binormal(k: &Kernel, brep: &mut Brep, eu: EdgeuseId, t: f64) -> Result<(Vec3, Vec3)> {
    let options = edgeuse_p3::BinormalOptions::default();
    if let Some(r) = ignored(edgeuse_p3::evaluate_binormal(
        k, brep, eu, t, false, &options,
    ))? {
        return Ok((r.binormal, r.face_normal));
    }
    let undef = Vec3::UNDEF;
    let normal = if edgeuse::is_loop_edgeuse(brep, eu)? {
        Vec3::new(0.0, 0.0, 0.0)
    } else {
        undef
    };
    Ok((undef, normal))
}

/// `pEdgeuse->GetLoopuse()->GetFaceuse()->GetOrientation() == SM_OT_OPPOSITE`.
fn faceuse_opposite(brep: &Brep, eu: EdgeuseId, op: &'static str) -> Result<bool> {
    let fu = edgeuse::faceuse(brep, eu)?
        .ok_or_else(|| SolidError::invalid_input(op, "edge use without face use"))?;
    Ok(edgeuse::faceuse_orientation(brep, fu)? == OrientType::Opposite)
}

/// `pEdgeuse->GetLoopuse()->GetFaceuse()->GetFace()->GetSurface()` as the base of an
/// offset surface (the offset shares the face's surface, `m_pSurface(&rSurface)`: an
/// exact copy, owner kept, without the copy constructor's knot fix-up).
pub fn face_base(brep: &Brep, eu: EdgeuseId, op: &'static str) -> Result<(Surface, SurfaceId)> {
    let f = edgeuse::face(brep, eu)?
        .ok_or_else(|| SolidError::invalid_input(op, "edge use without face"))?;
    let s = face::surface(brep, f)?
        .ok_or_else(|| SolidError::invalid_input(op, "face without surface"))?;
    Ok((s.clone_for_evaluation()?, SurfaceId::Face(f)))
}

/// The edge-use part of the `SmConstantDistanceFS` and `SmVariableRadiusFS`
/// constructors: the radial, the edge and its interval, the binormals at the middle of
/// the edge and the face use normals (negated for opposite face uses).
pub struct EdgeuseFrame {
    pub radial: Option<EdgeuseId>,
    pub bin_vec: Vec3,
    pub bin_vec2: Vec3,
    pub faceuse_normal: Vec3,
    pub faceuse_normal2: Vec3,
}

pub fn edgeuse_frame(
    k: &Kernel,
    brep: &mut Brep,
    eu: EdgeuseId,
    op: &'static str,
) -> Result<EdgeuseFrame> {
    let radial = edgeuse::radial(brep, eu)?;
    let e = edgeuse::edge(brep, eu)?
        .ok_or_else(|| SolidError::invalid_input(op, "edge use without edge"))?;
    let interval = edge::interval(brep, e)?;
    let eu1 = radial.ok_or_else(|| SolidError::invalid_input(op, "edge use without radial"))?;
    let t = interval.evaluate(0.5);
    let (bin_vec, mut faceuse_normal) = binormal(k, brep, eu, t)?;
    let (bin_vec2, mut faceuse_normal2) = binormal(k, brep, eu1, t)?;
    if faceuse_opposite(brep, eu, op)? {
        faceuse_normal = -faceuse_normal;
    }
    if faceuse_opposite(brep, eu1, op)? {
        faceuse_normal2 = -faceuse_normal2;
    }
    Ok(EdgeuseFrame {
        radial,
        bin_vec,
        bin_vec2,
        faceuse_normal,
        faceuse_normal2,
    })
}

/// `new SmOffsetSurface(d, *pSurface)` with `SetAllowExtension(TRUE)`.
pub fn extending_offset(k: &Kernel, d: f64, base: (Surface, SurfaceId)) -> Result<OffsetSurface> {
    let (s, id) = base;
    let mut off = OffsetSurface::new(k, d, s, id, SS_UNKNOWN)?;
    off.set_allow_extension(true);
    Ok(off)
}

/// `m_pSurfaces[0..2]` of a solver as the constructors set them: two distinct
/// `SmOffsetSurface` objects (keys 0 and 1).
pub fn rail_slots(s0: OffsetSurface, s1: OffsetSurface) -> [Option<OffsetSurfaceSlot>; 2] {
    [
        Some(OffsetSurfaceSlot {
            key: 0,
            surface: s0,
        }),
        Some(OffsetSurfaceSlot {
            key: 1,
            surface: s1,
        }),
    ]
}

/// One direction of the extended `domain` of an offset continued as itself, on its closed
/// turn `closed` (`closed_turn`, wrapping there when `wraps`): the interval the rail-end solve
/// takes and whether it wraps. Where the extension spans the closed turn, the closed turn,
/// wrapped as it says; otherwise the extension cut to the closed turn, not wrapped: the
/// extension names each of its points once, and a turn wider than it reaches round to the far
/// side of the circle.
pub fn within_closed_turn(domain: Extent1d, closed: Extent1d, wraps: bool) -> (Extent1d, bool) {
    let slack = EFF_ZERO * (1.0 + closed.length().abs());
    if domain.min() <= closed.min() + slack && domain.max() >= closed.max() - slack {
        return (closed, wraps);
    }
    (domain.intersect(&closed).unwrap_or(domain), false)
}

/// The first guess of `pnt`'s foot on an edge support (an offset over the pipe, whose fan runs
/// along the `fan` parameter): the pipe's point nearest `pnt` along the edge, at the middle of the
/// fan. `None` for a surface that is no edge support (`fan` `None`), or where the pipe's drop fails.
pub fn edge_support_guess(
    k: &Kernel,
    base: &Surface,
    fan: Option<FanParameter>,
    pnt: Point3,
) -> Result<Option<Point2>> {
    let Some(fan) = fan else {
        return Ok(None);
    };
    let crate::surface::surface::SurfaceKind::OffsetSurface(off) = base.kind() else {
        return Ok(None);
    };
    let domain = base.natural_uv_domain_with_nurb(k)?;
    let mid = Point2::new(
        0.5 * (domain.min().x + domain.max().x),
        0.5 * (domain.min().y + domain.max().y),
    );
    let pipe = off.base_surface();
    let dropped = pipe.drop_point::<crate::surface::surface::p4::NoObject>(
        k,
        pnt,
        &domain,
        &crate::surface::surface::p5::DropPointOptions::default(),
    )?;
    if !dropped.success {
        return Ok(None);
    }
    let mut g = dropped.result_uv;
    match fan {
        FanParameter::V => g.y = mid.y,
        FanParameter::U => g.x = mid.x,
    }
    Ok(Some(g))
}

/// `SmLocalSolveNd(sEvalFun, &sIntervals, &sPeriodicities)` set up as both plane
/// solves do: desired accuracy `SM_EFF_ZERO_SQ`, at most 8 total boundary hits, 30
/// iterations.
pub fn plane_local_solver<'a, E: EvalNFunctions + ?Sized>(
    eval: &'a mut E,
    intervals: &'a ExtentNd,
    periodicities: &'a [bool],
) -> LocalSolveNd<'a, E> {
    let mut ls = LocalSolveNd::new(eval, Some(intervals), Some(periodicities));
    ls.set_desired_accuracy(EFF_ZERO_SQ);
    ls.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 8);
    ls.set_maximum_iterations(30);
    ls
}

/// The solver intervals of both plane solves: `GetJacobianSize()` intervals, the first
/// four the two UV domains.
pub fn plane_intervals(size: usize, d1: &Extent2d, d2: &Extent2d) -> Result<ExtentNd> {
    let mut ivls = ExtentNd::new(size);
    let values = [
        Extent1d::from_min_max(d1.min().x, d1.max().x),
        Extent1d::from_min_max(d1.min().y, d1.max().y),
        Extent1d::from_min_max(d2.min().x, d2.max().x),
        Extent1d::from_min_max(d2.min().y, d2.max().y),
    ];
    for (i, v) in values.into_iter().enumerate() {
        *interval_at(&mut ivls, i, OP)? = v;
    }
    Ok(ivls)
}

/// The UV points (and user doubles) of a found plane solution.
pub fn store_plane_solution(
    t: &mut TsectPnt,
    sol: &[f64],
    surf1_index: usize,
    surf2_index: usize,
    op: &'static str,
) -> Result<()> {
    *t.uv_pos_mut(SrfIndex::First) = Point2::new(
        at(sol, surf1_index, op)?,
        at(sol, plus(surf1_index, 1, op)?, op)?,
    );
    *t.uv_pos_mut(SrfIndex::Second) = Point2::new(
        at(sol, surf2_index, op)?,
        at(sol, plus(surf2_index, 1, op)?, op)?,
    );
    for i in 4..sol.len() {
        let slot = t
            .user_doubles
            .get_mut(i - 4)
            .ok_or_else(|| SolidError::invalid_input(op, "m_adUserDoubles index out of range"))?;
        *slot = at(sol, i, op)?;
    }
    Ok(())
}

// ---- SmVariableRadiusFS -----------------------------------------------------------------------

/// `if (m_pOriginal->GetDegree() > 1)`: `SE(m_pOriginal->Length(m_vLawInterval,
/// dThisApproxTol3d * 10, dEdgeArcLength))` (a failure leaves `0.0`) and
/// `rFilletLaw.SetEdgeArcLength(dEdgeArcLength)`.
///
/// Not upstream (T-5031): the law is then taken to run along the curve's arc length
/// ([`FilletLaw::along_arc_length`]), so a law linear from one radius to another is linear
/// along the edge's length on every curve, not only where its parameter runs with its length
/// (a line, which keeps the law as it is). A law of one radius (a linear law with equal ends,
/// a B-spline law whose control radii are one) reads the same everywhere and is kept. Only an
/// edge's law is taken so (`reverse` its orientation); a law over a centre curve (`None`, a
/// corner's) keeps the curve's parameter.
pub fn set_law_arc_length(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    approx_tol_3d: f64,
    law: &mut FilletLaw,
    reverse: Option<bool>,
) -> Result<()> {
    if curve.degree()? > 1 {
        let accuracy = approx_tol_3d * 10.0;
        let edge_arc_length = ignored(curve.length(k, interval, accuracy))?.unwrap_or(0.0);
        law.edge_arc_length = edge_arc_length;
    }
    let constant = match &law.kind {
        FilletLawKind::Linear {
            start_radius,
            end_radius,
        } => start_radius == end_radius,
        FilletLawKind::BSpline { law_curve, .. } => law_curve
            .control_points()
            .ok()
            .and_then(|cps| {
                cps.first().map(|first| {
                    cps.iter()
                        .all(|c| c.x == first.x && c.w.to_bits() == first.w.to_bits())
                })
            })
            .unwrap_or(false),
        FilletLawKind::Base => true,
    };
    if let (false, Some(reverse)) = (constant, reverse) {
        if let Some(along) = law.along_arc_length(k, curve, interval, reverse, LAW_RUN_ON)? {
            *law = along;
        }
    }
    Ok(())
}

/// How far past each end of its edge, as a share of the edge's interval, the law of
/// [`set_law_arc_length`] follows the curve's continuation: as far as the trace's run-on
/// reaches (the solver's extension factor, at most a half).
const LAW_RUN_ON: f64 = 0.5;

/// The number of spans [`VariableRadiusFs::cap_run_on`] measures the edge's turn over.
pub const TURN_SPANS: usize = 64;

/// The turn (radians) above which [`VariableRadiusFs::cap_run_on`] takes an edge as curved.
pub const TURN_TOL: f64 = 1.0e-9;

/// How much of the way to a radius of 0 a falling law runs on past a curved edge's end
/// ([`VariableRadiusFs::cap_run_on`]).
pub const LAW_RUN_ON_SHARE: f64 = 0.9;

pub fn at3(v: &[Vec3], i: usize, op: &'static str) -> Result<Vec3> {
    v.get(i)
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "evaluation shorter than requested"))
}

// ---- surface generators -------------------------------------------------------------------------

impl CircularCrossSectionFsg {
    /// `SmCircularCrossSectionFSG::CreateSurface(rFilletSolver, pCenterLine,
    /// pRail1Curve, pRail2Curve, crFilletPoints, pSurf1, pUV1, pSurf2, pUV2,
    /// rpFilletSurface)`: [`CircularCrossSectionFsg::create_surface_from_curves`] at the
    /// solver's tolerance, without `G1` continuity (upstream keeps it off for every
    /// solver type). The fillet points and surfaces are not used. A variable-radius or
    /// constant-distance solver's sections are the balls' touch circles
    /// ([`CircularCrossSectionFsg::create_surface_from_curves_of_balls`]; WR-685).
    ///
    /// # Errors
    ///
    /// Those of [`CircularCrossSectionFsg::create_surface_from_curves`].
    pub fn create_surface(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        solver_type: FilletSolverType,
        center_line: &mut BSplineCurve,
        rail1: &mut BSplineCurve,
        rail2: &mut BSplineCurve,
    ) -> Result<BSplineSurface> {
        // The fork's `SmGnSectionFSG::CircleSurface` (WR-685, f2ec002): the solvers whose
        // ball changes its radius along the round (a radius law, or a constant chord
        // between faces whose angle changes); the others' balls touch the round along
        // their great circles.
        self.create_surface_of_sections(
            k,
            approx_tol_3d,
            solver_type.ball_radius_varies(),
            center_line,
            rail1,
            rail2,
        )
    }

    /// [`CircularCrossSectionFsg::create_surface`] with each section the circle along which
    /// a ball whose radius varies touches the balls' envelope (`ball_radius_varies`), or
    /// else the circle about the centre through both rails: a ball's great circle, and for
    /// a round square to its edge ([`RoundSection::SquareToEdge`]) the circle in the
    /// station's plane, where the centre and both rails lie.
    ///
    /// # Errors
    ///
    /// Those of [`CircularCrossSectionFsg::create_surface_from_curves`].
    pub fn create_surface_of_sections(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        ball_radius_varies: bool,
        center_line: &mut BSplineCurve,
        rail1: &mut BSplineCurve,
        rail2: &mut BSplineCurve,
    ) -> Result<BSplineSurface> {
        let need_g1_continuity = false;
        // (SM_FS_CONST_RADIUS: "bNeedG1Continuity = TRUE; // fix it later" is commented
        // out upstream)
        // the centre line is a plain SmBSplineCurve here, so its virtuals are the
        // B-spline ones
        let mut cl = Curve::from(core::mem::take(center_line));
        let r = self.create_surface_from_curves_of_balls(
            k,
            &mut cl,
            rail1,
            rail2,
            approx_tol_3d,
            need_g1_continuity,
            ball_radius_varies,
        );
        let CurveKind::BSpline(b) = cl.into_kind() else {
            return Err(SolidError::invalid_input(
                "blend::fillet_standard_solver::p2::CircularCrossSectionFsg::create_surface",
                "the centre line changed kind",
            ));
        };
        *center_line = b;
        r
    }
    /// Refines a circular skin at a collapsed end until its full fitting domain
    /// meets the radius tolerance about the traced centre line. Knot insertion
    /// leaves the input rails' geometry unchanged. A trial is installed only
    /// after it passes the bound. If refinement cannot prove the bound, the
    /// ordinary skin and its matching rails remain in place.
    pub fn create_radius_checked_skin(
        &self,
        k: &Kernel,
        tolerance: f64,
        radius: f64,
        centre: &mut BSplineCurve,
        rails: [&mut BSplineCurve; 2],
    ) -> Result<BSplineSurface> {
        use crate::blend::fillet_intersector::round_within_radius;
        const FIT: &str = "blend::fillet_standard_solver::p2::create_radius_checked_skin";
        let [left, right] = rails;
        let trial = |cl: &mut BSplineCurve, a: &mut BSplineCurve, b: &mut BSplineCurve| {
            self.create_surface(k, tolerance, FilletSolverType::ConstRadius, cl, a, b)
        };
        let span = left.natural_interval();
        let collapsed = !self.approximate_arcs
            && !self.mirror
            && !self.complement
            && [span.min(), span.max()].into_iter().any(|t| {
                left.evaluate_point(t)
                    .ok()
                    .zip(right.evaluate_point(t).ok())
                    .is_some_and(|(a, b)| a.distance(b) < tolerance)
            });
        if !collapsed {
            return trial(centre, left, right);
        }
        // Start each fit from the same curves, before the skin synchronizes
        // knots or moves a shared endpoint.
        let [source, a, b] = [centre.copy(), left.copy(), right.copy()];
        let original = trial(centre, left, right)?;
        let radius_check = |skin: &BSplineSurface, cl: &BSplineCurve| match round_within_radius(
            k, skin, cl, radius, tolerance,
        ) {
            Ok(within) => Ok(Some(within)),
            Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => Err(e),
            Err(_) => Ok(None),
        };
        if radius_check(&original, centre)? == Some(true) {
            return Ok(original);
        }
        for parts in [2_u32, 4] {
            k.check_cancelled(FIT)?;
            let refit = || -> Result<_> {
                let mut cl = source.copy();
                let [mut a, mut b] = [a.copy(), b.copy()];
                for rail in [&mut a, &mut b] {
                    let (knots, _) = rail.knots(None)?;
                    for pair in knots.windows(2) {
                        let [first, last] = *pair else {
                            continue;
                        };
                        for i in 1..parts {
                            let t = first + (last - first) * f64::from(i) / f64::from(parts);
                            if t > first && t < last {
                                rail.insert_one_knot(t, 1)?;
                            }
                        }
                    }
                }
                let skin = trial(&mut cl, &mut a, &mut b)?;
                Ok((skin, cl, a, b))
            };
            match refit() {
                Ok((skin, cl, a, b)) => {
                    if radius_check(&skin, &cl)? == Some(true) {
                        *centre = cl;
                        *left = a;
                        *right = b;
                        return Ok(skin);
                    }
                }
                Err(e @ (SolidError::Cancelled { .. } | SolidError::OutOfFuel { .. })) => {
                    return Err(e)
                }
                _ => {}
            }
        }
        k.check_cancelled(FIT)?;
        Ok(original)
    }
}

/// What [`CircularCrossSectionFsg::piecewise_surface`] needs to build each piece of a
/// round whose law has corners by its definition (not the fork's, #430): the solver's
/// stations, the faces the ball rolls on, the rails' uv curves on them (rebuilt with the
/// rails where the pieces are definitions) and what the generator reads off the solver.
pub struct PieceDefinitionInputs<'a> {
    /// The solver's stations, each at its rail parameter (`curve_parameter`) and its law
    /// parameter (the first user double).
    pub points: &'a [TsectPnt],
    /// The two faces the ball rolls on.
    pub surfaces: [&'a Surface; 2],
    /// The rails' uv curves on them.
    pub uv: [&'a mut BSplineCurve; 2],
    /// What the generator reads off the solver.
    pub ball: &'a CircleBall,
}

/// The pieces of a round whose law has corners built by their definitions, in order, with
/// the curves each piece's definition rebuilt on its stations: the centre line, the rails
/// and their uv curves.
pub struct PieceDefinitions {
    surfaces: Vec<Surface>,
    centres: Vec<BSplineCurve>,
    rails: [Vec<BSplineCurve>; 2],
    uvs: [Vec<BSplineCurve>; 2],
}

/// Puts `piece`'s weights on `joined`'s homogeneous scale where `piece`'s u-min side
/// meets `joined`'s u-max side (#14405): one factor on every weight of `piece`, which
/// leaves it the same surface, matching the weights at the joint's two ends, where the
/// rails' pieces meet (the geometric mean of the two ends' ratios where they differ).
/// `BSplineCurve::create_by_joining` scales the rails' pieces so, and `JoinSurface`
/// averages the boundary rows as they are: unmatched, the joined row's weights are
/// neither piece's and move the spans either side of the joint off both, the rails' iso
/// curves with them. Nothing to do unless both surfaces are rational.
///
/// # Errors
///
/// `SM_ERR` for a weight at the joint's ends that is not positive.
pub fn scale_to_joint(joined: &BSplineSurface, piece: &mut BSplineSurface) -> Result<()> {
    let (Some(a), Some(b)) = (joined.gw_nurb(), piece.gw_nurb()) else {
        return Ok(());
    };
    if !(a.is_rational() && b.is_rational()) {
        return Ok(());
    }
    let ratio = |ja: usize, jb: usize| -> Result<f64> {
        let wa = a.cpt(a.n(), ja)?.w;
        let wb = b.cpt(0, jb)?.w;
        let r = wa / wb;
        if wa > 0.0 && wb > 0.0 && r.is_finite() {
            Ok(r)
        } else {
            Err(SolidError::blend_trace(
                OP_PIECEWISE,
                TraceFailure::JointWeightNotPositive {
                    joined: wa,
                    piece: wb,
                },
            ))
        }
    };
    let (r0, r1) = (ratio(0, 0)?, ratio(a.m(), b.m())?);
    let scale = if r0 == r1 {
        r0
    } else {
        crate::geom::vector3d::sqrt(r0 * r1)
    };
    if scale == 1.0 {
        return Ok(());
    }
    let nurb = piece.get_or_create_gw_nurb()?;
    for i in 0..=nurb.n() {
        for j in 0..=nurb.m() {
            let c = nurb.cpt_mut(i, j)?;
            *c = c.scale(scale);
        }
    }
    Ok(())
}

/// The joined curve of `pieces`, end to end in order (`CreateByJoining`).
fn joined_curve(mut pieces: Vec<BSplineCurve>) -> Result<BSplineCurve> {
    let mut joined = BSplineCurve::create_by_joining(&mut pieces, None)?;
    joined.set_out_of_bounds_enabled(true);
    Ok(joined)
}

impl CircularCrossSectionFsg {
    /// The fork's `SmGnSectionFSG::CircleSurface` where the centre line or a rail turns at
    /// `corners` (the first rail's interior knots where one of the three curves turns,
    /// `sm_FilletCurveCorners`; tangency-labs/smlib@6eecf04 and 5fbffc9): a skinned
    /// surface interpolates its sections smoothly, so across a turn (a corner of a
    /// variable radius) it would overshoot. The round is skinned piece by piece between
    /// the turns, each piece from copies of the three curves trimmed to its interval
    /// ([`Self::create_surface`], `CircleSurfaceFromCurves`), and the pieces joined there
    /// (`JoinSurface` in u, no knot removed: the surface turns). For a ball whose radius
    /// varies (a variable-radius or a constant-distance solver) the pieces are kept too,
    /// exact, with each corner's kind and ball ([`LawCornerPieces::classify`], 7babe17).
    ///
    /// Not the fork's (#430): with `definition`, where each piece is a round by its
    /// definition ([`Self::definition_surface`] on its own curves and stations, the law
    /// trimmed to its span, [`LawBall::span`]), the pieces are those definitions and the
    /// joined surface is their nets', each net first put on the joined surface's
    /// homogeneous scale at its joint (#14405: each net's weights are centred on 1, and
    /// `JoinSurface` averages unmatched boundary rows); the centre line, the rails and their
    /// uv curves are then the pieces' rebuilt ones joined, as a whole round's definition
    /// rebuilds them.
    ///
    /// # Errors
    ///
    /// Those of `Trim`, the pieces' skin or definitions, `JoinSurface`, `CreateByJoining`
    /// and the classification.
    #[allow(clippy::too_many_arguments)]
    pub fn piecewise_surface(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        solver_type: FilletSolverType,
        center_line: &mut BSplineCurve,
        rail1: &mut BSplineCurve,
        rail2: &mut BSplineCurve,
        corners: &[f64],
        definition: Option<PieceDefinitionInputs<'_>>,
    ) -> Result<(BSplineSurface, Option<LawCornerPieces>)> {
        use crate::nurbs::b_spline_curve_n_lib::TrimMode;
        use crate::nurbs::b_spline_surface::SurfParamType;
        // (a round square to its edge: its sections are the circles in the stations' planes)
        let ball_radius_varies = matches!(
            solver_type,
            FilletSolverType::VariableRadius | FilletSolverType::ConstDist
        ) && !definition.as_ref().is_some_and(|d| d.ball.square_to_edge());
        let ivl = rail1.natural_interval();
        let mut ends = vec![ivl.min()];
        ends.extend_from_slice(corners);
        ends.push(ivl.max());
        let mut definition = definition;
        let defined = match definition.as_mut() {
            Some(d) if ball_radius_varies => self.piece_definitions(
                k,
                approx_tol_3d,
                solver_type,
                [&*center_line, &*rail1, &*rail2],
                &ends,
                d,
            )?,
            _ => None,
        };
        let mut joined: Option<BSplineSurface> = None;
        let mut pieces = Vec::new();
        let mut joined_ends = Vec::new();
        for (i, span) in ends.windows(2).enumerate() {
            let [from, to] = *span else {
                continue;
            };
            // the piece: its definition (on its net), else its skin
            let (mut net, piece) =
                if let Some(surface) = defined.as_ref().and_then(|d| d.surfaces.get(i)) {
                    let crate::surface::surface::SurfaceKind::ProceduralBlend(pb) = surface.kind()
                    else {
                        return Err(defect(OP_PIECEWISE, PIECE_IS_PROCEDURAL_BLEND));
                    };
                    let mut net = pb.net().copy();
                    // each definition's net is on its own homogeneous scale (its section's
                    // weights centred on 1): the joined surface's, at their joint
                    if let Some(j) = joined.as_ref() {
                        scale_to_joint(j, &mut net)?;
                    }
                    (net, surface.clone())
                } else {
                    let mut trimmed = [center_line.copy(), rail1.copy(), rail2.copy()];
                    for curve in &mut trimmed {
                        let mut interval = Extent1d::from_min_max(from, to);
                        curve.trim(k, &mut interval, TrimMode::Notify)?;
                    }
                    let [mut cl, mut r1, mut r2] = trimmed;
                    let skin = self.create_surface_of_sections(
                        k,
                        approx_tol_3d,
                        ball_radius_varies,
                        &mut cl,
                        &mut r1,
                        &mut r2,
                    )?;
                    let piece = Surface::from(skin.copy());
                    (skin, piece)
                };
            if ball_radius_varies {
                pieces.push(piece);
            }
            // join the piece on at its u-min side; no knot removal there, the surface turns
            let next = match joined.as_mut() {
                None => net,
                Some(j) => j.join_surface(&mut net, SurfParamType::U, 0.0)?,
            };
            if ball_radius_varies {
                joined_ends.push(next.natural_uv_domain().max().x);
            }
            joined = Some(next);
        }
        let joined = joined.ok_or_else(|| defect(OP_PIECEWISE, PIECES_JOINED))?;
        let kept = if ball_radius_varies {
            Some(LawCornerPieces::classify(
                k,
                center_line,
                rail1,
                &ends,
                pieces,
                joined_ends,
                approx_tol_3d,
                ArcApproximation {
                    approximate_arcs: self.approximate_arcs,
                    tol_percent_radius: self.tol_percent_radius,
                },
            )?)
        } else {
            None
        };
        // the curves the definitions were built on, joined, as a whole round's definition
        // replaces them
        if let (Some(d), Some(inputs)) = (defined, definition) {
            let PieceDefinitions {
                centres,
                rails: [r1, r2],
                uvs: [u1, u2],
                ..
            } = d;
            let [uv1, uv2] = inputs.uv;
            *center_line = joined_curve(centres)?;
            *rail1 = joined_curve(r1)?;
            *rail2 = joined_curve(r2)?;
            *uv1 = joined_curve(u1)?;
            *uv2 = joined_curve(u2)?;
        }
        Ok((joined, kept))
    }

    /// Each piece of a round whose law has corners by its definition (not the fork's,
    /// #430): between each two of `ends` (the rails' parameters: their start, the law's
    /// corners, their end), [`Self::definition_surface`] on copies of the centre line, the
    /// rails and the uv curves trimmed there and on the solver's stations there (a corner
    /// is a station of both pieces), its law trimmed to their span. `None` where a piece is
    /// not one (its gate is a whole round's), or has fewer than two stations.
    ///
    /// # Errors
    ///
    /// Those of `Trim` and [`Self::definition_surface`].
    fn piece_definitions(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        solver_type: FilletSolverType,
        curves: [&BSplineCurve; 3],
        ends: &[f64],
        inputs: &PieceDefinitionInputs<'_>,
    ) -> Result<Option<PieceDefinitions>> {
        use crate::nurbs::b_spline_curve_n_lib::TrimMode;
        let mut out = PieceDefinitions {
            surfaces: Vec::new(),
            centres: Vec::new(),
            rails: [Vec::new(), Vec::new()],
            uvs: [Vec::new(), Vec::new()],
        };
        let [center_line, rail1, rail2] = curves;
        let [uv1, uv2] = &inputs.uv;
        // (the whole loop's stations unwrapped before they are shared out, so that each
        // piece's lie on its own part of a closed edge)
        let unwrapped = match inputs.ball.law.as_ref() {
            Some(LawBall {
                has_edgeuse: true,
                edge: Some(edge),
                ..
            }) => closed_loop_ts(edge, inputs.points, approx_tol_3d)?,
            _ => None,
        };
        let all_points = unwrapped.as_deref().unwrap_or(inputs.points);
        for span in ends.windows(2) {
            let [from, to] = *span else {
                continue;
            };
            let mut trimmed = [
                center_line.copy(),
                rail1.copy(),
                rail2.copy(),
                uv1.copy(),
                uv2.copy(),
            ];
            for curve in &mut trimmed {
                let mut interval = Extent1d::from_min_max(from, to);
                curve.trim(k, &mut interval, TrimMode::Notify)?;
            }
            let points: Vec<TsectPnt> = all_points
                .iter()
                .filter(|p| from <= p.curve_parameter && p.curve_parameter <= to)
                .cloned()
                .collect();
            // the stations' span of the law's parameter
            let mut t0 = BIG_DOUBLE;
            let mut t1 = -BIG_DOUBLE;
            for p in &points {
                let t = p.user_doubles.first().copied().unwrap_or(f64::NAN);
                t0 = if t0 < t { t0 } else { t }; // smos_Min
                t1 = if t1 > t { t1 } else { t }; // smos_Max
            }
            if points.len() < 2 || t1 <= t0 {
                return Ok(None);
            }
            let mut ball = inputs.ball.clone();
            if let Some(law) = ball.law.as_mut() {
                law.span = Some(Extent1d::from_min_max(t0, t1));
            }
            let [mut cl, mut r1, mut r2, mut u1, mut u2] = trimmed;
            let Some(surface) = self.definition_surface(
                k,
                approx_tol_3d,
                solver_type,
                &mut cl,
                [&mut r1, &mut r2],
                &points,
                inputs.surfaces,
                [&mut u1, &mut u2],
                &ball,
            )?
            else {
                return Ok(None);
            };
            out.surfaces.push(surface);
            out.centres.push(cl);
            let [rails1, rails2] = &mut out.rails;
            rails1.push(r1);
            rails2.push(r2);
            let [uvs1, uvs2] = &mut out.uvs;
            uvs1.push(u1);
            uvs2.push(u2);
        }
        Ok(Some(out))
    }
}

const OP_PIECEWISE: &str = "blend::fillet_standard_solver::p2::piecewise_surface";
/// Why a piece's definition is a procedural blend: [`CircularCrossSectionFsg::piece_definitions`]
/// keeps only what [`CircularCrossSectionFsg::definition_surface`] built, and that is
/// `build_given_ball`'s `ProceduralBlend::create` or nothing.
pub const PIECE_IS_PROCEDURAL_BLEND: &str = "a piece's definition is the procedural blend \
     `definition_surface` built for it, which builds no other kind";
/// Why [`CircularCrossSectionFsg::piecewise_surface`] joins at least one piece: its ends
/// are the first rail's two ends with the corners between, so there is at least one span,
/// and each span joins its piece or returns.
pub const PIECES_JOINED: &str = "the spans between the rail's two ends and its corners number \
     at least one, and each joins its piece";
/// Why the law curve's canonical data has a multiplicity for each knot: `GetCanonical`
/// gives the unique knots and their multiplicities as pairs.
pub const KNOT_MULTIPLICITIES: &str =
    "a B-spline curve's canonical data gives one multiplicity for each unique knot";

/// The most bisection steps a variable round's definition takes to find where its law falls
/// to the tolerance in the span of stations where it stops being positive (64: past the
/// span's rounding, where the bisection stops on its own).
const CROSSING_STEPS: usize = 64;

/// What the fork's circle generator reads off its solver for the round by its definition
/// (`SmGnSectionFSG::CircleSurface`, cc08236): a constant-radius solver's radii
/// (`static_cast<SmConstantRadiusFS *>(&rFilletSolver)->GetFilletRadius(0)`, `(1)`;
/// `None` for another class) and its angle tolerance (`GetThisAngTolRad`, the corners').
#[derive(Clone, Debug)]
pub struct CircleBall {
    /// The constant-radius solver's radii.
    pub radii: Option<[f64; 2]>,
    /// A constant-distance solver's chord (`GetDistance`; the linear generator's, #2486).
    pub chord: Option<f64>,
    /// The chamfer's sizes the solver was made for ([`FilletSolver::chamfer`]; the linear
    /// generator's, #2486).
    ///
    /// [`FilletSolver::chamfer`]: crate::blend::fillet_solver::p1::FilletSolver::chamfer
    pub chamfer: Option<crate::surface::procedural_blend::chamfer::ChamferDefinition>,
    /// Whether that chamfer keeps its edge's own offset beside a curved face
    /// ([`FilletSolver::chamfer_keeps_own_offset`]).
    ///
    /// [`FilletSolver::chamfer_keeps_own_offset`]: crate::blend::fillet_solver::p1::FilletSolver::chamfer_keeps_own_offset
    pub keeps_own_offset: bool,
    /// `GetThisAngTolRad()`.
    pub ang_tol_rad: f64,
    /// A variable-radius solver's round (`static_cast<SmVariableRadiusFS *>`, 0d43b4c;
    /// `None` for another class).
    pub law: Option<LawBall>,
}

impl CircleBall {
    /// Whether the round is a variable-radius law's built square to its edge
    /// ([`RoundSection::SquareToEdge`]): its sections are circles in the stations' planes,
    /// not the balls' touch circles.
    #[must_use]
    pub fn square_to_edge(&self) -> bool {
        self.law
            .as_ref()
            .is_some_and(|l| l.law.section == RoundSection::SquareToEdge)
    }
}

/// What the fork's circle generator reads off a variable-radius solver (0d43b4c,
/// b8e3594): whether it rounds an edge (`GetEdgeuse(0) != NULL`; a corner's variable
/// ball has none), its base curve (`SM_CAST_PTR(SmBSplineCurve, GetBaseCurve())`), and
/// its law, the law's interval and orientation.
#[derive(Clone, Debug)]
pub struct LawBall {
    /// `GetEdgeuse(0) != NULL`.
    pub has_edgeuse: bool,
    /// `SM_CAST_PTR(SmBSplineCurve, GetBaseCurve())`.
    pub edge: Option<BSplineCurve>,
    /// `GetFilletLaw()`.
    pub law: FilletLaw,
    /// `GetFilletLawInterval()`.
    pub interval: Extent1d,
    /// `GetFilletLawOrientation()`.
    pub reverse: bool,
    /// Not the fork's (#430): for one piece of a round whose law has corners
    /// ([`CircularCrossSectionFsg::piecewise_surface`]), the edge's parameters the law is
    /// trimmed to, the piece's, so that a station at a corner takes its own side's slope;
    /// `None` for a whole round.
    pub span: Option<Extent1d>,
}

/// `sm_LawInParameter` (the fork's 0d43b4c): the variable radius solver's law as a curve
/// over the edge's parameter t, the radius its x, exactly the solver's (its law curve
/// mapped by the law's interval, edge map and orientation, all affine in t; a linear law
/// as a line); `None` where the law is of another kind or an interval has no length.
///
/// # Errors
///
/// Those of the law curve's canonical data, the linear law's evaluation and
/// `CreateCanonical`.
pub fn law_in_parameter(lb: &LawBall) -> Result<Option<BSplineCurve>> {
    use crate::blend::fillet_standard_solver::p1::FilletLawKind;
    use crate::nurbs::b_spline_curve::{BSplineCurveForm, CanonicalData, KnotType};
    let ivl = lb.interval;
    let reverse = lb.reverse;
    let law = &lb.law;
    let has_lengths = ivl.length() > 0.0 && law.edge_map.length() > 0.0;
    if !has_lengths {
        return Ok(None);
    }
    // the law's parameter at t: m0 + (m1 - m0) T, T = (t - t0) / (t1 - t0), or
    // (t1 - t) / (t1 - t0) reversed
    let (t0, t1) = (ivl.min(), ivl.max());
    let (m0, m1) = (law.edge_map.min(), law.edge_map.max());
    let db = (m1 - m0) / (t1 - t0) * (if reverse { -1.0 } else { 1.0 });
    let da = if reverse {
        m0 + (m1 - m0) * t1 / (t1 - t0)
    } else {
        m0 - (m1 - m0) * t0 / (t1 - t0)
    };
    let curve = match &law.kind {
        FilletLawKind::BSpline { law_curve, .. } => {
            let c = law_curve.canonical()?;
            // the knots taken to t (t = (k - a) / b), in their order along t
            let lk = c.knots.len();
            let lc = c.control_points.len();
            let mut t_knots = Vec::new();
            let mut t_mult = Vec::new();
            for i in 0..lk {
                let kk = if db > 0.0 { i } else { lk - 1 - i };
                let (Some(&kn), Some(&m)) = (c.knots.get(kk), c.knot_multiplicities.get(kk)) else {
                    return Err(defect(OP_LAW, KNOT_MULTIPLICITIES));
                };
                t_knots.push((kn - da) / db);
                t_mult.push(m);
            }
            let mut t_cps = Vec::new();
            let mut t_wts = Vec::new();
            let rational = c.weights.len() == lc;
            // the control points in their order along t (index kk = i, or lc - 1 - i)
            let mut ordered: Vec<_> = c.control_points.iter().copied().enumerate().collect();
            let forward = db > 0.0;
            if !forward {
                ordered.reverse();
            }
            for (kk, cp) in ordered {
                t_cps.push(cp);
                if rational {
                    t_wts.push(c.weights.get(kk).copied().unwrap_or(f64::NAN));
                }
            }
            Some(BSplineCurve::create_canonical(&CanonicalData {
                dim: c.dim,
                degree: c.degree,
                control_points: &t_cps,
                form: BSplineCurveForm::Unspecified,
                knot_multiplicities: &t_mult,
                knots: &t_knots,
                knot_type: KnotType::Unspecified,
                weights: if t_wts.len() == lc {
                    Some(&t_wts)
                } else {
                    None
                },
                trim: None,
            })?)
        }
        FilletLawKind::Linear { .. } => {
            let mut l = law.clone();
            let r0 = l.evaluate(t0, &ivl, reverse)?;
            let r1 = l.evaluate(t1, &ivl, reverse)?;
            let cps = [Point3::new(r0[0], 0.0, 0.0), Point3::new(r1[0], 0.0, 0.0)];
            Some(BSplineCurve::create_canonical(&CanonicalData {
                dim: 3,
                degree: 1,
                control_points: &cps,
                form: BSplineCurveForm::Unspecified,
                knot_multiplicities: &[2, 2],
                knots: &[t0, t1],
                knot_type: KnotType::Unspecified,
                weights: None,
                trim: None,
            })?)
        }
        FilletLawKind::Base => None,
    };
    Ok(curve.map(|mut c| {
        c.set_out_of_bounds_enabled(true);
        c
    }))
}

const OP_LAW: &str = "blend::fillet_standard_solver::p2::law_in_parameter";

impl CircularCrossSectionFsg {
    /// The fork's `SmGnSectionFSG::CircleSurface` gate (cc08236, 308cc40, c596548;
    /// WR-698): a ball of one radius between faces that are NURBS surfaces is the round by
    /// its definition, the order-1 section's `Build` with the rails and uv curves
    /// replaced ([`GnSectionFsg::build_given_ball`]), unless the rails or the centre line
    /// turn at a knot (`sm_FilletCurveCorners`: the pieces are built as before), a face is
    /// not an offset of a NURBS surface (or is a blend by its definition, unless the ball is
    /// of one radius and the face a round of one radius between NURBS faces: c5b6bb7,
    /// WR-714), the circle is
    /// not exact (approximated, mirrored or the larger arc), the solver is neither a
    /// constant-radius one with one radius above the tolerance nor (0d43b4c, b8e3594) an
    /// edge's variable-radius one whose law is a B-spline or linear one, its base curve a
    /// B-spline curve and its law above the tolerance over the solver's stations (one piece
    /// of a law-cornered round, not the fork's, #430: over its stations on the edge, the
    /// piece then taking the stations on past the edge's ends while the law stays so and
    /// running on into the span where it stops, so as to reach past the end faces' cuts),
    /// the circles sweep a cylinder or revolve a torus (which
    /// stay those exact surfaces), the rails meet at an end (the section fades to a point
    /// there, which the definition takes only between supports of one height profile,
    /// [`SharedProfile`]), or the solver's rails are not the
    /// ball's feet on the two faces everywhere (a rail held on a face's boundary while the ball rolls on its edge).
    /// `None`: the round is built as before.
    ///
    /// # Errors
    ///
    /// Those of the corners, the sweep and revolve tests, the evaluations and `Build`.
    #[allow(clippy::too_many_arguments)]
    pub fn definition_surface(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        solver_type: FilletSolverType,
        center_line: &mut BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        points: &[TsectPnt],
        surfaces: [&Surface; 2],
        uv: [&mut BSplineCurve; 2],
        ball: &CircleBall,
    ) -> Result<Option<Surface>> {
        use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
        use crate::blend::fillet_section::definition_box::definition_enclosable;
        use crate::blend::fillet_section::interval::Ivl;
        use crate::blend::fillet_section::section::{
            rolled_on, ArcSection, GnLawRound, GnSectionFsg,
        };
        use crate::blend::fillet_section::shared_profile::SharedProfile;
        use crate::blend::fillet_standard_solver::touch_circle::{
            corner_angle, fillet_curve_corners,
        };
        use crate::surface::surface::SurfaceKind;
        // (not upstream: the definition is the rolling ball's; a round square to its edge
        // is the skin of its stations' circles)
        if ball.square_to_edge() {
            return Ok(None);
        }
        let [rail1, rail2] = rails;
        let corners =
            fillet_curve_corners(center_line, rail1, rail2, corner_angle(ball.ang_tol_rad))?;
        if !corners.is_empty() {
            return Ok(None);
        }
        let arcs = ArcSection {
            approximate_arcs: self.approximate_arcs,
            tol_percent_radius: self.tol_percent_radius,
            mirror: self.mirror,
            complement: self.complement,
        };
        let [s1, s2] = surfaces;
        let (SurfaceKind::OffsetSurface(o1), SurfaceKind::OffsetSurface(o2)) =
            (s1.kind(), s2.kind())
        else {
            return Ok(None);
        };
        if !arcs.is_exact_circle() {
            return Ok(None);
        }
        let rolled = [rolled_on(o1), rolled_on(o2)];
        let bases = [rolled[0].as_ref(), rolled[1].as_ref()];
        // (a face that is itself a blend by its definition takes a ball of one radius, on a
        // round of one radius between NURBS faces: the definition its certificate encloses;
        // c5b6bb7, WR-714)
        let constant_ball = solver_type == FilletSolverType::ConstRadius;
        for b in bases {
            let nurbs = match b.kind() {
                SurfaceKind::BSpline(_)
                | SurfaceKind::Plane(_)
                | SurfaceKind::SurfOfRevolution(_)
                | SurfaceKind::SurfOfExtrusion(_)
                | SurfaceKind::Cone(_)
                | SurfaceKind::Sphere(_)
                | SurfaceKind::Torus(_) => true,
                SurfaceKind::ProceduralBlend(_) => constant_ball && definition_enclosable(b),
                _ => false,
            };
            if !nurbs {
                return Ok(None);
            }
        }
        // the ball's radius: the constant radius solver's, the same for both faces; or the
        // variable radius solver's law over the edge's curve (law_in_parameter, 0d43b4c)
        let mut radius = 0.0;
        let mut law_curves: Option<(BSplineCurve, BSplineCurve, Vec<TsectPnt>, Option<Extent1d>)> =
            None;
        match (solver_type, ball.radii, ball.law.as_ref()) {
            (FilletSolverType::ConstRadius, Some([r0, r1]), _) => {
                let above_tol = r0 > approx_tol_3d;
                if !above_tol || r1 != r0 {
                    return Ok(None);
                }
                radius = r0;
            }
            // (an edge's round: a variable ball a corner rolls about its own curve stays
            // the corner's, b8e3594)
            (FilletSolverType::VariableRadius, _, Some(lb)) if lb.has_edgeuse => {
                let Some(edge) = &lb.edge else {
                    return Ok(None);
                };
                if points.len() < 2 {
                    return Ok(None);
                }
                let mut leader = edge.copy();
                // (on a closed edge the station that closes the loop is dropped on its start:
                // its t unwrapped to the loop's end)
                let unwrapped = closed_loop_ts(&leader, points, approx_tol_3d)?;
                let points = unwrapped.as_deref().unwrap_or(points);
                // The edge's curve cut to where the stations are: an unbounded line is held as a
                // NURB a million times the part's size, whose control points round at about
                // 1e-9 mm, and every move of the round's frame (its recertificate is taken in its
                // own) carries that rounding into the leader, past the round's bound. Cut, its
                // control points are of the part's size; the round is built on the cut curve.
                let station_ts = points
                    .iter()
                    .filter_map(|p| p.user_doubles.first().copied())
                    .filter(|t| t.is_finite());
                let (lo, hi) = station_ts
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), t| {
                        (lo.min(t), hi.max(t))
                    });
                let whole = leader.natural_interval();
                if lo < hi {
                    let mut cut = Extent1d::from_min_max(lo.max(whole.min()), hi.min(whole.max()));
                    if cut.length() > 0.0 && cut != whole {
                        leader.trim(
                            k,
                            &mut cut,
                            crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                        )?;
                    }
                }
                leader.set_out_of_bounds_enabled(true);
                let Some(mut law) = law_in_parameter(lb)? else {
                    return Ok(None);
                };
                // (the law's own parameters, the edge's, before any piece's cut)
                let own = law.natural_interval();
                // (one piece of a law-cornered round: the law cut at the piece's corners, so
                // carried on past them with the piece's own end spans, as past the law's own
                // ends, which the stations run beyond)
                if let Some(span) = lb.span {
                    let whole = own;
                    let mut cut = Extent1d::from_min_max(
                        span.min().max(whole.min()),
                        span.max().min(whole.max()),
                    );
                    if cut.length() <= 0.0 {
                        return Ok(None);
                    }
                    if cut != whole {
                        law.trim(
                            k,
                            &mut cut,
                            crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                        )?;
                        law.set_out_of_bounds_enabled(true);
                    }
                }
                // the solver's stations run past the edge's ends, the law continued there:
                // a ball of the law's radius exists over them only where it stays positive
                // (an enclosure of the law). A whole round, the fork's, asks it over all of
                // them. One piece of a law-cornered round (not the fork's, #430) asks it over
                // each span between two stations: the piece is the stations on the law's own
                // parameters, the edge's, over which it must stay positive, and the stations
                // on from them until it does not, the end faces cutting the rest away. Into
                // the span where it stops, the piece runs on halfway to where the law falls
                // to the tolerance: past its last station, which is at or past its ends there
                // (the corners' rail ends are stations, where a ball touches), so that the end
                // face's cut is inside it, as it is inside the solver's rails, and clear of
                // where the ball fades to a point
                let law_n = NurbsCurve::of(&law)?;
                let t_of = |p: &TsectPnt| p.user_doubles.first().copied().unwrap_or(f64::NAN);
                let mut by_t: Vec<&TsectPnt> = points.iter().collect();
                by_t.sort_by(|a, b| t_of(a).total_cmp(&t_of(b)));
                // the law above the tolerance over t from `t0` to `t1` (t0 <= t1)
                let stays = |t0: f64, t1: f64| {
                    t0 <= t1
                        && curve_derivs_over(&law_n, Ivl::new(t0, t1), 0, None)
                            .ok()
                            .and_then(|r| r.first().map(|r0| r0.x.lo > approx_tol_3d))
                            .unwrap_or(false)
                };
                if lb.span.is_none() {
                    // a whole round, the fork's (0d43b4c): its law above the tolerance over
                    // all the solver's stations
                    let (Some(&a), Some(&b)) = (by_t.first(), by_t.last()) else {
                        return Ok(None);
                    };
                    let (t0, t1) = (t_of(a), t_of(b));
                    let whole = t1 > t0 && stays(t0, t1);
                    if !whole {
                        return Ok(None);
                    }
                    law_curves = Some((leader, law, points.to_vec(), None));
                } else {
                    let positive = |a: &TsectPnt, b: &TsectPnt| stays(t_of(a), t_of(b));
                    let on_edge = |p: &&TsectPnt| own.contains_value(t_of(p), 0.0);
                    let (Some(first), Some(last)) = (
                        by_t.iter().position(on_edge),
                        by_t.iter().rposition(on_edge),
                    ) else {
                        return Ok(None);
                    };
                    let span_positive = |i: usize| match (by_t.get(i), by_t.get(i + 1)) {
                        (Some(a), Some(b)) => positive(a, b),
                        _ => false,
                    };
                    if (first..last).any(|i| !span_positive(i)) {
                        return Ok(None);
                    }
                    let mut lo = first;
                    while lo > 0 && span_positive(lo - 1) {
                        lo -= 1;
                    }
                    let mut hi = last;
                    while span_positive(hi) {
                        hi += 1;
                    }
                    let (Some(&a), Some(&b)) = (by_t.get(lo), by_t.get(hi)) else {
                        return Ok(None);
                    };
                    // the round's end t into the span from `from` to `beyond`, over which the law
                    // is not positive: halfway from `from` to the law's crossing of the tolerance
                    // there (by bisection); `None` where the law does not fall to it at `beyond`
                    // or does not stay above it up to that end
                    let run_on = |from: &TsectPnt, beyond: Option<&&TsectPnt>| {
                        let t = t_of(from);
                        let Some(beyond) = beyond else {
                            return Some(t);
                        };
                        let (mut inside, mut outside) = (t, t_of(beyond));
                        if stays(outside, outside) {
                            return None;
                        }
                        for _ in 0..CROSSING_STEPS {
                            let mid = 0.5 * (inside + outside);
                            if mid == inside || mid == outside {
                                break;
                            }
                            if stays(mid, mid) {
                                inside = mid;
                            } else {
                                outside = mid;
                            }
                        }
                        let end = 0.5 * (t + inside);
                        stays(t.min(end), t.max(end)).then_some(end)
                    };
                    let before = lo.checked_sub(1).and_then(|i| by_t.get(i));
                    let after = by_t.get(hi + 1);
                    let (Some(start), Some(end)) = (run_on(a, before), run_on(b, after)) else {
                        return Ok(None);
                    };
                    let range = Extent1d::from_min_max(start, end);
                    if range.length() <= 0.0 {
                        return Ok(None);
                    }
                    // (the stations beyond a run-on end seed the round's end station there)
                    let first_kept = match before {
                        Some(_) if range.min() < t_of(a) => lo - 1,
                        _ => lo,
                    };
                    let last_kept = match after {
                        Some(_) if range.max() > t_of(b) => hi + 1,
                        _ => hi,
                    };
                    let kept = by_t
                        .get(first_kept..=last_kept)
                        .map(|run| run.iter().map(|&p| p.clone()).collect())
                        .unwrap_or_default();
                    law_curves = Some((leader, law, kept, Some(range)));
                }
            }
            _ => return Ok(None),
        }
        let cl = Curve::from(center_line.clone());
        let (sweep, revolve, _) =
            super::p1::circle_swept_or_revolved(k, &cl, rail1, rail2, approx_tol_3d)?;
        // a round whose rails meet at an end has no ball there. A piece of a law-cornered
        // round ends at its range instead, inside the rails, over which its law is enclosed
        // above the tolerance (`stays`): its rails may run on to where the ball fades to a
        // point
        let piece = matches!(law_curves, Some((_, _, _, Some(_))));
        let ivl = rail1.natural_interval();
        let ends = if piece {
            Vec::new()
        } else {
            vec![ivl.min(), ivl.max()]
        };
        let mut meet = false;
        for t in ends {
            let end1 = rail1.evaluate_point(t)?;
            let end2 = rail2.evaluate_point(t)?;
            meet |= end1.distance(end2) < approx_tol_3d;
        }
        if sweep || revolve {
            return Ok(None);
        }
        // where the rails meet the supports' normals agree, and the general station is
        // singular: only supports of one height profile, whose stations close on it, take the
        // round to its point (`fillet_section::shared_profile`)
        if meet {
            if !constant_ball {
                return Ok(None);
            }
            let middle = 0.5 * (ivl.min() + ivl.max());
            let mut feet = Vec::new();
            for t in [middle, ivl.min(), ivl.max()] {
                let (w0, w1) = (uv[0].evaluate_point(t)?, uv[1].evaluate_point(t)?);
                feet.push([w0.x, w0.y, w1.x, w1.y]);
            }
            // the ball's side of each support, in the middle of the round
            let centre = center_line.evaluate_point(middle)?;
            let mut sides = [1.0; 2];
            for ((side, base), (rail, w)) in sides
                .iter_mut()
                .zip(bases)
                .zip([(&*rail1, &*uv[0]), (&*rail2, &*uv[1])])
            {
                let at = w.evaluate_point(middle)?;
                let normal =
                    base.evaluate_normal(k, Point2::new(at.x, at.y), Side::Left, Side::Left)?;
                if (centre - rail.evaluate_point(middle)?).dot(normal) < 0.0 {
                    *side = -1.0;
                }
            }
            if SharedProfile::of(k, bases, sides, &feet, approx_tol_3d)?.is_none() {
                return Ok(None);
            }
        }
        // a ball of one radius between a plane and a wall pushed straight out of it: the
        // round on the profile's own parameter, its rows in closed form and its edges one
        // compact spline each (`fillet_section::wall_plane`); anything else as before
        let [uv_a, uv_b] = uv;
        if law_curves.is_none() && solver_type == FilletSolverType::ConstRadius {
            use crate::blend::fillet_section::wall_plane::wall_and_plane_round;
            match wall_and_plane_round(
                k,
                approx_tol_3d,
                center_line,
                [&mut *rail1, &mut *rail2],
                bases,
                [&mut *uv_a, &mut *uv_b],
                radius,
            ) {
                Ok(Some(s)) => return Ok(Some(s)),
                Err(e) if e.is_cancelled() => return Err(e),
                Ok(None) | Err(_) => {}
            }
        }
        let uv = [uv_a, uv_b];
        let mut gn = GnSectionFsg::circle(arcs);
        let law_round = law_curves
            .as_ref()
            .map(|(leader, law, kept, range)| GnLawRound {
                leader,
                law,
                points: kept,
                range: *range,
            });
        gn.build_given_ball(
            k,
            center_line,
            [rail1, rail2],
            approx_tol_3d,
            bases,
            uv,
            radius,
            law_round.as_ref(),
        )
    }
}

impl super::p1::LinearCrossSectionFsg {
    /// A chamfer by its definition (solidcore's, #2486): the
    /// section generator's chord, order 0, between the feet of the point at the solver's
    /// offsets off the two faces ([`GnSectionFsg::build_chord`]), keeping the chamfer's
    /// sizes: those the solver was made for, else its two offsets' setbacks at the wedge
    /// at the rails' start, or a constant-distance solver's chord between planes. The
    /// rails and uv curves become the stations' feet. `None` (built as before): a face
    /// that is not an offset of a NURBS surface (or is a blend by its definition), rails
    /// or a centre line that turn at a knot, rails that meet at an end, a centre line or a
    /// rail of no length (the offsets meet on an axis: a cylinder's rim chamfered by its
    /// radius is a cone to its apex, whose centre line and rail on the top are one point,
    /// and a section has no length to run along), a
    /// fixed chord on a curved face, a solver of another kind, or rails that are
    /// not those feet. An equal-setback solver gets its offsets from the wedge
    /// between the supports at the two feet.
    ///
    /// # Errors
    ///
    /// Those of the corners, the evaluations, the sizes (offsets that fold) and `Build`.
    #[allow(clippy::too_many_arguments)]
    pub fn definition_surface(
        &self,
        k: &Kernel,
        approx_tol_3d: f64,
        solver_type: FilletSolverType,
        center_line: &BSplineCurve,
        rails: [&mut BSplineCurve; 2],
        surfaces: [&Surface; 2],
        uv: [&mut BSplineCurve; 2],
        ball: &CircleBall,
    ) -> Result<Option<Surface>> {
        use crate::blend::fillet_section::section::{rolled_on, GnSectionFsg};
        use crate::blend::fillet_standard_solver::touch_circle::{
            corner_angle, fillet_curve_corners,
        };
        use crate::surface::procedural_blend::chamfer::{ChamferDefinition, ChamferSize};
        use crate::surface::surface::SurfaceKind;
        let [rail1, rail2] = rails;
        // a centre line or a rail of no length: the stations along it are one, built as
        // before (a cylinder's rim chamfered by its radius is the circle class's cone and
        // keeps its definition there, #17875)
        if center_line.is_degenerate(k, approx_tol_3d, None)?
            || rail1.is_degenerate(k, approx_tol_3d, None)?
            || rail2.is_degenerate(k, approx_tol_3d, None)?
        {
            return Ok(None);
        }
        let corners =
            fillet_curve_corners(center_line, rail1, rail2, corner_angle(ball.ang_tol_rad))?;
        if !corners.is_empty() {
            return Ok(None);
        }
        let [s1, s2] = surfaces;
        let (SurfaceKind::OffsetSurface(o1), SurfaceKind::OffsetSurface(o2)) =
            (s1.kind(), s2.kind())
        else {
            return Ok(None);
        };
        // a round's face, for a chamfer held at every station only: its net, where that lies
        // within the tolerance of the round (the certificate encloses no chord on a round by its
        // definition). There is no other way to build that chamfer (`NetNotCertified`), and one of
        // one offset beside a round is built as before
        let held = ball
            .chamfer
            .and_then(ChamferDefinition::station_setbacks)
            .is_some();
        let mut on_net = false;
        let rolled = [rolled_on(o1), rolled_on(o2)].map(|face| match face.kind() {
            SurfaceKind::ProceduralBlend(round) if held && round.def.bound <= approx_tol_3d => {
                on_net = true;
                std::borrow::Cow::Owned(Surface::from(round.net.clone()))
            }
            _ => face,
        });
        let bases = [rolled[0].as_ref(), rolled[1].as_ref()];
        let mut planes = true;
        for b in bases {
            match b.kind() {
                SurfaceKind::Plane(_) => {}
                SurfaceKind::BSpline(_)
                | SurfaceKind::SurfOfRevolution(_)
                | SurfaceKind::SurfOfExtrusion(_)
                | SurfaceKind::Cone(_)
                | SurfaceKind::Sphere(_)
                | SurfaceKind::Torus(_) => planes = false,
                _ => return Ok(None),
            }
        }
        // the rails' start: the wedge between the faces there, from the centre's offsets
        // to the feet (the faces' normals towards the centre)
        let ivl = rail1.natural_interval();
        for t in [ivl.min(), ivl.max()] {
            if rail1.evaluate_point(t)?.distance(rail2.evaluate_point(t)?) < approx_tol_3d {
                return Ok(None);
            }
        }
        let s0 = center_line.natural_interval().min();
        let m = center_line.evaluate_point(s0)?;
        // each face's unit normal at its foot, turned towards the centre
        let mut inward = [Vec3::ZERO; 2];
        for (((n, face), rail), w) in inward
            .iter_mut()
            .zip(bases)
            .zip([&*rail1, &*rail2])
            .zip([&*uv[0], &*uv[1]])
        {
            let p = w.evaluate_point(s0)?;
            let normal = face
                .evaluate_normal(k, Point2::new(p.x, p.y), Side::Left, Side::Left)?
                .unitize()?;
            let off = m - rail.evaluate_point(s0)?;
            *n = if off.dot(normal) >= 0.0 {
                normal
            } else {
                normal * -1.0
            };
        }
        let [n1, n2] = inward;
        let wedge = PI - det::acos(n1.dot(n2).clamp(-1.0, 1.0));
        let (offsets, chamfer) = match (solver_type, ball.radii, ball.chord) {
            (FilletSolverType::ConstRadius, Some(r), _) => {
                if !(r[0] > approx_tol_3d && r[1] > approx_tol_3d) {
                    return Ok(None);
                }
                let sizes = match ball.chamfer {
                    Some(c) if c.holds(r) => c,
                    Some(_) => {
                        return Err(SolidError::invalid_input(
                            OP_LINEAR_DEF,
                            "the chamfer's sizes are not its solver's offsets",
                        ))
                    }
                    None => ChamferDefinition::of_offsets(r, wedge)?,
                };
                (r, sizes)
            }
            // a chord's offsets are constant only where the wedge is: between planes
            (FilletSolverType::ConstDist, _, Some(l)) if planes => {
                let sizes = ChamferDefinition::new(ChamferSize::Chord(l), wedge)?;
                (sizes.offsets()?, sizes)
            }
            (FilletSolverType::ConstDist, _, None) => {
                let Some(c) = ball.chamfer else {
                    return Ok(None);
                };
                let sizes = if planes {
                    ChamferDefinition::new(c.size, wedge)?
                } else {
                    c.at_every_station()?
                };
                (sizes.offsets()?, sizes)
            }
            _ => return Ok(None),
        };
        // between planes the chord is the plane through the feet, exact (#2486)
        if planes {
            return chord_between_planes(
                k,
                approx_tol_3d,
                center_line,
                [rail1, rail2],
                bases,
                uv,
                inward,
                offsets,
                chamfer,
            );
        }
        if ball.keeps_own_offset {
            if let Some(made) = chord_on_flat_faces(
                k,
                approx_tol_3d,
                center_line,
                [rail1, rail2],
                bases,
                [&*uv[0], &*uv[1]],
                inward,
                offsets,
                chamfer,
            )? {
                [*rail1, *rail2] = made.rails;
                for (w, on_face) in uv.into_iter().zip(made.uv) {
                    *w = on_face;
                }
                return Ok(Some(made.surface));
            }
        }
        let mut gn = GnSectionFsg::chord();
        let built = gn.build_chord(
            k,
            center_line,
            [rail1, rail2],
            approx_tol_3d,
            bases,
            uv,
            offsets,
            chamfer,
        )?;
        // on a round's net the chamfer is its own certified net alone: its definition would end
        // where the round's net does, and a later shell or fillet could not extend it past there
        Ok(built.map(|made| match made.kind() {
            SurfaceKind::ProceduralBlend(chord) if on_net => Surface::from(chord.net.clone()),
            _ => made,
        }))
    }
}

/// A chamfer built on the planes of flat faces ([`chord_on_flat_faces`]).
struct FlatChord {
    surface: Surface,
    rails: [BSplineCurve; 2],
    uv: [BSplineCurve; 2],
}

/// Not upstream (#36730): the chamfer beside a B-spline face that is flat under its rail, on that
/// flat's plane ([`flat_under`]): the plane [`chord_between_planes`] builds, with the rail's uv
/// curve on the face itself. `None` where a face is neither a plane nor flat there, or where the
/// rail does not run on the face as a line in its parameters: the chamfer is then built as between
/// curved faces.
///
/// # Errors
///
/// Those of [`chord_between_planes`] and the evaluations.
#[allow(clippy::too_many_arguments)]
fn chord_on_flat_faces(
    k: &Kernel,
    tol: f64,
    center_line: &BSplineCurve,
    rails: [&BSplineCurve; 2],
    faces: [&Surface; 2],
    uv: [&BSplineCurve; 2],
    inward: [Vec3; 2],
    offsets: [f64; 2],
    chamfer: crate::surface::procedural_blend::chamfer::ChamferDefinition,
) -> Result<Option<FlatChord>> {
    use crate::surface::surface::SurfaceKind;
    // each face's plane, and whether it is a spline's flat
    let plane_of = |face: &Surface, w: &BSplineCurve| -> Result<Option<(Surface, bool)>> {
        Ok(match face.kind() {
            SurfaceKind::Plane(plane) => Some((Surface::from(plane.clone()), false)),
            SurfaceKind::BSpline(_) => flat_under(face, w)?.map(|plane| (plane, true)),
            _ => None,
        })
    };
    let [face1, face2] = faces;
    let [w1, w2] = uv;
    let (Some((plane1, flat1)), Some((plane2, flat2))) =
        (plane_of(face1, w1)?, plane_of(face2, w2)?)
    else {
        return Ok(None);
    };
    let mut rails = rails.map(Clone::clone);
    let mut made_uv = uv.map(Clone::clone);
    let [rail1, rail2] = &mut rails;
    let [made1, made2] = &mut made_uv;
    let Some(surface) = chord_between_planes(
        k,
        tol,
        center_line,
        [rail1, rail2],
        [&plane1, &plane2],
        [made1, made2],
        inward,
        offsets,
        chamfer,
    )?
    else {
        return Ok(None);
    };
    // on a spline the rail keeps the face's own parameters: the line between its ends there
    let ivl = center_line.natural_interval();
    let ends = [ivl.min(), ivl.max()];
    for ((((made, w), rail), face), flat) in made_uv
        .iter_mut()
        .zip(uv)
        .zip(&rails)
        .zip(faces)
        .zip([flat1, flat2])
    {
        if !flat {
            continue;
        }
        let [a, b] = ends;
        let dim = made.dim;
        set_line(
            made,
            dim,
            [w.evaluate_point(a)?, w.evaluate_point(b)?],
            ends,
        )?;
        for i in 0..=FLAT_SAMPLES {
            let t = ivl.evaluate(f64::from(i) / f64::from(FLAT_SAMPLES));
            let p = made.evaluate_point(t)?;
            let on_face = face.evaluate_point(k, Point2::new(p.x, p.y))?;
            let apart = on_face.distance(rail.evaluate_point(t)?);
            if apart.is_nan() || apart > FLAT_RAIL_SHARE * tol {
                return Ok(None);
            }
        }
    }
    Ok(Some(FlatChord {
        surface,
        rails,
        uv: made_uv,
    }))
}

/// The parts of a flat face's rail between the points [`chord_on_flat_faces`] compares with its
/// line: both are straight, and a uneven parametrisation is furthest off near the middle.
const FLAT_SAMPLES: u32 = 8;
/// The share of the tolerance a rail's uv line may lie off its line in space.
const FLAT_RAIL_SHARE: f64 = 0.01;

/// The plane a B-spline `face` lies in all along the uv curve `w`: that of the control points of
/// the knot spans between its ends, where those lie in one plane to the rounding of their
/// coordinates. `None` for a face of another kind, and one that is not flat there.
///
/// # Errors
///
/// Those of the evaluations and the control points' reads.
pub fn flat_under(face: &Surface, w: &BSplineCurve) -> Result<Option<Surface>> {
    use crate::geom::extent2d::Extent2d;
    use crate::geom::vector2d::Vec2;
    use crate::nurbs::math::NOW;
    use crate::surface::plane::Plane;
    use crate::surface::surface::SurfaceKind;
    let SurfaceKind::BSpline(spline) = face.kind() else {
        return Ok(None);
    };
    let Some(net) = spline.gw_nurb() else {
        return Ok(None);
    };
    let ivl = w.natural_interval();
    let (a, b) = (w.evaluate_point(ivl.min())?, w.evaluate_point(ivl.max())?);
    // the control points of the spans `[a, b]` runs through
    let points_of = |knots: &[f64], degree: usize, a: f64, b: f64| -> Option<(usize, usize)> {
        let (low, high) = (a.min(b), a.max(b));
        let spans = || {
            knots.windows(2).enumerate().filter_map(|(i, s)| match s {
                [s0, s1] if s0 < s1 => Some((i, *s0, *s1)),
                _ => None,
            })
        };
        let first = spans().rfind(|&(_, s0, _)| s0 <= low)?.0;
        let last = spans().find(|&(_, _, s1)| high <= s1)?.0;
        Some((first.min(last).checked_sub(degree)?, first.max(last)))
    };
    let (p, q) = net.degrees();
    let (Some((i0, i1)), Some((j0, j1))) = (
        points_of(net.u_knots(), p, a.x, b.x),
        points_of(net.v_knots(), q, a.y, b.y),
    ) else {
        return Ok(None);
    };
    let mut points = Vec::new();
    for i in i0..=i1 {
        for j in j0..=j1 {
            let c = net.cpt(i, j)?;
            let weight = if c.w == NOW { 1.0 } else { c.w };
            points.push(Point3::new(c.x / weight, c.y / weight, c.z / weight));
        }
    }
    let Some(&origin) = points.first() else {
        return Ok(None);
    };
    let farthest = |off: &dyn Fn(Point3) -> Vec3| {
        points.iter().map(|&c| off(c)).fold(Vec3::ZERO, |far, c| {
            if c.length() > far.length() {
                c
            } else {
                far
            }
        })
    };
    let along = farthest(&|c| c - origin);
    let Ok(x) = along.unitize() else {
        return Ok(None);
    };
    let across = farthest(&|c| (c - origin) - x * (c - origin).dot(x));
    let Ok(y) = across.unitize() else {
        return Ok(None);
    };
    let normal = x.cross(y);
    let size = points.iter().fold(0.0_f64, |s, c| {
        s.max(c.x.abs()).max(c.y.abs()).max(c.z.abs())
    });
    let rounding = 256.0 * f64::EPSILON * size;
    if !points
        .iter()
        .all(|&c| (c - origin).dot(normal).abs() <= rounding)
    {
        return Ok(None);
    }
    let reach = along.length();
    Ok(Some(Surface::from(Plane::new(
        origin,
        x,
        y,
        Vec2::new(1.0, 1.0),
        &Extent2d::from_bounds(-reach, -reach, reach, reach),
    ))))
}

/// `c` as the straight line between `points` over the parameters `ivl`.
///
/// # Errors
///
/// Those of the canonical data.
fn set_line(c: &mut BSplineCurve, dim: u64, points: [Point3; 2], ivl: [f64; 2]) -> Result<()> {
    use crate::nurbs::b_spline_curve::{BSplineCurveForm, CanonicalData, KnotType};
    c.set_canonical(&CanonicalData {
        dim,
        degree: 1,
        control_points: &points,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[2, 2],
        knots: &ivl,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })
}

/// A chamfer between planes by its definition (#2486), the chord's exact class: the line
/// its offsets meet in (`X . n_i = P_i . n_i + r_i`, the faces' unit normals `n_i` towards
/// it), the plane square to the centre line's ends cutting it there, the feet `L - r_i n_i`
/// on the faces, and the plane through them, `F_1(u) + v (F_2(u) - F_1(u))` over the
/// centre line's interval and `[0, 1]`, a `Plane` keeping the chord's definition
/// ([`ExactRound::chord`], re-certified at once). The rails and uv curves become the
/// feet's lines. `None` (built as before) where the solver's rails are not those feet.
///
/// [`ExactRound::chord`]: crate::surface::procedural_blend::exact::ExactRound::chord
///
/// # Errors
///
/// Those of the evaluations, the curves' rebuild, the definition and its
/// re-certification.
#[allow(clippy::too_many_arguments)]
fn chord_between_planes(
    k: &Kernel,
    tol: f64,
    center_line: &BSplineCurve,
    rails: [&mut BSplineCurve; 2],
    bases: [&Surface; 2],
    uv: [&mut BSplineCurve; 2],
    inward: [Vec3; 2],
    offsets: [f64; 2],
    chamfer: crate::surface::procedural_blend::chamfer::ChamferDefinition,
) -> Result<Option<Surface>> {
    use crate::blend::fillet_exact::ClassInputs;
    use crate::geom::extent2d::Extent2d;
    use crate::geom::vector2d::Vec2;
    use crate::surface::plane::Plane;
    use crate::surface::procedural_blend::exact::ExactRound;
    use crate::surface::surface::SurfaceKind;
    let ivl = center_line.natural_interval();
    let (s0, s1) = (ivl.min(), ivl.max());
    let [n1, n2] = inward;
    let [r1, r2] = offsets;
    // a point of each face (the plane's origin), the faces' planes
    let mut planes: Vec<&Plane> = Vec::new();
    for b in bases {
        let SurfaceKind::Plane(pl) = b.kind() else {
            return Ok(None);
        };
        planes.push(pl);
    }
    let (Some(&p1), Some(&p2)) = (planes.first(), planes.get(1)) else {
        return Ok(None);
    };
    let (q1, q2) = (p1.position().origin(), p2.position().origin());
    // the line: about the centre line's start, c + x n1 + y n2 on both offset planes
    let c = center_line.evaluate_point(s0)?;
    let cos = n1.dot(n2);
    let sin2 = 1.0 - cos * cos;
    let Ok(d) = n1.cross(n2).unitize() else {
        return Ok(None);
    };
    if sin2.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
        return Ok(None);
    }
    let h1 = n1.dot(q1 - c) + r1;
    let h2 = n2.dot(q2 - c) + r2;
    let p = c + n1 * ((h1 - cos * h2) / sin2) + n2 * ((h2 - cos * h1) / sin2);
    let on_line = |x: Point3| p + d * (x - p).dot(d);
    let (l0, l1) = (on_line(c), on_line(center_line.evaluate_point(s1)?));
    let feet = [[l0 - n1 * r1, l1 - n1 * r1], [l0 - n2 * r2, l1 - n2 * r2]];
    // the solver's rails are these feet, or the chamfer is not this class's
    for (rail, f) in [&*rails[0], &*rails[1]].into_iter().zip(&feet) {
        if rail.evaluate_point(s0)?.distance(f[0]) > tol
            || rail.evaluate_point(s1)?.distance(f[1]) > tol
        {
            return Ok(None);
        }
    }
    let [[a0, a1], [b0, _]] = feet;
    let along = a1 - a0;
    let across = b0 - a0;
    let (Ok(x), Ok(y)) = (along.unitize(), across.unitize()) else {
        return Ok(None);
    };
    let sx = along.length() / (s1 - s0);
    let plane = Plane::new(
        a0 - x * (sx * s0),
        x,
        y,
        Vec2::new(sx, across.length()),
        &Extent2d::from_bounds(s0, 0.0, s1, 1.0),
    );
    // the feet's lines and their uv lines on the faces
    let mut leader = center_line.clone();
    set_line(&mut leader, 3, [l0, l1], [s0, s1])?;
    leader.set_out_of_bounds_enabled(true);
    let mut feet_uv = [Point2::new(0.0, 0.0); 2];
    for (((rail, w), (f, pl)), fuv) in rails
        .into_iter()
        .zip(uv)
        .zip(feet.iter().zip([p1, p2]))
        .zip(feet_uv.iter_mut())
    {
        let w0 = pl.project_point_to_uv_domain(f[0]);
        let w1 = pl.project_point_to_uv_domain(f[1]);
        *fuv = w0;
        set_line(rail, 3, [f[0], f[1]], [s0, s1])?;
        let dim = w.dim;
        set_line(
            w,
            dim,
            [Point3::new(w0.x, w0.y, 0.0), Point3::new(w1.x, w1.y, 0.0)],
            [s0, s1],
        )?;
    }
    // what the class is read with: the faces at the feet, the centre's signed offsets
    // along their own normals
    let mut signed = [0.0; 2];
    for (((o, b), w), (f, r)) in signed
        .iter_mut()
        .zip(bases)
        .zip(feet_uv)
        .zip(feet.iter().zip(offsets))
    {
        let normal = b.evaluate_normal(k, w, Side::Left, Side::Left)?.unitize()?;
        *o = (l0 - f[0]).dot(normal).signum() * r;
    }
    let inputs = ClassInputs {
        uv: feet_uv,
        offsets: signed,
        centre: l0,
        tol,
        ball_on_collapsed: false,
        radii_can_change: false,
    };
    let round = ExactRound::chord(k, bases, chamfer, Some(&leader), inputs)?;
    let mut surface = Surface::from(plane);
    round.recertify(k, &surface)?;
    surface.set_exact_round(Some(round));
    Ok(Some(surface))
}

const OP_LINEAR_DEF: &str =
    "blend::fillet_standard_solver::p2::LinearCrossSectionFsg::definition_surface";

/// The state `SmSurfaceSurfaceFS::CalcFilletGeom` reaches at
/// `pBrep = m_pExecutive->GetPseudoBrep()`: the stepped start point and the extended
/// domains of the two offset surfaces.
#[derive(Debug, Clone)]
pub struct SurfaceSurfaceStart {
    /// `sTsectPnts` (the one point `StepSolve` found).
    pub tsect_pnts: Vec<TsectPnt>,
    /// `sDomain1`, `sDomain2` after `SetupOffsetExtension`.
    pub domains: [Extent2d; 2],
}
