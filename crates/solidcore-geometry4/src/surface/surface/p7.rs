// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p7` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::eval::collapse::certified_partials;
use crate::eval::spline::EvalSurface;
use crate::geom::certified;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent1d::ExtentNd;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::{Planar, PseudoBox};
use crate::geom::solution_array::{Solution, SolutionArray, SolutionEnd, SolutionObject};
use crate::geom::tol::scaled_zero;
use crate::geom::tree::{AuxDataType, Tree};
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::math::{
    max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::topology::BrepId;

use super::p1::OperandDomain;
use super::p1::SolveOperands;
use super::p2::derivative_limit;
use super::p2::drop_vectors;
use super::p2::normal_limit;

pub const OP_DEGEN: &str = "surface::surface::p7::Surface::find_degen_param_for_direction";
pub const OP_SEAM: &str = "surface::surface::p7::check_seam_drop";
pub const OP_SOLVE: &str = "surface::surface::p7::Surface::global_solve";
pub const OP_MAY: &str = "surface::surface::p7::SpGlobalSolver::may_contain_answers";
pub const OP_LOCAL: &str = "surface::surface::p7::Surface::local_curve_solve";
pub const OP_PROJ: &str = "surface::surface::p7::Surface::create_parallel_projection_curves";
const OP_MATRIX: &str = "surface::surface::p7::evaluate";

/// `SM_CONTINUITY_ANGLE` (`SM_ANG_TOL_DEG`, degrees).
pub const CONTINUITY_ANGLE: f64 = 0.5;

/// `IsClosed`'s `NUM_TEST_POINTS`.
pub const NUM_TEST_POINTS: usize = 5;

// ---- co-ported evaluation wrappers (unit surface.surface_p1) ------------------------------

/// Entry `[i][j]` of an evaluation matrix (`i` times in `u`, `j` times in `v`).
pub fn at(m: &[Vec<Vec3>], i: usize, j: usize) -> Result<Vec3> {
    m.get(i)
        .and_then(|r| r.get(j))
        .copied()
        .ok_or_else(|| SolidError::invalid_input(OP_MATRIX, "evaluation matrix too small"))
}

pub const fn flags(u_side: Side, v_side: Side, non_zero_tangents: bool) -> EvaluateFlags {
    EvaluateFlags {
        u_side,
        v_side,
        only_upper_half: true,
        non_zero_tangents,
    }
}

// ---- the virtual dispatchers ---------------------------------------------------------------

/// The corners of a surface's natural domain where the surface is flat
/// ([`Surface::flat_corners`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlatCorners {
    /// `SM_FC_NONE` (0) or a combination of `SM_FC_UMIN_VMIN` (1), `SM_FC_UMIN_VMAX` (2),
    /// `SM_FC_UMAX_VMIN` (4) and `SM_FC_UMAX_VMAX` (8).
    pub flags: u32,
    /// The corner points `[UMinVMin, UMinVMax, UMaxVMin, UMaxVMax]` when asked; corners
    /// not evaluated are [`Vec3::UNDEF`].
    pub points: Option<[Point3; 4]>,
}

/// `SM_FC_UMIN_VMIN`, `SM_FC_UMIN_VMAX`, `SM_FC_UMAX_VMIN`, `SM_FC_UMAX_VMAX`.
pub const FLAT_CORNER_BITS: [u32; 4] = [1, 2, 4, 8];

/// The result of [`Surface::find_degen_param_for_direction`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DegenParam {
    /// The point on the degenerate boundary, moved along it (`rUV`).
    pub uv: Point2,
    /// The Newton solve converged (`SM_SUCCESS`); upstream returns `SM_ERR` with
    /// `rUV` moved to the best sample otherwise.
    pub converged: bool,
}

/// A curve/surface local solution ([`Surface::local_curve_solve`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveSurfaceSolution {
    /// The distance between the curve and surface points (signed for
    /// `SM_SO_3D_SIGNED_DIRECTED_MINIMIZE`: positive when the curve-to-surface vector
    /// points along the first given vector).
    pub distance: f64,
    /// The curve parameter.
    pub t: f64,
    /// The surface parameters.
    pub uv: Point2,
}

/// `dBestAnswerSoFarSq` of `GlobalPointSolve_0`.
pub fn point_solve_best_answer_sq(op: SolverOperation, target: Option<f64>) -> Result<f64> {
    let mut best = BIG_DOUBLE;
    if op == SolverOperation::AtDistance && target.is_none() {
        return Err(SolidError::surface(
            OP_SOLVE,
            SurfaceFailure::InputNotGiven {
                what: SolveInput::TargetDistance,
            },
        ));
    }
    if op == SolverOperation::Minimize || op == SolverOperation::Normalize {
        if let Some(t) = target {
            best = t * t;
        }
    }
    if op == SolverOperation::Maximize {
        best = 0.0;
        if let Some(t) = target {
            best = t * t;
        }
    }
    Ok(best)
}

/// The tree nodes of one solution of [`Surface::global_surface_solve_with`]: their
/// boxes and the UV domains of their Bezier patches.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolutionNodes {
    /// `m_apNodes[0]->m_sBBox`, `m_apNodes[1]->m_sBBox` (empty for a missing node).
    pub bboxes: [crate::geom::extent3d::Extent3d; 2],
    /// The nodes' `SmBezierPatch::GetUVDomain()` (empty for a missing node).
    pub uv_domains: [Extent2d; 2],
}

/// The failure of `op` as `failure`, with `e` (the failure that stopped it) as its cause.
/// A port failure is chained too, so the answer is a port failure
/// (`SolidError::is_port_failure`) and not a status answer: a solidcore-side failure is no
/// answer of the operation on its input (#1452).
pub fn chained(op: &'static str, failure: SurfaceFailure, e: SolidError) -> SolidError {
    Failure::new(op, failure).caused_by(e).into_error()
}

/// `dBestAnswerSoFarSq` of `GlobalCurveSolve` (and, with `signed_max`, of
/// `GlobalSurfaceSolve`).
pub fn pair_solve_best_answer_sq(
    op: SolverOperation,
    target: Option<f64>,
    signed_max: bool,
) -> Result<f64> {
    let mut best = BIG_DOUBLE;
    if op == SolverOperation::AtDistance && target.is_none() {
        return Err(SolidError::surface(
            OP_SOLVE,
            SurfaceFailure::InputNotGiven {
                what: SolveInput::TargetDistance,
            },
        ));
    }
    if op == SolverOperation::Minimize {
        if let Some(t) = target {
            best = t * t;
        }
    }
    if op == SolverOperation::Maximize {
        best = 0.0;
        if let Some(t) = target {
            best = t * t;
        }
    }
    if op == SolverOperation::Signed3dDirectedMinimize {
        if let Some(t) = target {
            best = t * t.abs();
        }
    }
    if signed_max && op == SolverOperation::Signed3dDirectedMaximize {
        best = 0.0;
        if let Some(t) = target {
            best = t * t.abs();
        }
    }
    Ok(best)
}

/// The second (and optionally third and fourth) derivatives of a surface curve with
/// first derivative `g1` at `uv` ([`compute_higher_order_derivs`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HigherOrderDerivs {
    /// `rG2Deriv`.
    pub g2: Vec3,
    /// `pOptG3Deriv`, when asked.
    pub g3: Option<Vec3>,
    /// `pOptG4Deriv`, when asked.
    pub g4: Option<Vec3>,
}

/// What [`drop_result_verdict`] makes of a local point drop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DropVerdict {
    /// A foot the local solve converged to at its guess (or right on the point): the
    /// drop's answer, without the global solve.
    Foot,
    /// A foot the local solve converged to away from its guess, passing every test but
    /// the last (not upstream, WR-56, #17773): the global solve decides, and the caller
    /// may keep it as a candidate.
    MovedFoot,
    /// Not a converged foot, or a suspicious one: the global solve answers.
    Refused,
}

/// The curve-bounded layers [`certified_alignment_evaluator`] looks through to a basis
/// (well above any nesting the fixtures reach, which is one).
pub const BASIS_DEPTH: usize = 16;

/// The net [`certified_alignment_evaluator`] evaluates: degrees, knots, counts and the
/// homogeneous control points (`ctrl[j·count[0] + i]`).
pub struct AlignmentNet {
    pub degree: [usize; 2],
    pub knots: [Vec<f64>; 2],
    pub count: [usize; 2],
    pub ctrl: Vec<[f64; 4]>,
}

/// `a b` exactly, as `fl(a b)` and the remainder `a b - fl(a b)` (exact by a fused
/// multiply-add); `None` where the remainder may underflow or the product overflow.
fn exact_product(a: f64, b: f64) -> Option<(f64, f64)> {
    if a == 0.0 || b == 0.0 {
        return Some((0.0, 0.0));
    }
    let p = a * b;
    // (|a b| at least 2^-968 keeps the remainder, a multiple of ulp(a) ulp(b), normal)
    (p.is_finite() && p.abs() >= f64::from_bits(0x0370_0000_0000_0000))
        .then(|| (p, a.mul_add(b, -p)))
}

/// Whether the iso-curve of `net` at the end `e` of the singular direction (`singular_dir`'s
/// parameter is `s`; `at_min` for the interval's start) is exactly one point, so that the
/// derivative `w` across the singular direction is exactly zero there (WR-57, a collapsed
/// corner): the knots are clamped at `e` (its first or last `degree + 1` knots are `e`), so
/// the iso-curve is the rational curve of that end's row of control points, and every point
/// of the row is exactly the first's (`x_j / w_j = x_0 / w_0`, compared as the exact products
/// `x_j w_0` and `x_0 w_j`). `false` where any of that is not proven.
pub fn exactly_collapsed(
    net: &AlignmentNet,
    singular_dir: SurfParamType,
    e: f64,
    at_min: bool,
) -> bool {
    let (dir, other) = if singular_dir == SurfParamType::U {
        (0, 1)
    } else {
        (1, 0)
    };
    let (Some(knots), Some(&p), Some(&n), Some(&m)) = (
        net.knots.get(dir),
        net.degree.get(dir),
        net.count.get(dir),
        net.count.get(other),
    ) else {
        return false;
    };
    let clamped = if at_min {
        knots.len() > p && knots.iter().take(p + 1).all(|&x| x == e)
    } else {
        knots.len() > p && knots.iter().rev().take(p + 1).all(|&x| x == e)
    };
    if !clamped || n == 0 || m == 0 {
        return false;
    }
    let row = if at_min { 0 } else { n - 1 };
    let [nu, _] = net.count;
    let point = |j: usize| -> Option<[f64; 4]> {
        let (i_u, i_v) = if dir == 0 { (row, j) } else { (j, row) };
        net.ctrl
            .get(i_v.checked_mul(nu)?.checked_add(i_u)?)
            .copied()
    };
    let Some([x0, y0, z0, w0]) = point(0) else {
        return false;
    };
    (1..m).all(|j| {
        point(j).is_some_and(|[x, y, z, w]| {
            [(x, x0), (y, y0), (z, z0)].iter().all(|&(c, c0)| {
                match (exact_product(c, w0), exact_product(c0, w)) {
                    (Some(a), Some(b)) => a == b,
                    _ => false,
                }
            })
        })
    })
}

/// The rounding charges of `FindDegenParamForDirection`'s `F = A'(s)` and
/// `F' = A''(s)` at `s` (WR-57): bounds on `|F_exact - f|` and `|F'_exact - f_prime|`
/// for the solve's computed `f` and `f_prime` there, from the certified partials
/// `w`, `w'`, `w''` (`w` the derivative across the singular direction, `'` along it)
/// with their error bounds `ea`, `eb`, `ec`: each unit derivative's perturbation is
/// bounded by its terms' (`|a / |a| - b / |b|| <= 2 |a - b| / |a|`, a projection
/// `I - T T^T` by `(2 + d) d` for `d` that bound, the products'
/// and quotients' by their factors'), and the gap between the certified value and the
/// solve's own is added (they are both computed: the exact value is within the bound
/// of the first, so within that plus the gap of the second; a one-sided evaluation at
/// a knot that differs from the certified side shows up in that gap), and a bound on
/// `|F'_exact|` at `s`, from [`alignment_slopes`]' certified values there. `None` where a
/// charge is not finite.
pub fn slope_charges(e: &AlignmentSlopes, f: f64, f_prime: f64) -> Option<(f64, f64, f64)> {
    let scale = 1.0 + gamma(16);
    let cf = (e.f_error + (e.f - f).abs()) * scale;
    let cfp = (e.f_prime_error + (e.f_prime - f_prime).abs()) * scale;
    let curvature = (e.f_prime.abs() + e.f_prime_error) * scale;
    (cf.is_finite() && cfp.is_finite() && curvature.is_finite()).then_some((cf, cfp, curvature))
}

/// The certified slopes one search has evaluated, by the bits of their parameter: they
/// depend on the net, `uv`, `dir` and the singular direction (fixed for the search) and
/// the parameter alone, not on the solve's `f`/`f_prime`, so a parameter asked about
/// again reuses the same numbers.
pub type KeptSlopes = std::cell::RefCell<Vec<(u64, AlignmentSlopes)>>;

/// [`alignment_slopes`] at `s`, from `kept` where this search already evaluated them
/// there (an evaluation that fails is not kept, and is retried: it fails again).
fn kept_alignment_slopes(
    kept: &KeptSlopes,
    eval: &EvalSurface,
    uv: Point2,
    dir: Vec3,
    singular_dir: SurfParamType,
    s: f64,
) -> Option<AlignmentSlopes> {
    let key = s.to_bits();
    let known = kept
        .try_borrow()
        .ok()
        .and_then(|k| k.iter().find(|(at, _)| *at == key).map(|(_, e)| *e));
    if known.is_some() {
        return known;
    }
    let e = alignment_slopes(eval, uv, dir, singular_dir, s)?;
    if let Ok(mut k) = kept.try_borrow_mut() {
        k.push((key, e));
    }
    Some(e)
}

/// [`slope_charges`] where `eval` (the net's certified evaluator) is given, infinite
/// charges where it cannot bound them (no sign is proven then, and no curvature is
/// bounded); for the kinds without a certified evaluator, which evaluate their own way,
/// an infinite charge on `F` and the drift (no end or kink sign is proven) and none on
/// `F'` (the stationary test is the solve's own) (WR-57). The certified slopes are taken
/// from `kept`, the search's, where it has them at `s`.
#[allow(clippy::too_many_arguments)]
pub fn charges_or_unproven(
    eval: Option<&EvalSurface>,
    kept: &KeptSlopes,
    uv: Point2,
    dir: Vec3,
    singular_dir: SurfParamType,
    s: f64,
    f: f64,
    f_prime: f64,
) -> (f64, f64, f64) {
    match eval {
        Some(e) => kept_alignment_slopes(kept, e, uv, dir, singular_dir, s)
            .and_then(|e| slope_charges(&e, f, f_prime))
            .unwrap_or((f64::INFINITY, f64::INFINITY, f64::INFINITY)),
        None => (f64::INFINITY, 0.0, f64::INFINITY),
    }
}

/// The certified slopes of `FindDegenParamForDirection`'s alignment `A(s)` (WR-57):
/// [`alignment_slopes`]' values of `F = A'(s)` and `F' = A''(s)` and their error
/// bounds, `|F_exact - f| <= f_error` and `|F'_exact - f_prime| <= f_prime_error`
/// (before the rounding of adding them, at most `gamma(16)` relative).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlignmentSlopes {
    /// The certified evaluation of `F = A'(s)`.
    pub f: f64,
    /// The bound on `F`'s error.
    pub f_error: f64,
    /// The certified evaluation of `F' = A''(s)`.
    pub f_prime: f64,
    /// The bound on `F'`'s error.
    pub f_prime_error: f64,
}

/// The certified `F = A'(s)` and `F' = A''(s)` of `FindDegenParamForDirection`'s
/// alignment `A(s) = T(s).dir` (`T` the unit derivative across the singular
/// direction, `s` along it, at `uv` with `s` replacing its singular coordinate) for
/// `eval`, the net of [`certified_alignment_evaluator`], with their error bounds (the
/// derivation is `slope_charges`'). `None` where the evaluator gives no bound or
/// `|w|` is not above its error.
pub fn alignment_slopes(
    eval: &EvalSurface,
    uv: Point2,
    dir: Vec3,
    singular_dir: SurfParamType,
    s: f64,
) -> Option<AlignmentSlopes> {
    let (q, w, ws, wss) = if singular_dir == SurfParamType::U {
        ([s, uv.y], (0, 1), (1, 1), (2, 1))
    } else {
        ([uv.x, s], (1, 0), (1, 1), (1, 2))
    };
    let (d, e) = certified_partials(eval, q).ok()?;
    let get = |(i, j): (usize, usize)| -> Option<(Vec3, f64)> {
        Some((*d.get(i)?.get(j)?, *e.get(i)?.get(j)?))
    };
    let ((a, ea), (b, eb), (c, ec)) = (get(w)?, get(ws)?, get(wss)?);
    let r = a.length();
    if r <= ea || r.is_nan() {
        return None;
    }
    // the certified values: T = a / r, T' = P b / r, T'' = P c / r - 2 (T.b / r) T'
    // - |T'|^2 T (P = I - T T^T), F = T'.dir, F' = T''.dir
    let t = a / r;
    let t1 = (b - t * t.dot(b)) / r;
    let cb = t.dot(b) / r;
    let t2 = (c - t * t.dot(c)) / r - t1 * (2.0 * cb) - t * t1.length_squared();
    let (fc, fpc) = (t1.dot(dir), t2.dot(dir));
    // their perturbation bounds
    let rl = r - ea;
    let delta = 2.0 * ea / r;
    let (bl, cl) = (b.length(), c.length());
    let tau = bl / r;
    let d1 = (eb + (2.0 + delta) * (bl + eb) * delta) / rl + tau * ea / rl;
    let dpc = (ec + (2.0 + delta) * (cl + ec) * delta) / rl + (cl / r) * ea / rl;
    let dcb = (eb + (bl + eb) * delta) / rl + tau * ea / rl;
    let d2 = dpc
        + 2.0 * (dcb * (tau + d1) + tau * d1)
        + (2.0 * tau + d1) * d1
        + (tau + d1) * (tau + d1) * delta;
    // (and the rounding of the certified values' own formulas, at most a few dozen
    // operations on terms each at most `|c| / r + 3 tau^2 + tau`)
    let own = gamma(64) * (cl / r + 3.0 * tau * tau + tau + 1.0);
    Some(AlignmentSlopes {
        f: fc,
        f_error: d1 + own,
        f_prime: fpc,
        f_prime_error: d2 + own,
    })
}

/// Whether the derivative `w` across the singular direction at `uv` (with `s` replacing
/// its singular coordinate) is not enclosed away from zero by `eval`'s certified partials
/// (`|w|` not above its error bound): a point collapsed to the rounding, where the unit
/// tangent of `FindDegenParamForDirection`'s alignment is not defined to it (WR-57).
/// `false` where the partials fail.
pub fn tangent_not_enclosed(
    eval: &EvalSurface,
    uv: Point2,
    singular_dir: SurfParamType,
    s: f64,
) -> bool {
    let (q, (i, j)) = if singular_dir == SurfParamType::U {
        ([s, uv.y], (0, 1))
    } else {
        ([uv.x, s], (1, 0))
    };
    let Ok((d, e)) = certified_partials(eval, q) else {
        return false;
    };
    match (
        d.get(i).and_then(|r| r.get(j)),
        e.get(i).and_then(|r| r.get(j)),
    ) {
        (Some(w), Some(&ew)) => w.length() <= ew,
        _ => false,
    }
}

/// The problem intervals `[t, u, v]` of `LocalCurveSolve`, plus a free distance
/// parameter when `signed`, and the guess in the same order.
pub fn local_curve_bounds(
    uv_domain: &Extent2d,
    interval: &Extent1d,
    signed: bool,
    uv_guess: Point2,
    t_guess: f64,
) -> (Vec<Extent1d>, Vec<f64>) {
    let mut intervals = vec![
        *interval,
        Extent1d::from_min_max(uv_domain.min().x, uv_domain.max().x),
        Extent1d::from_min_max(uv_domain.min().y, uv_domain.max().y),
    ];
    let mut guess = vec![t_guess, uv_guess.x, uv_guess.y];
    if signed {
        intervals.push(Extent1d::from_min_max(-BIG_DOUBLE, BIG_DOUBLE));
        guess.push(0.0);
    }
    (intervals, guess)
}
