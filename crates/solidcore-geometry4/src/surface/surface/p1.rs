// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::surface::p1::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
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
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::scaled_zero2;
use crate::geom::tol::tol3d;
use crate::geom::tol::ScaledZero;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ANG_TOL_RAD;
use crate::geom::tree::{AuxDataType, NodeClass, NodeData, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use std::borrow::Cow;

#[cfg(feature = "test-support")]
use crate::math::EFF_ZERO_DEG;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::certificate::axis_foot;
use crate::nurbs::certificate::Collapse;
use crate::nurbs::certificate::OnCircle;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::surface::surface_cache::p1::SurfaceCacheOptions;
use crate::surface::surface_cache::p1::SurfaceCacheState;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

use super::p2::cs_are_perpen_disjoint;
use super::p2::evaluate_geometric;
use super::p2::original_surface;
use super::p2::DropCurveFail;
use super::p2::STEP_SURFACE_TYPE;
use super::p2::SURF_OF_EXTRUSION_TYPE;
use super::p2::SURF_OF_REVOLUTION_TYPE;
use super::SurfaceContinuities;

pub const OP_STEP: &str = "surface::surface::p1::StepSurface";
pub const OP_IVL: &str = "surface::surface::p1::find_uv_curve_ivl_in_domain";
pub const OP_BOX: &str = "surface::surface::p1::Surface::calculate_bounding_box";
pub const OP_REV_COLLAPSE: &str = "surface::surface::p1::Surface::revolution_offset_collapses";

/// Why a polar box of a curve-bounded or STEP surface is refused.
pub const POLAR_RECURSION: &str = "SmSurface::CalculateBoundingBox of a polar box on a curve-bounded or STEP surface recurses without bound upstream (UB-84)";

/// The default `d3DTolerance` of `IsDegeneratePoint` and `dOpt3DTol` of
/// `IsDegenerateCurve` (`SM_ZONE_TOL_3D / 10.0`).
pub const DEGENERATE_TOL_3D: f64 = crate::geom::tol::ZONE_TOL_3D / 10.0;

/// The upstream `bUFromLeft` / `bVFromLeft` flag as a span side (`TRUE` is
/// [`Side::Left`]).
pub const fn side(from_left: bool) -> Side {
    if from_left {
        Side::Left
    } else {
        Side::Right
    }
}

/// `Evaluate` flags: both sides from the left, the upper half only, and the given
/// zero-tangent handling (upstream's `(uv, h, h, TRUE, TRUE, TRUE, .., bNonZero)`).
pub const fn upper_flags(non_zero_tangents: bool) -> EvaluateFlags {
    EvaluateFlags {
        u_side: Side::Left,
        v_side: Side::Left,
        only_upper_half: true,
        non_zero_tangents,
    }
}

/// `D[i][j]` of an evaluation matrix (zero when the evaluation did not fill it).
pub fn at(m: &[Vec<Vec3>], i: usize, j: usize) -> Vec3 {
    m.get(i)
        .and_then(|r| r.get(j))
        .copied()
        .unwrap_or(Vec3::ZERO)
}

/// `B[i][j]` of a first-derivative block (zero outside it).
pub fn block_at(b: &[[Vec3; 2]; 2], i: usize, j: usize) -> Vec3 {
    b.get(i)
        .and_then(|r| r.get(j))
        .copied()
        .unwrap_or(Vec3::ZERO)
}

/// The first-derivative block `[[D, Dv], [Du, Duv]]` of an evaluation matrix,
/// indexed `[i][j]` like upstream's `SmVector3d[2][2]`.
pub fn first_block(m: &[Vec<Vec3>]) -> [[Vec3; 2]; 2] {
    [[at(m, 0, 0), at(m, 0, 1)], [at(m, 1, 0), at(m, 1, 1)]]
}

// ---- evaluation wrappers (generic over SurfaceEvaluate) -----------------------------------

/// Entry `[i][j]` of an evaluation matrix (`i` times in `u`, `j` times in `v`).
pub fn at_checked(m: &[Vec<Vec3>], i: usize, j: usize) -> Result<Vec3> {
    m.get(i).and_then(|r| r.get(j)).copied().ok_or_else(|| {
        SolidError::invalid_input(
            "surface::surface::p1::evaluate",
            "evaluation matrix too small",
        )
    })
}

/// `Evaluate` flags: the given sides, the upper half, the given zero-tangent handling.
pub const fn side_flags(u_side: Side, v_side: Side, non_zero_tangents: bool) -> EvaluateFlags {
    EvaluateFlags {
        u_side,
        v_side,
        only_upper_half: true,
        non_zero_tangents,
    }
}

/// The point and the first and second partial derivatives at a surface point
/// ([`evaluate_2nd_derivatives`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SecondDerivatives {
    /// `rPoint`.
    pub point: Point3,
    /// `rDU`.
    pub du: Vec3,
    /// `rDV`.
    pub dv: Vec3,
    /// `rDUV`.
    pub duv: Vec3,
    /// `rDUU`.
    pub duu: Vec3,
    /// `rDVV`.
    pub dvv: Vec3,
}

// ---- surface caches (CacheMakeOrValidate) --------------------------------------------------

/// The tessellation tolerances `CacheMakeOrValidate` gives a new surface cache.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CacheTolerances {
    /// The chord height tolerance: 1/40th of the size estimate (1/15th when both
    /// degrees are at most 2).
    pub chord_height_tol: f64,
    /// The angle tolerance in radians: 20 degrees (40 when both degrees are at most
    /// 2).
    pub angle_tol_rad: f64,
}

/// The cache options of [`cache_tolerances`] (the other options at their defaults).
pub fn cache_options(tol: CacheTolerances) -> SurfaceCacheOptions {
    SurfaceCacheOptions {
        chord_height_tolerance: tol.chord_height_tol,
        ang_tol_rad: tol.angle_tol_rad,
        ..SurfaceCacheOptions::default()
    }
}

// ---- bounding boxes -------------------------------------------------------------------

/// The boxes [`Surface::calculate_bounding_box`] computes (those asked for).
#[derive(Debug, Clone, Default)]
pub struct SurfaceBoxes {
    /// The axis-aligned box (`pNormalBox`).
    pub normal_box: Option<Extent3d>,
    /// The non-axis-aligned box (`pPseudoBox`).
    pub pseudo_box: Option<PseudoBox>,
    /// The box of the normal vectors (`pPolarBox`).
    pub polar_box: Option<PolarBox>,
}

/// The solution object of [`Surface::create_silhouette_curves`]'s surface cache (its
/// trace solves keep no objects).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SilhouetteObject;

impl SolutionObject for SilhouetteObject {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Surface
    }
}

/// The traced curve named by the solutions of [`Surface::create_silhouette_curves`]'s
/// `GlobalPropertyAnalysis` (upstream's `pCurve`): its natural interval, which
/// `IdenticalSolutions` scales its merge tolerance by.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SilhouetteCurve {
    pub natural_interval: Extent1d,
}

impl SolutionObject for SilhouetteCurve {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.natural_interval)
    }
}

/// `knots[i]`, or `InvalidInput` where upstream reads past its knot array (a
/// continuity array longer than the knots).
pub fn knot_at(knots: &[f64], i: usize) -> Result<f64> {
    knots.get(i).copied().ok_or(SolidError::invalid_input(
        "surface::surface::p1::Surface::domain_with_continuity",
        "fewer knots than continuities",
    ))
}

/// The `match` arm that cannot be reached (kinds already narrowed).
pub fn unreachable_kind<T>() -> Result<T> {
    Err(SolidError::invalid_input(OP_BOX, "unexpected surface kind"))
}

/// Whether `t` is the type code of a surface class (`IsKindOf(SmSurface_TYPE)`):
/// the codes from `SURF_BASE_TYPE + 1` below the topology codes.
pub const fn is_surface_type(t: i64) -> bool {
    t > 15000 && t < 16000
}

/// The least slope, against its own length, at which a UV curve leaves a domain's side for
/// good ([`leaves_side`]): a trim's fitting noise along a side (1e-9 over 1e-2) is far below.
pub const LEAVES_SIDE_SLOPE: f64 = 1.0e-3;

/// The normal section of a surface evaluation in `direction`
/// (`smsurf_EvaluateNormalSection`): the unit tangent in that direction (the
/// projection onto the principal directions; zero when it vanishes) and the
/// curvature by Euler's theorem.
///
/// # Errors
///
/// Those of [`evaluate_geometric`] and of the unitizations.
pub fn evaluate_normal_section(eval: &mut [[Vec3; 3]; 3], direction: Vec3) -> Result<(Vec3, f64)> {
    // compute SurfacePoint Properties from parametric evaluation
    let g = evaluate_geometric(eval)?;
    let mut prin_kv1 = g.principle_curvature_vector1;
    let mut prin_kv2 = g.principle_curvature_vector2;

    // unitize surfaceTangents in principle curvature directions
    if prin_kv1.length_squared() > EFF_ZERO_SQ {
        prin_kv1 = prin_kv1.unitize()?;
    }
    if prin_kv2.length_squared() > EFF_ZERO_SQ {
        prin_kv2 = prin_kv2.unitize()?;
    }

    // get tangentVector in crDirection
    let plane_proj = prin_kv1 * prin_kv1.dot(direction) + prin_kv2 * prin_kv2.dot(direction);

    // when tangentVector is degenerate - quit
    if plane_proj.length_squared() < EFF_ZERO_SQ {
        return Ok((Vec3::ZERO, 0.0));
    }

    // unitize and output the tangentVector
    let plane_proj = plane_proj.unitize()?;

    // Now calculate the curvature using Euler's theorem.
    let cos_theta = plane_proj.dot(prin_kv1);
    let sin_theta = if cos_theta >= 1.0 || cos_theta <= -1.0 {
        0.0 // Can happen, due to noise.
    } else {
        (1.0 - cos_theta * cos_theta).sqrt()
    };

    let curvature = g.principle_curvature1 * cos_theta * cos_theta
        + g.principle_curvature2 * sin_theta * sin_theta;
    Ok((plane_proj, curvature))
}

/// The body of `SmSurface::ConvertDomainFromNURBSToSTEP`, with the surface's virtual
/// `ConvertUVFromNURBSToSTEP` as `to_step` (shared by [`Surface`] and the surfaces of
/// revolution, which reach it without a [`Surface`] wrapper).
///
/// # Errors
///
/// Those of `to_step`; `SetMinMax`'s `InvalidInput` (a reversed `u` interval).
pub fn convert_domain_from_nurbs_to_step_with(
    nurb_domain: &Extent2d,
    to_step: impl Fn(Point2) -> Result<Point2>,
) -> Result<Extent2d> {
    let min_step_uv = to_step(nurb_domain.min())?;
    let max_step_uv = to_step(nurb_domain.max())?;

    // set output - InsideOut swaps the GenCurve min to max traversal direction
    let mut d = Extent2d::new();
    d.set_min_max_coords(
        min_step_uv.x,
        min2(min_step_uv.y, max_step_uv.y),
        max_step_uv.x,
        max2(min_step_uv.y, max_step_uv.y),
    )?;
    Ok(d)
}

/// The fraction of the domain, in `u` and in `v`, a step of `CoverCoincidentSurface`'s
/// drops may cover before [`crossed_seam_or_pole`] calls it a crossing of a seam or a pole
/// (`sdMaxStepRatio`, local to `sm_CrossedSeamOrPole` upstream; at file scope in the
/// SolidCraft fork, tangency-labs/smlib@16bf1cb, so WR-599's seam-jump test reads the
/// same limit).
pub const MAX_STEP_RATIO: f64 = 0.4;

/// `sm_GetSurfaceToEvaluate`: the original surface of the cache owning `node`'s tree
/// ([`original_surface`]).
///
/// # Errors
///
/// Those of [`original_surface`].
pub fn surface_to_evaluate<O: Copy + PartialEq>(tree: &Tree<O>, node: &TreeNode<O>) -> Result<O> {
    original_surface(tree, node)
}

/// Whether the tree of a surface cache owner kind `owner` is a surface cache's
/// (`IsKindOf(SmSurfaceCache_TYPE)`: surface, trimmed and tessellation caches).
pub const fn is_surface_cache_owner(owner: Option<TreeOwner>) -> bool {
    matches!(
        owner,
        Some(TreeOwner::SurfaceCache | TreeOwner::TrimSrfCache | TreeOwner::TessSrfCache)
    )
}

/// A failed native classification has caller-specific keep/remove behavior; a
/// malformed identity or dangling Rust arena reference is not a native status.
pub fn ignore_native_classification<T>(result: Result<T>) -> Result<Option<T>> {
    match result {
        Err(error @ (SolidError::InvalidInput { .. } | SolidError::NotFound { .. })) => Err(error),
        native => ignored(native),
    }
}

// ---- SmDropCurveFail copy constructor --------------------------------------------------

impl<O: SolutionObject> DropCurveFail<O> {
    /// The copy constructor: every member of `other`; the UV curves are copied only
    /// when `other` has a context.
    #[must_use]
    pub fn copy_of(other: &Self) -> Self {
        let mut copy = other.clone();
        if !other.has_context {
            copy.uv_curves.clear();
        }
        copy
    }
}

/// The parameter domain of a solve's operand (see [`SolveOperands`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OperandDomain {
    /// A curve and its natural interval (`GetNaturalInterval`).
    Curve(Extent1d),
    /// A surface and its natural UV domain (`GetNaturalUVDomain`).
    Surface(Extent2d),
}

/// The operands of a curve/surface or surface/surface solve as its solutions name
/// them: each operand's handle and parameter domain, which `IdenticalSolutions`
/// reads through upstream's objects (`&crCurve`, `this`, `&crOtherSurface`). A
/// handle's own hooks answer first.
#[derive(Debug, Clone, Copy)]
pub struct SolveOperands<O> {
    /// The handles of the operands and their domains.
    pub operands: [Option<(O, OperandDomain)>; 2],
}

impl<O: SolutionObject> crate::geom::solution_array::ParameterDomains<O> for SolveOperands<O> {
    fn natural_interval(&self, curve: &O) -> Option<Extent1d> {
        curve.natural_interval().or_else(|| {
            self.operands.iter().flatten().find_map(|(h, d)| match d {
                OperandDomain::Curve(ivl) if h == curve => Some(*ivl),
                _ => None,
            })
        })
    }

    fn natural_uv_domain(&self, surface: &O) -> Option<Extent2d> {
        surface.natural_uv_domain().or_else(|| {
            self.operands.iter().flatten().find_map(|(h, d)| match d {
                OperandDomain::Surface(domain) if h == surface => Some(*domain),
                _ => None,
            })
        })
    }
}

/// Copies an evaluation matrix `m` into the flat caller array `d` (entry
/// `i * (hv + 1) + j`): every entry, or only the upper half (`i + j <= hu`) when
/// `only_upper_half` is set, leaving the others untouched.
pub fn copy_written(
    m: &[Vec<Vec3>],
    hu: usize,
    hv: usize,
    only_upper_half: bool,
    d: &mut [Vec3],
    op: &'static str,
) -> Result<()> {
    for i in 0..=hu {
        for j in 0..=hv {
            if only_upper_half && i + j > hu {
                continue;
            }
            let v = m
                .get(i)
                .and_then(|row| row.get(j))
                .copied()
                .ok_or_else(|| SolidError::invalid_input(op, "evaluation matrix too small"))?;
            let slot = d
                .get_mut(i * (hv + 1) + j)
                .ok_or_else(|| SolidError::invalid_input(op, "derivative array too short"))?;
            *slot = v;
        }
    }
    Ok(())
}

/// The next depth of a curve bounded, STEP or volume chain walk, `InvalidInput` past
/// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
pub fn nesting_depth(depth: usize, op: &'static str) -> Result<usize> {
    if depth >= crate::surface::surface::p2::MAX_GEOMETRY_NESTING {
        return Err(SolidError::invalid_input(
            op,
            "surface chain deeper than MAX_GEOMETRY_NESTING",
        ));
    }
    Ok(depth + 1)
}

/// Trim-cache construction also treats invalid topology as a mandatory error.
pub fn ignored_trim_cache_result<T>(result: Result<T>) -> Result<Option<T>> {
    match result {
        Err(error @ (SolidError::InvalidInput { .. } | SolidError::NotFound { .. })) => Err(error),
        other => ignored_surface_result(other),
    }
}

/// The value of a surface call whose ordinary upstream status is ignored.
/// Control errors must leave the caller before it reads a fallback value.
pub fn ignored_surface_result<T>(r: Result<T>) -> Result<Option<T>> {
    ignored(r)
}

/// The curvature vector, at `point`, of the profile of a surface of revolution about the
/// axis through `axis_point` along `axis` (the curve its generatrix traces in the
/// half-plane through the axis and `point`), from the generatrix's first and second
/// derivatives `d1` and `d2` there. Not upstream (solidcraft#18018's review: the side was
/// read from the generatrix's own curvature, which is not the profile's off a plane through
/// the axis). With `Y = point - foot` (the foot as [`axis_foot`]), `z = a . Y`, the radial
/// part `R = Y - a z` and `rho = |R|`: `rho' = e . d1` (`e = R / rho`), `rho'' = (R . d2 +
/// |d1 - a z'|^2 - rho'^2) / rho`, `z' = a . d1`, `z'' = a . d2`, and the plane curve
/// `(rho, z)`'s curvature vector mapped back along `e` and `a`. For a generatrix in a
/// plane through the axis it is the generatrix's own. All NaN within `tol` of the axis
/// (`rho <= tol`: no side to read there), for a zero tangent, or where the foot cannot be
/// found: the caller reads elsewhere, or refuses a NaN side.
pub fn profile_curvature(
    axis_point: Point3,
    axis: Vec3,
    point: Point3,
    d1: Vec3,
    d2: Vec3,
    tol: f64,
) -> Vec3 {
    let nan = Vec3::new(f64::NAN, f64::NAN, f64::NAN);
    let a = axis / axis.length();
    let Some((foot, _)) = axis_foot(axis_point, axis, point) else {
        return nan;
    };
    let y = point - foot;
    let radial = y - a * a.dot(y);
    let rho = radial.length();
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(rho > tol && rho > 0.0) {
        return nan;
    }
    let e = radial / rho;
    let r1 = e.dot(d1);
    let z1 = a.dot(d1);
    let t1 = d1 - a * z1;
    let r2 = (radial.dot(d2) + t1.dot(t1) - r1 * r1) / rho;
    let z2 = a.dot(d2);
    let speed_sq = r1 * r1 + z1 * z1;
    let along = (r2 * r1 + z2 * z1) / speed_sq;
    let kr = (r2 - r1 * along) / speed_sq;
    let kz = (z2 - z1 * along) / speed_sq;
    e * kr + a * kz
}
