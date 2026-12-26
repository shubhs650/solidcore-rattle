// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::p2::*;
pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;

use std::borrow::Cow;
use std::sync::{Arc, Mutex, PoisonError};

use super::p1::ignored_surface_result;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::CurvePropertyType;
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
use crate::intersect::curve_class::ResetOptions;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{
    EvaluateFlags, OrientType, SkinnedSurfaceOptions, TrimOptions,
};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::surface::ball_patch::BALL_PATCH_TYPE;
use crate::surface::plane::p2::PlaneIntersectWarning;
use crate::surface::procedural_blend::PROCEDURAL_BLEND_TYPE;
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::topology::database_io::DatabaseReader;
use crate::topology::FaceId;
/// `SmBSplineSurface_TYPE`.
pub const B_SPLINE_SURFACE_TYPE: i64 = SURF_BASE_TYPE + 2;
/// `SmPlane_TYPE`.
pub const PLANE_TYPE: i64 = SURF_BASE_TYPE + 11;
/// `SmCone_TYPE`.
pub const CONE_TYPE: i64 = SURF_BASE_TYPE + 12;
/// `SmCylinder_TYPE`.
pub const CYLINDER_TYPE: i64 = SURF_BASE_TYPE + 13;
/// `SmSphere_TYPE`.
pub const SPHERE_TYPE: i64 = SURF_BASE_TYPE + 14;
/// `SmTorus_TYPE`.
pub const TORUS_TYPE: i64 = SURF_BASE_TYPE + 15;
/// `SmSurfOfRevolution_TYPE`.
pub const SURF_OF_REVOLUTION_TYPE: i64 = SURF_BASE_TYPE + 20;
/// `SmSurfOfExtrusion_TYPE`.
pub const SURF_OF_EXTRUSION_TYPE: i64 = SURF_BASE_TYPE + 30;
/// `SmCurveBoundedSurface_TYPE`.
pub const CURVE_BOUNDED_SURFACE_TYPE: i64 = SURF_BASE_TYPE + 45;
/// `SmSrfInVolume_TYPE`.
pub const SRF_IN_VOLUME_TYPE: i64 = SURF_BASE_TYPE + 218;
/// `SmOffsetSurface_TYPE`.
pub const OFFSET_SURFACE_TYPE: i64 = SURF_BASE_TYPE + 400;
/// `SmSTEPSurface_TYPE`.
pub const STEP_SURFACE_TYPE: i64 = SURF_BASE_TYPE + 410;

/// `GetTypeString()` of `SmSurface`.
pub const TYPE_STRING: &str = "SmSurface_TYPE";
/// `GetClassString()` of `SmSurface`.
pub const CLASS_STRING: &str = "SmSurface";

const OP_BASE: &str = "surface::surface::p2::Surface";
pub const OP_MIRROR: &str = "surface::surface::p2::Surface::create_mirror_surface";
pub const OP_READ: &str = "surface::surface::p2::Surface::read_from_db";
pub const OP_EVAL: &str = "surface::surface::p2::SurfaceEval::eval";
pub const OP_DERIV: &str = "surface::surface::p2::DerivSurfDefinition";
const OP_GEOM: &str = "surface::surface::p2::evaluate_geometric";
const OP_DROP: &str = "surface::surface::p2::drop_vectors";
const OP_BREAKS: &str = "surface::surface::p2::set_up_breaks";
pub const OP_CURVE_ON_CLASSIFY: &str = "surface::surface::p2::Surface::curve_on_classify";

/// `SM_ERR` of a base-class default.
pub fn base_err() -> SolidError {
    SolidError::surface(OP_BASE, SurfaceFailure::UnsupportedSurfaceKind)
}

// ---- the surface object ---------------------------------------------------------------

/// Not upstream (#16982 review): runs a kind's reversal `edit` on `s`, putting `s` back as
/// it was when the edit fails, so a reversal either completes (the NURB reversed and the
/// analytic data rebuilt from it) or changes nothing.
pub fn reverse_or_restore<T: Clone>(s: &mut T, edit: impl FnOnce(&mut T) -> Result<()>) -> Result<()> {
    let before = s.clone();
    let result = edit(s);
    if result.is_err() {
        *s = before;
    }
    result
}

pub const OP_KIND_WITH_NURB: &str = "surface::surface::p2::Surface::kind_with_nurb";

/// Maximum nesting of wrapper geometry (offset, STEP, curve-bounded, in-volume and
/// generated surfaces; offset, projected, on-surface, in-volume, iso and composite
/// curves; volume map chains), counted across curves, surfaces and volumes.
///
/// Every wrapper constructor and setter checks it, so the recursive dispatch,
/// cloning and destruction of nested geometry stay bounded on wasm32 (no stack
/// guard page). Upstream fixtures nest at most 3 levels; equal to the database
/// reader's [`MAX_READ_NESTING`](crate::topology::database_io::MAX_READ_NESTING).
pub const MAX_GEOMETRY_NESTING: usize = 32;

/// The entries [`PendingGeometry`] holds without a heap allocation.
pub const PENDING_INLINE: usize = 8;

/// The kind of an intersection curve (`SmTsectCurveType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TsectCurveType {
    /// `SM_TC_UNKNOWN`.
    #[default]
    Unknown = 0,
    /// `SM_TC_TOUCHING`: a single point where the surfaces touch.
    Touching = 1,
    /// `SM_TC_CROSSING`: the surface normals are not parallel.
    Crossing = 2,
    /// `SM_TC_TANGENT`: the surfaces touch along a curve.
    Tangent = 3,
    /// `SM_TC_COINCIDENT`: the surfaces butt up against one another.
    Coincident = 4,
    /// `SM_TC_NEAR_TANGENT`: a small angle of intersection.
    NearTangent = 5,
    /// `SM_TC_REGION_BOUNDARY`: bounds a region of coincidence.
    RegionBoundary = 6,
}

/// The box of the starts of one loop of [`join_touching_loops`], all finite.
#[derive(Debug, Clone, Copy)]
pub struct LoopStartBox {
    pub lo: Point3,
    pub hi: Point3,
}

impl LoopStartBox {
    /// Whether every point of `self` is farther than `tol` from every point of `other`
    /// along some axis. With `tol` above the tolerance by more than the rounding of a
    /// distance ([`join_skip_tolerance`]), each pair of their starts is then at least the
    /// tolerance apart as `Point3::distance` computes it: the rounded difference of two
    /// coordinates is no smaller than the rounded gap between the boxes (rounding is
    /// monotone), and its square neither underflows (the gap is above `1e-150`) nor rounds
    /// the distance below it by more than a few units in the last place.
    pub fn apart_from(&self, other: &Self, tol: f64) -> bool {
        let gap =
            |lo_a: f64, hi_a: f64, lo_b: f64, hi_b: f64| (lo_b - hi_a > tol) || (lo_a - hi_b > tol);
        gap(self.lo.x, self.hi.x, other.lo.x, other.hi.x)
            || gap(self.lo.y, self.hi.y, other.lo.y, other.hi.y)
            || gap(self.lo.z, self.hi.z, other.lo.z, other.hi.z)
    }
}

/// The gap past which [`LoopStartBox::apart_from`] passes a pair of loops over: the
/// tolerance and a margin far above the rounding of a computed distance. `None` (nothing
/// is passed over) for a tolerance that is not finite, is below `1e-150` (where squares
/// of coordinate differences may underflow) or above `1e150`.
pub fn join_skip_tolerance(tol_3d: f64) -> Option<f64> {
    (tol_3d.is_finite() && (1e-150..=1e150).contains(&tol_3d)).then_some(tol_3d * (1.0 + 1e-6))
}

/// `SmSurface::AdjustSTEPUVDomain`: `SM_ERR`.
pub fn base_adjust_step_uv_domain() -> Result<()> {
    Err(base_err())
}

/// `SmSurface::DropPointFast`: `SM_ERR`.
pub fn base_drop_point_fast<O>() -> Result<SolutionArray<O>> {
    Err(base_err())
}

/// `SmSurface::Evaluate`: `SM_ERR`.
pub fn base_evaluate() -> Result<Vec<Vec<Vec3>>> {
    Err(base_err())
}

/// `SmSurface::EvaluatePoint`: `SM_ERR`.
pub fn base_evaluate_point() -> Result<Point3> {
    Err(base_err())
}

/// `SmSurface::GetNaturalUVDomain`: reports `SM_ERR` and returns the degenerate
/// domain `(0,0)-(0,0)`.
#[must_use]
pub const fn base_natural_uv_domain() -> Extent2d {
    Extent2d::from_bounds(0.0, 0.0, 0.0, 0.0)
}

/// `SmSurface::GetDegree`: reports `SM_ERR` and returns `SM_ERR` (1001) as the
/// degree.
#[must_use]
pub const fn base_degree() -> usize {
    SM_ERR as usize
}

/// `SmSurface::GetNumberControlPoints`: `0`.
#[must_use]
pub const fn base_number_control_points() -> usize {
    0
}

/// `SmSurface::GetMaxAnalyticDomain`: reports `SM_ERR` and returns an initialised
/// (empty) domain.
#[must_use]
pub const fn base_max_analytic_domain() -> Extent2d {
    Extent2d::new()
}

/// `SmSurface::IsBilinear`: `FALSE`.
#[must_use]
pub const fn base_is_bilinear() -> bool {
    false
}

/// `SmSurface::IsParallelToVector`: `FALSE`.
#[must_use]
pub const fn base_is_parallel_to_vector() -> bool {
    false
}

/// `SmSurface::Reverse`, `Reparameterize`, `SwapUV`, `Transform` and
/// `TrimWithDomain`: `SM_ERR`.
pub fn base_edit() -> Result<()> {
    Err(base_err())
}

/// `SmSurface::STEPInversion`: `SM_ERR`.
pub fn base_step_inversion() -> Result<(Point2, LocationType)> {
    Err(base_err())
}

/// `SmSurface::GetKnots`: clears the outputs and fails with `SM_ERR`.
pub fn base_knots() -> Result<(Vec<f64>, Vec<usize>)> {
    Err(base_err())
}

/// `SmSurface::ConvertUVFromSTEPToNURBS` and `ConvertUVFromNURBSToSTEP`: the
/// identity.
#[must_use]
pub const fn base_convert_uv(uv: Point2) -> Point2 {
    uv
}

/// `SmSurface::GetNormalLimit`: the smallest believable cross product of unit
/// vectors, `1e-8`.
#[must_use]
pub const fn normal_limit() -> f64 {
    1.0e-8
}

/// The edit notification hook of [`Surface::swap_uv_notifying`]: called with the
/// edited surface's identity slot, its type code and `SM_NO_PRE_EDIT` /
/// `SM_NO_POST_EDIT`.
pub type SurfaceEditNotify<'a> =
    dyn FnMut(&mut IdentitySlot, i64, NotifyOperation) -> Result<()> + 'a;

/// `sm_GetOriginalSurface`: the surface of the surface cache owning the tree of
/// `node` (its handle, `SmSurfaceCache::GetSurface`).
///
/// # Errors
///
/// `SM_ERR` when the tree is not owned by a surface cache or the cache has no
/// surface handle (upstream signals and reads through the owner anyway).
pub fn original_surface<O: Copy + PartialEq>(tree: &Tree<O>, _node: &TreeNode<O>) -> Result<O> {
    const OP: &str = "surface::surface::p2::original_surface";
    match tree.owner() {
        Some(TreeOwner::SurfaceCache | TreeOwner::TrimSrfCache | TreeOwner::TessSrfCache) => tree
            .owner_object()?
            .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::CacheWithoutSurfaceHandle)),
        _ => Err(SolidError::surface(
            OP,
            SurfaceFailure::TreeNotOfSurfaceCache,
        )),
    }
}

/// The members of a [`SurfaceEval`] its lazy normal evaluations write.
pub struct EvalStateMut<'a> {
    /// `m_sPVV`.
    pub pvv: &'a mut [[Vec3; 3]; 3],
    /// `m_sSectTangent`.
    pub sect_tangent: &'a mut Vec3,
    /// `m_dSectCurvature`.
    pub sect_curvature: &'a mut f64,
    /// `m_bNormalSet`.
    pub normal_set: &'a mut bool,
    /// `m_bSectDirSet`.
    pub sect_dir_set: &'a mut bool,
}

// ---- SmDerivSurfDefinition ----------------------------------------------------------------

/// How the take-off direction of a derivative surface is chosen
/// (`SmTangencyType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TangencyType {
    /// `SM_TT_NO_TANGENCY` (surface boundary).
    NoTangency = 0,
    /// `SM_TT_TAN_TO_EDGES` (surface boundary).
    TanToEdges = 1,
    /// `SM_TT_MATCH_NEIGHBORS` (surface boundary).
    MatchNeighbors = 2,
    /// `SM_TT_DIR_TO_REFERENCE_CURVE` (surface boundary).
    DirToReferenceCurve = 3,
    /// `SM_TT_G1_FROM_CURVE` (base curve).
    G1FromCurve = 4,
    /// `SM_TT_ALONG_VECTOR` (base curve).
    AlongVector = 5,
    /// `SM_TT_PERPENDICULAR_TO_VECTOR` (base curve).
    PerpendicularToVector = 6,
    /// `SM_TT_PARALLEL_TO_CURVATURE` (base curve).
    ParallelToCurvature = 7,
    /// `SM_TT_PERPENDICULAR_TO_CURVATURE` (base curve).
    PerpendicularToCurvature = 8,
}

impl TangencyType {
    /// The enumerator of an upstream value, `None` outside the enum.
    #[must_use]
    pub const fn from_code(code: u64) -> Option<Self> {
        Some(match code {
            0 => Self::NoTangency,
            1 => Self::TanToEdges,
            2 => Self::MatchNeighbors,
            3 => Self::DirToReferenceCurve,
            4 => Self::G1FromCurve,
            5 => Self::AlongVector,
            6 => Self::PerpendicularToVector,
            7 => Self::ParallelToCurvature,
            8 => Self::PerpendicularToCurvature,
            _ => return None,
        })
    }
}

/// The continuity a derivative or blend surface is built for (`SmCurvatureType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurvatureType {
    /// `SM_CT_NO_CURVATURE`: ruled surface.
    NoCurvature = 0,
    /// `SM_CT_G2_FROM_SURFACE`.
    G2FromSurface = 1,
    /// `SM_CT_G3_FROM_SURFACE`.
    G3FromSurface = 2,
    /// `SM_CT_G2_FROM_CURVE`.
    G2FromCurve = 3,
    /// `SM_CT_FROM_PARAMETERS`.
    FromParameters = 4,
}

impl CurvatureType {
    /// The enumerator of an upstream value, `None` outside the enum.
    #[must_use]
    pub const fn from_code(code: u64) -> Option<Self> {
        Some(match code {
            0 => Self::NoCurvature,
            1 => Self::G2FromSurface,
            2 => Self::G3FromSurface,
            3 => Self::G2FromCurve,
            4 => Self::FromParameters,
            _ => return None,
        })
    }
}

/// The connection of a blend surface to the surfaces it blends
/// (`SmBlendEndType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlendEndType {
    /// `SM_BE_NO_CUSP`: smooth at both edges.
    NoCusp = 0,
    /// `SM_BE_1ST_CUSP`: cusped at the first edge.
    FirstCusp = 1,
    /// `SM_BE_2ND_CUSP`: cusped at the second edge.
    SecondCusp = 2,
    /// `SM_BE_BOTH_CUSP`: cusped at both edges.
    BothCusp = 3,
}

impl BlendEndType {
    /// The enumerator of an upstream value, `None` outside the enum.
    #[must_use]
    pub const fn from_code(code: u64) -> Option<Self> {
        Some(match code {
            0 => Self::NoCusp,
            1 => Self::FirstCusp,
            2 => Self::SecondCusp,
            3 => Self::BothCusp,
            _ => return None,
        })
    }
}

/// The sample values the cross sections of [`DerivSurfDefinition::create_cross_section_curves`]
/// interpolate: start (and optionally end) positions and derivatives, one entry per
/// cross section.
#[derive(Debug, Clone, Copy, Default)]
pub struct CrossSectionValues<'a> {
    /// `rStartPos`.
    pub start_pos: &'a [Vec3],
    /// `rStart1stDerivs`.
    pub start_1st_derivs: &'a [Vec3],
    /// `pOptStart2ndDerivs`.
    pub start_2nd_derivs: Option<&'a [Vec3]>,
    /// `pOptStart3rdDerivs`.
    pub start_3rd_derivs: Option<&'a [Vec3]>,
    /// `pOptEndPos`.
    pub end_pos: Option<&'a [Vec3]>,
    /// `pOptEnd1stDerivs`.
    pub end_1st_derivs: Option<&'a [Vec3]>,
    /// `pOptEnd2ndDerivs`.
    pub end_2nd_derivs: Option<&'a [Vec3]>,
    /// `pOptEnd3rdDerivs`.
    pub end_3rd_derivs: Option<&'a [Vec3]>,
}

/// `SM_IS_CONTAINED(c, a, b)`: `c` inside the closed interval between `a` and `b`
/// grown by their scaled zero.
pub fn is_contained(c: f64, a: f64, b: f64) -> bool {
    let z = scaled_zero2(&a, &b);
    (a <= (c + z) && (c - z) <= b) || (b <= (c + z) && (c - z) <= a)
}

/// `smos_Max` of two doubles.
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub(crate) use crate::error::SM_ERR_UNKNOWN;

/// What a curve drop left on its failure record ([`DropCurveFail`]; upstream's
/// `m_sFailStatus`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DropOutcome {
    /// The drop succeeded (`SM_SUCCESS`).
    Dropped,
    /// No drop has written the record ([`SM_ERR_UNKNOWN`], upstream's uninitialised member).
    Unset,
    /// The drop gave up, and why.
    Stopped(DropStop),
}

impl DropOutcome {
    /// The outcome an upstream status names: `SM_SUCCESS` dropped, [`SM_ERR_UNKNOWN`]
    /// unset, any other status a stop ([`DropStop::from_status`]).
    #[must_use]
    pub const fn from_status(status: i32) -> Self {
        match status {
            SM_ERR_UNKNOWN => Self::Unset,
            _ => match DropStop::from_status(status) {
                Some(stop) => Self::Stopped(stop),
                None => Self::Dropped,
            },
        }
    }

    /// The upstream status of this outcome (the inverse of [`DropOutcome::from_status`]),
    /// which the goldens record while they record statuses.
    #[must_use]
    pub const fn status(self) -> i32 {
        match self {
            Self::Dropped => crate::error::SM_SUCCESS,
            Self::Unset => SM_ERR_UNKNOWN,
            Self::Stopped(stop) => stop.status(),
        }
    }

    /// The stop a caller reads from the record as a failure: `None` for a drop that
    /// succeeded, [`DropStop::Unrecorded`] for a record no drop wrote.
    #[must_use]
    pub const fn stop(self) -> Option<DropStop> {
        match self {
            Self::Dropped => None,
            Self::Unset => Some(DropStop::Unrecorded),
            Self::Stopped(stop) => Some(stop),
        }
    }
}

/// `SM_SS_NONE` (`SmTypes.h`): no singular sides.
pub const SS_NONE: u64 = 0;

/// The failure and recovery paths of `CreateUVTrimCurve`, `DropCurve` and
/// `DropAndTrimCurve` (`SmCreateUVTrimCurvePathType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CreateUvTrimCurvePathType {
    /// `SM_CTC_UNKNOWN`.
    #[default]
    Unknown = 0,
    /// `SM_CTC_OKAY`.
    Okay,
    /// `SM_CTC_FROM_CRVONSURF`.
    FromCrvOnSurf,
    /// `SM_CTC_REVERSEDROP_RECOVERY`.
    ReverseDropRecovery,
    /// `SM_CTC_TWOSINGULARENDPTS_RECOVERY`.
    TwoSingularEndPtsRecovery,
    /// `SM_CTC_SHORTPIECE_SEAMCROSS_RECOVERY`.
    ShortPieceSeamCrossRecovery,
    /// `SM_CTC_PICKONESEAM_RECOVERY`.
    PickOneSeamRecovery,
    /// `SM_CTC_10PERCENT_SEAMCROSS_RECOVERY`.
    TenPercentSeamCrossRecovery,
    /// `SM_CTC_1PERCENT_UVTRIMCURVETRIM_RECOVERY1`.
    OnePercentUvTrimCurveTrimRecovery1,
    /// `SM_CTC_1PERCENT_UVTRIMCURVETRIM_RECOVERY2`.
    OnePercentUvTrimCurveTrimRecovery2,
    /// `SM_CTC_1PERCENT_EDGETRIM_RECOVERY1`.
    OnePercentEdgeTrimRecovery1,
    /// `SM_CTC_1PERCENT_EDGETRIM_RECOVERY2`.
    OnePercentEdgeTrimRecovery2,
    /// `SM_CTC_1PERCENT_CURVETRIM_RECOVERY`.
    OnePercentCurveTrimRecovery,
    /// `SM_CTC_101POINTDROP_DEGENCURVE_RECOVERY`.
    PointDropDegenCurveRecovery,
    /// `SM_CTC_101POINTDROP_FITCURVE_RECOVERY`.
    PointDropFitCurveRecovery,
    /// `SM_CTC_ALLRECOVERIES_FAIL`.
    AllRecoveriesFail,
    /// `SM_CTC_DROPCURVE_OKAY`.
    DropCurveOkay,
    /// `SM_CTC_DEGENSURFACE_FAIL`.
    DegenSurfaceFail,
    /// `SM_CTC_DROPDOMAIN_UNCONTAINED_FAIL`.
    DropDomainUncontainedFail,
    /// `SM_CTC_FIRSTDROP_UNCONTAINED_FAIL`.
    FirstDropUncontainedFail,
    /// `SM_CTC_BAD_FIND_DEGENPARAM_WARNING`.
    BadFindDegenParamWarning,
    /// `SM_CTC_KEPT_BEYOND_TOL_DROP`.
    KeptBeyondTolDrop,
    /// `SM_CTC_DROPSTARTPOINT_FAIL`.
    DropStartPointFail,
    /// `SM_CTC_SPLIT_DROPSTEP_FAIL`.
    SplitDropStepFail,
    /// `SM_CTC_DROPANDTRIMCURVE_OKAY`.
    DropAndTrimCurveOkay,
}

impl CreateUvTrimCurvePathType {
    /// Every enumerator, in upstream order (the index is the upstream value).
    pub const ALL: [Self; 25] = [
        Self::Unknown,
        Self::Okay,
        Self::FromCrvOnSurf,
        Self::ReverseDropRecovery,
        Self::TwoSingularEndPtsRecovery,
        Self::ShortPieceSeamCrossRecovery,
        Self::PickOneSeamRecovery,
        Self::TenPercentSeamCrossRecovery,
        Self::OnePercentUvTrimCurveTrimRecovery1,
        Self::OnePercentUvTrimCurveTrimRecovery2,
        Self::OnePercentEdgeTrimRecovery1,
        Self::OnePercentEdgeTrimRecovery2,
        Self::OnePercentCurveTrimRecovery,
        Self::PointDropDegenCurveRecovery,
        Self::PointDropFitCurveRecovery,
        Self::AllRecoveriesFail,
        Self::DropCurveOkay,
        Self::DegenSurfaceFail,
        Self::DropDomainUncontainedFail,
        Self::FirstDropUncontainedFail,
        Self::BadFindDegenParamWarning,
        Self::KeptBeyondTolDrop,
        Self::DropStartPointFail,
        Self::SplitDropStepFail,
        Self::DropAndTrimCurveOkay,
    ];

    /// The enumerator of an upstream value, `None` outside the enum.
    #[must_use]
    pub fn from_code(code: u64) -> Option<Self> {
        Self::ALL.get(usize::try_from(code).ok()?).copied()
    }
}

/// What a failed `DropCurve` had computed (`SmDropCurveFail`), for
/// `SmEdgeuse::CreateUVTrimCurve`'s recoveries. `O` names the objects upstream
/// keeps pointers to (they are never dereferenced).
#[derive(Debug, Clone)]
pub struct DropCurveFail<O> {
    /// `m_sFailStatus`: how the drop ended ([`DropOutcome::Unset`] when unused).
    pub outcome: DropOutcome,
    /// `m_lFromCall`: 0 unused, 1 `DropCurve`, 2 `DropAndTrimCurve`, 3
    /// `CreateUVTrimCurve`.
    pub from_call: u64,
    /// `m_eCreatePathType`.
    pub create_path_type: CreateUvTrimCurvePathType,
    /// `m_cpContext != NULL`.
    pub has_context: bool,
    /// `m_sUVDomain`.
    pub uv_domain: Extent2d,
    /// `m_cp3dSurface`.
    pub surface: Option<O>,
    /// `m_cp3dCurve`.
    pub curve: Option<O>,
    /// `m_sInterval`.
    pub interval: Extent1d,
    /// `m_sApproxTol3d`.
    pub approx_tol_3d: f64,
    /// `m_dMaxDropToSurfArg`.
    pub max_drop_to_surf_arg: f64,
    /// `m_dMaxApproxDev`.
    pub max_approx_dev: f64,
    /// `m_pUVCurvesArg`.
    pub uv_curves_arg: Option<O>,
    /// `m_bKeepAllDropCurves` (`SmBoolean`: 0, 1 or [`UNSURE`]).
    pub keep_all_drop_curves: i32,
    /// `m_bDegenCurve`.
    pub degen_curve: i32,
    /// `m_bDegenSurfU`.
    pub degen_surf_u: i32,
    /// `m_bDegenSurfV`.
    pub degen_surf_v: i32,
    /// `m_bDropDomainIsContained`.
    pub drop_domain_is_contained: i32,
    /// `m_dMaxDropToSurf`.
    pub max_drop_to_surf: f64,
    /// `m_sSolutions`.
    pub solutions: SolutionArray<O>,
    /// `m_sUVCurves`: copies of the curves made before the failure.
    pub uv_curves: Vec<BSplineCurve>,
    /// `m_bClosedU`.
    pub closed_u: i32,
    /// `m_bClosedV`.
    pub closed_v: i32,
    /// `m_eSrfClosure`.
    pub srf_closure: SurfParamType,
    /// `m_sSrfPolePoints`.
    pub srf_pole_points: Vec<Point3>,
    /// `m_sSrfPoleNormals`.
    pub srf_pole_normals: Vec<Vec3>,
    /// `m_lSingularities`.
    pub singularities: u64,
    /// `m_lApproxSingularities`.
    pub approx_singularities: u64,
    /// `m_sCtrlPoly`.
    pub ctrl_poly: Vec<Point3>,
    /// `m_sKnots`.
    pub knots: Vec<f64>,
    /// `m_pBrep` (kept by [`DropCurveFail::un_init`] and [`DropCurveFail::set`]).
    pub brep: Option<O>,
}

/// The arguments of [`DropCurveFail::set`] (`SmDropCurveFail::Set`); the defaults
/// are upstream's for the optional ones.
#[derive(Debug, Clone)]
pub struct DropCurveFailArgs<'a, O> {
    /// arg 1, `sFailStatus`.
    pub outcome: DropOutcome,
    /// arg 2, `lFromCall`.
    pub from_call: u64,
    /// arg 3, `eCreatePathType`.
    pub create_path_type: CreateUvTrimCurvePathType,
    /// arg 4, `cpContext != NULL`.
    pub has_context: bool,
    /// arg 5, `sUVDomain`.
    pub uv_domain: Extent2d,
    /// arg 6, `cp3dSurface`.
    pub surface: Option<O>,
    /// arg 7, `cp3dCurve`.
    pub curve: Option<O>,
    /// arg 8, `sInterval`.
    pub interval: Extent1d,
    /// arg 9, `sApproxTol3d`.
    pub approx_tol_3d: f64,
    /// arg 10, `dMaxDropToSurfArg`.
    pub max_drop_to_surf_arg: f64,
    /// arg 11, `dMaxApproxDev`.
    pub max_approx_dev: f64,
    /// arg 12, `pUVCurvesArg`.
    pub uv_curves_arg: Option<O>,
    /// arg 13, `bKeepAllDropCurves`.
    pub keep_all_drop_curves: i32,
    /// arg 14, `bDegenCurve`.
    pub degen_curve: i32,
    /// arg 15, `bDegenSurfU`.
    pub degen_surf_u: i32,
    /// arg 16, `bDegenSurfV`.
    pub degen_surf_v: i32,
    /// arg 17, `bDropDomainIsContained`.
    pub drop_domain_is_contained: i32,
    /// arg 18, `dMaxDropToSurf`.
    pub max_drop_to_surf: f64,
    /// arg 19, `bClosedU` (default `UNSURE`).
    pub closed_u: i32,
    /// arg 20, `bClosedV` (default `UNSURE`).
    pub closed_v: i32,
    /// arg 21, `eSrfClosure` (default `SM_SP_UNKNOWN`).
    pub srf_closure: SurfParamType,
    /// arg 22, `pSrfPolePoints` (default `NULL`).
    pub srf_pole_points: Option<&'a [Point3]>,
    /// arg 23, `pSrfPoleNormals` (default `NULL`).
    pub srf_pole_normals: Option<&'a [Vec3]>,
    /// arg 24, `lSingularities` (default `SM_SS_NONE`).
    pub singularities: u64,
    /// arg 25, `lApproxSingularities` (default `SM_SS_NONE`).
    pub approx_singularities: u64,
    /// arg 26, `pSolutions` (default `NULL`).
    pub solutions: Option<&'a SolutionArray<O>>,
    /// arg 27, `pCtrlPoly` (default `NULL`).
    pub ctrl_poly: Option<&'a [Point3]>,
    /// arg 28, `pKnots` (default `NULL`).
    pub knots: Option<&'a [f64]>,
    /// arg 29, `pUVCurves` (default `NULL`): copied only with a context.
    pub uv_curves: Option<&'a [BSplineCurve]>,
}

impl<O> Default for DropCurveFailArgs<'_, O> {
    fn default() -> Self {
        Self {
            outcome: DropOutcome::Unset,
            from_call: 0,
            create_path_type: CreateUvTrimCurvePathType::Unknown,
            has_context: false,
            uv_domain: Extent2d::new(),
            surface: None,
            curve: None,
            interval: Extent1d::new(),
            approx_tol_3d: UNDEF_DOUBLE,
            max_drop_to_surf_arg: UNDEF_DOUBLE,
            max_approx_dev: UNDEF_DOUBLE,
            uv_curves_arg: None,
            keep_all_drop_curves: UNSURE,
            degen_curve: UNSURE,
            degen_surf_u: UNSURE,
            degen_surf_v: UNSURE,
            drop_domain_is_contained: UNSURE,
            max_drop_to_surf: -1.0,
            closed_u: UNSURE,
            closed_v: UNSURE,
            srf_closure: SurfParamType::Unknown,
            srf_pole_points: None,
            srf_pole_normals: None,
            singularities: SS_NONE,
            approx_singularities: SS_NONE,
            solutions: None,
            ctrl_poly: None,
            knots: None,
            uv_curves: None,
        }
    }
}

impl<O: SolutionObject> Default for DropCurveFail<O> {
    /// `SmDropCurveFail()`: [`DropCurveFail::un_init`] with no B-rep.
    fn default() -> Self {
        let mut s = Self {
            outcome: DropOutcome::Unset,
            from_call: 0,
            create_path_type: CreateUvTrimCurvePathType::Unknown,
            has_context: false,
            uv_domain: Extent2d::new(),
            surface: None,
            curve: None,
            interval: Extent1d::new(),
            approx_tol_3d: UNDEF_DOUBLE,
            max_drop_to_surf_arg: UNDEF_DOUBLE,
            max_approx_dev: UNDEF_DOUBLE,
            uv_curves_arg: None,
            keep_all_drop_curves: 0,
            degen_curve: 0,
            degen_surf_u: 0,
            degen_surf_v: 0,
            drop_domain_is_contained: 0,
            max_drop_to_surf: UNDEF_DOUBLE,
            solutions: SolutionArray::new(),
            uv_curves: Vec::new(),
            closed_u: 0,
            closed_v: 0,
            srf_closure: SurfParamType::Unknown,
            srf_pole_points: Vec::new(),
            srf_pole_normals: Vec::new(),
            singularities: 0,
            approx_singularities: 0,
            ctrl_poly: Vec::new(),
            knots: Vec::new(),
            brep: None,
        };
        s.un_init();
        s
    }
}

impl<O: SolutionObject> DropCurveFail<O> {
    /// Resets to the unused state (`UnInit`); the B-rep is kept.
    pub fn un_init(&mut self) {
        self.outcome = DropOutcome::Unset; // mem 1
        self.from_call = 0;
        self.create_path_type = CreateUvTrimCurvePathType::Unknown; // mem 3

        // DropCurve(Input args)
        self.has_context = false; // mem 4
        self.uv_domain.init(); // mem 5
        self.surface = None; // mem 6
        self.curve = None; // mem 7
        self.interval.init(); // mem 8
        self.approx_tol_3d = UNDEF_DOUBLE; // mem 9
        self.max_drop_to_surf_arg = UNDEF_DOUBLE; // mem 10
        self.max_approx_dev = UNDEF_DOUBLE; // mem 11
        self.uv_curves_arg = None; // mem 12
        self.keep_all_drop_curves = UNSURE; // mem 13

        self.degen_curve = UNSURE; // mem 14
        self.degen_surf_u = UNSURE; // mem 15
        self.degen_surf_v = UNSURE; // mem 16
        self.drop_domain_is_contained = UNSURE; // mem 17

        self.max_drop_to_surf = -1.0; // mem 18

        self.solutions.reset(); // mem 19
        self.uv_curves.clear(); // mem 20

        self.closed_u = UNSURE; // mem 21
        self.closed_v = UNSURE; // mem 22
        self.srf_closure = SurfParamType::Unknown; // mem 23
        self.srf_pole_points.clear(); // mem 24
        self.srf_pole_normals.clear(); // mem 25

        self.singularities = SS_NONE; // mem 26
        self.approx_singularities = SS_NONE; // mem 27

        self.ctrl_poly.clear(); // mem 28
        self.knots.clear(); // mem 29
                            // mem 30 - don't clear the Brep pointer
    }

    /// Whether the record is unused (`IsUnInit`).
    #[must_use]
    pub const fn is_un_init(&self) -> bool {
        matches!(self.outcome, DropOutcome::Unset)
    }

    /// Records a failure (`Set`): every member from `args`; the arrays are copied
    /// (the UV curves only with a context); the B-rep is kept.
    pub fn set(&mut self, args: &DropCurveFailArgs<'_, O>) {
        self.outcome = args.outcome;
        self.from_call = args.from_call;
        self.create_path_type = args.create_path_type;
        // DropCurve(Input args)
        self.has_context = args.has_context;
        self.uv_domain = args.uv_domain;
        self.surface = args.surface;
        self.curve = args.curve;
        self.interval = args.interval;
        self.approx_tol_3d = args.approx_tol_3d;
        self.max_drop_to_surf_arg = args.max_drop_to_surf_arg;
        self.max_approx_dev = args.max_approx_dev;
        self.uv_curves_arg = args.uv_curves_arg;
        self.keep_all_drop_curves = args.keep_all_drop_curves;

        // DropCurve Degen Geom classification
        self.degen_curve = args.degen_curve;
        self.degen_surf_u = args.degen_surf_u;
        self.degen_surf_v = args.degen_surf_v;

        // DropCurve input Domain check
        self.drop_domain_is_contained = args.drop_domain_is_contained;

        // DropCurve surface classification
        self.max_drop_to_surf = args.max_drop_to_surf;
        self.solutions.reset();
        if let Some(s) = args.solutions {
            self.solutions.append(s);
        }
        self.uv_curves.clear();
        if let Some(curves) = args.uv_curves {
            if args.has_context {
                self.uv_curves.extend(curves.iter().cloned());
            }
        }

        self.closed_u = args.closed_u;
        self.closed_v = args.closed_v;
        self.srf_closure = args.srf_closure;
        self.srf_pole_points.clear();
        if let Some(p) = args.srf_pole_points {
            self.srf_pole_points.extend_from_slice(p);
        }
        self.srf_pole_normals.clear();
        if let Some(n) = args.srf_pole_normals {
            self.srf_pole_normals.extend_from_slice(n);
        }
        self.singularities = args.singularities;
        self.approx_singularities = args.approx_singularities;

        // copy array state
        self.ctrl_poly.clear();
        if let Some(c) = args.ctrl_poly {
            self.ctrl_poly.extend_from_slice(c);
        }
        self.knots.clear();
        if let Some(k) = args.knots {
            self.knots.extend_from_slice(k);
        }
        // mem 30: the Brep must be set explicitly by the caller
    }

    /// `operator=`: a copy of `other`, whose UV curves are copied only when it has
    /// a context.
    pub fn assign(&mut self, other: &Self) {
        let mut copy = other.clone();
        if !other.has_context {
            copy.uv_curves.clear();
        }
        *self = copy;
    }
}

// ---- standalone surface numerics (smsurf_*) ------------------------------------------------

/// The second derivative of a curve on a surface `S(C(s))` by the chain rule
/// (`smsurf_LiftSecondDerivative`): `cs`, `css` are the UV curve's first and second
/// derivatives, the rest the surface's first and second partial derivatives.
#[must_use]
pub fn lift_second_derivative(
    cs: Vec3,
    css: Vec3,
    du: Vec3,
    dv: Vec3,
    duu: Vec3,
    duv: Vec3,
    dvv: Vec3,
) -> Vec3 {
    css.x * du + css.y * dv + cs.x * cs.x * duu + 2.0 * cs.x * cs.y * duv + cs.y * cs.y * dvv
}

/// The third derivative of a curve on a surface `S(C(s))` by the chain rule
/// (`smsurf_LiftThirdDerivative`).
#[must_use]
pub fn lift_third_derivative(
    cs: Vec3,
    css: Vec3,
    csss: Vec3,
    su: Vec3,
    sv: Vec3,
    suu: Vec3,
    suv: Vec3,
    svv: Vec3,
    suuu: Vec3,
    suuv: Vec3,
    suvv: Vec3,
    svvv: Vec3,
) -> Vec3 {
    csss.x * su
        + csss.y * sv
        + 3.0 * cs.x * css.x * suu
        + 3.0 * (css.x * cs.y + css.y * cs.x) * suv
        + 3.0 * cs.y * css.y * svv
        + cs.x * cs.x * cs.x * suuu
        + 3.0 * cs.x * cs.x * cs.y * suuv
        + 3.0 * cs.x * cs.y * cs.y * suvv
        + cs.y * cs.y * cs.y * svvv
}

/// Scales STEP derivatives from per-radian to per-degree in the angular parameters
/// (`smsurf_ScaleSTEPAngularDerivatives`): `derivatives[i * (hv + 1) + j]` (the
/// derivative `i` times in `u`, `j` times in `v`) is multiplied by
/// `(PI/180)^(i [u angular] + j [v angular])`; mixed derivatives with
/// `i + j > min(hu, hv)` are left alone.
///
/// # Errors
///
/// `InvalidInput` when `derivatives` holds fewer than `(hu + 1) * (hv + 1)` values.
pub fn scale_step_angular_derivatives(
    derivatives: &mut [Vec3],
    highest_u_deriv: usize,
    highest_v_deriv: usize,
    u_is_angular: bool,
    v_is_angular: bool,
) -> Result<()> {
    let rad_per_deg = PI / 180.0;
    let u_scale = if u_is_angular { rad_per_deg } else { 1.0 };
    let v_scale = if v_is_angular { rad_per_deg } else { 1.0 };
    let max_mixed_order = highest_u_deriv.min(highest_v_deriv);
    let mut u_factor = 1.0;
    for i in 0..=highest_u_deriv {
        let mut factor = u_factor;
        for j in 0..=highest_v_deriv {
            if !(i != 0 && j != 0 && i + j > max_mixed_order) {
                let d = derivatives.get_mut(i * (highest_v_deriv + 1) + j).ok_or(
                    SolidError::invalid_input(
                        "surface::surface::p2::scale_step_angular_derivatives",
                        "derivative array too short",
                    ),
                )?;
                *d *= factor;
            }
            factor *= v_scale;
        }
        u_factor *= u_scale;
    }
    Ok(())
}

/// The geometric properties of a surface point ([`evaluate_geometric`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeometricProperties {
    /// `rdGaussianCurvature`: `K1 * K2`.
    pub gaussian_curvature: f64,
    /// `rdNormalCurvature`: the mean curvature `(K1 + K2) / 2`.
    pub normal_curvature: f64,
    /// `rdPrincipleCurvature1`: `K1`, the larger principal curvature.
    pub principle_curvature1: f64,
    /// `rdPrincipleCurvature2`: `K2`.
    pub principle_curvature2: f64,
    /// `rEFGOfFirstFundForm`: `[E, F, G]` of the first fundamental form.
    pub efg_of_first_fund_form: Vec3,
    /// `rLMNOfSecondFundForm`: `[L, M, N]` of the second fundamental form.
    pub lmn_of_second_fund_form: Vec3,
    /// `rPrincipleCurvatureVector1`: unit tangent in the first principal direction.
    pub principle_curvature_vector1: Vec3,
    /// `rPrincipleCurvatureVector2`: unit tangent in the second principal direction.
    pub principle_curvature_vector2: Vec3,
}

/// Curvatures, fundamental forms and principal directions from an evaluation
/// matrix (`smsurf_EvaluateGeometric`): `eval[0][0]` position, `[1][0]` `Du`, `[0][1]`
/// `Dv`, `[1][1]` `Duv`, `[2][0]` `Duu`, `[0][2]` `Dvv`, and `[2][2]` an optional
/// normal used where `Du x Dv` vanishes. A vanishing first derivative in `eval` is
/// replaced by one rebuilt from the other and the normal (in place, as upstream).
///
/// # Errors
///
/// `SM_ERR` at a singular point (no normal) or where the fundamental forms
/// degenerate.
pub fn evaluate_geometric(eval: &mut [[Vec3; 3]; 3]) -> Result<GeometricProperties> {
    let err = || SolidError::surface(OP_GEOM, SurfaceFailure::SingularPoint);

    // local parametric surface properties
    let duv = eval[1][1];
    let duu = eval[2][0];
    let dvv = eval[0][2];
    let mut norm = eval[1][0].cross(eval[0][1]);

    // when parametric surface is singular at point
    if norm.length_squared() < EFF_ZERO_SQ {
        // Note that we often store the normal in [2][2]; try that one.
        norm = eval[2][2];
        if norm.length_squared() < EFF_ZERO_SQ {
            return Err(err());
        }
    } // end singular surface point check

    // normalize SurfaceNormal
    norm = norm.unitize()?;

    // If one of the first derivatives is zero - backwards derive what it was after
    // stepoff by crossing with normal.
    if eval[1][0].length_squared() < EFF_ZERO_SQ {
        eval[1][0] = eval[0][1].cross(norm);
    }
    if eval[0][1].length_squared() < EFF_ZERO_SQ {
        eval[0][1] = norm.cross(eval[1][0]);
    }
    let du = eval[1][0];
    let dv = eval[0][1];

    // compute the terms of the 1st and 2nd fundamental forms
    let e = du.dot(du);
    let f = du.dot(dv);
    let g = dv.dot(dv);
    let l = duu.dot(norm);
    let m = duv.dot(norm);
    let n = dvv.dot(norm);

    // get gaussian curvature checking for divide by zero
    let numer1 = l * n - m * m;
    let denom1 = e * g - f * f;
    if denom1.abs() <= EFF_ZERO * numer1.abs() {
        return Err(err());
    }
    let k = numer1 / denom1;

    // get mean curvature checking for divide by zero
    let numer2 = e * n - 2.0 * f * m + g * l;
    let denom2 = 2.0 * (e * g - f * f);
    if denom2.abs() <= EFF_ZERO * numer2.abs() {
        return Err(err());
    }
    let h = numer2 / denom2;

    // compute principal curvature values
    let mut hhk = h * h - k;
    // Not upstream: also zero below the rounding of `h * h - k` itself (four ulps of the
    // larger term). At an umbilic (a sphere: `h * h == k`) the difference is rounding, and
    // its square root split the two curvatures by ~1e-8 relative, which side of zero the
    // last bit fell on deciding whether a sphere read `1/r` twice.
    let rounding = 4.0 * f64::EPSILON * (h * h).max(k.abs());
    if hhk < EFF_ZERO_SQ || hhk <= rounding {
        // was SM_EFF_ZERO_SQRT, but it's a square
        hhk = 0.0; // [B16, 091015]
    }
    let tmp = sqrt(hhk);
    let k1 = h + tmp; // K1 is the larger (algebraically) principal curvature
    let k2 = h - tmp;

    let mut out = GeometricProperties {
        gaussian_curvature: k,
        normal_curvature: h,
        principle_curvature1: k1,
        principle_curvature2: k2,
        efg_of_first_fund_form: Vec3::new(e, f, g),
        lmn_of_second_fund_form: Vec3::new(l, m, n),
        principle_curvature_vector1: Vec3::UNDEF,
        principle_curvature_vector2: Vec3::UNDEF,
    };

    // Note that if the principle curvatures are equal then we have an umbilical point
    // or a planar point.
    let scaled_zero = EFF_ZERO_SQRT * (1.0 + k1.abs() + k2.abs());
    if (k1 - k2).abs() < scaled_zero {
        // For umbilical take any two orthoginal vectors.
        let v1 = du.unitize()?;
        let v2 = v1.cross(dv).cross(v1).unitize()?; // orthoganilize
        out.principle_curvature_vector1 = v1;
        out.principle_curvature_vector2 = v2;
        return Ok(out);
    }

    // Solve for V = v1*du + v2*dv holding v1 = 1
    let coeff = [e * m - f * l, e * n - g * l, f * n - g * m];
    let ans = solve_quadratic(&coeff, EFF_ZERO);
    let (mut v1, mut v2);
    if let Some(&a0) = ans.first() {
        v1 = du + a0 * dv;
        if v1.length_squared() < EFF_ZERO_SQ {
            v1 = du;
        }
        v2 = norm.cross(v1);
    } else {
        // Have some sort of bad matrix values. Just take any two perpendicular vectors
        // in the tangent plane. In case one was (near) zero, use the larger:
        if du.max_dimension() > dv.max_dimension() {
            v1 = du;
            v2 = norm.cross(v1);
        } else {
            v1 = dv;
            v2 = v1.cross(norm);
        }
    }

    // Pair each direction with its curvature by measuring the normal curvature along
    // v1 directly.
    {
        let w = v1;
        let wu = w.dot(du);
        let wv = w.dot(dv);
        let a = (g * wu - f * wv) / denom1; // dDenom1 = E*G - F*F, checked non-zero above
        let b = (-f * wu + e * wv) / denom1;
        let i = e * a * a + 2.0 * f * a * b + g * b * b;
        if i > EFF_ZERO_SQ {
            let kn1 = (l * a * a + 2.0 * m * a * b + n * b * b) / i;
            if (kn1 - k2).abs() < (kn1 - k1).abs() {
                core::mem::swap(&mut v1, &mut v2);
            }
        }
    }

    if v1.length_squared() > EFF_ZERO_SQ {
        v1 = v1.unitize()?;
    }
    if v2.length_squared() > EFF_ZERO_SQ {
        v2 = v2.unitize()?;
    }

    let norm_tmp = v1.cross(v2);
    if norm_tmp.dot(norm) < 0.0 {
        v2 = -v2;
    }

    out.principle_curvature_vector1 = v1;
    out.principle_curvature_vector2 = v2;
    Ok(out)
}

/// The shape of a surface at a point (`SmLocalSurfaceType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocalSurfaceType {
    /// `SM_LS_PLANAR`: both iso-parameter curves are planar.
    Planar = 0,
    /// `SM_LS_ELLIPTICAL`: both bend the same way (a bowl or hill).
    Elliptical = 1,
    /// `SM_LS_HYPERBOLIC`: they bend in different directions (a saddle).
    Hyperbolic = 2,
    /// `SM_LS_CYLINDRICAL`: only one of them is planar.
    Cylindrical = 3,
}

/// The side of the tangent plane an iso-parameter curve bends to
/// (`SmSurfaceSideType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceSideType {
    /// `SM_SS_ON`: in the plane perpendicular to the normal.
    On = 0,
    /// `SM_SS_ABOVE`: bends towards the normal.
    Above = 1,
    /// `SM_SS_BELOW`: bends away from the normal.
    Below = 2,
}

impl SurfaceSideType {
    /// The enumerator of an upstream value, `None` outside the enum.
    #[must_use]
    pub const fn from_code(code: u64) -> Option<Self> {
        Some(match code {
            0 => Self::On,
            1 => Self::Above,
            2 => Self::Below,
            _ => return None,
        })
    }
}

/// Classifies a surface point from its normal and second derivatives
/// (`smsurf_ComputeSurfacePointType`). The `u` classification is written to
/// `side_uu`; `want_side_vv` (`pOptSurfSideDVV !=
/// NULL`) only redirects the `v` side there, the `v` output is never written. (Upstream
/// crashes when the `v` side is requested without the `u` side; nothing is written
/// then.)
#[must_use]
pub fn compute_surface_point_type(
    normal: Vec3,
    duu: Vec3,
    dvv: Vec3,
    side_uu: Option<&mut SurfaceSideType>,
    want_side_vv: bool,
) -> LocalSurfaceType {
    // let tol = 10 * EFF_ZERO * (1+vector lengths)
    let tol = EFF_ZERO_SQRT * 10.0 * (1.0 + normal.length() + duu.length() + dvv.length());

    let dot_uu = normal.dot(duu);
    let dot_vv = normal.dot(dvv);

    let classify = |d: f64| {
        if d.abs() < tol {
            SurfaceSideType::On
        } else if d >= tol {
            SurfaceSideType::Above
        } else {
            SurfaceSideType::Below
        }
    };
    let surf_side_duu = classify(dot_uu);
    let surf_side_dvv = classify(dot_vv);

    // set outputs
    let mut side_uu = side_uu;
    if let Some(s) = side_uu.as_deref_mut() {
        *s = surf_side_duu;
    }
    if want_side_vv {
        if let Some(s) = side_uu {
            *s = surf_side_dvv;
        }
    }

    if surf_side_duu == SurfaceSideType::On && surf_side_dvv == SurfaceSideType::On {
        LocalSurfaceType::Planar
    } else if surf_side_duu == SurfaceSideType::On || surf_side_dvv == SurfaceSideType::On {
        LocalSurfaceType::Cylindrical
    } else if surf_side_duu == surf_side_dvv {
        LocalSurfaceType::Elliptical
    } else {
        LocalSurfaceType::Hyperbolic
    }
}

/// The UV components of `vectors` in the tangent plane spanned by `du` and `dv`
/// (`smsurf_DropVectors`): `vec ~ u * du + v * dv`. Zero tangents give zero
/// components; tangents shorter than `sqrt(SM_EFF_ZERO)` are unitised for the
/// fallback projection.
///
/// # Errors
///
/// `SM_ERR` when the tangents are parallel or the projected equations are singular.
pub fn drop_vectors(du: Vec3, dv: Vec3, vectors: &[Vec3]) -> Result<Vec<Vec2>> {
    let zero = Vec2::new(0.0, 0.0);
    let mut sdu = du;
    let mut sdv = dv;

    // check state - surface tangents must be nonZero
    let du_length_sq = sdu.length_squared();
    let dv_length_sq = sdv.length_squared();
    if du_length_sq < EFF_ZERO_SQ || dv_length_sq < EFF_ZERO_SQ {
        return Ok(vec![zero; vectors.len()]);
    }

    // unitize short tangent vectors (probably near singularities)
    if du_length_sq < EFF_ZERO {
        sdu = sdu.unitize_or_z();
    }
    if dv_length_sq < EFF_ZERO {
        sdv = sdv.unitize_or_z();
    }
    let norm = sdu.cross(sdv);

    // normalize the normal vector to make stable calculations near singularity cases
    if norm.length_squared() < EFF_ZERO_SQ {
        return Err(SolidError::surface(OP_DROP, SurfaceFailure::SingularPoint));
    }
    let norm = norm.unitize_or_z();

    // First, in regular cases, write the vector as a linear combination of the basis.
    let mut out = vec![zero; vectors.len()];
    let mut ok = false;
    for (slot, &vec) in out.iter_mut().zip(vectors) {
        match vec_lin_comb_two_vectors(du, dv, vec) {
            Ok(uv) => {
                *slot = uv;
                ok = true;
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {
                ok = false;
                break;
            }
        }
    }
    if ok {
        return Ok(out);
    }

    // Linear combination didn't work: project to plane, using unitized basis vectors.
    let mut plane = Axis2Placement::default();
    let orig = Vec3::new(0.0, 0.0, 0.0);
    let _ = plane.set_step_canonical(orig, norm, sdu);

    // for every vector being dropped
    for (slot, &vec) in out.iter_mut().zip(vectors) {
        // If drop vector is zero, then its projection is zero.
        if vec.length_squared() < EFF_ZERO_SQ {
            *slot = zero;
            continue;
        }

        // get in-plane 2d vectors for the sDU and sDV surface tangent vectors.
        let du_2d = plane_drop_point(&plane, sdu);
        let dv_2d = plane_drop_point(&plane, sdv);
        let vec_2d = plane_drop_point(&plane, vec);
        let eq1 = Vec3::new(du_2d.x, dv_2d.x, vec_2d.x);
        let eq2 = Vec3::new(du_2d.y, dv_2d.y, vec_2d.y);
        let sol = eq1.solve_two_linear_equations(eq2).map_err(|e| {
            Failure::new(OP_DROP, SurfaceFailure::VectorNotDropped)
                .caused_by(e)
                .into_error()
        })?;
        *slot = Vec2::new(sol.x, sol.y);
    }

    Ok(out)
}

// ---- file-static helpers -------------------------------------------------------------------

/// `sm_ConvertToParameterDelta`: the parameter step along a curve with tangent
/// `tangent` that moves by the projection of `delta` on it (`0` for a zero tangent).
#[must_use]
pub fn convert_to_parameter_delta(tangent: Vec3, delta: Vec3) -> f64 {
    let tan_len = tangent.length();
    if tan_len < EFF_ZERO {
        return 0.0;
    }
    let unit_tan = tangent / tan_len;
    let dot = unit_tan.dot(delta);
    dot / tan_len
}

/// `sm_MergeDoubleArrays`: merges two increasing sequences into one, values within
/// their scaled zero (`SM_ARE_SAME`) merged. When neither array is empty, the merge
/// stops as soon as one of them is exhausted (upstream drops the rest of the other).
#[must_use]
pub fn merge_double_arrays(params1: &[f64], params2: &[f64]) -> Vec<f64> {
    // low work - one or both of the arrays is empty
    if params1.is_empty() {
        return params2.to_vec();
    }
    if params2.is_empty() {
        return params1.to_vec();
    }

    let mut out = Vec::with_capacity(params1.len() + params2.len());
    let mut i1 = 0;
    let mut i2 = 0;
    while let (Some(&p1), Some(&p2)) = (params1.get(i1), params2.get(i2)) {
        // values within SM_EFF_ZERO of one another are merged into one
        if are_same(p1, p2) {
            out.push(p1);
            i1 += 1;
            i2 += 1;
        }
        // else add next smallest value to output
        else if p1 < p2 {
            out.push(p1);
            i1 += 1;
        } else {
            out.push(p2);
            i2 += 1;
        }
    }
    out
}

/// `s_MapUV`: `(u, v)` mirrored in the unit square along the directions with
/// negative `dir_u` / `dir_v`, then swapped for [`OrientType::Opposite`].
#[must_use]
pub fn map_uv(u: f64, v: f64, orient: OrientType, dir_u: f64, dir_v: f64) -> Point2 {
    let mut ret = Point2::new(u, v);
    if dir_u < 0.0 {
        ret.x = 1.0 - ret.x;
    }
    if dir_v < 0.0 {
        ret.y = 1.0 - ret.y;
    }
    if orient == OrientType::Opposite {
        ret = ret.swap_xy();
    }
    ret
}

/// `s_IsEven`.
#[must_use]
pub const fn is_even(num: i32) -> bool {
    (num / 2) * 2 == num
}

/// `sm_SetUpBreaks`: trims `breaks` to the values inside `ivl` and makes it start at
/// `ivl.min()` and end at `ivl.max()` (adding them when farther than
/// `SM_EFF_ZERO_SQRT`).
///
/// # Errors
///
/// `InvalidInput` for empty `breaks` (upstream reads past the array).
pub fn set_up_breaks(breaks: &mut Vec<f64>, ivl: &Extent1d) -> Result<()> {
    let empty = || SolidError::invalid_input(OP_BREAKS, "empty break array");
    loop {
        let first = *breaks.first().ok_or_else(empty)?;
        if ivl.contains_value(first, 0.0) {
            break;
        }
        breaks.remove(0);
        if breaks.is_empty() {
            breaks.push(ivl.min());
            break;
        }
    }
    let first = *breaks.first().ok_or_else(empty)?;
    if (first - ivl.min()).abs() > EFF_ZERO_SQRT {
        breaks.insert(0, ivl.min());
    }

    loop {
        let last = *breaks.last().ok_or_else(empty)?;
        if ivl.contains_value(last, 0.0) {
            break;
        }
        breaks.pop();
        if breaks.len() == 1 {
            break;
        }
    }
    let last = *breaks.last().ok_or_else(empty)?;
    if (last - ivl.max()).abs() > EFF_ZERO_SQRT {
        breaks.push(ivl.max());
    }
    Ok(())
}

/// Inserts `t` into the sorted `split_params` unless a value within `tol` is there.
pub fn insert_split(split_params: &mut Vec<f64>, t: f64, tol: f64) {
    let mut insert_index = split_params.len();
    let mut split = true;
    for (jj, &p) in split_params.iter().enumerate() {
        if (t - p).abs() < tol {
            split = false;
            break;
        } else if t < p {
            insert_index = jj;
            break;
        }
    }
    if split {
        split_params.insert(insert_index, t);
    }
}

/// `sm_CsArePerpenDisjoint`: true when no line from the curve node's span to the
/// surface node's Bezier patch can be perpendicular to both (the patch's normal
/// cone and the span's tangent cone are disjoint from the cone between the boxes).
///
/// # Errors
///
/// Those of `SmExtent3d::ComputeConeBoundTo`; [`SolidError::Unported`] once the
/// patch's polar box is needed (the `SmBezierPatch` of a tree node is held by the
/// surface cache, which this signature does not take). Production solves never
/// reach that: every `SmCSGlobalSolver` the port builds holds its surface cache and
/// runs [`cs_are_perpen_disjoint_in`]; this cache-less form serves solvers built
/// without one (tests, the `surface.surface_p2` runner's node-only cases).
pub fn cs_are_perpen_disjoint<O>(
    curve_tree: &Tree<O>,
    curve_node: &TreeNode<O>,
    surface_node: &TreeNode<O>,
) -> Result<bool> {
    // Surface node has a polar box
    if surface_node.aux_type == AuxDataType::BezierSurface
        || surface_node.aux_type == AuxDataType::BezierSurfaceHead
    {
        let (cone_vec, cone_angle_rad) = surface_node.bbox.cone_bound_to(&curve_node.bbox)?;
        if cone_angle_rad > PI / 2.0 {
            return Ok(false);
        }

        // SmBezierPatch::GetPolarBox is SurfaceCache::polar_box_unstored, but the patch
        // data lives in the surface cache, which a solver built with one passes to
        // cs_are_perpen_disjoint_in (every production CS solve; see the doc). Without
        // the cache the polar box is out of reach (then IsDisjointWithCone, and for a
        // curve span node the chord cone test smgu_ConesAreDisjointPerpen with the
        // span's turning angle plus 3 degrees).
        let _ = (curve_tree, cone_vec);
        return Err(SolidError::unported(
            "SmBezierPatch::GetPolarBox",
            "surface.surface_cache_p1",
        ));
    }

    // node does not have a polar box to check
    Ok(false)
}
