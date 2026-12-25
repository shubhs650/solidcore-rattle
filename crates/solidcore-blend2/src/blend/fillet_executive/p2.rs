// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p2` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use crate::blend::fillet_executive::p3::ContextMark;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_executive::p3::ExecutionOptions;
use crate::blend::fillet_geom::p1::{FilStatus, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_section::section::{GnSectionFsg, OperationScope};
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_standard_solver::p1::{
    BoundaryTrimmingType, FilletLaw, FilletLawKind, FilletSolverType, FilletSurfaceGeneratorType,
};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::Point3;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::Surface;

/// `SetFilletParameters`' note for a G^n section of another order or thumbweight (WR-685).
pub const GN_INVALID: &str =
    "SetFilletParameters: a G^n section's order must be 2 to 4 and its thumbweight below 1.";

pub const OP: &str = "blend::fillet_executive::p2";

/// A missing thing the executive built (upstream `NER`): a [`BlendFailure::Defect`]
/// keeping the status `SM_ERR_NULL_POINTER`, `why` saying why it is always there.
pub fn null_defect(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Why a solver's corner is always there when the law sequences are walked.
pub const CORNERS_BUILT: &str = "a filleted edge's solver has no corner at an end: the corners are \
     built at both ends of every solver's edge before the law sequences are walked";

/// Why a variable-radius change's rail and side edge uses always have edges.
pub const RAIL_EDGES: &str = "a variable-radius solver's rail or side edge use has no edge: a solver \
     rolls on an edge use of its edge, and its side edge use is one of the fillet geometry's, \
     each built on an edge";

/// Why a solver's rail and side edges are always there once its geometry is built.
pub const FILLET_EDGES_BUILT: &str = "a solver's fillet geometry has no rail, edge use or side \
     edge: the fillet B-rep is built with a rail and a side edge on every solver it maps";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// `SM_DEG2RAD(adeg)`: `adeg * (SM_PI / 180)`.
pub fn deg_to_rad(deg: f64) -> f64 {
    deg * (PI / 180.0)
}

// ---- fillet laws -------------------------------------------------------------------------

/// `SmFilletLaw::Evaluate(dParameter, crCurveInterval, bReverseOrientation, dValues)`
/// (`blend::fillet_executive::p1`).
pub fn law_evaluate(
    law: &mut FilletLaw,
    parameter: f64,
    interval: &Extent1d,
    reverse: bool,
) -> Result<[f64; 3]> {
    law.evaluate(parameter, interval, reverse)
}

// ---- adapter specs -----------------------------------------------------------------------

/// The fillet solver to allocate, with every constructor argument and the setters
/// `SurfaceSurfaceFillet` applies right after construction.
#[derive(Debug, Clone, Copy)]
pub enum SolverSpec<'a, O> {
    /// `SmConstantRadiusFS(ctx, dApproxTol, dAngTolRad, dTanTolRad, dRadius, pEU,
    /// pdOptSecondRadius)`.
    ConstantRadius {
        /// `dApproxTol`.
        approx_tol: f64,
        /// `dAngTolRad`.
        ang_tol_rad: f64,
        /// `dTanTolRad`.
        tan_tol_rad: f64,
        /// `dRadius`.
        radius: f64,
        /// `pEU`.
        edgeuse: O,
        /// `pdOptSecondRadius`: the offset of the second edge use's surface (`None` for
        /// null, the upstream call; the fork's `pOptSecondRadii` entry, f653ac9).
        second_radius: Option<f64>,
    },
    /// `SmConstantDistanceFS(ctx, dApproxTol, dAngTolRad, dTanTolRad, dRadius, pEU)`.
    ConstantDistance {
        /// `dApproxTol`.
        approx_tol: f64,
        /// `dAngTolRad`.
        ang_tol_rad: f64,
        /// `dTanTolRad`.
        tan_tol_rad: f64,
        /// `dRadius`.
        radius: f64,
        /// `pEU`.
        edgeuse: O,
    },
    /// `SmVariableRadiusFS(ctx, dApproxTol, dAngTolRad, dTanTolRad, dRadius, pEU,
    /// rLaw, bReverse)`.
    VariableRadius {
        /// `dApproxTol`.
        approx_tol: f64,
        /// `dAngTolRad`.
        ang_tol_rad: f64,
        /// `dTanTolRad`.
        tan_tol_rad: f64,
        /// `dRadius`.
        radius: f64,
        /// `pEU`.
        edgeuse: O,
        /// The law (`*(*pOptVarRadLaws)[ii]`).
        law: O,
        /// The law orientation argument (`FALSE` from `SetFilletParameters`).
        reverse: bool,
    },
    /// `SmSurfaceSurfaceFS(ctx, dTolerance, dAngTol, dTanTol, |r1|, |r2|, *pSur1,
    /// *pSur2, bOrient1, bOrient2, sGuess1, sGuess2)`, then `SetFilletTrimType` and
    /// `SetReverseTrim`.
    SurfaceSurface {
        /// `dTolerance`.
        tolerance: f64,
        /// `dAngTol`.
        ang_tol: f64,
        /// `dTanTol`.
        tan_tol: f64,
        /// The two absolute radii.
        radii: [f64; 2],
        /// `*pSur1`, `*pSur2`.
        surfaces: [&'a Surface; 2],
        /// `bOrient1`, `bOrient2`.
        orientations: [bool; 2],
        /// `sGuess1`, `sGuess2`.
        guesses: [Vec2; 2],
        /// `SetFilletTrimType(eFilTrimType)`.
        trim_type: BoundaryTrimmingType,
        /// `SetReverseTrim(bReverseTrim)`.
        reverse_trim: bool,
    },
}

/// An edge a picked edge runs on into across a seam's vertex
/// ([`FilletParametersAccess::parameters_runs_on_across_seams`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RunOn<O> {
    /// The index of the picked edge it continues, among the picked edges.
    pub source: usize,
    /// The edge.
    pub edge: O,
    /// Whether its blend edge use is on the other face of the two than the picked edge's.
    pub flipped: bool,
}

/// The arguments of `SetFilletParameters` (edge pointers, possibly different
/// parameters on each edge). A type or value list holds one entry for all edges or
/// one per edge.
#[derive(Debug, Clone, Copy)]
pub struct FilletParameters<'a, O> {
    /// `pBrep` (kept as the target when not null).
    pub brep: Option<O>,
    /// `rEdgePtrs`.
    pub edges: &'a [O],
    /// `rXSectTypes`.
    pub xsect_types: &'a [FilletSurfaceGeneratorType],
    /// `rRadiusTypes`.
    pub radius_types: &'a [FilletSolverType],
    /// `rRadiusValues`.
    pub radius_values: &'a [f64],
    /// `pOptVarRadLaws` (`None` for the null list; `None` entries are null laws).
    pub var_rad_laws: Option<&'a [Option<O>]>,
    /// `dApproxTol` (default if `<= SM_EFF_ZERO`: 10 times the B-rep tolerance).
    pub approx_tol: f64,
    /// `dAngTolDeg` (default if `<= SM_EFF_ZERO`: 20).
    pub ang_tol_deg: f64,
    /// `dTanTolDeg` (default if `<= SM_EFF_ZERO`: 10).
    pub tan_tol_deg: f64,
    /// `dXSectTol` (default if `<= SM_EFF_ZERO`: 0.05).
    pub xsect_tol: f64,
    /// `lContinuity` (header default 1).
    pub continuity: u32,
    /// `dThumbweight` (header default 1.0).
    pub thumbweight: f64,
    /// The fork's `pOptSecondRadii` (tangency-labs/smlib `f653ac9`; header default
    /// `NULL`, here `None`): one entry per edge, the offset of each constant-radius
    /// solver's second edge use's surface (`radius_values` gives the first's), for a
    /// chamfer with unequal setbacks. Read only for `SM_FS_CONST_RADIUS` edges.
    pub second_radii: Option<&'a [f64]>,
}

/// `SetFilletParameters`' factor from how accurately an edge is known to its solver's
/// approximation tolerance (`TOL_FACTOR`, "works well in practice").
pub const TOL_FACTOR: f64 = 4.0;

/// Whether one list entry serves all `n` edges (`TRUE`), one serves each (`FALSE`),
/// or neither (`UNSURE`, here `None`).
pub fn single(len: usize, n: usize) -> Option<bool> {
    if len == 1 {
        Some(true)
    } else if len == n {
        Some(false)
    } else {
        None
    }
}

// ---- SurfaceSurfaceFillet -----------------------------------------------------------------

/// The options of `SurfaceSurfaceFillet` after the two surfaces, radii and tolerance.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceFilletOptions {
    /// `lXSectType`: 0 linear, 1 approximated circular, 2 exact circular (default 2).
    pub xsect_type: u32,
    /// `dXSectAccuracy`: relative accuracy of the approximated circle (default 0.1).
    pub xsect_accuracy: f64,
    /// `eFilTrimType` (default `SM_BT_MAXIMAL`).
    pub trim_type: BoundaryTrimmingType,
    /// `lBaseTrimType`: 0 none, 1 normal, 2 reverse trim (default 0).
    pub base_trim_type: u32,
    /// `bMirror` (default `FALSE`).
    pub mirror: bool,
    /// `bComplement` (default `FALSE`).
    pub complement: bool,
}

impl Default for SurfaceFilletOptions {
    /// The header defaults.
    fn default() -> Self {
        Self {
            xsect_type: 2,
            xsect_accuracy: 0.1,
            trim_type: BoundaryTrimmingType::Maximal,
            base_trim_type: 0,
            mirror: false,
            complement: false,
        }
    }
}

/// Entry `i` of an intersection's UV curve list (`SM_ERR_NULL_POINTER` for a null
/// curve, which upstream dereferences).
pub fn uv(list: &[Option<Curve>], i: usize) -> Result<&Curve> {
    list.get(i).and_then(Option::as_ref).ok_or_else(|| {
        null_defect(
            "the offset surfaces' intersection has no UV curve at an index it lists: the \
                 intersection fills every curve slot it returns",
        )
    })
}
