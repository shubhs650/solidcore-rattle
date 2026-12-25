// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p1` has in this crate, besides all that the crates below have under this name.


use crate::error::ignored;
use crate::error::query::QueryFailure;
use crate::geom::certified::{above, gamma};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::PointClassType;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::{NOW, NOZ};
use crate::surface::surface::p4::NoObject;
use crate::topology::face::p2 as fp2;
use crate::topology::shell::{self, ShellType};
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::vertex;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::LoopuseStart;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::{EntityRef, Result, SolidError};
pub const OP_POINT: &str = "query::face::p1::point_3d_classify";
pub const OP_EDGE_CURVE: &str = "query::face::p1::edge_curve_on_classify";

// ---- SmFace::Point3DClassify ---------------------------------------------------------------

/// The optional arguments of [`point_3d_classify`]; [`Default`] gives upstream's
/// defaults (`pOptGuessUV = NULL`, `bTgtLoopsOnly = FALSE`, `pOptTgtLoops = NULL`,
/// `bUVSpaceOkay = TRUE`).
#[derive(Debug, Clone, Copy)]
pub struct Point3dClassifyOptions<'a> {
    /// `pOptGuessUV`: a guess for a local point drop before the global one.
    pub guess_uv: Option<Point2>,
    /// `bTgtLoopsOnly`: only classify against [`Point3dClassifyOptions::tgt_loops`].
    pub tgt_loops_only: bool,
    /// `pOptTgtLoops`: with `tgt_loops_only`, the loops to classify against (`None` or
    /// empty: the outer loop).
    pub tgt_loops: Option<&'a [LoopId]>,
    /// `bUVSpaceOkay`: UV-space classification may be tried when the 3D one is doubtful.
    pub uv_space_okay: bool,
}

impl Default for Point3dClassifyOptions<'_> {
    fn default() -> Self {
        Self {
            guess_uv: None,
            tgt_loops_only: false,
            tgt_loops: None,
            uv_space_okay: true,
        }
    }
}

/// The UV start of the first solution of a point solve.
pub fn solution_uv(parameters: &[f64]) -> Result<Point2> {
    let missing = || SolidError::invalid_input(OP_POINT, "point solve without parameters");
    Ok(Point2::new(
        *parameters.first().ok_or_else(missing)?,
        *parameters.get(1).ok_or_else(missing)?,
    ))
}

// ---- SmFace::EdgeCurveOnClassify -----------------------------------------------------------

/// Why a sector classification may be wrong (`SmClassifyProblem`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ClassifyProblem {
    /// `SM_CP_NONE`: the classification can be trusted.
    #[default]
    None = 0,
    /// `SM_CP_VERTEX_ON_SINGULARITY`.
    VertexOnSingularity = 1,
    /// `SM_CP_TOGGLED_CLASSIFICATION`: growing step-offs changed it once.
    ToggledClassification = 2,
    /// `SM_CP_SHORT_SECTOR_EDGEUSE1`: the first edge use is shorter than the step-off.
    ShortSectorEdgeuse1 = 3,
    /// `SM_CP_SHORT_SECTOR_EDGEUSE2`: the second edge use is shorter than the step-off.
    ShortSectorEdgeuse2 = 4,
    /// `SM_CP_SHORT_INTERVAL`: the curve interval is shorter than the step-off.
    ShortInterval = 5,
    /// `SM_CP_SEESAW_CLASSIFICATION`: growing step-offs changed it more than once.
    SeesawClassification = 6,
    /// `SM_CP_UNRESOLVED_CLASSIFICATION`: the iteration limit was reached.
    UnresolvedClassification = 7,
}

/// The answers of [`edge_curve_on_classify`] (`rbIsInsideFace`, `rbPossibleProblem`,
/// `reClassifyProblem`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CurveOnClassification {
    /// Whether the classified curve segment is inside the face.
    pub inside: bool,
    /// Whether a classification reported a possible problem.
    pub possible_problem: bool,
    /// The problem of the last classification that reported one.
    pub problem: ClassifyProblem,
}

/// The arguments of [`edge_curve_on_classify`] after the edge and curve.
#[derive(Debug, Clone, Copy)]
pub struct EdgeCurveOnOptions {
    /// `dEdgeParam`: the edge parameter of the edge/curve intersection.
    pub edge_param: f64,
    /// `crCurveInterval`: the range of interest of the curve.
    pub curve_interval: Extent1d,
    /// `eCurveOrientation`: [`OrientType::Same`] for the curve segment after the
    /// intersection, [`OrientType::Opposite`] for the one before.
    pub curve_orientation: OrientType,
    /// `d3dCurveTolerance`: the zone tolerance of the curve's object.
    pub curve_tolerance: f64,
    /// `bUVSpaceOkay` (upstream default `TRUE`).
    pub uv_space_okay: bool,
    /// `lFaceIndx`, for debugging a target face (upstream default `SM_UNDEF_ULONG`).
    pub face_index: Option<u64>,
}

impl EdgeCurveOnOptions {
    /// The required arguments with upstream's defaults for the others.
    #[must_use]
    pub const fn new(
        edge_param: f64,
        curve_interval: Extent1d,
        curve_orientation: OrientType,
        curve_tolerance: f64,
    ) -> Self {
        Self {
            edge_param,
            curve_interval,
            curve_orientation,
            curve_tolerance,
            uv_space_okay: true,
            face_index: None,
        }
    }
}
