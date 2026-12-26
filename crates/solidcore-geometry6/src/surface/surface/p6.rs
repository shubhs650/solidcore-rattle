// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p6::*;
pub(crate) use ::solidcore_geometry5::surface::surface::p6::*;

use std::sync::{Arc, Mutex, OnceLock};

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::solution_array::{
    Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest as CurveBoxRequest;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use super::p2::{DerivSurfDefinition, TangencyType};
use super::p4::NoObject;
use super::p5::DropPointOptions;
use super::{Surface, SurfaceKind};
use crate::surface::surface_cache::p1::{BaseTreeMemo, PolarMemo};

/// The 3D trimming loop of a UV domain (`CreateNaturalUVTrimCurves`' outputs), one
/// entry per side kept.
#[derive(Debug, Clone)]
pub struct NaturalUvTrimCurves {
    /// `r3DTrimmingCurves`: the iso-parametric curve of each side.
    pub curves_3d: Vec<Curve>,
    /// `rUVTrimmingCurves`: the 2D `SmLine` of each side between its domain corners.
    pub uv_curves: Vec<Line>,
    /// `rOrients`: the orientation of each curve in the counter-clockwise loop.
    pub orients: Vec<OrientType>,
    /// `pOptMaxGap3d`: the achieved maximum gap of each iso curve.
    pub max_gaps_3d: Vec<f64>,
}

/// What [`sc_local_solve`] reads from its tree nodes and Bezier patch.
#[derive(Debug, Clone, Copy)]
pub struct ScLocalSolveNodes<'a> {
    /// `sm_GetSurfaceToEvaluate(pSurfaceNode, ..)`: the original surface of the
    /// surface node's cache.
    pub eval_surface: &'a Surface,
    /// `pBezPatch->mBA_pSurface`: the surface of the node's Bezier patch.
    pub patch_surface: &'a Surface,
    /// `pSurfaceNode->m_sBBox`.
    pub surface_box: Extent3d,
    /// `pCurveNode->m_sBBox` (`None`: no curve node).
    pub curve_box: Option<Extent3d>,
}
