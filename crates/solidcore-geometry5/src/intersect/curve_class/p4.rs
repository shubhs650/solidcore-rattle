// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p4` has in this crate, besides all that the crates below have under this name.


use super::p1::{missing_defect, EVAL_1ST};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::global_solver::SolverOperation;
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::are_same;
use crate::geom::tol::eff_zero;
use crate::geom::tol::scaled_zero2;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ANG_TOL_DEG;
use crate::intersect::curve_class::p1::CrvDirOnFaceType;
use crate::intersect::curve_class::p1::TouchData;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::edge as topo_edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as topo_eu3;
use crate::topology::face::p2 as face_p2;
use crate::topology::loopuse;
use crate::topology::vertex as topo_vertex;
use crate::topology::vertexuse as topo_vertexuse;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::VertexuseId;

pub const OP_CROSS: &str = "intersect::curve_class::p4::CurveClassification::get_loop_crossings";
use crate::error::intersect::IntersectFailure;

// ---- inputs and outputs -----------------------------------------------------------------

/// The arguments of the full constructor ([`CurveClassification::with_curve`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClassificationInit<O> {
    /// `cpCurve`: a 2d or 3d curve.
    pub curve: Option<O>,
    /// `crInterval`: the interval of the curve.
    pub interval: Extent1d,
    /// `cpUVCurve`: the associated UV trim curve (on surface 1 for intersections).
    pub uv_curve: Option<O>,
    /// `sSrcZoneTol3d`: the zone tolerance of the curve's source.
    pub src_zone_tol_3d: f64,
    /// `lOptDataSize`: the size of the caller-managed interval array (`pOptBorrowedData`
    /// itself is not modelled, see part 1).
    pub opt_data_size: usize,
    /// `bIsCurveOwned`.
    pub is_curve_owned: bool,
    /// `bIsCurveCurrent`.
    pub is_curve_current: bool,
    /// `cpSurface1`.
    pub surface1: Option<O>,
    /// `cpSurface2`.
    pub surface2: Option<O>,
    /// `cpUVCurve2`.
    pub uv_curve2: Option<O>,
    /// `cpTI`.
    pub ti: Option<O>,
}
