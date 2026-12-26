// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p3::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions, PolarConversion};
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::OperationCategory;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::tol::contact_tol_3d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{Surface, SurfaceIntersection, TsectCurveType};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::gen_base;
use super::p1::gen_base_mut;
use super::p1::gen_with_out_of_bounds;
use super::p1::not_b_spline;
use super::p1::SurfOfRevolution;
use super::p1::SweepIsoFn;
use super::p1::OP_GEN;

impl SurfOfRevolution {
    // ---- copies and edits -----------------------------------------------------------

    /// The `SmBSplineSurface` base object, mutably: an edit of the NURB alone (an
    /// explicit `SmBSplineSurface::` call upstream) leaves the analytic data as it was
    /// until [`Self::rebuild_step_from_nurb_parameters`].
    pub fn base_mut(&mut self) -> &mut BSplineSurface {
        &mut self.base
    }

    /// An exact copy (`Copy`: the copy constructor).
    #[must_use]
    pub fn copy(&self) -> Self {
        self.clone()
    }
}
