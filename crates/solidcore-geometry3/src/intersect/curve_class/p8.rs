// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p8` has in this crate, besides all that the crates below have under this name.


use crate::curve::line::Line;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::are_parallel;
use crate::geom::tol::are_perpendicular;
use crate::geom::tol::eff_zero_param;
use crate::geom::tol::SmallTopoType;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;

// ---- free-standing classifications ------------------------------------------------------

/// The objects of a classification of one free-standing curve against one surface or
/// volume: the stack `SmCurveClassification` of `SmCrvOnSurf::GetKnots` and
/// `SmCrvInVolume::GetKnots`, plus the temporary boundaries this part records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FreeHandle {
    /// The classified curve.
    Curve,
    /// The surface or volume it is classified against.
    Target,
    /// The `index`-th temporary of `kind` ([`ClassObject::temporary`]).
    Temporary(usize, ClassObjectKind),
}

impl ClassObject for FreeHandle {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Curve => ClassObjectKind::Curve,
            // only read through ClassGeometry::surface / volume
            Self::Target => ClassObjectKind::Other,
            Self::Temporary(_, kind) => *kind,
        }
    }
    fn temporary(index: usize, kind: ClassObjectKind) -> Option<Self> {
        Some(Self::Temporary(index, kind))
    }
}
