// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p3::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{ignore_status, EntityRef, Result, SolidError};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::are_parallel;
use crate::geom::tol::are_same;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::eff_zero_param;
use crate::geom::tol::eff_zero_sq;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::scaled_zero_sqrt_of;
use crate::geom::tol::xsect_tol_3d_from_zones;
use crate::geom::tol::ScaledZero;
use crate::intersect::curve_class::p1::src_zone_tol_3d_of;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p1::CurveInterval;
use crate::intersect::curve_class::p1::IntervalPosition;
use crate::intersect::curve_class::p6::ReadOnly;
use crate::intersect::curve_class::p7::{edge_of, vertex_of, CoincidentMaybe};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::{edge as topo_edge, vertex as topo_vertex, VertexId};

use super::p1::{missing_defect, EDGE_NO_VERTEX, PC_NO_OBJECT};
use crate::error::intersect::IntersectFailure;

/// `SmCurveClassification::InsertAt(index, interval)`.
pub fn insert_at<O: ClassObject + 'static>(
    k: &Kernel,
    cc: &mut CurveClassification<O>,
    index: usize,
    interval: &CurveInterval<O>,
) -> Result<()> {
    cc.insert_at(k, index, *interval)
}
