// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p7::*;

use std::borrow::Cow;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_box, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{span, Nurbs};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::native_affine::{exact_four_products_zero, of_line};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{eff_zero_ang_rad, scaled_zero, xsect_tol_3d_from_zones, ScaledZero};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::query::face::p2 as qf2;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

use super::p1::missing_defect;
use super::p1::src_zone_tol_3d_of;
use super::p1::CurveClassification;
use super::p1::CurveInterval;
use super::p1::IntervalPosition;
use super::p1::TouchData;
use super::p1::PC_NO_OBJECT;

/// `SmTol::GetXSectTol3d(const SmObject*, const SmObject*)` of two edges: the sum of
/// their zone tolerances (`GetTolerance`).
pub fn edge_pair_xsect_tol_3d<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    edge: O,
    other: O,
) -> Result<f64> {
    Ok(xsect_tol_3d_from_zones(
        k,
        object_zone_tol_3d(k, geometry, Some(edge))?,
        object_zone_tol_3d(k, geometry, Some(other))?,
    ))
}

/// The mutable and read-only topology operations of [`set_do_filleting_geometry_with`].
pub trait FilletAccess<O: ClassObject + 'static> {
    type Geometry: ClassGeometry<O>;
    fn geometry(&self) -> &Self::Geometry;
    fn set_vertex_point(&mut self, k: &Kernel, vertex: O, point: Point3) -> Result<()>;
    fn set_edge_curve(&mut self, edge: O, curve: Curve) -> Result<()>;
}

impl<O: ClassObject + 'static, G: ClassGeometry<O>> FilletAccess<O> for ReadOnly<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn set_vertex_point(&mut self, _k: &Kernel, _vertex: O, _point: Point3) -> Result<()> {
        // DISPATCH GAP: SmVertex::SetPoint (topology.vertex, green)
        // Proof (unreachable): the ReadOnly view serves queries that only make caches, and
        // 0 hits in the green difftest sweep show none met this; Mutable and the B-rep
        // impls resolve it.
        Err(SolidError::unported(
            "SmVertex::SetPoint",
            "topology.vertex",
        ))
    }
    fn set_edge_curve(&mut self, _edge: O, _curve: Curve) -> Result<()> {
        // DISPATCH GAP: SmEdge::SetCurve (topology.edge, green)
        // Proof (unreachable): the ReadOnly view serves queries that only make caches, and
        // 0 hits in the green difftest sweep show none met this; Mutable and the B-rep
        // impls resolve it.
        Err(SolidError::unported("SmEdge::SetCurve", "topology.edge"))
    }
}
