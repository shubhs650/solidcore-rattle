// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p6::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p6::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p6::*;
use crate::methods::*;

use super::p1::compute_face_point_class;
use super::p1::compute_face_point_class_in;
use super::p1::missing_defect;
use super::p1::src_zone_tol_3d_of;
use super::p1::EDGE_NO_VERTEX;
use super::p1::EVAL_1ST;
use super::p3::are_coincident_maybe;
use super::p3::connect_intervals;
use super::p3::Coincident;
use super::curve_is_degenerate;
use super::CurveClassification;
use super::CurveInterval;
use super::IntervalPosition;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::BooleanFailure;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::tol::{gap_past_bound, xsect_tol_3d_from_zones, zone_tol3d, ScaledZero};
use crate::intersect::point_class::object_zone_tol_3d;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::MergeOutputs;
use crate::intersect::point_class::PointClassType as Pc;
use crate::intersect::point_class::PointClassification;
use crate::intersect::point_class::Precedence;
use crate::kernel::Kernel;
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::{
    edge, edge as topo_edge, vertex as topo_vertex, Brep, EdgeId, VertexId, VertexuseId,
};

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry9Part3<O: ClassObject + 'static>: Sized {
    fn set_mate(
        &mut self,
        a: &impl Imprint<O>,
        boundary: usize,
        value: &PointClassification<O>,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry9Part3<O> for CurveClassification<O> {
    /// `if (pMate) (*pMate) = value` for `GetPointClassMateByIndex(boundary)`.
    fn set_mate(
        &mut self,
        a: &impl Imprint<O>,
        boundary: usize,
        value: &PointClassification<O>,
    ) -> Result<()> {
        if let Some(m) = self.point_class_mate_interval(a.kernel(), a.geometry(), boundary)? {
            self.at_mut(m)?.end = *value;
        }
        Ok(())
    }
}
