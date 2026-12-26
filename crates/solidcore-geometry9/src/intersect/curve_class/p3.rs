// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p3::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{ignore_status, EntityRef, Result, SolidError};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{
    are_parallel, are_same, are_same_to_tol, eff_zero_param, eff_zero_sq, is_zero_to_tol,
    scaled_zero_of_curve, scaled_zero_sqrt_of, xsect_tol_3d_from_zones, ScaledZero,
};
use crate::intersect::curve_class::p1::src_zone_tol_3d_of;
use crate::intersect::curve_class::p1::xsect_tol_2d_or_3d_for_classify_pair;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p1::CurveInterval;
use crate::intersect::curve_class::p1::IntervalPosition;
use crate::intersect::curve_class::p6::Imprint;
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

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry9Part2<O: ClassObject + 'static>: Sized {
    fn find_point_class(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        param: f64,
        param_obj_zone_tol_3d: f64,
    ) -> Result<PointClassification<O>>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry9Part2<O> for CurveClassification<O> {
    /// The point classification at curve parameter `param`
    /// (`SmCurveClassification::FindPointClass`): that of the interval start, interior or
    /// end [`CurveClassification::find_interval`] picks.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::find_interval`].
    fn find_point_class(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        param: f64,
        param_obj_zone_tol_3d: f64,
    ) -> Result<PointClassification<O>> {
        // get interval containing given parameter
        let found = self.find_interval(k, geometry, param, BIG_DOUBLE, param_obj_zone_tol_3d)?;
        let ivl = self
            .at(found.index)
            .map_err(|_| SolidError::invalid_input(OP_FIND_PC, "no interval found"))?;

        // Fetch PointClassification identified by parameter
        Ok(match found.position {
            IntervalPosition::Inside => ivl.mid,
            IntervalPosition::Start => ivl.start,
            _ => ivl.end,
        })
    }
}
