// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p2::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p2::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p2::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p3::PointSolveOptions;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::{
    ang_tol_rad, are_parallel, are_perpendicular, are_same, eff_zero, scaled_zero_sq_of,
    xsect_tol_3d_from_zones, zone_tol3d, ScaledZero, UNINIT_TOL, ZONE_TOL_3D,
};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::intersect::surface_intersector::p1::IntersectionPointType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::face::p2 as face_p2;
use crate::topology::{Brep, EdgeuseId};
use crate::EntityRef;

use super::p1::{
    xsect_tol_2d_or_3d_for_classify_pair, CurveClassification, CurveInterval, IntervalPosition,
};
use super::p3::curve_is_degenerate;

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry9<O: ClassObject + 'static>: Sized {
    fn update_point_class(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        new_values: &PointClassification<O>,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry9<O> for CurveClassification<O> {
    /// Sets the point classification at interval boundary `index` and its mate (see
    /// [`CurveClassification::point_class_mate_by_index`]) to `new_values`
    /// (`UpdatePointClass`).
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_by_index`] and
    /// [`CurveClassification::point_class_mate_by_index`]; the boundary classification
    /// is set by then.
    fn update_point_class(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        new_values: &PointClassification<O>,
    ) -> Result<()> {
        // copy rNewValues into PointClassification
        *self.point_class_by_index_mut(index)?.0 = *new_values;

        // copy rNewValues into corresponding PC in adjacent interval: the mate is the
        // end of an interval
        if let Some(i) = self.point_class_mate_interval(k, geometry, index)? {
            self.at_mut(i)?.end = *new_values;
        }

        // all done
        Ok(())
    }
}
