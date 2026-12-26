// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p7::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p7::*;
use crate::methods::*;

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
use crate::intersect::curve_class::p3::{curve_is_degenerate, straight_run_on_line};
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

use super::p1::{
    get_curve_curve_angle, missing_defect, src_zone_tol_3d_of,
    xsect_tol_2d_or_3d_for_classify_pair, CurveClassification, CurveInterval, IntervalPosition,
    TouchData, PC_NO_OBJECT,
};

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInGeometry9Part4<O: ClassObject + 'static>: Sized {
    fn point_class_mate_by_index(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<Option<&PointClassification<O>>>;
    fn point_class_mate_interval(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<Option<usize>>;
    fn are_coincident_maybe(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
        index: usize,
        report_prob: bool,
    ) -> Result<(CoincidentMaybe, IntervalPosition)>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry9Part4<O> for CurveClassification<O> {
    /// The point classification sharing boundary `index` with the one
    /// [`CurveClassification::point_class_by_index`] returns
    /// (`GetPointClassMateByIndex`): the end of interval `index - 1`. The first and
    /// last boundaries have no mate, except that boundary 0 of a curve closed over the
    /// classified interval mates the end of the last interval.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index > size()`, a missing curve at the first
    /// or last boundary (upstream dereferences it), and an empty classification whose
    /// curve is closed; those of [`Curve::is_closed`].
    fn point_class_mate_by_index(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<Option<&PointClassification<O>>> {
        match self.point_class_mate_interval(k, geometry, index)? {
            Some(i) => Ok(Some(&self.at(i)?.end)),
            None => Ok(None),
        }
    }

    /// The interval whose end [`CurveClassification::point_class_mate_by_index`]
    /// returns (where its pointer points), `None` for no mate.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_mate_by_index`].
    fn point_class_mate_interval(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<Option<usize>> {
        let size = self.size();
        if index > size {
            return Err(bad_boundary());
        }

        // No mate for first and last one unless interval is closed
        if index == size || index == 0 {
            let zone_tol_3d = src_zone_tol_3d_of(k, Some(self));
            let xsect_tol_3d = xsect_tol_3d_from_zones(k, zone_tol_3d, zone_tol_3d);

            let curve = self.curve_geometry(geometry)?;
            if curve.is_closed(k, &self.interval(), xsect_tol_3d)? && index == 0 {
                if size == 0 {
                    return Err(bad_boundary());
                }
                return Ok(Some(size - 1));
            }
            return Ok(None);
        }

        Ok(Some(index - 1))
    }

    /// Whether interval `index` of `self` or of its partner `other` (`self` again to
    /// check one classification) only looks coincident with an edge and can be fixed by
    /// removing the interval (`AreCoincidentMaybe`; upstream default
    /// `bReportProb = FALSE`, whose messages are not reproduced). Returns the verdict
    /// and the interval end to remove ([`IntervalPosition::Inside`] when none was
    /// picked; a picked end stays reported when the case turns out not fixable, as
    /// upstream).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index` past either classification or a missing
    /// curve; [`SolidError::Unported`] in the edge-coincidence branch (edge tolerances
    /// and curves, the topology units).
    fn are_coincident_maybe(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
        index: usize,
        report_prob: bool,
    ) -> Result<(CoincidentMaybe, IntervalPosition)> {
        self.are_coincident_maybe_with(k, geometry, other, index, report_prob, None)
    }
}
