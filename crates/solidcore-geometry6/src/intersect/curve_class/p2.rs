// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p2::*;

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

use super::p1::CurveClassification;
use super::p1::CurveInterval;
use super::p1::IntervalPosition;

impl<O: ClassObject + 'static> CurveClassification<O> {

    /// The zone tolerance of the object of the point classification at interval
    /// boundary `index` (`GetPointObjZoneTol3d`).
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_by_index`] and
    /// [`PointClassification::obj_zone_tol_3d`].
    pub fn point_obj_zone_tol_3d(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<f64> {
        let (point_class, _) = self.point_class_by_index(index)?;

        // all done: return the object's zone tolerance
        point_class.obj_zone_tol_3d(k, geometry)
    }

    /// Inserts `interval` at `index` (`InsertAt`): past the end the classification
    /// grows to `index + 1` intervals (the new ones in between as
    /// [`CurveClassification::set_size`] makes them), else the intervals from `index` on
    /// move up by one.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for `index == 0` in a non-empty classification
    /// (upstream's shift loop never ends) and for more than
    /// [`MAX_INTERVALS`](super::MAX_INTERVALS) intervals.
    pub fn insert_at(
        &mut self,
        k: &Kernel,
        index: usize,
        interval: CurveInterval<O>,
    ) -> Result<()> {
        let size = self.size();
        if index >= size {
            // adding after the end of the array: grow so nIndex is valid
            let new_size = index
                .checked_add(1)
                .ok_or(SolidError::invalid_input(OP_INSERT, "index too large"))?;
            self.set_size(k, new_size)?;
        } else {
            // inserting in the middle of the array
            if index == 0 {
                // for(ii = m_lSize-1-1; ii >= 0; ii--) on an unsigned index never ends
                return Err(SolidError::invalid_input(
                    OP_INSERT,
                    "insert_at(0) into a non-empty classification",
                ));
            }
            self.set_size(k, size + 1)?; // grow it to new size

            // shift old data up to fill gap
            let mut i1 = size;
            while i1 > index {
                let src = *self.at(i1 - 1)?;
                *self.at_mut(i1)? = src;
                i1 -= 1;
            }

            // re-init slots we copied from
            self.at_mut(index)?.reset(k);
        }

        // insert new value in the gap
        *self.at_mut(index)? = interval;
        Ok(())
    }

    /// Resets the classification (`ReSet`). With a new curve or UV curve every member is
    /// set as the classification constructor does from `options` and the intervals
    /// become one unclassified interval over `options.interval`; without, only the
    /// curve-current flag changes and an allocated interval array becomes one
    /// unclassified interval over the current interval. The point classifications of
    /// that interval take `options.zone_tol_3d`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a new curve without `options.interval` (nothing
    /// is changed).
    pub fn reset(&mut self, k: &Kernel, options: &ResetOptions<O>) -> Result<()> {
        let is_new_curve = options.curve.is_some() || options.uv_curve.is_some();
        // (checked before any change, so the error leaves the classification unchanged;
        // upstream dereferences the missing interval)
        if is_new_curve && options.interval.is_none() {
            return Err(SolidError::invalid_input(
                OP_RESET,
                "a new curve needs its interval",
            ));
        }

        // set the modified curve bit
        self.is_curve_current = options.is_curve_current;
        if !options.is_curve_current {
            self.native_foreign_support = None;
        }

        let zone_tol_3d = options.zone_tol_3d;

        // when new curve is given - reset to default constructor state
        if let Some(interval) = options.interval.filter(|_| is_new_curve) {
            // remove existing curve and data
            self.data.clear();
            self.allocated = false;

            // set new values
            self.is_curve_owned = options.is_curve_owned;
            self.curve = options.curve;
            self.native_material_face = None;
            self.native_foreign_support = None;
            self.src_zone_tol_3d = if zone_tol_3d > 0.0 {
                zone_tol_3d
            } else {
                zone_tol3d(k, UNINIT_TOL)
            };

            self.uv_curve1 = options.uv_curve;
            self.is_curve_current = options.is_curve_current;
            self.surface1 = options.surface1;
            self.surface2 = options.surface2;
            self.doing_cross_hatch = false;
            self.doing_fillets = false;
            // (m_bOKToSetTolerance propagates through resets)
            self.tgt_loops_only = false;
            self.tgt_loops.clear();
            self.other_classification = None;

            self.uv_curve2 = options.uv_curve2;
            self.ti = options.ti;

            self.interval = interval;
            // SetSize(SM_MIN_ARRAY_SIZE), then m_lSize = 1
            self.allocated = true;
            self.ignore_tangency = false;

            // init first curve interval
            let first = self.first_interval(k, &interval, zone_tol_3d);
            self.data.push(first);
        } else {
            // reset the classification to 1 unclassified interval when mem has already
            // been allocated
            if self.allocated {
                let interval = self.interval;
                let first = self.first_interval(k, &interval, zone_tol_3d);
                self.data.clear();
                self.data.push(first);
            }
        }
        Ok(())
    }

    /// `SmCurveInterval(interval, ctx, this)` with its point classifications' source zone
    /// tolerance set to `zone_tol_3d`.
    fn first_interval(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        zone_tol_3d: f64,
    ) -> CurveInterval<O> {
        let mut first = CurveInterval::with_interval(k, interval, Some(self));
        first.start.set_src_zone_tol_3d(zone_tol_3d);
        first.mid.set_src_zone_tol_3d(zone_tol_3d);
        first.end.set_src_zone_tol_3d(zone_tol_3d);
        first
    }

    /// Removes interval `index` by squeezing its `end_to_squeeze` end out
    /// (`ConnectIntervals`): an end interval squeezed at the curve end is deleted and the
    /// classified interval shortened (only with `allow_removal_of_ends`; otherwise the
    /// other end is squeezed), else the neighbour on the squeezed side takes over the
    /// interval's range and far end classification. Positions other than
    /// [`IntervalPosition::Start`] and [`IntervalPosition::End`] change nothing.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `index >= size()`.
    pub fn connect_intervals(
        &mut self,
        index: usize,
        end_to_squeeze: IntervalPosition,
        allow_removal_of_ends: bool,
    ) -> Result<()> {
        // check state - lIntervalIndex within bounds
        let size = self.size();
        if index >= size {
            return Err(index_past_end(OP_CONNECT, index, size));
        }
        let mut end_to_squeeze = end_to_squeeze;

        // If we don't allow removal of ends then swap the end to squeeze
        if !allow_removal_of_ends {
            if end_to_squeeze == IntervalPosition::Start && index == 0 {
                end_to_squeeze = IntervalPosition::End;
            }
            if end_to_squeeze == IntervalPosition::End && index == size - 1 {
                end_to_squeeze = IntervalPosition::Start;
            }
        }

        // First take care of easy situation where squeezePoint is at the CurveEnd
        if (end_to_squeeze == IntervalPosition::Start && index == 0)
            || (end_to_squeeze == IntervalPosition::End && index == size - 1)
        {
            // Remove the interval
            self.remove_at(index)?;

            // Now shorten m_vInterval when any other intervals are left
            if let (Some(first), Some(last)) = (self.data.first(), self.data.last()) {
                let (min, max) = (first.interval.min(), last.interval.max());
                ignore_status(self.interval.set_min_max(min, max))?;
            }
        }
        // merge with previous interval
        else if end_to_squeeze == IntervalPosition::Start {
            let ivl = *self.at(index)?;
            let prev = self.at_mut(index - 1)?;
            prev.interval.add_value(ivl.interval.max());
            prev.end = ivl.end;
            self.remove_at(index)?;
        }
        // merge with next interval
        else if end_to_squeeze == IntervalPosition::End {
            let ivl = *self.at(index)?;
            let next = self.at_mut(index + 1)?;
            next.interval.add_value(ivl.interval.min());
            next.start = ivl.start;
            self.remove_at(index)?;
        }

        // all done
        Ok(())
    }
}

/// The state `sm_RefineCCIToSurfaces` carries into its large-gap part, owned (the
/// surfaces and UV trim curves are copies, since the part edits the B-rep they live
/// in; `ids` tells the surfaces apart as upstream's `SmSurface*` comparisons do).
pub struct LargeGap<O> {
    /// `pSrcCurvePt3d`, `sEdgeCurvePoint`.
    pub src_curve_pt: Point3,
    pub edge_curve_pt: Point3,
    /// `sXSectTol3d`, `sNoWorkXSectTol3d`.
    pub xsect_tol_3d: f64,
    pub no_work_xsect_tol_3d: f64,
    /// `dCurveEdgeGap`, `dCurveSurfaceGap`, `dEdgeSurfaceGap`.
    pub curve_edge_gap: f64,
    pub curve_surface_gap: f64,
    pub edge_surface_gap: f64,
    /// `sUVPoints`.
    pub uv_points: Vec<Point2>,
    /// `pEMate`.
    pub emate: Option<O>,
    /// `sSurfaces`, with the identity of each (the index of its first occurrence).
    pub surfaces: Vec<Surface>,
    pub ids: Vec<usize>,
    /// `sEdgeuses`, `sUVCurves`, `lEdgeSurfaceCount`.
    pub edgeuses: Vec<Option<EdgeuseId>>,
    pub uv_curves: Vec<Option<Curve>>,
    pub edge_surface_count: usize,
}
