// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p2` has in this crate, besides all that the crates below have under this name.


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

pub const OP_CC: &str = "intersect::curve_class::p2::CurveClassification";
const OP_INSERT: &str = "intersect::curve_class::p2::insert_at";
const OP_RESET: &str = "intersect::curve_class::p2::reset";
const OP_CONNECT: &str = "intersect::curve_class::p2::connect_intervals";
const OP_EDIT: &str = "intersect::curve_class::p2::edit_interval";

/// `lMaxRecursion` of `sm_RefineCCIToSurfaces`.
pub const MAX_REFINE_RECURSION: u64 = 5;

/// The arguments of [`CurveClassification::reset`] (`ReSet`), with upstream's defaults
/// from [`Default`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResetOptions<O> {
    /// `cpOptCurve` (default `NULL`): with `uv_curve`, `None` for both keeps the current
    /// curve and only resets the intervals.
    pub curve: Option<O>,
    /// `cpOptInterval` (default `NULL`): the interval of the new curve, required with a
    /// new curve.
    pub interval: Option<Extent1d>,
    /// `cpOptUVCurve` (default `NULL`).
    pub uv_curve: Option<O>,
    /// `sZoneTol3d`, an `SmZoneTol3d` (default `SM_ZONE_TOL_3D`): the zone tolerance of
    /// the curve's source, given to the first interval's point classifications.
    pub zone_tol_3d: f64,
    /// `bIsCurveOwned` (default `FALSE`).
    pub is_curve_owned: bool,
    /// `bIsCurveCurrent` (default `TRUE`).
    pub is_curve_current: bool,
    /// `cpSurface1` (default `NULL`).
    pub surface1: Option<O>,
    /// `cpSurface2` (default `NULL`).
    pub surface2: Option<O>,
    /// `cpUVCurve2` (default `NULL`).
    pub uv_curve2: Option<O>,
    /// `cpTI` (default `NULL`).
    pub ti: Option<O>,
}

impl<O> Default for ResetOptions<O> {
    fn default() -> Self {
        Self {
            curve: None,
            interval: None,
            uv_curve: None,
            zone_tol_3d: ZONE_TOL_3D,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            uv_curve2: None,
            ti: None,
        }
    }
}

/// The result of [`refine_cci_to_surfaces`] (its out-params; the status is always
/// `SM_SUCCESS` when no error is returned).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RefineCci {
    /// `bSSSPointFlag`: use the surf/surf/surf intersection point.
    pub sss_point_flag: bool,
    /// `vSSSPoint` out: the surf/surf/surf point (the caller's value unless set).
    pub sss_point: Point3,
    /// `dDeviation`: the largest curve / surf/surf/surf point distance.
    pub deviation: f64,
    /// `lRecursionCount` out: the recursion counter after the call.
    pub recursion_count: u64,
}

impl<O: ClassObject> CurveClassification<O> {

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

    /// The location of the point classification at interval boundary `index` and its
    /// curve parameter (`GetClassifyCrvLoc(ULONG, double*)`): its surf/surf/surf point
    /// when set, else the curve point.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_by_index`] and
    /// [`CurveClassification::classify_crv_loc`].
    pub fn classify_crv_loc_by_index(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<(Point3, f64)> {
        let (point_class, param) = self.point_class_by_index(index)?;

        // all done: return SSS point if possible else m_cpCurve(dCurveParameter)
        Ok((
            self.classify_crv_loc(k, geometry, point_class, param)?,
            param,
        ))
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

    /// Sets the point classification at interval boundary `index` and its mate (see
    /// [`CurveClassification::point_class_mate_by_index`]) to `new_values`
    /// (`UpdatePointClass`).
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_by_index`] and
    /// [`CurveClassification::point_class_mate_by_index`]; the boundary classification
    /// is set by then.
    pub fn update_point_class(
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

    /// Moves the start of interval `index` to `new_param` and the end of its predecessor
    /// with it (`EditIntervalMin`; upstream default `collapse_degen_intervals = TRUE`).
    /// With `collapse_degen_intervals`, the predecessor and then the interval are
    /// collapsed ([`CurveClassification::collapse_interval`], status ignored) when
    /// degenerate within the pair tolerance of their ends.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `index >= size()` or `new_param` outside
    /// `[previous min (or the classified interval's min), max]`;
    /// [`SolidError::InvalidInput`] for no curve; those of the tolerances.
    pub fn edit_interval_min(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        new_param: f64,
        collapse_degen_intervals: bool,
    ) -> Result<()> {
        // check input
        if index >= self.size() {
            return Err(index_past_end(OP_EDIT, index, self.size()));
        }

        // Get allowed displacement range for the new Param value
        let lo = if index > 0 {
            self.at(index - 1)?.interval.min()
        } else {
            self.interval.min()
        };
        let allowed = Extent1d::from_min_max(lo, self.at(index)?.interval.max());

        // check input - new MinParam Value is in allowed range
        if !allowed.contains_value(new_param, 0.0) {
            return Err(outside_range(OP_EDIT, new_param, &allowed));
        }

        // modify the target interval boundary position
        let moved = self.at_mut(index)?.set_interval_min(new_param).is_ok();

        // when there is a neighbor that needs to be updated
        if moved && index > 0 {
            // modifiy the matching neighbor interval boundary position (status ignored)
            ignore_status(self.at_mut(index - 1)?.set_interval_max(new_param))?;

            let tol = self.neighbour_tol(k, geometry, index - 1)?;

            // if the neighbor interval has shrunk to zero length
            if collapse_degen_intervals {
                let curve = self.curve_geometry(geometry)?;
                if curve_is_degenerate(k, Some(curve), &self.at(index - 1)?.interval, tol)? {
                    // remove the interval from the SmCurveClassification (status ignored)
                    ignore_status(self.collapse_interval(k, geometry, index - 1))?;
                }
            }
        }

        // when target interval has shrunk to zero length; past the end after a collapse,
        // upstream reads the stale slot, a copy of the last interval
        let ivl = match self.data.get(index).or_else(|| self.data.last()) {
            Some(ivl) => *ivl,
            None => return Err(SolidError::invalid_input(OP_EDIT, "no intervals left")),
        };
        self.collapse_if_degenerate(k, geometry, index, &ivl, collapse_degen_intervals)?;

        // all done
        Ok(())
    }

    /// Moves the end of interval `index` to `new_param` and the start of its successor
    /// with it (`EditIntervalMax`; upstream default `collapse_degen_intervals = TRUE`).
    /// With `collapse_degen_intervals`, the successor and then the interval are
    /// collapsed when degenerate within the pair tolerance of their ends.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `index >= size()` or `new_param` outside
    /// `[min, next max (or the classified interval's max)]`;
    /// [`SolidError::InvalidInput`] for no curve; those of the tolerances.
    pub fn edit_interval_max(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        new_param: f64,
        collapse_degen_intervals: bool,
    ) -> Result<()> {
        // check input
        let size = self.size();
        if index >= size {
            return Err(index_past_end(OP_EDIT, index, size));
        }

        // Get allowed displacement range for the new Param value
        let hi = if index < size - 1 {
            self.at(index + 1)?.interval.max()
        } else {
            self.interval.max()
        };
        let allowed = Extent1d::from_min_max(self.at(index)?.interval.min(), hi);

        // check input - new MaxParam Value is in allowed range
        if !allowed.contains_value(new_param, 0.0) {
            return Err(outside_range(OP_EDIT, new_param, &allowed));
        }

        // modify the target interval boundary position
        let moved = self.at_mut(index)?.set_interval_max(new_param).is_ok();

        // when there is a neighbor that needs to be updated
        if moved && index < size - 1 {
            // modifiy the matching neighbor interval boundary position (status ignored)
            ignore_status(self.at_mut(index + 1)?.set_interval_min(new_param))?;

            let tol = self.neighbour_tol(k, geometry, index + 1)?;

            // if the neighbor interval has shrunk to zero length
            if collapse_degen_intervals {
                let curve = self.curve_geometry(geometry)?;
                if curve_is_degenerate(k, Some(curve), &self.at(index + 1)?.interval, tol)? {
                    // remove the interval from the SmCurveClassification (status ignored)
                    ignore_status(self.collapse_interval(k, geometry, index + 1))?;
                }
            }
        }

        // when target interval has shrunk to zero length
        let ivl = *self.at(index)?;
        self.collapse_if_degenerate(k, geometry, index, &ivl, collapse_degen_intervals)?;

        // all done
        Ok(())
    }

    /// The collapse tolerance of neighbour interval `neighbour` in `EditIntervalMin` /
    /// `EditIntervalMax`: for a 3D curve the intersection tolerance of its end objects'
    /// zone tolerances, for a 2D curve the pair tolerance of the first interval's ends
    /// (as upstream).
    fn neighbour_tol(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        neighbour: usize,
    ) -> Result<f64> {
        let curve = self.curve_geometry(geometry)?;
        if curve.dim() == 3 {
            let ivl = self.at(neighbour)?;
            Ok(xsect_tol_3d_from_zones(
                k,
                ivl.start.obj_zone_tol_3d(k, geometry)?,
                ivl.end.obj_zone_tol_3d(k, geometry)?,
            ))
        } else {
            // the curve being classified is in 2d
            let first = self.at(0)?;
            xsect_tol_2d_or_3d_for_classify_pair(
                k,
                curve,
                self.surface1_geometry(geometry)?,
                first.interval.min(),
                first.start.obj_zone_tol_3d(k, geometry)?,
                first.interval.max(),
                first.end.obj_zone_tol_3d(k, geometry)?,
            )
        }
    }

    /// The tail of `EditIntervalMin` / `EditIntervalMax`: the pair tolerance of `ivl`'s
    /// ends and, with `collapse`, `CollapseInterval(index)` (status ignored) when `ivl`
    /// is degenerate within it.
    fn collapse_if_degenerate(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        ivl: &CurveInterval<O>,
        collapse: bool,
    ) -> Result<()> {
        let curve = self.curve_geometry(geometry)?;
        let tol = xsect_tol_2d_or_3d_for_classify_pair(
            k,
            curve,
            self.surface1_geometry(geometry)?,
            ivl.interval.min(),
            ivl.start.obj_zone_tol_3d(k, geometry)?,
            ivl.interval.max(),
            ivl.end.obj_zone_tol_3d(k, geometry)?,
        )?;
        if collapse && curve_is_degenerate(k, Some(curve), &ivl.interval, tol)? {
            // remove the interval from the SmCurveClassification (status ignored)
            ignore_status(self.collapse_interval(k, geometry, index))?;
        }
        Ok(())
    }
}

/// [`refine_cci_to_surfaces`] with an adapter: the edge, its faces, edge uses, UV trim
/// curves and Boolean mate resolve through `geometry`
/// ([`get_cci_geometry_in`](super::p1::get_cci_geometry_in)). When the classification
/// curve, the edge curve and their surfaces already meet within the no-work tolerance
/// (edge zone tolerance / 2000), or a point does not drop to a connected surface,
/// nothing changes, as upstream.
///
/// # Errors
///
/// [`SolidError::Unported`] when the gaps are large: upstream then moves the point to a
/// surf/surf/surf intersection and rewrites the classification curve, the edge curve
/// and its UV trim curves, which a read-only adapter cannot (the mutable adapter's
/// [`refine_cci_to_surfaces_mut`] does); those of
/// [`get_cci_geometry_in`](super::p1::get_cci_geometry_in) and
/// [`get_cci_surface_gaps`](super::p1::get_cci_surface_gaps);
/// [`SolidError::InvalidInput`] for a classification without a curve or an edge
/// without one (upstream dereferences them).
pub fn refine_cci_to_surfaces_in<O: ClassObject, S: Copy>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &CurveClassification<O>,
    solution: &Solution<S>,
    edge: O,
    sss_point: Point3,
    recursion_count: u64,
) -> Result<RefineCci> {
    let (out, large_gap) = refine_head(
        k,
        geometry,
        classification,
        solution,
        edge,
        sss_point,
        recursion_count,
    )?;
    if large_gap.is_none() {
        return Ok(out);
    }
    // Part 2 - Fix Large Gaps: rewrites the classification curve, the edge curve and its
    // UV trim curves through the mutable adapter ([`refine_cci_to_surfaces_mut`]).
    // DISPATCH GAP: SmBrep mutable owning context (read-only adapter without a Brep)
    Err(SolidError::unported(
        "SmBrep mutable owning context (sm_RefineCCIToSurfaces)",
        "topology.brep_p1",
    ))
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

/// `sm_RefineCCIToSurfaces` up to its large-gap part: the output with nothing changed,
/// and the large-gap state when the gaps are large.
pub fn refine_head<O: ClassObject, S: Copy>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &CurveClassification<O>,
    solution: &Solution<S>,
    edge: O,
    sss_point: Point3,
    recursion_count: u64,
) -> Result<(RefineCci, Option<LargeGap<O>>)> {
    // init outputs
    let out = RefineCci {
        sss_point_flag: false,
        sss_point,
        deviation: 0.0,
        recursion_count: recursion_count.saturating_add(1),
    };

    if recursion_count > MAX_REFINE_RECURSION {
        return Ok((out, None)); // just return with no changes.
    }

    // no work case - Not an intersection curve point solution
    let point_solution = solution.solution_type == SolutionType::SingleValue
        || are_same(solution.start.param(0)?, solution.end.param(0)?)
        || are_same(solution.start.param(1)?, solution.end.param(1)?);
    if !point_solution || classification.surface1().is_none() || classification.surface2().is_none()
    {
        return Ok((out, None));
    }

    // get ClassCurve and EdgeCurve xsect points
    let src_curve = classification.curve_geometry(geometry)?;
    let edge_curve = super::p3::edge_curve(geometry, edge)?
        .ok_or(SolidError::invalid_input(OP_CC, "edge without a curve"))?;

    let edge_zone_tol_3d =
        crate::intersect::point_class::object_zone_tol_3d(k, geometry, Some(edge))?;
    let xsect_tol_3d = xsect_tol_3d_from_zones(
        k,
        edge_zone_tol_3d,
        super::p1::src_zone_tol_3d_of(k, Some(classification)),
    );
    let no_work_xsect_tol_3d = edge_zone_tol_3d / 2000.0; // usually about 1e-8 = ApproxTol/1000 (2 gets ApproxTol)

    // (the statuses of both evaluations are ignored upstream)
    let src_curve_pt =
        ignored(src_curve.evaluate_point(k, solution.start.param(0)?))?.unwrap_or(Vec3::UNDEF);
    let edge_curve_pt =
        ignored(edge_curve.evaluate_point(k, solution.start.param(1)?))?.unwrap_or(Vec3::UNDEF);

    // get cci connected geometry and topology (sm_GetCCIGeometry always succeeds)
    let cci = super::p1::get_cci_geometry_in(geometry, classification, edge)?;

    // get CurvePoint/EdgePoint, CurvePoint/Surface, and EdgePoint/Surface gaps
    let gaps = super::p1::get_cci_surface_gaps(
        k,
        src_curve_pt,
        edge_curve_pt,
        solution,
        &cci.surfaces,
        &cci.uv_curves,
        cci.edge_surface_count,
    )?;

    // no work case - gaps are fine or current solution failed to project to all surfaces
    if !gaps.success
        || (gaps.curve_edge_gap < no_work_xsect_tol_3d
            && gaps.curve_surface_gap < no_work_xsect_tol_3d
            && gaps.edge_surface_gap < no_work_xsect_tol_3d)
    {
        return Ok((out, None));
    }

    // the large-gap part edits the B-rep the surfaces and trim curves live in: copy them
    let ids = cci
        .surfaces
        .iter()
        .map(|s| {
            cci.surfaces
                .iter()
                .position(|t| core::ptr::eq(*s, *t))
                .unwrap_or(0)
        })
        .collect();
    let large_gap = LargeGap {
        src_curve_pt,
        edge_curve_pt,
        xsect_tol_3d,
        no_work_xsect_tol_3d,
        curve_edge_gap: gaps.curve_edge_gap,
        curve_surface_gap: gaps.curve_surface_gap,
        edge_surface_gap: gaps.edge_surface_gap,
        uv_points: gaps.uv_points,
        emate: cci.emate,
        surfaces: cci.surfaces.iter().map(|s| (*s).clone()).collect(),
        ids,
        edgeuses: cci.edgeuses,
        uv_curves: cci.uv_curves.iter().map(|c| c.cloned()).collect(),
        edge_surface_count: cci.edge_surface_count,
    };
    Ok((out, Some(large_gap)))
}

/// An interval index the caller gave that is not below the classification's `size` (rule 9;
/// upstream's `SER(SM_ERR)`).
#[track_caller]
fn index_past_end(op: &'static str, index: usize, size: usize) -> SolidError {
    SolidError::intersect(op, IntersectFailure::IntervalIndexPastEnd { index, size })
}

/// A new interval end the caller gave outside the range its neighbours `allowed` (rule 9;
/// upstream's `SER(SM_ERR)`).
#[track_caller]
fn outside_range(op: &'static str, param: f64, allowed: &Extent1d) -> SolidError {
    SolidError::intersect(
        op,
        IntersectFailure::ParameterOutsideRange {
            param,
            min: allowed.min(),
            max: allowed.max(),
        },
    )
}
