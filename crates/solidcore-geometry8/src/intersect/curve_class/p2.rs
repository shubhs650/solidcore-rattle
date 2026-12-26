// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p2::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p2::*;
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
pub trait CurveClassificationInGeometry8Part2<O: ClassObject + 'static>: Sized {
    fn classify_crv_loc_by_index(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<(Point3, f64)>;
    fn edit_interval_min(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        new_param: f64,
        collapse_degen_intervals: bool,
    ) -> Result<()>;
    fn edit_interval_max(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        new_param: f64,
        collapse_degen_intervals: bool,
    ) -> Result<()>;
    fn neighbour_tol(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        neighbour: usize,
    ) -> Result<f64>;
    fn collapse_if_degenerate(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        ivl: &CurveInterval<O>,
        collapse: bool,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInGeometry8Part2<O> for CurveClassification<O> {
    /// The location of the point classification at interval boundary `index` and its
    /// curve parameter (`GetClassifyCrvLoc(ULONG, double*)`): its surf/surf/surf point
    /// when set, else the curve point.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::point_class_by_index`] and
    /// [`CurveClassification::classify_crv_loc`].
    fn classify_crv_loc_by_index(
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
    fn edit_interval_min(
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
    fn edit_interval_max(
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
pub fn refine_cci_to_surfaces_in<O: ClassObject + 'static, S: Copy>(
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

/// `sm_RefineCCIToSurfaces` up to its large-gap part: the output with nothing changed,
/// and the large-gap state when the gaps are large.
pub fn refine_head<O: ClassObject + 'static, S: Copy>(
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
                .position(|t| core::ptr::eq(core::ptr::from_ref(*s), core::ptr::from_ref(*t)))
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
