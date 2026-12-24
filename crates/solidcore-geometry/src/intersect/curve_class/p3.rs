// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p3` has in this crate, besides all that the crates below have under this name.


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

const OP_FIND: &str = "intersect::curve_class::p3::CurveClassification::find_interval";
const OP_FIND_PC: &str = "intersect::curve_class::p3::CurveClassification::find_point_class";
const OP_INSERT: &str = "intersect::curve_class::p3::CurveClassification::insert_point_class";
const OP_REMOVE: &str = "intersect::curve_class::p3::CurveClassification::remove_point_class";
pub const OP_NEAR_VERTEX: &str = "intersect::curve_class::p3::change_edge_point_class_to_near_vertex";

use super::p1::{missing_defect, EDGE_NO_VERTEX, PC_NO_OBJECT};
use crate::error::intersect::IntersectFailure;

/// The index `FindInterval` leaves in `rlIndex` until it finds an interval.
pub const NO_INTERVAL: usize = 999_999;

/// The outputs of [`CurveClassification::find_interval`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FoundInterval {
    /// `rlIndex`: the containing interval ([`NO_INTERVAL`] when none was found).
    pub index: usize,
    /// `rdEndDist3d`: for start and end positions, the distance along the curve to the
    /// interval end point (0 when the parameter is within tolerance of the boundary
    /// parameter).
    pub end_dist_3d: f64,
    /// `rePosition`: start, inside, end, or outside (the error value).
    pub position: IntervalPosition,
}

/// Which point classification of which interval a pointer from `GetPointClassByIndex`
/// would address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PointClassLoc {
    /// The interval.
    pub interval: usize,
    /// [`IntervalPosition::Start`], `Inside` (the interior) or `End`.
    pub end: IntervalPosition,
}

/// `SM_FALSE` / `SM_TRUE` / `UNSURE`, the tri-state `AreCoincidentMaybe` returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Coincident {
    /// `FALSE`.
    No,
    /// `TRUE`.
    Yes,
    /// `UNSURE`.
    Unsure,
}

// ---- topology members, through the adapter's B-rep ------------------------------------

/// `SmEdge::GetVertex` and `SmEdge::GetOtherVertex(GetVertex())`: the edge's two vertices
/// (a `NULL` vertex is dereferenced by the caller).
pub fn edge_vertices<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    edge: O,
) -> Result<(O, O)> {
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetVertex")?;
    let v1 = topo_edge::vertex(b, e)?;
    let v2 = topo_edge::other_vertex(b, e, v1)?;
    let handle = |v: Option<VertexId>| {
        let v = v.ok_or_else(|| missing_defect(OP_NEAR_VERTEX, EDGE_NO_VERTEX))?;
        geometry
            .topology_handle_in(b, EntityRef::Vertex(v))
            .ok_or_else(|| SolidError::invalid_input(OP_NEAR_VERTEX, "vertex without handle"))
    };
    Ok((handle(v1)?, handle(v2)?))
}

/// `SmEdge::GetInterval`.
pub fn edge_interval<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    edge: O,
) -> Result<Extent1d> {
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetInterval")?;
    topo_edge::interval(b, e)
}

/// `SmEdge::GetCurve`.
pub fn edge_curve<O: ClassObject, G: ClassGeometry<O>>(
    geometry: &G,
    edge: O,
) -> Result<Option<&Curve>> {
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetCurve")?;
    topo_edge::curve(b, e)
}

/// `SmVertex::GetPoint`.
pub fn vertex_point<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    vertex: O,
) -> Result<Point3> {
    let (b, v) = vertex_of(geometry, vertex, "SmVertex::GetPoint")?;
    topo_vertex::point(b, v)
}

/// `SmCurveClassification::AreCoincidentMaybe(other, index, endOfCoincidentMaybe)`
/// (`bReportProb` at its default `TRUE`), with the seam runs already proved over the same
/// geometry (`proofs`, not upstream, #27212: [`super::p7::SeamProofs`]).
pub fn are_coincident_maybe<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc: &CurveClassification<O>,
    other: &CurveClassification<O>,
    index: usize,
    proofs: Option<&mut super::p7::SeamProofs<O>>,
) -> Result<(Coincident, IntervalPosition)> {
    let (coin, position) = cc.are_coincident_maybe_with(k, geometry, other, index, true, proofs)?;
    let coin = match coin {
        CoincidentMaybe::No => Coincident::No,
        CoincidentMaybe::Fixable => Coincident::Yes,
        CoincidentMaybe::Unsure => Coincident::Unsure,
    };
    Ok((coin, position))
}

/// (not upstream) `input`, with the gap of the boundary `kept` when `tie` is set. Two
/// vertices whose gaps are both zero to the scaled zero then compare as equal in
/// `Combine`: the boundary keeps its vertex (`This`), and `Combine` still copies the
/// input's surf/surf/surf point (and moves the vertex there) as upstream does on a tie.
fn tied_to<O: ClassObject>(
    input: &PointClassification<O>,
    kept: &PointClassification<O>,
    tie: bool,
) -> PointClassification<O> {
    let mut tied = *input;
    if tie {
        tied.set_gap_3d(kept.deviation());
    }
    tied
}

/// Whether the boundary `pc` is classified to the vertex `object`.
fn holds_vertex<O: ClassObject>(pc: &PointClassification<O>, object: Option<O>) -> bool {
    pc.point_class() == PointClassType::Vertex && object.is_some() && pc.object() == object
}

/// `SmCurveClassification::InsertAt(index, interval)`.
fn insert_at<O: ClassObject>(
    k: &Kernel,
    cc: &mut CurveClassification<O>,
    index: usize,
    interval: &CurveInterval<O>,
) -> Result<()> {
    cc.insert_at(k, index, *interval)
}

/// Slot `index` of the interval array, as `InsertPointClass` reaches it through the
/// reference `rPtClass_Interval = (*this)[lIndex]` it took before an `EditIntervalMin` /
/// `EditIntervalMax` that may collapse an interval: after a collapse the slot holds the
/// interval that moved down into it, or lies past the end (`None`: the write lands in a
/// spare slot of the array that `SetSize` resets before it is used again). This copies an
/// upstream defect on purpose, for parity (UB-256,
/// `UB-256`): the
/// write can land on the interval that moved into the slot.
fn slot_mut<O: ClassObject>(
    cc: &mut CurveClassification<O>,
    index: usize,
) -> Option<&mut CurveInterval<O>> {
    if index < cc.size() {
        cc.at_mut(index).ok()
    } else {
        None
    }
}

/// `SmCurveClassification::EditIntervalMin(index, param, collapseDegenerateIntervals)`.
fn edit_interval_min<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc: &mut CurveClassification<O>,
    index: usize,
    param: f64,
    collapse_degenerate_intervals: bool,
) -> Result<()> {
    cc.edit_interval_min(k, geometry, index, param, collapse_degenerate_intervals)
}

/// `SmCurveClassification::EditIntervalMax(index, param, collapseDegenerateIntervals)`.
fn edit_interval_max<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc: &mut CurveClassification<O>,
    index: usize,
    param: f64,
    collapse_degenerate_intervals: bool,
) -> Result<()> {
    cc.edit_interval_max(k, geometry, index, param, collapse_degenerate_intervals)
}

/// `SmCurveClassification::ConnectIntervals(index, end, allowRemovalOfEnds)`.
pub fn connect_intervals<O: ClassObject>(
    cc: &mut CurveClassification<O>,
    index: usize,
    end: IntervalPosition,
    allow_removal_of_ends: bool,
) -> Result<()> {
    cc.connect_intervals(index, end, allow_removal_of_ends)
}

/// `SmTol::IsDegenerate(const SmCurve*, SmExtent1d, SmXSectTol3d*)` with a given
/// tolerance: true for no curve, else `SmCurve::IsDegenerate(tol, &interval)`.
///
/// # Errors
///
/// Those of [`Curve::is_degenerate`].
pub fn curve_is_degenerate(
    k: &Kernel,
    curve: Option<&Curve>,
    interval: &Extent1d,
    xsect_tol_3d: f64,
) -> Result<bool> {
    match curve {
        None => Ok(true),
        Some(c) => c.is_degenerate(k, xsect_tol_3d, Some(interval)),
    }
}

// ---- helpers ------------------------------------------------------------------------------

fn unresolved(op: &'static str) -> SolidError {
    SolidError::invalid_input(op, "classification object handle does not resolve")
}

/// The classification curve (`m_cpCurve`), an error for none (upstream dereferences it).
pub fn cc_curve<'g, O: ClassObject, G: ClassGeometry<O>>(
    cc: &CurveClassification<O>,
    geometry: &'g G,
    op: &'static str,
) -> Result<&'g Curve> {
    let c = cc
        .curve()
        .ok_or_else(|| SolidError::invalid_input(op, "no classification curve"))?;
    geometry.curve(c).ok_or_else(|| unresolved(op))
}

/// `m_cpSurface1` (`None` for none).
fn cc_surface1<'g, O: ClassObject, G: ClassGeometry<O>>(
    cc: &CurveClassification<O>,
    geometry: &'g G,
    op: &'static str,
) -> Result<Option<&'g Surface>> {
    match cc.surface1() {
        None => Ok(None),
        Some(s) => geometry.surface(s).map(Some).ok_or_else(|| unresolved(op)),
    }
}

/// `sm_GetXSectTol2dOr3d_ForClassifyPair(m_cpCurve, m_cpSurface1, ..)` of a classification.
fn pair_tol<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc: &CurveClassification<O>,
    op: &'static str,
    obj1_param: f64,
    obj1_zone_tol_3d: f64,
    obj2_param: f64,
    obj2_zone_tol_3d: f64,
) -> Result<f64> {
    let curve = cc_curve(cc, geometry, op)?;
    let surface1 = cc_surface1(cc, geometry, op)?;
    xsect_tol_2d_or_3d_for_classify_pair(
        k,
        curve,
        surface1,
        obj1_param,
        obj1_zone_tol_3d,
        obj2_param,
        obj2_zone_tol_3d,
    )
}

/// `SmCurveClassification::Evaluate`-style: the position and unit tangent of `curve` at
/// `param` (`Evaluate(param, 1, from_left, pts)` then `Unitize` on the tangent).
fn point_and_unit_tangent(
    k: &Kernel,
    curve: &Curve,
    param: f64,
    from_left: bool,
    op: &'static str,
) -> Result<(Point3, Vec3)> {
    let d = curve.evaluate(k, param, 1, from_left, true)?;
    let p = *d
        .first()
        .ok_or_else(|| SolidError::invalid_input(op, "no position"))?;
    let t = *d
        .get(1)
        .ok_or_else(|| SolidError::invalid_input(op, "no tangent"))?;
    // the status of the in-place Unitize is ignored (a zero tangent becomes (0, 0, 1))
    Ok((p, t.unitize_or_z()))
}

fn interval_end_position(ivl: &CurveInterval<impl ClassObject>, end: IntervalPosition) -> f64 {
    if end == IntervalPosition::Start {
        ivl.interval.min()
    } else {
        ivl.interval.max()
    }
}

/// Deferred boundary update produced by [`plan_boundary_split`] and applied only after the
/// midpoint conflict check accepts the split insertion.
#[derive(Clone, Copy)]
pub struct PendingBoundaryEdit<O: ClassObject> {
    position: IntervalPosition,
    boundary_param: f64,
    replace_boundary: Option<PointClassification<O>>,
}

/// Orders the existing boundary `(found_pc, found_param)` and incoming `(new_pc, new_param)`
/// in monotone parameter order without mutating the classification yet, returning the deferred
/// boundary update and the inner `(split_pc, split_param)` to insert.
fn plan_boundary_split<O: ClassObject>(
    position: IntervalPosition,
    found_pc: PointClassification<O>,
    found_param: f64,
    new_pc: PointClassification<O>,
    new_param: f64,
) -> (PendingBoundaryEdit<O>, PointClassification<O>, f64) {
    if position == IntervalPosition::Start {
        if new_param < found_param {
            (
                PendingBoundaryEdit {
                    position,
                    boundary_param: new_param,
                    replace_boundary: Some(new_pc),
                },
                found_pc,
                found_param,
            )
        } else {
            (
                PendingBoundaryEdit {
                    position,
                    boundary_param: found_param,
                    replace_boundary: None,
                },
                new_pc,
                new_param,
            )
        }
    } else if new_param > found_param {
        (
            PendingBoundaryEdit {
                position,
                boundary_param: new_param,
                replace_boundary: Some(new_pc),
            },
            found_pc,
            found_param,
        )
    } else {
        (
            PendingBoundaryEdit {
                position,
                boundary_param: found_param,
                replace_boundary: None,
            },
            new_pc,
            new_param,
        )
    }
}

impl<O: ClassObject> CurveClassification<O> {
    /// The classification an upstream pointer from `GetPointClassByIndex` addresses.
    pub fn pc_at(&self, loc: PointClassLoc) -> Result<&PointClassification<O>> {
        let ivl = self.at(loc.interval)?;
        Ok(match loc.end {
            IntervalPosition::Start => &ivl.start,
            IntervalPosition::Inside => &ivl.mid,
            _ => &ivl.end,
        })
    }

    /// Mutable [`CurveClassification::pc_at`].
    pub fn pc_at_mut(&mut self, loc: PointClassLoc) -> Result<&mut PointClassification<O>> {
        let ivl = self.at_mut(loc.interval)?;
        Ok(match loc.end {
            IntervalPosition::Start => &mut ivl.start,
            IntervalPosition::Inside => &mut ivl.mid,
            _ => &mut ivl.end,
        })
    }

    /// Finds the interval that contains the curve parameter `param`
    /// (`SmCurveClassification::FindInterval`): a parameter within the intersection
    /// tolerance of an interval boundary classifies as that interval's start or end (with
    /// the distance to the boundary), one in between as inside, and one beyond the whole
    /// curve that does not snap to its end is an error. `last_param` (`SM_BIG_DOUBLE` to
    /// ignore) keeps two parameters from both classifying to one boundary;
    /// `param_obj_zone_tol_3d` is the zone tolerance of the object `param` belongs to.
    ///
    /// # Errors
    ///
    /// [`IntersectFailure::ParameterOffClassifiedCurve`] (status `SM_ERR_OUTSIDE_OF_DOMAIN`)
    /// for a parameter off either end that does not snap;
    /// a defect (`SM_ERR`) when no interval is found; the errors of the curve evaluations;
    /// [`SolidError::InvalidInput`] without intervals or curve (upstream reads past them);
    /// [`SolidError::Unported`] from the zone tolerances of topology objects and the
    /// 2D tolerance mapping.
    pub fn find_interval(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        param: f64,
        last_param: f64,
        param_obj_zone_tol_3d: f64,
    ) -> Result<FoundInterval> {
        let mut out = FoundInterval {
            index: NO_INTERVAL,
            end_dist_3d: 0.0,
            position: IntervalPosition::Outside,
        };
        self.find_interval_inner(
            k,
            geometry,
            param,
            last_param,
            param_obj_zone_tol_3d,
            &mut out,
        )
        .map(|()| out)
    }

    /// `FindInterval` with its out-params left in `out` also on failure (`IsCoincident`
    /// ignores the status and reads them).
    pub fn find_interval_inner(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        param: f64,
        last_param: f64,
        param_obj_zone_tol_3d: f64,
        out: &mut FoundInterval,
    ) -> Result<()> {
        // initialize output values (done by the caller)
        let eff_zero_param = eff_zero_param();
        let size = self.size();

        // low work - parameter below min bound
        {
            let first = self.at(0)?;
            if param < first.interval.min() - eff_zero_param {
                // tolerance - 2d or 3d as needed
                let tol_2d_or_3d = pair_tol(
                    k,
                    geometry,
                    self,
                    OP_FIND,
                    param,
                    param_obj_zone_tol_3d,
                    first.interval.min(),
                    first.start.obj_zone_tol_3d(k, geometry)?,
                )?;

                // Check 3d distance against sXSectTol3d. Also, check only off the end,
                // not interior: use the curve tangent.
                // GetClassifyCrvLoc(0): SSSPointFlag ? SSSPoint : Curve(Param)
                let start_pt =
                    self.classify_crv_loc(k, geometry, &first.start, first.interval.min())?;

                // cp_Curve position, UnintTan for dParameter (SER)
                let curve = cc_curve(self, geometry, OP_FIND)?;
                let (pt, tan) = point_and_unit_tangent(k, curve, param, true, OP_FIND)?;

                // Leave rdEndDist3d as actual 3d distance.
                out.end_dist_3d = start_pt.distance(pt);

                // note: EndPt has an SSSPoint, sStartPT may not lie on m_cpCurve; snap when
                // the distance along the curve is within the snapping distance
                let line_dist_3d = line_closest_point(pt, tan, start_pt);

                // But check vs. where it is on the curve. If off the curve at the
                // beginning, dLineDist3d will be negative.
                if line_dist_3d < -tol_2d_or_3d {
                    return Err(SolidError::intersect(
                        OP_FIND,
                        IntersectFailure::ParameterOffClassifiedCurve {
                            past_end: false,
                            distance: -line_dist_3d,
                            tolerance: tol_2d_or_3d,
                        },
                    ));
                }
                // snap to the beginning of the 1st interval
                out.position = IntervalPosition::Start;
                out.index = 0;
                return Ok(());
            }
        }

        // low work - parameter above max bound
        if size > 0 {
            let last_index = size - 1;
            let last = self.at(last_index)?;
            if param > last.interval.max() + eff_zero_param {
                // tolerance - 2d or 3d as needed
                let tol_2d_or_3d = pair_tol(
                    k,
                    geometry,
                    self,
                    OP_FIND,
                    param,
                    param_obj_zone_tol_3d,
                    last.interval.max(),
                    last.end.obj_zone_tol_3d(k, geometry)?,
                )?;

                // GetClassifyCrvLoc(GetSize()): the last boundary
                let end_pt = self.classify_crv_loc(k, geometry, &last.end, last.interval.max())?;

                // cp_Curve position, UnintTan for dParameter (SER)
                let curve = cc_curve(self, geometry, OP_FIND)?;
                let (pt, tan) = point_and_unit_tangent(k, curve, param, false, OP_FIND)?;

                out.end_dist_3d = end_pt.distance(pt);

                let line_dist_3d = line_closest_point(pt, tan, end_pt);

                // But check vs. where it is on the curve.
                if line_dist_3d > tol_2d_or_3d {
                    return Err(SolidError::intersect(
                        OP_FIND,
                        IntersectFailure::ParameterOffClassifiedCurve {
                            past_end: true,
                            distance: line_dist_3d,
                            tolerance: tol_2d_or_3d,
                        },
                    ));
                }
                // snap to the end of the last interval
                out.position = IntervalPosition::End;
                out.index = last_index;
                return Ok(());
            }
        }

        // for every interval
        for i in 0..size {
            let test = self.at(i)?;
            let ivl = test.interval;
            let is_last = if i == size - 1 { 1.0 } else { 0.0 };

            // continue - when parameter is above interval max - move onto next interval
            if param > ivl.max() + eff_zero_param * is_last {
                continue;
            }

            // done - when parameter is effectively equal to interval max - SM_IP_END
            // (unless it is strictly inside and a distinct point in 3D: see below).
            // On an interval shorter than `eff_zero_param`, a parameter near both ends
            // belongs to the closer end first (e.g. `param == ivl.min()` matches `Start`).
            let near_end = param > ivl.max() - eff_zero_param;
            let near_start =
                param >= ivl.min() - eff_zero_param && param < ivl.min() + eff_zero_param;
            let prefer_start =
                near_start && near_end && (param - ivl.min()).abs() < (ivl.max() - param).abs();
            if near_end
                && !prefer_start
                && !self.distinct_from_end(
                    k,
                    geometry,
                    test,
                    param,
                    param_obj_zone_tol_3d,
                    IntervalPosition::End,
                )?
            {
                out.index = i;
                out.position = IntervalPosition::End;
                return Ok(());
            }

            // done - when parameter is effectively equal to interval min - SM_IP_START
            if near_start
                && !self.distinct_from_end(
                    k,
                    geometry,
                    test,
                    param,
                    param_obj_zone_tol_3d,
                    IntervalPosition::Start,
                )?
            {
                out.index = i;
                out.position = IntervalPosition::Start;
                return Ok(());
            }

            // get here when parameter is within current interval; check the 3d distances
            // between points to classify this as an inside or boundary point
            out.index = i;

            // Test 3D space tolerances to see if point lies near existing end-points.
            let curve = cc_curve(self, geometry, OP_FIND)?;
            let start_pt = curve.evaluate_point(k, ivl.min())?;
            let end_pt = curve.evaluate_point(k, ivl.max())?;
            let classify_pt = curve.evaluate_point(k, param)?;

            // Start/End tolerances - 2d or 3d as needed
            let start_tol = pair_tol(
                k,
                geometry,
                self,
                OP_FIND,
                param,
                param_obj_zone_tol_3d,
                ivl.min(),
                test.start.obj_zone_tol_3d(k, geometry)?,
            )?;
            let end_tol = pair_tol(
                k,
                geometry,
                self,
                OP_FIND,
                param,
                param_obj_zone_tol_3d,
                ivl.max(),
                test.end.obj_zone_tol_3d(k, geometry)?,
            )?;

            // quick check - StartPoint/TestPoint and EndPoint/TestPoint gap sizes
            let mut start_3d_dist = classify_pt.distance(start_pt);
            let mut end_3d_dist = classify_pt.distance(end_pt);

            // ClassifyPt not within ParamSpace tol of EndPts, when within Space3D Tol3d,
            // watch for misClassify due to Closed curve - check arc length not Dist3D
            if start_3d_dist < start_tol || end_3d_dist < end_tol {
                let seg = Extent1d::from_min_max(ivl.min(), param);
                start_3d_dist = curve.approximate_length(k, &seg, 5, false)?.0;

                let seg = Extent1d::from_min_max(param, ivl.max());
                end_3d_dist = curve.approximate_length(k, &seg, 5, false)?.0;
            }

            // Use ParamSpace Dist:[Param,EndPt] to help classify
            let start_u_dist = (param - ivl.min()).abs();
            let end_u_dist = (param - ivl.max()).abs();
            let last_start_u_dist = (last_param - ivl.min()).abs();

            // when both points are within tolerance (this catches both closed intervals
            // and short intervals)
            if start_3d_dist < start_tol && end_3d_dist < end_tol {
                // Use parameter distances to pick the closer end.
                if start_u_dist < end_u_dist {
                    out.position = IntervalPosition::Start;
                    out.end_dist_3d = start_3d_dist;

                    // exception when lastPoint is closer to start than this point count
                    // this point as inside
                    if last_start_u_dist < start_u_dist {
                        out.position = IntervalPosition::Inside;
                    }
                } else {
                    out.position = IntervalPosition::End;
                    out.end_dist_3d = end_3d_dist;
                }
            }
            // ParameterPoint is close to IntervalStartPoint
            else if start_3d_dist < start_tol {
                out.position = IntervalPosition::Start;
                out.end_dist_3d = start_3d_dist;

                // exception when lastPoint is closer to start than this point count this
                // point as inside
                if last_start_u_dist < start_u_dist {
                    out.position = IntervalPosition::Inside;
                }
            }
            // ParameterPoint is close to IntervalEndPoint
            else if end_3d_dist < end_tol {
                out.position = IntervalPosition::End;
                out.end_dist_3d = end_3d_dist;
            } else {
                out.position = IntervalPosition::Inside;
                out.end_dist_3d = start_3d_dist.min(end_3d_dist);
            }

            // all done
            return Ok(());
        }

        // If make it here interval not found - have an error of some sort (not reached: a
        // parameter past the last interval returned above, and the last interval takes
        // every other one)
        Err(crate::error::Failure::new(
            OP_FIND,
            IntersectFailure::Defect {
                why: "no interval took the parameter, though a parameter past the last \
                      interval's end returns before the search and the last interval takes \
                      every other one",
            },
        )
        .with_status(crate::error::SM_ERR)
        .into_error())
    }

    /// Whether `param`, which `FindInterval` would snap to the `end` (start or end) of
    /// interval `test` because it is within `SM_EFF_ZERO_PARAM` of it in parameter, is
    /// strictly inside the interval and yet a distinct point in 3D: the curve point at
    /// `param` is at least the pair intersection tolerance (`XSectTol3d` of the
    /// parameter's object and the end's object, mapped to working space) away from the
    /// curve point at the interval end, and more than the curve's scaled zero
    /// (`SmTol::GetScaledZero` of the curve: `SM_EFF_ZERO` times its size), below which
    /// its evaluation cannot tell points apart. Such a point is classified by the 3D
    /// tests that follow instead of being snapped.
    ///
    /// Without a classification curve, or when a tolerance, point or scaled zero cannot
    /// be computed, it answers `false` and upstream's parameter snap stands, as upstream
    /// needed none of them to snap: a failure of this extra measurement is never a new
    /// error of `FindInterval`. The exceptions propagate, as elsewhere in this file: an
    /// unported callee, a cancellation or a certification refusal
    /// (`SolidError::is_unported_or_cancelled`) is never answered for.
    ///
    /// A parameter tolerance alone cannot tell points apart on a fast-parametrised
    /// curve: a loop bisector across an infinite cylinder spans the ±1234567 sentinel
    /// axial range over [0, 1], so 1.2e-8 in parameter is 0.03 in 3D. There two
    /// circle edges 3.5e-3 apart (a 3.5e-3 tall face at scale 1e-3) were snapped to
    /// one boundary and merged, dropping a loop crossing.
    fn distinct_from_end(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        test: &CurveInterval<O>,
        param: f64,
        param_obj_zone_tol_3d: f64,
        end: IntervalPosition,
    ) -> Result<bool> {
        let ivl = test.interval;
        // only a parameter strictly inside the interval can become an interior point
        if !(param > ivl.min() && param < ivl.max()) {
            return Ok(false);
        }
        // a classification without a resolvable curve has no 3D separation to measure:
        // keep upstream's parameter snap (which needs no curve)
        let Some(curve) = self.curve().and_then(|c| geometry.curve(c)) else {
            return Ok(false);
        };
        let (end_param, end_pc) = if end == IntervalPosition::Start {
            (ivl.min(), &test.start)
        } else {
            (ivl.max(), &test.end)
        };
        // any failure to measure keeps upstream's snap, which needed none of these
        let measured = || -> Result<bool> {
            let tol = pair_tol(
                k,
                geometry,
                self,
                OP_FIND,
                param,
                param_obj_zone_tol_3d,
                end_param,
                end_pc.obj_zone_tol_3d(k, geometry)?,
            )?;
            let end_pt = curve.evaluate_point(k, end_param)?;
            let classify_pt = curve.evaluate_point(k, param)?;
            let dist = classify_pt.distance(end_pt);
            if dist < tol {
                return Ok(false);
            }
            // and beyond the curve's scaled zero (its size times SM_EFF_ZERO): closer
            // points are not told apart by its evaluation
            Ok(dist > scaled_zero_of_curve(k, curve)?)
        };
        match measured() {
            Ok(distinct) => Ok(distinct),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(false),
        }
    }

    /// The point classification at curve parameter `param`
    /// (`SmCurveClassification::FindPointClass`): that of the interval start, interior or
    /// end [`CurveClassification::find_interval`] picks.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::find_interval`].
    pub fn find_point_class(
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

    /// Inserts a point classification at curve parameter `curve_param`, or merges it with
    /// the classification of the interval boundary it snaps to
    /// (`SmCurveClassification::InsertPointClass`). A parameter inside an interval
    /// splits it; one on a boundary combines with the boundary's classification unless
    /// the two conflict (different edges, different vertices, a vertex and an edge not
    /// connected, an unclassified end that is off by more than the intersection
    /// tolerance), when it is inserted, or `force_insertion`. Returns `rbInsertionMade`:
    /// true when inserted or merged, false when an interior classification conflicts
    /// (the new one is ignored) or when the existing values were kept.
    ///
    /// `last_curve_param` (`SM_BIG_DOUBLE` to ignore) keeps two parameters of a sequence
    /// from both classifying to one boundary.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::find_interval`] and
    /// [`CurveClassification::insert_at`]; [`SolidError::Unported`] for topology
    /// objects, and for a surf/surf/surf point a merge propagates to a vertex
    /// classification (`SmVertex::SetPoint`; [`Self::insert_point_class_mut`] makes
    /// the move).
    pub fn insert_point_class(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        point_class: &PointClassification<O>,
        curve_param: f64,
        last_curve_param: f64,
        force_insertion: bool,
    ) -> Result<bool> {
        self.insert_point_class_in(
            &mut ReadOnly { k, g: geometry },
            point_class,
            curve_param,
            last_curve_param,
            force_insertion,
        )
    }

    /// Applies a deferred boundary update chosen by [`plan_boundary_split`] once the split
    /// insertion has passed its midpoint conflict check.
    fn apply_boundary_split(
        &mut self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        index: usize,
        edit: PendingBoundaryEdit<O>,
    ) -> Result<()> {
        if edit.position == IntervalPosition::Start {
            ignore_status(edit_interval_min(
                k,
                geometry,
                self,
                index,
                edit.boundary_param,
                false,
            ))?;
            if let Some(new_pc) = edit.replace_boundary {
                if let Some(slot) = slot_mut(self, index) {
                    slot.start = new_pc;
                }
                if index > 0 {
                    if let Some(prev) = slot_mut(self, index - 1) {
                        prev.end = new_pc;
                    }
                }
            }
        } else {
            ignore_status(edit_interval_max(
                k,
                geometry,
                self,
                index,
                edit.boundary_param,
                false,
            ))?;
            if let Some(new_pc) = edit.replace_boundary {
                if let Some(slot) = slot_mut(self, index) {
                    slot.end = new_pc;
                }
                if index + 1 < self.size() {
                    if let Some(next) = slot_mut(self, index + 1) {
                        next.start = new_pc;
                    }
                }
            }
        }
        Ok(())
    }

    /// `InsertPointClass` over either kind of adapter.
    pub fn insert_point_class_in(
        &mut self,
        a: &mut impl Imprint<O>,
        point_class: &PointClassification<O>,
        curve_param: f64,
        last_curve_param: f64,
        force_insertion: bool,
    ) -> Result<bool> {
        let (k, geometry) = (a.kernel(), a.geometry());
        // init output
        let mut insertion_made = false;
        let mut curve_param = curve_param;

        // locals
        let mut do_insertion = force_insertion;
        let mut insert_pc = *point_class;
        let mut pending_boundary_edit: Option<PendingBoundaryEdit<O>> = None;
        let pt_class_type = point_class.point_class();
        let pt_class_deviation = point_class.deviation();
        let pt_class_zone_tol_3d = point_class.obj_zone_tol_3d(k, geometry)?;
        let pt_class_pre_snap_param = if point_class.pre_snap_param() == BIG_DOUBLE {
            curve_param
        } else {
            point_class.pre_snap_param()
        };

        // classify parameter against current CurveClassification intervals
        let found = self.find_interval(
            k,
            geometry,
            curve_param,
            last_curve_param,
            pt_class_zone_tol_3d,
        )?;
        let index = found.index;
        let mut position = found.position;
        let end_dist_3d = found.end_dist_3d;

        // for this CurveInterval
        let ivl = *self.at(index)?;

        // undo all but the tightest jumps
        {
            // get IvlEnd_Obj locals
            let (ivl_end_param, ivl_end_zone_tol_3d) = if position == IntervalPosition::Start {
                (ivl.interval.min(), ivl.start.obj_zone_tol_3d(k, geometry)?)
            } else {
                (ivl.interval.max(), ivl.end.obj_zone_tol_3d(k, geometry)?)
            };

            // XSectTol3d(IvlEnd_Obj, ThisPointClass_Obj) mapped to working space
            let xsect_tol_2d_or_3d = pair_tol(
                k,
                geometry,
                self,
                OP_INSERT,
                ivl_end_param,
                ivl_end_zone_tol_3d,
                curve_param,
                pt_class_zone_tol_3d,
            )?;

            let scaled_zero_sqrt = scaled_zero_sqrt_of(&curve_param);
            if ((position == IntervalPosition::Start
                && (ivl.interval.min() - curve_param).abs() > scaled_zero_sqrt)
                || (position == IntervalPosition::End
                    && (ivl.interval.max() - curve_param).abs() > scaled_zero_sqrt))
                && end_dist_3d > eff_zero_sq()
                && end_dist_3d > xsect_tol_2d_or_3d
                && ivl.interval.contains_value(curve_param, 0.0)
            {
                // undo all but the tightest jumps
                position = IntervalPosition::Inside;
            }
        }

        // Test whether we have to insert the point classification into an interval, or
        // merge it with a point classification that's already in. Normally
        // PointClassifications on existing boundaries are merged not inserted.
        // This big if-statement will check those cases on existing boundaries.

        // (not upstream) whether the merge below compares the input as tied with the
        // boundary: set for two vertices that are indistinguishable
        let mut keep_found = false;

        // when inserting point param is on a boundary and Insertion is to be computed
        if !do_insertion
            && (position == IntervalPosition::Start || position == IntervalPosition::End)
        {
            // boundary locals
            let boundary = if position == IntervalPosition::Start {
                &ivl.start
            } else {
                &ivl.end
            };
            let ivl_end_pt_param = interval_end_position(&ivl, position);
            let ivl_end_pt_pre_snap_param = if boundary.pre_snap_param() == BIG_DOUBLE {
                ivl_end_pt_param
            } else {
                boundary.pre_snap_param()
            };
            let ivl_end_pt_deviation = boundary.deviation();
            let ivl_end_pt_object = boundary.object();
            let ivl_end_pt_type = boundary.point_class();
            let ivl_end_pt_zone_tol_3d = boundary.obj_zone_tol_3d(k, geometry)?;

            // next a sequence of incompatible topology checks

            // when existing boundary and new point are both EDGE classified but to
            // different objects
            if ivl_end_pt_type == PointClassType::Edge
                && pt_class_type == PointClassType::Edge
                && ivl_end_pt_object != point_class.object()
            {
                // and parameters are not exactly equal
                if !are_same_to_tol(ivl_end_pt_param, curve_param, eff_zero_param()) {
                    // schedule insertion (makes a short interval)
                    do_insertion = true;
                }
            }

            // when existing boundary and new point are both VERTEX classified but to
            // different objects
            if ivl_end_pt_type == PointClassType::Vertex
                && pt_class_type == PointClassType::Vertex
                && ivl_end_pt_object != point_class.object()
            {
                // Gather CurvePtClass and IvlEndPt_PtClass local information
                let ivl_end_pt_point = vertex_point(
                    geometry,
                    ivl_end_pt_object.ok_or_else(|| missing_defect(OP_INSERT, PC_NO_OBJECT))?,
                )?;
                // (the second vertex's point is only read by the SE_MSG test below)
                let _pt_class_point = vertex_point(
                    geometry,
                    point_class
                        .object()
                        .ok_or_else(|| missing_defect(OP_INSERT, PC_NO_OBJECT))?,
                )?;

                let scaled_zero = ivl_end_pt_point.scaled_zero();
                let scaled_zero_param = ivl_end_pt_param.scaled_zero();

                let pt_class_zero_deviation = is_zero_to_tol(pt_class_deviation, scaled_zero);
                let ivl_end_pt_zero_deviation = is_zero_to_tol(ivl_end_pt_deviation, scaled_zero);

                let pt_class_param_count =
                    if are_same_to_tol(curve_param, pt_class_pre_snap_param, scaled_zero_param) {
                        1
                    } else {
                        2
                    };
                let ivl_end_pt_param_count = if are_same_to_tol(
                    ivl_end_pt_param,
                    ivl_end_pt_pre_snap_param,
                    scaled_zero_param,
                ) {
                    1
                } else {
                    2
                };
                let pre_snap_param_count = if are_same_to_tol(
                    pt_class_pre_snap_param,
                    ivl_end_pt_pre_snap_param,
                    scaled_zero_param,
                ) {
                    1
                } else {
                    2
                };

                // when the vertices are 3 space coincident or when deviations are both
                // zero or deviations are only less than tol and the vertices can't be
                // distinguished in the Curve's param space, upstream signals
                // SM_ERR_BAD_COINCIDENT_VERTICES (SE_MSG, no effect on the flow)
                let _ = (pt_class_param_count, ivl_end_pt_param_count);

                // When both PtClass Deviations are effectively zero
                if pt_class_zero_deviation && ivl_end_pt_zero_deviation {
                    // when the preSnap parameters are distinct - make a short interval,
                    // keeping the boundary and interior point in monotone parameter order
                    // so the split does not invert or overlap the interval.
                    if pre_snap_param_count == 2 {
                        let (edit, split_pc, split_param) = plan_boundary_split(
                            position,
                            *boundary,
                            ivl_end_pt_pre_snap_param,
                            *point_class,
                            pt_class_pre_snap_param,
                        );
                        pending_boundary_edit = Some(edit);
                        insert_pc = split_pc;
                        curve_param = split_param;
                        do_insertion = true;
                    } else {
                        // the preSnap parameters are the same (upstream: SE_MSG only).
                        // Not upstream: keep the found vertex. Upstream merges, and
                        // `Combine` then keeps the vertex with the smaller gap; both gaps
                        // are zero to the scaled zero tested above, so that comparison
                        // orders rounding noise, and the vertex (hence the loop) that owns
                        // this crossing changed with the model's scale (query.face_p4
                        // gen0381: at scale 1e-3 the gaps 2.2e-19 and 0 kept the second
                        // vertex, at scale 1 the gaps 2.2e-16 and 8.9e-16 the first). The
                        // first vertex inserted is kept: the insertion order follows the
                        // topology, which is the same at every scale. The merge below still
                        // runs `Combine`, with the input tied to the boundary's gap.
                        keep_found = true;
                    }
                }
                // When the input PtClass Deviation is effectively zero and the found
                // PtClass Deviation is large - replace the found PtClass with the input
                else if pt_class_zero_deviation && !ivl_end_pt_zero_deviation {
                    // make sure current interval ends on input point preSnapParameter and
                    // overwrite IvlEndPt_PtClass with InputPtClass
                    if position == IntervalPosition::Start {
                        ignore_status(edit_interval_min(
                            k,
                            geometry,
                            self,
                            index,
                            pt_class_pre_snap_param,
                            true,
                        ))?;
                        // (upstream's stale reference to slot `index`, UB-256 parity: `slot_mut`)
                        if let Some(slot) = slot_mut(self, index) {
                            slot.start = *point_class;
                        }
                    } else {
                        ignore_status(edit_interval_max(
                            k,
                            geometry,
                            self,
                            index,
                            pt_class_pre_snap_param,
                            true,
                        ))?;
                        // (upstream's stale reference to slot `index`, UB-256 parity: `slot_mut`)
                        if let Some(slot) = slot_mut(self, index) {
                            slot.end = *point_class;
                        }
                    }

                    // no need to insert point
                    return Ok(false);
                }
                // When the found PtClass Deviation is effectively zero and the input
                // PtClass Deviation is large - use the Found PtClass
                else if !pt_class_zero_deviation && ivl_end_pt_zero_deviation {
                    // make sure current interval ends on found point preSnapParameter
                    if position == IntervalPosition::Start {
                        ignore_status(edit_interval_min(
                            k,
                            geometry,
                            self,
                            index,
                            ivl_end_pt_pre_snap_param,
                            true,
                        ))?;
                    } else {
                        ignore_status(edit_interval_max(
                            k,
                            geometry,
                            self,
                            index,
                            ivl_end_pt_pre_snap_param,
                            true,
                        ))?;
                    }

                    // no need to insert point
                    return Ok(false);
                }
                // When both PtClass Deviations are larger than zero but less than
                // tolerance
                else if !pt_class_zero_deviation && !ivl_end_pt_zero_deviation {
                    // treat this just like intersecting two vertices tightly: if they have
                    // distinct preSnapParameters - insert a short segment in monotone
                    // parameter order, else SE_MSG only
                    if pre_snap_param_count == 2 {
                        let (edit, split_pc, split_param) = plan_boundary_split(
                            position,
                            *boundary,
                            ivl_end_pt_pre_snap_param,
                            *point_class,
                            pt_class_pre_snap_param,
                        );
                        pending_boundary_edit = Some(edit);
                        insert_pc = split_pc;
                        curve_param = split_param;
                        do_insertion = true;
                    }
                }
            } // end conflicting VERTEX/VERTEX case

            // for conflicting VERTEX/EDGE and EDGE/VERTEX cases
            let adjacency: Option<(Option<O>, Option<O>)> = if ivl_end_pt_type
                == PointClassType::Vertex
                && pt_class_type == PointClassType::Edge
            {
                Some((ivl_end_pt_object, point_class.object()))
            } else if ivl_end_pt_type == PointClassType::Edge
                && pt_class_type == PointClassType::Vertex
            {
                Some((point_class.object(), ivl_end_pt_object))
            } else {
                None
            };

            // when an EDGE/VERTEX conflict exists
            if let Some((vertex, edge)) = adjacency {
                let edge = edge.ok_or_else(|| missing_defect(OP_INSERT, PC_NO_OBJECT))?;
                let (test_v, other_test_v) = edge_vertices(geometry, edge)?;

                // when the edge is not connected to the vertex and parameters are not
                // exactly equal
                if vertex != Some(test_v)
                    && vertex != Some(other_test_v)
                    && !are_same(ivl_end_pt_param, curve_param)
                {
                    // schedule insertion (makes a short interval)
                    do_insertion = true;
                }
            }

            // XSectTol3d(IvlEnd_Obj, ThisPointClass_Obj) mapped to working space
            let xsect_tol_2d_or_3d = pair_tol(
                k,
                geometry,
                self,
                OP_INSERT,
                ivl_end_pt_param,
                ivl_end_pt_zone_tol_3d,
                curve_param,
                pt_class_zone_tol_3d,
            )?;

            // when points are close but not exactly equal in 3D XYZ space to interval
            // Begin/End boundaries
            if (index == 0 || index + 1 == self.size())
                && ivl_end_pt_type == PointClassType::Unknown
                && end_dist_3d > xsect_tol_2d_or_3d
            {
                // schedule insertion (makes a short interval)
                do_insertion = true;
            }

            // when points are close but not exactly equal in 1D param space (bRunParamTest
            // is the constant TRUE)
            let scaled_zero_param = eff_zero_param();
            if ivl_end_pt_type == PointClassType::Unknown
                && ((position == IntervalPosition::Start
                    && curve_param > ivl_end_pt_param + scaled_zero_param)
                    || (position == IntervalPosition::End
                        && curve_param < ivl_end_pt_param - scaled_zero_param))
            {
                do_insertion = true;
            }
        } // end when inserting point param is on a boundary and Insertion is to be computed

        // State: bDoInsertion is set. Now either insert, or merge with start or end.
        let ivl = *self.at(index)?;

        // when inserting a PointClassification
        if position == IntervalPosition::Inside || do_insertion {
            // error case - conflicting classification objects (checked before applying any
            // deferred boundary update so a rejected insertion leaves the interval untouched)
            if ivl.mid.point_class() != PointClassType::Unknown
                && (ivl.mid.object() != point_class.object()
                    || ivl.mid.object() != insert_pc.object())
            {
                // Sorry we can't insert anything here because it already has a
                // classification (upstream only warns, SM_DBG_WARN)
                return Ok(false);
            }

            if let Some(edit) = pending_boundary_edit {
                self.apply_boundary_split(k, geometry, index, edit)?;
            }
            let ivl = *self.at(index)?;

            // execute the insertion
            insertion_made = true;

            // First duplicate this interval just past itself.
            insert_at(k, self, index + 1, &ivl)?;

            // Set the PointClass between the two intervals to be the given PointClass.
            {
                let ivl1 = self.at_mut(index)?;
                ivl1.end = insert_pc;
                ivl1.interval = Extent1d::from_min_max(ivl1.interval.min(), curve_param);
                ivl1.mid.unset_parameters();
            }
            {
                let ivl2 = self.at_mut(index + 1)?;
                ivl2.start = insert_pc;
                ivl2.interval = Extent1d::from_min_max(curve_param, ivl2.interval.max());
                ivl2.mid.unset_parameters();
            }
        }
        // when merging a start boundary point classification
        else if position == IntervalPosition::Start {
            let found_ivl = self.at_mut(index)?;
            let found_object = found_ivl.start.object();
            let input = tied_to(point_class, &found_ivl.start, keep_found);
            if a.combine(&mut found_ivl.start, &input)? == Precedence::Other {
                found_ivl.start = *point_class;
            }
            insertion_made = true;

            // remember to merge the neighbor interval's boundary point
            if index > 0 {
                let found2 = self.at_mut(index - 1)?;
                let tie = keep_found && holds_vertex(&found2.end, found_object);
                let input = tied_to(point_class, &found2.end, tie);
                if a.combine(&mut found2.end, &input)? == Precedence::Other {
                    found2.end = *point_class;
                }
            }
        }
        // when merging an end boundary point classification
        else if position == IntervalPosition::End {
            let found_ivl = self.at_mut(index)?;
            let found_object = found_ivl.end.object();
            let input = tied_to(point_class, &found_ivl.end, keep_found);
            if a.combine(&mut found_ivl.end, &input)? == Precedence::Other {
                found_ivl.end = *point_class;
            }
            insertion_made = true;

            // remember to merge the neighbor interval's boundary point
            if index + 1 < self.size() {
                let found2 = self.at_mut(index + 1)?;
                let tie = keep_found && holds_vertex(&found2.start, found_object);
                let input = tied_to(point_class, &found2.start, tie);
                if a.combine(&mut found2.start, &input)? == Precedence::Other {
                    found2.start = *point_class;
                }
            }
        }

        Ok(insertion_made)
    }

    /// Removes the point classification at the start or end of interval `index`
    /// (`SmCurveClassification::RemovePointClass`): an end of the whole curve goes back to
    /// unknown; a boundary between two intervals connects them
    /// (`ConnectIntervals(index, which, FALSE)`, whose status is ignored).
    ///
    /// # Errors
    ///
    /// [`IntersectFailure::PositionNotAnEnd`] for a position other than start or end and
    /// [`IntersectFailure::IntervalIndexPastEnd`] for an interval index past the end (both
    /// `SM_ERR`); those of [`CurveClassification::connect_intervals`].
    pub fn remove_point_class(&mut self, index: usize, position: IntervalPosition) -> Result<()> {
        // check input - eIPos an allowed value
        if position != IntervalPosition::Start && position != IntervalPosition::End {
            return Err(SolidError::intersect(
                OP_REMOVE,
                IntersectFailure::PositionNotAnEnd,
            ));
        }

        // check input - valid lIndex
        if index >= self.size() {
            return Err(SolidError::intersect(
                OP_REMOVE,
                IntersectFailure::IntervalIndexPastEnd {
                    index,
                    size: self.size(),
                },
            ));
        }

        // locals
        let has_neighbor = if position == IntervalPosition::Start {
            index > 0
        } else {
            index + 1 < self.size()
        };

        // Determine what action to take
        //  case 1: end Boundary Point with no neighbor - reset PointClassification to
        //          SM_PC_UNKNOWN
        //  case 2: End Boundary Point with a neighbor - connect the intervals
        if has_neighbor {
            // Point being removed divides two intervals (the status is ignored)
            ignore_status(connect_intervals(self, index, position, false))?;
        } else {
            // reset the PtClassification back to its SM_PC_UNKNOWN state
            let default_point = PointClassification::new(self.src_zone_tol_3d());
            let ivl = self.at_mut(index)?;
            if position == IntervalPosition::Start {
                ivl.start = default_point;
            } else {
                ivl.end = default_point;
            }
        }

        Ok(())
    }
}

impl<O: ClassObject> CurveClassification<O> {

    /// Classify interval `index` as on `edge`, each end unclassified before and on the edge at
    /// its parameter `unclassified` there.
    pub fn mark_edge_interval(
        &mut self,
        index: usize,
        edge: O,
        unclassified: [Option<f64>; 2],
    ) -> Result<()> {
        let at = self.at_mut(index)?;
        at.mid.set_class_object(PointClassType::Edge, Some(edge));
        for (pc, param) in [
            (&mut at.start, unclassified[0]),
            (&mut at.end, unclassified[1]),
        ] {
            if let Some(param) = param {
                pc.set_class_object(PointClassType::Edge, Some(edge));
                pc.set_t_param(param, false);
            }
        }
        Ok(())
    }
}

/// Not upstream: whether `curve` over `interval` lies within `band` of `edge_curve` as a
/// whole, where the two ends of `interval` drop onto `edge_curve` at `edge_params`; decided
/// on enclosures, never on samples ([`pieces_apart_bound`]).
///
/// # Errors
///
/// Those of the end evaluations and of a curve on a surface's enclosure ([`piece_tube`]).
pub fn piece_within_band(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    edge_curve: &Curve,
    edge_params: [f64; 2],
    band: f64,
) -> Result<bool> {
    // written so that a NaN bound refuses
    Ok(
        pieces_apart_bound(k, curve, interval, edge_curve, edge_params, band)?
            .is_some_and(|d| d < band),
    )
}

/// A piece of a curve enclosed about its chord `[a, b]`: every point of the piece within
/// `rho` of that segment and every point of the segment within `rho` of the piece, `a` and
/// `b` within `ea` and `eb` of the piece's exact ends ([`piece_tube`]).
#[derive(Clone, Copy)]
struct Tube {
    a: Point3,
    ea: f64,
    b: Point3,
    eb: f64,
    rho: f64,
}

impl Tube {
    /// The same tube with its ends swapped.
    const fn reversed(self) -> Self {
        Self {
            a: self.b,
            ea: self.eb,
            b: self.a,
            eb: self.ea,
            rho: self.rho,
        }
    }
}

/// Pieces of a curve on a surface's chord gap ([`crv_on_surf_tube`]) bisects before it
/// refuses.
const CRV_ON_SURF_TUBE_PIECES: usize = 256;

/// Not upstream: the [`Tube`] of `curve` over `interval`, `None` when the piece is not
/// enclosed. `tol` is the distance the caller compares the tube with.
///
/// A curve with certified control points ([`Curve::piece_hull_points`]) lies in their convex
/// hull, whose first and last points are its ends. Distance from a segment is convex, so every
/// point of the piece lies within `rho` of the chord between them, `rho` the largest distance
/// of a control point from it ([`segment_distance_bound`]), each point within twice its
/// coordinate error of the exact one. The piece runs from one end of the chord to the other, so
/// its projection onto the chord's line covers the chord: every point of the chord is within
/// `rho` of the piece too.
///
/// A curve on a surface `S(W(t))` (its UV curve `W` and its surface `S`) has no control points
/// of its own. Its chord is taken as the line `L` of degree 1 over `interval` through its two
/// end points as evaluated, and `rho` is the proved bound on the distance between `L` and the
/// image `S(W)` over `interval` both ways ([`trim_image_gap_bound_within`]: the surface's exact
/// net and the UV curve's NURBS data in rounded interval arithmetic). The chord is `L` itself,
/// so its ends are exact (`ea = eb = 0`).
///
/// A UV line's evaluation `P + s scale V` rounds, so its points are not those of its NURB, and
/// the enclosure takes only an exactly evaluated trim. A UV line along a parameter direction
/// (one coordinate of `V` nonzero) is taken all the same: its other coordinate is `P`'s
/// exactly at every parameter (`P_c + x 0 = P_c` for a finite `x`), and its coordinate along
/// `V` is monotone in the parameter (each rounded operation is), so its evaluated points run
/// along the segment between its two evaluated ends and never leave it. Only how fast they
/// run along it differs from the segment's own parameter, which the enclosure does not depend
/// on (it bounds the distance of the images as sets, both ways). So the piece's UV curve is
/// that segment, the line of degree 1 between the evaluated ends over `interval`: it is the
/// trim enclosed.
///
/// A surface without an exact net, a UV curve of another kind than a B-spline, an ellipse or
/// such a line, or a gap that the bisection does not enclose within its budget gives `None`;
/// a gap above `tol` gives an infinite `rho`.
///
/// [`trim_image_gap_bound_within`]: crate::query::curve_surface_gap::trim_image_gap_bound_within
///
/// # Errors
///
/// Those of the end evaluations, of the surface's copy and of the enclosure.
fn piece_tube(k: &Kernel, curve: &Curve, interval: &Extent1d, tol: f64) -> Result<Option<Tube>> {
    if let Some(points) = curve.piece_hull_points(interval) {
        let (Some(&(a, ea)), Some(&(b, eb))) = (points.first(), points.last()) else {
            return Ok(None);
        };
        let e_ends = ea.max(eb);
        // NaN propagates (a NaN distance proves nothing)
        let rho = points.iter().fold(0.0_f64, |m, &(q, eq)| {
            let d = segment_distance_bound(q, a, b) + 2.0 * (eq + e_ends);
            if d.is_nan() || d > m {
                d
            } else {
                m
            }
        });
        return Ok(Some(Tube { a, ea, b, eb, rho }));
    }
    let CurveKind::CrvOnSurf(cos) = curve.kind() else {
        return Ok(None);
    };
    let (t0, t1) = (interval.min(), interval.max());
    if !(t0 < t1 && t0.is_finite() && t1.is_finite()) {
        return Ok(None);
    }
    let (a, b) = (curve.evaluate_point(k, t0)?, curve.evaluate_point(k, t1)?);
    let Some(chord) = chord_line(a, b, t0, t1, 3) else {
        return Ok(None);
    };
    // a UV line along a parameter direction: its points as evaluated lie on the segment
    // between its two evaluated ends (see the docs above); any other UV line is refused below
    let iso;
    let uv = match cos.uv_curve().kind() {
        CurveKind::Line(l) => {
            let v = l.line_vector();
            let along_u = v.x != 0.0 && v.y == 0.0 && v.z == 0.0;
            let along_v = v.x == 0.0 && v.y != 0.0 && v.z == 0.0;
            if !(along_u || along_v) {
                return Ok(None);
            }
            let (w0, w1) = (
                cos.uv_curve().evaluate_point(k, t0)?,
                cos.uv_curve().evaluate_point(k, t1)?,
            );
            let Some(line) = chord_line(w0, w1, t0, t1, 2) else {
                return Ok(None);
            };
            iso = line;
            &iso
        }
        _ => cos.uv_curve(),
    };
    // (a copy without owner, as the drops use: its evaluations do not trim to a face)
    let mut surface = cos.surface().clone_for_evaluation()?;
    let _ = surface.set_owner(None);
    // (below a thousandth of the tolerance a tighter bound changes nothing)
    let floor = 1.0e-3 * tol;
    let rho = crate::query::curve_surface_gap::trim_image_gap_bound_within(
        k,
        &surface,
        &chord,
        uv,
        [t0, t1],
        floor,
        [floor, tol],
        Some(CRV_ON_SURF_TUBE_PIECES),
    )?;
    Ok(rho.map(|rho| Tube {
        a,
        ea: 0.0,
        b,
        eb: 0.0,
        rho,
    }))
}

/// The line of degree 1 from `a` at `t0` to `b` at `t1` (`t0 < t1`), as a B-spline of
/// dimension `dim` whose control points are `a` and `b` exactly; `None` when it cannot be
/// built.
fn chord_line(a: Point3, b: Point3, t0: f64, t1: f64, dim: u64) -> Option<Curve> {
    use crate::nurbs::b_spline_curve::BSplineCurve;
    use crate::nurbs::crv_basic::Curve as NurbCurve;
    use crate::nurbs::math::{CPoint, NOW};
    let pw = vec![
        CPoint::new(a.x, a.y, a.z, NOW),
        CPoint::new(b.x, b.y, b.z, NOW),
    ];
    let nurb = NurbCurve::new(pw, 1, vec![t0, t0, t1, t1]).ok()?;
    Some(Curve::from(BSplineCurve::from_nurb(nurb, dim, false)))
}

/// Not upstream: a bound `d` such that every point of `curve` over `interval` is within `d`
/// of the piece of `other` between `other_params` and every point of that piece within `d`
/// of the curve over `interval`, the first of `other_params` paired with `interval`'s start.
///
/// Each piece lies within its `rho` of its chord and its chord within `rho` of it
/// ([`piece_tube`]). The point of one chord at fraction `s` lies within `max(|a - a'|,
/// |b - b'|)` of the point at `s` of the other (the distance is convex in `s`), each end gap
/// widened by twice the ends' errors and for its rounding ([`segment_distance_bound`]). So
/// every point of either piece is within `rho_c + max gap + rho_e` of the other, widened by
/// `gamma(3)` for the sum. `None` when either piece has no [`Tube`]; NaN propagates. `tol` is
/// the distance the caller compares the bound with ([`piece_tube`]).
///
/// # Errors
///
/// Those of [`piece_tube`].
pub fn pieces_apart_bound(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    other: &Curve,
    other_params: [f64; 2],
    tol: f64,
) -> Result<Option<f64>> {
    let [s0, s1] = other_params;
    let Some(c) = piece_tube(k, curve, interval, tol)? else {
        return Ok(None);
    };
    let Some(e) = piece_tube(
        k,
        other,
        &Extent1d::from_min_max(s0.min(s1), s0.max(s1)),
        tol,
    )?
    else {
        return Ok(None);
    };
    // the other piece's end at the curve's start first
    let e = if s0 <= s1 { e } else { e.reversed() };
    let gap_a = segment_distance_bound(c.a, e.a, e.a) + 2.0 * (c.ea + e.ea);
    let gap_b = segment_distance_bound(c.b, e.b, e.b) + 2.0 * (c.eb + e.eb);
    let ends = if gap_a.is_nan() || gap_a > gap_b {
        gap_a
    } else {
        gap_b
    };
    Ok(Some((c.rho + ends + e.rho) * (1.0 + gamma(3))))
}

/// An upper bound of the distance from `q` to the segment `[a, b]`: the distance to its
/// point at the clamped projection fraction `s` (any `s` in `[0, 1]` bounds it), widened by
/// the rounding of that point and of the difference and norm (`γ_16` of the largest
/// coordinate, `γ_4` relative). NaN for a NaN coordinate.
fn segment_distance_bound(q: Point3, a: Point3, b: Point3) -> f64 {
    let ab = b - a;
    let len2 = ab.dot(ab);
    let s = if len2 > 0.0 {
        let s = (q - a).dot(ab) / len2;
        if s.is_finite() {
            s.clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else {
        0.0
    };
    let size = |v: Point3| v.x.abs().max(v.y.abs()).max(v.z.abs());
    let scale = size(q).max(size(a)).max(size(b));
    ((q - (a + s * ab)).length() + gamma(16) * scale) * (1.0 + gamma(4))
}

/// The distance from `p` to `edge_crv`, the curve of edge handle `edge`, over the edge's
/// interval and the edge parameter of the closest point; `None` when the drop fails.
pub fn drop_onto_edge<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    (edge, edge_crv): (O, &Curve),
    p: Point3,
    tol: f64,
) -> Result<Option<(f64, f64)>> {
    let dropped = edge_crv.drop_point(
        k,
        &edge_interval(geometry, edge)?,
        p,
        None,
        tol,
        None,
        SolverOperation::Minimize,
    )?;
    Ok(dropped
        .success
        .then_some((dropped.distance, dropped.parameter)))
}

/// The part of the classified interval within which a curve must leave the band of an edge
/// for its contact with the edge to be a tangent touch ([`snap_tangent_touch_to_end`]):
/// upstream's `size_ratio` bound for a run it takes for a tangent touch (`sm_InsertSolutions`).
const TOUCH_SIZE_RATIO: f64 = 0.05;

/// The least distance from the edge, as a part of its angle to the edge times its way to the
/// curve's end, of a point solution [`snap_tangent_touch_to_end`] takes for a point of a
/// tangent touch: a quarter of a parabola's (one half), where a crossing's is zero.
const TOUCH_GAP_RATIO: f64 = 0.125;

/// Not upstream (#26813): moves the point solution `sol`, where the classification's curve
/// touches `edge` tangentially, to an end of the classified interval, when the touch
/// reaches that end.
///
/// Where two curves cross, the distance between them grows in proportion to the distance
/// from the crossing, so a root of it is the crossing to rounding. Where they are tangent
/// it grows with the square: over a stretch of `sqrt(8 tol / k)` (`k` the difference of
/// their curvatures) the curve lies within `tol` of the edge, and within the accuracy of
/// the two curves themselves over a good part of it, so the intersector's point is some
/// point of that stretch and no more (the cut in #26813: 2.4e-9 from the edge and 2.6e-4
/// from the curve's end, where an intersection curve arrives at a face's outline tangent
/// to it). When the curve also ends in that stretch, on the edge, the classification gets
/// two points on the edge for one touch, the intersector's and the curve's end, and the
/// piece between them, which lies within the band whatever it is, is taken for a run along
/// the edge ([`CurveClassification::classify_edge_interval`]): the edge is then split at
/// two points of one touch, and the pieces of faces between them have no area.
///
/// The touch reaches an end of the interval when the piece of the curve from the solution
/// to that end is proved within `tol` of the edge as a whole
/// ([`piece_within_band`]: on enclosures, never on samples).
/// It is a touch, and not the start of a run along the edge that happens to stop there,
/// when the curve is as close to the edge before the solution as after it: the piece of the
/// same parameter length on the other side of the solution is proved within `tol` of the
/// edge too. A run starts where the curve comes into the band, so the piece before a point
/// of it is outside the band once it is as long as the run; a touch has the band on both
/// sides of the solution. Two curves of nearly one curvature (two arcs whose axes lie
/// 8.4e-5 apart) stay within the band of each other over a long stretch, any piece of
/// which is a run between two points on it: the stretch is a touch only when the curve
/// is out of the band a twentieth of the classified interval before the solution
/// ([`TOUCH_SIZE_RATIO`], the size below which upstream takes a run for a tangent touch),
/// by its distance from the edge there. Two curves that cross at a small angle (two such
/// arcs, at 1e-6 rad) meet at the solution itself: it is on the edge, where a point of a
/// touch is off it by half its angle to the edge times its way to the touch (a
/// parabola's), so a solution nearer the edge than [`TOUCH_GAP_RATIO`] of that product
/// stays (the crossing: 5e-4 of it; the touches of #26813: 0.26 and 0.30). And an end at
/// a vertex of the edge is that vertex's, by the vertex's own classification: only an end
/// inside the edge, farther than `tol` and the vertex's own tolerance together from each
/// of its vertices, takes the solution. The
/// solution moves
/// only when all of this holds: the tangents at it are within upstream's tangency angle
/// (five times the angle tolerance, as its `ignore_tangency` test below), it is farther
/// than `tol` along the curve from that end (within it, it is that end already) and at
/// least as far from the interval's other end, and both pieces are proved. The solution
/// then takes the end's parameter, the edge's parameter of the end's drop onto it, and
/// that drop's distance. A failed drop or evaluation, or a piece with no enclosure, leaves
/// it as it is.
///
/// # Errors
///
/// Those of the edge's lookup; [`SolidError::Unported`] and a cancellation from the
/// evaluations.
pub fn snap_tangent_touch_to_end<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &CurveClassification<O>,
    sol: &mut crate::geom::solution_array::Solution<O>,
    edge: O,
    tol: f64,
) -> Result<()> {
    let Some(edge_curve) = edge_curve(geometry, edge)? else {
        return Ok(());
    };
    let source = classification.curve_geometry(geometry)?;
    if source.dim() != 3 {
        return Ok(());
    }
    let ivl = classification.interval();
    let (eb, e) = edge_of(geometry, edge, "SmEdge::GetStartVertex")?;
    let (t0, s0) = (sol.start.param(0)?, sol.start.param(1)?);
    // tangent there, by upstream's measure of a tangency
    let (Some(a), Some(b)) = (
        crate::error::ignored(source.evaluate(k, t0, 1, true, true))?,
        crate::error::ignored(edge_curve.evaluate(k, s0, 1, true, true))?,
    ) else {
        return Ok(());
    };
    let (Some(&ta), Some(&tb)) = (a.get(1), b.get(1)) else {
        return Ok(());
    };
    let Ok(mut angle) = tb.angle_between(ta) else {
        return Ok(());
    };
    if angle > core::f64::consts::FRAC_PI_2 {
        angle = core::f64::consts::PI - angle;
    }
    // written so that a NaN angle refuses
    let tangent = angle < 5.0 * crate::geom::tol::ANG_TOL_RAD;
    if !tangent {
        return Ok(());
    }
    let step = crate::geom::tol::map_to_1d_on_curve(k, tol, t0, source)?;
    // the drop of the curve's point at `t` onto the edge: its distance and edge parameter
    let drop = |t: f64| -> Result<Option<(f64, f64)>> {
        let Some(p) = crate::error::ignored(source.evaluate_point(k, t))? else {
            return Ok(None);
        };
        Ok(
            crate::error::ignored(drop_onto_edge(k, geometry, (edge, edge_curve), p, tol))?
                .flatten(),
        )
    };
    // the piece between `from` and `to` (either order) proved within the band of the edge
    let within = |from: f64, to: f64| -> Result<Option<(f64, f64)>> {
        let (Some((_, s_from)), Some((d_to, s_to))) = (drop(from)?, drop(to)?) else {
            return Ok(None);
        };
        let (lo, hi, params) = if from < to {
            (from, to, [s_from, s_to])
        } else {
            (to, from, [s_to, s_from])
        };
        let piece = Extent1d::from_min_max(lo, hi);
        let proved = crate::error::ignored(piece_within_band(
            k, source, &piece, edge_curve, params, tol,
        ))?
        .unwrap_or(false);
        Ok(proved.then_some((d_to, s_to)))
    };
    for end in [ivl.max(), ivl.min()] {
        let reach = end - t0;
        let other = t0 - reach;
        // written so that a NaN refuses
        if !(reach.abs() > step && ivl.min() <= other && other <= ivl.max()) {
            continue;
        }
        let Some((d, s)) = within(t0, end)? else {
            continue;
        };
        // that end is inside the edge, clear of its vertices: at a vertex the curve's end
        // is the vertex's, by the vertex's own classification (written so that a NaN refuses)
        let Some(p_end) = crate::error::ignored(source.evaluate_point(k, end))? else {
            continue;
        };
        let mut clear = true;
        for v in [
            topo_edge::start_vertex(eb, e)?,
            topo_edge::end_vertex(eb, e)?,
        ]
        .into_iter()
        .flatten()
        {
            // (a tolerant vertex reaches as far as its own tolerance beyond `tol`)
            let reach = tol + topo_vertex::tolerance(eb, v)?;
            clear = clear && topo_vertex::point(eb, v)?.distance(p_end) > reach;
        }
        let on_edge = d < tol;
        if !(clear && on_edge) || within(t0, other)?.is_none() {
            continue;
        }
        // a touch, not a crossing at a small angle: a parabola's point `way` from its
        // touch is `angle * way / 2` off the tangent there, a crossing is on the edge
        let Some((d0, _)) = drop(t0)? else {
            continue;
        };
        let way = reach.abs() / step * tol;
        let off_edge = d0 > TOUCH_GAP_RATIO * angle * way;
        if !off_edge {
            continue;
        }
        // a touch, by upstream's measure of one: out of the band within a twentieth of
        // the classified interval (written so that a NaN refuses)
        let far = t0 - TOUCH_SIZE_RATIO * ivl.length() * reach.signum();
        if !(ivl.min() <= far && far <= ivl.max()) {
            continue;
        }
        let Some((d_far, _)) = drop(far)? else {
            continue;
        };
        let leaves = d_far > tol;
        if !leaves {
            continue;
        }
        *sol.start.param_mut(0)? = end;
        *sol.start.param_mut(1)? = s;
        sol.start.solution_value = d;
        break;
    }
    Ok(())
}

/// Not upstream (#15718): whether `curve` over `interval` runs along the line of
/// `edge_curve` over `edge_interval` within `tol`, both curves lines. The distance from a
/// point to the edge's line is the norm of an affine function of the point, hence convex
/// along the interval, so its two ends bound it, exactly up to the rounding counted here: a certificate, not a sample. `false` for a curve that is not
/// a line and for an edge of zero length.
///
/// # Errors
///
/// Those of the end evaluations.
pub fn straight_run_on_line(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    edge_curve: &Curve,
    edge_interval: &Extent1d,
    tol: f64,
) -> Result<bool> {
    let line = |c: &Curve| matches!(c.kind(), CurveKind::Line(_));
    if !line(curve) || !line(edge_curve) {
        return Ok(false);
    }
    let (e0, e1) = (
        edge_curve.evaluate_point(k, edge_interval.min())?,
        edge_curve.evaluate_point(k, edge_interval.max())?,
    );
    let along = e1 - e0;
    let length = along.length();
    let mut within = length > 0.0;
    for t in [interval.min(), interval.max()] {
        let p = curve.evaluate_point(k, t)?;
        // |(p - e0) x along| / |along|: the differences carry an absolute error of a few
        // units in the last place of the coordinates, which the direction `along / |along|`
        // amplifies by |p - e0| / |along|; the cross product, its length and the division
        // add a few relative roundings
        let w = p - e0;
        let rounding =
            gamma(16) * (p.length() + e0.length() + e1.length()) * (1.0 + w.length() / length);
        within &= w.cross(along).length() / length + rounding < tol;
    }
    Ok(within)
}
