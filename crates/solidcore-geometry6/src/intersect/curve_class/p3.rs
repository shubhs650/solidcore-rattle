// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p3::*;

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

// ---- topology members, through the adapter's B-rep ------------------------------------

/// `SmEdge::GetVertex` and `SmEdge::GetOtherVertex(GetVertex())`: the edge's two vertices
/// (a `NULL` vertex is dereferenced by the caller).
pub fn edge_vertices<O: ClassObject + 'static>(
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
pub fn edge_interval<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    edge: O,
) -> Result<Extent1d> {
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetInterval")?;
    topo_edge::interval(b, e)
}

/// `SmEdge::GetCurve`.
pub fn edge_curve<O: ClassObject + 'static, G: ClassGeometry<O>>(
    geometry: &G,
    edge: O,
) -> Result<Option<&Curve>> {
    let (b, e) = edge_of(geometry, edge, "SmEdge::GetCurve")?;
    topo_edge::curve(b, e)
}

/// `SmVertex::GetPoint`.
pub fn vertex_point<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    vertex: O,
) -> Result<Point3> {
    let (b, v) = vertex_of(geometry, vertex, "SmVertex::GetPoint")?;
    topo_vertex::point(b, v)
}

/// (not upstream) `input`, with the gap of the boundary `kept` when `tie` is set. Two
/// vertices whose gaps are both zero to the scaled zero then compare as equal in
/// `Combine`: the boundary keeps its vertex (`This`), and `Combine` still copies the
/// input's surf/surf/surf point (and moves the vertex there) as upstream does on a tie.
pub fn tied_to<O: ClassObject + 'static>(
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
pub fn holds_vertex<O: ClassObject + 'static>(pc: &PointClassification<O>, object: Option<O>) -> bool {
    pc.point_class() == PointClassType::Vertex && object.is_some() && pc.object() == object
}

/// Slot `index` of the interval array, as `InsertPointClass` reaches it through the
/// reference `rPtClass_Interval = (*this)[lIndex]` it took before an `EditIntervalMin` /
/// `EditIntervalMax` that may collapse an interval: after a collapse the slot holds the
/// interval that moved down into it, or lies past the end (`None`: the write lands in a
/// spare slot of the array that `SetSize` resets before it is used again). This copies an
/// upstream defect on purpose, for parity (UB-256,
/// `UB-256`): the
/// write can land on the interval that moved into the slot.
pub fn slot_mut<O: ClassObject + 'static>(
    cc: &mut CurveClassification<O>,
    index: usize,
) -> Option<&mut CurveInterval<O>> {
    if index < cc.size() {
        cc.at_mut(index).ok()
    } else {
        None
    }
}

/// `SmCurveClassification::ConnectIntervals(index, end, allowRemovalOfEnds)`.
pub fn connect_intervals<O: ClassObject + 'static>(
    cc: &mut CurveClassification<O>,
    index: usize,
    end: IntervalPosition,
    allow_removal_of_ends: bool,
) -> Result<()> {
    cc.connect_intervals(index, end, allow_removal_of_ends)
}

/// The classification curve (`m_cpCurve`), an error for none (upstream dereferences it).
pub fn cc_curve<'g, O: ClassObject + 'static, G: ClassGeometry<O>>(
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
pub fn cc_surface1<'g, O: ClassObject + 'static, G: ClassGeometry<O>>(
    cc: &CurveClassification<O>,
    geometry: &'g G,
    op: &'static str,
) -> Result<Option<&'g Surface>> {
    match cc.surface1() {
        None => Ok(None),
        Some(s) => geometry.surface(s).map(Some).ok_or_else(|| unresolved(op)),
    }
}

pub fn interval_end_position(ivl: &CurveInterval<impl ClassObject>, end: IntervalPosition) -> f64 {
    if end == IntervalPosition::Start {
        ivl.interval.min()
    } else {
        ivl.interval.max()
    }
}

/// Deferred boundary update produced by [`plan_boundary_split`] and applied only after the
/// midpoint conflict check accepts the split insertion.
#[derive(Clone, Copy)]
pub struct PendingBoundaryEdit<O: ClassObject + 'static> {
    pub position: IntervalPosition,
    pub boundary_param: f64,
    pub replace_boundary: Option<PointClassification<O>>,
}

/// Orders the existing boundary `(found_pc, found_param)` and incoming `(new_pc, new_param)`
/// in monotone parameter order without mutating the classification yet, returning the deferred
/// boundary update and the inner `(split_pc, split_param)` to insert.
pub fn plan_boundary_split<O: ClassObject + 'static>(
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

impl<O: ClassObject + 'static> CurveClassification<O> {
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

impl<O: ClassObject + 'static> CurveClassification<O> {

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

/// The line of degree 1 from `a` at `t0` to `b` at `t1` (`t0 < t1`), as a B-spline of
/// dimension `dim` whose control points are `a` and `b` exactly; `None` when it cannot be
/// built.
pub fn chord_line(a: Point3, b: Point3, t0: f64, t1: f64, dim: u64) -> Option<Curve> {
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
