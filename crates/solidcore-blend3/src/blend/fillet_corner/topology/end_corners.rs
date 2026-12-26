// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::end_corners` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::end_corners::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    find_side_edgeuse, missing_defect, need, new_corner_vertex, radial, shape_not_built,
    NO_SOLVER_OF_BLENDED_EU, NO_SOLVER_SURFACE,
};
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::p3::{FilletCorner, FilletCornerKind};
use crate::blend::fillet_executive::session::SolverObject;
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletSolverId,
    FilletVertexType,
};
use crate::blend::fillet_solver::p1::{seam_periods, FilletSolver};
use crate::error::blend::{BlendFailure, CornerShape};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{Solution, SolutionType};
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p2::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::normalized_evaluate_read_only;
use crate::topology::{vertex, Brep, EdgeuseId, ObjectHandle, VertexId};

/// Select the solution on the same side of a periodic seam as the face's trim.
/// A self-intersection, a range, a missing trim or an ambiguous branch is insufficient.
pub fn periodic_corner_drop(
    k: &Kernel,
    base: &Surface,
    target: &Brep,
    edgeuse: EdgeuseId,
    vertex: VertexId,
    solutions: &[Solution<ObjectHandle>],
) -> Result<Option<Point2>> {
    if !(2..=4).contains(&solutions.len()) || eu1::uv_trim_curve(target, edgeuse)?.0.is_none() {
        return Ok(None);
    }
    let Some(vu) = eu1::vertexuse(target, edgeuse)? else {
        return Ok(None);
    };
    let Some(next) = eu1::ccw_edgeuse(target, edgeuse)? else {
        return Ok(None);
    };
    let Some(end_vu) = eu1::vertexuse(target, next)? else {
        return Ok(None);
    };
    let parameter = match (
        target.vertexuse(vu)?.vertex == Some(vertex),
        target.vertexuse(end_vu)?.vertex == Some(vertex),
    ) {
        (true, false) => 0.0,
        (false, true) => 1.0,
        _ => return Ok(None),
    };
    let end = normalized_evaluate_read_only(k, target, edgeuse, parameter, true, false)?.point;
    let anchor = Point2::new(end.x, end.y);
    let corner = target.vertex(vertex)?.point;
    let tol = vertex::tolerance(target, vertex)?;
    let domain = base.natural_uv_domain_with_nurb(k)?;
    if !domain.contains_point(anchor, 0.0)
        || !base.evaluate_point(k, anchor)?.closer_than(tol, corner)
    {
        return Ok(None);
    }
    let uv_tol = map_to_2d(k, tol, anchor, base)?;
    let periods = seam_periods(k, base)?;
    let mut branch = None;
    for hit in solutions {
        if hit.solution_type != SolutionType::SingleValue {
            return Ok(None);
        }
        let uv = Point2::new(hit.start.param(0)?, hit.start.param(1)?);
        if !domain.contains_point(uv, 0.0) || !base.evaluate_point(k, uv)?.closer_than(tol, corner)
        {
            return Ok(None);
        }
        if (uv.x - anchor.x).abs() <= uv_tol && (uv.y - anchor.y).abs() <= uv_tol {
            if branch.replace(uv).is_some() {
                return Ok(None);
            }
            continue;
        }
        for (delta, interval) in [(uv.x - anchor.x, periods[0]), (uv.y - anchor.y, periods[1])] {
            if delta.abs() <= uv_tol {
                continue;
            }
            if !interval.is_some_and(|p| (delta.abs() - p.length()).abs() <= uv_tol) {
                return Ok(None);
            }
        }
    }
    Ok(branch)
}

pub fn lookup(corner: FilletCornerId, this: &FilletCorner) -> CornerLookup<'_> {
    CornerLookup {
        this: Some((Some(corner), this)),
        ..Default::default()
    }
}

/// `SrfIndex` of a rail index (`0` or `1`).
pub fn srf(i: usize) -> Result<SrfIndex> {
    match i {
        0 => Ok(SrfIndex::First),
        1 => Ok(SrfIndex::Second),
        _ => Err(invalid("rail index past 1")),
    }
}

impl FilletCorner {
    pub fn filleted_eu(&self, index: usize) -> Result<EdgeuseId> {
        need(
            self.solver_eus
                .as_deref()
                .and_then(|eus| eus.get(index))
                .copied(),
            "corner without filleted edge use",
        )
    }
}
