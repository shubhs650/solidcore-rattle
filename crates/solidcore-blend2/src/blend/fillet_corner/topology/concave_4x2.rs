// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::concave_4x2` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    edge_of, find_side_edgeuse, missing_defect, need, new_corner_vertex, radial, shape_not_built,
    vertex_of, OP_NX2,
};
use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, face_by_two_edgeuses,
};
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::error::blend::CornerShape;
use crate::error::{EntityRef, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeuseId, VertexId};

/// The `SmStatus` upstream's `SER` returns, as the `double` result.
fn status_angle(e: &SolidError) -> f64 {
    let code = match e {
        e if e.upstream_status().is_some() => e.upstream_status().unwrap_or(SM_ERR),
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => SM_ERR_INVALID_INPUT,
        _ => SM_ERR,
    };
    f64::from(code)
}

/// The tangent of `eu`'s edge at the corner end, pointing away from the corner (the
/// `bAtEdgeStart` test and negation of `sm_FindAngleBetweenEdgeuses`).
fn outward_tangent(
    k: &Kernel,
    target: &Brep,
    corner_vertex: VertexId,
    eu: EdgeuseId,
) -> Result<std::result::Result<crate::math::Vec3, f64>> {
    let vert = vertex_of(target, eu)?;
    let orient = eu1::orientation(target, eu)?;
    let at_start = !((Some(corner_vertex) == vert && orient == OrientType::Opposite)
        || (Some(corner_vertex) != vert && orient == OrientType::Same));
    let e = edge_of(target, eu)?;
    match edge::end_tangent(k, target, e, at_start) {
        Ok(t) => Ok(Ok(if at_start { t } else { -t })),
        Err(err) if err.is_unported_or_cancelled() => Err(err),
        Err(err) => Ok(Err(status_angle(&err))),
    }
}

/// `sm_FindAngleBetweenEdgeuses`: the angle between the two edges' tangents pointing
/// away from `corner_vertex`.
pub fn find_angle_between_edgeuses(
    k: &Kernel,
    target: &Brep,
    corner_vertex: VertexId,
    eu1: EdgeuseId,
    eu2: EdgeuseId,
) -> Result<f64> {
    let tangent1 = match outward_tangent(k, target, corner_vertex, eu1)? {
        Ok(t) => t,
        Err(status) => return Ok(status),
    };
    let tangent2 = match outward_tangent(k, target, corner_vertex, eu2)? {
        Ok(t) => t,
        Err(status) => return Ok(status),
    };
    // SE: only reported; AngleBetween reports 0 for a zero vector.
    Ok(tangent1.angle_between(tangent2).unwrap_or(0.0))
}
