// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_corner::topology::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod ball;
pub mod closed_turn;
pub mod concave_4x2;
pub mod end_corners;
pub mod end_smooth;
pub mod mixed;
pub mod swept_turn;

use crate::math::det;

use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, face_by_two_edgeuses, test_g1_continuity,
};
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_executive::session::FilletObject;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletVertex;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::error::blend::{BlendFailure, CornerInput, CornerShape, FilletSetUp};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu1, p2 as eu2, p3 as eu3};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId};
use std::collections::BTreeMap;

pub mod nx1_end;

/// Whether the face across a tangent seam and the face of the other side edge are one wall
/// held as two faces at `vertex` (a cylinder cut at the level of the face it stands on, or
/// built as two cylinders that agree within the corner's tolerance), so that the seam closes
/// the corner as it does where one face reaches from it to the other side edge.
///
/// `all` are the vertex's outward edge uses in order and `index` the blended one's place;
/// `across` is the seam's edge use on the face across it from the blend and `other_side` the
/// other side edge's. It holds where:
/// - exactly one edge lies between the seam and the other side edge round the vertex (the
///   vertex has four edges), and its two faces are the face across the seam and a face of the
///   other side edge;
/// - those two faces meet tangentially at the vertex along it
///   ([`check_tangential_edgeuse_at_vertex`]): an edge that is no edge of the corner, as the
///   side edges of that kind are passed below (WR-457);
/// - the surface of the face across the seam, continued as itself, holds the whole of the
///   other side edge within `tol_3d` ([`nx1_end::continued_face_holds_edge`]). The end rib
///   and the cap are built on that surface from the seam to the other side edge, so they end
///   on that edge within the tolerance whatever the surface of the face beyond it is.
///
/// # Errors
/// Those of the topology lookups; `Unported` and a cancellation from the checks (any other
/// failure of the continuation or the coincidence check answers `false`).
#[allow(clippy::too_many_arguments)] // the corner's edge uses and its two tolerances
pub fn wall_in_two_faces(
    k: &Kernel,
    target: &mut Brep,
    all: &[EdgeuseId],
    index: usize,
    across: EdgeuseId,
    other_side: EdgeuseId,
    vertex: VertexId,
    tangency_tol_deg: f64,
    tol_3d: f64,
) -> Result<bool> {
    let total = all.len();
    if total != 4 {
        return Ok(false);
    }
    // the one edge use that is neither the blended edge's nor a side edge's
    let Some(&between) = all.get((index + 2) % 4) else {
        return Ok(false);
    };
    let wall = eu1::face(target, across)?;
    let beyond = [
        eu1::face(target, other_side)?,
        eu1::face(target, radial(target, other_side)?)?,
    ];
    let joined = [
        eu1::face(target, between)?,
        eu1::face(target, radial(target, between)?)?,
    ];
    let joins = wall.is_some()
        && joined.contains(&wall)
        && joined
            .iter()
            .any(|f| f.is_some() && *f != wall && beyond.contains(f));
    if !joins || !check_tangential_edgeuse_at_vertex(k, target, between, vertex, tangency_tol_deg)?
    {
        return Ok(false);
    }
    // a check that cannot be made proves no wall in common: the corner stays as it was
    or_false(nx1_end::continued_face_holds_edge(
        k, target, across, other_side, tol_3d,
    ))
}

pub fn new_corner_vertex(
    k: &Kernel,
    pseudo: &mut FilletBrep,
    corner: FilletCornerId,
) -> Result<VertexId> {
    let vertex = pseudo.brep_mut().add_unlinked_vertex_record(Vertex {
        point: Point3::ZERO,
        tolerance: 0.0,
        ..Vertex::default()
    })?;
    pseudo.insert_fillet_vertex(vertex, FilletVertex::new(k, Some(corner)));
    Ok(vertex)
}
