// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::end_face_mitre` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::blend_corner::end_face_mitre::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    bad_input, bad_setup, edge_use_without_edge, edge_without_curve, face_without_surface,
    missing_defect, solver_input, unbuildable,
};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_corner::topology::{find_side_edgeuse, same_convexity_edges};
use crate::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletGeomId};
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::blend::fillet_solver::p1::FilletSolver;
use crate::curve::curve::Curve;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerShape, CornerStep, FilletSetUp, SolverFailure,
};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, Brep, EdgeuseId, FaceId, VertexId};
use std::collections::BTreeMap;

/// Q, where the crease of the corner's two rounds ends on its end face: placed once both
/// rounds are traced and P, A and B are placed, as the common point of the two rounds'
/// surfaces and the end face's nearest the vertex ([`common_point`]). The mitre and both end
/// ribs are then built between placed ends, from the one Q. Nothing where the corner is not
/// this mitre or Q is placed already; `Some(step)` where the corner is refused at `step`,
/// each decided from its own geometry, in this order:
///
/// - a rail end not found on its side edge's own span
///   ([`CornerStep::EndFaceMitreRailMissesSideEdge`]);
/// - a round's rail on its other face meeting the other round's surface, at their crossing
///   nearest the vertex, inside that face:
///   the crease crosses that rail there, short of the end face
///   ([`CornerStep::EndFaceMitreCreaseLeavesRound`]);
/// - no common point found ([`CornerStep::EndFaceMitreCreaseEndNotFound`]: not found is
///   not a decision about the rounds);
/// - a common point not inside the end face, not strictly inside both rounds' surfaces or
///   not on the vertex's side of P ([`CornerStep::EndFaceMitreCreaseEndOffEndFace`]).
///
/// `extended_surfaces` is the executive's map of extended face surfaces: the end ribs are
/// cut with the end face's entry there where it has one, so Q is solved on the same surface.
///
/// # Errors
///
/// A reviewed `Defect` for a corner whose vertices and edges are not the four and three its
/// topology makes; [`BlendFailure::CornerInputInvalid`] for a corner whose P is not placed,
/// a rail end unplaced otherwise than by its solve's miss or a mitre without its rounds;
/// [`SolverFailure::FilletGeomWithoutSurface`] and [`SolverFailure::FilletGeomWithoutRail`]
/// for a round not traced; those of the solves and the classifications.
pub fn place_crease_end(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    corner: &FilletCorner,
    extended_surfaces: &BTreeMap<FaceId, Surface>,
) -> Result<Option<CornerStep>> {
    let Some(EndFaceMitre { ring, wall_rails }) = corner.end_face_mitre else {
        return Ok(None);
    };
    // Nothing shortens this corner's lists: its adjustment is skipped, the degeneracy check
    // runs once, before Q is placed (an unplaced vertex is not degenerate), no edge of its
    // kinds is marked to be squeezed, and a rib that fails fails the corner
    // (`FilletCorner::calc_corner_edge_geom_with`).
    let (&[p, a, b, q], &[mitre, _, _]) = (corner.vertices.as_slice(), corner.edges.as_slice())
    else {
        return Err(SolidError::blend(
            OP_PLACE,
            BlendFailure::Defect {
                why: "the mitre that ends on its end face does not have its four vertices and \
                      three edges, though its topology makes them and no later step of this \
                      corner removes one",
            },
        ));
    };
    if pseudo.fillet_vertex(q)?.is_processed() {
        return Ok(None);
    }
    for (rail_end, side) in [a, b].into_iter().zip(ring.sides) {
        if !rail_end_on_side_edge(k, target, pseudo, rail_end, side, corner.approx_tol_3d)? {
            return Ok(Some(CornerStep::EndFaceMitreRailMissesSideEdge));
        }
    }
    if !pseudo.fillet_vertex(p)?.is_processed() {
        return Err(bad_input(
            OP_PLACE,
            CornerInput::VertexNotProcessed,
            Some(EntityRef::Vertex(p)),
        ));
    }
    let vertex = corner
        .vertex
        .ok_or_else(|| bad_setup(OP_PLACE, FilletSetUp::CornerVertex, None))?;
    let near = target.vertex(vertex)?.point;
    let tol = corner.approx_tol_3d;
    let geoms = mitre_geoms(pseudo, mitre)?;
    let found = {
        let round = |g: FilletGeomId| -> Result<&Surface> {
            pseudo.geom(g)?.fillet_surface(None)?.ok_or_else(|| {
                solver_input(
                    OP_PLACE,
                    SolverFailure::FilletGeomWithoutSurface { fillet_geom: g },
                    None,
                )
            })
        };
        let rail_on_wall = |g: FilletGeomId, side: usize| -> Result<&Curve> {
            let rail = pseudo.geom(g)?.rail(side).ok_or_else(|| {
                solver_input(
                    OP_PLACE,
                    SolverFailure::FilletGeomWithoutRail {
                        fillet_geom: g,
                        side,
                    },
                    None,
                )
            })?;
            pseudo.brep().edge(rail)?.curve.as_ref().ok_or_else(|| {
                bad_setup(
                    OP_PLACE,
                    FilletSetUp::RailCurve,
                    Some(EntityRef::Edge(rail)),
                )
            })
        };
        let [g0, g1] = geoms;
        let rounds = [round(g0)?, round(g1)?];
        // the crease is on both rounds: where one's rail on its other face meets the other
        // round inside that face, the crease crosses that rail there, before the end face
        for (((g, side), wall), other) in geoms
            .into_iter()
            .zip(wall_rails)
            .zip(ring.walls)
            .zip([rounds[1], rounds[0]])
        {
            let rail = rail_on_wall(g, side)?;
            if let Some((_, at)) = rail_crossing_nearest(k, rail, other, near, tol)? {
                if inside_face(k, target, wall, at)? {
                    return Ok(Some(CornerStep::EndFaceMitreCreaseLeavesRound));
                }
            }
        }
        let end = match extended_surfaces.get(&ring.end_face) {
            Some(extended) => extended,
            None => target
                .face(ring.end_face)?
                .surface
                .as_ref()
                .ok_or_else(|| face_without_surface(OP_PLACE, ring.end_face))?,
        };
        common_point(k, rounds[0], rounds[1], end, near, tol)?
    };
    let Some(CommonPoint {
        point,
        uvs,
        domains,
    }) = found
    else {
        return Ok(Some(CornerStep::EndFaceMitreCreaseEndNotFound));
    };
    let [uv0, uv1] = uvs;
    let [d0, d1] = domains;
    // on the vertex's side of the rails' crossing: the crease runs from P towards the vertex
    let at_p = pseudo.vertex_point(p)?;
    if !strictly_inside(&d0, uv0)
        || !strictly_inside(&d1, uv1)
        || (point - at_p).dot(near - at_p) <= 0.0
        || !inside_face(k, target, ring.end_face, point)?
    {
        return Ok(Some(CornerStep::EndFaceMitreCreaseEndOffEndFace));
    }
    pseudo.set_vertex_point(q, point)?;
    pseudo
        .fillet_vertex_mut(q)?
        .set_status(FilStatus::Processed);
    Ok(None)
}
