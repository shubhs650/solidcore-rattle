// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::end_face_mitre` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::blend_corner::end_face_mitre::*;
pub(crate) use ::solidcore_blend3::blend::blend_corner::end_face_mitre::*;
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
use crate::blend::fillet_geom::p2::rails_cross_beside_vertex;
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

/// Whether the corner of `ring` at `vertex` is the mitre that ends on its end face, decided
/// from the body and the rounds' rails before anything is built: `None` where it is, else
/// the step it is refused at.
///
/// - The rounds' rails on T do not cross beside the vertex, ahead of it along both
///   ([`rails_cross_beside_vertex`], which judges them to second order at the vertex):
///   there is no P. Where the blended edges' tangents are parallel at the vertex within
///   `tangency_tol_deg`, the refusal says which way: edges that run on into each other
///   ([`CornerStep::EndFaceMitreRailsRunOn`]: their rounds would meet in a step on F,
///   which is not built) or that leave the vertex along one tangent
///   ([`CornerStep::EndFaceMitreEdgesTurnBack`]: T closes to a cusp there); rails of
///   exactly tangent edges run side by side at every size. Else it says only what was decided
///   ([`CornerStep::EndFaceMitreRailsDoNotCrossAhead`]): the rails may cross past the vertex
///   along one edge (one round too wide for the other) or behind it along both (T turning
///   back at the vertex, at every size), and the two are not told apart.
/// - A side edge of the other convexity than the rounds
///   ([`CornerStep::EndFaceMitreSideEdgeOtherConvexity`]; a smooth side edge is not told
///   from one, the test being of the sign alone): the crease and the ribs lie on the
///   rounds' side of F only where the four edges are of one convexity.
///
/// `solvers` are the rounds' loaded solvers, in the order of the ring's blended edge uses.
///
/// # Errors
///
/// Those of the convexity and continuity tests, the solvers' rail lookups and the rails'
/// crossing.
pub fn classify(
    k: &Kernel,
    target: &mut Brep,
    vertex: VertexId,
    ring: &EndFaceRing,
    solvers: [&FilletSolver; 2],
    tangency_tol_deg: f64,
) -> Result<Option<CornerStep>> {
    let [s0, s1] = solvers;
    let on_common = [
        (
            s0,
            s0.find_index_of_rail_on_face(target, Some(ring.common))?,
        ),
        (
            s1,
            s1.find_index_of_rail_on_face(target, Some(ring.common))?,
        ),
    ];
    if rails_cross_beside_vertex(k, target, ring.common, on_common, vertex)? {
        for (&blended, &side) in ring.blended.iter().zip(&ring.ring_sides) {
            if !same_convexity_edges(k, target, blended, side, vertex)? {
                return Ok(Some(CornerStep::EndFaceMitreSideEdgeOtherConvexity));
            }
        }
        return Ok(None);
    }
    let [b0, b1] = ring.blended;
    let (continuing, _) = test_g1_continuity(
        k,
        target,
        Some(vertex),
        eu1::edge(target, b0)?,
        eu1::edge(target, b1)?,
        tangency_tol_deg,
    )?;
    Ok(Some(if !continuing {
        CornerStep::EndFaceMitreRailsDoNotCrossAhead
    } else if leaving(k, target, b0, vertex)?.dot(leaving(k, target, b1, vertex)?) < 0.0 {
        CornerStep::EndFaceMitreRailsRunOn
    } else {
        CornerStep::EndFaceMitreEdgesTurnBack
    }))
}
