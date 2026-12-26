// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::blend_corner::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) use crate::blend::blend_corner::event::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::blend_corner::patch::OP_EXACT;
pub(crate) use crate::blend::blend_corner::patch::{
    bernstein_product_21, foot_on_surface, foot_step, missing_defect, rational_span,
};
use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, test_g1_continuity,
};
use crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex;
use crate::blend::fillet_exact::BlendQuadric;
use crate::blend::fillet_exact::BlendSpine;
use crate::blend::fillet_exact::QuadricKind;
use crate::blend::fillet_geom::p1::{
    FilletBrep, FilletEdgeType, FilletGeomId, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::global_solver::SolverOperation;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::p1::BSplineCurveForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::p4::NoObject;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub mod ball;
pub mod chamfer;
pub mod end;
pub mod end_face_mitre;
pub(crate) use solidcore_kernel::blend::blend_corner::event;
pub mod mixed;
pub(crate) use solidcore_kernel::blend::blend_corner::on_face;
pub(crate) use solidcore_kernel::blend::blend_corner::patch;
pub(crate) use solidcore_kernel::blend::blend_corner::proved_trim;
pub mod section_mitre;
pub mod setback;
pub mod support_ball;
pub mod swept;
pub mod tight_corner;
pub(crate) use solidcore_kernel::blend::blend_corner::tight_spec;

/// `SmBlendCorner::Classify` without the Swept turn's checks
/// (`SmFilletExecutive::GetSweptTurns()` FALSE): the event at a filleted vertex with two
/// blended edge uses of one convexity among three or four (`all_eus`, the corner's ring).
/// A Join where their edges continue each other (G1 within `tangency_tol_deg`), or meet at
/// 5 degrees or less at a face corner of the other convexity, and every other edge of the
/// ring is a tangent edge (`IsTangentEdge`) within `tangency_tol_deg`, its faces at the vertex
/// within `join_tol_deg`; else a Turn, Mitred. Not
/// two solver edge uses among three or four: no event ([`BlendCornerEvent::None`]).
///
/// Not the fork's: a Join is one section both blends reach. Where an edge stands
/// between their faces on a side, that section ends where the rails cross it, and the two
/// balls there are one only where the faces meet tangentially: their centres stand a radius
/// off each face, so they lie the radius times the faces' angle apart. A sharp side edge
/// whose faces are tangent only at the vertex (a ruled loft's side edge at its circular rim)
/// is the Turn of `docs/generic-blend.md` §3.2: the blends meet on their crossing, a crease
/// running on from the side edge.
///
/// Not the fork's either: at the vertex the side edges' faces are tangent within
/// `join_tol_deg`, the angle below which the two blends' sections at the joint vertex stand
/// within the B-rep's intersection tolerance ([`join_within_xsect_tolerance_deg`]), not only
/// within the solvers' tangency tolerance (10 degrees by default) the fork reads. A sketch's
/// line running into an arc a degree off tangent leaves an upright edge whose faces meet at
/// that degree: the two balls stand the radius times it apart, one section there leaves a gap
/// the trim leaks through, and their mitre closes it.
///
/// # Errors
///
/// [`BlendFailure::NoVertexGiven`] without a vertex (`NER`),
/// [`BlendFailure::EdgeUseWithoutEdge`] for a ring edge use without an edge (status
/// `SM_ERR_NULL_POINTER`); those of the continuity, concavity and tangency tests.
pub fn classify(
    k: &Kernel,
    b: &mut Brep,
    vertex: Option<VertexId>,
    solver_eus: &[EdgeuseId],
    all_eus: &[EdgeuseId],
    tangency_tol_deg: f64,
    join_tol_deg: f64,
) -> Result<BlendCorner> {
    let mut out = BlendCorner::default();
    let vertex =
        vertex.ok_or_else(|| SolidError::blend(OP_CLASSIFY, BlendFailure::NoVertexGiven))?;
    let (&[eu1_, eu2_], 3 | 4) = (solver_eus, all_eus.len()) else {
        return Ok(out);
    };
    // a Join: the blends continue each other, or, at a face corner of the other
    // convexity, meet at 5 degrees or less (they blend there: no mitre so thin)
    let e1 = eu1::edge(b, eu1_)?;
    let e2 = eu1::edge(b, eu2_)?;
    let (g1, angle) = test_g1_continuity(k, b, Some(vertex), e1, e2, tangency_tol_deg)?;
    let angle_deg = angle.unwrap_or(90.0);
    let continuing = g1
        || (angle_deg <= 5.0
            && check_face_complimentary_corner_concavity(k, b, vertex, eu1_, eu2_, None)?);
    // with a sharp edge between their faces the blends' balls where their rails cross it are
    // two, so they turn there
    out.event = if continuing
        && side_edges_tangent(
            k,
            b,
            vertex,
            solver_eus,
            all_eus,
            tangency_tol_deg,
            join_tol_deg,
        )? {
        BlendCornerEvent::Join
    } else {
        BlendCornerEvent::Turn
    };
    Ok(out)
}
