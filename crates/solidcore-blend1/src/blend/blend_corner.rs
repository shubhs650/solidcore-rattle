// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) use crate::blend::blend_corner::event::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::blend_corner::patch::OP_EXACT;
pub(crate) use crate::blend::blend_corner::patch::{
    bernstein_product_21, foot_on_surface, foot_step, missing_defect, rational_span,
};
use crate::blend::fillet_corner::p1::test_g1_continuity;
use crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex;
use crate::blend::fillet_exact::BlendQuadric;
use crate::blend::fillet_exact::BlendSpine;
use crate::blend::fillet_exact::QuadricKind;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertexType;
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
pub mod end;
pub use solidcore_kernel::blend::blend_corner::event;
pub mod join_gap;
pub mod mixed;
pub use solidcore_kernel::blend::blend_corner::on_face;
pub use solidcore_kernel::blend::blend_corner::patch;
pub mod piece;
pub use solidcore_kernel::blend::blend_corner::proved_trim;
pub mod rollover;
pub mod separate_ends;
pub mod tight_corner;
pub use solidcore_kernel::blend::blend_corner::tight_spec;

pub const OP_CLASSIFY: &str = "blend::blend_corner::classify";
// The typed failures of the blend corner and its Swept turn and End (`swept`, `end`), each
// with the status of the `NER` or `SE` it replaces.

/// The [`Failure`] of `failure` at `entity` where there is one.
#[track_caller]
pub fn located(op: &'static str, failure: BlendFailure, entity: Option<EntityRef>) -> Failure {
    let failure = Failure::new(op, failure);
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
}

/// Invalid input to `op`: the caller's corner, fillet B-rep or body is not what the corner's
/// construction reads (`input`), about `entity` where the check reads one, with the
/// default status of `input` ([`CornerInput::upstream_status`]). The entry points are
/// public and take a caller's corner.
#[track_caller]
pub fn bad_input(op: &'static str, input: CornerInput, entity: Option<EntityRef>) -> SolidError {
    located(
        op,
        BlendFailure::CornerInputInvalid { input, entity },
        entity,
    )
    .into_error()
}

/// [`bad_input`] with status `status`, where the site reports `input` otherwise than its
/// default.
#[track_caller]
pub fn bad_input_with(
    op: &'static str,
    input: CornerInput,
    entity: Option<EntityRef>,
    status: i32,
) -> SolidError {
    located(
        op,
        BlendFailure::CornerInputInvalid { input, entity },
        entity,
    )
    .with_status(status)
    .into_error()
}

/// Invalid input to `op`: a link of the caller's fillet structures that the corner reads is
/// not there (`part`), about `entity` where the check reads one; status
/// `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn bad_setup(op: &'static str, part: FilletSetUp, entity: Option<EntityRef>) -> SolidError {
    located(op, BlendFailure::FilletSetUpInvalid(part), entity).into_error()
}

/// Invalid input to `op`: the caller's fillet solver set-up lacks what the corner reads
/// (`cause`, [`BlendFailure::Solver`]), about `entity` where the check reads one; status
/// the cause's, `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn solver_input(op: &'static str, cause: SolverFailure, entity: Option<EntityRef>) -> SolidError {
    located(op, BlendFailure::Solver(cause), entity).into_error()
}

/// A face of the caller's body that the corner reads, `face`, has no surface: the caller's
/// input, [`BlendFailure::FaceHasNoSurface`] at the face, status `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn face_without_surface(op: &'static str, face: FaceId) -> SolidError {
    Failure::new(op, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error()
}

/// An edge use of the caller's body or fillet B-rep, `edgeuse`, has no edge: the caller's
/// input, [`BlendFailure::EdgeUseWithoutEdge`] at the edge use, status
/// `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn edge_use_without_edge(op: &'static str, edgeuse: EdgeuseId) -> SolidError {
    SolidError::blend_at(
        op,
        BlendFailure::EdgeUseWithoutEdge,
        EntityRef::Edgeuse(edgeuse),
    )
}

/// An edge of the caller's body, `edge`, has no curve: the caller's input,
/// [`BlendFailure::EdgeWithoutCurve`] at the edge, status `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn edge_without_curve(op: &'static str, edge: EdgeId) -> SolidError {
    SolidError::blend_at(op, BlendFailure::EdgeWithoutCurve, EntityRef::Edge(edge))
}

/// An edge use of the caller's body, `edgeuse`, has no face: the caller's input,
/// [`SolverFailure::EdgeUseWithoutFace`] at the edge use, status `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn edge_use_without_face(op: &'static str, edgeuse: EdgeuseId) -> SolidError {
    solver_input(
        op,
        SolverFailure::EdgeUseWithoutFace,
        Some(EntityRef::Edgeuse(edgeuse)),
    )
}

/// The corner has no construction at `step` (status `SM_ERR`).
#[track_caller]
pub fn unbuildable(op: &'static str, step: CornerStep) -> SolidError {
    SolidError::blend(op, BlendFailure::CornerUnbuildable(step))
}

/// [`unbuildable`] with status `status`, where the site reports `step` otherwise.
#[track_caller]
pub fn unbuildable_with(op: &'static str, step: CornerStep, status: i32) -> SolidError {
    Failure::new(op, BlendFailure::CornerUnbuildable(step))
        .with_status(status)
        .into_error()
}

/// How a fillet session's blend corners make their Turns ([`BlendTurn`] is one corner's).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TurnChoice {
    /// Every Turn is Mitred (the default).
    #[default]
    Mitre,
    /// Every Turn is Swept (the fork's `SetSweptTurns`); a Turn the Swept construction does
    /// not build ([`swept::classify_swept`]) is refused with its reason.
    Swept,
    /// Each Turn is Swept where [`swept::classify_swept`] builds it (the rolling ball kept on
    /// the side edge: an exact torus) and Mitred where it does not. Decided once per corner,
    /// by that classification, before anything is built: a Turn it builds is never refused
    /// where a Mitre would have been made.
    Auto,
}

/// The two ways the blend corner closes chamfers meeting at a vertex
/// ([`chamfer`]), as [`BlendTurn`] is a Turn's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BlendChamferCorner {
    /// Each chamfer plane runs on until it meets the others: three meet at one point,
    /// pairwise along lines to it, and there is no corner face (the default).
    #[default]
    Mitre,
    /// One plane through the rails' crossings cuts the corner off: one new planar face.
    Facet,
}

/// The angle (degrees) below which two blends of sizes up to `size` may share one section (a
/// Join) in a B-rep of intersection tolerance `xsect_tol` (#16627).
///
/// The gap (#16627). Look along the side edge at the joint vertex `v`: its two faces are two
/// lines through `v` meeting at `pi - a`, `a` the angle between their normals (the angle
/// `check_tangential_edgeuse_at_vertex` compares). Each blend's section centre (a round's ball
/// centre, the corner of a chamfer's two offset planes) stands off its side face by that
/// blend's offset `o` there, so it lies on that face's offset line, at the foot `C_i = v + o
/// n_i` of the vertex's normal. The shared section's centre lies on both offset lines: at
/// their crossing `P`, which stands `o tan(a / 2)` from each foot (the offset lines meet at
/// `pi - a`, and `P`, `C_i` and `v` make a right triangle with its angle `a / 2` at `v`). So
/// the shared section stands at most `|C_1 P| + |P C_2| = 2 o tan(a / 2)` off the blends.
/// MEASURED to match: forced to the Join on rounds and on equal and unequal chamfers at
/// wedges of 60, 90 and 120 degrees, the check's vertex offset was `o a` to eight digits, which
/// `2 o tan(a / 2)` equals to `a^2 / 12` relative (1e-10 here). The offset is a round's radius
/// on any wedge, and a chamfer's `(d' - d cos w) / sin w` off the face with setback `d` (`d'`
/// on the other, wedge angle `w`), not its setback: on a 120 degree wedge setbacks 1 stand
/// `sqrt 3` off, and a bound on the setbacks (or on a round's reach `r cot(w / 2)`, 1 / sqrt 3
/// there) understates the gap. `size` is the largest offset of either surface of either blend.
/// The check holds every vertex strictly within the B-rep's intersection tolerance of each of
/// its faces (`SmVertex::IsWithinXSectTol3dOfFaces`, `gap < XSectTol3d`, twice the B-rep's
/// zone tolerance). So a Join needs `2 size tan(a / 2) < xsect_tol`: `a < 2 atan(xsect_tol /
/// (2 size))`.
///
/// The budget is shrunk for the rounding of the angle `check_tangential_edgeuse_at_vertex`
/// compares: `8 eps` absolute plus `8 eps` relative in the angle between the two normals, and
/// six more roundings in this budget, its quotient by `2 size`, the arctangent and the
/// conversion to degrees and back (`16 eps` relative and `8 eps * size` absolute in all). That
/// margin takes the normals as unit vectors correct to rounding; the error of a face normal
/// evaluated on a curved surface is not bounded here.
///
/// Never above the solvers' tangency tolerance; that tolerance where `size` is not a positive
/// length (no offset for the sections to stand apart by). 0 (no Join at any angle the strict
/// test can pass) where the budget is not a positive length, and for a non-finite size or a
/// tolerance that is not a positive finite length.
#[must_use]
pub fn join_within_xsect_tolerance_deg(size: f64, xsect_tol: f64, tangency_tol_deg: f64) -> f64 {
    if !(size.is_finite() && xsect_tol.is_finite() && xsect_tol > 0.0) {
        return 0.0;
    }
    if size <= EFF_ZERO {
        return tangency_tol_deg;
    }
    let eps = f64::EPSILON;
    let budget = xsect_tol * (1.0 - 16.0 * eps) - 8.0 * eps * size;
    if budget > 0.0 {
        crate::math::rad_to_deg(2.0 * det::atan(budget / (2.0 * size))).min(tangency_tol_deg)
    } else {
        0.0
    }
}

/// The angle (degrees) at which two blends of sizes up to `size` meeting at a vertex are one
/// section within `tol`: their balls' centres stand `size` off the faces, so faces meeting
/// along a side edge at an angle `a` put them `size * a` apart. Capped at `tangency_tol_deg`, the solvers'
/// tangency tolerance; that tolerance where `size` is not a positive length.
#[must_use]
pub fn join_tolerance_deg(size: f64, tol: f64, tangency_tol_deg: f64) -> f64 {
    if size > EFF_ZERO && tol > 0.0 {
        crate::math::rad_to_deg(tol / size).min(tangency_tol_deg)
    } else {
        tangency_tol_deg
    }
}

/// Whether every edge of the corner's ring (`all_eus`) other than the blended ones
/// (`solver_eus`) has faces tangent along it within `tol_deg` (`IsTangentEdge`), and, where it
/// is open, at `vertex` within `join_tol_deg`: there the two balls stand off its two faces.
///
/// # Errors
///
/// [`BlendFailure::EdgeUseWithoutEdge`] for a ring edge use without an edge (status
/// `SM_ERR_NULL_POINTER`); those of the tangency tests.
pub fn side_edges_tangent(
    k: &Kernel,
    b: &mut Brep,
    vertex: VertexId,
    solver_eus: &[EdgeuseId],
    all_eus: &[EdgeuseId],
    tol_deg: f64,
    join_tol_deg: f64,
) -> Result<bool> {
    let mut blended = Vec::new();
    for &eu in solver_eus {
        blended.push(eu1::edge(b, eu)?);
    }
    for &eu in all_eus {
        let e = eu1::edge(b, eu)?;
        if blended.contains(&e) {
            continue;
        }
        let e = e.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu))?;
        if !edge::is_tangent_edge(k, b, e, tol_deg, false)? {
            return Ok(false);
        }
        if !edge::is_closed(b, e)?
            && !check_tangential_edgeuse_at_vertex(k, b, eu, vertex, join_tol_deg)?
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The foot of `p` on the plane `plane` (its `point` and unit normal `dir`).
pub fn foot(p: Point3, plane: &BlendQuadric) -> Point3 {
    p - plane.dir * (p - plane.point).dot(plane.dir)
}

/// One round of [`exact_mitre_curve`] at the rails' crossing X: its fillet geometry, the
/// ball's centre at X, the spine's unit direction and the round's radius.
pub struct MitreRound {
    pub geom: FilletGeomId,
    pub centre: Point3,
    pub axis: Vec3,
    pub radius: f64,
}
