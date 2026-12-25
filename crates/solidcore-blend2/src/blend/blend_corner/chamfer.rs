// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The blend corner's chamfer event: where every edge at a vertex is chamfered and every
//! chamfer is a plane between two planes, the corner is closed by the chamfer planes
//! themselves, exactly. The Mitre (the default) runs each chamfer plane on until it
//! meets the others: three meet at one point `M`, pairwise along the lines from the rails'
//! crossings `X_i` to `M`, and there is no corner face. The Facet cuts the corner off with
//! the plane through the crossings; its edges are the chamfers' end sections
//! `X_i`-`X_(i+1)`, lines in their chamfers' planes.
//!
//! Upstream: none. Pinned SMLib builds such a vertex as `SmFilletConvexNxNCorner` with
//! `SetChamfer(TRUE)` (`SmFilletCorner::Create`, convex and concave alike): with
//! `SetBevel` its mitre edges are the chamfer surfaces' marched intersection and four or
//! more chamfers are refused with no reason; without it the corner face goes through the
//! corner's vertices, a bilinear B-spline where there are four, which is not a plane
//! where the chamfers are unequal. Own design, from smlib#89's brief (tangency-labs/
//! solidcore#2345); no fork code.
//!
//! The geometry is the construction's own, with no sampling. At the vertex `V` the edges
//! `e_i` leave along the unit lines `t_i` and face `F_i` lies between `e_(i-1)` and `e_i`.
//! The chamfer of `e_i` touches `F_i` and `F_(i+1)` on its rails, the edge's line moved
//! into each face by its setback; the blend's side of the edge is the wedge between the
//! faces' directions `q` away from the edge (towards the face's other edge), of angle
//! `phi`. A constant ball of offsets `r_a`, `r_b` touches them at the setbacks
//! `s_a = (r_b + r_a cos phi) / sin phi` and `s_b = (r_a + r_b cos phi) / sin phi`; a
//! constant chord `d` at `s = d / (2 sin(phi / 2))` on both. Each plane is held as
//! `n . (x - V) = h`, its normal towards the kept side (`h > 0`); scaling a chamfer's size
//! by a factor scales its `h` alone. `X_i = F_i ^ C_(i-1) ^ C_i` and
//! `M = C_0 ^ C_1 ^ C_2` are 3x3 solves. A face plane's sign is positive on the blend's
//! side (the side of the edges not in it).
//!
//! Validity is decided by signs of these linear forms, at the part-scale rounding gate
//! (1e-13 of the part's size). The signs decide only where the points are determined to
//! that rounding: where the chamfer planes are nearly coplanar (a very flat corner) the
//! solves' error bound, which grows as one over the angle between the planes, passes the
//! gate, and the corner is refused, naming that. The mitre holds where `M` is strictly on the blend's side
//! of every face and each `X_i` is strictly on the kept side of the third chamfer. Each
//! test is affine in each chamfer's size factor, so the largest size of the chamfer that
//! is too wide comes in closed form; the bound is open (at it a mitre edge has no length),
//! so the fit is it less the fit margin, a thousand of the edge's tolerances. At three
//! chamfers the facet holds where `M` is strictly on the vertex's side of its plane: `M`
//! leaves a face's plane only through that face's `X_i` (`M` on `F_i` and on `C_(i-1)`,
//! `C_i` is `X_i`), where the tetrahedron `M X_0 X_1 X_2` flips, so the facet fails where
//! the mitre does and is refused with the same fit. Four or more chamfers build the facet
//! where their crossings lie in one plane, each crossing is on the kept side of the
//! chamfers not through it and the line of its two chamfers runs from it to the vertex's
//! side of the plane; asked for the mitre, four or more build that facet too (the mitre of
//! four or more is not designed: the planes meet in one point only by coincidence). Where their crossings are not in one plane, the
//! corner is a patch, whichever type was asked (tangency-labs/solidcore#2345, the owner's
//! answers): the chamfers stop at their crossings, and n bilinear quadrilaterals round the
//! crossings' centroid C close the skew polygon of their end sections, quadrilateral m
//! between C, the middle of the side before `X_m`, `X_m` and the middle of the side after
//! it. A chamfer corner is G0, as its chamfers meet their faces: the quadrilaterals meet
//! each other along the straight spokes from C and each chamfer along its end section,
//! edge to edge. Where the crossings are in one plane they would be flat (the facet builds
//! there). At four they are the quarters of the crossings' own bilinear patch (the
//! hyperbolic paraboloid through them), and are that one face. No smooth patch can carry
//! the straight end sections past four: one polynomial over a polygon is one value where
//! two of its sides' lines meet, and past four sides non-adjacent sides' lines meet. Every
//! corner of every quadrilateral (C, the sides' middles and the crossings) is in the
//! crossings' convex hull, which is in the corner (each crossing on its face and its two
//! chamfers, on the blend's side of the other faces and the kept side of the other
//! chamfers), so the patch never stands past a face or into a chamfer: it is refused only
//! where a crossing is not on the kept side of a chamfer not through it. The crossings run
//! round so that the faces' normals point out of the material, chosen from the polygon's
//! own normal.
//!
//! Three chamfers of both convexities (tangency-labs/solidcraft#23136; own design): one
//! face's angle at V is reflex, the face between the two chamfers of one convexity, and the
//! rail of a chamfer on that face lies on the far side of its edge from the face's other
//! edge. The mitre is the same three lines `X_i`-`M`, with other signs in its tests, and `M`
//! lies past the pair's rails on the odd chamfer's faces ([`MitreForms`]); the pair's
//! surfaces are continued to hold it ([`continue_chamfer_surfaces`]). A Facet asked there is
//! refused.
//!
//! The chamfers' own surfaces are the solvers': [`chamfer_corner_edge_geom`] requires
//! them to hold the exact lines to the corner's tolerance, as [`place_chamfer_vertices`]
//! requires of their crossings. A constant ball's are its planes to rounding; a constant
//! chord's are traced, and past their edges' ends (where a mitre's `M` lies) off their
//! planes by up to about 1e-9.
//!
//! | Rust                         | Role                                                   |
//! |------------------------------|--------------------------------------------------------|
//! | [`ChamferCorner`]            | the event on its corner: its definition, the facet      |
//! | [`ChamferCornerDefinition`]  | the corner's chamfers, its exact points, its type       |
//! | [`ChamferSolvers`]           | the solvers as the event reads them                     |
//! | [`classify_chamfer`]         | Classify: the event, a decline (why) or a refusal       |
//! | [`place_chamfer_vertices`]   | the corner's vertices at their exact points             |
//! | [`chamfer_corner_edge_geom`] | the corner's edges as exact lines; the facet's plane    |
//! | [`create_chamfer_patch`]     | the facet's face or the corner patch's faces            |
//! | `MakeTopology`               | the 3x3 corner's (`make_convex_nxn_corner_topology`): the bevel's for the Mitre, the ring's for the Facet and the corner patch |
//!
//! Deviations: not a port; the only chamfer corner where it classifies the event (WR-716;
//! a corner it declines is still the pinned 3x3 one). No recursion.
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{foot_on_surface, foot_step, swept::fmt_g, BlendChamferCorner};
use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, face_by_two_edgeuses,
};
use crate::blend::fillet_executive::FitKind;
use crate::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::extend::Continuity;
use crate::surface::plane::Plane;
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub const OP_CLASSIFY: &str = "blend::blend_corner::chamfer::classify_chamfer";
pub const OP_PLACE: &str = "blend::blend_corner::chamfer::place_chamfer_vertices";
pub const OP_EDGES: &str = "blend::blend_corner::chamfer::chamfer_corner_edge_geom";
pub const OP_PATCH: &str = "blend::blend_corner::chamfer::create_chamfer_patch";

/// A defect of `op` where something the kernel built is missing (`why`), with the
/// `SM_ERR_NULL_POINTER` status of the null pointer it replaces.
#[track_caller]
pub fn missing_defect(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Invalid input to `op`: the caller's corner, fillet B-rep or body is not what the corner's
/// construction reads (`input`), about `entity` where the check reads one, with the status
/// the site returned before ([`CornerInput::upstream_status`]). The entry points are public
/// and take a caller's corner.
#[track_caller]
pub fn bad_input(op: &'static str, input: CornerInput, entity: Option<EntityRef>) -> SolidError {
    corner_input(op, input, entity).into_error()
}

/// [`bad_input`] with the site's own `status` where its C++ reports the condition otherwise
/// than the kind's default ([`CornerInput::upstream_status`]): a failed state check,
/// `SE(SM_ERR)`, where the default is `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn bad_input_status(op: &'static str, input: CornerInput, status: i32) -> SolidError {
    corner_input(op, input, None)
        .with_status(status)
        .into_error()
}

/// The [`Failure`] of [`bad_input`], located at `entity` where there is one.
#[track_caller]
fn corner_input(op: &'static str, input: CornerInput, entity: Option<EntityRef>) -> Failure {
    let failure = Failure::new(op, BlendFailure::CornerInputInvalid { input, entity });
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
}

/// A face of the caller's body that the corner reads, `face`, has no surface: the caller's
/// input, [`BlendFailure::FaceHasNoSurface`] at the face, status `SM_ERR_NULL_POINTER` (the
/// site's).
#[track_caller]
pub fn face_without_surface(op: &'static str, face: FaceId) -> SolidError {
    Failure::new(op, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error()
}

/// An edge of the caller's body that the corner reads, `edge`, has no curve: the caller's
/// input, [`BlendFailure::EdgeWithoutCurve`] at the edge, status `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn edge_without_curve(op: &'static str, edge: EdgeId) -> SolidError {
    SolidError::blend_at(op, BlendFailure::EdgeWithoutCurve, EntityRef::Edge(edge))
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

/// Invalid input to `op`: the caller's fillet solver set-up lacks what the corner reads
/// (`cause`, [`BlendFailure::Solver`]), about `entity` where the check reads one; status
/// the cause's, `SM_ERR_NULL_POINTER`, the site's.
#[track_caller]
pub fn solver_input(op: &'static str, cause: SolverFailure, entity: Option<EntityRef>) -> SolidError {
    let failure = Failure::new(op, BlendFailure::Solver(cause));
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
    .into_error()
}

/// Invalid input to `op`: a link of the caller's fillet structures that the corner reads is
/// not there (`part`), about `entity` where the check reads one; status
/// `SM_ERR_NULL_POINTER`, the site's.
#[track_caller]
pub fn bad_setup(op: &'static str, part: FilletSetUp, entity: Option<EntityRef>) -> SolidError {
    let failure = Failure::new(op, BlendFailure::FilletSetUpInvalid(part));
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
    .into_error()
}

/// [`bad_input`], chaining the error of the step that failed (`cause`).
#[track_caller]
pub fn bad_input_caused(
    op: &'static str,
    input: CornerInput,
    entity: Option<EntityRef>,
    cause: SolidError,
) -> SolidError {
    corner_input(op, input, entity)
        .caused_by(cause)
        .into_error()
}

/// The corner has no construction at `step` (status `SM_ERR`).
#[track_caller]
pub fn unbuildable(op: &'static str, step: CornerStep) -> SolidError {
    SolidError::blend(op, BlendFailure::CornerUnbuildable(step))
}

/// The part-scale rounding gate, relative to the part's size.
pub const GATE: f64 = 1e-13;

/// The most chamfers a corner is classified for (a bound on input-driven work).
pub const MAX_CHAMFERS: usize = 64;

/// What sets a chamfer's width: a constant ball's offsets from its faces (`prev` from
/// `F_i`, `next` from `F_(i+1)`), or a constant chord between its rails.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ChamferWidth {
    /// A constant-radius solver's offsets (absolute).
    Offsets {
        /// From the face before the edge in the ring.
        prev: f64,
        /// From the face after it.
        next: f64,
    },
    /// A constant-distance solver's chord.
    Chord(f64),
}

/// What a solver's constant chamfer width is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ChamferSizeKind {
    /// Constant radius: the width is the offsets of its surfaces.
    Offsets,
    /// Constant distance: the chord.
    Chord(f64),
}

/// One chamfer of a corner's ring as the corner reads it: its edge, what sets its width,
/// and its plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerChamfer {
    /// The chamfered edge.
    pub edge: EdgeId,
    /// Its constant width.
    pub width: ChamferWidth,
    /// Its plane's unit normal, towards the kept side.
    pub normal: Vec3,
    /// Its plane is `normal . x = offset`.
    pub offset: f64,
}

/// What defines a chamfer corner, as plain data: its type, the vertex, the ring's chamfers
/// and the points their planes meet in. A Mitre is the construction of its mitre lines
/// `X_i`-`M` (no facet); a Facet is the plane through the `X_i`, its normal out of the
/// material. This is what the corner-definition type of tangency-labs/solidcore#2488 is to
/// take for a chamfer corner, so a rebuild knows the corner's faces and edges as this
/// corner's.
#[derive(Debug, Clone, PartialEq)]
pub struct ChamferCornerDefinition {
    /// Mitre or Facet.
    pub kind: BlendChamferCorner,
    /// The vertex V.
    pub vertex: Point3,
    /// The chamfers in ring order: chamfer i is the ring's edge use i, between face i and
    /// face i + 1.
    pub chamfers: Vec<CornerChamfer>,
    /// `X_i`, on face i (between chamfers i - 1 and i), in ring order.
    pub crossings: Vec<Point3>,
    /// M, at a mitre of three.
    pub mitre: Option<Point3>,
    /// At a Facet its unit normal, out of the material; `None` at a Mitre and at a corner
    /// patch.
    pub facet_normal: Option<Vec3>,
    /// The corner patch of four or more chamfers whose crossings are not in one plane,
    /// whichever type was asked: bilinear quadrilaterals round the crossings' centroid.
    pub patch: Option<ChamferPatch>,
}

impl ChamferCornerDefinition {
    /// The Mitre's construction (the bevel's topology): asked for, and no corner patch.
    #[must_use]
    pub fn is_mitre(&self) -> bool {
        self.kind == BlendChamferCorner::Mitre && self.patch.is_none()
    }
}

/// A chamfer corner's patch, as plain data with the definition's crossings: its centre and
/// the order its faces run in.
#[derive(Debug, Clone, PartialEq)]
pub struct ChamferPatch {
    /// C, the crossings' centroid: every quadrilateral's first corner.
    pub centre: Point3,
    /// The crossings in turn (indices into the definition's), counterclockwise about the
    /// patch's normal out of the material.
    pub around: Vec<usize>,
}

/// The chamfer event on its corner: its definition, and the facet's face or the corner
/// patch's faces from the edge geometry until the patch takes them.
#[derive(Debug, Clone)]
pub struct ChamferCorner {
    /// What defines the corner.
    pub definition: ChamferCornerDefinition,
    /// The corner's faces: the facet's, or the corner patch's.
    pub faces: Vec<CornerFace>,
}

/// One face of a chamfer corner, before it is made: its surface and its loop.
#[derive(Debug, Clone)]
pub struct CornerFace {
    /// The facet's plane, or a bilinear patch of the corner patch.
    pub surface: Surface,
    /// Its loop's lines.
    pub curves_3d: Vec<Curve>,
    /// Their UV lines on the surface.
    pub uv_curves: Vec<Curve>,
    /// Their orientations in the loop.
    pub orients: Vec<OrientType>,
}

/// A chamfer corner refused, with the error and the reason the executive notes at the
/// vertex and, where a size of one chamfer builds it, that chamfer's edge and its fit.
#[derive(Debug, Clone, PartialEq)]
pub struct ChamferRefusal {
    /// [`FilletErrorType::NoRoom`] (a chamfer too wide) or
    /// [`FilletErrorType::CornerUnsupported`].
    pub error: FilletErrorType,
    /// The reason.
    pub comment: String,
    /// The edge whose chamfer is too wide.
    pub fit_edge: Option<EdgeId>,
    /// Its largest size that builds (less the fit margin), and what it sizes.
    pub fit: Option<(f64, FitKind)>,
}

/// What [`classify_chamfer`] finds.
#[derive(Debug, Clone)]
pub enum ChamferClass {
    /// The event builds the corner.
    Event(Box<ChamferCorner>),
    /// Not the event's configuration, and why; the corner is the pinned one.
    Declined(&'static str),
    /// The event's configuration, but the corner type does not exist there.
    Refused(ChamferRefusal),
}

// ---- the closed forms ------------------------------------------------------------------

/// A chamfer's plane relative to V: `n . y = scale * h`, n unit towards the kept side.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChamferPlane {
    n: Vec3,
    h: f64,
}

/// A chamfer's plane in its ring ([`chamfer_planes_at`]): the plane, its setbacks on `F_i` and
/// `F_(i+1)`, and its rails' unit directions away from the edge into those faces.
pub type RingPlane = (ChamferPlane, [f64; 2], [Vec3; 2]);

/// The solution of `a_k . y = b_k`, k = 0..3 (Cramer's rule), `None` where the planes
/// do not meet in one point.
pub fn solve3(a: [Vec3; 3], b: [f64; 3]) -> Option<Vec3> {
    let [a0, a1, a2] = a;
    let det = a0.dot(a1.cross(a2));
    if det.abs() <= EFF_ZERO {
        return None;
    }
    Some((a1.cross(a2) * b[0] + a2.cross(a0) * b[1] + a0.cross(a1) * b[2]) * (1.0 / det))
}

/// The rounding of one row of a corner's 3x3 solve, in units of `f64::EPSILON`: a unit
/// normal comes to a few (its rails' difference, the cross product with the edge, the
/// unitize), and Cramer's rule's own cofactors, each component a difference of two products
/// of unit components, add as much again.
pub const ROW_ULPS: f64 = 8.0;

/// A bound on the rounding error of `y`, the solution of `a_k . y = b_k` for unit `a_k`
/// (by [`solve3`]), where each `b_k` is computed from a point within `s` of V; infinite
/// where the rows are dependent.
///
/// The rows are known to their rounding: `|da_k| <= u` and `|db_k| <= u s` with
/// `u = ROW_ULPS * EPSILON` (an offset `h = n . p` rounds relative to `|p| <= s`, not to
/// `h`). To first order `y` moves by `A^-1 (db - dA y)`. With `c_k` the cofactors
/// (`c_0 = a_1 x a_2` and its turns) and `D = a_0 . c_0`, `a_j . c_k = D` where `j = k`
/// and 0 otherwise, so `A^-1`'s columns are `c_k / D` and
/// `|dy| <= sum_k |c_k| (|db_k| + |da_k| |y|) / |D| <= u (s + |y|) sum_k |c_k| / |D|`.
/// Where the planes meet at a large angle the sum over `|D|` is a few; where they are
/// nearly coplanar `|D|` is of the second order in the angle between them and each `|c_k|`
/// of the first, so the bound grows as one over that angle.
pub fn solve3_error(a: [Vec3; 3], y: Vec3, s: f64) -> f64 {
    let [a0, a1, a2] = a;
    let det = a0.dot(a1.cross(a2)).abs();
    if det <= 0.0 || !det.is_finite() {
        return f64::INFINITY;
    }
    let cofactors = a1.cross(a2).length() + a2.cross(a0).length() + a0.cross(a1).length();
    ROW_ULPS * f64::EPSILON * (s + y.length()) * cofactors / det
}

/// The rows of `X_i`'s solve: face i and the chamfers through it, `C_(i-1)` and `C_i`.
fn crossing_rows(mu: &[Vec3], planes: &[ChamferPlane], i: usize) -> Option<[Vec3; 3]> {
    let n = mu.len();
    let p = (i + n - 1) % n;
    Some([*mu.get(i)?, planes.get(p)?.n, planes.get(i)?.n])
}

/// The rows of M's solve: the first three chamfers.
pub fn mitre_rows(planes: &[ChamferPlane]) -> Option<[Vec3; 3]> {
    Some([planes.first()?.n, planes.get(1)?.n, planes.get(2)?.n])
}

/// The index before `i` in a ring of `n`: `n - 1` before 0 (0 in an empty ring).
pub fn before(i: usize, n: usize) -> usize {
    i.checked_sub(1).unwrap_or_else(|| n.saturating_sub(1))
}

/// The index after `i` in a ring of `n`: 0 after the last.
fn after(i: usize, n: usize) -> usize {
    if i.saturating_add(1) < n {
        i.saturating_add(1)
    } else {
        0
    }
}

/// The unit part of `v` square to the unit `t`, `None` where it has none.
fn square_to(v: Vec3, t: Vec3) -> Option<Vec3> {
    (v - t * v.dot(t)).unitize().ok()
}

/// The ring's chamfer planes relative to V, from the edges' unit directions `t` and the
/// widths, where face i's angle at V may be reflex (`reflex[i]`, above a half
/// turn: the face between the two edges of one convexity at a vertex of three of both
/// convexities); with each plane also its rails' unit directions away from the edge, into
/// `F_i` and into `F_(i+1)`. Into a face is towards its other edge where its angle is below
/// a half turn, and away from that edge where it is reflex: the face then lies on the far
/// side of the edge's line from the other edge.
pub fn chamfer_planes_at(
    t: &[Vec3],
    widths: &[ChamferWidth],
    reflex: &[bool],
) -> core::result::Result<Vec<RingPlane>, &'static str> {
    let n = t.len();
    let mut out = Vec::new();
    for (i, width) in widths.iter().enumerate() {
        let (Some(&ti), Some(&tp), Some(&tn)) = (t.get(i), t.get(before(i, n)), t.get(after(i, n)))
        else {
            return Err("the ring is incomplete");
        };
        let (Some(&ra), Some(&rb)) = (reflex.get(i), reflex.get(after(i, n))) else {
            return Err("the ring is incomplete");
        };
        // into each face, away from the edge: towards the face's other edge, or away from it
        // where the face's angle at V is reflex
        let (Some(qa), Some(qb)) = (square_to(tp, ti), square_to(tn, ti)) else {
            return Err("two edges at the vertex leave it along one line");
        };
        let qa = if ra { -qa } else { qa };
        let qb = if rb { -qb } else { qb };
        let cos = qa.dot(qb);
        let sin = qa.cross(qb).length();
        if sin <= EFF_ZERO_SQRT {
            return Err("two faces at a chamfered edge are tangent");
        }
        let (sa, sb) = match *width {
            ChamferWidth::Offsets { prev, next } => {
                ((next + prev * cos) / sin, (prev + next * cos) / sin)
            }
            ChamferWidth::Chord(d) => {
                // sin(phi / 2) from the half-angle formula
                let half = (0.5 * (1.0 - cos)).max(0.0).sqrt();
                if half <= EFF_ZERO {
                    return Err("two faces at a chamfered edge are tangent");
                }
                (d / (2.0 * half), d / (2.0 * half))
            }
        };
        if sa <= 0.0 || sb <= 0.0 || !sa.is_finite() || !sb.is_finite() {
            return Err("a chamfer's setback is not positive");
        }
        let (pa, pb) = (qa * sa, qb * sb);
        let Ok(mut nrm) = (pb - pa).cross(ti).unitize() else {
            return Err("a chamfer's rails coincide");
        };
        let mut h = nrm.dot(pa);
        if h < 0.0 {
            nrm = -nrm;
            h = -h;
        }
        out.push((ChamferPlane { n: nrm, h }, [sa, sb], [qa, qb]));
    }
    Ok(out)
}

/// `X_i = F_i ^ C_(i-1) ^ C_i` relative to V, for the face normals `mu` and the planes with
/// their size factors `scale`.
pub fn crossings(mu: &[Vec3], planes: &[ChamferPlane], scale: &[f64]) -> Option<Vec<Vec3>> {
    let n = mu.len();
    let mut out = Vec::new();
    for i in 0..n {
        let p = (i + n - 1) % n;
        let (cp, ci) = (planes.get(p)?, planes.get(i)?);
        let (sp, si) = (scale.get(p)?, scale.get(i)?);
        out.push(solve3(
            crossing_rows(mu, planes, i)?,
            [0.0, sp * cp.h, si * ci.h],
        )?);
    }
    Some(out)
}

/// `M = C_0 ^ C_1 ^ C_2` relative to V.
pub fn mitre_point(planes: &[ChamferPlane], scale: &[f64]) -> Option<Vec3> {
    let (c0, c1, c2) = (planes.first()?, planes.get(1)?, planes.get(2)?);
    let (s0, s1, s2) = (scale.first()?, scale.get(1)?, scale.get(2)?);
    solve3(mitre_rows(planes)?, [s0 * c0.h, s1 * c1.h, s2 * c2.h])
}

/// The largest rounding error bound ([`solve3_error`]) of the corner's points relative to
/// V: the crossings `xs` and, at three chamfers, M; infinite where a solve has none.
pub fn points_error(mu: &[Vec3], planes: &[ChamferPlane], xs: &[Vec3], s: f64) -> f64 {
    let mut worst = 0.0_f64;
    for (i, &x) in xs.iter().enumerate() {
        worst = worst.max(
            crossing_rows(mu, planes, i).map_or(f64::INFINITY, |rows| solve3_error(rows, x, s)),
        );
    }
    if planes.len() == 3 {
        let ones = [1.0; 3];
        worst = worst.max(
            mitre_rows(planes)
                .zip(mitre_point(planes, &ones))
                .map_or(f64::INFINITY, |(rows, m)| solve3_error(rows, m, s)),
        );
    }
    worst
}

/// Which linear forms make up a mitre's tests at three chamfers ([`mitre_tests_of`]).
///
/// At chamfers of one convexity: M on the blend's side of each face (`sides`, each face
/// once, positive), and each `X_i` on the kept side of the third chamfer (`third` = 1).
///
/// At chamfers of both convexities (a vertex of three: one face's angle is reflex, the face
/// between the two chamfers of one convexity, and the third chamfer is the odd one). The
/// corner near V is the faces' material with the odd chamfer's wedge added or taken off and
/// the pair's wedges taken off or added, the pair's planes run on until they meet the odd
/// one's: `(K_p u K_q) n K_r` where the odd chamfer is concave and the pair convex, `(K_p n
/// K_q) u K_r` where the odd one is convex, `K_j` the material side of chamfer j's plane.
/// Its mitre lines are those of the convex corner, `X_i`-`M` on chamfers i - 1 and i, but
/// the line of the pair is a crease of the other convexity: there each set operation is the
/// other one, so a mitre line lies on the corner's boundary where `X_i` is on V's side of
/// the third chamfer (`third` = -1). M lies between the odd chamfer's rails, and on the
/// pair's side of the reflex face (`sides`: a face with the sign of the other rail of the
/// chamfer the test is for, so the form is positive where M is on that rail's side); M lies
/// past the pair's rails on the odd chamfer's faces, where the pair's planes run on over the
/// odd chamfer's wedge, so those are no tests.
#[derive(Debug, Clone, PartialEq)]
pub struct MitreForms {
    /// `(face, sign)`: the form `sign * mu_face . M`.
    sides: Vec<(usize, f64)>,
    /// The sign of each `X_i`'s form `n_k . X_i - h_k` against the third chamfer k.
    third: f64,
}

impl MitreForms {
    /// The forms at chamfers of one convexity.
    pub fn one_convexity() -> Self {
        Self {
            sides: (0..3).map(|j| (j, 1.0)).collect(),
            third: 1.0,
        }
    }
}

/// The mitre's linear forms at three chamfers ([`MitreForms`]), each positive where it
/// holds.
pub fn mitre_tests_of(
    mu: &[Vec3],
    planes: &[ChamferPlane],
    forms: &MitreForms,
    scale: &[f64],
) -> Option<Vec<f64>> {
    let m = mitre_point(planes, scale)?;
    let xs = crossings(mu, planes, scale)?;
    let mut out = Vec::new();
    for &(j, sign) in &forms.sides {
        out.push(sign * mu.get(j)?.dot(m));
    }
    for (i, x) in xs.iter().enumerate() {
        let k = (i + 1) % 3;
        let (ck, sk) = (planes.get(k)?, scale.get(k)?);
        out.push(forms.third * (ck.n.dot(*x) - sk * ck.h));
    }
    Some(out)
}

/// The chamfer whose size is too large for the mitre of `forms` (its tests fail at its size
/// and hold below some bound with the others fixed), with the open interval of factors on
/// its size where they hold, `(upper, lower)`: the upper bound is at most 1, the lower one
/// may be below 0 (no lower bound). The least upper bound where several chamfers are.
/// `None` where no one chamfer's size is the cause.
pub fn too_wide_of(
    mu: &[Vec3],
    planes: &[ChamferPlane],
    forms: &MitreForms,
) -> Option<(usize, f64, f64)> {
    let mut best: Option<(usize, f64, f64)> = None;
    for i in 0..planes.len() {
        let mut scale = vec![1.0; planes.len()];
        let at1 = mitre_tests_of(mu, planes, forms, &scale)?;
        if let Some(slot) = scale.get_mut(i) {
            *slot = 0.0;
        }
        let at0 = mitre_tests_of(mu, planes, forms, &scale)?;
        // each test is a + b s in this chamfer's factor s
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        let mut empty = false;
        for (&g1, &g0) in at1.iter().zip(&at0) {
            let (a, b) = (g0, g1 - g0);
            if b > 0.0 {
                lo = lo.max(-a / b);
            } else if b < 0.0 {
                hi = hi.min(-a / b);
            } else if a <= 0.0 {
                empty = true;
            }
        }
        if empty || hi <= lo || hi <= 0.0 || hi > 1.0 || hi.is_nan() {
            continue;
        }
        if best.is_none_or(|(_, b, _)| hi < b) {
            best = Some((i, hi, lo));
        }
    }
    best
}

/// The [`MitreForms`] of three chamfers of both convexities: `concave` per chamfer, `reflex`
/// per face (face i between chamfers i - 1 and i), each plane with its rails' directions into
/// `F_i` and `F_(i+1)` ([`chamfer_planes_at`]). The sign of a face's form is that of the other
/// rail of the chamfer it is for, off that face. `None` where the convexities or the reflex
/// face are not one odd chamfer and the face between the other two, or a rail lies in the
/// plane of the face its form is taken on.
pub fn mixed_forms(
    mu: &[Vec3],
    planes: &[RingPlane],
    concave: &[bool],
    reflex: &[bool],
) -> Option<MitreForms> {
    let n = 3;
    if concave.len() != n || reflex.len() != n || planes.len() != n || mu.len() != n {
        return None;
    }
    let odd = (0..n).find(|&i| {
        concave.get(after(i, n)) == concave.get(before(i, n))
            && concave.get(i) != concave.get(after(i, n))
    })?;
    // the face between the pair: between chamfers odd + 1 and odd + 2
    let pair_face = before(odd, n);
    if !reflex.get(pair_face).copied()? || reflex.iter().filter(|&&r| r).count() != 1 {
        return None;
    }
    // `sign * mu_face . M` positive where M is on the side of `face` that `other` points to
    let form = |face: usize, other: Vec3| -> Option<(usize, f64)> {
        let lean = mu.get(face)?.dot(other);
        (lean.abs() > EFF_ZERO_SQRT).then_some((face, lean.signum()))
    };
    let rails = |i: usize| planes.get(i).map(|(_, _, q)| *q);
    let [odd_a, odd_b] = rails(odd)?;
    // chamfer p = pair_face - 1 has its rail b on the pair's face (its other rail is a), and
    // chamfer q = pair_face has its rail a there (its other rail is b)
    let [p_a, _] = rails(before(pair_face, n))?;
    let [_, q_b] = rails(pair_face)?;
    Some(MitreForms {
        sides: vec![
            form(odd, odd_b)?,
            form(after(odd, n), odd_a)?,
            form(pair_face, p_a)?,
            form(pair_face, q_b)?,
        ],
        third: -1.0,
    })
}

/// The plane through the points `xs` relative to V (Newell's normal), oriented with V on
/// its negative side: `(n, d)` with `n . y = d`, d > 0. `None` where the points span no
/// plane or it holds V.
pub fn facet_plane(xs: &[Vec3], gate: f64) -> Option<(Vec3, f64)> {
    let n = xs.len();
    let mut nrm = Vec3::default();
    let mut centre = Vec3::default();
    for (i, a) in xs.iter().enumerate() {
        let b = xs.get((i + 1) % n)?;
        nrm.x += (a.y - b.y) * (a.z + b.z);
        nrm.y += (a.z - b.z) * (a.x + b.x);
        nrm.z += (a.x - b.x) * (a.y + b.y);
        centre += *a;
    }
    let mut nrm = nrm.unitize().ok()?;
    let centre = centre * (1.0 / n as f64);
    let mut d = nrm.dot(centre);
    if d.abs() <= gate {
        return None;
    }
    if d < 0.0 {
        nrm = -nrm;
        d = -d;
    }
    Some((nrm, d))
}

/// Why the facet does not close the corner, `None` where it does: its crossings off one
/// plane (`spread`, at four or more), a crossing on the removed side of a chamfer not
/// through it, or the line of a crossing's two chamfers running from it away from the
/// vertex's side of the plane (at three: M off the vertex's side).
pub fn facet_fails(
    mu: &[Vec3],
    planes: &[ChamferPlane],
    xs: &[Vec3],
    plane: (Vec3, f64),
    gate: f64,
) -> Option<&'static str> {
    let n = xs.len();
    let (pn, pd) = plane;
    let ones = vec![1.0; n];
    if xs.iter().any(|x| (pn.dot(*x) - pd).abs() > gate) {
        return Some("spread");
    }
    if n == 3 {
        let Some(m) = mitre_point(planes, &ones) else {
            return Some("cuts");
        };
        if pn.dot(m) - pd >= -gate {
            return Some("cuts");
        }
        return None;
    }
    for (i, x) in xs.iter().enumerate() {
        let p = (i + n - 1) % n;
        for (j, c) in planes.iter().enumerate() {
            if j != i && j != p && c.n.dot(*x) - c.h <= gate {
                return Some("cuts");
            }
        }
        let (Some(cp), Some(ci), Some(&m)) = (planes.get(p), planes.get(i), mu.get(i)) else {
            return Some("cuts");
        };
        let mut dir = cp.n.cross(ci.n);
        if dir.dot(m) < 0.0 {
            dir = -dir;
        }
        if pn.dot(dir) >= -EFF_ZERO {
            return Some("cuts");
        }
    }
    None
}

// ---- Classify ---------------------------------------------------------------------------

/// The ring's faces: face i between edge uses i - 1 and i.
pub fn ring_faces(b: &Brep, all_eus: &[EdgeuseId]) -> Result<Vec<Option<FaceId>>> {
    let n = all_eus.len();
    let mut out = Vec::new();
    for i in 0..n {
        let prev = all_eus.get((i + n - 1) % n).copied();
        out.push(face_by_two_edgeuses(
            b,
            prev,
            all_eus.get(i).copied(),
            None,
        )?);
    }
    Ok(out)
}

/// The fit `size` where it is above `lower`, the lower end of the sizes that build (in the
/// size's own unit): `None` where the fit margin took it to that end or below, so it names
/// no size that builds.
pub fn fit_above(size: f64, lower: f64) -> Option<f64> {
    (size > lower).then_some(size)
}

/// The refusal of a chamfer too wide for the corner: its edge and its fit, the bound
/// `hi` on its size factor less the fit margin. The sizes that build end below at the factor
/// `lo` too (at chamfers of both convexities the mitre point leaves the odd chamfer's rails
/// on either side); where the margin takes the fit to that end, the refusal names the edge
/// and no size.
pub fn too_wide_refusal(
    b: &Brep,
    kind: BlendChamferCorner,
    edge_of: Option<(EdgeId, ChamferWidth)>,
    hi: f64,
    lo: f64,
) -> Result<ChamferRefusal> {
    let what = match kind {
        BlendChamferCorner::Mitre => "the chamfers' mitre point falls outside the corner",
        BlendChamferCorner::Facet => {
            "the chamfers' mitre point falls outside the corner, so the facet through their rails' crossings would cut them instead of closing them"
        }
    };
    let Some((e, width)) = edge_of else {
        return Ok(ChamferRefusal {
            error: FilletErrorType::NoRoom,
            comment: format!("Fillet Error: {what}; no size of one chamfer closes it"),
            fit_edge: None,
            fit: None,
        });
    };
    let margin = 1000.0 * edge::tolerance(b, e)?;
    let (size, lower, fit_kind) = match width {
        ChamferWidth::Offsets { prev, next }
            if (prev - next).abs() <= EFF_ZERO * prev.max(next) =>
        {
            (hi * prev - margin, lo * prev, FitKind::Radius)
        }
        ChamferWidth::Offsets { prev, next } => (hi - margin / prev.max(next), lo, FitKind::Scale),
        ChamferWidth::Chord(d) => (hi * d - margin, lo * d, FitKind::Chord),
    };
    let Some(size) = fit_above(size.max(0.0), lower) else {
        return Ok(ChamferRefusal {
            error: FilletErrorType::NoRoom,
            comment: format!(
                "Fillet Error: {what} (one chamfer is too wide for the others); the sizes of that chamfer that close it are narrower than the fit margin, so none is named"
            ),
            fit_edge: Some(e),
            fit: None,
        });
    };
    let named = match fit_kind {
        FitKind::Scale => format!("scale that chamfer by {} at most", fmt_g(size)),
        _ => format!("that chamfer builds up to {}", fmt_g(size)),
    };
    Ok(ChamferRefusal {
        error: FilletErrorType::NoRoom,
        comment: format!("Fillet Error: {what} (one chamfer is too wide for the others); {named}"),
        fit_edge: Some(e),
        fit: Some((size, fit_kind)),
    })
}

pub fn unsupported(why: String) -> ChamferClass {
    ChamferClass::Refused(ChamferRefusal {
        error: FilletErrorType::CornerUnsupported,
        comment: why,
        fit_edge: None,
        fit: None,
    })
}

/// The ring's chamfers as the definition keeps them.
pub fn corner_chamfers(
    v: Point3,
    edges: &[EdgeId],
    widths: &[ChamferWidth],
    planes: &[ChamferPlane],
) -> Vec<CornerChamfer> {
    edges
        .iter()
        .zip(widths)
        .zip(planes)
        .map(|((&edge, &width), plane)| CornerChamfer {
            edge,
            width,
            normal: plane.n,
            offset: plane.n.dot(v) + plane.h,
        })
        .collect()
}

/// The polygon's normal by Newell's rule (unnormalized), round `xs` in turn.
fn newell(xs: &[Vec3]) -> Vec3 {
    let n = xs.len();
    let mut nrm = Vec3::default();
    for (i, a) in xs.iter().enumerate() {
        let b = xs.get((i + 1) % n).copied().unwrap_or(*a);
        nrm.x += (a.y - b.y) * (a.z + b.z);
        nrm.y += (a.z - b.z) * (a.x + b.x);
        nrm.z += (a.x - b.x) * (a.y + b.y);
    }
    nrm
}

/// How far the points `xs` are from one plane: the most any is from the plane through
/// their centre square to their Newell normal; `None` where they have no normal.
pub fn spread(xs: &[Vec3]) -> Option<f64> {
    let nrm = newell(xs).unitize().ok()?;
    let mut centre = Vec3::default();
    for x in xs {
        centre += *x;
    }
    let centre = centre * (1.0 / xs.len() as f64);
    Some(
        xs.iter()
            .map(|x| nrm.dot(*x - centre).abs())
            .fold(0.0, f64::max),
    )
}

/// The corner patch of four or more chamfers whose crossings `xs` (relative to V) are not
/// in one plane (module docs): the event with the patch, or its refusal where a crossing is
/// not on the kept side of a chamfer not through it.
#[allow(clippy::too_many_arguments)]
pub fn corner_patch(
    kind: BlendChamferCorner,
    v: Point3,
    planes: &[ChamferPlane],
    xs: Vec<Vec3>,
    edges: &[EdgeId],
    widths: &[ChamferWidth],
    convex: bool,
    gate: f64,
) -> ChamferClass {
    let n = xs.len();
    // each crossing strictly on the kept side of the chamfers not through it (as the
    // facet's): else the chamfers' ends overlap, and no patch closes them
    for (i, x) in xs.iter().enumerate() {
        let p = (i + n - 1) % n;
        if planes
            .iter()
            .enumerate()
            .any(|(j, c)| j != i && j != p && c.n.dot(*x) - c.h <= gate)
        {
            return unsupported(
                "Fillet Error: a rail crossing of the chamfers at the vertex lies past another chamfer, so their ends overlap and no corner patch closes them"
                    .to_owned(),
            );
        }
    }
    // round the polygon so that its normal points out of the material: towards V at a
    // convex corner (the chamfers remove material), away from it at a concave one
    let mut sum = Vec3::default();
    for x in &xs {
        sum += *x;
    }
    let out = if convex { -sum } else { sum };
    let mut around: Vec<usize> = (0..n).collect();
    if newell(&xs).dot(out) < 0.0 {
        around.reverse();
    }
    ChamferClass::Event(Box::new(ChamferCorner {
        definition: ChamferCornerDefinition {
            kind,
            vertex: v,
            chamfers: corner_chamfers(v, edges, widths, planes),
            crossings: xs.into_iter().map(|x| v + x).collect(),
            mitre: None,
            facet_normal: None,
            patch: Some(ChamferPatch {
                centre: v + sum * (1.0 / n as f64),
                around,
            }),
        },
        faces: Vec::new(),
    }))
}

/// The straight UV line on `surface` from `p` to `q` over `ivl`, exact where the surface
/// is affine in its parameters (a plane): `None` unless the surface holds both ends and
/// their middle within `tol`.
pub fn uv_line(
    k: &Kernel,
    surface: &Surface,
    p: Point3,
    q: Point3,
    ivl: [f64; 2],
    tol: f64,
) -> Result<Option<Curve>> {
    let mid = surface.natural_uv_domain_with_nurb(k)?.mid();
    let (Some(a), Some(b)) = (
        foot_on_surface(k, surface, p, mid)?,
        foot_on_surface(k, surface, q, mid)?,
    ) else {
        return Ok(None);
    };
    let half = Point2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
    if surface.evaluate_point(k, a)?.distance(p) > tol
        || surface.evaluate_point(k, b)?.distance(q) > tol
        || surface.evaluate_point(k, half)?.distance(p + (q - p) * 0.5) > tol
    {
        return Ok(None);
    }
    let points = [Point3::new(a.x, a.y, 0.0), Point3::new(b.x, b.y, 0.0)];
    let line = BSplineCurve::create_canonical(&CanonicalData {
        dim: 2,
        degree: 1,
        control_points: &points,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[2, 2],
        knots: &ivl,
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;
    Ok(Some(Curve::from(line)))
}

/// `surface` continued past the sides of its parameter box that `point` lies past, so that
/// it holds `point`: `None` where its box holds the point's foot already. A mitre line of
/// chamfers of both convexities ends past a rail of each of the pair's chamfers, where their
/// planes run on over the odd chamfer's wedge ([`MitreForms`]); a chamfer's surface ends at
/// its rails. The continuation is the surface itself (its boundary span's polynomial, exact:
/// [`Surface::extended_by_distance`]), on the same parameters, so the surface's curves stay
/// as they are. The foot is one Newton step from the box's middle: the surface is affine in
/// its parameters to the corner's tolerance, which the caller's UV line then requires of it.
///
/// # Errors
///
/// `SM_ERR` where the continuation is on other parameters than the surface; those of the
/// evaluators and of [`Surface::extended_by_distance`].
pub fn reaching(k: &Kernel, surface: &Surface, point: Point3, tol: f64) -> Result<Option<Surface>> {
    let mut out: Option<Surface> = None;
    // one side of each direction at most
    for _ in 0..2 {
        let now = out.as_ref().unwrap_or(surface);
        let dom = now.natural_uv_domain_with_nurb(k)?;
        let mid = dom.mid();
        let Some((du, dv)) = foot_step(k, now, point, mid)? else {
            return Ok(out);
        };
        let (u, v) = (mid.x + du, mid.y + dv);
        // how far past each side, in parameters, and that side's length per parameter
        let past = [
            (BoxSide::UMin, dom.u_min() - u, true),
            (BoxSide::UMax, u - dom.u_max(), true),
            (BoxSide::VMin, dom.v_min() - v, false),
            (BoxSide::VMax, v - dom.v_max(), false),
        ];
        let Some(&(side, over, along_u)) = past
            .iter()
            .filter(|(_, over, _)| *over > 0.0)
            .max_by(|a, b| a.1.total_cmp(&b.1))
        else {
            return Ok(out);
        };
        let (a, b, span) = if along_u {
            (
                Point2::new(dom.u_min(), mid.y),
                Point2::new(dom.u_max(), mid.y),
                dom.x_length(),
            )
        } else {
            (
                Point2::new(mid.x, dom.v_min()),
                Point2::new(mid.x, dom.v_max()),
                dom.y_length(),
            )
        };
        let across = now
            .evaluate_point(k, a)?
            .distance(now.evaluate_point(k, b)?);
        if !(span > 0.0 && across.is_finite()) {
            return Ok(out);
        }
        let distance = over * across / span;
        if distance <= tol {
            return Ok(out);
        }
        // a margin past the point: the surface's box is open at the point otherwise
        let Some(extended) =
            now.extended_by_distance(k, &dom, side, Continuity::Natural, 1.25 * distance + tol)?
        else {
            return Ok(out);
        };
        if extended.sides != BoxSide::ALL {
            return Err(unbuildable(OP_EDGES, CornerStep::ChamferSurfaceOffEdgeLine));
        }
        out = Some(extended.surface);
    }
    Ok(out)
}

/// A straight UV line from `a` to `b` over `ivl`.
fn uv_segment(a: Point2, b: Point2, ivl: [f64; 2]) -> Result<Curve> {
    let points = [Point3::new(a.x, a.y, 0.0), Point3::new(b.x, b.y, 0.0)];
    Ok(Curve::from(BSplineCurve::create_canonical(
        &CanonicalData {
            dim: 2,
            degree: 1,
            control_points: &points,
            form: BSplineCurveForm::Unspecified,
            knot_multiplicities: &[2, 2],
            knots: &ivl,
            knot_type: KnotType::Unspecified,
            weights: None,
            trim: None,
        },
    )?))
}

/// The bilinear patch over `span x span` with corners `p00` (`(lo, lo)`), `p10` (u at its
/// top), `p11` and `p01` (v at its top), bounded by its four sides counterclockwise in its
/// parameters from `p00`: each side the line between its corners and, in the parameters,
/// the straight side of the square (exact: a bilinear patch is linear along its sides).
fn bilinear_face(
    p00: Point3,
    p10: Point3,
    p11: Point3,
    p01: Point3,
    span: [f64; 2],
) -> Result<CornerFace> {
    let (lo, hi) = (span[0], span[1]);
    let net = BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1,
        v_degree: 1,
        control_points: &[p00, p01, p10, p11],
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[2, 2],
        v_multiplicities: &[2, 2],
        u_knots: &span,
        v_knots: &span,
        knot_type: KnotType::Unspecified,
        weights: None,
        uv_domain: None,
    })?;
    let corners = [
        (p00, Point2::new(lo, lo)),
        (p10, Point2::new(hi, lo)),
        (p11, Point2::new(hi, hi)),
        (p01, Point2::new(lo, hi)),
    ];
    let mut curves_3d = Vec::new();
    let mut uv_curves = Vec::new();
    for (&(p, a), &(q, b)) in corners.iter().zip(corners.iter().cycle().skip(1)) {
        let curve = Curve::from(Line::create_line_segment(3, p, q, None)?);
        let ivl = curve.natural_interval();
        uv_curves.push(uv_segment(a, b, [ivl.min(), ivl.max()])?);
        curves_3d.push(curve);
    }
    Ok(CornerFace {
        surface: Surface::from(net),
        curves_3d,
        uv_curves,
        orients: vec![OrientType::Same; 4],
    })
}

/// The corner patch's faces (module docs): n bilinear quadrilaterals round the crossings'
/// centroid C, quadrilateral m between C, the middle of the side before its crossing `X_m`,
/// `X_m` and the middle of the side after it, the crossings in turn counterclockwise about
/// the normal out of the material ([`ChamferPatch::around`]), so each face's normal points
/// out of it. At four the quadrilaterals are the quarters of one bilinear patch, the
/// crossings' own, and are that one face, over `[-1, 1]^2` with C at its centre.
///
/// # Errors
///
/// `SM_ERR` where the order does not cover the crossings; those of the surface and curve
/// constructions.
pub fn patch_faces(event: &mut ChamferCorner, patch: &ChamferPatch) -> Result<()> {
    let xs = &event.definition.crossings;
    let n = patch.around.len();
    // the crossings in the patch's turn
    let ring: Vec<Point3> = patch
        .around
        .iter()
        .filter_map(|&i| xs.get(i).copied())
        .collect();
    if n != xs.len() || n < 4 || ring.len() != n {
        return Err(bad_input(OP_EDGES, CornerInput::EventMalformed, None));
    }
    let mut faces = Vec::new();
    if let &[a, b, c, d] = ring.as_slice() {
        faces.push(bilinear_face(a, b, c, d, [-1.0, 1.0])?);
    } else {
        let before = ring.iter().cycle().skip(n - 1);
        let after = ring.iter().cycle().skip(1);
        for ((&prev, &x), &next) in before.zip(&ring).zip(after) {
            faces.push(bilinear_face(
                patch.centre,
                (prev + x) * 0.5,
                x,
                (x + next) * 0.5,
                [0.0, 1.0],
            )?);
        }
    }
    event.faces = faces;
    Ok(())
}
