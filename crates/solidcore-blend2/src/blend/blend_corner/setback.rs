// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::setback` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::sync::Arc;

use crate::blend::blend_corner::ball::bad_input;
use crate::blend::blend_corner::ball::bad_setup;
use crate::blend::blend_corner::ball::corner_input;
use crate::blend::blend_corner::ball::defect;
use crate::blend::blend_corner::ball::edge_use_without_edge;
use crate::blend::blend_corner::ball::face_without_surface;
use crate::blend::blend_corner::ball::missing_defect;
use crate::blend::blend_corner::ball::solver_input;
use crate::blend::blend_corner::ball::unbuildable;
use crate::blend::blend_corner::ball::unbuildable_missing;
use crate::blend::blend_corner::on_face::{self, Clearance};
use crate::blend::blend_corner::piece::{
    restrict, section_trace, CornerPiece, Decision, OtherEdge,
};
use crate::blend::blend_corner::swept::fmt_g;
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent};
use crate::blend::blend_refusal::{
    BlendRefusal, SetbackTooLongWhy, SetbackTooShortWhy, SetbackUncertifiedWhy,
};
use crate::blend::blend_setback::{
    bisect_thousandths, certified_scale, containment_kept, distances, fill_hole_counted,
    fill_hole_probe, fill_hole_probe_with_spring_lifts, fill_hole_with_spring_lifts,
    model_end_reversal, model_rounds, past_crossing, same_nurb_form, spring_curve, unequal_radii,
    Edge, Face, FaceKind, FacePlane, Fill, FillStats, Probe, Round, SpringCurve,
};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_corner::topology::new_corner_vertex;
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_geom::p2::{set_back_frame, set_back_params};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolverType, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerStep, EaseStop, FilletSetUp, SolverFailure,
};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR};

use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::sqrt;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::corner::{CornerDefinition, SetbackFill};
use crate::surface::side::Bracket;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p4 as face4;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub const OP_CLASSIFY: &str = "blend::blend_corner::setback::classify_setback";
pub const OP_TOPOLOGY: &str = "blend::blend_corner::setback::make_setback_topology";
pub const OP_FILL: &str = "blend::blend_corner::setback::build_setback_fill";
pub const OP_PATCHES: &str = "blend::blend_corner::setback::create_setback_patches";

/// A curve evaluated with its first (or second) derivative returns them.
pub const WHY_DERIVATIVES: &str = "a curve evaluated to an order returns its derivatives to it";
/// The corner's per-edge lists (its faces, radii, planes, setbacks and room) are built one
/// per ring edge use, and its ring is the one they were built from.
pub const WHY_PER_EDGE: &str = "the setback corner's per-edge lists hold one entry per ring edge use";
/// The setback fill checked the corner's vertex, setback and ring before reading them.
pub const WHY_CHECKED: &str = "the setback fill checked the corner's vertex, setback and ring first";
/// The setback topology pushed three vertices per edge onto the corner before reading them.
pub const WHY_MADE_VERTICES: &str = "the setback topology made three corner vertices per edge";
/// A fillet edge the setback topology just made has its primary edge use.
pub const WHY_PRIMARY: &str = "a fillet edge the setback topology made has a primary edge use";
/// The setback fill checked that the corner holds three vertices and three edges per edge.
pub const WHY_VERTICES_CHECKED: &str =
    "the setback fill checked three corner vertices and edges per edge";
/// The hole fill makes two patches per edge and names, for each interior patch, one of the
/// corner's faces.
pub const WHY_FILL_SHAPE: &str =
    "the setback fill holds two patches per edge, each interior one on a corner face";

/// The target body's edge `e`, which the corner reads, has no curve: the caller's input
/// ([`BlendFailure::EdgeWithoutCurve`], status `SM_ERR_NULL_POINTER`, the site's).
#[track_caller]
pub fn edge_without_curve(op: &'static str, e: EdgeId) -> SolidError {
    SolidError::blend_at(op, BlendFailure::EdgeWithoutCurve, EntityRef::Edge(e))
}

/// The ring edge use `eu` of the caller's corner whose edge (or its mate's) has no fillet
/// solver ([`CornerInput::RingEdgeUseWithoutSolver`]).
#[track_caller]
pub fn ring_without_solver(op: &'static str, eu: EdgeuseId) -> SolidError {
    bad_input(
        op,
        CornerInput::RingEdgeUseWithoutSolver,
        Some(EntityRef::Edgeuse(eu)),
    )
}

/// The Setback's own members on a blend corner that is one.
#[derive(Debug, Clone)]
pub struct SetbackCorner {
    /// `m_vSetBacks`: each blended edge's setback, in the corner's `m_pAllEUs` order.
    pub setbacks: Vec<f64>,
    /// `m_lFillOrder`: the fill's order (1: G1, 2: G2).
    pub fill_order: usize,
    /// `m_bConvexSetBack`: whether the corner's edges are convex.
    pub convex: bool,
    /// `m_bSetBackOverflows`: the rule's setbacks do not fit, the blends overflow (refused
    /// if the corner is built). Not set where an asked setback overlaps
    /// ([`Self::asked_overlap`]), which is refused instead.
    pub overflows: bool,
    /// `m_vSetBackRoom` (the fork's 37c9e1d): each blended edge's room, its length less the
    /// far end's claim (what a setback grown beside a curved face is held within). Beside a
    /// curved face the length is the edge's arc length, as the setbacks are measured along
    /// it; between planes (straight edges) the distance between its ends.
    pub room: Vec<f64>,
    /// Not the fork (solidcore#2343 (d)): each blended edge's least setback, where the
    /// rails of the rounds beside it cross (`sm_SbSetBacks`'s `rvLeast`); a setback below it
    /// is too short.
    pub least: Vec<f64>,
    /// Not the fork (#13649): a setback asked at the corner that overlaps on an edge whose far
    /// end makes no claim ([`SetbackTooLongWhy::Overlap`]; [`overlapping_setbacks`] refuses
    /// the others before the trace): the largest that does not ([`overlap_largest`]).
    /// The corner is made meanwhile at the rule's setbacks, each held to half its room (only
    /// so that its vertices can be placed), and [`build_setback_fill`] refuses it once the far
    /// corners' cuts on the rounds' rails are seen, naming the lesser bound.
    pub asked_overlap: Option<f64>,
    /// Not the fork: a setback asked at a planar G1 corner that its model's rounds
    /// (`certified_scale`) certify only grown. The corner is made at the grown setbacks, and
    /// [`build_setback_fill`] refuses the one asked, naming the setback its real rounds' fill
    /// certifies (the model's, or its next thousandth, or the growth's), so that the setback
    /// named builds when asked for.
    pub model_named: Option<f64>,
    /// Not the fork (solidcore#2343 (d)): beside a curved face, the spring curves the corner
    /// checked against its faces' other edges, one per face, at the setbacks it is built
    /// with (`springs_on_faces`, from the same vertices as the fill);
    /// empty elsewhere, and where they are not made. The fill's spring edges are these
    /// curves; only tests read them.
    pub springs: Vec<SpringCurve>,
    /// `m_pFill`: the fill, from the edge geometry until the patches take it.
    pub fill: Option<Fill>,
    /// `m_bSetBackOpen` (the fork's ef57570, smlib#125): an open G1 corner, its spring
    /// curves made in closed form ([`build_setback_fill`]), no fill and no patches.
    pub open: bool,
    /// Not the fork (#2488): the fill's definition, which
    /// its patches keep.
    pub definition: Option<Arc<SetbackFill>>,
}

impl Default for SetbackCorner {
    /// The constructor's: `m_lFillOrder(1)`, `m_bConvexSetBack(TRUE)`,
    /// `m_bSetBackOverflows(FALSE)`, `m_bSetBackOpen(FALSE)`, no setbacks and no fill.
    fn default() -> Self {
        Self {
            setbacks: Vec::new(),
            fill_order: 1,
            convex: true,
            overflows: false,
            room: Vec::new(),
            least: Vec::new(),
            asked_overlap: None,
            model_named: None,
            springs: Vec::new(),
            fill: None,
            open: false,
            definition: None,
        }
    }
}

/// [`classify_setback`]'s answer: the corner's event and, for the Setback, its fill's order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetbackClass {
    /// [`BlendCornerEvent::Setback`], or [`BlendCornerEvent::None`] where the corner is not one.
    pub event: BlendCornerEvent,
    /// The fill's order (1: G1, 2: G2).
    pub order: usize,
}

impl SetbackCorner {
    /// The Setback of fill order `order` (`SetFillOrder`).
    #[must_use]
    pub fn with_order(order: usize) -> Self {
        Self {
            fill_order: order,
            ..Self::default()
        }
    }
}

/// `SmFilletExecutive::SetBackFill`: a corner asked to be set back, before the corners are
/// made (`SetSetBackFill`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SetBackFill {
    /// `m_cpVertex`.
    pub vertex: VertexId,
    /// `m_dSetBack`: its setback along every edge there.
    pub setback: f64,
    /// `m_dEase`: the ease before it (0: none).
    pub ease: f64,
    /// `m_bOpen`: left open, for the caller to fill.
    pub open: bool,
}

/// The refusal's comment for [`asked_setback_not_built`].
pub const SETBACK_NOT_BUILT: &str =
    "Fillet Error: a setback is asked for at a corner that builds none (neither the blend corner's Setback nor an N x N corner), so it would not be built";

/// The refusal's comment for a setback with an ease set on a made corner that is the Setback
/// beside a curved face, whose fill is G1 only ([`classify_setback`]): built without the ease
/// it would not be the setback asked.
pub const SETBACK_EASE_NOT_BUILT: &str =
    "Fillet Error: a setback with an ease is asked for at a setback corner beside a curved face, whose fill is G1 only, so it would not be built as asked";

/// The ease asked at `vertex` with its fill ([`set_back_fill_of`]); `0` for none (a corner's
/// set setback has none).
pub fn ease_at(fills: &[SetBackFill], vertex: VertexId) -> f64 {
    set_back_fill_of(fills, vertex).map_or(0.0, |f| f.ease.max(0.0))
}

/// The refusal of a setback `d` asked at `vtx` that overlaps on an edge, naming `largest`
/// ([`overlap_largest`], [`SetbackTooLongWhy::Overlap`]).
pub fn overlap_refusal(vtx: VertexId, d: f64, largest: f64) -> SetbackRefusal {
    SetbackRefusal::no_room(
        format!(
            "Fillet Error: a setback of {} reaches past an edge at its corner, or the far end's claim on it: a setback of at most {} fits",
            fmt_g(d),
            fmt_g(largest)
        ),
        None,
    )
    .typed(BlendRefusal::SetbackTooLong {
        vertex: vtx,
        largest,
        why: SetbackTooLongWhy::Overlap,
    })
}

/// `SmFilletExecutive::GetSetBackFill`: the first fill asked at `vertex`.
#[must_use]
pub fn set_back_fill_of(fills: &[SetBackFill], vertex: VertexId) -> Option<SetBackFill> {
    fills.iter().find(|f| f.vertex == vertex).copied()
}

/// A Setback the corner does not build, with what it notes at its vertex (the fork's
/// `SetBackNotBuilt`: `SM_FILERR_CORNER_UNSUPPORTED`; or `SM_FILERR_NO_ROOM`), and the
/// setback that builds (`NoteFitSetBack`) where it notes one.
#[derive(Debug, Clone, PartialEq)]
pub struct SetbackRefusal {
    /// The error noted.
    pub error: FilletErrorType,
    /// Its reason.
    pub comment: String,
    /// `NoteFitSetBack(dSetBack)`: `Some` where the corner notes one.
    pub fit_setback: Option<f64>,
    /// Not the fork's: the refusal as data, where it is one of a setback asked for that
    /// stops short of the rails' crossing or does not fit on the corner's edges, of a corner
    /// that no setback is certified to build, or of a growth stopped by the rounds' rail
    /// reach with no certifying fill
    /// ([`BlendRefusal::SetbackTooShort`], [`BlendRefusal::SetbackTooLong`],
    /// [`BlendRefusal::SetbackUncertified`], [`BlendRefusal::SetbackUncertifiedWithinRails`]).
    pub refusal: Option<BlendRefusal>,
}

impl SetbackRefusal {
    /// `SetBackNotBuilt(cpWhy)`.
    pub fn not_built(why: impl Into<String>) -> Self {
        Self {
            error: FilletErrorType::CornerUnsupported,
            comment: why.into(),
            fit_setback: None,
            refusal: None,
        }
    }

    /// This refusal carrying `refusal` as data.
    pub const fn typed(mut self, refusal: BlendRefusal) -> Self {
        self.refusal = Some(refusal);
        self
    }

    /// `NoteError(.., SM_FILERR_NO_ROOM, cWhy)`.
    pub fn no_room(why: impl Into<String>, fit_setback: Option<f64>) -> Self {
        Self {
            error: FilletErrorType::NoRoom,
            comment: why.into(),
            fit_setback,
            refusal: None,
        }
    }

    /// [`Self::no_room`] at a corner that no setback is certified to build: it names none,
    /// and is [`BlendRefusal::SetbackUncertified`] as data at the corner's `vertex`.
    pub fn none_certified(
        comment: impl Into<String>,
        vertex: Option<VertexId>,
        why: SetbackUncertifiedWhy,
    ) -> Self {
        let refusal = Self::no_room(comment, Some(0.0));
        match vertex {
            Some(vertex) => refusal.typed(BlendRefusal::SetbackUncertified { vertex, why }),
            None => refusal,
        }
    }
}

/// `smos_Min`.
pub fn smin(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Max`.
pub fn smax(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `sm_SbAwayFrom`: the unit direction of `e` away from `vertex`, from its curve's end
/// tangent there.
pub fn away_from(k: &Kernel, b: &Brep, e: EdgeId, vertex: VertexId) -> Result<Vec3> {
    let curve = edge::curve(b, e)?.ok_or_else(|| edge_without_curve(OP_CLASSIFY, e))?;
    let ivl = edge::interval(b, e)?;
    let at_start = edge::start_vertex(b, e)? == Some(vertex);
    let pv = curve.evaluate(
        k,
        if at_start { ivl.min() } else { ivl.max() },
        1,
        true,
        true,
    )?;
    let d1 = pv
        .get(1)
        .copied()
        .ok_or_else(|| missing_defect(OP_CLASSIFY, WHY_DERIVATIVES))?;
    let away = if at_start { d1 } else { -d1 };
    away.unitize()
}

/// What `sm_SbCornerPlanes` finds of a corner whose faces are all planes.
pub struct CornerPlanes {
    /// `rvFaces`: face i between edges `i - 1` and `i`.
    pub faces: Vec<FaceId>,
    /// `rvPlanes`: their planes through the vertex, normals out of the material.
    pub planes: Vec<Face>,
    /// `rvEdges`: edge i between faces i and `i + 1`.
    pub edges: Vec<Edge>,
}

/// Not the fork's: the sense of the planar `face`'s surface normal out of the material, from
/// the body's topology: the face use of `face` that edge `e`'s loop edge use on the
/// material's side (its shell's region not void, as [`is_concave_edge`] takes it) lies in,
/// whose normal (the surface's, reversed where the face use is `Opposite`) points out of
/// the material (`IsConvexRadialSector`'s reading). `None` where no such edge use lies in
/// `face`.
pub fn material_sense(b: &Brep, face: FaceId, e: EdgeId) -> Result<Option<f64>> {
    for use_ in edge::edgeuses(b, e, None, None)? {
        if !eu1::is_loop_edgeuse(b, use_)? {
            continue;
        }
        let Some(fu) = eu1::faceuse(b, use_)? else {
            continue;
        };
        if eu1::faceuse_face(b, fu)? != Some(face) {
            continue;
        }
        let Some(shell) = eu1::shell(b, use_)? else {
            continue;
        };
        let Some(region) = eu1::shell_region(b, shell)? else {
            continue;
        };
        if b.region(region)?.is_void() != 0 {
            continue;
        }
        return Ok(Some(
            if eu1::faceuse_orientation(b, fu)? == OrientType::Opposite {
                -1.0
            } else {
                1.0
            },
        ));
    }
    Ok(None)
}

/// `sm_SbQuadricFace` (the fork's 37c9e1d): a curved corner face as the fill sees it, its
/// natural quadric ([`BlendQuadric::from_surface`] at the middle of the face's uv domain);
/// `None` where it is no plane or natural quadric. Its side is settled by the caller
/// ([`corner_quadrics`]); its normal is left zero.
pub fn quadric_face(
    k: &Kernel,
    b: &Brep,
    face: FaceId,
    vpoint: Point3,
    tol: f64,
) -> Result<Option<Face>> {
    let surface =
        face2::surface(b, face)?.ok_or_else(|| face_without_surface(OP_CLASSIFY, face))?;
    let q = BlendQuadric::from_surface(k, surface, face2::uv_domain(b, face)?.mid(), tol)?;
    let zero = Vec3::new(0.0, 0.0, 0.0);
    let found = match q.kind {
        QuadricKind::Plane => Face::plane(vpoint, zero),
        QuadricKind::Cylinder => Face {
            point: q.point,
            normal: zero,
            kind: FaceKind::Cylinder,
            axis: q.dir,
            radius: q.radius,
            ..Face::default()
        },
        // the apex, the axis into the nappe
        QuadricKind::Cone => Face {
            point: q.point,
            normal: zero,
            kind: FaceKind::Cone,
            axis: q.dir,
            radius: 0.0,
            slope: det::tan(q.angle),
            ..Face::default()
        },
        QuadricKind::Sphere => Face {
            point: q.point,
            normal: zero,
            kind: FaceKind::Sphere,
            radius: q.radius,
            ..Face::default()
        },
        _ => return Ok(None),
    };
    Ok(Some(found))
}

/// `sm_SbAlongEdge` (the fork's 37c9e1d): how far along `e` from `vertex` the plane square
/// to it holds `c` (Newton on the edge's parameter from the vertex, clamped to its interval,
/// at most 60 steps, to `1e-3` of `tol`), as the edge's arc length from the vertex.
fn along_edge(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    vertex: VertexId,
    c: Point3,
    tol: f64,
) -> Result<Option<f64>> {
    // the curve as its edge's (its length's cache at the edge's tolerance, as the fork's
    // pEdge->GetCurve() reads it through its owner)
    let curve = edge::evaluation_curve(b, e)?.ok_or_else(|| edge_without_curve(OP_TOPOLOGY, e))?;
    let ivl = edge::interval(b, e)?;
    let from_start = edge::start_vertex(b, e)? == Some(vertex);
    let t0 = if from_start { ivl.min() } else { ivl.max() };
    let mut t = t0;
    for _ in 0..60 {
        let d = curve.evaluate(k, t, 2, true, true)?;
        let (Some(&d0), Some(&d1), Some(&d2)) = (d.first(), d.get(1), d.get(2)) else {
            return Err(missing_defect(OP_TOPOLOGY, WHY_DERIVATIVES));
        };
        let w = c - d0;
        let f = w.dot(d1);
        let df = -d1.dot(d1) + w.dot(d2);
        if df.is_nan() || df.abs() <= 0.0 {
            return Ok(None);
        }
        let step = f / df;
        t -= step;
        t = smax(ivl.min(), smin(ivl.max(), t));
        if step.abs() * d1.length() <= 1.0e-3 * tol {
            break;
        }
    }
    if (t - t0).abs() == 0.0 {
        return Ok(Some(0.0));
    }
    Ok(Some(curve.length(
        k,
        &Extent1d::from_min_max(smin(t, t0), smax(t, t0)),
        1.0e-3 * tol,
    )?))
}

/// The determinant of a 3 by 3 matrix, by its first row (the fork's own expansion).
fn det3(m: &[[f64; 3]; 3]) -> f64 {
    let [[a, b, c], [d, e, f], [g, h, i]] = *m;
    a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
}

/// `sm_SbCurvedLeast` (the fork's 37c9e1d): the least setbacks at a corner beside curved
/// faces. On each face i, where the rails of the two rounds beside it cross: the point P of
/// the face whose ball centres `P - s r n(P)` (s `+1` at a convex corner, `-1` at a concave
/// one) lie at r from each round's other face (Newton on the faces' closed-form distances,
/// their Jacobian by central differences, at most 60 steps, to `1e-13` of the corner's size:
/// its radii, and its distance from the origin, which the distances' rounding grows with);
/// as far along each round's edge as the plane square to it through that ball's centre
/// ([`along_edge`]). Each edge the farther of its two faces'. `None` where a crossing is not
/// found (no convergence, a singular Jacobian, an edge with no Newton step).
#[allow(clippy::too_many_arguments)]
pub fn curved_least(
    k: &Kernel,
    b: &Brep,
    vtx: VertexId,
    all_eus: &[EdgeuseId],
    faces: &[Face],
    radii: &[f64],
    convex: bool,
    tol: f64,
) -> Result<Option<Vec<f64>>> {
    let nul = || missing_defect(OP_TOPOLOGY, WHY_PER_EDGE);
    let n = all_eus.len();
    let mut least = vec![0.0; n];
    let s = if convex { 1.0 } else { -1.0 };
    let vpoint = vertex::point(b, vtx)?;
    for i in 0..n {
        // the rounds beside face i: edge a (faces a, i), edge b (faces i, i + 1)
        let (ea, eb) = ((i + n - 1) % n, i);
        let fi = faces.get(i).ok_or_else(nul)?;
        let fa = faces.get(ea).ok_or_else(nul)?;
        let fb = faces.get((i + 1) % n).ok_or_else(nul)?;
        let ra = radii.get(ea).copied().ok_or_else(nul)?;
        let rb = radii.get(eb).copied().ok_or_else(nul)?;
        let residual = |p: Point3| -> ([f64; 3], Point3, Point3) {
            let (d, normal) = fi.distance(p);
            let ca = p - normal * (s * ra);
            let cb = p - normal * (s * rb);
            (
                [d, fa.distance(ca).0 + s * ra, fb.distance(cb).0 + s * rb],
                ca,
                cb,
            )
        };
        let mut p = vpoint;
        let scale = smax(1.0, smax(ra, rb));
        // the residuals are distances computed from world coordinates: their rounding grows
        // with the corner's distance from the origin, not with its radii alone
        let mut size = smax(scale, vpoint.length());
        for f in [fi, fa, fb] {
            size = smax(size, f.point.length());
        }
        let mut done = None;
        for _ in 0..60 {
            let (f, ca, cb) = residual(p);
            if f[0].abs() + f[1].abs() + f[2].abs() <= 1.0e-13 * size {
                done = Some((ca, cb));
                break;
            }
            // the Jacobian by central differences of the closed-form distances
            let mut jac = [[0.0; 3]; 3];
            let h = 1.0e-6 * scale;
            for kk in 0..3 {
                let mut dv = Vec3::new(0.0, 0.0, 0.0);
                match kk {
                    0 => dv.x = h,
                    1 => dv.y = h,
                    _ => dv.z = h,
                }
                let (fp, _, _) = residual(p + dv);
                let (fm, _, _) = residual(p - dv);
                for (row, (&a, &bm)) in jac.iter_mut().zip(fp.iter().zip(&fm)) {
                    if let Some(slot) = row.get_mut(kk) {
                        *slot = (a - bm) / (2.0 * h);
                    }
                }
            }
            let det = det3(&jac);
            if det.is_nan() || det.abs() <= EFF_ZERO {
                return Ok(None);
            }
            let mut x = [0.0; 3];
            for (kk, xk) in x.iter_mut().enumerate() {
                let mut m = jac;
                for (row, &fr) in m.iter_mut().zip(&f) {
                    if let Some(slot) = row.get_mut(kk) {
                        *slot = fr;
                    }
                }
                *xk = det3(&m) / det;
            }
            let [x0, x1, x2] = x;
            p -= Vec3::new(x0, x1, x2);
        }
        let Some((ca, cb)) = done else {
            return Ok(None);
        };
        let ring_edge = |at: usize| -> Result<EdgeId> {
            let eu = *all_eus.get(at).ok_or_else(nul)?;
            eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP_TOPOLOGY, eu))
        };
        let (edge_a, edge_b) = (ring_edge(ea)?, ring_edge(eb)?);

        let (Some(da), Some(db)) = (
            along_edge(k, b, edge_a, vtx, ca, tol)?,
            along_edge(k, b, edge_b, vtx, cb, tol)?,
        ) else {
            return Ok(None);
        };
        let la = least.get_mut(ea).ok_or_else(nul)?;
        *la = smax(*la, da);
        let lb = least.get_mut(eb).ok_or_else(nul)?;
        *lb = smax(*lb, db);
    }
    Ok(Some(least))
}

/// What `sm_SbSetBacks` works out.
pub struct SetBacks {
    /// `rvSetBacks`.
    pub setbacks: Vec<f64>,
    /// Not the fork (#13649): the rule's setbacks, also where one is asked.
    pub rule: Vec<f64>,
    /// `rvLeast`.
    pub least: Vec<f64>,
    /// `rvRoom`.
    pub room: Vec<f64>,
    /// `rbFits`.
    pub fits: bool,
    /// `rbShort`.
    pub short: bool,
    /// `rdLargest`.
    pub largest: f64,
}

/// Each blend's surface at its end section, and its rails' direction on it, the rail
/// parameter of its setback vertex and on which side the corner lies.
pub type Ends = (Vec<Surface>, Vec<(SurfParamType, f64, bool)>);

/// The blends at their end sections as `gather` (the fork's lambda in `BuildSetBackFill`)
/// finds them: each one's surface, and its rails' direction, the rail parameter of its
/// setback vertex and on which side the corner lies.
pub enum Gathered {
    /// The blends' ends, and each edge's certified rail reach (`BIG_DOUBLE` where no far
    /// corner cuts either rail of that edge's round).
    Ends(Vec<Surface>, Vec<(SurfParamType, f64, bool)>, Vec<f64>),
    /// Refused, with its reason (`pGatherWhy`).
    Refused(&'static str),
    /// A setback vertex not on its rail (`DropPoint` found none): the fork's `SM_ERR`, a
    /// trial not placed while the setbacks grow.
    Unplaced,
    /// A setback that, with its ease, reaches past where a far corner cuts a round's rail.
    PastRails {
        /// The least over the corner's edges of how far along its edge each round's rails
        /// reach from the vertex, less the fit margin: a setback that with its ease is no
        /// longer fits.
        reach: f64,
    },
}

/// The fill's rounds from the blends' ends.
pub fn rounds_of<'s>(surfaces: &'s [Surface], sides: &[(SurfParamType, f64, bool)]) -> Vec<Round<'s>> {
    surfaces
        .iter()
        .zip(sides)
        .map(|(surface, &(along, end, corner_above))| Round {
            surface,
            along,
            end,
            corner_above,
        })
        .collect()
}

/// Use the model's geometric order and section directions for the built rounds.
pub fn order_round_ends(
    k: &Kernel,
    target: &Brep,
    vertex: VertexId,
    planes: &CornerPlanes,
    setbacks: &[f64],
    ends: Ends,
) -> Result<Ends> {
    let models =
        model_rounds(&planes.planes, &planes.edges, setbacks).map_err(|refusal| refusal.error)?;
    let actual = rounds_of(&ends.0, &ends.1);
    if models.len() != actual.len() {
        return Ok(ends);
    }
    let origin = vertex::point(target, vertex)?;
    let mut surfaces = Vec::new();
    let mut sides = Vec::new();
    for model in &models {
        let Some(real) = actual.get(model.index) else {
            return Ok(ends);
        };
        let Some(reverse) =
            model_end_reversal(k, &model.round(), real, origin).map_err(|refusal| refusal.error)?
        else {
            return Ok(ends);
        };
        let surface = if reverse {
            let mut surface = crate::topology::brep::p3::with_nurb(k, real.surface)?
                .ok_or_else(|| defect(OP_FILL, WHY_CHECKED))?
                .into_owned();
            let across = if real.along == SurfParamType::U {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            surface.reverse(across)?;
            Surface::from(surface)
        } else {
            real.surface.clone()
        };
        surfaces.push(surface);
        sides.push((real.along, real.end, real.corner_above));
    }
    Ok((surfaces, sides))
}

/// Whether the fill on the blends' ends a growth trial placed (`Growth::place`) is certified
/// (`FillHoleProbe`): between planes it stops at the first certified degree
/// (`Probe::certify_only`). Reads only the kernel, the planes and the ends, so it may run on
/// a worker beside other work ([`build_setback_fill`]). A failing call within it is that
/// call's error.
pub fn trial_certifies(
    k: &Kernel,
    planes: &[Face],
    tol: f64,
    (surfaces, sides): &Ends,
    lifts: &[f64],
) -> Result<bool> {
    let rounds = rounds_of(surfaces, sides);
    // certified by more than its rounding, so that the setback the growth names builds
    // when asked for (#2243)
    let mut probe = Probe {
        fill: true,
        rounding_margin: true,
        certify_only: true,
        ..Probe::default()
    };
    match fill_hole_probe_with_spring_lifts(
        k,
        planes,
        &rounds,
        tol,
        &mut probe,
        lifts,
        &mut FillStats::default(),
    ) {
        Ok(_) => Ok(true),
        Err(refusal) if refusal.reason.is_some() => Ok(false),
        Err(refusal) => Err(refusal.error),
    }
}

/// Where a Setback's spring curves stand on its faces ([`springs_on_faces`]).
pub enum Springs {
    /// Each proved to keep clear of every other edge of its face.
    Clear(FittedSprings),
    /// One comes within its gap of another edge of its face, or is not shown not to.
    Leave,
    /// One is not made: [`spring_curve`] refuses the rails' ends (the fill, which makes it
    /// from the same ends, says why).
    Unmade,
    /// Each keeps clear, but the corner's piece of a face holds another edge or loop of the
    /// face, or is not shown not to (solidcore#2343 (d), condition 2).
    Holds,
}

#[derive(Default)]
pub struct FittedSprings {
    pub curves: Vec<SpringCurve>,
    /// One entry per face when the lift search certified the springs, including zero lifts.
    pub lifts: Vec<f64>,
}

/// The derivative along `v` of `face`'s unit normal field ([`Face::distance`]'s normal, out
/// of the material, at any point) at `x`: zero on a plane; a sphere's `side (v - (v . u) u) /
/// |x - c|` (u the unit direction from its centre); a cylinder's or cone's `side cos v_t /
/// rho`, `v_t` the part of `v` along the circle about the axis through `x`, rho that circle's
/// radius and `cos` that of the cone's half angle (1 on a cylinder). `None` on a quadric's
/// centre or axis.
fn normal_turn(face: &Face, x: Point3, v: Vec3) -> Option<Vec3> {
    let u = x - face.point;
    match face.kind {
        FaceKind::Plane => Some(Vec3::ZERO),
        FaceKind::Sphere => {
            let len = u.length();
            let d = u.unitize().ok()?;
            Some((v - d * v.dot(d)) * (face.side / len))
        }
        FaceKind::Cylinder | FaceKind::Cone => {
            let r = u - face.axis * u.dot(face.axis);
            let rho = r.length();
            let d = r.unitize().ok()?;
            let along = v - d * v.dot(d) - face.axis * v.dot(face.axis);
            let cos = 1.0 / sqrt(1.0 + face.slope * face.slope);
            Some(along * (face.side * cos / rho))
        }
    }
}

/// The unit direction (either way) of the rail on `face` of the round of radius `r`, at its
/// end `p` on `face` whose other end is `q` on `other` (the round's two contact points in one
/// section; `sign` `+1` at a convex corner, `-1` at a concave one). In closed form, not from
/// the rail as traced, which runs only from the setback the corner was made at outward: the
/// ball's centre is `c = p - sign r n(p)` and runs along `n(p) x m(q)` (n, m the faces'
/// normals, constant along their normal lines), the rail is `c + sign r n(c)`, so its
/// direction is that of the centre's plus `sign r` times the normal's turn along it
/// ([`normal_turn`]). Where the centre runs along a principal direction of `face` (a round
/// along a line or circle of a cylinder, any round on a sphere) the turn only scales it.
/// `None` where the faces' normals are parallel there, or a normal's turn is not defined.
pub fn rail_direction(
    face: &Face,
    p: Point3,
    other: &Face,
    q: Point3,
    r: f64,
    sign: f64,
) -> Option<Vec3> {
    let (_, n) = face.distance(p);
    let (_, m) = other.distance(q);
    let centre = p - n * (sign * r);
    let along = n.cross(m);
    let turn = normal_turn(face, centre, along)?;
    (along + turn * (sign * r)).unitize().ok()
}

pub type TrimPieces = Vec<(Vec<Vec<on_face::Hom>>, f64)>;

pub fn spring_trims(
    k: &Kernel,
    target: &Brep,
    face: FaceId,
    vertex: VertexId,
    tol: f64,
    include_incident: bool,
) -> Result<Option<TrimPieces>> {
    let mut trims = Vec::new();
    let mut seen = Vec::new();
    k.check_cancelled(OP_FILL)?;
    for e in face4::edges(target, face, None, false, None)? {
        k.check_cancelled(OP_FILL)?;
        if seen.contains(&e) {
            continue;
        }
        seen.push(e);
        if !include_incident
            && (edge::start_vertex(target, e)? == Some(vertex)
                || edge::end_vertex(target, e)? == Some(vertex))
        {
            continue;
        }
        let Some(curve) = edge::curve(target, e)? else {
            return Ok(None);
        };
        let Some(spans) = on_face::bezier_spans(k, curve)? else {
            return Ok(None);
        };
        let gap = tol + edge::tolerance(target, e)?;
        let (pieces, off) = if include_incident {
            let ivl = edge::interval(target, e)?;
            let ends = [
                curve.evaluate_point(k, ivl.min())?,
                curve.evaluate_point(k, ivl.max())?,
            ];
            edge_pieces(&spans, ivl.min(), ivl.max(), &ends, gap)
        } else {
            (spans.into_iter().map(|(_, p)| p).collect(), 0.0)
        };
        trims.push((pieces, gap + off));
    }
    Ok(Some(trims))
}

pub fn spring_halves(spring: &SpringCurve) -> [&[on_face::Hom]; 2] {
    [&spring.from_p.curve, &spring.from_q.curve]
}

pub fn spring_clear(
    k: &Kernel,
    halves: [&[on_face::Hom]; 2],
    trims: &TrimPieces,
    extra: f64,
) -> Result<bool> {
    for (pieces, gap) in trims {
        for half in halves {
            if on_face::clear_of(k, half, pieces, *gap + extra)? != Clearance::Clear {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

pub fn uses_cylindrical_chord(planes: &CornerPlanes, face: usize) -> bool {
    let before = if face == 0 {
        planes.edges.last()
    } else {
        planes.edges.get(face - 1)
    };
    planes
        .planes
        .get(face)
        .is_some_and(|f| f.kind == FaceKind::Cylinder)
        && planes
            .edges
            .get(face)
            .zip(before)
            .is_some_and(|(a, b)| a.radius.to_bits() != b.radius.to_bits())
}

/// [`edge_to_setback`]'s answer: the restricted pieces with their rounding, the setback point
/// and the edge's tangent there.
pub type EdgeRun = (Vec<(Vec<on_face::Hom>, f64)>, Point3, Vec3);

/// The rational Bezier pieces of an edge's curve over its own interval `[lo, hi]`
/// ([`restrict`]) and their largest rounding past [`on_face::clear_of`]'s count, where they
/// run from the edge's first point to its last of `points` within `near` (the curve's
/// parameter its B-spline's); otherwise the whole curve's pieces, which hold the edge.
pub fn edge_pieces(
    spans: &[on_face::Span],
    lo: f64,
    hi: f64,
    points: &[Point3],
    near: f64,
) -> (Vec<Vec<on_face::Hom>>, f64) {
    let euclid = |h: &on_face::Hom| Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
    let parts = restrict(spans, lo, hi);
    let ends = (
        parts.first().and_then(|(p, _)| p.first()).map(euclid),
        parts.last().and_then(|(p, _)| p.last()).map(euclid),
    );
    if let ((Some(a), Some(b)), Some(&pa), Some(&pb)) = (ends, points.first(), points.last()) {
        if a.distance(pa) <= near && b.distance(pb) <= near {
            let off = parts.iter().fold(0.0f64, |m, (_, o)| m.max(*o));
            return (parts.into_iter().map(|(p, _)| p).collect(), off);
        }
    }
    (spans.iter().map(|(_, p)| p.clone()).collect(), 0.0)
}

/// How many times [`springs_refusal`] halves the last cell of its grid of thousandths at
/// most: a thousandth of a setback of a metre is halved below 1e-9 in 30.
pub const REFINE: usize = 30;

/// What a setback that takes a spring curve off its face does, for [`setback_too_long`].
pub const SPRING_LEAVES: &str =
    "takes a setback corner's spring curve off its face (it comes within the tolerances of another edge of the face, or is not shown not to)";

/// What a setback whose corner's piece of a face holds another edge does, for
/// [`setback_too_long`].
pub const PIECE_HOLDS: &str =
    "takes a piece out of a face at the setback corner that holds another edge or loop of the face (or is not shown not to)";

/// A setback asked at `vtx` that, with its ease, does not fit (`why`): refused, naming
/// `largest`, below which one fits ([`BlendRefusal::SetbackTooLong`]).
pub fn setback_too_long(
    a: SetBackFill,
    vtx: VertexId,
    largest: f64,
    why: &str,
    test: SetbackTooLongWhy,
) -> SetbackRefusal {
    SetbackRefusal::no_room(
        format!(
            "Fillet Error: a setback of {} (with its ease, {}) {why}: a setback below {} fits",
            fmt_g(a.setback),
            fmt_g(a.setback + a.ease),
            fmt_g(largest)
        ),
        None,
    )
    .typed(BlendRefusal::SetbackTooLong {
        vertex: vtx,
        largest,
        why: test,
    })
}

/// The refusal of a corner whose setbacks reach past where a far corner cuts a round's
/// rail, `reach` ([`Gathered::PastRails`]) along the corner's edges from the vertex
/// (solidcore#2835): one asked for names the largest that fits with its ease, `reach` less
/// the ease, which builds.
pub fn past_rails(asked: Option<SetBackFill>, vtx: VertexId, reach: f64) -> SetbackRefusal {
    let Some(a) = asked else {
        return SetbackRefusal::not_built(format!(
            "Fillet Error: the setback corner's setbacks reach past where a far corner cuts a round: a setback below {} fits",
            fmt_g(reach)
        ));
    };
    setback_too_long(
        a,
        vtx,
        reach - a.ease,
        "reaches past where a far corner cuts a round",
        SetbackTooLongWhy::PastRails,
    )
}

/// Whether a second thread can take the growth's first trial beside the named fill
/// ([`build_setback_fill`]): not on wasm, with at least two threads, and without a token
/// that counts or observes polls (an unjoined speculative trial would otherwise race on the
/// shared fuel or poll total). Either way the result is the same.
pub fn beside_threads(k: &Kernel) -> bool {
    !cfg!(target_arch = "wasm32")
        && !k
            .cancel_token()
            .is_some_and(crate::kernel::CancelToken::counts_polls)
        && std::thread::available_parallelism().map_or(1, usize::from) >= 2
}

pub fn fill_refused(refusal: &crate::blend::blend_setback::Refusal) -> SetbackRefusal {
    SetbackRefusal::not_built(
        refusal
            .reason
            .unwrap_or("Fillet Error: the setback corner's hole cannot be filled"),
    )
}

/// `sm_SbOneWeightPolynomial` (the fork's ef57570): a curve whose weights are all one
/// weight is the polynomial it is, stored so (its points unchanged), as one polynomial span
/// a caller's polynomial patch holds exactly.
pub fn one_weight_polynomial(curve: &mut BSplineCurve) -> Result<()> {
    if !curve.is_rational()? {
        return Ok(());
    }
    let points = curve.control_points()?;
    let Some(w0) = points.first().map(|c| c.w) else {
        return Err(missing_defect(
            OP_FILL,
            "a rational B-spline curve has control points",
        ));
    };
    if points.iter().skip(1).any(|c| c.w != w0) {
        return Ok(());
    }
    curve.make_non_rational()
}

/// Not the fork (#2488): the fill's definition
/// ([`SetbackFill`]: the faces' planes, the rounds at their end sections, the rule's order
/// and tolerance, the corner's convexity and its containment), certified at once: it holds
/// the very numbers the rule made this fill from ([`SetbackFill::holds`]), or the rule run
/// again from it makes this fill, number for number, with its certificates
/// ([`SetbackFill::refill`]). Beside a curved face (#2343) its faces are the
/// quadrics they are, and after a growth its rounds are where the grown setbacks put them.
///
/// # Errors
///
/// `SM_ERR` where the rule run again does not make this fill; those of the definition and
/// of the rule.
#[allow(clippy::too_many_arguments)]
pub fn keep_definition(
    k: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    order: usize,
    tol: f64,
    convex: bool,
    worst: f64,
    fill: &Fill,
    certified: bool,
    lifts: Vec<f64>,
) -> Result<Arc<SetbackFill>> {
    let definition = SetbackFill::create(k, faces, rounds, order, tol, convex, worst, certified)?
        .with_spring_lifts(lifts)?;
    // `fill` is the rule run on `faces` and `rounds` at `certified` (the caller fills with
    // the certificate exactly where it keeps the fill as certified), and its containment
    // `worst` is certified already: where the definition holds those inputs number for
    // number, its refill is that same call, so it is not run a second time
    if !definition.holds(faces, rounds, |a, b| same_nurb_form(k, a, b))?
        && !definition.is_fill(&definition.refill(k, certified)?, &fill.patches)
    {
        return Err(defect(
            OP_FILL,
            "the fill's definition, run again, rebuilds the fill's own patches",
        ));
    }
    Ok(Arc::new(definition))
}
