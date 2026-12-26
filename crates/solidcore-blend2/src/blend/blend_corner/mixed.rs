// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::mixed` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::blend_corner::mixed::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) use solidcore_kernel::blend::blend_corner::mixed::algebra;

use crate::math::det;
use algebra::{Crv, Side, TwistTerm, V4};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex;
use crate::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletGeomId, FilletSolverId};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p5::{edge_bounds_material_linked, is_concave_edge};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{
    BlendFailure, CornerInput, CornerStep, FilletSetUp, MixedStep, SolverFailure,
};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_adv::p1::CurveEnd;
use crate::nurbs::knots::Side as KnotSide;
use crate::query::edge_turn::{leaving_tangent, Leaving};
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// The session's refusal of a Mixed corner of rounds (#22151): its faces L and U are Coons
/// patches of their sides, not a rolling ball's surface, so their volume is no round's and
/// depends on where the neighbouring faces' seams lie. The corner belongs to the blend
/// corner's Roll-over (convex pass first, `docs/generic-blend.md` §3.2); until that build
/// takes this configuration (a drafted wall, a cone for the end face), the vertex is refused
/// with its point instead of returning the fill.
pub const MIXED_ROUNDS_NOT_BUILT: &str = "Fillet Error: a convex and a concave round run into \
    each other at a point where their common face narrows to zero width; the corner they need \
    there is not built yet, so neither round is made";

pub const OP_CLASSIFY: &str = "blend::blend_corner::mixed::classify_mixed";
pub const OP_VERT: &str = "blend::blend_corner::mixed::calc_mixed_vert_geom";
pub const OP_EDGE: &str = "blend::blend_corner::mixed::calc_mixed_edge_geom";
pub const OP_PATCH: &str = "blend::blend_corner::mixed::create_mixed_patches";

/// `a[i]` of a pair: the first for `i == 0`, else the second.
pub fn of2<T>(a: &[T; 2], i: usize) -> &T {
    let [x, y] = a;
    if i == 0 {
        x
    } else {
        y
    }
}

/// `a[i]` of a pair, mutably: the first for `i == 0`, else the second.
pub fn of2m<T>(a: &mut [T; 2], i: usize) -> &mut T {
    let [x, y] = a;
    if i == 0 {
        x
    } else {
        y
    }
}

/// `a[i]` of the corner's eight sides: the last for `i >= 7` (every index the corner
/// uses is a constant under eight).
pub fn of8(a: &[Side; 8], i: usize) -> &Side {
    let [s0, s1, s2, s3, s4, s5, s6, s7] = a;
    match i {
        0 => s0,
        1 => s1,
        2 => s2,
        3 => s3,
        4 => s4,
        5 => s5,
        6 => s6,
        _ => s7,
    }
}

/// `a[i]` of the corner's eight sides, mutably: the last for `i >= 7`.
pub fn of8m(a: &mut [Side; 8], i: usize) -> &mut Side {
    let [s0, s1, s2, s3, s4, s5, s6, s7] = a;
    match i {
        0 => s0,
        1 => s1,
        2 => s2,
        3 => s3,
        4 => s4,
        5 => s5,
        6 => s6,
        _ => s7,
    }
}

/// A curve of the corner's algebra has no segment or control point.
pub const EMPTY_CURVE: &str = "a curve of the Mixed corner's algebra has no segment or no control point, though from_bspline, compose and piece make one segment of degree + 1 points at least";

/// A defect of `op` where something the kernel built is missing (`why`), with the
/// `SM_ERR_NULL_POINTER` status of the null pointer it replaces.
#[track_caller]
pub fn missing_defect(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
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

/// The corner has no construction at `step` (status `SM_ERR`).
#[track_caller]
fn corner_unbuildable(op: &'static str, step: CornerStep) -> SolidError {
    SolidError::blend(op, BlendFailure::CornerUnbuildable(step))
}

/// The Mixed corner's geometry has no construction at `step` (status `SM_ERR`).
#[track_caller]
pub fn unbuildable(op: &'static str, step: MixedStep) -> SolidError {
    SolidError::blend(op, BlendFailure::MixedCornerUnbuildable(step))
}

/// A curve or surface kind with no B-spline form at `step`, with the
/// `SM_ERR_NULL_POINTER` status of the null cast it replaces.
#[track_caller]
pub fn not_bspline(op: &'static str, step: MixedStep, at: EntityRef) -> SolidError {
    Failure::new(op, BlendFailure::MixedCornerUnbuildable(step))
        .with_status(SM_ERR_NULL_POINTER)
        .at(at)
        .into_error()
}

/// Blend `i`'s blended edge use at the corner: B1's (the convex one) for 0, B2's (the
/// concave one) otherwise; where a failure of that blend's geometry is reported.
pub fn blend_edgeuse(ring: &MixedRing, i: usize) -> EntityRef {
    EntityRef::Edgeuse(if i == 0 { ring.convex } else { ring.concave })
}

/// `SmMixedRing`: the Mixed corner's parts at its vertex, read off the ring: the convex
/// and the concave blended edge uses, the seam, the faces T, F1 (B1's other), F2 (B2's
/// other).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MixedRing {
    /// `pConvex`.
    pub convex: EdgeuseId,
    /// `pConcave`.
    pub concave: EdgeuseId,
    /// The convex blend's edge (`pConvex`'s; not the fork's member, #19829).
    pub convex_edge: EdgeId,
    /// The concave blend's edge (`pConcave`'s; not the fork's member, #19829).
    pub concave_edge: EdgeId,
    /// `pSeam`.
    pub seam: EdgeuseId,
    /// Not the fork's (#2953): the fourth edge at V, the seam's line run on past V as an
    /// edge between F2 and the seam's other face; `None` at a vertex of three edges.
    pub beyond: Option<EdgeuseId>,
    /// `pT`.
    pub t: FaceId,
    /// `pF1`.
    pub f1: FaceId,
    /// `pF2`.
    pub f2: FaceId,
}

/// The Mixed corner's own members on its corner: the ring and its blends' solvers
/// (`SmMixedRing`'s `apFS`, B1 then B2), and, from the edge geometry until the patches
/// take them, the two faces' surfaces (`m_apMixedSurface`, L then U) and loops
/// (`m_vMixed3d`, `m_vMixedUV`, `m_vMixedOrients`).
#[derive(Debug, Clone)]
pub struct MixedCorner {
    /// The ring.
    pub ring: MixedRing,
    /// `apFS`: B1's and B2's solvers.
    pub solvers: [FilletSolverId; 2],
    /// `m_apMixedSurface`.
    pub surfaces: [Option<Surface>; 2],
    /// `m_vMixed3d`.
    pub curves_3d: [Vec<Curve>; 2],
    /// `m_vMixedUV`.
    pub uv_curves: [Vec<Curve>; 2],
    /// `m_vMixedOrients`.
    pub orients: [Vec<OrientType>; 2],
}

impl MixedCorner {
    /// A Mixed corner on `ring` with no surfaces yet.
    #[must_use]
    pub fn new(ring: MixedRing, solvers: [FilletSolverId; 2]) -> Self {
        Self {
            ring,
            solvers,
            surfaces: [None, None],
            curves_3d: [Vec::new(), Vec::new()],
            uv_curves: [Vec::new(), Vec::new()],
            orients: [Vec::new(), Vec::new()],
        }
    }

    /// `DeleteMixedSurfaces`.
    pub fn delete_surfaces(&mut self) {
        for (((c3, uv), orient), surface) in self
            .curves_3d
            .iter_mut()
            .zip(self.uv_curves.iter_mut())
            .zip(self.orients.iter_mut())
            .zip(self.surfaces.iter_mut())
        {
            c3.clear();
            uv.clear();
            orient.clear();
            *surface = None;
        }
    }
}

/// `sm_MixedRing`: the ring's parts, `None` where the vertex is not a Mixed one's shape
/// (not two solver edge uses of opposite convexity among three or four, a blended edge
/// that bounds no material as a sheet's does (not the fork's: its convexity test fails
/// there; #19829), no common face,
/// no other face of each blend at the seam, or a blend without a solver). `solver_of` is
/// `GetFilletSolverOfEdgeuse` (`None`: `NULL`); the blends' solvers are returned with
/// the ring (B1, B2), each of its edge use or else of its mate. Of four edges (not the
/// fork's, #2953) the two not blended are the seam, on B1's other face, and the edge
/// beyond it, on B2's, with one face between them.
pub fn mixed_ring<S: Copy>(
    k: &Kernel,
    b: &mut Brep,
    solver_eus: &[EdgeuseId],
    all_eus: &[EdgeuseId],
    solver_of: &dyn Fn(EdgeuseId) -> Option<S>,
) -> Result<Option<(MixedRing, [S; 2])>> {
    let &[eu0, eu1_] = solver_eus else {
        return Ok(None);
    };
    let e0 = eu1::edge(b, eu0)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu0))?;
    let e1 = eu1::edge(b, eu1_)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu1_))?;
    // a sheet's edge bounds no material and is neither convex nor concave: no Mixed ring
    // (`is_concave_edge` refuses it; #19829). A loop use without a shell or region is
    // refused as `is_concave_edge` refused it; both edges are asked first, so a sheet
    // answer at one never hides a broken link at the other.
    let bounds = [
        edge_bounds_material_linked(b, e0)?,
        edge_bounds_material_linked(b, e1)?,
    ];
    if !bounds[0] || !bounds[1] {
        return Ok(None);
    }
    let concave = [is_concave_edge(k, b, e0)?, is_concave_edge(k, b, e1)?];
    if concave[0] == concave[1] {
        return Ok(None);
    }
    let convex_eu = if concave[0] { eu1_ } else { eu0 };
    let concave_eu = if concave[0] { eu0 } else { eu1_ };
    let edges = if concave[0] { [e1, e0] } else { [e0, e1] };
    let rest: Vec<EdgeuseId> = all_eus
        .iter()
        .copied()
        .filter(|&eu| eu != eu0 && eu != eu1_)
        .collect();
    let orders = match rest.as_slice() {
        [seam] if all_eus.len() == 3 => vec![(*seam, None)],
        [x, y] if all_eus.len() == 4 => vec![(*x, Some(*y)), (*y, Some(*x))],
        _ => return Ok(None),
    };
    for (seam, beyond) in orders {
        let found = ring_of(b, [convex_eu, concave_eu], edges, seam, beyond, solver_of)?;
        if found.is_some() {
            return Ok(found);
        }
    }
    Ok(None)
}

/// The face of `eu`'s sector other than `not`, where the sector holds `not`.
fn other_face(b: &Brep, eu: EdgeuseId, not: FaceId) -> Result<Option<FaceId>> {
    let radial = eu1::radial(b, eu)?.ok_or_else(|| {
        bad_setup(
            OP_CLASSIFY,
            FilletSetUp::RadialEdgeUse,
            Some(EntityRef::Edgeuse(eu)),
        )
    })?;
    let faces = [eu1::face(b, eu)?, eu1::face(b, radial)?];
    Ok(match faces {
        [Some(f), Some(g)] if f == not => Some(g),
        [Some(f), Some(g)] if g == not => Some(f),
        _ => None,
    })
}

/// [`mixed_ring`]'s parts for one choice of the seam and the edge beyond it.
fn ring_of<S: Copy>(
    b: &Brep,
    [convex_eu, concave_eu]: [EdgeuseId; 2],
    [convex_edge, concave_edge]: [EdgeId; 2],
    seam: EdgeuseId,
    beyond: Option<EdgeuseId>,
    solver_of: &dyn Fn(EdgeuseId) -> Option<S>,
) -> Result<Option<(MixedRing, [S; 2])>> {
    let Some(t) = face_by_two_edgeuses(b, Some(convex_eu), Some(concave_eu), Some(seam))? else {
        return Ok(None);
    };
    let mut others = [None, None];
    let mut solvers = [None, None];
    for (ii, blend) in [convex_eu, concave_eu].into_iter().enumerate() {
        // B2's other face is at the edge beyond the seam, where there is one
        let side = if ii == 1 {
            beyond.unwrap_or(seam)
        } else {
            seam
        };
        let radial = eu1::radial(b, side)?;
        let side_faces = [
            eu1::face(b, side)?,
            match radial {
                Some(r) => eu1::face(b, r)?,
                None => None,
            },
        ];
        let mut other = None;
        for &sf in &side_faces {
            if sf.is_some()
                && sf != Some(t)
                && face_by_two_edgeuses(b, Some(blend), Some(side), None)? == sf
            {
                other = sf;
            }
        }
        let Some(other) = other else {
            return Ok(None);
        };
        *of2m(&mut others, ii) = Some(other);
        let mut fs = solver_of(blend);
        if fs.is_none() {
            if let Some(mate) = eu1::mate(b, blend)? {
                fs = solver_of(mate);
            }
        }
        let Some(fs) = fs else {
            return Ok(None);
        };
        *of2m(&mut solvers, ii) = Some(fs);
    }
    let ([Some(f1), Some(f2)], [Some(s0), Some(s1)]) = (others, solvers) else {
        return Ok(None);
    };
    if f1 == f2 {
        return Ok(None);
    }
    if let Some(beyond) = beyond {
        // one face between the seam and the edge beyond it, and it is not T
        let between = other_face(b, seam, f1)?;
        if between.is_none() || between == Some(t) || between != other_face(b, beyond, f2)? {
            return Ok(None);
        }
    }
    Ok(Some((
        MixedRing {
            convex: convex_eu,
            concave: concave_eu,
            convex_edge,
            concave_edge,
            seam,
            beyond,
            t,
            f1,
            f2,
        },
        [s0, s1],
    )))
}

/// `smos_Min`.
pub fn min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Max`.
pub fn max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `SM_CAST_PTR(SmBSplineCurve, ..)`: the B-spline of the kinds derived from
/// `SmBSplineCurve`.
pub fn bspline_curve(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        _ => None,
    }
}

/// `SM_CAST_PTR(SmBSplineSurface, ..)`: the B-spline net of the kinds derived from
/// `SmBSplineSurface`.
pub fn bspline_surface(s: &Surface) -> Option<&BSplineSurface> {
    match s.kind() {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::SurfOfRevolution(r) => Some(r.base()),
        SurfaceKind::SurfOfExtrusion(r) => Some(r.base()),
        SurfaceKind::Cone(c) => Some(c.rev().base()),
        SurfaceKind::Sphere(s) => Some(s.base().base()),
        SurfaceKind::Torus(t) => Some(t.base().base()),
        _ => None,
    }
}

/// The objects the Mixed corner's solves name (upstream's `SmObject*`): the curve and
/// the surface of one solve, with their natural intervals and domains.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MxObject {
    Curve(u8, Extent1d),
    Surface(Extent2d),
}

impl SolutionObject for MxObject {
    fn kind(&self) -> ObjectKind {
        match self {
            Self::Curve(..) => ObjectKind::Curve,
            Self::Surface(_) => ObjectKind::Surface,
        }
    }
    fn natural_interval(&self) -> Option<Extent1d> {
        match self {
            Self::Curve(_, ivl) => Some(*ivl),
            Self::Surface(_) => None,
        }
    }
    fn natural_uv_domain(&self) -> Option<Extent2d> {
        match self {
            Self::Curve(..) => None,
            Self::Surface(d) => Some(*d),
        }
    }
}

/// `sm_MixedParam`: the parameter of the point of `curve` nearest `pnt`.
pub fn param_of(k: &Kernel, curve: &Curve, pnt: Point3, tol: f64, op: &'static str) -> Result<f64> {
    let ivl = curve.natural_interval();
    let sols = curve.global_point_solve::<MxObject>(
        k,
        &ivl,
        SolverOperation::Minimize,
        pnt,
        tol,
        SolutionRequested::Single,
        &crate::curve::curve::p1::GlobalPointSolveOptions {
            handle: Some(MxObject::Curve(0, ivl)),
            analytic_handle: Some(MxObject::Curve(1, ivl)),
            ..Default::default()
        },
    )?;
    // the tree solve's own failures are dropped, so the solve can end empty
    let first = sols
        .get(0)
        .ok_or_else(|| unbuildable(op, MixedStep::NoClosestPointOnRail))?;
    first.start.param(0)
}

/// `sm_MixedCurveSurface`: the crossing of a curve with a surface nearest `near`.
pub fn curve_surface(
    k: &Kernel,
    curve: &Curve,
    surface: &Surface,
    near: Point3,
    tol: f64,
    op: &'static str,
) -> Result<Point3> {
    let dom = surface.natural_uv_domain_with_nurb(k)?;
    let ivl = curve.natural_interval();
    let sols = surface.global_curve_intersect::<MxObject>(
        k,
        [MxObject::Curve(0, ivl), MxObject::Surface(dom)],
        &dom,
        curve,
        &ivl,
        tol,
    )?;
    let mut best = BIG_DOUBLE;
    let mut out = None;
    for sol in sols.as_slice() {
        let pnt = curve.evaluate_point(k, sol.start.param(0)?)?;
        if pnt.distance(near) < best {
            best = pnt.distance(near);
            out = Some(pnt);
        }
    }
    // Mixed corner: a rail does not meet the other blend's rail surface
    out.ok_or_else(|| unbuildable(op, MixedStep::RailMissesRailWall))
}

/// `sm_MixedRailWall`: the surface swept by a rail on the plane T along T's normal,
/// reaching `reach` either side; the rail first continued past both ends as itself (its
/// end spans' own polynomials) by a quarter of `reach`.
pub fn rail_wall(
    rail: &Curve,
    normal: Vec3,
    reach: f64,
    op: &'static str,
    rail_at: RailAt,
    at: EntityRef,
) -> Result<Surface> {
    let b0 = bspline_curve(rail).ok_or_else(|| rail_not_bspline(op, rail_at, rail, at))?;
    let b1 = b0
        .create_extended_curve_by_distance(
            0.25 * reach,
            CurveEnd::Start,
            ContinuityType::CInfinity,
        )?
        .ok_or_else(|| {
            missing_defect(
                op,
                "extending the rail at its start returned no curve, though the extension by distance returns its curve whenever it succeeds",
            )
        })?;
    let mut bb = b1
        .create_extended_curve_by_distance(0.25 * reach, CurveEnd::End, ContinuityType::CInfinity)?
        .ok_or_else(|| {
            missing_defect(
                op,
                "extending the rail at its end returned no curve, though the extension by distance returns its curve whenever it succeeds",
            )
        })?;
    let shift = normal * (-reach);
    bb.transform(
        &Axis2Placement::new(
            Point3::new(shift.x, shift.y, shift.z),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ),
        None,
    )?;
    let wall = BSplineSurface::create_linear_sweep(&mut bb, normal * (2.0 * reach))?;
    Ok(Surface::from(wall))
}

/// The rail curves of B1 and B2 on T and on their walls (F1, F2), with their rails'
/// indices.
pub struct Rails {
    pub on_t: [Curve; 2],
    pub on_wall: [Curve; 2],
    /// Each rail on T's fillet geometry and side, where a failure of its curve is reported.
    pub t_at: [RailAt; 2],
    /// Each rail on its wall's fillet geometry and side.
    pub wall_at: [RailAt; 2],
}

/// A rail's fillet geometry and side ([`SolverFailure::RailNotBSpline`]).
#[derive(Clone, Copy)]
pub struct RailAt {
    pub fillet_geom: FilletGeomId,
    pub side: usize,
}

/// Rail `at` has no B-spline form for the corner's exact algebra: the caller's fillet
/// geometry ([`SolverFailure::RailNotBSpline`], with the curve's kind), at blend edge use
/// `entity`; status `SM_ERR_NULL_POINTER`, the site's.
#[track_caller]
pub fn rail_not_bspline(op: &'static str, at: RailAt, rail: &Curve, entity: EntityRef) -> SolidError {
    solver_input(
        op,
        SolverFailure::RailNotBSpline {
            fillet_geom: at.fillet_geom,
            side: at.side,
            kind: rail.type_string(),
        },
        Some(entity),
    )
}

/// T's plane (`s`, T's surface): its unit normal.
pub fn plane_normal(k: &Kernel, s: &Surface, tol: f64, op: &'static str) -> Result<Vec3> {
    let planar = s.is_planar(k, tol)?;
    if !planar.is_planar {
        return Err(corner_unbuildable(op, CornerStep::CommonFaceNotPlanar));
    }
    planar.normal.unitize()
}

/// A side's unit tangent direction at its start (`t - p t_w`, `p` of weight 1).
pub fn start_dir(c: &Crv) -> Result<Vec3> {
    let t = algebra::crv_deriv_at(c, 0.0, 1)?;
    let p = algebra::eval(c, 0.0)?;
    Ok(Vec3::new(
        t[0] - p[0] * t[3],
        t[1] - p[1] * t[3],
        t[2] - p[2] * t[3],
    ))
}

/// The normal of face `face`'s surface at its point nearest `pnt` (`GlobalPointSolve` at
/// `SmZoneTol3d(tol)`, its fast drop's solutions tested on the face as the face-owned
/// surface's trimmed cache does; `EvaluateNormal(uv, TRUE, TRUE)`).
pub fn normal_at(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
    pnt: Point3,
    tol: f64,
    op: &'static str,
) -> Result<Vec3> {
    let surface = b
        .face(face)?
        .surface
        .clone()
        .ok_or_else(|| face_without_surface(op, face))?;
    let dom = surface.natural_uv_domain_with_nurb(k)?;
    let mut test_on: Option<bool> = None;
    let mut classify = |k: &Kernel, uv: Point2, src_tol: f64| -> Result<bool> {
        crate::intersect::point_class::live_face_fast_drop_test(
            k,
            b,
            face,
            &mut test_on,
            uv,
            src_tol,
        )
    };
    let sols = surface.global_point_solve_face_tested::<MxObject>(
        k,
        Some(MxObject::Surface(dom)),
        &dom,
        SolverOperation::Minimize,
        pnt,
        crate::geom::tol::zone_tol3d(k, tol),
        None,
        SolutionRequested::Single,
        Some(&mut classify),
    )?;
    let sol = sols
        .get(0)
        .ok_or_else(|| unbuildable(op, MixedStep::NoFootOnWallFace))?;
    surface.evaluate_normal(
        k,
        Point2::new(sol.start.param(0)?, sol.start.param(1)?),
        KnotSide::Left,
        KnotSide::Left,
    )
}
