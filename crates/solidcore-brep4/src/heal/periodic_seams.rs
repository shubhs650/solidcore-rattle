// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Certified healing of periodic-surface seam defects (`SmFace::Test #36` near-miss,
//! `SmFace::Test #29` crossed, `SmFace::Test #31` missing, and `SmVertexuse::Test #5`
//! sector missing seam) without growing any vertex, edge, or face tolerance.
//!
//! For each face whose periodic surface fails a seam or vertex-sector check:
//! 1. **Partial periodic faces** (leaving a clear angular or parametric gap outside the face):
//!    rotates an analytic surface's reference frame (or tube start on a torus) or reseams a
//!    closed B-spline surface to place the seam at the middle of the widest clear gap away from
//!    all non-seam boundary edges and vertices. If no 4-quarter rotation leaves enough clearance
//!    on a partial analytic surface, rebuilds the analytic surface on an open NURBS form
//!    (`eval::form::surface_on_own_arcs`) with no seam at all.
//! 2. **Full-period faces** (wrapping a whole turn):
//!    - If an existing seam edge is slightly misaligned from the surface seam, aligns the surface
//!      frame onto the seam edge.
//!    - If a seam edge is missing or near-missed by another feature, moves the seam to the widest
//!      vertex/feature-free parameter gap (relocating an existing seam edge if needed) and splits
//!      the boundary edges and face cleanly at the new seam.
//!
//! Every candidate edit is applied to a B-rep copy first, verified against tolerance non-growth,
//! seam checks, vertex-sector checks, edge-face gaps, trim jumps, and loop nesting/disjointness,
//! and only then committed to the target B-rep.
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};

use crate::curve::curve::{Curve, CurveKind};
use crate::error::EntityRef;
use crate::error::{ignored, Result};
use crate::eval::form;
use crate::eval::geometry::{Frame, Surface as RecordSurface};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::heal::face_props::LoopObject;
use crate::kernel::Kernel;
use crate::math::{det, EFF_ZERO};
use crate::nurbs::b_spline_curve::p3::assert_no_periodic_jump_of;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::query::face::p2::CurveOnClassifyCache;
use crate::surface::cone::Cone;
use crate::surface::face_surface::face_surface;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::procedural_blend::BlendRef;
use crate::surface::procedural_sweep::DefinitionRef;
use crate::surface::sphere::{Sphere, SphereOptions};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::brep::p1::HealLoopHandle;
use crate::topology::brep::p2::{self as brep_p2, OldSurface};
use crate::topology::brep::p3::{brep_copy_mapped, edit_brep};
use crate::topology::brep::p4 as brep_p4;
use crate::topology::brep::validation::CheckLevel;
use crate::topology::edge::{self, edge_form, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::assert_tests as face_assert;
use crate::topology::face::p1 as fp1;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::face::p4 as fp4;
use crate::topology::face::p4::HasSeamProblemOptions;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::{
    vertexuse as tvu, Brep, EdgeId, EdgeuseId, FaceId, NamingScheme, VertexId, VertexuseId,
};

pub const OP: &str = "heal::periodic_seams";

/// Maximum number of candidate gap midpoints tried per direction on a face.
const MAX_GAP_CANDIDATES: usize = 4;

/// Minimum curve samples per non-seam edge when bounding its periodic parameter footprint.
const MIN_EDGE_SAMPLES: usize = 64;

/// How a periodic-seam defect on a face was repaired.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeamHealKind {
    /// Rotated/reseamed the periodic surface away from non-seam boundary edges/vertices.
    MovedSeam,
    /// Rebuilt a partial analytic face on an open NURBS form with no periodic seam.
    OpenedAnalytic,
    /// Relocated the seam and/or split boundary edges and face to insert a clean seam edge.
    SplitAtSeam,
}

/// A face repaired by [`heal_periodic_seams`].
#[derive(Debug, Clone, PartialEq)]
pub struct HealedSeamFace {
    /// Face that was repaired (its original id on the input B-rep).
    pub face: FaceId,
    /// Periodic direction(s) repaired (`U`, `V`, or `Both`).
    pub direction: SurfParamType,
    /// Strategy used.
    pub kind: SeamHealKind,
}

/// Why a failing periodic face could not be repaired safely.
#[derive(Debug, Clone, PartialEq)]
pub enum SeamRefusal {
    /// Surface kind or procedural definition cannot be safely re-seamed.
    UnsupportedSurface,
    /// No candidate seam placement cleared all boundary edges, vertices, and checks.
    NoClearPlacement,
    /// Candidate repair failed validation or grew a local tolerance.
    ValidationFailed(String),
}

/// Summary of [`heal_periodic_seams`] edits and refusals.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PeriodicSeamHealed {
    /// Faces whose periodic seam defects were repaired.
    pub healed_faces: Vec<HealedSeamFace>,
    /// Faces newly created when splitting a full-period face at a seam: `(new_face, source_face)`.
    pub created_faces: Vec<(FaceId, FaceId)>,
    /// Faces with seam defects that could not be repaired without breaking invariants.
    pub refused_faces: Vec<(FaceId, SeamRefusal)>,
}

/// Captured entity tolerances before editing, to prove zero tolerance growth.
pub struct ToleranceSnapshot {
    faces: Vec<(FaceId, f64)>,
    edges: Vec<(EdgeId, f64)>,
    vertices: Vec<(VertexId, f64)>,
    max_existing: f64,
}

impl ToleranceSnapshot {
    pub fn capture(b: &Brep) -> Result<Self> {
        let mut max_existing = b.tolerance();
        let mut faces = Vec::new();
        for &f in b.face_list() {
            let t = b.face(f)?.tolerance;
            max_existing = max_existing.max(t);
            faces.push((f, t));
        }
        let mut edges = Vec::new();
        for &e in b.edge_list() {
            let t = b.edge(e)?.tolerance;
            max_existing = max_existing.max(t);
            edges.push((e, t));
        }
        let mut vertices = Vec::new();
        for &v in b.vertex_list() {
            let t = b.vertex(v)?.tolerance;
            max_existing = max_existing.max(t);
            vertices.push((v, t));
        }
        Ok(Self {
            faces,
            edges,
            vertices,
            max_existing,
        })
    }

    /// Checks on `cand` (mapped via `map` from the B-rep `self` was captured on) that no
    /// surviving tolerance grew and no newly added entity exceeds `max_existing`.
    pub fn verify_mapped(
        &self,
        cand: &Brep,
        map: &CopyBrepMap<EntityRef>,
        deleted_edge: Option<EdgeId>,
    ) -> bool {
        let mut checked_faces = BTreeSet::new();
        for &(f, before) in &self.faces {
            if let Ok(Some(EntityRef::Face(cf))) = map.get_at(Some(EntityRef::Face(f))) {
                checked_faces.insert(cf);
                let Ok(rec) = cand.face(cf) else { return false };
                if rec.tolerance > before || rec.tolerance.is_nan() {
                    return false;
                }
            }
        }
        for &cf in cand.face_list() {
            if !checked_faces.contains(&cf) {
                let Ok(rec) = cand.face(cf) else { return false };
                if rec.tolerance > self.max_existing || rec.tolerance.is_nan() {
                    return false;
                }
            }
        }

        let mut checked_edges = BTreeSet::new();
        for &(e, before) in &self.edges {
            if let Ok(Some(EntityRef::Edge(ce))) = map.get_at(Some(EntityRef::Edge(e))) {
                if deleted_edge == Some(ce) && cand.edge(ce).is_err() {
                    continue;
                }
                checked_edges.insert(ce);
                let Ok(rec) = cand.edge(ce) else { return false };
                if rec.tolerance > before || rec.tolerance.is_nan() {
                    return false;
                }
            }
        }
        for &ce in cand.edge_list() {
            if !checked_edges.contains(&ce) {
                let Ok(rec) = cand.edge(ce) else { return false };
                if rec.tolerance > self.max_existing || rec.tolerance.is_nan() {
                    return false;
                }
            }
        }

        let mut checked_vertices = BTreeSet::new();
        for &(v, before) in &self.vertices {
            if let Ok(Some(EntityRef::Vertex(cv))) = map.get_at(Some(EntityRef::Vertex(v))) {
                checked_vertices.insert(cv);
                let Ok(rec) = cand.vertex(cv) else {
                    return false;
                };
                if rec.tolerance > before || rec.tolerance.is_nan() {
                    return false;
                }
            }
        }
        for &cv in cand.vertex_list() {
            if !checked_vertices.contains(&cv) {
                let Ok(rec) = cand.vertex(cv) else {
                    return false;
                };
                if rec.tolerance > self.max_existing || rec.tolerance.is_nan() {
                    return false;
                }
            }
        }

        true
    }
}

/// Whether edge `e` runs along a seam of face `f`'s surface: in a periodic direction of the
/// surface, every point sampled along the edge's trim on `f` lies within a hundredth of the
/// period of the seam. Only such an edge can leave the face a seam problem that
/// [`move_seams_of`] repairs (#4280); an edge that crosses the seam, as a hole's circle crosses a
/// cylinder's, leaves none of its own. This reads the trims and asks nothing of the checks, so a
/// boolean runs them only on the faces where they can find something.
///
/// # Errors
/// A face or edge that is gone; the surface's domain.
pub fn runs_along_seam(k: &Kernel, b: &Brep, e: EdgeId, f: FaceId) -> Result<bool> {
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(false);
    };
    if matches!(surface.kind(), SurfaceKind::Plane(_)) {
        return Ok(false);
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    for dir in [SurfParamType::U, SurfParamType::V] {
        if !surface.is_periodic(k, &domain, dir)? {
            continue;
        }
        let (p_min, p_max) = dir_bounds(&domain, dir);
        let period = (p_max - p_min).abs();
        if !(period.is_finite() && period > 0.0) {
            continue;
        }
        let near = 0.01 * period;
        for &eu in &b.edge(e)?.edgeuses {
            if eu1::face(b, eu)? != Some(f) {
                continue;
            }
            let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 else {
                continue;
            };
            let ivl = trim.natural_interval();
            let along = (0..=4).all(|s| {
                let t = ivl.min() + (ivl.max() - ivl.min()) * (f64::from(s) / 4.0);
                trim.evaluate_point(k, t).is_ok_and(|pt| {
                    let c = if dir == SurfParamType::U { pt.x } else { pt.y };
                    let d = (c - p_min).rem_euclid(period);
                    d <= near || period - d <= near
                })
            });
            if along {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Which repairs [`heal_seams_of`] may make.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Plans {
    /// Every repair [`build_candidate_plans`] offers.
    All,
    /// Only a seam moved off the boundary ([`SeamHealKind::MovedSeam`]): no topology change.
    MoveOnly,
}

pub fn face_vertexuses_missing_seam(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    detect_snap: &mut Option<Brep>,
) -> Result<(bool, bool)> {
    let vus = face_vertexuses(b, f)?;
    if vus.is_empty() {
        return Ok((false, false));
    }
    let snap = detect_snap.get_or_insert_with(|| b.clone_sharing_surface_caches());
    let mut points = tvu::UvPoints::default();
    let mut u = false;
    let mut v = false;
    for vu in vus {
        if let Some(m) = ignored(tvu::is_sector_missing_seam_with(
            k,
            snap,
            vu,
            true,
            &mut points,
        ))? {
            u |= m.u;
            v |= m.v;
            if u && v {
                break;
            }
        }
    }
    Ok((u, v))
}

pub fn face_vertexuses(b: &Brep, f: FaceId) -> Result<Vec<VertexuseId>> {
    let mut vus = Vec::new();
    let Some(fu) = fp2::upward_faceuse(b, f)? else {
        return Ok(vus);
    };
    for lu in b.faceuse(fu)?.loopuses.clone() {
        let loopuse = b.loopuse(lu)?;
        if let crate::topology::LoopuseStart::Vertexuse(Some(vu)) = loopuse.start {
            vus.push(vu);
            continue;
        }
        for eu in eu1::loopuse_edgeuses(b, lu)? {
            if let Some(vu) = eu1::vertexuse(b, eu)? {
                vus.push(vu);
            }
        }
    }
    Ok(vus)
}

pub fn has_dir(sp: SurfParamType, dir: SurfParamType) -> bool {
    sp == dir || sp == SurfParamType::Both
}

pub const fn sp_opt(u: bool, v: bool) -> Option<SurfParamType> {
    match (u, v) {
        (true, true) => Some(SurfParamType::Both),
        (true, false) => Some(SurfParamType::U),
        (false, true) => Some(SurfParamType::V),
        (false, false) => None,
    }
}

pub fn can_edit_surface(surface: Option<&Surface>) -> bool {
    let Some(s) = surface else { return false };
    if let Some(def) = s.procedural_definition() {
        // Only exact analytic rounds (set-based definitions) can be safely re-framed.
        if !matches!(def, DefinitionRef::Blend(BlendRef::Exact { .. })) {
            return false;
        }
    }
    matches!(
        s.kind(),
        SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::BSpline(_)
            | SurfaceKind::SurfOfRevolution(_)
    )
}

/// Candidate action verified on a copy before applying to the target `Brep`.
#[derive(Clone)]
pub enum PlanStep {
    /// Replace surface with a rotated analytic or reseamed `BSpline` surface, then rebuild trims.
    ReplaceSurface(Surface),
    /// Split edges & face cleanly at the existing surface seam without rotating the surface.
    SplitAtSeam,
    /// Replace surface with a rotated/reseamed surface, rebuild trims, then split edges & face at seam.
    ReplaceAndSplit(Surface),
    /// Delete an existing misaligned/interfering seam edge, replace surface, rebuild trims, then split at seam.
    DeleteSeamReplaceAndSplit(EdgeId, Surface),
}

pub fn map_plan_step(step: &PlanStep, map: &CopyBrepMap<EntityRef>) -> Result<Option<PlanStep>> {
    Ok(match step {
        PlanStep::ReplaceSurface(s) => Some(PlanStep::ReplaceSurface(s.clone())),
        PlanStep::SplitAtSeam => Some(PlanStep::SplitAtSeam),
        PlanStep::ReplaceAndSplit(s) => Some(PlanStep::ReplaceAndSplit(s.clone())),
        PlanStep::DeleteSeamReplaceAndSplit(e, s) => {
            let Some(EntityRef::Edge(ce)) = map.get_at(Some(EntityRef::Edge(*e)))? else {
                return Ok(None);
            };
            Some(PlanStep::DeleteSeamReplaceAndSplit(ce, s.clone()))
        }
    })
}

pub fn replace_surface_and_trims(
    k: &Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
    new_surface: Surface,
) -> Result<()> {
    let this = (env.key_of)(EntityRef::Face(f));
    k.with_held_trim_raise_ref(|k| {
        let prev_refit = k.caches.refit_raising_trims.replace(true);
        let res = (|| -> Result<()> {
            brep_p2::replace_surface(k, b, env, f, new_surface, this, OldSurface::Delete, false)?;
            fp3::create_uv_trim_curves_notified(k, b, f, false, None, Some(env))?;
            Ok(())
        })();
        k.caches.refit_raising_trims.set(prev_refit);
        res
    })
}

pub fn face_missing_any_trim(b: &Brep, f: FaceId) -> Result<bool> {
    let Some(fu) = fp2::upward_faceuse(b, f)? else {
        return Ok(false);
    };
    for lu in &b.faceuse(fu)?.loopuses {
        if matches!(
            b.loopuse(*lu)?.start,
            crate::topology::LoopuseStart::Vertexuse(_)
        ) {
            continue;
        }
        for eu in eu1::loopuse_edgeuses(b, *lu)? {
            if eu1::uv_trim_curve(b, eu)?.0.is_none() {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

pub type FailureKey = (i64, u64, u64);

pub fn trim_hull_within_domain(
    trim: &Curve,
    domain: &Extent2d,
    closed_u: bool,
    closed_v: bool,
) -> Result<bool> {
    if closed_u && closed_v {
        return Ok(true);
    }
    let base = match trim.kind() {
        CurveKind::BSpline(c) => std::borrow::Cow::Borrowed(c),
        CurveKind::Line(c) => c.base_with_nurb()?,
        CurveKind::Ellipse(c) => std::borrow::Cow::Borrowed(c.base()),
        CurveKind::Parabola(c) => std::borrow::Cow::Borrowed(c.base()),
        CurveKind::Hyperbola(c) => std::borrow::Cow::Borrowed(c.base()),
        _ => return Ok(false),
    };
    if base.dim() != 2 {
        return Ok(false);
    }
    let cpts = base.nurb_ref()?.cpts();
    if cpts.is_empty() {
        return Ok(false);
    }
    let u_ivl = domain.u_interval();
    let v_ivl = domain.v_interval();
    let (u_min, u_max) = (u_ivl.min(), u_ivl.max());
    let (v_min, v_max) = (v_ivl.min(), v_ivl.max());
    let round = gamma(4);
    for p in cpts {
        if !p.x.is_finite() || !p.y.is_finite() {
            return Ok(false);
        }
        let (ux_lo, ux_hi, vy_lo, vy_hi) = if p.w == NOW {
            (p.x, p.x, p.y, p.y)
        } else {
            if !(p.w > 0.0 && p.w.is_finite()) {
                return Ok(false);
            }
            let u = p.x / p.w;
            let v = p.y / p.w;
            let eu = round * u.abs();
            let ev = round * v.abs();
            (u - eu, u + eu, v - ev, v + ev)
        };
        if !closed_u && (ux_lo < u_min || ux_hi > u_max) {
            return Ok(false);
        }
        if !closed_v && (vy_lo < v_min || vy_hi > v_max) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Builds prioritized candidate repair steps for `(f, dir)`.
pub fn build_candidate_plans(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    dir: SurfParamType,
) -> Result<Vec<(SeamHealKind, PlanStep)>> {
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(Vec::new());
    };
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    if !surface.is_periodic(k, &domain, dir)? {
        return Ok(Vec::new());
    }

    let edges = fp4::edges(b, f, None, false, None)?;
    let mut seam_edges = Vec::new();
    let mut non_seam_edges = Vec::new();
    for &e in &edges {
        if edge::face_on_both_sides(b, e, f)? {
            seam_edges.push(e);
        } else {
            non_seam_edges.push(e);
        }
    }
    let seam_in_dir = find_seam_edge_in_dir(k, b, f, surface, &seam_edges, dir, &domain)?;
    let can_reframe = can_reframe_in_dir(surface, dir)?;

    let mut out = Vec::new();

    // Case 1: An existing seam edge lies on `dir`.
    if let Some(seam_e) = seam_in_dir {
        if !can_reframe {
            return Ok(out);
        }
        // 1a. Try aligning the surface's seam parameter onto `seam_e` itself (fixes slightly
        // misaligned seam edges without changing topology).
        if let Some(p_seam) = seam_edge_param(k, b, surface, seam_e, dir, &domain)? {
            if let Some(rotated) = reframe_surface_to(k, b, f, surface, dir, p_seam)? {
                out.push((SeamHealKind::MovedSeam, PlanStep::ReplaceSurface(rotated)));
            }
        }
        // 1b. If another boundary edge/vertex near-misses `seam_e`, try deleting `seam_e`,
        // moving the seam to the widest clear gap, and splitting cleanly there.
        let (_, vertex_gaps) = boundary_gaps_both(k, b, f, surface, &non_seam_edges, dir, &domain)?;
        for (_, mid) in vertex_gaps.into_iter().take(MAX_GAP_CANDIDATES) {
            if let Some(rotated) = reframe_surface_to(k, b, f, surface, dir, mid)? {
                out.push((
                    SeamHealKind::SplitAtSeam,
                    PlanStep::DeleteSeamReplaceAndSplit(seam_e, rotated),
                ));
            }
        }
        return Ok(out);
    }

    if !can_reframe {
        // Without a reframable surface in `dir`, only splitting at the existing seam can apply.
        out.push((SeamHealKind::SplitAtSeam, PlanStep::SplitAtSeam));
        return Ok(out);
    }

    // Compute full-edge gaps (for Cases 2 & 3) and vertex/narrow-feature gaps (for Case 4)
    // in a single pass over the boundary edges and vertices.
    let (edge_gaps, split_gaps) =
        boundary_gaps_both(k, b, f, surface, &non_seam_edges, dir, &domain)?;

    // Case 2: No seam edge in `dir` — try moving the seam outside the face into the widest
    // clear gap of all non-seam edges and vertices.
    for &(_, mid) in edge_gaps.iter().take(MAX_GAP_CANDIDATES) {
        if let Some(rotated) = reframe_surface_to(k, b, f, surface, dir, mid)? {
            out.push((SeamHealKind::MovedSeam, PlanStep::ReplaceSurface(rotated)));
        }
    }

    // Case 3: For a partial analytic face where any 4-quarter periodic form still leaves a boundary
    // near the seam (e.g., > 350° sweep at coarse tolerance), rebuild on an open NURBS form with
    // `eval::form::surface_on_own_arcs` so the surface is no longer periodic in `dir`.
    if let Some((best_width, best_mid)) = edge_gaps.first().copied() {
        if let Some(open) = open_analytic_surface(k, b, f, surface, dir, best_mid, best_width)? {
            out.push((SeamHealKind::OpenedAnalytic, PlanStep::ReplaceSurface(open)));
        }
    }

    // Case 4: Full-period face missing a seam edge — try splitting at the existing seam first,
    // then rotating to the widest vertex/feature-free gap and splitting cleanly there.
    out.push((SeamHealKind::SplitAtSeam, PlanStep::SplitAtSeam));
    for (_, mid) in split_gaps.into_iter().take(MAX_GAP_CANDIDATES) {
        if let Some(rotated) = reframe_surface_to(k, b, f, surface, dir, mid)? {
            out.push((
                SeamHealKind::SplitAtSeam,
                PlanStep::ReplaceAndSplit(rotated),
            ));
        }
    }

    Ok(out)
}

pub fn find_seam_edge_in_dir(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    surface: &Surface,
    seam_edges: &[EdgeId],
    dir: SurfParamType,
    domain: &Extent2d,
) -> Result<Option<EdgeId>> {
    if seam_edges.is_empty() {
        return Ok(None);
    }
    let (p_min, p_max) = dir_bounds(domain, dir);
    for &e in seam_edges {
        let mut on_min = false;
        let mut on_max = false;
        for &eu in &b.edge(e)?.edgeuses {
            if eu1::face(b, eu)? != Some(f) {
                continue;
            }
            if let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 {
                let ivl = trim.natural_interval();
                if let Ok(mid) = trim.evaluate_point(k, 0.5 * (ivl.min() + ivl.max())) {
                    let c = if dir == SurfParamType::U {
                        mid.x
                    } else {
                        mid.y
                    };
                    if (c - p_min).abs() < 1e-3 * (p_max - p_min).abs().max(1.0) {
                        on_min = true;
                    }
                    if (c - p_max).abs() < 1e-3 * (p_max - p_min).abs().max(1.0) {
                        on_max = true;
                    }
                }
            }
        }
        if on_min && on_max {
            return Ok(Some(e));
        }
    }

    // A seam edge misaligned from `[p_min, p_max]` still has both uses on `f` running along
    // the non-`dir` coordinate with nearly constant `dir` parameter.
    let other_dir = if dir == SurfParamType::U {
        SurfParamType::V
    } else {
        SurfParamType::U
    };
    if !surface.is_periodic(k, domain, other_dir)? {
        return Ok(seam_edges.first().copied());
    }

    let (o_min, o_max) = dir_bounds(domain, other_dir);
    let dir_len = (p_max - p_min).abs().max(1.0);
    let other_len = (o_max - o_min).abs().max(1.0);
    for &e in seam_edges {
        let mut dir_lo = f64::INFINITY;
        let mut dir_hi = f64::NEG_INFINITY;
        let mut other_lo = f64::INFINITY;
        let mut other_hi = f64::NEG_INFINITY;
        for &eu in &b.edge(e)?.edgeuses {
            if eu1::face(b, eu)? != Some(f) {
                continue;
            }
            if let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 {
                let ivl = trim.natural_interval();
                for s in 0..=4 {
                    let t = ivl.min() + (ivl.max() - ivl.min()) * (f64::from(s) / 4.0);
                    if let Ok(pt) = trim.evaluate_point(k, t) {
                        let (c_dir, c_other) = if dir == SurfParamType::U {
                            (pt.x, pt.y)
                        } else {
                            (pt.y, pt.x)
                        };
                        dir_lo = dir_lo.min(c_dir);
                        dir_hi = dir_hi.max(c_dir);
                        other_lo = other_lo.min(c_other);
                        other_hi = other_hi.max(c_other);
                    }
                }
            }
        }
        let norm_dir_span = (dir_hi - dir_lo) / dir_len;
        let norm_other_span = (other_hi - other_lo) / other_len;
        if norm_other_span > 2.0 * norm_dir_span + 0.05 {
            return Ok(Some(e));
        }
    }

    Ok(None)
}

fn dir_bounds(domain: &Extent2d, dir: SurfParamType) -> (f64, f64) {
    if dir == SurfParamType::U {
        (domain.u_min(), domain.u_max())
    } else {
        (domain.v_min(), domain.v_max())
    }
}

/// Parameter representation for computing boundary gaps in `dir`:
/// either an analytic angle in radians `(0..TAU)` or a surface parameter in `[p_min, p_max)`.
enum ParamSpace {
    Azimuth {
        origin: Point3,
        x: Vec3,
        y: Vec3,
    },
    TorusTube {
        origin: Point3,
        x: Vec3,
        y: Vec3,
        z: Vec3,
        major: f64,
        minor: f64,
    },
    SurfaceParam {
        p_min: f64,
        period: f64,
    },
}

impl ParamSpace {
    fn of(surface: &Surface, dir: SurfParamType, domain: &Extent2d) -> Option<Self> {
        match surface.kind() {
            SurfaceKind::Cone(c) => {
                let angle_dir = if c.rev.swap_uv {
                    SurfParamType::V
                } else {
                    SurfParamType::U
                };
                if dir != angle_dir {
                    return None;
                }
                let (origin, x, y) = c.rev.position.canonical();
                Some(Self::Azimuth { origin, x, y })
            }
            SurfaceKind::Sphere(s) => {
                let angle_dir = if s.base.swap_uv {
                    SurfParamType::V
                } else {
                    SurfParamType::U
                };
                if dir != angle_dir {
                    return None;
                }
                let (origin, x, y) = s.base.position.canonical();
                Some(Self::Azimuth { origin, x, y })
            }
            SurfaceKind::Torus(t) => {
                let sweep_dir = if t.base.swap_uv {
                    SurfParamType::V
                } else {
                    SurfParamType::U
                };
                let (origin, x, y) = t.base.position.canonical();
                if dir == sweep_dir {
                    Some(Self::Azimuth { origin, x, y })
                } else {
                    Some(Self::TorusTube {
                        origin,
                        x,
                        y,
                        z: x.cross(y),
                        major: t.major_radius,
                        minor: t.minor_radius,
                    })
                }
            }
            _ => {
                let (p_min, p_max) = dir_bounds(domain, dir);
                let period = p_max - p_min;
                (period > 0.0 && period.is_finite()).then_some(Self::SurfaceParam { p_min, period })
            }
        }
    }

    fn period(&self) -> f64 {
        match self {
            Self::Azimuth { .. } | Self::TorusTube { .. } => TAU,
            Self::SurfaceParam { period, .. } => *period,
        }
    }

    fn start(&self) -> f64 {
        match self {
            Self::Azimuth { .. } | Self::TorusTube { .. } => 0.0,
            Self::SurfaceParam { p_min, .. } => *p_min,
        }
    }

    /// Projects `point` into `(param, local_pad_in_param, resolved_uv)`, or `None` at a pole/axis.
    /// For `SurfaceParam`, accepts an optional UV trim hint (verified against `point` within
    /// `reach_tol`) and falls back to `drop_point` seeded with `guess_uv` so consecutive samples
    /// along an edge converge locally instead of restarting the global solver on every point.
    #[allow(clippy::too_many_arguments)]
    fn project_point(
        &self,
        k: &Kernel,
        surface: &Surface,
        domain: &Extent2d,
        dir: SurfParamType,
        point: Point3,
        reach_tol: f64,
        trim_uv: Option<Point2>,
        guess_uv: Option<Point2>,
    ) -> Result<Option<(f64, f64, Option<Point2>)>> {
        match *self {
            Self::Azimuth { origin, x, y, .. } => {
                let d = point - origin;
                let dx = d.dot(x);
                let dy = d.dot(y);
                let r = det::hypot(dx, dy);
                if !(r > 1e-9 && r.is_finite()) {
                    return Ok(None);
                }
                let a = det::atan2(dy, dx).rem_euclid(TAU);
                let pad = (reach_tol / r).min(PI);
                Ok(Some((a, pad, None)))
            }
            Self::TorusTube {
                origin,
                x,
                y,
                z,
                major,
                minor,
            } => {
                let d = point - origin;
                let r_xy = det::hypot(d.dot(x), d.dot(y));
                let dz = d.dot(z);
                let a = det::atan2(dz, r_xy - major).rem_euclid(TAU);
                let pad = if minor > 1e-9 {
                    (reach_tol / minor).min(PI)
                } else {
                    PI
                };
                Ok(Some((a, pad, None)))
            }
            Self::SurfaceParam { .. } => {
                let uv = if let Some(hint) = trim_uv {
                    let check_tol = reach_tol.max(1e-6);
                    match surface.evaluate_point(k, hint) {
                        Ok(s_pt) if (s_pt - point).length_squared() <= check_tol * check_tol => {
                            hint
                        }
                        _ => {
                            let opts = crate::surface::surface::p5::DropPointOptions {
                                guess_uv: guess_uv.or(Some(hint)),
                                ..Default::default()
                            };
                            surface
                                .drop_point::<crate::surface::surface::p4::NoObject>(
                                    k, point, domain, &opts,
                                )?
                                .result_uv
                        }
                    }
                } else {
                    let opts = crate::surface::surface::p5::DropPointOptions {
                        guess_uv,
                        ..Default::default()
                    };
                    surface
                        .drop_point::<crate::surface::surface::p4::NoObject>(
                            k, point, domain, &opts,
                        )?
                        .result_uv
                };
                let (_, du, dv) = surface.evaluate_1st_derivatives(k, uv, true, true)?;
                let speed = if dir == SurfParamType::U {
                    du.length()
                } else {
                    dv.length()
                };
                let p = if dir == SurfParamType::U { uv.x } else { uv.y };
                let pad = if speed > 1e-9 && speed.is_finite() {
                    (reach_tol / speed).min(0.5 * self.period())
                } else {
                    0.0
                };
                Ok(Some((p, pad, Some(uv))))
            }
        }
    }
}

/// Whether `reframe_surface_to` (or `open_analytic_surface`) can ever produce a candidate for
/// `(surface, dir)`. Checking this before `boundary_gaps_both` avoids hundreds of surface point
/// drops on closed splines whose seam rows do not close bit-for-bit.
fn can_reframe_in_dir(surface: &Surface, dir: SurfParamType) -> Result<bool> {
    match surface.kind() {
        SurfaceKind::Cone(cone) => {
            let angle_dir = if cone.rev.swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            Ok(dir == angle_dir)
        }
        SurfaceKind::Sphere(sphere) => {
            let angle_dir = if sphere.base.swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            Ok(dir == angle_dir)
        }
        SurfaceKind::Torus(_) => Ok(true),
        SurfaceKind::BSpline(bs) => bs.closes_within(dir, 0.0),
        SurfaceKind::SurfOfRevolution(rev) => rev.base().closes_within(dir, 0.0),
        _ => Ok(false),
    }
}

/// Returns the single UV trim curve of non-seam edge `e` on face `f`, if available.
fn edge_uv_trim_on_face(b: &Brep, e: EdgeId, f: FaceId) -> Result<Option<&Curve>> {
    let mut found: Option<(&Curve, EdgeuseId)> = None;
    for &eu in &b.edge(e)?.edgeuses {
        if eu1::face(b, eu)? != Some(f) {
            continue;
        }
        if let (Some(trim), Some(holder)) = eu1::uv_trim_curve(b, eu)? {
            match found {
                Some((_, first)) if first != holder => return Ok(None),
                Some(_) => {}
                None => found = Some((trim, holder)),
            }
        }
    }
    Ok(found.map(|(trim, _)| trim))
}

fn seam_edge_param(
    k: &Kernel,
    b: &Brep,
    surface: &Surface,
    seam_e: EdgeId,
    dir: SurfParamType,
    domain: &Extent2d,
) -> Result<Option<f64>> {
    let Some(space) = ParamSpace::of(surface, dir, domain) else {
        return Ok(None);
    };
    let edge = b.edge(seam_e)?;
    let Some(curve) = edge.curve.as_ref() else {
        return Ok(None);
    };
    let mid_t = 0.5 * (edge.interval.min() + edge.interval.max());
    let pt = curve.evaluate_point(k, mid_t)?;
    Ok(space
        .project_point(k, surface, domain, dir, pt, 0.0, None, None)?
        .map(|(p, _, _)| p))
}

/// Computes both `(all_edge_gaps, narrow_and_vertex_gaps)` in `space` sorted widest-first in a
/// single pass over `edges` and vertices of `f`.
/// - `all_edge_gaps`: excludes every edge and vertex (for moving a seam clear of a partial face).
/// - `narrow_and_vertex_gaps`: excludes vertices and narrow edges (`span < 0.25 * period`) so a
///   seam-splitting candidate can still cross full-wrap boundary edges away from vertices.
#[allow(clippy::type_complexity)]
fn boundary_gaps_both(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    surface: &Surface,
    edges: &[EdgeId],
    dir: SurfParamType,
    domain: &Extent2d,
) -> Result<(Vec<(f64, f64)>, Vec<(f64, f64)>)> {
    let Some(space) = ParamSpace::of(surface, dir, domain) else {
        return Ok((Vec::new(), Vec::new()));
    };
    let period = space.period();
    let start = space.start();
    let face_tol = b.face(f)?.tolerance;
    let mut all_spans: Vec<[f64; 2]> = Vec::new();
    let mut narrow_spans: Vec<[f64; 2]> = Vec::new();
    let is_surface_param = matches!(space, ParamSpace::SurfaceParam { .. });
    let mut vertex_uvs: BTreeMap<VertexId, Point2> = BTreeMap::new();

    for &e in edges {
        let edge = b.edge(e)?;
        let Some(curve) = edge.curve.as_ref() else {
            continue;
        };
        let (v0, v1) = edge::start_end_vertices(b, e)?;
        let v_tol = [v0, v1]
            .into_iter()
            .flatten()
            .filter_map(|v| b.vertex(v).ok().map(|r| r.tolerance))
            .fold(0.0_f64, f64::max);
        let reach_tol = (face_tol + edge.tolerance.max(v_tol)).max(1e-6) * 1.1;

        let samples = curve_sample_count(curve);
        let (t0, t1) = (edge.interval.min(), edge.interval.max());
        let trim_info = if is_surface_param {
            edge_uv_trim_on_face(b, e, f)?.and_then(|trim| {
                let ivl = trim.natural_interval();
                let (u0, u1) = (ivl.min(), ivl.max());
                if !(u0.is_finite() && u1.is_finite()) {
                    return None;
                }
                let p0 = curve.evaluate_point(k, t0).ok()?;
                let uv0 = trim.evaluate_point(k, u0).ok()?;
                let uv1 = trim.evaluate_point(k, u1).ok()?;
                let s0 = surface.evaluate_point(k, Point2::new(uv0.x, uv0.y)).ok()?;
                let s1 = surface.evaluate_point(k, Point2::new(uv1.x, uv1.y)).ok()?;
                let reversed = (s1 - p0).length_squared() < (s0 - p0).length_squared();
                Some((trim, u0, u1, reversed))
            })
        } else {
            None
        };

        let mut prev: Option<f64> = None;
        let mut prev_uv: Option<Point2> = None;
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        let mut max_pad = 0.0_f64;

        for idx in 0..=samples {
            let frac = idx as f64 / samples as f64;
            let t = t0 + (t1 - t0) * frac;
            let Ok(pt) = curve.evaluate_point(k, t) else {
                continue;
            };
            let trim_uv = trim_info.as_ref().and_then(|&(trim, u0, u1, reversed)| {
                let tf = if reversed { 1.0 - frac } else { frac };
                let ut = u0 + (u1 - u0) * tf;
                let q = trim.evaluate_point(k, ut).ok()?;
                let uv = Point2::new(q.x, q.y);
                (uv.x.is_finite() && uv.y.is_finite()).then_some(uv)
            });
            let Some((p, pad, uv_out)) =
                space.project_point(k, surface, domain, dir, pt, reach_tol, trim_uv, prev_uv)?
            else {
                continue;
            };
            if let Some(uv) = uv_out {
                prev_uv = Some(uv);
                if idx == 0 {
                    if let Some(v) = v0 {
                        vertex_uvs.entry(v).or_insert(uv);
                    }
                } else if idx == samples {
                    if let Some(v) = v1 {
                        vertex_uvs.entry(v).or_insert(uv);
                    }
                }
            }
            let unwrapped = match prev {
                Some(last) => last + wrap_by(p - last, period),
                None => p,
            };
            lo = lo.min(unwrapped);
            hi = hi.max(unwrapped);
            max_pad = max_pad.max(pad);
            prev = Some(unwrapped);
        }

        if lo.is_finite() && hi.is_finite() {
            let span = hi - lo;
            let padded = [lo - max_pad, hi + max_pad];
            all_spans.push(padded);
            if span < 0.25 * period {
                narrow_spans.push(padded);
            }
        }
    }

    // Always exclude every vertex of `f` (including isolated vertex loops).
    for v in fp4::vertices(b, f, None, false, None)? {
        let v_rec = b.vertex(v)?;
        let reach_tol = (face_tol + v_rec.tolerance).max(1e-6) * 1.1;
        let guess = vertex_uvs.get(&v).copied();
        if let Some((p, pad, _)) = space.project_point(
            k,
            surface,
            domain,
            dir,
            v_rec.point,
            reach_tol,
            guess,
            guess,
        )? {
            let padded = [p - pad, p + pad];
            all_spans.push(padded);
            narrow_spans.push(padded);
        }
    }

    Ok((
        gaps_in_period(&all_spans, start, start + period),
        gaps_in_period(&narrow_spans, start, start + period),
    ))
}

fn curve_sample_count(curve: &Curve) -> usize {
    let knots = curve
        .b_spline_base()
        .and_then(|bs| bs.gw_nurb())
        .map_or(0, |n| n.knots().len());
    MIN_EDGE_SAMPLES.max(knots.saturating_mul(8))
}

fn wrap_by(x: f64, period: f64) -> f64 {
    x - (x / period).round() * period
}

/// Returns all uncovered gaps `(width, midpoint)` inside `[a, b)`, sorted widest first.
pub fn gaps_in_period(spans: &[[f64; 2]], a: f64, b: f64) -> Vec<(f64, f64)> {
    let period = b - a;
    if !(period > 0.0 && period.is_finite()) {
        return Vec::new();
    }
    let mut on: Vec<[f64; 2]> = Vec::new();
    for &[lo, hi] in spans {
        if !(lo.is_finite() && hi.is_finite()) {
            continue;
        }
        let width = (hi - lo).max(0.0);
        if !width.is_finite() || width >= period {
            return Vec::new();
        }
        let s = a + (lo.min(hi) - a).rem_euclid(period);
        let e = s + width;
        if !(s.is_finite() && e.is_finite()) {
            return Vec::new();
        }
        if e <= b {
            on.push([s, e]);
        } else {
            on.push([s, b]);
            let wrapped_e = e - period;
            if !wrapped_e.is_finite() {
                return Vec::new();
            }
            on.push([a, wrapped_e]);
        }
    }
    if on.is_empty() {
        return Vec::new();
    }
    on.sort_by(|x, y| x[0].total_cmp(&y[0]));

    let mut merged: Vec<[f64; 2]> = Vec::new();
    for x in on {
        match merged.last_mut() {
            Some(m) if x[0] <= m[1] => m[1] = m[1].max(x[1]),
            _ => merged.push(x),
        }
    }
    let (Some(first), Some(last)) = (merged.first().copied(), merged.last().copied()) else {
        return Vec::new();
    };

    let mut gaps = Vec::new();
    let wrap_w = first[0] + period - last[1];
    if !wrap_w.is_finite() {
        return Vec::new();
    }
    if wrap_w > 1e-9 * period {
        let mid = a + (last[1] + 0.5 * wrap_w - a).rem_euclid(period);
        if !mid.is_finite() {
            return Vec::new();
        }
        gaps.push((wrap_w, mid));
    }
    for w in merged.windows(2) {
        if let [x, y] = w {
            let width = y[0] - x[1];
            if !width.is_finite() {
                return Vec::new();
            }
            if width > 1e-9 * period {
                let mid = a + (x[1] + 0.5 * width - a).rem_euclid(period);
                if !mid.is_finite() {
                    return Vec::new();
                }
                gaps.push((width, mid));
            }
        }
    }
    gaps.sort_by(|x, y| y.0.total_cmp(&x.0));
    gaps
}

/// Rebuilds `surface` with its periodic seam in `dir` placed at `at` (angle in radians for
/// analytic surfaces, or parameter inside `(p_min, p_max)` for splines).
pub fn reframe_surface_to(
    k: &Kernel,
    _b: &Brep,
    _f: FaceId,
    surface: &Surface,
    dir: SurfParamType,
    at: f64,
) -> Result<Option<Surface>> {
    let rebuilt = match surface.kind() {
        SurfaceKind::Cone(cone) => {
            let angle_dir = if cone.rev.swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            if dir != angle_dir {
                return Ok(None);
            }
            let (origin, x, y) = cone.rev.position.canonical();
            let z = x.cross(y);
            let (nx, ny) = rotate_axes(x, y, z, at);
            let mut next = if cone.rev.is_bounded()? {
                let v_ivl = cone.rev.anal_uv_domain.v_interval();
                let height = v_ivl.length();
                if !(height > 0.0 && height.is_finite()) {
                    return Ok(None);
                }
                let new_origin = origin + z * v_ivl.min();
                if cone.is_cylinder_class() {
                    Cone::new_cylinder_bounded(
                        new_origin,
                        nx,
                        ny,
                        cone.base_radius,
                        0.0,
                        360.0,
                        height,
                        cone.rev.swap_uv,
                        cone.inside_out,
                        false,
                    )
                } else {
                    let slope = det::tan(cone.semi_angle_deg.to_radians());
                    let r_bot = cone.base_radius + v_ivl.min() * slope;
                    let r_top = cone.base_radius + v_ivl.max() * slope;
                    Cone::new_bounded(
                        new_origin,
                        nx,
                        ny,
                        r_bot,
                        r_top,
                        0.0,
                        360.0,
                        height,
                        cone.rev.swap_uv,
                        cone.inside_out,
                        false,
                    )
                }
            } else {
                let mut c = Cone::new_unbounded(
                    k,
                    origin,
                    nx,
                    ny,
                    cone.base_radius,
                    cone.semi_angle_deg,
                    cone.rev.swap_uv,
                    cone.inside_out,
                )?;
                c.cylinder = cone.is_cylinder_class();
                c
            };
            next.make_nurb(k)?;
            Some(Surface::from(next))
        }
        SurfaceKind::Sphere(sphere) => {
            let angle_dir = if sphere.base.swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            if dir != angle_dir {
                return Ok(None);
            }
            let (origin, x, y) = sphere.base.position.canonical();
            let z = x.cross(y);
            let (nx, ny) = rotate_axes(x, y, z, at);
            let v_ivl = sphere.base.anal_uv_domain.v_interval();
            let anal = Extent2d::from_bounds(0.0, v_ivl.min(), 360.0, v_ivl.max());
            let mut next = Sphere::new(
                k,
                origin,
                nx,
                ny,
                anal,
                sphere.radius,
                SphereOptions {
                    swap_uv: sphere.base.swap_uv,
                    inside_out: sphere.inside_out,
                    circle_nurb: None,
                },
            )?;
            next.make_nurb(k)?;
            Some(Surface::from(next))
        }
        SurfaceKind::Torus(torus) => {
            let sweep_dir = if torus.base.swap_uv {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            let (origin, x, y) = torus.base.position.canonical();
            let z = x.cross(y);
            let opts = TorusOptions {
                swap_uv: torus.base.swap_uv,
                inside_out: torus.inside_out,
                circle_nurb: None,
            };
            let next = if dir == sweep_dir {
                let (nx, ny) = rotate_axes(x, y, z, at);
                let v_ivl = torus.base.anal_uv_domain.v_interval();
                let anal = Extent2d::from_bounds(0.0, v_ivl.min(), 360.0, v_ivl.max());
                Torus::create_canonical(
                    k,
                    &Axis2Placement::new(origin, nx, ny),
                    torus.major_radius,
                    torus.minor_radius,
                    opts,
                    Some(&anal),
                )?
            } else {
                let start_deg = at.to_degrees().rem_euclid(360.0);
                let anal = Extent2d::from_bounds(0.0, start_deg, 360.0, start_deg + 360.0);
                Torus::create_canonical(
                    k,
                    &Axis2Placement::new(origin, x, y),
                    torus.major_radius,
                    torus.minor_radius,
                    opts,
                    Some(&anal),
                )?
            };
            Some(Surface::from(next))
        }
        SurfaceKind::BSpline(bs) => reseam_bspline(k, bs, dir, at)?,
        SurfaceKind::SurfOfRevolution(rev) => {
            let domain = surface.natural_uv_domain_with_nurb(k)?;
            let (p_min, p_max) = dir_bounds(&domain, dir);
            if !(p_min < at && at < p_max) {
                return Ok(None);
            }
            let bs = rev.base();
            if !bs.closes_within(dir, 0.0)? {
                return Ok(None);
            }
            let (left, right) = surface.split_at(k, at, dir)?;
            let (SurfaceKind::BSpline(mut left), SurfaceKind::BSpline(mut right)) =
                (left.into_kind(), right.into_kind())
            else {
                return Ok(None);
            };
            let joined = right.join_surface(&mut left, dir, 0.0)?;
            Some(Surface::from(joined))
        }
        _ => None,
    };

    rebuilt
        .map(|s| surface.carry_reframed_definition(k, s))
        .transpose()
}

pub fn rotate_axes(x: Vec3, _y: Vec3, z: Vec3, angle: f64) -> (Vec3, Vec3) {
    let (sin, cos) = det::sin_cos(angle);
    let nx = (x * cos + z.cross(x) * sin).unitize_or_x();
    let ny = z.cross(nx).unitize_or_y();
    (nx, ny)
}

/// Reseams a closed B-spline surface at interior parameter `at` in `dir` when the seam rows
/// are bit-for-bit identical (`closes_within(dir, 0.0)`), refusing nonzero seam gaps.
pub fn reseam_bspline(
    k: &Kernel,
    bs: &BSplineSurface,
    dir: SurfParamType,
    at: f64,
) -> Result<Option<Surface>> {
    let dom = bs.natural_uv_domain();
    let (p_min, p_max) = dir_bounds(&dom, dir);
    let period = p_max - p_min;
    if !(period > 0.0 && period.is_finite()) {
        return Ok(None);
    }
    let at = p_min + (at - p_min).rem_euclid(period);
    if !(at > p_min + 1e-9 * period && at < p_max - 1e-9 * period) {
        return Ok(None);
    }
    if !bs.closes_within(dir, 0.0)? {
        return Ok(None);
    }
    let (mut left, mut right) = bs.split_at(at, dir)?;
    let joined = right.join_surface(&mut left, dir, 0.0)?;
    let out = Surface::from(joined);
    let _ = k;
    Ok(Some(out))
}

/// Rebuilds a partial analytic surface (`Cone`, `Sphere`, `Torus`) on an open NURBS form
/// (`eval::form::surface_on_own_arcs`) covering the unwrapped face span outside the widest gap.
fn open_analytic_surface(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    surface: &Surface,
    dir: SurfParamType,
    gap_mid: f64,
    gap_width: f64,
) -> Result<Option<Surface>> {
    let span = TAU - gap_width;
    if !(span > 0.0 && span < TAU * (1.0 - 1e-7)) {
        return Ok(None);
    }
    // Start right after the gap, end right before it: `[a0, a1]` spans `TAU - gap_width < TAU`.
    let a0 = (gap_mid + 0.5 * gap_width).rem_euclid(TAU);
    let a1 = a0 + span;

    let Some(support) = AnalyticSupport::of(surface) else {
        return Ok(None);
    };
    let frame_of = |p: &Axis2Placement| {
        let (o, x, y) = p.canonical();
        Frame {
            origin: [o.x, o.y, o.z],
            x_axis: [x.x, x.y, x.z],
            y_axis: [y.x, y.y, y.z],
        }
    };
    let (record_label, domain) = match (surface.kind(), support) {
        (SurfaceKind::Cone(c), AnalyticSupport::Cylinder { placement, radius }) => {
            if c.rev.swap_uv || c.inside_out || dir != SurfParamType::U {
                return Ok(None);
            }
            let v_ivl = c.rev.anal_uv_domain.v_interval();
            (
                RecordSurface::Cylinder {
                    frame: frame_of(&placement),
                    radius,
                },
                [[a0, a1], [v_ivl.min(), v_ivl.max()]],
            )
        }
        (
            SurfaceKind::Cone(c),
            AnalyticSupport::Cone {
                placement,
                base_radius,
                semi_angle_deg,
            },
        ) => {
            if c.rev.swap_uv || c.inside_out || dir != SurfParamType::U {
                return Ok(None);
            }
            let v_ivl = c.rev.anal_uv_domain.v_interval();
            (
                RecordSurface::Cone {
                    frame: frame_of(&placement),
                    radius_at_origin: base_radius,
                    half_angle: semi_angle_deg.to_radians(),
                },
                [[a0, a1], [v_ivl.min(), v_ivl.max()]],
            )
        }
        (SurfaceKind::Sphere(s), AnalyticSupport::Sphere { placement, radius }) => {
            if s.base.swap_uv || s.inside_out || dir != SurfParamType::U {
                return Ok(None);
            }
            let v_ivl = s.base.anal_uv_domain.v_interval();
            (
                RecordSurface::Sphere {
                    frame: frame_of(&placement),
                    radius,
                },
                [
                    [a0, a1],
                    [v_ivl.min().to_radians(), v_ivl.max().to_radians()],
                ],
            )
        }
        (
            SurfaceKind::Torus(t),
            AnalyticSupport::Torus {
                placement,
                major_radius,
                minor_radius,
            },
        ) => {
            if t.base.swap_uv || t.inside_out {
                return Ok(None);
            }
            let (u_dom, v_dom) = if dir == SurfParamType::U {
                let v_ivl = t.base.anal_uv_domain.v_interval();
                (
                    [a0, a1],
                    [v_ivl.min().to_radians(), v_ivl.max().to_radians()],
                )
            } else {
                let u_ivl = t.base.anal_uv_domain.u_interval();
                (
                    [u_ivl.min().to_radians(), u_ivl.max().to_radians()],
                    [a0, a1],
                )
            };
            (
                RecordSurface::Torus {
                    frame: frame_of(&placement),
                    major_radius,
                    minor_radius,
                    tube_start: 0.0,
                },
                [u_dom, v_dom],
            )
        }
        _ => return Ok(None),
    };

    let face_tol = b.face(f)?.tolerance;
    let max_edge_tol = fp4::edges(b, f, None, false, None)?
        .into_iter()
        .filter_map(|e| b.edge(e).ok().map(|r| r.tolerance))
        .fold(face_tol, f64::max);
    let Some((form_rec, form_dom)) = form::surface_on_own_arcs(&record_label, domain, max_edge_tol)
    else {
        return Ok(None);
    };
    let built = face_surface(k, &record_label, Some(&form_rec), form_dom, &[])?;
    Ok(Some(surface.carry_reframed_definition(k, built.surface)?))
}

pub trait UnitizeFallback {
    fn unitize_or_x(self) -> Vec3;
    fn unitize_or_y(self) -> Vec3;
}

impl UnitizeFallback for Vec3 {
    fn unitize_or_x(self) -> Vec3 {
        let l = self.length();
        if l > EFF_ZERO && l.is_finite() {
            self * (1.0 / l)
        } else {
            Vec3::X
        }
    }

    fn unitize_or_y(self) -> Vec3 {
        let l = self.length();
        if l > EFF_ZERO && l.is_finite() {
            self * (1.0 / l)
        } else {
            Vec3::Y
        }
    }
}
