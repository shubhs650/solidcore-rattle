// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p1` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet, HashSet};

use crate::boolean::topology_intersector::p1::Relations;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object::{self, BooleanOperation};
#[cfg(feature = "test-support")]
use crate::geom::attribute::ObjectKey;
use crate::geom::attribute::{ids, AttributeStore};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep as qbrep;
use crate::query::brep::BoundingBoxOptions;
use crate::topology::brep::p4;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::shell;
use crate::topology::topology::{self as topo};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, FaceuseId, RegionId, ShellId, VertexId};

pub const OP: &str = "boolean::merge::p1";

/// Optional boolean flags of a merge (`SmMergeOptions`). The defaults are upstream's
/// (and the `SmMerge` constructor's): only `boolean_post_process` is set.
#[allow(clippy::struct_excessive_bools)] // upstream's five SmBoolean members
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MergeOptions {
    /// `m_bCookieCutter`: skip adding faces of the second B-rep to the first (only
    /// remove faces).
    pub cookie_cutter: bool,
    /// `m_bImprinting`: imprint (A intersect B) on the first B-rep and quit (as
    /// `SM_BO_IMPRINT`).
    pub imprinting: bool,
    /// `m_bBooleanPostProcess`: remove topological edges and vertices after the
    /// boolean.
    pub boolean_post_process: bool,
    /// `m_bImprintAndClassifyFaces`: imprint (A intersect B) on the first B-rep, mark
    /// the faces that would be deleted with `SM_AI_BOOLEAN_DELETED` and quit.
    pub imprint_and_classify_faces: bool,
    /// `m_bKeepOtherBrep`: do not delete the second B-rep (nor the first with
    /// `SM_BO_EXTRACT_SEPARATE`).
    pub keep_other_brep: bool,
}

impl MergeOptions {
    /// The options with every flag given (`SmMergeOptions::SmMergeOptions`).
    #[must_use]
    #[allow(clippy::fn_params_excessive_bools)] // upstream's constructor arguments
    pub const fn new(
        cookie_cutter: bool,
        imprinting: bool,
        boolean_post_process: bool,
        imprint_and_classify_faces: bool,
        keep_other_brep: bool,
    ) -> Self {
        Self {
            cookie_cutter,
            imprinting,
            boolean_post_process,
            imprint_and_classify_faces,
            keep_other_brep,
        }
    }
}

impl Default for MergeOptions {
    /// `SmMergeOptions()`: `(FALSE, FALSE, TRUE, FALSE, FALSE)`.
    fn default() -> Self {
        Self::new(false, false, true, false, false)
    }
}

pub fn ignore_failure<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// What `SmMerge::FixFoundFaceCoincidence` does before it merges coincident surfaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaceCoincidenceCheck {
    /// Every edge around both faces has a mate: the faces are taken as coincident
    /// and `FixFoundFaceCoincidence` returns them without merging anything.
    Matched,
    /// A mismatch: the caller merges the coincident surfaces
    /// (`SmTopologyIntersector::MergeCoincidentSurfaces`, unit
    /// `boolean.topology_intersector_p3`) and finishes with
    /// [`finish_face_coincidence`], passing these edge counts of the B-reps (the
    /// primary's, then the other's) from before the merge.
    NeedsMerge {
        /// `pBrep->GetEdges` and `pOther->GetEdges` sizes before the merge.
        edge_counts: (usize, usize),
    },
}

/// The first half of `SmMerge::FixFoundFaceCoincidence`: whether all edges around
/// `face` and `other_face` are mated (`other_mates`: the primary's edges to their
/// other mates, `brep_mates`: the reverse). The test is the existence of mates, as
/// upstream; it deliberately does not require the mates to belong to the supplied
/// opposite face's boundary.
///
/// The split exists because the merge between the halves edits the mate store
/// the maps belong to; [`FaceCoincidenceCheck::NeedsMerge`] hands that step back.
///
/// # Errors
///
/// Those of the face and B-rep edge walks.
pub fn check_face_coincidence(
    brep: &Brep,
    other: &Brep,
    face: FaceId,
    other_face: FaceId,
    other_mates: &BTreeMap<EdgeId, EdgeId>,
    brep_mates: &BTreeMap<EdgeId, EdgeId>,
) -> Result<FaceCoincidenceCheck> {
    let edges = face_edges(brep, face)?;
    let other_edges = face_edges(other, other_face)?;
    if edges.len() == other_edges.len()
        && edges
            .iter()
            .zip(&other_edges)
            .all(|(a, b)| other_mates.contains_key(a) && brep_mates.contains_key(b))
    {
        return Ok(FaceCoincidenceCheck::Matched);
    }
    Ok(FaceCoincidenceCheck::NeedsMerge {
        edge_counts: (brep_edges(brep)?.len(), brep_edges(other)?.len()),
    })
}

/// The second half of `SmMerge::FixFoundFaceCoincidence`, after
/// `MergeCoincidentSurfaces` returned `faces` / `other_faces`: whether either B-rep's
/// edge count differs from `edge_counts` ([`FaceCoincidenceCheck::NeedsMerge`]), that
/// is `rbModifiedTopology`.
///
/// # Errors
///
/// Those of the B-rep edge walks.
pub fn finish_face_coincidence(
    brep: &Brep,
    other: &Brep,
    edge_counts: (usize, usize),
) -> Result<bool> {
    Ok(brep_edges(brep)?.len() != edge_counts.0 || brep_edges(other)?.len() != edge_counts.1)
}

/// Primary regions bordered by every already-mated edge of `edges`, filtered by
/// `required_void` when at least one common region matches. `None` when `edges` has no
/// mated edges or the mated edges share no primary region.
pub fn eligible_mated_regions(
    brep: &Brep,
    other: &Brep,
    edges: &[crate::topology::EdgeuseId],
    brep_mates: &BTreeMap<EdgeId, EdgeId>,
    required_void: Option<bool>,
) -> Result<Option<BTreeSet<RegionId>>> {
    let mut common_regions: Option<BTreeSet<RegionId>> = None;
    let mut seen_mates = BTreeSet::new();
    for &other_eu in edges {
        let e = eu::edge(other, other_eu)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "an edge use of the other face's loops has no edge, though the kernel links \
                 every edge use to its edge",
            )
        })?;
        let Some(&mate) = brep_mates.get(&e) else {
            continue;
        };
        if !seen_mates.insert(mate) {
            continue;
        }
        let mut edge_regions = BTreeSet::new();
        for eu_id in edge::edgeuses(brep, mate, None, None)? {
            if let Some(shell) = eu::shell(brep, eu_id)? {
                if let Some(r) = eu::shell_region(brep, shell)? {
                    edge_regions.insert(r);
                }
            }
        }
        match &mut common_regions {
            None => common_regions = Some(edge_regions),
            Some(acc) => acc.retain(|r| edge_regions.contains(r)),
        }
    }
    let Some(common) = common_regions.filter(|s| !s.is_empty()) else {
        return Ok(None);
    };
    let mut filtered = BTreeSet::new();
    for &r in &common {
        let matches = match required_void {
            Some(want) => region_is_void(brep, r)? == want,
            None => true,
        };
        if matches {
            filtered.insert(r);
        }
    }
    Ok(Some(if filtered.is_empty() {
        common
    } else {
        filtered
    }))
}

/// Whether `make_faceuse` cannot make the face of `other_faceuse` in `region`: the face has no
/// mate yet, its already-mated edges share primary regions, and `region` is none of them.
pub fn region_cannot_take_face(
    brep: &Brep,
    other: &Brep,
    other_faceuse: FaceuseId,
    relations: &Relations,
    region: RegionId,
) -> Result<bool> {
    if eu::faceuse_face(other, other_faceuse)?.is_some_and(|f| relations.faces.primary(f).is_some())
    {
        return Ok(false);
    }
    let edges = eu::faceuse_edgeuses(other, other_faceuse, false, None)?;
    let mates = relations.edges.other_to_primary();
    Ok(eligible_mated_regions(brep, other, &edges, mates, None)?
        .is_some_and(|shared| !shared.contains(&region)))
}

/// `pRegion->IsVoid()` as a C++ condition (`UNSURE` is non-zero, so true).
pub fn region_is_void(b: &Brep, r: RegionId) -> Result<bool> {
    Ok(b.region(r)?.is_void() != 0)
}

/// The first shell reached by this edge that belongs to a solid region.
pub fn edge_borders_solid(b: &Brep, e: EdgeId) -> Result<Option<ShellId>> {
    for edgeuse in edge::edgeuses(b, e, None, None)? {
        let Some(shell) = eu::shell(b, edgeuse)? else {
            continue;
        };
        let region = eu::shell_region(b, shell)?.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Classify,
                "a shell of the edge's edge uses lies in no region, though the kernel keeps \
                 every shell in a region",
            )
        })?;
        if !region_is_void(b, region)? {
            return Ok(Some(shell));
        }
    }
    Ok(None)
}

/// Explicit notification storage and object identities for a copied vertex.
/// Keys must be distinct across operands even when their arena ids coincide.
pub struct VertexCopy<'a> {
    /// Topology base-class records of both operands.
    pub records: &'a mut crate::topology::topology::NotifyRecords,
    /// Attributes of both operands.
    pub attributes: &'a mut AttributeStore,
    /// Notification identity of each other-operand vertex.
    pub source_key: &'a dyn Fn(VertexId) -> ObjectRef,
    /// Notification identity of each primary topology entity, including newly created vertices and vertex uses.
    pub destination_key: &'a dyn Fn(EntityRef) -> ObjectRef,
}

/// The intersection lists and live primary-to-other mate lookups used by cleanup.
#[derive(Debug, Default)]
pub struct CleanupRelations {
    /// `m_sIntersectionEdges`, in original order; may contain stale ids.
    pub edges: Vec<EdgeId>,
    /// `m_sIntersectionVertices`, in original order; may contain stale ids.
    pub vertices: Vec<VertexId>,
    /// Shared live mates; deleted entities must be removed by the intersector.
    pub mates: Relations,
    /// WR-459: the edges and faces the clean-up leaves alone (the fork's
    /// `m_sPostProcessKeptEdges`/`Faces`: a fillet's target, the input edges it left whole
    /// and the faces that are its faces or pieces of them), and any edge between two kept
    /// faces, or faces merged from them. Empty for the boolean's own clean-up.
    pub kept_edges: BTreeSet<EdgeId>,
    /// See [`CleanupRelations::kept_edges`].
    pub kept_faces: BTreeSet<FaceId>,
}

pub fn brep_edges(brep: &Brep) -> Result<Vec<EdgeId>> {
    crate::topology::brep::p1::edges(brep, None)
}

/// `SmBrep::GetVertices` (ported in `topology::brep::p1`: the vertex list in list order).
pub fn brep_vertices(brep: &Brep) -> Result<Vec<VertexId>> {
    crate::topology::brep::p1::vertices(brep, None)
}

/// `SmBrep::GetShells` (ported in `topology::brep::p1`; `&mut Kernel` for its mark lock).
pub fn brep_shells(k: &mut Kernel, brep: &Brep) -> Result<Vec<ShellId>> {
    crate::topology::brep::p1::shells(k, brep, None)
}

/// Whether `e` has exactly one distinct loop-edgeuse face (`edge::faces(b, e, None)?.len() == 1`)
/// without allocating edgeuse or face vectors.
pub fn edge_has_single_face(b: &Brep, e: EdgeId) -> Result<bool> {
    let mut first: Option<FaceId> = None;
    for &use_id in &b.edge(e)?.edgeuses {
        if eu::is_loop_edgeuse(b, use_id)? {
            let Some(face) = eu::face(b, use_id)? else {
                continue;
            };
            match first {
                None => first = Some(face),
                Some(prev) if prev == face => {}
                Some(_) => return Ok(false),
            }
        }
    }
    Ok(first.is_some())
}

/// Not upstream (#3090, #16532): where `v` should stand when it lies more than the B-rep's
/// intersection tolerance (`xsect_tol`) off one of its faces: the point that minimises the
/// largest gap to its faces ([`min_max_gap_point`]; the corner its faces define
/// ([`calc_corner_from_faces`](crate::topology::vertex::corner::calc_corner_from_faces): the
/// midpoint of two parallel faces that part, else the faces' surface intersection) when every
/// face holds it), or `None` to leave the vertex where it is. Left alone: a vertex whose
/// tolerance is not past `xsect_tol` (it cannot hold such a gap), one already within `xsect_tol`
/// of its faces, and one whose point
///
/// - lies more than half the vertex's tolerance from it. The vertex's edge curves keep ending
///   at its old point (`vertex::set_point` moves the point only), so the move is their new
///   vertex/edge gap, and `docs/validity-and-tolerances.md` (the `SmBrep` list 2 invariants)
///   asks vertex/edge and vertex/face gaps of at most half the vertex's tolerance. Only the
///   point's own displacement is limited, not the corner's: the corner may lie farther than
///   the point.
/// - leaves a gap of `xsect_tol` or more to any of its faces, or of more than half the vertex's
///   tolerance to the end of any incident edge curve (both measured with the vertex put
///   at the point for the measurement only): a partial move would stay invalid.
/// - (#22814) leaves a seam of one of its faces that the vertex is on ([`seams_at`]). A seam
///   bounds no material (docs/booleans.md, "Seams and poles"), and the boolean put the vertex
///   there on purpose (`resolve_vertex_definition`, #18274): it ends an edge that runs along
///   the seam. Off the seam by more than `1000 * EFF_ZERO`, it is a near miss of the seam,
///   and the face's seam test refuses the body (test 36, "Face Near missing Seam"). A notch
///   whose wall leaves a round's seam 3.5e-5 from it had its vertex moved there, onto the
///   wall's corner with the round.
///
/// # Errors
/// Those of the vertex/face gap and corner calculations, and of the seam queries.
pub fn face_corner_to_move_to(
    k: &Kernel,
    brep: &mut Brep,
    v: VertexId,
    xsect_tol: f64,
) -> Result<Option<Point3>> {
    use crate::topology::vertex::corner;
    let tolerance = vertex::tolerance(brep, v)?;
    if tolerance <= xsect_tol || corner::is_within_xsect_tol_3d_of_faces(k, brep, v, false)?.0 {
        return Ok(None);
    }
    let at = corner::calc_corner_from_faces(k, brep, v)?;
    let old = brep.vertex(v)?.point;
    // Faces that define no corner (a round and the flat face it is tangent to, with a third
    // face a hair off) still have a least-largest-gap point: start from where the vertex is.
    let start = if at.found_point && !at.best_point.distance(old).is_nan() {
        at.best_point
    } else {
        old
    };
    // one construction: the point that minimises the largest gap to the vertex's faces
    let target = min_max_gap_point(k, brep, v, start)?;
    if target.distance(old) > tolerance / 2.0 {
        return Ok(None);
    }
    let on = seams_at(k, brep, v, old)?;
    if !on.is_empty() {
        let after = seams_at(k, brep, v, target)?;
        if on.iter().any(|seam| !after.contains(seam)) {
            return Ok(None);
        }
    }
    let on_poles = vertex::poles_at(k, brep, v, old)?;
    if !on_poles.is_empty() {
        let after_poles = vertex::poles_at(k, brep, v, target)?;
        if on_poles.iter().any(|pole| !after_poles.contains(pole)) {
            return Ok(None);
        }
    }
    brep.vertex_mut(v)?.point = target;
    let cured = corner_cures_gaps(k, brep, v, tolerance / 2.0);
    brep.vertex_mut(v)?.point = old;
    let cured = cured?;
    reset_vertex_face_gaps(brep, v)?;
    Ok(cured.then_some(target))
}

/// Not upstream (#22814): the seams of the faces of `v` that `point` lies on, as (face, the
/// parameter direction the seam is constant in): `point` dropped onto the face's surface
/// within `1000 * EFF_ZERO` of it and on the surface's seam within that distance
/// (`IsOnSeam`), the near miss the seam test reads (`has_near_misses`). A face whose surface
/// `point` does not drop onto that closely gives none.
///
/// # Errors
/// Those of the vertex's face walk and of the surfaces' `DropPoint` and `IsOnSeam`.
fn seams_at(
    k: &Kernel,
    brep: &Brep,
    v: VertexId,
    point: Point3,
) -> Result<Vec<(FaceId, crate::nurbs::b_spline_surface::p1::SurfParamType)>> {
    use crate::nurbs::b_spline_surface::p1::SurfParamType;
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    let near_miss = 1000.0 * crate::math::EFF_ZERO;
    let mut seams = Vec::new();
    for f in vertex::faces(brep, v)? {
        let Some(surface) = brep.face(f)?.surface.as_ref() else {
            continue;
        };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let dropped =
            surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
        // Written to accept: a NaN gap is not within the near miss.
        if !(dropped.success && dropped.gap < near_miss) {
            continue;
        }
        let seam = surface.is_on_seam(k, dropped.result_uv, Some(near_miss))?;
        if seam.on_seam
            && matches!(seam.seam_dir, SurfParamType::U | SurfParamType::V)
            && !seams.contains(&(f, seam.seam_dir))
        {
            seams.push((f, seam.seam_dir));
        }
    }
    Ok(seams)
}

/// Not upstream (#16532): the point that minimises the largest gap to the faces of `v`, from
/// `corner` where its faces meet. A face's gap is the distance to its nearest point, so the
/// optimum `x` is where the vectors to the nearest points of the active faces balance: `x` is
/// the centre of the smallest ball holding them (the midpoint for two faces, the circumcentre for
/// three). [`minimax_centre`] iterates that map from the corner, with the nearest
/// points of each face to the vertex put at `x` ([`nearest_face_points`]).
///
/// # Errors
/// Those of the gap and surface evaluations.
fn min_max_gap_point(k: &Kernel, brep: &mut Brep, v: VertexId, corner: Point3) -> Result<Point3> {
    let old = brep.vertex(v)?.point;
    // Nearest points closer than a millionth of the intersection tolerance are the same point
    // rounded differently (coordinates of order 1e3 carry rounding of 1e-13).
    let merge = 1e-6 * vertex::corner::xsect_tol_3d_of_brep(k, brep);
    let found = minimax_centre(corner, merge, |x| nearest_face_points(k, brep, v, x));
    brep.vertex_mut(v)?.point = old;
    reset_vertex_face_gaps(brep, v)?;
    found
}

/// The nearest point of each face of `v` to `x` (the vertex is left at `x`).
fn nearest_face_points(k: &Kernel, brep: &mut Brep, v: VertexId, x: Point3) -> Result<Vec<Point3>> {
    use crate::topology::vertexuse;
    brep.vertex_mut(v)?.point = x;
    let mut points = Vec::new();
    for vu in vertex::vertexuses(brep, v)? {
        let Some(gap) = vertexuse::vertex_face_gap(k, brep, vu, true)? else {
            continue;
        };
        let face = match gap.vertexuse {
            Some(gvu) => vertexuse::faceuse(brep, gvu)?
                .map(|fu| brep.faceuse(fu).map(|f| f.face))
                .transpose()?
                .flatten(),
            None => None,
        };
        let Some(surface) = face
            .and_then(|f| brep.face(f).ok())
            .and_then(|f| f.surface.as_ref())
        else {
            continue;
        };
        let p = surface.evaluate_point(k, gap.face_uv)?;
        if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
            points.push(p);
        }
    }
    Ok(points)
}

/// The most steps [`minimax_centre`] takes. The map has no proved rate: for two faces meeting at
/// a shallow angle each step keeps nearly all of the distance to the optimum (about 99.97 % at
/// 1 degree), so the result after this many steps is an approximation of the optimum, never a
/// certified one. That is safe because the point is only a candidate: `face_corner_to_move_to`
/// moves the vertex only when `corner_cures_gaps` measures every face and edge gap at it
/// within bounds, and otherwise leaves the vertex alone. A start on the corner of faces that
/// all hold it is already the optimum, so the common case never iterates.
const MINIMAX_STEPS: usize = 64;

/// The point minimising the largest distance to a set of faces, from `start`: with
/// `nearest(x)` the nearest point of each face to `x`, repeatedly moves `x` to the centre of
/// the smallest ball holding them ([`enclosing_ball_centre`]), until it stops. At the optimum
/// the vectors from `x` to the nearest points of the active faces balance (`x` is the centre of
/// their smallest ball), so it is the fixed point; the part of `x` along a direction every face
/// holds (an edge they share) never changes. For a corner on every face the nearest points
/// are `x` itself and `x` stays.
pub fn minimax_centre(
    start: Point3,
    merge: f64,
    mut nearest: impl FnMut(Point3) -> Result<Vec<Point3>>,
) -> Result<Point3> {
    let mut x = start;
    for _ in 0..MINIMAX_STEPS {
        let points = nearest(x)?;
        let Some(next) = enclosing_ball_centre(&points, merge) else {
            break;
        };
        let step = next.distance(x);
        let scale = 1.0 + x.length();
        x = next;
        if step <= 1e-12 * scale {
            break;
        }
    }
    Ok(x)
}

/// The centre of the smallest ball holding `points` (`None` for none, or for more than
/// [`MAX_WELZL_POINTS`] distinct ones). Points within `merge` of one another count once: every
/// vertex use of a face gives that face's nearest point again, the same point up to rounding,
/// and taking the noise between them as separate points makes Welzl's support sets nearly
/// degenerate. The ball of the distinct points is then exact, by Welzl's algorithm in the order
/// the points come (no randomness).
pub fn enclosing_ball_centre(points: &[Point3], merge: f64) -> Option<Point3> {
    let mut distinct: Vec<Point3> = Vec::new();
    for &p in points {
        if !distinct.iter().any(|q| q.distance(p) <= merge) {
            distinct.push(p);
        }
    }
    if distinct.len() > MAX_WELZL_POINTS {
        return None;
    }
    let mut support = Vec::with_capacity(4);
    welzl(&distinct, distinct.len(), &mut support).map(|(_, c)| c)
}

/// The most points [`enclosing_ball_centre`] takes: Welzl's recursion is one level per point.
const MAX_WELZL_POINTS: usize = 4096;

/// The smallest ball (radius, centre) holding `points[..n]` with `support` on its surface.
/// Recursion depth is at most `n`, bounded by [`MAX_WELZL_POINTS`] at the entry.
fn welzl(points: &[Point3], n: usize, support: &mut Vec<Point3>) -> Option<(f64, Point3)> {
    let Some(last) = n.checked_sub(1).and_then(|i| points.get(i)).copied() else {
        return ball_on(support);
    };
    if support.len() == 4 {
        return ball_on(support);
    }
    let ball = welzl(points, n - 1, support)?;
    if last.distance(ball.1) <= ball.0 * (1.0 + 1e-12) {
        return Some(ball);
    }
    support.push(last);
    let with = welzl(points, n - 1, support);
    support.pop();
    with
}

/// The smallest ball with all of `support` (at most four points) on its surface.
fn ball_on(support: &[Point3]) -> Option<(f64, Point3)> {
    let centre = match support {
        [] => return Some((0.0, Point3::new(0.0, 0.0, 0.0))),
        [a] => *a,
        [a, b] => 0.5 * (*a + *b),
        [a, b, c] => circumcentre3(*a, *b, *c)?,
        [a, b, c, d] => circumcentre4(*a, *b, *c, *d)?,
        _ => return None,
    };
    let radius = support.first().map_or(0.0, |p| p.distance(centre));
    Some((radius, centre))
}

/// The centre of the circle through three points (`None` when they are on a line).
fn circumcentre3(a: Point3, b: Point3, c: Point3) -> Option<Point3> {
    let u = b - a;
    let w = c - a;
    let n = u.cross(w);
    let n2 = n.dot(n);
    if n2 <= 1e-24 * u.dot(u) * w.dot(w) || n2 == 0.0 {
        return None;
    }
    let offset = (0.5 / n2) * (w.dot(w) * n.cross(u) + u.dot(u) * w.cross(n));
    Some(a + offset)
}

/// The centre of the sphere through four points (`None` when they are in a plane).
fn circumcentre4(a: Point3, b: Point3, c: Point3, d: Point3) -> Option<Point3> {
    let u = b - a;
    let w = c - a;
    let t = d - a;
    let det = u.dot(w.cross(t));
    if det.abs() <= 1e-12 * u.length() * w.length() * t.length() || det == 0.0 {
        return None;
    }
    let offset =
        (u.dot(u) * w.cross(t) + w.dot(w) * t.cross(u) + t.dot(t) * u.cross(w)) * (0.5 / det);
    Some(a + offset)
}

/// With `v` at the point under test: every vertex/face gap is under the intersection tolerance
/// and every vertex/edge gap (its edge curves end where they did) at most `max_edge_gap`.
fn corner_cures_gaps(k: &Kernel, brep: &mut Brep, v: VertexId, max_edge_gap: f64) -> Result<bool> {
    use crate::topology::vertexuse;
    if !vertex::corner::is_within_xsect_tol_3d_of_faces(k, brep, v, true)?.0 {
        return Ok(false);
    }
    for vu in vertex::vertexuses(brep, v)? {
        if let Some(gap) = vertexuse::vertex_edge_gap(k, brep, vu, true)? {
            if gap.gap_3d.is_nan() || gap.gap_3d > max_edge_gap {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// The gaps cached on the uses of `v` are of a point it no longer has.
fn reset_vertex_face_gaps(brep: &mut Brep, v: VertexId) -> Result<()> {
    for vu in vertex::vertexuses(brep, v)? {
        let r = brep.vertexuse_mut(vu)?;
        r.vertex_face_gap.reset();
        r.vertex_edge_gap.reset();
    }
    Ok(())
}

/// Not upstream (#3090): after the boolean's cleanup, moves each of `vertices` that
/// [`face_corner_to_move_to`] says to the corner its faces define.
/// `SmVertex::AssertValid` requires every vertex/face gap under the B-rep's intersection
/// tolerance whatever the vertex's own, and a vertex the imprint kept where a vertex of an
/// operand stood (its ball holds the other operand's point, `merge_vertex_neighborhood`) lies
/// on one face and a sliver off the other, as the two tangent fillets of operands a hair
/// apart part by dx^2 / 4. The step sits after the cleanup, not at that branch, because the
/// cleanup is where the vertex's faces and edges are final: the corner is computed from the
/// faces it keeps, and the vertices the cleanup deletes are not moved first.
///
/// # Errors
/// Those of [`face_corner_to_move_to`] and of `SmVertex::SetPoint`; a body that is not a closed
/// manifold solid is left as it is (#16532: moving its vertices only hides its defect); a vertex the cleanup
/// deleted ([`SolidError::NotFound`]) is skipped.
pub fn place_vertices_on_face_corners(
    k: &mut Kernel,
    brep: &mut Brep,
    vertices: &[VertexId],
    notifications: &mut edge::NotifyEnv<'_>,
) -> Result<()> {
    // Only a closed manifold solid is placed: a body that is not one (the #1979 ring-lip union
    // at 1e-3 has one region and no solid) is defective beyond a vertex gap, and moving its
    // vertices only hides the defect from the validity check.
    if !crate::topology::brep::p2::is_manifold_solid(brep)? {
        return Ok(());
    }
    let xsect_tol = vertex::corner::xsect_tol_3d_of_brep(k, brep);
    for &v in vertices {
        match brep.vertex(v) {
            Ok(_) => {}
            Err(SolidError::NotFound { .. }) => continue,
            Err(e) => return Err(e),
        }
        let Some(at) = face_corner_to_move_to(k, brep, v, xsect_tol)? else {
            continue;
        };
        let this = (notifications.key_of)(EntityRef::Vertex(v));
        vertex::set_point(
            brep,
            v,
            at,
            notifications.records,
            notifications.attributes,
            notifications.context.as_deref_mut(),
            this,
            &|vu| (notifications.key_of)(EntityRef::Vertexuse(vu)),
        )?;
    }
    Ok(())
}

/// One result region and the identities used by its propagation notification.
#[derive(Debug, Clone, Copy)]
pub struct RegionPropagation {
    /// The result region's notification object.
    pub region: ObjectRef,
    /// The region's `IsVoid` result.
    pub is_void: bool,
    /// Opaque callback handles for the merge attribute's this/other source-region
    /// lists, in that order. Their contents remain in the attribute store; these
    /// handles preserve the two non-null `Notify` data arguments without pointers.
    pub source_lists: [ObjectRef; 2],
}

/// Propagate source-region attributes through a Boolean. `regions` is the
/// result B-rep's `GetRegions` order with each region's `IsVoid` result and
/// source-list identities for the context callbacks.
/// Void regions lose propagating attributes; solid regions with bookkeeping
/// notify once, then every processed region loses its temporary merge attribute.
/// `region_lookup` resolves the source regions the notification handler queries.
pub fn propagate_other_src_region_attribs(
    regions: &[RegionPropagation],
    attributes: &mut AttributeStore,
    mut context: Option<&mut Context>,
    operation: BooleanOperation,
    region_lookup: Option<&dyn shell::RegionLookup>,
) -> Result<()> {
    for &RegionPropagation {
        region,
        is_void,
        source_lists,
    } in regions
    {
        let attrs = attributes.attributes(region.key);
        let merge = attributes.find_attribute(region.key, ids::OTHER_REGION_ID);
        if is_void {
            for h in attrs {
                let attribute = attributes.get(h).ok_or_else(|| {
                    SolidError::boolean_null_defect(
                        OP,
                        BooleanStage::Merge,
                        "a handle the region's attribute list gave is not in the attribute \
                         table, though the list holds only the table's handles",
                    )
                })?;
                if attribute.is_propagated_through_booleans() {
                    attributes.remove_attribute(region.key, h, false)?;
                }
            }
        } else {
            let Some(h) = merge else { continue };
            let data = attributes
                .get_mut(h)
                .and_then(|a| a.merge_region_data_mut())
                .ok_or_else(|| {
                    SolidError::invalid_input(OP, "OTHER_REGION_ID is not a merge-region attribute")
                })?;
            data.operation = operation as i32;
            let [this_sources, other_sources] = source_lists;
            // The handler asks each source region `IsVoid` (topology.shell) through
            // the borrowed lookup.
            a_object::notify_with_regions(
                attributes,
                context.as_deref_mut(),
                NotifyOperation::RegPropagation,
                region,
                Some(this_sources),
                Some(other_sources),
                Some(region),
                region_lookup,
            )?;
        }
        if let Some(h) = merge {
            attributes.remove_attribute(region.key, h, false)?;
        }
    }
    Ok(())
}

/// Inverse translation retained until the entire Boolean operation leaves scope.
/// Restore only operands that survive; extracted components are not operands of
/// the upstream destructor. The constructor remains blocked before any mutation.
#[derive(Debug)]
#[must_use = "restore surviving operands after the complete Boolean scope"]
pub struct TemporaryBrepTransform {
    pub inverse: Option<Axis2Placement>,
}

impl TemporaryBrepTransform {
    /// Magnitude of the world-coordinate origin shift applied to the operands, or `0.0`
    /// when no shift was applied.
    #[must_use]
    pub fn shift_scale(&self) -> f64 {
        self.inverse
            .as_ref()
            .map_or(0.0, |xfm| xfm.origin().max_dimension())
    }

    /// The inverse placement that maps points from the temporarily shifted frame back to the
    /// caller's model frame, if a shift was applied.
    #[must_use]
    pub fn inverse_placement(&self) -> Option<Axis2Placement> {
        self.inverse
    }

    /// Explicit destructor for a completed scope with borrowed operands. `false`
    /// identifies the primary operand and `true` the other; the callback applies
    /// the placement with its live context and notification/attribute state.
    /// The Boolean entry point uses [`Self::run`] to guarantee this on every exit.
    /// Attempts both surviving operands even after an error, then returns the first
    /// failed transform's error (WR-586).
    pub fn restore(
        self,
        primary: Option<&mut Brep>,
        other: Option<&mut Brep>,
        mut transform: impl FnMut(&mut Brep, bool, &Axis2Placement, Option<Vec3>, bool) -> Result<()>,
    ) -> Result<()> {
        let mut result = Ok(());
        if let Some(inverse) = self.inverse {
            for (brep, is_other) in [(primary, false), (other, true)] {
                if let Some(brep) = brep {
                    // Transform(sXfm) uses cpOptScale=NULL and bScaleTol=TRUE.
                    let status = transform(brep, is_other, &inverse, None, true);
                    if result.is_ok() {
                        result = status;
                    }
                }
            }
        }
        result
    }

    /// Run the complete Boolean scope, then `~SmTemporaryBrepTransform`.
    /// Cleanup follows editing/mark cleanup, extraction and operand deletion on
    /// every Result exit, including errors and imprint. Restore surviving primary
    /// then other operands; failed restoration takes precedence over the action's
    /// result. Both closures borrow one environment so cleanup uses the same live
    /// kernels, adapter and attribute/notification state without retaining a
    /// competing mutable borrow.
    pub fn run<T, E>(
        self,
        primary: &mut Option<Brep>,
        other: &mut Option<Brep>,
        environment: &mut E,
        action: impl FnOnce(&mut E, &mut Option<Brep>, &mut Option<Brep>) -> Result<T>,
        mut transform: impl FnMut(
            &mut E,
            &mut Brep,
            bool,
            &Axis2Placement,
            Option<Vec3>,
            bool,
        ) -> Result<()>,
    ) -> Result<T> {
        let result = action(environment, primary, other);
        self.restore(
            primary.as_mut(),
            other.as_mut(),
            |brep, is_other, xfm, scale, scale_tol| {
                transform(environment, brep, is_other, xfm, scale, scale_tol)
            },
        )?;
        result
    }
}

/// The squared distance from the origin past which [`temporary_brep_transform`] moves the
/// operands' box center to the origin (upstream: "Arbitrary: > 1000").
const MIN_SHIFT_CENTER_LENGTH_SQ: f64 = 1.0e6;

/// The translation [`temporary_brep_transform`] picks for operands whose boxes' union is
/// `bbox`: `-center` when the box's center is farther from the origin than the
/// `MIN_SHIFT_CENTER_LENGTH_SQ` threshold (upstream: "when bbox is very large - translate its
/// center to the origin"), else `None`.
///
/// Not upstream as a function of its own (#33598): a caller that merges many operands into
/// one body (the offset construction's arrangement) moves them all once by the same rule, so
/// that no merge in between has to move the whole accumulated body to the origin and back.
#[must_use]
pub fn temporary_shift_of_box(bbox: &crate::geom::extent3d::Extent3d) -> Option<Vec3> {
    let center = bbox.evaluate(0.5, 0.5, 0.5);
    (center.length_squared() > MIN_SHIFT_CENTER_LENGTH_SQ).then(|| -center)
}

/// The translation [`temporary_brep_transform`] decided on (`m_bNeedsTranslation`,
/// `-m_sCenter`).
#[derive(Debug)]
#[must_use = "apply the shift to the operands"]
pub struct TemporaryBrepShift {
    pub shift: Option<Vec3>,
}

impl TemporaryBrepShift {
    /// The rest of `SmTemporaryBrepTransform(pTI)`: when a shift is needed, translates
    /// the primary operand (`false`) then the other (`true`) through `transform`
    /// (`Transform(sXfm)`: no scale, scaled tolerances). The token keeps the inverse
    /// translation for [`TemporaryBrepTransform::restore`]. A failed transform stops
    /// the operation, where upstream ignored its status (WR-586). If the second
    /// fails, first undo the successful primary translation. A failed undo takes
    /// precedence over that second transform's error. A transform's own partial
    /// mutations are not rolled back.
    ///
    /// # Errors
    ///
    /// Any transform error.
    pub fn apply(
        self,
        brep: &mut Brep,
        other: &mut Brep,
        mut transform: impl FnMut(&mut Brep, bool, &Axis2Placement, Option<Vec3>, bool) -> Result<()>,
    ) -> Result<TemporaryBrepTransform> {
        let Some(shift) = self.shift else {
            return Ok(TemporaryBrepTransform { inverse: None });
        };
        let mut xfm = Axis2Placement::IDENTITY;
        xfm.translate(shift);
        // (the destructor negates the shift again)
        let mut inverse = Axis2Placement::IDENTITY;
        inverse.translate(-shift);
        transform(brep, false, &xfm, None, true)?;
        if let Err(error) = transform(other, true, &xfm, None, true) {
            transform(brep, false, &inverse, None, true)?;
            return Err(error);
        }
        Ok(TemporaryBrepTransform {
            inverse: Some(inverse),
        })
    }
}
