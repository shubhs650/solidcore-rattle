// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::boolean::topology_intersector::p1::*;
use crate::methods::*;

use core::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

/// Most faces the working lists of [`TopologyIntersector::face_face_intersect`] may
/// hold (the inputs plus the faces split off); a bound of the port.
pub const MAX_FACE_LIST: usize = 1 << 16;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::boolean::{
    BooleanFailure, BooleanStage, ClassificationStep, PlacedEntity, RelateSide,
};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ShapeMember;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol3d};
use crate::intersect::curve_class::p1::{src_zone_tol_3d_of, CurveClassification};
use crate::intersect::curve_class::ClassificationInit;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p1::CurveRef;
use crate::intersect::topology_solver::p1::TopologyObjects;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::query::face::p2::{kept_face_tree, BrepCacheFace};
use crate::surface::surface::certified_line::LinePasses;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::surface_cache;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p5::{DropPoint, DropPointOptions};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::face_context::{
    face_build_tolerances, prepare_face_surface_cache_state, prepare_face_trim_cache, FaceQueries,
    PreparedFaceQueries, PreparedTrimCache,
};
use crate::surface::surface_cache::{SurfaceCache, SurfaceCacheState};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::brep::p2::is_closed_manifold;
use crate::topology::proto_topology::VertexDefId;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};
use crate::EntityRef;

pub const OP: &str = "boolean::topology_intersector::p1";

/// Not upstream (WR-658, #16956): the result of a tolerance update whose status SMLib
/// drops, with the refusal of a gap and tolerance both below `SM_EFF_ZERO`
/// ([`GeomFailure::ToleranceTooSmall`](crate::error::geom::GeomFailure::ToleranceTooSmall))
/// read as done. `UpdateObjectTolerance` refuses them before touching the object
/// ("If both input gap and tol are zero, there's nothing to do"), and the raise it was
/// asked for (only if larger, to less than `SM_EFF_ZERO`) changes no tolerance by a
/// distance the kernel tells apart from zero, so the vertex, edge or face is as a
/// successful update leaves it. With `check_gaps` the update would also raise the
/// tolerances of the object's neighbours to its measured gaps; that is skipped, as
/// upstream skips it. Every other error is returned, as the fork returns it, and so is
/// this one for a non-finite `gap` (`max2` reads a NaN gap as the tolerance `0`).
pub fn tolerance_updated(gap: f64, r: Result<()>) -> Result<()> {
    match r {
        Err(e)
            if gap.is_finite()
                && matches!(
                    e.geom_failure(),
                    Some(crate::error::geom::GeomFailure::ToleranceTooSmall { .. })
                ) =>
        {
            Ok(())
        }
        r => r,
    }
}
pub const OP_CHECK_SSI: &str = "boolean::topology_intersector::p1::check_if_have_existing_ssi";
pub const OP_RELATE: &str = "boolean::topology_intersector::p1::relate";
const OP_LOWEST: &str = "boolean::topology_intersector::p1::find_first_lowest_dimension_sol";
pub const OP_SET_EDGE_CLASS: &str = "boolean::topology_intersector::p1::set_edge_class";
pub const OP_INTERIOR: &str = "boolean::topology_intersector::p1::check_interior_edge";
pub const OP_SPLIT_TWO: &str = "boolean::topology_intersector::p1::test_and_split_two_edges";
pub const OP_IMPRINT_FACE: &str = "boolean::topology_intersector::p1::test_and_imprint_face";
pub const OP_FFC: &str = "boolean::topology_intersector::p1::face_face_coincidence";
pub const OP_FACE_FACE: &str = "boolean::topology_intersector::p1::face_face_intersect";
pub const OP_CERTIFIED_GAPS: &str = "boolean::topology_intersector::p1::certified_vertex_gaps";
pub const OP_ABSORBED_PAIR: &str = "boolean::topology_intersector::p1::absorbed_pair_growths";

/// How many times `imprint_body` imprints the vertex definitions added while vertex
/// definitions were being imprinted (each pass imprints those the previous one added).
/// A split adds at most one definition, at a point where an edge was already split, so
/// a pass adds definitions only where the previous one split an edge.
pub const LATE_VERTEX_PASSES: usize = 64;

/// A dereference of a null pointer or a deleted object upstream (undefined
/// behaviour).
pub const fn dangling(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}

/// A status upstream ignores, except the errors that cannot be ignored here: unported
/// callees and undefined behaviour upstream.
pub fn ignore_soft<T>(r: Result<T>) -> Result<Option<T>> {
    Ok(split_soft(r)?.ok())
}

/// [`ignore_soft`] that keeps the status it would ignore: the errors that cannot be
/// ignored propagate, any other comes back as the inner `Err`, for a caller that names a
/// cause of its own and chains it.
pub fn split_soft<T>(r: Result<T>) -> Result<core::result::Result<T, SolidError>> {
    match r {
        Ok(v) => Ok(Ok(v)),
        // (not upstream, #23570) a merge the kernel's check would refuse is never soft
        Err(e) if e.is_edge_merge_overreach() => Err(e),
        // (not upstream, #30139) a drop that gave up: merging on without its curve would
        // build a different result
        Err(e) if e.is_drop_work_limit() => Err(e),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }),
        ) => Err(e),
        Err(e) => Ok(Err(e)),
    }
}

/// `SmTArray::FindElement`.
pub fn contains<O: PartialEq>(list: &[O], item: &O) -> bool {
    list.iter().any(|x| x == item)
}

/// Update `processed_faces` when `del_face` is merged into `sav_face`: replace the first
/// occurrence of `del_face` (if present) with `sav_face`, then append `sav_face`. Backed by
/// `positions` (`face -> sorted indices`) so lookup stays O(log P) while preserving exact
/// `Vec` contents.
pub fn record_coincident_survivor<O: Ord + Copy>(
    processed_faces: &mut Vec<O>,
    positions: &mut BTreeMap<O, BTreeSet<usize>>,
    del_face: O,
    sav_face: O,
) {
    let (first_pos, remove_key) = match positions.get_mut(&del_face) {
        Some(set) => (set.pop_first(), set.is_empty()),
        None => (None, false),
    };
    if remove_key {
        positions.remove(&del_face);
    }
    if let Some(pos) = first_pos {
        if let Some(slot) = processed_faces.get_mut(pos) {
            *slot = sav_face;
        }
        positions.entry(sav_face).or_default().insert(pos);
    }
    let push_pos = processed_faces.len();
    processed_faces.push(sav_face);
    positions.entry(sav_face).or_default().insert(push_pos);
}

/// `SmTArray::AddUnique`.
pub fn add_unique<O: PartialEq>(list: &mut Vec<O>, item: O) -> bool {
    if contains(list, &item) {
        false
    } else {
        list.push(item);
        true
    }
}

/// `SmTArray::FindCommonElements(crOther, rResult)`: the elements of `other` that
/// are in `this`, in `other`'s order.
pub fn find_common_elements<O: Copy + PartialEq>(this: &[O], other: &[O]) -> Vec<O> {
    other
        .iter()
        .filter(|x| contains(this, x))
        .copied()
        .collect()
}

/// The curves and classifications `SmFace::FaceIntersect` returns.
#[derive(Debug, Clone)]
pub struct FaceIntersection<O> {
    /// `s3DCurves`.
    pub curves_3d: Vec<O>,
    /// `siiCC`.
    pub cc1: Vec<CurveClassification<O>>,
    /// `sjjCC`.
    pub cc2: Vec<CurveClassification<O>>,
    /// `sCC3DCrvs`, `sCCUVCrvs1`, `sCCUVCrvs2`.
    pub cc_curves: [Vec<O>; 3],
    /// `pOptThisUVCurves`: the UV curves of `curves_3d` on the first face (empty unless
    /// asked for in [`FaceIntersectWants`]).
    pub this_uv_curves: Vec<O>,
    /// `pOptOtherUVCurves`: their UV curves on the second face (when asked).
    pub other_uv_curves: Vec<O>,
    /// `pOpt3DPoints`: the single-point intersections (when asked).
    pub points_3d: Vec<Point3>,
}

/// Which of the first three optional outputs of `SmFace::FaceIntersect` are given
/// (`pOptThisUVCurves`, `pOptOtherUVCurves`, `pOpt3DPoints`; `NULL` by default).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FaceIntersectWants {
    /// `pOptThisUVCurves`.
    pub this_uv_curves: bool,
    /// `pOptOtherUVCurves`.
    pub other_uv_curves: bool,
    /// `pOpt3DPoints`.
    pub points_3d: bool,
}

/// Which of the curve-classification out-pointers of `SmFace::FaceIntersect` are given
/// (non-`NULL`); each is `NULL` by default. The arrays given are returned in
/// [`FaceIntersection`].
#[allow(clippy::struct_excessive_bools)] // upstream's optional out-pointers
pub struct FaceIntersectOutputs {
    /// `pOptThisCrvClasses`.
    pub this_crv_classes: bool,
    /// `pOptOtherCrvClasses`.
    pub other_crv_classes: bool,
    /// `pOptCC3DCrvs`.
    pub cc_3d_crvs: bool,
    /// `pOptThisCCUVCrvs`.
    pub this_cc_uv_crvs: bool,
    /// `pOptOtherCCUVCrvs`.
    pub other_cc_uv_crvs: bool,
}

/// `SmCurveClassification(pCurve, interval, NULL, tol)` (`cpUVCurve = NULL`; the remaining
/// arguments default: no interval storage, the curve not owned and current, no surfaces),
/// unit `intersect.curve_class_p4`.
pub fn new_curve_classification<O: ClassObject + 'static>(
    k: &Kernel,
    curve: O,
    interval: &Extent1d,
    uv_curve: Option<O>,
    tol: f64,
) -> Result<CurveClassification<O>> {
    CurveClassification::with_curve(
        k,
        &ClassificationInit {
            curve: Some(curve),
            interval: *interval,
            uv_curve,
            src_zone_tol_3d: zone_tol3d(k, tol),
            opt_data_size: 0,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            uv_curve2: None,
            ti: None,
        },
    )
}

// ---- the intersection table ----------------------------------------------------------------

/// The curves of one registered surface/surface intersection
/// (`SmIntersectionResults`): all five arrays exist together (`m_p3DCurves != NULL`)
/// or none does. `SmIntersectionResults()` is [`Default`] (no arrays).
#[derive(Debug, Clone, PartialEq)]
pub struct IntersectionResults<O> {
    /// `m_p3DCurves`, `m_pUVCurves1`, `m_pUVCurves2`, `m_pCurveTypes`, `m_pDeviations`.
    pub curves: Option<IntersectionCurves<O>>,
}

impl<O> Default for IntersectionResults<O> {
    fn default() -> Self {
        Self { curves: None }
    }
}

/// The five parallel arrays of an [`IntersectionResults`].
#[derive(Debug, Clone, PartialEq)]
pub struct IntersectionCurves<O> {
    /// `*m_p3DCurves`: the 3D intersection curves (null entries are an error when
    /// looked up).
    pub curves_3d: Vec<Option<O>>,
    /// `*m_pUVCurves1`: the UV trim curves on the B-rep surface (null allowed).
    pub uv_curves1: Vec<Option<O>>,
    /// `*m_pUVCurves2`: the UV trim curves on the other surface (null allowed).
    pub uv_curves2: Vec<Option<O>>,
    /// `*m_pCurveTypes`.
    pub curve_types: Vec<TsectCurveType>,
    /// `*m_pDeviations`.
    pub deviations: Vec<f64>,
}

impl<O> Default for IntersectionCurves<O> {
    fn default() -> Self {
        Self {
            curves_3d: Vec::new(),
            uv_curves1: Vec::new(),
            uv_curves2: Vec::new(),
            curve_types: Vec::new(),
            deviations: Vec::new(),
        }
    }
}

/// The table of pre-existing surface/surface intersections (`SmIntersectionTable`):
/// parallel lists of a B-rep surface, an other surface (null: "no intersections of
/// the B-rep surface other than the registered ones") and the results.
/// `SmIntersectionTable()` is [`Default`].
#[derive(Debug, Clone, PartialEq)]
pub struct IntersectionTable<O> {
    /// `m_vBrepSurfaces`.
    pub brep_surfaces: Vec<Option<O>>,
    /// `m_vOtherSurfaces`.
    pub other_surfaces: Vec<Option<O>>,
    /// `m_vResults`.
    pub results: Vec<IntersectionResults<O>>,
}

impl<O> Default for IntersectionTable<O> {
    fn default() -> Self {
        Self {
            brep_surfaces: Vec::new(),
            other_surfaces: Vec::new(),
            results: Vec::new(),
        }
    }
}

impl<O: Copy> IntersectionTable<O> {
    /// `~SmIntersectionTable`: deletes every curve of every result that has arrays
    /// (the 3D curve and both UV curves of each entry, when not null). Returns the
    /// curve handles deleted, in that order.
    #[must_use]
    pub fn destroy(mut self) -> Vec<O> {
        let mut deleted = Vec::new();
        for result in &mut self.results {
            if let Some(c) = result.curves.take() {
                for j in 0..c.curves_3d.len() {
                    // upstream indexes the UV arrays with the 3D array's index
                    let c3 = c.curves_3d.get(j).copied().flatten();
                    let u1 = c.uv_curves1.get(j).copied().flatten();
                    let u2 = c.uv_curves2.get(j).copied().flatten();
                    deleted.extend(c3);
                    deleted.extend(u1);
                    deleted.extend(u2);
                }
            }
        }
        deleted
    }
}

/// What [`TopologyIntersector::check_if_have_existing_ssi`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct ExistingSsi<O> {
    /// The status when the function failed after filling the outputs so far (`SER(SM_ERR)`
    /// for a registered 3D curve that is not a B-spline curve; the caller upstream
    /// ignores the status and reads `rbHaveExistingSSI`); `None` on success.
    pub status: Option<SolidError>,
    /// `rbHaveExistingSSI`.
    pub have_existing_ssi: bool,
    /// `r3DCurves`: copies of the registered 3D curves.
    pub curves_3d: Vec<Option<O>>,
    /// `rUVCurves1`: copies of the registered UV curves (the registered handle itself
    /// when it is not a B-spline curve).
    pub uv_curves1: Vec<Option<O>>,
    /// `rUVCurves2`.
    pub uv_curves2: Vec<Option<O>>,
    /// `rCurveTypes`.
    pub curve_types: Vec<TsectCurveType>,
    /// `rDeviations`.
    pub deviations: Vec<f64>,
}

impl<O> Default for ExistingSsi<O> {
    fn default() -> Self {
        Self {
            status: None,
            have_existing_ssi: false,
            curves_3d: Vec::new(),
            uv_curves1: Vec::new(),
            uv_curves2: Vec::new(),
            curve_types: Vec::new(),
            deviations: Vec::new(),
        }
    }
}

/// What [`certified_vertex_gaps`] returns.
pub struct CertifiedGaps<O> {
    /// The edges to grow, each with its tolerance.
    pub edges: Vec<(O, f64)>,
    /// The raise each of those growths gives the edge's two vertices: each vertex with
    /// the edge's tolerance.
    pub raised: Vec<(O, f64)>,
    /// The vertex's cover (twice its largest gap) with its reach, and its stored tolerance;
    /// `None` for an object that is no vertex.
    pub cover: Option<(Growth<O>, f64)>,
}

/// Not upstream (#15718): the first of `growths` whose grown ball would reach one of its far
/// vertices, judged against every growth at once, with the tolerance below which it would
/// fit ([`room_left`]); `None` when all fit. A far vertex that grows too is taken at its
/// grown tolerance (the larger of it and its stored one), so two growths that each fit
/// beside the other's old ball but overlap together are refused, and the growths are
/// applied all or none. A NaN distance passes no test and refuses.
pub fn first_reaching<K: Copy + PartialEq>(
    growths: &[Growth<K>],
) -> Option<(K, f64, Option<f64>)> {
    for g in growths {
        let reach: Vec<(f64, f64)> = g
            .reach
            .iter()
            .map(|&(far, apart, stored)| {
                let grown = growths
                    .iter()
                    .filter(|h| far == Some(h.vertex))
                    .fold(stored, |t, h| t.max(h.tolerance));
                (apart, grown)
            })
            .collect();
        if !reach
            .iter()
            .all(|&(apart, far_tol)| g.tolerance + far_tol < apart)
        {
            return Some((g.vertex, g.tolerance, room_left(&reach)));
        }
    }
    None
}

/// Not upstream (#15718): the tolerance a vertex's ball may have without reaching any of
/// the vertices in `reach` (each a lower bound of its distance, and its own tolerance):
/// the smallest distance less tolerance, or `None` when that is not positive or any value
/// is NaN (no tolerance fits).
pub(crate) fn room_left(reach: &[(f64, f64)]) -> Option<f64> {
    let mut fits = f64::INFINITY;
    for &(apart, far_tol) in reach {
        let room = apart - far_tol;
        if room.is_nan() {
            return None;
        }
        fits = fits.min(room);
    }
    (fits > 0.0).then_some(fits)
}

/// Not upstream: the vertices of one definition as one vertex (`relate` gives each the
/// larger tolerance): every cover of `members` (each with its stored tolerance) at the
/// largest of them, for the members that tolerance raises. `None` when a cover is NaN:
/// that vertex's gaps are not known, so no tolerance is known to cover them, and the
/// group is refused whole rather than raised to a mate's cover.
pub fn shared_cover<K>(members: Vec<(Growth<K>, f64)>) -> Option<Vec<Growth<K>>> {
    let mut shared = f64::NEG_INFINITY;
    for (g, _) in &members {
        if g.tolerance.is_nan() {
            return None;
        }
        shared = shared.max(g.tolerance);
    }
    Some(
        members
            .into_iter()
            .filter(|&(_, own)| shared > own)
            .map(|(mut g, _)| {
                g.tolerance = shared;
                g
            })
            .collect(),
    )
}

/// Not upstream: the growths the `raises` give (an exact edge growth cascades its
/// tolerance to its two vertices): the raised vertex and each vertex it becomes one with
/// (`merged_with`, itself among them; `relate` gives them the larger tolerance) take the
/// raise wherever it passes their stored tolerance, each judged against its own reach from
/// its own point (`reach_of(vertex, its mates)`, [`merged_reach`]), as a cover is.
///
/// # Errors
///
/// Those of `reach_of`.
pub fn raise_growths<O: Copy + Ord>(
    raises: &[(O, f64)],
    merged_with: &BTreeMap<O, Vec<O>>,
    mut reach_of: impl FnMut(O, &[O]) -> Result<Option<(Reach<O>, f64)>>,
) -> Result<Vec<Growth<O>>> {
    let mut out = Vec::new();
    for &(x, tolerance) in raises {
        let group = merged_with.get(&x).map_or_else(|| vec![x], Clone::clone);
        for &m in &group {
            let mates: Vec<O> = group.iter().copied().filter(|&o| o != m).collect();
            let Some((reach, own)) = reach_of(m, &mates)? else {
                continue;
            };
            // a NaN raise is kept, and `first_reaching` refuses it
            if tolerance > own || tolerance.is_nan() {
                out.push(Growth {
                    vertex: m,
                    tolerance,
                    reach,
                });
            }
        }
    }
    Ok(out)
}

/// Not upstream (WR-306): the growths of the raise that makes each vertex of an absorbing
/// vertex definition's pair cover the other (`sides`: each vertex's B-rep, id and raised
/// tolerance), keyed by the side (0 or 1) and the vertex. A side grows only past its stored
/// tolerance (the raise only grows). The two become one vertex, so each growth's reach is
/// the far vertex of every edge of either vertex, with a lower bound of its distance from
/// the growing vertex's point (less its rounding) and its stored tolerance: the caller
/// refuses the raise when [`first_reaching`] finds a ball that reaches one, as the
/// certified gaps' growths are refused.
///
/// # Errors
///
/// Those of the topology walks.
pub fn absorbed_pair_growths(
    sides: [(&Brep, VertexId, f64); 2],
) -> Result<Vec<Growth<(usize, VertexId)>>> {
    let mut growths = Vec::new();
    for (i, &(b, v, raised)) in sides.iter().enumerate() {
        let own = b.vertex(v)?;
        if raised <= own.tolerance {
            continue;
        }
        let point = own.point;
        let mut reach = Vec::new();
        for (j, &(ob, ov, _)) in sides.iter().enumerate() {
            for e in vertex::edges(ob, ov, None)? {
                let far = edge::other_vertex(ob, e, Some(ov))?;
                if let Some(far) = far.filter(|&f| f != ov) {
                    let f = ob.vertex(far)?;
                    // the distance less its rounding: a lower bound
                    let apart =
                        point.distance(f.point) - gamma(8) * (point.length() + f.point.length());
                    reach.push((Some((j, far)), apart, f.tolerance));
                }
            }
        }
        growths.push(Growth {
            vertex: (i, v),
            tolerance: raised,
            reach,
        });
    }
    Ok(growths)
}

/// What [`test_and_split_two_edges`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct SplitTwoEdges<O> {
    /// `rdDistToEdge` (always set).
    pub dist_to_edge: f64,
    /// `rdMinUnstitched` (always set).
    pub min_unstitched: f64,
    /// `rNewVerts`: the surviving glued vertices.
    pub new_verts: Vec<O>,
    /// `rNewEdges1`: the edges split off the first edge (a null entry where
    /// `MakeVertexSplitEdge` returned no edge, as upstream's list).
    pub new_edges1: Vec<Option<O>>,
    /// `rNewEdges2`: the edges split off the second edge (null entries as in
    /// `new_edges1`).
    pub new_edges2: Vec<Option<O>>,
}

/// Why [`test_and_imprint_face`] did not imprint (`sReasonType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Reason {
    /// `NO_REASON`.
    #[default]
    NoReason,
    /// `FAR_FROM_GEOM`.
    FarFromGeom,
    /// `CLOSE_TO_BOUNDARY`.
    CloseToBoundary,
}

/// What [`test_and_imprint_face`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct ImprintFace<O> {
    /// `reReason`.
    pub reason: Reason,
    /// `rdDistToFace` (always set).
    pub dist_to_face: f64,
    /// `rpNewVertex`.
    pub new_vertex: Option<O>,
}

/// What [`TopologyIntersector::imprint_intersections_reporting_edits`] returns.
#[derive(Debug)]
pub struct ImprintOutcome<O> {
    /// The curve handles deleted.
    pub deleted: Vec<O>,
    /// `eRetStat`: the first failing imprint or glue status.
    pub status: Result<()>,
    /// Whether a failing imprint may have edited a B-rep. False when every failure was
    /// an edge definition that stopped before its first edit (no final vertex, or a
    /// `MakeEdgeInFace` that finds no vertex sector), which leaves the B-reps as they
    /// were, or a failing `GlueCoincidentBrepVertices`, which upstream goes on past.
    pub failure_edited: bool,
}

/// What [`TopologyIntersector::vertex_face_intersect`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct VertexFaceIntersect<O> {
    /// `rProcessedVerts`: the glued vertices set to null in the input list.
    pub processed_verts: Vec<O>,
    /// `rProcessedFaces`.
    pub processed_faces: Vec<O>,
    /// `rdMaxVertexGap`.
    pub max_vertex_gap: f64,
    /// `rdMinUnstitchedVertGap`.
    pub min_unstitched_vert_gap: f64,
}

/// What [`TopologyIntersector::edge_face_intersect`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeFaceIntersect<O> {
    /// `rNewVerts` (a null entry where `MakeVertexSplitEdge` returned no vertex, as
    /// upstream's list).
    pub new_verts: Vec<Option<O>>,
    /// `rSplitEdges`: input edges that were split.
    pub split_edges: Vec<O>,
    /// `rNewEdges` (a null entry, added once, where `MakeVertexSplitEdge` returned no
    /// edge, as upstream's list).
    pub new_edges: Vec<Option<O>>,
    /// `rProcessedFaces`.
    pub processed_faces: Vec<O>,
    /// `rdMaxVertexGap`.
    pub max_vertex_gap: f64,
    /// `rdMinUnstitchedVertGap`.
    pub min_unstitched_vert_gap: f64,
}

/// What [`TopologyIntersector::face_face_intersect`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceFaceIntersect<O> {
    /// `rProcessedFaces`.
    pub processed_faces: Vec<O>,
    /// `rNewFaces`.
    pub new_faces: Vec<O>,
    /// `rNewEdges` (a null entry where `MakeEdgeInFace` failed, as upstream's list).
    pub new_edges: Vec<Option<O>>,
    /// `rdMaxGap` (`NotUsed`: always 0).
    pub max_gap: f64,
    /// `rdMinUnstitched` (`NotUsed`: always `SM_BIG_DOUBLE`).
    pub min_unstitched: f64,
}

/// What [`TopologyIntersector::face_face_coincidence`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceFaceCoincidence<O> {
    /// `rProcessedFaces`: the surviving coincident faces.
    pub processed_faces: Vec<O>,
    /// `rDeletedFaces`.
    pub deleted_faces: Vec<O>,
    /// `rdMaxGap`.
    pub max_gap: f64,
    /// `rdMinUnstitched`.
    pub min_unstitched: f64,
}

// ---- the file-static helpers ------------------------------------------------------------------

/// `sm_CanImprint`: whether a point classification type can be imprinted (region,
/// face, edge or vertex).
#[must_use]
pub fn can_imprint(t: PointClassType) -> bool {
    matches!(
        t,
        PointClassType::Region
            | PointClassType::Face
            | PointClassType::Edge
            | PointClassType::Vertex
    )
}

/// `sm_FindFirstLowestDimensionSol`: the index of the first solution whose first
/// object is of the lowest dimension present (a vertex, else an edge, else a face);
/// `solutions.len()` when there is no usable solution (none, or none of those kinds
/// among several).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a solution without a first object (upstream
/// dereferences null).
pub fn find_first_lowest_dimension_sol<O: SolutionObject>(
    solutions: &SolutionArray<O>,
) -> Result<usize> {
    let mut which_sol = 0usize; // Index of solution to use.

    let num_sols = solutions.len();
    if num_sols < 1 {
        return Ok(num_sols); // Indicates no usable results.
    }

    if num_sols > 1 {
        which_sol = num_sols; // Would indicate nothing found.

        // Choose the lowest-dimension result: Vertex, then Edge, then Face.
        let mut which_v = num_sols;
        let mut which_e = num_sols;
        let mut which_f = num_sols;

        // Use the first one found (of each type).
        for (ii, sol) in solutions.as_slice().iter().enumerate() {
            let kind = sol
                .objects
                .first()
                .copied()
                .flatten()
                .ok_or(SolidError::InvalidInput {
                    operation: OP_LOWEST,
                    reason: "solution without objects",
                })?
                .kind();

            if kind == ObjectKind::Vertex {
                which_v = ii;
                break; // Done: use first.
            } else if kind == ObjectKind::Edge {
                if which_e == num_sols {
                    which_e = ii;
                }
            } else if kind == ObjectKind::Face && which_f == num_sols {
                which_f = ii;
            }
        } // end iter every solution

        // lWhichSol defaults to lNumSols if there are none of these,
        // that should not happen (SM_ASSERT; SE(SM_ERR) only reports).
        if which_v < num_sols {
            which_sol = which_v;
        } else if which_e < num_sols {
            which_sol = which_e;
        } else if which_f < num_sols {
            which_sol = which_f;
        }
    } // end more than 1 solution check

    Ok(which_sol)
}

// ---- face caches of the topology solves (smsurf_GetSurfaceCache through GetFace) --------

/// The handle of each entity of one B-rep (see [`IntersectorBrep::face_entity_handles`]).
pub type EntityHandles<O> = Box<dyn Fn(EntityRef) -> Result<O>>;

/// A face lent mutably for its surface's trimmed cache
/// ([`IntersectorBrep::face_cache_target`]).
pub struct FaceCacheTarget<'a, O> {
    /// The B-rep holding the face.
    pub brep: &'a mut Brep,
    /// The face.
    pub face: FaceId,
    /// The handle of the face's surface.
    pub surface: O,
    /// The handle of each entity of `brep`.
    pub handles: EntityHandles<O>,
    /// The entity each handle of `brep` names (the inverse of `handles`).
    pub entities: Box<dyn Fn(O) -> Result<EntityRef>>,
}

/// The cache a solve's `GetTree` of a face reads ([`FaceCacheTarget::prepare_tree`]).
#[derive(Debug)]
pub enum SolveTree<O> {
    /// A copy, in the solve's handles, of the tree the face's surface keeps (#24801).
    Kept(SurfaceCache<O>),
    /// The solve's own build ([`prepare_face_trim_cache`]).
    Built(PreparedTrimCache<O>),
}

impl<O: Copy + PartialEq> SolveTree<O> {
    pub const fn base(&self) -> &SurfaceCache<O> {
        match self {
            Self::Kept(cache) => cache,
            Self::Built(prepared) => prepared.cache.base(),
        }
    }
}

impl<O: Copy + PartialEq> FaceCacheTarget<'_, O> {
    /// The face's tree for a solve's `GetTree`. On a standing face (editing off, the
    /// surface's owner set) the solve reads a copy of the tree the face's surface keeps;
    /// when it has none yet, the solve's own build becomes that kept tree
    /// ([`adopt_prepared_tree`]), so each face state's tree is built once across solves,
    /// as upstream's `GetTree` builds it once on the surface's cache. Other faces get
    /// the solve's own build, which [`solve_with_face_caches_keeping_trees`] may keep
    /// after the solve.
    pub fn prepare_tree(mut self, k: &Kernel) -> Result<SolveTree<O>> {
        // An edit can expose intermediate topology, or temporarily clear the
        // surface's owner. Those solves prepare their own cache as before.
        let standing =
            !self.brep.editing_enabled() && !self.brep.is_surface_owner_cleared(self.face);
        if standing {
            if let Some(cache) = self.kept_tree(k)? {
                return Ok(SolveTree::Kept(cache));
            }
        }
        let prepared = prepare_face_trim_cache(
            k,
            self.brep,
            self.face,
            self.surface,
            &*self.handles,
            &*self.entities,
        )?;
        if standing {
            ignore_soft(self.keep(k, &prepared))?;
        }
        Ok(SolveTree::Built(prepared))
    }

    fn kept_tree(&mut self, k: &Kernel) -> Result<Option<SurfaceCache<O>>> {
        kept_face_tree(k, self.brep, self.face, self.surface, |entity| {
            let handle = (self.handles)(entity)?;
            if (self.entities)(handle)? != entity {
                return Err(SolidError::invalid_input(
                    OP_FACE_CACHES,
                    "handle and entity mappings are not inverse",
                ));
            }
            Ok(handle)
        })
    }

    /// Makes `prepared` the tree the face's surface keeps, when that cache is new.
    fn keep(&mut self, k: &Kernel, prepared: &PreparedTrimCache<O>) -> Result<()> {
        let mut lease = crate::query::face::p2::face_surface_cache(k, self.brep, self.face)?;
        if lease.trimmed {
            if let Some(cache) = adopt_prepared_tree(
                k,
                self.brep,
                self.face,
                self.surface,
                &*self.entities,
                &lease.cache,
                prepared,
            ) {
                lease.cache = cache;
            }
        }
        lease.release();
        Ok(())
    }
}

impl<O> core::fmt::Debug for FaceCacheTarget<'_, O> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FaceCacheTarget")
            .field("face", &self.face)
            .finish_non_exhaustive()
    }
}

pub const OP_FACE_CACHES: &str = "boolean::topology_intersector::p1::solve_with_face_caches";

/// The face surface caches a topology solve has asked for, by face handle: each
/// built once on the face's B-rep by [`solve_with_face_caches`] (or the failure of
/// that build), and the faces the attempt asked for that have none yet (with whether
/// it asked for the tree, a solve's `GetTree`, or only the cache's state bits).
pub struct FaceCaches<O> {
    pub pending: RefCell<Vec<(O, bool)>>,
    /// The caches for a `GetTree`: kept trees' copies or whole trimmed caches built
    /// (the solve reads their base).
    pub built: BTreeMap<O, Result<SolveTree<O>>>,
    /// The caches as `smsurf_GetSurfaceCache` hands them to `GlobalPointSolve`'s
    /// fast-drop face test before any `GetTree` ([`prepare_face_surface_cache_state`]).
    pub states: BTreeMap<O, Result<SurfaceCache<O>>>,
    /// The faces whose cache the attempt has asked for with its tree so far: from then
    /// on upstream's cache, kept with the surface, has its tree.
    pub tree_requested: RefCell<BTreeSet<O>>,
    /// UV trim curves the face classifications of the solve asked for
    /// (`SmEdgeuse::GetOrCreateUVTrimCurve`), made on the B-rep between attempts.
    pub trims: crate::query::brep::RayPreparation,
    /// The faces the classifications of the attempt resolved to B-rep entities, from
    /// which the face owning a trim request's edge use is found.
    pub classified_faces: RefCell<Vec<O>>,
    /// (not upstream) The searches of the certified line pass the solve has made, kept
    /// over its attempts: an attempt after a cache is built or a trim made runs the solve
    /// again from its start, and its line solves repeat the searches of the attempts before
    /// it on the same inputs ([`LinePasses`]).
    pub line_passes: RefCell<LinePasses>,
}

/// The solve's build `prepared` of face `f`'s trimmed cache as the cache `f`'s surface
/// keeps, when `fresh` (the kept cache the lookup just made) has nothing built yet and
/// `prepared` has its tree: `prepared` with its handles mapped to `f`'s topology
/// (`surface` names the face's surface, which the kept cache names by the face), its
/// surface taking the owner and cache slot of `fresh`'s and its face binding `fresh`'s.
/// `None` when the kept cache must be built: it was reused, its UV domain is not the one
/// `prepared` had before its tree build (a UV trim made after that build moved it), the
/// surface's owner is cleared (the kept cache is then built without the face), a
/// tolerance the build read changed since (a vertex tolerance a later solve raised
/// widens the vertex extents and the domain), or a handle of `prepared` does not map.
pub fn adopt_prepared_tree<O: Copy + PartialEq>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    surface: O,
    entities: &dyn Fn(O) -> Result<EntityRef>,
    fresh: &TrimSrfCache<EntityRef>,
    prepared: &PreparedTrimCache<O>,
) -> Option<TrimSrfCache<EntityRef>> {
    if !fresh.is_unbuilt()
        || prepared.uv_domain_before_tree != fresh.base().uv_domain()
        || prepared.cache.base().tree().is_none()
        || b.is_surface_owner_cleared(f)
        || !prepared.cache.base().trimmed_dispatch
        || prepared.build_tolerances.is_none()
    {
        return None;
    }
    let tolerances = face_build_tolerances(k, &BrepCacheFace { b, f }).ok()?;
    if prepared.build_tolerances.as_ref() != Some(&tolerances) {
        return None;
    }
    let mut cache = prepared
        .cache
        .map_handles(|o| {
            if o == surface {
                Ok(EntityRef::Face(f))
            } else {
                entities(o)
            }
        })
        .ok()?;
    let kept = fresh.base().surface();
    cache.base_mut().surface_mut().adopt_owner_of(kept);
    cache.base_mut().surface_mut().share_cache_slot_of(kept);
    // (the face binding is made with the cache, before its tree: the kept one's)
    cache.base_mut().take_trimmed_face_of(fresh.base());
    Some(cache)
}

/// The candidate face whose B-rep `requested_on` accepts and whose loop uses hold `eu`
/// (`SmEdgeuse::GetLoopuse`, `SmLoopuse::GetFaceuse`, `GetFace`).
pub fn trim_owner_face<O: Copy>(
    candidates: &[(O, &Brep, FaceId)],
    requested_on: impl Fn(&Brep) -> bool,
    eu: crate::topology::EdgeuseId,
) -> Option<O> {
    for &(face, b, f) in candidates {
        if !requested_on(b) {
            continue;
        }
        let owner = match crate::topology::edgeuse::p1::loopuse(b, eu) {
            Ok(Some(lu)) => crate::topology::loopuse::faceuse(b, lu).and_then(|fu| {
                fu.map_or(Ok(None), |fu| {
                    crate::topology::edgeuse::p1::faceuse_face(b, fu)
                })
            }),
            Ok(None) | Err(_) => Ok(None),
        };
        if owner.ok().flatten() == Some(f) {
            return Some(face);
        }
    }
    None
}

/// The faces whose caches a solve built with `GetTree`, in build order, each with that
/// build when it succeeded.
pub type BuiltWithTree<O> = Vec<(O, Option<PreparedTrimCache<O>>)>;

pub fn new_face_caches<O>() -> FaceCaches<O> {
    FaceCaches {
        pending: RefCell::new(Vec::new()),
        built: BTreeMap::new(),
        states: BTreeMap::new(),
        tree_requested: RefCell::new(BTreeSet::new()),
        trims: crate::query::brep::RayPreparation::default(),
        classified_faces: RefCell::new(Vec::new()),
        line_passes: RefCell::new(LinePasses::default()),
    }
}

/// Copies the paired geometry before insertion consumes it. Keep the original
/// parameterisation: the edge's interval selects the same piece of both curves.
/// A missing or stale UV curve leaves projection to `MakeEdgeInFace`.
pub fn copy_intersection_edge_curves<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc: &CurveClassification<O>,
) -> Result<(Curve, Option<Curve>)> {
    let curve_3d = cc.curve().ok_or(dangling("classification without curve"))?;
    let copy = geometry
        .curve(curve_3d)
        .ok_or(dangling("curve handle cannot be resolved"))?
        .copy(k)?;
    let uv_copy = cc
        .uv_curve1()
        .map(|uv| {
            geometry
                .curve(uv)
                .ok_or(dangling("UV curve handle cannot be resolved"))?
                .copy(k)
        })
        .transpose()?;
    Ok((copy, uv_copy))
}

// ---- mate storage of the merge stages (co-ported by boolean.merge_p1, PR #163) -----------

// The same SetSubset operation for generic handles and the concrete merge adapter.
pub fn set_subset_objects<O: Copy + Ord>(
    subset: &mut Option<BTreeSet<O>>,
    subset_geometry: &[O],
) {
    // clear out any old Subset SmMapPtrToPtr object
    *subset = None;

    // size the new array
    if !subset_geometry.is_empty() {
        *subset = Some(BTreeSet::new());
    }

    // for every Object in the subset make a subset entry
    if let Some(set) = subset {
        for &obj in subset_geometry {
            set.insert(obj);
        }
    }
}

pub fn common_mates<I: Copy>(
    order: impl IntoIterator<Item = I>,
    mate: impl Fn(I) -> Option<I>,
) -> (Vec<I>, Vec<I>) {
    let mut out = (Vec::new(), Vec::new());
    for id in order {
        if let Some(other) = mate(id) {
            out.0.push(id);
            out.1.push(other);
        }
    }
    out
}

/// The same mate relationship viewed in both operand directions: the `m_pBToO` /
/// `m_pOToB` pair over one kind of operand-local [`Brep`] arena id, as the merge
/// stages hold it.
#[derive(Debug, Clone)]
pub struct MateMap<I> {
    pub to_other: BTreeMap<I, I>,
    pub to_primary: BTreeMap<I, I>,
}

impl<I> Default for MateMap<I> {
    fn default() -> Self {
        Self {
            to_other: BTreeMap::new(),
            to_primary: BTreeMap::new(),
        }
    }
}

impl<I: Ord + Copy> MateMap<I> {
    /// `GetOtherMate`: the mate of a primary operand id.
    pub fn other(&self, primary: I) -> Option<I> {
        self.to_other.get(&primary).copied()
    }

    /// `GetBrepMate`: the mate of an other operand id.
    pub fn primary(&self, other: I) -> Option<I> {
        self.to_primary.get(&other).copied()
    }

    /// Primary-to-other projection, borrowed by the shared merge helpers.
    #[must_use]
    pub fn primary_to_other(&self) -> &BTreeMap<I, I> {
        &self.to_other
    }

    /// Other-to-primary projection, borrowed by the shared merge helpers.
    #[must_use]
    pub fn other_to_primary(&self) -> &BTreeMap<I, I> {
        &self.to_primary
    }

    /// `GetMappedBrepObjects` for this typed class, in other-handle order.
    #[must_use]
    pub fn mapped_primary(&self) -> Vec<I> {
        self.to_primary.values().copied().collect()
    }

    /// `GetCommonEdges` / `GetCommonVertices`, preserving the supplied B-rep list order.
    #[must_use]
    pub fn common(&self, order: impl IntoIterator<Item = I>) -> (Vec<I>, Vec<I>) {
        common_mates(order, |id| self.other(id))
    }

    /// Record an established pair. Conflicting pairs fail before either map changes.
    /// New geometry is related with [`Relations::relate_vertices`] (`Relate`, with its
    /// tolerance updates) instead.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when either id already has a different mate.
    pub fn record(&mut self, primary: I, other: I) -> Result<()> {
        // (a typed id carries no B-rep to place it by)
        let side = if self.other(primary).is_some_and(|v| v != other) {
            Some(RelateSide::Brep)
        } else if self.primary(other).is_some_and(|v| v != primary) {
            Some(RelateSide::Other)
        } else {
            None
        };
        if let Some(side) = side {
            return Err(SolidError::boolean_relate_conflict(
                "boolean::topology_intersector::p1::record",
                side,
                PlacedEntity::Unplaced,
                PlacedEntity::Unplaced,
                PlacedEntity::Unplaced,
            ));
        }
        self.to_other.insert(primary, other);
        self.to_primary.insert(other, primary);
        Ok(())
    }

    /// Drops the pair of a primary operand id, both directions; its former mate, if any.
    pub fn forget(&mut self, primary: I) -> Option<I> {
        let other = self.to_other.remove(&primary)?;
        self.to_primary.remove(&other);
        Some(other)
    }
}

/// A vertex of an arena B-rep placed by its point, for a relate refusal.
pub fn place_vertex(b: &Brep, v: VertexId) -> PlacedEntity {
    b.vertex(v)
        .map_or(PlacedEntity::Unplaced, |v| PlacedEntity::Vertex(v.point))
}

/// An edge of an arena B-rep placed by its vertices' points, for a relate refusal.
pub fn place_edge(b: &Brep, e: EdgeId) -> PlacedEntity {
    let start = edge::vertex(b, e).ok().flatten();
    let end = start.and_then(|s| edge::other_vertex(b, e, Some(s)).ok().flatten());
    let point = |v: Option<VertexId>| v.and_then(|v| b.vertex(v).ok()).map(|v| v.point);
    match (point(start), point(end)) {
        (Some(a), Some(z)) => PlacedEntity::Edge(a, z),
        _ => PlacedEntity::Unplaced,
    }
}
