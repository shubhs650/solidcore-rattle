// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::api_brep` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::boolean::merge::MergeOptions;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::kernel::Kernel;
use crate::surface::surface::Surface;
use crate::topology::brep::p1::{self as brep_p1, BoundaryTessellation};
use crate::topology::brep::p2::CopyNotifyState;
use crate::topology::{Brep, EdgeId};

/// The planar 2D boolean operations of [`boolean_2d`] (`Sm2DBooleanOperationType`).
pub use crate::primitive::primitive_creation::p1::Boolean2d;

pub const OP_BOOLEAN: &str = "boolean::api_brep::boolean";
pub const OP_MERGE_BREPS: &str = "boolean::api_brep::merge_breps";
pub const OP_PIECEWISE: &str = "boolean::api_brep::piecewise_merge";

/// The outcome of a two-B-rep boolean ([`boolean`], [`boolean_with_options`]).
#[derive(Debug)]
pub struct BooleanOutcome {
    /// `rpResult`: the first operand, modified in place by the merge.
    pub result: Brep,
    /// The second operand when the operation keeps it (`SM_BO_PARTIAL_MERGE`,
    /// `SM_BO_IMPRINT_CLASSIFY`, or [`MergeOptions::keep_other_brep`]); `None` when
    /// upstream deletes it.
    pub other: Option<Brep>,
}

/// The outcome of a successful [`boolean_2d`].
#[derive(Debug)]
pub enum Boolean2dOutcome {
    /// `rpResult`: the first operand, modified; the second was consumed.
    Result(Brep),
    /// An operand has no faces: upstream succeeds without assigning `rpResult` or
    /// deleting the second operand, so both come back unchanged.
    Unassigned {
        /// The first operand.
        brep1: Brep,
        /// The second operand (boxed: keeps the variants of similar size).
        brep2: Box<Brep>,
    },
}

/// The outcome of [`piecewise_merge`].
#[derive(Debug)]
pub struct PiecewiseMergeOutcome {
    /// `rpResult`: the first operand, modified.
    pub result: Brep,
    /// The second operand, imprinted but not deleted.
    pub other: Brep,
}

/// The outputs of [`boolean_lists`].
pub use crate::boolean::merge::p3::BooleanListsResult;

/// Validates a public N-ary boolean input list without consuming it
/// (`SmApiMergeBrepsInputsAreValid`): at least two B-reps. Upstream also rejects a
/// `NULL` or repeated entry, which owned values cannot be.
pub fn merge_breps_inputs_are_valid(breps: &[Brep]) -> bool {
    breps.len() >= 2
}

/// Maps the public boolean operation to `SmMerge::merge_breps`' legacy zero-based
/// operation selector (`SmApiMergeBrepsKernelOperation`): union 0, intersection 1,
/// difference 2, merge 3; `None` for every other operation.
pub fn merge_breps_kernel_operation(operation: BooleanOperation) -> Option<u32> {
    match operation {
        BooleanOperation::Union => Some(0),
        BooleanOperation::Intersection => Some(1),
        BooleanOperation::Difference => Some(2),
        BooleanOperation::Merge => Some(3),
        _ => None,
    }
}

/// Validates the operands of a two-B-rep boolean before the kernel modifies or
/// deletes either of them (`SmApiValidateBooleanOperands`). `SM_BO_EXTRACT_SEPARATE`
/// has no single result (upstream's kernel deletes both inputs and leaves the pieces
/// in `SmMerge` members that nothing frees). Upstream also rejects a `NULL` operand
/// and the same B-rep twice, which owned values cannot be.
pub fn validate_boolean_operands(operation: BooleanOperation) -> Result<()> {
    if operation == BooleanOperation::ExtractSeparate {
        return Err(SolidError::invalid_input(
            OP_BOOLEAN,
            "SM_BO_EXTRACT_SEPARATE has no single result",
        ));
    }
    Ok(())
}

/// Which `SmMerge` method a two-B-rep entry point runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MergeMethod {
    /// `ManifoldBoolean` when both operands are manifold solids
    /// (`SmBrep::IsManifoldSolid`), else `NonManifoldBoolean`.
    ByOperands,
    /// `NonManifoldBoolean` (`SmApiNonManifoldBoolean`).
    NonManifold,
}

/// One edge of a boolean operand, as [`glue_self_touching_edges`] compares them: its
/// vertices (the lower index first), its shell, its faces, whether a face lies on both sides
/// of it, and its curve's kind (the shell, faces, crack flag and kind only for an edge that
/// shares its vertices with another).
pub struct TouchingEdge {
    pub edge: EdgeId,
    pub start: crate::topology::VertexId,
    pub ends: (u32, u32),
    pub shell: Option<crate::topology::ShellId>,
    pub faces: Vec<crate::topology::FaceId>,
    /// A face on both sides of the edge (more than two of its edge uses on one face: the
    /// kernel's crack edge, which its check refuses glued to another edge).
    pub crack: bool,
    pub kind: Option<core::mem::Discriminant<crate::curve::curve::p2::CurveKind>>,
}

impl TouchingEdge {
    /// Whether `other` may be a second copy of this edge, before its geometry is compared:
    /// the same vertices and curve kind, both on faces (not wires), and neither a crack edge
    /// (a face on both sides of it). The faces against those already glued are checked by
    /// [`copy_pairs`]. The shells may differ: the record round trip leaves a solid touching
    /// itself in two shells joined along the line, and the kernel shares one edge between
    /// shells that touch.
    pub fn may_copy(&self, other: &Self) -> bool {
        self.shell.is_some()
            && other.shell.is_some()
            && !self.crack
            && !other.crack
            && self.ends == other.ends
            && self.kind.is_some()
            && self.kind == other.kind
    }
}

/// `b`'s NURB as [`coincidence_bound`] takes it: itself for a non-rational one, and for a
/// rational one its non-rational twin with the bound of how far the two are apart at any
/// parameter ([`unweighted`](crate::nurbs::crv_deviation::unweighted)), which a bound through
/// the twin grows by. `None` for a NURB the twin refuses (2D, a weight not positive).
pub fn plain_nurb(
    b: &crate::nurbs::b_spline_curve::BSplineCurve,
) -> Option<(crate::nurbs::crv_basic::Curve, f64)> {
    crate::nurbs::crv_deviation::unweighted(b.nurb_ref().ok()?).ok()
}

/// The bound `h` through the non-rational twins grown by their distance `d` from the edges'
/// own curves, rounded up; `None` past the largest number.
pub fn grown(h: f64, d: f64) -> Option<f64> {
    if d == 0.0 {
        return Some(h);
    }
    let bound = (h + d) * (1.0 + crate::nurbs::math::gamma(1));
    bound.is_finite().then_some(bound)
}

/// [`coincidence_bound`] of the NURBs `a` over `ia` and `b` over `ib` through the circle of
/// `e`'s center, axes and X radius; `None` without one.
pub fn about_circle(
    e: &crate::curve::ellipse::Ellipse,
    a: &crate::nurbs::b_spline_curve::BSplineCurve,
    ia: &crate::geom::extent1d::Extent1d,
    b: &crate::nurbs::b_spline_curve::BSplineCurve,
    ib: &crate::geom::extent1d::Extent1d,
) -> Option<f64> {
    use crate::nurbs::circle_deviation::{hausdorff_about_circle, RefCircle};
    let position = e.position();
    let circle = RefCircle {
        center: position.origin(),
        x_axis: position.x_axis(),
        y_axis: position.y_axis(),
        radius: e.radius_x,
    };
    let (na, nb) = (a.nurb_ref().ok()?, b.nurb_ref().ok()?);
    hausdorff_about_circle(na, [ia.min(), ia.max()], nb, [ib.min(), ib.max()], &circle)
        .ok()
        .flatten()
}

/// Whether every pair of copies in `needed` ended in one edge: the edges are joined by the
/// pairs `glued` glued (`(surviving, deleted)`, each copy glued into the first of its bucket),
/// so two copies are one edge when the glued pairs connect them, directly or through a third
/// glued into both. A pair the edge glue left apart (a third copy within the tolerance of a
/// second but not of the first) fails it, and [`glue_self_touching_edges`] then undoes the
/// vertex glues.
pub fn copies_all_glued(needed: &[(EdgeId, EdgeId)], glued: &[(EdgeId, EdgeId)]) -> bool {
    use std::collections::BTreeMap;

    let mut into: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for &(surviving, deleted) in glued {
        into.insert(deleted, surviving);
    }
    // the edge a copy ended in: a chain no longer than the number of glued pairs
    let last = |mut e: EdgeId| {
        for _ in 0..=into.len() {
            match into.get(&e) {
                Some(&s) if s != e => e = s,
                _ => break,
            }
        }
        e
    };
    needed.iter().all(|&(x, y)| last(x) == last(y))
}

/// The vertex glues [`glue_self_touching_edges`] makes before gluing the copies of a line a
/// solid touches itself along whose copies do not share their vertices, and those edge pairs,
/// which the edge glue must then glue.
pub struct SplitEndJoins {
    /// `(keep, delete)`: each vertex glued into the vertex of the lowest index in its join
    /// class (the vertices the copies' ends join, transitively), in the order to glue them.
    pub vertices: Vec<(crate::topology::VertexId, crate::topology::VertexId)>,
    /// The copies whose ends the vertex glues join.
    pub edges: Vec<(EdgeId, EdgeId)>,
}

/// 2^s, exactly, for a normal power of two; `None` outside the normal exponents.
pub fn power_of_two(s: i32) -> Option<f64> {
    let biased = u64::try_from(s.checked_add(1023)?).ok()?;
    (1..=2046)
        .contains(&biased)
        .then(|| f64::from_bits(biased << 52))
}

/// The vertex `v` is joined to in `root` ([`split_end_joins`]): the end of its chain, which is
/// no longer than the number of vertices joined.
pub fn join_root(
    root: &std::collections::BTreeMap<crate::topology::VertexId, crate::topology::VertexId>,
    mut v: crate::topology::VertexId,
) -> crate::topology::VertexId {
    for _ in 0..=root.len() {
        match root.get(&v) {
            Some(&r) if r != v => v = r,
            _ => break,
        }
    }
    v
}

/// The shell of an edge's first face use, its faces (each once) and whether it is a crack
/// edge (a face on both sides of it: more than two of its uses on one face), as
/// [`glue_copies_sharing_ends`] and [`split_end_joins`] both judge a copy.
pub fn edge_faces(
    b: &Brep,
    e: EdgeId,
) -> Result<(
    Option<crate::topology::ShellId>,
    Vec<crate::topology::FaceId>,
    bool,
)> {
    use crate::topology::edgeuse::p1 as eu1;

    let mut shell = None;
    let mut faces = Vec::new();
    for &eu in &b.edge(e)?.edgeuses {
        let Some(fu) = eu1::faceuse(b, eu)? else {
            continue;
        };
        if let Some(f) = b.faceuse(fu)?.face {
            faces.push(f);
        }
        if shell.is_none() {
            shell = eu1::faceuse_shell(b, fu)?;
        }
    }
    // each face of a manifold edge holds two of its uses (an edge use and its mate)
    let uses = faces.len();
    faces.sort_unstable();
    faces.dedup();
    let crack = uses > 2 * faces.len();
    Ok((shell, faces, crack))
}

/// One pair to glue: `(surviving, to_delete, orientation)`.
pub type GluePair = (
    EdgeId,
    EdgeId,
    crate::nurbs::b_spline_surface_n_lib::p2::OrientType,
);

/// Runs `glue` on every pair, all or nothing ([`glue_self_touching_edges`]'s errors): the
/// operand and `k.upstream_ub_passed` are saved first, and when a pair fails they
/// are put back exactly, so the merge then runs as on main. An ordinary failure
/// ([`crate::error::native_failure`]) returns 0; a port defect or a cancellation is returned.
/// No snapshot ([`Brep::snapshot`]) means nothing is glued. Returns the number of pairs
/// glued.
///
/// # Errors
///
/// The failures of `glue` that stand for no upstream status; those of restoring the
/// operand's attributes after a gluing that succeeded.
pub fn glue_all_or_none(
    k: &mut Kernel,
    b: &mut Brep,
    pairs: &[GluePair],
    mut glue: impl FnMut(
        &mut Kernel,
        &mut Brep,
        &GluePair,
        &mut crate::topology::edge::NotifyEnv<'_>,
    ) -> Result<()>,
) -> Result<usize> {
    use crate::topology::brep::p2::ArenaNotifyState;

    if pairs.is_empty() {
        return Ok(0);
    }
    let Ok(saved) = b.snapshot() else {
        return Ok(0);
    };
    let ub = k.upstream_ub_passed.clone();
    let mut state = ArenaNotifyState::with_attributes_of(b);
    let mut failure = None;
    for pair in pairs {
        if let Err(e) = glue(k, b, pair, &mut state.env(None)) {
            failure = Some(e);
            break;
        }
    }
    if let Some(e) = failure {
        // the snapshot holds the attributes too: the store moved out is dropped
        drop(state);
        b.restore(saved);
        k.upstream_ub_passed = ub;
        // a port defect or a cancellation goes on; an ordinary failure merges as given
        crate::error::native_failure::<()>(Err(e))?;
        return Ok(0);
    }
    state.restore_attributes(b)?;
    b.refresh_cached_topology();
    Ok(pairs.len())
}

pub type MergeOutcome = (BooleanOutcome, Vec<EdgeId>, Option<BooleanFailure>);

/// Whether `error`, or an error it comes from, is a cancellation or a spent work limit.
pub fn stopped(error: &SolidError) -> bool {
    std::iter::successors(Some(error), |e| e.cause())
        .any(|e| e.is_cancelled() || matches!(e, SolidError::OutOfFuel { .. }))
}

/// Whether `error`, or an error it comes from, is a merge refused because a merged vertex
/// would reach a vertex it does not bound ([`BooleanFailure::MergedVertexReaches`]), and no
/// cancellation.
pub fn merged_vertex_reaches(error: &SolidError) -> bool {
    use crate::error::boolean::BooleanFailure;
    let chain = || std::iter::successors(Some(error), |e| e.cause());
    !chain().any(SolidError::is_cancelled)
        && chain().any(|e| {
            matches!(
                e.boolean_failure(),
                Some(BooleanFailure::MergedVertexReaches { .. })
            )
        })
}

/// Not upstream (tangency-labs/solidcraft#33627): every face of the result on one of the
/// boolean's new edges `edges` that has two loops or more keeps them apart in its UV space
/// (`SmFace::Test #38`). Where the operands touch exactly beside each other (two pins of radius r
/// 2r apart cut into a block's face, a box a hair off one of them), the face's loops touch, a
/// contact no manifold body holds; the result was returned with the check failing. It is
/// refused by name ([`BooleanFailure::FaceLoopsTouch`]). Only faces on new edges are read, so
/// faces the boolean did not change cost nothing; a test that cannot be run proves nothing and
/// passes.
///
/// # Errors
///
/// [`BooleanFailure::FaceLoopsTouch`]; cancellation and unported calls of the test.
pub fn faces_loops_apart(k: &Kernel, b: &mut Brep, edges: &[EdgeId]) -> Result<()> {
    let mut seen = std::collections::BTreeSet::new();
    for &e in edges {
        if b.edge(e).is_err() {
            continue;
        }
        for f in crate::topology::edge::faces(b, e, None)? {
            if !seen.insert(f) {
                continue;
            }
            if crate::topology::face::p2::loops(b, f, false, None)?.len() < 2 {
                continue;
            }
            match crate::topology::face::assert_tests::assert_test_face38(k, b, f) {
                Ok(false) => {
                    return Err(SolidError::boolean(
                        OP_BOOLEAN,
                        BooleanFailure::FaceLoopsTouch,
                    ));
                }
                Err(err) if err.is_unported_or_cancelled() => return Err(err),
                Ok(true) | Err(_) => {}
            }
        }
    }
    Ok(())
}

pub fn is_manifold_solid(brep: &Brep) -> Result<bool> {
    crate::topology::brep::p2::is_manifold_solid(brep)
}

/// Not upstream: the post-condition of the union, intersection or difference of two manifold
/// solids, read exactly from the result's B-rep (its region labels and its edges' faces), never
/// from a mesh. A result that keeps faces must hold material: one whose every region is void
/// has volume 0 though faces are left, which no such operation gives (an empty result has no
/// faces left). And at each edge with more than two faces, where the result's radial order
/// is the merge's reading of faces that meet there (a tool face tangent to a wall along a line
/// it touches, the wall's sweep ending there or not), the faces must read in order
/// round the edge, as the validity check's radial walk reads them
/// (`edges_read_in_radial_order`, which needs no naming scheme and runs no other test of
/// the edge, so a valid result is never refused by it). Such edges are few, so the check
/// costs little. Either failure is the kernel's, and refused in
/// words rather than returned as a body.
///
/// # Errors
///
/// [`SolidError::Failed`] ([`crate::error::boolean::BooleanFailure::ResultBoundsNoMaterial`]
/// or [`crate::error::boolean::BooleanFailure::Defect`]) for a result that fails either
/// check; those of the check.
pub fn solid_result_holds(
    k: &mut Kernel,
    result: &mut Brep,
    operation: BooleanOperation,
) -> Result<()> {
    if !matches!(
        operation,
        BooleanOperation::Union | BooleanOperation::Intersection | BooleanOperation::Difference
    ) || result.face_list().is_empty()
    {
        return Ok(());
    }
    let mut material = false;
    for r in brep_p1::regions(result, None)? {
        // a region the kernel is unsure of counts as material: only void is refused
        if result.region(r)?.is_void() != 1 {
            material = true;
            break;
        }
    }
    if !material {
        return Err(SolidError::boolean(
            OP_BOOLEAN,
            BooleanFailure::ResultBoundsNoMaterial,
        ));
    }
    let mut crowded = Vec::new();
    for e in brep_p1::edges(result, None)? {
        if crate::topology::edge::faces(result, e, None)?.len() > 2 {
            crowded.push(e);
        }
    }
    if crowded.is_empty() {
        return Ok(());
    }
    // the radial order alone, read from the geometry: it needs no naming scheme, which a
    // result of B-reps recording none lacks though it is valid
    if !crate::topology::brep::validation::edges_read_in_radial_order(k, result, &crowded)? {
        return Err(SolidError::boolean_defect(
            OP_BOOLEAN,
            BooleanStage::Merge,
            "the result of two solids has an edge where more than two faces meet whose faces \
             do not read in order round it: the merge put a face in the wrong sector there",
        ));
    }
    Ok(())
}

pub struct UnionItem {
    pub index: usize,
    pub brep: Brep,
    pub bbox: Option<crate::geom::extent3d::Extent3d>,
}

pub fn boxes_disjoint_same_tol(a: &UnionItem, b: &UnionItem) -> bool {
    a.brep.tolerance().partial_cmp(&b.brep.tolerance()) == Some(core::cmp::Ordering::Equal)
        && matches!((a.bbox, b.bbox), (Some(ba), Some(bb)) if ba.are_disjoint(&bb, 0.0))
}

pub fn dsu_find(parent: &mut [usize], mut x: usize) -> usize {
    while let Some(&p) = parent.get(x) {
        if p == x {
            break;
        }
        if let Some(&gp) = parent.get(p) {
            if let Some(slot) = parent.get_mut(x) {
                *slot = gp;
            }
        }
        x = p;
    }
    x
}

/// Compute each item's AABB-overlap degree saturated at `cap`, using a streaming x-sweep without
/// retaining an edge list.
pub fn saturated_overlap_degrees(items: &[UnionItem], cap: usize) -> Vec<usize> {
    let n = items.len();
    let mut boxed: Vec<(usize, crate::geom::extent3d::Extent3d)> = Vec::new();
    let mut unboxed_count = 0_usize;
    for (i, item) in items.iter().enumerate() {
        match item.bbox {
            Some(b) => boxed.push((i, b)),
            None => unboxed_count += 1,
        }
    }
    let mut degree = vec![unboxed_count.min(cap); n];
    if unboxed_count > 0 {
        let unboxed_deg = n.saturating_sub(1).min(cap);
        for (i, item) in items.iter().enumerate() {
            if item.bbox.is_none() {
                if let Some(slot) = degree.get_mut(i) {
                    *slot = unboxed_deg;
                }
            }
        }
    }
    boxed.sort_by(|(_, a), (_, b)| a.min().x.total_cmp(&b.min().x));
    for (pos, &(i, ba)) in boxed.iter().enumerate() {
        for &(j, bb) in boxed.iter().skip(pos + 1) {
            if bb.min().x > ba.max().x {
                break;
            }
            let di = degree.get(i).copied().unwrap_or(cap);
            let dj = degree.get(j).copied().unwrap_or(cap);
            if di >= cap && dj >= cap {
                continue;
            }
            if !ba.are_disjoint(&bb, 0.0) {
                if let Some(slot) = degree.get_mut(i) {
                    *slot = slot.saturating_add(1).min(cap);
                }
                if let Some(slot) = degree.get_mut(j) {
                    *slot = slot.saturating_add(1).min(cap);
                }
            }
        }
    }
    degree
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::manual_clamp
)]
pub fn morton_key(p: crate::math::Point3, overall: crate::geom::extent3d::Extent3d) -> u64 {
    fn spread(v: u64) -> u64 {
        let mut x = v & 0x1f_ffff;
        x = (x | (x << 32)) & 0x001f_0000_0000_ffff;
        x = (x | (x << 16)) & 0x001f_0000_ff00_00ff;
        x = (x | (x << 8)) & 0x100f_00f0_0f00_f00f;
        x = (x | (x << 4)) & 0x10c3_0c30_c30c_30c3;
        x = (x | (x << 2)) & 0x1249_2492_4924_9249;
        x
    }
    const SCALE: f64 = ((1_u32 << 21) - 1) as f64;
    let quant = |val: f64, lo: f64, hi: f64| -> u64 {
        let span = hi - lo;
        if !(span > 0.0 && span.is_finite()) {
            return 0;
        }
        let norm = ((val - lo) / span).max(0.0).min(1.0);
        if norm.is_nan() {
            return 0;
        }
        (norm * SCALE) as u64
    };
    let min = overall.min();
    let max = overall.max();
    let qx = quant(p.x, min.x, max.x);
    let qy = quant(p.y, min.y, max.y);
    let qz = quant(p.z, min.z, max.z);
    spread(qx) | (spread(qy) << 1) | (spread(qz) << 2)
}

pub const MAX_HUB_SPLIT_DEPTH: usize = 16;

/// `SmApiTessellateBoundaries`: the edges of `b` as polylines within
/// `angle_tol_deg` ([`brep_p1::tessellate_boundaries`], `SmBrep::TessellateBoundaries`).
///
/// # Errors
///
/// Those of [`brep_p1::tessellate_boundaries`].
pub fn tessellate_boundaries(
    k: &Kernel,
    b: &Brep,
    angle_tol_deg: f64,
) -> Result<BoundaryTessellation> {
    brep_p1::tessellate_boundaries(k, b, angle_tol_deg)
}
