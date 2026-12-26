// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The merge constructor, copying an other-operand edge or face use into the primary
//! B-rep, and merging freshly added topology into the rest of the B-rep.
//!
//! Upstream: `source/SMLib/src/SmMerge.cpp`, `source/SMLib/inc/SmMerge.h`.
//!
//! | Rust                               | Upstream                                       |
//! |------------------------------------|------------------------------------------------|
//! | [`MergeState::with_breps`]         | `SmMerge::SmMerge(crContext, pBrep, pOtherBrep, ...)` |
//! | [`merge_edge`], [`merge_edge_with`], [`MergeContext`] | `SmMerge::MergeEdge`              |
//! | [`make_faceuse`], [`make_faceuse_with`], [`MadeFaceuse`] | `SmMerge::MakeFaceuse`        |
//! | [`TopologyCopy`]                   | the `Notify(SM_NO_COPY, ...)` identities       |
//! | [`MergeOperand`]                   | the two B-rep pointers of a concrete merge     |
//! | `reverse_orientation` (private)    | `SM_REVERSE_ORIENTATION`                       |
//! | [`MergeState::merge_added_face`]   | `SmMerge::MergeAddedFace`                      |
//! | [`MergeState::merge_added_topology`], [`MergeAddedOptions`], [`MergedTopology`] | `SmMerge::MergeAddedTopology` |
//! | [`MergeBrep`], [`StitchSettings`], [`StitchedVertices`], [`SplitEdges`], [`StitchedEdges`] | what `MergeAddedTopology` reads from and does to its B-rep and `SmStitch` |
//!
//! Deviations:
//! - **Operand trims (issue #488, WR-361).** After
//!   `MakeFaceuse` makes a face from the other operand, its edge uses get copies of the
//!   other edge uses' UV trims where the new edge runs on `MergeEdge`'s copy of the
//!   other edge's curve over the same interval (the fork's
//!   `sm_CopyUVTrimCurvesOfOtherFace`), and only where the new edge is one `MergeEdge`
//!   copied from the other operand's own edge (or the other trim ends at a singularity
//!   of the surface), its tolerance is at least the other edge's, and the surface copy
//!   keeps the other surface's parameterisation (see `copy_uv_trim_curves_of_other_face`). Curves have no mates here, so "a copy of its
//!   curve" is checked as the same definition ([`Curve::same_definition`](crate::curve::curve::Curve::same_definition):
//!   the same kind and equal defining data), which is the same curve at every
//!   parameter. Points compared at some parameters cannot tell a closed curve from the
//!   same curve run the other way round (a circle's ends and middle are the same points
//!   either way), and a trim copied onto the reversed curve runs backwards along its
//!   edge use (#17285). A line edge on a plane keeps `MakeFace`'s trim, the exact UV
//!   line `Plane::drop_curve` makes through the edge's projected ends: the copy would
//!   gain nothing there and would bring the other operand's representation instead (a
//!   box's degree-1 B-spline trims, ends an ulp off), which later operations read
//!   differently (#17896). Upstream builds the face without them.
//! - Operands, mates and notification storage are borrowed explicitly, as in
//!   [`p1`] and [`p5`](super::p5); arena ids replace pointers.
//!   `MergeEdge` and `MakeFaceuse` work on concrete [`Brep`] operands and the
//!   [`Relations`] mates, which gain face mates and edge/face `Relate` here.
//! - **Curve and surface mates.** An arena edge owns its curve and a face its
//!   surface, so neither can be shared by two edges or faces and neither has a mate
//!   of its own. `GetBrepMate(pCurve)` (`MergeEdge`) and `GetBrepMate(pOldSurface)`
//!   (`MakeFaceuse`) are reached only for an edge or face without a mate, so they
//!   are always null: the curve is always copied (`SmCurve::Copy`) and the surface
//!   copied with `CopyAndAddAnalytics`. A replacement of a B-spline with a pole
//!   keeps the original when the replacement loses a singular side or has an invalid
//!   sphere definition (#3706). Their `Relate` calls record nothing
//!   observable and are not kept.
//! - Out-params become return values; on an error the outputs are not returned
//!   (upstream leaves `pOldRegion` null and `pNewRegion` as `MakeFace` left it).
//!   `MakeFaceuse`'s optional new-face list is cleared on entry and receives the new
//!   face on success, as upstream.
//! - Undefined behaviour upstream (a null mate faceuse, shell, edge, curve, vertex
//!   use or vertex dereferenced) is [`SolidError::InvalidInput`]; upstream's `NER`
//!   checks are `SM_ERR_NULL_POINTER`.
//! - `MakeFaceuse` treats a failed `FindRadialSector` as `SM_ERR`, as upstream,
//!   except [`SolidError::Unported`] and [`SolidError::InvalidInput`], which
//!   propagate.
//! - The infinite region `MakeFaceuse` clears around `MakeFace` is restored before
//!   `MakeFace`'s error propagates, as upstream.
//! - **`MergeAddedTopology`** drives the intersector, so it works on handles `O`
//!   like [`TopologyIntersector`]: the B-rep is read and edited through
//!   [`MergeBrep`] (an [`IntersectorBrepP2`] plus the B-rep, face and `SmStitch`
//!   calls the merge makes, each method naming the function it stands for). Its
//!   `SmTemporaryChangeValue`s of the intersector tolerance and the B-rep's
//!   `m_bEditingEnabled` are restored on every exit. The header declares
//!   `bDoGluing` before the four flags but the definition takes it after them;
//!   [`MergeAddedOptions::default`] is what the declared defaults pass to the
//!   definition.
//! - **Passed-on statuses.** `MergeAddedTopology` ignores the statuses of the bounding
//!   boxes, the stitch and intersection calls, `RemoveRelationship` / `Relate`, and
//!   the region and orientation fix-ups upstream; they are returned here, as the
//!   SolidCraft fork of SMLib does (tangency-labs/smlib e7ebc8d, WR-658). In/out lists
//!   keep the edits made before a failure.
//! - **`SmStitch`.** The merge's one `SmStitch` (with a default, stateless
//!   `SmStitchCallback`) is [`StitchSettings`]; an implementation builds a stitch from
//!   them for each of the three calls, which is equivalent because the stitch carries
//!   nothing else between them.
//! - **Null processed vertices.** `sProcessedVerts` holds the null entries the edge
//!   intersectors return, as upstream; `FaceFaceIntersect`'s non-null vertex list
//!   drops them, which changes nothing because `FindCommonElements` never matches a
//!   null against a face's vertices.
//! - `MergeEdge` calls `topology::brep::p3::make_wire_edge` with the primary's
//!   mutable kernel and destination identities. `MergeContext::Lent` carries its
//!   existing notification lease; otherwise construction borrows the primary's
//!   callbacks. Copy events use the source context.
//!   The
//!   [`MergeBrep`] defaults do the same for `SmFace::GetEdges` / `GetVertices` /
//!   `GetBrep` (`topology.face_p4`). `OrientTrimmedSurfaces` is a required
//!   [`MergeBrep`] method (`topology::brep::p3`).
//!   The code after each stub is ported in full. `SmBrep::GetMinEdgeBBoxSize` is
//!   `topology::brep::p2::min_edge_bbox_size`. The callees ported on arena B-reps are
//!   required [`MergeBrep`] methods (`SmEdge::GetVertices`, `SmFace::GetFaceuses`,
//!   `SmFaceuse::GetShell`, `SmBrep::Notify` / `IsManifoldSolid` (`topology.brep_p2`),
//!   `SmFace::CalculateBoundingBox` (`bTight = FALSE`), the three
//!   `SmStitch` calls, `TestClosureSplitRegion`, `FindAndSetInfiniteRegion`) or come
//!   from the intersector traits (`SmBrep::GetEdges` / `GetVertices` / `GetFaces`);
//!   `SmBrep::GetTolerance` is [`Brep::tolerance`], `SmBrep::MakeFace`
//!   `topology::brep::p7::make_face`, and `RemoveRelationship` / `EdgeEdgeIntersect` /
//!   `EdgeFaceCoincidence` the intersector's (`boolean.topology_intersector_p2`).
//! - The `SM_DEBUG_CODE` / `SM_VALIDATE_TOPOLOGY` blocks are compiled out upstream
//!   and not ported. `SM_USE_OLDTOL` is the reference build's setting.
//! - **Recursion.** None.
pub(crate) use ::solidcore_brep4::boolean::merge::p2::*;
pub(crate) use ::solidcore_brep5::boolean::merge::p2::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use crate::boolean::merge::p1::{self, MergeOptions, MergeState, VertexCopy};
use crate::boolean::topology_intersector::p1::{IntersectorBrep, Relations, TopologyIntersector};
use crate::boolean::topology_intersector::p2::IntersectorBrepP2;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{native_failure, Failure, Result, SolidError};
use crate::geom::assert_array::ObjectKey;
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::{ClassObject, ClassObjectKind};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::surface::surface::p2::{Surface, SurfaceKind};
use crate::topology::brep::p7::{self as brep_p7, MakeFaceOptions};
use crate::topology::edgeuse::{p1 as eu, p3 as eu3};
use crate::topology::topology as topo;
use crate::topology::{
    edge, loopuse, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, ShellId,
    VertexId,
};

impl<O: ClassObject + SolutionObject + Ord + 'static> MergeState<TopologyIntersector<O>> {
    /// `SmMerge(crContext, pBrep, pOtherBrep, dApproxTol3d, dAngleTolRadians,
    /// pOptMergeOptions)`: the intersector over both B-reps with the given
    /// tolerances, the default controls, then the options (a null pointer keeps the
    /// defaults). A tolerance below `SM_EFF_ZERO` is replaced by
    /// `min(0.5 * min(brep tolerances), 0.33 * min edge bounding-box size)`; an angle
    /// tolerance of exactly `0.0` by 20 degrees. `brep` and `other` give each B-rep's
    /// arena and the handle the intersector refers to it by; `other` may be `None`
    /// (the stitch entry points) unless the tolerance must be computed.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a computed tolerance without other B-rep
    /// (upstream dereferences null); those of `SmBrep::GetMinEdgeBBoxSize`.
    pub fn with_breps(
        k: &Kernel,
        brep: (&Brep, O),
        other: Option<(&Brep, O)>,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        options: Option<&MergeOptions>,
    ) -> Result<Self> {
        let intersector =
            TopologyIntersector::new(Some(brep.1), other.map(|o| o.1), approx_tol_3d, ang_tol_rad);
        // m_bManifoldBoolean(TRUE), m_bCookieCutter(FALSE), m_bImprinting(FALSE),
        // m_bBooleanPostProcess(TRUE), m_bIntersectionLoopClosed(TRUE),
        // m_bImprintAndClassifyFaces(FALSE), m_bKeepOtherBrep(FALSE), m_lTagID(0)
        let mut state = Self::new(intersector);
        state.manifold_boolean = Some(true);
        state.intersection_loop_closed = Some(true);
        state.set_merge_options(options);

        // The user can ask us to calculate a tolerance based on the geometry by
        // specifying a zero tolerance.
        if approx_tol_3d < EFF_ZERO {
            // Get the minimum Edge length.
            let edge1_size = min_edge_bbox_size(k, brep.0)?;
            let (other_brep, _) =
                other.ok_or(dangling(OP, "computed tolerance without other B-rep"))?;
            let edge2_size = min_edge_bbox_size(k, other_brep)?;
            let edge_size = min2(edge1_size, edge2_size);

            // siWhichTol == 3: 1/2 of Min of two Brep's tols.
            let brep_tol = 0.5 * min2(brep.0.tolerance(), other_brep.tolerance());

            state
                .intersector
                .set_this_approx_tol_3d(min2(brep_tol, edge_size * 0.33));
        }

        // Use 20 degrees as a default angle tolerance
        #[allow(clippy::float_cmp)] // upstream's exact `== 0.0`
        if ang_tol_rad == 0.0 {
            state.intersector.set_this_ang_tol_rad(20.0 * (PI / 180.0));
        }
        Ok(state)
    }
}

pub fn make_wire_edge(
    ctx: &mut MergeContext<'_>,
    brep: &mut Brep,
    region: Option<RegionId>,
    vertices: [VertexId; 2],
    curve: Curve,
    interval: Extent1d,
    copy: &mut TopologyCopy<'_>,
) -> Result<EdgeId> {
    let [start, end] = vertices;
    let vertex_key = copy.vertices.destination_key;
    let edge_key = copy.edge_destination_key;
    let face_key = copy.face_destination_key;
    let key_of = |entity| match entity {
        crate::EntityRef::Edge(edge) => edge_key(edge),
        crate::EntityRef::Face(face) => face_key(face),
        other => vertex_key(other),
    };
    let construct = |k: &mut Kernel, context: &mut Context| {
        let mut env = edge::NotifyEnv {
            records: &mut *copy.vertices.records,
            attributes: &mut *copy.vertices.attributes,
            context: Some(context),
            key_of: &key_of,
        };
        crate::topology::brep::p3::make_wire_edge(
            k,
            brep,
            &mut env,
            region,
            start,
            end,
            curve,
            &interval,
            OrientType::Same,
        )
    };
    match ctx {
        MergeContext::Lent(k, context) => construct(k, context),
        MergeContext::Split(k, _) | MergeContext::Shared(k) => {
            Context::with_notification_context(k, construct)?
        }
    }
}

/// Merge an edge of the other operand into the primary B-rep (`MergeEdge`). An edge
/// without a primary mate becomes a new primary wire edge in `region` (`None`: the
/// infinite region) over a copy of its curve, between the primary mates of its
/// vertices (merged in as shell vertices when they have none), and is related to it.
/// The primary edge then gets the larger tolerance and the source edge is notified
/// of the copy. A null edge use succeeds with no edge, as upstream.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` when a vertex has no primary mate after merging;
/// [`SolidError::InvalidInput`] for a null edge, curve, vertex use or vertex of the
/// edge use (upstream dereferences them); those of the curve copy, `Relate` and
/// [`p1::merge_vertex`]; [`SolidError::Unported`] (module docs).
pub fn merge_edge(
    k: &mut Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    edgeuse: Option<EdgeuseId>,
    region: Option<RegionId>,
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
    context: Option<&mut Context>,
) -> Result<Option<EdgeId>> {
    merge_edge_with(
        MergeContext::Split(k, context),
        brep,
        other,
        edgeuse,
        region,
        relations,
        copy,
    )
}

/// [`merge_edge`] with the kernel and notification context given as a
/// [`MergeContext`] (for callers whose two B-reps share one kernel). The curve is
/// copied before any notification, so the two uses never overlap.
///
/// # Errors
///
/// As [`merge_edge`].
pub fn merge_edge_with(
    mut ctx: MergeContext<'_>,
    brep: &mut Brep,
    other: &mut Brep,
    edgeuse: Option<EdgeuseId>,
    region: Option<RegionId>,
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
) -> Result<Option<EdgeId>> {
    // The caller knows better whether this is a problem.
    let Some(edgeuse) = edgeuse else {
        return Ok(None);
    };

    // get target edge
    let other_edge = eu::edge(other, edgeuse)?.ok_or(dangling(OP_EDGE, "edge use without edge"))?;

    // get Brep matching edge (probably NULL)
    let brep_edge = if let Some(brep_edge) = relations.edges.primary(other_edge) {
        brep_edge
    } else {
        // copy the curve (its Brep mate is always NULL; module docs)
        let source = other.edge(other_edge)?;
        let interval = source.interval;
        let new_curve = source
            .curve
            .as_ref()
            .ok_or(dangling(OP_EDGE, "edge without curve"))?
            .copy(ctx.kernel())?;

        // get OtherBrep edge->vertices
        let vu = eu::vertexuse(other, edgeuse)?
            .ok_or(dangling(OP_EDGE, "edge use without vertex use"))?;
        let mut v = vertexuse::vertex(other, vu)?;
        let mut v2 = edge::other_vertex(other, other_edge, v)?;

        // Swap vertices if the edgeuse is oriented opposite to the edge.
        if eu::orientation(other, edgeuse)? == OrientType::Opposite {
            core::mem::swap(&mut v, &mut v2);
        }

        // Get or make matching Brep vertices
        let mut related = |v: Option<VertexId>| -> Result<VertexId> {
            let mut mate = v.and_then(|v| relations.vertices.primary(v));
            if mate.is_none() {
                mate = p1::merge_vertex(
                    brep,
                    other,
                    v,
                    region,
                    relations,
                    &mut copy.vertices,
                    ctx.context(),
                )?;
            }
            // `merge_vertex` makes or finds a mate for every vertex it is given
            mate.ok_or_else(|| {
                SolidError::boolean_null_defect(
                    OP_EDGE,
                    BooleanStage::Merge,
                    "the other B-rep's edge has no vertex at an end, though the kernel gives \
                     every edge a vertex at each end",
                )
            })
        };
        let bv = related(v)?;
        let bv2 = related(v2)?;

        // make the new Brep wire edge
        let brep_edge =
            make_wire_edge(&mut ctx, brep, region, [bv, bv2], new_curve, interval, copy)?;

        // mate new edge with input otherBrep edge
        relations.relate_edges(brep, brep_edge, other, other_edge)?;
        relations.copied_edges.insert(brep_edge);
        brep_edge
    };

    // match tolerances for the mated edges
    let other_tolerance = other.edge(other_edge)?.tolerance;
    if other_tolerance > brep.edge(brep_edge)?.tolerance {
        edge::set_tolerance(brep, brep_edge, other_tolerance, true, true)?;
    }

    // notify OtherBrepEdge of the copy (so it can propagate attributes as needed)
    let (source, dest) = (
        (copy.edge_source_key)(other_edge),
        (copy.edge_destination_key)(brep_edge),
    );
    copy.notify(ctx.context(), source, dest)?;

    Ok(Some(brep_edge))
}

/// Make the face of an other-operand face use in the primary B-rep
/// (`MakeFaceuse`). The face use on the side of the other operand's infinite region
/// is used. A face that already has a primary mate is only notified of the copy.
/// Otherwise the containing primary region is `region` or found with
/// [`p1::find_brep_region_of_other_face`]; every vertex and edge of the face is
/// merged in ([`p1::merge_vertex`], [`merge_edge`]), the radial sector of each
/// primary edge chosen, the surface copied and the face made, related and notified.
/// `new_faces`, when given, is cleared and receives the new face.
///
/// # Errors
///
/// `SM_ERR` when no region contains the face, a vertex orientation cannot be matched
/// or no radial sector is found; `SM_ERR_NULL_POINTER` for a vertex without mate;
/// [`SolidError::InvalidInput`] for missing topology upstream dereferences or a zero
/// tangent (`Unitize`); those of the merges, evaluations, copies and `Relate`;
/// [`SolidError::Unported`] (module docs).
pub fn make_faceuse(
    k: &mut Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    faceuse: FaceuseId,
    region: Option<RegionId>,
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
    context: Option<&mut Context>,
    new_faces: Option<&mut Vec<FaceId>>,
) -> Result<MadeFaceuse> {
    make_faceuse_with(
        MergeContext::Split(k, context),
        brep,
        other,
        faceuse,
        region,
        relations,
        copy,
        new_faces,
    )
}

/// [`make_faceuse`] attempt variant preserving partial outputs (such as `new_region` on split).
pub fn make_faceuse_attempt(
    k: &mut Kernel,
    brep: &mut Brep,
    other: &mut Brep,
    faceuse: FaceuseId,
    region: Option<RegionId>,
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
    context: Option<&mut Context>,
    new_faces: Option<&mut Vec<FaceId>>,
) -> Result<MakeFaceuseAttempt> {
    make_faceuse_attempt_with(
        MergeContext::Split(k, context),
        brep,
        other,
        faceuse,
        region,
        relations,
        copy,
        new_faces,
    )
}

/// [`make_faceuse`] with the kernel and notification context given as a
/// [`MergeContext`] (for callers whose two B-reps share one kernel).
///
/// # Errors
///
/// As [`make_faceuse`].
pub fn make_faceuse_with(
    ctx: MergeContext<'_>,
    brep: &mut Brep,
    other: &mut Brep,
    faceuse: FaceuseId,
    region: Option<RegionId>,
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
    new_faces: Option<&mut Vec<FaceId>>,
) -> Result<MadeFaceuse> {
    let attempt = make_faceuse_attempt_with(
        ctx, brep, other, faceuse, region, relations, copy, new_faces,
    )?;
    attempt.status?;
    Ok(MadeFaceuse {
        old_region: attempt.old_region,
        new_region: attempt.new_region,
    })
}

/// [`make_faceuse_with`] attempt variant preserving partial outputs.
pub fn make_faceuse_attempt_with(
    mut ctx: MergeContext<'_>,
    brep: &mut Brep,
    other: &mut Brep,
    faceuse: FaceuseId,
    region: Option<RegionId>,
    relations: &mut Relations,
    copy: &mut TopologyCopy<'_>,
    mut new_faces: Option<&mut Vec<FaceId>>,
) -> Result<MakeFaceuseAttempt> {
    // init output
    if let Some(list) = new_faces.as_deref_mut() {
        list.clear();
    }

    // If the Face of the input Faceuse bounds the other Brep's infinite region, then
    // set it up so that the face use is the one on the side of the infinite region.
    let mut faceuse = faceuse;
    let mate =
        eu::faceuse_mate(other, faceuse)?.ok_or(dangling(OP_FACEUSE, "face use without mate"))?;
    let other_inf = other.infinite_region();
    if shell_region_of(other, mate)? == other_inf && shell_region_of(other, faceuse)? != other_inf {
        faceuse = mate;
    }

    // Check to see if face is already mated to a Brep face
    let face_to_make =
        eu::faceuse_face(other, faceuse)?.ok_or(dangling(OP_FACEUSE, "face use without face"))?;
    if let Some(face) = relations.faces.primary(face_to_make) {
        // low work - notify of copy to propagate attributes and return
        let (source, dest) = (
            (copy.face_source_key)(face_to_make),
            (copy.face_destination_key)(face),
        );
        copy.notify(ctx.context(), source, dest)?;
        return Ok(MakeFaceuseAttempt {
            status: Ok(()),
            old_region: None,
            new_region: None,
        });
    }

    // when not given a Brep Region try to find the containing Brep Region
    let region = match region {
        Some(r) => Some(r),
        None => p1::find_brep_region_of_other_face(
            ctx.kernel(),
            brep,
            other,
            faceuse,
            relations.edges.other_to_primary(),
        )?,
    };
    // error - unable to classify input OtherBrep faceuse into a Brep region
    let region =
        region.ok_or_else(|| SolidError::boolean(OP_FACEUSE, BooleanFailure::FaceInNoRegion))?;

    // Now merge all unrelated input face->vertices into Brep's Region as shell
    // vertices, and pick up the radial sector edge uses.
    let mut face_edgeuses = Vec::new();
    let mut loop_vertices = Vec::new();
    let mut edge_loops = Vec::new();
    // for every Faceuse->Loopuse
    for lu in eu::faceuse_loopuses(other, faceuse, false, None)? {
        // get this loopuse's edgeuses
        let edgeuses = loopuse::edgeuses(other, lu, None, None)?;

        // load edge counts into sEdgeLoops array
        let vertex_loop = loopuse::is_vertex_loopuse(other, lu)?;
        if !vertex_loop {
            edge_loops.push(edgeuses.len());
        }

        // for every Loopuse->Vertexuse
        for (kk, vu) in loopuse::vertexuses(other, lu, None)?
            .into_iter()
            .enumerate()
        {
            let v = vertex_of_vertexuse(other, vu)?;

            // Merge the Vertex
            let brep_vertex = p1::merge_vertex(
                brep,
                other,
                Some(v),
                Some(region),
                relations,
                &mut copy.vertices,
                ctx.context(),
            )?;

            // load VertexLoopuses into sLoopVertices (`merge_vertex` of a vertex always
            // gives its mate)
            if let (0, true, Some(brep_vertex)) = (kk, vertex_loop, brep_vertex) {
                loop_vertices.push(brep_vertex);
            }
        }

        // for every Loopuse->Edgeuse
        for eu_other in edgeuses {
            let other_edge =
                eu::edge(other, eu_other)?.ok_or(dangling(OP_FACEUSE, "edge use without edge"))?;
            // merge the edge
            let brep_edge = merge_edge_with(
                ctx.reborrow(),
                brep,
                other,
                Some(eu_other),
                Some(region),
                relations,
                copy,
            )?
            .ok_or(dangling(OP_FACEUSE, "merged edge use without edge"))?;

            // Find the orientation of the Edgeuse to look for in the radial sector.
            let orient = orientation_to_find(
                ctx.kernel(),
                brep,
                other,
                eu_other,
                other_edge,
                brep_edge,
                relations,
            )?;

            // classify Edgeuse->Face against BrepEdge
            let found = match edge::find_radial_sector_between(
                ctx.kernel(),
                brep,
                brep_edge,
                Some(&mut *other),
                eu_other,
                Some(region),
                orient,
                None,
            ) {
                Ok(sector) => sector.radial_edgeuse.ok_or_else(|| {
                    SolidError::boolean(OP_FACEUSE, BooleanFailure::NoRadialEdgeUse)
                }),
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
                    | SolidError::InvalidInput { .. }
                    | SolidError::PortInvariant { .. }),
                ) => return Err(e),
                // A missing sector at a common screw-wall edge can reach face
                // construction even after classification at another edge. Name
                // that refusal here; contacts with a sector never take this path.
                Err(e) => {
                    if matches!(
                        &e,
                        SolidError::Failed(failure)
                            if matches!(
                                failure.reason,
                                crate::error::Reason::Topology(
                                    crate::error::topology::TopologyFailure::NoRadialSectorBetween
                                )
                            )
                    ) && relations.edges.primary(other_edge).is_some()
                        && !relations.copied_edges.contains(&brep_edge)
                    {
                        for partner_use in edge::edgeuses(brep, brep_edge, None, None)? {
                            if let Some(partner_face) = eu::face(brep, partner_use)? {
                                crate::boolean::screw_edge_run::refuse_coincident_screw_wall(
                                    ctx.kernel(),
                                    brep,
                                    partner_face,
                                    other,
                                    face_to_make,
                                    brep.tolerance().max(other.tolerance()),
                                )?;
                            }
                        }
                    }
                    Err(Failure::new(OP_FACEUSE, BooleanFailure::NoRadialEdgeUse)
                        .caused_by(e)
                        .into_error())
                }
            };
            // add the classified radial sector's Edgeuse to the sFaceEdgeuses list
            face_edgeuses.push(found?);
        }
    }

    // Copy the surface, when possible as an analytic surface (its Brep mate is always
    // NULL; module docs)
    let face_record = other.face(face_to_make)?;
    let uv_domain = face_record.uv_domain;
    let other_surface = face_record
        .surface
        .as_ref()
        .ok_or(dangling(OP_FACEUSE, "face without surface"))?;
    let new_surface = copy_face_surface(ctx.kernel(), other, face_to_make, other_surface)?;
    // The copy is in the other surface's parameterisation where it is of the same kind:
    // `CopyAndAddAnalytics` returns every kind but the B-spline, and a B-spline it does
    // not replace by a recognised analytic (which has its own parameterisation), as a
    // plain copy
    let keeps_parameterization =
        std::mem::discriminant(other_surface.kind()) == std::mem::discriminant(new_surface.kind());

    // If we have the case of a faceuse bordering an infinite region in the other
    // brep being merged into the infinite region in this brep, temporarily set Brep's
    // infinite region to NULL.
    let brep_inf = brep.infinite_region();
    let mate =
        eu::faceuse_mate(other, faceuse)?.ok_or(dangling(OP_FACEUSE, "face use without mate"))?;
    let saved_infinite_region = if Some(region) == brep_inf
        && shell_region_of(other, faceuse)? == other_inf
        && shell_region_of(other, mate)? != other_inf
    {
        brep.set_infinite_region_record(None);
        brep_inf
    } else {
        None
    };

    // make the new Brep Face within the classified Brep region
    let orientation = other.faceuse(faceuse)?.orientation;
    // bVerifyRadialSectors = FALSE, bCalculateTrims = FALSE, cpOptUVCurves = NULL
    // MakeFace's own topology records and notifications under the primary
    // identities: the copy's face and edge keys, its entity keys for the rest (no
    // context callbacks: the kernel is borrowed for the face's mark lock)
    let (face_key, edge_key, entity_key) = (
        copy.face_destination_key,
        copy.edge_destination_key,
        copy.vertices.destination_key,
    );
    let key_of = |e: crate::EntityRef| match e {
        crate::EntityRef::Face(f) => face_key(f),
        crate::EntityRef::Edge(x) => edge_key(x),
        other => entity_key(other),
    };
    let mut env = edge::NotifyEnv {
        records: &mut *copy.vertices.records,
        attributes: &mut *copy.vertices.attributes,
        context: None,
        key_of: &key_of,
    };
    let attempt = brep_p7::make_face_attempt(
        ctx.kernel_mut(),
        brep,
        Some(region),
        &edge_loops,
        &face_edgeuses,
        &loop_vertices,
        Some(new_surface),
        &uv_domain,
        orientation,
        &MakeFaceOptions::default(),
        copy.face_destination_key,
        &mut env,
    )?;
    if saved_infinite_region.is_some() {
        brep.set_infinite_region_record(saved_infinite_region);
    }
    if let Err(err) = attempt.status {
        return Ok(MakeFaceuseAttempt {
            status: Err(err),
            old_region: None,
            new_region: attempt.region,
        });
    }
    let new_region = attempt.region;
    // SER(m_vTI.Relate(pNewFace, ...)) dereferences a null new face.
    let new_face = attempt
        .face
        .ok_or(dangling(OP_FACEUSE, "MakeFace made no face"))?;

    // the surface copy's attributes (`CopyAndAddAnalytics`)
    if copy.surface_attributes {
        copy_surface_attributes(
            &mut *copy.vertices.attributes,
            other,
            face_to_make,
            brep,
            new_face,
        )?;
    }

    relations.relate_faces(brep, new_face, other, face_to_make)?;

    // Not upstream (tangency-labs/solidcore#488, WR-361): MakeFace does not take the
    // other face's UV trims over; carry the exact ones across where the new surface
    // keeps the other's parameterisation
    if keeps_parameterization {
        copy_uv_trim_curves_of_other_face(ctx.kernel(), brep, other, faceuse, new_face, relations)?;
    }
    let (source, dest) = (
        (copy.face_source_key)(face_to_make),
        (copy.face_destination_key)(new_face),
    );
    copy.notify(ctx.context(), source, dest)?;

    // set output
    if let Some(list) = new_faces {
        list.push(new_face);
    }
    Ok(MakeFaceuseAttempt {
        status: Ok(()),
        old_region: Some(region),
        new_region,
    })
}

/// What the merge reads from and does to the B-rep holding the added topology,
/// beyond what the intersector needs ([`IntersectorBrep`], [`IntersectorBrepP2`];
/// `SmBrep::GetEdges` / `GetVertices` are its `brep_edges` / `brep_vertices`). Each
/// method names the upstream function it stands for. The callees ported on arena
/// B-reps are required methods (an implementation routes them to the named
/// function); those whose unit is not ported yet default to [`SolidError::Unported`]
/// (tagged `UNPORTED(<unit>)`) until it lands.
pub trait MergeBrep<O>: IntersectorBrepP2<O> {
    /// `SmEdge::GetVertices(rVertices)` (`topology::edge::vertices`, no attribute).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn edge_vertices(&self, edge: O) -> Result<Vec<O>>;

    /// `SmFace::GetFaceuses(rpFU1, rpFU2)` (`topology::face::p2::faceuses`).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn face_faceuses(&self, face: O) -> Result<(Option<O>, Option<O>)>;

    /// `SmFaceuse::GetShell` (`topology::edgeuse::p1::faceuse_shell`).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn faceuse_shell(&self, faceuse: O) -> Result<Option<O>>;

    /// `SmFace::CalculateBoundingBox(rBox)` with its default `bTight = FALSE`
    /// (`query::face::p1::calculate_bounding_box(.., false)`; the merge ignores its
    /// status).
    ///
    /// # Errors
    ///
    /// Those of the face box.
    fn face_bounding_box(&self, k: &Kernel, face: O) -> Result<Extent3d>;

    /// `SmStitch::StitchVertexPairs(rVerts1, rVerts2, ...)` (two-list overload,
    /// `heal::stitch::p1::Stitch::stitch_vertex_pairs` of a `Stitch` built from
    /// `stitch` with a default callback) on the vertices of `brep`: glued entries of
    /// both lists become `None`.
    ///
    /// # Errors
    ///
    /// Those of the stitch.
    fn stitch_vertex_pairs(
        &mut self,
        k: &mut Kernel,
        brep: O,
        stitch: &StitchSettings,
        list1: &mut [Option<O>],
        list2: &mut [Option<O>],
    ) -> Result<StitchedVertices<O>>;

    /// `SmStitch::SplitEdgesWithVertices(rVerts, rEdges, ...)`
    /// (`heal::stitch::p2`, as [`MergeBrep::stitch_vertex_pairs`]): used vertices
    /// become `None`, processed edges `None`, and the new edges are appended to
    /// `edges`.
    ///
    /// # Errors
    ///
    /// Those of the stitch.
    fn split_edges_with_vertices(
        &mut self,
        k: &mut Kernel,
        brep: O,
        stitch: &StitchSettings,
        verts: &mut [Option<O>],
        edges: &mut Vec<Option<O>>,
    ) -> Result<SplitEdges<O>>;

    /// `SmStitch::StitchEdgesOfVertices(rVerts, ...)` (`heal::stitch::p1`, as
    /// [`MergeBrep::stitch_vertex_pairs`]; null entries are skipped).
    ///
    /// # Errors
    ///
    /// Those of the stitch.
    fn stitch_edges_of_vertices(
        &mut self,
        k: &mut Kernel,
        brep: O,
        stitch: &StitchSettings,
        verts: &[Option<O>],
    ) -> Result<StitchedEdges<O>>;

    /// `SmBrep::TestClosureSplitRegion(bTestClosure, pFaceuse, rpNewShell,
    /// rpNewRegion)` (`topology::brep::p6::test_closure_split_region`): the new shell
    /// and region.
    ///
    /// # Errors
    ///
    /// Those of the region split.
    fn test_closure_split_region(
        &mut self,
        k: &mut Kernel,
        brep: O,
        test_closure: bool,
        faceuse: O,
    ) -> Result<(Option<O>, Option<O>)>;

    /// `SmBrep::FindAndSetInfiniteRegion()` with its defaults: no shell to test,
    /// `SM_VS_INFINITEREGION_SWAP`, no bounding box
    /// (`topology::brep::p5::find_and_set_infinite_region`).
    ///
    /// # Errors
    ///
    /// Those of the region search.
    fn find_and_set_infinite_region(&mut self, k: &mut Kernel, brep: O) -> Result<()>;

    /// `SmBrep::Notify(eOperation, pBrep, NULL, NULL)` (`topology::brep::p2::notify`
    /// with the B-rep as caller).
    ///
    /// # Errors
    ///
    /// Those of the notification.
    fn notify_brep(&mut self, k: &mut Kernel, brep: O, operation: NotifyOperation) -> Result<()>;

    /// `SmBrep::IsManifoldSolid` (`topology::brep::p2::is_manifold_solid`).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn is_manifold_solid(&self, brep: O) -> Result<bool>;

    /// `SmBrep::OrientTrimmedSurfaces(bArg1, rbMaybeNotClosed, bArg3)` (no face
    /// list): returns `rbMaybeNotClosed`.
    ///
    /// The owner of the B-rep implements it with
    /// [`crate::topology::brep::p3::orient_trimmed_surfaces`].
    ///
    /// # Errors
    ///
    /// Those of the orientation.
    fn orient_trimmed_surfaces(
        &mut self,
        k: &mut Kernel,
        brep: O,
        arg1: bool,
        arg3: bool,
    ) -> Result<bool>;
}

fn tolerance_of<O, B: IntersectorBrep<O>>(brep: &B, topo: O) -> Result<f64> {
    brep.topology_tolerance(topo)
        .ok_or(dangling(OP_ADDED, "topology handle is unknown"))
}

/// The other mate of `entity` when it is of `kind` (`SM_CAST_PTR`).
fn other_mate_of_kind<O: ClassObject + SolutionObject + Ord + 'static>(
    ti: &TopologyIntersector<O>,
    entity: O,
    kind: ClassObjectKind,
) -> Option<O> {
    ti.other_mate(Some(entity))
        .filter(|o| o.class_kind() == kind)
}

impl<O: ClassObject + SolutionObject + Ord + 'static> MergeState<TopologyIntersector<O>> {
    /// `MergeAddedFace`: [`MergeState::merge_added_topology`] of one face of the
    /// primary B-rep with its edges and vertices, with
    /// [`MERGE_ADDED_FACE_OPTIONS`]. `bDoGluing` is unused upstream.
    ///
    /// # Errors
    ///
    /// Those of [`MergeState::merge_added_topology`] and of the face queries.
    pub fn merge_added_face<B: MergeBrep<O>>(
        &mut self,
        k: &mut Kernel,
        brep: &mut B,
        face: O,
    ) -> Result<MergedTopology> {
        // Wrap up a call to MergeAddedTopology().
        let faces = [face];
        let edges = brep.face_edges(face)?;
        let vertices = brep.face_vertices(face)?;
        self.merge_added_topology(
            k,
            brep,
            Some(&faces),
            Some(&edges),
            Some(&vertices),
            MERGE_ADDED_FACE_OPTIONS,
        )
    }

    /// `MergeAddedTopology`: glue topology just added to the primary B-rep to the
    /// rest of it, then intersect, insert and merge what crosses. Lists that are
    /// `None` are gathered from the added faces (edges) or faces and edges
    /// (vertices). Both lists are culled to each other's loose bounding boxes; then
    /// coincident vertices are stitched, vertices split edges, coincident edges are
    /// glued, vertices imprint faces, edges cross edges and faces, edges imprint
    /// faces, faces cross and coincident faces are glued, re-mating deleted
    /// topology each time; finally regions are split and nested and a manifold
    /// result oriented. The intersector's tolerance and the B-rep's editing flag are
    /// restored on every exit.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) when an added face,
    /// edge or vertex is not in the primary B-rep, and where upstream dereferences
    /// null or indexes past a list; those of the B-rep queries; statuses of the
    /// stitch, intersection and region calls are ignored as upstream, except
    /// [`SolidError::Unported`] and [`SolidError::InvalidInput`].
    pub fn merge_added_topology<B: MergeBrep<O>>(
        &mut self,
        k: &mut Kernel,
        brep: &mut B,
        faces: Option<&[O]>,
        edges: Option<&[O]>,
        vertices: Option<&[O]>,
        options: MergeAddedOptions,
    ) -> Result<MergedTopology> {
        let master = self
            .intersector
            .primary_brep()
            .ok_or(dangling(OP_ADDED, "no primary B-rep"))?;

        // We reset our tol in this method. Make sure it ends up where it started.
        let tol = self.intersector.this_approx_tol_3d();
        // set Brep to allow modifications
        let editing = brep.set_editing_enabled(master, true)?;
        let result = self.merge_added_body(k, brep, master, tol, faces, edges, vertices, options);
        // ~SmTemporaryChangeValue, in reverse construction order
        let restored = brep.set_editing_enabled(master, editing);
        self.intersector.set_this_approx_tol_3d(tol);
        let out = result?;
        restored?;
        Ok(out)
    }

    fn merge_added_body<B: MergeBrep<O>>(
        &mut self,
        k: &mut Kernel,
        brep: &mut B,
        master: O,
        d3d_tol: f64,
        faces: Option<&[O]>,
        edges: Option<&[O]>,
        vertices: Option<&[O]>,
        options: MergeAddedOptions,
    ) -> Result<MergedTopology> {
        brep.notify_brep(k, master, NotifyOperation::PreEdit)?;

        // init some output.
        let mut out = MergedTopology {
            num_edges_stitched: 0,
            max_vert_gap: 0.0,
            max_edge_gap: 0.0,
            min_unstitched_vert_gap: BIG_DOUBLE,
            min_unstitched_edge_gap: BIG_DOUBLE,
        };

        // Collect vertices, edges, and faces to be merged in.
        let mut added_faces: Vec<O> = faces.map(<[O]>::to_vec).unwrap_or_default();
        let added_edges: Vec<O> = if let Some(edges) = edges {
            edges.to_vec()
        } else {
            let mut list = Vec::new();
            let mut seen = BTreeSet::new();
            for &f in &added_faces {
                for e in brep.face_edges(f)? {
                    add_unique(&mut list, &mut seen, e);
                }
            }
            list
        };
        let added_verts: Vec<O> = if let Some(vertices) = vertices {
            vertices.to_vec()
        } else {
            // Collect from both Faces and Edges.
            let mut list = Vec::new();
            let mut seen = BTreeSet::new();
            for &f in &added_faces {
                for v in brep.face_vertices(f)? {
                    add_unique(&mut list, &mut seen, v);
                }
            }
            for &e in &added_edges {
                for v in brep.edge_vertices(e)? {
                    add_unique(&mut list, &mut seen, v);
                }
            }
            list
        };

        if added_faces.len() + added_edges.len() + added_verts.len() < 1 {
            return Ok(out); // Nothing to add in.
        }

        // Double check that all added topology is in pMasterBrep.
        for &f in &added_faces {
            if brep.face_brep(f)? != Some(master) {
                return Err(SolidError::invalid_input(
                    OP_ADDED,
                    "added face not in the B-rep",
                ));
            }
        }
        for &e in &added_edges {
            if brep.edge_brep_handle(e)? != Some(master) {
                return Err(SolidError::invalid_input(
                    OP_ADDED,
                    "added edge not in the B-rep",
                ));
            }
        }
        for &v in &added_verts {
            if brep.vertex_brep(v)? != Some(master) {
                return Err(SolidError::invalid_input(
                    OP_ADDED,
                    "added vertex not in the B-rep",
                ));
            }
        }

        // Collect vertices, edges, and faces from original Master (before merging),
        // and remove those in the Added arrays.
        let mut master_faces = brep.brep_faces(master)?;
        master_faces.retain(|f| !added_faces.contains(f));
        let mut master_edges = brep.brep_edges(master)?;
        master_edges.retain(|e| !added_edges.contains(e));
        let mut master_verts = brep.brep_vertices(master)?;
        master_verts.retain(|v| !added_verts.contains(v));

        if master_faces.len() + master_edges.len() + master_verts.len() < 1 {
            return Ok(out); // Nothing to add to.
        }

        // Bounding Box checks: approx, just do verts and edges, don't worry about
        // interiors of Faces. A failed box query is passed on (fork e7ebc8d: `SER`;
        // upstream keeps the previous box).
        let mut master_box = Extent3d::default();
        let mut this_box = Extent3d::default();
        for (faces, edges, verts, bx) in [
            (&master_faces, &master_edges, &master_verts, &mut master_box),
            (&added_faces, &added_edges, &added_verts, &mut this_box),
        ] {
            for &f in faces {
                *bx = bx.union(&brep.face_bounding_box(k, f)?);
            }
            for &e in edges {
                *bx = bx.union(&brep.edge_bounding_box(k, e)?);
            }
            for &v in verts {
                bx.add_point(brep.vertex_point(v)?);
            }
        }

        // We did cheap (loose) BBox checks, so expand them a bit:
        this_box.expand_absolute(10.0 * d3d_tol);
        master_box.expand_absolute(10.0 * d3d_tol);

        if master_box.are_disjoint(&this_box, 0.0) {
            return Ok(out);
        }

        // Cull all topology lists to the other's bounding box.
        let cull_verts = |brep: &B, verts: Vec<O>, bx: &Extent3d| -> Result<Vec<O>> {
            let mut kept = Vec::new();
            for v in verts {
                if bx.contains_point(brep.vertex_point(v)?, 0.0) {
                    kept.push(v);
                }
            }
            Ok(kept)
        };
        let added_verts = cull_verts(brep, added_verts, &master_box)?;
        let mut added_e = Vec::new();
        for e in added_edges {
            let bbox = brep.edge_bounding_box(k, e)?;
            if !master_box.are_disjoint(&bbox, tolerance_of(brep, e)?) {
                added_e.push(Some(e));
            }
        }
        let mut kept = Vec::new();
        for f in added_faces {
            let bbox = brep.face_bounding_box(k, f)?;
            if !master_box.are_disjoint(&bbox, tolerance_of(brep, f)?) {
                kept.push(f);
            }
        }
        added_faces = kept;
        let master_verts = cull_verts(brep, master_verts, &this_box)?;
        let mut master_e = Vec::new();
        for e in master_edges {
            let bbox = brep.edge_bounding_box(k, e)?;
            if !this_box.are_disjoint(&bbox, tolerance_of(brep, e)?) {
                master_e.push(Some(e));
            }
        }
        let mut kept = Vec::new();
        for f in master_faces {
            let bbox = brep.face_bounding_box(k, f)?;
            if !this_box.are_disjoint(&bbox, tolerance_of(brep, f)?) {
                kept.push(f);
            }
        }
        master_faces = kept;
        let mut master_v: Vec<Option<O>> = master_verts.into_iter().map(Some).collect();
        let mut added_v: Vec<Option<O>> = added_verts.into_iter().map(Some).collect();

        // ****    Vert-Vert Coinc:    ****
        // cbiToleranceSetting == 1: the small tolerances are 4x, the big ones 8x.
        let small_tol = d3d_tol * 4.0;
        let big_tol = d3d_tol * 8.0;
        let mut stitch = StitchSettings {
            stitch_tol_3d: small_tol,
            making_manifold_solid: options.making_manifold_solid,
            ignore_problems: options.ignore_problems,
            do_region_nesting: options.do_region_nesting,
            fast_edge_compare: options.fast_edge_compare,
            validate_result: false,
            squeeze_small_edges: false,
            split_edges_with_vertices: true,
            remove_laminar_slivers: false,
        };
        let pairs = brep.stitch_vertex_pairs(k, master, &stitch, &mut master_v, &mut added_v)?;
        out.max_vert_gap = pairs.max_vertex_gap;
        out.min_unstitched_vert_gap = pairs.min_unstitched_vert_gap;
        // sProcessedVerts (upstream appends null entries the intersectors return).
        let mut processed_verts: Vec<Option<O>> =
            pairs.processed.iter().copied().map(Some).collect();

        // A glued New vertex has been deleted: switch its mapping to the vertex (in
        // Master) that it was glued to.
        for (ii, &del) in pairs.deleted.iter().enumerate() {
            if let Some(this_v) =
                other_mate_of_kind(&self.intersector, del, ClassObjectKind::Vertex)
            {
                self.intersector
                    .remove_relationship(Some(del), Some(this_v))?;
                let survivor = *pairs
                    .processed
                    .get(ii)
                    .ok_or(dangling(OP_ADDED, "fewer processed than deleted vertices"))?;
                self.intersector
                    .relate(k, brep, Some(survivor), Some(this_v))?;
            }
        }

        // ****    Vert-Edge xSect:    ****
        // First see about This vertices splitting Master edges.
        stitch.stitch_tol_3d = small_tol;
        let split =
            brep.split_edges_with_vertices(k, master, &stitch, &mut added_v, &mut master_e)?;
        out.max_vert_gap = max2(out.max_vert_gap, split.max_vertex_gap);
        out.min_unstitched_vert_gap =
            min2(out.min_unstitched_vert_gap, split.min_unstitched_vert_gap);
        processed_verts.extend(split.processed_verts.into_iter().map(Some));

        // Now see about Master vertices splitting This edges (the new edges are added
        // to the edge list in the routine).
        let split =
            brep.split_edges_with_vertices(k, master, &stitch, &mut master_v, &mut added_e)?;
        out.max_vert_gap = max2(out.max_vert_gap, split.max_vertex_gap);
        out.min_unstitched_vert_gap =
            min2(out.min_unstitched_vert_gap, split.min_unstitched_vert_gap);
        processed_verts.extend(split.processed_verts.into_iter().map(Some));

        // ****    Edge-Edge Coinc:    ****
        // Corresponding vertices are already glued, so a bigger tol is in order.
        stitch.stitch_tol_3d = big_tol;
        let glued = brep.stitch_edges_of_vertices(k, master, &stitch, &processed_verts)?;
        out.max_edge_gap = max2(out.max_edge_gap, glued.max_edge_gap);
        out.min_unstitched_edge_gap =
            min2(out.min_unstitched_edge_gap, glued.min_unstitched_edge_gap);

        // Re-mate deleted edges, and take deleted and glued edges out of the
        // Master/Added lists.
        for (ii, &del) in glued.deleted.iter().enumerate() {
            let survivor = *glued
                .glued
                .get(ii)
                .ok_or(dangling(OP_ADDED, "fewer glued than deleted edges"))?;
            if let Some(this_e) = other_mate_of_kind(&self.intersector, del, ClassObjectKind::Edge)
            {
                self.intersector
                    .remove_relationship(Some(del), Some(this_e))?;
                self.intersector
                    .relate(k, brep, Some(survivor), Some(this_e))?;
            }
            null_first(&mut master_e, del);
            null_first(&mut added_e, del);
            null_first(&mut master_e, survivor);
            null_first(&mut added_e, survivor);
        }
        let mut glued_edges: Vec<Option<O>> = glued.glued.into_iter().map(Some).collect();

        // ****    Vertex-Face xSect:    ****
        let master_f: Vec<Option<O>> = master_faces.iter().copied().map(Some).collect();
        let added_f: Vec<Option<O>> = added_faces.iter().copied().map(Some).collect();
        self.intersector.set_this_approx_tol_3d(small_tol);
        for (verts, faces) in [(&mut added_v, &master_f), (&mut master_v, &added_f)] {
            let vf = self.intersector.vertex_face_intersect(
                k,
                brep,
                verts,
                faces,
                options.making_manifold_solid,
                options.ignore_problems,
            )?;
            let (gap, min_unstitched, processed) = (
                vf.max_vertex_gap,
                vf.min_unstitched_vert_gap,
                vf.processed_verts,
            );
            out.max_vert_gap = max2(out.max_vert_gap, gap);
            out.min_unstitched_vert_gap = min2(out.min_unstitched_vert_gap, min_unstitched);
            processed_verts.extend(processed.into_iter().map(Some));
        }
        // Done with the vertex lists (upstream resets them against stale pointers).
        let _ = (master_v, added_v);

        // ****    Edge-Edge xSect:    ****
        self.intersector.set_this_approx_tol_3d(small_tol);
        let ee = self.intersector.edge_edge_intersect(
            k,
            brep,
            &master_e,
            &added_e,
            options.making_manifold_solid,
            options.ignore_problems,
        )?;
        out.max_vert_gap = max2(out.max_vert_gap, ee.max_edge_gap);
        out.min_unstitched_vert_gap = min2(out.min_unstitched_vert_gap, ee.min_unstitched_edge_gap);
        processed_verts.extend(ee.new_verts.into_iter().map(Some));
        // Must add new (split) edges to sMasterEdges and sAddedEdges.
        master_e.extend(ee.new_edges1);
        added_e.extend(ee.new_edges2);

        // ****    Edge-Face xSect:    ****
        self.intersector.set_this_approx_tol_3d(small_tol);
        // First, Added edges intersecting Master faces.
        let ef = self.intersector.edge_face_intersect(
            k,
            brep,
            &added_e,
            &master_f,
            options.making_manifold_solid,
            options.ignore_problems,
        )?;
        let (gap, min_unstitched, new_verts, new_edges) = (
            ef.max_vertex_gap,
            ef.min_unstitched_vert_gap,
            ef.new_verts,
            ef.new_edges,
        );
        out.max_edge_gap = max2(out.max_edge_gap, gap);
        out.min_unstitched_edge_gap = min2(out.min_unstitched_edge_gap, min_unstitched);
        processed_verts.extend(new_verts);
        // Must add new (split) edges to sAddedEdges.
        added_e.extend(new_edges);

        // Now, original Master edges intersecting Added faces.
        let ef = self.intersector.edge_face_intersect(
            k,
            brep,
            &master_e,
            &added_f,
            options.making_manifold_solid,
            options.ignore_problems,
        )?;
        let (gap, min_unstitched, new_verts, new_edges) = (
            ef.max_vertex_gap,
            ef.min_unstitched_vert_gap,
            ef.new_verts,
            ef.new_edges,
        );
        out.max_edge_gap = max2(out.max_edge_gap, gap);
        out.min_unstitched_edge_gap = min2(out.min_unstitched_edge_gap, min_unstitched);
        processed_verts.extend(new_verts);
        // Must add new (split) edges to sMasterEdges.
        master_e.extend(new_edges);

        // Done with the edge lists (upstream resets them against stale pointers).
        let _ = (master_e, added_e);

        // ****    Edge-Face Coinc:    ****
        self.intersector.set_this_approx_tol_3d(big_tol);
        let efc = self.intersector.edge_face_coincidence(
            k,
            brep,
            &processed_verts,
            &glued_edges,
            options.ignore_problems,
            options.do_region_nesting,
        )?;
        out.max_edge_gap = max2(out.max_edge_gap, efc.max_edge_gap);
        out.min_unstitched_edge_gap = min2(out.min_unstitched_edge_gap, efc.this_min_unstitched);
        // Imprinted edges get added to GluedEdges list.
        glued_edges.extend(efc.imprinted_edges.into_iter().map(Some));
        let mut imprinted_faces = efc.processed_faces;
        // If a face was split, add the new face to sMasterFaces or sAddedFaces.
        if !efc.split_faces.is_empty() {
            let mut master_face_set: BTreeSet<O> = master_faces.iter().copied().collect();
            let mut added_face_set: BTreeSet<O> = added_faces.iter().copied().collect();
            for (ii, split_face) in efc.split_faces.iter().enumerate() {
                let new_face = *efc
                    .new_faces
                    .get(ii)
                    .ok_or(dangling(OP_ADDED, "fewer new than split faces"))?;
                if master_face_set.contains(split_face) {
                    master_faces.push(new_face);
                    master_face_set.insert(new_face);
                } else if added_face_set.contains(split_face) {
                    added_faces.push(new_face);
                    added_face_set.insert(new_face);
                }
            }
        }

        // ****    Face-Face xSect:    ****
        self.intersector.set_this_approx_tol_3d(small_tol);
        // FindCommonElements(rInputVerts, sFaceVerts) never matches a null entry, so
        // the nulls are dropped for the intersector's non-null list.
        let input_verts: Vec<O> = processed_verts.iter().flatten().copied().collect();
        let ff = self.intersector.face_face_intersect(
            k,
            brep,
            &input_verts,
            &master_faces,
            &added_faces,
            options.ignore_problems,
            options.do_region_nesting,
        )?;
        let (gap, min_unstitched, mut processed_faces, new_faces, new_edges) = (
            ff.max_gap,
            ff.min_unstitched,
            ff.processed_faces,
            ff.new_faces,
            ff.new_edges,
        );
        out.max_edge_gap = max2(out.max_edge_gap, gap);
        out.min_unstitched_edge_gap = min2(out.min_unstitched_edge_gap, min_unstitched);
        // Any new intersection edges go into sGluedEdges.
        glued_edges.extend(new_edges);
        // Add intersected faces to ImprintedFaces list.
        let mut imprinted_face_set: BTreeSet<O> = imprinted_faces.iter().copied().collect();
        for &f in processed_faces.iter().chain(&new_faces) {
            add_unique(&mut imprinted_faces, &mut imprinted_face_set, f);
        }

        // ****    Face-Face Coinc:    ****
        self.intersector.set_this_approx_tol_3d(big_tol);
        let fc = self.intersector.face_face_coincidence(
            k,
            brep,
            &glued_edges,
            &added_faces,
            options.ignore_problems,
            options.do_region_nesting,
        )?;
        let (gap, min_unstitched, surviving, deleted) = (
            fc.max_gap,
            fc.min_unstitched,
            fc.processed_faces,
            fc.deleted_faces,
        );
        out.max_edge_gap = max2(out.max_edge_gap, gap);
        out.min_unstitched_edge_gap = min2(out.min_unstitched_edge_gap, min_unstitched);
        for &f in &surviving {
            add_unique(&mut imprinted_faces, &mut imprinted_face_set, f);
        }
        // Also remove deleted faces from that list.
        remove_first_occurrences(&mut imprinted_faces, &deleted);
        // Update mapping: if the deleted and surviving sizes differ, skip the loop
        // (upstream asserts).
        let num_deleted = if deleted.len() == surviving.len() {
            deleted.len()
        } else {
            0
        };
        let mut processed_face_set: BTreeSet<O> = if num_deleted > 0 {
            processed_faces.iter().copied().collect()
        } else {
            BTreeSet::new()
        };
        for (&del, &survivor) in deleted.iter().zip(&surviving).take(num_deleted) {
            if let Some(this_f) = other_mate_of_kind(&self.intersector, del, ClassObjectKind::Face)
            {
                self.intersector
                    .remove_relationship(Some(del), Some(this_f))?;
                self.intersector
                    .relate(k, brep, Some(survivor), Some(this_f))?;
            }
            // Also while we're here, add to ProcessedFace list.
            add_unique(&mut processed_faces, &mut processed_face_set, survivor);
        }

        // Done with combining topology. Fix up region nesting.
        for &f in &imprinted_faces {
            let (fu1, fu2) = brep.face_faceuses(f)?;
            let fu1 = fu1.ok_or(dangling(OP_ADDED, "face without face use"))?;
            let fu2 = fu2.ok_or(dangling(OP_ADDED, "face without mate face use"))?;
            // If they don't already separate two regions:
            if brep.faceuse_shell(fu1)? == brep.faceuse_shell(fu2)? {
                brep.test_closure_split_region(k, master, true, fu1)?;
            }
        }
        brep.find_and_set_infinite_region(k, master)?;

        // If the resulting Brep is Manifold, orient its faces.
        if brep.is_manifold_solid(master)? {
            brep.orient_trimmed_surfaces(k, master, true, true)?;
        }

        out.num_edges_stitched = glued_edges.len();
        brep.notify_brep(k, master, NotifyOperation::PostEdit)?;
        Ok(out)
    }
}
