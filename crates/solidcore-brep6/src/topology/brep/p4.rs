// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::brep::p4::*;
use crate::methods::*;

use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object::BREP_TYPE;
use crate::geom::attribute::AttributeStore;
use crate::geom::context::{Context, MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol_3d, SmallTopoType};
use crate::heal::stitch::p1::{DefaultStitchCallback, Stitch, StitchCallback};
use crate::heal::stitch::p2::{ClosedGap, MinGapRequest};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3, EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p2 as query_face2;
use crate::surface::cone::Cone;
use crate::surface::surface::assert_valid::{
    fails_internal_pole_test, fails_net_fold_test, opposite_boundaries_coincide, surface_approx_tol,
};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::{self as brep1, LockBrepBox};
use crate::topology::brep::p2::{self as brep2, NotifyArg};
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p3 as face3;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology_traverser::{self, Entity, Marks};
use crate::topology::{
    loopuse, vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, Loop,
    LoopId, Loopuse, LoopuseId, LoopuseStart, RegionId, Shell, ShellId, VertexId, VertexuseId,
    VertexuseOwner,
};

/// `sStitch.DoStitching(this, pVertices, pEdges, ..)`.
fn do_stitching(
    k: &mut Kernel,
    b: &mut Brep,
    stitch: &mut Stitch<'_>,
    vertices: Option<&[VertexId]>,
    edges: Option<&[EdgeId]>,
) -> Result<StitchOutcome> {
    // the min-gap outputs are not requested (NULL)
    let r = stitch.do_stitching(k, b, vertices, edges, MinGapRequest::default())?;
    let count = |n: u64| {
        u32::try_from(n).map_err(|_| SolidError::invalid_input(OP_STITCH, "edge count overflow"))
    };
    Ok(StitchOutcome {
        stitched_edges: count(r.stitched_edges)?,
        lamina_edges: count(r.lamina_edges)?,
        max_vertex_edge_gap: r.max_vertex_gap,
        max_edge_face_trim_curve_gap: r.max_edge_gap,
    })
}

/// `SmBrep::StitchFaces`: glues coincident vertex and edge pairs of the B-rep (of the
/// topology of `faces` when given; `None` entries are skipped) within
/// `xsect_tol_3d`, with spine edges allowed when `allow_spine_edges`.
///
/// # Errors
///
/// Those of the face queries and the stitcher; [`SolidError::Unported`] while the
/// bounding-box lock (`SmBrep::LockBoundingBox`, unit `query.brep`) and the stitcher's
/// callees are not ported. The lock ([`LockBrepBox`]) is released when
/// it goes out of scope, on every path.
pub fn stitch_faces(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    faces: Option<&[Option<FaceId>]>,
    allow_spine_edges: bool,
) -> Result<StitchOutcome> {
    stitch_faces_with_identity(k, b, xsect_tol_3d, faces, allow_spine_edges, None)
}

pub fn stitch_faces_with_identity(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    faces: Option<&[Option<FaceId>]>,
    allow_spine_edges: bool,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
) -> Result<StitchOutcome> {
    stitch_faces_with_context(k, b, xsect_tol_3d, faces, allow_spine_edges, identity, None)
}

/// Pass-1 stitch for sweeps whose walls and caps are built from identical profile curves:
/// matches vertices and edges strictly within `xsect_tol_3d` (no widening to `v1.tol + v2.tol`),
/// without squeezing small profile edges or removing narrow walls. When
/// `split_edges_with_vertices` is false, nearby vertices do not split edges either; set it to true
/// when joined multi-turn walls meet segmented cylinder pieces along shared helix curves. Keeps
/// valid edges and parallel-wall gaps in `(tol, 2 * tol]` intact.
pub(crate) fn stitch_faces_exact_sweep_with(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
    split_edges_with_vertices: bool,
    remove_laminar_slivers: bool,
) -> Result<StitchOutcome> {
    let mut lockit = LockBrepBox::new(k, b)?;
    let b = lockit.brep();
    let mut callback = DefaultStitchCallback::new();
    let mut stitch = Stitch::new(&mut callback, xsect_tol_3d, true, true);
    stitch.query_identity = identity;
    stitch.fast_edge_compare = true;
    stitch.ignore_problems = true;
    stitch.squeeze_small_edges = false;
    stitch.split_edges_with_vertices = split_edges_with_vertices;
    stitch.making_manifold_solid = true;
    stitch.remove_laminar_slivers = remove_laminar_slivers;
    stitch.strict_tolerance = true;
    do_stitching(k, b, &mut stitch, None, None)
}

/// Sew at an explicitly requested gap limit. Unlike construction stitching, entity
/// tolerances do not widen the distance at which vertices and edges can be paired.
///
/// # Errors
/// Those of [`stitch_faces`].
pub fn stitch_faces_at_requested_tolerance(
    k: &mut Kernel,
    b: &mut Brep,
    tolerance: f64,
    allow_spine_edges: bool,
) -> Result<StitchOutcome> {
    let mut callback = DefaultStitchCallback::new();
    stitch_faces_configured(
        k,
        b,
        tolerance,
        None,
        allow_spine_edges,
        None,
        None,
        &mut callback,
        None,
        false,
        true,
    )
}

/// [`stitch_faces_with_identity`] of every face of a B-rep that holds one solid's faces
/// and nothing else, of which `outside` is a face use on the solid's outside: the glue
/// that closes the shell fires no ray ([`crate::heal::stitch::p1::Stitch::outside`]).
pub(crate) fn stitch_one_solid_with_identity(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    allow_spine_edges: bool,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
    outside: FaceuseId,
) -> Result<StitchOutcome> {
    let mut callback = DefaultStitchCallback::new();
    stitch_faces_configured(
        k,
        b,
        xsect_tol_3d,
        None,
        allow_spine_edges,
        identity,
        None,
        &mut callback,
        Some(outside),
        false,
        false,
    )
}

/// Stitch with the actual caller's notification state; no call-local edit stores.
pub fn stitch_faces_with_context<'a>(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    faces: Option<&[Option<FaceId>]>,
    allow_spine_edges: bool,
    identity: Option<crate::query::brep::BrepIdentity<'a>>,
    edits: Option<&'a mut dyn crate::heal::stitch::p1::StitchEditContext>,
) -> Result<StitchOutcome> {
    // StitchCallback has SelectTopologyToKeep(): pick KeepItem and DeleteItem
    let mut callback = DefaultStitchCallback::new();
    stitch_faces_with_callback(
        k,
        b,
        xsect_tol_3d,
        faces,
        allow_spine_edges,
        identity,
        edits,
        &mut callback,
    )
}

/// [`stitch_faces_with_context`] with per-entity candidate splitting enabled
/// (`Stitch::per_entity_candidate_split`): when `faces` restricts the stitch to newly
/// merged faces, T-junction vertices on either the target or the candidate faces still
/// split the mating lamina edges after earlier non-candidate entities are visited.
pub fn stitch_faces_splitting_candidates_with_context<'a>(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    faces: Option<&[Option<FaceId>]>,
    allow_spine_edges: bool,
    identity: Option<crate::query::brep::BrepIdentity<'a>>,
    edits: Option<&'a mut dyn crate::heal::stitch::p1::StitchEditContext>,
) -> Result<StitchOutcome> {
    let mut callback = DefaultStitchCallback::new();
    stitch_faces_configured(
        k,
        b,
        xsect_tol_3d,
        faces,
        allow_spine_edges,
        identity,
        edits,
        &mut callback,
        None,
        true,
        false,
    )
}

/// [`stitch_faces_with_context`] with the caller's keep/delete choice for the glued
/// pairs: the fork's `pOptCallback` argument of `SmBrep::StitchFaces`
/// (tangency-labs/smlib@1072d1b), `SmStitchCallback`'s own choice when it is
/// [`DefaultStitchCallback`].
///
/// # Errors
///
/// Those of [`stitch_faces`] and of `callback`.
#[allow(clippy::too_many_arguments)]
pub fn stitch_faces_with_callback<'a, C: StitchCallback>(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    faces: Option<&[Option<FaceId>]>,
    allow_spine_edges: bool,
    identity: Option<crate::query::brep::BrepIdentity<'a>>,
    edits: Option<&'a mut dyn crate::heal::stitch::p1::StitchEditContext>,
    callback: &mut C,
) -> Result<StitchOutcome> {
    stitch_faces_configured(
        k,
        b,
        xsect_tol_3d,
        faces,
        allow_spine_edges,
        identity,
        edits,
        callback,
        None,
        false,
        false,
    )
}

/// [`stitch_faces_with_callback`] with the stitch's word on its faces
/// ([`crate::heal::stitch::p1::Stitch::outside`]).
#[allow(clippy::too_many_arguments)]
fn stitch_faces_configured<'a, C: StitchCallback>(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    faces: Option<&[Option<FaceId>]>,
    allow_spine_edges: bool,
    identity: Option<crate::query::brep::BrepIdentity<'a>>,
    mut edits: Option<&'a mut dyn crate::heal::stitch::p1::StitchEditContext>,
    callback: &mut C,
    outside: Option<FaceuseId>,
    per_entity_candidate_split: bool,
    strict_tolerance: bool,
) -> Result<StitchOutcome> {
    // lock brep bounding box, until goes out of scope
    let mut lockit = LockBrepBox::new(k, b)?;
    let b = lockit.brep();

    // construct Stitch manager using the caller's keep/delete logic for glue pairs
    let mut stitch = Stitch::new(callback, xsect_tol_3d, true, true);
    stitch.outside = outside;
    stitch.query_identity = identity;
    stitch.edits = edits
        .as_mut()
        .map(|edits| &mut **edits as &mut dyn crate::heal::stitch::p1::StitchEditContext);
    stitch.fast_edge_compare = true;
    stitch.ignore_problems = true;
    stitch.squeeze_small_edges = true;
    stitch.making_manifold_solid = !allow_spine_edges;
    stitch.remove_laminar_slivers = true;
    stitch.per_entity_candidate_split = per_entity_candidate_split;
    stitch.strict_tolerance = strict_tolerance;

    let mut lists = None;
    if let Some(faces) = faces {
        let mut vertices = Vec::new();
        let mut edges = Vec::new();
        for f in faces.iter().flatten() {
            vertices.extend(face_vertices(b, *f)?);
            edges.extend(face_edges(b, *f)?);
        }
        lists = Some((vertices, edges));
    }
    // pass the stitch call along (SER: its status is returned as is)
    do_stitching(
        k,
        b,
        &mut stitch,
        lists.as_ref().map(|(v, _)| v.as_slice()),
        lists.as_ref().map(|(_, e)| e.as_slice()),
    )
}

/// [`stitch_faces_with_callback`] that additionally returns each gap the stitch
/// closed, with the tolerance growth its closure applied (not upstream,
/// solidcore#2975). The caller supplies the rollback boundary; certificate errors
/// propagate regardless of the legacy edit-status flags.
///
/// # Errors
///
/// Those of [`stitch_faces`] and geometry enclosure failures (unsupported curve
/// kinds, invalid data or non-finite bounds).
pub(crate) fn stitch_faces_with_gap_report(
    k: &mut Kernel,
    b: &mut Brep,
    xsect_tol_3d: f64,
    faces: Option<&[Option<FaceId>]>,
    allow_spine_edges: bool,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
) -> Result<(StitchOutcome, Vec<ClosedGap>)> {
    // lock brep bounding box, until goes out of scope
    let mut lockit = LockBrepBox::new(k, b)?;
    let b = lockit.brep();

    // construct Stitch manager with the default keep/delete logic for glue pairs,
    // recording each closure
    let mut callback = DefaultStitchCallback::new();
    let mut stitch = Stitch::new(&mut callback, xsect_tol_3d, true, true);
    stitch.query_identity = identity;
    stitch.fast_edge_compare = true;
    stitch.ignore_problems = true;
    stitch.squeeze_small_edges = true;
    stitch.making_manifold_solid = !allow_spine_edges;
    stitch.remove_laminar_slivers = true;
    stitch.report_gaps = Some(Vec::new());

    let mut lists = None;
    if let Some(faces) = faces {
        let mut vertices = Vec::new();
        let mut edges = Vec::new();
        for f in faces.iter().flatten() {
            vertices.extend(face_vertices(b, *f)?);
            edges.extend(face_edges(b, *f)?);
        }
        lists = Some((vertices, edges));
    }
    // pass the stitch call along (SER: its status is returned as is)
    let outcome = do_stitching(
        k,
        b,
        &mut stitch,
        lists.as_ref().map(|(v, _)| v.as_slice()),
        lists.as_ref().map(|(_, e)| e.as_slice()),
    )?;
    let gaps = stitch.take_gaps();
    Ok((outcome, gaps))
}
